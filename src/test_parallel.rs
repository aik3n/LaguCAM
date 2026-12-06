//! Acabado paralelo — TEST. Previsualizacion geometrica, sin G-code ni movimientos CNC.
//! El motor geometrico calcula alturas de contacto; esta capa define
//! el muestreo y construye las trayectorias neutrales.
use crate::task_progress::{PhaseProgress, PhaseSnapshot};
use crate::tools::cam_adapter::ToolSignature;

const CAM_PHASES: &[&str] = &[
    "Comprobando entradas",
    "Preparando geometría",
    "Contactos y ensamblado",
    "Finalizando trayectoria",
    "Validando trayectoria",
];
const CAM_CONTACT_PHASE: usize = 2;
use crate::{
    project::{
        Project,
        cam_coordinates::WorkFrame,
        cam_provenance::CamProvenance,
        model::ModelReference,
        operations::{OperationKind, OperationStatus, ParallelTestParameters},
    },
    stl::Bounds,
    tools::{
        cam_adapter::{ResolvedCutter, resolve_cutter},
        model::ToolLibrary,
    },
};
use cam_libre_visor::cam_contract::{CamOperationView, CuttingConditions};
use cam_libre_visor::cam_geometry::{
    contact_solver::{ContactQuery, ContactSolver, CutterGeometry},
    service::{ContactEngineLimits, ContactEngineOpenReport},
    stl::{BuildControl, GeometryAffine},
    zgrid::{Grid, GridContactStats, GridSource, PhaseBank},
};
use cam_libre_visor::toolpath::{ContactRasterBuilder, RasterPattern, Toolpath};
use cam_libre_visor::toolpath_links::{PlannedMoveKind, PlannedToolpath};
use cam_libre_visor::toolpath_validation::{Severity, ValidationReport, validate_planned_toolpath};
use eframe::egui;
use glam::Vec3;
use std::{
    collections::HashMap,
    fs,
    path::{Path, PathBuf},
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicUsize, Ordering},
        mpsc::{self, Receiver, TryRecvError},
    },
    thread,
    time::Duration,
};

// Estimacion conservadora por consulta: segmentos, puntos, movimientos y Vec.
// No es un limite de RSS; el presupuesto efectivo se obtiene de las preferencias.
const CAM_ESTIMATED_BYTES_PER_QUERY: usize = 384;
const MIB: usize = 1024 * 1024;
const GIB: f64 = 1073741824.0;
// Solo visualizacion: nunca modifica los contactos ni los movimientos NC.
const CAM_PREVIEW_MOVE_BUDGET: usize = 50_000;
// Cache acotada para el BVH: politica de localidad, no limite de RAM del motor.
const CACHE_BYTES: usize = 32 * MIB;

type Parameters = ParallelTestParameters;

#[derive(Clone, Debug)]
struct SamplingPlan {
    params: Parameters,
    clearance_mm: f64,
    geometry_step_mm: Option<f64>,
    memory_budget: usize,
    model_bounds: Bounds,
    bounds: Bounds,
    lines: usize,
    samples: usize,
    reference_z: f64,
}

fn count_positions(span: f64, step: f64) -> Result<usize, String> {
    if !span.is_finite() || span <= 0.0 || !step.is_finite() || step <= 0.0 {
        return Err("La extension y los pasos deben ser positivos y finitos".into());
    }
    let segments = (span / step).ceil().max(1.0);
    if !segments.is_finite()
        || segments >= (isize::MAX as usize / CAM_ESTIMATED_BYTES_PER_QUERY) as f64
    {
        return Err("Una pasada supera el rango aritmetico del muestreo CAM".into());
    }
    Ok(segments as usize + 1)
}

impl SamplingPlan {
    #[cfg(test)]
    fn new(bounds: Bounds, params: Parameters) -> Result<Self, String> {
        Self::for_project(bounds, params, crate::project::DEFAULT_CLEARANCE_MM)
    }

    fn for_project(bounds: Bounds, params: Parameters, clearance_mm: f64) -> Result<Self, String> {
        if !bounds
            .min
            .iter()
            .chain(bounds.max.iter())
            .all(|x| x.is_finite())
            || !bounds.min.iter().zip(bounds.max).all(|(lo, hi)| hi >= *lo)
            || !params.diameter.is_finite()
            || params.diameter <= 0.0
        {
            return Err("Geometria o diametro invalidos".into());
        }
        params.validate_with_clearance(clearance_mm)?;
        let model_bounds = bounds;
        let mut bounds = bounds;
        if let Some(area) = params.area_xy {
            if area.x_min < bounds.min[0]
                || area.x_max > bounds.max[0]
                || area.y_min < bounds.min[1]
                || area.y_max > bounds.max[1]
            {
                return Err("La zona XY debe quedar dentro de los limites del STL".into());
            }
            bounds.min[0] = area.x_min;
            bounds.max[0] = area.x_max;
            bounds.min[1] = area.y_min;
            bounds.max[1] = area.y_max;
        }
        let along = if params.along_x { 0 } else { 1 };
        let across = 1 - along;
        let along_span = bounds.max[along] - bounds.min[along];
        let across_span = bounds.max[across] - bounds.min[across];
        let lines = count_positions(across_span, params.stepover)?;
        let samples = count_positions(along_span, params.longitudinal)?;
        let total = lines
            .checked_mul(samples)
            .ok_or("Numero de consultas fuera del rango aritmetico")?;
        let estimated_bytes = total
            .checked_mul(CAM_ESTIMATED_BYTES_PER_QUERY)
            .ok_or("Presupuesto CAM fuera del rango aritmetico")?;
        if estimated_bytes > isize::MAX as usize {
            return Err("Trayectoria fuera del rango de asignacion".into());
        }
        let radius = params.diameter / 2.0;
        if !radius.is_finite() || radius <= 0.0 || !radius.powi(2).is_finite() {
            return Err("Diametro fuera del rango numerico del motor".into());
        }
        Ok(Self {
            params,
            clearance_mm,
            geometry_step_mm: None,
            memory_budget: isize::MAX as usize,
            model_bounds,
            reference_z: bounds.max[2],
            bounds,
            lines,
            samples,
        })
    }

    /// Captura las preferencias efectivas sin acoplarlas a la estrategia.
    fn with_geometry(mut self, step: Option<f64>) -> Result<Self, String> {
        crate::options::validate_geometry_step(step)?;
        self.geometry_step_mm = step;
        Ok(self)
    }

    fn path_bytes(&self) -> usize {
        // Comprobado en new().
        self.total() * CAM_ESTIMATED_BYTES_PER_QUERY
    }

    fn zgrid_workspace_bytes(&self) -> Result<usize, String> {
        let row_bytes = self
            .samples
            .checked_mul(std::mem::size_of::<Option<[f64; 3]>>())
            .ok_or("Memoria de pasada fuera de rango")?;
        // Source buffers, up to eight 2 MiB worker stacks, and bounded row payload.
        (18 * MIB)
            .checked_add((16 * MIB).max(row_bytes))
            .ok_or_else(|| "Memoria de trabajadores Z-grid fuera de rango".into())
    }

    fn memory_log(&self, triangles: u32) -> Result<String, String> {
        Ok(format!(
            "[CAM MEMORY] estimated_bytes={} engine_estimated_bytes={} path_estimated_bytes={} budget_bytes={}",
            self.estimated_bytes(triangles)?,
            self.engine_estimated_bytes(triangles)?,
            self.path_bytes(),
            self.memory_budget
        ))
    }

    fn engine_estimated_bytes(&self, triangles: u32) -> Result<usize, String> {
        if let Some(step) = self.geometry_step_mm {
            let b = self.model_bounds;
            let grid =
                Grid::required_indexed_bytes([b.min[0], b.min[1]], [b.max[0], b.max[1]], step)?;
            let phases = PhaseBank::estimated_bytes(
                self.params.diameter + 2.0 * self.params.allowance_mm,
                step,
            )?;
            grid.checked_add(phases)
                .and_then(|n| n.checked_add(self.zgrid_workspace_bytes().ok()?))
                .ok_or_else(|| "Estimacion Z-grid fuera de rango".into())
        } else {
            let index = BuildControl::estimated_index_bytes(triangles as usize)
                .map_err(|e| format!("Estimacion BVH: {e:?}"))?;
            // Payload de cache y margen para tablas/temporales del motor.
            index
                .checked_add(CACHE_BYTES + 4 * MIB)
                .ok_or_else(|| "Estimacion BVH fuera de rango".into())
        }
    }

    fn estimated_bytes(&self, triangles: u32) -> Result<usize, String> {
        self.path_bytes()
            .checked_add(self.engine_estimated_bytes(triangles)?)
            .ok_or_else(|| "Estimacion CAM fuera de rango".into())
    }

    fn with_memory_budget(mut self, budget: usize, triangles: u32) -> Result<Self, String> {
        let required = self.estimated_bytes(triangles)?;
        if required > budget || required > isize::MAX as usize {
            return Err(format!(
                "Memoria CAM estimada: {:.2} GiB (geometria {:.2}, trayectoria {:.2}); presupuesto {:.2} GiB. Revisa la resolucion o la memoria CAM.",
                required as f64 / GIB,
                self.engine_estimated_bytes(triangles)? as f64 / GIB,
                self.path_bytes() as f64 / GIB,
                budget as f64 / GIB
            ));
        }
        self.memory_budget = budget;
        Ok(self)
    }

    fn engine_budget(&self) -> Result<usize, String> {
        self.memory_budget
            .checked_sub(self.path_bytes())
            .ok_or_else(|| "Presupuesto de memoria CAM insuficiente".into())
    }

    /// Cota maxima del STL y del bruto. Fallar ante bruto invalido, no ignorarlo.
    fn with_stock(mut self, stock: Option<&crate::project::stock::Stock>) -> Result<Self, String> {
        if let Some(stock) = stock {
            // max() puede ser finito aunque min + size redondee a min en f64.
            // No aceptar un bruto que pierde una dimension en esta escala.
            stock
                .validate()
                .map_err(|reason| format!("Bruto invalido: {reason}"))?;
            let maximum = stock.max().ok_or("Limites del bruto fuera de rango")?;
            if maximum.iter().zip(stock.min).any(|(&hi, lo)| hi <= lo) {
                return Err("Dimensiones del bruto no representables en f64".into());
            }
            self.reference_z = self.reference_z.max(maximum[2]);
        }
        Ok(self)
    }

    fn total(&self) -> usize {
        self.lines * self.samples
    }

    /// El sobreespesor procede de la operacion, no de la biblioteca de herramientas.
    /// En TEST, el muestreo y las herramientas usan el modelo fisico en mm.
    fn contact_query(&self, line: usize, sample: usize, cutter: CutterGeometry) -> ContactQuery {
        let [x, y] = self.xy(line, sample);
        ContactQuery {
            x_model: x,
            y_model: y,
            cutter,
            allowance_model: self.params.allowance_mm,
        }
    }

    fn xy(&self, line: usize, sample: usize) -> [f64; 2] {
        // Los extremos se incluyen expresamente; el ultimo tramo puede ser
        // mas corto, nunca mayor que el paso que introdujo el usuario.
        let along = if self.params.along_x { 0 } else { 1 };
        let across = 1 - along;
        let mut xy = [0.0; 2];
        let advance = |axis: usize, i: usize, n: usize, step: f64| {
            if i + 1 == n {
                self.bounds.max[axis]
            } else {
                self.bounds.min[axis]
                    + (i as f64 * step).min(self.bounds.max[axis] - self.bounds.min[axis])
            }
        };
        xy[along] = advance(along, sample, self.samples, self.params.longitudinal);
        xy[across] = advance(across, line, self.lines, self.params.stepover);
        xy
    }
}

// Diagnostico transitorio: se construye con los datos del calculo, no leyendo la consola.
#[derive(Clone, Debug)]
struct CamTimings {
    prepare: f64,
    contacts: f64,
    trajectory: f64,
    planning: f64,
    validation: f64,
    total: f64,
}

#[derive(Clone, Debug)]
struct CamCalculationReport {
    geometry_step_mm: Option<f64>,
    cutter: CutterGeometry,
    params: Parameters,
    workers: usize,
    triangles: u32,
    passes: usize,
    samples: usize,
    queries: usize,
    hits: usize,
    timings: CamTimings,
    memory: String,
    diagnostics: String,
}

impl CamCalculationReport {
    fn new(
        plan: &SamplingPlan,
        triangles: u32,
        cutter: CutterGeometry,
        workers: usize,
        hits: usize,
        timings: CamTimings,
        diagnostics: String,
    ) -> Result<Self, String> {
        Ok(Self {
            geometry_step_mm: plan.geometry_step_mm,
            cutter,
            params: plan.params,
            workers,
            triangles,
            passes: plan.lines,
            samples: plan.samples,
            queries: plan.total(),
            hits,
            timings,
            memory: plan.memory_log(triangles)?,
            diagnostics,
        })
    }

    fn engine(&self) -> &'static str {
        if self.geometry_step_mm.is_some() {
            "Z-grid"
        } else {
            "BVH"
        }
    }

    fn tool_label(&self) -> String {
        let kind = match self.cutter {
            CutterGeometry::Flat { .. } => "Plana",
            CutterGeometry::BallNose { .. } => "Esférica",
            CutterGeometry::BullNose { .. } => "Toroidal",
            CutterGeometry::VBit { .. } => "V-bit",
            CutterGeometry::ConicalFlat { .. } => "Cónica plana",
            CutterGeometry::ConicalBall { .. } => "Cónica esférica",
        };
        format!("{kind} Ø{} mm", self.params.diameter)
    }

    fn queries_per_sec(&self) -> f64 {
        self.queries as f64 / self.timings.contacts.max(f64::MIN_POSITIVE)
    }

    fn perf_text(&self) -> String {
        let t = &self.timings;
        format!(
            "[CAM PERF] triangles={} passes={} samples_per_pass={} queries={} hits={}\n[CAM PERF] prepare_s={:.6} contacts_s={:.6} trajectory_s={:.6} planning_s={:.6} validation_s={:.6} total_s={:.6} queries_per_s={:.1}",
            self.triangles,
            self.passes,
            self.samples,
            self.queries,
            self.hits,
            t.prepare,
            t.contacts,
            t.trajectory,
            t.planning,
            t.validation,
            t.total,
            self.queries_per_sec()
        )
    }

    fn full_text(&self) -> String {
        format!(
            "[CAM PARAMETERS] engine={} workers={} geometry_step_mm={:?} cutter={:?} allowance_mm={} offset_z_mm={} stepover_mm={} longitudinal_mm={} direction={} pattern={:?}\n{}\n{}\n{}",
            self.engine(),
            self.workers,
            self.geometry_step_mm,
            self.cutter,
            self.params.allowance_mm,
            self.params.offset_z_mm,
            self.params.stepover,
            self.params.longitudinal,
            if self.params.along_x { "X" } else { "Y" },
            self.params.pass_pattern.label(),
            self.memory,
            self.diagnostics,
            self.perf_text()
        )
    }
}

struct NamedCamReport {
    operation: String,
    validation: String,
    report: CamCalculationReport,
}

impl NamedCamReport {
    fn full_text(&self) -> String {
        format!(
            "[CAM OPERATION] name={:?} validation={:?}\n{}",
            self.operation,
            self.validation,
            self.report.full_text()
        )
    }
}

#[derive(Debug)]
struct Outcome {
    // Identidad transitoria; no se persiste ni modifica el proyecto guardado.
    result_id: u64,
    calculation_report: Option<CamCalculationReport>,
    toolpath: Toolpath,
    linked: PlannedToolpath,
    // Informe de la MISMA secuencia calculada; no se persiste en .lagucam.
    validation: ValidationReport,
    conditions: CuttingConditions,
    contacts: usize,
    lines_count: usize,
    samples_per_line: usize,
}

/// Ready indica un calculo estructuralmente valido con corte, NO seguridad CNC.
/// Una operacion sin corte conserva el diagnostico, pero no se anuncia lista.
fn validation_operation_status(report: &ValidationReport) -> OperationStatus {
    if !report.is_structurally_valid() {
        OperationStatus::Error
    } else if report.cutting_moves == 0 {
        OperationStatus::NotCalculated
    } else {
        OperationStatus::Ready
    }
}

fn validation_label(report: &ValidationReport) -> &'static str {
    if !report.is_structurally_valid() {
        "ERROR estructural"
    } else if report.cutting_moves == 0 {
        "SIN MECANIZADO (aviso)"
    } else if report.issues.is_empty() {
        "CORRECTA estructuralmente"
    } else {
        "CORRECTA con avisos"
    }
}

// Un solo indice por panel. El trabajo posee la cache durante el calculo;
// solo un resultado aceptado puede devolverla al panel.
enum CachedSource {
    Grid(GridSource),
    Bvh(ContactSolver, ContactEngineOpenReport),
}
struct CachedGrid {
    provenance: CamProvenance,
    source: CachedSource,
}

struct Job {
    grid_cache: Arc<std::sync::Mutex<Option<CachedGrid>>>,
    cancel: Arc<AtomicBool>,
    progress: Arc<AtomicUsize>,
    phases: Arc<PhaseProgress>,
    eta_sample: std::sync::Mutex<Option<(std::time::Instant, usize, f64)>>,
    total: usize,
    receiver: Receiver<Result<Outcome, String>>,
    provenance: CamProvenance,
}

impl Drop for Job {
    fn drop(&mut self) {
        self.cancel.store(true, Ordering::Relaxed);
    }
}

impl Job {
    #[expect(
        clippy::too_many_arguments,
        reason = "Contrato existente del trabajo CAM; refactorizacion fuera del alcance UI"
    )]
    fn start(
        path: PathBuf,
        expected_size: u64,
        expected_triangles: u32,
        plan: SamplingPlan,
        tool: ResolvedCutter,
        provenance: CamProvenance,
        affine: Option<GeometryAffine>,
        ctx: egui::Context,
        cached_grid: Option<CachedGrid>,
    ) -> Result<Self, String> {
        let cutter = tool.cutter;
        let cancel = Arc::new(AtomicBool::new(false));
        let token = Arc::clone(&cancel);
        let progress = Arc::new(AtomicUsize::new(0));
        let worker_progress = Arc::clone(&progress);
        let phases = Arc::new(PhaseProgress::new(CAM_PHASES));
        let worker_phases = Arc::clone(&phases);
        let total = plan.total();
        let (sender, receiver) = mpsc::sync_channel(1);
        let grid_cache = Arc::new(std::sync::Mutex::new(None));
        let returned_cache = Arc::clone(&grid_cache);
        let cache_provenance = provenance.clone();
        thread::Builder::new()
            .name("lagucam-parallel-test".into())
            .spawn(move || {
                let mut cached_grid = cached_grid;
                let result = compute_cached(
                    &path,
                    expected_size,
                    expected_triangles,
                    &plan,
                    cutter,
                    affine,
                    &token,
                    &worker_progress,
                    Some((&cache_provenance, &mut cached_grid)),
                    Some(&worker_phases),
                );
                if result.is_ok() && !token.load(Ordering::Relaxed) {
                    *returned_cache.lock().expect("Cache CAM") = cached_grid;
                }
                let status = if token.load(Ordering::Relaxed) {
                    "cancelled"
                } else if result.is_ok() {
                    worker_phases.advance(CAM_PHASES.len());
                    "complete"
                } else {
                    "error"
                };
                worker_phases.stop();
                worker_phases.snapshot().log("CAM", status);
                let _ = sender.try_send(result);
                ctx.request_repaint();
            })
            .map_err(|e| format!("No se pudo iniciar el hilo de calculo: {e}"))?;
        Ok(Self {
            grid_cache,
            cancel,
            progress,
            phases,
            eta_sample: std::sync::Mutex::new(None),
            total,
            receiver,
            provenance,
        })
    }

    fn poll(&self) -> Option<Result<Outcome, String>> {
        match self.receiver.try_recv() {
            Ok(result) => Some(result),
            Err(TryRecvError::Empty) => None,
            Err(TryRecvError::Disconnected) => {
                Some(Err("El proceso termino sin entregar un resultado".into()))
            }
        }
    }
}

#[expect(
    clippy::too_many_arguments,
    reason = "Contrato existente del nucleo CAM; no alterar calculo en una limpieza UI"
)]
#[cfg(test)]
fn compute(
    path: &Path,
    expected_size: u64,
    expected_triangles: u32,
    plan: &SamplingPlan,
    cutter: CutterGeometry,
    affine: Option<GeometryAffine>,
    cancelled: &AtomicBool,
    progress: &AtomicUsize,
) -> Result<Outcome, String> {
    compute_cached(
        path,
        expected_size,
        expected_triangles,
        plan,
        cutter,
        affine,
        cancelled,
        progress,
        None,
        None,
    )
}

#[allow(clippy::too_many_arguments)]
fn compute_cached(
    path: &Path,
    expected_size: u64,
    expected_triangles: u32,
    plan: &SamplingPlan,
    cutter: CutterGeometry,
    affine: Option<GeometryAffine>,
    cancelled: &AtomicBool,
    progress: &AtomicUsize,
    cache: Option<(&CamProvenance, &mut Option<CachedGrid>)>,
    phases: Option<&PhaseProgress>,
) -> Result<Outcome, String> {
    // Opt-in override for repeatable A/B benchmarks; no UI/config change.
    let available = thread::available_parallelism().map_or(1, |n| n.get());
    let requested = match std::env::var("LAGUCAM_CAM_THREADS") {
        Ok(value) => value
            .parse::<usize>()
            .ok()
            .filter(|n| (1..=8).contains(n))
            .ok_or("LAGUCAM_CAM_THREADS debe ser un entero de 1 a 8")?,
        Err(std::env::VarError::NotPresent) => available.min(8),
        Err(_) => return Err("LAGUCAM_CAM_THREADS no valido".into()),
    };
    compute_with_workers_cached(
        path,
        expected_size,
        expected_triangles,
        plan,
        cutter,
        affine,
        cancelled,
        progress,
        requested,
        cache,
        phases,
    )
}

#[allow(clippy::too_many_arguments)]
#[cfg(test)]
fn compute_with_workers(
    path: &Path,
    expected_size: u64,
    expected_triangles: u32,
    plan: &SamplingPlan,
    cutter: CutterGeometry,
    affine: Option<GeometryAffine>,
    cancelled: &AtomicBool,
    progress: &AtomicUsize,
    requested: usize,
) -> Result<Outcome, String> {
    compute_with_workers_cached(
        path,
        expected_size,
        expected_triangles,
        plan,
        cutter,
        affine,
        cancelled,
        progress,
        requested,
        None,
        None,
    )
}

#[allow(clippy::too_many_arguments)]
fn compute_with_workers_cached(
    path: &Path,
    expected_size: u64,
    expected_triangles: u32,
    plan: &SamplingPlan,
    cutter: CutterGeometry,
    affine: Option<GeometryAffine>,
    cancelled: &AtomicBool,
    progress: &AtomicUsize,
    requested: usize,
    cache: Option<(&CamProvenance, &mut Option<CachedGrid>)>,
    phases: Option<&PhaseProgress>,
) -> Result<Outcome, String> {
    let total_start = std::time::Instant::now();
    if cancelled.load(Ordering::Relaxed) {
        return Err("Calculo cancelado".into());
    }
    if expected_triangles == 0 {
        return Err("El STL no contiene triangulos".into());
    }
    let size = fs::metadata(path)
        .map_err(|e| format!("No se puede abrir el STL: {e}"))?
        .len();
    if size != expected_size {
        return Err("El STL ha cambiado de tamano desde que se abrio".into());
    }
    if let Some(phases) = phases {
        phases.advance(1);
    }
    if let Some(step) = plan.geometry_step_mm {
        return compute_zgrid(
            path,
            expected_size,
            expected_triangles,
            plan,
            cutter,
            affine,
            cancelled,
            progress,
            step,
            total_start,
            requested,
            cache,
            phases,
        );
    }
    let engine_budget = plan.engine_budget()?;
    let limits = ContactEngineLimits {
        max_triangles: u32::MAX as usize,
        max_accounted_bytes: engine_budget,
        cache_bytes: CACHE_BYTES,
    };
    let prepare_start = std::time::Instant::now();
    let mut cache = cache;
    let cached = cache.as_mut().and_then(|(stamp, slot)| {
        let entry = slot.take()?;
        if !entry.provenance.same_target_geometry(stamp) || !stamp.source_samples_current() {
            return None;
        }
        match entry.source {
            CachedSource::Bvh(mut engine, mut report) => {
                report.memory = engine.prepare_reuse(limits).ok()?;
                Some((engine, report))
            }
            CachedSource::Grid(_) => None,
        }
    });
    let hit = cached.is_some();
    let (engine, report) = if let Some(pair) = cached {
        pair
    } else {
        match affine {
            Some(matrix) => ContactSolver::open_stl_transformed(path, limits, cancelled, matrix),
            None => ContactSolver::open_stl(path, limits, cancelled),
        }
        .map_err(|e| format!("Error preparando el motor geometrico: {e}"))?
    };
    let cache_diagnostics = format!(
        "[BVH CACHE] cache={} index_bytes={}",
        if hit { "hit" } else { "miss" },
        report.memory.index_capacity_bytes
    );
    eprintln!("{cache_diagnostics}");
    crate::diagnostics::record(&cache_diagnostics);
    if report.triangles != expected_triangles as usize {
        return Err("El numero de triangulos del STL no coincide con el modelo abierto".into());
    }
    // Engine budget: retain the single index, divide the existing cache and
    // reserve up to 2 MiB of non-payload workspace per additional worker.
    let index_bytes = report.memory.index_capacity_bytes;
    let remaining = engine_budget.saturating_sub(index_bytes);
    let memory_workers = remaining.saturating_sub(CACHE_BYTES) / (2 * 1024 * 1024);
    let row_bytes = plan
        .samples
        .saturating_mul(std::mem::size_of::<Option<[f64; 3]>>());
    // At most 16 MiB of queued row payload (or one row if it alone exceeds it).
    // This is additional to the incremental path builder, not to the BVH.
    let buffered_rows = (16 * 1024 * 1024 / row_bytes.max(1)).max(1);
    let workers = requested
        .clamp(1, 8)
        .min(plan.lines)
        .min(memory_workers.max(1))
        .min(buffered_rows)
        .max(1);
    let group_rows = (buffered_rows / workers).clamp(1, 16);
    let (mut engines, worker_memory) = engine
        .split_workers(workers, limits)
        .map_err(|e| format!("Error preparando trabajadores CAM: {e}"))?;
    let engine_diagnostics = format!(
        "[CAM BVH] workers={} rows_per_worker={} index_bytes={} cache_requested_per_worker={} engine_budget={}",
        workers,
        group_rows,
        index_bytes,
        CACHE_BYTES / workers,
        engine_budget
    );
    eprintln!("{engine_diagnostics}");
    let prepare_secs = prepare_start.elapsed().as_secs_f64();
    let contacts_start = std::time::Instant::now();
    let mut builder = ContactRasterBuilder::new(
        plan.lines,
        plan.samples,
        plan.total(),
        plan.params.pass_pattern,
    )
    .map_err(|error| format!("Error preparando trayectoria CAM: {error}"))?;
    if let Some(phases) = phases {
        phases.advance(CAM_CONTACT_PHASE);
    }
    let mut assembly_time = Duration::ZERO;
    let mut contacts = 0;
    let mut total_nodes = 0_u64;
    let mut total_candidates = 0_u64;
    let mut total_block_reads = 0_u64;
    let mut max_nodes = 0_usize;
    let mut max_candidates = 0_usize;
    let mut max_block_reads = 0_usize;
    let mut blocks_queries = 0_u64;
    let mut cached_queries = 0_u64;
    #[derive(Default)]
    struct RowStats {
        contacts: usize,
        nodes: u64,
        candidates: u64,
        block_reads: u64,
        max_nodes: usize,
        max_candidates: usize,
        max_block_reads: usize,
        blocks_queries: u64,
        cached_queries: u64,
    }
    type ContactRow = (Vec<Option<[f64; 3]>>, RowStats);
    let calculate = |engine: &mut ContactSolver, line: usize| -> Result<ContactRow, String> {
        let mut row = Vec::new();
        let mut stats = RowStats::default();
        row.try_reserve_exact(plan.samples)
            .map_err(|_| "Memoria insuficiente para una pasada CAM".to_string())?;
        for sample in 0..plan.samples {
            if cancelled.load(Ordering::Relaxed) {
                return Err("Calculo cancelado".into());
            }
            let request = plan.contact_query(line, sample, cutter);
            let [x, y] = [request.x_model, request.y_model];
            let hit = engine
                .solve(request, cancelled)
                .map_err(|e| format!("Error consultando contacto: {e}"))?;
            stats.nodes += hit.nodes_visited as u64;
            stats.candidates += hit.triangles_considered as u64;
            stats.block_reads += hit.physical_block_reads as u64;
            stats.max_nodes = stats.max_nodes.max(hit.nodes_visited);
            stats.max_candidates = stats.max_candidates.max(hit.triangles_considered);
            stats.max_block_reads = stats.max_block_reads.max(hit.physical_block_reads);
            match hit.mode {
                cam_libre_visor::cam_geometry::stl::G16AccessMode::Blocks => {
                    stats.blocks_queries += 1
                }
                cam_libre_visor::cam_geometry::stl::G16AccessMode::Cached => {
                    stats.cached_queries += 1
                }
            }
            let point = hit.tip_z_model.map(|z| [x, y, z + plan.params.offset_z_mm]);
            stats.contacts += usize::from(point.is_some());
            row.push(point);
            // Reduce atomic cache-line contention between workers.
            if (sample + 1) % 256 == 0 {
                progress.fetch_add(256, Ordering::Relaxed);
            }
        }
        progress.fetch_add(plan.samples % 256, Ordering::Relaxed);
        Ok((row, stats))
    };
    let mut append = |(row, stats): ContactRow| -> Result<(), String> {
        total_nodes += stats.nodes;
        total_candidates += stats.candidates;
        total_block_reads += stats.block_reads;
        max_nodes = max_nodes.max(stats.max_nodes);
        max_candidates = max_candidates.max(stats.max_candidates);
        max_block_reads = max_block_reads.max(stats.max_block_reads);
        blocks_queries += stats.blocks_queries;
        cached_queries += stats.cached_queries;
        contacts += stats.contacts;
        let assembly_start = std::time::Instant::now();
        builder
            .push_row(row)
            .map_err(|error| format!("Error construyendo trayectoria CAM: {error}"))?;
        assembly_time += assembly_start.elapsed();
        Ok(())
    };
    if workers == 1 {
        for line in 0..plan.lines {
            append(calculate(&mut engines[0], line)?)?;
        }
    } else {
        // Contiguous stripes retain locality inside each worker. The barrier
        // bounds buffered rows and commits stripes in original raster order.
        // Engines (and their caches) live for the complete operation.
        for base in (0..plan.lines).step_by(workers * group_rows) {
            let groups = thread::scope(|scope| -> Result<Vec<Vec<ContactRow>>, String> {
                let mut handles = Vec::with_capacity(workers);
                let mut error = None;
                for (i, engine) in engines.iter_mut().enumerate() {
                    let start = base + i * group_rows;
                    if start >= plan.lines {
                        break;
                    }
                    let end = (start + group_rows).min(plan.lines);
                    let calculate = &calculate;
                    match thread::Builder::new().spawn_scoped(
                        scope,
                        move || -> Result<Vec<ContactRow>, String> {
                            let mut rows = Vec::with_capacity(end - start);
                            for line in start..end {
                                rows.push(calculate(engine, line)?);
                            }
                            Ok(rows)
                        },
                    ) {
                        Ok(handle) => handles.push(handle),
                        Err(e) => {
                            error = Some(format!("No se pudo iniciar trabajador CAM: {e}"));
                            break;
                        }
                    }
                }
                // Join every worker, including after an error; no partial raster
                // is published. Joining in spawn order preserves pass numbering.
                let mut groups = Vec::with_capacity(handles.len());
                for handle in handles {
                    match handle.join() {
                        Ok(Ok(rows)) => groups.push(rows),
                        Ok(Err(e)) => {
                            if error.is_none() {
                                error = Some(e);
                            }
                        }
                        Err(_) => {
                            if error.is_none() {
                                error = Some("Trabajador CAM termino inesperadamente".into());
                            }
                        }
                    }
                }
                match error {
                    Some(e) => Err(e),
                    None => Ok(groups),
                }
            })?;
            if cancelled.load(Ordering::Relaxed) {
                return Err("Calculo cancelado".into());
            }
            for group in groups {
                for row in group {
                    append(row)?;
                }
            }
        }
    }
    if cancelled.load(Ordering::Relaxed) {
        return Err("Calculo cancelado".into());
    }
    if fs::metadata(path)
        .map_err(|e| format!("No se pudo verificar el STL: {e}"))?
        .len()
        != expected_size
    {
        return Err("El archivo STL cambio durante el calculo".into());
    }
    let contacts_secs = contacts_start
        .elapsed()
        .saturating_sub(assembly_time)
        .as_secs_f64();
    if let Some(phases) = phases {
        phases.advance(3);
    }
    let trajectory_start = std::time::Instant::now();
    let toolpath = builder
        .finish()
        .map_err(|error| format!("Error construyendo trayectoria CAM: {error}"))?;
    // El ensamblado incremental conserva los huecos y el orden de las pasadas.
    debug_assert_eq!(contacts, toolpath.contact_points);
    // Solo previsualizacion; ningun G0 real ni certificacion de colision.
    let trajectory_secs = (assembly_time + trajectory_start.elapsed()).as_secs_f64();
    if let Some((stamp, slot)) = cache {
        let mut engine = engines.pop().ok_or("Falta trabajador BVH")?;
        drop(engines);
        engine.release_read_cache();
        *slot = Some(CachedGrid {
            provenance: stamp.clone(),
            source: CachedSource::Bvh(engine, report),
        });
    } else {
        drop(engines);
    }
    if cancelled.load(Ordering::Relaxed) {
        return Err("Calculo cancelado".into());
    }
    let (mut outcome, planning_secs, validation_secs) =
        finish_contact_path(toolpath, plan, phases, cancelled)?;
    let total_secs = total_start.elapsed().as_secs_f64();
    let n = plan.total().max(1) as f64;
    let contact_diagnostics = format!(
        "[CAM CONTACT] cutter={cutter:?} nodes_index={} memory={:?}\n[CAM CONTACT] nodes_total={} nodes_mean={:.1} nodes_max={} candidates_total={} candidates_mean={:.1} candidates_max={}\n[CAM CONTACT] block_reads_total={} block_reads_mean={:.1} block_reads_max={} mode_blocks={} mode_cached={}",
        report.nodes,
        worker_memory,
        total_nodes,
        total_nodes as f64 / n,
        max_nodes,
        total_candidates,
        total_candidates as f64 / n,
        max_candidates,
        total_block_reads,
        total_block_reads as f64 / n,
        max_block_reads,
        blocks_queries,
        cached_queries,
    );
    eprintln!("{contact_diagnostics}");
    let calculation_report = CamCalculationReport::new(
        plan,
        expected_triangles,
        cutter,
        workers,
        contacts,
        CamTimings {
            prepare: prepare_secs,
            contacts: contacts_secs,
            trajectory: trajectory_secs,
            planning: planning_secs,
            validation: validation_secs,
            total: total_secs,
        },
        format!("{cache_diagnostics}\n{engine_diagnostics}\n{contact_diagnostics}"),
    )?;
    eprintln!("{}", calculation_report.perf_text());
    outcome.calculation_report = Some(calculation_report);
    Ok(outcome)
}

fn ensure_geometry_supported(
    params: Parameters,
    geometry_step_mm: Option<f64>,
    tool: &ResolvedCutter,
) -> Result<(), String> {
    params.validate()?;
    crate::options::validate_geometry_step(geometry_step_mm)?;
    tool.ensure_supported()?;
    cam_libre_visor::cam_geometry::tool_profile::CutterProfile::new(
        tool.cutter,
        params.allowance_mm,
    )
    .map(|_| ())
}

// Common planning/validation for both contact engines. Neither engine certifies collisions.
fn finish_contact_path(
    toolpath: Toolpath,
    plan: &SamplingPlan,
    phases: Option<&PhaseProgress>,
    cancelled: &AtomicBool,
) -> Result<(Outcome, f64, f64), String> {
    let contacts = toolpath.contact_points;
    let planning_start = std::time::Instant::now();
    let linked = PlannedToolpath::from_toolpath(
        &toolpath,
        plan.reference_z,
        plan.params.approach_mm,
        plan.clearance_mm,
    )
    .map_err(|e| format!("Error planificando movimientos propuestos: {e}"))?;
    // La validacion es inmutable y trabaja con la secuencia final de movimientos.
    let planning_secs = planning_start.elapsed().as_secs_f64();
    if cancelled.load(Ordering::Relaxed) {
        return Err("Calculo cancelado".into());
    }
    if let Some(phases) = phases {
        phases.advance(4);
    }
    let validation_start = std::time::Instant::now();
    let validation = validate_planned_toolpath(&linked);
    let conditions = plan.params.cutting_conditions();
    // La misma trayectoria validada y sus datos F/S forman la vista CAM comun.
    // La vista NO cambia ni recalcula movimientos; la salida sigue en mm/modelo.
    CamOperationView::new(&linked, &validation, conditions)
        .map_err(|e| format!("Condiciones CAM invalidas: {e}"))?;
    let validation_secs = validation_start.elapsed().as_secs_f64();
    Ok((
        Outcome {
            result_id: 0,
            calculation_report: None,
            toolpath,
            linked,
            validation,
            conditions,
            contacts,
            lines_count: plan.lines,
            samples_per_line: plan.samples,
        },
        planning_secs,
        validation_secs,
    ))
}

#[allow(clippy::too_many_arguments)]
fn compute_zgrid(
    path: &Path,
    expected_size: u64,
    expected_triangles: u32,
    plan: &SamplingPlan,
    cutter: CutterGeometry,
    affine: Option<GeometryAffine>,
    cancelled: &AtomicBool,
    progress: &AtomicUsize,
    step: f64,
    total_start: std::time::Instant,
    requested: usize,
    mut cache: Option<(&CamProvenance, &mut Option<CachedGrid>)>,
    phases: Option<&PhaseProgress>,
) -> Result<Outcome, String> {
    plan.params.validate()?;
    crate::options::validate_geometry_step(Some(step))?;
    if plan.geometry_step_mm != Some(step) {
        return Err("Configuracion Z-grid no soportada".into());
    }
    if cancelled.load(Ordering::Relaxed) {
        return Err("Calculo cancelado".into());
    }
    let prepare_start = std::time::Instant::now();
    let engine_budget = plan.engine_budget()?;
    let b = plan.model_bounds;
    let grid_estimate =
        Grid::required_indexed_bytes([b.min[0], b.min[1]], [b.max[0], b.max[1]], step)?;
    let workspace = plan.zgrid_workspace_bytes()?;
    if let Some((stamp, slot)) = cache.as_mut() {
        if slot.as_ref().is_some_and(|entry| {
            !entry.provenance.same_target_geometry(stamp)
                || match &entry.source {
                    CachedSource::Grid(source) => {
                        source.grid().bytes() > grid_estimate || source.check_source().is_err()
                    }
                    CachedSource::Bvh(..) => true,
                }
        }) {
            **slot = None;
        }
    }
    let bank_budget = engine_budget
        .checked_sub(grid_estimate)
        .and_then(|b| b.checked_sub(workspace))
        .ok_or("Presupuesto Z-grid insuficiente para la rejilla")?;
    let bank = PhaseBank::with_allowance(cutter, step, bank_budget, plan.params.allowance_mm)?;
    // Un mismo presupuesto para matrices, rejilla y buffers de origen.
    let grid_budget = engine_budget
        .checked_sub(bank.bytes())
        .and_then(|b| b.checked_sub(workspace))
        .ok_or("Presupuesto Z-grid excedido")?;
    let cached = cache.as_mut().and_then(|(stamp, slot)| {
        let entry = slot.take()?;
        if !entry.provenance.same_target_geometry(stamp) || !stamp.source_samples_current() {
            return None;
        }
        match entry.source {
            CachedSource::Grid(source)
                if source.grid().bytes() <= grid_budget && source.check_source().is_ok() =>
            {
                Some(source)
            }
            _ => None,
        }
    });
    let hit = cached.is_some();
    let source = if let Some(entry) = cached {
        entry
    } else if requested <= 1 {
        GridSource::open(path, step, grid_budget, affine, cancelled)?
    } else {
        GridSource::open_with_workers(path, step, grid_budget, affine, cancelled, requested)?
    };
    let cache_diagnostics = format!(
        "[ZGRID CACHE] cache={} grid_bytes={}",
        if hit { "hit" } else { "miss" },
        source.grid().bytes()
    );
    eprintln!("{cache_diagnostics}");
    crate::diagnostics::record(&cache_diagnostics);
    if source.source_len() != expected_size || source.triangles() != expected_triangles as usize {
        return Err("El STL no coincide con el modelo abierto".into());
    }
    let grid = source.grid();
    let row_bytes = plan
        .samples
        .saturating_mul(std::mem::size_of::<Option<[f64; 3]>>());
    let buffered_rows = (16 * MIB / row_bytes.max(1)).max(1);
    let workers = requested
        .clamp(1, 8)
        .min(plan.lines)
        .min(buffered_rows)
        .max(1);
    let group_rows = (buffered_rows / workers).clamp(1, 16);
    let engine_diagnostics = format!(
        "[CAM ZGRID] step_mm={step} workers={workers} rows_per_worker={group_rows} grid_bytes={} hierarchy_bytes={} phase_bytes={} workspace_bytes={workspace} dimensions={:?}",
        grid.bytes(),
        grid.hierarchy_bytes(),
        bank.bytes(),
        grid.dimensions()
    );
    eprintln!("{engine_diagnostics}");
    let prepare_secs = prepare_start.elapsed().as_secs_f64();
    let contacts_start = std::time::Instant::now();
    let mut builder = ContactRasterBuilder::new(
        plan.lines,
        plan.samples,
        plan.total(),
        plan.params.pass_pattern,
    )
    .map_err(|e| format!("Error preparando trayectoria CAM: {e}"))?;
    if let Some(phases) = phases {
        phases.advance(CAM_CONTACT_PHASE);
    }
    let mut assembly_time = Duration::ZERO;
    let mut contacts = 0usize;
    let mut grid_stats = GridContactStats::default();
    type ContactRow = (Vec<Option<[f64; 3]>>, GridContactStats, usize);
    // Only immutable references to the grid and bank are shared by workers.
    let calculate = |line: usize| -> Result<ContactRow, String> {
        let mut row = Vec::new();
        let mut row_stats = GridContactStats::default();
        let mut hits = 0usize;
        row.try_reserve_exact(plan.samples)
            .map_err(|_| "Memoria insuficiente para una pasada CAM".to_string())?;
        for sample in 0..plan.samples {
            if cancelled.load(Ordering::Relaxed) {
                return Err("Calculo cancelado".into());
            }
            let [x, y] = plan.xy(line, sample);
            let (height, stats) = grid.query_with_stats(&bank, x, y)?;
            row_stats.accumulate(stats);
            let hit = height.map(|z| [x, y, z + plan.params.offset_z_mm]);
            hits += usize::from(hit.is_some());
            row.push(hit);
            if (sample + 1) % 256 == 0 {
                progress.fetch_add(256, Ordering::Relaxed);
            }
        }
        progress.fetch_add(plan.samples % 256, Ordering::Relaxed);
        Ok((row, row_stats, hits))
    };
    let mut append = |(row, stats, hits): ContactRow| -> Result<(), String> {
        grid_stats.accumulate(stats);
        contacts += hits;
        let t = std::time::Instant::now();
        builder
            .push_row(row)
            .map_err(|e| format!("Error construyendo trayectoria CAM: {e}"))?;
        assembly_time += t.elapsed();
        Ok(())
    };
    if workers == 1 {
        for line in 0..plan.lines {
            append(calculate(line)?)?;
        }
    } else {
        // Same bounded contiguous stripes and ordered join as the BVH path.
        for base in (0..plan.lines).step_by(workers * group_rows) {
            let groups = thread::scope(|scope| -> Result<Vec<Vec<ContactRow>>, String> {
                let mut handles = Vec::with_capacity(workers);
                let mut error = None;
                for i in 0..workers {
                    let start = base + i * group_rows;
                    if start >= plan.lines {
                        break;
                    }
                    let end = (start + group_rows).min(plan.lines);
                    let calculate = &calculate;
                    match thread::Builder::new().stack_size(2 * MIB).spawn_scoped(
                        scope,
                        move || -> Result<Vec<ContactRow>, String> {
                            let mut rows = Vec::with_capacity(end - start);
                            for line in start..end {
                                rows.push(calculate(line)?);
                            }
                            Ok(rows)
                        },
                    ) {
                        Ok(handle) => handles.push(handle),
                        Err(e) => {
                            error = Some(format!("No se pudo iniciar trabajador CAM: {e}"));
                            break;
                        }
                    }
                }
                let mut groups = Vec::with_capacity(handles.len());
                for handle in handles {
                    match handle.join() {
                        Ok(Ok(rows)) => groups.push(rows),
                        Ok(Err(e)) => {
                            if error.is_none() {
                                error = Some(e);
                            }
                        }
                        Err(_) => {
                            if error.is_none() {
                                error = Some("Trabajador CAM termino inesperadamente".into());
                            }
                        }
                    }
                }
                match error {
                    Some(e) => Err(e),
                    None => Ok(groups),
                }
            })?;
            if cancelled.load(Ordering::Relaxed) {
                return Err("Calculo cancelado".into());
            }
            for group in groups {
                for row in group {
                    append(row)?;
                }
            }
        }
    }
    if cancelled.load(Ordering::Relaxed) {
        return Err("Calculo cancelado".into());
    }
    source.check_source()?;
    let contacts_secs = contacts_start
        .elapsed()
        .saturating_sub(assembly_time)
        .as_secs_f64();
    if let Some(phases) = phases {
        phases.advance(3);
    }
    let trajectory_start = std::time::Instant::now();
    let toolpath = builder
        .finish()
        .map_err(|e| format!("Error construyendo trayectoria CAM: {e}"))?;
    debug_assert_eq!(contacts, toolpath.contact_points);
    let trajectory_secs = (assembly_time + trajectory_start.elapsed()).as_secs_f64();
    let contact_diagnostics = format!(
        "[CAM ZGRID CONTACT] blocks_tested={} taps_tested={} exhaustive_taps={} taps_mean={:.1}",
        grid_stats.blocks_tested,
        grid_stats.taps_tested,
        grid_stats.exhaustive_taps,
        grid_stats.taps_tested as f64 / plan.total() as f64
    );
    eprintln!("{contact_diagnostics}");
    let preparation = if hit {
        cache_diagnostics
    } else {
        format!("{cache_diagnostics}\n{}", source.preparation_diagnostics())
    };
    let diagnostics = format!("{preparation}\n{engine_diagnostics}\n{contact_diagnostics}");
    drop(bank);
    if let Some((stamp, slot)) = cache {
        *slot = Some(CachedGrid {
            provenance: stamp.clone(),
            source: CachedSource::Grid(source),
        });
    } else {
        drop(source);
    }
    if cancelled.load(Ordering::Relaxed) {
        return Err("Calculo cancelado".into());
    }
    let (mut outcome, planning_secs, validation_secs) =
        finish_contact_path(toolpath, plan, phases, cancelled)?;
    if cancelled.load(Ordering::Relaxed) {
        return Err("Calculo cancelado".into());
    }
    let calculation_report = CamCalculationReport::new(
        plan,
        expected_triangles,
        cutter,
        workers,
        contacts,
        CamTimings {
            prepare: prepare_secs,
            contacts: contacts_secs,
            trajectory: trajectory_secs,
            planning: planning_secs,
            validation: validation_secs,
            total: total_start.elapsed().as_secs_f64(),
        },
        diagnostics,
    )?;
    eprintln!("{}", calculation_report.perf_text());
    outcome.calculation_report = Some(calculation_report);
    Ok(outcome)
}

/// UI transitoria de operaciones: los parametros residen en Project,
/// los resultados y los hilos viven solamente en memoria.
// Estado del editor: pertenece a la interfaz y no al formato .lagucam.
// Columnas compartidas para el editor de operaciones (egui 0.37).
// La medida de la etiqueta no depende del texto de la fila.
fn operation_editor_label(ui: &mut egui::Ui, label: &str) {
    ui.allocate_ui_with_layout(
        egui::vec2(210.0, 24.0),
        egui::Layout::left_to_right(egui::Align::Center),
        |ui| {
            ui.label(label);
        },
    );
}

fn operation_editor_grid(ui: &mut egui::Ui, id: &'static str, rows: impl FnOnce(&mut egui::Ui)) {
    egui::Grid::new(id)
        .num_columns(3)
        .spacing([10.0, 8.0])
        .show(ui, rows);
}
#[derive(Clone, Copy, Default, PartialEq, Eq)]
enum OperationEditorTab {
    #[default]
    General,
    Estrategia,
    Area,
    Condiciones,
    Movimientos,
}

#[derive(Clone)]
struct OperationEditorDraft {
    name: String,
    kind: OperationKind,
    tool_id: Option<String>,
    tool_number: Option<u32>,
}

impl OperationEditorDraft {
    fn from_operation(op: &crate::project::operations::Operation) -> Self {
        let mut kind = op.kind.clone();
        if let OperationKind::ParallelTest(ref mut p) = kind {
            p.cutting_feed_mm_min.get_or_insert(1000.0);
            p.spindle_rpm.get_or_insert(5000.0);
        }
        Self {
            name: op.name.clone(),
            kind,
            tool_id: op.tool_id.clone(),
            tool_number: op.tool_number,
        }
    }

    fn validate(&self) -> Result<(), String> {
        if self.name.trim().is_empty() || self.name.len() > 4096 {
            return Err("Escribe un nombre valido para la operacion".into());
        }
        if let OperationKind::ParallelTest(p) = &self.kind {
            p.validate()?;
        }
        if !crate::project::operations::nc_tool_number_valid(self.tool_number) {
            return Err("Numero CNC invalido (admitido T1..T9999)".into());
        }
        Ok(())
    }
}

#[derive(Default)]
pub struct TestParallelPanel {
    grid_cache: Option<CachedGrid>,
    geometry_step_mm: Option<f64>,
    memory: crate::options::MemorySettings,
    editing: Option<usize>,
    editor_draft: Option<OperationEditorDraft>,
    editor_tab: OperationEditorTab,
    editor_error: String,
    confirm_delete_operation: bool,
    active_job: Option<(usize, Job)>,
    cancelling: bool,
    results: HashMap<usize, Arc<Outcome>>,
    result_provenances: HashMap<usize, CamProvenance>,
    message: String,
    last_reports: Vec<NamedCamReport>,
    report_group_pending: bool,
    operation_report: Option<NamedCamReport>,
    report_open: bool,
    report_copied: bool,
}

impl TestParallelPanel {
    /// Las preferencias de memoria no modifican la geometria de un resultado.
    pub(crate) fn set_memory(&mut self, memory: crate::options::MemorySettings) {
        if self.memory != memory {
            self.grid_cache = None;
        }
        self.memory = memory;
    }

    /// Actualiza las preferencias efectivas y descarta resultados de otra geometria.
    pub fn set_geometry(
        &mut self,
        step: Option<f64>,
        project: &mut Project,
        library: &ToolLibrary,
    ) -> bool {
        if self.geometry_step_mm == step {
            return false;
        }
        self.grid_cache = None;
        self.geometry_step_mm = step;
        self.sync_tools(project, library);
        true
    }

    /// Solo resultados con corte y validez estructural; la firma de herramienta
    /// y la procedencia CAM se invalidan por los sincronizadores existentes.
    pub(crate) fn nc_snapshot(&self, project: &Project, scope: crate::nc_job::Scope) -> Self {
        let mut snapshot = Self::default();
        for (index, op) in project.operations.items.iter().enumerate() {
            if !scope.includes(index, op.active) {
                continue;
            }
            if let Some(result) = self.results.get(&index) {
                snapshot.results.insert(index, Arc::clone(result));
            }
            if let Some(stamp) = self.result_provenances.get(&index) {
                snapshot.result_provenances.insert(index, stamp.clone());
            }
        }
        snapshot
    }

    pub fn nc_result(&self, index: usize) -> Option<(&PlannedToolpath, CuttingConditions)> {
        let outcome = self.results.get(&index)?;
        if !outcome.validation.is_structurally_valid() || outcome.validation.cutting_moves == 0 {
            return None;
        }
        Some((&outcome.linked, outcome.conditions))
    }
    pub(crate) fn nc_result_id(&self, index: usize) -> Option<u64> {
        self.nc_result(index)?;
        let id = self.results.get(&index)?.result_id;
        (id != 0).then_some(id)
    }
    /// Identidad exacta de la herramienta del calculo vigente.
    pub fn nc_tool_signature(&self, index: usize) -> Option<ToolSignature> {
        self.nc_result(index)?;
        Some(
            self.result_provenances
                .get(&index)?
                .tool_signature()
                .clone(),
        )
    }

    pub fn open_editor(&mut self, index: usize, project: &Project) {
        if let Some(op) = project.operations.items.get(index) {
            // Solo un editor: al editar otra operacion se descarta el borrador anterior.
            self.editing = Some(index);
            self.editor_draft = Some(OperationEditorDraft::from_operation(op));
            self.editor_tab = OperationEditorTab::General;
            self.editor_error.clear();
            self.confirm_delete_operation = false;
        }
    }

    /// El resultado no es parte del proyecto: al borrar una operacion hay
    /// que olvidar su vista previa y desplazar los indices de las posteriores.
    /// Cualquier calculo en curso se cancela para evitar asociar su resultado
    /// a otra operacion despues del cambio de indices.
    /// Cambia solo las claves de los resultados por indice, sin recalcular CAM.
    /// Un trabajo en curso mantiene su operacion despues de la reordenacion.
    pub fn operation_moved(&mut self, from: usize, to: usize) {
        use crate::project::operations::remap_index_after_move as remap;
        if from == to {
            return;
        }
        self.results = std::mem::take(&mut self.results)
            .into_iter()
            .map(|(index, result)| (remap(index, from, to), result))
            .collect();
        self.result_provenances = std::mem::take(&mut self.result_provenances)
            .into_iter()
            .map(|(index, stamp)| (remap(index, from, to), stamp))
            .collect();
        self.editing = self.editing.map(|index| remap(index, from, to));
        if let Some((index, _)) = self.active_job.as_mut() {
            *index = remap(*index, from, to);
        }
    }

    pub fn is_calculating(&self, index: usize) -> bool {
        self.active_job.as_ref().is_some_and(|(i, _)| *i == index)
    }

    pub fn calculation_running(&self) -> bool {
        self.active_job.is_some()
    }

    /// Progreso real del trabajo activo, independiente del editor.
    pub fn calculation_progress(&self) -> Option<(usize, usize, bool)> {
        self.active_job.as_ref().map(|(_, job)| {
            (
                job.progress.load(Ordering::Relaxed),
                job.total,
                self.cancelling,
            )
        })
    }

    pub(crate) fn calculation_phases(&self) -> Option<PhaseSnapshot> {
        self.active_job
            .as_ref()
            .map(|(_, job)| job.phases.snapshot())
    }

    pub(crate) fn contact_phase_active(&self, snapshot: &PhaseSnapshot) -> bool {
        snapshot.active_index() == Some(CAM_CONTACT_PHASE)
    }

    /// Estimate from observed contact progress, never from total job elapsed time.
    pub fn calculation_eta_seconds(&self) -> Option<u64> {
        let (_, job) = self.active_job.as_ref()?;
        let done = job.progress.load(Ordering::Relaxed);
        if done == 0 || done >= job.total || self.cancelling {
            return None;
        }
        let now = std::time::Instant::now();
        let mut sample = job.eta_sample.lock().ok()?;
        let Some((previous, count, rate)) = *sample else {
            *sample = Some((now, done, 0.0));
            return None;
        };
        let dt = now.duration_since(previous).as_secs_f64();
        let mut speed = rate;
        if dt >= 1.0 {
            let measured = done.saturating_sub(count) as f64 / dt;
            speed = if rate > 0.0 {
                0.65 * rate + 0.35 * measured
            } else {
                measured
            };
            *sample = Some((now, done, speed));
        }
        if speed <= 0.0 || !speed.is_finite() {
            return None;
        }
        Some(((job.total - done) as f64 / speed).ceil() as u64)
    }

    pub fn calculation_message(&self) -> &str {
        &self.message
    }

    /// Detiene el trabajo actual sin borrar resultados validos anteriores.
    pub fn cancel_current_calculation(&mut self) {
        if let Some((_, job)) = &self.active_job {
            job.cancel.store(true, Ordering::Relaxed);
            self.cancelling = true;
        }
    }

    /// Reutilizado por el editor y por las acciones directas del arbol.
    pub fn calculate_operation(
        &mut self,
        index: usize,
        project: &mut Project,
        stl_path: Option<&Path>,
        tool_library: &ToolLibrary,
        ctx: &egui::Context,
    ) -> Result<(), String> {
        if self.active_job.is_some() {
            return Err("Ya hay un calculo CAM en curso".into());
        }
        let operation = project
            .operations
            .items
            .get(index)
            .ok_or("La operacion ya no existe")?;
        let params = match &operation.kind {
            OperationKind::ParallelTest(params) => *params,
            OperationKind::Placeholder => return Err("Selecciona primero una estrategia".into()),
        };
        params.validate()?;
        let model = project
            .model
            .as_ref()
            .ok_or("No hay un modelo STL cargado")?;
        let path = stl_path.ok_or("No hay un STL de origen disponible")?;
        let tool = resolve_cutter(tool_library, operation.tool_id.as_deref(), 1.0)?;
        ensure_geometry_supported(params, self.geometry_step_mm, &tool)?;
        let provenance = CamProvenance::capture(
            project,
            index,
            path,
            tool.signature.clone(),
            self.geometry_step_mm,
        )?;
        let affine = if project.model_transform.is_identity() {
            None
        } else {
            Some(project.model_transform.affine(&model.raw_bounds)?)
        };
        if self
            .grid_cache
            .as_ref()
            .is_some_and(|entry| !entry.provenance.same_target_geometry(&provenance))
        {
            self.grid_cache = None;
        }
        let mut effective = params;
        effective.diameter = tool.diameter_model();
        let plan = SamplingPlan::for_project(model.bounds, effective, project.clearance_mm)?
            .with_geometry(self.geometry_step_mm)?
            .with_stock(project.stock.as_ref())?
            .with_memory_budget(self.memory.budget_bytes()?, model.triangles)?;
        eprintln!("{}", plan.memory_log(model.triangles)?);
        let job = Job::start(
            path.to_path_buf(),
            model.size_bytes,
            model.triangles,
            plan,
            tool,
            provenance,
            affine,
            ctx.clone(),
            self.grid_cache.take(),
        )?;
        self.active_job = Some((index, job));
        self.cancelling = false;
        self.results.remove(&index);
        self.result_provenances.remove(&index);
        self.message = "Preparando motor y calculando...".into();
        if let Some(operation) = project.operations.items.get_mut(index) {
            operation.status = OperationStatus::NotCalculated;
        }
        ctx.request_repaint();
        Ok(())
    }

    pub fn operation_deleted(&mut self, deleted: usize) {
        self.active_job = None;
        self.cancelling = false;
        self.results = std::mem::take(&mut self.results)
            .into_iter()
            .filter_map(|(index, result)| index_after_delete(index, deleted).map(|i| (i, result)))
            .collect();
        self.result_provenances = std::mem::take(&mut self.result_provenances)
            .into_iter()
            .filter_map(|(index, provenance)| {
                index_after_delete(index, deleted).map(|i| (i, provenance))
            })
            .collect();
        let previous_editor = self.editing;
        self.editing = self
            .editing
            .and_then(|index| index_after_delete(index, deleted));
        if previous_editor != self.editing {
            // Cerrar el editor si la operacion borrada estaba abierta; si
            // era una anterior, conservar el borrador de la que sigue abierta.
            if self.editing.is_none() {
                self.editor_draft = None;
                self.editor_error.clear();
            }
        }
        self.message = "Operación eliminada del proyecto".into();
    }

    pub fn clear_source(&mut self) {
        self.grid_cache = None;
        // Drop del Job solicita cancelacion; el receptor se descarta.
        self.active_job = None;
        self.cancelling = false;
        self.results.clear();
        self.result_provenances.clear();
        self.last_reports.clear();
        self.report_group_pending = false;
        self.operation_report = None;
        self.report_open = false;
        self.report_copied = false;
        self.editing = None;
        self.editor_draft = None;
        self.editor_tab = OperationEditorTab::General;
        self.editor_error.clear();
        self.confirm_delete_operation = false;
        self.message.clear();
    }

    /// Contrasta cada resultado (y el trabajo en curso) con sus entradas reales.
    /// Los calculos sin procedencia nunca se conservan como vigentes.
    pub fn sync_tools(&mut self, project: &mut Project, library: &ToolLibrary) {
        let _span = crate::diagnostics::Span::slow("UI sincronizar resultados CAM");
        if self.grid_cache.as_ref().is_some_and(|entry| {
            !entry
                .provenance
                .target_geometry_current(project, self.geometry_step_mm)
        }) {
            self.grid_cache = None;
        }
        let stale: Vec<usize> = self
            .results
            .keys()
            .copied()
            .filter(|&i| {
                self.result_provenances.get(&i).is_none_or(|stamp| {
                    !stamp.is_current(project, i, library, self.geometry_step_mm)
                })
            })
            .collect();
        let cancel_running = self.active_job.as_ref().is_some_and(|(i, job)| {
            !job.provenance
                .is_current(project, *i, library, self.geometry_step_mm)
        });
        let had_stale = !stale.is_empty();
        for index in stale {
            self.results.remove(&index);
            self.result_provenances.remove(&index);
            if let Some(op) = project.operations.items.get_mut(index) {
                op.status = OperationStatus::NotCalculated;
            }
        }
        if cancel_running {
            let (index, _) = self.active_job.take().expect("Trabajo activo invalidado");
            self.cancelling = false;
            self.results.remove(&index);
            self.result_provenances.remove(&index);
            if let Some(op) = project.operations.items.get_mut(index) {
                op.status = OperationStatus::NotCalculated;
            }
        }
        if had_stale || cancel_running {
            self.message =
                "Cambio de geometria, STL, bruto, fresa o estrategia: CAM invalidado".into();
        }
    }

    /// Una nueva peticion CAM inicia un grupo, pero conserva el ultimo informe
    /// hasta que haya un resultado nuevo. No depende de la ventana modal.
    pub fn begin_report_group(&mut self) {
        self.report_group_pending = true;
        self.operation_report = None;
        self.report_open = false;
    }

    pub fn poll(&mut self, ctx: &egui::Context, project: &mut Project, show_report: bool) {
        let completed = self.active_job.as_ref().and_then(|(_, job)| job.poll());
        if let Some(result) = completed {
            let _span = crate::diagnostics::Span::event("UI recibir y publicar CAM");
            let (index, job) = self.active_job.take().expect("Existe trabajo terminado");
            let was_cancelling = std::mem::take(&mut self.cancelling);
            if was_cancelling {
                self.results.remove(&index);
                if let Some(op) = project.operations.items.get_mut(index) {
                    op.status = OperationStatus::NotCalculated;
                }
                self.message = "Calculo cancelado.".into();
                return;
            }
            match result {
                Ok(mut outcome) => {
                    let source_current = {
                        let _span = crate::diagnostics::Span::event("UI comprobar procedencia STL");
                        job.provenance.source_samples_current()
                    };
                    if !source_current {
                        self.results.remove(&index);
                        self.result_provenances.remove(&index);
                        if let Some(op) = project.operations.items.get_mut(index) {
                            op.status = OperationStatus::NotCalculated;
                        }
                        self.message =
                            "El STL cambio durante el calculo: resultado descartado".into();
                        return;
                    }
                    if job
                        .provenance
                        .target_geometry_current(project, self.geometry_step_mm)
                    {
                        self.grid_cache = job.grid_cache.lock().expect("Cache CAM").take();
                    }
                    let status = validation_operation_status(&outcome.validation);
                    let first_issue = outcome
                        .validation
                        .issues
                        .first()
                        .map(|issue| format!(" Detalle: {}", issue.detail))
                        .unwrap_or_default();
                    self.message = format!(
                        "{} pasadas, {} puntos por pasada, {} contactos. {}. Aproximacion Z={:.3}, despeje Z={:.3}. Validacion: {}.{}",
                        outcome.lines_count,
                        outcome.samples_per_line,
                        outcome.contacts,
                        outcome.toolpath.pattern.label(),
                        outcome.linked.approach_z,
                        outcome.linked.clearance_z,
                        validation_label(&outcome.validation),
                        first_issue,
                    );
                    if let Some(report) = outcome.calculation_report.as_ref().cloned() {
                        if self.report_group_pending {
                            self.last_reports.clear();
                            self.report_group_pending = false;
                        }
                        let operation = project.operations.items.get(index).map_or_else(
                            || format!("Operación {}", index + 1),
                            |op| op.name.clone(),
                        );
                        self.last_reports.push(NamedCamReport {
                            operation,
                            validation: format!(
                                "{}{}",
                                validation_label(&outcome.validation),
                                first_issue
                            ),
                            report,
                        });
                        self.operation_report = None;
                        self.report_open = show_report;
                        self.report_copied = false;
                    }
                    static NEXT_PATH_ID: std::sync::atomic::AtomicU64 =
                        std::sync::atomic::AtomicU64::new(1);
                    outcome.result_id = NEXT_PATH_ID.fetch_add(1, Ordering::Relaxed);
                    self.results.insert(index, Arc::new(outcome));
                    self.result_provenances
                        .insert(index, job.provenance.clone());
                    if let Some(op) = project.operations.items.get_mut(index) {
                        op.status = status;
                    }
                }
                Err(error) => {
                    self.results.remove(&index);
                    self.result_provenances.remove(&index);
                    if let Some(op) = project.operations.items.get_mut(index) {
                        op.status = OperationStatus::Error;
                    }
                    self.message = format!("ERROR: {error}");
                }
            }
        } else if self.active_job.is_some() {
            ctx.request_repaint_after(Duration::from_millis(150));
        }
    }

    pub fn has_calculation_report(&self) -> bool {
        !self.last_reports.is_empty() && self.active_job.is_none()
    }

    pub fn open_calculation_report(&mut self) {
        if self.has_calculation_report() {
            self.operation_report = None;
            self.report_open = true;
            self.report_copied = false;
        }
    }

    pub fn open_operation_report(&mut self, index: usize, project: &Project) -> Result<(), String> {
        if self.active_job.is_some() {
            return Err("Espera a que termine el calculo CAM".into());
        }
        let operation = project
            .operations
            .items
            .get(index)
            .ok_or("Operacion inexistente")?;
        let outcome = self
            .results
            .get(&index)
            .ok_or("No hay resumen vigente para esta operacion")?;
        let report = outcome
            .calculation_report
            .as_ref()
            .cloned()
            .ok_or("No hay resumen para esta operacion")?;
        let first_issue = outcome
            .validation
            .issues
            .first()
            .map(|issue| format!(" Detalle: {}", issue.detail))
            .unwrap_or_default();
        self.operation_report = Some(NamedCamReport {
            operation: operation.name.clone(),
            validation: format!("{}{}", validation_label(&outcome.validation), first_issue),
            report,
        });
        self.report_open = true;
        self.report_copied = false;
        Ok(())
    }

    pub fn show_calculation_report(&mut self, ctx: &egui::Context) {
        if !self.report_open || self.active_job.is_some() {
            return;
        }
        let entries = self
            .operation_report
            .as_ref()
            .map(std::slice::from_ref)
            .unwrap_or(self.last_reports.as_slice());
        if entries.is_empty() {
            return;
        }
        let mut copied = self.report_copied;
        let modal =
            egui::Modal::new(egui::Id::unique("lagucam_cam_calculation_report")).show(ctx, |ui| {
                ui.set_width(460.0);
                let mut close = false;
                ui.horizontal(|ui| {
                    ui.heading("Resumen de cálculo CAM");
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        close =
                            crate::icons::button(ui, crate::icons::CLOSE, true, "Cerrar").clicked();
                    });
                });
                ui.separator();
                egui::ScrollArea::vertical()
                    .max_height(420.0)
                    .show(ui, |ui| {
                        for (i, entry) in entries.iter().enumerate() {
                            ui.push_id(i, |ui| {
                                let r = &entry.report;
                                let t = &r.timings;
                                ui.strong(entry.operation.as_str());
                                ui.heading(format!("{:.2} s", t.total));
                                let resolution = r.geometry_step_mm.map_or_else(
                                    || "Continua (STL)".to_owned(),
                                    |v| format!("{v} mm"),
                                );
                                egui::Grid::new("cam_report_summary")
                                    .num_columns(2)
                                    .striped(true)
                                    .show(ui, |ui| {
                                        for (label, value) in [
                                            ("Motor", r.engine().to_owned()),
                                            ("Trabajadores", r.workers.to_string()),
                                            ("Resolución geométrica", resolution),
                                            ("Herramienta", r.tool_label()),
                                            (
                                                "Sobrematerial",
                                                format!("{} mm", r.params.allowance_mm),
                                            ),
                                            (
                                                "Paso transversal / longitudinal",
                                                format!(
                                                    "{} / {} mm",
                                                    r.params.stepover, r.params.longitudinal
                                                ),
                                            ),
                                            ("Pasadas", r.passes.to_string()),
                                            (
                                                "Contactos / consultas",
                                                format!("{} / {}", r.hits, r.queries),
                                            ),
                                            ("Preparación", format!("{:.2} s", t.prepare)),
                                            ("Contactos", format!("{:.2} s", t.contacts)),
                                            ("Trayectoria", format!("{:.2} s", t.trajectory)),
                                            ("Planificación", format!("{:.2} s", t.planning)),
                                            ("Validación", format!("{:.2} s", t.validation)),
                                            ("Consultas/s", format!("{:.0}", r.queries_per_sec())),
                                        ] {
                                            ui.label(label);
                                            ui.label(value);
                                            ui.end_row();
                                        }
                                    });
                                ui.label(entry.validation.as_str());
                                ui.collapsing("Detalles técnicos", |ui| {
                                    ui.monospace(entry.full_text());
                                });
                            });
                            if i + 1 < entries.len() {
                                ui.separator();
                            }
                        }
                    });
                ui.separator();
                ui.horizontal(|ui| {
                    if ui.button("Copiar al portapapeles").clicked() {
                        ctx.copy_text(
                            entries
                                .iter()
                                .map(NamedCamReport::full_text)
                                .collect::<Vec<_>>()
                                .join("\n\n"),
                        );
                        copied = true;
                    }
                    if copied {
                        ui.small("Copiado");
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        close |= ui.button("Cerrar").clicked();
                    });
                });
                close
            });
        self.report_copied = copied;
        if modal.inner || modal.should_close() {
            self.report_open = false;
            self.operation_report = None;
        }
    }

    pub fn show_editor(
        &mut self,
        ctx: &egui::Context,
        project: &mut Project,
        _stl_path: Option<&Path>,
        tool_library: &ToolLibrary,
        _available: bool,
    ) {
        let Some(index) = self.editing else {
            return;
        };
        let Some(op) = project.operations.items.get(index) else {
            self.editing = None;
            self.editor_draft = None;
            return;
        };
        let Some(mut draft) = self.editor_draft.clone() else {
            self.editing = None;
            return;
        };
        let title = format!("Operacion · {}", op.name);
        let mut tab = self.editor_tab;
        let model_bounds = project.model.as_ref().map(|m| m.bounds);
        let running = self.active_job.is_some();
        let units = crate::work_units::current(ctx);
        let mut accept = false;
        let mut cancel_edit = false;
        let mut delete_now = false;
        let mut confirm_delete = self.confirm_delete_operation;
        let mut window_open = true;

        egui::Window::new(title)
            .open(&mut window_open)
            .resizable(true)
            .default_size(egui::vec2(650.0, 550.0))
            .min_size(egui::vec2(480.0, 330.0))
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    if ui.selectable_label(tab == OperationEditorTab::General, "General").clicked() {
                        tab = OperationEditorTab::General;
                    }
                    if ui.selectable_label(tab == OperationEditorTab::Estrategia, "Estrategia").clicked() {
                        tab = OperationEditorTab::Estrategia;
                    }
                    if ui.selectable_label(tab == OperationEditorTab::Area, "Area").clicked() {
                        tab = OperationEditorTab::Area;
                    }
                    if ui.selectable_label(tab == OperationEditorTab::Condiciones, "Condiciones").clicked() {
                        tab = OperationEditorTab::Condiciones;
                    }
                    if ui.selectable_label(tab == OperationEditorTab::Movimientos, "Movimientos").clicked() {
                        tab = OperationEditorTab::Movimientos;
                    }
                });
                ui.separator();
                let validation = egui::ScrollArea::vertical()
                    .id_salt("operation_editor_stable_content")
                    .auto_shrink([false, false])
                    .max_height((ui.available_height() - 90.0).max(130.0))
                    .show(ui, |ui| {
                        match tab {
                                                        OperationEditorTab::General => {
                                ui.heading("Datos generales");
                                ui.add_enabled_ui(!running, |ui| {
                                    operation_editor_grid(ui, "editor_general", |ui| {
                                        operation_editor_label(ui, "Nombre:");
                                        ui.add_sized([250.0, 24.0], egui::TextEdit::singleline(&mut draft.name));
                                        ui.label("");
                                        ui.end_row();
                                    });
                                    if draft.name.trim().is_empty() {
                                        ui.colored_label(egui::Color32::YELLOW, "Nombre obligatorio");
                                    }
                                });
                                ui.separator();
                                ui.add_enabled_ui(!running, |ui| {
                                    let selected = match draft.tool_id.as_deref() {
                                        None => "Sin seleccionar".to_owned(),
                                        Some(id) => tool_library.get(id)
                                            .map(|tool| tool.name.clone())
                                            .unwrap_or_else(|| "Herramienta no disponible".to_owned()),
                                    };
                                    operation_editor_grid(ui, "editor_tool", |ui| {
                                        operation_editor_label(ui, "Herramienta:");
                                        egui::ComboBox::from_id_salt("operation_editor_tool")
                                            .width(240.0)
                                            .selected_text(selected)
                                            .show_ui(ui, |ui| {
                                                ui.selectable_value(&mut draft.tool_id, None, "Sin seleccionar");
                                                for tool in &tool_library.tools {
                                                    ui.selectable_value(
                                                        &mut draft.tool_id,
                                                        Some(tool.id.clone()),
                                                        format!("{} - {} Ø{}", tool.name,
                                                            tool.geometry.kind().label(),
                                                            units.length(tool.geometry.diameter_mm(), 3)),
                                                    );
                                                }
                                            });
                                        ui.label("");
                                        ui.end_row();
                                    });
                                });
                                ui.separator();
                                ui.add_enabled_ui(!running, |ui| {
                                    operation_editor_grid(ui, "editor_tool_number", |ui| {
                                        operation_editor_label(ui, "Numero CNC:");
                                        ui.horizontal(|ui| {
                                            let mut assigned = draft.tool_number.is_some();
                                            if ui.checkbox(&mut assigned, "Asignar").changed() {
                                                draft.tool_number = assigned.then_some(1);
                                            }
                                            if let Some(number) = draft.tool_number.as_mut() {
                                                ui.add(
                                                    egui::DragValue::new(number)
                                                        .range(1..=crate::project::operations::MAX_NC_TOOL_NUMBER)
                                                        .speed(1)
                                                        .prefix("T"),
                                                );
                                            } else {
                                                ui.small("Sin T");
                                            }
                                        });
                                        ui.label("");
                                        ui.end_row();
                                    });
                                });
                                if let Some(id) = draft.tool_id.as_deref() {
                                    if let Some(tool) = tool_library.get(id) {
                                        ui.small(format!("{} · Diametro Ø{} (biblioteca)",
                                            tool.geometry.kind().label(), units.length(tool.geometry.diameter_mm(), 3)));
                                        if self.geometry_step_mm.is_none() && !matches!(&tool.geometry,
                                            crate::tools::model::ToolGeometry::BallNose { .. }
                                            | crate::tools::model::ToolGeometry::Flat { .. }
                                            | crate::tools::model::ToolGeometry::BullNose { .. }) {
                                            ui.small("Esta geometria requiere el motor Z-grid.");
                                        }
                                    } else {
                                        ui.colored_label(egui::Color32::YELLOW,
                                            "La fresa asignada no existe en la biblioteca.");
                                    }
                                }
                            }
                            OperationEditorTab::Estrategia => {
                                ui.heading("Estrategia de mecanizado");
                                let was_parallel = matches!(&draft.kind, OperationKind::ParallelTest(_));
                                let mut parallel = was_parallel;
                                ui.add_enabled_ui(!running, |ui| {
                                    operation_editor_grid(ui, "editor_strategy_select", |ui| {
                                        operation_editor_label(ui, "Estrategia:");
                                        egui::ComboBox::from_id_salt("operation_editor_strategy")
                                            .width(240.0)
                                            .selected_text(if was_parallel {
                                                "Acabado paralelo - TEST"
                                            } else {
                                                "Sin seleccionar"
                                            })
                                            .show_ui(ui, |ui| {
                                                ui.selectable_value(&mut parallel, false, "Sin seleccionar");
                                                ui.selectable_value(&mut parallel, true, "Acabado paralelo - TEST");
                                            });
                                        ui.label("");
                                        ui.end_row();
                                    });
                                });
                                if parallel != was_parallel {
                                    draft.kind = if parallel {
                                        OperationKind::ParallelTest(Parameters::default())
                                    } else {
                                        OperationKind::Placeholder
                                    };
                                }
                                if let OperationKind::ParallelTest(ref mut p) = draft.kind {
                                    ui.separator();
                                    ui.add_enabled_ui(!running, |ui| {
                                        ui.small(match self.geometry_step_mm {
                                            Some(_) => "Motor CAM: Z-grid (Opciones generales)",
                                            None => "Motor CAM: BVH (Opciones generales)",
                                        });
                                        operation_editor_grid(ui, "editor_strategy_fields", |ui| {
                                            operation_editor_label(ui, "Paso entre pasadas:");
                                            units.drag_mm_sized(ui, &mut p.stepover, 0.5, Some((0.01, 1000.0)), 112.0);
                                            ui.label(units.symbol());
                                            ui.end_row();
                                            operation_editor_label(ui, "Paso longitudinal:");
                                            units.drag_mm_sized(ui, &mut p.longitudinal, 0.1, Some((0.01, 1000.0)), 112.0);
                                            ui.label(units.symbol());
                                            ui.end_row();
                                            operation_editor_label(ui, "Sobrematerial:");
                                            units.drag_mm_sized(ui, &mut p.allowance_mm, 0.1, Some((0.0, 1_000_000.0)), 112.0);
                                            ui.horizontal(|ui| {
                                                ui.label(units.symbol());
                                                crate::icons::help_button(ui,"allowance_help","Sobrematerial",
                                                    "Material reservado para la siguiente operación. Pulsa para más información.",
                                                    "El sobrematerial se aplica radialmente (XY) y axialmente (Z), con el mismo valor en ambas direcciones.\n\nEn superficies planas horizontales o verticales, la separación geométrica ideal es el valor indicado. En superficies inclinadas puede quedar más material: por ejemplo, 0,2 mm producen aproximadamente 0,283 mm de separación normal en un plano a 45°.\n\nEsta definición es común a BVH y Z-grid. La trayectoria, la resolución de la rejilla y la máquina pueden introducir diferencias; no es una certificación de colisiones ni de material restante real.");
                                            });
                                            ui.end_row();
                                            operation_editor_label(ui, "Offset Z:");
                                            units.drag_mm_sized(ui, &mut p.offset_z_mm, 0.1, Some((-1_000_000.0, 1_000_000.0)), 112.0);
                                            ui.horizontal(|ui| {
                                                ui.label(units.symbol());
                                                crate::icons::help_button(ui,"offset_z_help","Offset Z",
                                                    "Desplazamiento vertical de los contactos.",
                                                    "Independiente del sobrematerial radial y axial. Un valor negativo puede provocar sobremecanizado.");
                                            });
                                            ui.end_row();
                                            operation_editor_label(ui, "Direccion:");
                                            ui.horizontal(|ui| {
                                                ui.radio_value(&mut p.along_x, true, "Eje X");
                                                ui.radio_value(&mut p.along_x, false, "Eje Y");
                                            });
                                            ui.label("");
                                            ui.end_row();
                                            operation_editor_label(ui, "Recorrido de pasadas:");
                                            egui::ComboBox::from_id_salt("operation_editor_pass_pattern")
                                                .width(240.0)
                                                .selected_text(p.pass_pattern.label())
                                                .show_ui(ui, |ui| {
                                                    ui.selectable_value(&mut p.pass_pattern,
                                                        RasterPattern::Unidirectional,
                                                        RasterPattern::Unidirectional.label());
                                                    ui.selectable_value(&mut p.pass_pattern,
                                                        RasterPattern::Zigzag,
                                                        RasterPattern::Zigzag.label());
                                                });
                                            ui.label("");
                                            ui.end_row();
                                        });
                                        if !p.stepover.is_finite() || p.stepover <= 0.0 || p.stepover > 1_000_000.0 {
                                            ui.colored_label(egui::Color32::YELLOW, "Paso lateral invalido");
                                        }
                                        if !p.longitudinal.is_finite() || p.longitudinal <= 0.0 || p.longitudinal > 1_000_000.0 {
                                            ui.colored_label(egui::Color32::YELLOW, "Paso longitudinal invalido");
                                        }
                                        if p.offset_z_mm < 0.0 {
                                            ui.colored_label(egui::Color32::YELLOW, "Offset Z negativo: riesgo de sobremecanizado");
                                        }
                                        if !p.allowance_mm.is_finite() || !(0.0..=1_000_000.0).contains(&p.allowance_mm) {
                                            ui.colored_label(egui::Color32::YELLOW, "Sobrematerial inválido");
                                        }
                                    });
                                } else {
                                    ui.small("Selecciona una estrategia para acceder a sus parametros.");
                                }
                            }
                            OperationEditorTab::Area => {
                                ui.heading("Area de mecanizado");
                                if let OperationKind::ParallelTest(ref mut p) = draft.kind {
                                    ui.add_enabled_ui(!running, |ui| {
                                        let mut limited = p.area_xy.is_some();
                                        ui.checkbox(&mut limited, "Limitar zona XY");
                                        if limited != p.area_xy.is_some() {
                                            p.area_xy = if limited {
                                                model_bounds.map(|bounds| {
                                                    crate::project::operations::TestAreaXY {
                                                        x_min: bounds.min[0],
                                                        x_max: bounds.max[0],
                                                        y_min: bounds.min[1],
                                                        y_max: bounds.max[1],
                                                    }
                                                })
                                            } else {
                                                None
                                            };
                                        }
                                        if let Some(area) = p.area_xy.as_mut() {
                                            ui.small(format!("Limites del modelo transformado, en {}.", units.symbol()));
                                            operation_editor_grid(ui, "editor_area_xy", |ui| {
                                                operation_editor_label(ui, "X min:");
                                                units.drag_mm_sized(ui, &mut area.x_min, 0.1, None, 112.0);
                                                ui.label(units.symbol());
                                                ui.end_row();
                                                operation_editor_label(ui, "X max:");
                                                units.drag_mm_sized(ui, &mut area.x_max, 0.1, None, 112.0);
                                                ui.label(units.symbol());
                                                ui.end_row();
                                                operation_editor_label(ui, "Y min:");
                                                units.drag_mm_sized(ui, &mut area.y_min, 0.1, None, 112.0);
                                                ui.label(units.symbol());
                                                ui.end_row();
                                                operation_editor_label(ui, "Y max:");
                                                units.drag_mm_sized(ui, &mut area.y_max, 0.1, None, 112.0);
                                                ui.label(units.symbol());
                                                ui.end_row();
                                            });
                                            if let Err(error) = area.validate() {
                                                ui.colored_label(egui::Color32::YELLOW, error);
                                            }
                                        } else {
                                            ui.small("Se utilizara el rectangulo completo del modelo STL.");
                                        }
                                    });
                                } else {
                                    ui.label("Selecciona primero una estrategia en la pestana Estrategia.");
                                }
                            }
                            OperationEditorTab::Condiciones => {
                                ui.heading("Condiciones de corte");
                                if let OperationKind::ParallelTest(ref mut p) = draft.kind {
                                    ui.add_enabled_ui(!running, |ui| {
                                        operation_editor_grid(ui, "editor_cutting_conditions", |ui| {
                                            operation_editor_label(ui, "Avance F de corte:");
                                            let feed = p.cutting_feed_mm_min.get_or_insert(1000.0);
                                            units.drag_mm_sized(ui, feed, 10.0, Some((0.0, 1_000_000.0)), 112.0);
                                            ui.label(format!("{}/min", units.symbol()));
                                            ui.end_row();
                                            operation_editor_label(ui, "Husillo S:");
                                            let rpm = p.spindle_rpm.get_or_insert(5000.0);
                                            ui.add_sized([112.0, 24.0],
                                                egui::DragValue::new(rpm)
                                                    .speed(100.0)
                                                    .range(0.0..=1_000_000.0));
                                            ui.label("rpm");
                                            ui.end_row();
                                        });
                                        if p.cutting_feed_mm_min.is_some_and(|f| !f.is_finite() || f <= 0.0 || f > 1_000_000.0) {
                                            ui.colored_label(egui::Color32::YELLOW, "F debe ser positivo");
                                        }
                                        if p.spindle_rpm.is_some_and(|s| !s.is_finite() || s <= 0.0 || s > 1_000_000.0) {
                                            ui.colored_label(egui::Color32::YELLOW, "S debe ser positivo");
                                        }
                                    });
                                } else {
                                    ui.small("Selecciona una estrategia para configurar F y S.");
                                }
                            }
                            OperationEditorTab::Movimientos => {
                                ui.heading("Movimientos");
                                if let OperationKind::ParallelTest(ref mut p) = draft.kind {
                                    ui.add_enabled_ui(!running, |ui| {
                                        operation_editor_grid(ui, "editor_motion_heights", |ui| {
                                            operation_editor_label(ui, "Aproximacion sobre bruto (+):");
                                            units.drag_mm_sized(ui, &mut p.approach_mm, 0.1, Some((0.01, 1_000_000.0)), 112.0);
                                            ui.label(units.symbol());
                                            ui.end_row();
                                        });
                                        if let Err(error) = p.validate_with_clearance(project.clearance_mm) {
                                            ui.colored_label(egui::Color32::YELLOW, error);
                                        }
                                    });
                                } else {
                                    ui.small("Selecciona una estrategia para configurar las alturas.");
                                }
                            }
                        }
                ui.separator();
                let validation = draft.validate().and_then(|()| {
                    if let OperationKind::ParallelTest(p) = &draft.kind {
                        p.validate_with_clearance(project.clearance_mm)?;
                    }
                    Ok(())
                });
                if let Err(error) = &validation {
                    ui.colored_label(egui::Color32::YELLOW, error.as_str());
                }
                let plan = if let (Some(bounds), OperationKind::ParallelTest(p)) = (model_bounds, &draft.kind) {
                    Some(resolve_cutter(tool_library, draft.tool_id.as_deref(), 1.0)
                        .and_then(|resolved| {
                            ensure_geometry_supported(*p, self.geometry_step_mm, &resolved)?;
                            let mut effective = *p;
                            // El diametro serializado es legado: no es fuente CAM.
                            effective.diameter = resolved.diameter_model();
                            SamplingPlan::for_project(bounds, effective, project.clearance_mm)
                                .and_then(|plan| plan.with_geometry(self.geometry_step_mm))
                                .and_then(|plan| plan.with_stock(project.stock.as_ref()))
                                .and_then(|plan| plan.with_memory_budget(self.memory.budget_bytes()?, project.model.as_ref().ok_or("Falta STL")?.triangles))
                        }))
                } else {
                    None
                };
                if validation.is_ok() {
                    match &plan {
                        Some(Ok(p)) => {
                            ui.small(format!("{} pasadas x {} puntos = {} consultas", p.lines, p.samples, p.total()));
                            if let Some(model)=&project.model {
                                if let Ok(bytes)=p.estimated_bytes(model.triangles) {
                                    ui.small(format!("Memoria estimada: {:.2} GiB",bytes as f64/GIB));
                                }
                            }
                        }
                        Some(Err(error)) => {
                            ui.colored_label(egui::Color32::YELLOW, error.as_str());
                        }
                        None => {
                            ui.small("Una operacion sin estrategia no puede generar.");
                        }
                    }
                }
                if !self.editor_error.is_empty() {
                    ui.colored_label(egui::Color32::LIGHT_RED, &self.editor_error);
                }
                if !running && !self.message.is_empty() && !self.message.starts_with("ERROR") {
                    ui.small(&self.message);
                }
                if let Some(result) = self.results.get(&index) {
                                        let f = result.conditions.feed_mm_min
                        .map(|n| units.feed(n, 3))
                        .unwrap_or_else(|| "sin definir".into());
                    let s = result.conditions.spindle_rpm
                        .map(|n| format!("{n:.3} rpm"))
                        .unwrap_or_else(|| "sin definir".into());
                                        ui.small(format!("Condiciones de la ultima generacion: F={f}; S={s}; visualizacion: {}", units.symbol()));
                    if result.conditions.require_configured().is_err() {
                        ui.small("F/S pendientes: la previsualizacion funciona, pero el futuro postprocesado necesitara ambos valores.");
                    }
                }
                // No dependemos del mensaje global de la ultima operacion:
                // cada resultado lleva su propio informe, invalidado con el resultado.
                if let Some(result) = self.results.get(&index) {
                    let report = &result.validation;
                    ui.separator();
                    let color = if !report.is_structurally_valid() {
                        egui::Color32::LIGHT_RED
                    } else if report.cutting_moves == 0 {
                        egui::Color32::YELLOW
                    } else {
                        egui::Color32::LIGHT_GREEN
                    };
                    ui.colored_label(
                        color,
                        format!("Validacion: {}", validation_label(report)),
                    );
                    ui.small(format!(
                        "{} movimientos revisados, {} de corte, {} incidencias.",
                        report.checked_moves, report.cutting_moves, report.issues.len()
                    ));
                    for issue in report.issues.iter().take(8) {
                        let location = match (issue.pass_index, issue.move_index) {
                            (Some(pass), Some(movement)) => {
                                format!("Pasada {}, movimiento {}", pass + 1, movement + 1)
                            }
                            (_, Some(movement)) => format!("Movimiento {}", movement + 1),
                            _ => "Operacion".to_owned(),
                        };
                        let issue_color = match issue.severity {
                            Severity::Error => egui::Color32::LIGHT_RED,
                            Severity::Warning => egui::Color32::YELLOW,
                        };
                        ui.colored_label(
                            issue_color,
                            format!("{location} - {:?}: {}", issue.code, issue.detail),
                        );
                    }
                    if report.issues.len() > 8 {
                        ui.small(format!(
                            "{} incidencias adicionales (limite visual de 8).",
                            report.issues.len() - 8
                        ));
                    }
                    ui.small(
                        "Solo integridad estructural: NO verifica colisiones, material restante, fijaciones ni seguridad CNC. Sin G-code.",
                    );
                    // Las posiciones CNC se derivan del cero ACTUAL.
                    // No se cachean: mover el origen no obliga a recalcular el contacto.
                    // La trayectoria para OpenGL sigue en coordenadas STL/modelo.
                    if let (Some(model), Some(stock)) = (&project.model, &project.stock) {
                        match WorkFrame::new(&project.origin, stock, &model.bounds) {
                            Ok(frame) => {
                                if let (Some(first), Some(last)) =
                                    (result.linked.moves.first(), result.linked.moves.last())
                                {
                                    match (
                                        frame.model_to_work(first.from),
                                        frame.model_to_work(last.to),
                                    ) {
                                        (Ok(start), Ok(end)) => {
                                            ui.small(format!(
                                                                                                "Origen trabajo ({}): inicio X{:.3} Y{:.3} Z{:.3}",
                                                units.symbol(), units.display(start[0]), units.display(start[1]), units.display(start[2])
                                            ));
                                            ui.small(format!(
                                                                                                "Fin X{:.3} Y{:.3} Z{:.3} (solo referencia)",
                                                units.display(end[0]), units.display(end[1]), units.display(end[2])
                                            ));
                                        }
                                        _ => {
                                            ui.colored_label(
                                                egui::Color32::LIGHT_RED,
                                                "Error al convertir los extremos al cero de trabajo",
                                            );
                                        }
                                    }
                                } else {
                                    ui.small("Sin movimientos que transformar al origen de trabajo");
                                }
                            }
                            Err(error) => {
                                ui.colored_label(
                                    egui::Color32::YELLOW,
                                    format!("Origen de trabajo: {error}"),
                                );
                            }
                        }
                    }
                }
                validation
                }).inner;
                ui.separator();
                ui.horizontal(|ui| {
                    let can_accept = !running && validation.is_ok();
                    if ui.add_enabled(can_accept, egui::Button::new("Aceptar")).clicked() {
                        accept = true;
                    }
                    if ui.button("Cancelar").clicked() {
                        cancel_edit = true;
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.add_enabled(!running, egui::Button::new("Eliminar")).clicked() {
                            confirm_delete = true;
                        }
                    });
                });
                ui.allocate_ui(egui::vec2(ui.available_width(), ui.spacing().interact_size.y + 8.0), |ui| {
                    if confirm_delete && !running {
                        ui.horizontal(|ui| {
                        ui.colored_label(egui::Color32::LIGHT_RED, "¿Eliminar definitivamente esta operación?");
                        if ui.button("Sí, eliminar").clicked() {
                            delete_now = true;
                        }
                        if ui.button("No").clicked() {
                            confirm_delete = false;
                        }
                        });
                    }
                });
            });

        if delete_now {
            // Se elimina la operacion seleccionada, no los cambios sin confirmar.
            // No se permite borrar mientras un calculo esta en curso.
            self.operation_deleted(index);
            project.operations.items.remove(index);
            project.selection = match project.selection {
                crate::project::selection::Selection::Operation(i) if i == index => {
                    crate::project::selection::Selection::Operations
                }
                crate::project::selection::Selection::Operation(i) if i > index => {
                    crate::project::selection::Selection::Operation(i - 1)
                }
                other => other,
            };
            self.confirm_delete_operation = false;
            ctx.request_repaint();
            return;
        }
        if accept {
            // Aplicar una unica vez: el proyecto solo cambia al aceptar o generar.
            if let Some(op) = project.operations.items.get_mut(index) {
                let modified =
                    op.name != draft.name || op.kind != draft.kind || op.tool_id != draft.tool_id;
                op.tool_number = draft.tool_number;
                if modified {
                    op.name = draft.name.clone();
                    op.kind = draft.kind.clone();
                    op.tool_id = draft.tool_id.clone();
                    op.status = OperationStatus::NotCalculated;
                    self.results.remove(&index);
                    self.result_provenances.remove(&index);
                    self.message = "Configuracion cambiada. Pendiente de recalcular.".into();
                }
            }
            self.editor_error.clear();
        }
        if !window_open || cancel_edit || accept {
            self.editing = None;
            self.confirm_delete_operation = false;
            self.editor_draft = None;
            self.editor_error.clear();
        } else {
            self.editor_draft = Some(draft);
            self.editor_tab = tab;
            self.confirm_delete_operation = confirm_delete;
        }
    }

    /// Una pareja de SOLIDOS 3D por operacion visible, usando los extremos reales
    /// de la secuencia. El visor normaliza las coordenadas solo para el render.
    pub fn marker_instances_3d(
        &self,
        model: &ModelReference,
        project: &Project,
    ) -> Vec<crate::cam_markers_3d::Marker3d> {
        use crate::cam_markers_3d::{Marker3d, MarkerKind};
        let mut markers = Vec::with_capacity(self.results.len().saturating_mul(2));
        let mut indices: Vec<usize> = self.results.keys().copied().collect();
        indices.sort_unstable();
        for index in indices {
            if !project
                .operations
                .items
                .get(index)
                .is_some_and(|op| op.visible)
            {
                continue;
            }
            let path = &self.results[&index].linked;
            let Some((first, last)) = operation_marker_positions(path) else {
                continue;
            };
            if let (Some(start), Some(finish)) =
                (model.visual_point(first), model.visual_point(last))
            {
                markers.push(Marker3d {
                    position: start,
                    kind: MarkerKind::StartCone,
                    direction: first_marker_motion_direction(path, model),
                });
                markers.push(Marker3d {
                    position: finish,
                    kind: MarkerKind::FinishSphere,
                    direction: Vec3::Z,
                });
            }
        }
        markers
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "Contrato de render existente: camara y contexto explicitos; no modificar la geometria"
    )]
    pub fn paint(
        &self,
        ui: &egui::Ui,
        rect: egui::Rect,
        model: &ModelReference,
        project: &Project,
        show_planner_links: bool,
        yaw: f32,
        pitch: f32,
        zoom: f32,
        pan: Vec3,
        projection: crate::navigation::Projection,
    ) {
        if self.results.is_empty() {
            return;
        }
        let mvp = crate::navigation::view_projection_mode(
            yaw,
            pitch,
            zoom,
            rect.width() / rect.height().max(1.0),
            pan,
            projection,
        );
        let painter = ui.painter().with_clip_rect(rect);
        let project_point = |xyz: [f64; 3]| -> Option<egui::Pos2> {
            let pos = model.visual_point(xyz)?;
            let clip = mvp * pos.extend(1.0);
            if !clip.is_finite() || clip.w <= 0.0 {
                return None;
            }
            let ndc = clip.truncate() / clip.w;
            if !ndc.is_finite()
                || ndc.x.abs() > 1.0
                || ndc.y.abs() > 1.0
                || !(-1.0..=1.0).contains(&ndc.z)
            {
                return None;
            }
            Some(
                rect.center()
                    + egui::vec2(ndc.x * rect.width() * 0.5, -ndc.y * rect.height() * 0.5),
            )
        };
        let mut indices: Vec<_> = self.results.keys().copied().collect();
        indices.sort_unstable();
        for index in indices {
            if !project
                .operations
                .items
                .get(index)
                .is_some_and(|op| op.visible)
            {
                continue;
            }
            let result = &self.results[&index];
            let blue = egui::Color32::from_rgb(45, 150, 250);
            let red = egui::Color32::from_rgb(244, 66, 76);
            // Pintar primero enlaces propuestos azules y despues movimientos
            // controlados rojos. No implican que un G0 sea seguro en maquina.
            let stride = result
                .linked
                .moves
                .len()
                .div_ceil(CAM_PREVIEW_MOVE_BUDGET)
                .max(1);
            for rapid_pass in [true, false] {
                for movement in result.linked.moves.iter().step_by(stride) {
                    let rapid = movement.kind == PlannedMoveKind::RapidTraverse;
                    if rapid != rapid_pass {
                        continue;
                    }
                    if let (Some(a), Some(b)) =
                        (project_point(movement.from), project_point(movement.to))
                    {
                        let color = if rapid { blue } else { red };
                        painter.line_segment([a, b], egui::Stroke::new(1.8, color));
                    }
                }
            }
        }
        if show_planner_links {
            let links = planner_preview_links(project, |index| {
                let (path, _) = self.nc_result(index)?;
                let (first, last) = operation_marker_positions(path)?;
                if first[2] != path.clearance_z || last[2] != path.clearance_z {
                    return None;
                }
                Some((first, last))
            });
            let green = egui::Color32::from_rgb(40, 220, 95);
            for (from, to) in links {
                if let (Some(a), Some(b)) = (project_point(from), project_point(to)) {
                    painter.line_segment([a, b], egui::Stroke::new(2.2, green));
                }
            }
        }
        painter.text(
            rect.left_top() + egui::vec2(12.0, 64.0),
            egui::Align2::LEFT_TOP,
            format!(
                "PARALELO TEST · {} operaciones · G0 AZUL · aproximacion/corte/retirada ROJO{} · NO ejecutar",
                self.results.len(),
                if show_planner_links { " · enlaces VERDES" } else { "" }
            ),
            egui::FontId::monospace(12.0),
            egui::Color32::WHITE,
        );
    }
}

/// Proyecta los enlaces neutrales del planificador sin copiar trayectorias CAM.
/// Solo consume extremos de operaciones activas y listas, en orden de proyecto.
/// Una activa pendiente interrumpe la cadena: no se inventan saltos sobre ella.
/// Solo se dibuja el enlace de entrada si su operacion de destino es visible.
/// Una operacion oculta sigue participando en la cadena de extremos activos.
fn planner_preview_links(
    project: &Project,
    mut endpoints: impl FnMut(usize) -> Option<([f64; 3], [f64; 3])>,
) -> Vec<([f64; 3], [f64; 3])> {
    let (Some(model), Some(stock)) = (&project.model, &project.stock) else {
        return Vec::new();
    };
    let Ok(frame) = WorkFrame::new(&project.origin, stock, &model.bounds) else {
        return Vec::new();
    };
    let mut links = Vec::new();
    let mut previous: Option<[f64; 3]> = None;
    for (index, operation) in project.operations.items.iter().enumerate() {
        if !operation.active {
            continue;
        }
        if operation.status != OperationStatus::Ready {
            previous = None;
            continue;
        }
        let current = endpoints(index).and_then(|(first, last)| {
            // Mismo contrato que el NC conjunto: inicio y fin en despeje.
            if first[2] != last[2] {
                return None;
            }
            Some((
                frame.model_to_work(first).ok()?,
                frame.model_to_work(last).ok()?,
            ))
        });
        let Some((first, last)) = current else {
            previous = None;
            continue;
        };
        if operation.visible
            && let Some(from) = previous
        {
            let planned = cam_libre_visor::cam_plan::transition(from, first, from[2], first[2]);
            for movement in planned.into_iter().flatten() {
                let Ok(a) =
                    project
                        .origin
                        .work_to_model(stock, &model.bounds, movement.from_work_mm)
                else {
                    continue;
                };
                let Ok(b) = project
                    .origin
                    .work_to_model(stock, &model.bounds, movement.to_work_mm)
                else {
                    continue;
                };
                links.push((a, b));
            }
        }
        previous = Some(last);
    }
    links
}

#[cfg(test)]
mod planner_preview_tests {
    use super::*;

    fn fixture() -> (Project, [([f64; 3], [f64; 3]); 3]) {
        let mut project = Project::default();
        let bounds = Bounds {
            min: [0.0; 3],
            max: [10.0; 3],
        };
        project.model = Some(ModelReference {
            name: "links.stl".into(),
            bounds,
            raw_bounds: bounds,
            triangles: 1,
            size_bytes: 134,
        });
        project.stock = Some(crate::project::stock::Stock::from_bounds(&bounds));
        for _ in 0..3 {
            let i = project.operations.add_new().unwrap();
            project.operations.items[i].status = OperationStatus::Ready;
            project.operations.items[i].active = true;
        }
        (
            project,
            [
                ([0.0, 1.0, 20.0], [1.0, 1.0, 20.0]),
                ([3.0, 3.0, 20.0], [4.0, 3.0, 20.0]),
                ([6.0, 6.0, 20.0], [7.0, 6.0, 20.0]),
            ],
        )
    }

    #[test]
    fn links_follow_destination_visibility_without_changing_active_order() {
        let (mut project, mut ends) = fixture();
        let expected = vec![(ends[0].1, ends[1].0), (ends[1].1, ends[2].0)];
        for mask in 0..8 {
            for (i, op) in project.operations.items.iter_mut().enumerate() {
                op.visible = mask & (1 << i) != 0;
            }
            let visible: Vec<_> = expected
                .iter()
                .copied()
                .enumerate()
                .filter_map(|(i, link)| (mask & (1 << (i + 1)) != 0).then_some(link))
                .collect();
            assert_eq!(planner_preview_links(&project, |i| Some(ends[i])), visible);
        }
        // Desactivar no equivale a ocultar: el plan enlaza la anterior activa.
        project.operations.items[1].visible = false;
        project.operations.items[1].active = false;
        assert_eq!(
            planner_preview_links(&project, |i| Some(ends[i])),
            vec![(ends[0].1, ends[2].0)]
        );
        project.operations.items[1].active = true;
        project.operations.items[1].visible = true;
        assert!(project.operations.move_item(1, 2));
        ends.swap(1, 2);
        assert_eq!(
            planner_preview_links(&project, |i| Some(ends[i])),
            vec![(ends[0].1, ends[1].0), (ends[1].1, ends[2].0)]
        );
    }

    #[test]
    fn pending_missing_and_coincident_endpoints_do_not_invent_links() {
        let (mut project, mut ends) = fixture();
        project.operations.items[1].status = OperationStatus::NotCalculated;
        assert!(planner_preview_links(&project, |i| Some(ends[i])).is_empty());
        // Ocultar una activa pendiente no permite inventar un enlace sobre ella.
        project.operations.items[1].visible = false;
        assert!(planner_preview_links(&project, |i| Some(ends[i])).is_empty());
        project.operations.items[1].visible = true;
        project.operations.items[1].status = OperationStatus::Ready;
        assert!(planner_preview_links(&project, |i| (i != 1).then_some(ends[i])).is_empty());
        ends[1].0 = ends[0].1;
        ends[2].0 = ends[1].1;
        assert!(planner_preview_links(&project, |i| Some(ends[i])).is_empty());
    }

    #[test]
    fn preview_links_survive_yaw_but_not_unsupported_tilt() {
        let (mut project, ends) = fixture();
        project.origin.rotation_degrees[2] = 37.0;
        let links = planner_preview_links(&project, |i| Some(ends[i]));
        let expected = [(ends[0].1, ends[1].0), (ends[1].1, ends[2].0)];
        assert_eq!(links.len(), expected.len());
        for ((a, b), (x, y)) in links.into_iter().zip(expected) {
            for i in 0..3 {
                assert!((a[i] - x[i]).abs() < 1e-10);
                assert!((b[i] - y[i]).abs() < 1e-10);
            }
        }
        project.origin.rotation_degrees[0] = 15.0;
        assert!(planner_preview_links(&project, |i| Some(ends[i])).is_empty());
    }
}

/// Los extremos pertenecen a la secuencia TOTAL de movimientos de la operacion,
/// no al inicio/final de cada pasada ni al primer/ultimo punto de corte.
/// Direccion 3D del primer movimiento efectivo, no la orientacion de camara.
/// La malla del cono tiene base en el inicio y punta en el sentido de avance.
fn first_marker_motion_direction(path: &PlannedToolpath, model: &ModelReference) -> Vec3 {
    for movement in &path.moves {
        let (Some(from), Some(to)) = (
            model.visual_point(movement.from),
            model.visual_point(movement.to),
        ) else {
            continue;
        };
        let delta = to - from;
        if delta.is_finite() && delta.length_squared() > 1.0e-12 {
            return delta.normalize();
        }
    }
    // Si no hay ningun desplazamiento representable, usar la vertical de entrada.
    Vec3::NEG_Z
}

fn operation_marker_positions(path: &PlannedToolpath) -> Option<([f64; 3], [f64; 3])> {
    Some((path.moves.first()?.from, path.moves.last()?.to))
}

#[cfg(test)]
mod cone_direction_tests {
    use super::*;
    use cam_libre_visor::toolpath_links::PlannedMove;

    fn reference() -> ModelReference {
        ModelReference {
            name: "marker_test".into(),
            bounds: Bounds {
                min: [0.0, 0.0, 0.0],
                max: [10.0, 10.0, 10.0],
            },
            raw_bounds: Bounds {
                min: [0.0, 0.0, 0.0],
                max: [10.0, 10.0, 10.0],
            },
            triangles: 1,
            size_bytes: 0,
        }
    }

    #[test]
    fn cone_points_along_first_nonzero_motion_not_upwards() {
        let path = PlannedToolpath {
            moves: vec![
                PlannedMove {
                    kind: PlannedMoveKind::Approach,
                    from: [2.0, 3.0, 8.0],
                    to: [2.0, 3.0, 8.0],
                    pass_index: 0,
                },
                PlannedMove {
                    kind: PlannedMoveKind::Approach,
                    from: [2.0, 3.0, 8.0],
                    to: [2.0, 3.0, 6.0],
                    pass_index: 0,
                },
            ],
            ..Default::default()
        };
        assert_eq!(
            first_marker_motion_direction(&path, &reference()),
            Vec3::NEG_Z
        );
        let horizontal = PlannedToolpath {
            moves: vec![PlannedMove {
                kind: PlannedMoveKind::Cutting,
                from: [2.0, 3.0, 6.0],
                to: [4.0, 3.0, 6.0],
                pass_index: 0,
            }],
            ..Default::default()
        };
        assert_eq!(
            first_marker_motion_direction(&horizontal, &reference()),
            Vec3::X
        );
        assert_eq!(
            first_marker_motion_direction(&PlannedToolpath::default(), &reference()),
            Vec3::NEG_Z
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bounds() -> Bounds {
        Bounds {
            min: [0.0, 10.0, -4.0],
            max: [10.0, 16.0, 9.0],
        }
    }

    #[test]
    fn sampling_above_legacy_test_cap_is_allowed() {
        let plan = SamplingPlan::new(
            bounds(),
            Parameters {
                stepover: 0.05,
                longitudinal: 0.05,
                ..Default::default()
            },
        )
        .unwrap();
        assert_eq!((plan.lines, plan.samples), (121, 201));
        assert_eq!(plan.total(), 24_321);
    }

    #[test]
    fn full_resolution_sampling_exceeds_one_million() {
        let plan = SamplingPlan::new(
            Bounds {
                min: [0.0, 0.0, 0.0],
                max: [300.0, 300.0, 10.0],
            },
            Parameters {
                diameter: 0.1,
                stepover: 0.1,
                longitudinal: 0.1,
                ..Default::default()
            },
        )
        .unwrap();
        assert_eq!(plan.total(), 9_006_001);
    }

    #[test]
    fn excessive_sampling_is_still_rejected_before_allocation() {
        let error = SamplingPlan::new(
            bounds(),
            Parameters {
                stepover: 0.001,
                longitudinal: 0.001,
                ..Default::default()
            },
        )
        .and_then(|plan| plan.with_memory_budget(4 * 1024 * MIB, 1))
        .unwrap_err();
        assert!(error.contains("presupuesto"));
    }

    #[test]
    fn memory_budget_scales_without_fixed_path_or_grid_quota() {
        let plan = SamplingPlan::new(
            Bounds {
                min: [0., 0., 0.],
                max: [255.16, 200., 10.],
            },
            Parameters {
                diameter: 0.1,
                stepover: 0.1,
                longitudinal: 0.1,
                ..Default::default()
            },
        )
        .unwrap()
        .with_geometry(Some(0.005))
        .unwrap();
        let required = plan.estimated_bytes(20_434_208).unwrap();
        assert!(required > 4 * 1024 * MIB);
        assert!(
            plan.clone()
                .with_memory_budget(4 * 1024 * MIB, 20_434_208)
                .is_err()
        );
        assert!(plan.with_memory_budget(16 * 1024 * MIB, 20_434_208).is_ok());
        let path = SamplingPlan::new(
            Bounds {
                min: [0., 0., 0.],
                max: [400., 400., 10.],
            },
            Parameters {
                stepover: 0.1,
                longitudinal: 0.1,
                ..Default::default()
            },
        )
        .unwrap();
        assert!(path.path_bytes() > 4 * 1024 * MIB);
        assert!(path.with_memory_budget(16 * 1024 * MIB, 1).is_ok());
    }

    #[test]
    fn endpoints_and_short_last_step_are_included() {
        let plan = SamplingPlan::new(
            bounds(),
            Parameters {
                diameter: 2.0,
                stepover: 4.0,
                longitudinal: 3.0,
                along_x: true,
                allowance_mm: 0.0,
                offset_z_mm: 0.0,
                pass_pattern: RasterPattern::Unidirectional,
                approach_mm: 2.0,
                cutting_feed_mm_min: None,
                spindle_rpm: None,
                area_xy: None,
            },
        )
        .unwrap();
        assert_eq!((plan.lines, plan.samples), (3, 5));
        assert_eq!(plan.xy(0, 0), [0.0, 10.0]);
        assert_eq!(plan.xy(1, 3), [9.0, 14.0]);
        assert_eq!(plan.xy(2, 4), [10.0, 16.0]);
    }

    #[test]
    fn y_direction_interchanges_sample_and_pass_axes() {
        let plan = SamplingPlan::new(
            bounds(),
            Parameters {
                diameter: 2.0,
                stepover: 4.0,
                longitudinal: 3.0,
                along_x: false,
                allowance_mm: 0.0,
                offset_z_mm: 0.0,
                pass_pattern: RasterPattern::Unidirectional,
                approach_mm: 2.0,
                cutting_feed_mm_min: None,
                spindle_rpm: None,
                area_xy: None,
            },
        )
        .unwrap();
        assert_eq!((plan.lines, plan.samples), (4, 3));
        assert_eq!(plan.xy(0, 0), [0.0, 10.0]);
        assert_eq!(plan.xy(3, 2), [10.0, 16.0]);
    }

    #[test]
    fn invalid_or_excessive_parameters_are_rejected() {
        let mut params = Parameters {
            longitudinal: 0.0000001,
            ..Default::default()
        };
        assert!(
            SamplingPlan::new(bounds(), params)
                .and_then(|plan| plan.with_memory_budget(4 * 1024 * MIB, 1))
                .is_err()
        );
        params.longitudinal = 2.0;
        params.stepover = f64::NAN;
        assert!(SamplingPlan::new(bounds(), params).is_err());
        params.stepover = 2.0;
        params.diameter = -1.0;
        assert!(SamplingPlan::new(bounds(), params).is_err());
        params.diameter = 4.0;
        assert!(SamplingPlan::new(bounds(), params).is_ok());
    }

    #[test]
    fn cancellation_stops_before_opening_source() {
        let cancel = AtomicBool::new(true);
        let plan = SamplingPlan::new(bounds(), Parameters::default()).unwrap();
        assert!(
            compute(
                Path::new("no_existe_parallel_test.stl"),
                134,
                1,
                &plan,
                CutterGeometry::BallNose {
                    diameter_model: 4.0
                },
                None,
                &cancel,
                &AtomicUsize::new(0)
            )
            .unwrap_err()
            .contains("cancelado")
        );
    }
}

#[cfg(test)]
mod test_area_xy_sampling {
    use super::*;

    #[test]
    fn limited_area_uses_exact_new_boundaries() {
        let p = Parameters {
            area_xy: Some(TestAreaXY {
                x_min: 2.0,
                x_max: 7.0,
                y_min: 12.0,
                y_max: 15.0,
            }),
            stepover: 4.0,
            longitudinal: 3.0,
            ..Default::default()
        };
        let plan = SamplingPlan::new(
            Bounds {
                min: [0.0, 10.0, -4.0],
                max: [10.0, 16.0, 9.0],
            },
            p,
        )
        .unwrap();
        assert_eq!((plan.lines, plan.samples), (2, 3));
        assert_eq!(plan.xy(0, 0), [2.0, 12.0]);
        assert_eq!(plan.xy(1, 2), [7.0, 15.0]);
    }

    #[test]
    fn area_outside_stl_is_not_silently_clipped() {
        let p = Parameters {
            area_xy: Some(TestAreaXY {
                x_min: -1.0,
                x_max: 7.0,
                y_min: 12.0,
                y_max: 15.0,
            }),
            ..Default::default()
        };
        assert!(
            SamplingPlan::new(
                Bounds {
                    min: [0.0, 10.0, -4.0],
                    max: [10.0, 16.0, 9.0]
                },
                p,
            )
            .unwrap_err()
            .contains("limites")
        );
    }
}

#[cfg(test)]
mod operation_editor_tabs_tests {
    use super::*;

    #[test]
    fn calculate_without_strategy_refuses_to_start() {
        let mut project = Project::default();
        let index = project.operations.add_new().unwrap();
        let mut panel = TestParallelPanel::default();
        let error = panel
            .calculate_operation(
                index,
                &mut project,
                None,
                &ToolLibrary::default(),
                &egui::Context::default(),
            )
            .unwrap_err();
        assert!(error.contains("estrategia"));
        assert!(!panel.calculation_running());
    }

    #[test]
    fn opening_an_empty_operation_preserves_it_until_commit() {
        let mut project = Project::default();
        let index = project.operations.add_new().unwrap();
        let original = project.operations.items[index].name.clone();
        let mut panel = TestParallelPanel::default();
        panel.open_editor(index, &project);
        let draft = panel.editor_draft.as_mut().unwrap();
        draft.name = "Mecanizado personalizado".into();
        draft.kind = OperationKind::ParallelTest(Parameters::default());
        assert_eq!(project.operations.items[index].name, original);
        assert!(matches!(
            &project.operations.items[index].kind,
            OperationKind::Placeholder
        ));
    }

    #[test]
    fn validates_name_and_test_strategy_parameters() {
        let mut draft = OperationEditorDraft {
            name: " ".into(),
            kind: OperationKind::Placeholder,
            tool_id: None,
            tool_number: None,
        };
        assert!(draft.validate().is_err());
        draft.name = "Operacion A".into();
        assert!(draft.validate().is_ok());
        draft.tool_number = Some(0);
        assert!(draft.validate().is_err());
        draft.tool_number = Some(12);
        assert!(draft.validate().is_ok());
        let p = Parameters {
            stepover: -1.0,
            ..Default::default()
        };
        draft.kind = OperationKind::ParallelTest(p);
        assert!(draft.validate().is_err());
    }
}

/// Tras eliminar un elemento, una referencia a su propio indice deja de existir.
fn index_after_delete(index: usize, deleted: usize) -> Option<usize> {
    if index == deleted {
        None
    } else {
        Some(index - usize::from(index > deleted))
    }
}

#[cfg(test)]
mod deletion_index_tests {
    use super::*;

    #[test]
    fn moving_operations_preserves_editor_index() {
        let mut panel = TestParallelPanel {
            editing: Some(2),
            ..Default::default()
        };
        panel.operation_moved(2, 0);
        assert_eq!(panel.editing, Some(0));
        panel.operation_moved(0, 2);
        assert_eq!(panel.editing, Some(2));
    }

    #[test]
    fn deletion_removes_the_entry_and_reindexes_later_operations() {
        assert_eq!(index_after_delete(0, 1), Some(0));
        assert_eq!(index_after_delete(1, 1), None);
        assert_eq!(index_after_delete(2, 1), Some(1));
        assert_eq!(index_after_delete(3, 1), Some(2));
        let mut panel = TestParallelPanel {
            editing: Some(3),
            ..Default::default()
        };
        panel.operation_deleted(1);
        assert_eq!(panel.editing, Some(2));
        assert!(panel.result_provenances.is_empty());
    }
}

#[cfg(test)]
use crate::project::operations::TestAreaXY;

#[cfg(test)]
mod library_sync_tests {
    use super::*;
    use crate::tools::model::{Tool, ToolGeometry, ToolKind};

    #[test]
    fn changing_geometry_or_deleting_tool_invalidates_cached_preview() {
        let mut lib = ToolLibrary::default();
        let mut tool = Tool::blank(ToolKind::BallNose);
        tool.name = "Esferica".into();
        tool.geometry = ToolGeometry::BallNose {
            cutting_diameter_mm: 4.0,
        };
        tool.cutting_length_mm = 15.0;
        tool.shank_diameter_mm = 4.0;
        tool.total_length_mm = 30.0;
        let id = lib.add(tool).unwrap();
        let signature = resolve_cutter(&lib, Some(&id), 1.0).unwrap().signature;
        let mut project = Project::default();
        let bounds = Bounds {
            min: [0.0; 3],
            max: [3.0; 3],
        };
        project.model = Some(crate::project::model::ModelReference {
            name: "patron.stl".into(),
            bounds,
            raw_bounds: bounds,
            triangles: 1,
            size_bytes: 134,
        });
        project.stock = Some(crate::project::stock::Stock::from_bounds(&bounds));
        let index = project.operations.add_new().unwrap();
        project.operations.items[index].kind = OperationKind::ParallelTest(Parameters::default());
        project.operations.items[index].tool_id = Some(id.clone());
        project.operations.items[index].status = OperationStatus::Ready;
        let stl_path =
            std::env::temp_dir().join(format!("lagucam_p1a_sync_{}.stl", std::process::id()));
        let mut bytes = vec![0u8; 134];
        bytes[80..84].copy_from_slice(&1u32.to_le_bytes());
        fs::write(&stl_path, bytes).unwrap();
        let mut panel = TestParallelPanel::default();
        panel.results.insert(
            index,
            Arc::new(Outcome {
                result_id: 0,
                calculation_report: None,
                toolpath: Toolpath::default(),
                linked: PlannedToolpath::default(),
                validation: ValidationReport::default(),
                conditions: CuttingConditions::default(),
                contacts: 0,
                lines_count: 0,
                samples_per_line: 0,
            }),
        );
        let provenance =
            CamProvenance::capture(&project, index, &stl_path, signature, None).unwrap();
        panel.result_provenances.insert(index, provenance);
        panel.sync_tools(&mut project, &lib);
        assert!(panel.results.contains_key(&index));

        let mut updated = lib.get(&id).unwrap().clone();
        updated.name = "Nuevo nombre".into();
        lib.replace(updated).unwrap();
        panel.sync_tools(&mut project, &lib);
        assert!(panel.results.contains_key(&index));

        let mut updated = lib.get(&id).unwrap().clone();
        updated.geometry = ToolGeometry::BallNose {
            cutting_diameter_mm: 6.0,
        };
        lib.replace(updated).unwrap();
        panel.sync_tools(&mut project, &lib);
        assert!(!panel.results.contains_key(&index));
        assert!(matches!(
            project.operations.items[index].status,
            OperationStatus::NotCalculated
        ));
        fs::remove_file(stl_path).unwrap();
    }
}

#[cfg(test)]
mod operation_to_solver_tests {
    use super::*;

    #[test]
    fn contact_request_preserves_allowance_and_real_cutter_geometry() {
        let bounds = Bounds {
            min: [5.0, 5.0, 0.0],
            max: [10.0, 10.0, 10.0],
        };
        let params = Parameters {
            allowance_mm: 2.5,
            ..Default::default()
        };
        let plan = SamplingPlan::new(bounds, params).unwrap();
        let cutter = CutterGeometry::Flat {
            diameter_model: 12.0,
        };
        let query = plan.contact_query(0, 0, cutter);
        assert_eq!((query.x_model, query.y_model), (5.0, 5.0));
        assert_eq!(query.cutter, cutter);
        assert_eq!(query.allowance_model, 2.5);
    }

    #[cfg(windows)]
    #[test]
    fn parallel_passes_positive_allowance_to_real_solver_for_all_cutters() {
        use std::sync::atomic::{AtomicBool, AtomicUsize};
        // Plano horizontal de una triangulacion STL sintética: z=5.
        let mut bytes = vec![0u8; 80];
        bytes.extend_from_slice(&1u32.to_le_bytes());
        bytes.extend_from_slice(&[0u8; 12]);
        for p in [[0.0f32, 0.0, 5.0], [100.0, 0.0, 5.0], [0.0, 100.0, 5.0]] {
            for coordinate in p {
                bytes.extend_from_slice(&coordinate.to_le_bytes());
            }
        }
        bytes.extend_from_slice(&[0u8; 2]);
        let file =
            std::env::temp_dir().join(format!("lagucam-contact-{}.stl", uuid::Uuid::new_v4()));
        std::fs::write(&file, &bytes).unwrap();
        struct Cleanup(std::path::PathBuf);
        impl Drop for Cleanup {
            fn drop(&mut self) {
                let _ = std::fs::remove_file(&self.0);
            }
        }
        let _cleanup = Cleanup(file.clone());
        let bounds = Bounds {
            min: [5.0, 5.0, 5.0],
            max: [10.0, 10.0, 5.0],
        };
        let cancel = AtomicBool::new(false);
        for cutter in [
            CutterGeometry::Flat {
                diameter_model: 4.0,
            },
            CutterGeometry::BallNose {
                diameter_model: 4.0,
            },
            CutterGeometry::BullNose {
                diameter_model: 4.0,
                corner_radius_model: 0.5,
            },
            CutterGeometry::VBit {
                diameter_model: 4.0,
                included_angle_deg: 60.0,
            },
            CutterGeometry::ConicalFlat {
                diameter_model: 4.0,
                tip_diameter_model: 0.2,
                included_angle_deg: 60.0,
            },
            CutterGeometry::ConicalBall {
                diameter_model: 4.0,
                tip_sphere_radius_model: 0.1,
                included_angle_deg: 60.0,
            },
        ] {
            let mut params = Parameters {
                diameter: 4.0,
                stepover: 5.0,
                longitudinal: 5.0,
                allowance_mm: 0.0,
                ..Default::default()
            };
            let nominal_plan = SamplingPlan::new(bounds, params).unwrap();
            let original = compute(
                &file,
                bytes.len() as u64,
                1,
                &nominal_plan,
                cutter,
                None,
                &cancel,
                &AtomicUsize::new(0),
            )
            .unwrap();
            params.allowance_mm = 2.0;
            let roughing_plan = SamplingPlan::new(bounds, params).unwrap();
            let roughing = compute(
                &file,
                bytes.len() as u64,
                1,
                &roughing_plan,
                cutter,
                None,
                &cancel,
                &AtomicUsize::new(0),
            )
            .unwrap();
            // El mismo contacto debe atravesar la conversión a trayectoria sin cambiar Z.
            let nominal_z = original.toolpath.segments[0].points[0][2];
            let roughing_z = roughing.toolpath.segments[0].points[0][2];
            assert_eq!(roughing.toolpath.raster_passes, roughing.lines_count);
            assert_eq!(
                roughing.toolpath.samples_per_pass,
                roughing.samples_per_line
            );
            assert!((nominal_z - 5.0).abs() <= 1.0e-6, "{cutter:?}: {nominal_z}");
            assert!(
                (roughing_z - 7.0).abs() <= 1.0e-6,
                "{cutter:?}: {roughing_z}"
            );
        }
    }
}

#[cfg(test)]
mod raster_pipeline_tests {
    use super::*;

    #[test]
    fn sampling_preserves_same_xy_and_contact_query_for_both_patterns() {
        let area = Bounds {
            min: [5.0, 5.0, 0.0],
            max: [15.0, 15.0, 10.0],
        };
        let mut params = Parameters {
            diameter: 4.0,
            longitudinal: 10.0,
            stepover: 10.0,
            ..Default::default()
        };
        let nominal = SamplingPlan::new(area, params).unwrap();
        params.pass_pattern = RasterPattern::Zigzag;
        let zigzag = SamplingPlan::new(area, params).unwrap();
        let cutter = CutterGeometry::Flat {
            diameter_model: 4.0,
        };
        for line in 0..2 {
            for sample in 0..2 {
                assert_eq!(nominal.xy(line, sample), zigzag.xy(line, sample));
                let a = nominal.contact_query(line, sample, cutter);
                let b = zigzag.contact_query(line, sample, cutter);
                assert_eq!(a.x_model.to_bits(), b.x_model.to_bits());
                assert_eq!(a.y_model.to_bits(), b.y_model.to_bits());
                assert_eq!(a.allowance_model.to_bits(), b.allowance_model.to_bits());
                assert_eq!(a.cutter, b.cutter);
            }
        }
    }

    #[test]
    fn geometry_settings_are_independent_of_strategy() {
        let bounds = Bounds {
            min: [0., 0., 5.],
            max: [2., 2., 5.],
        };
        let params = Parameters::default();
        let plan = SamplingPlan::new(bounds, params).unwrap();
        assert_eq!(plan.geometry_step_mm, None);
        let grid = plan.clone().with_geometry(Some(0.025)).unwrap();
        assert_eq!(grid.params, params);
        assert_eq!(grid.geometry_step_mm, Some(0.025));
        assert_eq!(grid.total(), plan.total());
        assert!(plan.with_geometry(Some(0.0)).is_err());
        let positive = Parameters {
            allowance_mm: 0.1,
            ..params
        };
        let positive_grid = SamplingPlan::new(bounds, positive)
            .unwrap()
            .with_geometry(Some(0.025))
            .unwrap();
        assert_eq!(positive_grid.params.allowance_mm, 0.1);
        assert!(
            positive_grid.engine_estimated_bytes(2).unwrap()
                > grid.engine_estimated_bytes(2).unwrap()
        );
    }

    #[test]
    fn grid_builds_real_raster_and_respects_cancellation() {
        let mut bytes = vec![0u8; 80];
        bytes.extend_from_slice(&2u32.to_le_bytes());
        for tri in [
            [[0.0f32, 0., 5.], [2., 0., 5.], [0., 2., 5.]],
            [[2., 2., 5.], [0., 2., 5.], [2., 0., 5.]],
        ] {
            bytes.extend_from_slice(&[0u8; 12]);
            for point in tri {
                for v in point {
                    bytes.extend_from_slice(&v.to_le_bytes());
                }
            }
            bytes.extend_from_slice(&[0u8; 2]);
        }
        let path = std::env::temp_dir().join(format!("lagucam-grid-{}.stl", uuid::Uuid::new_v4()));
        std::fs::write(&path, &bytes).unwrap();
        struct Cleanup(std::path::PathBuf);
        impl Drop for Cleanup {
            fn drop(&mut self) {
                let _ = std::fs::remove_file(&self.0);
            }
        }
        let _cleanup = Cleanup(path.clone());
        let bounds = Bounds {
            min: [0., 0., 5.],
            max: [2., 2., 5.],
        };
        let cutter = CutterGeometry::BallNose {
            diameter_model: 0.1,
        };
        let cancel = AtomicBool::new(false);
        for along_x in [true, false] {
            let plan = SamplingPlan::new(
                bounds,
                Parameters {
                    diameter: 0.1,
                    longitudinal: 0.3,
                    stepover: 0.4,
                    along_x,
                    pass_pattern: RasterPattern::Zigzag,
                    ..Default::default()
                },
            )
            .unwrap()
            .with_geometry(Some(0.025))
            .unwrap();
            let progress = AtomicUsize::new(0);
            let result = compute_with_workers(
                &path,
                bytes.len() as u64,
                2,
                &plan,
                cutter,
                None,
                &cancel,
                &progress,
                1,
            )
            .unwrap();
            assert_eq!(result.contacts, plan.total());
            assert_eq!(progress.load(Ordering::Relaxed), plan.total());
            let report = result.calculation_report.as_ref().unwrap();
            assert_eq!(report.engine(), "Z-grid");
            assert_eq!(report.workers, 1);
            assert_eq!(report.queries, plan.total());
            assert_eq!(report.hits, result.contacts);
            let text = report.full_text();
            for key in [
                "[CAM PARAMETERS]",
                "[CAM MEMORY]",
                "[ZGRID PERF]",
                "[ZGRID INDEX]",
                "[CAM ZGRID CONTACT]",
                "[CAM PERF]",
            ] {
                assert!(text.contains(key), "Falta {key} en el informe CAM");
            }
            assert!(
                result
                    .toolpath
                    .segments
                    .iter()
                    .flat_map(|s| s.points.iter())
                    .all(|p| p[2] == 5.0)
            );
            assert!(result.validation.is_structurally_valid());
            let cutters = [
                cutter,
                CutterGeometry::Flat {
                    diameter_model: 0.1,
                },
                CutterGeometry::BullNose {
                    diameter_model: 0.1,
                    corner_radius_model: 0.025,
                },
                CutterGeometry::VBit {
                    diameter_model: 0.1,
                    included_angle_deg: 90.0,
                },
                CutterGeometry::ConicalFlat {
                    diameter_model: 0.1,
                    tip_diameter_model: 0.025,
                    included_angle_deg: 60.0,
                },
                CutterGeometry::ConicalBall {
                    diameter_model: 0.1,
                    tip_sphere_radius_model: 0.025,
                    included_angle_deg: 60.0,
                },
            ];
            for geometry in cutters {
                for allowance in [0.0, 0.1] {
                    let configured = SamplingPlan::new(
                        bounds,
                        Parameters {
                            allowance_mm: allowance,
                            ..plan.params
                        },
                    )
                    .unwrap()
                    .with_geometry(Some(0.025))
                    .unwrap();
                    let result = compute_with_workers(
                        &path,
                        bytes.len() as u64,
                        2,
                        &configured,
                        geometry,
                        None,
                        &cancel,
                        &AtomicUsize::new(0),
                        1,
                    )
                    .unwrap();
                    assert_eq!(result.contacts, configured.total());
                    assert!(
                        result
                            .toolpath
                            .segments
                            .iter()
                            .flat_map(|s| s.points.iter())
                            .all(|p| (p[2] - (5.0 + allowance)).abs() < 1e-12)
                    );
                    assert!(result.validation.is_structurally_valid());
                }
            }
            let stopped = AtomicBool::new(true);
            assert!(
                compute_with_workers(
                    &path,
                    bytes.len() as u64,
                    2,
                    &plan,
                    cutter,
                    None,
                    &stopped,
                    &AtomicUsize::new(0),
                    1
                )
                .is_err()
            );
        }
    }

    #[test]
    fn zgrid_parallel_matches_single_worker_bitwise() {
        let mut bytes = vec![0u8; 80];
        bytes.extend_from_slice(&1u32.to_le_bytes());
        bytes.extend_from_slice(&[0u8; 12]);
        for p in [[0.0f32, 0.0, 5.0], [20.0, 0.0, 6.0], [0.0, 20.0, 7.0]] {
            for coordinate in p {
                bytes.extend_from_slice(&coordinate.to_le_bytes());
            }
        }
        bytes.extend_from_slice(&[0u8; 2]);
        let path =
            std::env::temp_dir().join(format!("lagucam-grid-workers-{}.stl", uuid::Uuid::new_v4()));
        std::fs::write(&path, &bytes).unwrap();
        struct Cleanup(std::path::PathBuf);
        impl Drop for Cleanup {
            fn drop(&mut self) {
                let _ = std::fs::remove_file(&self.0);
            }
        }
        let _cleanup = Cleanup(path.clone());
        let bounds = Bounds {
            min: [0., 0., 5.],
            max: [20., 20., 7.],
        };
        let cancel = AtomicBool::new(false);
        for pattern in [RasterPattern::Unidirectional, RasterPattern::Zigzag] {
            for allowance_mm in [0.0, 0.1] {
                let plan = SamplingPlan::new(
                    bounds,
                    Parameters {
                        diameter: 0.5,
                        longitudinal: 0.5,
                        stepover: 0.5,
                        allowance_mm,
                        pass_pattern: pattern,
                        ..Default::default()
                    },
                )
                .unwrap()
                .with_geometry(Some(0.025))
                .unwrap();
                for cutter in [
                    CutterGeometry::BallNose {
                        diameter_model: 0.5,
                    },
                    CutterGeometry::Flat {
                        diameter_model: 0.5,
                    },
                ] {
                    let p1 = AtomicUsize::new(0);
                    let p8 = AtomicUsize::new(0);
                    let a = compute_with_workers(
                        &path,
                        bytes.len() as u64,
                        1,
                        &plan,
                        cutter,
                        None,
                        &cancel,
                        &p1,
                        1,
                    )
                    .unwrap();
                    let b = compute_with_workers(
                        &path,
                        bytes.len() as u64,
                        1,
                        &plan,
                        cutter,
                        None,
                        &cancel,
                        &p8,
                        8,
                    )
                    .unwrap();
                    assert_eq!(a.toolpath, b.toolpath);
                    assert_eq!(a.linked, b.linked);
                    assert_eq!(a.contacts, b.contacts);
                    assert_eq!(p1.load(Ordering::Relaxed), plan.total());
                    assert_eq!(p8.load(Ordering::Relaxed), plan.total());
                    for (x, y) in a.toolpath.segments.iter().zip(&b.toolpath.segments) {
                        for (p, q) in x.points.iter().zip(&y.points) {
                            assert_eq!(p.map(f64::to_bits), q.map(f64::to_bits));
                        }
                    }
                    for (x, y) in a.linked.moves.iter().zip(&b.linked.moves) {
                        assert_eq!(x.from.map(f64::to_bits), y.from.map(f64::to_bits));
                        assert_eq!(x.to.map(f64::to_bits), y.to.map(f64::to_bits));
                    }
                }
            }
        }
    }

    #[cfg(windows)]
    #[test]
    fn parallel_matches_single_worker_raster_and_moves_bitwise() {
        let mut bytes = vec![0u8; 80];
        bytes.extend_from_slice(&1u32.to_le_bytes());
        bytes.extend_from_slice(&[0u8; 12]);
        for p in [[0.0f32, 0.0, 5.0], [20.0, 0.0, 6.0], [0.0, 20.0, 7.0]] {
            for coordinate in p {
                bytes.extend_from_slice(&coordinate.to_le_bytes());
            }
        }
        bytes.extend_from_slice(&[0u8; 2]);
        let path =
            std::env::temp_dir().join(format!("lagucam-workers-{}.stl", uuid::Uuid::new_v4()));
        std::fs::write(&path, &bytes).unwrap();
        struct Cleanup(std::path::PathBuf);
        impl Drop for Cleanup {
            fn drop(&mut self) {
                let _ = std::fs::remove_file(&self.0);
            }
        }
        let _cleanup = Cleanup(path.clone());
        let bounds = Bounds {
            min: [0., 0., 5.],
            max: [20., 20., 7.],
        };
        let cancel = AtomicBool::new(false);
        for pattern in [RasterPattern::Unidirectional, RasterPattern::Zigzag] {
            let plan = SamplingPlan::new(
                bounds,
                Parameters {
                    diameter: 0.5,
                    longitudinal: 0.5,
                    stepover: 0.5,
                    pass_pattern: pattern,
                    ..Default::default()
                },
            )
            .unwrap();
            for cutter in [
                CutterGeometry::BallNose {
                    diameter_model: 0.5,
                },
                CutterGeometry::Flat {
                    diameter_model: 0.5,
                },
            ] {
                let p1 = AtomicUsize::new(0);
                let p2 = AtomicUsize::new(0);
                let a = compute_with_workers(
                    &path,
                    bytes.len() as u64,
                    1,
                    &plan,
                    cutter,
                    None,
                    &cancel,
                    &p1,
                    1,
                )
                .unwrap();
                let b = compute_with_workers(
                    &path,
                    bytes.len() as u64,
                    1,
                    &plan,
                    cutter,
                    None,
                    &cancel,
                    &p2,
                    2,
                )
                .unwrap();
                assert_eq!(a.toolpath, b.toolpath);
                assert_eq!(a.linked, b.linked);
                assert_eq!(a.contacts, b.contacts);
                assert_eq!(p1.load(Ordering::Relaxed), plan.total());
                assert_eq!(p2.load(Ordering::Relaxed), plan.total());
                for (outcome, workers) in [(&a, 1usize), (&b, 2usize)] {
                    let report = outcome.calculation_report.as_ref().unwrap();
                    assert_eq!(report.engine(), "BVH");
                    assert_eq!(report.workers, workers);
                    assert_eq!(report.queries, plan.total());
                    assert_eq!(report.hits, outcome.contacts);
                    let text = report.full_text();
                    for key in [
                        "[CAM PARAMETERS]",
                        "[CAM MEMORY]",
                        "[CAM BVH]",
                        "[CAM CONTACT]",
                        "[CAM PERF]",
                    ] {
                        assert!(text.contains(key), "Falta {key} en el informe CAM");
                    }
                }
                for (x, y) in a.toolpath.segments.iter().zip(&b.toolpath.segments) {
                    for (p, q) in x.points.iter().zip(&y.points) {
                        assert_eq!(p.map(f64::to_bits), q.map(f64::to_bits));
                    }
                }
                for (x, y) in a.linked.moves.iter().zip(&b.linked.moves) {
                    assert_eq!(x.from.map(f64::to_bits), y.from.map(f64::to_bits));
                    assert_eq!(x.to.map(f64::to_bits), y.to.map(f64::to_bits));
                }
            }
        }
    }

    #[cfg(windows)]
    #[test]
    fn real_solver_preserves_contact_heights_but_reverses_second_pass() {
        // Triangulo horizontal grande: las cuatro consultas tienen contacto.
        let mut bytes = vec![0u8; 80];
        bytes.extend_from_slice(&1u32.to_le_bytes());
        bytes.extend_from_slice(&[0u8; 12]);
        for p in [[0.0f32, 0.0, 5.0], [100.0, 0.0, 5.0], [0.0, 100.0, 5.0]] {
            for v in p {
                bytes.extend_from_slice(&v.to_le_bytes());
            }
        }
        bytes.extend_from_slice(&[0u8; 2]);
        let path =
            std::env::temp_dir().join(format!("lagucam-raster-{}.stl", uuid::Uuid::new_v4()));
        std::fs::write(&path, &bytes).unwrap();
        struct Cleanup(std::path::PathBuf);
        impl Drop for Cleanup {
            fn drop(&mut self) {
                let _ = std::fs::remove_file(&self.0);
            }
        }
        let _cleanup = Cleanup(path.clone());

        let bounds = Bounds {
            min: [5.0, 5.0, 5.0],
            max: [15.0, 15.0, 5.0],
        };
        let mut params = Parameters {
            diameter: 4.0,
            longitudinal: 10.0,
            stepover: 10.0,
            ..Default::default()
        };
        let cutter = CutterGeometry::Flat {
            diameter_model: 4.0,
        };
        let cancel = AtomicBool::new(false);
        let normal = compute(
            &path,
            bytes.len() as u64,
            1,
            &SamplingPlan::new(bounds, params).unwrap(),
            cutter,
            None,
            &cancel,
            &AtomicUsize::new(0),
        )
        .unwrap();
        params.pass_pattern = RasterPattern::Zigzag;
        let alternating = compute(
            &path,
            bytes.len() as u64,
            1,
            &SamplingPlan::new(bounds, params).unwrap(),
            cutter,
            None,
            &cancel,
            &AtomicUsize::new(0),
        )
        .unwrap();
        assert_eq!(normal.contacts, alternating.contacts);
        assert_eq!(normal.contacts, 4);
        assert_eq!(normal.toolpath.segments.len(), 2);
        assert_eq!(alternating.toolpath.segments.len(), 2);
        assert_eq!(
            normal.toolpath.segments[0].points,
            alternating.toolpath.segments[0].points
        );
        let forward = &normal.toolpath.segments[1].points;
        let backwards = &alternating.toolpath.segments[1].points;
        assert_eq!(
            backwards,
            &forward.iter().copied().rev().collect::<Vec<_>>()
        );
        assert_eq!(alternating.toolpath.segments[1].first_sample, 1);
        assert!(
            backwards
                .iter()
                .all(|p| p[2].to_bits() == 5.0_f64.to_bits())
        );
    }
}

#[cfg(test)]
mod stock_and_plan_tests {
    use super::*;

    #[test]
    fn stock_top_is_not_ignored_and_invalid_stock_is_an_error() {
        let bounds = Bounds {
            min: [0.0, 0.0, 0.0],
            max: [10.0, 10.0, 4.0],
        };
        let plan = SamplingPlan::new(bounds, Parameters::default()).unwrap();
        assert_eq!(plan.reference_z, 4.0);
        let mut stock = crate::project::stock::Stock::from_bounds(&bounds);
        stock.size[2] = 12.0;
        let raised = plan.clone().with_stock(Some(&stock)).unwrap();
        assert_eq!(raised.reference_z, 12.0);
        stock.min[2] = f64::MAX;
        assert!(plan.with_stock(Some(&stock)).is_err());
    }
}

#[cfg(test)]
mod global_marker_tests {
    use super::*;

    #[test]
    fn markers_follow_first_and_last_move_even_with_two_zigzag_passes() {
        let rows = vec![
            vec![Some([0.0, 0.0, 1.0]), Some([1.0, 0.0, 1.0])],
            vec![Some([0.0, 1.0, 2.0]), Some([1.0, 1.0, 2.0])],
        ];
        let path =
            Toolpath::from_contact_grid_with_pattern(rows, 4, RasterPattern::Zigzag).unwrap();
        let movements = PlannedToolpath::from_toolpath(&path, 3.0, 2.0, 10.0).unwrap();
        assert_eq!(
            operation_marker_positions(&movements),
            Some(([0.0, 0.0, 13.0], [0.0, 1.0, 13.0]))
        );
        assert!(movements.moves.len() > 2);
    }

    #[test]
    fn empty_operation_has_no_start_or_finish_marker() {
        assert!(operation_marker_positions(&PlannedToolpath::default()).is_none());
    }
}

#[cfg(test)]
mod validation_integration_tests {
    use super::*;

    fn make_raster(with_cuts: bool) -> Toolpath {
        let points = if with_cuts {
            vec![vec![Some([0.0, 0.0, 1.0]), Some([1.0, 0.0, 1.5])]]
        } else {
            vec![vec![None, None]]
        };
        Toolpath::from_contact_grid_with_pattern(points, 2, RasterPattern::Unidirectional).unwrap()
    }

    fn test_outcome(with_cuts: bool) -> Outcome {
        let toolpath = make_raster(with_cuts);
        let linked = PlannedToolpath::from_toolpath(&toolpath, 4.0, 2.0, 10.0).unwrap();
        let validation = validate_planned_toolpath(&linked);
        Outcome {
            result_id: 0,
            calculation_report: None,
            toolpath,
            linked,
            validation,
            conditions: CuttingConditions::default(),
            contacts: if with_cuts { 2 } else { 0 },
            lines_count: 1,
            samples_per_line: 2,
        }
    }

    #[test]
    fn generated_cutting_path_has_a_report_and_ready_status() {
        let result = test_outcome(true);
        assert!(result.validation.is_structurally_valid());
        assert_eq!(result.validation.checked_moves, result.linked.moves.len());
        assert!(result.validation.cutting_moves > 0);
        assert_eq!(
            validation_operation_status(&result.validation),
            OperationStatus::Ready
        );
        assert_eq!(
            validation_label(&result.validation),
            "CORRECTA estructuralmente"
        );
    }

    #[test]
    fn invalid_toolpath_is_reported_without_changing_geometry() {
        let mut result = test_outcome(true);
        let untouched = result.linked.clone();
        result.linked.moves[0].to[0] += 1.0; // aproximacion oblicua, invalida
        result.validation = validate_planned_toolpath(&result.linked);
        assert_eq!(
            validation_operation_status(&result.validation),
            OperationStatus::Error
        );
        assert!(
            result
                .validation
                .issues
                .iter()
                .any(|x| x.move_index == Some(0))
        );
        assert_eq!(result.toolpath.contact_points, 2);
        assert_ne!(result.linked, untouched); // la alteracion proviene solo del test
    }

    #[test]
    fn no_cut_is_a_warning_and_never_marked_ready() {
        let result = test_outcome(false);
        assert!(result.validation.is_structurally_valid());
        assert_eq!(result.validation.cutting_moves, 0);
        assert_eq!(
            validation_operation_status(&result.validation),
            OperationStatus::NotCalculated
        );
        assert_eq!(
            validation_label(&result.validation),
            "SIN MECANIZADO (aviso)"
        );
    }

    #[test]
    fn nc_snapshot_shares_cam_outcome_without_copying_moves() {
        let mut panel = TestParallelPanel::default();
        let mut project = Project::default();
        project
            .operations
            .items
            .push(crate::project::operations::Operation {
                name: "snapshot".into(),
                active: true,
                visible: true,
                kind: crate::project::operations::OperationKind::ParallelTest(Default::default()),
                status: OperationStatus::Ready,
                tool_id: None,
                tool_number: None,
                toolpath_id: None,
            });
        panel.results.insert(0, Arc::new(test_outcome(true)));
        let snapshot = panel.nc_snapshot(&project, crate::nc_job::Scope::One(0));
        assert!(Arc::ptr_eq(&panel.results[&0], &snapshot.results[&0]));
        panel.results.clear();
        assert!(!snapshot.results[&0].linked.moves.is_empty());
    }

    #[test]
    fn report_is_kept_per_operation_and_reindexed_on_deletion() {
        let mut panel = TestParallelPanel::default();
        panel.results.insert(0, Arc::new(test_outcome(false)));
        panel.results.insert(1, Arc::new(test_outcome(true)));
        assert_eq!(panel.results[&0].validation.cutting_moves, 0);
        assert_eq!(panel.results[&1].validation.cutting_moves, 1);
        panel.operation_deleted(0);
        assert_eq!(panel.results.len(), 1);
        assert_eq!(panel.results[&0].validation.cutting_moves, 1);
    }
}
