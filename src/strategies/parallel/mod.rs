//! Nucleo del acabado paralelo: muestreo, contactos BVH/Z-grid y trayectoria neutral.
//! Sin interfaz, sin NC y sin simulacion de material.
pub(crate) mod editor;
pub(crate) mod job;
pub mod params;
pub(crate) mod result;

use self::params::ParallelTestParameters as Parameters;
use self::result::{ParallelCalculationReport, ParallelResultDetails, ParallelTimings};
use crate::project::operations::AreaXY;
use crate::{
    cam_geometry_cache::{CachedSource, GeometryCache},
    cam_results::CamResult,
    project::cam_provenance::CamProvenance,
    stl::Bounds,
    strategies::StrategyResultDetails,
    task_progress::PhaseProgress,
    tools::cam_adapter::ResolvedCutter,
};
use cam_libre_visor::cam_contract::{CamOperationView, CuttingConditions};
use cam_libre_visor::cam_geometry::{
    contact_solver::{ContactQuery, ContactSolver, CutterGeometry},
    service::ContactEngineLimits,
    stl::{BuildControl, GeometryAffine},
    zgrid::{Grid, GridContactStats, GridSource, PhaseBank},
};
#[cfg(test)]
use cam_libre_visor::toolpath::RasterPattern;
use cam_libre_visor::toolpath::{ContactRasterBuilder, Toolpath};
use cam_libre_visor::toolpath_links::PlannedToolpath;
use cam_libre_visor::toolpath_validation::validate_planned_toolpath_cancelable;
use std::{
    fs,
    path::Path,
    sync::atomic::{AtomicBool, AtomicUsize, Ordering},
    thread,
    time::Duration,
};

// Estimacion conservadora por consulta: segmentos, puntos, movimientos y Vec.
// No es un limite de RSS; el presupuesto efectivo se obtiene de las preferencias.
const CAM_ESTIMATED_BYTES_PER_QUERY: usize = 384;
const MIB: usize = 1024 * 1024;
pub(crate) const GIB: f64 = 1073741824.0;
pub(crate) const CAM_PHASES: &[&str] = &[
    "Comprobando entradas",
    "Preparando geometría",
    "Contactos y ensamblado",
    "Finalizando trayectoria",
    "Validando trayectoria",
];
pub(crate) const CAM_CONTACT_PHASE: usize = 2;

// Cache acotada para el BVH: politica de localidad, no limite de RAM del motor.
const CACHE_BYTES: usize = 32 * MIB;

#[derive(Clone, Debug)]
pub(crate) struct SamplingPlan {
    params: Parameters,
    conditions: CuttingConditions,
    clearance_mm: f64,
    geometry_step_mm: Option<f64>,
    memory_budget: usize,
    model_bounds: Bounds,
    bounds: Bounds,
    pub(crate) lines: usize,
    pub(crate) samples: usize,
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
        Self::for_project(bounds, params, None, crate::project::DEFAULT_CLEARANCE_MM)
    }

    pub(crate) fn for_project(
        bounds: Bounds,
        params: Parameters,
        area_xy: Option<AreaXY>,
        clearance_mm: f64,
    ) -> Result<Self, String> {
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
        if let Some(area) = area_xy {
            area.validate()?;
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
            conditions: CuttingConditions::default(),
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

    /// Captura F/S de la operacion junto al trabajo, no de los parametros geometricos.
    pub(crate) fn with_conditions(mut self, conditions: CuttingConditions) -> Result<Self, String> {
        conditions.validate_optional().map_err(|e| e.to_string())?;
        self.conditions = conditions;
        Ok(self)
    }

    /// Captura las preferencias efectivas sin acoplarlas a la estrategia.
    pub(crate) fn with_geometry(mut self, step: Option<f64>) -> Result<Self, String> {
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

    pub(crate) fn memory_log(&self, triangles: u32) -> Result<String, String> {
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

    pub(crate) fn estimated_bytes(&self, triangles: u32) -> Result<usize, String> {
        self.path_bytes()
            .checked_add(self.engine_estimated_bytes(triangles)?)
            .ok_or_else(|| "Estimacion CAM fuera de rango".into())
    }

    pub(crate) fn with_memory_budget(
        mut self,
        budget: usize,
        triangles: u32,
    ) -> Result<Self, String> {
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
    pub(crate) fn with_stock(
        mut self,
        stock: Option<&crate::project::stock::Stock>,
    ) -> Result<Self, String> {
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

    pub(crate) fn total(&self) -> usize {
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
) -> Result<CamResult, String> {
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
pub(crate) fn compute_cached(
    path: &Path,
    expected_size: u64,
    expected_triangles: u32,
    plan: &SamplingPlan,
    cutter: CutterGeometry,
    affine: Option<GeometryAffine>,
    cancelled: &AtomicBool,
    progress: &AtomicUsize,
    cache: Option<(&CamProvenance, &mut Option<GeometryCache>)>,
    phases: Option<&PhaseProgress>,
) -> Result<CamResult, String> {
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
) -> Result<CamResult, String> {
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
    cache: Option<(&CamProvenance, &mut Option<GeometryCache>)>,
    phases: Option<&PhaseProgress>,
) -> Result<CamResult, String> {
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
        *slot = Some(GeometryCache {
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
    let calculation_report = ParallelCalculationReport::new(
        plan,
        expected_triangles,
        cutter,
        workers,
        contacts,
        ParallelTimings {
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
    let StrategyResultDetails::Parallel(details) = &mut outcome.details else {
        return Err("Resultado inesperado: se esperaba acabado paralelo".into());
    };
    details.calculation_report = Some(calculation_report);
    Ok(outcome)
}

pub(crate) fn ensure_geometry_supported(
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
) -> Result<(CamResult, f64, f64), String> {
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
    let validation = validate_planned_toolpath_cancelable(&linked, || {
        if cancelled.load(Ordering::Relaxed) {
            Err("Calculo cancelado".to_owned())
        } else {
            Ok(())
        }
    })?;
    let conditions = plan.conditions;
    // La misma trayectoria validada y sus datos F/S forman la vista CAM comun.
    // La vista NO cambia ni recalcula movimientos; la salida sigue en mm/modelo.
    CamOperationView::new(&linked, &validation, conditions)
        .map_err(|e| format!("Condiciones CAM invalidas: {e}"))?;
    let validation_secs = validation_start.elapsed().as_secs_f64();
    Ok((
        CamResult {
            linked,
            validation,
            conditions,
            details: StrategyResultDetails::Parallel(ParallelResultDetails {
                calculation_report: None,
                toolpath,
                contacts,
                lines_count: plan.lines,
                samples_per_line: plan.samples,
            }),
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
    mut cache: Option<(&CamProvenance, &mut Option<GeometryCache>)>,
    phases: Option<&PhaseProgress>,
) -> Result<CamResult, String> {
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
        *slot = Some(GeometryCache {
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
    let calculation_report = ParallelCalculationReport::new(
        plan,
        expected_triangles,
        cutter,
        workers,
        contacts,
        ParallelTimings {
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
    let StrategyResultDetails::Parallel(details) = &mut outcome.details else {
        return Err("Resultado inesperado: se esperaba acabado paralelo".into());
    };
    details.calculation_report = Some(calculation_report);
    Ok(outcome)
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
    fn plan_captures_operation_conditions_without_changing_samples() {
        let baseline = SamplingPlan::new(bounds(), Parameters::default()).unwrap();
        let conditions = CuttingConditions {
            feed_mm_min: Some(1234.25),
            spindle_rpm: Some(8765.5),
        };
        let plan = baseline.clone().with_conditions(conditions).unwrap();
        assert_eq!(plan.conditions, conditions);
        assert_eq!(plan.total(), baseline.total());
        assert_eq!(plan.xy(0, 0), baseline.xy(0, 0));
        assert!(
            baseline
                .with_conditions(CuttingConditions {
                    feed_mm_min: Some(0.0),
                    spindle_rpm: None
                })
                .is_err()
        );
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
            stepover: 4.0,
            longitudinal: 3.0,
            ..Default::default()
        };
        let xy = AreaXY {
            x_min: 2.,
            x_max: 7.,
            y_min: 12.,
            y_max: 15.,
        };
        let plan = SamplingPlan::for_project(
            Bounds {
                min: [0., 10., -4.],
                max: [10., 16., 9.],
            },
            p,
            Some(xy),
            crate::project::DEFAULT_CLEARANCE_MM,
        )
        .unwrap();
        assert_eq!((plan.lines, plan.samples), (2, 3));
        assert_eq!(plan.xy(0, 0), [2.0, 12.0]);
        assert_eq!(plan.xy(1, 2), [7.0, 15.0]);
    }

    #[test]
    fn area_outside_stl_is_not_silently_clipped() {
        let xy = AreaXY {
            x_min: -1.,
            x_max: 7.,
            y_min: 12.,
            y_max: 15.,
        };
        assert!(
            SamplingPlan::for_project(
                Bounds {
                    min: [0., 10., -4.],
                    max: [10., 16., 9.]
                },
                Parameters::default(),
                Some(xy),
                crate::project::DEFAULT_CLEARANCE_MM,
            )
            .unwrap_err()
            .contains("limites")
        );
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
            let nominal_z = original
                .details
                .parallel()
                .expect("Resultado de acabado paralelo")
                .toolpath
                .segments[0]
                .points[0][2];
            let roughing_z = roughing
                .details
                .parallel()
                .expect("Resultado de acabado paralelo")
                .toolpath
                .segments[0]
                .points[0][2];
            assert_eq!(
                roughing
                    .details
                    .parallel()
                    .expect("Resultado de acabado paralelo")
                    .toolpath
                    .raster_passes,
                roughing
                    .details
                    .parallel()
                    .expect("Resultado de acabado paralelo")
                    .lines_count
            );
            assert_eq!(
                roughing
                    .details
                    .parallel()
                    .expect("Resultado de acabado paralelo")
                    .toolpath
                    .samples_per_pass,
                roughing
                    .details
                    .parallel()
                    .expect("Resultado de acabado paralelo")
                    .samples_per_line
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
            assert_eq!(
                result
                    .details
                    .parallel()
                    .expect("Resultado de acabado paralelo")
                    .contacts,
                plan.total()
            );
            assert_eq!(progress.load(Ordering::Relaxed), plan.total());
            let report = result
                .details
                .parallel()
                .expect("Resultado de acabado paralelo")
                .calculation_report
                .as_ref()
                .unwrap();
            assert_eq!(report.engine(), "Z-grid");
            assert_eq!(report.workers, 1);
            assert_eq!(report.queries, plan.total());
            assert_eq!(
                report.hits,
                result
                    .details
                    .parallel()
                    .expect("Resultado de acabado paralelo")
                    .contacts
            );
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
                    .details
                    .parallel()
                    .expect("Resultado de acabado paralelo")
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
                    assert_eq!(
                        result
                            .details
                            .parallel()
                            .expect("Resultado de acabado paralelo")
                            .contacts,
                        configured.total()
                    );
                    assert!(
                        result
                            .details
                            .parallel()
                            .expect("Resultado de acabado paralelo")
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
                    assert_eq!(
                        a.details
                            .parallel()
                            .expect("Resultado de acabado paralelo")
                            .toolpath,
                        b.details
                            .parallel()
                            .expect("Resultado de acabado paralelo")
                            .toolpath
                    );
                    assert_eq!(a.linked, b.linked);
                    assert_eq!(
                        a.details
                            .parallel()
                            .expect("Resultado de acabado paralelo")
                            .contacts,
                        b.details
                            .parallel()
                            .expect("Resultado de acabado paralelo")
                            .contacts
                    );
                    assert_eq!(p1.load(Ordering::Relaxed), plan.total());
                    assert_eq!(p8.load(Ordering::Relaxed), plan.total());
                    for (x, y) in a
                        .details
                        .parallel()
                        .expect("Resultado de acabado paralelo")
                        .toolpath
                        .segments
                        .iter()
                        .zip(
                            &b.details
                                .parallel()
                                .expect("Resultado de acabado paralelo")
                                .toolpath
                                .segments,
                        )
                    {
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
                assert_eq!(
                    a.details
                        .parallel()
                        .expect("Resultado de acabado paralelo")
                        .toolpath,
                    b.details
                        .parallel()
                        .expect("Resultado de acabado paralelo")
                        .toolpath
                );
                assert_eq!(a.linked, b.linked);
                assert_eq!(
                    a.details
                        .parallel()
                        .expect("Resultado de acabado paralelo")
                        .contacts,
                    b.details
                        .parallel()
                        .expect("Resultado de acabado paralelo")
                        .contacts
                );
                assert_eq!(p1.load(Ordering::Relaxed), plan.total());
                assert_eq!(p2.load(Ordering::Relaxed), plan.total());
                for (outcome, workers) in [(&a, 1usize), (&b, 2usize)] {
                    let report = outcome
                        .details
                        .parallel()
                        .expect("Resultado de acabado paralelo")
                        .calculation_report
                        .as_ref()
                        .unwrap();
                    assert_eq!(report.engine(), "BVH");
                    assert_eq!(report.workers, workers);
                    assert_eq!(report.queries, plan.total());
                    assert_eq!(
                        report.hits,
                        outcome
                            .details
                            .parallel()
                            .expect("Resultado de acabado paralelo")
                            .contacts
                    );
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
                for (x, y) in a
                    .details
                    .parallel()
                    .expect("Resultado de acabado paralelo")
                    .toolpath
                    .segments
                    .iter()
                    .zip(
                        &b.details
                            .parallel()
                            .expect("Resultado de acabado paralelo")
                            .toolpath
                            .segments,
                    )
                {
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
        assert_eq!(
            normal
                .details
                .parallel()
                .expect("Resultado de acabado paralelo")
                .contacts,
            alternating
                .details
                .parallel()
                .expect("Resultado de acabado paralelo")
                .contacts
        );
        assert_eq!(
            normal
                .details
                .parallel()
                .expect("Resultado de acabado paralelo")
                .contacts,
            4
        );
        assert_eq!(
            normal
                .details
                .parallel()
                .expect("Resultado de acabado paralelo")
                .toolpath
                .segments
                .len(),
            2
        );
        assert_eq!(
            alternating
                .details
                .parallel()
                .expect("Resultado de acabado paralelo")
                .toolpath
                .segments
                .len(),
            2
        );
        assert_eq!(
            normal
                .details
                .parallel()
                .expect("Resultado de acabado paralelo")
                .toolpath
                .segments[0]
                .points,
            alternating
                .details
                .parallel()
                .expect("Resultado de acabado paralelo")
                .toolpath
                .segments[0]
                .points
        );
        let forward = &normal
            .details
            .parallel()
            .expect("Resultado de acabado paralelo")
            .toolpath
            .segments[1]
            .points;
        let backwards = &alternating
            .details
            .parallel()
            .expect("Resultado de acabado paralelo")
            .toolpath
            .segments[1]
            .points;
        assert_eq!(
            backwards,
            &forward.iter().copied().rev().collect::<Vec<_>>()
        );
        assert_eq!(
            alternating
                .details
                .parallel()
                .expect("Resultado de acabado paralelo")
                .toolpath
                .segments[1]
                .first_sample,
            1
        );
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
