//! Adaptador de ejecucion de desbaste Z. El nucleo no conoce Project ni CamJob.
use super::{
    StrategyResultDetails,
    rough_z_geometry::{
        LevelInputs,
        contours::{ComplementLimits, ComplementParameters},
        entries::{EntryFallback, EntryLimits, EntryParameters},
        material::{MaterialLimits, MaterialParameters},
        multilevel::{LayerLimits, LayerParameters, LayeredPlan, plan_grid, plan_sections},
        passes::{PassAxis, PassLimits, PassParameters},
        planning::{PassSense, PlanningLimits},
        turns::{TurnLimits, TurnParameters},
        with_trace_sink,
    },
    rough_z_neutral::convert_layered_plan,
    rough_z_params::{
        MaterialSource, RoughZCalculationInputs, RoughZDirection, RoughZEntry, RoughZSense,
    },
    rough_z_physical::RoughZPhysicalInputs,
};
use crate::{
    cam_execution::CamJob,
    cam_material_prefix::CamMaterialPrefix,
    cam_results::{CamResult, NcExportPolicy},
    cam_session::CamSession,
    project::{Project, cam_provenance::CamProvenance, operations::OperationKind},
    tools::model::ToolLibrary,
};
use cam_libre_visor::{
    cam_contract::CuttingConditions,
    cam_geometry::{service::ContactEngineLimits, tool_profile::CutterProfile},
    cam_material::MaterialLimits as PrefixLimits,
};
use std::{
    path::Path,
    sync::atomic::{AtomicBool, Ordering},
};

// Politica provisional de integracion, no limites de maquina ni recomendaciones de corte.
// La resolucion se fija como en el laboratorio; nunca se degrada para caber en memoria.
// Si cambian las constantes que afectan a la trayectoria, revisar CALCULATION_VERSION.
const BOUNDARY_MM: f64 = 0.01;
const PHASES: &[&str] = &["Preparar geometría", "Planificar capas", "Validar trayectoria"];
const RESIDUAL_PHASES: &[&str] = &[
    "Material CAM previo",
    "Preparar geometría", "Planificar capas",
    "Validar trayectoria",
];
const MIB: usize = 1024 * 1024;
// Reserva presupuestaria base para planificacion y conversion, escalada por
// geometria. No es una medicion ni un limite estricto del RSS.
const PLANNING_RESERVE: usize = 192 * MIB;
const MIN_ENGINE_BYTES: usize = 32 * MIB;

#[derive(Debug)]
pub(crate) struct RoughZResultDetails {
    pub(crate) removed_mm3: Option<f64>,
    pub(crate) unresolved_mm2: f64,
    pub(crate) incomplete: bool,
    pub(crate) pending_access: Option<(usize, String)>,
    pub(crate) blocked_slot: Option<[f64; 3]>,
    pub(crate) slot_report: Option<std::path::PathBuf>,
    pub(crate) levels: usize,
    pub(crate) main_passes: usize,
    pub(crate) complements: usize,
    pub(crate) raised_transfers: usize,
    pub(crate) global_transfers: usize,
}

fn parameters(input: RoughZCalculationInputs, clearance_z: f64) -> Result<LayerParameters, String> {
    let p = input.parameters;
    p.validate()?;
    let recovery = p.max_step_percent / 2.0;
    if !recovery.is_finite() || recovery <= 0.0 || !clearance_z.is_finite() {
        return Err("Parametros internos Z no representables".into());
    }
    let axis = match p.direction {
        RoughZDirection::X => PassAxis::X,
        RoughZDirection::Y => PassAxis::Y,
    };
    let sense = match p.sense {
        RoughZSense::Unidirectional => PassSense::Unidirectional,
        RoughZSense::Bidirectional => PassSense::Bidirectional,
    };
    let fallback = match p.entry {
        RoughZEntry::None => EntryFallback::None,
        RoughZEntry::Vertical => EntryFallback::Vertical,
        RoughZEntry::Ramp {
            length_mm,
            max_drop_per_pass_mm,
        } => EntryFallback::Ramp {
            length_mm,
            max_drop_per_pass_mm,
        },
        RoughZEntry::Helix {
            radius_mm,
            max_drop_per_turn_mm,
        } => EntryFallback::Helix {
            radius_mm,
            max_drop_per_turn_mm,
            chord_error_mm: BOUNDARY_MM,
        },
    };
    Ok(LayerParameters {
        passes: PassParameters {
            axis,
            max_step_percent: p.max_step_percent,
            boundary_resolution_mm: 0.05,
        },
        material: MaterialParameters {
            cell_mm: 0.25,
            load_sample_mm: 0.5,
            boundary_resolution_mm: BOUNDARY_MM,
        },
        sense,
        turns: TurnParameters {
            min_radius_mm: 0.5,
            chord_error_mm: BOUNDARY_MM,
            max_link_length_mm: 50.0,
        },
        entries: EntryParameters {
            prefer_lateral: p.prefer_lateral,
            max_lateral_mm: 18.0,
            fallback,
            approach_z_mm: clearance_z,
            max_axial_mm: p.max_axial_mm,
            boundary_resolution_mm: BOUNDARY_MM,
        },
        complements: ComplementParameters {
            contour: p.contour,
            contour_cell_mm: 0.5,
            recovery_step_percent: recovery,
            feed: input.feed_parameters(),
        },
        void_height_percent: p.void_height_percent,
    })
}

/// Presupuestos finitos calculados a partir de las entradas reales. Los valores
/// del laboratorio son minimos de trabajo, no limites de tamano de pieza.
fn grid_count(span: f64, step: f64) -> Result<usize, String> {
    if !span.is_finite() || span <= 0.0 || !step.is_finite() || step <= 0.0 {
        return Err("Dimensiones o resolucion Z invalidas".into());
    }
    let n = (span / step).ceil().max(1.0);
    if !n.is_finite() || n >= usize::MAX as f64 {
        return Err("Dimension de calculo Z fuera de rango".into());
    }
    Ok(n as usize)
}

fn budget_mul(a: usize, b: usize) -> Result<usize, String> {
    a.checked_mul(b)
        .ok_or_else(|| "Presupuesto Z fuera de rango".into())
}

fn budget_add(a: usize, b: usize) -> Result<usize, String> {
    a.checked_add(b)
        .ok_or_else(|| "Presupuesto Z fuera de rango".into())
}

fn limits(
    budget: usize,
    triangles: u32,
    inputs: LevelInputs<'_>,
    p: LayerParameters,
) -> Result<(ContactEngineLimits, LayerLimits), String> {
    if triangles == 0 {
        return Err("STL Z sin triangulos".into());
    }
    let stock = inputs.stock;
    let nx = grid_count(stock.max[0] - stock.min[0], p.material.cell_mm)?;
    let ny = grid_count(stock.max[1] - stock.min[1], p.material.cell_mm)?;
    let cells = budget_mul(nx, ny)?;
    let radius = CutterProfile::new(inputs.cutter, 0.0)?.radius();
    let pitch = 2.0 * radius * (p.passes.max_step_percent / 100.0);
    // La caja de centros coincide con la envolvente candidata del nucleo.
    let wlo = [inputs.workspace.x_min, inputs.workspace.y_min];
    let whi = [inputs.workspace.x_max, inputs.workspace.y_max];
    let span: [f64; 2] = std::array::from_fn(|i| {
        let lo = (stock.min[i].max(inputs.operation.min[i]) - radius).max(wlo[i] + radius);
        let hi = (stock.max[i].min(inputs.operation.max[i]) + radius).min(whi[i] - radius);
        hi - lo
    });
    let [x, y] = span;
    if !x.is_finite() || !y.is_finite() || x <= 0.0 || y <= 0.0 {
        return Err("Sin espacio XY para centros de herramienta Z".into());
    }
    let (along, across) = match p.passes.axis {
        PassAxis::X => (x, y),
        PassAxis::Y => (y, x),
    };
    // La reticula de recuperacion usa el menor paso entre ambas familias.
    let recovery_pitch = 2.0 * radius * (p.complements.recovery_step_percent / 100.0);
    let rows = grid_count(across, pitch.min(recovery_pitch))?;
    let samples = budget_mul(rows, grid_count(along, p.material.load_sample_mm)?)?;
    let levels = grid_count(
        stock.max[2].min(inputs.operation.max[2]) - stock.min[2].max(inputs.operation.min[2]),
        p.entries.max_axial_mm,
    )?;
    let (offsets, contour_cells) = if p.complements.contour {
        let offsets = if inputs.radial_reserve_mm == 0.0 {
            1
        } else {
            grid_count(
                inputs.radial_reserve_mm,
                2.0 * radius * p.passes.max_step_percent / 100.0,
            )?
        };
        let coarse = budget_mul(
            grid_count(x, p.complements.contour_cell_mm)?,
            grid_count(y, p.complements.contour_cell_mm)?,
        )?;
        let fine = budget_mul(
            grid_count(x, p.complements.contour_cell_mm * 0.5)?,
            grid_count(y, p.complements.contour_cell_mm * 0.5)?,
        )?;
        // Reservar los offsets intermedios y la capa final refinada. No hacer
        // depender la resolucion de contorno de un tope fijo de laboratorio.
        (offsets, budget_add(budget_mul(offsets - 1, coarse)?, fine)?)
    } else {
        (1, 0)
    };
    let scale = 1_usize
        .max(cells.div_ceil(200_000))
        .max(contour_cells.div_ceil(200_000))
        .max(rows.div_ceil(1000))
        .max(samples.div_ceil(200_000));
    // Los limites por nivel se escalan por el dominio; los acumulados de la
    // trayectoria tambien por la profundidad. No son predicciones de consultas.
    let total_scale = budget_mul(scale, levels.div_ceil(10).max(1))?;
    let per = |n| budget_mul(n, scale);
    let total = |n| budget_mul(n, total_scale);
    let max_moves = total(100_000)?;
    // Reserva prudente de trabajo basada en la politica anterior escalada.
    // Los movimientos acumulados adicionales conviven con la conversion neutral.
    // No constituye una cuota estricta de RSS ni un calculo exacto de pico RAM.
    let extra_moves = max_moves - per(100_000)?;
    let reserve = budget_add(per(PLANNING_RESERVE)?, budget_mul(extra_moves, 256)?)?;
    let engine_bytes = budget.checked_sub(reserve)
        .filter(|&b| b >= MIN_ENGINE_BYTES)
        .ok_or_else(|| format!("Presupuesto de memoria Z insuficiente: {} celdas, reserva estimada {} MiB + motor minimo 32 MiB; disponibles {} MiB", cells, reserve.div_ceil(MIB), budget / MIB))?;
    crate::diagnostics::record(format!(
        "[CAM Z BUDGET] heights={}x{} cells={} contour_cells={} rows={} levels={} scale={} total_scale={} planning_MiB={} engine_MiB={}",
        nx,
        ny,
        cells,
        contour_cells,
        rows,
        levels,
        scale,
        total_scale,
        reserve.div_ceil(MIB),
        engine_bytes / MIB
    ));
    Ok((
        ContactEngineLimits {
            max_triangles: triangles as usize,
            max_accounted_bytes: engine_bytes,
            cache_bytes: (engine_bytes / 8).min(32 * MIB),
        },
        LayerLimits {
            passes: PassLimits {
                max_rows: per(1000)?.max(rows),
                max_queries: per(2_000_000)?,
                max_edges: per(100_000)?,
            },
            material: MaterialLimits {
                max_cells: per(200_000)?.max(cells),
                max_cell_visits: per(10_000_000)?,
                max_samples: per(30_000)?,
                max_geometry_queries: per(2_000_000)?,
                max_saved_segments: per(200_000)?,
            },
            planning: PlanningLimits {
                max_intervals: per(20_000)?,
                max_previews: per(50_000)?,
            },
            turns: TurnLimits {
                max_points_per_link: per(3000)?,
                max_geometry_queries: per(5_000_000)?,
                max_previews: per(50_000)?,
            },
            entries: EntryLimits {
                max_points_per_entry: per(5000)?,
                max_geometry_queries: per(5_000_000)?,
                max_candidates: per(200_000)?,
            },
            complements: ComplementLimits {
                max_contour_layers: 20.max(offsets),
                max_grid_cells: per(200_000)?.max(contour_cells),
                max_paths: per(2000)?,
                max_points_per_path: per(2000)?,
                max_previews: per(30_000)?,
                max_residual_samples: per(200_000)?.max(cells),
                max_feed_samples: per(200_000)?.max(samples),
            },
            max_levels: 256.max(budget_add(levels, 2)?),
            max_moves,
            max_height_cell_visits: total(100_000_000)?,
            max_transfer_queries: total(2_000_000)?,
        },
    ))
}

fn finish(
    plan: LayeredPlan,
    floor_z: f64,
    clearance_z: f64,
    conditions: CuttingConditions,
    cancel: &AtomicBool,
) -> Result<CamResult, String> {
    let (linked, validation) = convert_layered_plan(&plan, floor_z, clearance_z, cancel)?;
    // Solo diagnosticos pequenos; no publicar la rejilla nominal de material ni
    // una segunda copia de la trayectoria. El simulador recibe NC interpretado.
    use super::rough_z_geometry::multilevel::LayerStatus;
    let details = RoughZResultDetails {
        removed_mm3: plan.layers.iter().filter_map(|l| l.quality.removed_mm3)
            .reduce(|a,b| a+b).filter(|v| v.is_finite()),
        pending_access: match plan.status {
            LayerStatus::AccessResidual { pending, .. } | LayerStatus::SlotBlocked { pending, .. } if pending != 0 => {
                let mut locations = plan
                    .layers
                    .iter()
                    .filter(|l| l.deferred != 0 || l.entry_not_found != 0);
                let mut samples = locations
                    .by_ref()
                    .take(3)
                    .map(|l| {
                        let z = l.z_mm;
                        match l.pending_xy {
                            Some([x, y]) => format!("X{x:.2} Y{y:.2} Z{z:.2}"),
                            None => format!("Z{z:.2}"),
                        }
                    })
                    .collect::<Vec<_>>()
                    .join(" · ");
                if locations.next().is_some() {
                    samples.push_str(" …");
                }
                Some((pending, samples))
            }
            _ => None,
        },
        blocked_slot: match plan.status {
            LayerStatus::SlotBlocked { z_mm, pt, .. } => Some([pt[0], pt[1], z_mm]),
            _ => None,
        },
        slot_report: None,
        unresolved_mm2: plan
            .layers
            .iter()
            .map(|l| l.residual.unresolved_estimate_mm2)
            .sum(),
        incomplete: matches!(
            plan.status,
            LayerStatus::Incomplete | LayerStatus::AccessResidual { .. } | LayerStatus::SlotBlocked { .. }
        ),
        levels: plan.layers.len(),
        main_passes: plan.layers.iter().map(|l| l.main_passes).sum(),
        complements: plan.layers.iter().map(|l| l.complements).sum(),
        raised_transfers: plan.raised_transfers,
        global_transfers: plan.global_transfers,
    };
    if cancel.load(Ordering::Relaxed) {
        return Err("Calculo Z cancelado".into());
    }
    Ok(CamResult {
        linked,
        validation,
        conditions,
        export_policy: if matches!(plan.status, LayerStatus::SlotBlocked { .. }) {
            NcExportPolicy::SimulationPreview
        } else {
            NcExportPolicy::SimulationOnly
        },
        details: StrategyResultDetails::RoughZ(details),
    })
}

// Captura temporal de desarrollo: el nucleo sigue sin conocer UI ni archivos.
std::thread_local! {
    static Z_REPORT: std::cell::RefCell<Option<std::io::BufWriter<std::fs::File>>> = const {std::cell::RefCell::new(None)};
}
#[path = "quality.rs"]
mod quality;
struct ZReport;
impl ZReport {
    fn start() -> Self {
        let file = std::env::var_os("USERPROFILE")
            .or_else(|| std::env::var_os("HOME"))
            .map(std::path::PathBuf::from)
            .map(|p| p.join("Desktop").join("LaguCAM_0.1.302_desbaste_Z.txt"))
            .ok_or_else(|| "No se encuentra el escritorio".to_string())
            .and_then(|p| std::fs::File::create(p).map_err(|e| e.to_string()));
        match file {
            Ok(f) => Z_REPORT.with(|slot| *slot.borrow_mut() = Some(std::io::BufWriter::new(f))),
            Err(e) => crate::diagnostics::record(format!("No se pudo crear informe Z: {e}")),
        }
        z_report_line(concat!(
            "LaguCAM ",
            env!("CARGO_PKG_VERSION"),
            " Rough Z nominal por secciones; sin certificacion axial por barrido"
        ));
        Self
    }
}
impl Drop for ZReport {
    fn drop(&mut self) {
        use std::io::Write as _;
        Z_REPORT.with(|slot| {
            if let Some(mut f) = slot.borrow_mut().take() {
                if let Err(e) = f.flush() {
                    crate::diagnostics::record(format!("Error informe Z: {e}"));
                }
            }
        });
    }
}
fn z_report_line(line: &str) {
    use std::io::Write as _;
    Z_REPORT.with(|slot| {
        let mut slot = slot.borrow_mut();
        if let Some(f) = slot.as_mut() {
            if let Err(e) = writeln!(f, "{line}") {
                *slot = None;
                crate::diagnostics::record(format!("Error informe Z: {e}"));
            }
        }
    });
}

pub(super) fn start(
    cam: &mut CamSession,
    index: usize,
    project: &mut Project,
    stl_path: Option<&Path>,
    library: &ToolLibrary,
    ctx: &egui::Context,
) -> Result<(), String> {
    if cam.calculation_running() {
        return Err("Ya hay un calculo CAM en curso".into());
    }
    if !cfg!(windows) {
        return Err("Desbaste Z: proteccion de STL no implementada en esta plataforma".into());
    }
    let op = project
        .operations
        .items
        .get(index)
        .ok_or("Operacion Z inexistente")?;
    let OperationKind::RoughZ(p) = &op.kind else {
        return Err("La operacion no es de desbaste Z".into());
    };
    let conditions = op.conditions;
    let path = stl_path.ok_or("No hay un STL de origen disponible")?;
    let physical = RoughZPhysicalInputs::resolve(
        project,
        op.area,
        path,
        library,
        op.tool_id.as_deref(),
        *p,
        conditions,
    )?;
    let model = project.model.as_ref().ok_or("Falta el STL del proyecto")?;
    let params = parameters(physical.calculation, physical.clearance_z)?;
    let residual =
        physical.calculation.parameters.material == MaterialSource::PreviousActiveOperations;
    let mut budget = cam.memory().budget_bytes()?;
    let (prefix, height_bytes) = if residual {
        // La rejilla es propia del material CAM, no de la resolucion del visor NC.
        let cells = [
            grid_count(
                physical.stock.max[0] - physical.stock.min[0],
                params.material.cell_mm,
            )?,
            grid_count(
                physical.stock.max[1] - physical.stock.min[1],
                params.material.cell_mm,
            )?,
        ];
        let n = budget_mul(cells[0], cells[1])?;
        let height_bytes = budget_mul(n, std::mem::size_of::<f64>())?;
        // Reserva estimada adicional para estado de entrada, copia nominal e indice de filas.
        // No reducir la resolucion para ajustar memoria; conservar el presupuesto Z restante.
        budget = budget
            .checked_sub(budget_mul(n, 128)?)
            .ok_or("Presupuesto insuficiente para material CAM previo Z")?;
        let prefix = CamMaterialPrefix::capture(
            project,
            index,
            cam.results(),
            library,
            cam.geometry_step_mm(),
            cells,
        )?;
        (Some(prefix), height_bytes)
    } else {
        (None, 0)
    };
    let (engine, limits) = limits(budget, model.triangles, physical.level_inputs(), params)?;
    let grid_step = cam.geometry_step_mm();
    let expected_grid_triangles = model.triangles as usize;
    let expected_grid_size = model.size_bytes;
    // Reserva compartida con la rasterizacion (lotes, lector y trabajadores).
    // Una vez construido el indice, esta reserva cubre los intervalos temporales.
    let grid_workspace = 24 * MIB;
    let grid_budget = if grid_step.is_some() {
        engine
            .max_accounted_bytes
            .checked_sub(grid_workspace)
            .filter(|&b| b > 0)
            .ok_or("Presupuesto insuficiente para geometria Z-grid")?
    } else {
        0
    };
    let grid_interval_cap = grid_workspace / 128;
    // La ruta por secciones no construye el motor de contacto. Su reserva
    // geometrica disponible se destina a bandas e indice de proyeccion superior.
    // No constituye un limite global del proceso; la reserva de planificacion
    // y la reserva adicional de material previo se mantienen.
    let projection_budget_bytes = engine.max_accounted_bytes;
    let provenance = CamProvenance::capture_with_material(
        project,
        index,
        &physical.source_path,
        physical.tool.signature.clone(),
        cam.geometry_step_mm(),
        prefix.as_ref().map(CamMaterialPrefix::identity),
    )?;
    // Conservar solo una geometria Z-grid compatible con la procedencia.
    let geometry_cache = if grid_step.is_some() {
        cam.prepare_geometry_cache(&provenance);
        cam.take_geometry_cache()
            .filter(|entry| crate::cam_geometry_cache::grid_cache_fits(&entry.source, grid_budget))
    } else {
        drop(cam.take_geometry_cache());
        None
    };
    let repaint = ctx.clone();
    let job = CamJob::start(
        "lagucam-rough-z",
        if residual { RESIDUAL_PHASES } else { PHASES },
        // El total de capas se conoce al preparar la geometría.
        usize::MAX,
        0,
        provenance,
        geometry_cache,
        move |provenance, cache, cancel, _progress, phases| {
            let development = cfg!(debug_assertions);
            let _report = development.then(ZReport::start);
            let started_quality = std::time::Instant::now();
            let result: Result<CamResult, String> = (|| {
                if cancel.load(Ordering::Relaxed) {
                    return Err("Calculo Z cancelado".into());
                }
                if !provenance.source_samples_current() {
                    return Err("El STL cambio antes del calculo Z".into());
                }
                // Calcular en el hilo cancelable, no en la UI. Liberar los Arc del prefijo
                // al terminar el barrido; la procedencia conserva solo sus identidades.
                let material = match prefix {
                    Some(prefix) => {
                        let state = prefix.calculate(
                            PrefixLimits {
                                max_height_bytes: height_bytes,
                                max_cell_visits: limits.max_height_cell_visits,
                            },
                            cancel,
                        )?;
                        z_report_line(&format!(
                            "[CAM Z TRACE] MATERIAL_INPUT cells={:?} source=previous_active",
                            state.cells()
                        ));
                        phases.advance(1);
                        Some(state)
                    }
                    None => None,
                };
                let input = physical.level_inputs_with_material(material.as_ref())?;
                let layer_phase = if residual { 2 } else { 1 };
                let progress = |done: usize, total: usize, z: f64| {
                    if done == 0 { phases.advance(layer_phase); }
                    phases.layer(layer_phase, done, total, z);
                };
                // Dominio geometrico seleccionado; planificador y ejecutor Z comunes.
                let mut slot_report = None;
                let (svg, plan) = with_trace_sink(z_report_line, || {
                    if let Some(step) = grid_step {
                        use crate::cam_geometry_cache::{
                            CachedSource, GeometryCache, prepare_zgrid, take_matching_source,
                        };
                        use std::sync::Arc;
                        let started = std::time::Instant::now();
                        let available = std::thread::available_parallelism().map_or(1, |n| n.get());
                        let workers = std::env::var("LAGUCAM_CAM_THREADS").ok()
                            .and_then(|v| v.parse::<usize>().ok())
                            .unwrap_or(available).clamp(1, 8);
                        let cached = take_matching_source(cache, provenance);
                        let (source, hit, _) = prepare_zgrid(
                            &physical.source_path, step, grid_budget,
                            Some(physical.affine), cancel, workers, cached,
                        )?;
                        source.check_source()?;
                        if source.triangles() != expected_grid_triangles
                            || source.source_len() != expected_grid_size
                        {
                            return Err("Identidad STL distinta al proyecto en Z-grid".into());
                        }
                        for line in source.preparation_diagnostics().lines() {
                            z_report_line(line);
                        }
                        z_report_line(&format!(
                            "[CAM Z TRACE] ZGRID_PREPARE cache_hit={hit} workers={workers} budget_bytes={grid_budget} grid_bytes={} elapsed_s={:.6}",
                            source.grid().bytes(), started.elapsed().as_secs_f64(),
                        ));
                        let source = Arc::new(source);
                        let mut slot_preview = None;
                        let planned = plan_grid(&source, input, params, limits, grid_interval_cap, &progress, &mut slot_preview, cancel);
                        source.check_source()?;
                        if let Some(preview) = slot_preview {
                            if cancel.load(Ordering::Relaxed) { return Err("Calculo Z cancelado".into()); }
                            if !provenance.source_samples_current() { return Err("El STL cambio durante el calculo Z".into()); }
                            // Diagnostico disponible tambien en release y si falla la primera capa.
                            match quality::save_slot_preview(&preview, cancel) {
                                Ok(path) => {
                                    z_report_line(&format!("SLOT_VIEW {}", path.display()));
                                    crate::diagnostics::record(format!("Ranurado Z: {}", path.display()));
                                    slot_report = Some(path);
                                }
                                Err(e) => {
                                    z_report_line(&format!("SLOT_VIEW_ERROR {e}"));
                                    crate::diagnostics::record(format!("No se pudo guardar diagnostico de ranurado: {e}"));
                                }
                            }
                        }
                        let plan = planned.map_err(|e| match &slot_report {
                            Some(path) => format!("{e}. Diagnóstico: {}", path.display()),
                            None => e,
                        })?;
                        let source = Arc::try_unwrap(source)
                            .map_err(|_| "Referencia geometrica Z-grid retenida")?;
                        *cache = Some(GeometryCache {
                            provenance: provenance.clone(),
                            source: CachedSource::Grid(source),
                        });
                        // El SVG de secciones originales solo pertenece al modo vectorial.
                        Ok((String::new(), plan))
                    } else {
                        plan_sections(
                            &physical.source_path,
                            physical.affine,
                            input,
                            params,
                            limits,
                            projection_budget_bytes,
                            &progress,
                            cancel,
                        )
                    }
                })
                .map_err(|error| {
                    z_report_line(&format!("[CAM Z TRACE] SLICE_ERROR {error}"));
                    error
                })?;
                if !provenance.source_samples_current() {
                    return Err("El STL cambio durante el calculo Z".into());
                }
                // SVG auxiliar optativo: nunca determina la trayectoria CAM.
                if grid_step.is_some() && std::env::var_os("LAGUCAM_Z_SLICE_SVG").is_some() {
                    z_report_line("SLICE_VIEW unavailable_in_zgrid_mode");
                } else if let Some(path) = std::env::var_os("LAGUCAM_Z_SLICE_SVG") {
                    let path = std::path::PathBuf::from(path);
                    let saved = (|| -> Result<(), String> {
                        if cancel.load(Ordering::Relaxed) {
                            return Err("Calculo Z cancelado".into());
                        }
                        if !path.is_absolute()
                            || path.extension().and_then(|v| v.to_str()) != Some("svg")
                        {
                            return Err("Ruta SVG absoluta con extension .svg requerida".into());
                        }
                        let mut output = std::fs::OpenOptions::new()
                            .write(true)
                            .create_new(true)
                            .open(&path)
                            .map_err(|e| e.to_string())?;
                        std::io::Write::write_all(&mut output, svg.as_bytes())
                            .map_err(|e| e.to_string())?;
                        Ok(())
                    })();
                    match saved {
                        Ok(()) => crate::diagnostics::record(format!(
                            "[CAM Z TRACE] SLICE_VIEW {}",
                            path.display()
                        )),
                        Err(error) => crate::diagnostics::record(format!(
                            "[CAM Z TRACE] SLICE_VIEW_ERROR {error}"
                        )),
                    };
                }
                let residual: f64 = plan
                    .layers
                    .iter()
                    .map(|l| l.residual.unresolved_estimate_mm2)
                    .sum();
                phases.advance(layer_phase + 1);
                let metrics = development.then(|| quality::measure(
                    &plan, &physical, grid_step, material.as_ref().map(|m| m.upper_z()),
                    started_quality.elapsed().as_secs_f64(), cancel,
                ));
                let mut outcome = finish(
                    plan,
                    physical.floor_z,
                    physical.clearance_z,
                    conditions,
                    cancel,
                )?;
                if !provenance.source_samples_current() {
                    return Err("El STL cambio durante el calculo Z".into());
                }
                if let StrategyResultDetails::RoughZ(details) = &mut outcome.details {
                    details.slot_report = slot_report;
                }
                z_report_line(&format!(
                    "[CAM Z TRACE] PLANAR_PUBLISH levels={} moves={} residual_sum_mm2={residual:.6} policy={:?} collision_check=none axial_certification=none",
                    match &outcome.details {
                        StrategyResultDetails::RoughZ(d) => d.levels,
                        _ => 0,
                    },
                    outcome.linked.moves.len(),
                    outcome.export_policy,
                ));
                if let Some(metrics) = metrics && !cancel.load(Ordering::Relaxed) {
                    match metrics.and_then(quality::save) {
                        Ok(path) => z_report_line(&format!("QUALITY {}", path.display())),
                        Err(e) => {
                            z_report_line(&format!("QUALITY_ERROR {e}"));
                            crate::diagnostics::record(format!("Informe de calidad Z: {e}"));
                        }
                    }
                }
                Ok(outcome)
            })();
            match &result {
                Ok(outcome) if outcome.is_partial_preview() => z_report_line("RESULT PARTIAL: ranurado sostenido; solo diagnostico"),
                Ok(_) => z_report_line("RESULT OK"),
                Err(e) => z_report_line(&format!("RESULT ERROR: {e}")),
            }
            result
        },
        move || repaint.request_repaint(),
    )?;
    cam.accept_job(index, job, project)?;
    ctx.request_repaint();
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::super::{
        rough_z_geometry::{
            material::{MaterialAreas, ResidualBreakdown},
            multilevel::{LayerMove, LayerRecord, LayerStatus, MoveKind},
        },
        rough_z_params::RoughZParameters,
    };
    use super::*;

    fn conditions() -> CuttingConditions {
        CuttingConditions {
            feed_mm_min: Some(1234.0),
            spindle_rpm: Some(5000.0),
        }
    }

    #[test]
    fn rough_z_job_maps_parameters_and_feeds() {
        let p = RoughZParameters {
            direction: RoughZDirection::Y,
            sense: RoughZSense::Unidirectional,
            max_step_percent: 36.0,
            max_axial_mm: 1.5,
            reduced_feed_percent: 45.0,
            prefer_lateral: false,
            entry: RoughZEntry::Helix {
                radius_mm: 2.2,
                max_drop_per_turn_mm: 0.3,
            },
            entry_feed_mm_min: 175.0,
            contour: false,
            void_height_percent: 80.0,
            void_feed_mm_min: 2600.0,
            ..Default::default()
        };
        let c = RoughZCalculationInputs::capture(p, conditions()).unwrap();
        let mapped = parameters(c, 12.0).unwrap();
        assert_eq!(mapped.passes.axis, PassAxis::Y);
        assert_eq!(mapped.passes.max_step_percent, 36.0);
        assert_eq!(mapped.sense, PassSense::Unidirectional);
        assert_eq!(mapped.entries.approach_z_mm, 12.0);
        assert_eq!(mapped.entries.max_axial_mm, 1.5);
        assert!(!mapped.entries.prefer_lateral);
        assert!(
            matches!(mapped.entries.fallback, EntryFallback::Helix { radius_mm, max_drop_per_turn_mm, chord_error_mm } if radius_mm == 2.2 && max_drop_per_turn_mm == 0.3 && chord_error_mm == BOUNDARY_MM)
        );
        assert!(!mapped.complements.contour);
        assert_eq!(mapped.complements.recovery_step_percent, 18.0);
        assert_eq!(mapped.complements.feed, c.feed_parameters());
        assert_eq!(mapped.void_height_percent, 80.0);
        for entry in [
            RoughZEntry::None,
            RoughZEntry::Vertical,
            RoughZEntry::Ramp {
                length_mm: 8.0,
                max_drop_per_pass_mm: 0.5,
            },
        ] {
            let mapped = parameters(
                RoughZCalculationInputs::capture(RoughZParameters { entry, ..p }, conditions())
                    .unwrap(),
                12.0,
            )
            .unwrap();
            match (entry, mapped.entries.fallback) {
                (RoughZEntry::None, EntryFallback::None)
                | (RoughZEntry::Vertical, EntryFallback::Vertical) => {}
                (
                    RoughZEntry::Ramp {
                        length_mm: a,
                        max_drop_per_pass_mm: b,
                    },
                    EntryFallback::Ramp {
                        length_mm: c,
                        max_drop_per_pass_mm: d,
                    },
                ) => assert_eq!((a, b), (c, d)),
                _ => panic!("Alternativa de entrada no conservada"),
            }
        }
    }

    fn budget_fixture(size: [f64; 3]) -> LevelInputs<'static> {
        use super::super::rough_z_geometry::MaterialInput;
        use cam_libre_visor::{
            cam_geometry::tool_profile::CutterGeometry,
            cam_inputs::{AreaXY, Bounds},
        };
        let stock = Bounds {
            min: [0.0, 0.0, -size[2]],
            max: [size[0], size[1], 0.0],
        };
        LevelInputs {
            stock,
            operation: stock,
            workspace: AreaXY {
                x_min: -10.0,
                x_max: size[0] + 10.0,
                y_min: -10.0,
                y_max: size[1] + 10.0,
            },
            obstacles: &[],
            cutter: CutterGeometry::Flat {
                diameter_model: 6.0,
            },
            allowance_mm: 0.0,
            radial_reserve_mm: 0.0,
            z_mm: -size[2],
            material: MaterialInput::Original,
        }
    }

    fn budget_parameters() -> LayerParameters {
        parameters(
            RoughZCalculationInputs::capture(RoughZParameters::default(), conditions()).unwrap(),
            10.0,
        )
        .unwrap()
    }

    #[test]
    fn rough_z_job_budget_is_finite_and_rejects_insufficient_memory() {
        let p = budget_parameters();
        let small = || budget_fixture([8.0, 6.0, 1.0]);
        assert!(limits(PLANNING_RESERVE + MIN_ENGINE_BYTES - 1, 1, small(), p).is_err());
        assert!(limits(512 * MIB, 0, small(), p).is_err());
        let (engine, layer) = limits(512 * MIB, 123, small(), p).unwrap();
        assert_eq!(engine.max_triangles, 123);
        assert_eq!(engine.max_accounted_bytes + PLANNING_RESERVE, 512 * MIB);
        assert!(engine.cache_bytes <= engine.max_accounted_bytes);
        assert_eq!(layer.max_levels, 256);
        assert_eq!(layer.max_moves, 100_000);
        let (_, unlimited) = limits(isize::MAX as usize, 123, small(), p).unwrap();
        assert_eq!(unlimited.material.max_cells, layer.material.max_cells);
        assert_eq!(unlimited.max_moves, layer.max_moves);
    }

    #[test]
    fn rough_z_job_budget_accepts_200_by_200_without_coarsening() {
        let p = budget_parameters();
        let (engine, layer) =
            limits(1024 * MIB, 123, budget_fixture([200.0, 200.0, 10.0]), p).unwrap();
        assert_eq!(p.material.cell_mm, 0.25);
        assert_eq!(p.complements.contour_cell_mm, 0.5);
        assert_eq!(
            grid_count(200.0, p.material.cell_mm).unwrap().pow(2),
            640_000
        );
        assert!(layer.material.max_cells >= 640_000);
        assert!(layer.complements.max_residual_samples >= 640_000);
        // 206 x 206 mm: area de centros con radio nominal de 3 mm.
        assert!(layer.complements.max_grid_cells >= 824 * 824);
        assert!(layer.passes.max_queries > 2_000_000);
        assert!(layer.max_moves > 100_000);
        assert!(engine.max_accounted_bytes >= MIN_ENGINE_BYTES);
        let low = limits(256 * MIB, 123, budget_fixture([200.0, 200.0, 10.0]), p).unwrap_err();
        assert!(low.contains("640000 celdas"));
    }

    #[test]
    fn rough_z_job_budget_scales_depth_and_checks_overflow() {
        let p = budget_parameters();
        let (_, shallow) = limits(1024 * MIB, 1, budget_fixture([8.0, 6.0, 1.0]), p).unwrap();
        let (_, deep) = limits(1024 * MIB, 1, budget_fixture([8.0, 6.0, 300.0]), p).unwrap();
        assert!(deep.max_levels >= 300);
        assert!(deep.max_moves > shallow.max_moves);
        assert!(deep.max_height_cell_visits > shallow.max_height_cell_visits);
        assert!(grid_count(f64::MAX, 0.25).is_err());
        assert!(budget_mul(usize::MAX, 2).is_err());
        assert!(budget_add(usize::MAX, 1).is_err());
    }

    fn nominal(status: LayerStatus) -> LayeredPlan {
        let points = [
            [0.0, 0.0, 10.0],
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 0.0, 10.0],
        ];
        let kinds = [MoveKind::Entry, MoveKind::Cut, MoveKind::Lift];
        let moves = (0..3)
            .map(|i| LayerMove {
                from_mm: points[i],
                to_mm: points[i + 1],
                kind: kinds[i],
                feed_mm_min: [200.0, 617.0, 2500.0][i],
                stop_after: i == 2,
            })
            .collect();
        LayeredPlan {
            start_mm: Some(points[0]),
            moves,
            layers: vec![LayerRecord {
                quality: Default::default(),
                z_mm: 0.0,
                step_mm: 1.0,
                moves: 0..3,
                main_passes: 1,
                complements: 0,
                deferred: 0,
                pending_xy: None,
                entry_not_found: 0,
                remaining: MaterialAreas {
                    estimate_mm2: 0.0,
                    possible_mm2: 0.0,
                },
                residual: ResidualBreakdown::default(),
            }],
            status,
            height_cells: [1, 1],
            upper_z_mm: vec![0.0],
            raised_transfers: 0,
            global_transfers: 0,
            height_cell_visits: 1,
            transfer_queries: 1,
        }
    }

    #[test]
    fn rough_z_job_complete_only_and_simulation_only() {
        let token = AtomicBool::new(false);
        let result = finish(
            nominal(LayerStatus::ReachedFloor),
            0.0,
            10.0,
            conditions(),
            &token,
        )
        .unwrap();
        assert!(result.is_simulation_eligible());
        assert!(!result.is_nc_eligible());
        assert_eq!(result.export_policy, NcExportPolicy::SimulationOnly);
        assert_eq!(result.linked.moves[1].feed_mm_min, Some(617.0));
        assert!(result.linked.moves[2].stop_after);
        let mut preview = nominal(LayerStatus::Incomplete);
        preview.layers[0].residual.unresolved_estimate_mm2 = 2.5;
        let preview = finish(preview, 0.0, 10.0, conditions(), &token).unwrap();
        assert!(preview.is_simulation_eligible());
        assert!(!preview.is_nc_eligible());
        assert_eq!(preview.export_policy, NcExportPolicy::SimulationOnly);
        assert!(
            matches!(result.details, StrategyResultDetails::RoughZ(ref d) if d.levels == 1 && d.main_passes == 1)
        );
        assert!(
            finish(
                nominal(LayerStatus::Blocked { z_mm: 0.0 }),
                0.0,
                10.0,
                conditions(),
                &token
            )
            .is_err()
        );
        token.store(true, Ordering::Relaxed);
        assert!(
            finish(
                nominal(LayerStatus::ReachedFloor),
                0.0,
                10.0,
                conditions(),
                &token
            )
            .is_err()
        );
    }

    #[test]
    fn rough_z_job_slot_prefix_is_a_diagnostic_preview() {
        let token = AtomicBool::new(false);
        let result = finish(
            nominal(LayerStatus::SlotBlocked { z_mm: -1., pt: [2., 3.], pending: 0 }),
            -1., 10., conditions(), &token,
        ).unwrap();
        assert!(result.is_simulation_eligible());
        assert!(!result.is_nc_eligible());
        assert!(result.is_partial_preview());
        assert_eq!(result.linked.reference_z, 0.);
        assert!(matches!(result.details, StrategyResultDetails::RoughZ(ref d)
            if d.incomplete && d.blocked_slot == Some([2., 3., -1.])));
    }

    // El mismo resultado publicado alimenta el post y la simulación individual.
    #[cfg(windows)]
    #[test]
    fn rough_z_job_project_dispatch_nc_simulation_and_cancellation() {
        use crate::{
            project::{
                model::ModelReference,
                operations::{OperationArea, OperationStatus},
                stock::Stock,
            },
            stl::Bounds,
            tools::model::{Tool, ToolGeometry, ToolKind},
        };
        use std::{
            io::Write,
            path::PathBuf,
            time::{Duration, Instant},
        };
        struct Temp(PathBuf);
        impl Drop for Temp {
            fn drop(&mut self) {
                let _ = std::fs::remove_file(&self.0);
            }
        }
        let tmp =
            Temp(std::env::temp_dir().join(format!("lagucam-z-job-{}.stl", uuid::Uuid::new_v4())));
        {
            let mut f = std::fs::File::create(&tmp.0).unwrap();
            f.write_all(&[0_u8; 80]).unwrap();
            f.write_all(&12_u32.to_le_bytes()).unwrap();
            let v = [
                [0.0_f32, 0.0, -4.0],
                [8.0, 0.0, -4.0],
                [8.0, 6.0, -4.0],
                [0.0, 6.0, -4.0],
                [0.0, 0.0, -3.0],
                [8.0, 0.0, -3.0],
                [8.0, 6.0, -3.0],
                [0.0, 6.0, -3.0],
            ];
            for face in [
                [0, 2, 1],
                [0, 3, 2],
                [4, 5, 6],
                [4, 6, 7],
                [0, 1, 5],
                [0, 5, 4],
                [1, 2, 6],
                [1, 6, 5],
                [2, 3, 7],
                [2, 7, 6],
                [3, 0, 4],
                [3, 4, 7],
            ] {
                f.write_all(&[0_u8; 12]).unwrap();
                for i in face {
                    for x in v[i] {
                        f.write_all(&x.to_le_bytes()).unwrap();
                    }
                }
                f.write_all(&[0_u8; 2]).unwrap();
            }
        }
        let bounds = Bounds {
            min: [0.0, 0.0, -4.0],
            max: [8.0, 6.0, -3.0],
        };
        let mut project = Project {
            model: Some(ModelReference {
                name: "base.stl".into(),
                bounds,
                raw_bounds: bounds,
                triangles: 12,
                size_bytes: 684,
            }),
            stock: Some(Stock {
                min: [0.0, 0.0, -1.0],
                size: [8.0, 6.0, 1.0],
                visible: true,
            }),
            clearance_mm: 5.0,
            ..Default::default()
        };
        project.workspace.margins = [5.0; 4];
        let mut library = ToolLibrary::default();
        let mut tool = Tool::blank(ToolKind::Flat);
        tool.name = "Plana Z".into();
        tool.geometry = ToolGeometry::Flat {
            cutting_diameter_mm: 2.0,
        };
        tool.cutting_length_mm = 15.0;
        tool.shank_diameter_mm = 2.0;
        tool.total_length_mm = 30.0;
        let id = library.add(tool).unwrap();
        let index = project.operations.add_new().unwrap();
        let op = &mut project.operations.items[index];
        op.kind = OperationKind::RoughZ(RoughZParameters {
            entry: RoughZEntry::Vertical,
            contour: false,
            ..Default::default()
        });
        op.area = OperationArea::Stock;
        op.tool_id = Some(id);
        op.conditions = conditions();
        let ctx = egui::Context::default();
        let mut cam = CamSession::default();
        let run = |cam: &mut CamSession, project: &mut Project| {
            super::super::calculate_operation(cam, index, project, Some(&tmp.0), &library, &ctx)
                .unwrap();
        };
        let wait = |cam: &mut CamSession, project: &mut Project| {
            let t = Instant::now();
            while cam.calculation_running() {
                cam.poll(project, &library);
                assert!(
                    t.elapsed() < Duration::from_secs(90),
                    "Tiempo de prueba Z agotado"
                );
                if cam.calculation_running() {
                    std::thread::sleep(Duration::from_millis(10));
                }
            }
        };
        run(&mut cam, &mut project);
        wait(&mut cam, &mut project);
        assert_eq!(
            project.operations.items[index].status,
            OperationStatus::Ready,
            "{}",
            cam.calculation_message()
        );
        assert!(cam.results().simulation_result(index).is_some());
        assert!(cam.results().nc_result(index).is_none());
        let (text, initial, signature) = crate::nc_export_ui::NcExportUi::playback_for_operation(
            index,
            &project,
            cam.results(),
            &crate::post_ui::PostUi::test_default(),
        )
        .unwrap();
        let tool = library.get(&signature.tool_id).unwrap();
        crate::nc_playback_ui::NcPlaybackUi::assert_material_removed(
            &text, initial, &project, tool,
        );
        assert!(cam.results().nc_result(index).is_none());
        let mut panel = crate::cam_panel::CamPanel::default();
        panel.result_published(&mut cam, index, &project, false);
        assert!(cam.calculation_message().contains("Desbaste Z"));
        cam.set_geometry(Some(0.5), &mut project, &library);
        run(&mut cam, &mut project);
        wait(&mut cam, &mut project);
        assert_eq!(
            project.operations.items[index].status,
            OperationStatus::Ready,
            "{}",
            cam.calculation_message()
        );
        assert!(cam.results().simulation_result(index).is_some());
        assert!(cam.results().nc_result(index).is_none());
        let rows = cam.results().result_rows(index).unwrap();
        assert!(rows.iter().any(|(k, v)| *k == "Retirado estimado" && v.ends_with("cm³")));
        assert!(rows.iter().any(|(k, _)| *k == "Capas"));
        run(&mut cam, &mut project);
        cam.cancel_current_calculation();
        wait(&mut cam, &mut project);
        assert!(cam.results().get(&index).is_none());
        assert!(cam.results().result_rows(index).is_none());
        assert_eq!(
            project.operations.items[index].status,
            OperationStatus::NotCalculated
        );
    }
}
