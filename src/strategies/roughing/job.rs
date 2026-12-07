//! Adaptacion de desbaste a la ejecucion CAM comun, sin editor propio.
use super::{
    geometry::{self, RoughingWorkPlan},
    params::RoughingParameters,
    result::RoughingResultDetails,
};
use crate::strategies::StrategyResultDetails;
use crate::{
    cam_execution::CamJob,
    cam_geometry_cache::{CachedSource, GeometryCache},
    cam_results::CamResult,
    cam_session::CamSession,
    project::{Project, cam_provenance::CamProvenance},
    tools::{cam_adapter::resolve_cutter, model::ToolLibrary},
};
use cam_libre_visor::{
    cam_contract::CuttingConditions,
    cam_geometry::{
        contact_solver::{ContactSolver, CutterGeometry},
        service::ContactEngineLimits,
        stl::GeometryAffine,
        zgrid::GridSource,
    },
};
use std::{
    path::Path,
    sync::atomic::{AtomicBool, Ordering},
};

const MIB: usize = 1024 * 1024;
const PHASES: &[&str] = &[
    "Planificar recursos",
    "Preparar geometria",
    "Consultar contactos",
    "Clasificar filas y generar movimientos",
    "Validar y finalizar",
];

pub(crate) fn start(
    cam: &mut CamSession,
    index: usize,
    project: &mut Project,
    stl_path: Option<&Path>,
    library: &ToolLibrary,
    ctx: &egui::Context,
    params: RoughingParameters,
) -> Result<(), String> {
    if cam.calculation_running() {
        return Err("Ya hay un calculo CAM en curso".into());
    }
    let op = project
        .operations
        .items
        .get(index)
        .ok_or("Operacion inexistente")?;
    let depth_mm = op.area.roughing_depth(project)?;
    let conditions = op.conditions;
    conditions.validate_optional().map_err(|e| e.to_string())?;
    let tool = resolve_cutter(library, op.tool_id.as_deref(), 1.0)?;
    tool.ensure_supported()?;
    let CutterGeometry::Flat { diameter_model } = tool.cutter else {
        return Err("El desbaste por niveles requiere una fresa plana".into());
    };
    let model = project
        .model
        .as_ref()
        .ok_or("No hay un modelo STL cargado")?;
    let stock = project.stock.as_ref().ok_or("Falta configurar el bruto")?;
    stock.validate().map_err(str::to_owned)?;
    let p = params.to_geometry(
        depth_mm,
        stock.min,
        stock.max().ok_or("Bruto invalido")?,
        model.bounds.max[2],
        diameter_model,
        project.clearance_mm,
    )?;
    let path = stl_path.ok_or("No hay un STL de origen disponible")?;
    let step = cam.geometry_step_mm();
    let provenance = CamProvenance::capture(project, index, path, tool.signature.clone(), step)?;
    let affine = if project.model_transform.is_identity() {
        None
    } else {
        Some(project.model_transform.affine(&model.raw_bounds)?)
    };
    let triangles = model.triangles as usize;
    let size = model.size_bytes;
    let total_budget = cam.memory().budget_bytes()?;
    cam.prepare_geometry_cache(&provenance);
    let path = path.to_path_buf();
    let repaint = ctx.clone();
    let job = CamJob::start(
        "lagucam-roughing",
        PHASES,
        usize::MAX,
        1,
        provenance,
        cam.take_geometry_cache(),
        move |stamp, cache, cancel, _, phases| {
            // Validar el plan de recursos antes de reservar geometria. Con
            // memoria sin limite, el recuento Z puede ser grande: fuera de UI.
            let work = RoughingWorkPlan::new(p, total_budget, cancel)?;
            let budget = work.geometry_budget(total_budget)?;
            phases.advance(1);
            let result = calculate(
                &path, size, triangles, &work, conditions, step, affine, budget, stamp, cache,
                cancel, phases,
            )?;
            let mut result = result;
            if cancel.load(Ordering::Relaxed) {
                return Err("Calculo cancelado".into());
            }
            phases.advance(5);
            if let StrategyResultDetails::Roughing(ref mut details) = result.details {
                let snapshot = phases.snapshot();
                details.phase_seconds = std::array::from_fn(|i| {
                    snapshot
                        .completed_seconds(i)
                        .expect("Fase de desbaste completada")
                });
                details.elapsed_seconds = details.phase_seconds.iter().sum();
            }
            Ok(result)
        },
        move || repaint.request_repaint(),
    )?;
    cam.accept_job(index, job, project)?;
    ctx.request_repaint();
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn calculate(
    path: &Path,
    size: u64,
    triangles: usize,
    work: &RoughingWorkPlan,
    conditions: CuttingConditions,
    step: Option<f64>,
    affine: Option<GeometryAffine>,
    budget: usize,
    stamp: &CamProvenance,
    cache: &mut Option<GeometryCache>,
    cancel: &AtomicBool,
    phases: &crate::task_progress::PhaseProgress,
) -> Result<CamResult, String> {
    if cancel.load(Ordering::Relaxed) || !stamp.source_samples_current() {
        return Err("Calculo cancelado o STL cambiado".into());
    }
    let cached = cache
        .take()
        .filter(|entry| entry.provenance.same_target_geometry(stamp));
    let (plan, source) = if let Some(step) = step {
        // Reservar el buffer de lectura y repartir el resto entre rejilla y kernel.
        let available = budget
            .checked_sub(16 * MIB)
            .ok_or("Presupuesto Z-grid insuficiente")?;
        let grid_budget = available / 2;
        let source = match cached.map(|entry| entry.source) {
            Some(CachedSource::Grid(source))
                if source.grid().bytes() <= grid_budget && source.check_source().is_ok() =>
            {
                source
            }
            _ => GridSource::open(path, step, grid_budget, affine, cancel)?,
        };
        if source.source_len() != size || source.triangles() != triangles {
            return Err("El STL no coincide con el modelo abierto".into());
        }
        let kernel_budget = available
            .checked_sub(source.grid().bytes())
            .ok_or("Presupuesto de kernel insuficiente")?;
        phases.advance(2);
        let plan =
            geometry::compute_zgrid(source.grid(), work, kernel_budget, cancel, Some(phases))?;
        source.check_source()?;
        (plan, CachedSource::Grid(source))
    } else {
        let limits = ContactEngineLimits {
            max_triangles: u32::MAX as usize,
            max_accounted_bytes: budget,
            cache_bytes: 8 * MIB,
        };
        let reused = match cached.map(|entry| entry.source) {
            Some(CachedSource::Bvh(mut solver, mut report)) => match solver.prepare_reuse(limits) {
                Ok(memory) => {
                    report.memory = memory;
                    Some((solver, report))
                }
                Err(_) => None,
            },
            _ => None,
        };
        let (mut solver, report) = match reused {
            Some(pair) => pair,
            None => match affine {
                Some(matrix) => ContactSolver::open_stl_transformed(path, limits, cancel, matrix),
                None => ContactSolver::open_stl(path, limits, cancel),
            }
            .map_err(|e| e.to_string())?,
        };
        if report.triangles != triangles {
            return Err("El STL no coincide con el modelo abierto".into());
        }
        phases.advance(2);
        let plan = geometry::compute_bvh(&mut solver, work, cancel, Some(phases))?;
        solver.release_read_cache();
        (plan, CachedSource::Bvh(solver, report))
    };
    if cancel.load(Ordering::Relaxed) || !stamp.source_samples_current() {
        return Err("Calculo cancelado o STL cambiado".into());
    }
    let result = CamResult {
        linked: plan.path,
        validation: plan.validation,
        conditions,
        details: StrategyResultDetails::Roughing(RoughingResultDetails {
            geometry_step_mm: step,
            skipped_interior: plan.skipped_interior,
            elapsed_seconds: 0.0,
            phase_seconds: [0.0; 5],
            queries: work.counts().0,
            row_levels: work.counts().1,
        }),
    };
    *cache = Some(GeometryCache {
        provenance: stamp.clone(),
        source,
    });
    Ok(result)
}
