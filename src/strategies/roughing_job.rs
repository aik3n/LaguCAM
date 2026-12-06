//! Adaptacion de desbaste a la ejecucion CAM comun, sin editor propio.
use super::{
    RoughingResultDetails, StrategyResultDetails,
    roughing_bvh::{self, RoughingBvhParams},
    roughing_params::RoughingParameters,
};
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
    toolpath_validation::validate_planned_toolpath,
};
use std::{
    path::Path,
    sync::atomic::{AtomicBool, Ordering},
    time::Instant,
};

const MIB: usize = 1024 * 1024;
const PHASES: &[&str] = &["Preparar geometria", "Calcular desbaste y validar"];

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
    op.kind.validate_area_for_calculation(op.area)?;
    let depth_mm = op
        .area
        .z
        .ok_or("Define los limites Z del desbaste")?
        .bottom_depth_mm;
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
    let budget = cam
        .memory()
        .budget_bytes()?
        .checked_sub(roughing_bvh::workspace_estimate(&p)?)
        .ok_or("Presupuesto insuficiente para las trayectorias de desbaste")?;
    if budget < 32 * MIB {
        return Err("Presupuesto insuficiente para la geometria de desbaste".into());
    }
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
            let t = Instant::now();
            let result = calculate(
                &path,
                size,
                triangles,
                &p,
                conditions,
                step,
                affine,
                budget,
                stamp,
                cache,
                cancel,
                || phases.advance(1),
            )?;
            let mut result = result;
            if let StrategyResultDetails::Roughing(ref mut details) = result.details {
                details.elapsed_seconds = t.elapsed().as_secs_f64();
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
    p: &RoughingBvhParams,
    conditions: CuttingConditions,
    step: Option<f64>,
    affine: Option<GeometryAffine>,
    budget: usize,
    stamp: &CamProvenance,
    cache: &mut Option<GeometryCache>,
    cancel: &AtomicBool,
    prepared: impl FnOnce(),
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
        prepared();
        let plan = roughing_bvh::compute_zgrid(source.grid(), p, kernel_budget, cancel)?;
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
        prepared();
        let plan = roughing_bvh::compute_bvh(&mut solver, p, cancel)?;
        solver.release_read_cache();
        (plan, CachedSource::Bvh(solver, report))
    };
    if cancel.load(Ordering::Relaxed) || !stamp.source_samples_current() {
        return Err("Calculo cancelado o STL cambiado".into());
    }
    let validation = validate_planned_toolpath(&plan.path);
    let result = CamResult {
        linked: plan.path,
        validation,
        conditions,
        details: StrategyResultDetails::Roughing(RoughingResultDetails {
            geometry_step_mm: step,
            skipped_interior: plan.skipped_interior,
            elapsed_seconds: 0.0,
        }),
    };
    *cache = Some(GeometryCache {
        provenance: stamp.clone(),
        source,
    });
    Ok(result)
}
