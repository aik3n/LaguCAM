//! Adaptacion del acabado paralelo a la ejecucion CAM comun.
use super::{
    CAM_CONTACT_PHASE, CAM_PHASES, SamplingPlan, compute_cached, ensure_geometry_supported,
    params::ParallelTestParameters,
};
use crate::{
    cam_execution::CamJob,
    cam_session::CamSession,
    project::{
        Project,
        cam_mounting::{CamMounting, resolve_clearance, resolve_stock},
        cam_provenance::CamProvenance,
        operations::OperationArea,
    },
    tools::{
        cam_adapter::{ResolvedCutter, resolve_cutter},
        model::ToolLibrary,
    },
};
use std::path::Path;

/// Resolver solo datos fisicos del acabado; usado tambien por la estimacion UI.
pub(super) fn prepare_plan(
    project: &Project,
    area: OperationArea,
    mut params: ParallelTestParameters,
    tool: &ResolvedCutter,
    library: &ToolLibrary,
) -> Result<SamplingPlan, String> {
    let model = project
        .model
        .as_ref()
        .ok_or("No hay un modelo STL cargado")?;
    let stock = resolve_stock(project)?;
    let mounting = CamMounting::capture(project, stock, resolve_clearance(project, stock)?)?;
    params.diameter = tool.diameter_model();
    let shank = library
        .get(&tool.signature.tool_id)
        .ok_or("La fresa asignada ya no existe")?
        .shank_diameter_mm;
    let envelope_radius = params.diameter.max(shank) * 0.5;
    SamplingPlan::for_mounted_domain(
        model.bounds,
        params,
        area.parallel_xy(project)?,
        project.clearance_mm,
        area.parallel_z(project)?,
        mounting.workspace,
        mounting.obstacles,
        envelope_radius,
    )?
    .with_stock(project.stock.as_ref())
}

pub(crate) fn start(
    cam: &mut CamSession,
    index: usize,
    project: &mut Project,
    stl_path: Option<&Path>,
    tool_library: &ToolLibrary,
    ctx: &egui::Context,
    params: ParallelTestParameters,
) -> Result<(), String> {
    if cam.calculation_running() {
        return Err("Ya hay un calculo CAM en curso".into());
    }
    let operation = project
        .operations
        .items
        .get(index)
        .ok_or("La operacion ya no existe")?;
    let area = operation.area;
    params.validate()?;
    let conditions = operation.conditions;
    conditions.validate_optional().map_err(|e| e.to_string())?;
    let model = project
        .model
        .as_ref()
        .ok_or("No hay un modelo STL cargado")?;
    let path = stl_path.ok_or("No hay un STL de origen disponible")?;
    let tool = resolve_cutter(tool_library, operation.tool_id.as_deref(), 1.0)?;
    ensure_geometry_supported(params, cam.geometry_step_mm(), &tool)?;
    let provenance = CamProvenance::capture(
        project,
        index,
        path,
        tool.signature.clone(),
        cam.geometry_step_mm(),
    )?;
    let affine = if project.model_transform.is_identity() {
        None
    } else {
        Some(project.model_transform.affine(&model.raw_bounds)?)
    };
    let plan = prepare_plan(project, area, params, &tool, tool_library)?
        .with_conditions(conditions)?
        .with_geometry(cam.geometry_step_mm())?
        .with_memory_budget(cam.memory().budget_bytes()?, model.triangles)?;
    cam.prepare_geometry_cache(&provenance);
    eprintln!("{}", plan.memory_log(model.triangles)?);
    let path = path.to_path_buf();
    let expected_size = model.size_bytes;
    let expected_triangles = model.triangles;
    let cutter = tool.cutter;
    let total = plan.total();
    let repaint = ctx.clone();
    let job = CamJob::start(
        "lagucam-parallel-test",
        CAM_PHASES,
        CAM_CONTACT_PHASE,
        total,
        provenance,
        cam.take_geometry_cache(),
        move |provenance, cache, token, progress, phases| {
            compute_cached(
                &path,
                expected_size,
                expected_triangles,
                &plan,
                cutter,
                affine,
                token,
                progress,
                Some((provenance, cache)),
                Some(phases),
            )
        },
        move || repaint.request_repaint(),
    )?;
    cam.accept_job(index, job, project)?;
    ctx.request_repaint();
    Ok(())
}
