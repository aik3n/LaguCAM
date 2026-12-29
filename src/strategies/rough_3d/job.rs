//! Adaptador de aplicacion: captura de proyecto, cache geometrica, trabajo y publicacion.
//! No contiene algoritmos de otras estrategias. La exportacion siempre se deniega.
use super::{rough_3d_compensation::Spec, rough_3d_params::Rough3DCalculationInputs,
    rough_3d_xyz::{self, Limits, Setup}, StrategyResultDetails};
use crate::{cam_execution::CamJob,
    cam_geometry_cache::{CachedSource, GeometryCache, prepare_zgrid, take_matching_source},
    cam_results::{CamResult,NcExportPolicy}, cam_session::CamSession,
    project::{Project, cam_mounting::{CamMounting,resolve_clearance,resolve_stock},
        cam_provenance::CamProvenance, operations::{OperationArea,OperationKind}},
    tools::{cam_adapter::resolve_cutter,model::ToolLibrary}};
use cam_libre_visor::{cam_geometry::{tool_profile::CutterGeometry,zgrid::Grid},
    cam_inputs::Bounds, toolpath_links::PlannedMove,
    toolpath_validation::validate_planned_toolpath_cancelable};
use std::{mem::size_of,path::Path,sync::atomic::Ordering};

pub(crate) fn validate_area(project: &Project, area: OperationArea) -> Result<(), String> {
    if area != OperationArea::Stock {
        return Err("Desbaste 3D experimental: selecciona el área Bruto completo".into());
    }
    resolve_stock(project).map(|_| ())
}

// El Z-grid tiene su origen en el STL, no necesariamente en el bruto. Extender
// solo por indices enteros: preservar exactamente la alineacion de la fuente.
fn padding(grid: &Grid, stock: Bounds, diameter: f64) -> Result<[usize;4],String> {
    let o = grid.origin();
    let d = grid.dimensions();
    let h = grid.step();
    let margin = diameter * 0.5 + 2. * h;
    let mut pad = [0;4];
    for i in 0..2 {
        let hi = o[i] + d[i] as f64 * h;
        for (k,delta) in [(2*i,o[i]-(stock.min[i]-margin)),(2*i+1,(stock.max[i]+margin)-hi)] {
            let count = (delta / h).ceil().max(0.);
            // Una celda extra evita que el redondeo del extremo recorte el bruto.
            if !delta.is_finite() || !count.is_finite() || count >= 1_000_000_000. {
                return Err("Extension XY del bruto 3D fuera de rango".into());
            }
            pad[k] = (count as usize).checked_add(1).ok_or("Padding 3D fuera de rango")?;
        }
    }
    Ok(pad)
}

pub(super) fn start(cam: &mut CamSession,index:usize,project:&mut Project,
    stl_path:Option<&Path>,library:&ToolLibrary,ctx:&egui::Context) -> Result<(),String> {
    if cam.calculation_running() { return Err("Ya hay un cálculo CAM en curso".into()); }
    if !cfg!(windows) { return Err("Desbaste 3D: protección STL no implementada en esta plataforma".into()); }
    let op = project.operations.items.get(index).ok_or("Operación inexistente")?;
    let OperationKind::Rough3D(p) = &op.kind else { return Err("Operación no es Desbaste 3D".into()); };
    validate_area(project,op.area)?;
    let conditions = op.conditions;
    let calc = Rough3DCalculationInputs::capture(*p,conditions)?;
    let source_path = stl_path.ok_or("No hay un STL de origen disponible")?.canonicalize()
        .map_err(|e|format!("No se puede resolver el STL: {e}"))?;
    let model = project.model.as_ref().ok_or("Falta el STL del proyecto")?;
    let affine = project.model_transform.affine(&model.raw_bounds)?;
    let transformed = project.model_transform.transformed_bounds(&model.raw_bounds)?;
    if transformed.min != model.bounds.min || transformed.max != model.bounds.max {
        return Err("Límites STL transformados incoherentes".into());
    }
    let triangles = model.triangles as usize;
    let source_len = model.size_bytes;
    let stock = resolve_stock(project)?;
    let clearance_z = resolve_clearance(project,stock)?;
    let CamMounting{workspace,obstacles} = CamMounting::capture(project,stock,clearance_z)?;
    let tool = resolve_cutter(library,op.tool_id.as_deref(),1.)?;
    tool.ensure_supported()?;
    let CutterGeometry::Flat{diameter_model:diameter} = tool.cutter else {
        return Err("Desbaste 3D experimental: solo fresa plana".into());
    };
    let cutter_length_mm = library.get(&tool.signature.tool_id).ok_or("Fresa no encontrada")?.cutting_length_mm;
    let step = cam.geometry_step_mm().ok_or("Desbaste 3D requiere seleccionar una resolución Z-grid")?;
    let pitch = diameter * (p.max_step_percent / 100.);
    if !pitch.is_finite() || pitch / step < 2. || p.max_axial_mm > cutter_length_mm {
        return Err("Desbaste 3D: paso lateral mínimo de dos celdas y paso axial no mayor que longitud de corte".into());
    }
    // Reparto conservador del presupuesto CAM. Las reservas son cotas por fase,
    // no una medicion RSS. Nunca coarsen automaticamente la resolucion elegida.
    let budget = cam.memory().budget_bytes()?;
    let grid_budget = budget / 6;
    let limits = Limits { stage_bytes:budget/8, state_bytes:budget/4,
        compensation_work:100_000_000_000, quality_work:2_000_000_000,
        max_levels:512, max_edges:16_000_000, max_bands:4096,
        max_moves:(budget/12/size_of::<PlannedMove>()).min(4_000_000),
        max_ramp_turns:1024, max_mount_work:20_000_000_000 };
    let provenance = CamProvenance::capture_with_material(project,index,&source_path,
        tool.signature,Some(step),None)?;
    cam.prepare_geometry_cache(&provenance);
    let geometry_cache = cam.take_geometry_cache();
    let repaint = ctx.clone();
    let job = CamJob::start("lagucam-rough-3d", &["Preparar Z-grid", "Desbaste 3D", "Validar trayectoria"],
        usize::MAX,0,provenance,geometry_cache,
        move |provenance,cache,cancel,_progress,phases| {
            if !provenance.source_samples_current() { return Err("STL modificado".into()); }
            let cached = take_matching_source(cache,provenance);
            let (grid,_,_) = prepare_zgrid(&source_path,step,grid_budget,Some(affine),cancel,2,cached)?;
            grid.check_source()?;
            if grid.triangles() != triangles || grid.source_len() != source_len { return Err("STL distinto al proyecto".into()); }
            phases.advance(1);
            let spec = Spec {diameter_mm:diameter,allowance_mm:calc.parameters.allowance_mm,
                padding:padding(grid.grid(),stock,diameter)?};
            let geometry_report = format!("[ROUGH_3D LIMITS] step={step} grid_dimensions={:?} padding={:?} diameter_mm={diameter} allowance_mm={} compensation_work={} quality_work={} mount_work={} stage_bytes={} state_bytes={}",
                grid.grid().dimensions(), spec.padding, spec.allowance_mm, limits.compensation_work,
                limits.quality_work, limits.max_mount_work, limits.stage_bytes, limits.state_bytes);
            eprintln!("{geometry_report}"); crate::diagnostics::record(&geometry_report);
            let [nx,ny] = grid.grid().dimensions();
            let [pl,pr,pb,pt] = spec.padding;
            let w = nx.checked_add(pl).and_then(|v|v.checked_add(pr)).ok_or("Ancho 3D fuera de rango")?;
            let h = ny.checked_add(pb).and_then(|v|v.checked_add(pt)).ok_or("Alto 3D fuera de rango")?;
            let cells = w.checked_mul(h).ok_or("Celdas 3D fuera de rango")?;
            let levels = super::rough_3d_levels::generate(stock.max[2],stock.min[2],calc.parameters.max_axial_mm,limits.max_levels,cancel)?.len();
            let mount_work = (cells as u64).checked_mul(levels as u64)
                .and_then(|v|v.checked_mul(4+obstacles.len() as u64)).ok_or("Trabajo de montaje 3D fuera de rango")?;
            let mount_report = format!("[ROUGH_3D MOUNT] step={step} dimensions={w}x{h} cells={cells} levels={levels} obstacles={} axial_mm={} required_work={mount_work} budget={}",
                obstacles.len(),calc.parameters.max_axial_mm,limits.max_mount_work);
            eprintln!("{mount_report}"); crate::diagnostics::record(&mount_report);
            if mount_work > limits.max_mount_work {
                return Err(format!("Montaje 3D requiere {mount_work} unidades de trabajo; presupuesto {} (celdas={cells}, niveles={levels}, obstaculos={})",limits.max_mount_work,obstacles.len()));
            }
            let setup = Setup {stock,workspace,obstacles:&obstacles,floor_z:stock.min[2],clearance_z,
                cutter_length_mm,axial_mm:calc.parameters.max_axial_mm,pitch_mm:pitch,
                ramp_angle_deg:calc.parameters.ramp_angle_deg,entry_feed_mm_min:calc.entry_feed_mm_min};
            let output = rough_3d_xyz::plan(grid.grid(),spec,setup,limits,cancel,
                &|done,total,z| phases.layer(1,done,total,z), &mut |message| {
                eprintln!("{message}"); crate::diagnostics::record(message);
            })?;
            phases.advance(2);
            let validation = validate_planned_toolpath_cancelable(&output.path,|| {
                if cancel.load(Ordering::Relaxed) { Err("Cancelado".to_owned()) } else { Ok(()) }
            })?;
            if !validation.is_structurally_valid() || validation.cutting_moves == 0 {
                return Err("Desbaste 3D sin corte válido".into());
            }
            grid.check_source()?;
            if !provenance.source_samples_current() { return Err("STL modificado durante cálculo".into()); }
            let s = &output.stats;
            let report = format!("[ROUGH_3D] step={step} levels={} empty_levels={} loops={} moves={} blocked_mount={} blocked_axial={} free={} uncovered={} whole_uncovered={} final_stock_not_swept={} ramp_entries={} lateral_entries={} local_links={} cut_mm={:.3} entry_mm={:.3} transfer_mm={:.3} retract_mm={:.3}",
                s.levels,s.empty_levels,s.loops,output.path.moves.len(),s.blocked_mount,s.blocked_axial,s.free_cells,s.uncovered_free,s.whole_uncovered_free,s.final_stock_not_swept,s.ramp_entries,s.lateral_entries,s.local_links,s.length_cut_mm,s.length_entry_mm,s.length_transfer_mm,s.length_retract_mm);
            eprintln!("{report}"); crate::diagnostics::record(&report);
            *cache = Some(GeometryCache {provenance:provenance.clone(),source:CachedSource::Grid(grid)});
            Ok(CamResult {linked:output.path,validation,conditions,export_policy:NcExportPolicy::SimulationOnly,
                details:StrategyResultDetails::Rough3D(output.stats)})
        },move || repaint.request_repaint())?;
    cam.accept_job(index,job,project)?;
    ctx.request_repaint();
    Ok(())
}

#[cfg(all(test, windows))]
mod tests {
    use super::*;
    use crate::{project::{model::ModelReference,operations::OperationStatus,stock::Stock},
        stl::Bounds as StlBounds, tools::model::{Tool,ToolGeometry,ToolKind}};
    use cam_libre_visor::cam_contract::CuttingConditions;
    use std::{io::Write,path::PathBuf,time::{Duration,Instant}};

    #[test]
    fn rough_3d_project_dispatch_simulation_only() {
        struct Temp(PathBuf);
        impl Drop for Temp {fn drop(&mut self) {let _ = std::fs::remove_file(&self.0);}}
        let tmp = Temp(std::env::temp_dir().join(format!("lagucam-rough3d-job-{}.stl",uuid::Uuid::new_v4())));
        {
            let mut f = std::fs::File::create_new(&tmp.0).unwrap();
            f.write_all(&[0_u8;80]).unwrap();
            f.write_all(&12_u32.to_le_bytes()).unwrap();
            let v = [[6_f32,6.,0.],[14.,6.,0.],[14.,14.,0.],[6.,14.,0.],
                [6.,6.,2.],[14.,6.,2.],[14.,14.,2.],[6.,14.,2.]];
            for face in [[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],
                [1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7]] {
                f.write_all(&[0_u8;12]).unwrap();
                for i in face {for value in v[i] {f.write_all(&value.to_le_bytes()).unwrap();}}
                f.write_all(&[0_u8;2]).unwrap();
            }
        }
        let bounds = StlBounds {min:[6.,6.,0.],max:[14.,14.,2.]};
        let mut project = Project {model:Some(ModelReference {name:"base.stl".into(),bounds,raw_bounds:bounds,
            triangles:12,size_bytes:684}),stock:Some(Stock{min:[0.,0.,0.],size:[20.,20.,6.],visible:true}),
            clearance_mm:6.,..Default::default()};
        project.workspace.margins = [6.;4];
        let mut library = ToolLibrary::default();
        let mut tool = Tool::blank(ToolKind::Flat);
        tool.name = "Plana 3D".into();
        tool.geometry = ToolGeometry::Flat{cutting_diameter_mm:4.};
        tool.cutting_length_mm = 15.; tool.shank_diameter_mm = 4.; tool.total_length_mm = 30.;
        let id = library.add(tool).unwrap();
        let index = project.operations.add_new().unwrap();
        let op = &mut project.operations.items[index];
        op.kind = OperationKind::Rough3D(super::super::rough_3d_params::Rough3DParameters {
            max_axial_mm:2.,max_step_percent:50.,..Default::default()});
        op.area = OperationArea::Stock;
        op.tool_id = Some(id);
        op.conditions = CuttingConditions {feed_mm_min:Some(1000.),spindle_rpm:Some(5000.)};
        let ctx = egui::Context::default();
        let mut cam = CamSession::default();
        cam.set_geometry(None,&mut project,&library);
        assert!(super::super::calculate_operation(&mut cam,index,&mut project,Some(&tmp.0),&library,&ctx).is_err());
        cam.set_geometry(Some(0.5),&mut project,&library);
        super::super::calculate_operation(&mut cam,index,&mut project,Some(&tmp.0),&library,&ctx).unwrap();
        let t = Instant::now();
        while cam.calculation_running() {
            cam.poll(&mut project,&library);
            assert!(t.elapsed()<Duration::from_secs(90),"Tiempo de prueba Desbaste 3D agotado");
            if cam.calculation_running() {std::thread::sleep(Duration::from_millis(10));}
        }
        assert_eq!(project.operations.items[index].status,OperationStatus::Ready,"{}",cam.calculation_message());
        assert!(cam.results().simulation_result(index).is_some());
        assert!(cam.results().nc_result(index).is_none());
        let (text,initial,signature) = crate::nc_export_ui::NcExportUi::playback_for_operation(index,&project,
            cam.results(),&crate::post_ui::PostUi::test_default()).unwrap();
        let tool = library.get(&signature.tool_id).unwrap();
        crate::nc_playback_ui::NcPlaybackUi::assert_material_removed(&text,initial,&project,tool);
        assert!(cam.results().nc_result(index).is_none());
    }
}
