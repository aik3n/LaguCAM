use super::{
    StrategyResultDetails, adaptive_core::plan, adaptive_physical::AdaptivePhysicalInputs,
};
use crate::{
    cam_execution::CamJob,
    cam_results::{CamResult, NcExportPolicy},
    cam_session::CamSession,
    project::{Project, cam_provenance::CamProvenance, operations::OperationKind},
    tools::model::ToolLibrary,
};
use cam_libre_visor::cam_geometry::{
    contact_solver::ContactQuery, service::ContactEngineLimits, tool_profile::CutterGeometry,
    zgrid::PhaseBank,
};
use std::{path::Path, sync::atomic::Ordering};

use crate::cam_geometry_cache::{
    CachedSource, GeometryCache, prepare_bvh, prepare_zgrid, take_matching_source,
};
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
        return Err(
            "Desbaste adaptativo: proteccion de STL no implementada en esta plataforma".into(),
        );
    }
    let op = project
        .operations
        .items
        .get(index)
        .ok_or("Operacion Z inexistente")?;
    let OperationKind::Adaptive(p) = &op.kind else {
        return Err("La operacion no es de desbaste adaptativo".into());
    };
    let conditions = op.conditions;
    let path = stl_path.ok_or("No hay un STL de origen disponible")?;
    let physical = AdaptivePhysicalInputs::resolve(
        project,
        op.area,
        path,
        library,
        op.tool_id.as_deref(),
        *p,
        conditions,
    )?;
    let model = project.model.as_ref().ok_or("Falta el STL del proyecto")?;
    let budget = cam.memory().budget_bytes()?;
    let step = cam.geometry_step_mm();
    let triangles = model.triangles as usize;
    let size = model.size_bytes;
    let provenance = CamProvenance::capture_with_material(
        project,
        index,
        &physical.source_path,
        physical.tool.signature.clone(),
        step,
        None,
    )?;
    cam.prepare_geometry_cache(&provenance);
    let geometry_cache = cam.take_geometry_cache();
    let repaint = ctx.clone();
    let job = CamJob::start(
        "lagucam-adaptive",
        &["Preparar geometría", "Desbaste adaptativo", "Validar trayectoria"],
        usize::MAX,
        0,
        provenance,
        geometry_cache,
        move |provenance, cache, cancel, _progress, phases| {
            if !provenance.source_samples_current() {
                return Err("STL modificado".into());
            }
            let p = physical;
            let CutterGeometry::Flat { diameter_model: d } = p.nominal_cutter else {
                return Err("Se requiere fresa plana".into());
            };
            let h = (d / 18.)
                .min(0.35)
                .min(d * p.calculation.parameters.max_step_percent / 300.);
            let cutter = CutterGeometry::Flat {
                diameter_model: d + 2. * h,
            };
            let allowance = p.calculation.parameters.allowance_mm;
            let bytes = budget / 2;
            let cached = take_matching_source(cache, provenance);
            let run = |query: &mut dyn FnMut(f64, f64) -> Result<Option<f64>, String>| {
                plan(
                    p.stock,
                    p.operation,
                    p.workspace,
                    &p.obstacles,
                    d,
                    h,
                    p.calculation,
                    p.clearance_z,
                    bytes,
                    query,
                    &|done, total, z| {
                        if done == 0 { phases.advance(1); }
                        phases.layer(1, done, total, z);
                    },
                    cancel,
                )
            };
            let ((linked, stats), source) = if let Some(step) = step {
                let (grid, _, _) = prepare_zgrid(
                    &p.source_path,
                    step,
                    bytes * 3 / 4,
                    Some(p.affine),
                    cancel,
                    2,
                    cached.filter(|c| crate::cam_geometry_cache::grid_cache_fits(c, bytes * 3 / 4)),
                )?;
                grid.check_source()?;
                if grid.triangles() != triangles || grid.source_len() != size {
                    return Err("STL distinto al proyecto".into());
                }
                let bank = PhaseBank::with_allowance(cutter, step, bytes / 4, allowance)?;
                let output = run(&mut |x, y| grid.grid().query(&bank, x, y))?;
                grid.check_source()?;
                (output, CachedSource::Grid(grid))
            } else {
                let (mut bvh, report, _) = prepare_bvh(
                    &p.source_path,
                    ContactEngineLimits {
                        max_triangles: triangles,
                        max_accounted_bytes: bytes,
                        cache_bytes: (bytes / 8).min(32 << 20),
                    },
                    Some(p.affine),
                    cancel,
                    cached,
                )
                .map_err(|e| e.to_string())?;
                if report.triangles != triangles {
                    return Err("Triángulos STL distintos".into());
                }
                let output = run(&mut |x, y| {
                    bvh.solve(
                        ContactQuery {
                            x_model: x,
                            y_model: y,
                            cutter,
                            allowance_model: allowance,
                        },
                        cancel,
                    )
                    .map(|v| v.tip_z_model)
                    .map_err(|e| e.to_string())
                })?;
                bvh.release_read_cache();
                (output, CachedSource::Bvh(bvh, report))
            };
            phases.advance(2);
            let validation =
                cam_libre_visor::toolpath_validation::validate_planned_toolpath_cancelable(
                    &linked,
                    || {
                        if cancel.load(Ordering::Relaxed) {
                            Err("Cancelado".to_owned())
                        } else {
                            Ok(())
                        }
                    },
                )?;
            if !validation.is_structurally_valid() || validation.cutting_moves == 0 {
                return Err(format!(
                    "Trayectoria adaptativa inválida: {:?}",
                    validation.issues.first()
                ));
            }
            if !provenance.source_samples_current() {
                return Err("STL modificado durante cálculo".into());
            }
            *cache = Some(GeometryCache {
                provenance: provenance.clone(),
                source,
            });
            Ok(CamResult {
                linked,
                validation,
                conditions,
                export_policy: NcExportPolicy::SimulationOnly,
                details: StrategyResultDetails::Adaptive(stats),
            })
        },
        move || repaint.request_repaint(),
    )?;
    cam.accept_job(index, job, project)?;
    ctx.request_repaint();
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::super::adaptive_params::{AdaptiveEntry, AdaptiveParameters};
    use super::*;
    use cam_libre_visor::cam_contract::CuttingConditions;
    fn conditions() -> CuttingConditions {
        CuttingConditions {
            feed_mm_min: Some(1234.0),
            spindle_rpm: Some(5000.0),
        }
    }
    #[cfg(windows)]
    #[test]
    fn adaptive_job_project_dispatch_nc_simulation_and_cancellation() {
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
        let tmp = Temp(
            std::env::temp_dir().join(format!("lagucam-adaptive-job-{}.stl", uuid::Uuid::new_v4())),
        );
        {
            let mut f = std::fs::File::create_new(&tmp.0).unwrap();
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
        op.kind = OperationKind::Adaptive(AdaptiveParameters {
            entry: AdaptiveEntry::Vertical,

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
        assert!(cam.calculation_message().contains("Desbaste adaptativo"));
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
        run(&mut cam, &mut project);
        cam.cancel_current_calculation();
        wait(&mut cam, &mut project);
        assert!(cam.results().get(&index).is_none());
        assert_eq!(
            project.operations.items[index].status,
            OperationStatus::NotCalculated
        );
    }
}
