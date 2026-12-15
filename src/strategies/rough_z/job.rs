//! Adaptador de ejecucion de desbaste Z. El nucleo no conoce Project ni CamJob.
use super::{
    StrategyResultDetails,
    rough_z_geometry::{
        contours::{ComplementLimits, ComplementParameters},
        entries::{EntryFallback, EntryLimits, EntryParameters},
        material::{MaterialLimits, MaterialParameters},
        multilevel::{LayerLimits, LayerParameters, LayeredPlan, plan_layered},
        passes::{PassAxis, PassLimits, PassParameters},
        planning::{PassSense, PlanningLimits},
        turns::{TurnLimits, TurnParameters},
    },
    rough_z_neutral::convert_layered_plan,
    rough_z_params::{RoughZCalculationInputs, RoughZDirection, RoughZEntry, RoughZSense},
    rough_z_physical::RoughZPhysicalInputs,
};
use crate::{
    cam_execution::CamJob,
    cam_results::{CamResult, NcExportPolicy},
    cam_session::CamSession,
    project::{Project, cam_provenance::CamProvenance, operations::OperationKind},
    tools::model::ToolLibrary,
};
use cam_libre_visor::{
    cam_contract::CuttingConditions, cam_geometry::service::ContactEngineLimits,
};
use std::{
    path::Path,
    sync::atomic::{AtomicBool, Ordering},
};

// Politica provisional de integracion, no limites de maquina ni recomendaciones de corte.
// La resolucion se fija como en el laboratorio; nunca se degrada para caber en memoria.
// Si cambian las constantes que afectan a la trayectoria, revisar CALCULATION_VERSION.
const BOUNDARY_MM: f64 = 0.01;
const PHASES: &[&str] = &["Planificacion multinivel Z", "Validacion neutral Z"];
const MIB: usize = 1024 * 1024;
// Reserva presupuestaria orientativa para la planificacion y conversion; no es
// una medicion ni un limite estricto del RSS. El indice tiene su propio presupuesto.
const PLANNING_RESERVE: usize = 192 * MIB;
const MIN_ENGINE_BYTES: usize = 32 * MIB;

#[derive(Debug)]
pub(crate) struct RoughZResultDetails {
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

/// El motor geometrico controla sus bytes contabilizados. El planificador
/// conserva presupuestos finitos de estructuras y consultas, tambien en modo
/// de memoria ilimitada. Estos topes iniciales son deliberadamente prudentes;
/// se revisaran con proyectos reales sin cambiar la resolucion automaticamente.
fn limits(budget: usize, triangles: u32) -> Result<(ContactEngineLimits, LayerLimits), String> {
    let engine_bytes = budget
        .checked_sub(PLANNING_RESERVE)
        .filter(|&b| b >= MIN_ENGINE_BYTES)
        .ok_or("Presupuesto de memoria Z insuficiente (minimo experimental 224 MiB)")?;
    if triangles == 0 {
        return Err("STL Z sin triangulos".into());
    }
    Ok((
        ContactEngineLimits {
            max_triangles: triangles as usize,
            max_accounted_bytes: engine_bytes,
            cache_bytes: (engine_bytes / 8).min(32 * MIB),
        },
        LayerLimits {
            passes: PassLimits {
                max_rows: 1000,
                max_queries: 2_000_000,
                max_edges: 100_000,
            },
            material: MaterialLimits {
                max_cells: 200_000,
                max_cell_visits: 10_000_000,
                max_samples: 30_000,
                max_geometry_queries: 2_000_000,
                max_saved_segments: 200_000,
            },
            planning: PlanningLimits {
                max_intervals: 20_000,
                max_previews: 50_000,
            },
            turns: TurnLimits {
                max_points_per_link: 3000,
                max_geometry_queries: 5_000_000,
                max_previews: 50_000,
            },
            entries: EntryLimits {
                max_points_per_entry: 5000,
                max_geometry_queries: 5_000_000,
                max_candidates: 200_000,
            },
            complements: ComplementLimits {
                max_contour_layers: 20,
                max_grid_cells: 200_000,
                max_paths: 2000,
                max_points_per_path: 2000,
                max_previews: 30_000,
                max_residual_samples: 200_000,
                max_feed_samples: 200_000,
            },
            max_levels: 256,
            max_moves: 100_000,
            max_height_cell_visits: 100_000_000,
            max_transfer_queries: 2_000_000,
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
    let details = RoughZResultDetails {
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
        export_policy: NcExportPolicy::SimulationOnly,
        details: StrategyResultDetails::RoughZ(details),
    })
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
    let (engine, limits) = limits(cam.memory().budget_bytes()?, model.triangles)?;
    let params = parameters(physical.calculation, physical.clearance_z)?;
    let provenance = CamProvenance::capture(
        project,
        index,
        &physical.source_path,
        physical.tool.signature.clone(),
        cam.geometry_step_mm(),
    )?;
    // La estrategia usa exclusivamente el solver continuo y su propio indice.
    // Liberar cache del trabajo anterior para no retener memoria de ambos motores.
    drop(cam.take_geometry_cache());
    let repaint = ctx.clone();
    let job = CamJob::start(
        "lagucam-rough-z",
        PHASES,
        // No hay unidades de avance medidas por el nucleo en esta revision.
        usize::MAX,
        0,
        provenance,
        None,
        move |provenance, _cache, cancel, _progress, phases| {
            if cancel.load(Ordering::Relaxed) {
                return Err("Calculo Z cancelado".into());
            }
            if !provenance.source_samples_current() {
                return Err("El STL cambio antes del calculo Z".into());
            }
            let plan = plan_layered(
                &physical.source_path,
                physical.affine,
                physical.level_inputs(),
                engine,
                params,
                limits,
                cancel,
            )?;
            phases.advance(1);
            let outcome = finish(
                plan,
                physical.floor_z,
                physical.clearance_z,
                conditions,
                cancel,
            )?;
            if !provenance.source_samples_current() {
                return Err("El STL cambio durante el calculo Z".into());
            }
            Ok(outcome)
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

    #[test]
    fn rough_z_job_budget_is_finite_and_rejects_insufficient_memory() {
        assert!(limits(PLANNING_RESERVE + MIN_ENGINE_BYTES - 1, 1).is_err());
        assert!(limits(512 * MIB, 0).is_err());
        let (engine, layer) = limits(512 * MIB, 123).unwrap();
        assert_eq!(engine.max_triangles, 123);
        assert_eq!(engine.max_accounted_bytes + PLANNING_RESERVE, 512 * MIB);
        assert!(engine.cache_bytes <= engine.max_accounted_bytes);
        assert_eq!(layer.max_levels, 256);
        assert_eq!(layer.max_moves, 100_000);
        let (_, unlimited) = limits(isize::MAX as usize, 123).unwrap();
        assert_eq!(unlimited.material.max_cells, layer.material.max_cells);
        assert_eq!(unlimited.max_moves, layer.max_moves);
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
                z_mm: 0.0,
                step_mm: 1.0,
                moves: 0..3,
                main_passes: 1,
                complements: 0,
                deferred: 0,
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
        assert!(
            matches!(result.details, StrategyResultDetails::RoughZ(ref d) if d.levels == 1 && d.main_passes == 1)
        );
        for status in [LayerStatus::Incomplete, LayerStatus::Blocked { z_mm: 0.0 }] {
            assert!(finish(nominal(status), 0.0, 10.0, conditions(), &token).is_err());
        }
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

    // Una sola prueba nueva de extremo a extremo desde Project y el despacho
    // real; no repetir la bateria de validacion geometrica del laboratorio.
    #[cfg(windows)]
    #[test]
    fn rough_z_job_project_dispatch_and_cancellation() {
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
        let mut panel = crate::cam_panel::CamPanel::default();
        panel.result_published(&mut cam, index, &project, false);
        assert!(cam.calculation_message().contains("Desbaste Z"));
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
