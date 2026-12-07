//! Integracion de los motores reales CAM con el NC definitivo y su material.
//! Solo pruebas de dominio: no abre ventanas ni ejecuta una maquina.
use super::{
    fixtures::{Fixture, STOCK_MAX, STOCK_MIN},
    geometry::{RoughingWorkPlan, compute_bvh, compute_zgrid},
    protection::params,
};
use crate::{
    project::{cam_coordinates::WorkFrame, origin::WorkOrigin, stock::Stock},
    stl::Bounds,
    strategies::parallel::{SamplingPlan, compute_cached, params::ParallelTestParameters},
};
use cam_libre_visor::{
    cam_contract::{ConfiguredCuttingConditions, CuttingConditions},
    cam_geometry::{
        contact_solver::{ContactSolver, CutterGeometry},
        service::ContactEngineLimits,
        zgrid::GridSource,
    },
    material_sim::{CutterShape, CutterSpec, StockBox, material_program_from_generated_batch},
    nc_contract::NcEventKind,
    nc_post::{
        PostBatchOperation, PostMove, PostProcessorProfile, PostToolChange,
        generate_batch_program_with_provenance,
    },
    sparse_material::{SparseConfig, SparseMaterial, ValidatedPlaybackProgram},
    toolpath::RasterPattern,
    toolpath_links::PlannedToolpath,
};
use std::sync::{
    Arc,
    atomic::{AtomicBool, AtomicUsize},
};

const BUDGET: usize = 128 * 1024 * 1024;
const EPS: f64 = 1e-5;

fn post_moves(frame: &WorkFrame, path: &PlannedToolpath) -> Vec<PostMove> {
    frame
        .convert(path)
        .unwrap()
        .moves
        .into_iter()
        .map(|m| PostMove {
            kind: m.kind,
            from_work_mm: m.from_work_mm,
            to_work_mm: m.to_work_mm,
            pass_index: m.pass_index,
            feed_mm_min: m.feed_mm_min,
        })
        .collect()
}

fn close(a: f64, b: f64) {
    assert!((a - b).abs() <= EPS, "{a} != {b}");
}

fn compare(a: &SparseMaterial, b: &SparseMaterial) {
    assert_eq!(a.cells(), b.cells());
    for y in 0..a.cells()[1] {
        for x in 0..a.cells()[0] {
            close(a.height_at(x, y).unwrap(), b.height_at(x, y).unwrap());
        }
    }
}

#[test]
fn roughing_parallel_nc_material_integration() {
    let fixture = Fixture::Flat;
    let file = fixture.write_stl().unwrap();
    let bytes = fixture.stl_bytes();
    let triangles = u32::from_le_bytes(bytes[80..84].try_into().unwrap());
    let bounds = Bounds {
        min: STOCK_MIN,
        max: [24.0, 24.0, 8.0],
    };
    let stock = Stock {
        min: STOCK_MIN,
        size: STOCK_MAX,
        visible: true,
    };
    // Cero de trabajo en la cara superior del bruto, Z modelo = Z trabajo + 12.
    let origin = WorkOrigin::default();
    let frame = WorkFrame::new(&origin, &stock, &bounds).unwrap();
    let cancel = AtomicBool::new(false);
    let progress = AtomicUsize::new(0);
    let cutters = [
        CutterSpec {
            shape: CutterShape::Flat,
            diameter_mm: 2.0,
            cutting_length_mm: 8.0,
        },
        CutterSpec {
            shape: CutterShape::Flat,
            diameter_mm: 1.0,
            cutting_length_mm: 8.0,
        },
    ];
    let config = SparseConfig {
        stock: StockBox {
            min_mm: STOCK_MIN,
            size_mm: STOCK_MAX,
        },
        cutter: cutters[0],
        spacing_mm: 0.5,
        checkpoint_every: 100,
        max_checkpoints: 4,
        height_budget_mib: 32,
    };
    let rough_conditions = ConfiguredCuttingConditions {
        feed_mm_min: 600.0,
        spindle_rpm: 12000.0,
    };
    let finish_conditions = CuttingConditions {
        feed_mm_min: Some(300.0),
        spindle_rpm: Some(15000.0),
    };
    for step in [None, Some(0.25)] {
        let work = RoughingWorkPlan::new(params(fixture, true), BUDGET, &cancel).unwrap();
        let rough = if let Some(step) = step {
            let grid =
                GridSource::open(file.path(), step, 32 * 1024 * 1024, None, &cancel).unwrap();
            compute_zgrid(grid.grid(), &work, 32 * 1024 * 1024, &cancel, None).unwrap()
        } else {
            let (mut solver, _) = ContactSolver::open_stl(
                file.path(),
                ContactEngineLimits {
                    max_triangles: 10_000,
                    max_accounted_bytes: BUDGET,
                    cache_bytes: 8 * 1024 * 1024,
                },
                &cancel,
            )
            .unwrap();
            compute_bvh(&mut solver, &work, &cancel, None).unwrap()
        };
        let sampling = SamplingPlan::for_project(
            bounds,
            ParallelTestParameters {
                diameter: 1.0,
                stepover: 0.5,
                longitudinal: 0.5,
                along_x: false,
                allowance_mm: 0.0,
                offset_z_mm: 0.0,
                pass_pattern: RasterPattern::Zigzag,
                approach_mm: 2.0,
            },
            None,
            5.0,
        )
        .unwrap()
        .with_stock(Some(&stock))
        .unwrap()
        .with_conditions(finish_conditions)
        .unwrap()
        .with_geometry(step)
        .unwrap()
        .with_memory_budget(BUDGET, triangles)
        .unwrap();
        let finish = compute_cached(
            file.path(),
            bytes.len() as u64,
            triangles,
            &sampling,
            CutterGeometry::Flat {
                diameter_model: 1.0,
            },
            None,
            &cancel,
            &progress,
            None,
            None,
        )
        .unwrap();
        assert!(rough.validation.is_structurally_valid());
        assert!(finish.validation.is_structurally_valid());
        assert!(!rough.path.moves.is_empty() && !finish.linked.moves.is_empty());
        assert_eq!(rough.path.clearance_z, 17.0);
        assert_eq!(finish.linked.clearance_z, 17.0);
        let a = post_moves(&frame, &rough.path);
        let b = post_moves(&frame, &finish.linked);
        assert_eq!(a[0].from_work_mm[2], 5.0);
        assert_eq!(b[0].from_work_mm[2], 5.0);
        assert_ne!(a.last().unwrap().to_work_mm, b[0].from_work_mm);
        let mut without_m6 = None;
        for m6 in [false, true] {
            let mut profile = PostProcessorProfile::grbl_3axis_mm();
            if m6 {
                profile.tool_change = PostToolChange::M6;
            }
            let ops = [
                PostBatchOperation {
                    moves_work_mm: &a,
                    conditions: rough_conditions,
                    tool_number: m6.then_some(1),
                    clearance_z_work_mm: 5.0,
                },
                PostBatchOperation {
                    moves_work_mm: &b,
                    conditions: finish.conditions.require_configured().unwrap(),
                    tool_number: m6.then_some(2),
                    clearance_z_work_mm: 5.0,
                },
            ];
            let to_model = |p| {
                origin
                    .work_to_model(&stock, &bounds, p)
                    .map_err(str::to_owned)
            };
            let batch = generate_batch_program_with_provenance(&profile, &ops).unwrap();
            let (trace, material) =
                material_program_from_generated_batch(&batch, &cutters, to_model).unwrap();
            assert_eq!(
                trace
                    .events
                    .iter()
                    .filter(|e| matches!(e.kind, NcEventKind::ToolChange(_)))
                    .count(),
                if m6 { 2 } else { 0 }
            );
            assert_eq!(material.operation_count(), 2);
            let first = material.operation_range(0).unwrap();
            let second = material.operation_range(1).unwrap();
            assert_eq!(first.start, 0);
            assert_eq!(first.end, second.start);
            assert_eq!(second.end, material.segments().len());
            assert_eq!(material.intervals()[0].cutter, cutters[0]);
            assert_eq!(material.intervals()[1].cutter, cutters[1]);
            let link = material.segments().at(second.start);
            assert!(link.rapid);
            close(link.from_model_mm[2], 17.0);
            close(link.to_model_mm[2], 17.0);
            let prefix = material.prefix(1).unwrap();
            let single = generate_batch_program_with_provenance(&profile, &ops[..1]).unwrap();
            let (_, standalone) =
                material_program_from_generated_batch(&single, &cutters[..1], to_model).unwrap();
            assert_eq!(prefix.segments().len(), standalone.segments().len());
            let mut rough_field = SparseMaterial::new(config).unwrap();
            rough_field
                .calculate_final_program(&prefix, &cancel, &progress)
                .unwrap();
            let mut independent = SparseMaterial::new(config).unwrap();
            independent
                .calculate_final_program(&standalone, &cancel, &progress)
                .unwrap();
            compare(&rough_field, &independent);
            let mut final_field = SparseMaterial::new(config).unwrap();
            final_field
                .calculate_final_program(&material, &cancel, &progress)
                .unwrap();
            let validated = ValidatedPlaybackProgram::new(Arc::new(material)).unwrap();
            let mut playback = SparseMaterial::new(config).unwrap();
            playback.seek_program(&validated, first.end as f64).unwrap();
            compare(&rough_field, &playback);
            playback
                .seek_program(&validated, second.end as f64)
                .unwrap();
            compare(&final_field, &playback);
            for y in 0..final_field.cells()[1] {
                for x in 0..final_field.cells()[0] {
                    let r = rough_field.height_at(x, y).unwrap();
                    let f = final_field.height_at(x, y).unwrap();
                    assert!(r >= 9.0 - EPS && r <= 12.0 + EPS);
                    assert!(f >= 8.0 - EPS && f <= r + EPS);
                }
            }
            // Muestras interiores alejadas de aristas: referencias analiticas.
            for y in [8, 24, 40] {
                for x in [8, 24, 40] {
                    close(rough_field.height_at(x, y).unwrap(), 9.0);
                    close(final_field.height_at(x, y).unwrap(), 8.0);
                }
            }
            if let Some(previous) = &without_m6 {
                compare(previous, &final_field);
            } else {
                without_m6 = Some(final_field);
            }
            eprintln!(
                "[CAM INTEGRATION] grid_step={step:?} m6={m6} rough_moves={} finish_moves={} nc_moves={} prefix_z=9 final_z=8",
                a.len(),
                b.len(),
                batch.nc().cam_move_count
            );
        }
    }
}
