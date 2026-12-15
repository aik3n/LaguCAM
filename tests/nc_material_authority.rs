//! C6: el material procede del NC definitivo, no de la geometria CAM.
use cam_libre_visor::{
    cam_contract::ConfiguredCuttingConditions,
    material_sim::{
        CutterShape, CutterSpec, NcCutterBinding, StockBox, material_program_from_generated_batch,
        material_program_from_trace, segments_from_trace,
    },
    nc_contract::{NcDistanceMode, NcInitialState, NcSpindleMode, NcUnits},
    nc_interpreter::interpret_program,
    nc_post::{
        PostBatchOperation, PostInput, PostMove, PostProcessorProfile, PostToolChange,
        generate_batch_program_with_provenance, generate_program,
    },
    sparse_material::{SparseConfig, SparseMaterial},
    toolpath_links::PlannedMoveKind,
};
use std::sync::atomic::{AtomicBool, AtomicUsize};

fn initial(position: [f64; 3]) -> NcInitialState {
    NcInitialState {
        position_work_mm: position,
        units: NcUnits::Millimeters,
        distance_mode: NcDistanceMode::Absolute,
        feed_mm_min: None,
        spindle_rpm: None,
        spindle_mode: NcSpindleMode::Stopped,
        tool_number: None,
    }
}

fn conditions() -> ConfiguredCuttingConditions {
    ConfiguredCuttingConditions {
        feed_mm_min: 100.0,
        spindle_rpm: 8000.0,
    }
}

fn path(x: f64, z: f64, clearance: f64) -> [PostMove; 2] {
    let at = [x, 2.0, clearance];
    let tip = [x, 2.0, z];
    [
        PostMove {
            kind: PlannedMoveKind::Approach,
            from_work_mm: at,
            to_work_mm: tip,
            pass_index: 0,
            feed_mm_min: None,
            stop_after: false,
        },
        PostMove {
            kind: PlannedMoveKind::Retract,
            from_work_mm: tip,
            to_work_mm: at,
            pass_index: 0,
            feed_mm_min: None,
            stop_after: false,
        },
    ]
}

fn cutter(diameter: f64) -> CutterSpec {
    CutterSpec {
        shape: CutterShape::Flat,
        diameter_mm: diameter,
        cutting_length_mm: 12.0,
    }
}

fn config() -> SparseConfig {
    SparseConfig {
        stock: StockBox {
            min_mm: [0.0; 3],
            size_mm: [10.0, 4.0, 5.0],
        },
        cutter: cutter(1.0),
        spacing_mm: 0.5,
        checkpoint_every: 4,
        max_checkpoints: 2,
        height_budget_mib: 8,
    }
}

fn batch(with_m6: bool) -> cam_libre_visor::nc_post::GeneratedBatchNc {
    let a = path(2.0, 3.0, 8.0);
    let b = path(8.0, 2.0, 10.0);
    let mut profile = PostProcessorProfile::grbl_3axis_mm();
    if with_m6 {
        profile.tool_change = PostToolChange::M6;
    }
    generate_batch_program_with_provenance(
        &profile,
        &[
            PostBatchOperation {
                moves_work_mm: &a,
                conditions: conditions(),
                tool_number: with_m6.then_some(1),
                clearance_z_work_mm: 8.0,
            },
            PostBatchOperation {
                moves_work_mm: &b,
                conditions: conditions(),
                tool_number: with_m6.then_some(2),
                clearance_z_work_mm: 10.0,
            },
        ],
    )
    .unwrap()
}

#[test]
fn final_nc_rounding_reaches_the_material() {
    let moves = path(2.0, 2.34, 8.0);
    let mut profile = PostProcessorProfile::grbl_3axis_mm();
    profile.xyz_decimals = 1;
    let nc = generate_program(
        &profile,
        PostInput {
            moves_work_mm: &moves,
            conditions: conditions(),
        },
    )
    .unwrap();
    let trace =
        interpret_program(&nc.text, initial(nc.required_first_move_position_work_mm)).unwrap();
    let segments = segments_from_trace(&trace, Ok).unwrap();
    assert!(segments.iter().any(|m| m.to_model_mm == [2.0, 2.0, 2.3]));
    assert!(!segments.iter().any(|m| m.to_model_mm[2] == 2.34));
    let mut field = SparseMaterial::new(config()).unwrap();
    field
        .calculate_final(&segments, &AtomicBool::new(false), &AtomicUsize::new(0))
        .unwrap();
    let z = field.height_at(4, 4).unwrap();
    assert!((z - 2.3).abs() < 1e-5, "altura simulada {z}");
    assert!((z - 2.34).abs() > 0.03);
}

#[test]
fn generated_links_are_part_of_the_interpreted_material_program() {
    let nc = batch(false);
    let cutters = [cutter(1.0), cutter(2.0)];
    let (trace, program) = material_program_from_generated_batch(&nc, &cutters, Ok).unwrap();
    assert_eq!(
        program.segments().iter().collect::<Vec<_>>(),
        segments_from_trace(&trace, Ok).unwrap()
    );
    let range = program.operation_range(1).unwrap();
    assert_eq!(range.len(), 4);
    let rise = program.segments().at(range.start);
    let traverse = program.segments().at(range.start + 1);
    assert!(rise.rapid && traverse.rapid);
    assert_eq!(rise.from_model_mm, [2.0, 2.0, 8.0]);
    assert_eq!(rise.to_model_mm, [2.0, 2.0, 10.0]);
    assert_eq!(traverse.from_model_mm, rise.to_model_mm);
    assert_eq!(traverse.to_model_mm, [8.0, 2.0, 10.0]);
    assert_eq!(program.intervals()[1].range, range);
    assert_eq!(program.intervals()[1].cutter, cutters[1]);
}

#[test]
fn external_nc_and_cam_batch_produce_the_same_material() {
    let nc = batch(true);
    let cutters = [cutter(1.0), cutter(2.0)];
    let (_, generated) = material_program_from_generated_batch(&nc, &cutters, Ok).unwrap();
    // La segunda via solo recibe texto NC, estado inicial y vinculaciones T/M6.
    let external_trace = interpret_program(
        &nc.nc().text,
        initial(nc.nc().required_first_move_position_work_mm),
    )
    .unwrap();
    let external = material_program_from_trace(
        &external_trace,
        None,
        &[
            NcCutterBinding {
                number: 1,
                cutter: cutters[0],
            },
            NcCutterBinding {
                number: 2,
                cutter: cutters[1],
            },
        ],
        Ok,
    )
    .unwrap();
    assert_eq!(
        generated.segments().iter().collect::<Vec<_>>(),
        external.segments().iter().collect::<Vec<_>>()
    );
    let mut a = SparseMaterial::new(config()).unwrap();
    let mut b = SparseMaterial::new(config()).unwrap();
    let cancel = AtomicBool::new(false);
    let progress = AtomicUsize::new(0);
    a.calculate_final_program(&generated, &cancel, &progress)
        .unwrap();
    b.calculate_final_program(&external, &cancel, &progress)
        .unwrap();
    assert_eq!(a.cells(), b.cells());
    assert!(a.height_at(4, 4).unwrap() < 5.0);
    assert!(a.height_at(16, 4).unwrap() < 5.0);
    for y in 0..a.cells()[1] {
        for x in 0..a.cells()[0] {
            assert_eq!(
                a.relative_z_at(x, y),
                b.relative_z_at(x, y),
                "celda {x},{y}"
            );
        }
    }
}
