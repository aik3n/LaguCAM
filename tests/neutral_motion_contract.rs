//! Contrato neutral: traslado controlado, parada solicitada y finalidad NC.
use cam_libre_visor::{
    cam_contract::ConfiguredCuttingConditions,
    nc_contract::{
        NcDistanceMode, NcEventKind, NcInitialState, NcMotionKind, NcSpindleMode, NcUnits,
    },
    nc_interpreter::interpret_program,
    nc_post::{
        PostBatchOperation, PostError, PostInput, PostMove, PostProcessorProfile,
        generate_batch_program_with_provenance, generate_program,
        generate_simulation_batch_with_provenance, generate_simulation_program,
    },
    toolpath_links::{PlannedMove, PlannedMoveKind, PlannedToolpath},
    toolpath_validation::validate_planned_toolpath,
};

fn conditions() -> ConfiguredCuttingConditions {
    ConfiguredCuttingConditions {
        feed_mm_min: 100.0,
        spindle_rpm: 8000.0,
    }
}

fn path(stop: bool) -> [PlannedMove; 4] {
    use PlannedMoveKind::*;
    let a = [0.0, 0.0, 5.0];
    let b = [0.0, 0.0, 0.0];
    let c = [1.0, 0.0, 0.0];
    let d = [2.0, 0.0, 0.0];
    let e = [2.0, 0.0, 5.0];
    [
        (Approach, a, b, Some(50.0), false),
        (ControlledTraverse, b, c, Some(300.0), stop),
        (Cutting, c, d, None, false),
        (Retract, d, e, Some(250.0), false),
    ]
    .map(|(kind, from, to, feed_mm_min, stop_after)| PlannedMove {
        kind,
        from,
        to,
        pass_index: 0,
        feed_mm_min,
        stop_after,
    })
}
fn post_moves(stop: bool) -> [PostMove; 4] {
    path(stop).map(|m| PostMove {
        kind: m.kind,
        from_work_mm: m.from,
        to_work_mm: m.to,
        pass_index: m.pass_index,
        feed_mm_min: m.feed_mm_min,
        stop_after: m.stop_after,
    })
}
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
#[test]
fn controlled_traverse_is_not_rapid_or_cutting() {
    let planned = PlannedToolpath {
        moves: path(false).to_vec(),
        reference_z: 0.0,
        approach_z: 5.0,
        clearance_z: 5.0,
    };
    let report = validate_planned_toolpath(&planned);
    assert!(report.is_structurally_valid());
    assert_eq!(report.checked_moves, 4);
    assert_eq!(report.cutting_moves, 1);
    let profile = PostProcessorProfile::grbl_3axis_mm();
    let moves = post_moves(false);
    let input = PostInput {
        moves_work_mm: &moves,
        conditions: conditions(),
    };
    let nc = generate_program(&profile, input).unwrap();
    let nominal = generate_simulation_program(
        &profile,
        PostInput {
            moves_work_mm: &moves,
            conditions: conditions(),
        },
    )
    .unwrap();
    assert_eq!(nc, nominal);
    assert!(
        nc.text
            .lines()
            .any(|l| l.starts_with("G1 ") && l.contains("F300.000"))
    );
    assert!(!nc.text.contains("CAM STOP REQUIRED"));
    let trace =
        interpret_program(&nc.text, initial(nc.required_first_move_position_work_mm)).unwrap();
    let actual: Vec<_> = trace
        .events
        .iter()
        .filter_map(|event| match &event.kind {
            NcEventKind::Motion(m) => Some(m),
            _ => None,
        })
        .collect();
    assert_eq!(actual.len(), 4);
    assert_ne!(actual[1].kind, NcMotionKind::Rapid);
    assert_eq!(actual[1].effective_feed_mm_min, Some(300.0));
    assert_eq!(actual[2].effective_feed_mm_min, Some(100.0));
}
#[test]
fn exact_stop_is_rejected_for_export_and_annotated_only_for_nominal_simulation() {
    let profile = PostProcessorProfile::grbl_3axis_mm();
    let moves = post_moves(true);
    let input = || PostInput {
        moves_work_mm: &moves,
        conditions: conditions(),
    };
    assert_eq!(
        generate_program(&profile, input()).unwrap_err(),
        PostError::UnsupportedExactStop
    );
    let nc = generate_simulation_program(&profile, input()).unwrap();
    assert_eq!(
        nc.text
            .matches("CAM STOP REQUIRED - NOMINAL SIMULATION ONLY")
            .count(),
        1
    );
    let trace =
        interpret_program(&nc.text, initial(nc.required_first_move_position_work_mm)).unwrap();
    assert_eq!(
        trace
            .events
            .iter()
            .filter(|e| matches!(e.kind, NcEventKind::Motion(_)))
            .count(),
        4
    );
    let operations = [PostBatchOperation {
        moves_work_mm: &moves,
        conditions: conditions(),
        tool_number: None,
        clearance_z_work_mm: 5.0,
    }];
    assert_eq!(
        generate_batch_program_with_provenance(&profile, &operations).unwrap_err(),
        PostError::UnsupportedExactStop
    );
    let batch = generate_simulation_batch_with_provenance(&profile, &operations).unwrap();
    assert_eq!(
        batch
            .nc()
            .text
            .matches("CAM STOP REQUIRED - NOMINAL SIMULATION ONLY")
            .count(),
        1
    );
    assert_eq!(batch.spans()[0].own_motion_count, 4);
    let trace = interpret_program(
        &batch.nc().text,
        initial(batch.nc().required_first_move_position_work_mm),
    )
    .unwrap();
    assert_eq!(
        trace
            .events
            .iter()
            .filter(|e| matches!(e.kind, NcEventKind::Motion(_)))
            .count(),
        4
    );
}
