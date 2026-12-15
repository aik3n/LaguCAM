//! Reglas de secuencia y alturas exclusivas del acabado paralelo.
//! El motor comun conserva continuidad, avances, limites numericos y cancelacion.
use cam_libre_visor::toolpath_links::{PlannedMove, PlannedMoveKind, PlannedToolpath};
use cam_libre_visor::toolpath_validation::{
    IssueCode, ValidationReport, ValidationRules, validate_with_rules_cancelable,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Phase {
    AtClearance,
    ToContact,
    Cutting,
    BetweenSegments,
}

fn vertical(m: &PlannedMove) -> bool {
    m.from[0] == m.to[0] && m.from[1] == m.to[1]
}

struct ParallelRules {
    phase: Phase,
    current_pass: Option<usize>,
    completed_pass: Option<usize>,
    done_segment: bool,
    pending_rapid: Option<usize>,
}

impl Default for ParallelRules {
    fn default() -> Self {
        Self {
            phase: Phase::AtClearance,
            current_pass: None,
            completed_pass: None,
            done_segment: false,
            pending_rapid: None,
        }
    }
}

impl ValidationRules for ParallelRules {
    fn check_heights(&mut self, path: &PlannedToolpath, report: &mut ValidationReport) {
        if !path.reference_z.is_finite()
            || !path.approach_z.is_finite()
            || !path.clearance_z.is_finite()
            || !(path.reference_z < path.approach_z && path.approach_z < path.clearance_z)
            || !(path.approach_z - path.reference_z).is_finite()
            || !(path.clearance_z - path.approach_z).is_finite()
        {
            report.error(
                IssueCode::InvalidHeights,
                None,
                format!(
                    "Z de referencia {}, aproximacion {} y despeje {} deben ser finitas y crecientes",
                    path.reference_z, path.approach_z, path.clearance_z
                ),
            );
        }
    }

    fn check_move(
        &mut self,
        path: &PlannedToolpath,
        i: usize,
        m: &PlannedMove,
        report: &mut ValidationReport,
    ) {
        let at = Some((i, m.pass_index));
        if self.phase != Phase::AtClearance
            && m.kind != PlannedMoveKind::RapidTraverse
            && self.current_pass.is_some_and(|pass| pass != m.pass_index)
        {
            report.error(
                IssueCode::WrongPass,
                at,
                "El indice no coincide con la pasada activa",
            );
        }
        match m.kind {
            PlannedMoveKind::ControlledTraverse => {
                report.error(
                    IssueCode::WrongOrder,
                    at,
                    "Traslado controlado no previsto por el acabado paralelo",
                );
            }
            PlannedMoveKind::RapidTraverse => {
                if m.from[2] != path.approach_z || m.to[2] != path.approach_z {
                    report.error(
                        IssueCode::WrongClearance,
                        at,
                        format!(
                            "G0 horizontal exige Z={} en ambos extremos; Z={} -> {}",
                            path.approach_z, m.from[2], m.to[2]
                        ),
                    );
                }
                if self.phase != Phase::BetweenSegments
                    || !self.done_segment
                    || self.pending_rapid.is_some()
                {
                    report.error(
                        IssueCode::WrongOrder,
                        at,
                        "G0 solo entre tramos completamente retirados",
                    );
                } else {
                    self.pending_rapid = Some(m.pass_index);
                }
            }
            PlannedMoveKind::Approach | PlannedMoveKind::Retract => {
                if !vertical(m) {
                    report.error(
                        IssueCode::NonVerticalControlledMove,
                        at,
                        "Aproximacion/retirada debe tener XY constante",
                    );
                }
                let descending = m.kind == PlannedMoveKind::Approach;
                if (descending && m.to[2] >= m.from[2]) || (!descending && m.to[2] <= m.from[2]) {
                    report.error(
                        IssueCode::WrongVerticalDirection,
                        at,
                        "Aproximacion debe bajar; retirada debe subir",
                    );
                }
                match (self.phase, m.kind) {
                    (Phase::AtClearance, PlannedMoveKind::Approach) => {
                        if i != 0 || m.from[2] != path.clearance_z || m.to[2] != path.approach_z {
                            report.error(
                                IssueCode::WrongClearance,
                                at,
                                "Primera aproximacion: Zdespeje -> Zapróximacion",
                            );
                        }
                        if let Some(pass) = self.completed_pass
                            && m.pass_index < pass
                        {
                            report.error(
                                IssueCode::BackwardPass,
                                at,
                                "El indice de pasada retrocede",
                            );
                        }
                        if let Some(pass) = self.pending_rapid
                            && m.pass_index != pass
                        {
                            report.error(
                                IssueCode::WrongPass,
                                at,
                                "El enlace G0 apunta a otra pasada",
                            );
                        }
                        self.current_pass = Some(m.pass_index);
                        self.pending_rapid = None;
                        self.phase = Phase::ToContact;
                    }
                    (Phase::ToContact | Phase::BetweenSegments, PlannedMoveKind::Approach) => {
                        if self.phase == Phase::BetweenSegments {
                            if self.completed_pass.is_some_and(|pass| m.pass_index < pass) {
                                report.error(
                                    IssueCode::BackwardPass,
                                    at,
                                    "El indice de pasada retrocede",
                                );
                            }
                            if self.pending_rapid.is_some_and(|pass| pass != m.pass_index) {
                                report.error(
                                    IssueCode::WrongPass,
                                    at,
                                    "El enlace G0 apunta a otra pasada",
                                );
                            }
                            self.current_pass = Some(m.pass_index);
                            self.pending_rapid = None;
                        }
                        if m.from[2] != path.approach_z || m.to[2] > path.reference_z {
                            report.error(
                                IssueCode::WrongClearance,
                                at,
                                "Segunda aproximacion: Zapróximacion -> contacto bajo Zref",
                            );
                        }
                        self.phase = Phase::Cutting;
                    }
                    (Phase::Cutting, PlannedMoveKind::Retract) => {
                        if m.from[2] > path.reference_z || m.to[2] != path.approach_z {
                            report.error(
                                IssueCode::WrongClearance,
                                at,
                                "Primera retirada: contacto bajo Zref -> Zapróximacion",
                            );
                        }
                        self.done_segment = true;
                        self.completed_pass = self.current_pass;
                        self.current_pass = None;
                        self.phase = Phase::BetweenSegments;
                    }
                    (Phase::BetweenSegments, PlannedMoveKind::Retract) => {
                        if i + 1 != path.moves.len() || self.pending_rapid.is_some() {
                            report.error(
                                IssueCode::WrongOrder,
                                at,
                                "La retirada global solo corresponde al final de la operacion",
                            );
                        }
                        if self.completed_pass != Some(m.pass_index) {
                            report.error(IssueCode::WrongPass, at, "Retirada final de otra pasada");
                        }
                        if m.from[2] != path.approach_z || m.to[2] != path.clearance_z {
                            report.error(
                                IssueCode::WrongClearance,
                                at,
                                "Segunda retirada: Zapróximacion -> Zdespeje",
                            );
                        }
                        self.phase = Phase::AtClearance;
                    }
                    _ => report.error(
                        IssueCode::WrongOrder,
                        at,
                        "Aproximacion/retirada en orden incorrecto",
                    ),
                }
            }
            PlannedMoveKind::Cutting => {
                if self.phase != Phase::Cutting {
                    report.error(IssueCode::WrongOrder, at, "Corte sin aproximacion completa");
                }
                if m.from[2] > path.reference_z || m.to[2] > path.reference_z {
                    report.error(
                        IssueCode::CuttingAboveReference,
                        at,
                        "Corte por encima de Zref",
                    );
                }
            }
        }
    }

    fn finish(&mut self, _path: &PlannedToolpath, report: &mut ValidationReport) {
        if self.phase != Phase::AtClearance || self.pending_rapid.is_some() {
            report.error(
                IssueCode::UnfinishedSequence,
                None,
                "La operacion termina sin retirada completa o con un G0 pendiente",
            );
        }
    }
}

pub(crate) fn validate_cancelable<E>(
    path: &PlannedToolpath,
    check_cancelled: impl FnMut() -> Result<(), E>,
) -> Result<ValidationReport, E> {
    validate_with_rules_cancelable(path, ParallelRules::default(), check_cancelled)
}

#[cfg(test)]
pub(crate) fn validate(path: &PlannedToolpath) -> ValidationReport {
    match validate_cancelable(path, || Ok::<(), std::convert::Infallible>(())) {
        Ok(report) => report,
        Err(never) => match never {},
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cam_libre_visor::toolpath::{RasterPattern, Toolpath};

    fn hit(x: f64, y: f64, z: f64) -> Option<[f64; 3]> {
        Some([x, y, z])
    }

    fn plan(pattern: RasterPattern) -> PlannedToolpath {
        let contact = Toolpath::from_contact_grid_with_pattern(
            vec![
                vec![hit(0.0, 0.0, 1.0), hit(1.0, 0.0, 2.0)],
                vec![hit(0.0, 1.0, 1.0), hit(1.0, 1.0, 2.0)],
            ],
            4,
            pattern,
        )
        .unwrap();
        super::super::links::build(&contact, 4.0, 2.0, 10.0).unwrap()
    }
    fn has(report: &ValidationReport, code: IssueCode) -> bool {
        report.issues.iter().any(|x| x.code == code)
    }

    #[test]
    fn d6_optional_move_feed_structural_contract() {
        let mut path = plan(RasterPattern::Zigzag);
        let cutting = path
            .moves
            .iter()
            .position(|m| m.kind == PlannedMoveKind::Cutting)
            .unwrap();
        path.moves[cutting].feed_mm_min = Some(250.0);
        assert!(validate(&path).is_structurally_valid());
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY, 1_000_001.0] {
            path.moves[cutting].feed_mm_min = Some(bad);
            let report = validate(&path);
            assert!(!report.is_structurally_valid());
            assert!(has(&report, IssueCode::InvalidFeed));
        }
        path.moves[cutting].feed_mm_min = None;
        let rapid = path
            .moves
            .iter()
            .position(|m| m.kind == PlannedMoveKind::RapidTraverse)
            .unwrap();
        path.moves[rapid].feed_mm_min = Some(100.0);
        assert!(has(&validate(&path), IssueCode::InvalidFeed));
    }

    #[test]
    fn accepts_generated_unidirectional_and_zigzag_without_mutating() {
        for pattern in [RasterPattern::Unidirectional, RasterPattern::Zigzag] {
            let path = plan(pattern);
            let saved = path.clone();
            let report = validate(&path);
            assert!(report.is_structurally_valid(), "{:?}", report.issues);
            assert!(report.issues.is_empty());
            assert_eq!(report.checked_moves, path.moves.len());
            assert_eq!(report.cutting_moves, 2);
            assert_eq!(path, saved);
        }
    }
    #[test]
    fn catches_discontinuity_with_exact_movement_index() {
        let mut path = plan(RasterPattern::Zigzag);
        path.moves[4].to[0] += 0.25;
        let report = validate(&path);
        let issue = report
            .issues
            .iter()
            .find(|x| x.code == IssueCode::Discontinuity)
            .unwrap();
        assert_eq!((issue.move_index, issue.pass_index), (Some(5), Some(1)));
        assert!(!report.is_structurally_valid());
    }
    #[test]
    fn catches_rapid_below_local_approach() {
        let mut path = plan(RasterPattern::Zigzag);
        path.moves[4].from[2] -= 1.0;
        path.moves[4].to[2] -= 1.0;
        assert!(has(&validate(&path), IssueCode::WrongClearance));
    }
    #[test]
    fn catches_wrong_sequence_and_missing_retract() {
        let mut path = plan(RasterPattern::Unidirectional);
        path.moves[0].kind = PlannedMoveKind::Cutting;
        assert!(has(&validate(&path), IssueCode::WrongOrder));
        let mut path = plan(RasterPattern::Unidirectional);
        path.moves.pop();
        assert!(has(&validate(&path), IssueCode::UnfinishedSequence));
    }
    #[test]
    fn catches_lateral_approach_and_wrong_vertical_direction() {
        let mut path = plan(RasterPattern::Unidirectional);
        path.moves[0].to[0] += 1.0;
        assert!(has(&validate(&path), IssueCode::NonVerticalControlledMove));
        let mut path = plan(RasterPattern::Unidirectional);
        path.moves[0].to[2] = path.moves[0].from[2] + 1.0;
        assert!(has(&validate(&path), IssueCode::WrongVerticalDirection));
    }
    #[test]
    fn catches_zero_length_and_cutting_above_reference() {
        let mut path = plan(RasterPattern::Unidirectional);
        path.moves[2].to = path.moves[2].from;
        assert!(has(&validate(&path), IssueCode::ZeroLength));
        let mut path = plan(RasterPattern::Unidirectional);
        path.moves[2].to[2] = path.reference_z + 1.0;
        assert!(has(&validate(&path), IssueCode::CuttingAboveReference));
    }
    #[test]
    fn catches_nonfinite_and_arithmetic_overflow() {
        let mut path = plan(RasterPattern::Unidirectional);
        path.moves[2].to[0] = f64::NAN;
        assert!(has(&validate(&path), IssueCode::InvalidCoordinates));
        let mut path = plan(RasterPattern::Unidirectional);
        path.moves[2].from[0] = -f64::MAX;
        path.moves[2].to[0] = f64::MAX;
        assert!(has(&validate(&path), IssueCode::NumericOverflow));
    }
    #[test]
    fn catches_invalid_heights() {
        for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut path = plan(RasterPattern::Zigzag);
            path.clearance_z = value;
            assert!(has(&validate(&path), IssueCode::InvalidHeights));
        }
        let mut path = plan(RasterPattern::Zigzag);
        path.clearance_z = path.approach_z;
        assert!(has(&validate(&path), IssueCode::InvalidHeights));
    }
    #[test]
    fn catches_wrong_and_backward_pass_indices() {
        let mut path = plan(RasterPattern::Unidirectional);
        path.moves[3].pass_index = 12;
        assert!(has(&validate(&path), IssueCode::WrongPass));
        let mut path = plan(RasterPattern::Unidirectional);
        for movement in &mut path.moves[..4] {
            movement.pass_index = 3;
        }
        assert!(has(&validate(&path), IssueCode::BackwardPass));
    }
    #[test]
    fn empty_is_a_warning_not_an_executable_toolpath() {
        let path = Toolpath::from_contact_grid(vec![vec![None, None]], 2).unwrap();
        let planned = super::super::links::build(&path, 4.0, 2.0, 10.0).unwrap();
        let report = validate(&planned);
        assert!(report.is_structurally_valid());
        assert!(has(&report, IssueCode::EmptyOperation));
        assert_eq!(report.cutting_moves, 0);
    }
    #[test]
    fn isolated_contact_is_valid_preview_but_warns_no_cut() {
        let path = Toolpath::from_contact_grid(vec![vec![hit(0.0, 0.0, 1.0)]], 1).unwrap();
        let planned = super::super::links::build(&path, 4.0, 2.0, 10.0).unwrap();
        let report = validate(&planned);
        assert!(report.is_structurally_valid(), "{:?}", report.issues);
        assert!(has(&report, IssueCode::NoCutting));
        assert_eq!(report.checked_moves, 4);
    }
    #[test]
    fn gap_is_not_an_implicit_cutting_link() {
        let path = Toolpath::from_contact_grid(
            vec![vec![hit(0.0, 0.0, 1.0), None, hit(2.0, 0.0, 2.0)]],
            3,
        )
        .unwrap();
        let planned = super::super::links::build(&path, 4.0, 2.0, 10.0).unwrap();
        let report = validate(&planned);
        assert!(report.is_structurally_valid(), "{:?}", report.issues);
        assert_eq!(
            planned
                .moves
                .iter()
                .filter(|x| x.kind == PlannedMoveKind::RapidTraverse)
                .count(),
            1
        );
        assert_eq!(report.cutting_moves, 0);
    }
    #[test]
    fn dangling_or_repeated_rapid_is_rejected() {
        let mut path = plan(RasterPattern::Zigzag);
        path.moves.truncate(5);
        assert!(has(&validate(&path), IssueCode::UnfinishedSequence));
        let mut path = plan(RasterPattern::Zigzag);
        let duplicate = path.moves[4];
        path.moves.insert(5, duplicate);
        assert!(has(&validate(&path), IssueCode::WrongOrder));
    }
    #[test]
    fn cancelable_reports_match_synchronous_validation() {
        let valid = plan(RasterPattern::Zigzag);
        let mut invalid = valid.clone();
        invalid.moves[4].to[0] += 0.25;
        let mut empty = valid.clone();
        empty.moves.clear();
        let mut bad_heights = valid.clone();
        bad_heights.clearance_z = bad_heights.approach_z;
        for path in [valid, invalid, empty, bad_heights] {
            let expected = validate(&path);
            let actual = validate_cancelable(&path, || Ok::<(), ()>(())).unwrap();
            assert_eq!(actual, expected);
        }
    }

    #[test]
    fn cancellation_at_every_checkpoint_discards_the_report() {
        let valid = plan(RasterPattern::Unidirectional);
        let mut invalid = valid.clone();
        invalid.moves[0].to[0] += 1.0;
        let mut empty = valid.clone();
        empty.moves.clear();
        let mut bad_heights = valid.clone();
        bad_heights.reference_z = f64::NAN;
        for (path, early_exit) in [
            (valid, false),
            (invalid, false),
            (empty, true),
            (bad_heights, true),
        ] {
            let mut calls = 0;
            let expected = validate_cancelable(&path, || {
                calls += 1;
                Ok::<(), &'static str>(())
            })
            .unwrap();
            let checkpoints = calls;
            assert_eq!(
                checkpoints,
                if early_exit { 2 } else { path.moves.len() + 2 }
            );
            for stop in 1..=checkpoints {
                calls = 0;
                let result = validate_cancelable(&path, || {
                    calls += 1;
                    if calls == stop {
                        Err("cancelado")
                    } else {
                        Ok(())
                    }
                });
                assert_eq!(result, Err("cancelado"));
                assert_eq!(calls, stop);
            }
            assert_eq!(validate(&path), expected);
        }
    }

    #[test]
    fn parallel_rejects_ramp_that_is_neutral_structurally_valid() {
        let path = PlannedToolpath {
            reference_z: 4.,
            approach_z: 6.,
            clearance_z: 10.,
            moves: vec![
                PlannedMove {
                    kind: PlannedMoveKind::Approach,
                    from: [0., 0., 10.],
                    to: [1., 0., 2.],
                    pass_index: 8,
                    feed_mm_min: None,
                    stop_after: false,
                },
                PlannedMove {
                    kind: PlannedMoveKind::Cutting,
                    from: [1., 0., 2.],
                    to: [2., 0., 2.],
                    pass_index: 2,
                    feed_mm_min: None,
                    stop_after: false,
                },
                PlannedMove {
                    kind: PlannedMoveKind::Retract,
                    from: [2., 0., 2.],
                    to: [2., 0., 10.],
                    pass_index: 2,
                    feed_mm_min: None,
                    stop_after: false,
                },
            ],
        };
        let neutral = cam_libre_visor::toolpath_validation::validate_planned_toolpath(&path);
        assert!(neutral.is_structurally_valid());
        let strict = validate(&path);
        assert!(!strict.is_structurally_valid());
        assert!(has(&strict, IssueCode::NonVerticalControlledMove));
        assert_eq!(strict.checked_moves, neutral.checked_moves);
        assert_eq!(strict.cutting_moves, neutral.cutting_moves);
    }
}
