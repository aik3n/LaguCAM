//! Validacion ESTRUCTURAL neutral, sin politica de mecanizado ni interfaz.
//!
//! Un resultado favorable NO prueba ausencia de colisiones ni autoriza G-code:
//! no se conocen fijaciones, portaherramientas, maquina o material restante.
//! La entrada es inmutable. Los errores identifican un movimiento concreto.

use crate::toolpath_links::{PlannedMove, PlannedMoveKind, PlannedToolpath, valid_move_feed};

const MAX_ISSUES: usize = 64;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Severity {
    Error,
    Warning,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IssueCode {
    InvalidHeights,
    EmptyOperation,
    NoCutting,
    InvalidCoordinates,
    InvalidFeed,
    NumericOverflow,
    Discontinuity,
    ZeroLength,
    WrongClearance,
    NonVerticalControlledMove,
    WrongVerticalDirection,
    CuttingAboveReference,
    WrongOrder,
    WrongPass,
    BackwardPass,
    UnfinishedSequence,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ValidationIssue {
    pub severity: Severity,
    pub code: IssueCode,
    /// Indice de movimiento, comenzando en cero; None para problemas globales.
    pub move_index: Option<usize>,
    pub pass_index: Option<usize>,
    pub detail: String,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ValidationReport {
    pub checked_moves: usize,
    pub cutting_moves: usize,
    /// Todos los errores, incluso los omitidos del diagnostico acotado.
    pub error_count: usize,
    pub issues: Vec<ValidationIssue>,
}

impl ValidationReport {
    /// NO significa "apto para maquina": solo coherencia de la secuencia.
    pub fn is_structurally_valid(&self) -> bool {
        self.error_count == 0 && !self.issues.iter().any(|x| x.severity == Severity::Error)
    }

    fn push(
        &mut self,
        severity: Severity,
        code: IssueCode,
        at: Option<(usize, usize)>,
        detail: impl Into<String>,
    ) {
        if severity == Severity::Error {
            self.error_count = self.error_count.saturating_add(1);
        }
        if self.issues.len() < MAX_ISSUES {
            self.issues.push(ValidationIssue {
                severity,
                code,
                move_index: at.map(|x| x.0),
                pass_index: at.map(|x| x.1),
                detail: detail.into(),
            });
        }
    }

    pub fn error(
        &mut self,
        code: IssueCode,
        at: Option<(usize, usize)>,
        detail: impl Into<String>,
    ) {
        self.push(Severity::Error, code, at, detail);
    }

    pub fn warning(&mut self, code: IssueCode, detail: impl Into<String>) {
        self.push(Severity::Warning, code, None, detail);
    }
}

/// Reglas geometricas comunes, independientes del orden de pasadas.
/// false: coordenadas no utilizables; se reinicia la continuidad igual que antes.
#[inline]
fn check_common_move(
    report: &mut ValidationReport,
    i: usize,
    m: &PlannedMove,
    last_end: &mut Option<[f64; 3]>,
) -> bool {
    let at = Some((i, m.pass_index));
    report.checked_moves += 1;
    if !valid_move_feed(m.kind, m.feed_mm_min) {
        report.error(
            IssueCode::InvalidFeed,
            at,
            "Avance especifico invalido o asignado a G0",
        );
    }
    if m.kind == PlannedMoveKind::Cutting {
        report.cutting_moves += 1;
    }
    if !m.from.iter().chain(m.to.iter()).all(|x| x.is_finite()) {
        report.error(
            IssueCode::InvalidCoordinates,
            at,
            "Movimiento con NaN o infinito",
        );
        *last_end = None;
        return false;
    }
    if m.from
        .iter()
        .zip(m.to.iter())
        .any(|(a, b)| !(b - a).is_finite())
    {
        report.error(
            IssueCode::NumericOverflow,
            at,
            "Diferencia XYZ fuera del rango f64",
        );
        *last_end = None;
        return false;
    }
    if let Some(last) = *last_end
        && last != m.from
    {
        report.error(
            IssueCode::Discontinuity,
            at,
            format!("Salto: fin anterior {:?}, inicio actual {:?}", last, m.from),
        );
    }
    *last_end = Some(m.to);
    if m.from == m.to {
        report.error(IssueCode::ZeroLength, at, "Movimiento de longitud cero");
    }
    true
}

/// Reglas adicionales de una estrategia, sin dependencia del motor hacia ella.
/// Las comprobaciones comunes son obligatorias incluso si no hay reglas adicionales.
/// Se visita cada movimiento una sola vez; la estrategia solo recibe coordenadas
/// finitas y diferencias XYZ representables. No se certifican colisiones.
pub trait ValidationRules {
    fn check_heights(&mut self, _path: &PlannedToolpath, _report: &mut ValidationReport) {}

    fn check_move(
        &mut self,
        _path: &PlannedToolpath,
        _index: usize,
        _movement: &PlannedMove,
        _report: &mut ValidationReport,
    ) {
    }

    fn finish(&mut self, _path: &PlannedToolpath, _report: &mut ValidationReport) {}
}

struct NeutralRules;
impl ValidationRules for NeutralRules {}

/// Solo valida el contrato neutral. No sustituye a la validacion de la estrategia.
/// No presupone un plano de aproximacion, orden de pasadas ni entradas verticales.
pub fn validate_planned_toolpath(path: &PlannedToolpath) -> ValidationReport {
    match validate_planned_toolpath_cancelable(path, || Ok::<(), std::convert::Infallible>(())) {
        Ok(report) => report,
        Err(never) => match never {},
    }
}

/// Validacion neutral cancelable; un informe parcial nunca se devuelve.
pub fn validate_planned_toolpath_cancelable<E>(
    path: &PlannedToolpath,
    check_cancelled: impl FnMut() -> Result<(), E>,
) -> Result<ValidationReport, E> {
    validate_with_rules_cancelable(path, NeutralRules, check_cancelled)
}

/// Motor comun: combina estructura neutral y reglas adicionales, sin doble recorrido.
/// El callback conserva los puntos de cancelacion de la validacion anterior.
pub fn validate_with_rules_cancelable<E>(
    path: &PlannedToolpath,
    mut rules: impl ValidationRules,
    mut check_cancelled: impl FnMut() -> Result<(), E>,
) -> Result<ValidationReport, E> {
    check_cancelled()?;
    let mut report = ValidationReport::default();
    // Se conservan las tres cotas del contrato como metadatos finitos, pero
    // el significado y orden de las dos cotas locales es propio de la estrategia.
    if !path.clearance_z.is_finite()
        || !path.reference_z.is_finite()
        || !path.approach_z.is_finite()
    {
        report.error(IssueCode::InvalidHeights, None, "Cotas CAM no finitas");
    } else {
        rules.check_heights(path, &mut report);
    }
    if !report.is_structurally_valid() {
        check_cancelled()?;
        return Ok(report);
    }
    if path.moves.is_empty() {
        report.warning(
            IssueCode::EmptyOperation,
            "No existen movimientos ni cortes",
        );
        check_cancelled()?;
        return Ok(report);
    }

    let mut last_end = None;
    for (i, m) in path.moves.iter().enumerate() {
        check_cancelled()?;
        if !check_common_move(&mut report, i, m, &mut last_end) {
            continue;
        }
        if i == 0 {
            if m.kind != PlannedMoveKind::Approach {
                report.error(
                    IssueCode::WrongOrder,
                    Some((i, m.pass_index)),
                    "El primer movimiento debe ser una entrada controlada",
                );
            }
            if m.from[2] != path.clearance_z {
                report.error(
                    IssueCode::WrongClearance,
                    Some((i, m.pass_index)),
                    "La operacion debe comenzar en Z de despeje global",
                );
            }
        }
        rules.check_move(path, i, m, &mut report);
    }
    let last = path.moves.last().expect("Trayectoria no vacia");
    if last.kind != PlannedMoveKind::Retract
        || last_end.is_none_or(|end| end[2] != path.clearance_z)
    {
        report.error(
            IssueCode::UnfinishedSequence,
            None,
            "La operacion debe terminar con retirada a Z de despeje global",
        );
    }
    rules.finish(path, &mut report);
    if report.cutting_moves == 0 {
        report.warning(
            IssueCode::NoCutting,
            "Hay movimientos, pero ningun segmento de corte",
        );
    }
    check_cancelled()?;
    Ok(report)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn common_move_checks_preserve_counts_order_and_reset_continuity() {
        let mut report = ValidationReport::default();
        let mut last_end = None;
        let first = PlannedMove {
            kind: PlannedMoveKind::Cutting,
            from: [0.0, 0.0, 0.0],
            to: [1.0, 0.0, 0.0],
            pass_index: 9,
            feed_mm_min: None,
            stop_after: false,
        };
        let jump_and_zero = PlannedMove {
            from: [2.0, 0.0, 0.0],
            to: [2.0, 0.0, 0.0],
            ..first
        };
        let invalid = PlannedMove {
            from: [f64::NAN, 0.0, 0.0],
            ..first
        };
        let overflow = PlannedMove {
            from: [-f64::MAX, 0.0, 0.0],
            to: [f64::MAX, 0.0, 0.0],
            ..first
        };
        assert!(check_common_move(&mut report, 0, &first, &mut last_end));
        assert!(check_common_move(
            &mut report,
            1,
            &jump_and_zero,
            &mut last_end
        ));
        assert!(!check_common_move(&mut report, 2, &invalid, &mut last_end));
        assert_eq!(last_end, None);
        assert!(!check_common_move(&mut report, 3, &overflow, &mut last_end));
        assert_eq!(last_end, None);
        assert!(check_common_move(&mut report, 4, &first, &mut last_end));
        assert_eq!(last_end, Some(first.to));
        assert_eq!(report.checked_moves, 5);
        assert_eq!(report.cutting_moves, 5);
        assert_eq!(
            report
                .issues
                .iter()
                .map(|issue| (issue.code, issue.move_index))
                .collect::<Vec<_>>(),
            vec![
                (IssueCode::Discontinuity, Some(1)),
                (IssueCode::ZeroLength, Some(1)),
                (IssueCode::InvalidCoordinates, Some(2)),
                (IssueCode::NumericOverflow, Some(3)),
            ]
        );
        assert!(
            report
                .issues
                .iter()
                .all(|issue| issue.pass_index == Some(9))
        );
        assert!(!report.is_structurally_valid());
    }

    // Trayectoria deliberadamente no raster: rampas, dos alturas de enlace
    // y pasadas no monotonicas. Solo comprueba estructura, no espacio libre.
    fn non_raster_path() -> PlannedToolpath {
        use PlannedMoveKind::{Approach, Cutting, RapidTraverse, Retract};
        let moves = [
            (Approach, [0., 0., 10.], [1., 0., 3.], 8),
            (Cutting, [1., 0., 3.], [2., 0., 3.], 8),
            (Retract, [2., 0., 3.], [2., 0., 5.], 8),
            (RapidTraverse, [2., 0., 5.], [3., 0., 5.], 2),
            (Approach, [3., 0., 5.], [4., 0., 2.], 2),
            (Cutting, [4., 0., 2.], [5., 0., 2.], 2),
            (Retract, [5., 0., 2.], [5., 0., 7.], 2),
            (RapidTraverse, [5., 0., 7.], [6., 0., 7.], 1),
            (Approach, [6., 0., 7.], [7., 0., 1.], 1),
            (Cutting, [7., 0., 1.], [8., 0., 1.], 1),
            (Retract, [8., 0., 1.], [9., 0., 10.], 1),
        ]
        .into_iter()
        .map(|(kind, from, to, pass_index)| PlannedMove {
            kind,
            from,
            to,
            pass_index,
            feed_mm_min: None,
            stop_after: false,
        })
        .collect();
        PlannedToolpath {
            moves,
            reference_z: 4.,
            approach_z: 6.,
            clearance_z: 10.,
        }
    }

    #[test]
    fn neutral_accepts_ramps_variable_link_heights_and_unordered_passes() {
        let path = non_raster_path();
        let original = path.clone();
        let report = validate_planned_toolpath(&path);
        assert!(report.is_structurally_valid(), "{:?}", report.issues);
        assert!(report.issues.is_empty());
        assert_eq!(report.checked_moves, path.moves.len());
        assert_eq!(report.cutting_moves, 3);
        assert_eq!(path, original);
        // Las dos cotas locales son metadatos, no un plano obligatorio.
        let mut path = path;
        path.approach_z = path.reference_z;
        assert!(validate_planned_toolpath(&path).is_structurally_valid());
    }

    #[test]
    fn neutral_rejects_missing_global_endpoints_and_nonfinite_clearance() {
        let valid = non_raster_path();
        for (start, end) in [(true, false), (false, true)] {
            let mut path = valid.clone();
            if start {
                path.moves[0].from[2] -= 1.;
            }
            if end {
                path.moves.last_mut().unwrap().to[2] -= 1.;
            }
            let report = validate_planned_toolpath(&path);
            assert!(!report.is_structurally_valid());
            assert!(report.issues.iter().any(|issue| issue.code
                == if start {
                    IssueCode::WrongClearance
                } else {
                    IssueCode::UnfinishedSequence
                }));
        }
        let mut path = valid.clone();
        path.moves[0].kind = PlannedMoveKind::Cutting;
        assert!(!validate_planned_toolpath(&path).is_structurally_valid());
        let mut path = valid.clone();
        path.moves.last_mut().unwrap().kind = PlannedMoveKind::Cutting;
        assert!(!validate_planned_toolpath(&path).is_structurally_valid());
        let mut path = valid;
        path.clearance_z = f64::NAN;
        assert!(!validate_planned_toolpath(&path).is_structurally_valid());
    }

    #[test]
    fn neutral_checks_feed_continuity_and_nonzero_moves() {
        let mut path = non_raster_path();
        path.moves[1].feed_mm_min = Some(0.0);
        path.moves[3].from[0] += 0.25;
        path.moves[5].to = path.moves[5].from;
        let report = validate_planned_toolpath(&path);
        for code in [
            IssueCode::InvalidFeed,
            IssueCode::Discontinuity,
            IssueCode::ZeroLength,
        ] {
            assert!(report.issues.iter().any(|issue| issue.code == code));
        }
        assert!(!report.is_structurally_valid());
    }

    #[test]
    fn errors_beyond_diagnostic_limit_still_block() {
        let mut report = ValidationReport::default();
        for _ in 0..MAX_ISSUES {
            report.warning(IssueCode::NoCutting, "aviso");
        }
        assert!(report.is_structurally_valid());
        report.error(IssueCode::InvalidCoordinates, None, "error no almacenado");
        report.error(IssueCode::Discontinuity, None, "otro error no almacenado");
        assert_eq!(report.issues.len(), MAX_ISSUES);
        assert_eq!(report.error_count, 2);
        assert!(
            report
                .issues
                .iter()
                .all(|i| i.severity == Severity::Warning)
        );
        assert!(!report.is_structurally_valid());
    }

    #[test]
    fn neutral_cancellation_discards_partial_reports() {
        let path = non_raster_path();
        for stop in 1..=path.moves.len() + 2 {
            let mut calls = 0;
            let result = validate_planned_toolpath_cancelable(&path, || {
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
        assert_eq!(
            validate_planned_toolpath_cancelable(&path, || Ok::<(), ()>(())).unwrap(),
            validate_planned_toolpath(&path)
        );
    }
}
