//! Enlaces internos del acabado paralelo; sin NC ni simulacion.

use cam_libre_visor::toolpath::Toolpath;
use cam_libre_visor::toolpath_links::{PlannedMove, PlannedMoveKind, PlannedToolpath};
use std::fmt;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlanningError {
    InvalidHeights,
    ClearanceTooLow,
    NonFiniteContact,
    ArithmeticRange,
    InsufficientMemory,
}

impl fmt::Display for PlanningError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidHeights => {
                f.write_str("Alturas CAM invalidas: despeje > aproximacion > 0")
            }
            Self::ClearanceTooLow => f.write_str("Despeje global insuficiente para la aproximacion y los contactos de esta operacion"),
            Self::NonFiniteContact => f.write_str("Contacto CAM no finito o vacio"),
            Self::ArithmeticRange => f.write_str("Alturas CAM fuera de rango aritmetico"),
            Self::InsufficientMemory => f.write_str("Memoria insuficiente para movimientos CAM"),
        }
    }
}
impl std::error::Error for PlanningError {}

/// Despeje fijo sobre max(cima STL, cima bruto), comun al proyecto.
/// Aproximacion relativa a max(cima STL, cima bruto, puntas calculadas).
/// Si no cabe la aproximacion, rechazar; nunca elevar el despeje localmente.
/// Las operaciones anteriores y el orden zigzag quedan intactos.
/// La primera posicion se supone en el inicio del primer segmento a Zsegura:
/// NO se genera un movimiento desde origen maquina o posicion actual.
pub(crate) fn build(
    path: &Toolpath,
    model_stock_top_z: f64,
    approach_above_top_mm: f64,
    clearance_above_top_mm: f64,
) -> Result<PlannedToolpath, PlanningError> {
    build_with_reference(
        path,
        model_stock_top_z,
        approach_above_top_mm,
        clearance_above_top_mm,
        None,
    )
}

/// El montaje puede aumentar la referencia local, nunca el despeje global.
pub(super) fn build_with_reference(
    path: &Toolpath,
    model_stock_top_z: f64,
    approach_above_top_mm: f64,
    clearance_above_top_mm: f64,
    mounting_top_z: Option<f64>,
) -> Result<PlannedToolpath, PlanningError> {
    if mounting_top_z.is_some_and(|z| !z.is_finite())
        || !model_stock_top_z.is_finite()
        || !approach_above_top_mm.is_finite()
        || !clearance_above_top_mm.is_finite()
        || approach_above_top_mm <= 0.0
        || clearance_above_top_mm <= approach_above_top_mm
        || clearance_above_top_mm > 1_000_000.0
    {
        return Err(PlanningError::InvalidHeights);
    }

    let mut reference_z = model_stock_top_z.max(mounting_top_z.unwrap_or(model_stock_top_z));
    for segment in &path.segments {
        if segment.points.is_empty() {
            return Err(PlanningError::NonFiniteContact);
        }
        for position in &segment.points {
            if position.iter().any(|v| !v.is_finite()) {
                return Err(PlanningError::NonFiniteContact);
            }
            reference_z = reference_z.max(position[2]);
        }
    }
    let approach_z = reference_z + approach_above_top_mm;
    let clearance_z = model_stock_top_z + clearance_above_top_mm;
    if !approach_z.is_finite()
        || !clearance_z.is_finite()
        || reference_z >= approach_z
        || model_stock_top_z >= clearance_z
    {
        return Err(PlanningError::ArithmeticRange);
    }
    if approach_z >= clearance_z {
        return Err(PlanningError::ClearanceTooLow);
    }

    // Cada segmento tiene N-1 cortes, cuatro movimientos verticales y
    // como maximo una travesia. Reservar una sola vez evita duplicar capacidad.
    let upper = path
        .segments
        .iter()
        .try_fold(0usize, |total, segment| {
            total.checked_add(segment.points.len().checked_add(4)?)
        })
        .ok_or(PlanningError::ArithmeticRange)?;
    let mut moves = Vec::new();
    moves
        .try_reserve_exact(upper)
        .map_err(|_| PlanningError::InsufficientMemory)?;
    let mut previous_safe: Option<[f64; 3]> = None;
    for (index, segment) in path.segments.iter().enumerate() {
        let first = segment.points[0];
        let last = *segment.points.last().expect("Segmento verificado no vacio");
        let safe_start = [first[0], first[1], clearance_z];
        let approach_start = [first[0], first[1], approach_z];
        let approach_end = [last[0], last[1], approach_z];
        let safe_end = [last[0], last[1], clearance_z];
        // Only the first segment enters from global clearance. Subsequent
        // segments traverse at local approach height; never cut across gaps.
        if index == 0 {
            moves.push(PlannedMove {
                kind: PlannedMoveKind::Approach,
                from: safe_start,
                to: approach_start,
                pass_index: segment.pass_index,
                feed_mm_min: None,
                stop_after: false,
            });
        } else if let Some(safe) = previous_safe
            && safe != approach_start
        {
            moves.push(PlannedMove {
                kind: PlannedMoveKind::RapidTraverse,
                from: safe,
                to: approach_start,
                pass_index: segment.pass_index,
                feed_mm_min: None,
                stop_after: false,
            });
        }
        moves.push(PlannedMove {
            kind: PlannedMoveKind::Approach,
            from: approach_start,
            to: first,
            pass_index: segment.pass_index,
            feed_mm_min: None,
            stop_after: false,
        });
        for pair in segment.points.windows(2) {
            moves.push(PlannedMove {
                kind: PlannedMoveKind::Cutting,
                from: pair[0],
                to: pair[1],
                pass_index: segment.pass_index,
                feed_mm_min: None,
                stop_after: false,
            });
        }
        moves.push(PlannedMove {
            kind: PlannedMoveKind::Retract,
            from: last,
            to: approach_end,
            pass_index: segment.pass_index,
            feed_mm_min: None,
            stop_after: false,
        });
        if index + 1 == path.segments.len() {
            moves.push(PlannedMove {
                kind: PlannedMoveKind::Retract,
                from: approach_end,
                to: safe_end,
                pass_index: segment.pass_index,
                feed_mm_min: None,
                stop_after: false,
            });
        }
        previous_safe = Some(approach_end);
    }
    Ok(PlannedToolpath {
        moves,
        reference_z,
        approach_z,
        clearance_z,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use cam_libre_visor::toolpath::RasterPattern;

    fn toolpath(rows: Vec<Vec<Option<[f64; 3]>>>, pattern: RasterPattern) -> Toolpath {
        let total = rows.len() * rows[0].len();
        Toolpath::from_contact_grid_with_pattern(rows, total, pattern).unwrap()
    }
    fn p(x: f64, y: f64, z: f64) -> Option<[f64; 3]> {
        Some([x, y, z])
    }

    #[test]
    fn local_traverses_and_global_endpoints_are_continuous() {
        let path = toolpath(
            vec![
                vec![p(0.0, 0.0, 5.0), p(1.0, 0.0, 7.0)],
                vec![p(1.0, 1.0, 6.0), p(0.0, 1.0, 5.0)],
            ],
            RasterPattern::Zigzag,
        );
        let plan = build(&path, 8.0, 2.0, 10.0).unwrap();
        assert_eq!(
            (plan.reference_z, plan.approach_z, plan.clearance_z),
            (8.0, 10.0, 18.0)
        );
        let rapid: Vec<_> = plan
            .moves
            .iter()
            .filter(|m| m.kind == PlannedMoveKind::RapidTraverse)
            .collect();
        assert_eq!(rapid.len(), 1);
        assert_eq!(rapid[0].from[2].to_bits(), plan.approach_z.to_bits());
        assert_eq!(rapid[0].to[2].to_bits(), plan.approach_z.to_bits());
        assert_eq!(plan.moves.first().unwrap().from[2], plan.clearance_z);
        assert_eq!(plan.moves.last().unwrap().to[2], plan.clearance_z);
        assert_eq!(
            plan.moves
                .iter()
                .filter(|m| m.from[2] == plan.clearance_z || m.to[2] == plan.clearance_z)
                .count(),
            2
        );
        assert_eq!(plan.moves.len(), 9);
        for pair in plan.moves.windows(2) {
            assert_eq!(pair[0].to, pair[1].from);
        }
    }

    #[test]
    fn no_bridge_across_contact_gap_and_one_point_segment_is_safe_preview() {
        let path = toolpath(
            vec![vec![p(0.0, 0.0, 1.0), None, p(2.0, 0.0, 2.0)]],
            RasterPattern::Unidirectional,
        );
        let plan = build(&path, 3.0, 1.0, 5.0).unwrap();
        assert_eq!(
            plan.moves
                .iter()
                .filter(|m| m.kind == PlannedMoveKind::Cutting)
                .count(),
            0
        );
        assert_eq!(
            plan.moves
                .iter()
                .filter(|m| m.kind == PlannedMoveKind::RapidTraverse)
                .count(),
            1
        );
        assert_eq!(plan.moves.len(), 7);
    }

    #[test]
    fn zigzag_reuses_original_order_and_keeps_contact_bits() {
        let path = toolpath(
            vec![
                vec![p(0.0, 0.0, 1.0), p(1.0, 0.0, 1.0)],
                vec![p(0.0, 1.0, -0.0), p(1.0, 1.0, -0.0)],
            ],
            RasterPattern::Zigzag,
        );
        let plan = build(&path, 1.0, 1.0, 4.0).unwrap();
        let cut: Vec<_> = plan
            .moves
            .iter()
            .filter(|m| m.kind == PlannedMoveKind::Cutting)
            .collect();
        assert_eq!(cut.len(), 2);
        assert_eq!(cut[0].from, [0.0, 0.0, 1.0]);
        assert_eq!(cut[1].from[0], 1.0);
        assert_eq!(cut[1].to[0], 0.0);
        assert_eq!(cut[1].from[2].to_bits(), (-0.0_f64).to_bits());
    }

    #[test]
    fn global_clearance_is_independent_of_contact_height() {
        let high = toolpath(vec![vec![p(0.0, 0.0, 12.0)]], RasterPattern::Unidirectional);
        let low = toolpath(vec![vec![p(0.0, 0.0, 3.0)]], RasterPattern::Unidirectional);
        let a = build(&high, 5.0, 1.0, 10.0).unwrap();
        let b = build(&low, 5.0, 1.0, 10.0).unwrap();
        assert_eq!((a.reference_z, a.approach_z), (12.0, 13.0));
        assert_eq!((b.reference_z, b.approach_z), (5.0, 6.0));
        assert_eq!(a.clearance_z, 15.0);
        assert_eq!(a.clearance_z, b.clearance_z);
        assert_eq!(a.moves.first().unwrap().from[2], a.clearance_z);
        assert_eq!(b.moves.last().unwrap().to[2], b.clearance_z);
        assert_eq!(
            build(&high, 5.0, 1.0, 8.0).unwrap_err(),
            PlanningError::ClearanceTooLow
        );
        assert_eq!(
            build(&high, 5.0, 1.0, 5.0).unwrap_err(),
            PlanningError::ClearanceTooLow
        );
    }

    #[test]
    fn invalid_heights_or_overflow_are_rejected_without_moves() {
        let path = toolpath(vec![vec![p(0.0, 0.0, 2.0)]], RasterPattern::Unidirectional);
        for (approach, clearance) in [
            (0.0, 5.0),
            (2.0, 2.0),
            (3.0, 2.0),
            (f64::NAN, 10.0),
            (f64::INFINITY, 10.0),
            (2.0, f64::NAN),
            (2.0, 1_000_001.0),
        ] {
            assert_eq!(
                build(&path, 0.0, approach, clearance).unwrap_err(),
                PlanningError::InvalidHeights
            );
        }
        assert_eq!(
            build(&path, f64::MAX, 1.0, 10.0).unwrap_err(),
            PlanningError::ArithmeticRange
        );
    }

    #[test]
    fn no_contact_means_no_moves() {
        let path = toolpath(vec![vec![None, None]], RasterPattern::Unidirectional);
        let plan = build(&path, 1.0, 2.0, 10.0).unwrap();
        assert_eq!(plan.moves.len(), 0);
    }

    #[test]
    fn invalid_external_segment_is_rejected() {
        let mut path = toolpath(vec![vec![p(0.0, 0.0, 1.0)]], RasterPattern::Unidirectional);
        path.segments[0].points[0][0] = f64::NAN;
        assert_eq!(
            build(&path, 1.0, 1.0, 4.0).unwrap_err(),
            PlanningError::NonFiniteContact
        );
    }
}
