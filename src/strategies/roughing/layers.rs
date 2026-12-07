//! Niveles horizontales de desbaste, en mm y coordenadas modelo.
//! Sin geometria STL, herramienta, movimientos, interfaz ni simulacion.

use std::sync::atomic::{AtomicBool, Ordering};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum LayerError {
    InvalidInput,
    TooManyLevels,
    ArithmeticRange,
    Cancelled,
}

/// Plan inmutable de cotas descendentes, sin almacenamiento por nivel.
/// Excluye top_z e incluye bottom_z; conserva el calculo f64 original.
/// La construccion valida la secuencia completa una sola vez, sin asignar memoria.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct LevelPlan {
    top_z: f64,
    bottom_z: f64,
    stepdown: f64,
    span: f64,
    count: usize,
}

impl LevelPlan {
    /// max_levels deriva del presupuesto de movimientos y filas del trabajo.
    /// El indice tambien debe conservar su representacion exacta en f64.
    pub(crate) fn new(
        top_z: f64,
        bottom_z: f64,
        stepdown: f64,
        max_levels: usize,
        cancelled: &AtomicBool,
    ) -> Result<Self, LayerError> {
        if cancelled.load(Ordering::Relaxed) {
            return Err(LayerError::Cancelled);
        }
        let limit = max_levels.min(usize::try_from((1_u64 << 53) - 1).unwrap_or(usize::MAX));
        if !top_z.is_finite()
            || !bottom_z.is_finite()
            || !stepdown.is_finite()
            || stepdown <= 0.0
            || bottom_z > top_z
        {
            return Err(LayerError::InvalidInput);
        }
        let span = top_z - bottom_z;
        let mut plan = Self {
            top_z,
            bottom_z,
            stepdown,
            span,
            count: 0,
        };
        if top_z == bottom_z {
            return Ok(plan);
        }
        if !span.is_finite() {
            return Err(LayerError::ArithmeticRange);
        }
        let estimate = (span / stepdown).ceil().max(1.0);
        if !estimate.is_finite() || estimate > limit as f64 {
            return Err(LayerError::TooManyLevels);
        }
        // No usar ceil como longitud exacta: el redondeo puede adelantar o
        // retrasar la ultima cota. Comprobar la misma secuencia que antes.
        let mut previous = top_z;
        for i in 1..=limit {
            if cancelled.load(Ordering::Relaxed) {
                return Err(LayerError::Cancelled);
            }
            let z = plan.z_at(i);
            if !z.is_finite() || z >= previous {
                return Err(LayerError::ArithmeticRange);
            }
            if z == bottom_z {
                plan.count = i;
                return Ok(plan);
            }
            previous = z;
        }
        Err(LayerError::TooManyLevels)
    }

    fn z_at(self, i: usize) -> f64 {
        let distance = i as f64 * self.stepdown;
        if distance >= self.span {
            self.bottom_z
        } else {
            (self.top_z - distance).max(self.bottom_z)
        }
    }

    pub(crate) fn len(self) -> usize {
        self.count
    }
    pub(crate) fn top_z(self) -> f64 {
        self.top_z
    }
    pub(crate) fn bottom_z(self) -> f64 {
        self.bottom_z
    }

    pub(crate) fn matches(self, top_z: f64, bottom_z: f64, stepdown: f64) -> bool {
        self.top_z.to_bits() == top_z.to_bits()
            && self.bottom_z.to_bits() == bottom_z.to_bits()
            && self.stepdown.to_bits() == stepdown.to_bits()
    }

    /// Las cotas ya verificadas se reproducen con la misma formula, sin Vec.
    pub(crate) fn iter(self) -> impl ExactSizeIterator<Item = f64> {
        (0..self.count).map(move |i| self.z_at(i + 1))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn descending_levels(top: f64, bottom: f64, step: f64) -> Result<Vec<f64>, LayerError> {
        LevelPlan::new(top, bottom, step, 1_000_000, &AtomicBool::new(false))
            .map(|p| p.iter().collect())
    }

    #[test]
    fn immutable_plan_counts_and_replays_exact_levels() {
        let cases = [
            (0.0, -72.18, 6.0),
            (7.25, -2.13, 0.37),
            (0.0, -0.3, 0.1),
            (100.0, -2.0, 0.125),
            (12.0, 11.0, 5.0),
            (12.0, 12.0, 5.0),
            (1.0, -0.1, 0.1),
            (10.0, 9.0, 0.3333333333333333),
        ];
        for (top, bottom, step) in cases {
            let plan =
                LevelPlan::new(top, bottom, step, 1_000_000, &AtomicBool::new(false)).unwrap();
            assert!(plan.matches(top, bottom, step));
            assert!(!plan.matches(top, bottom, step * 2.0));
            let mut reference = Vec::new();
            if top != bottom {
                let span = top - bottom;
                for i in 1..=1_000_000 {
                    let distance = i as f64 * step;
                    let z = if distance >= span {
                        bottom
                    } else {
                        (top - distance).max(bottom)
                    };
                    reference.push(z.to_bits());
                    if z == bottom {
                        break;
                    }
                }
            }
            assert_eq!(plan.len(), reference.len());
            assert_eq!(plan.iter().len(), plan.len());
            assert_eq!(plan.iter().map(f64::to_bits).collect::<Vec<_>>(), reference);
            assert_eq!(plan.iter().map(f64::to_bits).collect::<Vec<_>>(), reference);
        }
    }

    #[test]
    fn partial_last_level() {
        assert_eq!(
            descending_levels(0.0, -23.0, 5.0).unwrap(),
            vec![-5.0, -10.0, -15.0, -20.0, -23.0]
        );
    }

    #[test]
    fn exact_multiple_without_duplicate_bottom() {
        assert_eq!(
            descending_levels(10.0, -5.0, 5.0).unwrap(),
            vec![5.0, 0.0, -5.0]
        );
    }

    #[test]
    fn single_partial_level_and_zero_depth() {
        assert_eq!(descending_levels(12.0, 11.0, 5.0).unwrap(), vec![11.0]);
        assert!(descending_levels(12.0, 12.0, 5.0).unwrap().is_empty());
    }

    #[test]
    fn fractional_steps_and_exact_bottom() {
        let levels = descending_levels(0.0, -0.3, 0.1).unwrap();
        assert_eq!(levels, vec![-0.1, -0.2, -0.3]);
        let levels = descending_levels(7.25, -2.13, 0.37).unwrap();
        assert_eq!(levels.last().copied(), Some(-2.13));
        let mut previous = 7.25;
        for z in levels {
            assert!(z < previous);
            assert!(z >= -2.13);
            assert!(previous - z <= 0.37 + 1e-12);
            previous = z;
        }
    }

    #[test]
    fn deterministic_and_no_accumulated_subtractions() {
        let a = descending_levels(100.0, -2.0, 0.125).unwrap();
        let b = descending_levels(100.0, -2.0, 0.125).unwrap();
        assert_eq!(a.len(), 816);
        for (i, (x, y)) in a.iter().zip(&b).enumerate() {
            assert_eq!(x.to_bits(), y.to_bits());
            assert_eq!(*x, 100.0 - (i + 1) as f64 * 0.125);
        }
    }

    #[test]
    fn rejects_invalid_inputs() {
        for (top, bottom, step) in [
            (0.0, 1.0, 1.0),
            (0.0, -1.0, 0.0),
            (0.0, -1.0, -1.0),
            (f64::NAN, -1.0, 1.0),
            (0.0, f64::NEG_INFINITY, 1.0),
            (0.0, -1.0, f64::INFINITY),
        ] {
            assert_eq!(
                descending_levels(top, bottom, step),
                Err(LayerError::InvalidInput)
            );
        }
    }

    #[test]
    fn rejects_resource_and_arithmetic_limits() {
        assert_eq!(
            descending_levels(0.0, -1_000_001.0, 1.0),
            Err(LayerError::TooManyLevels)
        );
        assert_eq!(
            descending_levels(f64::MAX, -f64::MAX, 1.0),
            Err(LayerError::ArithmeticRange)
        );
        assert_eq!(
            descending_levels(1e16, 1e16 - 4.0, 0.5),
            Err(LayerError::ArithmeticRange)
        );
    }
    #[test]
    fn levels_use_supplied_budget_and_cancel_without_allocating() {
        let cancel = AtomicBool::new(false);
        let plan = LevelPlan::new(0., -1_000_001., 1., 1_000_001, &cancel).unwrap();
        assert_eq!(plan.len(), 1_000_001);
        assert_eq!(plan.iter().last(), Some(-1_000_001.));
        assert_eq!(
            LevelPlan::new(0., -1_000_001., 1., 1_000_000, &cancel),
            Err(LayerError::TooManyLevels)
        );
        assert_eq!(LevelPlan::new(0., 0., 1., 0, &cancel).unwrap().len(), 0);
        assert_eq!(
            LevelPlan::new(0., -1., 1., 0, &cancel),
            Err(LayerError::TooManyLevels)
        );
        cancel.store(true, Ordering::Relaxed);
        assert_eq!(
            LevelPlan::new(0., -1., 1., 1, &cancel),
            Err(LayerError::Cancelled)
        );
    }
}
