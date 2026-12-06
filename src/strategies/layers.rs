//! Niveles horizontales de desbaste, en mm y coordenadas modelo.
//! Sin geometria STL, herramienta, movimientos, interfaz ni simulacion.

/// Limite defensivo de recursos, no una restriccion tecnologica de corte.
const MAX_LEVELS: usize = 1_000_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum LayerError {
    InvalidInput,
    TooManyLevels,
    ArithmeticRange,
    InsufficientMemory,
}

/// Cotas descendentes desde `top_z` (excluida) hasta `bottom_z` (incluida).
/// `stepdown` es positivo; el ultimo nivel puede ser parcial.
/// No decide las cotas del bruto ni la profundidad admisible de la fresa.
/// No acumula restas de coma flotante entre niveles.
#[allow(
    dead_code,
    reason = "Se integrara en la estrategia de desbaste en D2/D3"
)]
pub(crate) fn descending_levels(
    top_z: f64,
    bottom_z: f64,
    stepdown: f64,
) -> Result<Vec<f64>, LayerError> {
    if !top_z.is_finite()
        || !bottom_z.is_finite()
        || !stepdown.is_finite()
        || stepdown <= 0.0
        || bottom_z > top_z
    {
        return Err(LayerError::InvalidInput);
    }
    if top_z == bottom_z {
        return Ok(Vec::new());
    }
    let span = top_z - bottom_z;
    if !span.is_finite() {
        return Err(LayerError::ArithmeticRange);
    }
    let estimate = (span / stepdown).ceil().max(1.0);
    if !estimate.is_finite() || estimate > MAX_LEVELS as f64 {
        return Err(LayerError::TooManyLevels);
    }
    let mut levels = Vec::new();
    levels
        .try_reserve_exact(estimate as usize)
        .map_err(|_| LayerError::InsufficientMemory)?;
    let mut previous = top_z;
    for i in 1..=MAX_LEVELS {
        let distance = i as f64 * stepdown;
        let z = if distance >= span {
            bottom_z
        } else {
            (top_z - distance).max(bottom_z)
        };
        if !z.is_finite() || z >= previous {
            return Err(LayerError::ArithmeticRange);
        }
        // Una reserva adicional puede ser necesaria por redondeo del cociente.
        if levels.len() == levels.capacity() {
            levels
                .try_reserve(1)
                .map_err(|_| LayerError::InsufficientMemory)?;
        }
        levels.push(z);
        if z == bottom_z {
            return Ok(levels);
        }
        previous = z;
    }
    Err(LayerError::TooManyLevels)
}

#[cfg(test)]
mod tests {
    use super::*;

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
}
