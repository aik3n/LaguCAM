//! Cotas descendentes en coordenadas fisicas del modelo, sin decisiones XY.
use std::sync::atomic::{AtomicBool, Ordering};

/// El techo no es una pasada: la primera cota baja como maximo el paso axial.
/// La ultima coincide exactamente con el fondo. No se inventan cortes si no
/// existe espesor. La tolerancia solo absorbe redondeos de aritmetica f64.
pub(crate) fn generate(
    top: f64,
    floor: f64,
    axial_mm: f64,
    max_levels: usize,
    cancel: &AtomicBool,
) -> Result<Vec<f64>, String> {
    if cancel.load(Ordering::Relaxed) {
        return Err("Niveles 3D cancelados".into());
    }
    let span = top - floor;
    if !top.is_finite()
        || !floor.is_finite()
        || !span.is_finite()
        || span < 0.0
        || !axial_mm.is_finite()
        || axial_mm <= 0.0
        || max_levels == 0
        || max_levels > u32::MAX as usize
    {
        return Err("Entradas de niveles 3D invalidas".into());
    }
    if span == 0.0 {
        return Ok(Vec::new());
    }
    let tol = (8.0 * f64::EPSILON * span.max(axial_mm)).min(axial_mm * 1e-9);
    if span / axial_mm > max_levels as f64 + tol / axial_mm {
        return Err("Presupuesto de niveles 3D excedido".into());
    }
    let mut result = Vec::new();
    let mut previous = top;
    for i in 1..=max_levels {
        if cancel.load(Ordering::Relaxed) {
            return Err("Niveles 3D cancelados".into());
        }
        let nominal = (-axial_mm).mul_add(i as f64, top);
        let next = if nominal <= floor || nominal - floor <= tol {
            floor
        } else {
            nominal
        };
        if !next.is_finite() || next >= previous || previous - next > axial_mm + tol {
            return Err("Paso axial 3D no representable en estas coordenadas".into());
        }
        result.try_reserve(1).map_err(|_| "Memoria insuficiente para niveles 3D")?;
        result.push(next);
        if next == floor {
            return Ok(result);
        }
        previous = next;
    }
    Err("Presupuesto de niveles 3D excedido".into())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rough_3d_levels_cover_depth_and_keep_exact_floor() {
        let c = AtomicBool::new(false);
        assert_eq!(generate(57.0, 17.0, 7.0, 10, &c).unwrap(), [50., 43., 36., 29., 22., 17.]);
        assert_eq!(generate(2.0, -2.0, 10.0, 1, &c).unwrap(), [-2.0]);
        let decimal = generate(0.9, 0.0, 0.3, 3, &c).unwrap();
        assert_eq!(decimal.len(), 3);
        assert_eq!(decimal[2], 0.0);
        assert!(generate(2.0, 2.0, 1.0, 1, &c).unwrap().is_empty());
        let deep = generate(-7.0, -9.0, 0.75, 4, &c).unwrap();
        assert_eq!(deep, [-7.75, -8.5, -9.0]);
    }

    #[test]
    fn rough_3d_levels_reject_invalid_budget_and_unrepresentable_steps() {
        let c = AtomicBool::new(false);
        for (t, b, d, n) in [(0., 1., 1., 1), (1., 0., 0., 1), (1., 0., f64::NAN, 1), (1., 0., 0.1, 2), (f64::INFINITY, 0., 1., 1), (1e16, 1e16 - 4., 0.1, 100), (1., 0., 1., 0)] {
            assert!(generate(t, b, d, n, &c).is_err());
        }
        c.store(true, Ordering::Relaxed);
        assert!(generate(1.0, 0.0, 1.0, 1, &c).is_err());
    }
}
