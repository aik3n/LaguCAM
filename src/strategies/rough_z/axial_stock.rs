//! Rejilla conservadora experimental para cortes horizontales con cilindro nominal.
//! Predicado axial compartido con el ejecutor multinivel; banco aislado de rejilla.
#[cfg(test)]
use std::sync::atomic::{AtomicBool, Ordering};

pub(super) fn exceeds_axial(height: f64, z: f64, step: f64) -> bool {
    height > z && height - z > step
}

#[cfg(test)]
#[derive(Clone, Debug, PartialEq)]
struct AxialStock {
    min: [f64; 3],
    max: [f64; 3],
    dims: [usize; 2],
    heights: Vec<f64>,
}

#[cfg(test)]
#[derive(Debug, PartialEq)]
struct Audit {
    conflicts: usize,
    visits: usize,
    lowered: usize,
}

#[cfg(test)]
impl AxialStock {
    fn new(min: [f64; 3], max: [f64; 3], cell: f64, budget: usize) -> Result<Self, &'static str> {
        if !cell.is_finite()
            || cell <= 0.0
            || budget == 0
            || !(0..3).all(|i| {
                min[i].is_finite()
                    && max[i].is_finite()
                    && max[i] > min[i]
                    && (max[i] - min[i]).is_finite()
            })
        {
            return Err("Bruto o resolucion invalidos");
        }
        let mut dims = [0; 2];
        for i in 0..2 {
            let n = ((max[i] - min[i]) / cell).ceil();
            if !n.is_finite() || n < 1.0 || n >= usize::MAX as f64 || n > budget as f64 {
                return Err("Presupuesto de celdas agotado");
            }
            dims[i] = n as usize;
        }
        let n = dims[0]
            .checked_mul(dims[1])
            .filter(|&n| n <= budget)
            .ok_or("Presupuesto de celdas agotado")?;
        let mut heights = Vec::new();
        heights
            .try_reserve_exact(n)
            .map_err(|_| "Memoria insuficiente")?;
        heights.resize(n, max[2]);
        Ok(Self {
            min,
            max,
            dims,
            heights,
        })
    }

    // Una sola recta horizontal. Las celdas parcialmente barridas conservan
    // su cota superior. El rechazo y la cancelacion no modifican el estado.
    fn cut(
        &mut self,
        a: [f64; 2],
        b: [f64; 2],
        z: f64,
        radius: f64,
        step: f64,
        budget: usize,
        cancel: &AtomicBool,
    ) -> Result<Audit, &'static str> {
        if cancel.load(Ordering::Relaxed) {
            return Err("Cancelado");
        }
        if !a.into_iter().chain(b).all(f64::is_finite)
            || !z.is_finite()
            || z < self.min[2]
            || !radius.is_finite()
            || radius <= 0.0
            || !step.is_finite()
            || step <= 0.0
            || !(z + step).is_finite()
            || budget == 0
        {
            return Err("Corte invalido");
        }
        let delta = [b[0] - a[0], b[1] - a[1]];
        let len = delta[0].hypot(delta[1]);
        let scale = a
            .into_iter()
            .chain(b)
            .chain(self.min)
            .chain(self.max)
            .map(f64::abs)
            .fold(radius.max(len).max(1.0), f64::max);
        let guard = (256.0 * f64::EPSILON * scale).max(1e-6);
        let pitch: [f64; 2] =
            std::array::from_fn(|i| (self.max[i] - self.min[i]) / self.dims[i] as f64);
        if !len.is_finite() || guard >= radius * 0.25 || pitch.iter().any(|&p| p <= guard * 4.0) {
            return Err("Geometria no representable");
        }
        let unit = if len == 0.0 {
            [0.0; 2]
        } else {
            [delta[0] / len, delta[1] / len]
        };
        let mut ranges = [0..0, 0..0];
        for i in 0..2 {
            let lo = a[i].min(b[i]) - radius - guard;
            let hi = a[i].max(b[i]) + radius + guard;
            if !lo.is_finite() || !hi.is_finite() {
                return Err("Barrido no representable");
            }
            let first = (((lo - self.min[i]) / pitch[i]).floor() as usize)
                .saturating_sub(1)
                .min(self.dims[i]);
            let last = (((hi - self.min[i]) / pitch[i]).ceil() as usize)
                .saturating_add(1)
                .min(self.dims[i]);
            ranges[i] = first..last;
        }
        let mut audit = Audit {
            conflicts: 0,
            visits: 0,
            lowered: 0,
        };
        let mut updates = Vec::new();
        for y in ranges[1].clone() {
            for x in ranges[0].clone() {
                if audit.visits >= budget {
                    return Err("Presupuesto de visitas agotado");
                }
                audit.visits += 1;
                if audit.visits % 1024 == 0 && cancel.load(Ordering::Relaxed) {
                    return Err("Cancelado");
                }
                let c = [
                    self.min[0] + (x as f64 + 0.5) * pitch[0],
                    self.min[1] + (y as f64 + 0.5) * pitch[1],
                ];
                let half = (pitch[0] * 0.5).hypot(pitch[1] * 0.5);
                let v = [c[0] - a[0], c[1] - a[1]];
                let t = (v[0] * unit[0] + v[1] * unit[1]).clamp(0.0, len);
                let d = (v[0] - t * unit[0]).hypot(v[1] - t * unit[1]);
                if !d.is_finite() {
                    return Err("Distancia no representable");
                }
                let idx = y * self.dims[0] + x;
                let h = self.heights[idx];
                if d - half <= radius + guard && exceeds_axial(h, z, step) {
                    audit.conflicts += 1;
                }
                if d + half <= radius - guard && h > z {
                    updates.try_reserve(1).map_err(|_| "Memoria insuficiente")?;
                    updates.push(idx);
                }
            }
        }
        if cancel.load(Ordering::Relaxed) {
            return Err("Cancelado");
        }
        if audit.conflicts == 0 {
            audit.lowered = updates.len();
            for idx in updates {
                self.heights[idx] = z;
            }
        }
        Ok(audit)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn stock() -> AxialStock {
        AxialStock::new([0.; 3], [32., 20., 21.], 0.25, 20000).unwrap()
    }
    fn cut(s: &mut AxialStock, y: f64, z: f64) -> Audit {
        s.cut(
            [3., y],
            [29., y],
            z,
            2.5,
            7.,
            20000,
            &AtomicBool::new(false),
        )
        .unwrap()
    }
    #[test]
    fn pending_strip_blocks_atomically() {
        let mut s = stock();
        let before = s.clone();
        let a = cut(&mut s, 10., 7.);
        assert!(a.conflicts > 0);
        assert_eq!(a.lowered, 0);
        assert_eq!(s, before);
    }
    #[test]
    fn accepted_cut_preserves_partial_cells() {
        let mut s = stock();
        let a = cut(&mut s, 10., 14.);
        assert_eq!(a.conflicts, 0);
        assert!(a.lowered > 0);
        assert!(s.heights.contains(&21.));
        assert!(s.heights.contains(&14.));
    }
    #[test]
    fn accumulated_levels_with_wider_preparation() {
        let mut s = stock();
        for y in [8., 10., 12.] {
            assert_eq!(cut(&mut s, y, 14.).conflicts, 0);
        }
        // Longer upper sweeps are needed at both ends too.
        for y in [8., 10., 12.] {
            assert_eq!(
                s.cut(
                    [0., y],
                    [32., y],
                    14.,
                    2.5,
                    7.,
                    20000,
                    &AtomicBool::new(false)
                )
                .unwrap()
                .conflicts,
                0
            );
        }
        let a = cut(&mut s, 10., 7.);
        assert_eq!(a.conflicts, 0);
        assert!(a.lowered > 0);
    }
    #[test]
    fn candidates_are_independent() {
        let s = stock();
        let mut candidate = s.clone();
        cut(&mut candidate, 10., 14.);
        assert_ne!(s, candidate);
        assert!(s.heights.iter().all(|&h| h == 21.));
    }
    #[test]
    fn cancellation_and_budget_are_atomic() {
        let mut s = stock();
        let before = s.clone();
        for (budget, cancel) in [(1, false), (20000, true)] {
            assert!(
                s.cut(
                    [3., 10.],
                    [29., 10.],
                    14.,
                    2.5,
                    7.,
                    budget,
                    &AtomicBool::new(cancel)
                )
                .is_err()
            );
            assert_eq!(s, before);
        }
    }
    #[test]
    fn invalid_inputs_rejected() {
        assert!(AxialStock::new([0.; 3], [32., 20., 21.], 0., 20000).is_err());
        assert!(AxialStock::new([0.; 3], [32., 20., 21.], 0.25, 1).is_err());
        let mut s = stock();
        let before = s.clone();
        assert!(
            s.cut(
                [3., 10.],
                [29., 10.],
                f64::NAN,
                2.5,
                7.,
                20000,
                &AtomicBool::new(false)
            )
            .is_err()
        );
        assert_eq!(s, before);
    }
}
