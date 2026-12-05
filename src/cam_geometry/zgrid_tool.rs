//! Lower-envelope tool kernel for a cell-based upper-envelope grid.
//! Cell-centred kernels and conservative subcell phase intervals.
use super::tool_profile::{CutterGeometry, CutterProfile};

#[derive(Clone, Copy, Debug)]
pub struct Tap {
    pub dx: i32,
    pub dy: i32,
    pub z: f64,
}

#[derive(Debug)]
pub struct Kernel {
    pub step: f64,
    pub radius: f64,
    pub taps: Vec<Tap>,
    // One contiguous run of taps per integer Y offset.
    rows: Vec<(usize, usize)>,
    pub(super) extent: i32,
    pub(super) monotone: bool,
}

impl Kernel {
    pub fn build(cutter: CutterGeometry, step: f64, budget: usize) -> Result<Self, String> {
        Self::build_phase(cutter, step, budget, [0.0; 2], [0.0; 2])
    }

    /// Axis offsets relative to the anchor cell centre, in grid units.
    /// A closed interval bounds all axis positions in a phase bin.
    pub fn build_phase(
        cutter: CutterGeometry,
        step: f64,
        budget: usize,
        lo: [f64; 2],
        hi: [f64; 2],
    ) -> Result<Self, String> {
        Self::build_phase_with_allowance(cutter, step, budget, lo, hi, 0.0)
    }

    pub fn build_phase_with_allowance(
        cutter: CutterGeometry,
        step: f64,
        budget: usize,
        lo: [f64; 2],
        hi: [f64; 2],
        allowance: f64,
    ) -> Result<Self, String> {
        if (0..2).any(|i| {
            !lo[i].is_finite() || !hi[i].is_finite() || lo[i] < -0.5 || hi[i] > 0.5 || lo[i] > hi[i]
        }) {
            return Err("Fase XY invalida".into());
        }
        let profile = CutterProfile::new(cutter, allowance)?;
        if !step.is_finite() || step <= 0.0 {
            return Err("Paso invalido".into());
        }
        let radius = profile.radius();
        let max_height = profile.nominal_max_height();
        // Include cells whose closed square touches the disk. Work in grid units
        // to avoid cancellation and retain tangencies near integer offsets.
        let ratio = radius / step;
        let tol = 32.0 * f64::EPSILON * ratio.max(1.0);
        let phase_extent = lo
            .iter()
            .chain(hi.iter())
            .map(|x| x.abs())
            .fold(0.0_f64, f64::max);
        let extent = (ratio + 0.5 + phase_extent + tol).floor();
        if !extent.is_finite() || extent >= i32::MAX as f64 {
            return Err("Extension fuera de rango".into());
        }
        let n = extent as i32;
        let side = (n as usize)
            .checked_mul(2)
            .and_then(|v| v.checked_add(1))
            .ok_or("Dimension fuera de rango")?;
        let count = side.checked_mul(side).ok_or("Dimension fuera de rango")?;
        let required = count
            .checked_mul(std::mem::size_of::<Tap>())
            .and_then(|b| {
                side.checked_mul(std::mem::size_of::<(usize, usize)>())
                    .and_then(|r| b.checked_add(r))
            })
            .ok_or("Memoria fuera de rango")?;
        if required > budget {
            return Err("Presupuesto de matriz de herramienta excedido".into());
        }
        let mut taps = Vec::new();
        let mut rows = Vec::new();
        taps.try_reserve_exact(count)
            .map_err(|_| "Memoria insuficiente")?;
        rows.try_reserve_exact(side)
            .map_err(|_| "Memoria insuficiente para filas de herramienta")?;
        let allocated = taps
            .capacity()
            .checked_mul(std::mem::size_of::<Tap>())
            .and_then(|b| {
                rows.capacity()
                    .checked_mul(std::mem::size_of::<(usize, usize)>())
                    .and_then(|r| b.checked_add(r))
            })
            .ok_or("Memoria fuera de rango")?;
        if allocated > budget {
            return Err("Presupuesto de matriz de herramienta excedido".into());
        }
        for dy in -n..=n {
            let start = taps.len();
            for dx in -n..=n {
                let gap = |d: i32, axis: usize| {
                    let d = f64::from(d);
                    (d - 0.5 - hi[axis]).max(lo[axis] - d - 0.5).max(0.0)
                };
                let a = gap(dx, 0);
                let b = gap(dy, 1);
                let distance = a.hypot(b);
                if distance > ratio + tol {
                    continue;
                }
                // The lower profile is nondecreasing in radial distance.
                // Subtract a small floating-point margin at radial boundaries.
                let rho = ((distance - tol).max(0.0) * step).min(radius);
                let mut z = profile.height_at(rho).ok_or("Altura fuera de rango")?;
                if allowance > 0.0 {
                    // Roundoff margin on the lower envelope, never on nominal XY.
                    z -= 32.0 * f64::EPSILON * (radius + max_height.abs()).max(z.abs());
                }
                if !z.is_finite() {
                    return Err("Altura fuera de rango".into());
                }
                taps.push(Tap { dx, dy, z });
            }
            rows.push((start, taps.len()));
        }
        let mut kernel = Self {
            step,
            radius,
            taps,
            rows,
            extent: n,
            monotone: false,
        };
        // Verify the actual floating-point samples, not only the mathematical
        // radial profile. Each inward step must exist and must not raise Z.
        // This proves that the nearest integer offset to (0,0) in an
        // axis-aligned rectangle is a minimum among its taps, or that the
        // rectangle has no taps if that nearest offset is absent.
        kernel.monotone = kernel.verify_monotone();
        Ok(kernel)
    }

    pub(super) fn bytes(&self) -> usize {
        self.taps.capacity() * std::mem::size_of::<Tap>()
            + self.rows.capacity() * std::mem::size_of::<(usize, usize)>()
    }

    pub(super) fn row(&self, dy: i64) -> &[Tap] {
        let n = i64::from(self.extent);
        if dy < -n || dy > n {
            return &[];
        }
        let (start, end) = self.rows[(dy + n) as usize];
        &self.taps[start..end]
    }

    pub(super) fn tap(&self, dx: i64, dy: i64) -> Option<&Tap> {
        let row = self.row(dy);
        let start = i64::from(row.first()?.dx);
        let i = usize::try_from(dx - start).ok()?;
        row.get(i).filter(|t| i64::from(t.dx) == dx)
    }

    fn verify_monotone(&self) -> bool {
        // Validate row layout first; query-time row slicing relies on it.
        for &(start, end) in &self.rows {
            if self.taps[start..end]
                .windows(2)
                .any(|p| p[1].dx != p[0].dx + 1)
            {
                return false;
            }
        }
        self.taps.iter().all(|t| {
            let (x, y) = (i64::from(t.dx), i64::from(t.dy));
            (x == 0 || self.tap(x - x.signum(), y).is_some_and(|p| p.z <= t.z))
                && (y == 0 || self.tap(x, y - y.signum()).is_some_and(|p| p.z <= t.z))
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn ball(d: f64) -> CutterGeometry {
        CutterGeometry::BallNose { diameter_model: d }
    }
    fn at(k: &Kernel, x: i32, y: i32) -> Option<f64> {
        k.taps.iter().find(|t| t.dx == x && t.dy == y).map(|t| t.z)
    }
    #[test]
    fn tangent_and_origin() {
        let k = Kernel::build(ball(0.1), 0.1, 4096).unwrap();
        assert_eq!(k.taps.len(), 5);
        assert_eq!(at(&k, 0, 0), Some(0.0));
        assert!((at(&k, 1, 0).unwrap() - 0.05).abs() < 1e-7);
        assert!(at(&k, 1, 1).is_none());
    }
    #[test]
    fn radial_profile_and_symmetry() {
        let k = Kernel::build(ball(0.1), 0.025, 4096).unwrap();
        let expected = 0.05_f64 - (0.05_f64.powi(2) - 0.0125_f64.powi(2)).sqrt();
        assert!((at(&k, 1, 0).unwrap() - expected).abs() < 1e-12);
        for t in &k.taps {
            assert_eq!(Some(t.z), at(&k, -t.dx, t.dy));
            assert_eq!(Some(t.z), at(&k, t.dy, t.dx));
        }
    }
    #[test]
    fn flat_and_bull() {
        let f = Kernel::build(
            CutterGeometry::Flat {
                diameter_model: 0.1,
            },
            0.025,
            4096,
        )
        .unwrap();
        let b = Kernel::build(
            CutterGeometry::BullNose {
                diameter_model: 0.1,
                corner_radius_model: 0.025,
            },
            0.025,
            4096,
        )
        .unwrap();
        assert_eq!(f.taps.len(), b.taps.len());
        assert!(f.taps.iter().all(|t| t.z == 0.0));
        assert_eq!(at(&b, 1, 0), Some(0.0));
        assert!(at(&b, 2, 0).unwrap() > 0.0);
    }
    #[test]
    fn limits() {
        assert!(Kernel::build(ball(0.1), 0.0, 4096).is_err());
        assert!(Kernel::build(ball(0.1), 0.00001, 4096).is_err());
        assert!(
            Kernel::build(
                CutterGeometry::BullNose {
                    diameter_model: 0.1,
                    corner_radius_model: 0.06
                },
                0.025,
                4096
            )
            .is_err()
        );
    }
    #[test]
    fn cones_and_vbit() {
        let v = Kernel::build(
            CutterGeometry::VBit {
                diameter_model: 0.1,
                included_angle_deg: 90.0,
            },
            0.025,
            4096,
        )
        .unwrap();
        let f = Kernel::build(
            CutterGeometry::ConicalFlat {
                diameter_model: 0.1,
                tip_diameter_model: 0.025,
                included_angle_deg: 90.0,
            },
            0.025,
            4096,
        )
        .unwrap();
        assert!((at(&v, 1, 0).unwrap() - 0.0125).abs() < 1e-12);
        assert_eq!(at(&f, 1, 0), Some(0.0));
        assert!((at(&f, 2, 0).unwrap() - 0.025).abs() < 1e-12);
        assert_eq!(v.taps.len(), f.taps.len());
    }
    #[test]
    fn conical_ball_tangency() {
        let r = 0.025_f64;
        let a = std::f64::consts::FRAC_PI_4;
        let t = r * a.cos();
        let h = r * (1.0 - a.sin());
        let p = CutterProfile::new(
            CutterGeometry::ConicalBall {
                diameter_model: 0.1,
                tip_sphere_radius_model: r,
                included_angle_deg: 90.0,
            },
            0.0,
        )
        .unwrap();
        assert!((p.height_at(t).unwrap() - h).abs() < 1e-14);
        let e = 1e-7;
        assert!(((p.height_at(t).unwrap() - p.height_at(t - e).unwrap()) / e - 1.0).abs() < 1e-4);
        assert!(((p.height_at(t + e).unwrap() - p.height_at(t).unwrap()) / e - 1.0).abs() < 1e-8);
        let k = Kernel::build(
            CutterGeometry::ConicalBall {
                diameter_model: 0.1,
                tip_sphere_radius_model: r,
                included_angle_deg: 90.0,
            },
            0.025,
            4096,
        )
        .unwrap();
        assert!((at(&k, 1, 0).unwrap() - (r - (r * r - 0.0125_f64.powi(2)).sqrt())).abs() < 1e-12);
        assert!((at(&k, 2, 0).unwrap() - (h + 0.0375 - t)).abs() < 1e-12);
    }
    #[test]
    fn offset_kernel_extends_xy_and_retains_nominal_tip() {
        let cutter = ball(1.0);
        let zero = Kernel::build(cutter, 0.1, 100000).unwrap();
        let offset =
            Kernel::build_phase_with_allowance(cutter, 0.1, 100000, [0.0; 2], [0.0; 2], 0.2)
                .unwrap();
        assert_eq!(offset.radius, 0.7);
        assert!(offset.taps.len() > zero.taps.len());
        assert!((at(&offset, 0, 0).unwrap() + 0.2).abs() < 1e-12);
        assert!(at(&zero, 6, 0).is_none());
        assert!(at(&offset, 6, 0).is_some());
        assert!(
            Kernel::build_phase_with_allowance(cutter, 0.1, 100000, [0.0; 2], [0.0; 2], -0.1)
                .is_err()
        );
    }
    #[test]
    fn phase_interval_contains_endpoint_kernels() {
        let k = Kernel::build_phase(ball(0.1), 0.025, 4096, [-0.5, 0.0], [-0.25, 0.25]).unwrap();
        for x in [-0.5, -0.375, -0.25] {
            for y in [0.0, 0.125, 0.25] {
                let exact = Kernel::build_phase(ball(0.1), 0.025, 4096, [x, y], [x, y]).unwrap();
                for t in exact.taps {
                    assert!(at(&k, t.dx, t.dy).unwrap() <= t.z + 1e-14);
                }
            }
        }
        assert!(Kernel::build_phase(ball(0.1), 0.025, 4096, [0.1, 0.0], [-0.1, 0.0]).is_err());
    }
    #[test]
    fn invalid_cones() {
        for angle in [0.0, 180.0, f64::NAN, -1.0] {
            assert!(
                Kernel::build(
                    CutterGeometry::VBit {
                        diameter_model: 0.1,
                        included_angle_deg: angle
                    },
                    0.025,
                    4096
                )
                .is_err()
            );
        }
        assert!(
            Kernel::build(
                CutterGeometry::ConicalFlat {
                    diameter_model: 0.1,
                    tip_diameter_model: 0.1,
                    included_angle_deg: 90.0
                },
                0.025,
                4096
            )
            .is_err()
        );
        assert!(
            Kernel::build(
                CutterGeometry::ConicalBall {
                    diameter_model: 0.1,
                    tip_sphere_radius_model: 0.1,
                    included_angle_deg: 90.0
                },
                0.025,
                4096
            )
            .is_err()
        );
    }
}
