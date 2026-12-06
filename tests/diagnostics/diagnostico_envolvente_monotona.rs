//! Test-only continuous sweep experiment. No production dispatch or dependency.
use crate::{
    cam_geometry::{
        generic_contact::line_max,
        tool_profile::{CutterGeometry, CutterProfile},
    },
    material_sim::{CutSegment, CutterShape, CutterSpec, StockBox},
    sparse_material::{SparseConfig, SparseMaterial},
};
use std::{
    sync::atomic::{AtomicBool, AtomicUsize},
    time::Instant,
};

fn segment_value(profile: &CutterProfile, m: &CutSegment, x: f64, y: f64) -> f64 {
    // Same projection, clipping and continuous solver as the production generic
    // profile branch. Fixtures use stock.min.z=0 and nonvertical XY segments.
    let a = m.from_model_mm;
    let b = m.to_model_mm;
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let dz = b[2] - a[2];
    let px = x - a[0];
    let py = y - a[1];
    let horizontal2 = dx * dx + dy * dy;
    let horizontal = horizontal2.sqrt();
    let t0 = (px * dx + py * dy) / horizontal2;
    let perpendicular2 = (px * px + py * py - t0 * t0 * horizontal2).max(0.0);
    let r = profile.radius();
    let r2 = r * r;
    if perpendicular2 > r2 {
        return f64::INFINITY;
    }
    let window = (r2 - perpendicular2).max(0.0).sqrt() / horizontal;
    let lo = (t0 - window).max(0.0);
    let hi = (t0 + window).min(1.0);
    if lo > hi {
        return f64::INFINITY;
    }
    let perpendicular = perpendicular2.sqrt();
    if dz == 0.0 {
        let t = t0.clamp(lo, hi);
        return a[2]
            + profile
                .height_at(perpendicular.hypot((t - t0) * horizontal).min(r))
                .unwrap();
    }
    -line_max(
        profile,
        (lo - t0) * horizontal,
        (hi - t0) * horizontal,
        -(a[2] + dz * lo),
        -(a[2] + dz * hi),
        0.0,
        perpendicular,
        1e-6,
    )
    .unwrap()
    .lower
}

struct Row<'a> {
    moves: &'a [CutSegment],
    profile: &'a CutterProfile,
    y: f64,
    sx: f64,
    reach: f64,
    values: Vec<f64>,
    winners: Vec<usize>,
    calls: u64,
}
impl Row<'_> {
    fn scan(&mut self, j: usize, a: usize, b: usize) -> usize {
        let x = j as f64 * self.sx;
        // Conservative broad phase only. Actual support is clipped by the solver.
        let left = x - self.reach - 1e-6;
        let right = x + self.reach + 1e-6;
        let lo = self
            .moves
            .partition_point(|m| m.to_model_mm[0] < left)
            .max(a);
        let hi = self
            .moves
            .partition_point(|m| m.from_model_mm[0] <= right)
            .min(b + 1);
        let mut best = f64::INFINITY;
        let mut winner = None;
        for i in lo..hi {
            self.calls += 1;
            let v = segment_value(self.profile, &self.moves[i], x, self.y);
            if v < best {
                best = v;
                winner = Some(i);
            }
        }
        let w = winner.expect("No feasible candidate: numerical or monotonicity failure");
        self.values[j] = best;
        self.winners[j] = w;
        w
    }
    fn visit(&mut self, left: usize, right: usize, a: usize, b: usize) {
        if left > right {
            return;
        }
        let j = left + (right - left) / 2;
        let w = self.scan(j, a, b);
        if j > left {
            self.visit(left, j - 1, a, w);
        }
        if j < right {
            self.visit(j + 1, right, w, b);
        }
    }
}

fn sweep(
    passes: &[Vec<CutSegment>],
    profile: &CutterProfile,
    cells: [usize; 2],
    spacing: [f64; 2],
    top: f64,
    monotone: bool,
) -> (Vec<f32>, u64, u64) {
    let [nx, ny] = cells;
    let [sx, sy] = spacing;
    let mut out = vec![top as f32; nx * ny];
    let mut calls = 0;
    let mut reversals = 0;
    for pass in passes {
        assert!(!pass.is_empty());
        // Deliberately limited to contiguous, increasing X, constant Y passes
        // that span the entire output grid. No inferred NC grouping here.
        let py = pass[0].from_model_mm[1];
        assert_eq!(pass[0].from_model_mm[0], 0.0);
        assert!((pass.last().unwrap().to_model_mm[0] - (nx - 1) as f64 * sx).abs() < 1e-9);
        for (i, m) in pass.iter().enumerate() {
            assert!(m.to_model_mm[0] > m.from_model_mm[0]);
            assert_eq!(m.from_model_mm[1], py);
            assert_eq!(m.to_model_mm[1], py);
            if i > 0 {
                assert_eq!(pass[i - 1].to_model_mm, m.from_model_mm);
            }
        }
        for iy in 0..ny {
            let y = iy as f64 * sy;
            let d = (y - py).abs();
            let r = profile.radius();
            // Avoid the exact disk tangent in this first Rust benchmark: the
            // production projection can round it outside on some segments.
            if d >= r {
                continue;
            }
            assert!(r - d > 1e-7, "fixture too close to exact radial tangency");
            let mut row = Row {
                moves: pass,
                profile,
                y,
                sx,
                reach: ((r - d) * (r + d)).sqrt(),
                values: vec![f64::INFINITY; nx],
                winners: vec![0; nx],
                calls: 0,
            };
            if monotone {
                row.visit(0, nx - 1, 0, pass.len() - 1);
            } else {
                for j in 0..nx {
                    row.scan(j, 0, pass.len() - 1);
                }
            }
            reversals += row.winners.windows(2).filter(|w| w[1] < w[0]).count() as u64;
            calls += row.calls;
            for (ix, v) in row.values.into_iter().enumerate() {
                let i = iy * nx + ix;
                out[i] = out[i].min(v.clamp(0.0, top) as f32);
            }
        }
    }
    (out, calls, reversals)
}

fn compare(a: &[f32], b: &[f32], label: &str) -> (usize, f64) {
    assert_eq!(a.len(), b.len());
    let mut different = 0;
    let mut max: f64 = 0.0;
    for (&x, &y) in a.iter().zip(b) {
        assert!(x.is_finite() && y.is_finite());
        if x.to_bits() != y.to_bits() {
            different += 1;
            max = max.max((x as f64 - y as f64).abs());
        }
    }
    println!("[MONO CHECK] {label} different_bits={different} max_abs_error_mm={max:.12}");
    (different, max)
}

fn fixture(length: f64, width: f64, ys: &[f64], case: usize) {
    let cfg = SparseConfig {
        stock: StockBox {
            min_mm: [0.0; 3],
            size_mm: [length, width, 72.0],
        },
        cutter: CutterSpec {
            shape: CutterShape::Profile(CutterGeometry::ConicalBall {
                diameter_model: 6.0,
                tip_sphere_radius_model: 0.1,
                included_angle_deg: 9.0,
            }),
            diameter_mm: 6.0,
            cutting_length_mm: 50.0,
        },
        spacing_mm: 0.05,
        checkpoint_every: 2,
        max_checkpoints: 3,
        height_budget_mib: 128,
    };
    let mut field = SparseMaterial::new(cfg).unwrap();
    let cells = field.cells();
    let spacing = field.spacing_mm();
    let n = (length / 0.1).ceil() as usize;
    let mut passes = Vec::new();
    let mut moves = Vec::new();
    for (p, &y) in ys.iter().enumerate() {
        let points: Vec<[f64; 3]> = (0..=n)
            .map(|i| {
                let x = length * i as f64 / n as f64;
                let z = match case {
                    1 => 32.0,
                    2 => 32.0 + 12.0 * (x * 13.7 + p as f64).sin(),
                    _ => {
                        32.0 + 2.0 * (x * 0.13 + p as f64 * 0.2).sin()
                            + 0.6 * (x * 1.7).cos()
                            + 0.15 * (x * 12.1).sin()
                    }
                };
                [x, y, z]
            })
            .collect();
        let pass: Vec<_> = points
            .windows(2)
            .enumerate()
            .map(|(i, w)| CutSegment {
                from_model_mm: w[0],
                to_model_mm: w[1],
                spindle_on: true,
                rapid: false,
                nc_line: u32::try_from(moves.len() + i + 1).unwrap(),
            })
            .collect();
        moves.extend(pass.iter().cloned());
        passes.push(pass);
    }
    let profile = cfg.cutter.nominal_profile().unwrap();
    println!(
        "[MONO CASE] case={case} passes={} moves={} cells={cells:?} spacing={spacing:?}",
        passes.len(),
        moves.len()
    );
    let t = Instant::now();
    let (reference, c0, r0) = sweep(&passes, &profile, cells, spacing, 72.0, false);
    let exhaustive_s = t.elapsed().as_secs_f64();
    let t = Instant::now();
    let (mono, c1, r1) = sweep(&passes, &profile, cells, spacing, 72.0, true);
    let mono_s = t.elapsed().as_secs_f64();
    let t = Instant::now();
    field
        .calculate_final(&moves, &AtomicBool::new(false), &AtomicUsize::new(0))
        .unwrap();
    let bvh_s = t.elapsed().as_secs_f64();
    let mut bvh = Vec::with_capacity(cells[0] * cells[1]);
    for iy in 0..cells[1] {
        for ix in 0..cells[0] {
            bvh.push(field.height_at(ix, iy).unwrap() as f32);
        }
    }
    println!(
        "[MONO PERF] exhaustive_s={exhaustive_s:.6} monotone_s={mono_s:.6} bvh_s={bvh_s:.6} exhaustive_calls={c0} monotone_calls={c1} reference_winner_reversals={r0} monotone_winner_reversals={r1}"
    );
    let (a, _) = compare(&reference, &mono, "exhaustive_vs_monotone");
    let (b, _) = compare(&bvh, &mono, "bvh_vs_monotone");
    assert_eq!(a, 0, "Monotone sweep differs from exhaustive f32 heights");
    assert_eq!(b, 0, "Monotone sweep differs from production f32 heights");
}

#[test]
#[ignore = "benchmark explicito; requiere variables de diagnostico"]
fn diagnostico_envolvente_monotona() {
    // Read-only checks, never mutate process-global environment in a Rust test.
    for (key, value) in [
        ("LAGUCAM_HEIGHTFIELD_TILED", "1"),
        ("LAGUCAM_HEIGHTFIELD_HIERARCHY", "1"),
        ("LAGUCAM_HEIGHTFIELD_THREADS", "1"),
        ("LAGUCAM_HEIGHTFIELD_DIAG", "1"),
    ] {
        assert_eq!(
            std::env::var(key).as_deref(),
            Ok(value),
            "Set {key}={value} before running this diagnostic"
        );
    }
    for key in [
        "LAGUCAM_HEIGHTFIELD_NO_PRUNE",
        "LAGUCAM_HEIGHTFIELD_NO_SPATIAL",
        "LAGUCAM_HEIGHTFIELD_NO_EFFECTIVE_RADIUS",
    ] {
        assert_ne!(
            std::env::var(key).as_deref(),
            Ok("1"),
            "Unset {key} for this comparison"
        );
    }
    // Off-grid Y avoids exact tangencies; straight passes only, no links.
    fixture(255.16, 6.0, &[3.017], 0);
    fixture(12.0, 6.0, &[2.017, 2.117, 2.217], 0);
    fixture(12.0, 6.0, &[3.017], 1);
    fixture(12.0, 6.0, &[3.017], 2);
}
