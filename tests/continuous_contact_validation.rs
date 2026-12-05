//! Deterministic accuracy and per-triangle throughput checks for the continuous solver.
use cam_libre_visor::cam_geometry::{
    ContactError, Vec3, ball_tip_height_triangle,
    bull::bull_tip_height_triangle,
    flat_tip_height_triangle,
    generic_contact::{ContactBounds, continuous_tip_bounds_triangle},
    tool_profile::{CutterGeometry, CutterProfile},
};
use std::{hint::black_box, time::Instant};
const TOL: f64 = 1e-6;
const REF_EPS: f64 = 1e-7;
type Case = ([Vec3; 3], f64, f64);
fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3 { x, y, z }
}
fn random(seed: &mut u64) -> f64 {
    *seed = seed
        .wrapping_mul(6364136223846793005)
        .wrapping_add(1442695040888963407);
    ((*seed >> 11) as f64) * (1.0 / 9007199254740992.0)
}
fn signed(seed: &mut u64) -> f64 {
    2.0 * random(seed) - 1.0
}
fn cutters(d: f64) -> [CutterGeometry; 6] {
    [
        CutterGeometry::Flat { diameter_model: d },
        CutterGeometry::BallNose { diameter_model: d },
        CutterGeometry::BullNose {
            diameter_model: d,
            corner_radius_model: d * 0.1,
        },
        CutterGeometry::VBit {
            diameter_model: d,
            included_angle_deg: 30.0,
        },
        CutterGeometry::ConicalFlat {
            diameter_model: d,
            tip_diameter_model: d * 0.04,
            included_angle_deg: 30.0,
        },
        CutterGeometry::ConicalBall {
            diameter_model: d,
            tip_sphere_radius_model: d * 0.02,
            included_angle_deg: 30.0,
        },
    ]
}
fn cases(d: f64, a: f64) -> Vec<Case> {
    let mut seed = 0x9f4b51c732abcdef_u64;
    let mut out = Vec::with_capacity(4000);
    let r = d * 0.5 + a;
    for i in 0..4000 {
        let x = 100.0 * signed(&mut seed);
        let y = 100.0 * signed(&mut seed);
        let z = 50.0 + 20.0 * signed(&mut seed);
        let scale = match i % 5 {
            0 => 0.001,
            1 => 0.01,
            2 => 0.1,
            3 => 1.0,
            _ => 4.0,
        };
        let ox = x + signed(&mut seed) * r * 1.5;
        let oy = y + signed(&mut seed) * r * 1.5;
        let mut t = std::array::from_fn(|_| {
            v(
                ox + signed(&mut seed) * scale,
                oy + signed(&mut seed) * scale,
                z + signed(&mut seed) * scale * 3.0,
            )
        });
        match i % 8 {
            0 => {
                t[1].z = t[0].z;
                t[2].z = t[0].z;
            }
            1 => {
                t[1].x = t[0].x;
                t[2].x = t[0].x;
            }
            2 => {
                t[2] = t[1];
            }
            3 => {
                t[1] = t[0];
                t[2] = t[0];
            }
            4 => {
                t = [
                    v(x + r, -1.0 + y, z),
                    v(x + r, 1.0 + y, z + 2.0),
                    v(x + r + 1.0, y, z + 1.0),
                ];
            }
            5 => {
                t = [
                    v(x - r * 2.0, y - r * 2.0, z),
                    v(x + r * 2.0, y - r * 2.0, z + r),
                    v(x, y + r * 2.0, z - r),
                ];
            }
            _ => {}
        }
        // Exact tangency is tested separately; use an interior/exterior offset
        // here to avoid treating ambiguous floating-point tangency as an oracle.
        if i % 8 == 4 {
            let delta = if i % 16 == 4 { -1e-8 } else { 1e-8 };
            for p in &mut t {
                p.x += delta;
            }
        }
        out.push((t, x, y));
    }
    out
}
fn reference(k: usize, t: Case, d: f64, a: f64) -> Result<Option<f64>, ContactError> {
    let (tri, x, y) = t;
    match k {
        0 => flat_tip_height_triangle(tri, x, y, d * 0.5 + a).map(|z| z.map(|z| z + a)),
        1 if a == 0.0 => ball_tip_height_triangle(tri, x, y, d * 0.5),
        1 => bull_tip_height_triangle(tri, x, y, d * 0.5, d * 0.5, a),
        2 => bull_tip_height_triangle(tri, x, y, d * 0.5, d * 0.1, a),
        _ => unreachable!(),
    }
}
// Independent feasible-point check: a sample may falsify an upper bound,
// but it cannot certify that the upper bound is sufficiently tight.
fn sampled_lower(c: Case, p: &CutterProfile) -> Option<f64> {
    let (t, x, y) = c;
    let mut best = None::<f64>;
    for i in 0..=32 {
        for j in 0..=32 - i {
            let u = i as f64 / 32.0;
            let w = j as f64 / 32.0;
            let b = 1.0 - u - w;
            let px = b * t[0].x + u * t[1].x + w * t[2].x - x;
            let py = b * t[0].y + u * t[1].y + w * t[2].y - y;
            let z = b * t[0].z + u * t[1].z + w * t[2].z;
            if let Some(h) = p.height_at(px.hypot(py)) {
                let value = z - h;
                best = Some(best.map_or(value, |old| old.max(value)));
            }
        }
    }
    best
}
#[test]
#[ignore = "Explicit release-mode accuracy and throughput benchmark"]
fn continuous_contact_validation() {
    let names = [
        "flat",
        "ball",
        "bull",
        "vbit",
        "conical_flat",
        "conical_ball",
    ];
    let mut failures = 0usize;
    for d in [0.1, 4.0, 6.0] {
        for a in [0.0, 0.2] {
            let input = cases(d, a);
            for (k, cutter) in cutters(d).into_iter().enumerate() {
                let p = CutterProfile::new(cutter, a).unwrap();
                let begin = Instant::now();
                let got: Vec<_> = input
                    .iter()
                    .map(|&(t, x, y)| {
                        black_box(continuous_tip_bounds_triangle(black_box(t), x, y, &p, TOL))
                    })
                    .collect();
                let generic_ns = begin.elapsed().as_secs_f64() * 1e9 / input.len() as f64;
                let (reference_values, reference_ns) = if k < 3 {
                    let begin = Instant::now();
                    let values: Vec<_> = input
                        .iter()
                        .map(|&c| black_box(reference(k, black_box(c), d, a)))
                        .collect();
                    (
                        Some(values),
                        begin.elapsed().as_secs_f64() * 1e9 / input.len() as f64,
                    )
                } else {
                    (None, 0.0)
                };
                let mut errors = 0;
                let mut reference_errors = 0;
                let mut mismatch = 0;
                let mut outside = 0;
                let mut invalid = 0;
                let mut sampled_bad = 0;
                let mut hits = 0;
                let mut compared = 0;
                let mut width = 0.0_f64;
                let mut max_delta = 0.0_f64;
                let mut sum_sq = 0.0;
                for (i, result) in got.iter().enumerate() {
                    let before =
                        errors + reference_errors + mismatch + outside + invalid + sampled_bad;
                    match *result {
                        Err(_) => errors += 1,
                        Ok(bounds) => {
                            if let Some(ContactBounds { lower, upper }) = bounds {
                                hits += 1;
                                width = width.max(upper - lower);
                                if !lower.is_finite()
                                    || !upper.is_finite()
                                    || lower > upper
                                    || upper - lower > TOL
                                {
                                    invalid += 1;
                                }
                            }
                            if let Some(ref refs) = reference_values {
                                match (bounds, refs[i]) {
                                    (_, Err(_)) => reference_errors += 1,
                                    (Some(b), Ok(Some(r))) => {
                                        compared += 1;
                                        let delta = b.upper - r;
                                        max_delta = max_delta.max(delta.abs());
                                        sum_sq += delta * delta;
                                        if r < b.lower - REF_EPS
                                            || r > b.upper + REF_EPS
                                            || delta.abs() > TOL + REF_EPS
                                        {
                                            outside += 1;
                                        }
                                    }
                                    (None, Ok(None)) => {}
                                    _ => mismatch += 1,
                                }
                            }
                            if i % 20 == 0 {
                                if let Some(z) = sampled_lower(input[i], &p) {
                                    if bounds.is_none_or(|b| z > b.upper + REF_EPS) {
                                        sampled_bad += 1;
                                    }
                                }
                            }
                        }
                    }
                    if errors + reference_errors + mismatch + outside + invalid + sampled_bad
                        > before
                        && before < 3
                    {
                        eprintln!(
                            "[CONTACT CASE] tool={} d={d} allowance={a} index={i} input={:?} generic={result:?} reference={:?}",
                            names[k],
                            input[i],
                            reference_values.as_ref().map(|r| r[i])
                        );
                    }
                }
                let rms = (sum_sq / compared.max(1) as f64).sqrt();
                println!(
                    "[CONTACT VALIDATION] tool={} d={d} allowance={a} cases={} hits={hits} compared={compared} errors={errors} reference_errors={reference_errors} mismatch={mismatch} outside={outside} invalid={invalid} sampled_bad={sampled_bad} max_width={width:.12} max_delta={max_delta:.12} rms={rms:.12}",
                    names[k],
                    input.len()
                );
                println!(
                    "[CONTACT PERF] tool={} d={d} allowance={a} generic_ns={generic_ns:.1} reference_ns={reference_ns:.1}",
                    names[k]
                );
                failures += errors + reference_errors + mismatch + outside + invalid + sampled_bad;
            }
        }
    }
    assert_eq!(
        failures, 0,
        "Review CONTACT CASE and CONTACT VALIDATION records"
    );
}
