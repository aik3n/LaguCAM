//! Continuous contact with a convex radial cutting profile on one STL triangle.
//! No sampling grid: optimize on the clipped edges and on the radial ray of
//! the planar face gradient. Bounds describe the numerical optimization in
//! model units; floating-point geometric predicates are not exact predicates.
use super::{ContactError, Vec3, tool_profile::CutterProfile};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactBounds {
    pub lower: f64,
    pub upper: f64,
}

fn finite(v: f64) -> Result<f64, ContactError> {
    if v.is_finite() {
        Ok(v)
    } else {
        Err(ContactError::ArithmeticRange)
    }
}

fn merge(best: &mut Option<ContactBounds>, next: ContactBounds) {
    *best = Some(match *best {
        None => next,
        Some(b) => ContactBounds {
            lower: b.lower.max(next.lower),
            upper: b.upper.max(next.upper),
        },
    });
}

// The derivative of z(u)-h(hypot(p,u)) is nonincreasing on an
// outward circular component. Compare its sign without dividing by the
// square root at tangency. None means numerically ambiguous: use fallback.
fn displaced_arc_sign(u: f64, p: f64, core: f64, radius: f64, k: f64) -> Option<i8> {
    let rho = p.hypot(u);
    if !rho.is_finite() || rho <= 0.0 {
        return None;
    }
    let v = ((rho - core) / radius).clamp(0.0, 1.0);
    let lhs = k * ((1.0 - v) * (1.0 + v)).sqrt();
    let rhs = v * (u / rho);
    if !lhs.is_finite() || !rhs.is_finite() {
        return None;
    }
    let uncertainty = 64.0 * f64::EPSILON * lhs.abs().max(rhs.abs()).max(1.0);
    if lhs - rhs > uncertainty {
        Some(1)
    } else if rhs - lhs > uncertainty {
        Some(-1)
    } else {
        None
    }
}

// Return a feasible position and an upper bound on the loss from the
// maximum. On [a,b], Z increases by k*(b-a) and the height is nondecreasing.
// This bound does not assume a converged Newton iterate or sample the tool.
fn displaced_arc_max(
    mut a: f64,
    mut b: f64,
    p: f64,
    core: f64,
    radius: f64,
    k: f64,
    tolerance: f64,
) -> Option<(f64, f64)> {
    if a == b {
        return Some((a, 0.0));
    }
    if displaced_arc_sign(a, p, core, radius, k) == Some(-1) {
        return Some((a, 0.0));
    }
    if displaced_arc_sign(b, p, core, radius, k) == Some(1) {
        return Some((b, 0.0));
    }
    for _ in 0..64 {
        let gap = (k * (b - a)).next_up();
        if gap <= tolerance / 4.0 {
            return Some((a, gap));
        }
        let mid = a + (b - a) * 0.5;
        if !(a < mid && mid < b) {
            return None;
        }
        match displaced_arc_sign(mid, p, core, radius, k)? {
            1 => a = mid,
            -1 => b = mid,
            _ => return None,
        }
    }
    None
}

// Maximize on each component of the clipped line. The line coordinate u
// is measured away from the closest point to the tool axis, on either
// side. Straight meridians and centred arcs have closed-form stationary
// points. A displaced arc off the radial ray requires numerical search.
// Returning None requests the general bounded search, not a missing hit.
fn analytic_line_max(
    profile: &CutterProfile,
    lo: f64,
    hi: f64,
    zlo: f64,
    zhi: f64,
    centre: f64,
    perpendicular: f64,
    tolerance: f64,
    guard: f64,
) -> Result<Option<ContactBounds>, ContactError> {
    use super::tool_profile::ComponentShape;
    let span = hi - lo;
    if span <= 0.0 {
        return Ok(None);
    }
    let dz = zhi - zlo;
    let slope = dz / span;
    if !slope.is_finite() {
        return Ok(None);
    }
    // Account for loss of accuracy in square roots near a radial endpoint.
    // This is a conservative numerical guard, not formal interval arithmetic.
    let guard = guard.max(4.0 * f64::EPSILON.sqrt() * profile.radius());
    if guard > tolerance / 4.0 {
        return Ok(None);
    }
    let left = lo - centre;
    let right = hi - centre;
    if !left.is_finite() || !right.is_finite() {
        return Ok(None);
    }
    let (pieces, count) = profile.components();
    let evaluate = |q: f64| -> Result<f64, ContactError> {
        let rho = perpendicular.hypot(q).min(profile.radius());
        let t = ((q - left) / span).clamp(0.0, 1.0);
        let z = if t == 0.0 {
            zlo
        } else if t == 1.0 {
            zhi
        } else {
            zlo + dz * t
        };
        finite(
            z - profile
                .height_at(rho)
                .ok_or(ContactError::ArithmeticRange)?,
        )
    };
    // A single component spanning the whole profile can be optimized in
    // signed coordinates directly, without splitting at the closest point.
    if count == 1 && pieces[0].lo == 0.0 {
        let q = match pieces[0].shape {
            ComponentShape::Linear { slope: m } => {
                if slope.abs() >= m {
                    if slope >= 0.0 { right } else { left }
                } else if perpendicular == 0.0 {
                    0.0
                } else {
                    let k = slope / m;
                    perpendicular * k / ((1.0 - k) * (1.0 + k)).sqrt()
                }
            }
            ComponentShape::Arc { core: 0.0, radius } => {
                let reach = ((radius - perpendicular).max(0.0) * (radius + perpendicular)).sqrt();
                reach * (slope / slope.hypot(1.0))
            }
            _ => return Ok(None),
        };
        if q.is_nan() {
            return Ok(None);
        }
        let best = evaluate(q.clamp(left, right))?;
        let bounds = ContactBounds {
            lower: best - guard,
            upper: best + guard,
        };
        return Ok((bounds.upper - bounds.lower <= tolerance).then_some(bounds));
    }
    let rho_min = perpendicular.hypot(0.0_f64.clamp(left, right));
    let rho_max = perpendicular.hypot(left.abs().max(right.abs()));
    let mut best = f64::NEG_INFINITY;
    let mut extra = 0.0_f64;
    for piece in &pieces[..count] {
        if piece.hi < rho_min || piece.lo > rho_max || piece.hi < perpendicular {
            continue;
        }
        let radial_to_u = |r: f64| ((r - perpendicular).max(0.0) * (r + perpendicular)).sqrt();
        let ulo = radial_to_u(piece.lo.max(perpendicular));
        let uhi = radial_to_u(piece.hi);
        if !ulo.is_finite() || !uhi.is_finite() {
            return Ok(None);
        }
        for sign in [-1.0_f64, 1.0] {
            let (slo, shi) = if sign > 0.0 {
                (left.max(0.0), right)
            } else {
                ((-right).max(0.0), -left)
            };
            let a = slo.max(ulo);
            let b = shi.min(uhi);
            if a > b {
                continue;
            }
            let k = sign * slope;
            let u = if k <= 0.0 {
                a
            } else {
                match piece.shape {
                    ComponentShape::Linear { slope: m } => {
                        if k >= m {
                            b
                        } else if perpendicular == 0.0 {
                            a
                        } else {
                            (perpendicular * (k / m) / ((1.0 - k / m) * (1.0 + k / m)).sqrt())
                                .clamp(a, b)
                        }
                    }
                    ComponentShape::Arc { core, radius } => {
                        if core != 0.0 && perpendicular != 0.0 {
                            let Some((u, loss)) =
                                displaced_arc_max(a, b, perpendicular, core, radius, k, tolerance)
                            else {
                                return Ok(None);
                            };
                            extra = extra.max(loss);
                            best = best.max(evaluate(sign * u)?);
                            continue;
                        }
                        let reach = if core == 0.0 {
                            ((radius - perpendicular).max(0.0) * (radius + perpendicular)).sqrt()
                        } else {
                            radius
                        };
                        (core + reach * (k / k.hypot(1.0))).clamp(a, b)
                    }
                }
            };
            // The stationary point clamped to the interval also covers
            // junctions and clipped endpoints. Use the shared height function.
            if u.is_nan() {
                return Ok(None);
            }
            best = best.max(evaluate(sign * u)?);
        }
    }
    if !best.is_finite() {
        return Ok(None);
    }
    let bounds = ContactBounds {
        lower: best - guard,
        upper: (best + guard + extra).next_up(),
    };
    if bounds.upper - bounds.lower > tolerance {
        return Ok(None);
    }
    Ok(Some(bounds))
}

// On a line in the disk, radius is hypot(perpendicular, s-centre) and Z
// is affine. The objective is concave, because the radial lower envelope
// is convex and nondecreasing. All six shared profiles have that property,
// including their radial and axial offsets. No derivative is needed at a kink.
pub(crate) fn line_max(
    profile: &CutterProfile,
    lo: f64,
    hi: f64,
    zlo: f64,
    zhi: f64,
    centre: f64,
    perpendicular: f64,
    tolerance: f64,
) -> Result<ContactBounds, ContactError> {
    let scale = profile
        .radius()
        .max(profile.nominal_max_height().abs())
        .max(profile.allowance())
        .max(zlo.abs())
        .max(zhi.abs())
        .max(1.0);
    // Ordinary roundoff guard on function values. This is not a formal
    // interval-arithmetic guarantee for geometry predicates or sqrt at tangency.
    let guard = 128.0 * f64::EPSILON * scale;
    if guard > tolerance / 16.0 {
        return Err(ContactError::ArithmeticRange);
    }
    if let Some(bounds) = analytic_line_max(
        profile,
        lo,
        hi,
        zlo,
        zhi,
        centre,
        perpendicular,
        tolerance,
        guard,
    )? {
        return Ok(bounds);
    }
    let span = finite(hi - lo)?;
    let dz = finite(zhi - zlo)?;
    let z = |t: f64| {
        if t == 0.0 {
            zlo
        } else if t == 1.0 {
            zhi
        } else {
            zlo + dz * t
        }
    };
    let radius = |t: f64| {
        perpendicular
            .hypot((lo + span * t) - centre)
            .min(profile.radius())
    };
    let value = |t: f64| -> Result<f64, ContactError> {
        finite(
            z(t) - profile
                .height_at(radius(t))
                .ok_or(ContactError::ArithmeticRange)?,
        )
    };
    let closest = if span == 0.0 {
        0.0
    } else {
        ((centre - lo) / span).clamp(0.0, 1.0)
    };
    let mut best = value(0.0)?.max(value(1.0)?).max(value(closest)?);
    if span == 0.0 {
        return Ok(ContactBounds {
            lower: best - guard,
            upper: best + guard,
        });
    }
    let (mut a, mut b) = (0.0, 1.0);
    let mut discarded_upper = f64::NEG_INFINITY;
    for _ in 0..192 {
        // Independent upper bound: greatest linear Z minus smallest radial
        // profile height on the remaining interval.
        let rmin = radius(closest.clamp(a, b));
        let upper = finite(
            z(a).max(z(b))
                - profile
                    .height_at(rmin)
                    .ok_or(ContactError::ArithmeticRange)?
                + guard,
        )?;
        let total_upper = upper.max(discarded_upper).max(best + guard);
        if total_upper - (best - guard) <= tolerance {
            return Ok(ContactBounds {
                lower: best - guard,
                upper: total_upper,
            });
        }
        let t1 = a + (b - a) / 3.0;
        let t2 = b - (b - a) / 3.0;
        if !(a < t1 && t1 < t2 && t2 < b) {
            break;
        }
        let v1 = value(t1)?;
        let v2 = value(t2)?;
        best = best.max(v1).max(v2);
        // For a concave function, the secant between t1 and t2 bounds the
        // two outer thirds from above. Include a value uncertainty guard in
        // the secant before discarding either side, even for near-equal values.
        let gap = t2 - t1;
        let delta = v2 - v1;
        let left = finite(v1 + guard + ((2.0 * guard - delta) / gap).max(0.0) * (t1 - a))?;
        let right = finite(v2 + guard + ((delta + 2.0 * guard) / gap).max(0.0) * (b - t2))?;
        if left <= best - guard + tolerance && right <= best - guard + tolerance {
            discarded_upper = discarded_upper.max(left).max(right);
            a = t1;
            b = t2;
        } else if delta >= 0.0 && left <= best - guard + tolerance {
            discarded_upper = discarded_upper.max(left);
            a = t1;
        } else if right <= best - guard + tolerance {
            discarded_upper = discarded_upper.max(right);
            b = t2;
        } else if left <= best - guard + tolerance {
            discarded_upper = discarded_upper.max(left);
            a = t1;
        } else {
            return Err(ContactError::ArithmeticRange);
        }
    }
    Err(ContactError::ArithmeticRange)
}

fn edge_max(
    a: Vec3,
    b: Vec3,
    profile: &CutterProfile,
    tolerance: f64,
) -> Result<Option<ContactBounds>, ContactError> {
    let dx = finite(b.x - a.x)?;
    let dy = finite(b.y - a.y)?;
    let length = finite(dx.hypot(dy))?;
    let r = profile.radius();
    if length == 0.0 {
        let rho = finite(a.x.hypot(a.y))?;
        if rho > r {
            return Ok(None);
        }
        return line_max(
            profile,
            0.0,
            0.0,
            a.z.max(b.z),
            a.z.max(b.z),
            0.0,
            rho,
            tolerance,
        )
        .map(Some);
    }
    let ux = dx / length;
    let uy = dy / length;
    let centre = finite(-a.x.mul_add(ux, a.y * uy))?;
    let perpendicular = finite(a.x.mul_add(uy, -a.y * ux).abs())?;
    if perpendicular > r {
        return Ok(None);
    }
    let half = finite(((r - perpendicular) * (r + perpendicular)).sqrt())?;
    let lo = (centre - half).max(0.0);
    let hi = (centre + half).min(length);
    if lo > hi {
        return Ok(None);
    }
    let dz = finite(b.z - a.z)?;
    let z_at = |s: f64| {
        if s == 0.0 {
            a.z
        } else if s == length {
            b.z
        } else {
            a.z + dz * (s / length)
        }
    };
    line_max(
        profile,
        lo,
        hi,
        finite(z_at(lo))?,
        finite(z_at(hi))?,
        centre,
        perpendicular,
        tolerance,
    )
    .map(Some)
}

fn cross(ax: f64, ay: f64, bx: f64, by: f64) -> f64 {
    // Compensate both products symmetrically. A single FMA subtracting
    // a rounded product can give a nonzero determinant for identical vectors.
    let p = ax * by;
    let q = ay * bx;
    (p - q) + (ax.mul_add(by, -p) - ay.mul_add(bx, -q))
}

// Clip s*d, s>=0, against the three oriented face half-planes, then
// interpolate Z using the plane's barycentric coordinates. Any maximum
// not on an edge must be on this ray: at fixed radius the linear face Z
// is maximal in the gradient direction. A constant-Z face only needs
// the origin if it lies inside, or the boundary otherwise.
fn face_max(
    p: [Vec3; 3],
    profile: &CutterProfile,
    tolerance: f64,
) -> Result<Option<ContactBounds>, ContactError> {
    // If two projected vertices coincide, the whole projection is a segment.
    // The upper envelope of a vertical or collapsed triangle is on its edges.
    if (0..3).any(|i| {
        let a = p[i];
        let b = p[(i + 1) % 3];
        a.x == b.x && a.y == b.y
    }) {
        return Ok(None);
    }
    let a = p[0];
    let e1 = (
        finite(p[1].x - a.x)?,
        finite(p[1].y - a.y)?,
        finite(p[1].z - a.z)?,
    );
    let e2 = (
        finite(p[2].x - a.x)?,
        finite(p[2].y - a.y)?,
        finite(p[2].z - a.z)?,
    );
    let det = finite(cross(e1.0, e1.1, e2.0, e2.1))?;
    if det == 0.0 {
        return Ok(None);
    } // vertical/degenerate projection: edges cover its envelope
    let sign = det.signum();
    let gx = finite(cross(e1.2, e1.1, e2.2, e2.1) * sign)?;
    let gy = finite(cross(e1.0, e1.2, e2.0, e2.2) * sign)?;
    let g = finite(gx.hypot(gy))?;
    let (ux, uy) = if g == 0.0 {
        (1.0, 0.0)
    } else {
        (gx / g, gy / g)
    };
    let mut lo = 0.0_f64;
    let mut hi = if g == 0.0 { 0.0 } else { profile.radius() };
    for i in 0..3 {
        let a = p[i];
        let b = p[(i + 1) % 3];
        let dx = finite(b.x - a.x)?;
        let dy = finite(b.y - a.y)?;
        let c = finite(sign * cross(dx, dy, -a.x, -a.y))?;
        let m = finite(sign * cross(dx, dy, ux, uy))?;
        if m == 0.0 {
            if c < 0.0 {
                return Ok(None);
            }
        } else if m > 0.0 {
            lo = lo.max(-c / m);
        } else {
            hi = hi.min(-c / m);
        }
        if lo > hi {
            return Ok(None);
        }
    }
    let z_at = |s: f64| -> Result<f64, ContactError> {
        let qx = finite(ux * s - a.x)?;
        let qy = finite(uy * s - a.y)?;
        let u = finite(cross(qx, qy, e2.0, e2.1) / det)?;
        let v = finite(cross(e1.0, e1.1, qx, qy) / det)?;
        // Reject badly conditioned interpolation rather than producing a
        // fictitious face contact. Small endpoint roundoff is expected.
        if u < -1e-8 || v < -1e-8 || u + v > 1.0 + 1e-8 {
            return Err(ContactError::ArithmeticRange);
        }
        finite(e2.2.mul_add(v, e1.2.mul_add(u, a.z)))
    };
    line_max(profile, lo, hi, z_at(lo)?, z_at(hi)?, 0.0, 0.0, tolerance).map(Some)
}

/// Maximum tip Z over the part of a triangle inside the cutter disk.
/// `tolerance` is an absolute optimization tolerance in model units.
/// `None` means no triangle contact, not a safe machine movement.
/// On inability to meet the numerical tolerance return an error, never a
/// knowingly unconverged approximation. The same solver is used for every cutting profile.
pub fn continuous_tip_bounds_triangle(
    triangle: [Vec3; 3],
    x: f64,
    y: f64,
    profile: &CutterProfile,
    tolerance: f64,
) -> Result<Option<ContactBounds>, ContactError> {
    if !x.is_finite()
        || !y.is_finite()
        || !tolerance.is_finite()
        || tolerance <= 0.0
        || triangle.iter().any(|v| !v.finite())
    {
        return Err(ContactError::InvalidInput);
    }
    let mut p = triangle;
    for v in &mut p {
        v.x = finite(v.x - x)?;
        v.y = finite(v.y - y)?;
    }
    // Cheap rejection, also avoids unnecessary plane arithmetic.
    let r = profile.radius();
    if p.iter().all(|v| v.x > r)
        || p.iter().all(|v| v.x < -r)
        || p.iter().all(|v| v.y > r)
        || p.iter().all(|v| v.y < -r)
    {
        return Ok(None);
    }
    let mut best = None;
    for i in 0..3 {
        if let Some(b) = edge_max(p[i], p[(i + 1) % 3], profile, tolerance)? {
            merge(&mut best, b);
        }
    }
    if let Some(b) = face_max(p, profile, tolerance)? {
        merge(&mut best, b);
    }
    if let Some(b) = best {
        if b.upper - b.lower > tolerance {
            return Err(ContactError::ArithmeticRange);
        }
    }
    Ok(best)
}

#[cfg(test)]
mod tests {
    use super::super::{
        ball_tip_height_triangle, bull::bull_tip_height_triangle, flat_tip_height_triangle,
        tool_profile::CutterGeometry,
    };
    use super::*;
    const TOL: f64 = 1e-6;
    fn v(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3 { x, y, z }
    }
    fn cutters() -> [CutterGeometry; 6] {
        [
            CutterGeometry::Flat {
                diameter_model: 6.0,
            },
            CutterGeometry::BallNose {
                diameter_model: 6.0,
            },
            CutterGeometry::BullNose {
                diameter_model: 6.0,
                corner_radius_model: 0.5,
            },
            CutterGeometry::VBit {
                diameter_model: 6.0,
                included_angle_deg: 30.0,
            },
            CutterGeometry::ConicalFlat {
                diameter_model: 6.0,
                tip_diameter_model: 0.2,
                included_angle_deg: 30.0,
            },
            CutterGeometry::ConicalBall {
                diameter_model: 6.0,
                tip_sphere_radius_model: 0.1,
                included_angle_deg: 30.0,
            },
        ]
    }
    fn check(b: ContactBounds, expected: f64) {
        assert!(b.upper - b.lower <= TOL, "{b:?}");
        assert!(
            (b.upper - expected).abs() <= TOL + 1e-9,
            "{b:?} expected {expected}"
        );
        assert!(
            b.lower <= expected + 1e-9 && b.upper >= expected - 1e-9,
            "{b:?} expected {expected}"
        );
    }
    #[test]
    fn analytic_components_on_radial_and_offset_lines() {
        for c in cutters() {
            for allowance in [0.0, 0.2] {
                let p = CutterProfile::new(c, allowance).unwrap();
                let r = p.radius();
                for slope in [-5.0_f64, 0.0, 0.5, 5.0] {
                    let result = analytic_line_max(
                        &p,
                        -r,
                        r,
                        10. - slope * r,
                        10. + slope * r,
                        0.,
                        0.,
                        TOL,
                        1e-12,
                    )
                    .unwrap()
                    .unwrap();
                    assert!(result.upper - result.lower <= TOL);
                    for i in 0..=2000 {
                        let x = -r + 2. * r * i as f64 / 2000.;
                        let h = p.height_at(x.abs().min(r)).unwrap();
                        assert!(10. + slope * x - h <= result.upper + 1e-9);
                    }
                }
            }
        }
        let p = CutterProfile::new(cutters()[1], 0.0).unwrap();
        let perp = 0.7_f64;
        let reach = ((p.radius() - perp) * (p.radius() + perp)).sqrt();
        let slope = 1.7_f64;
        let result = analytic_line_max(
            &p,
            -reach,
            reach,
            10. - slope * reach,
            10. + slope * reach,
            0.,
            perp,
            TOL,
            1e-12,
        )
        .unwrap()
        .unwrap();
        check(result, 10. - 3.0 + reach * slope.hypot(1.0));
    }
    #[test]
    fn displaced_arc_matches_known_stationary_point_and_endpoints() {
        for (c, allowance, core, radius) in [
            (cutters()[1], 0.5, 0.5_f64, 3.0_f64),
            (cutters()[2], 0.0, 2.5_f64, 0.5_f64),
            (cutters()[2], 0.5, 3.0_f64, 0.5_f64),
        ] {
            let profile = CutterProfile::new(c, allowance).unwrap();
            let p = core * 0.8;
            let rho = core + radius * 0.4;
            let u = ((rho - p) * (rho + p)).sqrt();
            let d = rho - core;
            let k = d * u / (rho * ((radius - d) * (radius + d)).sqrt());
            let reach = ((profile.radius() - p) * (profile.radius() + p)).sqrt();
            for (lo, hi, expected_u) in [
                (0.0, reach, u),
                (0.0, u * 0.8, u * 0.8),
                ((u + reach) * 0.5, reach, (u + reach) * 0.5),
            ] {
                let expected =
                    10.0 + k * expected_u - profile.height_at(p.hypot(expected_u)).unwrap();
                let b = analytic_line_max(
                    &profile,
                    lo,
                    hi,
                    10.0 + k * lo,
                    10.0 + k * hi,
                    0.0,
                    p,
                    TOL,
                    1e-12,
                )
                .unwrap()
                .unwrap();
                check(b, expected);
                let reverse = analytic_line_max(
                    &profile,
                    -hi,
                    -lo,
                    10.0 + k * hi,
                    10.0 + k * lo,
                    0.0,
                    p,
                    TOL,
                    1e-12,
                )
                .unwrap()
                .unwrap();
                check(reverse, expected);
            }
        }
    }
    #[test]
    fn all_profiles_horizontal_and_allowance() {
        let t = [v(-10., -10., 5.), v(10., -10., 5.), v(0., 10., 5.)];
        for c in cutters() {
            for a in [0., 0.2, 1.0] {
                let p = CutterProfile::new(c, a).unwrap();
                check(
                    continuous_tip_bounds_triangle(t, 0., 0., &p, TOL)
                        .unwrap()
                        .unwrap(),
                    5. + a,
                );
                assert_eq!(
                    continuous_tip_bounds_triangle(t, 100., 100., &p, TOL).unwrap(),
                    None
                );
            }
        }
    }
    #[test]
    fn ramp_known_support_for_six_profiles() {
        for m in [0.5_f64, 5.0] {
            let t = [
                v(-20., -20., 10. - 20. * m),
                v(20., -20., 10. + 20. * m),
                v(0., 20., 10.),
            ];
            let norm = m.hypot(1.0);
            let cone = 1.0 / 15_f64.to_radians().tan();
            let tangent = 0.1 * 15_f64.to_radians().cos();
            let h_t = 0.1 * (1.0 - 15_f64.to_radians().sin());
            let expected = [
                3. * m,
                3. * (norm - 1.),
                2.5 * m + 0.5 * (norm - 1.),
                if m <= cone { 0. } else { 3. * (m - cone) },
                if m <= cone {
                    0.1 * m
                } else {
                    3. * m - 2.9 * cone
                },
                if m <= cone {
                    0.1 * (norm - 1.)
                } else {
                    3. * m - h_t - (3. - tangent) * cone
                },
            ];
            for (c, e) in cutters().into_iter().zip(expected) {
                for a in [0., 0.2] {
                    let p = CutterProfile::new(c, a).unwrap();
                    check(
                        continuous_tip_bounds_triangle(t, 0., 0., &p, TOL)
                            .unwrap()
                            .unwrap(),
                        10. + e + a * (1.0 + m),
                    );
                }
            }
        }
    }
    #[test]
    fn compare_existing_specialized_contacts() {
        let cases = [
            [v(-2., -1., 1.), v(4., 0.5, 5.), v(0., 3., 2.)],
            [v(2., -5., 0.), v(2., 5., 8.), v(2., 0., 12.)],
            [v(-4., -4., 1.), v(-4., 4., 5.), v(-2., 0., 3.)],
            [v(3., -4., 2.), v(3., 4., 6.), v(5., 0., 8.)],
            [v(1., 1., 2.); 3],
        ];
        for t in cases {
            for (x, y) in [(0., 0.), (1., -0.5), (-2., 1.), (20., 20.)] {
                for (c, r) in [
                    (cutters()[0], flat_tip_height_triangle(t, x, y, 3.).unwrap()),
                    (cutters()[1], ball_tip_height_triangle(t, x, y, 3.).unwrap()),
                    (
                        cutters()[2],
                        bull_tip_height_triangle(t, x, y, 3., 0.5, 0.).unwrap(),
                    ),
                ] {
                    let p = CutterProfile::new(c, 0.).unwrap();
                    match (continuous_tip_bounds_triangle(t, x, y, &p, TOL).unwrap(), r) {
                        (Some(b), Some(e)) => check(b, e),
                        (None, None) => {}
                        other => panic!("contact presence mismatch {other:?}"),
                    }
                }
            }
        }
    }
    #[test]
    fn sphere_and_bull_positive_allowance_against_specialized() {
        let t = [v(-4., -2., 1.), v(4., -1., 5.), v(1., 4., 2.)];
        for a in [0.1, 0.5] {
            let p = CutterProfile::new(cutters()[1], a).unwrap();
            let r = bull_tip_height_triangle(t, 0., 0., 3., 3., a)
                .unwrap()
                .unwrap();
            check(
                continuous_tip_bounds_triangle(t, 0., 0., &p, TOL)
                    .unwrap()
                    .unwrap(),
                r,
            );
            let p = CutterProfile::new(cutters()[2], a).unwrap();
            let r = bull_tip_height_triangle(t, 0., 0., 3., 0.5, a)
                .unwrap()
                .unwrap();
            check(
                continuous_tip_bounds_triangle(t, 0., 0., &p, TOL)
                    .unwrap()
                    .unwrap(),
                r,
            );
        }
    }
    #[test]
    fn reversed_orientation_and_translation() {
        let t = [v(-2., -1., 1.), v(4., 0.5, 5.), v(0., 3., 2.)];
        for c in cutters() {
            let p = CutterProfile::new(c, 0.2).unwrap();
            let a = continuous_tip_bounds_triangle(t, 0., 0., &p, TOL)
                .unwrap()
                .unwrap();
            let mut s = [t[2], t[1], t[0]];
            for v in &mut s {
                v.x += 1000.;
                v.y -= 2000.;
                v.z += 100.;
            }
            let b = continuous_tip_bounds_triangle(s, 1000., -2000., &p, TOL)
                .unwrap()
                .unwrap();
            assert!((a.upper + 100. - b.upper).abs() <= 2. * TOL);
        }
    }
    #[test]
    fn repeated_projected_vertices_are_edges_not_faces() {
        let a = v(95.44955347036498, 23.894226953005088, 30.869546681640674);
        let b = v(95.33752706208863, 23.72409755326825, 31.025805855960805);
        let x = 95.41740046421823;
        let y = 23.863677907173386;
        let dx = b.x - a.x;
        let dy = b.y - a.y;
        assert_eq!(cross(dx, dy, dx, dy), 0.0);
        for c in cutters() {
            // Same XY as b, different Z: a vertical projected edge.
            let high = v(b.x, b.y, b.z + 0.5);
            let low = v(b.x, b.y, b.z - 0.5);
            for allowance in [0.0, 0.2] {
                let p = CutterProfile::new(c, allowance).unwrap();
                let expected = continuous_tip_bounds_triangle([a, high, high], x, y, &p, TOL)
                    .unwrap()
                    .unwrap();
                for tri in [
                    [a, low, high],
                    [high, a, low],
                    [low, high, a],
                    [high, low, a],
                ] {
                    let result = continuous_tip_bounds_triangle(tri, x, y, &p, TOL)
                        .unwrap()
                        .unwrap();
                    assert!((result.upper - expected.upper).abs() <= 2.0 * TOL);
                }
                assert_eq!(
                    continuous_tip_bounds_triangle([a, b, b], x + 100., y, &p, TOL).unwrap(),
                    None
                );
            }
        }
        let p = CutterProfile::new(
            CutterGeometry::BallNose {
                diameter_model: 0.1,
            },
            0.0,
        )
        .unwrap();
        check(
            continuous_tip_bounds_triangle([a, b, b], x, y, &p, TOL)
                .unwrap()
                .unwrap(),
            30.914413102525323,
        );
    }
    #[test]
    fn invalid_inputs_and_tangency() {
        let p = CutterProfile::new(cutters()[0], 0.).unwrap();
        let t = [v(3., -1., 1.), v(3., 1., 3.), v(4., 0., 5.)];
        check(
            continuous_tip_bounds_triangle(t, 0., 0., &p, TOL)
                .unwrap()
                .unwrap(),
            2.,
        );
        assert_eq!(
            continuous_tip_bounds_triangle(t, 0., 0., &p, 0.),
            Err(ContactError::InvalidInput)
        );
        assert_eq!(
            continuous_tip_bounds_triangle(t, f64::NAN, 0., &p, TOL),
            Err(ContactError::InvalidInput)
        );
    }
}
