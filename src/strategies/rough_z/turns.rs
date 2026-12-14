//! Enlaces XY tangentes de un nivel, discretizados en segmentos rectos.
//! Las cadenas empiezan con una entrada hipotetica, todavia no resuelta.

use super::check_cancel;
use super::material::{
    LevelMaterial, MaterialAreas, MaterialLimits, MaterialParameters, PathStart, SweepReport,
};
use super::passes::{PassLimits, PassParameters};
use super::planning::{
    DirectedPass, PassMetrics, PassSense, PlanningLimits, ProvisionalPlan, metrics,
};
use super::{CenterClass, LevelGeometry};
use std::f64::consts::{PI, TAU};
use std::sync::atomic::AtomicBool;

type Point = [f64; 2];

#[derive(Clone, Copy, Debug)]
pub struct TurnParameters {
    /// Radio nominal minimo de los arcos candidatos, no de la CNC real.
    pub min_radius_mm: f64,
    /// Flecha maxima nominal al discretizar los arcos como G1.
    pub chord_error_mm: f64,
    /// No forzar enlaces mas largos que este limite interno.
    pub max_link_length_mm: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct TurnLimits {
    pub max_points_per_link: usize,
    pub max_geometry_queries: usize,
    pub max_previews: usize,
}

#[derive(Debug, PartialEq)]
pub struct TangentLink {
    /// Incluye los dos extremos exactos de las pasadas. Solo se certifican
    /// estos segmentos rectos, nunca el arco analitico como movimiento NC.
    pub points: Vec<Point>,
    pub radius_mm: Option<f64>,
    pub arc_count: usize,
    pub length_mm: f64,
}

#[derive(Debug, PartialEq)]
pub struct LinkedPass {
    pub pass: DirectedPass,
    pub points: [Point; 2],
    /// None exige una entrada independiente; no interpolar el hueco.
    pub link_from_previous: Option<TangentLink>,
    /// Barrido real del enlace y pasada, o disco de entrada hipotetico y pasada.
    pub metrics: PassMetrics,
}

#[derive(Debug, PartialEq)]
pub struct LinkedPlan {
    pub passes: Vec<LinkedPass>,
    pub initial_material: MaterialAreas,
    pub hypothetical_remaining: MaterialAreas,
    pub entry_requirements: usize,
    pub uncertified_intervals: usize,
    pub initial_transit_intervals: usize,
    pub link_previews: usize,
    pub link_geometry_queries: usize,
}

fn push<T>(v: &mut Vec<T>, x: T) -> Result<(), String> {
    v.try_reserve(1)
        .map_err(|_| "Memoria insuficiente para enlaces Z".to_string())?;
    v.push(x);
    Ok(())
}
fn sub(a: Point, b: Point) -> Point {
    [a[0] - b[0], a[1] - b[1]]
}
fn add(a: Point, b: Point) -> Point {
    [a[0] + b[0], a[1] + b[1]]
}
fn mul(a: Point, s: f64) -> Point {
    [a[0] * s, a[1] * s]
}
fn left(a: Point) -> Point {
    [-a[1], a[0]]
}
fn dot(a: Point, b: Point) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
fn cross(a: Point, b: Point) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn norm(a: Point) -> f64 {
    a[0].hypot(a[1])
}
fn finite(p: Point) -> bool {
    p.into_iter().all(f64::is_finite)
}
fn guard(a: Point, b: Point) -> f64 {
    1e-6_f64.max(256.0 * f64::EPSILON * a.into_iter().chain(b).map(f64::abs).fold(1.0, f64::max))
}

fn heading(p: [Point; 2]) -> Result<Point, String> {
    let d = sub(p[1], p[0]);
    if !finite(p[0]) || !finite(p[1]) || !finite(d) || (d[0] == 0.0) == (d[1] == 0.0) {
        return Err("Pasada no axial o degenerada".into());
    }
    Ok([
        if d[0] == 0.0 { 0.0 } else { d[0].signum() },
        if d[1] == 0.0 { 0.0 } else { d[1].signum() },
    ])
}

pub(super) fn validate(params: TurnParameters, limits: TurnLimits) -> Result<(), String> {
    if ![
        params.min_radius_mm,
        params.chord_error_mm,
        params.max_link_length_mm,
    ]
    .into_iter()
    .all(|v| v.is_finite() && v > 0.0)
        || limits.max_points_per_link < 2
        || limits.max_geometry_queries == 0
        || limits.max_previews == 0
    {
        return Err("Parametros o presupuesto de enlaces invalidos".into());
    }
    Ok(())
}

#[derive(Clone, Copy)]
struct Arc {
    center: Point,
    from: Point,
    to: Point,
    radius: f64,
    sweep: f64,
}

fn arc(center: Point, from: Point, to: Point, radius: f64, sign: f64) -> Option<Arc> {
    if !finite(center) || !finite(from) || !finite(to) {
        return None;
    }
    let a = sub(from, center);
    let b = sub(to, center);
    let tolerance = guard(center, from).max(guard(center, to));
    // Rechazar circulos mal condicionados, no mover los extremos para encajarlos.
    if radius <= 16.0 * tolerance
        || (norm(a) - radius).abs() > tolerance
        || (norm(b) - radius).abs() > tolerance
    {
        return None;
    }
    let angle = cross(mul(a, 1.0 / radius), mul(b, 1.0 / radius))
        .atan2(dot(mul(a, 1.0 / radius), mul(b, 1.0 / radius)));
    let sweep = if from == to {
        0.0
    } else {
        sign * (sign * angle).rem_euclid(TAU)
    };
    if !sweep.is_finite()
        || (from != to && (sweep.abs() * radius <= tolerance || norm(sub(to, from)) <= tolerance))
    {
        return None;
    }
    Some(Arc {
        center,
        from,
        to,
        radius,
        sweep,
    })
}

fn append(points: &mut Vec<Point>, p: Point, limits: TurnLimits) -> Result<bool, String> {
    if !finite(p) {
        return Err("Punto de enlace no finito".into());
    }
    if let Some(&last) = points.last() {
        if last == p {
            return Ok(true);
        }
        let d = norm(sub(p, last));
        if !d.is_finite() {
            return Err("Longitud de enlace fuera de rango".into());
        }
        // El motor de material tampoco admite muestras colapsadas.
        if d <= 2.0 * guard(p, last) {
            return Ok(false);
        }
    }
    if points.len() >= limits.max_points_per_link {
        return Err("Presupuesto de puntos de enlace agotado".into());
    }
    push(points, p)?;
    Ok(true)
}

fn append_arc(
    points: &mut Vec<Point>,
    a: Arc,
    params: TurnParameters,
    limits: TurnLimits,
    cancel: &AtomicBool,
) -> Result<bool, String> {
    if !append(points, a.from, limits)? {
        return Ok(false);
    }
    if a.sweep == 0.0 {
        return Ok(true);
    }
    // s = 2 r sin^2(theta/4); evitar perdida por 1-cos(theta).
    let angle = (4.0
        * (params.chord_error_mm / a.radius * 0.5)
            .min(1.0)
            .sqrt()
            .asin())
    .min(PI / 18.0);
    let n = (a.sweep.abs() / angle).ceil().max(1.0);
    if !n.is_finite()
        || n >= usize::MAX as f64
        || n > (limits.max_points_per_link - points.len()) as f64
    {
        return Err("Presupuesto de discretizacion de arco agotado".into());
    }
    let n = n as usize;
    let radial = sub(a.from, a.center);
    let start = radial[1].atan2(radial[0]);
    for i in 1..=n {
        check_cancel(cancel)?;
        let t = start + a.sweep * (i as f64 / n as f64);
        let p = if i == n {
            a.to
        } else {
            add(a.center, mul([t.cos(), t.sin()], a.radius))
        };
        if !append(points, p, limits)? {
            return Ok(false);
        }
    }
    Ok(true)
}

fn finish(
    points: Vec<Point>,
    radius: Option<f64>,
    arc_count: usize,
    params: TurnParameters,
) -> Result<Option<TangentLink>, String> {
    let length = points
        .windows(2)
        .map(|p| norm(sub(p[1], p[0])))
        .sum::<f64>();
    if !length.is_finite() {
        return Err("Longitud de enlace fuera de rango".into());
    }
    if length > params.max_link_length_mm {
        return Ok(None);
    }
    Ok(Some(TangentLink {
        points,
        radius_mm: radius,
        arc_count,
        length_mm: length,
    }))
}

// Dos circulos de radio igual y recta tangente (CSC). s0/s1 son signos
// de giro. d = L*t + (s1-s0)*r*left(t). No aproximar una tangente inexistente.
fn csc(
    start: Point,
    end: Point,
    h0: Point,
    h1: Point,
    r: f64,
    s0: f64,
    s1: f64,
    max_sweep: f64,
    params: TurnParameters,
    limits: TurnLimits,
    cancel: &AtomicBool,
) -> Result<Option<TangentLink>, String> {
    let c0 = add(start, mul(left(h0), s0 * r));
    let c1 = add(end, mul(left(h1), s1 * r));
    let delta = sub(c1, c0);
    let d = norm(delta);
    if !finite(c0) || !finite(c1) || !d.is_finite() {
        return Ok(None);
    }
    if d == 0.0 && s0 == s1 {
        let Some(a) = arc(c0, start, end, r, s0) else {
            return Ok(None);
        };
        if a.sweep == 0.0
            || a.sweep.abs() > max_sweep + 1e-8
            || a.sweep.abs() * r > params.max_link_length_mm
        {
            return Ok(None);
        }
        let mut points = Vec::new();
        if !append_arc(&mut points, a, params, limits, cancel)? {
            return Ok(None);
        }
        return finish(points, Some(r), 1, params);
    }
    let k = (s1 - s0) * r;
    if d <= k.abs() || d <= guard(c0, c1) {
        return Ok(None);
    }
    let ratio = k / d;
    let l = (1.0 - ratio.abs()).sqrt() * (1.0 + ratio.abs()).sqrt();
    let u = mul(delta, 1.0 / d);
    let t = add(mul(u, l), mul(left(u), -ratio));
    let a = sub(c0, mul(left(t), s0 * r));
    let b = sub(c1, mul(left(t), s1 * r));
    let (Some(first), Some(last)) = (arc(c0, start, a, r, s0), arc(c1, b, end, r, s1)) else {
        return Ok(None);
    };
    if first.sweep.abs() > max_sweep + 1e-8 || last.sweep.abs() > max_sweep + 1e-8 {
        return Ok(None);
    }
    let length = (first.sweep.abs() + last.sweep.abs()) * r + d * l;
    if !length.is_finite() || length > params.max_link_length_mm {
        return Ok(None);
    }
    // Comprobar la recta calculada: orientacion y longitud, no solo cercania.
    let ab = sub(b, a);
    let tolerance = guard(a, b);
    if dot(ab, t) <= tolerance
        || cross(ab, t).abs() > tolerance
        || (norm(ab) - d * l).abs() > tolerance
    {
        return Ok(None);
    }
    let mut points = Vec::new();
    if !append_arc(&mut points, first, params, limits, cancel)?
        || !append_arc(&mut points, last, params, limits, cancel)?
    {
        return Ok(None);
    }
    finish(
        points,
        Some(r),
        (first.sweep != 0.0) as usize + (last.sweep != 0.0) as usize,
        params,
    )
}

// Comprobar tambien los cambios de direccion de las cuerdas realmente
// emitidas. El limite de 10 grados es interno, no una garantia de control CNC.
fn headings_match(points: &[Point], h0: Point, h1: Point) -> bool {
    let mut previous = h0;
    for pair in points.windows(2) {
        let d = sub(pair[1], pair[0]);
        let length = norm(d);
        if !length.is_finite() || length <= 0.0 {
            return false;
        }
        let direction = mul(d, 1.0 / length);
        if cross(previous, direction)
            .atan2(dot(previous, direction))
            .abs()
            > PI / 18.0 + 1e-8
        {
            return false;
        }
        previous = direction;
    }
    cross(previous, h1).atan2(dot(previous, h1)).abs() <= PI / 18.0 + 1e-8
}

// Enlace entre movimientos con orientaciones generales, como tangentLink del
// laboratorio. No se usa para elegir giros de las pasadas principales.
pub(super) fn complement_link_candidates(
    previous: [Point; 2],
    next: [Point; 2],
    preferred_radius: f64,
    params: TurnParameters,
    limits: TurnLimits,
    cancel: &AtomicBool,
) -> Result<Vec<TangentLink>, String> {
    validate(params, limits)?;
    check_cancel(cancel)?;
    let start = previous[1];
    let end = next[0];
    let a = sub(start, previous[0]);
    let b = sub(next[1], end);
    let la = norm(a);
    let lb = norm(b);
    if !finite(start)
        || !finite(end)
        || !la.is_finite()
        || !lb.is_finite()
        || la <= guard(start, previous[0])
        || lb <= guard(end, next[1])
    {
        return Ok(Vec::new());
    }
    let h0 = mul(a, 1.0 / la);
    let h1 = mul(b, 1.0 / lb);
    let d = sub(end, start);
    let distance = norm(d);
    let mut out = Vec::new();
    if !distance.is_finite() || distance > params.max_link_length_mm {
        return Ok(out);
    }
    if start == end {
        if headings_match(&[start], h0, h1) {
            push(
                &mut out,
                TangentLink {
                    points: vec![start],
                    radius_mm: None,
                    arc_count: 0,
                    length_mm: 0.0,
                },
            )?;
        }
        return Ok(out);
    }
    if cross(h0, h1).abs() <= 1e-10
        && dot(h0, h1) > 0.0
        && cross(h0, d).abs() <= guard(start, end)
        && dot(h0, d) > 0.0
    {
        if let Some(link) = finish(vec![start, end], None, 0, params)? {
            push(&mut out, link)?;
        }
    }
    let radii = [
        preferred_radius.max(params.min_radius_mm),
        params.min_radius_mm,
    ];
    for (i, r) in radii.into_iter().enumerate() {
        if !r.is_finite() || radii[..i].contains(&r) {
            continue;
        }
        for s0 in [1.0, -1.0] {
            for s1 in [1.0, -1.0] {
                check_cancel(cancel)?;
                if let Some(link) = csc(start, end, h0, h1, r, s0, s1, PI, params, limits, cancel)?
                {
                    if link.length_mm <= distance + 1.6 * PI * r
                        && headings_match(&link.points, h0, h1)
                    {
                        push(&mut out, link)?;
                    }
                }
            }
        }
    }
    out.sort_by(|a, b| a.length_mm.total_cmp(&b.length_mm));
    Ok(out)
}

#[test]
fn rough_z_turns_complement_arbitrary_headings() {
    let c = AtomicBool::new(false);
    let p = TurnParameters {
        min_radius_mm: 0.5,
        chord_error_mm: 0.01,
        max_link_length_mm: 50.0,
    };
    let l = TurnLimits {
        max_points_per_link: 2000,
        max_geometry_queries: 10000,
        max_previews: 1000,
    };
    let links = complement_link_candidates(
        [[0.0, 0.0], [1.0, 0.0]],
        [[6.0, 4.0], [6.0, 5.0]],
        1.2,
        p,
        l,
        &c,
    )
    .unwrap();
    assert!(!links.is_empty());
    for link in &links {
        assert_eq!(link.points.first(), Some(&[1.0, 0.0]));
        assert_eq!(link.points.last(), Some(&[6.0, 4.0]));
        assert!(headings_match(&link.points, [1.0, 0.0], [0.0, 1.0]));
        assert!(link.radius_mm.is_none_or(|r| r >= p.min_radius_mm));
    }
    let direct = complement_link_candidates(
        [[0.0, 0.0], [1.0, 0.0]],
        [[3.0, 0.0], [4.0, 0.0]],
        1.2,
        p,
        l,
        &c,
    )
    .unwrap();
    assert_eq!(direct[0].points, vec![[1.0, 0.0], [3.0, 0.0]]);
}

fn candidates(
    previous: [Point; 2],
    next: [Point; 2],
    params: TurnParameters,
    limits: TurnLimits,
    cancel: &AtomicBool,
) -> Result<Vec<TangentLink>, String> {
    check_cancel(cancel)?;
    let h0 = heading(previous)?;
    let h1 = heading(next)?;
    if cross(h0, h1) != 0.0 {
        return Err("Ejes de pasadas incompatibles".into());
    }
    let start = previous[1];
    let end = next[0];
    let delta = sub(end, start);
    let distance = norm(delta);
    if !distance.is_finite() {
        return Err("Distancia de enlace fuera de rango".into());
    }
    let mut out = Vec::new();
    if distance > params.max_link_length_mm {
        return Ok(out);
    }
    if h0 == h1 && cross(delta, h0) == 0.0 && dot(delta, h0) >= 0.0 {
        let mut points = Vec::new();
        if append(&mut points, start, limits)? && append(&mut points, end, limits)? {
            if let Some(link) = finish(points, None, 0, params)? {
                push(&mut out, link)?;
            }
        }
        return Ok(out);
    }
    let half = cross(h0, delta).abs() * 0.5;
    let radii = [params.min_radius_mm, half, 2.0 * params.min_radius_mm];
    for (i, r) in radii.into_iter().enumerate() {
        if !r.is_finite() || r < params.min_radius_mm || radii[..i].contains(&r) {
            continue;
        }
        for s0 in [1.0, -1.0] {
            for s1 in [1.0, -1.0] {
                check_cancel(cancel)?;
                if let Some(link) = csc(start, end, h0, h1, r, s0, s1, TAU, params, limits, cancel)?
                {
                    if headings_match(&link.points, h0, h1) {
                        push(&mut out, link)?;
                    }
                }
            }
        }
    }
    Ok(out)
}

/// Giro del laboratorio entre dos pasadas de sentido contrario, en la misma
/// abscisa. Solo semicírculo o dos cuartos de círculo y recta; nunca bucles.
/// La certificacion de las cuerdas y el material corresponde al planificador.
pub(super) fn compact_aligned(
    start: Point,
    end: Point,
    heading: Point,
    radius: f64,
    params: TurnParameters,
    limits: TurnLimits,
    cancel: &AtomicBool,
) -> Result<Option<TangentLink>, String> {
    validate(params, limits)?;
    check_cancel(cancel)?;
    let delta = sub(end, start);
    let pitch = norm(delta);
    if !finite(start)
        || !finite(end)
        || !finite(heading)
        || dot(delta, heading) != 0.0
        || norm(heading) != 1.0
        || !radius.is_finite()
        || radius < params.min_radius_mm
        || radius > pitch * 0.5
        || radius <= 16.0 * guard(start, end)
    {
        return Ok(None);
    }
    let side = mul(delta, 1.0 / pitch);
    let sign = cross(heading, side).signum();
    let mut points = Vec::new();
    let arcs = if radius == pitch * 0.5 {
        let center = add(start, mul(delta, 0.5));
        let a = Arc {
            center,
            from: start,
            to: end,
            radius,
            sweep: sign * PI,
        };
        if !append_arc(&mut points, a, params, limits, cancel)? {
            return Ok(None);
        }
        1
    } else {
        let c0 = add(start, mul(side, radius));
        let c1 = add(end, mul(side, -radius));
        let b = add(c0, mul(heading, radius));
        let c = add(c1, mul(heading, radius));
        let a = Arc {
            center: c0,
            from: start,
            to: b,
            radius,
            sweep: sign * PI * 0.5,
        };
        let z = Arc {
            center: c1,
            from: c,
            to: end,
            radius,
            sweep: sign * PI * 0.5,
        };
        if !append_arc(&mut points, a, params, limits, cancel)?
            || !append_arc(&mut points, z, params, limits, cancel)?
        {
            return Ok(None);
        }
        2
    };
    if !headings_match(&points, heading, mul(heading, -1.0)) {
        return Ok(None);
    }
    finish(points, Some(radius), arcs, params)
}

#[cfg(test)]
#[test]
fn rough_z_turns_lab_compact_no_loops() {
    let c = AtomicBool::new(false);
    let p = TurnParameters {
        min_radius_mm: 0.5,
        chord_error_mm: 0.005,
        max_link_length_mm: 50.0,
    };
    let l = TurnLimits {
        max_points_per_link: 1000,
        max_geometry_queries: 1000,
        max_previews: 100,
    };
    for (a, b, h) in [
        ([5.0, 0.0], [5.0, 2.4], [1.0, 0.0]),
        ([0.0, 5.0], [2.4, 5.0], [0.0, 1.0]),
        ([5.0, 2.4], [5.0, 0.0], [-1.0, 0.0]),
    ] {
        for (r, arcs) in [(1.2, 1), (0.6, 2)] {
            let t = compact_aligned(a, b, h, r, p, l, &c).unwrap().unwrap();
            assert_eq!(t.points.first(), Some(&a));
            assert_eq!(t.points.last(), Some(&b));
            assert_eq!(t.arc_count, arcs);
            assert!(headings_match(&t.points, h, mul(h, -1.0)));
            assert!(t.points.iter().all(|&q| {
                let v = dot(sub(q, a), h);
                v >= -1e-8 && v <= r + 1e-8
            }));
            assert!(t.length_mm <= PI * r + 2.4 - 2.0 * r + 1e-8);
        }
        assert!(compact_aligned(a, b, h, 0.3, p, l, &c).unwrap().is_none());
    }
}

// Igual criterio y resolucion que la certificacion de material. Una hoja
// rechazada invalida solo el candidato; error o cancelacion abortan el plan.
fn certify_link(
    points: &[Point],
    resolution: f64,
    limits: TurnLimits,
    queries: &mut usize,
    cancel: &AtomicBool,
    classify: &mut impl FnMut(Point, Point) -> Result<CenterClass, String>,
) -> Result<bool, String> {
    for pair in points.windows(2) {
        let mut pending = Vec::new();
        push(&mut pending, (pair[0], pair[1]))?;
        while let Some((a, b)) = pending.pop() {
            check_cancel(cancel)?;
            if *queries >= limits.max_geometry_queries {
                return Err("Presupuesto geometrico de enlaces agotado".into());
            }
            *queries += 1;
            if matches!(
                classify(a, b)?,
                CenterClass::PossibleCut | CenterClass::Transit
            ) {
                continue;
            }
            if norm(sub(b, a)) <= resolution {
                return Ok(false);
            }
            let mid = add(a, mul(sub(b, a), 0.5));
            if mid == a || mid == b {
                return Err("Subdivision de enlace no representable".into());
            }
            push(&mut pending, (mid, b))?;
            push(&mut pending, (a, mid))?;
        }
    }
    Ok(true)
}

trait Material {
    fn areas(&self) -> MaterialAreas;
    fn classify(&mut self, a: Point, b: Point, cancel: &AtomicBool) -> Result<CenterClass, String>;
    fn preview(&mut self, points: &[Point], cancel: &AtomicBool) -> Result<SweepReport, String>;
    fn commit(
        &mut self,
        points: &[Point],
        start: PathStart,
        cancel: &AtomicBool,
    ) -> Result<SweepReport, String>;
}
impl Material for LevelMaterial<'_, '_> {
    fn areas(&self) -> MaterialAreas {
        LevelMaterial::areas(self)
    }
    fn classify(&mut self, a: Point, b: Point, cancel: &AtomicBool) -> Result<CenterClass, String> {
        self.classify_link_segment(a, b, cancel)
    }
    fn preview(&mut self, points: &[Point], cancel: &AtomicBool) -> Result<SweepReport, String> {
        self.preview_path(points, PathStart::Continue, cancel)
    }
    fn commit(
        &mut self,
        points: &[Point],
        start: PathStart,
        cancel: &AtomicBool,
    ) -> Result<SweepReport, String> {
        self.commit_path(points, start, cancel)
    }
}

fn linked_points(link: &TangentLink, next: [Point; 2]) -> Result<Vec<Point>, String> {
    if link.points.last().copied() != Some(next[0]) {
        return Err("Enlace discontinuo".into());
    }
    let mut points = Vec::new();
    points
        .try_reserve_exact(
            link.points
                .len()
                .checked_add(1)
                .ok_or("Demasiados puntos de enlace")?,
        )
        .map_err(|_| "Memoria insuficiente para enlace y pasada")?;
    points.extend_from_slice(&link.points);
    points.push(next[1]);
    Ok(points)
}

struct Choice {
    link: TangentLink,
    metrics: PassMetrics,
}
impl Choice {
    fn better(&self, other: &Self) -> bool {
        // La pasada siguiente se conserva completa en todos los candidatos.
        // No premiar rodeos que cortan material extra fuera de esa pasada.
        self.metrics
            .above_target_mm
            .total_cmp(&other.metrics.above_target_mm)
            .then_with(|| {
                self.metrics
                    .peak_load_ratio
                    .total_cmp(&other.metrics.peak_load_ratio)
            })
            .then_with(|| self.link.length_mm.total_cmp(&other.link.length_mm))
            .is_lt()
    }
}

fn link_plan(
    plan: &ProvisionalPlan,
    target: f64,
    resolution: f64,
    params: TurnParameters,
    limits: TurnLimits,
    material: &mut impl Material,
    cancel: &AtomicBool,
) -> Result<LinkedPlan, String> {
    check_cancel(cancel)?;
    validate(params, limits)?;
    if !target.is_finite()
        || target <= 0.0
        || target > 1.0
        || !resolution.is_finite()
        || resolution <= 0.0
    {
        return Err("Parametros de carga o frontera invalidos".into());
    }
    let initial = material.areas();
    let mut result = LinkedPlan {
        passes: Vec::new(),
        initial_material: initial,
        hypothetical_remaining: initial,
        entry_requirements: 0,
        uncertified_intervals: plan.uncertified_intervals,
        initial_transit_intervals: plan.initial_transit_intervals,
        link_previews: 0,
        link_geometry_queries: 0,
    };
    let mut previous = None;
    for p in &plan.passes {
        check_cancel(cancel)?;
        heading(p.points)?;
        let mut best: Option<Choice> = None;
        if let Some(prev) = previous {
            for link in candidates(prev, p.points, params, limits, cancel)? {
                check_cancel(cancel)?;
                if !certify_link(
                    &link.points,
                    resolution,
                    limits,
                    &mut result.link_geometry_queries,
                    cancel,
                    &mut |a, b| material.classify(a, b, cancel),
                )? {
                    continue;
                }
                if result.link_previews >= limits.max_previews {
                    return Err("Presupuesto de evaluaciones de enlaces agotado".into());
                }
                result.link_previews += 1;
                let points = linked_points(&link, p.points)?;
                let m = metrics(&material.preview(&points, cancel)?, target, cancel)?;
                let choice = Choice { link, metrics: m };
                if best.as_ref().is_none_or(|b| choice.better(b)) {
                    best = Some(choice);
                }
            }
        }
        let (link, report) = if let Some(choice) = best {
            let points = linked_points(&choice.link, p.points)?;
            (
                Some(choice.link),
                material.commit(&points, PathStart::Continue, cancel)?,
            )
        } else {
            result.entry_requirements += 1;
            (
                None,
                material.commit(&p.points, PathStart::AssumeEntry, cancel)?,
            )
        };
        push(
            &mut result.passes,
            LinkedPass {
                pass: p.pass,
                points: p.points,
                link_from_previous: link,
                metrics: metrics(&report, target, cancel)?,
            },
        )?;
        previous = Some(p.points);
    }
    check_cancel(cancel)?;
    result.hypothetical_remaining = material.areas();
    Ok(result)
}

impl LevelGeometry<'_> {
    /// Orden provisional y repeticion con material fresco: nunca heredar
    /// discos de entrada hipoteticos de la planificacion anterior.
    pub fn plan_linked_passes(
        &mut self,
        pass_params: PassParameters,
        pass_limits: PassLimits,
        material_params: MaterialParameters,
        material_limits: MaterialLimits,
        sense: PassSense,
        planning_limits: PlanningLimits,
        turn_params: TurnParameters,
        turn_limits: TurnLimits,
        cancel: &AtomicBool,
    ) -> Result<LinkedPlan, String> {
        validate(turn_params, turn_limits)?;
        let plan = self.plan_passes(
            pass_params,
            pass_limits,
            material_params,
            material_limits,
            sense,
            planning_limits,
            cancel,
        )?;
        let mut material = self.level_material(material_params, material_limits, cancel)?;
        link_plan(
            &plan,
            pass_params.max_step_percent / 100.0,
            material_params.boundary_resolution_mm,
            turn_params,
            turn_limits,
            &mut material,
            cancel,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::super::material::LoadSample;
    use super::super::planning::PlannedPass;
    use super::*;
    use std::sync::atomic::Ordering;

    fn params() -> TurnParameters {
        TurnParameters {
            min_radius_mm: 0.25,
            chord_error_mm: 0.005,
            max_link_length_mm: 50.0,
        }
    }
    fn limits() -> TurnLimits {
        TurnLimits {
            max_points_per_link: 1024,
            max_geometry_queries: 100_000,
            max_previews: 1000,
        }
    }
    fn shortest(c: &[TangentLink]) -> &TangentLink {
        c.iter()
            .min_by(|a, b| a.length_mm.total_cmp(&b.length_mm))
            .unwrap()
    }
    fn angle(a: Point, b: Point) -> f64 {
        cross(a, b).atan2(dot(a, b)).abs()
    }
    fn check_tangency(link: &TangentLink, previous: [Point; 2], next: [Point; 2]) {
        assert_eq!(link.points.first().copied(), Some(previous[1]));
        assert_eq!(link.points.last().copied(), Some(next[0]));
        let first = sub(link.points[1], link.points[0]);
        let n = link.points.len();
        let last = sub(link.points[n - 1], link.points[n - 2]);
        assert!(angle(heading(previous).unwrap(), first) <= PI / 18.0 + 1e-10);
        assert!(angle(last, heading(next).unwrap()) <= PI / 18.0 + 1e-10);
        for p in link.points.windows(3) {
            assert!(angle(sub(p[1], p[0]), sub(p[2], p[1])) <= PI / 18.0 + 1e-10);
        }
    }

    #[test]
    fn rough_z_turns_semicircle_radius_chord_error_and_axis_symmetry() {
        let cancel = AtomicBool::new(false);
        let previous = [[0.0, 0.0], [10.0, 0.0]];
        let next = [[10.0, 2.0], [0.0, 2.0]];
        let p = TurnParameters {
            min_radius_mm: 1.0,
            ..params()
        };
        let c = candidates(previous, next, p, limits(), &cancel).unwrap();
        let link = shortest(&c);
        assert_eq!(link.radius_mm, Some(1.0));
        assert_eq!(link.arc_count, 1);
        assert!((link.length_mm - PI).abs() < 0.01);
        check_tangency(link, previous, next);
        for segment in link.points.windows(2) {
            let mid = mul(add(segment[0], segment[1]), 0.5);
            let sagitta = 1.0 - norm(sub(mid, [10.0, 1.0]));
            assert!(sagitta <= p.chord_error_mm + 1e-12);
        }
        let transpose = |q: Point| [q[1], q[0]];
        let a = previous.map(transpose);
        let b = next.map(transpose);
        let c_y = candidates(a, b, p, limits(), &cancel).unwrap();
        let y = shortest(&c_y);
        assert!((y.length_mm - link.length_mm).abs() < 1e-10);
        check_tangency(y, a, b);
    }

    #[test]
    fn rough_z_turns_compact_offset_and_unidirectional() {
        let cancel = AtomicBool::new(false);
        let a = [[0.0, 0.0], [10.0, 0.0]];
        for b in [
            [[11.0, 2.0], [0.0, 2.0]],
            [[12.0, 2.0], [20.0, 2.0]],
            [[0.0, 2.0], [10.0, 2.0]],
        ] {
            let c = candidates(a, b, params(), limits(), &cancel).unwrap();
            assert!(!c.is_empty());
            for link in &c {
                check_tangency(link, a, b);
                assert!(link.radius_mm.unwrap() >= params().min_radius_mm);
            }
        }
        let straight =
            candidates(a, [[12.0, 0.0], [20.0, 0.0]], params(), limits(), &cancel).unwrap();
        assert_eq!(straight[0].radius_mm, None);
        assert_eq!(straight[0].points, vec![[10.0, 0.0], [12.0, 0.0]]);
        let c = candidates(
            a,
            [[10.0, 2.0], [0.0, 2.0]],
            TurnParameters {
                max_link_length_mm: 1.0,
                ..params()
            },
            limits(),
            &cancel,
        )
        .unwrap();
        assert!(c.is_empty());
    }

    #[test]
    fn rough_z_turns_certification_subdivision_rejects_middle_and_limits() {
        let cancel = AtomicBool::new(false);
        let points = [[0.0, 0.0], [10.0, 0.0]];
        let mut queries = 0;
        assert!(
            !certify_link(
                &points,
                0.01,
                limits(),
                &mut queries,
                &cancel,
                &mut |a, b| {
                    Ok(if a[0] <= 5.05 && b[0] >= 4.95 {
                        CenterClass::ProtectedModel
                    } else {
                        CenterClass::PossibleCut
                    })
                }
            )
            .unwrap()
        );
        assert!(queries > 1);
        let mut queries = 0;
        assert!(
            certify_link(
                &points,
                0.01,
                limits(),
                &mut queries,
                &cancel,
                &mut |a, b| {
                    Ok(if norm(sub(b, a)) > 2.0 {
                        CenterClass::Obstacle
                    } else {
                        CenterClass::Transit
                    })
                }
            )
            .unwrap()
        );
        let mut queries = 0;
        assert!(
            certify_link(
                &points,
                0.01,
                TurnLimits {
                    max_geometry_queries: 1,
                    ..limits()
                },
                &mut queries,
                &cancel,
                &mut |_, _| Ok(CenterClass::Obstacle)
            )
            .is_err()
        );
        cancel.store(true, Ordering::Relaxed);
        assert!(
            candidates(
                [[0.0, 0.0], [10.0, 0.0]],
                [[10.0, 2.0], [0.0, 2.0]],
                params(),
                limits(),
                &cancel
            )
            .is_err()
        );
    }

    pub(super) fn provisional() -> ProvisionalPlan {
        let m = PassMetrics {
            removed_estimate_mm2: 0.0,
            entry_estimate_mm2: 0.0,
            peak_load_ratio: 0.0,
            above_target_mm: 0.0,
            length_mm: 0.0,
            slow_mm: [0.0; 2],
            reduced_after: [false, true],
            high_mm: 0.0,
        };
        let area = MaterialAreas {
            estimate_mm2: 400.0,
            possible_mm2: 400.0,
        };
        ProvisionalPlan {
            passes: vec![
                PlannedPass {
                    pass: DirectedPass {
                        id: [0, 0],
                        reverse: false,
                    },
                    points: [[-2.0, 3.0], [22.0, 3.0]],
                    metrics: m,
                    adjacent_to_previous: false,
                    anticipated: None,
                },
                PlannedPass {
                    pass: DirectedPass {
                        id: [1, 0],
                        reverse: true,
                    },
                    points: [[22.0, 4.0], [-2.0, 4.0]],
                    metrics: m,
                    adjacent_to_previous: true,
                    anticipated: None,
                },
            ],
            initial_material: area,
            hypothetical_remaining: area,
            initial_transit_intervals: 0,
            uncertified_intervals: 0,
            previews: 0,
        }
    }

    #[derive(Default)]
    struct Oracle {
        blocked: bool,
        position: Option<Point>,
        commits: Vec<(Vec<Point>, PathStart)>,
        previews: usize,
    }
    impl Oracle {
        fn report(points: &[Point], load: f64) -> SweepReport {
            let length = points
                .windows(2)
                .map(|p| norm(sub(p[1], p[0])))
                .sum::<f64>();
            SweepReport {
                entry_estimate_mm2: 0.0,
                samples: vec![LoadSample {
                    length_mm: length,
                    removed_estimate_mm2: 1.0,
                    load_ratio: load,
                }],
                removed_estimate_mm2: 1.0,
                remaining_estimate_mm2: 399.0,
                remaining_possible_mm2: 400.0,
                geometry_queries: 1,
                cell_visits: 1,
            }
        }
    }
    impl Material for Oracle {
        fn areas(&self) -> MaterialAreas {
            MaterialAreas {
                estimate_mm2: 400.0 - self.commits.len() as f64,
                possible_mm2: 400.0,
            }
        }
        fn classify(&mut self, _: Point, _: Point, _: &AtomicBool) -> Result<CenterClass, String> {
            Ok(if self.blocked {
                CenterClass::Obstacle
            } else {
                CenterClass::PossibleCut
            })
        }
        fn preview(&mut self, p: &[Point], _: &AtomicBool) -> Result<SweepReport, String> {
            assert_eq!(self.position, p.first().copied());
            self.previews += 1;
            Ok(Self::report(p, 0.5))
        }
        fn commit(
            &mut self,
            p: &[Point],
            start: PathStart,
            _: &AtomicBool,
        ) -> Result<SweepReport, String> {
            if start == PathStart::Continue {
                assert_eq!(self.position, p.first().copied());
            }
            self.commits.push((p.to_vec(), start));
            self.position = p.last().copied();
            Ok(Self::report(p, 0.5))
        }
    }
    #[test]
    fn rough_z_turns_replay_continuous_or_explicit_new_entry() {
        let cancel = AtomicBool::new(false);
        let p = provisional();
        for blocked in [false, true] {
            let mut material = Oracle {
                blocked,
                ..Default::default()
            };
            let plan =
                link_plan(&p, 0.5, 0.025, params(), limits(), &mut material, &cancel).unwrap();
            assert_eq!(plan.passes.len(), 2);
            assert_eq!(plan.passes[0].points, p.passes[0].points);
            assert_eq!(plan.passes[1].points, p.passes[1].points);
            assert_eq!(plan.entry_requirements, if blocked { 2 } else { 1 });
            assert!(plan.passes[0].link_from_previous.is_none());
            assert_eq!(material.commits.len(), 2);
            assert_eq!(material.commits[0].1, PathStart::AssumeEntry);
            if blocked {
                assert_eq!(material.previews, 0);
                assert!(plan.passes[1].link_from_previous.is_none());
                assert_eq!(
                    material.commits[1],
                    (p.passes[1].points.to_vec(), PathStart::AssumeEntry)
                );
            } else {
                assert!(material.previews > 0);
                assert_eq!(material.commits[1].1, PathStart::Continue);
                let link = plan.passes[1].link_from_previous.as_ref().unwrap();
                assert_eq!(
                    material.commits[1].0,
                    linked_points(link, p.passes[1].points).unwrap()
                );
                assert_eq!(plan.passes[1].metrics.entry_estimate_mm2, 0.0);
            }
        }
    }
    #[test]
    fn rough_z_turns_point_and_preview_budgets_are_errors() {
        let cancel = AtomicBool::new(false);
        assert!(
            candidates(
                [[0.0, 0.0], [10.0, 0.0]],
                [[10.0, 2.0], [0.0, 2.0]],
                params(),
                TurnLimits {
                    max_points_per_link: 2,
                    ..limits()
                },
                &cancel
            )
            .is_err()
        );
        let mut material = Oracle::default();
        assert!(
            link_plan(
                &provisional(),
                0.5,
                0.025,
                params(),
                TurnLimits {
                    max_previews: 1,
                    ..limits()
                },
                &mut material,
                &cancel
            )
            .is_err()
        );
        assert_eq!(material.commits.len(), 1);
        // El llamante productivo posee material privado, se descarta al error.
    }
}

// Misma geometria STL real de las regresiones de fase 1, con dos pasadas
// conocidas bajo la isla. El giro se encuentra fuera del bruto.
#[cfg(all(test, windows))]
pub(super) fn check_with_real_geometry(geometry: &mut LevelGeometry<'_>, cancel: &AtomicBool) {
    let mut material = geometry
        .level_material(
            MaterialParameters {
                cell_mm: 0.1,
                load_sample_mm: 0.5,
                boundary_resolution_mm: 0.025,
            },
            MaterialLimits {
                max_cells: 100_000,
                max_cell_visits: 1_000_000,
                max_samples: 2000,
                max_geometry_queries: 100_000,
                max_saved_segments: 2000,
            },
            cancel,
        )
        .unwrap();
    let plan = link_plan(
        &tests::provisional(),
        0.5,
        0.025,
        TurnParameters {
            min_radius_mm: 0.25,
            chord_error_mm: 0.005,
            max_link_length_mm: 5.0,
        },
        TurnLimits {
            max_points_per_link: 1024,
            max_geometry_queries: 100_000,
            max_previews: 1000,
        },
        &mut material,
        cancel,
    )
    .unwrap();
    assert_eq!(plan.passes.len(), 2);
    assert_eq!(plan.entry_requirements, 1);
    assert!(plan.passes[1].link_from_previous.is_some());
    assert_eq!(plan.passes[1].metrics.entry_estimate_mm2, 0.0);
    assert!((plan.passes[0].metrics.removed_estimate_mm2 - 40.0).abs() < 1e-7);
    assert!((plan.passes[1].metrics.removed_estimate_mm2 - 20.0).abs() < 1e-7);
    drop(material);
    // Extremos admisibles a ambos lados de la isla: la recta candidata
    // atraviesa el STL y debe dejar una nueva entrada, nunca cortar el hueco.
    let mut blocked = tests::provisional();
    blocked.passes[0].points = [[2.0, 10.0], [5.0, 10.0]];
    blocked.passes[1].points = [[17.0, 10.0], [20.0, 10.0]];
    blocked.passes[1].pass.reverse = false;
    let mut material = geometry
        .level_material(
            MaterialParameters {
                cell_mm: 0.1,
                load_sample_mm: 0.5,
                boundary_resolution_mm: 0.025,
            },
            MaterialLimits {
                max_cells: 100_000,
                max_cell_visits: 1_000_000,
                max_samples: 2000,
                max_geometry_queries: 100_000,
                max_saved_segments: 2000,
            },
            cancel,
        )
        .unwrap();
    let plan = link_plan(
        &blocked,
        0.5,
        0.025,
        params_for_blocked_test(),
        TurnLimits {
            max_points_per_link: 1024,
            max_geometry_queries: 100_000,
            max_previews: 1000,
        },
        &mut material,
        cancel,
    )
    .unwrap();
    assert_eq!(plan.entry_requirements, 2);
    assert!(plan.passes[1].link_from_previous.is_none());
    assert_eq!(plan.link_previews, 0);
    assert!(plan.link_geometry_queries > 1);
}

#[cfg(all(test, windows))]
fn params_for_blocked_test() -> TurnParameters {
    TurnParameters {
        min_radius_mm: 0.25,
        chord_error_mm: 0.005,
        max_link_length_mm: 20.0,
    }
}
