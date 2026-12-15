//! Banco de diagnostico de un nivel. Solo pruebas Windows, sin UI ni NC.
use super::contours::{ComplementLimits, ComplementParameters, ComplementedLevel, FeedParameters};
use super::entries::{EntryFallback, EntryLimits, EntryParameters, EntryPath};
use super::material::{MaterialLimits, MaterialParameters};
use super::passes::{PassAxis, PassLimits, PassParameters};
use super::planning::{PassMetrics, PassSense, PlanningLimits};
use super::turns::{TurnLimits, TurnParameters};
use super::{LevelGeometry, LevelInputs, MaterialInput};
use cam_libre_visor::cam_geometry::{
    service::ContactEngineLimits, stl::GeometryAffine, tool_profile::CutterGeometry,
};
use cam_libre_visor::cam_inputs::{AreaXY, Bounds};
use serde::Deserialize;
use serde_json::{Value, json};
use std::fmt::Write as FmtWrite;
use std::{fs, io::Write, path::Path, sync::atomic::AtomicBool, time::Instant};

type XY = [f64; 2];
type XYZ = [f64; 3];
type Ring = Vec<XY>;
type Polygon = Vec<Ring>;
type Polygons = Vec<Polygon>;
type Tri = [XYZ; 3];
const R: f64 = 3.0;
const SAMPLE: f64 = 0.5;
const EPS: f64 = 0.0001; // diferencia admitida STL f32 / poligono original
const WORK: AreaXY = AreaXY {
    x_min: -18.,
    x_max: 118.,
    y_min: -18.,
    y_max: 84.,
};
#[derive(Deserialize)]
struct Tier {
    top: f64,
    model: Polygons,
}
#[derive(Deserialize)]
struct Fixture {
    name: String,
    model: Polygons,
    obstacles: Polygons,
    angle: f64,
    fallback: String,
    #[serde(default)]
    tiers: Vec<Tier>,
    #[serde(default)]
    reference: Value,
}
fn fixtures() -> Vec<Fixture> {
    let html = include_str!("../../../lab/LaguCAM_Desbaste_Z_Entrada_helicoidal.html");
    let body = html.split_once("const FIXTURES=").unwrap().1;
    // Deserializar un valor y no depender del resto del script HTML.
    let mut de = serde_json::Deserializer::from_str(body);
    Vec::<Fixture>::deserialize(&mut de).unwrap()
}
fn xyz(p: XY, z: f64) -> XYZ {
    [p[0], p[1], z]
}
fn xy(p: XYZ) -> XY {
    [p[0], p[1]]
}
fn sub(a: XY, b: XY) -> XY {
    [a[0] - b[0], a[1] - b[1]]
}
fn dot(a: XY, b: XY) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
fn cross(a: XY, b: XY) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn dist(a: XY, b: XY) -> f64 {
    let d = sub(a, b);
    d[0].hypot(d[1])
}
fn point_segment(p: XY, a: XY, b: XY) -> f64 {
    let d = sub(b, a);
    let l = dot(d, d);
    if l == 0. {
        return dist(p, a);
    }
    let t = (dot(sub(p, a), d) / l).clamp(0., 1.);
    dist(p, [a[0] + t * d[0], a[1] + t * d[1]])
}
fn segment_distance(a: XY, b: XY, c: XY, d: XY) -> f64 {
    let u = sub(b, a);
    let v = sub(d, c);
    let w = sub(c, a);
    let k = cross(u, v);
    if k != 0. {
        let t = cross(w, v) / k;
        let s = cross(w, u) / k;
        if (0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&s) {
            return 0.;
        }
    }
    point_segment(a, c, d)
        .min(point_segment(b, c, d))
        .min(point_segment(c, a, b))
        .min(point_segment(d, a, b))
}
fn inside(p: XY, poly: &Polygon) -> bool {
    let mut yes = false;
    for r in poly {
        for e in r.windows(2) {
            let (a, b) = (e[0], e[1]);
            if (a[1] > p[1]) != (b[1] > p[1])
                && p[0] < (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]) + a[0]
            {
                yes = !yes;
            }
        }
    }
    yes
}
fn clearance(a: XY, b: XY, polys: &[Polygon]) -> f64 {
    let mut d = f64::INFINITY;
    for p in polys {
        if inside(a, p) || inside(b, p) {
            return 0.;
        }
        for r in p {
            for e in r.windows(2) {
                d = d.min(segment_distance(a, b, e[0], e[1]));
            }
        }
    }
    d
}
fn rectangle(b: Bounds) -> Polygon {
    vec![vec![
        [b.min[0], b.min[1]],
        [b.max[0], b.min[1]],
        [b.max[0], b.max[1]],
        [b.min[0], b.max[1]],
        [b.min[0], b.min[1]],
    ]]
}
fn box_obstacles(f: &Fixture) -> Vec<Bounds> {
    f.obstacles
        .iter()
        .map(|p| {
            let mut lo = [f64::INFINITY, f64::INFINITY, -4.];
            let mut hi = [f64::NEG_INFINITY, f64::NEG_INFINITY, 4.];
            for q in p.iter().flatten() {
                for i in 0..2 {
                    lo[i] = lo[i].min(q[i]);
                    hi[i] = hi[i].max(q[i]);
                }
            }
            Bounds { min: lo, max: hi }
        })
        .collect()
}
// Triangular superficies horizontales por franjas entre vertices consecutivos.
// La regla par/impar conserva agujeros y concavidades sin triangulador externo.
fn prism(poly: &Polygon, top: f64, bottom: f64, out: &mut Vec<Tri>) {
    let mut ys: Vec<f64> = poly.iter().flatten().map(|p| p[1]).collect();
    ys.sort_by(f64::total_cmp);
    ys.dedup();
    let edges: Vec<(XY, XY)> = poly
        .iter()
        .flat_map(|r| r.windows(2).map(|p| (p[0], p[1])))
        .collect();
    let at = |a: XY, b: XY, y: f64| a[0] + (b[0] - a[0]) * ((y - a[1]) / (b[1] - a[1]));
    for yy in ys.windows(2) {
        let (lo, hi) = (yy[0], yy[1]);
        let mid = lo + (hi - lo) * 0.5;
        if mid == lo || mid == hi {
            continue;
        }
        let mut cuts: Vec<_> = edges
            .iter()
            .copied()
            .filter(|(a, b)| a[1].min(b[1]) < mid && mid < a[1].max(b[1]))
            .collect();
        cuts.sort_by(|(a, b), (c, d)| at(*a, *b, mid).total_cmp(&at(*c, *d, mid)));
        assert_eq!(cuts.len() % 2, 0);
        for pair in cuts.chunks_exact(2) {
            let ((a, b), (c, d)) = (pair[0], pair[1]);
            let q = [
                [at(a, b, lo), lo],
                [at(c, d, lo), lo],
                [at(c, d, hi), hi],
                [at(a, b, hi), hi],
            ];
            for k in [[0, 1, 2], [0, 2, 3]] {
                let v = k.map(|i| q[i]);
                if cross(sub(v[1], v[0]), sub(v[2], v[0])).abs() > 1e-12 {
                    out.push(v.map(|p| xyz(p, top)));
                    out.push([xyz(v[0], bottom), xyz(v[2], bottom), xyz(v[1], bottom)]);
                }
            }
        }
    }
    for (a, b) in edges {
        if a != b {
            out.push([xyz(a, bottom), xyz(b, bottom), xyz(b, top)]);
            out.push([xyz(a, bottom), xyz(b, top), xyz(a, top)]);
        }
    }
}
fn write_stl(path: &Path, f: &Fixture) -> Result<(), String> {
    let mut mesh = Vec::new();
    for p in &f.model {
        prism(p, 0., -4., &mut mesh)
    }
    for t in &f.tiers {
        for p in &t.model {
            prism(p, t.top, -4., &mut mesh)
        }
    }
    if mesh.is_empty() {
        // STL no vacio, geometria enteramente por debajo de Z final.
        prism(
            &vec![vec![[0., 0.], [1., 0.], [1., 1.], [0., 1.], [0., 0.]]],
            -4.,
            -5.,
            &mut mesh,
        );
    }
    mesh.retain(|t| {
        let v = (*t).map(|p| p.map(|x| x as f32 as f64));
        let a = [v[1][0] - v[0][0], v[1][1] - v[0][1], v[1][2] - v[0][2]];
        let b = [v[2][0] - v[0][0], v[2][1] - v[0][1], v[2][2] - v[0][2]];
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
        .into_iter()
        .any(|x| x != 0.)
    });
    let mut file = fs::File::create(path).map_err(|e| e.to_string())?;
    let mut data = vec![0u8; 80];
    data.extend_from_slice(&(mesh.len() as u32).to_le_bytes());
    for t in mesh {
        data.extend_from_slice(&[0; 12]);
        for p in t {
            for x in p {
                data.extend_from_slice(&(x as f32).to_le_bytes());
            }
        }
        data.extend_from_slice(&[0; 2]);
    }
    file.write_all(&data).map_err(|e| e.to_string())
}
#[derive(Clone, Copy)]
struct Case {
    fixture: usize,
    axis: PassAxis,
    sense: PassSense,
    z: f64,
    fallback: EntryFallback,
    reserve: f64,
    contour: bool,
    step: f64,
    allowance: f64,
    irregular: bool,
}
#[derive(Default)]
struct Audit {
    corners_over_10: usize,
    max_corner_deg: f64,
    entry_modes: std::collections::BTreeMap<String, usize>,
    min_link_radius: Option<f64>,
    segments: Vec<(XYZ, XYZ, &'static str)>,
    sweeps: Vec<(XY, XY)>,
    violations: Vec<String>,
    entries: usize,
    stops: usize,
    peak: f64,
    above: f64,
    level_length: f64,
    entry_length: f64,
    min_clearance: Option<f64>,
    previous: Option<XY>,
}
impl Audit {
    fn error(&mut self, s: &str) {
        self.violations.push(s.into());
    }
    fn segment(
        &mut self,
        a: XYZ,
        b: XYZ,
        kind: &'static str,
        c: Case,
        model: &[Polygon],
        obs: &[Polygon],
    ) {
        if !a.into_iter().chain(b).all(f64::is_finite) {
            self.error("Coordenada no finita");
            return;
        }
        let d = clearance(xy(a), xy(b), model);
        let o = clearance(xy(a), xy(b), obs);
        let reserve = c.reserve;
        if d < R + c.allowance + reserve - EPS || o < R - EPS {
            self.error("Invasion geometrica de modelo/reserva/montaje");
        }
        if d.is_finite() {
            self.min_clearance = Some(self.min_clearance.map_or(d, |x| x.min(d)));
        }
        if [a, b].iter().any(|p| {
            p[0] < WORK.x_min + R - EPS
                || p[0] > WORK.x_max - R + EPS
                || p[1] < WORK.y_min + R - EPS
                || p[1] > WORK.y_max - R + EPS
                || p[2] < c.z - EPS
                || p[2] > 10. + EPS
        }) {
            self.error("Fuera del espacio o cota permitida");
        }
        if c.irregular {
            let high = rectangle(Bounds {
                min: [0., 0., c.z],
                max: [50., 33., c.z + 2.],
            });
            if clearance(xy(a), xy(b), &[high]) < R - EPS {
                self.error("Profundidad axial superior a 1 mm en celda alta");
            }
        }
        let dz = b[2] - a[2];
        if kind == "entry" && dz > EPS {
            self.error("Ascenso inesperado durante entrada");
        }
        if (a[2] - c.z).abs() < EPS && (b[2] - c.z).abs() < EPS {
            self.sweeps.push((xy(a), xy(b)));
        }
        let len = dist(xy(a), xy(b)).hypot(dz);
        if kind == "entry" {
            self.entry_length += len;
        } else {
            self.level_length += len;
        }
        self.segments.push((a, b, kind));
    }
    fn entry(&mut self, e: &EntryPath, end: XY, c: Case, model: &[Polygon], obs: &[Polygon]) {
        self.entries += 1;
        self.stops += e.stop_at.len();
        *self.entry_modes.entry(format!("{:?}", e.kind)).or_default() += 1;
        if e.points.first().is_none_or(|p| p[2] != 10.)
            || e.points.last() != Some(&xyz(end, c.z))
            || e.points.get(e.level_start).is_none_or(|p| p[2] != c.z)
            || e.stop_at.iter().any(|&i| i >= e.points.len())
        {
            self.error("Contrato de entrada incorrecto");
        }
        for pair in e.points.windows(2) {
            self.segment(pair[0], pair[1], "entry", c, model, obs);
        }
        // Disco final de la entrada, incluso cuando todo el descenso es vertical.
        self.sweeps.push((end, end));
    }
    fn lateral_angles(&mut self, e: &EntryPath, next: XY) {
        if e.kind == super::entries::EntryKind::Lateral && e.level_start < e.points.len() {
            let mut points: Vec<XY> = e.points[e.level_start..]
                .iter()
                .map(|p| [p[0], p[1]])
                .collect();
            points.push(next);
            self.angles(&points);
        }
    }
    fn metric(&mut self, m: PassMetrics) {
        self.peak = self.peak.max(m.peak_load_ratio);
        self.above += m.above_target_mm;
        if ![
            m.peak_load_ratio,
            m.above_target_mm,
            m.removed_estimate_mm2,
            m.length_mm,
        ]
        .into_iter()
        .all(|v| v.is_finite() && v >= 0.)
        {
            self.error("Metrica no finita o negativa");
        }
    }
    fn angles(&mut self, p: &[XY]) {
        for q in p.windows(3) {
            let u = sub(q[1], q[0]);
            let v = sub(q[2], q[1]);
            if dot(u, u) == 0. || dot(v, v) == 0. {
                continue;
            }
            let angle = cross(u, v).atan2(dot(u, v)).abs().to_degrees();
            self.max_corner_deg = self.max_corner_deg.max(angle);
            if angle > 10.000001 {
                self.corners_over_10 += 1;
            }
        }
    }
    fn path(&mut self, p: &[XY], kind: &'static str, c: Case, m: &[Polygon], o: &[Polygon]) {
        for e in p.windows(2) {
            self.segment(xyz(e[0], c.z), xyz(e[1], c.z), kind, c, m, o);
        }
    }
}
fn audit(plan: &ComplementedLevel, c: Case, model: &[Polygon], obs: &[Polygon]) -> Audit {
    use super::contours::{ComplementAccess, ComplementKind};
    let mut a = Audit::default();
    let mut previous_pass: Option<[XY; 2]> = None;
    for p in &plan.main.passes {
        match (&p.entry, &p.link_from_previous) {
            (Some(e), None) => {
                a.entry(e, p.points[0], c, model, obs);
                a.lateral_angles(e, p.points[1]);
            }
            (None, Some(l)) => {
                if l.points.first().copied() != a.previous || l.points.last() != Some(&p.points[0])
                {
                    a.error("Enlace discontinuo");
                }
                if let Some(r) = l.radius_mm {
                    a.min_link_radius = Some(a.min_link_radius.map_or(r, |v| v.min(r)));
                    if r < 0.5 - EPS {
                        a.error("Radio nominal de enlace inferior a minimo");
                    }
                }
                let mut pts = Vec::new();
                if let Some(pp) = previous_pass {
                    pts.push(pp[0]);
                }
                pts.extend_from_slice(&l.points);
                pts.push(p.points[1]);
                a.angles(&pts);
                a.path(&l.points, "link", c, model, obs);
            }
            _ => a.error("Pasada sin acceso unico"),
        }
        let d = sub(p.points[1], p.points[0]);
        let (along, across) = match c.axis {
            PassAxis::X => (d[0], d[1]),
            PassAxis::Y => (d[1], d[0]),
        };
        if across != 0. || along == 0. || (c.sense == PassSense::Unidirectional && along < 0.) {
            a.error("Direccion principal incorrecta");
        }
        a.path(&p.points, "main", c, model, obs);
        a.previous = Some(p.points[1]);
        previous_pass = Some(p.points);
        a.metric(p.metrics);
    }
    for p in &plan.complementary {
        if p.points.len() < 2 {
            a.error("Complemento degenerado");
            continue;
        }
        let (kind, rc) = match p.kind {
            ComplementKind::Recovery => ("recovery", c),
            ComplementKind::Contour { radial_reserve_mm } => (
                "contour",
                Case {
                    reserve: radial_reserve_mm,
                    ..c
                },
            ),
        };
        match &p.access {
            ComplementAccess::Entry(e) => {
                a.entry(e, p.points[0], rc, model, obs);
                a.lateral_angles(e, p.points[1]);
            }
            ComplementAccess::StoppedLink {
                points,
                nominal_clear,
            } => {
                if c.contour
                    || p.kind != ComplementKind::Recovery
                    || points[0] == points[1]
                    || Some(points[0]) != a.previous
                    || points[1] != p.points[0]
                {
                    a.error("Enlace residual con parada invalido");
                }
                // El acceso declara una parada en cada extremo. Contabilizar
                // tambien las esquinas reales: no ocultarlas como tangencia.
                a.stops += 2;
                let mut pts = Vec::new();
                if let Some(pp) = previous_pass {
                    pts.push(pp[0]);
                }
                pts.extend_from_slice(points);
                pts.push(p.points[1]);
                a.angles(&pts);
                a.path(
                    points,
                    if *nominal_clear {
                        "stopped_void_link"
                    } else {
                        "stopped_attack_link"
                    },
                    rc,
                    model,
                    obs,
                );
            }
            ComplementAccess::Link {
                link,
                nominal_clear,
            } => {
                if link.points.is_empty()
                    || link.points.first().copied() != a.previous
                    || link.points.last() != Some(&p.points[0])
                {
                    a.error("Enlace complementario discontinuo");
                }
                if let Some(r) = link.radius_mm {
                    a.min_link_radius = Some(a.min_link_radius.map_or(r, |v| v.min(r)));
                    if r < 0.5 - EPS {
                        a.error("Radio nominal de enlace complementario inferior a minimo");
                    }
                }
                let mut pts = Vec::new();
                if let Some(pp) = previous_pass {
                    pts.push(pp[0]);
                }
                pts.extend_from_slice(&link.points);
                pts.push(p.points[1]);
                a.angles(&pts);
                a.path(
                    &link.points,
                    if *nominal_clear {
                        "void_link"
                    } else {
                        "attack_link"
                    },
                    rc,
                    model,
                    obs,
                );
            }
        }
        a.path(&p.points, kind, rc, model, obs);
        a.previous = p.points.last().copied();
        previous_pass = Some([p.points[p.points.len() - 2], p.points[p.points.len() - 1]]);
        a.angles(&p.points);
        a.stops += p.stop_at.len();
        a.metric(p.metrics);
        if p.stop_at.iter().any(|&i| i >= p.points.len()) {
            a.error("Indice de parada incorrecto");
        }
    }
    let accounted = plan.residual.total_estimate_mm2();
    if (accounted - plan.remaining.estimate_mm2).abs() > 1e-5
        || plan.remaining.estimate_mm2 > plan.main.initial_material.estimate_mm2 + EPS
        || plan.remaining.possible_mm2 + EPS < plan.remaining.estimate_mm2
    {
        a.error("Balance de material incoherente");
    }
    a
}
// Muestreo independiente: denominador = stock fuera de modelo/obstaculos,
// no accesibilidad certificada. No confundir con el reachable del HTML.
fn coverage(a: &Audit, c: Case, model: &[Polygon], obs: &[Polygon]) -> (Value, Vec<XY>) {
    let nx = (100. / SAMPLE) as usize;
    let ny = (66. / SAMPLE) as usize;
    let mut cut = vec![false; nx * ny];
    for &(p, q) in &a.sweeps {
        let lo = [p[0].min(q[0]) - R, p[1].min(q[1]) - R];
        let hi = [p[0].max(q[0]) + R, p[1].max(q[1]) + R];
        let x0 = ((lo[0] / SAMPLE).floor() as usize).min(nx);
        let y0 = ((lo[1] / SAMPLE).floor() as usize).min(ny);
        let x1 = ((hi[0] / SAMPLE).ceil() as usize).min(nx);
        let y1 = ((hi[1] / SAMPLE).ceil() as usize).min(ny);
        for y in y0..y1 {
            for x in x0..x1 {
                let v = [(x as f64 + 0.5) * SAMPLE, (y as f64 + 0.5) * SAMPLE];
                if point_segment(v, p, q) <= R {
                    cut[y * nx + x] = true;
                }
            }
        }
    }
    let mut eligible = 0;
    let mut removed = 0;
    let mut band = 0;
    let mut invasion = 0;
    let mut axial_samples = 0;
    let mut axial_samples_cut = 0;
    let mut residual = Vec::new();
    for y in 0..ny {
        for x in 0..nx {
            let p = [(x as f64 + 0.5) * SAMPLE, (y as f64 + 0.5) * SAMPLE];
            let d = clearance(p, p, model);
            let o = clearance(p, p, obs);
            let is_cut = cut[y * nx + x];
            if c.irregular && p[0] < 50. && p[1] >= 33. {
                continue;
            }
            if d <= c.allowance || o == 0. {
                if is_cut
                    && (d < c.allowance - EPS
                        || model.iter().chain(obs).any(|poly| {
                            inside(p, poly)
                                && poly
                                    .iter()
                                    .flat_map(|r| r.windows(2))
                                    .all(|e| point_segment(p, e[0], e[1]) > EPS)
                        }))
                {
                    invasion += 1;
                }
                continue;
            }
            if !c.contour && d <= c.allowance + c.reserve {
                band += 1;
                continue;
            }
            if c.irregular && p[0] < 50. && p[1] < 33. {
                axial_samples += 1;
                if is_cut {
                    axial_samples_cut += 1;
                }
            }
            eligible += 1;
            if is_cut {
                removed += 1;
            } else {
                residual.push(p);
            }
        }
    }
    let area = SAMPLE * SAMPLE;
    let axial_eligible = eligible - axial_samples;
    let axial_removed = removed - axial_samples_cut;
    (
        json!({"sample_mm":SAMPLE,"eligible_nominal_mm2":eligible as f64*area,"removed_mm2":removed as f64*area,"residual_mm2":(eligible-removed) as f64*area,"coverage_pct":if eligible>0{Some(100.*removed as f64/eligible as f64)}else{None},"intentional_band_sample_mm2":band as f64*area,"protected_samples_cut":invasion,"material_above_axial_limit_sample_mm2":axial_samples as f64*area,"above_axial_samples_cut":axial_samples_cut,"axial_eligible_nominal_mm2":axial_eligible as f64*area,"axial_removed_mm2":axial_removed as f64*area,"axial_residual_mm2":(axial_eligible-axial_removed) as f64*area,"axial_coverage_pct":if axial_eligible>0{Some(100.*axial_removed as f64/axial_eligible as f64)}else{None}}),
        residual,
    )
}
fn escape(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}
fn svg(a: &Audit, residual: &[XY], model: &[Polygon], obs: &[Polygon]) -> String {
    let mut s = String::from(
        "<svg viewBox='-18 -84 136 102' style='width:100%;max-width:900px;background:#fff' xmlns='http://www.w3.org/2000/svg'><g transform='scale(1,-1)'><rect x='0' y='0' width='100' height='66' fill='#edf1f5' stroke='#888' stroke-width='.2'/>",
    );
    for p in residual {
        let _ = write!(
            s,
            "<rect x='{}' y='{}' width='{SAMPLE}' height='{SAMPLE}' fill='#e7ae54'/>",
            p[0] - SAMPLE / 2.,
            p[1] - SAMPLE / 2.
        );
    }
    for (polys, col) in [(model, "#54606d"), (obs, "#ab5050")] {
        for p in polys {
            let mut d = String::new();
            for r in p {
                for (i, q) in r.iter().enumerate() {
                    let _ = write!(d, "{}{} {}", if i == 0 { "M" } else { "L" }, q[0], q[1]);
                }
                d.push('Z');
            }
            let _ = write!(s, "<path d='{d}' fill='{col}' fill-rule='evenodd'/>");
        }
    }
    for &(p, q, k) in &a.segments {
        let col = match k {
            "entry" => "#d65d31",
            "link" => "#277bc0",
            "void_link" | "stopped_void_link" => "#159eaa",
            "attack_link" | "stopped_attack_link" => "#d09a28",
            "recovery" => "#9363b7",
            "contour" => "#111827",
            _ => "#198858",
        };
        let _ = write!(
            s,
            "<path d='M{} {}L{} {}' stroke='{col}' stroke-width='.19' fill='none'/>",
            p[0], p[1], q[0], q[1]
        );
        if matches!(k, "stopped_void_link" | "stopped_attack_link") {
            for point in [p, q] {
                let _ = write!(
                    s,
                    "<rect x='{}' y='{}' width='.5' height='.5' fill='none' stroke='{col}' stroke-width='.12'/>",
                    point[0] - 0.25,
                    point[1] - 0.25
                );
            }
        }
        if k == "entry" && p[2] == 10. {
            let _ = write!(
                s,
                "<circle cx='{}' cy='{}' r='.45' fill='{col}'/>",
                p[0], p[1]
            );
        }
    }
    s.push_str("</g></svg>");
    s
}
// Peak working set del proceso de pruebas, acumulado (no es delta por caso).
#[repr(C)]
struct MemoryCounters {
    cb: u32,
    faults: u32,
    peak_working: usize,
    working: usize,
    peak_paged: usize,
    paged: usize,
    peak_nonpaged: usize,
    nonpaged: usize,
    pagefile: usize,
    peak_pagefile: usize,
}
#[link(name = "kernel32")]
unsafe extern "system" {
    fn GetCurrentProcess() -> *mut std::ffi::c_void;
    fn K32GetProcessMemoryInfo(
        process: *mut std::ffi::c_void,
        counters: *mut MemoryCounters,
        size: u32,
    ) -> i32;
}
fn peak_mib() -> Option<f64> {
    let mut c = MemoryCounters {
        cb: std::mem::size_of::<MemoryCounters>() as u32,
        faults: 0,
        peak_working: 0,
        working: 0,
        peak_paged: 0,
        paged: 0,
        peak_nonpaged: 0,
        nonpaged: 0,
        pagefile: 0,
        peak_pagefile: 0,
    };
    let size = c.cb;
    let ok = unsafe { K32GetProcessMemoryInfo(GetCurrentProcess(), &mut c, size) };
    (ok != 0).then_some(c.peak_working as f64 / 1048576.)
}
fn run(f: &Fixture, c: Case, dir: &Path, index: usize) -> Result<(Value, String), String> {
    let stl = dir.join(format!("case-{index:02}.stl"));
    write_stl(&stl, f)?;
    let obs = box_obstacles(f);
    let obs_polys: Polygons = obs.iter().copied().map(rectangle).collect();
    let mut model = f.model.clone();
    for t in &f.tiers {
        if t.top > c.z {
            model.extend(t.model.clone());
        }
    }
    // Secciones independientes; la entrada se supone bruto de una capa de 1 mm.
    let stock = Bounds {
        min: [0., 0., -4.],
        max: [100., 66., c.z + if c.irregular { 2. } else { 1. }],
    };
    let heights = [c.z + 2., c.z + 1., c.z, c.z + 1.];
    let input = if c.irregular {
        MaterialInput::UpperHeightCells {
            cells: [2, 2],
            upper_z: &heights,
        }
    } else {
        MaterialInput::Original
    };
    let cancel = AtomicBool::new(false);
    let start = Instant::now();
    let mut g = LevelGeometry::from_stl(
        &stl,
        GeometryAffine {
            columns: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
            offset: [0.; 3],
        },
        LevelInputs {
            stock,
            operation: stock,
            workspace: WORK,
            obstacles: &obs,
            cutter: CutterGeometry::Flat {
                diameter_model: 2. * R,
            },
            allowance_mm: c.allowance,
            radial_reserve_mm: c.reserve,
            z_mm: c.z,
            material: input,
        },
        ContactEngineLimits {
            max_triangles: 100_000,
            max_accounted_bytes: 128 * 1024 * 1024,
            cache_bytes: 8 * 1024 * 1024,
        },
        &cancel,
    )?;
    let plan = g.plan_complemented_level(
        PassParameters {
            axis: c.axis,
            max_step_percent: c.step,
            boundary_resolution_mm: 0.05,
        },
        PassLimits {
            max_rows: 1000,
            max_queries: 2_000_000,
            max_edges: 100_000,
        },
        MaterialParameters {
            cell_mm: 0.25,
            load_sample_mm: 0.5,
            boundary_resolution_mm: 0.01,
        },
        MaterialLimits {
            max_cells: 200_000,
            max_cell_visits: 10_000_000,
            max_samples: 30_000,
            max_geometry_queries: 2_000_000,
            max_saved_segments: 200_000,
        },
        c.sense,
        PlanningLimits {
            max_intervals: 20_000,
            max_previews: 50_000,
        },
        TurnParameters {
            min_radius_mm: 0.5,
            chord_error_mm: 0.01,
            max_link_length_mm: 50.,
        },
        TurnLimits {
            max_points_per_link: 3000,
            max_geometry_queries: 5_000_000,
            max_previews: 50_000,
        },
        EntryParameters {
            prefer_lateral: true,
            max_lateral_mm: 18.,
            fallback: c.fallback,
            approach_z_mm: 10.,
            max_axial_mm: 1.,
            boundary_resolution_mm: 0.01,
        },
        EntryLimits {
            max_points_per_entry: 5000,
            max_geometry_queries: 5_000_000,
            max_candidates: 200_000,
        },
        ComplementParameters {
            contour: c.contour,
            contour_cell_mm: 0.5,
            recovery_step_percent: c.step / 2.,
            feed: FeedParameters::default(),
        },
        ComplementLimits {
            max_contour_layers: 20,
            max_grid_cells: 200_000,
            max_paths: 20_000,
            max_points_per_path: 20_000,
            max_previews: 30_000,
            max_residual_samples: 200_000,
            max_feed_samples: 200_000,
        },
        &cancel,
    )?;
    let elapsed = start.elapsed().as_secs_f64() * 1000.;
    let peak_mem = peak_mib();
    let audit_start = Instant::now();
    let mut a = audit(&plan, c, &model, &obs_polys);
    let (cov, residual) = coverage(&a, c, &model, &obs_polys);
    if cov["protected_samples_cut"].as_u64().unwrap_or(0) > 0 {
        a.error("Muestras independientes de material protegido barridas");
    }
    if cov["above_axial_samples_cut"].as_u64().unwrap_or(0) > 0 {
        a.error("Muestras independientes de material por encima del limite axial barridas");
    }
    let ms_audit = audit_start.elapsed().as_secs_f64() * 1000.;
    let r = &plan.residual;
    let counts = &plan.counts;
    let mut report = json!({"index":index,"fixture":&f.name,"fixture_angle":f.angle,"axis":format!("{:?}",c.axis),"sense":format!("{:?}",c.sense),"z":c.z,"fallback":format!("{:?}",c.fallback),"step_pct":c.step,"reserve_mm":c.reserve,"allowance_mm":c.allowance,"contour":c.contour,"time_ms":elapsed,"audit_time_ms":ms_audit,"peak_process_working_set_mib":peak_mem,"violations":&a.violations,"main_passes":plan.main.passes.len(),"deferred":plan.main.deferred.iter().map(|p|json!({"id":p.pass.id,"reverse":p.pass.reverse,"reason":format!("{:?}",p.reason)})).collect::<Vec<_>>(),"complements":plan.complementary.len(),"entry_count":a.entries,"stops_marked":a.stops,"peak_load_ratio":a.peak,"length_above_target_mm":a.above,"level_path_mm":a.level_length,"entry_path_mm":a.entry_length,"min_model_clearance_mm":a.min_clearance,"geometry_queries":plan.geometry_queries,"entry_candidates":plan.entry_candidates,"uncertified_leaves_main":plan.main.uncertified_intervals,"uncertified_leaves_recovery":plan.recovery_uncertified_intervals,"remaining_estimate_mm2":plan.remaining.estimate_mm2,"remaining_possible_mm2":plan.remaining.possible_mm2,"residual_internal":{"protected":r.protected_estimate_mm2,"reserve_band":r.reserve_band_estimate_mm2,"outside":r.outside_operation_estimate_mm2,"blocked":r.blocked_estimate_mm2,"unresolved":r.unresolved_estimate_mm2},"complement_counts":{"attempted":counts.attempted,"previews":counts.previews,"no_new_material":counts.no_new_material,"not_certified":counts.not_certified,"entry_not_found":counts.entry_not_found,"grid_cells":counts.grid_cells,"contour_layers":counts.contour_layers},"independent_sample":cov,"historical_reference_not_equivalent":&f.reference,"segments":&a.segments});
    report["entry_modes"] = json!(&a.entry_modes);
    report["lab_candidates_evaluated"] = json!(6);
    report["selected_lab_candidate"] = json!(plan.selected_lab_candidate);
    report["rounding_edits"] = json!(plan.rounding_edits);
    report["rounding_scale"] = json!(plan.rounding_scale);
    report["rounding_replay_queries"] = json!(plan.rounding_replay_queries);
    report["rounding_replay_previews"] = json!(plan.rounding_replay_previews);
    let feed = &plan.feed;
    report["feed"] = json!({
        "nominal_mm_min": feed.parameters.nominal_mm_min,
        "reduced_percent": feed.parameters.reduced_percent,
        "entry_mm_min": feed.parameters.entry_mm_min,
        "void_mm_min": feed.parameters.void_mm_min,
        "blocks": feed.blocks.len(), "sample_count": feed.sample_count,
        "length_mm": feed.length_mm, "reduced_length_mm": feed.reduced_length_mm,
        "level_minutes": feed.level_minutes, "replay_queries": feed.replay_queries,
    });
    report["feed_blocks"] = json!(
        feed.blocks
            .iter()
            .map(|b| json!({
                "entry_feed_mm_min": b.entry_feed_mm_min,
                "samples": b.samples.iter().map(|q| json!({
                    "points_mm": q.points_mm, "load_ratio": q.load_ratio,
                    "feed_mm_min": q.feed_mm_min, "reduced": q.reduced,
                })).collect::<Vec<_>>(),
            }))
            .collect::<Vec<_>>()
    );
    report["complement_counts"]["marginal_recovery"] = json!(counts.marginal_recovery);
    report["complement_counts"]["link_previews"] = json!(counts.link_previews);
    report["complement_counts"]["void_links"] = json!(counts.void_links);
    report["complement_counts"]["attack_links"] = json!(counts.attack_links);
    report["marginal_recovery_area_mm2"] = json!(0.25_f64 * 0.25);
    report["link_attack_area_limit_mm2"] = json!(2.0 * R * 0.25);
    report["marginal_filter_enabled"] = json!(true);
    report["marginal_filter_scope"] = json!(if c.contour {
        "before_link"
    } else {
        "independent_access_at_level"
    });
    report["complement_counts"]["stopped_links"] = json!(counts.stopped_links);
    report["max_xy_corner_deg"] = json!(a.max_corner_deg);
    report["xy_corners_over_10_deg"] = json!(a.corners_over_10);
    report["min_nominal_link_radius_mm"] = json!(a.min_link_radius);
    report["irregular_material"] = json!(c.irregular);
    report["parameters"] = json!({"diameter_mm":6.,"axial_limit_mm":1.,"material_cell_mm":0.25,"contour_cell_mm":0.5,"pass_boundary_mm":0.05,"material_boundary_mm":0.01,"load_sample_mm":0.5,"min_turn_radius_mm":0.5,"chord_error_mm":0.01,"max_link_mm":50.,"recovery_step_pct":c.step/2.});
    let mut summary = report.clone();
    summary.as_object_mut().unwrap().remove("segments");
    summary.as_object_mut().unwrap().remove("feed_blocks");
    let mut html = format!(
        "<section><h2>{:02} · {} · {:?} · Z {}</h2><p>{:?} | paso {}% | reserva {} | sobrematerial {} | contorno {}</p>",
        index,
        escape(&f.name),
        c.axis,
        c.z,
        c.fallback,
        c.step,
        c.reserve,
        c.allowance,
        c.contour
    );
    html.push_str(&svg(&a, &residual, &model, &obs_polys));
    let _ = write!(
        html,
        "<details><summary>Metricas y auditoria</summary><pre>{}</pre></details></section>",
        escape(&serde_json::to_string_pretty(&summary).unwrap())
    );
    fs::write(
        dir.join(format!("case-{index:02}.json")),
        serde_json::to_string_pretty(&report).unwrap(),
    )
    .map_err(|e| e.to_string())?;
    Ok((summary, html))
}
#[test]
fn rough_z_lab_independent_geometry() {
    let p = vec![
        vec![[0., 0.], [10., 0.], [10., 10.], [0., 10.], [0., 0.]],
        vec![[3., 3.], [7., 3.], [7., 7.], [3., 7.], [3., 3.]],
    ];
    assert!(inside([1., 1.], &p));
    assert!(!inside([5., 5.], &p));
    assert_eq!(clearance([5., 5.], [5., 5.], &[p.clone()]), 2.);
    assert_eq!(clearance([-1., 5.], [11., 5.], &[p.clone()]), 0.);
    let mut tris = Vec::new();
    prism(&p, 0., -4., &mut tris);
    let area: f64 = tris
        .iter()
        .filter(|t| t.iter().all(|v| v[2] == 0.))
        .map(|t| cross(sub(xy(t[1]), xy(t[0])), sub(xy(t[2]), xy(t[0]))).abs() * 0.5)
        .sum();
    assert!((area - 84.).abs() < 1e-10);
    assert_eq!(fixtures().len(), 11);
}
#[test]
#[ignore = "Banco integral: genera resultados diagnosticos en target/rough_z_validation"]
fn rough_z_lab_integral() {
    let fixtures = fixtures();
    assert_eq!(fixtures.len(), 11);
    let mut cases = Vec::new();
    for (i, f) in fixtures.iter().enumerate() {
        cases.push(Case {
            fixture: i,
            axis: PassAxis::X,
            sense: PassSense::Bidirectional,
            z: -1.,
            fallback: if f.fallback == "vertical" {
                EntryFallback::Vertical
            } else {
                EntryFallback::None
            },
            reserve: 0.,
            contour: true,
            step: 40.,
            allowance: 0.,
            irregular: false,
        });
    }
    let base = cases[7];
    for fallback in [
        EntryFallback::Vertical,
        EntryFallback::Ramp {
            length_mm: 8.,
            max_drop_per_pass_mm: 0.5,
        },
        EntryFallback::Helix {
            radius_mm: 2.,
            max_drop_per_turn_mm: 0.5,
            chord_error_mm: 0.01,
        },
    ] {
        cases.push(Case { fallback, ..base });
    }
    cases.push(Case {
        axis: PassAxis::Y,
        ..cases[6]
    });
    cases.push(Case {
        axis: PassAxis::Y,
        sense: PassSense::Unidirectional,
        ..cases[8]
    });
    cases.push(Case {
        z: -2.,
        ..cases[10]
    });
    cases.push(Case {
        reserve: 1.,
        allowance: 0.5,
        contour: false,
        ..cases[0]
    });
    cases.push(Case {
        reserve: 1.,
        allowance: 0.5,
        contour: true,
        ..cases[0]
    });
    cases.push(Case {
        irregular: true,
        z: -2.,
        ..cases[8]
    });
    let dir = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("target/rough_z_validation")
        .join(uuid::Uuid::new_v4().to_string());
    fs::create_dir_all(&dir).unwrap();
    let mut html = String::from(
        "<!doctype html><meta charset='utf-8'><title>LaguCAM — validacion Z</title><style>body{font:15px system-ui;margin:24px;color:#16212f;background:#f8fafc}section{margin:24px 0;padding:16px;border:1px solid #d5dce3;background:white}pre{white-space:pre-wrap}svg{display:block}</style><h1>Banco integral de un nivel Z</h1><p>Verde: pasadas; azul: enlaces principales; turquesa: enlace complementario en vacio nominal certificado; amarillo oscuro: ataque complementario (corte); naranja: entradas; violeta: recuperacion; negro: contorno; ocre: residual muestreado. Cuadrados en los extremos de enlace: paradas explicitas de recuperacion sin contorno. Los candidatos marginales omitidos conservan su residual. No se dibujan traslados entre cadenas. Cobertura sobre area nominal fuera de modelo y montaje, no sobre dominio accesible certificado. La cobertura axial adicional excluye solo muestras por encima del limite axial; no prueba accesibilidad ni elimina ese material del residual nominal. Caso 07 adaptado de 30 grados a X/Y. Terraza: secciones independientes. Memoria: pico acumulado del proceso. Sin umbral de cobertura aprobado.</p>",
    );
    println!("RESULTADOS: {}", dir.display());
    let mut summaries = Vec::new();
    let mut failures = 0;
    let filter = std::env::var("LAGUCAM_ROUGH_Z_CASE")
        .ok()
        .map(|s| s.parse::<usize>().expect("Caso numerico"));
    if let Some(n) = filter {
        assert!((1..=cases.len()).contains(&n));
    }
    for (i, c) in cases.into_iter().enumerate() {
        if filter.is_some_and(|n| n != i + 1) {
            continue;
        }
        let f = &fixtures[c.fixture];
        println!(
            "Caso {:02}: {} {:?} Z={} {:?}",
            i + 1,
            f.name,
            c.axis,
            c.z,
            c.fallback
        );
        let result =
            std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| run(f, c, &dir, i + 1)))
                .unwrap_or_else(|p| {
                    Err(format!(
                        "Panic: {}",
                        p.downcast_ref::<String>()
                            .map(String::as_str)
                            .or_else(|| p.downcast_ref::<&str>().copied())
                            .unwrap_or("sin detalle")
                    ))
                });
        match result {
            Ok((s, h)) => {
                let n = s["violations"].as_array().unwrap().len();
                if n > 0 {
                    failures += 1;
                }
                println!(
                    "  auditoria={} cobertura={} ms={}",
                    n, s["independent_sample"]["coverage_pct"], s["time_ms"]
                );
                summaries.push(s);
                html.push_str(&h);
            }
            Err(e) => {
                failures += 1;
                println!("  ERROR: {e}");
                summaries.push(json!({"index":i+1,"fixture":&f.name,"axis":format!("{:?}",c.axis),"z":c.z,"fallback":format!("{:?}",c.fallback),"error":e}));
                let _ = write!(
                    html,
                    "<section><h2>{:02} · {}</h2><p>ERROR: {}</p></section>",
                    i + 1,
                    escape(&f.name),
                    escape(&e)
                );
            }
        }
        // Persistir progreso tambien ante errores posteriores.
        fs::write(
            dir.join("summary.json"),
            serde_json::to_string_pretty(&summaries).unwrap(),
        )
        .unwrap();
        fs::write(dir.join("report.html"), &html).unwrap();
    }
    println!("RESULTADOS: {}", dir.display());
    assert_eq!(
        failures, 0,
        "Casos con error o infracciones: {failures}; revisar informe, no cerrar fase 2"
    );
}
