//! Contornos conservadores y recuperacion de residual de un solo nivel.
//! Las cadenas tienen acceso local independiente; no son un programa XYZ.

use super::check_cancel;
use super::entries::{
    AccessiblePlan, Budget, Context, Domain, EntryLimits, EntryParameters, EntryPath, Settings,
    certify, choose_entry, query_cell, replay,
};
use super::material::{
    LevelMaterial, MaterialAreas, MaterialLimits, MaterialParameters, PathStart, ResidualBreakdown,
    SweepReport,
};
use super::passes::{PassGraph, PassLimits, PassParameters, scan_bounds};
use super::planning::{PassMetrics, PassSense, PlanningLimits, metrics};
use super::turns::{TurnLimits, TurnParameters};
use super::{CenterClass, LevelGeometry, Rect};
use std::sync::atomic::AtomicBool;

type XY = [f64; 2];
type Vertex = [usize; 2];

#[derive(Clone, Copy, Debug)]
pub struct ComplementParameters {
    /// Contorno opcional: solo esta etapa puede eliminar reserva radial.
    pub contour: bool,
    /// Resolucion maxima de las celdas del dominio de centros.
    pub contour_cell_mm: f64,
    /// Reticula secundaria en la misma direccion; no exceder paso principal.
    pub recovery_step_percent: f64,
}
#[derive(Clone, Copy, Debug)]
pub struct ComplementLimits {
    pub max_contour_layers: usize,
    /// Total de celdas examinadas en todos los offsets de contorno.
    pub max_grid_cells: usize,
    pub max_paths: usize,
    pub max_points_per_path: usize,
    pub max_previews: usize,
    /// Muestras de material restantes a clasificar; hasta dos contactos por muestra.
    pub max_residual_samples: usize,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ComplementKind {
    Recovery,
    Contour { radial_reserve_mm: f64 },
}
#[derive(Debug, PartialEq)]
pub struct ComplementPath {
    pub kind: ComplementKind,
    pub points: Vec<XY>,
    pub entry: EntryPath,
    /// Indices del poligono XY. No redondear esquinas sin revalidar.
    pub stop_at: Vec<usize>,
    pub metrics: PassMetrics,
}
#[derive(Default, Debug, PartialEq)]
pub struct ComplementCounts {
    pub attempted: usize,
    pub previews: usize,
    pub no_new_material: usize,
    pub not_certified: usize,
    pub entry_not_found: usize,
    pub grid_cells: usize,
    pub contour_layers: usize,
}
#[derive(Debug, PartialEq)]
pub struct ComplementedLevel {
    pub main: AccessiblePlan,
    pub complementary: Vec<ComplementPath>,
    pub after_recovery: MaterialAreas,
    pub remaining: MaterialAreas,
    pub residual: ResidualBreakdown,
    pub counts: ComplementCounts,
    /// Totales de acceso principal y complementario, no los del plan hipotetico.
    pub geometry_queries: usize,
    pub entry_candidates: usize,
    pub contour_enabled: bool,
    pub recovery_uncertified_intervals: usize,
}

fn push<T>(v: &mut Vec<T>, x: T) -> Result<(), String> {
    v.try_reserve(1)
        .map_err(|_| "Memoria insuficiente para complemento Z".to_string())?;
    v.push(x);
    Ok(())
}
fn filled<T: Clone>(n: usize, value: T) -> Result<Vec<T>, String> {
    let mut v = Vec::new();
    v.try_reserve_exact(n)
        .map_err(|_| "Memoria insuficiente para reticula de contornos")?;
    v.resize(n, value);
    Ok(v)
}
fn positive(x: f64) -> bool {
    x.is_finite() && x > 0.0
}
fn count(x: f64, cap: usize) -> Result<usize, String> {
    if !x.is_finite() || x < 1.0 || x >= usize::MAX as f64 || x > cap as f64 {
        return Err("Presupuesto de discretizacion complementaria agotado".into());
    }
    Ok(x as usize)
}
fn validate(p: ComplementParameters, l: ComplementLimits, max_step: f64) -> Result<(), String> {
    if !positive(max_step)
        || max_step > 100.0
        || !positive(p.recovery_step_percent)
        || p.recovery_step_percent > max_step
        || (p.contour && !positive(p.contour_cell_mm))
        || l.max_paths == 0
        || l.max_points_per_path < 2
        || l.max_previews == 0
        || l.max_residual_samples == 0
        || (p.contour && (l.max_grid_cells == 0 || l.max_contour_layers == 0))
    {
        return Err("Parametros o presupuesto de complemento invalidos".into());
    }
    Ok(())
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum CellState {
    Free,
    Boundary,
    Other,
}
struct Lattice {
    edges: [Vec<f64>; 2],
    dims: [usize; 2],
    cells: Vec<CellState>,
}
fn axis(lo: f64, hi: f64, n: usize, cancel: &AtomicBool) -> Result<Vec<f64>, String> {
    let mut out = Vec::new();
    out.try_reserve_exact(n.checked_add(1).ok_or("Eje de contorno fuera de rango")?)
        .map_err(|_| "Memoria insuficiente para eje de contorno")?;
    for i in 0..=n {
        check_cancel(cancel)?;
        let x = if i == n {
            hi
        } else {
            lo + (hi - lo) * (i as f64 / n as f64)
        };
        if !x.is_finite() || out.last().is_some_and(|&p| p >= x) {
            return Err("Reticula de contorno no representable".into());
        }
        out.push(x);
    }
    Ok(out)
}
impl Lattice {
    fn new(bounds: Rect, step: f64, cap: usize, cancel: &AtomicBool) -> Result<Self, String> {
        if !positive(step)
            || !(0..2).all(|i| {
                bounds.min[i].is_finite()
                    && bounds.max[i].is_finite()
                    && bounds.min[i] < bounds.max[i]
            })
        {
            return Err("Reticula de contorno invalida".into());
        }
        let dims = [
            count(
                ((bounds.max[0] - bounds.min[0]) / step).ceil().max(1.0),
                cap,
            )?,
            count(
                ((bounds.max[1] - bounds.min[1]) / step).ceil().max(1.0),
                cap,
            )?,
        ];
        let n = dims[0]
            .checked_mul(dims[1])
            .ok_or("Reticula de contorno fuera de rango")?;
        if n > cap {
            return Err("Presupuesto total de celdas de contorno agotado".into());
        }
        Ok(Self {
            edges: [
                axis(bounds.min[0], bounds.max[0], dims[0], cancel)?,
                axis(bounds.min[1], bounds.max[1], dims[1], cancel)?,
            ],
            dims,
            cells: filled(n, CellState::Other)?,
        })
    }
    fn at(&self, x: usize, y: usize) -> CellState {
        self.cells[y * self.dims[0] + x]
    }
    fn point(&self, v: Vertex) -> XY {
        [self.edges[0][v[0]], self.edges[1][v[1]]]
    }
    fn classify(
        &mut self,
        domain: &mut LevelMaterial<'_, '_>,
        s: Settings,
        budget: &mut Budget,
        cancel: &AtomicBool,
    ) -> Result<(), String> {
        for y in 0..self.dims[1] {
            for x in 0..self.dims[0] {
                // Certificar las cuatro esquinas con la envolvente de celda existente.
                let (class, axial) = query_cell(
                    domain,
                    self.point([x, y]),
                    self.point([x + 1, y + 1]),
                    s,
                    budget,
                    cancel,
                )?;
                self.cells[y * self.dims[0] + x] = match (class, axial) {
                    (CenterClass::PossibleCut | CenterClass::Transit, true) => CellState::Free,
                    (CenterClass::ProtectedModel | CenterClass::Obstacle, _) => CellState::Boundary,
                    _ => CellState::Other,
                };
            }
        }
        Ok(())
    }
}
#[derive(Clone, Copy)]
struct Edge {
    from: Vertex,
    to: Vertex,
    used: bool,
}
#[derive(Clone, Copy, Default)]
struct Incidence {
    incoming: usize,
    outgoing: usize,
    first: usize,
}
fn vertex_id(v: Vertex, stride: usize) -> usize {
    v[1] * stride + v[0]
}
fn emit(
    edges: &mut Vec<Edge>,
    incidence: &mut [Incidence],
    stride: usize,
    a: Vertex,
    b: Vertex,
) -> Result<(), String> {
    let i = vertex_id(a, stride);
    let j = vertex_id(b, stride);
    if incidence[i].outgoing == 0 {
        incidence[i].first = edges.len();
    }
    incidence[i].outgoing += 1;
    incidence[j].incoming += 1;
    push(
        edges,
        Edge {
            from: a,
            to: b,
            used: false,
        },
    )
}
fn same_direction(a: Vertex, b: Vertex, c: Vertex) -> bool {
    (0..2).any(|axis| {
        a[1 - axis] == b[1 - axis]
            && b[1 - axis] == c[1 - axis]
            && ((a[axis] < b[axis] && b[axis] < c[axis])
                || (a[axis] > b[axis] && b[axis] > c[axis]))
    })
}
fn trace_chain(
    edges: &mut [Edge],
    incidence: &[Incidence],
    stride: usize,
    start: usize,
    cap: usize,
    cancel: &AtomicBool,
) -> Result<Vec<Vertex>, String> {
    let mut path = Vec::new();
    push(&mut path, edges[start].from)?;
    let mut edge = start;
    loop {
        check_cancel(cancel)?;
        if edges[edge].used {
            return Err("Arista de contorno repetida".into());
        }
        edges[edge].used = true;
        let v = edges[edge].to;
        let n = path.len();
        if n >= 2 && same_direction(path[n - 2], path[n - 1], v) {
            path[n - 1] = v;
        } else {
            if n >= cap {
                return Err("Presupuesto de puntos de contorno agotado".into());
            }
            push(&mut path, v)?;
        }
        let inc = incidence[vertex_id(v, stride)];
        if inc.incoming != 1 || inc.outgoing != 1 || edges[inc.first].used {
            break;
        }
        edge = inc.first;
    }
    Ok(path)
}
// Frontera entre celdas certificadas y celdas rechazadas por modelo o montaje.
// No unir esquinas ambiguas ni bordes de bruto o espacio de trabajo.
fn trace(
    lattice: &Lattice,
    path_cap: usize,
    point_cap: usize,
    cancel: &AtomicBool,
) -> Result<Vec<Vec<XY>>, String> {
    let [nx, ny] = lattice.dims;
    let stride = nx.checked_add(1).ok_or("Vertices fuera de rango")?;
    let size = stride
        .checked_mul(ny.checked_add(1).ok_or("Vertices fuera de rango")?)
        .ok_or("Vertices fuera de rango")?;
    let mut incidence = filled(size, Incidence::default())?;
    let mut edges = Vec::new();
    for y in 0..ny {
        for x in 0..nx {
            check_cancel(cancel)?;
            if lattice.at(x, y) != CellState::Free {
                continue;
            }
            for (adjacent, a, b) in [
                (
                    y > 0 && lattice.at(x, y.saturating_sub(1)) == CellState::Boundary,
                    [x, y],
                    [x + 1, y],
                ),
                (
                    x + 1 < nx && lattice.at(x + 1, y) == CellState::Boundary,
                    [x + 1, y],
                    [x + 1, y + 1],
                ),
                (
                    y + 1 < ny && lattice.at(x, y + 1) == CellState::Boundary,
                    [x + 1, y + 1],
                    [x, y + 1],
                ),
                (
                    x > 0 && lattice.at(x.saturating_sub(1), y) == CellState::Boundary,
                    [x, y + 1],
                    [x, y],
                ),
            ] {
                if adjacent {
                    emit(&mut edges, &mut incidence, stride, a, b)?;
                }
            }
        }
    }
    let mut paths = Vec::new();
    // Primero caminos abiertos o ramificados, luego ciclos aislados.
    for open in [true, false] {
        for i in 0..edges.len() {
            check_cancel(cancel)?;
            if edges[i].used {
                continue;
            }
            let inc = incidence[vertex_id(edges[i].from, stride)];
            if open && inc.incoming == 1 && inc.outgoing == 1 {
                continue;
            }
            if paths.len() >= path_cap {
                return Err("Presupuesto de caminos de contorno agotado".into());
            }
            let vertices = trace_chain(&mut edges, &incidence, stride, i, point_cap, cancel)?;
            let mut points = Vec::new();
            points
                .try_reserve_exact(vertices.len())
                .map_err(|_| "Memoria insuficiente para camino de contorno")?;
            for v in vertices {
                check_cancel(cancel)?;
                points.push(lattice.point(v));
            }
            push(&mut paths, points)?;
        }
    }
    Ok(paths)
}

trait ComplementDomain: Domain {
    fn preview(&mut self, p: &[XY], cancel: &AtomicBool) -> Result<SweepReport, String>;
}
impl ComplementDomain for LevelMaterial<'_, '_> {
    fn preview(&mut self, p: &[XY], cancel: &AtomicBool) -> Result<SweepReport, String> {
        self.preview_path(p, PathStart::AssumeEntry, cancel)
    }
}
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Outcome {
    Executed,
    NoMaterial,
    NotCertified,
    NoEntry,
}
struct Rounded {
    points: Vec<XY>,
    stop_at: Vec<usize>,
}
fn length(a: XY, b: XY) -> f64 {
    (b[0] - a[0]).hypot(b[1] - a[1])
}
fn unit(a: XY, b: XY) -> XY {
    let d = length(a, b);
    [(b[0] - a[0]) / d, (b[1] - a[1]) / d]
}
fn rounded_corner(
    a: XY,
    b: XY,
    c: XY,
    turn: TurnParameters,
    cap: usize,
    cancel: &AtomicBool,
) -> Result<Option<Vec<XY>>, String> {
    let r = turn.min_radius_mm;
    let l0 = length(a, b);
    let l1 = length(b, c);
    let u = unit(a, b);
    let v = unit(b, c);
    let cross = u[0] * v[1] - u[1] * v[0];
    let guard = 1e-6_f64.max(
        256.0
            * f64::EPSILON
            * a.into_iter()
                .chain(b)
                .chain(c)
                .map(f64::abs)
                .fold(1.0, f64::max),
    );
    // La reticula da giros axiales de 90 grados. No acortar mas del 40 %
    // de cada segmento, para que los dos redondeos de una arista no se solapen.
    if !positive(r)
        || !positive(turn.chord_error_mm)
        || !l0.is_finite()
        || !l1.is_finite()
        || cross.abs() != 1.0
        || r <= 16.0 * guard
        || r > 0.4 * l0.min(l1)
    {
        return Ok(None);
    }
    let start = [b[0] - r * u[0], b[1] - r * u[1]];
    let end = [b[0] + r * v[0], b[1] + r * v[1]];
    let center = [start[0] + r * v[0], start[1] + r * v[1]];
    let angle = (4.0 * (turn.chord_error_mm / r * 0.5).min(1.0).sqrt().asin())
        .min(std::f64::consts::PI / 18.0);
    let n = (std::f64::consts::FRAC_PI_2 / angle).ceil();
    if !n.is_finite() || n < 1.0 || n >= usize::MAX as f64 || n > cap.saturating_sub(1) as f64 {
        return Ok(None);
    }
    let n = n as usize;
    let start_angle = (start[1] - center[1]).atan2(start[0] - center[0]);
    let mut points = Vec::new();
    push(&mut points, start)?;
    for i in 1..=n {
        check_cancel(cancel)?;
        let t = start_angle + cross * std::f64::consts::FRAC_PI_2 * (i as f64 / n as f64);
        let p = if i == n {
            end
        } else {
            [center[0] + r * t.cos(), center[1] + r * t.sin()]
        };
        if !p.into_iter().all(f64::is_finite) || length(*points.last().unwrap(), p) <= 2.0 * guard {
            return Ok(None);
        }
        push(&mut points, p)?;
    }
    Ok(Some(points))
}
fn smooth(
    path: &[XY],
    turn: TurnParameters,
    cap: usize,
    domain: &mut impl Domain,
    s: Settings,
    budget: &mut Budget,
    cancel: &AtomicBool,
) -> Result<Option<Rounded>, String> {
    let mut out = Rounded {
        points: Vec::new(),
        stop_at: Vec::new(),
    };
    push(&mut out.points, path[0])?;
    let mut changed = false;
    for triple in path.windows(3) {
        check_cancel(cancel)?;
        if let Some(arc) = rounded_corner(triple[0], triple[1], triple[2], turn, cap, cancel)? {
            let mut ok = true;
            for seg in arc.windows(2) {
                if !certify(domain, seg[0], seg[1], s, budget, cancel)? {
                    ok = false;
                    break;
                }
            }
            if ok {
                if arc.len() > cap.saturating_sub(out.points.len()) {
                    return Ok(None);
                }
                for q in arc {
                    push(&mut out.points, q)?;
                }
                changed = true;
                continue;
            }
        }
        if out.points.len() >= cap {
            return Ok(None);
        }
        push(&mut out.points, triple[1])?;
        push(&mut out.stop_at, out.points.len() - 1)?;
    }
    if !changed || out.points.len() >= cap {
        return Ok(None);
    }
    push(&mut out.points, *path.last().unwrap())?;
    push(&mut out.stop_at, out.points.len() - 1)?;
    Ok(Some(out))
}
fn path_certified(
    domain: &mut impl Domain,
    path: &[XY],
    s: Settings,
    budget: &mut Budget,
    cancel: &AtomicBool,
) -> Result<bool, String> {
    for pair in path.windows(2) {
        if pair[0] == pair[1] || !certify(domain, pair[0], pair[1], s, budget, cancel)? {
            return Ok(false);
        }
    }
    Ok(true)
}
fn preview(
    domain: &mut impl ComplementDomain,
    path: &[XY],
    limits: ComplementLimits,
    counts: &mut ComplementCounts,
    cancel: &AtomicBool,
) -> Result<SweepReport, String> {
    if counts.previews >= limits.max_previews {
        return Err("Presupuesto de evaluaciones de residual agotado".into());
    }
    counts.previews += 1;
    domain.preview(path, cancel)
}

fn evaluate_path(
    domain: &mut impl ComplementDomain,
    path: &[XY],
    kind: ComplementKind,
    rounding: Option<TurnParameters>,
    s: Settings,
    target: f64,
    limits: ComplementLimits,
    budget: &mut Budget,
    counts: &mut ComplementCounts,
    result: &mut Vec<ComplementPath>,
    cancel: &AtomicBool,
) -> Result<Outcome, String> {
    check_cancel(cancel)?;
    if path.len() < 2
        || path.len() > limits.max_points_per_path
        || counts.attempted >= limits.max_paths
    {
        return Err("Presupuesto de caminos complementarios agotado".into());
    }
    counts.attempted += 1;
    if !path_certified(domain, path, s, budget, cancel)? {
        counts.not_certified += 1;
        return Ok(Outcome::NotCertified);
    }
    let before = domain.areas();
    let estimate = preview(domain, path, limits, counts, cancel)?;
    if estimate.removed_estimate_mm2 <= 0.0
        && estimate.remaining_possible_mm2 >= before.possible_mm2
    {
        counts.no_new_material += 1;
        return Ok(Outcome::NoMaterial);
    }
    // Redondear solo cuando el recorrido real alternativo tambien se
    // certifica y no empeora las estimaciones de retirada, residual o carga.
    // Comparar areas no demuestra igualdad de conjuntos de material.
    let mut selected = None;
    if let Some(turn) = rounding {
        if let Some(candidate) = smooth(
            path,
            turn,
            limits.max_points_per_path,
            domain,
            s,
            budget,
            cancel,
        )? {
            if path_certified(domain, &candidate.points, s, budget, cancel)? {
                let other = preview(domain, &candidate.points, limits, counts, cancel)?;
                let m = metrics(&estimate, target, cancel)?;
                let n = metrics(&other, target, cancel)?;
                if other.removed_estimate_mm2 >= estimate.removed_estimate_mm2
                    && other.remaining_possible_mm2 <= estimate.remaining_possible_mm2
                    && n.above_target_mm <= m.above_target_mm
                    && n.peak_load_ratio <= m.peak_load_ratio
                {
                    selected = Some(candidate);
                }
            }
        }
    }
    let path = selected.as_ref().map_or(path, |p| p.points.as_slice());
    // La evaluacion anterior no modifica material ni acredita entrada.
    let Some(entry) = choose_entry([path[0], path[1]], domain, s, budget, cancel)? else {
        counts.entry_not_found += 1;
        return Ok(Outcome::NoEntry);
    };
    let mut actual = Vec::new();
    for &p in &entry.points[entry.level_start..] {
        push(&mut actual, [p[0], p[1]])?;
    }
    if actual.last() != Some(&path[0]) {
        return Err("Entrada complementaria discontinua".into());
    }
    for &p in &path[1..] {
        push(&mut actual, p)?;
    }
    let report = domain.commit(&actual, PathStart::AssumeEntry, cancel)?;
    let mut points = Vec::new();
    points
        .try_reserve_exact(path.len())
        .map_err(|_| "Memoria insuficiente para complemento")?;
    points.extend_from_slice(path);
    let stop_at = if let Some(p) = selected {
        p.stop_at
    } else {
        let mut stops = Vec::new();
        stops
            .try_reserve_exact(points.len() - 1)
            .map_err(|_| "Memoria insuficiente para paradas")?;
        stops.extend(1..points.len());
        stops
    };
    push(
        result,
        ComplementPath {
            kind,
            points,
            entry,
            stop_at,
            metrics: metrics(&report, target, cancel)?,
        },
    )?;
    Ok(Outcome::Executed)
}
fn recover(
    graph: &PassGraph,
    sense: PassSense,
    domain: &mut impl ComplementDomain,
    s: Settings,
    target: f64,
    limits: ComplementLimits,
    budget: &mut Budget,
    counts: &mut ComplementCounts,
    result: &mut Vec<ComplementPath>,
    cancel: &AtomicBool,
) -> Result<(), String> {
    for row in &graph.rows {
        for interval in &row.intervals {
            check_cancel(cancel)?;
            if !interval.possible_cut {
                continue;
            }
            let [lo, hi] = interval.along_mm;
            let path = [
                graph.axis.point(lo, row.across_mm),
                graph.axis.point(hi, row.across_mm),
            ];
            let outcome = evaluate_path(
                domain,
                &path,
                ComplementKind::Recovery,
                None,
                s,
                target,
                limits,
                budget,
                counts,
                result,
                cancel,
            )?;
            if outcome == Outcome::NoEntry && sense == PassSense::Bidirectional {
                evaluate_path(
                    domain,
                    &[path[1], path[0]],
                    ComplementKind::Recovery,
                    None,
                    s,
                    target,
                    limits,
                    budget,
                    counts,
                    result,
                    cancel,
                )?;
            }
        }
    }
    Ok(())
}
fn reserves(reserve: f64, pitch: f64, cap: usize, cancel: &AtomicBool) -> Result<Vec<f64>, String> {
    if !reserve.is_finite() || reserve < 0.0 || !positive(pitch) {
        return Err("Reserva de contorno invalida".into());
    }
    let n = count((reserve / pitch).ceil().max(1.0), cap)?;
    let mut out = Vec::new();
    let mut last = reserve;
    for i in 1..=n {
        check_cancel(cancel)?;
        let r = if i == n {
            0.0
        } else {
            reserve * (1.0 - i as f64 / n as f64)
        };
        if r < 0.0 || (reserve > 0.0 && r >= last) || last - r > pitch.next_up() {
            return Err("Offsets complementarios no representables".into());
        }
        push(&mut out, r)?;
        last = r;
    }
    Ok(out)
}
fn contour_layer(
    domain: &mut LevelMaterial<'_, '_>,
    bounds: Rect,
    reserve: f64,
    params: ComplementParameters,
    limits: ComplementLimits,
    turn: TurnParameters,
    s: Settings,
    target: f64,
    budget: &mut Budget,
    counts: &mut ComplementCounts,
    result: &mut Vec<ComplementPath>,
    cancel: &AtomicBool,
) -> Result<(), String> {
    let mut lattice = Lattice::new(
        bounds,
        params.contour_cell_mm,
        limits.max_grid_cells - counts.grid_cells,
        cancel,
    )?;
    counts.grid_cells += lattice.cells.len();
    lattice.classify(domain, s, budget, cancel)?;
    let paths = trace(
        &lattice,
        limits.max_paths - counts.attempted,
        limits.max_points_per_path,
        cancel,
    )?;
    counts.contour_layers += 1;
    for mut path in paths {
        let kind = ComplementKind::Contour {
            radial_reserve_mm: reserve,
        };
        let outcome = evaluate_path(
            domain,
            &path,
            kind,
            Some(turn),
            s,
            target,
            limits,
            budget,
            counts,
            result,
            cancel,
        )?;
        if outcome == Outcome::NoEntry {
            path.reverse();
            evaluate_path(
                domain,
                &path,
                kind,
                Some(turn),
                s,
                target,
                limits,
                budget,
                counts,
                result,
                cancel,
            )?;
        }
    }
    Ok(())
}

impl LevelGeometry<'_> {
    /// Nivel con pasadas principales, recuperacion y contornos opcionales.
    /// El estado de material es privado y se descarta entero si hay error.
    /// No acredita traslados entre cadenas ni cobertura exhaustiva.
    pub fn plan_complemented_level(
        &mut self,
        pass_params: PassParameters,
        pass_limits: PassLimits,
        material_params: MaterialParameters,
        material_limits: MaterialLimits,
        sense: PassSense,
        planning_limits: PlanningLimits,
        turn_params: TurnParameters,
        turn_limits: TurnLimits,
        entry_params: EntryParameters,
        entry_limits: EntryLimits,
        params: ComplementParameters,
        limits: ComplementLimits,
        cancel: &AtomicBool,
    ) -> Result<ComplementedLevel, String> {
        validate(params, limits, pass_params.max_step_percent)?;
        if !positive(entry_params.boundary_resolution_mm)
            || !positive(material_params.boundary_resolution_mm)
        {
            return Err("Resolucion de frontera invalida".into());
        }
        let (z, top, radius) = self.access_context(cancel)?;
        let reserve = self.level.inputs.radial_reserve_mm;
        let bounds = scan_bounds(&self.level)?;
        let offsets = if params.contour {
            reserves(
                reserve,
                2.0 * radius * pass_params.max_step_percent / 100.0,
                limits.max_contour_layers,
                cancel,
            )?
        } else {
            Vec::new()
        };
        // Alinear la resolucion de rechazo de acceso con la del motor de barrido.
        let s = Settings::new(
            Context { z, top, radius },
            EntryParameters {
                boundary_resolution_mm: entry_params
                    .boundary_resolution_mm
                    .max(material_params.boundary_resolution_mm),
                ..entry_params
            },
            entry_limits,
        )?;
        let target = pass_params.max_step_percent / 100.0;
        let plan = self.plan_linked_passes(
            pass_params,
            pass_limits,
            material_params,
            material_limits,
            sense,
            planning_limits,
            turn_params,
            turn_limits,
            cancel,
        )?;
        let recovery = self.build_pass_graph(
            PassParameters {
                max_step_percent: params.recovery_step_percent,
                ..pass_params
            },
            pass_limits,
            cancel,
        )?;
        let mut recovery_uncertified_intervals = 0_usize;
        for row in &recovery.rows {
            check_cancel(cancel)?;
            recovery_uncertified_intervals = recovery_uncertified_intervals
                .checked_add(row.uncertified.len())
                .ok_or("Contador de residual fuera de rango")?;
        }
        let mut domain = self.level_material(material_params, material_limits, cancel)?;
        let main = replay(plan, &mut domain, s, target, cancel)?;
        let mut budget = Budget {
            queries: main.geometry_queries,
            candidates: main.entry_candidates,
        };
        let mut counts = ComplementCounts::default();
        let mut complementary = Vec::new();
        recover(
            &recovery,
            sense,
            &mut domain,
            s,
            target,
            limits,
            &mut budget,
            &mut counts,
            &mut complementary,
            cancel,
        )?;
        let after_recovery = domain.areas();
        if let Some(bounds) = bounds {
            for offset in offsets {
                check_cancel(cancel)?;
                domain.with_radial_reserve(offset, |m| {
                    contour_layer(
                        m,
                        bounds,
                        offset,
                        params,
                        limits,
                        turn_params,
                        s,
                        target,
                        &mut budget,
                        &mut counts,
                        &mut complementary,
                        cancel,
                    )
                })?;
            }
        }
        let remaining = domain.areas();
        let residual = domain.residual_breakdown(limits.max_residual_samples, cancel)?;
        check_cancel(cancel)?;
        Ok(ComplementedLevel {
            main,
            complementary,
            after_recovery,
            remaining,
            residual,
            counts,
            geometry_queries: budget.queries,
            entry_candidates: budget.candidates,
            contour_enabled: params.contour,
            recovery_uncertified_intervals,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::super::entries::{EntryFallback, EntryKind};
    use super::super::material::LoadSample;
    use super::super::passes::{PassAxis, PassInterval, PassRow};
    use super::*;
    use std::sync::atomic::Ordering;
    fn lattice(dims: [usize; 2], cells: Vec<CellState>) -> Lattice {
        Lattice {
            edges: std::array::from_fn(|i| (0..=dims[i]).map(|x| x as f64).collect()),
            dims,
            cells,
        }
    }
    fn limits() -> ComplementLimits {
        ComplementLimits {
            max_contour_layers: 20,
            max_grid_cells: 100_000,
            max_paths: 2000,
            max_points_per_path: 2000,
            max_previews: 2000,
            max_residual_samples: 100_000,
        }
    }
    fn settings() -> Settings {
        Settings::new(
            Context {
                z: 4.0,
                top: 10.0,
                radius: 1.0,
            },
            EntryParameters {
                prefer_lateral: false,
                max_lateral_mm: 5.0,
                fallback: EntryFallback::Vertical,
                approach_z_mm: 12.0,
                max_axial_mm: 6.0,
                boundary_resolution_mm: 0.025,
            },
            EntryLimits {
                max_points_per_entry: 2000,
                max_geometry_queries: 100_000,
                max_candidates: 2000,
            },
        )
        .unwrap()
    }
    #[test]
    fn rough_z_contours_island_closed_loop_and_no_spurious_external_boundary() {
        let c = AtomicBool::new(false);
        let mut grid = lattice([5, 5], vec![CellState::Free; 25]);
        grid.cells[12] = CellState::Boundary;
        let paths = trace(&grid, 10, 20, &c).unwrap();
        assert_eq!(paths.len(), 1);
        let p = &paths[0];
        assert_eq!(p.len(), 5);
        assert_eq!(p.first(), p.last());
        assert!(
            p.iter()
                .all(|p| p[0] >= 2.0 && p[0] <= 3.0 && p[1] >= 2.0 && p[1] <= 3.0)
        );
        grid.cells[12] = CellState::Other;
        assert!(trace(&grid, 10, 20, &c).unwrap().is_empty());
    }
    #[test]
    fn rough_z_contours_diagonal_contact_and_open_chains() {
        let c = AtomicBool::new(false);
        let mut grid = lattice([4, 4], vec![CellState::Free; 16]);
        grid.cells[5] = CellState::Boundary;
        grid.cells[10] = CellState::Boundary;
        let paths = trace(&grid, 10, 20, &c).unwrap();
        assert_eq!(paths.len(), 2);
        assert!(paths.iter().all(|p| p.first() == p.last() && p.len() == 5));
        grid.cells[1] = CellState::Other;
        let p = trace(&grid, 10, 20, &c).unwrap();
        assert!(p.iter().any(|p| p.first() != p.last()));
        assert!(trace(&grid, 1, 20, &c).is_err());
        c.store(true, Ordering::Relaxed);
        assert!(trace(&grid, 10, 20, &c).is_err());
    }
    #[test]
    fn rough_z_contours_offsets_and_grid_limits() {
        let c = AtomicBool::new(false);
        assert_eq!(reserves(3.0, 1.0, 10, &c).unwrap(), vec![2.0, 1.0, 0.0]);
        assert_eq!(reserves(0.0, 1.0, 10, &c).unwrap(), vec![0.0]);
        assert!(reserves(3.0, 1.0, 2, &c).is_err());
        assert!(
            Lattice::new(
                Rect {
                    min: [0.0; 2],
                    max: [10.0; 2]
                },
                0.5,
                399,
                &c
            )
            .is_err()
        );
    }
    #[test]
    fn rough_z_contours_rounded_corner_radius_sagitta_and_small_edges() {
        let c = AtomicBool::new(false);
        let turn = TurnParameters {
            min_radius_mm: 1.0,
            chord_error_mm: 0.005,
            max_link_length_mm: 50.0,
        };
        let arc = rounded_corner([0.0, 0.0], [4.0, 0.0], [4.0, 4.0], turn, 100, &c)
            .unwrap()
            .unwrap();
        assert_eq!(arc.first(), Some(&[3.0, 0.0]));
        assert_eq!(arc.last(), Some(&[4.0, 1.0]));
        for pair in arc.windows(2) {
            let mid = [
                (pair[0][0] + pair[1][0]) * 0.5,
                (pair[0][1] + pair[1][1]) * 0.5,
            ];
            assert!(1.0 - length(mid, [3.0, 1.0]) <= turn.chord_error_mm + 1e-12);
        }
        assert!(
            rounded_corner([0.0, 0.0], [1.0, 0.0], [1.0, 1.0], turn, 100, &c)
                .unwrap()
                .is_none()
        );
    }
    struct Oracle {
        area: f64,
        blocked: bool,
        reject_entry: bool,
        previews: usize,
        commits: usize,
    }
    impl Oracle {
        fn report(&self, area: f64) -> SweepReport {
            SweepReport {
                entry_estimate_mm2: 0.0,
                samples: vec![LoadSample {
                    length_mm: 1.0,
                    removed_estimate_mm2: area,
                    load_ratio: 0.5,
                }],
                removed_estimate_mm2: area,
                remaining_estimate_mm2: self.area - area,
                remaining_possible_mm2: self.area - area,
                geometry_queries: 0,
                cell_visits: 0,
            }
        }
    }
    impl Domain for Oracle {
        fn areas(&self) -> MaterialAreas {
            MaterialAreas {
                estimate_mm2: self.area,
                possible_mm2: self.area,
            }
        }
        fn classify(
            &mut self,
            a: XY,
            b: XY,
            _: f64,
            cancel: &AtomicBool,
        ) -> Result<(CenterClass, bool), String> {
            check_cancel(cancel)?;
            Ok(if self.blocked || (self.reject_entry && a == b) {
                (CenterClass::ProtectedModel, false)
            } else {
                (CenterClass::PossibleCut, true)
            })
        }
        fn commit(
            &mut self,
            _: &[XY],
            start: PathStart,
            _: &AtomicBool,
        ) -> Result<SweepReport, String> {
            assert_eq!(start, PathStart::AssumeEntry);
            self.commits += 1;
            let r = self.report(self.area);
            self.area = 0.0;
            Ok(r)
        }
    }
    impl ComplementDomain for Oracle {
        fn preview(&mut self, _: &[XY], _: &AtomicBool) -> Result<SweepReport, String> {
            self.previews += 1;
            Ok(self.report(self.area))
        }
    }
    #[test]
    fn rough_z_contours_reject_entry_without_retiring_and_skip_repeated_sweep() {
        let c = AtomicBool::new(false);
        let mut o = Oracle {
            area: 4.0,
            blocked: false,
            reject_entry: true,
            previews: 0,
            commits: 0,
        };
        let mut budget = Budget::default();
        let mut counts = ComplementCounts::default();
        let mut out = Vec::new();
        let path = [[1.0, 1.0], [4.0, 1.0]];
        assert_eq!(
            evaluate_path(
                &mut o,
                &path,
                ComplementKind::Recovery,
                None,
                settings(),
                0.5,
                limits(),
                &mut budget,
                &mut counts,
                &mut out,
                &c
            )
            .unwrap(),
            Outcome::NoEntry
        );
        assert_eq!(o.area, 4.0);
        assert_eq!(o.commits, 0);
        assert!(out.is_empty());
        o.reject_entry = false;
        assert_eq!(
            evaluate_path(
                &mut o,
                &path,
                ComplementKind::Recovery,
                None,
                settings(),
                0.5,
                limits(),
                &mut budget,
                &mut counts,
                &mut out,
                &c
            )
            .unwrap(),
            Outcome::Executed
        );
        assert_eq!(o.area, 0.0);
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].entry.kind, EntryKind::Vertical);
        assert_eq!(
            evaluate_path(
                &mut o,
                &path,
                ComplementKind::Recovery,
                None,
                settings(),
                0.5,
                limits(),
                &mut budget,
                &mut counts,
                &mut out,
                &c
            )
            .unwrap(),
            Outcome::NoMaterial
        );
        assert_eq!(o.commits, 1);
        o.blocked = true;
        assert_eq!(
            evaluate_path(
                &mut o,
                &path,
                ComplementKind::Recovery,
                None,
                settings(),
                0.5,
                limits(),
                &mut budget,
                &mut counts,
                &mut out,
                &c
            )
            .unwrap(),
            Outcome::NotCertified
        );
        assert_eq!(o.commits, 1);
    }
    #[test]
    fn rough_z_contours_recovery_respects_axis_and_budgets() {
        let c = AtomicBool::new(false);
        let graph = PassGraph {
            axis: PassAxis::Y,
            pitch_mm: Some(0.5),
            rows: vec![PassRow {
                across_mm: 2.0,
                intervals: vec![PassInterval {
                    along_mm: [1.0, 4.0],
                    possible_cut: true,
                }],
                uncertified: vec![],
            }],
            edges: vec![],
            queries: 0,
        };
        let mut o = Oracle {
            area: 4.0,
            blocked: false,
            reject_entry: false,
            previews: 0,
            commits: 0,
        };
        let mut budget = Budget::default();
        let mut counts = ComplementCounts::default();
        let mut out = Vec::new();
        recover(
            &graph,
            PassSense::Unidirectional,
            &mut o,
            settings(),
            0.5,
            limits(),
            &mut budget,
            &mut counts,
            &mut out,
            &c,
        )
        .unwrap();
        assert_eq!(out[0].points, vec![[2.0, 1.0], [2.0, 4.0]]);
        assert!(
            recover(
                &graph,
                PassSense::Unidirectional,
                &mut o,
                settings(),
                0.5,
                ComplementLimits {
                    max_paths: 1,
                    ..limits()
                },
                &mut budget,
                &mut counts,
                &mut out,
                &c
            )
            .is_err()
        );
    }
}

#[cfg(all(test, windows))]
pub(super) fn check_with_real_geometry(g: &mut LevelGeometry<'_>, cancel: &AtomicBool) {
    use super::entries::EntryFallback;
    let (z, top, radius) = g.access_context(cancel).unwrap();
    let saved = g.level.inputs.radial_reserve_mm;
    g.level.inputs.radial_reserve_mm = 1.0;
    {
        let bounds = scan_bounds(&g.level).unwrap().unwrap();
        let s = Settings::new(
            Context { z, top, radius },
            EntryParameters {
                prefer_lateral: false,
                max_lateral_mm: 5.0,
                fallback: EntryFallback::Vertical,
                approach_z_mm: 12.0,
                max_axial_mm: 6.0,
                boundary_resolution_mm: 0.025,
            },
            EntryLimits {
                max_points_per_entry: 2000,
                max_geometry_queries: 100_000,
                max_candidates: 2000,
            },
        )
        .unwrap();
        let mut m = g
            .level_material(
                MaterialParameters {
                    cell_mm: 0.5,
                    load_sample_mm: 0.5,
                    boundary_resolution_mm: 0.025,
                },
                MaterialLimits {
                    max_cells: 100_000,
                    max_cell_visits: 1_000_000,
                    max_samples: 5000,
                    max_geometry_queries: 100_000,
                    max_saved_segments: 5000,
                },
                cancel,
            )
            .unwrap();
        let p = [6.5, 10.0];
        assert_eq!(
            m.classify_access_segment(p, p, 10.0, cancel).unwrap().0,
            CenterClass::ProtectedModel
        );
        let initial = m.residual_breakdown(100_000, cancel).unwrap();
        assert!(initial.protected_estimate_mm2 > 0.0);
        assert!(initial.reserve_band_estimate_mm2 > 0.0);
        assert!((initial.total_estimate_mm2() - m.areas().estimate_mm2).abs() < 1e-6);
        let limits = ComplementLimits {
            max_contour_layers: 10,
            max_grid_cells: 100_000,
            max_paths: 2000,
            max_points_per_path: 2000,
            max_previews: 2000,
            max_residual_samples: 100_000,
        };
        let mut counts = ComplementCounts::default();
        let mut budget = Budget::default();
        let mut out = Vec::new();
        let before = m.areas();
        m.with_radial_reserve(0.0, |m| {
            assert_eq!(
                m.classify_access_segment(p, p, 10.0, cancel)?.0,
                CenterClass::PossibleCut
            );
            contour_layer(
                m,
                bounds,
                0.0,
                ComplementParameters {
                    contour: true,
                    contour_cell_mm: 0.5,
                    recovery_step_percent: 25.0,
                },
                limits,
                TurnParameters {
                    min_radius_mm: 0.25,
                    chord_error_mm: 0.005,
                    max_link_length_mm: 50.0,
                },
                s,
                0.5,
                &mut budget,
                &mut counts,
                &mut out,
                cancel,
            )
        })
        .unwrap();
        assert!(!out.is_empty());
        assert!(m.areas().estimate_mm2 < before.estimate_mm2);
        assert_eq!(
            m.classify_access_segment(p, p, 10.0, cancel).unwrap().0,
            CenterClass::ProtectedModel
        );
        let final_areas = m.residual_breakdown(100_000, cancel).unwrap();
        assert!(final_areas.reserve_band_estimate_mm2 < initial.reserve_band_estimate_mm2);
        assert!((final_areas.total_estimate_mm2() - m.areas().estimate_mm2).abs() < 1e-6);
        assert!(m.residual_breakdown(1, cancel).is_err());
        assert!(
            m.with_radial_reserve(0.0, |_| Err::<(), String>("fallo".into()))
                .is_err()
        );
        assert_eq!(
            m.classify_access_segment(p, p, 10.0, cancel).unwrap().0,
            CenterClass::ProtectedModel
        );
    }
    g.level.inputs.radial_reserve_mm = saved;
}
