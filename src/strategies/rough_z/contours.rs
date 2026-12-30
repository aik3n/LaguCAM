//! Contornos conservadores y recuperacion de residual de un solo nivel.
//! Los complementos pueden continuar a Z final desde el ultimo barrido.
//! Las entradas independientes no incluyen el traslado elevado entre cadenas.

use super::check_cancel;
use super::entries::{
    AccessiblePlan, Budget, ChainPolicy, Context, Domain, EntryKind, EntryLimits, EntryParameters,
    EntryPath, Settings, certify, choose_complement_entry, empty_at, entry_certified, plan_chains,
    query, query_cell,
};
use super::material::{
    LevelMaterial, MaterialAreas, MaterialLimits, MaterialParameters, PathStart, ResidualBreakdown,
    SweepReport,
};
use super::passes::{PassGraph, PassLimits, PassParameters, scan_bounds};
use super::planning::{PassMetrics, PassSense, PlanningLimits, metrics, reduced_state};
use super::turns::{TangentLink, TurnLimits, TurnParameters, complement_link_candidates};
use super::{CenterClass, LevelGeometry, Rect, TracePhase, trace_line};
use std::sync::atomic::AtomicBool;

type XY = [f64; 2];
type Vertex = [usize; 2];

/// Avances configurables del laboratorio, en mm/min salvo el porcentaje.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FeedParameters {
    pub nominal_mm_min: f64,
    pub reduced_percent: f64,
    pub entry_mm_min: f64,
    pub void_mm_min: f64,
}
impl Default for FeedParameters {
    fn default() -> Self {
        Self {
            nominal_mm_min: 1000.0,
            reduced_percent: 50.0,
            entry_mm_min: 200.0,
            void_mm_min: 2500.0,
        }
    }
}
impl FeedParameters {
    fn reduced_mm_min(self) -> f64 {
        self.nominal_mm_min * (self.reduced_percent / 100.0)
    }
    fn valid(self) -> bool {
        positive(self.nominal_mm_min)
            && positive(self.reduced_percent)
            && self.reduced_percent <= 100.0
            && positive(self.reduced_mm_min())
            && positive(self.entry_mm_min)
            && positive(self.void_mm_min)
    }
}

/// Movimiento XY efectivo a Z final. Nunca representa un rapido o traslado.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FeedSample {
    pub points_mm: [XY; 2],
    pub load_ratio: f64,
    pub feed_mm_min: f64,
    pub reduced: bool,
}
/// Un bloque por pasada principal o complemento, en ese orden. Los puntos
/// de descenso anteriores a level_start conservan su EntryPath original;
/// entry_feed_mm_min indica su avance. No se conectan bloques independientes.
/// Las paradas siguen perteneciendo a EntryPath/ComplementPath/StoppedLink.
#[derive(Clone, Debug, PartialEq)]
pub struct FeedBlock {
    pub entry_feed_mm_min: Option<f64>,
    pub samples: Vec<FeedSample>,
}
#[derive(Clone, Debug, PartialEq)]
pub struct FeedSchedule {
    pub parameters: FeedParameters,
    pub blocks: Vec<FeedBlock>,
    pub sample_count: usize,
    pub length_mm: f64,
    pub reduced_length_mm: f64,
    /// Solo tiempo de avance a Z final; excluye descensos y traslados.
    pub level_minutes: f64,
    pub replay_queries: usize,
}
impl FeedSchedule {
    fn new(parameters: FeedParameters) -> Self {
        Self {
            parameters,
            blocks: Vec::new(),
            sample_count: 0,
            length_mm: 0.0,
            reduced_length_mm: 0.0,
            level_minutes: 0.0,
            replay_queries: 0,
        }
    }
}
struct FeedCapture {
    schedule: FeedSchedule,
    reduced: bool,
    last: Option<XY>,
    max_samples: usize,
}
impl FeedCapture {
    fn new(parameters: FeedParameters, max_samples: usize) -> Self {
        Self {
            schedule: FeedSchedule::new(parameters),
            reduced: false,
            last: None,
            max_samples,
        }
    }
    fn record(
        &mut self,
        report: &SweepReport,
        actual: &[XY],
        start: PathStart,
        target: f64,
        cancel: &AtomicBool,
    ) -> Result<(), String> {
        let first = *actual.first().ok_or("Bloque de avance vacio")?;
        let end = *actual.last().ok_or("Bloque de avance vacio")?;
        if start == PathStart::Continue && self.last != Some(first) {
            return Err("Bloque de avance discontinuo".into());
        }
        if report.samples.len() > self.max_samples.saturating_sub(self.schedule.sample_count) {
            return Err("Presupuesto total de muestras de avance agotado".into());
        }
        let mut block = FeedBlock {
            entry_feed_mm_min: (start == PathStart::AssumeEntry)
                .then_some(self.schedule.parameters.entry_mm_min),
            samples: Vec::new(),
        };
        block
            .samples
            .try_reserve_exact(report.samples.len())
            .map_err(|_| "Memoria insuficiente para avances Z")?;
        let mut previous = first;
        for sample in &report.samples {
            check_cancel(cancel)?;
            let [a, b] = sample.points_mm;
            if a != previous
                || !a.into_iter().chain(b).all(f64::is_finite)
                || !positive(sample.length_mm)
                || !sample.load_ratio.is_finite()
                || sample.load_ratio < 0.0
                || a == b
            {
                return Err("Muestra de avance invalida o discontinua".into());
            }
            // replaySlice conserva el estado entre entradas y enlaces.
            self.reduced = reduced_state(self.reduced, target, sample.load_ratio);
            let feed = if self.reduced {
                self.schedule.parameters.reduced_mm_min()
            } else {
                self.schedule.parameters.nominal_mm_min
            };
            self.schedule.length_mm += sample.length_mm;
            self.schedule.level_minutes += sample.length_mm / feed;
            if self.reduced {
                self.schedule.reduced_length_mm += sample.length_mm;
            }
            block.samples.push(FeedSample {
                points_mm: sample.points_mm,
                load_ratio: sample.load_ratio,
                feed_mm_min: feed,
                reduced: self.reduced,
            });
            previous = b;
        }
        if previous != end
            || ![
                self.schedule.length_mm,
                self.schedule.reduced_length_mm,
                self.schedule.level_minutes,
            ]
            .into_iter()
            .all(f64::is_finite)
        {
            return Err("Fin o tiempo de bloque de avance incoherente".into());
        }
        self.schedule.sample_count += block.samples.len();
        self.last = Some(end);
        push(&mut self.schedule.blocks, block)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct ComplementParameters {
    /// Contorno opcional: solo esta etapa puede eliminar reserva radial.
    pub contour: bool,
    /// Resolucion maxima de las celdas del dominio de centros.
    pub contour_cell_mm: f64,
    /// Reticula secundaria en la misma direccion; no exceder paso principal.
    pub recovery_step_percent: f64,
    pub feed: FeedParameters,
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
    /// Limite total de muestras de avance de la trayectoria seleccionada.
    pub max_feed_samples: usize,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ComplementKind {
    Recovery,
    Contour { radial_reserve_mm: f64 },
}
#[derive(Clone, Debug, PartialEq)]
pub enum ComplementAccess {
    Entry(EntryPath),
    /// Solo nominal_clear=true acredita ausencia de material nominal a esta Z.
    /// Los otros enlaces son ataques de corte, no rapidos.
    Link {
        link: TangentLink,
        nominal_clear: bool,
    },
    /// Enlace recto corto certificado a Z final. Parada explicita en ambos
    /// extremos; no se presume tangencia ni se autoriza un rapido.
    StoppedLink {
        points: [XY; 2],
        nominal_clear: bool,
    },
}
#[derive(Clone, Debug, PartialEq)]
pub struct ComplementPath {
    pub kind: ComplementKind,
    pub points: Vec<XY>,
    pub access: ComplementAccess,
    /// Indices del poligono XY. No redondear esquinas sin revalidar.
    pub stop_at: Vec<usize>,
    pub metrics: PassMetrics,
}
#[derive(Clone, Default, Debug, PartialEq)]
pub struct ComplementCounts {
    pub attempted: usize,
    pub previews: usize,
    pub no_new_material: usize,
    /// Candidatos omitidos por retirada nominal de hasta una celda de resolucion.
    /// El material queda en el residual, sin declararlo inaccesible ni retirado.
    pub marginal_recovery: usize,
    pub link_previews: usize,
    pub void_links: usize,
    pub attack_links: usize,
    /// Subconjunto de void_links + attack_links, con dos paradas explicitas.
    pub stopped_links: usize,
    pub not_certified: usize,
    pub entry_not_found: usize,
    pub last_failed_start: Option<XY>,
    pub grid_cells: usize,
    pub contour_layers: usize,
    pub executed_rings: usize,
}
#[derive(Clone, Debug, PartialEq)]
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
    /// Indice 0..5 de chooseSlice; seis candidatos calculados desde bruto inicial.
    pub selected_lab_candidate: usize,
    /// Redondeos aceptados tras reproducir el recorrido desde bruto inicial.
    pub rounding_edits: usize,
    /// 0 conserva el original, 1 radio preferente, 0.5 segundo intento.
    pub rounding_scale: f64,
    pub rounding_replay_queries: usize,
    pub rounding_replay_previews: usize,
    /// Avances efectivos de la ruta definitiva, no del candidato provisional.
    pub feed: FeedSchedule,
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
        || l.max_feed_samples == 0
        || !p.feed.valid()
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
    #[cfg(test)]
    fn at(&self, x: usize, y: usize) -> CellState {
        self.cells[y * self.dims[0] + x]
    }
    fn point(&self, v: Vertex) -> XY {
        [self.edges[0][v[0]], self.edges[1][v[1]]]
    }
}
#[cfg(test)]
#[derive(Clone, Copy)]
struct Edge {
    from: Vertex,
    to: Vertex,
    used: bool,
}
#[cfg(test)]
#[derive(Clone, Copy, Default)]
struct Incidence {
    incoming: usize,
    outgoing: usize,
    first: usize,
}
fn vertex_id(v: Vertex, stride: usize) -> usize {
    v[1] * stride + v[0]
}
#[cfg(test)]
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
#[cfg(test)]
fn same_direction(a: Vertex, b: Vertex, c: Vertex) -> bool {
    (0..2).any(|axis| {
        a[1 - axis] == b[1 - axis]
            && b[1 - axis] == c[1 - axis]
            && ((a[axis] < b[axis] && b[axis] < c[axis])
                || (a[axis] > b[axis] && b[axis] > c[axis]))
    })
}
#[cfg(test)]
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
#[cfg(test)]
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
    fn last_motion(&self) -> Option<[XY; 2]> {
        None
    }
    fn clear_segment(&self, _a: XY, _b: XY, _cancel: &AtomicBool) -> Result<bool, String> {
        Ok(false)
    }
    fn preview_continue(&mut self, _p: &[XY], _cancel: &AtomicBool) -> Result<SweepReport, String> {
        Err("Continuacion no implementada en dominio".into())
    }
}
impl ComplementDomain for LevelMaterial<'_, '_> {
    fn preview(&mut self, p: &[XY], cancel: &AtomicBool) -> Result<SweepReport, String> {
        self.preview_path(p, PathStart::AssumeEntry, cancel)
    }
    fn last_motion(&self) -> Option<[XY; 2]> {
        self.last_confirmed_motion()
    }
    fn clear_segment(&self, a: XY, b: XY, cancel: &AtomicBool) -> Result<bool, String> {
        self.nominal_material_clear(a, b, cancel)
    }
    fn preview_continue(&mut self, p: &[XY], cancel: &AtomicBool) -> Result<SweepReport, String> {
        self.preview_path(p, PathStart::Continue, cancel)
    }
}
#[derive(Clone, Copy)]
struct ContinuationPolicy {
    turn: TurnParameters,
    limits: TurnLimits,
    preferred_radius: f64,
    // Limite de ataque de enlace: franja nominal D x resolucion del material.
    attack_area_limit: f64,
    // Filtro marginal: con contorno se aplica antes de enlazar; sin contorno
    // solo a la entrada independiente, incluyendo su recorrido real a Z final.
    marginal_area: f64,
    filter_marginal: bool,
}
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Outcome {
    Executed,
    NoMaterial,
    Marginal,
    NotCertified,
    NoEntry,
    NoLink,
}
#[derive(Clone, Copy, PartialEq, Eq)]
enum AccessMode {
    Any,
    TangentOnly,
    StoppedOnly,
    IndependentOnly,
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

// Se conserva la geometria de un ciclo cerrado al variar su inicio/sentido.
fn rotate_cycle(path: &[XY], i: usize, reverse: bool) -> Result<Vec<XY>, String> {
    let n = path.len() - 1;
    let mut out = Vec::new();
    out.try_reserve_exact(path.len())
        .map_err(|_| "Memoria insuficiente para rotar contorno")?;
    for j in 0..=n {
        let k = if reverse {
            (i + n - (j % n)) % n
        } else {
            (i + j) % n
        };
        out.push(path[k]);
    }
    Ok(out)
}

// Primero intenta conectar desde el ultimo movimiento real. No se infiere
// espacio libre a partir de una muestra ni se desciende a Z por este enlace.
fn continuation(
    domain: &mut impl ComplementDomain,
    path: &[XY],
    rotate: bool,
    policy: ContinuationPolicy,
    s: Settings,
    target: f64,
    limits: ComplementLimits,
    budget: &mut Budget,
    counts: &mut ComplementCounts,
    cancel: &AtomicBool,
) -> Result<Option<(Vec<XY>, TangentLink, bool)>, String> {
    let Some(previous) = domain.last_motion() else {
        return Ok(None);
    };
    let closed = rotate && path.len() > 3 && path.first() == path.last();
    let n = if closed { path.len() - 1 } else { 1 };
    let mut starts = Vec::new();
    for i in 0..n {
        check_cancel(cancel)?;
        push(&mut starts, (length(previous[1], path[i]), i))?;
    }
    starts.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
    // Busqueda acotada: los 24 vertices mas cercanos, ambos sentidos de ciclo.
    // No demuestra que un enlace inexistente en esta lista sea imposible.
    let mut best: Option<([f64; 5], usize, bool, TangentLink, bool)> = None;
    for &(_, i) in starts.iter().take(24) {
        for reverse in [false, true] {
            if reverse && !closed {
                continue;
            }
            let next = if closed {
                if reverse {
                    (i + n - 1) % n
                } else {
                    (i + 1) % n
                }
            } else {
                1
            };
            for link in complement_link_candidates(
                previous,
                [path[i], path[next]],
                policy.preferred_radius,
                policy.turn,
                policy.limits,
                cancel,
            )? {
                check_cancel(cancel)?;
                if !path_certified(domain, &link.points, s, budget, cancel)? {
                    continue;
                }
                let mut clear = true;
                for pair in link.points.windows(2) {
                    if !domain.clear_segment(pair[0], pair[1], cancel)? {
                        clear = false;
                        break;
                    }
                }
                if counts.previews >= limits.max_previews
                    || counts.link_previews >= policy.limits.max_previews
                {
                    return Err("Presupuesto de evaluaciones de continuidad agotado".into());
                }
                counts.previews += 1;
                counts.link_previews += 1;
                let report = domain.preview_continue(&link.points, cancel)?;
                // No transformar una travesia larga de material virgen en enlace.
                // Un ataque local medido puede admitirse sin certificado de vacio.
                if clear && report.removed_estimate_mm2 > 0.0 {
                    return Err("Inconsistencia entre evidencia de vacio y barrido nominal".into());
                }
                if !clear && report.removed_estimate_mm2 > policy.attack_area_limit {
                    continue;
                }
                let m = metrics(&report, target, cancel)?;
                let rank = [
                    if clear { 0.0 } else { 1.0 },
                    m.above_target_mm,
                    m.peak_load_ratio,
                    link.length_mm,
                    report.removed_estimate_mm2,
                ];
                if best.as_ref().is_none_or(|b| rank < b.0) {
                    best = Some((rank, i, reverse, link, clear));
                }
            }
        }
    }
    let Some((_, i, reverse, link, clear)) = best else {
        return Ok(None);
    };
    let points = if closed {
        rotate_cycle(path, i, reverse)?
    } else {
        let mut points = Vec::new();
        points
            .try_reserve_exact(path.len())
            .map_err(|_| "Memoria insuficiente para complemento")?;
        points.extend_from_slice(path);
        points
    };
    if !path_certified(domain, &points, s, budget, cancel)? {
        return Ok(None);
    }
    Ok(Some((points, link, clear)))
}

// Solo para recuperacion sin contorno. El limite de longitud es dos pasos
// principales (4 * radio preferente), sujeto al limite general de enlace.
fn stopped_link_limit(policy: ContinuationPolicy) -> f64 {
    (4.0 * policy.preferred_radius).min(policy.turn.max_link_length_mm)
}
fn stopped_continuation(
    domain: &mut impl ComplementDomain,
    path: &[XY],
    policy: ContinuationPolicy,
    s: Settings,
    limits: ComplementLimits,
    budget: &mut Budget,
    counts: &mut ComplementCounts,
    cancel: &AtomicBool,
) -> Result<Option<([XY; 2], bool)>, String> {
    check_cancel(cancel)?;
    let Some(previous) = domain.last_motion() else {
        return Ok(None);
    };
    let link = [previous[1], path[0]];
    let d = length(link[0], link[1]);
    if !positive(d) || d > stopped_link_limit(policy) {
        return Ok(None);
    }
    if !path_certified(domain, &link, s, budget, cancel)? {
        return Ok(None);
    }
    let clear = domain.clear_segment(link[0], link[1], cancel)?;
    if counts.previews >= limits.max_previews || counts.link_previews >= policy.limits.max_previews
    {
        return Err("Presupuesto de evaluaciones de continuidad agotado".into());
    }
    counts.previews += 1;
    counts.link_previews += 1;
    let report = domain.preview_continue(&link, cancel)?;
    if clear && report.removed_estimate_mm2 > 0.0 {
        return Err("Inconsistencia entre evidencia de vacio y barrido nominal".into());
    }
    if !clear && report.removed_estimate_mm2 > policy.attack_area_limit {
        return Ok(None);
    }
    Ok(Some((link, clear)))
}

fn evaluate_path(
    domain: &mut impl ComplementDomain,
    path: &[XY],
    kind: ComplementKind,
    rounding: Option<TurnParameters>,
    policy: Option<ContinuationPolicy>,
    s: Settings,
    target: f64,
    limits: ComplementLimits,
    budget: &mut Budget,
    counts: &mut ComplementCounts,
    result: &mut Vec<ComplementPath>,
    cancel: &AtomicBool,
) -> Result<Outcome, String> {
    evaluate_path_mode(
        domain,
        path,
        kind,
        rounding,
        policy,
        AccessMode::Any,
        s,
        target,
        limits,
        budget,
        counts,
        result,
        cancel,
    )
}

fn evaluate_path_mode(
    domain: &mut impl ComplementDomain,
    path: &[XY],
    kind: ComplementKind,
    rounding: Option<TurnParameters>,
    policy: Option<ContinuationPolicy>,
    mode: AccessMode,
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
        && (kind == ComplementKind::Recovery
            || estimate.remaining_possible_mm2 >= before.possible_mm2)
    {
        counts.no_new_material += 1;
        return Ok(Outcome::NoMaterial);
    }
    // Un recorrido adicional por una sola celda nominal no compensa su coste.
    // Es un criterio heuristico; no retirar ni ocultar esa muestra.
    // Sin contorno no se aplica antes del enlace: se mide el acceso real
    // antes de decidir si compensa una nueva entrada independiente.
    if kind == ComplementKind::Recovery
        && policy.is_some_and(|p| {
            p.filter_marginal && estimate.removed_estimate_mm2 <= p.marginal_area * (1.0 + 1e-9)
        })
    {
        counts.marginal_recovery += 1;
        return Ok(Outcome::Marginal);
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
    if let Some(policy) = policy {
        let linked = match mode {
            AccessMode::Any | AccessMode::TangentOnly => continuation(
                domain,
                path,
                selected.is_none() && matches!(kind, ComplementKind::Contour { .. }),
                policy,
                s,
                target,
                limits,
                budget,
                counts,
                cancel,
            )?
            .map(|(points, link, nominal_clear)| {
                (
                    points,
                    ComplementAccess::Link {
                        link,
                        nominal_clear,
                    },
                )
            }),
            AccessMode::StoppedOnly => {
                if kind != ComplementKind::Recovery || policy.filter_marginal {
                    return Err("Enlace con parada fuera de recuperacion sin contorno".into());
                }
                if let Some((link, nominal_clear)) =
                    stopped_continuation(domain, path, policy, s, limits, budget, counts, cancel)?
                {
                    let mut points = Vec::new();
                    points
                        .try_reserve_exact(path.len())
                        .map_err(|_| "Memoria insuficiente para complemento")?;
                    points.extend_from_slice(path);
                    Some((
                        points,
                        ComplementAccess::StoppedLink {
                            points: link,
                            nominal_clear,
                        },
                    ))
                } else {
                    None
                }
            }
            AccessMode::IndependentOnly => None,
        };
        if let Some((points, access)) = linked {
            let (link_points, nominal_clear, stopped): (&[XY], bool, bool) = match &access {
                ComplementAccess::Link {
                    link,
                    nominal_clear,
                } => (&link.points, *nominal_clear, false),
                ComplementAccess::StoppedLink {
                    points,
                    nominal_clear,
                } => (points, *nominal_clear, true),
                ComplementAccess::Entry(_) => return Err("Acceso enlazado invalido".into()),
            };
            let mut actual = Vec::new();
            for &p in link_points {
                push(&mut actual, p)?;
            }
            if actual.last() != points.first() {
                return Err("Enlace complementario discontinuo".into());
            }
            for &p in &points[1..] {
                push(&mut actual, p)?;
            }
            let stop_at = if let Some(p) = selected {
                p.stop_at
            } else if matches!(kind, ComplementKind::Contour { .. }) {
                contour_stops(&points)
            } else {
                (1..points.len()).collect()
            };
            let report = domain.commit(&actual, PathStart::Continue, cancel)?;
            if nominal_clear {
                counts.void_links += 1;
            } else {
                counts.attack_links += 1;
            }
            if stopped {
                counts.stopped_links += 1;
            }
            // Un enlace tangente elimina la parada final anterior. En un
            // StoppedLink esa parada se traslada al contrato de acceso (sus
            // dos extremos son paradas), evitando contar dos veces el inicio.
            // Nunca borrar paradas interiores.
            if let Some(last) = result.last_mut() {
                if last.stop_at.last() == Some(&(last.points.len() - 1)) {
                    last.stop_at.pop();
                }
            }
            push(
                result,
                ComplementPath {
                    kind,
                    points,
                    access,
                    stop_at,
                    metrics: metrics(&report, target, cancel)?,
                },
            )?;
            return Ok(Outcome::Executed);
        }
    }
    if matches!(mode, AccessMode::TangentOnly | AccessMode::StoppedOnly) {
        return Ok(Outcome::NoLink);
    }
    // La evaluacion anterior no modifica material ni acredita entrada.
    let mut entry = choose_complement_entry([path[0], path[1]], domain, s, budget, cancel)?;
    let mut rotated = Vec::new();
    // Un ciclo no tiene un inicio geometrico privilegiado. Buscar hasta 16
    // posiciones distintas y mantener el mismo conjunto de segmentos.
    if entry.is_none()
        && selected.is_none()
        && matches!(kind, ComplementKind::Contour { .. })
        && path.len() > 3
        && path.first() == path.last()
    {
        let n = path.len() - 1;
        let samples = n.min(16);
        for j in 1..samples {
            let i = j * n / samples;
            if let Some(e) =
                choose_complement_entry([path[i], path[(i + 1) % n]], domain, s, budget, cancel)?
            {
                rotated
                    .try_reserve_exact(path.len())
                    .map_err(|_| "Memoria insuficiente para rotar contorno")?;
                rotated.extend_from_slice(&path[i..n]);
                rotated.extend_from_slice(&path[..=i]);
                entry = Some(e);
                break;
            }
        }
    }
    let Some(entry) = entry else {
        counts.entry_not_found += 1;
        counts.last_failed_start = Some(path[0]);
        return Ok(Outcome::NoEntry);
    };
    let path = if rotated.is_empty() {
        path
    } else {
        rotated.as_slice()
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
    // Sin contorno, no descartar material antes de contabilizar el ataque
    // de entrada. La medida incluye el disco de llegada y todos los segmentos
    // realmente confirmables a Z final, sin proyectar el descenso a esa cota.
    if kind == ComplementKind::Recovery && policy.is_some_and(|p| !p.filter_marginal) {
        let actual_estimate = preview(domain, &actual, limits, counts, cancel)?;
        if policy
            .is_some_and(|p| actual_estimate.removed_estimate_mm2 <= p.marginal_area * (1.0 + 1e-9))
        {
            counts.marginal_recovery += 1;
            return Ok(Outcome::Marginal);
        }
    }
    let report = domain.commit(&actual, PathStart::AssumeEntry, cancel)?;
    let mut points = Vec::new();
    points
        .try_reserve_exact(path.len())
        .map_err(|_| "Memoria insuficiente para complemento")?;
    points.extend_from_slice(path);
    let stop_at = if let Some(p) = selected {
        p.stop_at
    } else if matches!(kind, ComplementKind::Contour { .. }) {
        contour_stops(&points)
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
            access: ComplementAccess::Entry(entry),
            stop_at,
            metrics: metrics(&report, target, cancel)?,
        },
    )?;
    Ok(Outcome::Executed)
}
fn recover(
    graph: &PassGraph,
    sense: PassSense,
    policy: Option<ContinuationPolicy>,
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
                policy,
                s,
                target,
                limits,
                budget,
                counts,
                result,
                cancel,
            )?;
            if outcome == Outcome::NoEntry && sense == PassSense::Bidirectional {
                // El segundo sentido sustituye al primer intento.
                counts.entry_not_found -= 1;
                evaluate_path(
                    domain,
                    &[path[1], path[0]],
                    ComplementKind::Recovery,
                    None,
                    policy,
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
// Recuperacion sin contorno: los cortes secundarios siguen siendo rectas
// X/Y del grafo localizado, con la reserva original. Agrupar por proximidad
// y probar continuaciones antes de abrir otra entrada. Ventana y lotes
// acotados; no realizar una busqueda global cuadratica sobre un STL grande.
fn recover_grouped(
    graph: &PassGraph,
    sense: PassSense,
    policy: Option<ContinuationPolicy>,
    domain: &mut impl ComplementDomain,
    s: Settings,
    target: f64,
    limits: ComplementLimits,
    budget: &mut Budget,
    counts: &mut ComplementCounts,
    result: &mut Vec<ComplementPath>,
    cancel: &AtomicBool,
) -> Result<(), String> {
    let policy = policy.ok_or("Falta politica de recuperacion agrupada")?;
    if policy.filter_marginal {
        return Err("Recuperacion agrupada reservada al modo sin contorno".into());
    }
    let mut paths = Vec::new();
    for row in &graph.rows {
        for iv in &row.intervals {
            check_cancel(cancel)?;
            if !iv.possible_cut {
                continue;
            }
            if paths.len() >= limits.max_paths {
                return Err("Presupuesto de caminos complementarios agotado".into());
            }
            push(
                &mut paths,
                [
                    graph.axis.point(iv.along_mm[0], row.across_mm),
                    graph.axis.point(iv.along_mm[1], row.across_mm),
                ],
            )?;
        }
    }
    // Reservar intentos para ejecutar cada tramo (dos sentidos cuando se
    // permitan). Las pruebas de enlace consumen el mismo presupuesto real.
    let senses = if sense == PassSense::Bidirectional {
        2
    } else {
        1
    };
    let probe_cap = limits
        .max_paths
        .saturating_sub(counts.attempted)
        .saturating_sub(paths.len().saturating_mul(senses));
    let mut probes = 0_usize;
    for batch in paths.chunks(128) {
        let mut pending = Vec::new();
        pending
            .try_reserve_exact(batch.len())
            .map_err(|_| "Memoria insuficiente para agrupar residual")?;
        pending.extend_from_slice(batch);
        while !pending.is_empty() {
            check_cancel(cancel)?;
            let previous = domain.last_motion().map(|p| p[1]);
            let mut ranked = Vec::new();
            for (i, path) in pending.iter().enumerate() {
                check_cancel(cancel)?;
                let a = previous.map_or(0.0, |p| length(p, path[0]));
                let b = previous.map_or(0.0, |p| length(p, path[1]));
                let reverse = sense == PassSense::Bidirectional && b < a;
                push(&mut ranked, (if reverse { b } else { a }, i, reverse))?;
            }
            ranked.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
            let mut retired = false;
            if let Some(previous) = previous {
                // Preferir siempre un enlace tangente entre candidatos locales.
                // Solo en su ausencia, probar una recta corta con paradas.
                'search: for mode in [AccessMode::TangentOnly, AccessMode::StoppedOnly] {
                    let max_distance = if mode == AccessMode::StoppedOnly {
                        stopped_link_limit(policy)
                    } else {
                        policy.turn.max_link_length_mm
                    };
                    for &(distance, i, reverse) in ranked.iter().take(8) {
                        if distance > max_distance {
                            break;
                        }
                        let directions = [reverse, !reverse];
                        for &rev in &directions[..senses] {
                            if probes >= probe_cap {
                                break 'search;
                            }
                            check_cancel(cancel)?;
                            let mut path = pending[i];
                            if rev {
                                path.reverse();
                            }
                            if length(previous, path[0]) > max_distance {
                                continue;
                            }
                            probes += 1;
                            let outcome = evaluate_path_mode(
                                domain,
                                &path,
                                ComplementKind::Recovery,
                                None,
                                Some(policy),
                                mode,
                                s,
                                target,
                                limits,
                                budget,
                                counts,
                                result,
                                cancel,
                            )?;
                            if outcome != Outcome::NoLink {
                                pending.remove(i);
                                retired = true;
                                break 'search;
                            }
                        }
                    }
                }
            }
            if retired {
                continue;
            }
            // No forzar continuidad. Intentar acceso independiente al tramo
            // mas cercano y, si no existe, el sentido contrario permitido.
            let (_, i, reverse) = ranked[0];
            let mut path = pending.remove(i);
            if reverse {
                path.reverse();
            }
            let mode = if probes >= probe_cap {
                AccessMode::Any
            } else {
                AccessMode::IndependentOnly
            };
            let outcome = evaluate_path_mode(
                domain,
                &path,
                ComplementKind::Recovery,
                None,
                Some(policy),
                mode,
                s,
                target,
                limits,
                budget,
                counts,
                result,
                cancel,
            )?;
            if outcome == Outcome::NoEntry && sense == PassSense::Bidirectional {
                // El segundo sentido sustituye al primer intento.
                counts.entry_not_found -= 1;
                path.reverse();
                evaluate_path_mode(
                    domain,
                    &path,
                    ComplementKind::Recovery,
                    None,
                    Some(policy),
                    mode,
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
    policy: Option<ContinuationPolicy>,
    s: Settings,
    target: f64,
    budget: &mut Budget,
    counts: &mut ComplementCounts,
    result: &mut Vec<ComplementPath>,
    cancel: &AtomicBool,
) -> Result<(), String> {
    if let Some(paths) = domain.planar_contours(reserve, limits.max_points_per_path, cancel)? {
        // runContours del HTML: recortar segmentos no admitidos en XY y
        // evaluar solo cadenas con material mediante el planificador existente.
        counts.contour_layers += 1;
        for path in paths {
            check_cancel(cancel)?;
            let mut chunk = Vec::new();
            let mut chunks = Vec::new();
            for e in path.windows(2) {
                check_cancel(cancel)?;
                if length(e[0], e[1]) > 1e-6 && certify(domain, e[0], e[1], s, budget, cancel)? {
                    if chunk.last() != Some(&e[0]) {
                        if chunk.len() > 1 {
                            chunks.push(std::mem::take(&mut chunk));
                        } else {
                            chunk.clear();
                        }
                        chunk.push(e[0]);
                    }
                    chunk.push(e[1]);
                } else if chunk.len() > 1 {
                    chunks.push(std::mem::take(&mut chunk));
                } else {
                    chunk.clear();
                }
            }
            if chunk.len() > 1 {
                chunks.push(chunk);
            }
            for mut chunk in chunks {
                let kind = ComplementKind::Contour {
                    radial_reserve_mm: reserve,
                };
                if evaluate_path(
                    domain, &chunk, kind, None, policy, s, target, limits, budget, counts, result,
                    cancel,
                )? == Outcome::NoEntry
                {
                    // El segundo sentido sustituye al primer intento.
                    counts.entry_not_found -= 1;
                    chunk.reverse();
                    evaluate_path(
                        domain, &chunk, kind, None, policy, s, target, limits, budget, counts,
                        result, cancel,
                    )?;
                }
            }
        }
        return Ok(());
    }
    let radius = domain.nominal_radius_mm();
    implicit_contour_layer(
        domain, bounds, reserve, params, limits, turn, radius, policy, s, target, budget, counts,
        result, cancel,
    )
}

// El offset se consulta directamente sobre el STL (disco ampliado), no se
// obtiene desplazando los escalones de una reticula. La reticula solo localiza
// cruces de la frontera; la biseccion devuelve un centro del lado libre.
fn offset_state(
    domain: &mut LevelMaterial<'_, '_>,
    p: XY,
    pad: f64,
    s: Settings,
    budget: &mut Budget,
    cancel: &AtomicBool,
) -> Result<CellState, String> {
    let h = pad / 2.0_f64.sqrt();
    let (class, axial) = query_cell(
        domain,
        [p[0] - h, p[1] - h],
        [p[0] + h, p[1] + h],
        s,
        budget,
        cancel,
    )?;
    Ok(match (class, axial) {
        (CenterClass::PossibleCut | CenterClass::Transit, true) => CellState::Free,
        (CenterClass::ProtectedModel | CenterClass::Obstacle, _) => CellState::Boundary,
        _ => CellState::Other,
    })
}

// Marching squares con topologia compartida por aristas de muestreo. No
// conectar por proximidad espacial. Los contactos diagonales son ambiguos:
// elegir las conexiones alrededor de los vertices libres, nunca cruzarlas.
fn offset_paths<P: Copy + PartialEq>(
    lattice: &Lattice,
    states: &[CellState],
    path_cap: usize,
    point_cap: usize,
    cancel: &AtomicBool,
    mut crossing: impl FnMut(XY, XY, usize, usize) -> Result<Option<P>, String>,
) -> Result<Vec<Vec<P>>, String> {
    use std::collections::BTreeMap;
    let stride = lattice.dims[0] + 1;
    let mut cache = BTreeMap::<[usize; 2], Option<usize>>::new();
    let mut points = Vec::<P>::new();
    let mut adjacency = Vec::<[Option<usize>; 2]>::new();
    for y in 0..lattice.dims[1] {
        for x in 0..lattice.dims[0] {
            check_cancel(cancel)?;
            let vertices = [[x, y], [x + 1, y], [x + 1, y + 1], [x, y + 1]];
            let ids = vertices.map(|v| vertex_id(v, stride));
            let st = ids.map(|i| states[i]);
            let mut hits = [None; 4];
            for i in 0..4 {
                let j = (i + 1) % 4;
                let (free, blocked) = match (st[i], st[j]) {
                    (CellState::Free, CellState::Boundary) => (i, j),
                    (CellState::Boundary, CellState::Free) => (j, i),
                    _ => continue,
                };
                let key = [ids[i].min(ids[j]), ids[i].max(ids[j])];
                let node = if let Some(&v) = cache.get(&key) {
                    v
                } else {
                    let v = if let Some(p) = crossing(
                        lattice.point(vertices[free]),
                        lattice.point(vertices[blocked]),
                        ids[free],
                        ids[blocked],
                    )? {
                        let k = points.len();
                        push(&mut points, p)?;
                        push(&mut adjacency, [None; 2])?;
                        Some(k)
                    } else {
                        None
                    };
                    cache.insert(key, v);
                    v
                };
                hits[i] = node;
            }
            let mut connect = |a: usize, b: usize| -> Result<(), String> {
                if a == b {
                    return Ok(());
                }
                for (i, j) in [(a, b), (b, a)] {
                    if adjacency[i].contains(&Some(j)) {
                        continue;
                    }
                    let slot = adjacency[i]
                        .iter_mut()
                        .find(|x| x.is_none())
                        .ok_or("Frontera de offset ramificada")?;
                    *slot = Some(j);
                }
                Ok(())
            };
            if hits.iter().all(Option::is_some) {
                for i in 0..4 {
                    if st[i] == CellState::Free {
                        connect(hits[(i + 3) % 4].unwrap(), hits[i].unwrap())?;
                    }
                }
            } else if hits.iter().filter(|v| v.is_some()).count() == 2 {
                let mut it = hits.into_iter().flatten();
                connect(it.next().unwrap(), it.next().unwrap())?;
            }
        }
    }
    let mut paths = Vec::new();
    let mut seen = filled(points.len(), false)?;
    for open in [true, false] {
        for start in 0..points.len() {
            check_cancel(cancel)?;
            let degree = adjacency[start].iter().flatten().count();
            if seen[start] || degree == 0 || (open && degree != 1) {
                continue;
            }
            if paths.len() >= path_cap {
                return Err("Presupuesto de caminos de offset agotado".into());
            }
            let mut path = Vec::new();
            let mut previous = None;
            let mut current = start;
            loop {
                check_cancel(cancel)?;
                if path.len() >= point_cap {
                    return Err("Presupuesto de puntos de offset agotado".into());
                }
                push(&mut path, points[current])?;
                seen[current] = true;
                let next = adjacency[current]
                    .into_iter()
                    .flatten()
                    .find(|&n| Some(n) != previous);
                match next {
                    Some(n) if n == start => {
                        if path.len() >= point_cap {
                            return Err("Presupuesto de cierre de offset agotado".into());
                        }
                        push(&mut path, points[start])?;
                        break;
                    }
                    Some(n) if !seen[n] => {
                        previous = Some(current);
                        current = n;
                    }
                    _ => break,
                }
            }
            path.dedup();
            if path.len() >= 2 {
                push(&mut paths, path)?;
            }
        }
    }
    Ok(paths)
}

// Asignar remates a los contornos que realmente entraron en el plan.
// La distancia solo decide el orden de prueba, nunca acredita retirada.
fn recovery_before_contours(
    paths: &[ComplementPath],
    diameter: f64,
    max_checks: usize,
    cancel: &AtomicBool,
) -> Result<Option<Vec<usize>>, String> {
    let mut contours = Vec::new();
    for (index, path) in paths.iter().enumerate() {
        check_cancel(cancel)?;
        if matches!(path.kind, ComplementKind::Contour { .. }) {
            push(&mut contours, (index, path))?;
        }
    }
    if contours.is_empty()
        || !paths
            .iter()
            .any(|path| path.kind == ComplementKind::Recovery)
    {
        return Ok(None);
    }
    let mut before = filled(paths.len(), Vec::new())?;
    let mut moved = filled(paths.len(), false)?;
    let mut checks = 0;
    for (index, path) in paths.iter().enumerate() {
        check_cancel(cancel)?;
        if path.kind != ComplementKind::Recovery {
            continue;
        }
        let (a, b) = path
            .points
            .first()
            .zip(path.points.last())
            .ok_or("Remate sin trayectoria")?;
        let center = [(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5];
        let mut nearest = None;
        let mut distance = diameter;
        for &(contour_index, contour) in &contours {
            for edge in contour.points.windows(2) {
                if checks >= max_checks {
                    return Ok(None);
                }
                check_cancel(cancel)?;
                checks += 1;
                let candidate = point_segment_distance(center, edge[0], edge[1]);
                if candidate < distance {
                    distance = candidate;
                    nearest = Some(contour_index);
                }
            }
        }
        if let Some(contour_index) = nearest.filter(|&index_before| index_before < index) {
            push(&mut before[contour_index], index)?;
            moved[index] = true;
        }
    }
    if !moved.contains(&true) {
        return Ok(None);
    }
    let mut order = Vec::new();
    for (index, group) in before.into_iter().enumerate() {
        check_cancel(cancel)?;
        for recovery in group {
            push(&mut order, recovery)?;
        }
        if !moved[index] {
            push(&mut order, index)?;
        }
    }
    Ok(Some(order))
}

fn point_segment_distance(p: XY, a: XY, b: XY) -> f64 {
    let d = [b[0] - a[0], b[1] - a[1]];
    let l = d[0] * d[0] + d[1] * d[1];
    if l == 0.0 {
        return length(p, a);
    }
    let t = (((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / l).clamp(0.0, 1.0);
    length(p, [a[0] + t * d[0], a[1] + t * d[1]])
}

// Simplificar solo si la cuerda respeta la desviacion y se certifica
// geometricamente. Mantener subtramos seguros si la frontera se interrumpe.
fn certified_offset_chunks(
    path: &[XY],
    tolerance: f64,
    domain: &mut impl Domain,
    s: Settings,
    budget: &mut Budget,
    cancel: &AtomicBool,
) -> Result<Vec<Vec<XY>>, String> {
    if path.len() < 2 {
        return Ok(Vec::new());
    }
    let mut pending = Vec::new();
    push(&mut pending, (0, path.len() - 1))?;
    let mut chunks = Vec::new();
    let mut chunk = Vec::new();
    while let Some((lo, hi)) = pending.pop() {
        check_cancel(cancel)?;
        let mut largest = 0.0;
        let mut split = lo + (hi - lo) / 2;
        for j in lo + 1..hi {
            let d = point_segment_distance(path[j], path[lo], path[hi]);
            if d > largest {
                largest = d;
                split = j;
            }
        }
        let ok = largest <= tolerance
            && path[lo] != path[hi]
            && certify(domain, path[lo], path[hi], s, budget, cancel)?;
        if ok {
            if chunk.last() != Some(&path[lo]) {
                if chunk.len() > 1 {
                    push(&mut chunks, std::mem::take(&mut chunk))?;
                } else {
                    chunk.clear();
                }
                push(&mut chunk, path[lo])?;
            }
            push(&mut chunk, path[hi])?;
        } else if hi - lo > 1 {
            // DFS en orden de la curva. Nunca interpolar un segmento rechazado.
            push(&mut pending, (split, hi))?;
            push(&mut pending, (lo, split))?;
        } else if chunk.len() > 1 {
            push(&mut chunks, std::mem::take(&mut chunk))?;
        } else {
            chunk.clear();
        }
    }
    if chunk.len() > 1 {
        push(&mut chunks, chunk)?;
    }
    Ok(chunks)
}

fn contour_stops(points: &[XY]) -> Vec<usize> {
    let mut out = Vec::new();
    for (i, p) in points.windows(3).enumerate() {
        let u = unit(p[0], p[1]);
        let v = unit(p[1], p[2]);
        let angle = (u[0] * v[1] - u[1] * v[0])
            .atan2(u[0] * v[0] + u[1] * v[1])
            .abs();
        if angle > std::f64::consts::PI / 18.0 + 1e-8 {
            out.push(i + 1);
        }
    }
    // Fin de cadena; no se supone continuidad con la siguiente entrada.
    out.push(points.len() - 1);
    out
}

fn implicit_contour_layer(
    domain: &mut LevelMaterial<'_, '_>,
    bounds: Rect,
    reserve: f64,
    params: ComplementParameters,
    limits: ComplementLimits,
    turn: TurnParameters,
    radius: f64,
    policy: Option<ContinuationPolicy>,
    s: Settings,
    target: f64,
    budget: &mut Budget,
    counts: &mut ComplementCounts,
    result: &mut Vec<ComplementPath>,
    cancel: &AtomicBool,
) -> Result<(), String> {
    let chunks = offset_chunks(
        None, domain, bounds, reserve, params, limits, turn, radius, s, budget, counts, cancel,
    )?;
    run_chunks(
        0, false, domain, chunks, reserve, limits, policy, s, target, budget, counts, result,
        cancel,
    )
}

// Distancia aproximada a la frontera del centro admisible. Dos barridos
// propagan el punto protegido mas cercano. La distancia solo propone curvas;
// cada cuerda se vuelve a certificar contra la geometria de la capa.
fn concentric(
    l: &Lattice,
    states: &[CellState],
    pitch: f64,
    limits: ComplementLimits,
    cancel: &AtomicBool,
) -> Result<Vec<Vec<XY>>, String> {
    let [nx, ny] = l.dims;
    let w = nx + 1;
    if nx == 0 || ny == 0 {
        return Ok(Vec::new());
    }
    let dx = l.edges[0][1] - l.edges[0][0];
    let dy = l.edges[1][1] - l.edges[1][0];
    let mut paths = Vec::new();
    if pitch < 2. * dx.max(dy) || !states.contains(&CellState::Boundary) {
        return Ok(paths);
    }
    if states.len()
        != w.checked_mul(ny + 1)
            .ok_or("Dimensiones de anillos invalidas")?
    {
        return Err("Mapa de anillos incoherente".into());
    }
    let mut source = filled(states.len(), usize::MAX)?;
    let mut dist = filled(states.len(), f64::INFINITY)?;
    for (i, s) in states.iter().enumerate() {
        if i % 4096 == 0 {
            check_cancel(cancel)?;
        }
        if *s == CellState::Boundary {
            source[i] = i;
            dist[i] = 0.;
        }
    }
    for reverse in [false, true] {
        for j in 0..states.len() {
            if j % 4096 == 0 {
                check_cancel(cancel)?;
            }
            let i = if reverse { states.len() - 1 - j } else { j };
            if states[i] != CellState::Free {
                continue;
            }
            let x = i % w;
            let y = i / w;
            let mut relax = |k: usize| {
                let a = source[k];
                if a != usize::MAX {
                    let u = x.abs_diff(a % w) as f64 * dx;
                    let v = y.abs_diff(a / w) as f64 * dy;
                    let d = u * u + v * v;
                    if d < dist[i] {
                        dist[i] = d;
                        source[i] = a;
                    }
                }
            };
            if reverse && x < nx {
                relax(i + 1)
            }
            if !reverse && x > 0 {
                relax(i - 1)
            }
            if (reverse && y < ny) || (!reverse && y > 0) {
                let k = if reverse { i + w } else { i - w };
                relax(k);
                if x > 0 {
                    relax(k - 1)
                }
                if x < nx {
                    relax(k + 1)
                }
            }
        }
    }
    drop(source);
    for block in dist.chunks_mut(4096) {
        check_cancel(cancel)?;
        for d in block {
            *d = d.sqrt();
        }
    }
    let mut layer = filled(states.len(), CellState::Other)?;
    // Hasta tres bandas ademas del perfil final. Las zonas mas anchas
    // conservan las paralelas que cubren muestras exclusivas.
    for band in 1..=limits.max_contour_layers.saturating_sub(1).min(3) {
        let level = pitch * band as f64 + 0.5 * dx.min(dy);
        for (i, t) in layer.iter_mut().enumerate() {
            if i % 4096 == 0 {
                check_cancel(cancel)?;
            }
            *t = if states[i] == CellState::Other || !dist[i].is_finite() {
                CellState::Other
            } else if dist[i] > level {
                CellState::Free
            } else {
                CellState::Boundary
            };
        }
        let loops = offset_paths(
            l,
            &layer,
            limits.max_paths,
            limits.max_points_per_path,
            cancel,
            |a, b, ia, ib| {
                let da = dist[ia];
                let db = dist[ib];
                let t = ((da - level) / (da - db)).clamp(0.00001, 0.99999);
                Ok(Some(std::array::from_fn(|k| a[k] + t * (b[k] - a[k]))))
            },
        )?;
        if loops.is_empty() {
            break;
        }
        for p in loops {
            if p.len() > 3 && p.first() == p.last() && paths.len() < limits.max_paths {
                push(&mut paths, p)?;
            }
        }
    }
    paths.reverse();
    Ok(paths)
}

fn starts(p: &ComplementedLevel) -> usize {
    p.main.passes.iter().filter(|v| v.entry.is_some()).count()
        + p.complementary
            .iter()
            .filter(|v| matches!(v.access, ComplementAccess::Entry(_)))
            .count()
}
#[derive(Clone, Copy, PartialEq)]
struct OffsetVertex {
    guide: XY,
    near_model: XY,
}

// La reticula ampliada conserva la topologia. Solo buscar un centro mas
// cercano si la consulta con radio real encuentra la frontera del modelo.
fn nominal_offset_point(
    guide: XY,
    direction: XY,
    pad: f64,
    domain: &mut impl Domain,
    s: Settings,
    budget: &mut Budget,
    cancel: &AtomicBool,
) -> Result<XY, String> {
    let mut free = guide;
    let mut blocked = std::array::from_fn(|i| guide[i] + direction[i] * (2. * pad));
    if query(domain, blocked, blocked, s, budget, cancel)?.0 != CenterClass::ProtectedModel {
        return Ok(guide);
    }
    for _ in 0..10 {
        let middle = std::array::from_fn(|i| free[i] + (blocked[i] - free[i]) * 0.5);
        if middle == free || middle == blocked {
            break;
        }
        match query(domain, middle, middle, s, budget, cancel)? {
            (CenterClass::PossibleCut | CenterClass::Transit, true) => free = middle,
            (CenterClass::ProtectedModel, _) => blocked = middle,
            _ => return Ok(guide),
        }
    }
    // Evitar saltar una cresta protegida entre dos puntos admisibles.
    Ok(if certify(domain, guide, free, s, budget, cancel)? { free } else { guide })
}

fn refine_offset_path(
    vertices: &[OffsetVertex],
    domain: &mut impl Domain,
    s: Settings,
    budget: &mut Budget,
    cancel: &AtomicBool,
) -> Result<Vec<XY>, String> {
    let mut points = Vec::new();
    for vertex in vertices {
        push(&mut points, vertex.guide)?;
    }
    let closed = points.len() > 2 && points.first() == points.last();
    let count = points.len() - usize::from(closed);
    for i in 0..count {
        check_cancel(cancel)?;
        let OffsetVertex { guide, near_model } = vertices[i];
        if guide == near_model {
            continue;
        }
        let previous = if i == 0 { closed.then_some(count - 1) } else { Some(i - 1) };
        let next = if i + 1 == count { closed.then_some(0) } else { Some(i + 1) };
        for fraction in [1.0, 0.5, 0.25] {
            let p = if fraction == 1.0 {
                near_model
            } else {
                std::array::from_fn(|k| guide[k] + (near_model[k] - guide[k]) * fraction)
            };
            if let Some(j) = previous
                && (p == points[j] || !certify(domain, points[j], p, s, budget, cancel)?)
            {
                continue;
            }
            if let Some(j) = next
                && (p == points[j] || !certify(domain, p, points[j], s, budget, cancel)?)
            {
                continue;
            }
            points[i] = p;
            if closed && i == 0 {
                points[count] = p;
            }
            break;
        }
    }
    Ok(points)
}

fn offset_chunks(
    cache: Option<&mut RingCache>,
    domain: &mut LevelMaterial<'_, '_>,
    bounds: Rect,
    reserve: f64,
    params: ComplementParameters,
    limits: ComplementLimits,
    turn: TurnParameters,
    radius: f64,
    s: Settings,
    budget: &mut Budget,
    counts: &mut ComplementCounts,
    cancel: &AtomicBool,
) -> Result<Vec<Vec<XY>>, String> {
    let mut result = Vec::new();
    let refine = reserve == 0. && domain.uses_z_grid();
    let cap = limits.max_grid_cells - counts.grid_cells;
    let fine = params.contour_cell_mm * 0.5;
    let fine_cells = ((bounds.max[0] - bounds.min[0]) / fine).ceil().max(1.0)
        * ((bounds.max[1] - bounds.min[1]) / fine).ceil().max(1.0);
    // Refinar la capa final si cabe en el presupuesto restante. No consumir
    // el presupuesto de capas intermedias solo para refinar la primera.
    let step = if reserve == 0.0 && positive(fine) && fine_cells <= cap as f64 {
        fine
    } else {
        params.contour_cell_mm
    };
    let lattice = Lattice::new(bounds, step, cap, cancel)?;
    counts.grid_cells += lattice.cells.len();
    // Margen de construccion, no tolerancia de colision. El disco aumentado
    // ayuda a que las cuerdas del offset no invadan la frontera curva.
    let pad = (step * step / (4.0 * radius))
        .max(2.0 * turn.chord_error_mm)
        .max(0.015)
        + s.boundary_resolution_mm();
    if !positive(pad) {
        return Err("Margen de offset invalido".into());
    }
    let n = (lattice.dims[0] + 1)
        .checked_mul(lattice.dims[1] + 1)
        .ok_or("Vertices de offset fuera de rango")?;
    let mut states = Vec::new();
    states
        .try_reserve_exact(n)
        .map_err(|_| "Memoria insuficiente para offset")?;
    for y in 0..=lattice.dims[1] {
        for x in 0..=lattice.dims[0] {
            states.push(offset_state(
                domain,
                lattice.point([x, y]),
                pad,
                s,
                budget,
                cancel,
            )?);
        }
    }
    let paths = offset_paths(
        &lattice,
        &states,
        limits.max_paths - counts.attempted,
        limits.max_points_per_path,
        cancel,
        |mut free, mut blocked, _, _| {
            let direction = unit(free, blocked);
            for _ in 0..12 {
                check_cancel(cancel)?;
                let mid = std::array::from_fn(|i| free[i] + (blocked[i] - free[i]) * 0.5);
                if mid == free || mid == blocked {
                    break;
                }
                match offset_state(domain, mid, pad, s, budget, cancel)? {
                    CellState::Free => free = mid,
                    CellState::Boundary => blocked = mid,
                    CellState::Other => return Ok(None),
                }
            }
            let near_model = if refine {
                nominal_offset_point(free, direction, pad, domain, s, budget, cancel)?
            } else {
                free
            };
            Ok(Some(OffsetVertex { guide: free, near_model }))
        },
    )?;
    counts.contour_layers += 1;
    let mut refined_points = 0;
    for vertices in paths {
        let path = refine_offset_path(&vertices, domain, s, budget, cancel)?;
        refined_points += vertices.iter().zip(&path).filter(|(v, p)| v.guide != **p).count();
        let chunks = certified_offset_chunks(
            &path,
            (turn.chord_error_mm * 0.2).min(pad * 0.25),
            domain,
            s,
            budget,
            cancel,
        )?;
        if chunks.is_empty() {
            counts.not_certified += 1;
        }

        for chunk in chunks {
            push(&mut result, chunk)?;
        }
    }
    if refine {
        trace_line(format_args!("CONTOUR_REFINE points={refined_points} chunks={}", result.len()));
    }
    // Limitar la memoria adicional del campo de distancias opcional.
    if let Some(cache) = cache
        && !result.is_empty()
        && states.len() <= 2_000_000
    {
        cache.field = Some((lattice, states));
        for path in &result {
            check_cancel(cancel)?;
            let mut copy = Vec::new();
            copy.try_reserve_exact(path.len())
                .map_err(|_| "Sin memoria para perfil base")?;
            copy.extend_from_slice(path);
            push(&mut cache.base, copy)?;
        }
    }
    Ok(result)
}
fn run_chunks(
    rings: usize,
    order_regions: bool,
    domain: &mut LevelMaterial<'_, '_>,
    chunks: Vec<Vec<XY>>,
    reserve: f64,
    limits: ComplementLimits,
    policy: Option<ContinuationPolicy>,
    s: Settings,
    target: f64,
    budget: &mut Budget,
    counts: &mut ComplementCounts,
    result: &mut Vec<ComplementPath>,
    cancel: &AtomicBool,
) -> Result<(), String> {
    if rings > chunks.len() {
        return Err("Recuento de anillos invalido".into());
    }
    let mut is_ring = filled(chunks.len(), false)?;
    is_ring[..rings].fill(true);
    is_ring.reverse();
    let mut pending = chunks;
    pending.reverse();
    // Un ciclo admite cualquier vertice inicial. Elegir la siguiente region
    // desde el ultimo barrido real antes de certificar el enlace o la entrada.
    while !pending.is_empty() {
        check_cancel(cancel)?;
        let mut next = pending.len() - 1;
        let mut vertex = 0;
        if order_regions
            && pending.len() <= 128
            && let Some([_, from]) = domain.last_motion()
        {
            let mut best = f64::INFINITY;
            for (i, p) in pending.iter().enumerate() {
                let n = if p.len() > 3 && p.first() == p.last() {
                    p.len() - 1
                } else {
                    1
                };
                for (j, &q) in p.iter().take(n).enumerate() {
                    if j % 1024 == 0 {
                        check_cancel(cancel)?
                    }
                    let cost = length(from, q);
                    if cost < best {
                        best = cost;
                        next = i;
                        vertex = j;
                    }
                }
            }
        }
        let added_ring = is_ring.swap_remove(next);
        let before = result.len();
        let mut chunk = pending.swap_remove(next);
        if vertex != 0 {
            chunk = rotate_cycle(&chunk, vertex, false)?;
        }
        let kind = ComplementKind::Contour {
            radial_reserve_mm: reserve,
        };
        if evaluate_path(
            domain, &chunk, kind, None, policy, s, target, limits, budget, counts, result, cancel,
        )? == Outcome::NoEntry
        {
            // El segundo sentido sustituye al primer intento.
            counts.entry_not_found -= 1;
            chunk.reverse();
            evaluate_path(
                domain, &chunk, kind, None, policy, s, target, limits, budget, counts, result,
                cancel,
            )?;
        }
        if added_ring && result.len() > before {
            counts.executed_rings += 1;
        }
    }
    Ok(())
}

// Seleccionar segmentos cortos de la reticula secundaria por muestras de
// residual nominal sin resolver, no por el material inicial de cada fila.
// Un centro candidato puede alcanzar la muestra solo dentro de su disco;
// la seleccion no prueba acceso ni elimina el residual si no se ejecuta.
fn localized_graph(
    graph: &PassGraph,
    targets: &[XY],
    radius: f64,
    cap: usize,
    cancel: &AtomicBool,
) -> Result<PassGraph, String> {
    use super::passes::{PassAxis, PassInterval, PassRow};
    use std::collections::BTreeMap;
    if !positive(radius) {
        return Err("Radio residual invalido".into());
    }
    let axis = match graph.axis {
        PassAxis::X => 0,
        PassAxis::Y => 1,
    };
    let mut spans = BTreeMap::<[usize; 2], Vec<[f64; 2]>>::new();
    for &p in targets {
        check_cancel(cancel)?;
        let a = p[axis];
        let b = p[1 - axis];
        let first = graph.rows.partition_point(|r| r.across_mm < b - radius);
        let last = graph.rows.partition_point(|r| r.across_mm <= b + radius);
        let mut best: Option<(f64, [usize; 2], f64)> = None;
        for i in first..last {
            check_cancel(cancel)?;
            let row = &graph.rows[i];
            for (j, iv) in row.intervals.iter().enumerate() {
                if !iv.possible_cut {
                    continue;
                }
                let q = a.clamp(iv.along_mm[0], iv.along_mm[1]);
                let d = (q - a).hypot(row.across_mm - b);
                if d >= radius || best.as_ref().is_some_and(|x| x.0 <= d) {
                    continue;
                }
                best = Some((d, [i, j], q));
            }
        }
        if let Some((_, key, q)) = best {
            let iv = graph.rows[key[0]].intervals[key[1]].along_mm;
            let range = [iv[0].max(q - radius * 0.5), iv[1].min(q + radius * 0.5)];
            if range[1] > range[0] {
                push(spans.entry(key).or_default(), range)?;
            }
        }
    }
    let mut rows = Vec::<PassRow>::new();
    let mut used = 0;
    for ([i, _], mut intervals) in spans {
        check_cancel(cancel)?;
        intervals.sort_by(|a, b| a[0].total_cmp(&b[0]));
        if rows
            .last()
            .is_none_or(|r| r.across_mm != graph.rows[i].across_mm)
        {
            push(
                &mut rows,
                PassRow {
                    across_mm: graph.rows[i].across_mm,
                    intervals: Vec::new(),
                    uncertified: Vec::new(),
                },
            )?;
        }
        let row = rows.last_mut().unwrap();
        for span in intervals {
            check_cancel(cancel)?;
            if let Some(last) = row.intervals.last_mut() {
                if span[0] <= last.along_mm[1] {
                    last.along_mm[1] = last.along_mm[1].max(span[1]);
                    continue;
                }
            }
            if used >= cap {
                return Err("Presupuesto de tramos residuales agotado".into());
            }
            used += 1;
            push(
                &mut row.intervals,
                PassInterval {
                    along_mm: span,
                    possible_cut: true,
                },
            )?;
        }
    }
    Ok(PassGraph {
        axis: graph.axis,
        pitch_mm: graph.pitch_mm,
        rows,
        edges: Vec::new(),
        queries: 0,
    })
}

// Orden y parametros de chooseSlice() del laboratorio. El paso nominal
// sigue siendo el objetivo de carga aunque se use una densidad de 0.8.
// roundTentative/replaySlice del laboratorio. El borrador nunca modifica el
// material confirmado del candidato original. Solo se redondean dos rectas
// contiguas a Z final, sin unir fases/reservas ni tocar descensos XYZ.
#[derive(Clone, Copy)]
struct LabRounding {
    pitch: f64,
    scale: f64,
    turn: TurnParameters,
}
struct LabFillet {
    points: Vec<XY>,
    radius: f64,
}
fn lab_angle(a: XY, b: XY, c: XY) -> f64 {
    let u = unit(a, b);
    let v = unit(b, c);
    (u[0] * v[1] - u[1] * v[0]).atan2(u[0] * v[0] + u[1] * v[1])
}
fn lab_fillet(
    a: XY,
    b: XY,
    c: XY,
    r: LabRounding,
    cap: usize,
    domain: &mut impl Domain,
    s: Settings,
    budget: &mut Budget,
    cancel: &AtomicBool,
) -> Result<Option<LabFillet>, String> {
    use std::f64::consts::PI;
    check_cancel(cancel)?;
    let l0 = length(a, b);
    let l1 = length(b, c);
    if !positive(l0) || !positive(l1) {
        return Ok(None);
    }
    let t = lab_angle(a, b, c);
    let angle = t.abs();
    if !angle.is_finite() || angle < PI / 3.0 - 1e-10 || angle > PI - 0.01 {
        return Ok(None);
    }
    let tangent = (angle * 0.5).tan();
    let u = unit(a, b);
    let v = unit(b, c);
    // Igual que roundTentative: radio preferente pitch/2, recorte <=45%
    // de cada tramo, hasta cuatro intentos reduciendo R a la mitad. El
    // minimo de radio de LaguCAM prevalece sobre el minimo del HTML.
    let floor = r.turn.min_radius_mm.max(r.pitch / 32.0);
    let mut rad = (r.pitch * 0.5 * r.scale)
        .min(0.45 * l0 / tangent)
        .min(0.45 * l1 / tangent);
    for _ in 0..4 {
        check_cancel(cancel)?;
        if !positive(rad) || rad < floor {
            break;
        }
        let trim = rad * tangent;
        let from = [b[0] - u[0] * trim, b[1] - u[1] * trim];
        let to = [b[0] + v[0] * trim, b[1] + v[1] * trim];
        let center = [
            from[0] - u[1] * t.signum() * rad,
            from[1] + u[0] * t.signum() * rad,
        ];
        let start = (from[1] - center[1]).atan2(from[0] - center[0]);
        // Cuerdas como movimientos reales, igual que los otros giros Rust.
        // Respetar ademas la flecha y el paso angular de esos giros.
        let step =
            (4.0 * (r.turn.chord_error_mm / (2.0 * rad)).min(1.0).sqrt().asin()).min(PI / 18.0);
        let n = 8.0_f64
            .max((rad * angle / 0.12).ceil())
            .max((angle / step).ceil());
        if n.is_finite() && n < usize::MAX as f64 && n <= cap.saturating_sub(1) as f64 {
            let n = n as usize;
            let mut points = Vec::new();
            push(&mut points, from)?;
            for i in 1..=n {
                check_cancel(cancel)?;
                let a = start + t * (i as f64 / n as f64);
                let p = if i == n {
                    to
                } else {
                    [center[0] + rad * a.cos(), center[1] + rad * a.sin()]
                };
                push(&mut points, p)?;
            }
            // No cambiar la geometria original si una cuerda, el recorte o
            // el limite axial no se pueden certificar.
            if points.iter().flatten().all(|x| x.is_finite())
                && length(a, from) > 1e-6
                && length(to, c) > 1e-6
                && points.windows(2).all(|w| length(w[0], w[1]) > 1e-6)
                && certify(domain, a, from, s, budget, cancel)?
                && path_certified(domain, &points, s, budget, cancel)?
                && certify(domain, to, c, s, budget, cancel)?
            {
                return Ok(Some(LabFillet {
                    points,
                    radius: rad,
                }));
            }
        }
        rad *= 0.5;
    }
    Ok(None)
}

// No redondear el cierre a traves de una entrada o de otra fase. El primer
// y el ultimo punto de cada polilinea se conservan en este paso.
fn lab_round_polyline(
    points: &mut Vec<XY>,
    r: LabRounding,
    cap: usize,
    domain: &mut impl Domain,
    s: Settings,
    budget: &mut Budget,
    cancel: &AtomicBool,
) -> Result<usize, String> {
    if points.len() < 3 {
        return Ok(0);
    }
    let mut out = Vec::new();
    push(&mut out, points[0])?;
    let mut edits = 0;
    for i in 1..points.len() - 1 {
        check_cancel(cancel)?;
        let a = *out.last().unwrap();
        let b = points[i];
        let c = points[i + 1];
        // Reservar sitio para el resto del recorrido sin redondear.
        let remaining = points.len() - i - 1;
        let available = cap.saturating_sub(out.len()).saturating_sub(remaining);
        if let Some(arc) = lab_fillet(a, b, c, r, available, domain, s, budget, cancel)? {
            for q in arc.points {
                push(&mut out, q)?;
            }
            edits += 1;
        } else {
            push(&mut out, b)?;
        }
    }
    push(&mut out, *points.last().unwrap())?;
    if edits > 0 {
        if out.len() > cap || !path_certified(domain, &out, s, budget, cancel)? {
            return Ok(0);
        }
        *points = out;
    }
    Ok(edits)
}

// En el HTML el ataque lateral a Z final es una recta separada de entry.
// En Rust vive en EntryPath. No redondear el descenso, rampa ni helice.
fn lab_round_entry(
    entry: &mut EntryPath,
    points: &mut [XY],
    r: LabRounding,
    cap: usize,
    domain: &mut impl Domain,
    s: Settings,
    budget: &mut Budget,
    cancel: &AtomicBool,
) -> Result<usize, String> {
    if entry.kind != EntryKind::Lateral
        || entry.points.len().checked_sub(entry.level_start) != Some(2)
        || points.len() < 2
    {
        return Ok(0);
    }
    let a = entry.points[entry.level_start];
    let end = entry.points[entry.level_start + 1];
    let b = [end[0], end[1]];
    if b != points[0] || a[2] != end[2] {
        return Err("Ataque lateral discontinuo al redondear".into());
    }
    let available = cap.saturating_sub(entry.points.len() - 1);
    let Some(arc) = lab_fillet(
        [a[0], a[1]],
        b,
        points[1],
        r,
        available,
        domain,
        s,
        budget,
        cancel,
    )?
    else {
        return Ok(0);
    };
    let last = entry.points.len() - 1;
    entry.points.pop();
    entry.stop_at.retain(|&i| i < last);
    for p in &arc.points {
        push(&mut entry.points, [p[0], p[1], end[2]])?;
    }
    points[0] = *arc.points.last().unwrap();
    Ok(1)
}

// Sustituir los dos quiebros de un enlace recto con parada por las mismas
// transiciones tangentes de roundTentative. Si uno no se puede resolver,
// conservar el enlace con parada original, sin etiquetarlo como tangente.
fn lab_round_stopped(
    previous: [XY; 2],
    link: [XY; 2],
    next: [XY; 2],
    r: LabRounding,
    cap: usize,
    domain: &mut impl Domain,
    s: Settings,
    budget: &mut Budget,
    cancel: &AtomicBool,
) -> Result<Option<TangentLink>, String> {
    if previous[1] != link[0]
        || link[1] != next[0]
        || !positive(length(previous[0], previous[1]))
        || !positive(length(link[0], link[1]))
        || !positive(length(next[0], next[1]))
    {
        return Err("Enlace con parada discontinuo al redondear".into());
    }
    let mut points = Vec::new();
    let mut radius = f64::INFINITY;
    let mut arcs = 0;
    for [a, b, c] in [[previous[0], link[0], link[1]], [link[0], link[1], next[1]]] {
        if lab_angle(a, b, c).abs() <= 1e-9 {
            push(&mut points, b)?;
            continue;
        }
        let Some(fillet) = lab_fillet(
            a,
            b,
            c,
            r,
            cap.saturating_sub(points.len()),
            domain,
            s,
            budget,
            cancel,
        )?
        else {
            return Ok(None);
        };
        radius = radius.min(fillet.radius);
        arcs += 1;
        for p in fillet.points {
            push(&mut points, p)?;
        }
    }
    // Cada recorte sobre la recta del enlace es <=45%, por lo que queda
    // longitud positiva entre los dos arcos. Certificar tambien ese tramo.
    if arcs == 0 || points.len() > cap || !path_certified(domain, &points, s, budget, cancel)? {
        return Ok(None);
    }
    let length_mm: f64 = points.windows(2).map(|w| length(w[0], w[1])).sum();
    if !positive(length_mm) || length_mm > r.turn.max_link_length_mm {
        return Ok(None);
    }
    Ok(Some(TangentLink {
        points,
        radius_mm: Some(radius),
        arc_count: arcs,
        stop_at_ends: false,
        length_mm,
    }))
}

fn lab_round_tentative(
    plan: &mut ComplementedLevel,
    r: LabRounding,
    domain: &mut LevelMaterial<'_, '_>,
    s: Settings,
    entry_limits: EntryLimits,
    turn_limits: TurnLimits,
    limits: ComplementLimits,
    budget: &mut Budget,
    cancel: &AtomicBool,
) -> Result<usize, String> {
    let mut edits = 0;
    for p in &mut plan.main.passes {
        check_cancel(cancel)?;
        if let Some(e) = &mut p.entry {
            edits += lab_round_entry(
                e,
                &mut p.points,
                r,
                entry_limits.max_points_per_entry,
                domain,
                s,
                budget,
                cancel,
            )?;
        }
    }
    for i in 0..plan.complementary.len() {
        check_cancel(cancel)?;
        // El enlace con parada solo existe en recuperacion sin contorno;
        // por tanto ambos tramos usan la reserva original. No atravesar
        // una transicion de offset o de fase de acabado.
        let stopped = match &plan.complementary[i].access {
            ComplementAccess::StoppedLink { points, .. } => Some(*points),
            _ => None,
        };
        if let Some(link) = stopped {
            let same_phase = if i == 0 {
                plan.complementary[i].kind == ComplementKind::Recovery && !plan.contour_enabled
            } else {
                plan.complementary[i - 1].kind == plan.complementary[i].kind
            };
            if same_phase {
                let previous = if i == 0 {
                    plan.main.passes.last().map(|p| p.points)
                } else {
                    let p = &plan.complementary[i - 1].points;
                    Some([p[p.len() - 2], p[p.len() - 1]])
                };
                let p = &plan.complementary[i].points;
                if let Some(previous) = previous {
                    if let Some(rounded) = lab_round_stopped(
                        previous,
                        link,
                        [p[0], p[1]],
                        r,
                        turn_limits.max_points_per_link,
                        domain,
                        s,
                        budget,
                        cancel,
                    )? {
                        let from = rounded.points[0];
                        let to = *rounded.points.last().unwrap();
                        edits += rounded.arc_count;
                        if i == 0 {
                            plan.main.passes.last_mut().unwrap().points[1] = from;
                        } else {
                            *plan.complementary[i - 1].points.last_mut().unwrap() = from;
                        }
                        let p = &mut plan.complementary[i];
                        p.points[0] = to;
                        // No se conserva una prueba de vacio anterior: el
                        // replay la obtiene de nuevo del material real.
                        p.access = ComplementAccess::Link {
                            link: rounded,
                            nominal_clear: false,
                        };
                    }
                }
            }
        }
        let p = &mut plan.complementary[i];
        let kind = p.kind;
        let mut round = |m: &mut LevelMaterial<'_, '_>| -> Result<usize, String> {
            let mut n = 0;
            if let ComplementAccess::Entry(e) = &mut p.access {
                n += lab_round_entry(
                    e,
                    &mut p.points,
                    r,
                    entry_limits.max_points_per_entry,
                    m,
                    s,
                    budget,
                    cancel,
                )?;
            }
            n += lab_round_polyline(
                &mut p.points,
                r,
                limits.max_points_per_path,
                m,
                s,
                budget,
                cancel,
            )?;
            Ok(n)
        };
        edits += match kind {
            ComplementKind::Recovery => round(domain)?,
            ComplementKind::Contour { radial_reserve_mm } => {
                domain.with_radial_reserve(radial_reserve_mm, round)?
            }
        };
    }
    if edits > 0 {
        // Recalcular paradas interiores reales y finales. Los accesos con
        // parada que sobreviven mantienen sus dos paradas explicitas.
        for i in 0..plan.complementary.len() {
            check_cancel(cancel)?;
            let connected = plan
                .complementary
                .get(i + 1)
                .is_some_and(|p| !matches!(&p.access, ComplementAccess::Entry(_)));
            let p = &mut plan.complementary[i];
            p.stop_at = contour_stops(&p.points);
            if connected {
                p.stop_at.pop();
            }
        }
    }
    Ok(edits)
}

fn lab_replay_entry(
    e: &EntryPath,
    start: XY,
    domain: &mut impl Domain,
    s: Settings,
    budget: &mut Budget,
    cancel: &AtomicBool,
) -> Result<Option<Vec<XY>>, String> {
    let Some(first) = e.points.get(e.level_start) else {
        return Err("Entrada sin nivel final al reevaluar".into());
    };
    if e.points.last().map(|p| [p[0], p[1]]) != Some(start) {
        return Err("Entrada discontinua al reevaluar".into());
    }
    if !entry_certified(e, domain, s, budget, cancel)? {
        return Ok(None);
    }
    // Una entrada lateral/aire debe seguir libre DESPUES de los cambios
    // anteriores, no basta con que lo fuera en la trayectoria original.
    if matches!(e.kind, EntryKind::Air | EntryKind::Lateral)
        && !empty_at(domain, [first[0], first[1]], s, budget, cancel)?
    {
        return Ok(None);
    }
    let mut prefix = Vec::new();
    for p in &e.points[e.level_start..] {
        check_cancel(cancel)?;
        push(&mut prefix, [p[0], p[1]])?;
    }
    Ok(Some(prefix))
}
fn lab_replay_link(
    points: &[XY],
    end: XY,
    domain: &mut LevelMaterial<'_, '_>,
    s: Settings,
    budget: &mut Budget,
    cancel: &AtomicBool,
) -> Result<bool, String> {
    if points.last() != Some(&end)
        || points.first().copied() != domain.last_confirmed_motion().map(|p| p[1])
    {
        return Err("Enlace discontinuo al reevaluar".into());
    }
    // Tambien el enlace de un solo punto requiere certificacion.
    if points.len() == 1 {
        return certify(domain, end, end, s, budget, cancel);
    }
    path_certified(domain, points, s, budget, cancel)
}

fn lab_replay_complement(
    p: &mut ComplementPath,
    domain: &mut LevelMaterial<'_, '_>,
    s: Settings,
    target: f64,
    attack_limit: f64,
    limits: ComplementLimits,
    turn_limits: TurnLimits,
    counts: &mut ComplementCounts,
    previews: &mut usize,
    budget: &mut Budget,
    capture: Option<&mut FeedCapture>,
    cancel: &AtomicBool,
) -> Result<bool, String> {
    if !path_certified(domain, &p.points, s, budget, cancel)? {
        return Ok(false);
    }
    let end = p.points[0];
    let (mut actual, start) = match &mut p.access {
        ComplementAccess::Entry(e) => {
            let Some(prefix) = lab_replay_entry(e, end, domain, s, budget, cancel)? else {
                return Ok(false);
            };
            (prefix, PathStart::AssumeEntry)
        }
        access => {
            let (points, nominal_clear, stopped): (&[XY], &mut bool, bool) = match access {
                ComplementAccess::Link {
                    link,
                    nominal_clear,
                } => (&link.points, nominal_clear, false),
                ComplementAccess::StoppedLink {
                    points,
                    nominal_clear,
                } => (points, nominal_clear, true),
                ComplementAccess::Entry(_) => unreachable!(),
            };
            if !lab_replay_link(points, end, domain, s, budget, cancel)? {
                return Ok(false);
            }
            let mut clear = true;
            for w in points.windows(2) {
                check_cancel(cancel)?;
                if !domain.nominal_material_clear(w[0], w[1], cancel)? {
                    clear = false;
                    break;
                }
            }
            if *previews >= limits.max_previews || *previews >= turn_limits.max_previews {
                return Err("Presupuesto de reevaluacion de enlaces agotado".into());
            }
            *previews += 1;
            let report = domain.preview_path(points, PathStart::Continue, cancel)?;
            if clear && report.removed_estimate_mm2 > 0.0 {
                return Err("Inconsistencia de vacio en reevaluacion".into());
            }
            if !clear && report.removed_estimate_mm2 > attack_limit {
                return Ok(false);
            }
            *nominal_clear = clear;
            if clear {
                counts.void_links += 1;
            } else {
                counts.attack_links += 1;
            }
            if stopped {
                counts.stopped_links += 1;
            }
            let mut prefix = Vec::new();
            for &q in points {
                push(&mut prefix, q)?;
            }
            (prefix, PathStart::Continue)
        }
    };
    for &q in &p.points[1..] {
        push(&mut actual, q)?;
    }
    let report = domain.commit_path(&actual, start, cancel)?;
    p.metrics = metrics(&report, target, cancel)?;
    if let Some(capture) = capture {
        capture.record(&report, &actual, start, target, cancel)?;
    }
    Ok(true)
}

// replaySlice: reevaluar el recorrido COMPLETO, en el orden de ejecucion,
// sobre una reticula nueva. El residual y la carga se vuelven a calcular;
// no copiar la retirada del plan anterior ni retocar solamente el dibujo.
fn lab_replay_main(
    main: &mut AccessiblePlan,
    domain: &mut LevelMaterial<'_, '_>,
    s: Settings,
    target: f64,
    budget: &mut Budget,
    mut capture: Option<&mut FeedCapture>,
    cancel: &AtomicBool,
) -> Result<bool, String> {
    if domain.areas() != main.initial_material {
        return Err("Material inicial distinto al reevaluar".into());
    }
    for p in &mut main.passes {
        check_cancel(cancel)?;
        if !path_certified(domain, &p.points, s, budget, cancel)? {
            return Ok(false);
        }
        let (mut actual, start) = match (&p.entry, &p.link_from_previous) {
            (Some(e), None) => {
                let Some(prefix) = lab_replay_entry(e, p.points[0], domain, s, budget, cancel)?
                else {
                    return Ok(false);
                };
                (prefix, PathStart::AssumeEntry)
            }
            (None, Some(link)) => {
                if !lab_replay_link(&link.points, p.points[0], domain, s, budget, cancel)? {
                    return Ok(false);
                }
                if link.stop_at_ends
                    && !domain.transverse_clear(link.points[0], p.points[0], cancel)?
                {
                    return Ok(false);
                }
                let mut prefix = Vec::new();
                for &q in &link.points {
                    push(&mut prefix, q)?;
                }
                (prefix, PathStart::Continue)
            }
            _ => return Err("Pasada sin acceso unico al reevaluar".into()),
        };
        push(&mut actual, p.points[1])?;
        let report = domain.commit_path(&actual, start, cancel)?;
        p.metrics = metrics(&report, target, cancel)?;
        if let Some(capture) = capture.as_deref_mut() {
            capture.record(&report, &actual, start, target, cancel)?;
        }
    }
    main.remaining_at_level = domain.areas();
    Ok(true)
}

fn lab_replay_slice(
    plan: &mut ComplementedLevel,
    domain: &mut LevelMaterial<'_, '_>,
    s: Settings,
    target: f64,
    attack_limit: f64,
    limits: ComplementLimits,
    turn_limits: TurnLimits,
    budget: &mut Budget,
    mut capture: Option<&mut FeedCapture>,
    cancel: &AtomicBool,
) -> Result<bool, String> {
    if !lab_replay_main(
        &mut plan.main,
        domain,
        s,
        target,
        budget,
        capture.as_deref_mut(),
        cancel,
    )? {
        return Ok(false);
    }
    plan.counts.void_links = 0;
    plan.counts.attack_links = 0;
    plan.counts.stopped_links = 0;
    let mut previews = 0;
    let counts = &mut plan.counts;
    for p in &mut plan.complementary {
        check_cancel(cancel)?;
        let kind = p.kind;
        let mut replay = |m: &mut LevelMaterial<'_, '_>| {
            lab_replay_complement(
                p,
                m,
                s,
                target,
                attack_limit,
                limits,
                turn_limits,
                &mut *counts,
                &mut previews,
                budget,
                capture.as_deref_mut(),
                cancel,
            )
        };
        let valid = match kind {
            ComplementKind::Recovery => replay(domain)?,
            ComplementKind::Contour { radial_reserve_mm } => {
                domain.with_radial_reserve(radial_reserve_mm, replay)?
            }
        };
        if !valid {
            return Ok(false);
        }
    }
    plan.remaining = domain.areas();
    plan.after_recovery = plan.remaining;
    plan.residual = domain.residual_breakdown(limits.max_residual_samples, cancel)?;
    plan.rounding_replay_previews = previews;
    check_cancel(cancel)?;
    Ok(true)
}

// Cache exclusivamente local a una llamada de plan_complemented_level.
// Los grafos dependen del material inicial, Z, dominio y parametros del nivel,
// no del material privado barrido por cada candidato. Las dos densidades se
// recorren consecutivamente: descartar la anterior antes de construir otra.
#[derive(Default)]
struct RingCache {
    field: Option<(Lattice, Vec<CellState>)>,
    base: Vec<Vec<XY>>,
    rings: Vec<Vec<XY>>,
}
#[derive(Default)]
struct CandidateGraphs {
    slot: Option<XY>,
    cache: RingCache,
    rings: bool,
    primary_only: bool,
    transverse: usize,
    support: bool,
    main: Option<(f64, PassGraph)>,
    recovery: Option<(f64, PassGraph)>,
}

fn cached_pass_graph<'a>(
    slot: &'a mut Option<(f64, PassGraph)>,
    step_percent: f64,
    cancel: &AtomicBool,
    build: impl FnOnce() -> Result<PassGraph, String>,
) -> Result<(&'a PassGraph, bool), String> {
    check_cancel(cancel)?;
    let reused = slot.as_ref().is_some_and(|(key, _)| *key == step_percent);
    if !reused {
        // No retener dos grafos principales grandes durante la reconstruccion.
        *slot = None;
        let graph = build()?;
        check_cancel(cancel)?;
        *slot = Some((step_percent, graph));
    }
    let (_, graph) = slot.as_ref().ok_or("Cache de grafo Z incoherente")?;
    Ok((graph, reused))
}

// Mover solo cadenas completas independientes. Mantener el primer y ultimo
// acceso para no romper enlaces con otros grupos. No invertir el corte.
#[derive(Clone, Copy)]
struct RouteChain {
    first: usize,
    end: usize,
    start: XY,
    finish: XY,
    lo: XY,
    hi: XY,
}
impl RouteChain {
    fn include(&mut self, p: XY) {
        for k in 0..2 {
            self.lo[k] = self.lo[k].min(p[k]);
            self.hi[k] = self.hi[k].max(p[k]);
        }
        self.finish = p;
    }
    fn separate(&self, b: &Self, margin: f64) -> bool {
        (0..2).any(|k| self.hi[k] + margin < b.lo[k] || b.hi[k] + margin < self.lo[k])
    }
}
fn shorten_transfers<T>(
    paths: &mut [T],
    margin: f64,
    cancel: &AtomicBool,
    describe: impl Fn(&T) -> (Option<&EntryPath>, &[XY], &[XY]),
) -> Result<(), String> {
    let mut chains: Vec<RouteChain> = Vec::new();
    for (i, p) in paths.iter().enumerate() {
        check_cancel(cancel)?;
        let (entry, link, points) = describe(p);
        if let Some(e) = entry {
            let a = e.points.first().ok_or("Entrada sin origen")?;
            let start = [a[0], a[1]];
            let mut chain = RouteChain {
                first: i,
                end: i,
                start,
                finish: start,
                lo: start,
                hi: start,
            };
            for q in &e.points {
                chain.include([q[0], q[1]]);
            }
            push(&mut chains, chain)?;
        }
        if let Some(chain) = chains.last_mut() {
            chain.end = i + 1;
            for &q in link.iter().chain(points) {
                chain.include(q);
            }
        }
    }
    let travel = |a: RouteChain, b: RouteChain| length(a.finish, b.start);
    for _ in 0..3 {
        let mut changed = false;
        for i in 1..chains.len().saturating_sub(2) {
            check_cancel(cancel)?;
            let (mut gain, mut best) = (1e-6, i);
            let (a, b) = (chains[i - 1], chains[i]);
            for j in i + 1..(i + 32).min(chains.len() - 1) {
                let c = chains[j];
                if !c.separate(&b, margin) || !(i + 1..j).all(|k| c.separate(&chains[k], margin)) {
                    continue;
                }
                let (u, v) = (chains[j - 1], chains[j + 1]);
                let saving = travel(a, b) + travel(u, c) + travel(c, v)
                    - travel(a, c)
                    - travel(c, b)
                    - travel(u, v);
                if saving > gain {
                    gain = saving;
                    best = j;
                }
            }
            if best > i {
                let first = chains[i].first;
                let last = chains[best].end;
                let n = last - chains[best].first;
                paths[first..last].rotate_right(n);
                chains[i..=best].rotate_right(1);
                chains[i].first = first;
                chains[i].end = first + n;
                for c in &mut chains[i + 1..=best] {
                    c.first += n;
                    c.end += n;
                }
                changed = true;
            }
        }
        if !changed {
            break;
        }
    }
    Ok(())
}

/// Diagnostico pasivo del primer incumplimiento en el barrido real.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct SlotHit {
    pub(crate) point: XY,
    pub(crate) block: usize,
    pub(crate) sample: usize,
    pub(crate) window_mm: f64,
    pub(crate) mean_ratio: f64,
}

/// Mascara nominal del modelo a la cota, sin expandir por el radio.
/// Se transfiere solo cuando se agotan los candidatos; no interviene en el CAM.
pub(crate) struct SlotMask {
    pub(crate) origin: XY,
    pub(crate) step: XY,
    pub(crate) dims: [usize; 2],
    pub(crate) protected: Vec<bool>,
}

/// Candidato rechazado. No se convierte en movimientos neutros ni en material.
pub(crate) struct SlotPreview {
    pub(crate) z_mm: f64,
    pub(crate) diameter_mm: f64,
    pub(crate) candidate: usize,
    pub(crate) hit: SlotHit,
    pub(crate) schedule: FeedSchedule,
    pub(crate) mask: Option<SlotMask>,
}
impl SlotPreview {
    /// Reconstruye la misma ventana geometrica, recortando la primera muestra.
    /// No une entradas independientes ni modifica ninguna decision del detector.
    pub(crate) fn window_segments(&self, cancel: &AtomicBool) -> Result<Vec<[XY; 2]>, String> {
        let mut remaining = self.hit.window_mm;
        let mut segments = Vec::new();
        for bi in (0..=self.hit.block).rev() {
            let block = &self.schedule.blocks[bi];
            let end = if bi == self.hit.block { self.hit.sample + 1 } else { block.samples.len() };
            for sample in block.samples[..end].iter().rev() {
                check_cancel(cancel)?;
                let [a, b] = sample.points_mm;
                let len = length(a, b);
                if len == 0. { continue; }
                let take = remaining.min(len);
                let start = if take == len { a } else {
                    std::array::from_fn(|i| b[i] + (a[i] - b[i]) * take / len)
                };
                segments.try_reserve(1).map_err(|_| "Sin memoria para diagnostico de ranurado")?;
                segments.push([start, b]);
                remaining -= take;
                if remaining <= 1e-8 {
                    segments.reverse();
                    return Ok(segments);
                }
            }
            if block.entry_feed_mm_min.is_some() { break; }
        }
        Err("Ventana diagnostica de ranurado incoherente".into())
    }
}

// El limite abarca enlaces y cambios de bloque. Solo una nueva entrada
// independiente interrumpe la ventana. Saturar el ruido superior al 100 %.
fn sustained_slot(
    blocks: &[FeedBlock],
    diameter: f64,
    cancel: &AtomicBool,
) -> Result<Option<SlotHit>, String> {
    let mut window = std::collections::VecDeque::<(f64, f64)>::new();
    let (mut width, mut area) = (0., 0.);
    let limit = 2. * diameter;
    for (bi, block) in blocks.iter().enumerate() {
        if block.entry_feed_mm_min.is_some() {
            window.clear();
            width = 0.;
            area = 0.;
        }
        for (si, sample) in block.samples.iter().enumerate() {
            check_cancel(cancel)?;
            let dl = length(sample.points_mm[0], sample.points_mm[1]);
            let ratio = sample.load_ratio.min(1.);
            window
                .try_reserve(1)
                .map_err(|_| "Sin memoria para verificar ranurado")?;
            window.push_back((dl, ratio));
            width += dl;
            area += dl * ratio;
            while width > limit + 1e-9 {
                let Some((len, load)) = window.front_mut() else {
                    return Err("Ventana de carga incoherente".into());
                };
                let trim = (*len).min(width - limit);
                area -= trim * *load;
                width -= trim;
                *len -= trim;
                if *len <= 1e-10 {
                    window.pop_front();
                }
            }
            if width >= limit - 1e-9 && area >= 0.95 * limit {
                return Ok(Some(SlotHit {
                    point: sample.points_mm[1],
                    block: bi,
                    sample: si,
                    window_mm: width,
                    mean_ratio: area / limit,
                }));
            }
        }
    }
    Ok(None)
}
const LAB_CANDIDATES: [(bool, f64, bool); 6] = [
    (false, 1.0, false),
    (true, 1.0, false),
    (false, 1.0, true),
    (true, 1.0, true),
    (false, 0.8, true),
    (true, 0.8, true),
];
#[derive(Default)]
struct LabScore {
    last: Option<[XY; 2]>,
    corners: usize,
    descent: f64,
    travel: f64,
    cut: f64,
    slow: f64,
    high: f64,
    reduced: bool,
}
impl LabScore {
    fn entry(&mut self, e: &EntryPath, axial: f64, cancel: &AtomicBool) -> Result<(), String> {
        if let (Some(last), Some(first)) = (self.last, e.points.first()) {
            self.travel += (last[1][0] - first[0]).hypot(last[1][1] - first[1]);
        }
        self.last = None;
        // La llegada horizontal, la subida y la aproximacion usan F de vacio.
        // Estimar el despeje local por el espesor de capa, limitado por el global.
        let z = e.points[e.level_start][2];
        let top = e.points[1][2];
        let h = (z + axial).max(top).min(e.points[0][2]);
        self.travel += (h - z).max(0.) + (h - top).max(0.);
        for w in e.points[1..=e.level_start].windows(2) {
            check_cancel(cancel)?;
            self.descent += (w[1][0] - w[0][0])
                .hypot(w[1][1] - w[0][1])
                .hypot(w[1][2] - w[0][2]);
        }
        // replaySlice no reinicia la histeresis al cambiar de cadena.
        // El ataque lateral a Z final cuenta como corte, no como descenso.
        if e.kind == EntryKind::Lateral {
            for w in e.points[e.level_start..].windows(2) {
                self.path(&[[w[0][0], w[0][1]], [w[1][0], w[1][1]]], cancel)?;
            }
        }
        Ok(())
    }
    fn path(&mut self, points: &[XY], cancel: &AtomicBool) -> Result<(), String> {
        for w in points.windows(2) {
            check_cancel(cancel)?;
            if w[0] == w[1] {
                continue;
            }
            if let Some(last) = self.last {
                if last[1] == w[0] {
                    let u = unit(last[0], last[1]);
                    let v = unit(w[0], w[1]);
                    let angle = (u[0] * v[1] - u[1] * v[0])
                        .atan2(u[0] * v[0] + u[1] * v[1])
                        .abs()
                        .to_degrees();
                    if angle >= 60.0 - 1e-5 {
                        self.corners += 1;
                    }
                }
            }
            self.last = Some([w[0], w[1]]);
        }
        Ok(())
    }
    fn metric(&mut self, m: PassMetrics) {
        let k = if self.reduced { 1 } else { 0 };
        self.cut += m.length_mm;
        self.slow += m.slow_mm[k];
        self.high += m.high_mm;
        self.reduced = m.reduced_after[k];
    }
}
fn lab_rank(plan: &ComplementedLevel, axial: f64, cancel: &AtomicBool) -> Result<[f64; 4], String> {
    let feed = plan.feed.parameters;
    let mut score = LabScore::default();
    for p in &plan.main.passes {
        check_cancel(cancel)?;
        if let Some(e) = &p.entry {
            score.entry(e, axial, cancel)?;
        }
        if let Some(l) = &p.link_from_previous {
            score.path(&l.points, cancel)?;
        }
        score.path(&p.points, cancel)?;
        score.metric(p.metrics);
    }
    for p in &plan.complementary {
        check_cancel(cancel)?;
        match &p.access {
            ComplementAccess::Entry(e) => score.entry(e, axial, cancel)?,
            ComplementAccess::Link { link, .. } => score.path(&link.points, cancel)?,
            ComplementAccess::StoppedLink { points, .. } => score.path(points, cancel)?,
        }
        score.path(&p.points, cancel)?;
        score.metric(p.metrics);
    }
    // comparePlan: primero cobertura, luego esquinas >=60 y coste equivalente.
    // Coste equivalente de comparePlan con avances configurados. La penalizacion
    // de carga alta no es un tiempo de maquina ni autoriza movimientos elevados.
    // La zona axial alta se mantiene en residual; no se autoriza su retirada.
    let pending = !plan.main.deferred.is_empty() || plan.counts.entry_not_found != 0;
    let cost = (score.cut + score.slow * (100.0 / feed.reduced_percent - 1.0) + 2.0 * score.high)
        / feed.nominal_mm_min
        + score.travel / feed.void_mm_min
        + score.descent / feed.entry_mm_min;
    let r = [
        if pending { 1.0 } else { 0.0 },
        plan.residual.unresolved_estimate_mm2,
        score.corners as f64,
        cost,
    ];
    if !r.into_iter().all(|v| v.is_finite() && v >= 0.0) {
        return Err("Clasificacion de candidato Z invalida".into());
    }
    Ok(r)
}
fn lab_better(a: &[f64; 4], b: &[f64; 4]) -> bool {
    a.iter()
        .zip(b)
        .find_map(|(a, b)| ((a - b).abs() > 1e-7).then_some(a < b))
        .unwrap_or(false)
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
        self.plan_with_cost(
            pass_params,
            pass_limits,
            material_params,
            material_limits,
            sense,
            planning_limits,
            turn_params,
            turn_limits,
            entry_params,
            entry_limits,
            params,
            limits,
            None,
            cancel,
            |_, plan| Ok(lab_rank(plan, entry_params.max_axial_mm, cancel)?[3]),
        )
    }
    pub(super) fn plan_with_cost(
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
        mut slot_preview: Option<&mut Option<SlotPreview>>,
        cancel: &AtomicBool,
        mut estimate: impl FnMut(&mut Self, &ComplementedLevel) -> Result<f64, String>,
    ) -> Result<ComplementedLevel, String> {
        validate(params, limits, pass_params.max_step_percent)?;
        let mut best: Option<(ComplementedLevel, [f64; 4])> = None;
        // El indicador de salida se entrega exclusivamente al agotar candidatos
        // por ranurado. Otros errores y cancelacion siguen propagandose.
        if let Some(output) = slot_preview.as_deref_mut() { *output = None; }
        let capture_rejected = slot_preview.is_some();
        let mut rejected = None;
        let mut graphs = CandidateGraphs::default();
        // Intentos acotados, sin compartir material confirmado entre ellos.
        // El presupuesto de cada candidato es el existente; nunca se ignoran
        // errores de certificacion, cancelacion o agotamiento de recursos.
        let grid = self.planar.as_ref().is_some_and(|p| p.uses_grid());
        // Priorizar distancia en rejilla. Conservar alternativas si faltan accesos.
        let order = if grid {
            [1, 0, 2, 3, 4, 5]
        } else {
            [0, 1, 2, 3, 4, 5]
        };
        // Cambiar densidad y orden al reintentar un acceso superior en rejilla.
        // Evitar repetir seis veces la misma cavidad con cambios de enlace.
        let alternate = grid
            && matches!(
                entry_params.fallback,
                super::entries::EntryFallback::Ramp { .. }
                    | super::entries::EntryFallback::Helix { .. }
            );
        // Si un recorte impide acceder, recuperar las pasadas de apoyo
        // antes de aumentar la densidad. Cada opcion parte de material fresco.
        let attempts = if grid && params.contour {
            if alternate {
                &[1, 1, 5][..]
            } else {
                &[1, 1, 0, 2, 3, 4, 5][..]
            }
        } else if alternate {
            &[1, 5][..]
        } else {
            &order[..]
        };

        let mut selected_cross = 0;
        let mut mixed_minutes = f64::INFINITY;
        for (retry, &index) in attempts[..1].iter().chain(attempts.iter()).enumerate() {
            if retry == 1 && graphs.transverse == 0 {
                continue;
            }
            graphs.primary_only = retry > 0;
            graphs.support = retry > 1;
            graphs.transverse = 0;
            let (distance_first, density, compact) = LAB_CANDIDATES[index];
            check_cancel(cancel)?;
            let trace = TracePhase::start(
                "candidate_total",
                Some(self.level.inputs.z_mm),
                Some(index + 1),
            );
            trace_line(format_args!(
                "REGION_MODE z={} support={}",
                self.level.inputs.z_mm, graphs.support
            ));
            let candidate = self.plan_lab_candidate(
                pass_params,
                pass_limits,
                material_params,
                material_limits,
                sense,
                planning_limits,
                turn_params,
                turn_limits,
                entry_params,
                entry_limits,
                params,
                limits,
                ChainPolicy {
                    distance_first,
                    compact,
                },
                density,
                index,
                &mut graphs,
                cancel,
            )?;
            // Si una cavidad queda aislada, conservar apoyos cercanos al primer
            // intento fallido. Nunca cambiar la entrada elegida para llegar a ella.
            if retry == 0 && grid && params.contour {
                graphs.slot = candidate
                    .main
                    .deferred
                    .first()
                    .filter(|d| d.reason == super::entries::DeferredReason::EntryNotFound)
                    .map(|d| d.start_mm)
                    .or_else(|| {
                        (candidate.counts.entry_not_found > 0)
                            .then_some(candidate.counts.last_failed_start)
                            .flatten()
                    });
            }
            let mut rank = lab_rank(&candidate, entry_params.max_axial_mm, cancel)?;
            if grid && params.contour {
                rank[0] = (candidate.main.deferred.len() + candidate.counts.entry_not_found) as f64;
            }
            trace_line(format_args!(
                "CANDIDATE z={} candidate={} density={} distance_first={} compact={} passes={} complements={} deferred={} entry_not_found={} residual_mm2={} reserve_mm2={}",
                self.level.inputs.z_mm,
                index + 1,
                density,
                distance_first,
                compact,
                candidate.main.passes.len(),
                candidate.complementary.len(),
                candidate.main.deferred.len(),
                candidate.counts.entry_not_found,
                candidate.residual.unresolved_estimate_mm2,
                candidate.residual.reserve_band_estimate_mm2
            ));
            trace_line(format_args!(
                "CANDIDATE_WORK z={} candidate={} access_queries={} entry_candidates={} contour_cells={} rounding_edits={} rounding_queries={} rank={rank:?}",
                self.level.inputs.z_mm,
                index + 1,
                candidate.geometry_queries,
                candidate.entry_candidates,
                candidate.counts.grid_cells,
                candidate.rounding_edits,
                candidate.rounding_replay_queries
            ));
            trace.finish();
            // Comparar la alternativa mixta con la de referencia antes de aceptar.
            // En empate de accesos solo conservar XY si reduce coste y no deja mas material.
            if retry == 1 || best.as_ref().is_none_or(|(_, old)| lab_better(&rank, old)) {
                // Validar incluso los enlaces y los contornos antes de aceptar.
                if let Some(confirmed) = self.confirm_candidate(
                    &mut graphs.slot,
                    candidate,
                    pass_params,
                    material_params,
                    material_limits,
                    turn_limits,
                    entry_params,
                    entry_limits,
                    params,
                    limits,
                    false,
                    capture_rejected.then_some(&mut rejected),
                    cancel,
                )? {
                    let mut minutes = f64::INFINITY;
                    if graphs.transverse > 0 || (retry == 1 && best.is_some()) {
                        minutes = estimate(self, &confirmed)?;
                        if graphs.transverse > 0 {
                            mixed_minutes = minutes;
                        }
                    }
                    if retry != 1
                        || best.as_ref().is_none_or(|(_, old)| {
                            rank[0] < old[0]
                                || (rank[0] == old[0]
                                    && (rank[1] + 1e-7 < old[1] || minutes <= mixed_minutes))
                        })
                    {
                        selected_cross = graphs.transverse;
                        best = Some((confirmed, rank));
                    }
                }
            }
            if grid
                && graphs.transverse == 0
                && best.as_ref().is_some_and(|(p, _)| {
                    p.main.deferred.is_empty() && p.counts.entry_not_found == 0
                })
            {
                break;
            }
        }

        // Comparar solo capas fragmentadas. Reutilizar la clasificacion Z-grid
        // del primer candidato, nunca su material ya barrido.
        if let Some((l, states)) = graphs.cache.field.take()
            && let Some((base, rank)) = &best
            && rank[0] == 0.
            && starts(base) >= 3
            && base.main.passes.len() >= 2
            && base.main.passes.len() < starts(base) * 2
        {
            let pitch = 2. * self.level.radius * pass_params.max_step_percent / 100.;
            let step = l.edges[0][1] - l.edges[0][0];
            let stride = if pitch > 6. * step { 2 } else { 1 };
            let dims = l.dims.map(|n| n / stride);
            let coarse = Lattice {
                edges: std::array::from_fn(|i| {
                    l.edges[i].iter().step_by(stride).copied().collect()
                }),
                dims,
                cells: Vec::new(),
            };
            // Submuestrear solo la propuesta. Conservar Z-grid completo para validar.
            let mut sampled = Vec::new();
            sampled
                .try_reserve_exact((dims[0] + 1) * (dims[1] + 1))
                .map_err(|_| "Sin memoria para anillos")?;
            for row in states.chunks_exact(l.dims[0] + 1).step_by(stride) {
                check_cancel(cancel)?;
                sampled.extend(row.iter().step_by(stride).copied());
            }
            graphs.cache.rings = concentric(&coarse, &sampled, pitch, limits, cancel)?;
            trace_line(format_args!("RINGS count={}", graphs.cache.rings.len()));
        }
        if !graphs.cache.rings.is_empty()
            || (graphs.slot.is_some()
                && graphs.support
                && !graphs.cache.base.is_empty()
                && best
                    .as_ref()
                    .is_some_and(|(p, r)| r[0] == 0. && starts(p) * 2 > p.main.passes.len()))
        {
            // Recuperar apoyos locales si el barrido anterior detecto ranurado.
            let index = 1;
            graphs.rings = true;
            graphs.primary_only = true;
            graphs.support = false;
            graphs.transverse = 0;
            let (distance_first, density, compact) = LAB_CANDIDATES[index];
            let candidate = self.plan_lab_candidate(
                pass_params,
                pass_limits,
                material_params,
                material_limits,
                sense,
                planning_limits,
                turn_params,
                turn_limits,
                entry_params,
                entry_limits,
                params,
                limits,
                ChainPolicy {
                    distance_first,
                    compact,
                },
                density,
                index,
                &mut graphs,
                cancel,
            )?;
            let (base, old) = best.as_ref().ok_or("Falta referencia de contornos")?;
            let rank = lab_rank(&candidate, entry_params.max_axial_mm, cancel)?;
            trace_line(format_args!(
                "RING_TEST z={} executed={} entries={}/{} passes={}/{} residual={}/{} cost={}/{}",
                self.level.inputs.z_mm,
                candidate.counts.executed_rings,
                starts(&candidate),
                starts(base),
                candidate.main.passes.len(),
                base.main.passes.len(),
                rank[1],
                old[1],
                rank[3],
                old[3]
            ));
            if rank[0] == 0.
                && rank[1] <= old[1] + 1e-7
                && starts(&candidate) <= starts(base)
                && let Some(confirmed) = self.confirm_candidate(
                    &mut graphs.slot,
                    candidate,
                    pass_params,
                    material_params,
                    material_limits,
                    turn_limits,
                    entry_params,
                    entry_limits,
                    params,
                    limits,
                    false,
                    None,
                    cancel,
                )?
                && estimate(self, &confirmed)? + 1e-7 < estimate(self, base)?
            {
                trace_line(format_args!(
                    "RING_ACCEPT z={} executed={} axis={:?}",
                    self.level.inputs.z_mm, confirmed.counts.executed_rings, pass_params.axis
                ));
                trace_line(format_args!(
                    "CANDIDATE z={} candidate={} passes={} complements={} deferred=0 entry_not_found=0 residual_mm2={}",
                    self.level.inputs.z_mm,
                    index + 1,
                    confirmed.main.passes.len(),
                    confirmed.complementary.len(),
                    rank[1]
                ));
                selected_cross = 0;
                best = Some((confirmed, rank));
            }
        }
        let Some((plan, _)) = best else {
            if let Some(output) = slot_preview { *output = rejected; }
            return Err(format!(
                "No hay una trayectoria sin ranurado sostenido en Z={:.3} mm",
                self.level.inputs.z_mm
            ));
        };
        drop(rejected);
        let plan = if grid
            && params.contour
            && plan.main.deferred.is_empty()
            && plan.counts.entry_not_found == 0
        {
            let alternative = self.try_recovery_before_contours(
                &plan,
                pass_params,
                material_params,
                material_limits,
                turn_params,
                turn_limits,
                entry_params,
                entry_limits,
                params,
                limits,
                cancel,
            )?;
            if let Some(candidate) = alternative
                && estimate(self, &candidate)? + 1e-7 < estimate(self, &plan)?
            {
                trace_line(format_args!(
                    "RECOVERY_BEFORE_CONTOUR z={} accepted",
                    self.level.inputs.z_mm
                ));
                candidate
            } else {
                plan
            }
        } else {
            plan
        };
        trace_line(format_args!(
            "SELECTED z={} candidate={} transverse={selected_cross}",
            self.level.inputs.z_mm,
            plan.selected_lab_candidate + 1
        ));

        Ok(plan)
    }
    fn try_recovery_before_contours(
        &mut self,
        base: &ComplementedLevel,
        pass_params: PassParameters,
        material_params: MaterialParameters,
        material_limits: MaterialLimits,
        turn_params: TurnParameters,
        turn_limits: TurnLimits,
        entry_params: EntryParameters,
        entry_limits: EntryLimits,
        params: ComplementParameters,
        limits: ComplementLimits,
        cancel: &AtomicBool,
    ) -> Result<Option<ComplementedLevel>, String> {
        let (z, top, radius) = self.access_context(cancel)?;
        let Some(order) = recovery_before_contours(
            &base.complementary,
            2. * radius,
            entry_limits.max_geometry_queries,
            cancel,
        )?
        else {
            return Ok(None);
        };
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
        let target = pass_params.max_step_percent / 100.;
        let policy = ContinuationPolicy {
            turn: turn_params,
            limits: turn_limits,
            preferred_radius: radius * target,
            attack_area_limit: 2. * radius * material_params.cell_mm,
            marginal_area: material_params.cell_mm * material_params.cell_mm,
            filter_marginal: true,
        };
        let mut main = base.main.clone();
        let mut domain = self.level_material(material_params, material_limits, cancel)?;
        let mut budget = Budget::default();
        if !lab_replay_main(&mut main, &mut domain, s, target, &mut budget, None, cancel)? {
            return Ok(None);
        }
        let mut counts = ComplementCounts {
            executed_rings: base.counts.executed_rings,
            contour_layers: base.counts.contour_layers,
            grid_cells: base.counts.grid_cells,
            ..Default::default()
        };
        let mut complementary = Vec::new();
        let penetrates = |access: &ComplementAccess| {
            matches!(
                access,
                ComplementAccess::Entry(EntryPath {
                    kind: EntryKind::Vertical | EntryKind::Ramp | EntryKind::Helix,
                    ..
                })
            )
        };
        for index in order {
            check_cancel(cancel)?;
            let previous = &base.complementary[index];
            let mut evaluate = |m: &mut LevelMaterial<'_, '_>| {
                evaluate_path(
                    m,
                    &previous.points,
                    previous.kind,
                    None,
                    Some(policy),
                    s,
                    target,
                    limits,
                    &mut budget,
                    &mut counts,
                    &mut complementary,
                    cancel,
                )
            };
            let outcome = match previous.kind {
                ComplementKind::Recovery => evaluate(&mut domain)?,
                ComplementKind::Contour { radial_reserve_mm } => {
                    domain.with_radial_reserve(radial_reserve_mm, evaluate)?
                }
            };
            if outcome != Outcome::Executed {
                return Ok(None);
            }
            let executed = complementary
                .last()
                .ok_or("Complemento reordenado ausente")?;
            if (penetrates(&executed.access) && !penetrates(&previous.access))
                || executed.metrics.peak_load_ratio
                    > target.max(previous.metrics.peak_load_ratio) + 1e-7
                || executed.metrics.high_mm > previous.metrics.high_mm + 1e-7
            {
                return Ok(None);
            }
        }
        let remaining = domain.areas();
        let residual = domain.residual_breakdown(limits.max_residual_samples, cancel)?;
        if remaining.estimate_mm2 > base.remaining.estimate_mm2 + 1e-7
            || remaining.possible_mm2 > base.remaining.possible_mm2 + 1e-7
            || residual.unresolved_estimate_mm2 > base.residual.unresolved_estimate_mm2 + 1e-7
        {
            return Ok(None);
        }
        drop(domain);
        let candidate = ComplementedLevel {
            main,
            complementary,
            after_recovery: remaining,
            remaining,
            residual,
            counts,
            geometry_queries: budget.queries,
            entry_candidates: budget.candidates,
            contour_enabled: true,
            recovery_uncertified_intervals: base.recovery_uncertified_intervals,
            selected_lab_candidate: base.selected_lab_candidate,
            rounding_edits: 0,
            rounding_scale: 0.,
            rounding_replay_queries: 0,
            rounding_replay_previews: 0,
            feed: FeedSchedule::new(params.feed),
        };
        self.confirm_candidate(
            &mut None,
            candidate,
            pass_params,
            material_params,
            material_limits,
            turn_limits,
            entry_params,
            entry_limits,
            params,
            limits,
            true,
            None,
            cancel,
        )
    }

    fn confirm_candidate(
        &mut self,
        slot: &mut Option<XY>,
        mut plan: ComplementedLevel,
        pass_params: PassParameters,
        material_params: MaterialParameters,
        material_limits: MaterialLimits,
        turn_limits: TurnLimits,
        entry_params: EntryParameters,
        entry_limits: EntryLimits,
        params: ComplementParameters,
        limits: ComplementLimits,
        preserve_order: bool,
        mut slot_preview: Option<&mut Option<SlotPreview>>,
        cancel: &AtomicBool,
    ) -> Result<Option<ComplementedLevel>, String> {
        // Como maximo se conserva el barrido de un candidato rechazado.
        if let Some(output) = slot_preview.as_deref_mut() { *output = None; }
        let grid = self.planar.as_ref().is_some_and(|p| p.uses_grid());
        let trace = TracePhase::start(
            "selected_feed_replay",
            Some(self.level.inputs.z_mm),
            Some(plan.selected_lab_candidate + 1),
        );
        // Material fresco y exactamente la ruta elegida: no volver a generar
        // pasadas ni candidatos. Capturar las muestras que realmente se barren.
        let (z, top, radius) = self.access_context(cancel)?;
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
        if grid && !preserve_order {
            let margin = 2. * radius + 2. * material_params.cell_mm;
            shorten_transfers(&mut plan.main.passes, margin, cancel, |p| {
                (
                    p.entry.as_ref(),
                    p.link_from_previous
                        .as_ref()
                        .map_or(&[][..], |l| l.points.as_slice()),
                    &p.points,
                )
            })?;
            shorten_transfers(&mut plan.complementary, margin, cancel, |p| {
                match &p.access {
                    ComplementAccess::Entry(e) => (Some(e), &[], &p.points),
                    ComplementAccess::Link { link, .. } => (None, &link.points, &p.points),
                    ComplementAccess::StoppedLink { points, .. } => (None, points, &p.points),
                }
            })?;
        }
        let expected = plan.remaining;
        let expected_residual = plan.residual;
        let rounding_previews = plan.rounding_replay_previews;
        let mut domain = self.level_material(material_params, material_limits, cancel)?;
        let mut budget = Budget::default();
        let mut capture = FeedCapture::new(params.feed, limits.max_feed_samples);
        if !lab_replay_slice(
            &mut plan,
            &mut domain,
            s,
            pass_params.max_step_percent / 100.0,
            2.0 * radius * material_params.cell_mm,
            limits,
            turn_limits,
            &mut budget,
            Some(&mut capture),
            cancel,
        )? {
            return Err("La trayectoria seleccionada no es valida al generar avances".into());
        }
        if plan.remaining != expected || plan.residual != expected_residual {
            return Err("Balance de material distinto al generar avances".into());
        }
        if capture.schedule.blocks.len() != plan.main.passes.len() + plan.complementary.len() {
            return Err("Numero de bloques de avance incoherente".into());
        }
        let length: f64 = plan
            .main
            .passes
            .iter()
            .map(|p| p.metrics.length_mm)
            .chain(plan.complementary.iter().map(|p| p.metrics.length_mm))
            .sum();
        if (capture.schedule.length_mm - length).abs() > 1e-8 * length.max(1.0) {
            return Err("Longitud de avance distinta del barrido confirmado".into());
        }
        plan.rounding_replay_previews = rounding_previews;
        capture.schedule.replay_queries = budget.queries;
        if let Some(hit) = sustained_slot(&capture.schedule.blocks, 2. * radius, cancel)? {
            let pt = hit.point;
            *slot = Some(pt);
            trace_line(format_args!("SLOT_REJECT z={z} pt={pt:?}"));
            if let Some(output) = slot_preview {
                *output = Some(SlotPreview {
                    z_mm: z,
                    diameter_mm: 2. * radius,
                    candidate: plan.selected_lab_candidate + 1,
                    hit,
                    schedule: capture.schedule,
                    mask: None,
                });
            }
            return Ok(None);
        }
        plan.feed = capture.schedule;
        check_cancel(cancel)?;
        trace.finish();
        Ok(Some(plan))
    }

    fn plan_lab_candidate(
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
        policy: ChainPolicy,
        density: f64,
        index: usize,
        graphs: &mut CandidateGraphs,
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
        let offsets = if params.contour && self.planar.is_some() {
            // Los anillos de rejilla se proponen aparte del perfil de limpieza.
            vec![0.0]
        } else if params.contour {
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
        let orientations = if !graphs.primary_only
            && !graphs.support
            && params.contour
            && self.planar.as_ref().is_some_and(|p| p.uses_grid())
        {
            let (mask, nx, step) = self
                .level_material(material_params, material_limits, cancel)?
                .pending_mask(cancel)?;
            super::regions::orient(mask, nx, step, pass_params.axis, 2. * radius, cancel)?
        } else {
            Vec::new()
        };
        // El limite axial participa en la topologia ANTES de planificar.
        // Mantener la certificacion posterior de pasadas, enlaces y accesos.
        let trace = TracePhase::start("main_pass_graph", Some(z), Some(index + 1));
        let main_step = pass_params.max_step_percent * density;
        let (graph, main_reused) = cached_pass_graph(&mut graphs.main, main_step, cancel, || {
            self.build_axial_pass_graph(
                PassParameters {
                    max_step_percent: main_step,
                    ..pass_params
                },
                pass_limits,
                s.cut_top_mm(),
                cancel,
            )
        })?;
        trace_line(format_args!(
            "GRAPH z={z} candidate={} kind=main rows={} queries={} edges={} cache={} executed_queries={}",
            index + 1,
            graph.rows.len(),
            graph.queries,
            graph.edges.len(),
            if main_reused { "hit" } else { "miss" },
            if main_reused { 0 } else { graph.queries }
        ));
        trace.finish();
        let trace = TracePhase::start("recovery_pass_graph", Some(z), Some(index + 1));
        let (recovery, recovery_reused) = cached_pass_graph(
            &mut graphs.recovery,
            params.recovery_step_percent,
            cancel,
            || {
                self.build_axial_pass_graph(
                    PassParameters {
                        max_step_percent: params.recovery_step_percent,
                        ..pass_params
                    },
                    pass_limits,
                    s.cut_top_mm(),
                    cancel,
                )
            },
        )?;
        trace_line(format_args!(
            "GRAPH z={z} candidate={} kind=recovery rows={} queries={} edges={} cache={} executed_queries={}",
            index + 1,
            recovery.rows.len(),
            recovery.queries,
            recovery.edges.len(),
            if recovery_reused { "hit" } else { "miss" },
            if recovery_reused { 0 } else { recovery.queries }
        ));
        trace.finish();
        let mut recovery_uncertified_intervals = 0_usize;
        for row in &recovery.rows {
            check_cancel(cancel)?;
            recovery_uncertified_intervals = recovery_uncertified_intervals
                .checked_add(row.uncertified.len())
                .ok_or("Contador de residual fuera de rango")?;
        }
        let regional = !graphs.support
            && params.contour
            && self.planar.as_ref().is_some_and(|p| p.uses_grid());

        let mut cross = if !orientations.is_empty() && regional && bounds.is_some() {
            use super::passes::PassAxis;
            let axis = match pass_params.axis {
                PassAxis::X => PassAxis::Y,
                PassAxis::Y => PassAxis::X,
            };
            Some(self.build_axial_pass_graph(
                PassParameters {
                    axis,
                    max_step_percent: main_step,
                    ..pass_params
                },
                pass_limits,
                s.cut_top_mm(),
                cancel,
            )?)
        } else {
            None
        };
        let trace = TracePhase::start("initial_material_grid", Some(z), Some(index + 1));
        let mut domain = self.level_material(material_params, material_limits, cancel)?;
        trace.finish();
        let mut counts = ComplementCounts::default();
        let mut prior = Budget::default();
        let mut prepared = None;
        let mut ring_count = 0;
        let mut selected;
        let graph = if regional && let Some(area) = bounds {
            let mut chunks = domain.with_radial_reserve(0., |m| {
                if graphs.rings {
                    let mut out = Vec::new();
                    for path in graphs.cache.rings.drain(..) {
                        let mut pieces = certified_offset_chunks(
                            &path,
                            params.contour_cell_mm * 0.3,
                            m,
                            s,
                            &mut prior,
                            cancel,
                        )?;
                        if pieces.len() == 1
                            && let Some(p) = pieces.pop()
                            && p.len() > 3
                            && p.first() == p.last()
                        {
                            push(&mut out, p)?;
                        }
                    }
                    ring_count = out.len();
                    trace_line(format_args!("RING_CERTIFIED z={z} count={}", out.len()));
                    out.try_reserve(graphs.cache.base.len())
                        .map_err(|_| "Sin memoria para anillos y perfiles")?;
                    out.append(&mut graphs.cache.base);
                    return Ok(out);
                }
                offset_chunks(
                    (!graphs.rings && !graphs.primary_only).then_some(&mut graphs.cache),
                    m,
                    area,
                    0.,
                    params,
                    limits,
                    turn_params,
                    radius,
                    s,
                    &mut prior,
                    &mut counts,
                    cancel,
                )
            })?;
            selected = super::regions::select(
                if graphs.rings { graphs.slot } else { None },
                &mut ring_count,
                graph,
                &mut chunks,
                &domain,
                pass_limits,
                z,
                cancel,
            )?;
            if let Some(other) = cross.as_mut() {
                let count = super::regions::cross_axes(
                    &orientations,
                    &mut selected,
                    other,
                    &chunks,
                    &domain,
                    pass_limits,
                    cancel,
                )?;
                trace_line(format_args!(
                    "AXES z={z} preferred={:?} retained={} transverse={count}",
                    selected.axis,
                    selected
                        .rows
                        .iter()
                        .map(|r| r.intervals.len())
                        .sum::<usize>()
                ));
                graphs.transverse = count;
                if count == 0 {
                    cross = None;
                }
            }
            prepared = Some(chunks);
            &selected
        } else {
            graph
        };
        let trace = TracePhase::start("main_chains_entries_links", Some(z), Some(index + 1));
        let mut main = plan_chains(
            graph,
            sense,
            &mut domain,
            s,
            target,
            planning_limits,
            turn_params,
            turn_limits,
            policy,
            cancel,
        )?;
        if let Some(other) = &cross {
            let extra = plan_chains(
                other,
                sense,
                &mut domain,
                s,
                target,
                planning_limits,
                turn_params,
                turn_limits,
                policy,
                cancel,
            )?;

            main.passes.extend(extra.passes);
            main.deferred.extend(extra.deferred);
            main.remaining_at_level = extra.remaining_at_level;
            main.uncertified_intervals += extra.uncertified_intervals;
            main.initial_transit_intervals += extra.initial_transit_intervals;
            main.geometry_queries = main
                .geometry_queries
                .checked_add(extra.geometry_queries)
                .ok_or("Consultas XY fuera de rango")?;
            main.entry_candidates = main
                .entry_candidates
                .checked_add(extra.entry_candidates)
                .ok_or("Entradas XY fuera de rango")?;
        }
        trace.finish();
        trace_line(format_args!(
            "CHAINS z={z} candidate={} passes={} deferred={} access_queries={} entry_candidates={}",
            index + 1,
            main.passes.len(),
            main.deferred.len(),
            main.geometry_queries,
            main.entry_candidates
        ));
        let mut budget = Budget {
            queries: main.geometry_queries,
            candidates: main.entry_candidates,
        };
        budget.queries = budget
            .queries
            .checked_add(prior.queries)
            .ok_or("Consultas regionales fuera de rango")?;
        budget.candidates = budget
            .candidates
            .checked_add(prior.candidates)
            .ok_or("Candidatos regionales fuera de rango")?;
        if budget.queries > entry_limits.max_geometry_queries
            || budget.candidates > entry_limits.max_candidates
        {
            return Err("Presupuesto de acceso regional agotado".into());
        }
        let mut complementary = Vec::new();
        let attack_area_limit = 2.0 * radius * material_params.cell_mm;
        let marginal_area = material_params.cell_mm * material_params.cell_mm;
        if !positive(attack_area_limit) || !positive(marginal_area) {
            return Err("Resolucion de area invalida".into());
        }
        let policy = Some(ContinuationPolicy {
            turn: turn_params,
            limits: turn_limits,
            preferred_radius: graph.pitch_mm.unwrap_or(turn_params.min_radius_mm * 2.0) * 0.5,
            attack_area_limit,
            marginal_area,
            filter_marginal: params.contour,
        });
        let trace = TracePhase::start("contours", Some(z), Some(index + 1));
        // Contornear primero; reservar el barrido secundario para residual real.
        if let Some(chunks) = prepared {
            domain.with_radial_reserve(0., |m| {
                run_chunks(
                    ring_count,
                    true,
                    m,
                    chunks,
                    0.,
                    limits,
                    policy,
                    s,
                    target,
                    &mut budget,
                    &mut counts,
                    &mut complementary,
                    cancel,
                )
            })?;
        } else if let Some(bounds) = bounds {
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
                        policy,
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
        trace.finish();
        let trace = TracePhase::start("residual_targets_and_local_graph", Some(z), Some(index + 1));
        let targets = domain.residual_targets(limits.max_residual_samples, cancel)?;
        let local = localized_graph(
            recovery,
            &targets,
            radius,
            limits.max_paths.saturating_sub(counts.attempted),
            cancel,
        )?;
        trace.finish();
        let trace = TracePhase::start("recovery", Some(z), Some(index + 1));
        // Mantener sin cambios la recuperacion posterior al contorneado.
        if params.contour {
            recover(
                &local,
                sense,
                policy,
                &mut domain,
                s,
                target,
                limits,
                &mut budget,
                &mut counts,
                &mut complementary,
                cancel,
            )?;
        } else {
            recover_grouped(
                &local,
                sense,
                policy,
                &mut domain,
                s,
                target,
                limits,
                &mut budget,
                &mut counts,
                &mut complementary,
                cancel,
            )?;
        }
        trace.finish();
        let trace = TracePhase::start("residual_breakdown", Some(z), Some(index + 1));
        let after_recovery = domain.areas();
        let remaining = domain.areas();
        let residual = domain.residual_breakdown(limits.max_residual_samples, cancel)?;
        check_cancel(cancel)?;
        trace.finish();
        let original = ComplementedLevel {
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
            selected_lab_candidate: index,
            rounding_edits: 0,
            rounding_scale: 0.0,
            rounding_replay_queries: 0,
            rounding_replay_previews: 0,
            feed: FeedSchedule::new(params.feed),
        };
        // El dominio anterior se descarta: ninguna celda barrida por el
        // recorrido sin redondear puede servir de evidencia en el replay.
        drop(domain);
        let Some(pitch) = graph.pitch_mm else {
            return Ok(original);
        };
        let trace = TracePhase::start("rounding_and_replay", Some(z), Some(index + 1));
        let original_rank = lab_rank(&original, entry_params.max_axial_mm, cancel)?;
        // chooseSlice original: probar escala 1 y, si hubo ediciones pero
        // no se acepta, escala 0.5. No volver a planificar las seis rutas.
        for scale in [1.0, 0.5] {
            check_cancel(cancel)?;
            let mut candidate = original.clone();
            let mut fresh = self.level_material(material_params, material_limits, cancel)?;
            let mut replay_budget = Budget::default();
            let r = LabRounding {
                pitch,
                scale,
                turn: turn_params,
            };
            let edits = lab_round_tentative(
                &mut candidate,
                r,
                &mut fresh,
                s,
                entry_limits,
                turn_limits,
                limits,
                &mut replay_budget,
                cancel,
            )?;
            if edits == 0 {
                // Como el HTML: sin ediciones a escala completa no hace
                // falta reevaluar una segunda variante.
                break;
            }
            if !lab_replay_slice(
                &mut candidate,
                &mut fresh,
                s,
                target,
                attack_area_limit,
                limits,
                turn_limits,
                &mut replay_budget,
                None,
                cancel,
            )? {
                continue;
            }
            candidate.rounding_edits = edits;
            candidate.rounding_scale = scale;
            candidate.rounding_replay_queries = replay_budget.queries;
            let rank = lab_rank(&candidate, entry_params.max_axial_mm, cancel)?;
            // La cobertura nominal total tampoco puede empeorar (incluye
            // las bandas de reserva). No se exige igualdad de conjuntos de
            // celdas; se conserva siempre la certificacion de cada barrido.
            if candidate.remaining.estimate_mm2 <= original.remaining.estimate_mm2 + 1e-7
                && (lab_better(&rank, &original_rank)
                    || (scale == 1.0 && !lab_better(&original_rank, &rank)))
            {
                trace.finish();
                return Ok(candidate);
            }
        }
        trace.finish();
        Ok(original)
    }
}

#[cfg(test)]
mod tests {
    use super::super::entries::{EntryFallback, EntryKind};
    use super::super::material::LoadSample;
    use super::super::passes::{PassAxis, PassInterval, PassRow};
    use super::*;
    use std::sync::atomic::Ordering;

    #[test]
    fn rough_z_sustained_slot_spans_links_but_not_independent_entries() {
        let c = AtomicBool::new(false);
        let block = |x: f64, load: f64, entry: bool| FeedBlock {
            entry_feed_mm_min: entry.then_some(100.),
            samples: (0..16)
                .map(|i| {
                    let a = x + i as f64 * 0.375;
                    FeedSample {
                        points_mm: [[a, 0.], [a + 0.375, 0.]],
                        load_ratio: load,
                        feed_mm_min: 100.,
                        reduced: false,
                    }
                })
                .collect(),
        };
        let check = |v: &[FeedBlock]| sustained_slot(v, 6., &c).unwrap().map(|hit| hit.point);
        assert_eq!(
            check(&[block(0., 1., true), block(6., 1., false)]),
            Some([12., 0.])
        );
        assert_eq!(check(&[block(0., 1., true), block(6., 1., true)]), None);
        assert_eq!(check(&[block(0., 1.4, true), block(6., 0.4, false)]), None);
        assert_eq!(
            check(&[
                block(0., 0., true),
                block(6., 1., false),
                block(12., 1., false)
            ]),
            Some([17.625, 0.]) // 31 de 32 muestras, primera ventana que alcanza el 95 %
        );
    }
    #[test]
    fn rough_z_slot_preview_preserves_the_trimmed_window() {
        let c = AtomicBool::new(false);
        let mut schedule = FeedSchedule::new(FeedParameters::default());
        for i in 0..2 {
            schedule.blocks.push(FeedBlock {
                entry_feed_mm_min: (i == 0).then_some(100.),
                samples: vec![FeedSample {
                    points_mm: [[7. * i as f64, 0.], [7. * (i + 1) as f64, 0.]],
                    load_ratio: 1., feed_mm_min: 100., reduced: false,
                }],
            });
        }
        let hit = sustained_slot(&schedule.blocks, 6., &c).unwrap().unwrap();
        assert_eq!((hit.block, hit.sample, hit.point), (1, 0, [14., 0.]));
        assert!((hit.mean_ratio - 1.).abs() < 1e-9);
        let preview = SlotPreview { z_mm: 2., diameter_mm: 6., candidate: 1, hit, schedule, mask: None };
        let window = preview.window_segments(&c).unwrap();
        assert_eq!(window, vec![[[2., 0.], [7., 0.]], [[7., 0.], [14., 0.]]]);
        c.store(true, Ordering::Relaxed);
        assert!(preview.window_segments(&c).is_err());
    }

    #[test]
    fn rough_z_transfers_relocate_whole_independent_chains_only() {
        let cancel = AtomicBool::new(false);
        let make = |x: f64, entry: bool| {
            (
                entry.then_some(EntryPath {
                    kind: EntryKind::Air,
                    points: vec![[x, 0., 20.], [x, 0., 0.]],
                    stop_at: vec![],
                    level_start: 1,
                }),
                [[x, 0.], [x + 1., 0.]],
            )
        };
        let mut v = vec![
            make(0., true),
            make(80., true),
            make(10., true),
            make(11., false),
            make(100., true),
        ];
        for margin in [75., 6.] {
            shorten_transfers(&mut v, margin, &cancel, |p| (p.0.as_ref(), &[], &p.1)).unwrap();
            let xs: Vec<_> = v.iter().map(|p| p.1[0][0]).collect();
            assert_eq!(
                xs,
                if margin > 6. {
                    vec![0., 80., 10., 11., 100.]
                } else {
                    vec![0., 10., 11., 80., 100.]
                }
            );
        }
    }
    #[test]
    fn rough_z_contours_graph_cache_keeps_only_active_pitch() {
        let c = AtomicBool::new(false);
        let mut graphs = CandidateGraphs::default();
        let mut builds = 0;
        for (i, &(_, density, _)) in LAB_CANDIDATES.iter().enumerate() {
            for (slot, step, expected_hit) in [
                (&mut graphs.main, 40.0 * density, matches!(i, 1 | 2 | 3 | 5)),
                (&mut graphs.recovery, 20.0, i != 0),
            ] {
                let (graph, hit) = cached_pass_graph(slot, step, &c, || {
                    builds += 1;
                    Ok(PassGraph {
                        axis: PassAxis::X,
                        pitch_mm: Some(step),
                        rows: Vec::new(),
                        edges: Vec::new(),
                        queries: 17,
                    })
                })
                .unwrap();
                assert_eq!(hit, expected_hit);
                assert_eq!(graph.pitch_mm, Some(step));
                assert_eq!(graph.queries, 17);
            }
        }
        assert_eq!(builds, 3);
        c.store(true, Ordering::Relaxed);
        assert!(cached_pass_graph(&mut graphs.recovery, 20.0, &c, || panic!("cancelado")).is_err());
        c.store(false, Ordering::Relaxed);
        assert!(cached_pass_graph(&mut graphs.main, 10.0, &c, || Err("fallo".into())).is_err());
        assert!(graphs.main.is_none());
        assert!(graphs.recovery.is_some());
    }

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
            max_feed_samples: 200_000,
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
    fn rough_z_contours_effective_feed_hysteresis_across_entries() {
        let cancel = AtomicBool::new(false);
        let params = FeedParameters {
            nominal_mm_min: 800.0,
            reduced_percent: 40.0,
            entry_mm_min: 120.0,
            void_mm_min: 1800.0,
        };
        assert!(params.valid());
        assert!(
            !(FeedParameters {
                reduced_percent: 0.0,
                ..params
            })
            .valid()
        );
        let report = |x: f64, loads: &[f64]| SweepReport {
            entry_estimate_mm2: 0.0,
            samples: loads
                .iter()
                .enumerate()
                .map(|(i, &load_ratio)| LoadSample {
                    points_mm: [[x + i as f64, 0.0], [x + i as f64 + 1.0, 0.0]],
                    length_mm: 1.0,
                    removed_estimate_mm2: load_ratio * 6.0,
                    load_ratio,
                })
                .collect(),
            removed_estimate_mm2: loads.iter().sum::<f64>() * 6.0,
            remaining_estimate_mm2: 0.0,
            remaining_possible_mm2: 0.0,
            geometry_queries: 0,
            cell_visits: 0,
        };
        let mut capture = FeedCapture::new(params, 5);
        capture
            .record(
                &report(0.0, &[0.42, 0.46]),
                &[[0.0, 0.0], [2.0, 0.0]],
                PathStart::AssumeEntry,
                0.4,
                &cancel,
            )
            .unwrap();
        // Nueva entrada: no unir 2->10, ni reiniciar el estado reducido.
        capture
            .record(
                &report(10.0, &[0.43, 0.4]),
                &[[10.0, 0.0], [12.0, 0.0]],
                PathStart::AssumeEntry,
                0.4,
                &cancel,
            )
            .unwrap();
        capture
            .record(
                &report(12.0, &[0.96]),
                &[[12.0, 0.0], [13.0, 0.0]],
                PathStart::Continue,
                0.4,
                &cancel,
            )
            .unwrap();
        let s = &capture.schedule;
        assert_eq!(s.sample_count, 5);
        assert_eq!(s.length_mm, 5.0);
        assert_eq!(s.reduced_length_mm, 3.0);
        assert_eq!(s.blocks[0].entry_feed_mm_min, Some(120.0));
        assert_eq!(s.blocks[1].entry_feed_mm_min, Some(120.0));
        assert_eq!(s.blocks[2].entry_feed_mm_min, None);
        assert_eq!(s.blocks[1].samples[0].points_mm, [[10.0, 0.0], [11.0, 0.0]]);
        assert_eq!(s.blocks[1].samples[0].load_ratio, 0.43);
        assert!(s.blocks[1].samples[0].reduced);
        assert_eq!(s.replay_queries, 0);
        assert_eq!(
            s.blocks
                .iter()
                .flat_map(|b| b.samples.iter().map(|q| q.feed_mm_min))
                .collect::<Vec<_>>(),
            vec![800.0, 320.0, 320.0, 800.0, 320.0]
        );
        assert!((s.level_minutes - (2.0 / 800.0 + 3.0 / 320.0)).abs() < 1e-12);
        assert!(
            capture
                .record(
                    &report(13.0, &[0.4]),
                    &[[13.0, 0.0], [14.0, 0.0]],
                    PathStart::Continue,
                    0.4,
                    &cancel
                )
                .is_err()
        );
    }

    #[test]
    fn rough_z_contours_lab_choice_order_and_corner_threshold() {
        let cancel = AtomicBool::new(false);
        assert_eq!(LAB_CANDIDATES.len(), 6);
        assert_eq!(LAB_CANDIDATES[4], (false, 0.8, true));
        assert!(lab_better(&[0.0, 1.0, 20.0, 500.0], &[0.0, 2.0, 0.0, 1.0]));
        assert!(lab_better(&[0.0, 0.0, 1.0, 500.0], &[0.0, 0.0, 2.0, 1.0]));
        assert!(!lab_better(
            &[0.0, 0.0, 1.0, 500.0],
            &[0.0, 0.0, 1.0, 500.0]
        ));
        let mut score = LabScore::default();
        score.path(&[[0.0, 0.0], [1.0, 0.0]], &cancel).unwrap();
        score.path(&[[1.0, 0.0], [1.0, 1.0]], &cancel).unwrap();
        score.path(&[[1.0, 1.0], [1.0, 2.0]], &cancel).unwrap();
        assert_eq!(score.corners, 1);
    }

    #[test]
    fn nested_offsets_close_in_order_and_reject_open_arcs() {
        let cancel = AtomicBool::new(false);
        let grid = lattice([24, 24], vec![]);
        let mut states = vec![CellState::Free; 25 * 25];
        states[12 * 25 + 12] = CellState::Boundary;
        let rings = concentric(&grid, &states, 3., limits(), &cancel).unwrap();
        assert_eq!(rings.len(), 3);
        for (p, r) in rings.iter().zip([9.5, 6.5, 3.5]) {
            assert_eq!(p.first(), p.last());
            assert!(p.iter().all(|q| (length(*q, [12., 12.]) - r).abs() < 0.1));
        }
        states.fill(CellState::Free);
        states[0] = CellState::Boundary;
        assert!(
            concentric(&grid, &states, 3., limits(), &cancel)
                .unwrap()
                .is_empty()
        );
        cancel.store(true, Ordering::Relaxed);
        assert!(concentric(&grid, &states, 3., limits(), &cancel).is_err());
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
    fn rough_z_contours_implicit_island_and_diagonal() {
        let c = AtomicBool::new(false);
        let grid = lattice([4, 4], vec![CellState::Other; 16]);
        let mut st = vec![CellState::Free; 25];
        st[12] = CellState::Boundary;
        let p = offset_paths(&grid, &st, 10, 40, &c, |a, b, _, _| {
            Ok(Some([(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5]))
        })
        .unwrap();
        assert_eq!(p.len(), 1);
        assert_eq!(p[0].len(), 5);
        assert_eq!(p[0].first(), p[0].last());
        assert!(
            p[0].windows(2)
                .all(|p| p[0][0] != p[1][0] && p[0][1] != p[1][1])
        );
        assert!(contour_stops(&p[0]).len() >= 4);
        assert!(offset_paths(&grid, &st, 0, 40, &c, |a, _, _, _| Ok(Some(a))).is_err());
    }
    #[test]
    fn rough_z_contours_localized_residual_does_not_repeat_full_row() {
        let c = AtomicBool::new(false);
        let graph = PassGraph {
            axis: PassAxis::X,
            pitch_mm: Some(1.0),
            rows: vec![PassRow {
                across_mm: 2.0,
                intervals: vec![PassInterval {
                    along_mm: [0.0, 100.0],
                    possible_cut: true,
                }],
                uncertified: vec![],
            }],
            edges: vec![],
            queries: 0,
        };
        let p = localized_graph(
            &graph,
            &[[50.0, 2.0], [50.25, 2.0], [90.0, 20.0]],
            3.0,
            10,
            &c,
        )
        .unwrap();
        assert_eq!(p.rows[0].intervals.len(), 1);
        assert_eq!(p.rows[0].intervals[0].along_mm, [48.5, 51.75]);
        assert!(
            localized_graph(&graph, &[], 3.0, 10, &c)
                .unwrap()
                .rows
                .is_empty()
        );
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
                    points_mm: [[0.0, 0.0], [1.0, 0.0]],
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
    struct WallWithSpur;

    impl Domain for WallWithSpur {
        fn classify(
            &mut self,
            a: XY,
            b: XY,
            _: f64,
            cancel: &AtomicBool,
        ) -> Result<(CenterClass, bool), String> {
            check_cancel(cancel)?;
            let crosses = (a[1].min(b[1]) <= 0. && a[1].max(b[1]) >= 0.)
                && if a[1] == b[1] {
                    a[0].max(b[0]) >= -0.09
                } else {
                    a[0] + (b[0] - a[0]) * (-a[1] / (b[1] - a[1])) >= -0.09
                };
            if a[0].max(b[0]) >= 0. || crosses {
                Ok((CenterClass::ProtectedModel, false))
            } else {
                Ok((CenterClass::PossibleCut, true))
            }
        }

        fn areas(&self) -> MaterialAreas {
            MaterialAreas { estimate_mm2: 0., possible_mm2: 0. }
        }

        fn commit(&mut self, _: &[XY], _: PathStart, _: &AtomicBool) -> Result<SweepReport, String> {
            panic!("La prueba del contorno solo consulta geometría")
        }
    }

    #[test]
    fn rough_z_refines_final_offset_without_crossing_protected_spur() {
        let c = AtomicBool::new(false);
        let mut wall = WallWithSpur;
        let mut budget = Budget::default();
        for (ordinates, expect_full_shift) in [([1., 2.], true), ([-1., 1.], false)] {
            let vertices = ordinates.map(|y| {
                let guide = [-0.1, y];
                let near_model = nominal_offset_point(
                    guide, [1., 0.], 0.1, &mut wall, settings(), &mut budget, &c,
                ).unwrap();
                assert!(near_model[0] > -0.001 && near_model[0] < 0.);
                OffsetVertex { guide, near_model }
            });
            assert_eq!(
                certify(
                    &mut wall, vertices[0].near_model, vertices[1].near_model,
                    settings(), &mut budget, &c,
                ).unwrap(),
                expect_full_shift
            );
            let path = refine_offset_path(&vertices, &mut wall, settings(), &mut budget, &c).unwrap();
            assert!(certify(&mut wall, path[0], path[1], settings(), &mut budget, &c).unwrap());
            if expect_full_shift {
                assert_eq!(path, vertices.map(|v| v.near_model));
            } else {
                assert_eq!(path, vertices.map(|v| v.guide));
            }
        }
    }

    #[test]
    fn rough_z_contours_lab_fillet_arbitrary_angle_and_limits() {
        let cancel = AtomicBool::new(false);
        let mut o = Oracle {
            area: 10.0,
            blocked: false,
            reject_entry: false,
            previews: 0,
            commits: 0,
        };
        let r = LabRounding {
            pitch: 2.4,
            scale: 1.0,
            turn: TurnParameters {
                min_radius_mm: 0.5,
                chord_error_mm: 0.01,
                max_link_length_mm: 50.0,
            },
        };
        let mut budget = Budget::default();
        let b = [4.0, 0.0];
        let theta = 75.0_f64.to_radians();
        let c = [b[0] + 4.0 * theta.cos(), b[1] + 4.0 * theta.sin()];
        let arc = lab_fillet(
            [0.0, 0.0],
            b,
            c,
            r,
            100,
            &mut o,
            settings(),
            &mut budget,
            &cancel,
        )
        .unwrap()
        .unwrap();
        assert!((arc.radius - 1.2).abs() < 1e-12);
        let from = arc.points[0];
        let to = *arc.points.last().unwrap();
        let trim = 1.2 * (theta / 2.0).tan();
        assert!((from[0] - (4.0 - trim)).abs() < 1e-12 && from[1] == 0.0);
        assert!(length(to, [b[0] + trim * theta.cos(), b[1] + trim * theta.sin()]) < 1e-12);
        let center = [from[0], 1.2];
        for w in arc.points.windows(2) {
            let mid = [(w[0][0] + w[1][0]) * 0.5, (w[0][1] + w[1][1]) * 0.5];
            assert!(1.2 - length(mid, center) <= r.turn.chord_error_mm + 1e-12);
        }
        assert!(
            lab_fillet(
                [0.0, 0.0],
                [1.0, 0.0],
                [1.0, 1.0],
                r,
                100,
                &mut o,
                settings(),
                &mut budget,
                &cancel
            )
            .unwrap()
            .is_none()
        );
        assert!(
            lab_fillet(
                [0.0, 0.0],
                b,
                c,
                r,
                2,
                &mut o,
                settings(),
                &mut budget,
                &cancel
            )
            .unwrap()
            .is_none()
        );
        o.blocked = true;
        assert!(
            lab_fillet(
                [0.0, 0.0],
                b,
                c,
                r,
                100,
                &mut o,
                settings(),
                &mut budget,
                &cancel
            )
            .unwrap()
            .is_none()
        );
        assert_eq!(o.commits, 0);
    }
    #[test]
    fn rough_z_contours_lab_round_stopped_preserves_tangent_and_radius() {
        let cancel = AtomicBool::new(false);
        let mut o = Oracle {
            area: 10.0,
            blocked: false,
            reject_entry: false,
            previews: 0,
            commits: 0,
        };
        let r = LabRounding {
            pitch: 2.4,
            scale: 1.0,
            turn: TurnParameters {
                min_radius_mm: 0.5,
                chord_error_mm: 0.01,
                max_link_length_mm: 50.0,
            },
        };
        let mut budget = Budget::default();
        let previous = [[0.0, 0.0], [4.0, 0.0]];
        let link = [[4.0, 0.0], [4.0, 4.0]];
        let next = [[4.0, 4.0], [0.0, 4.0]];
        let rounded = lab_round_stopped(
            previous,
            link,
            next,
            r,
            100,
            &mut o,
            settings(),
            &mut budget,
            &cancel,
        )
        .unwrap()
        .unwrap();
        assert_eq!(rounded.arc_count, 2);
        assert_eq!(rounded.radius_mm, Some(1.2));
        assert!(length(rounded.points[0], [2.8, 0.0]) < 1e-12);
        assert!(length(*rounded.points.last().unwrap(), [2.8, 4.0]) < 1e-12);
        let mut full = vec![previous[0]];
        full.extend_from_slice(&rounded.points);
        full.push(next[1]);
        assert!(
            full.windows(3)
                .all(|w| lab_angle(w[0], w[1], w[2]).abs() <= std::f64::consts::PI / 18.0 + 1e-8)
        );
        assert_eq!(o.commits, 0);
    }
    #[test]
    fn rough_z_contours_lab_replay_rejects_lateral_without_clear_evidence() {
        let cancel = AtomicBool::new(false);
        let mut o = Oracle {
            area: 10.0,
            blocked: false,
            reject_entry: false,
            previews: 0,
            commits: 0,
        };
        let e = EntryPath {
            kind: EntryKind::Lateral,
            points: vec![[0.0, 0.0, 12.0], [0.0, 0.0, 4.0], [4.0, 0.0, 4.0]],
            stop_at: vec![1],
            level_start: 1,
        };
        let mut budget = Budget::default();
        // Oracle devuelve PossibleCut sin evidencia de vacio. No se puede
        // reutilizar una entrada que era libre en el plan sin redondear.
        assert!(
            lab_replay_entry(&e, [4.0, 0.0], &mut o, settings(), &mut budget, &cancel)
                .unwrap()
                .is_none()
        );
        assert_eq!(o.commits, 0);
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
        assert_eq!(counts.last_failed_start, Some(path[0]));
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
        assert!(
            matches!(&out[0].access, ComplementAccess::Entry(e) if e.kind == EntryKind::Vertical)
        );
        assert_eq!(
            evaluate_path(
                &mut o,
                &path,
                ComplementKind::Recovery,
                None,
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
    fn continuation_policy() -> ContinuationPolicy {
        ContinuationPolicy {
            turn: TurnParameters {
                min_radius_mm: 0.5,
                chord_error_mm: 0.01,
                max_link_length_mm: 50.0,
            },
            limits: TurnLimits {
                max_points_per_link: 1000,
                max_geometry_queries: 10000,
                max_previews: 1000,
            },
            preferred_radius: 1.0,
            attack_area_limit: 0.5,
            marginal_area: 0.0625,
            filter_marginal: true,
        }
    }
    struct ContinuousOracle {
        inner: Oracle,
        clear: bool,
        block_link: bool,
        committed_start: Option<PathStart>,
    }
    impl Domain for ContinuousOracle {
        fn areas(&self) -> MaterialAreas {
            self.inner.areas()
        }
        fn classify(
            &mut self,
            a: XY,
            b: XY,
            z: f64,
            cancel: &AtomicBool,
        ) -> Result<(CenterClass, bool), String> {
            if self.block_link && (a[0] < 2.0 || b[0] < 2.0) {
                return Ok((CenterClass::ProtectedModel, false));
            }
            self.inner.classify(a, b, z, cancel)
        }
        fn commit(
            &mut self,
            p: &[XY],
            start: PathStart,
            _cancel: &AtomicBool,
        ) -> Result<SweepReport, String> {
            if start == PathStart::Continue {
                assert_eq!(p.first(), Some(&[1.0, 0.0]));
            }
            self.committed_start = Some(start);
            let report = self.inner.report(self.inner.area);
            self.inner.area = 0.0;
            Ok(report)
        }
    }
    impl ComplementDomain for ContinuousOracle {
        fn preview(&mut self, p: &[XY], cancel: &AtomicBool) -> Result<SweepReport, String> {
            self.inner.preview(p, cancel)
        }
        fn last_motion(&self) -> Option<[XY; 2]> {
            Some([[0.0, 0.0], [1.0, 0.0]])
        }
        fn clear_segment(&self, _: XY, _: XY, _: &AtomicBool) -> Result<bool, String> {
            Ok(self.clear)
        }
        fn preview_continue(&mut self, _: &[XY], _: &AtomicBool) -> Result<SweepReport, String> {
            Ok(self.inner.report(if self.clear { 0.0 } else { 0.125 }))
        }
    }
    #[test]
    fn rough_z_contours_continuation_void_attack_and_blocked() {
        let c = AtomicBool::new(false);
        for (clear, block) in [(true, false), (false, false), (false, true)] {
            let mut o = ContinuousOracle {
                inner: Oracle {
                    area: 4.0,
                    blocked: false,
                    reject_entry: false,
                    previews: 0,
                    commits: 0,
                },
                clear,
                block_link: block,
                committed_start: None,
            };
            let mut counts = ComplementCounts::default();
            let mut out = Vec::new();
            let result = evaluate_path(
                &mut o,
                &[[3.0, 0.0], [4.0, 0.0]],
                ComplementKind::Contour {
                    radial_reserve_mm: 0.0,
                },
                None,
                Some(continuation_policy()),
                settings(),
                0.5,
                limits(),
                &mut Budget::default(),
                &mut counts,
                &mut out,
                &c,
            )
            .unwrap();
            assert_eq!(result, Outcome::Executed);
            if block {
                assert_eq!(o.committed_start, Some(PathStart::AssumeEntry));
                assert!(matches!(&out[0].access, ComplementAccess::Entry(_)));
            } else {
                assert_eq!(o.committed_start, Some(PathStart::Continue));
                assert!(
                    matches!(&out[0].access, ComplementAccess::Link { nominal_clear, .. } if *nominal_clear == clear)
                );
                assert_eq!(counts.void_links + counts.attack_links, 1);
            }
        }
    }
    #[test]
    fn rough_z_contours_marginal_recovery_keeps_residual() {
        let c = AtomicBool::new(false);
        let mut o = Oracle {
            area: 0.0625,
            blocked: false,
            reject_entry: false,
            previews: 0,
            commits: 0,
        };
        let mut counts = ComplementCounts::default();
        let mut out = Vec::new();
        assert_eq!(
            evaluate_path(
                &mut o,
                &[[1.0, 1.0], [2.0, 1.0]],
                ComplementKind::Recovery,
                None,
                Some(continuation_policy()),
                settings(),
                0.5,
                limits(),
                &mut Budget::default(),
                &mut counts,
                &mut out,
                &c
            )
            .unwrap(),
            Outcome::Marginal
        );
        assert_eq!(o.area, 0.0625);
        assert_eq!(o.commits, 0);
        assert_eq!(counts.marginal_recovery, 1);
        assert!(out.is_empty());
        o.area = 0.125;
        assert_eq!(
            evaluate_path(
                &mut o,
                &[[1.0, 1.0], [2.0, 1.0]],
                ComplementKind::Recovery,
                None,
                Some(continuation_policy()),
                settings(),
                0.5,
                limits(),
                &mut Budget::default(),
                &mut counts,
                &mut out,
                &c
            )
            .unwrap(),
            Outcome::Executed
        );
        assert_eq!(o.commits, 1);
        assert_eq!(counts.marginal_recovery, 1);
    }
    #[test]
    fn rough_z_contours_no_contour_marginal_independent_keeps_material() {
        let c = AtomicBool::new(false);
        let mut policy = continuation_policy();
        policy.filter_marginal = false;
        let mut o = Oracle {
            area: 0.0625,
            blocked: false,
            reject_entry: false,
            previews: 0,
            commits: 0,
        };
        let mut counts = ComplementCounts::default();
        let mut out = Vec::new();
        for (area, expected) in [(0.0625, Outcome::Marginal), (0.125, Outcome::Executed)] {
            o.area = area;
            assert_eq!(
                evaluate_path_mode(
                    &mut o,
                    &[[1.0, 1.0], [2.0, 1.0]],
                    ComplementKind::Recovery,
                    None,
                    Some(policy),
                    AccessMode::IndependentOnly,
                    settings(),
                    0.5,
                    limits(),
                    &mut Budget::default(),
                    &mut counts,
                    &mut out,
                    &c,
                )
                .unwrap(),
                expected
            );
            if expected == Outcome::Marginal {
                assert_eq!(o.area, area);
                assert_eq!(o.commits, 0);
                assert!(out.is_empty());
                assert_eq!(o.previews, 2);
            }
        }
        assert_eq!(o.commits, 1);
        assert_eq!(counts.marginal_recovery, 1);
    }
    #[test]
    fn rough_z_contours_stopped_recovery_link_certified_and_explicit() {
        let c = AtomicBool::new(false);
        let mut policy = continuation_policy();
        policy.filter_marginal = false;
        for blocked in [false, true] {
            let mut o = ContinuousOracle {
                inner: Oracle {
                    area: 4.0,
                    blocked: false,
                    reject_entry: false,
                    previews: 0,
                    commits: 0,
                },
                clear: true,
                block_link: blocked,
                committed_start: None,
            };
            let mut counts = ComplementCounts::default();
            let mut out = Vec::new();
            let outcome = evaluate_path_mode(
                &mut o,
                &[[3.0, 0.0], [4.0, 0.0]],
                ComplementKind::Recovery,
                None,
                Some(policy),
                AccessMode::StoppedOnly,
                settings(),
                0.5,
                limits(),
                &mut Budget::default(),
                &mut counts,
                &mut out,
                &c,
            )
            .unwrap();
            if blocked {
                assert_eq!(outcome, Outcome::NoLink);
                assert_eq!(o.committed_start, None);
                assert!(out.is_empty());
                assert_eq!(counts.stopped_links, 0);
                assert_eq!(o.inner.area, 4.0);
            } else {
                assert_eq!(outcome, Outcome::Executed);
                assert_eq!(o.committed_start, Some(PathStart::Continue));
                assert!(
                    matches!(&out[0].access, ComplementAccess::StoppedLink { points, nominal_clear: true } if *points == [[1.0, 0.0], [3.0, 0.0]])
                );
                assert_eq!(counts.stopped_links, 1);
                assert_eq!(counts.void_links, 1);
                assert_eq!(out[0].stop_at, vec![1]);
            }
        }
    }
    #[test]
    fn rough_z_contours_grouped_recovery_prefers_near_certified_link() {
        let c = AtomicBool::new(false);
        let mut policy = continuation_policy();
        policy.filter_marginal = false;
        let graph = PassGraph {
            axis: PassAxis::X,
            pitch_mm: Some(1.0),
            rows: vec![
                PassRow {
                    across_mm: 0.0,
                    intervals: vec![PassInterval {
                        along_mm: [3.0, 4.0],
                        possible_cut: true,
                    }],
                    uncertified: vec![],
                },
                PassRow {
                    across_mm: 10.0,
                    intervals: vec![PassInterval {
                        along_mm: [3.0, 4.0],
                        possible_cut: true,
                    }],
                    uncertified: vec![],
                },
            ],
            edges: vec![],
            queries: 0,
        };
        let mut o = ContinuousOracle {
            inner: Oracle {
                area: 4.0,
                blocked: false,
                reject_entry: false,
                previews: 0,
                commits: 0,
            },
            clear: true,
            block_link: false,
            committed_start: None,
        };
        let mut counts = ComplementCounts::default();
        let mut out = Vec::new();
        recover_grouped(
            &graph,
            PassSense::Bidirectional,
            Some(policy),
            &mut o,
            settings(),
            0.5,
            limits(),
            &mut Budget::default(),
            &mut counts,
            &mut out,
            &c,
        )
        .unwrap();
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].points, vec![[3.0, 0.0], [4.0, 0.0]]);
        assert!(matches!(
            &out[0].access,
            ComplementAccess::Link {
                nominal_clear: true,
                ..
            }
        ));
        assert_eq!(counts.stopped_links, 0);
        assert_eq!(counts.void_links, 1);
        assert_eq!(counts.no_new_material, 1);
        assert_eq!(o.inner.area, 0.0);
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
            None,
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
                None,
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

// Comparar la ruta completa de cada candidato (incluidos enlaces, residual,
// redondeos y contadores) con el mismo candidato que reconstruye sus grafos.
// El fixture STL y los parametros se comparten con la regresion multinivel.
#[cfg(test)]
pub(super) fn check_candidate_graph_reuse(
    g: &mut LevelGeometry<'_>,
    p: super::multilevel::LayerParameters,
    l: super::multilevel::LayerLimits,
    cancel: &AtomicBool,
) {
    let mut graphs = CandidateGraphs::default();
    for (index, &(distance_first, density, compact)) in LAB_CANDIDATES.iter().enumerate() {
        let mut run = |cache: &mut CandidateGraphs| {
            g.plan_lab_candidate(
                p.passes,
                l.passes,
                p.material,
                l.material,
                p.sense,
                l.planning,
                p.turns,
                l.turns,
                p.entries,
                l.entries,
                p.complements,
                l.complements,
                ChainPolicy {
                    distance_first,
                    compact,
                },
                density,
                index,
                cache,
                cancel,
            )
            .unwrap()
        };
        let reused = run(&mut graphs);
        let fresh = run(&mut CandidateGraphs::default());
        assert_eq!(
            reused,
            fresh,
            "Candidato Z {}: diferencia al reutilizar grafos",
            index + 1
        );
        assert_eq!(
            lab_rank(&reused, p.entries.max_axial_mm, cancel).unwrap(),
            lab_rank(&fresh, p.entries.max_axial_mm, cancel).unwrap()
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
            max_feed_samples: 200_000,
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
                    feed: FeedParameters::default(),
                },
                limits,
                TurnParameters {
                    min_radius_mm: 0.25,
                    chord_error_mm: 0.005,
                    max_link_length_mm: 50.0,
                },
                None,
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
    check_recovery_before_contours(g, cancel);
}

#[cfg(all(test, windows))]
fn check_recovery_before_contours(g: &mut LevelGeometry<'_>, cancel: &AtomicBool) {
    use super::{entries::EntryFallback, passes::PassAxis};
    let (z, top, radius) = g.access_context(cancel).unwrap();
    let pass = PassParameters {
        axis: PassAxis::X,
        max_step_percent: 40.,
        boundary_resolution_mm: 0.025,
    };
    let material = MaterialParameters {
        cell_mm: 0.25,
        load_sample_mm: 0.5,
        boundary_resolution_mm: 0.025,
    };
    let material_limits = MaterialLimits {
        max_cells: 100_000,
        max_cell_visits: 1_000_000,
        max_samples: 5000,
        max_geometry_queries: 100_000,
        max_saved_segments: 5000,
    };
    let turn = TurnParameters {
        min_radius_mm: 0.5,
        chord_error_mm: 0.01,
        max_link_length_mm: 5.,
    };
    let turn_limits = TurnLimits {
        max_points_per_link: 100,
        max_geometry_queries: 100_000,
        max_previews: 1000,
    };
    let entry = EntryParameters {
        prefer_lateral: false,
        max_lateral_mm: 5.,
        fallback: EntryFallback::Vertical,
        approach_z_mm: 12.,
        max_axial_mm: 6.,
        boundary_resolution_mm: 0.025,
    };
    let entry_limits = EntryLimits {
        max_points_per_entry: 100,
        max_geometry_queries: 100_000,
        max_candidates: 1000,
    };
    let params = ComplementParameters {
        contour: true,
        contour_cell_mm: 0.5,
        recovery_step_percent: 20.,
        feed: FeedParameters::default(),
    };
    let limits = ComplementLimits {
        max_contour_layers: 10,
        max_grid_cells: 100_000,
        max_paths: 2000,
        max_points_per_path: 2000,
        max_previews: 2000,
        max_residual_samples: 100_000,
        max_feed_samples: 200_000,
    };
    let settings = Settings::new(Context { z, top, radius }, entry, entry_limits).unwrap();
    let mut domain = g.level_material(material, material_limits, cancel).unwrap();
    let initial = domain.areas();
    let mut paths = Vec::new();
    let mut budget = Budget::default();
    let mut counts = ComplementCounts::default();
    let contour = ComplementKind::Contour {
        radial_reserve_mm: 0.,
    };
    let recovery = [[2., 1. + 1.95 * radius], [3.5, 1. + 1.95 * radius]];
    for (points, kind) in [
        ([[2., 1.], [3.5, 1.]], contour),
        ([[16., 17.], [17.5, 17.]], contour),
        (recovery, ComplementKind::Recovery),
    ] {
        assert_eq!(
            evaluate_path(
                &mut domain,
                &points,
                kind,
                None,
                None,
                settings,
                0.4,
                limits,
                &mut budget,
                &mut counts,
                &mut paths,
                cancel,
            )
            .unwrap(),
            Outcome::Executed,
        );
    }
    assert_eq!(
        recovery_before_contours(&paths, 2. * radius, 10, cancel).unwrap(),
        Some(vec![2, 0, 1])
    );
    assert!(
        recovery_before_contours(&paths, radius, 10, cancel)
            .unwrap()
            .is_none()
    );
    assert!(
        recovery_before_contours(&paths, 2. * radius, 1, cancel)
            .unwrap()
            .is_none()
    );
    let remaining = domain.areas();
    let residual = domain
        .residual_breakdown(limits.max_residual_samples, cancel)
        .unwrap();
    drop(domain);
    let base = ComplementedLevel {
        main: AccessiblePlan {
            passes: Vec::new(),
            deferred: Vec::new(),
            initial_material: initial,
            remaining_at_level: initial,
            uncertified_intervals: 0,
            initial_transit_intervals: 0,
            geometry_queries: 0,
            entry_candidates: 0,
        },
        complementary: paths,
        counts,
        after_recovery: remaining,
        remaining,
        residual,
        geometry_queries: budget.queries,
        entry_candidates: budget.candidates,
        contour_enabled: true,
        recovery_uncertified_intervals: 0,
        selected_lab_candidate: 0,
        rounding_edits: 0,
        rounding_scale: 0.,
        rounding_replay_queries: 0,
        rounding_replay_previews: 0,
        feed: FeedSchedule::new(params.feed),
    };
    let candidate = g
        .try_recovery_before_contours(
            &base,
            pass,
            material,
            material_limits,
            turn,
            turn_limits,
            entry,
            entry_limits,
            params,
            limits,
            cancel,
        )
        .unwrap()
        .expect("El remate cabe antes del contorno local");
    assert_eq!(candidate.complementary[0].kind, ComplementKind::Recovery);
    assert_eq!(candidate.complementary[0].points, recovery);
    assert_eq!(candidate.feed.blocks.len(), 3);
    assert!(candidate.remaining.estimate_mm2 <= base.remaining.estimate_mm2 + 1e-7);
    assert!(lab_rank(&candidate, 6., cancel).unwrap()[3] < lab_rank(&base, 6., cancel).unwrap()[3]);
}
