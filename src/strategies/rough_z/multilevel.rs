//! Ejecucion nominal multinivel. No genera NC ni transfiere material fisico
//! a otras operaciones. Cada nivel utiliza el planificador Z existente.
use super::contours::{
    ComplementAccess, ComplementLimits, ComplementParameters, ComplementedLevel, FeedBlock,
};
use super::entries::{self, EntryKind, EntryLimits, EntryParameters, EntryPath};
use super::material::{
    Capsule, MaterialAreas, MaterialLimits, MaterialParameters, ResidualBreakdown,
};
use super::passes::{PassLimits, PassParameters, segment_envelope};
use super::planning::{PassSense, PlanningLimits};
use super::trace_line;
use super::turns::{TurnLimits, TurnParameters};
use super::{
    AreaXY, Bounds, ContactQuery, CutterGeometry, GeometryAffine, Level, LevelGeometry,
    LevelInputs, MaterialInput, Rect, check_cancel,
};
#[cfg(test)]
use super::{ContactEngineLimits, TracePhase, valid_bounds};
use std::{ops::Range, path::Path, sync::atomic::AtomicBool};

type XY = [f64; 2];
type XYZ = [f64; 3];

use super::Material as PlanarMaterial;
use super::{Material, cell_envelope};
#[path = "multilevel_zgrid.rs"]
mod grid_plan;
pub(crate) use grid_plan::plan_grid;

#[derive(Clone, Copy, Debug)]
pub struct LayerParameters {
    pub passes: PassParameters,
    pub material: MaterialParameters,
    pub sense: PassSense,
    pub turns: TurnParameters,
    pub entries: EntryParameters,
    pub complements: ComplementParameters,
    /// Porcentaje del paso Z efectivo. approach_z_mm es el despeje global.
    pub void_height_percent: f64,
}
#[derive(Clone, Copy, Debug)]
pub struct LayerLimits {
    pub passes: PassLimits,
    pub material: MaterialLimits,
    pub planning: PlanningLimits,
    pub turns: TurnLimits,
    pub entries: EntryLimits,
    pub complements: ComplementLimits,
    pub max_levels: usize,
    pub max_moves: usize,
    /// Presupuestos acumulados de la ejecucion multinivel.
    pub max_height_cell_visits: usize,
    pub max_transfer_queries: usize,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MoveKind {
    Lift,
    Traverse,
    Entry,
    Cut,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LayerMove {
    pub from_mm: XYZ,
    pub to_mm: XYZ,
    pub kind: MoveKind,
    /// Todos son desplazamientos controlados; no se emiten rapidos NC.
    pub feed_mm_min: f64,
    pub stop_after: bool,
}
/// Solo del candidato elegido. No interviene en la seleccion ni en el material.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LevelLinks {
    pub air: usize,
    pub lateral: usize,
    pub stock: usize,
    pub model: usize,
    pub excluded: usize,
    pub changes: usize,
    pub stationary: usize,
    pub indirect: usize,
}
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LayerQuality {
    pub removed_mm3: Option<f64>,
    pub links: LevelLinks,
    pub protected: bool,
    pub x: usize,
    pub y: usize,
    pub air: usize,
    pub lateral: usize,
    pub vertical: usize,
    pub ramp: usize,
    pub helix: usize,
    pub recovery: usize,
    pub recovery_mm: f64,
    pub unloaded_mm: f64,
    pub heavy_mm: f64,
    // Diagnóstico de área nueva por distancia, sin intervenir en el avance.
    pub over_nominal_mm: f64,
    pub over_trigger_mm: f64,
    pub over_at_feed_mm: f64,
    pub over_parallel_mm: f64,
    pub reduced_mm: f64,
    pub uncertified: usize,
}
impl LayerQuality {
    fn entry(&mut self, kind: EntryKind) {
        match kind {
            EntryKind::Air => self.air += 1,
            EntryKind::Lateral => self.lateral += 1,
            EntryKind::Vertical => self.vertical += 1,
            EntryKind::Ramp => self.ramp += 1,
            EntryKind::Helix => self.helix += 1,
        }
    }
    fn measure(plan: &ComplementedLevel, target: f64, cancel: &AtomicBool) -> Result<Self, String> {
        let mut q = Self::default();
        for p in &plan.main.passes {
            check_cancel(cancel)?;
            if p.points[0][1] == p.points[1][1] {
                q.x += 1;
            } else {
                q.y += 1;
            }
            if let Some(e) = &p.entry {
                q.entry(e.kind);
            }
        }
        for path in &plan.complementary {
            check_cancel(cancel)?;
            if let ComplementAccess::Entry(e) = &path.access {
                q.entry(e.kind);
            }
            if matches!(path.kind, super::contours::ComplementKind::Recovery) {
                q.recovery += 1;
                for pair in path.points.windows(2) {
                    check_cancel(cancel)?;
                    q.recovery_mm += (pair[0][0] - pair[1][0]).hypot(pair[0][1] - pair[1][1]);
                }
            }
        }
        for pending in &plan.main.deferred {
            if pending.reason == entries::DeferredReason::PassNotCertified {
                q.uncertified += 1;
            }
        }
        for (index, block) in plan.feed.blocks.iter().enumerate() {
            let start = plan.main.passes.get(index).map(|p| p.points[0]);
            let mut parallel = false;
            for sample in &block.samples {
                check_cancel(cancel)?;
                let [a, b] = sample.points_mm;
                let length = (a[0] - b[0]).hypot(a[1] - b[1]);
                if cfg!(debug_assertions) {
                    parallel |= start == Some(a);
                    if sample.load_ratio > target {
                        q.over_nominal_mm += length;
                        if parallel { q.over_parallel_mm += length; }
                        if !sample.reduced { q.over_at_feed_mm += length; }
                    }
                    if sample.load_ratio > target + 0.05 {
                        q.over_trigger_mm += length;
                    }
                }
                if sample.load_ratio == 0. {
                    q.unloaded_mm += length;
                }
                if sample.load_ratio >= 0.95 {
                    q.heavy_mm += length;
                }
                if sample.reduced {
                    q.reduced_mm += length;
                }
            }
        }
        Ok(q)
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct LayerRecord {
    pub quality: LayerQuality,
    /// Un inicio de pasada sin acceso, no el centro de la cavidad.
    pub pending_xy: Option<[f64; 2]>,
    pub z_mm: f64,
    pub step_mm: f64,
    pub moves: Range<usize>,
    pub main_passes: usize,
    pub complements: usize,
    pub deferred: usize,
    pub entry_not_found: usize,
    pub remaining: MaterialAreas,
    pub residual: ResidualBreakdown,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LayerStatus {
    ReachedFloor,
    /// Se alcanzo la ultima cota, pero quedan residuos sin resolver.
    Incomplete,
    /// Solo vista parcial Z-grid con accesos pendientes identificados.
    AccessResidual {
        first_z: f64,
        pending: usize,
    },
    /// Vista diagnostica del prefijo aceptado antes de agotar candidatos por ranurado.
    /// Nunca incluye el candidato rechazado; no alcanza el fondo solicitado.
    SlotBlocked {
        z_mm: f64,
        pt: [f64; 2],
        pending: usize,
    },
    /// Se ha ejecutado solo el prefijo certificado, con retirada final.
    Blocked {
        z_mm: f64,
    },
}
#[derive(Debug, PartialEq)]
pub struct LayeredPlan {
    pub start_mm: Option<XYZ>,
    pub moves: Vec<LayerMove>,
    pub layers: Vec<LayerRecord>,
    pub status: LayerStatus,
    // Resultado historico, exclusivo de las regresiones continuas.
    #[cfg(test)]
    pub height_cells: [usize; 2],
    #[cfg(test)]
    pub upper_z_mm: Vec<f64>,
    pub raised_transfers: usize,
    pub global_transfers: usize,
    pub height_cell_visits: usize,
    pub transfer_queries: usize,
}
fn push<T>(v: &mut Vec<T>, x: T) -> Result<(), String> {
    v.try_reserve(1)
        .map_err(|_| "Memoria insuficiente para multinivel Z")?;
    v.push(x);
    Ok(())
}
fn positive(x: f64) -> bool {
    x.is_finite() && x > 0.0
}
fn xy(p: XYZ) -> XY {
    [p[0], p[1]]
}
fn xyz(p: XY, z: f64) -> XYZ {
    [p[0], p[1], z]
}
fn levels(
    top: f64,
    floor: f64,
    max_step: f64,
    cap: usize,
    cancel: &AtomicBool,
) -> Result<Vec<f64>, String> {
    if !top.is_finite() || !floor.is_finite() || !positive(max_step) || cap == 0 {
        return Err("Cotas o presupuesto multinivel invalidos".into());
    }
    let mut out = Vec::new();
    let mut previous = top;
    while previous > floor {
        check_cancel(cancel)?;
        let mut z = (previous - max_step).max(floor);
        if previous - z > max_step || z + max_step < previous {
            z = z.next_up();
        }
        if !z.is_finite() || z >= previous || previous - z > max_step || out.len() >= cap {
            return Err("Paso Z no representable o presupuesto de niveles agotado".into());
        }
        push(&mut out, z)?;
        previous = z;
    }
    Ok(out)
}

// Ensayo de coste del seccionado, no un dominio geometrico certificado.
// Se conserva la geometria original del planificador Z.
#[derive(Debug, PartialEq)]
enum ProbeCut {
    Empty,
    Tangent,
    Coplanar,
    Segment([[f64; 2]; 2]),
}

fn probe_cut(triangle: [[f64; 3]; 3], z: f64) -> Result<ProbeCut, String> {
    if triangle.iter().all(|p| p[2] == z) {
        return Ok(ProbeCut::Coplanar);
    }
    let mut points = [[0.0; 2]; 3];
    let mut n = 0;
    let mut add_point = |p: [f64; 2]| -> Result<(), String> {
        if !p.iter().all(|v| v.is_finite()) {
            return Err("Interseccion STL no finita".into());
        }
        if !points[..n].contains(&p) {
            if n == points.len() {
                return Err("Interseccion STL incoherente".into());
            }
            points[n] = p;
            n += 1;
        }
        Ok(())
    };
    for p in triangle {
        if p[2] == z {
            add_point([p[0], p[1]])?;
        }
    }
    for (i, j) in [(0, 1), (1, 2), (2, 0)] {
        let (mut a, mut b) = (triangle[i], triangle[j]);
        if a[2] > b[2] {
            std::mem::swap(&mut a, &mut b);
        }
        if a[2] < z && z < b[2] {
            // Orden canonico: dos caras que comparten arista producen el
            // mismo punto sin depender del sentido del triangulo.
            let t = (z - a[2]) / (b[2] - a[2]);
            add_point([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t])?;
        }
    }
    match n {
        0 => Ok(ProbeCut::Empty),
        1 => Ok(ProbeCut::Tangent),
        2 => Ok(ProbeCut::Segment([points[0], points[1]])),
        _ => Err("Interseccion STL con mas de dos extremos".into()),
    }
}

#[derive(Default)]
struct ProbeSection {
    endpoints: Vec<[u64; 2]>,
    // Aristas contenidas en Z: extremos canonicos y tercer vertice por encima.
    plane_edges: Vec<([[u64; 2]; 2], bool)>,
    tangencies: usize,
    coplanar: usize,
}

impl ProbeSection {
    fn add_triangle(
        &mut self,
        tri: [XYZ; 3],
        z: f64,
        endpoint_count: &mut usize,
        limit: usize,
    ) -> Result<(), String> {
        match probe_cut(tri, z)? {
            ProbeCut::Empty => {}
            ProbeCut::Tangent => self.tangencies += 1,
            ProbeCut::Coplanar => self.coplanar += 1,
            ProbeCut::Segment(points) => {
                if (*endpoint_count).saturating_add(2) > limit {
                    return Err("Ensayo STL: limite de extremos alcanzado".into());
                }
                let mut keys = points.map(|p| p.map(|v| if v == 0.0 { 0 } else { v.to_bits() }));
                if tri.iter().filter(|p| p[2] == z).count() == 2 {
                    keys.sort_unstable();
                    push(&mut self.plane_edges, (keys, tri.iter().any(|p| p[2] > z)))?;
                } else {
                    self.endpoints
                        .try_reserve(2)
                        .map_err(|_| "Memoria insuficiente para extremos STL")?;
                    self.endpoints.extend_from_slice(&keys);
                }
                *endpoint_count += 2;
            }
        }
        Ok(())
    }

    // Conserva los anillos exactos de la seccion si son validos (incluidas las
    // tapas). Las caras coplanares completas y contactos aislados permanecen
    // protegidos por UpperProjection, que recorta con >= y conserva puntos y
    // segmentos. No introducir las diagonales de triangulacion en los anillos.
    // Si una arista compartida en Z duplica o ramifica el contorno, reconstruir
    // el limite desde arriba mediante paridad, sin mover el plano de corte.
    fn topology(
        &self,
        planar_preview: bool,
        cancel: &AtomicBool,
    ) -> Result<(ProbeTopology, bool), String> {
        if self.plane_edges.is_empty() {
            return Ok((probe_topology(&self.endpoints, cancel)?, false));
        }
        let mut endpoints = Vec::new();
        endpoints
            .try_reserve_exact(self.endpoints.len() + 2 * self.plane_edges.len())
            .map_err(|_| "Memoria insuficiente para topologia STL")?;
        endpoints.extend_from_slice(&self.endpoints);
        for (edge, _) in &self.plane_edges {
            check_cancel(cancel)?;
            endpoints.extend_from_slice(edge);
        }
        let raw = probe_topology(&endpoints, cancel)?;
        if !planar_preview || raw.chains.iter().all(|chain| chain.closed) {
            return Ok((raw, false));
        }
        let mut edges = Vec::new();
        edges
            .try_reserve_exact(self.plane_edges.len())
            .map_err(|_| "Memoria insuficiente para aristas en plano STL")?;
        edges.extend_from_slice(&self.plane_edges);
        edges.sort_unstable_by_key(|(edge, _)| *edge);
        // Sin aristas repetidas no hay evidencia de una costura tangencial:
        // conservar el rechazo original de una seccion abierta.
        if !edges.windows(2).any(|w| w[0].0 == w[1].0) {
            return Ok((raw, false));
        }
        drop(raw);
        endpoints.truncate(self.endpoints.len());
        let mut start = 0;
        while start < edges.len() {
            check_cancel(cancel)?;
            let mut end = start + 1;
            while end < edges.len() && edges[end].0 == edges[start].0 {
                end += 1;
            }
            // En una malla manifold una arista tiene a lo sumo dos caras
            // no coplanares incidentes. No ocultar geometria no manifold.
            if end - start > 2 {
                return Err("Seccion STL: arista en plano con mas de dos caras".into());
            }
            let above = edges[start..end].iter().filter(|(_, up)| *up).count();
            if above % 2 == 1 {
                endpoints.extend_from_slice(&edges[start].0);
            }
            start = end;
        }
        Ok((probe_topology(&endpoints, cancel)?, true))
    }
}

// Topologia de diagnostico: igualdad exacta de extremos, sin soldar huecos.
// Cada arista se consume una sola vez. Las bifurcaciones no se atraviesan.
struct ProbeChain {
    vertices: Vec<usize>,
    closed: bool,
}
struct ProbeTopology {
    points: Vec<[u64; 2]>,
    adjacency: Vec<Vec<usize>>,
    edges: Vec<[usize; 2]>,
    chains: Vec<ProbeChain>,
}
fn probe_topology(endpoints: &[[u64; 2]], cancel: &AtomicBool) -> Result<ProbeTopology, String> {
    use std::collections::BTreeMap;
    if endpoints.len() % 2 != 0 {
        return Err("Extremos STL sin pareja".into());
    }
    let mut ids = BTreeMap::new();
    let mut points = Vec::new();
    let mut adjacency: Vec<Vec<usize>> = Vec::new();
    let mut edges = Vec::new();
    for segment in endpoints.chunks_exact(2) {
        check_cancel(cancel)?;
        let mut edge = [0; 2];
        for (i, &point) in segment.iter().enumerate() {
            let id = *ids.entry(point).or_insert_with(|| {
                let id = points.len();
                points.push(point);
                adjacency.push(Vec::new());
                id
            });
            edge[i] = id;
            adjacency[id].push(edges.len());
        }
        edges.push(edge);
    }
    drop(ids);
    let mut used = vec![false; edges.len()];
    let mut chains = Vec::new();
    for closed_pass in [false, true] {
        for start in 0..points.len() {
            check_cancel(cancel)?;
            if (adjacency[start].len() == 2) != closed_pass {
                continue;
            }
            for &first in &adjacency[start] {
                if used[first] {
                    continue;
                }
                let mut vertices = vec![start];
                let mut vertex = start;
                let mut edge = first;
                loop {
                    check_cancel(cancel)?;
                    if used[edge] {
                        return Err("Arista STL recorrida dos veces".into());
                    }
                    used[edge] = true;
                    let [a, b] = edges[edge];
                    vertex = if a == vertex {
                        b
                    } else if b == vertex {
                        a
                    } else {
                        return Err("Incidencia STL incoherente".into());
                    };
                    vertices.push(vertex);
                    if vertex == start || adjacency[vertex].len() != 2 {
                        break;
                    }
                    let Some(next) = adjacency[vertex].iter().copied().find(|&e| !used[e]) else {
                        break;
                    };
                    edge = next;
                }
                // Un ciclo de dos aristas duplicadas no es un anillo poligonal.
                let closed = closed_pass && vertex == start && vertices.len() >= 4;
                chains.push(ProbeChain { vertices, closed });
            }
        }
    }
    if used.iter().any(|&v| !v) {
        return Err("Aristas STL sin recorrer".into());
    }
    Ok(ProbeTopology {
        points,
        adjacency,
        edges,
        chains,
    })
}

// Ensayo 2D: un offset es la union del interior par-impar, las bandas de
// arista y los discos de vertice. No se aproxima por celdas ni se genera NC.
struct ProbeOffset {
    edges: Vec<[XY; 2]>,
    strips: Vec<[XY; 4]>,
    vertices: Vec<XY>,
    boxes: Vec<([f64; 2], [f64; 2])>,
    radius: f64,
    tool_radius: f64,
}

fn probe_section_obstacle(b: Bounds, z: f64) -> bool {
    b.min[2] <= z && z <= b.max[2]
}

fn probe_prepare_offset(
    topology: &ProbeTopology,
    inputs: LevelInputs<'_>,
    z: f64,
    swap: bool,
    radius: f64,
    tool_radius: f64,
    cancel: &AtomicBool,
) -> Result<ProbeOffset, String> {
    if !positive(radius)
        || !positive(tool_radius)
        || !radius.powi(2).is_finite()
        || !tool_radius.powi(2).is_finite()
    {
        return Err("Radio 2D no representable".into());
    }
    let xy = |p: XY| if swap { [p[1], p[0]] } else { p };
    let mut offset = ProbeOffset {
        edges: Vec::new(),
        strips: Vec::new(),
        vertices: Vec::new(),
        boxes: Vec::new(),
        radius,
        tool_radius,
    };
    for chain in &topology.chains {
        check_cancel(cancel)?;
        if !chain.closed {
            return Err("Seccion abierta o ramificada".into());
        }
        for ids in chain.vertices.windows(2) {
            check_cancel(cancel)?;
            let a = xy(topology.points[ids[0]].map(f64::from_bits));
            let b = xy(topology.points[ids[1]].map(f64::from_bits));
            let d = [b[0] - a[0], b[1] - a[1]];
            let len = d[0].hypot(d[1]);
            if !positive(len) {
                return Err("Arista 2D degenerada".into());
            }
            let n = [-d[1] / len * radius, d[0] / len * radius];
            let strip = [
                [a[0] + n[0], a[1] + n[1]],
                [b[0] + n[0], b[1] + n[1]],
                [b[0] - n[0], b[1] - n[1]],
                [a[0] - n[0], a[1] - n[1]],
            ];
            if !strip.iter().flatten().all(|v| v.is_finite()) {
                return Err("Banda 2D no finita".into());
            }
            offset.edges.push([a, b]);
            offset.strips.push(strip);
            offset.vertices.push(a);
        }
    }
    for &b in inputs.obstacles {
        check_cancel(cancel)?;
        if probe_section_obstacle(b, z) {
            offset
                .boxes
                .push((xy([b.min[0], b.min[1]]), xy([b.max[0], b.max[1]])));
        }
    }
    Ok(offset)
}

fn probe_crossing(a: XY, b: XY, y: f64) -> Option<f64> {
    if (a[1] > y) != (b[1] > y) {
        Some(a[0] + (b[0] - a[0]) * ((y - a[1]) / (b[1] - a[1])))
    } else {
        None
    }
}

fn probe_union_intervals(intervals: &mut Vec<XY>) -> Result<(), String> {
    if intervals.iter().flatten().any(|v| !v.is_finite()) {
        return Err("Intervalo 2D no finito".into());
    }
    intervals.retain(|v| v[1] >= v[0]);
    intervals.sort_unstable_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    let mut n = 0;
    for i in 0..intervals.len() {
        let v = intervals[i];
        if n > 0 && v[0] <= intervals[n - 1][1] {
            intervals[n - 1][1] = intervals[n - 1][1].max(v[1]);
        } else {
            intervals[n] = v;
            n += 1;
        }
    }
    intervals.truncate(n);
    Ok(())
}

impl ProbeOffset {
    fn intervals(
        &self,
        y: f64,
        crossings: &mut Vec<f64>,
        out: &mut Vec<XY>,
        cancel: &AtomicBool,
    ) -> Result<(), String> {
        crossings.clear();
        out.clear();
        for &[a, b] in &self.edges {
            check_cancel(cancel)?;
            if let Some(x) = probe_crossing(a, b, y) {
                crossings.push(x);
            }
        }
        if crossings.len() % 2 != 0 || crossings.iter().any(|v| !v.is_finite()) {
            return Err("Paridad de seccion 2D invalida".into());
        }
        crossings.sort_unstable_by(f64::total_cmp);
        for pair in crossings.chunks_exact(2) {
            out.push([pair[0], pair[1]]);
        }
        for strip in &self.strips {
            check_cancel(cancel)?;
            let mut lo = f64::INFINITY;
            let mut hi = f64::NEG_INFINITY;
            for i in 0..4 {
                let a = strip[i];
                let b = strip[(i + 1) % 4];
                if a[1] == y {
                    lo = lo.min(a[0]);
                    hi = hi.max(a[0]);
                }
                if let Some(x) = probe_crossing(a, b, y) {
                    lo = lo.min(x);
                    hi = hi.max(x);
                }
            }
            if lo <= hi {
                out.push([lo, hi]);
            }
        }
        for &v in &self.vertices {
            check_cancel(cancel)?;
            let dy = (y - v[1]).abs();
            if dy <= self.radius {
                let dx = ((self.radius - dy) * (self.radius + dy)).sqrt();
                out.push([v[0] - dx, v[0] + dx]);
            }
        }
        for &(lo, hi) in &self.boxes {
            check_cancel(cancel)?;
            let dy = (lo[1] - y).max(y - hi[1]).max(0.0);
            if dy <= self.tool_radius {
                let dx = ((self.tool_radius - dy) * (self.tool_radius + dy)).sqrt();
                out.push([lo[0] - dx, hi[0] + dx]);
            }
        }
        probe_union_intervals(out)
    }
}

fn probe_offset_rows(
    offset: &ProbeOffset,
    inputs: LevelInputs<'_>,
    swap: bool,
    pitch: f64,
    cancel: &AtomicBool,
) -> Result<(usize, usize), String> {
    let axis = if swap { 0 } else { 1 };
    let lo = inputs.operation.min[axis];
    let hi = inputs.operation.max[axis];
    let count = ((hi - lo) / pitch).ceil().max(1.0);
    let work = offset
        .edges
        .len()
        .saturating_mul(3)
        .saturating_add(offset.boxes.len())
        .max(1);
    if !positive(pitch)
        || !count.is_finite()
        || count > 10_000.0
        || (count as usize).saturating_mul(work) > 10_000_000
    {
        return Err("Presupuesto de filas de ensayo 2D agotado".into());
    }
    let rows = count as usize;
    let mut crossings = Vec::new();
    let mut intervals = Vec::new();
    let mut blocked = 0;
    for row in 0..rows {
        check_cancel(cancel)?;
        let y = lo + (hi - lo) * ((row as f64 + 0.5) / rows as f64);
        offset.intervals(y, &mut crossings, &mut intervals, cancel)?;
        let axis = 1 - axis;
        blocked += intervals
            .iter()
            .filter(|v| v[1] >= inputs.operation.min[axis] && v[0] <= inputs.operation.max[axis])
            .count();
    }
    Ok((rows, blocked))
}

#[test]
fn rough_z_slice_probe_offset_intervals() {
    let c = AtomicBool::new(false);
    let mut offset = ProbeOffset {
        edges: vec![],
        strips: vec![],
        vertices: vec![],
        boxes: vec![([0.0, 0.0], [10.0, 10.0])],
        radius: 2.0,
        tool_radius: 2.0,
    };
    let mut cross = Vec::new();
    let mut out = Vec::new();
    offset.intervals(5.0, &mut cross, &mut out, &c).unwrap();
    assert_eq!(out, vec![[-2.0, 12.0]]);
    offset.intervals(-2.0, &mut cross, &mut out, &c).unwrap();
    assert_eq!(out, vec![[0.0, 10.0]]);
    offset.intervals(-3.0, &mut cross, &mut out, &c).unwrap();
    assert!(out.is_empty());
    offset.boxes.clear();
    offset.edges = vec![
        [[0.0, 0.0], [10.0, 0.0]],
        [[10.0, 0.0], [10.0, 10.0]],
        [[10.0, 10.0], [0.0, 10.0]],
        [[0.0, 10.0], [0.0, 0.0]],
    ];
    offset.strips = vec![
        [[8.0, 0.0], [12.0, 0.0], [12.0, 10.0], [8.0, 10.0]],
        [[-2.0, 0.0], [2.0, 0.0], [2.0, 10.0], [-2.0, 10.0]],
    ];
    offset.vertices = vec![[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]];
    offset.intervals(5.0, &mut cross, &mut out, &c).unwrap();
    assert_eq!(out, vec![[-2.0, 12.0]]);
    offset.edges.extend([
        [[4.0, 4.0], [6.0, 4.0]],
        [[6.0, 4.0], [6.0, 6.0]],
        [[6.0, 6.0], [4.0, 6.0]],
        [[4.0, 6.0], [4.0, 4.0]],
    ]);
    offset.intervals(5.0, &mut cross, &mut out, &c).unwrap();
    assert_eq!(out, vec![[-2.0, 4.0], [6.0, 12.0]]); // parity before adding inner boundary bands
    assert!(
        offset
            .intervals(5.0, &mut cross, &mut out, &AtomicBool::new(true))
            .is_err()
    );
}

#[test]
fn rough_z_slice_probe_prepared_offsets_xy_and_obstacles() {
    let c = AtomicBool::new(false);
    let q = |x: f64, y: f64| [x.to_bits(), y.to_bits()];
    let (a, b, d, e) = (q(0.0, 0.0), q(10.0, 0.0), q(10.0, 6.0), q(0.0, 6.0));
    let topology = probe_topology(&[a, b, b, d, d, e, e, a], &c).unwrap();
    let stock = Bounds {
        min: [-20.0, -20.0, -2.0],
        max: [30.0, 30.0, 2.0],
    };
    let obstacles = [
        Bounds {
            min: [20.0, 0.0, -1.0],
            max: [22.0, 6.0, 1.0],
        },
        Bounds {
            min: [25.0, 0.0, 1.0],
            max: [27.0, 6.0, 2.0],
        },
    ];
    let inputs = LevelInputs {
        stock,
        operation: stock,
        workspace: AreaXY {
            x_min: -20.0,
            x_max: 30.0,
            y_min: -20.0,
            y_max: 30.0,
        },
        obstacles: &obstacles,
        cutter: CutterGeometry::Flat {
            diameter_model: 2.0,
        },
        allowance_mm: 0.5,
        radial_reserve_mm: 0.5,
        z_mm: 0.0,
        material: MaterialInput::Original,
    };
    let mut cross = Vec::new();
    let mut out = Vec::new();
    let offset = probe_prepare_offset(&topology, inputs, 0.0, false, 2.0, 1.0, &c).unwrap();
    assert_eq!(offset.boxes.len(), 1);
    offset.intervals(3.0, &mut cross, &mut out, &c).unwrap();
    assert_eq!(out, vec![[-2.0, 12.0], [19.0, 23.0]]);
    offset.intervals(-2.0, &mut cross, &mut out, &c).unwrap();
    assert_eq!(out, vec![[0.0, 10.0]]);
    assert_eq!(
        probe_offset_rows(&offset, inputs, false, 2.0, &c)
            .unwrap()
            .0,
        25
    );
    let swapped = probe_prepare_offset(&topology, inputs, 0.0, true, 1.5, 1.0, &c).unwrap();
    swapped.intervals(5.0, &mut cross, &mut out, &c).unwrap();
    assert_eq!(out, vec![[-1.5, 7.5]]);
    assert!(
        probe_prepare_offset(
            &probe_topology(&[a, b], &c).unwrap(),
            inputs,
            0.0,
            false,
            2.0,
            1.0,
            &c
        )
        .is_err()
    );
}

// Laboratorio Proyeccion Superior 03: union de proyecciones de bandas Z.
// Se conserva la geometria convexa (tambien puntos/aristas) para consultar
// filas de distinta densidad y certificar segmentos entre filas.
// La memoria de las bandas y del indice se contabiliza por capacidad real de
// los Vec. El presupuesto procede del trabajo CAM, no de un numero de caras.
// Se incluye el posible pico de realojamiento (buffer viejo + nuevo).
// No es una cuota de RSS: no incluye metadatos del asignador ni otros modulos.
struct ProjectionMemory {
    limit_bytes: usize,
    used_bytes: usize,
    peak_bytes: usize,
}

fn projection_capacity_bytes<T>(v: &Vec<T>) -> usize {
    v.capacity().saturating_mul(std::mem::size_of::<T>())
}

impl ProjectionMemory {
    fn new(limit_bytes: usize) -> Self {
        Self {
            limit_bytes,
            used_bytes: 0,
            peak_bytes: 0,
        }
    }

    fn exhausted(&self, required: usize) -> String {
        format!(
            "Presupuesto de memoria de proyeccion superior agotado: limite {} bytes, pico estimado necesario {} bytes",
            self.limit_bytes, required
        )
    }

    fn reserve<T>(&mut self, v: &mut Vec<T>, additional: usize) -> Result<(), String> {
        let needed = v
            .len()
            .checked_add(additional)
            .ok_or_else(|| self.exhausted(usize::MAX))?;
        if needed <= v.capacity() {
            return Ok(());
        }
        let item = std::mem::size_of::<T>();
        debug_assert!(item > 0);
        let old_bytes = projection_capacity_bytes(v);
        let max_capacity = self.limit_bytes.saturating_sub(self.used_bytes) / item;
        if needed > max_capacity {
            return Err(self.exhausted(self.used_bytes.saturating_add(needed.saturating_mul(item))));
        }
        // Crecimiento amortizado, pero sin superar la cuota si basta con menos.
        let target = v
            .capacity()
            .saturating_mul(2)
            .max(4)
            .max(needed)
            .min(max_capacity);
        v.try_reserve_exact(target - v.len())
            .map_err(|_| "Memoria insuficiente para proyeccion superior")?;
        let new_bytes = projection_capacity_bytes(v);
        let peak = self.used_bytes.saturating_add(new_bytes);
        if peak > self.limit_bytes {
            return Err(self.exhausted(peak));
        }
        self.peak_bytes = self.peak_bytes.max(peak);
        self.used_bytes = self
            .used_bytes
            .checked_sub(old_bytes)
            .and_then(|b| b.checked_add(new_bytes))
            .ok_or("Contabilidad de memoria de proyeccion superior incoherente")?;
        Ok(())
    }

    fn release<T>(&mut self, v: &mut Vec<T>) -> Result<(), String> {
        self.used_bytes = self
            .used_bytes
            .checked_sub(projection_capacity_bytes(v))
            .ok_or("Contabilidad de memoria de proyeccion superior incoherente")?;
        *v = Vec::new();
        Ok(())
    }
}

#[cfg(test)]
const TEST_PROJECTION_BYTES: usize = 128 * 1024 * 1024;

#[derive(Clone, Copy)]
struct UpperPolygon {
    points: [XY; 6],
    len: usize,
    bounds: Rect,
}

fn upper_clip(poly: &[XYZ], z: f64, above: bool) -> Vec<XYZ> {
    let mut out = Vec::with_capacity(6);
    for i in 0..poly.len() {
        let a = poly[i];
        let b = poly[(i + 1) % poly.len()];
        let inside = |p: XYZ| if above { p[2] >= z } else { p[2] <= z };
        let ia = inside(a);
        let ib = inside(b);
        if ia {
            out.push(a);
        }
        if ia != ib {
            let (lo, hi) = if a[2] < b[2] { (a, b) } else { (b, a) };
            let t = (z - lo[2]) / (hi[2] - lo[2]);
            out.push([lo[0] + (hi[0] - lo[0]) * t, lo[1] + (hi[1] - lo[1]) * t, z]);
        }
    }
    out
}

fn upper_polygon(tri: [XYZ; 3], lower: f64, higher: f64) -> Result<Option<UpperPolygon>, String> {
    let clipped = upper_clip(&tri, lower, true);
    let clipped = if higher.is_finite() {
        upper_clip(&clipped, higher, false)
    } else {
        clipped
    };
    if clipped.iter().flatten().any(|v| !v.is_finite()) {
        return Err("Proyeccion superior no finita".into());
    }
    let mut points: Vec<XY> = clipped.into_iter().map(xy).collect();
    points.sort_unstable_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    points.dedup();
    if points.is_empty() {
        return Ok(None);
    }
    // Envolvente convexa del recorte de un triangulo; sin aproximar por caja.
    fn half<'a>(iter: impl Iterator<Item = &'a XY>) -> Vec<XY> {
        let mut h: Vec<XY> = Vec::with_capacity(6);
        for &p in iter {
            while h.len() >= 2
                && xy_cross(
                    xy_sub(h[h.len() - 1], h[h.len() - 2]),
                    xy_sub(p, h[h.len() - 1]),
                ) <= 0.0
            {
                h.pop();
            }
            h.push(p);
        }
        h
    }
    if points.len() > 2 {
        let mut a = half(points.iter());
        let mut b = half(points.iter().rev());
        a.pop();
        b.pop();
        a.extend(b);
        points = a;
    }
    if points.len() > 6 {
        return Err("Poligono de proyeccion invalido".into());
    }
    let mut bounds = Rect {
        min: points[0],
        max: points[0],
    };
    let mut vertices = [[0.0; 2]; 6];
    for (i, &p) in points.iter().enumerate() {
        vertices[i] = p;
        for axis in 0..2 {
            bounds.min[axis] = bounds.min[axis].min(p[axis]);
            bounds.max[axis] = bounds.max[axis].max(p[axis]);
        }
    }
    Ok(Some(UpperPolygon {
        points: vertices,
        len: points.len(),
        bounds,
    }))
}

// El STL se lee una vez. Cada cara solo se recorta en las bandas que toca,
// incluida toda la geometria por encima de la primera cota. Las bandas se
// acumulan sin volver a dilatar ni recortar las anteriores.
fn upper_add_triangle(
    tri: [XYZ; 3],
    cuts: &[f64],
    bands: &mut [Vec<UpperPolygon>],
    total: &mut usize,
    memory: &mut ProjectionMemory,
    cancel: &AtomicBool,
) -> Result<(), String> {
    let lo = tri[0][2].min(tri[1][2]).min(tri[2][2]);
    let hi = tri[0][2].max(tri[1][2]).max(tri[2][2]);
    let first = cuts.partition_point(|&z| z > hi);
    let end = cuts
        .partition_point(|&z| z > lo)
        .saturating_add(1)
        .min(cuts.len());
    for i in first..end {
        check_cancel(cancel)?;
        let higher = if i == 0 { f64::INFINITY } else { cuts[i - 1] };
        if let Some(poly) = upper_polygon(tri, cuts[i], higher)? {
            memory.reserve(&mut bands[i], 1)?;
            bands[i].push(poly);
            *total = total
                .checked_add(1)
                .ok_or("Numero de poligonos fuera de rango")?;
        }
    }
    Ok(())
}

#[derive(Clone)]
struct UpperNode {
    bounds: Rect,
    range: Range<usize>,
    children: Option<[usize; 2]>,
}
#[derive(Default)]
struct UpperProjection {
    polygons: Vec<UpperPolygon>,
    nodes: Vec<UpperNode>,
}
fn upper_bounds_intersect(a: Rect, b: Rect) -> bool {
    (0..2).all(|i| a.min[i] <= b.max[i] && b.min[i] <= a.max[i])
}
fn upper_index(
    polys: &mut [UpperPolygon],
    start: usize,
    nodes: &mut Vec<UpperNode>,
    cancel: &AtomicBool,
) -> Result<usize, String> {
    check_cancel(cancel)?;
    let mut bounds = polys[0].bounds;
    for p in &*polys {
        for i in 0..2 {
            bounds.min[i] = bounds.min[i].min(p.bounds.min[i]);
            bounds.max[i] = bounds.max[i].max(p.bounds.max[i]);
        }
    }
    let id = nodes.len();
    push(
        nodes,
        UpperNode {
            bounds,
            range: start..start + polys.len(),
            children: None,
        },
    )?;
    if polys.len() > 8 {
        let axis = if bounds.max[1] - bounds.min[1] > bounds.max[0] - bounds.min[0] {
            1
        } else {
            0
        };
        let mid = polys.len() / 2;
        polys.select_nth_unstable_by(mid, |a, b| {
            a.bounds.min[axis].total_cmp(&b.bounds.min[axis])
        });
        let (left, right) = polys.split_at_mut(mid);
        let l = upper_index(left, start, nodes, cancel)?;
        let r = upper_index(right, start + mid, nodes, cancel)?;
        nodes[id].children = Some([l, r]);
    }
    Ok(id)
}
impl UpperProjection {
    fn add_band(
        &mut self,
        band: &mut Vec<UpperPolygon>,
        memory: &mut ProjectionMemory,
        cancel: &AtomicBool,
    ) -> Result<(), String> {
        if band.is_empty() {
            return Ok(());
        }
        check_cancel(cancel)?;
        // El indice se reconstruye de todas formas. Liberar el anterior antes
        // de ampliar los poligonos evita que ambos picos de memoria coincidan.
        memory.release(&mut self.nodes)?;
        if self.polygons.is_empty() {
            // La primera banda no necesita copia ni un segundo buffer.
            memory.release(&mut self.polygons)?;
            self.polygons = std::mem::take(band);
        } else {
            memory.reserve(&mut self.polygons, band.len())?;
            self.polygons.append(band);
            memory.release(band)?;
        }
        // Arbol binario: cada hoja tiene >= 4 poligonos si la raiz se divide
        // (umbral de division 8); la cota tambien cubre una raiz pequena.
        // Reservar antes de construir evita realojamientos no contabilizados.
        let node_bound = self.polygons.len().div_ceil(4).saturating_mul(2);
        memory.reserve(&mut self.nodes, node_bound)?;
        upper_index(&mut self.polygons, 0, &mut self.nodes, cancel)?;
        Ok(())
    }
    fn visit(
        &self,
        id: usize,
        bounds: Rect,
        queries: &mut usize,
        cap: usize,
        cancel: &AtomicBool,
        f: &mut impl FnMut(&UpperPolygon) -> Result<bool, String>,
    ) -> Result<bool, String> {
        check_cancel(cancel)?;
        let node = &self.nodes[id];
        *queries = queries.saturating_add(1);
        if *queries > cap {
            return Err("Presupuesto de consultas de proyeccion superior agotado".into());
        }
        if !upper_bounds_intersect(node.bounds, bounds) {
            return Ok(false);
        }
        if let Some([a, b]) = node.children {
            return Ok(self.visit(a, bounds, queries, cap, cancel, f)?
                || self.visit(b, bounds, queries, cap, cancel, f)?);
        }
        for p in &self.polygons[node.range.clone()] {
            *queries = queries.saturating_add(1);
            if *queries > cap {
                return Err("Presupuesto de consultas de proyeccion superior agotado".into());
            }
            if upper_bounds_intersect(p.bounds, bounds) && f(p)? {
                return Ok(true);
            }
        }
        Ok(false)
    }
    fn blocked(&self, a: XY, b: XY, r: f64, cancel: &AtomicBool) -> Result<bool, String> {
        if self.nodes.is_empty() {
            return Ok(false);
        }
        let bounds = Rect {
            min: std::array::from_fn(|i| a[i].min(b[i]) - r),
            max: std::array::from_fn(|i| a[i].max(b[i]) + r),
        };
        let rr = (r - PLANAR_EPS).max(0.0).powi(2);
        self.visit(0, bounds, &mut 0, usize::MAX, cancel, &mut |poly| {
            let p = &poly.points[..poly.len];
            let mut ina = false;
            let mut inb = false;
            for i in 0..p.len() {
                let c = p[i];
                let d = p[(i + 1) % p.len()];
                ina ^= probe_crossing(c, d, a[1]).is_some_and(|x| a[0] < x);
                inb ^= probe_crossing(c, d, b[1]).is_some_and(|x| b[0] < x);
                let distance = planar_segment_distance2(a, b, c, d);
                if distance < rr || distance == 0.0 {
                    return Ok(true);
                }
            }
            Ok(ina || inb)
        })
    }
    fn intervals(
        &self,
        y: f64,
        lo: f64,
        hi: f64,
        swap: bool,
        radius: f64,
        out: &mut Vec<XY>,
        queries: &mut usize,
        cap: usize,
        cancel: &AtomicBool,
    ) -> Result<(), String> {
        if self.nodes.is_empty() {
            return Ok(());
        }
        let orient = |p: XY| if swap { [p[1], p[0]] } else { p };
        let bounds = Rect {
            min: orient([lo - radius, y - radius]),
            max: orient([hi + radius, y + radius]),
        };
        self.visit(0, bounds, queries, cap, cancel, &mut |poly| {
            let points = poly.points.map(orient);
            let p = &points[..poly.len];
            // Interior convexo + franjas de arista + discos de vertice, como LAB03.
            let mut min = f64::INFINITY;
            let mut max = f64::NEG_INFINITY;
            let mut include = |v: f64| {
                min = min.min(v);
                max = max.max(v);
            };
            for i in 0..p.len() {
                let a = p[i];
                let b = p[(i + 1) % p.len()];
                if a[1] == y {
                    include(a[0]);
                }
                if let Some(x) = probe_crossing(a, b, y) {
                    include(x);
                }
                let dy = (y - a[1]).abs();
                if dy <= radius {
                    let dx = ((radius - dy) * (radius + dy)).sqrt();
                    include(a[0] - dx);
                    include(a[0] + dx);
                }
                let d = xy_sub(b, a);
                let length = xy_len(d);
                if length > 0.0 {
                    let n = [-d[1] / length * radius, d[0] / length * radius];
                    let strip = [xy_add(a, n), xy_add(b, n), xy_sub(b, n), xy_sub(a, n)];
                    for j in 0..4 {
                        if strip[j][1] == y {
                            include(strip[j][0]);
                        }
                        if let Some(x) = probe_crossing(strip[j], strip[(j + 1) % 4], y) {
                            include(x);
                        }
                    }
                }
            }
            // Cada poligono dilatado es convexo, por tanto su corte es un intervalo.
            if min <= max {
                push(out, [min, max])?;
            }
            Ok(false)
        })?;
        Ok(())
    }
}

#[test]
fn rough_z_upper_projection_exceeds_old_count_with_memory_budget() {
    let c = AtomicBool::new(false);
    let cuts = [0.0];
    let tri = [[0.0, 0.0, 1.0], [4.0, 0.0, 1.0], [0.0, 4.0, 1.0]];
    let mut bands = vec![Vec::new()];
    let mut total = 0;
    let mut memory = ProjectionMemory::new(TEST_PROJECTION_BYTES);
    for _ in 0..262_145 {
        upper_add_triangle(tri, &cuts, &mut bands, &mut total, &mut memory, &c).unwrap();
    }
    assert_eq!(total, 262_145);
    let ptr = bands[0].as_ptr();
    let mut upper = UpperProjection::default();
    upper.add_band(&mut bands[0], &mut memory, &c).unwrap();
    assert_eq!(upper.polygons.as_ptr(), ptr);
    assert_eq!(upper.polygons.len(), total);
    assert!(upper.blocked([1.0, 1.0], [1.0, 1.0], 0.5, &c).unwrap());
    assert!(!upper.blocked([10.0, 10.0], [10.0, 10.0], 0.5, &c).unwrap());
    assert_eq!(
        memory.used_bytes,
        projection_capacity_bytes(&upper.polygons) + projection_capacity_bytes(&upper.nodes)
    );
    assert!(memory.peak_bytes <= memory.limit_bytes);
}

#[test]
fn rough_z_upper_projection_rejects_small_memory_budget_and_cancellation() {
    let c = AtomicBool::new(false);
    let cuts = [0.0];
    let tri = [[0.0, 0.0, 1.0], [4.0, 0.0, 1.0], [0.0, 4.0, 1.0]];
    let mut bands = vec![Vec::new()];
    let mut total = 0;
    let mut memory = ProjectionMemory::new(2 * std::mem::size_of::<UpperPolygon>());
    for _ in 0..2 {
        upper_add_triangle(tri, &cuts, &mut bands, &mut total, &mut memory, &c).unwrap();
    }
    let before = memory.used_bytes;
    let error =
        upper_add_triangle(tri, &cuts, &mut bands, &mut total, &mut memory, &c).unwrap_err();
    assert!(error.contains("Presupuesto de memoria de proyeccion superior agotado"));
    assert_eq!(total, 2);
    assert_eq!(bands[0].len(), 2);
    assert_eq!(memory.used_bytes, before);
    let mut upper = UpperProjection::default();
    assert!(
        upper
            .add_band(&mut bands[0], &mut memory, &AtomicBool::new(true))
            .is_err()
    );
    assert_eq!(bands[0].len(), 2);
    assert!(upper.add_band(&mut bands[0], &mut memory, &c).is_err());
}

#[test]
fn rough_z_upper_projection_accumulates_between_planes() {
    let c = AtomicBool::new(false);
    let tri = [[0.0, 0.0, 24.0], [10.0, 0.0, 22.0], [10.0, 10.0, 22.0]];
    let cuts = [30.0, 20.0, 10.0];
    let mut bands = vec![Vec::new(); 3];
    let mut total = 0;
    let mut memory = ProjectionMemory::new(TEST_PROJECTION_BYTES);
    upper_add_triangle(tri, &cuts, &mut bands, &mut total, &mut memory, &c).unwrap();
    assert_eq!(total, 1);
    let mut upper = UpperProjection::default();
    upper.add_band(&mut bands[0], &mut memory, &c).unwrap();
    assert!(!upper.blocked([8.0, 2.0], [8.0, 2.0], 1.0, &c).unwrap());
    for band in &mut bands[1..] {
        upper.add_band(band, &mut memory, &c).unwrap();
        assert!(upper.blocked([8.0, 2.0], [8.0, 2.0], 1.0, &c).unwrap());
        assert!(upper.blocked([-2.0, 2.0], [12.0, 2.0], 1.0, &c).unwrap());
        assert!(!upper.blocked([20.0, 2.0], [20.0, 2.0], 1.0, &c).unwrap());
        let mut ranges = Vec::new();
        upper
            .intervals(2.0, -20.0, 30.0, false, 1.0, &mut ranges, &mut 0, 1000, &c)
            .unwrap();
        probe_union_intervals(&mut ranges).unwrap();
        assert_eq!(ranges.len(), 1);
        assert!((ranges[0][1] - 11.0).abs() < 1e-8);
        ranges.clear();
        upper
            .intervals(8.0, -20.0, 30.0, true, 1.0, &mut ranges, &mut 0, 1000, &c)
            .unwrap();
        assert!(ranges[0][0] <= 0.0 && ranges[0][1] > 8.0);
    }
}

#[test]
fn rough_z_upper_projection_incremental_matches_direct_rows() {
    let c = AtomicBool::new(false);
    let tris = [
        [[0.0, 0.0, 32.0], [10.0, 0.0, 5.0], [0.0, 10.0, 16.0]],
        [[4.0, 2.0, 23.0], [12.0, 2.0, 23.0], [12.0, 8.0, 23.0]],
        [[-2.0, 4.0, 27.0], [-2.0, 4.0, 4.0], [-2.0, 4.0, 15.0]],
    ];
    let cuts = [30.0, 20.0, 10.0, 0.0];
    let mut bands = vec![Vec::new(); cuts.len()];
    let mut total = 0;
    let mut memory = ProjectionMemory::new(TEST_PROJECTION_BYTES);
    for tri in tris {
        upper_add_triangle(tri, &cuts, &mut bands, &mut total, &mut memory, &c).unwrap();
    }
    let mut accumulated = UpperProjection::default();
    for (i, band) in bands.iter_mut().enumerate() {
        accumulated.add_band(band, &mut memory, &c).unwrap();
        let mut direct = UpperProjection::default();
        let mut direct_memory = ProjectionMemory::new(TEST_PROJECTION_BYTES);
        let mut polys = Vec::new();
        for tri in tris {
            if let Some(p) = upper_polygon(tri, cuts[i], f64::INFINITY).unwrap() {
                direct_memory.reserve(&mut polys, 1).unwrap();
                polys.push(p);
            }
        }
        direct.add_band(&mut polys, &mut direct_memory, &c).unwrap();
        for swap in [false, true] {
            for j in -8..=56 {
                let y = f64::from(j) * 0.25;
                let mut a = Vec::new();
                let mut b = Vec::new();
                accumulated
                    .intervals(y, -30.0, 30.0, swap, 1.5, &mut a, &mut 0, 10000, &c)
                    .unwrap();
                direct
                    .intervals(y, -30.0, 30.0, swap, 1.5, &mut b, &mut 0, 10000, &c)
                    .unwrap();
                probe_union_intervals(&mut a).unwrap();
                probe_union_intervals(&mut b).unwrap();
                // Las bandas adyacentes pueden tocar con error de ultima cifra.
                let merge_close = |v: Vec<XY>| {
                    let mut out: Vec<XY> = Vec::new();
                    for p in v {
                        if let Some(last) = out.last_mut() {
                            if p[0] <= last[1] + 1e-8 {
                                last[1] = last[1].max(p[1]);
                                continue;
                            }
                        }
                        out.push(p);
                    }
                    out
                };
                let a = merge_close(a);
                let b = merge_close(b);
                assert_eq!(a.len(), b.len(), "z={} y={y} swap={swap}", cuts[i]);
                for (p, q) in a.iter().zip(&b) {
                    assert!((p[0] - q[0]).abs() < 1e-7 && (p[1] - q[1]).abs() < 1e-7);
                }
            }
        }
    }
}

// Backend XY experimental: seccion y proyeccion acumulada; conserva el
// planificador existente. No certifica colisiones 3D ni exportacion NC.
const PLANAR_EPS: f64 = 1e-6;

pub(super) struct PlanarSection {
    grid: Option<grid_plan::GridDomain>,
    rings: Vec<Vec<XY>>,
    edges: Vec<[XY; 2]>,
    model_box: Option<Rect>,
    obstacles: Vec<Rect>,
    exterior: Vec<Rect>,
    material: Rect,
    residual: Option<ResidualSection>,
    workspace: Rect,
    offset: ProbeOffset,
    upper: UpperProjection,
    axis: super::passes::PassAxis,
    tool: f64,
    allowance: f64,
}

fn xy_sub(a: XY, b: XY) -> XY {
    [a[0] - b[0], a[1] - b[1]]
}
fn xy_add(a: XY, b: XY) -> XY {
    [a[0] + b[0], a[1] + b[1]]
}
fn xy_mul(a: XY, s: f64) -> XY {
    [a[0] * s, a[1] * s]
}
fn xy_dot(a: XY, b: XY) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
fn xy_cross(a: XY, b: XY) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn xy_len(a: XY) -> f64 {
    a[0].hypot(a[1])
}
fn planar_point_distance2(p: XY, a: XY, b: XY) -> f64 {
    let v = xy_sub(b, a);
    let l = xy_dot(v, v);
    let t = if l > 0.0 {
        (xy_dot(xy_sub(p, a), v) / l).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let d = xy_sub(p, xy_add(a, xy_mul(v, t)));
    xy_dot(d, d)
}
// Traduccion de segd2 del HTML: interseccion y distancia a extremos.
fn planar_segment_distance2(a: XY, b: XY, c: XY, d: XY) -> f64 {
    let u = xy_sub(b, a);
    let v = xy_sub(d, c);
    let w = xy_sub(c, a);
    let k = xy_cross(u, v);
    if k != 0.0 {
        let t = xy_cross(w, v) / k;
        let s = xy_cross(w, u) / k;
        if (0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&s) {
            return 0.0;
        }
    }
    planar_point_distance2(a, c, d)
        .min(planar_point_distance2(b, c, d))
        .min(planar_point_distance2(c, a, b))
        .min(planar_point_distance2(d, a, b))
}
fn planar_rect_edges(r: Rect) -> [[XY; 2]; 4] {
    let a = r.min;
    let c = r.max;
    let b = [c[0], a[1]];
    let d = [a[0], c[1]];
    [[a, b], [b, c], [c, d], [d, a]]
}
fn planar_rect_distance2(r: Rect, a: XY, b: XY) -> f64 {
    if r.contains_disk(a, 0.0) || r.contains_disk(b, 0.0) {
        return 0.0;
    }
    planar_rect_edges(r)
        .iter()
        .map(|&[c, d]| planar_segment_distance2(a, b, c, d))
        .fold(f64::INFINITY, f64::min)
}
fn planar_near_box(r: Rect, a: XY, b: XY, d: f64) -> bool {
    (0..2).all(|i| a[i].min(b[i]) - d <= r.max[i] && a[i].max(b[i]) + d >= r.min[i])
}
fn planar_inside_ring(p: XY, ring: &[XY]) -> bool {
    ring.windows(2).fold(false, |inside, e| {
        inside ^ probe_crossing(e[0], e[1], p[1]).is_some_and(|x| p[0] < x)
    })
}
fn planar_rect_ring(r: Rect) -> Vec<XY> {
    vec![
        r.min,
        [r.max[0], r.min[1]],
        r.max,
        [r.min[0], r.max[1]],
        r.min,
    ]
}

/// Filas de celdas completas con material por encima del nivel. Se compactan
/// las celdas contiguas en intervalos, sin interpolar ni reducir su envolvente.
/// Solo restringen la presencia de material: modelo, montaje y offsets conservan
/// sus comprobaciones originales. No se usa un estado del simulador.
struct ResidualRow {
    across: XY,
    along: Vec<XY>,
}

struct ResidualSection {
    along_axis: usize,
    rows: Vec<ResidualRow>,
}

fn residual_visit(used: &mut usize, cap: usize) -> Result<(), String> {
    if *used >= cap {
        return Err("Plan 2D: presupuesto de intersecciones de material previo agotado".into());
    }
    *used += 1;
    Ok(())
}

impl ResidualSection {
    fn new(
        inputs: LevelInputs<'_>,
        area: Rect,
        axis: super::passes::PassAxis,
        cancel: &AtomicBool,
    ) -> Result<Option<Self>, String> {
        let MaterialInput::UpperHeightCells { cells, upper_z } = inputs.material else {
            return Ok(None);
        };
        // Validar las cotas y la particion igual que el dominio fisico del nivel.
        super::Material::new(inputs.stock, inputs.material, cancel)?;
        let along = usize::from(matches!(axis, super::passes::PassAxis::Y));
        let across = 1 - along;
        let step: XY =
            std::array::from_fn(|i| (inputs.stock.max[i] - inputs.stock.min[i]) / cells[i] as f64);
        let edge = |i: usize, k: usize| {
            if k == cells[i] {
                inputs.stock.max[i]
            } else {
                inputs.stock.min[i] + step[i] * k as f64
            }
        };
        let mut rows = Vec::new();
        for j in 0..cells[across] {
            check_cancel(cancel)?;
            let band = [
                edge(across, j).max(area.min[across]),
                edge(across, j + 1).min(area.max[across]),
            ];
            if band[1] <= band[0] {
                continue;
            }
            let mut runs = Vec::new();
            let mut start = None;
            for i in 0..=cells[along] {
                if i % 256 == 0 {
                    check_cancel(cancel)?;
                }
                let present = i < cells[along] && {
                    let index = if along == 0 {
                        j * cells[0] + i
                    } else {
                        i * cells[0] + j
                    };
                    upper_z[index] > inputs.z_mm
                };
                if present {
                    if start.is_none() {
                        start = Some(i);
                    }
                } else if let Some(first) = start.take() {
                    let interval = [
                        edge(along, first).max(area.min[along]),
                        edge(along, i).min(area.max[along]),
                    ];
                    if interval[1] > interval[0] {
                        push(&mut runs, interval)?;
                    }
                }
            }
            if !runs.is_empty() {
                push(
                    &mut rows,
                    ResidualRow {
                        across: band,
                        along: runs,
                    },
                )?;
            }
        }
        Ok(Some(Self {
            along_axis: along,
            rows,
        }))
    }

    fn touches(&self, a: XY, b: XY, radius: f64, cancel: &AtomicBool) -> Result<bool, String> {
        let along = self.along_axis;
        let across = 1 - along;
        let lo = a[across].min(b[across]) - radius;
        let hi = a[across].max(b[across]) + radius;
        let xlo = a[along].min(b[along]) - radius;
        let xhi = a[along].max(b[along]) + radius;
        let first = self.rows.partition_point(|row| row.across[1] < lo);
        for row in &self.rows[first..] {
            check_cancel(cancel)?;
            if row.across[0] > hi {
                break;
            }
            let start = row.along.partition_point(|q| q[1] < xlo);
            for &q in &row.along[start..] {
                check_cancel(cancel)?;
                if q[0] > xhi {
                    break;
                }
                let mut rect = Rect {
                    min: [0.0; 2],
                    max: [0.0; 2],
                };
                rect.min[along] = q[0];
                rect.max[along] = q[1];
                rect.min[across] = row.across[0];
                rect.max[across] = row.across[1];
                if planar_rect_distance2(rect, a, b) <= radius * radius {
                    return Ok(true);
                }
            }
        }
        Ok(false)
    }

    fn intervals(
        &self,
        y: f64,
        radius: f64,
        out: &mut Vec<XY>,
        used: &mut usize,
        cap: usize,
        cancel: &AtomicBool,
    ) -> Result<(), String> {
        out.clear();
        let first = self.rows.partition_point(|row| row.across[1] < y - radius);
        for row in &self.rows[first..] {
            check_cancel(cancel)?;
            if row.across[0] > y + radius {
                break;
            }
            residual_visit(used, cap)?;
            let dy = (row.across[0] - y).max(y - row.across[1]).max(0.0);
            if dy > radius {
                continue;
            }
            let dx = ((radius - dy) * (radius + dy)).sqrt();
            for &q in &row.along {
                check_cancel(cancel)?;
                residual_visit(used, cap)?;
                push(out, [q[0] - dx, q[1] + dx])?;
            }
        }
        probe_union_intervals(out)
    }
}

impl PlanarSection {
    fn new(
        topology: &ProbeTopology,
        inputs: LevelInputs<'_>,
        axis: super::passes::PassAxis,
        tool: f64,
        cancel: &AtomicBool,
    ) -> Result<Self, String> {
        let mut rings = Vec::new();
        let mut edges = Vec::new();
        let mut lo = [f64::INFINITY; 2];
        let mut hi = [f64::NEG_INFINITY; 2];
        for chain in &topology.chains {
            check_cancel(cancel)?;
            if !chain.closed {
                return Err("Plan 2D: seccion abierta".into());
            }
            let ring: Vec<XY> = chain
                .vertices
                .iter()
                .map(|&i| topology.points[i].map(f64::from_bits))
                .collect();
            for e in ring.windows(2) {
                check_cancel(cancel)?;
                edges.push([e[0], e[1]]);
                for i in 0..2 {
                    lo[i] = lo[i].min(e[0][i]);
                    hi[i] = hi[i].max(e[0][i]);
                }
            }
            let area: f64 = ring.windows(2).map(|e| xy_cross(e[0], e[1])).sum();
            if !area.is_finite() || area == 0.0 {
                return Err("Plan 2D: anillo sin area".into());
            }
            rings.push(ring);
        }
        let model_box = (!edges.is_empty()).then_some(Rect { min: lo, max: hi });
        let stock = Rect::of(inputs.stock);
        let material = stock
            .intersection(Rect::of(inputs.operation))
            .ok_or("Plan 2D: area XY vacia")?;
        // Material del bruto fuera de la operacion: no tratarlo como vacio.
        let exterior = [
            Rect {
                min: stock.min,
                max: [material.min[0], stock.max[1]],
            },
            Rect {
                min: [material.max[0], stock.min[1]],
                max: stock.max,
            },
            Rect {
                min: [material.min[0], stock.min[1]],
                max: [material.max[0], material.min[1]],
            },
            Rect {
                min: [material.min[0], material.max[1]],
                max: [material.max[0], stock.max[1]],
            },
        ]
        .into_iter()
        .filter(|r| (0..2).all(|i| r.min[i] < r.max[i]))
        .collect();
        let obstacles = inputs
            .obstacles
            .iter()
            .copied()
            .filter(|&b| probe_section_obstacle(b, inputs.z_mm))
            .map(Rect::of)
            .collect();
        let offset = probe_prepare_offset(
            topology,
            inputs,
            inputs.z_mm,
            matches!(axis, super::passes::PassAxis::Y),
            tool + inputs.allowance_mm + inputs.radial_reserve_mm,
            tool,
            cancel,
        )?;
        Ok(Self {
            grid: None,
            rings,
            edges,
            model_box,
            obstacles,
            exterior,
            material,
            residual: ResidualSection::new(inputs, material, axis, cancel)?,
            workspace: Rect::area(inputs.workspace),
            offset,
            upper: UpperProjection::default(),
            axis,
            tool,
            allowance: inputs.allowance_mm,
        })
    }
    pub(super) fn protected_sample(&self, index: usize, nx: usize, p: XY, guard: f64) -> bool {
        self.grid
            .as_ref()
            .is_some_and(|g| g.protected_sample(index, nx, p, guard))
    }
    pub(super) fn uses_grid(&self) -> bool {
        self.grid.is_some()
    }

    pub(super) fn model_blocked(
        &self,
        a: XY,
        b: XY,
        r: f64,
        cancel: &AtomicBool,
    ) -> Result<bool, String> {
        check_cancel(cancel)?;
        if let Some(grid) = &self.grid {
            return grid.blocked(a, b, r, cancel);
        }
        if self.upper.blocked(a, b, r, cancel)? {
            return Ok(true);
        }
        if !self.model_box.is_some_and(|q| planar_near_box(q, a, b, r)) {
            return Ok(false);
        }
        // Interior par-impar, como slicePoly/inside del HTML. Las bandas se
        // comprueban por distancia exacta a cada segmento, no por envolvente.
        let inside = |p: XY| {
            self.rings
                .iter()
                .fold(false, |v, ring| v ^ planar_inside_ring(p, ring))
        };
        if inside(a) || inside(b) {
            return Ok(true);
        }
        let rr = (r - PLANAR_EPS).max(0.0).powi(2);
        for &[c, d] in &self.edges {
            check_cancel(cancel)?;
            if (0..2)
                .any(|i| a[i].max(b[i]) + r < c[i].min(d[i]) || a[i].min(b[i]) - r > c[i].max(d[i]))
            {
                continue;
            }
            let distance = planar_segment_distance2(a, b, c, d);
            if distance < rr || distance == 0.0 {
                return Ok(true);
            }
        }
        Ok(false)
    }
    pub(super) fn classify(
        &self,
        a: XY,
        b: XY,
        extra: f64,
        reserve: f64,
        cancel: &AtomicBool,
    ) -> Result<super::CenterClass, String> {
        use super::CenterClass;
        check_cancel(cancel)?;
        let r = self.tool + extra;
        if !r.is_finite()
            || r <= 0.0
            || !reserve.is_finite()
            || reserve < 0.0
            || a.into_iter().chain(b).any(|v| !v.is_finite())
        {
            return Err("Plan 2D: consulta no finita".into());
        }
        let rr = (r - PLANAR_EPS).max(0.0).powi(2);
        if [a, b]
            .iter()
            .any(|&p| !self.workspace.contains_disk(p, (r - PLANAR_EPS).max(0.0)))
        {
            return Ok(CenterClass::OutsideWorkspace);
        }
        for &q in &self.obstacles {
            check_cancel(cancel)?;
            if planar_near_box(q, a, b, r) && planar_rect_distance2(q, a, b) < rr {
                return Ok(CenterClass::Obstacle);
            }
        }
        if self.model_blocked(a, b, r + self.allowance + reserve, cancel)? {
            return Ok(CenterClass::ProtectedModel);
        }
        if let Some(grid) = &self.grid
            && grid.high_stock(a, b, r, cancel)?
        {
            return Ok(CenterClass::OutsideOperationMaterial);
        }
        for &q in &self.exterior {
            check_cancel(cancel)?;
            if planar_near_box(q, a, b, r) && planar_rect_distance2(q, a, b) < rr {
                return Ok(CenterClass::OutsideOperationMaterial);
            }
        }
        let present = if let Some(residual) = &self.residual {
            residual.touches(a, b, r + PLANAR_EPS, cancel)?
        } else {
            planar_near_box(self.material, a, b, r)
                && planar_rect_distance2(self.material, a, b) <= (r + PLANAR_EPS).powi(2)
        };
        Ok(if present {
            CenterClass::PossibleCut
        } else {
            CenterClass::Transit
        })
    }
    // buildPassGraph / sections: intervalo del bruto dilatado, interseccion
    // con el espacio de trabajo, resta de offsets analiticos y adyacencias.
    pub(super) fn oriented_graph(
        &self,
        inputs: LevelInputs<'_>,
        bounds: Option<Rect>,
        params: PassParameters,
        limits: PassLimits,
        cancel: &AtomicBool,
    ) -> Result<super::passes::PassGraph, String> {
        if self.axis != params.axis
            && let Some(grid) = &self.grid
        {
            let empty = ProbeTopology {
                points: Vec::new(),
                adjacency: Vec::new(),
                edges: Vec::new(),
                chains: Vec::new(),
            };
            let section = Self::new(&empty, inputs, params.axis, self.tool, cancel)?;
            return section.graph_with_grid(bounds, params, limits, cancel, Some(grid));
        }
        self.graph(bounds, params, limits, cancel)
    }
    pub(super) fn graph(
        &self,
        bounds: Option<Rect>,
        params: PassParameters,
        limits: PassLimits,
        cancel: &AtomicBool,
    ) -> Result<super::passes::PassGraph, String> {
        self.graph_with_grid(bounds, params, limits, cancel, self.grid.as_ref())
    }
    fn graph_with_grid(
        &self,
        bounds: Option<Rect>,
        params: PassParameters,
        limits: PassLimits,
        cancel: &AtomicBool,
        grid: Option<&grid_plan::GridDomain>,
    ) -> Result<super::passes::PassGraph, String> {
        use super::passes::{PassGraph, PassInterval, PassRow, build_edges};
        let mut graph = PassGraph {
            axis: params.axis,
            pitch_mm: None,
            rows: Vec::new(),
            edges: Vec::new(),
            queries: 0,
        };
        let Some(bounds) = bounds else {
            return Ok(graph);
        };
        if params.axis != self.axis {
            return Err("Plan 2D: eje distinto al offset preparado".into());
        }
        let along = if matches!(params.axis, super::passes::PassAxis::X) {
            0
        } else {
            1
        };
        let across = 1 - along;
        let max_pitch = 2.0 * self.tool * params.max_step_percent / 100.0;
        let width = bounds.max[across] - bounds.min[across];
        let count = (width / max_pitch).ceil().max(1.0);
        if !positive(max_pitch)
            || !count.is_finite()
            || count > limits.max_rows as f64
            || count >= usize::MAX as f64
        {
            return Err("Plan 2D: presupuesto de filas".into());
        }
        let count = count as usize;
        let cost = self
            .offset
            .edges
            .len()
            .saturating_mul(3)
            .saturating_add(self.offset.boxes.len())
            .saturating_add(self.exterior.len())
            .max(1);
        if count.saturating_mul(cost) > limits.max_queries {
            return Err("Plan 2D: presupuesto de intersecciones".into());
        }
        let pitch = width / count as f64;
        graph.pitch_mm = Some(pitch);
        let mut crossings = Vec::new();
        let mut excluded = Vec::new();
        let mut residual_intervals = Vec::new();
        let mut grid_intervals = Vec::new();
        let mut upper_queries = 0_usize;
        let upper_cap = limits.max_queries - count.saturating_mul(cost);
        for j in 0..count {
            check_cancel(cancel)?;
            let y = bounds.min[across] + (j as f64 + 0.5) * pitch;
            let mut row = PassRow {
                across_mm: y,
                intervals: Vec::new(),
                uncertified: Vec::new(),
            };
            let dy = (self.material.min[across] - y)
                .max(y - self.material.max[across])
                .max(0.0);
            if dy <= self.tool {
                let dx = ((self.tool - dy) * (self.tool + dy)).sqrt();
                let lo = (self.material.min[along] - dx).max(bounds.min[along]);
                let hi = (self.material.max[along] + dx).min(bounds.max[along]);
                self.offset
                    .intervals(y, &mut crossings, &mut excluded, cancel)?;
                if let Some(grid) = grid {
                    grid.append_intervals(
                        along,
                        y,
                        lo,
                        hi,
                        self.offset.radius,
                        &mut excluded,
                        &mut grid_intervals,
                        &mut upper_queries,
                        upper_cap,
                        cancel,
                    )?;
                } else {
                    self.upper.intervals(
                        y,
                        lo,
                        hi,
                        along == 1,
                        self.offset.radius,
                        &mut excluded,
                        &mut upper_queries,
                        upper_cap,
                        cancel,
                    )?;
                }
                for &q in &self.exterior {
                    let dy = (q.min[across] - y).max(y - q.max[across]).max(0.0);
                    if dy <= self.tool {
                        let dx = ((self.tool - dy) * (self.tool + dy)).sqrt();
                        excluded.push([q.min[along] - dx, q.max[along] + dx]);
                    }
                }
                probe_union_intervals(&mut excluded)?;
                let mut cursor = lo;
                for &[a, b] in &excluded {
                    if b <= cursor {
                        continue;
                    }
                    if a >= hi {
                        break;
                    }
                    if a - cursor > PLANAR_EPS {
                        row.intervals.push(PassInterval {
                            along_mm: [cursor, a.min(hi)],
                            possible_cut: true,
                        });
                    }
                    cursor = cursor.max(b);
                    if cursor >= hi {
                        break;
                    }
                }
                if hi - cursor > PLANAR_EPS {
                    row.intervals.push(PassInterval {
                        along_mm: [cursor, hi],
                        possible_cut: true,
                    });
                }
            }
            if let Some(residual) = &self.residual {
                // Intersecar los intervalos analiticos admitidos con la union
                // de las celdas restantes dilatadas por el radio nominal.
                residual.intervals(
                    y,
                    self.tool + PLANAR_EPS,
                    &mut residual_intervals,
                    &mut upper_queries,
                    upper_cap,
                    cancel,
                )?;
                for interval in std::mem::take(&mut row.intervals) {
                    let [lo, hi] = interval.along_mm;
                    let first = residual_intervals.partition_point(|q| q[1] <= lo);
                    for &q in &residual_intervals[first..] {
                        check_cancel(cancel)?;
                        residual_visit(&mut upper_queries, upper_cap)?;
                        if q[0] >= hi {
                            break;
                        }
                        let a = lo.max(q[0]);
                        let b = hi.min(q[1]);
                        if b - a > PLANAR_EPS {
                            push(
                                &mut row.intervals,
                                PassInterval {
                                    along_mm: [a, b],
                                    possible_cut: true,
                                },
                            )?;
                        }
                    }
                }
            }
            graph.rows.push(row);
        }
        graph.queries = count.saturating_mul(cost).saturating_add(upper_queries);
        graph.edges = build_edges(&graph.rows, limits, cancel)?;
        Ok(graph)
    }
    pub(super) fn contours(
        &self,
        reserve: f64,
        limit: usize,
        cancel: &AtomicBool,
    ) -> Result<Vec<Vec<XY>>, String> {
        let mut paths = Vec::new();
        for (i, ring) in self.rings.iter().enumerate() {
            check_cancel(cancel)?;
            // En vez de asumir orientacion del STL, anidamiento par-impar.
            let hole = self
                .rings
                .iter()
                .enumerate()
                .filter(|(j, r)| *j != i && planar_inside_ring(ring[0], r))
                .count()
                % 2
                == 1;
            paths.push(planar_offset_ring(
                ring,
                self.tool + self.allowance + reserve,
                hole,
                limit,
                cancel,
            )?);
        }
        for &r in &self.obstacles {
            paths.push(planar_offset_ring(
                &planar_rect_ring(r),
                self.tool,
                false,
                limit,
                cancel,
            )?);
        }
        Ok(paths)
    }
}

// Portado directo de offsetRing del HTML: esquinas convexas por cuerdas
// exteriores de arco; concavas por interseccion de rectas desplazadas.
fn planar_offset_ring(
    ring: &[XY],
    offset: f64,
    hole: bool,
    limit: usize,
    cancel: &AtomicBool,
) -> Result<Vec<XY>, String> {
    if ring.len() < 4 || ring.first() != ring.last() || !positive(offset) {
        return Err("Plan 2D: anillo de offset invalido".into());
    }
    let pts = &ring[..ring.len() - 1];
    let area: f64 = ring.windows(2).map(|e| xy_cross(e[0], e[1])).sum();
    if !area.is_finite() || area == 0.0 {
        return Err("Plan 2D: anillo sin area".into());
    }
    let side = if hole { -area.signum() } else { area.signum() };
    let mut out = Vec::new();
    for i in 0..pts.len() {
        check_cancel(cancel)?;
        let q = pts[i];
        let a = pts[(i + pts.len() - 1) % pts.len()];
        let b = pts[(i + 1) % pts.len()];
        let u = xy_sub(q, a);
        let v = xy_sub(b, q);
        let lu = xy_len(u);
        let lv = xy_len(v);
        if !positive(lu) || !positive(lv) {
            return Err("Plan 2D: arista degenerada".into());
        }
        let u = xy_mul(u, 1.0 / lu);
        let v = xy_mul(v, 1.0 / lv);
        let n = [u[1] * side, -u[0] * side];
        let m = [v[1] * side, -v[0] * side];
        let turn = xy_cross(u, v).atan2(xy_dot(u, v));
        if turn * side > 1e-8 {
            let t = n[1].atan2(n[0]);
            let count = (turn.abs() / 0.055).ceil().max(1.0) as usize;
            let rr = offset / (turn.abs() / (2.0 * count as f64)).cos() + 1e-5;
            if out.len().saturating_add(count + 2) > limit {
                return Err("Plan 2D: presupuesto de puntos de contorno".into());
            }
            for j in 0..=count {
                let z = t + turn * j as f64 / count as f64;
                out.push(xy_add(q, [rr * z.cos(), rr * z.sin()]));
            }
        } else {
            if out.len().saturating_add(2) > limit {
                return Err("Plan 2D: presupuesto de puntos de contorno".into());
            }
            let x = xy_add(q, xy_mul(n, offset + 1e-5));
            let y = xy_add(q, xy_mul(m, offset + 1e-5));
            let d = xy_cross(u, v);
            out.push(if d.abs() < 1e-9 {
                x
            } else {
                xy_add(x, xy_mul(u, xy_cross(xy_sub(y, x), v) / d))
            });
        }
    }
    if out.iter().flatten().any(|v| !v.is_finite()) {
        return Err("Plan 2D: offset no finito".into());
    }
    out.push(out[0]);
    Ok(out)
}

#[test]
fn rough_z_planar_previous_material_clips_rows_and_preserves_model() {
    let c = AtomicBool::new(false);
    let q = |x: f64, y: f64| [x.to_bits(), y.to_bits()];
    let (a, b, d, e) = (q(4.0, 4.0), q(8.0, 4.0), q(8.0, 8.0), q(4.0, 8.0));
    let topology = probe_topology(&[a, b, b, d, d, e, e, a], &c).unwrap();
    let stock = Bounds {
        min: [0.0, 0.0, -2.0],
        max: [12.0, 12.0, 0.0],
    };
    for axis in [super::passes::PassAxis::X, super::passes::PassAxis::Y] {
        let along = usize::from(matches!(axis, super::passes::PassAxis::Y));
        let mut heights = vec![-2.0; 144];
        for y in 0..12 {
            for x in 0..12 {
                if [x, y][along] >= 9 {
                    heights[y * 12 + x] = 0.0;
                }
            }
        }
        let input = LevelInputs {
            stock,
            operation: stock,
            workspace: AreaXY {
                x_min: -5.0,
                x_max: 17.0,
                y_min: -5.0,
                y_max: 17.0,
            },
            obstacles: &[],
            cutter: CutterGeometry::Flat {
                diameter_model: 2.0,
            },
            allowance_mm: 0.0,
            radial_reserve_mm: 0.0,
            z_mm: -1.0,
            material: MaterialInput::UpperHeightCells {
                cells: [12, 12],
                upper_z: &heights,
            },
        };
        let section = PlanarSection::new(&topology, input, axis, 1.0, &c).unwrap();
        for (point, expected) in [
            ([1.0, 1.0], super::CenterClass::Transit),
            ([10.0, 10.0], super::CenterClass::PossibleCut),
            ([6.0, 6.0], super::CenterClass::ProtectedModel),
        ] {
            assert_eq!(
                section.classify(point, point, 0.0, 0.0, &c).unwrap(),
                expected
            );
        }
        let level = Level::new(input, &c).unwrap();
        let g = section
            .graph(
                super::passes::scan_bounds(&level).unwrap(),
                PassParameters {
                    axis,
                    max_step_percent: 100.0,
                    boundary_resolution_mm: 0.05,
                },
                PassLimits {
                    max_rows: 100,
                    max_queries: 10000,
                    max_edges: 1000,
                },
                &c,
            )
            .unwrap();
        assert_eq!(g.rows[3].intervals.len(), 1);
        assert_eq!(g.rows[3].intervals[0].along_mm, [9.0, 13.0]);
    }
}

#[test]
fn rough_z_planar_html_square_and_graph() {
    let c = AtomicBool::new(false);
    let q = |x: f64, y: f64| [x.to_bits(), y.to_bits()];
    let (a, b, d, e) = (q(4.0, 4.0), q(8.0, 4.0), q(8.0, 8.0), q(4.0, 8.0));
    let topology = probe_topology(&[a, b, b, d, d, e, e, a], &c).unwrap();
    let stock = Bounds {
        min: [0.0, 0.0, -2.0],
        max: [12.0, 12.0, 0.0],
    };
    let input = LevelInputs {
        stock,
        operation: stock,
        workspace: AreaXY {
            x_min: -5.0,
            x_max: 17.0,
            y_min: -5.0,
            y_max: 17.0,
        },
        obstacles: &[],
        cutter: CutterGeometry::Flat {
            diameter_model: 2.0,
        },
        allowance_mm: 0.0,
        radial_reserve_mm: 0.0,
        z_mm: -1.0,
        material: MaterialInput::Original,
    };
    for axis in [super::passes::PassAxis::X, super::passes::PassAxis::Y] {
        let mut s = PlanarSection::new(&topology, input, axis, 1.0, &c).unwrap();
        assert_eq!(
            s.classify([3.0, 4.0], [3.0, 8.0], 0.0, 0.0, &c).unwrap(),
            super::CenterClass::PossibleCut
        );
        assert_eq!(
            s.classify([2.0, 6.0], [10.0, 6.0], 0.0, 0.0, &c).unwrap(),
            super::CenterClass::ProtectedModel
        );
        let level = Level::new(input, &c).unwrap();
        let g = s
            .graph(
                super::passes::scan_bounds(&level).unwrap(),
                PassParameters {
                    axis,
                    max_step_percent: 100.0,
                    boundary_resolution_mm: 0.05,
                },
                PassLimits {
                    max_rows: 100,
                    max_queries: 10000,
                    max_edges: 1000,
                },
                &c,
            )
            .unwrap();
        assert_eq!(g.rows.len(), 7);
        assert_eq!(g.rows[3].intervals.len(), 2);
        assert_eq!(g.rows[3].intervals[0].along_mm, [-1.0, 3.0]);
        assert_eq!(g.rows[3].intervals[1].along_mm, [9.0, 13.0]);
        for path in s.contours(0.0, 1000, &c).unwrap() {
            assert_eq!(path.first(), path.last());
            for e in path.windows(2) {
                assert!(!s.model_blocked(e[0], e[1], 1.0, &c).unwrap());
            }
        }
        // Un saliente superior no presente en la seccion modifica el grafo
        // y la certificacion de segmentos en ambas direcciones.
        let orient = |p: XYZ| {
            if matches!(axis, super::passes::PassAxis::Y) {
                [p[1], p[0], p[2]]
            } else {
                p
            }
        };
        let point = xy(orient([10.5, 6.0, 0.0]));
        assert!(!s.model_blocked(point, point, 1.0, &c).unwrap());
        let tri = [[10.0, 5.0, 0.0], [12.0, 5.0, 0.0], [10.0, 7.0, 0.0]].map(orient);
        let mut memory = ProjectionMemory::new(TEST_PROJECTION_BYTES);
        let mut band = Vec::new();
        memory.reserve(&mut band, 1).unwrap();
        band.push(upper_polygon(tri, -1.0, f64::INFINITY).unwrap().unwrap());
        s.upper.add_band(&mut band, &mut memory, &c).unwrap();
        assert!(s.model_blocked(point, point, 1.0, &c).unwrap());
        assert_eq!(
            s.classify(point, point, 0.0, 0.0, &c).unwrap(),
            super::CenterClass::ProtectedModel
        );
        let protected = s
            .graph(
                super::passes::scan_bounds(&level).unwrap(),
                PassParameters {
                    axis,
                    max_step_percent: 100.0,
                    boundary_resolution_mm: 0.05,
                },
                PassLimits {
                    max_rows: 100,
                    max_queries: 10000,
                    max_edges: 1000,
                },
                &c,
            )
            .unwrap();
        assert!(protected.queries > g.queries);
        assert!(
            protected.rows[3]
                .intervals
                .iter()
                .all(|i| !(i.along_mm[0]..=i.along_mm[1]).contains(&10.5))
        );
        assert!(!protected.rows[3].intervals.is_empty());
    }
}

fn probe_svg_panel(
    svg: &mut String,
    topology: &ProbeTopology,
    inputs: LevelInputs<'_>,
    index: usize,
    z: f64,
    radii: Option<[f64; 3]>,
    plan: Option<&ComplementedLevel>,
    cancel: &AtomicBool,
) -> Result<(), String> {
    use std::fmt::Write as _;
    let x = 20.0 + (index % 3) as f64 * 390.0;
    let y = 90.0 + (index / 3) as f64 * 395.0;
    // Escala XY comun del bruto en todas las vistas.
    let mut lo = [inputs.stock.min[0], inputs.stock.min[1]];
    let mut hi = [inputs.stock.max[0], inputs.stock.max[1]];
    // Recorte visual al bruto mediante clipPath; no altera las cadenas.
    let span = (hi[0] - lo[0]).max(hi[1] - lo[1]);
    if !span.is_finite() || span <= 0.0 {
        return Err("Vista STL sin extension XY".into());
    }
    let mid = [(lo[0] + hi[0]) * 0.5, (lo[1] + hi[1]) * 0.5];
    lo = [mid[0] - span * 0.5, mid[1] - span * 0.5];
    hi = [mid[0] + span * 0.5, mid[1] + span * 0.5];
    let project = |p: [f64; 2]| -> [f64; 2] {
        [
            x + 15.0 + 350.0 * ((p[0] - lo[0]) / span),
            y + 35.0 + 350.0 * ((hi[1] - p[1]) / span),
        ]
    };
    let rect = |b: Bounds| {
        let a = project([b.min[0], b.max[1]]);
        let c = project([b.max[0], b.min[1]]);
        [a[0], a[1], c[0] - a[0], c[1] - a[1]]
    };
    let closed = topology.chains.iter().filter(|c| c.closed).count();
    let other = topology.chains.len() - closed;
    write!(svg, "<rect x='{x}' y='{y}' width='380' height='390' rx='5' fill='#fff' stroke='#cbd5e1'/><text x='{}' y='{}' font-size='13' fill='#172554'>Nivel {} · Z={z:.4} · ciclos {closed} · otros {other}</text><clipPath id='p{index}'><rect x='{}' y='{}' width='350' height='350'/></clipPath><g clip-path='url(#p{index})'>", x+12.0, y+21.0, index+1, x+15.0, y+35.0).unwrap();
    let [a, b, w, h] = rect(inputs.stock);
    write!(svg,"<rect x='{a:.3}' y='{b:.3}' width='{w:.3}' height='{h:.3}' fill='#f1f5f9' stroke='#64748b'/>").unwrap();
    let [a, b, w, h] = rect(inputs.operation);
    write!(svg,"<rect x='{a:.3}' y='{b:.3}' width='{w:.3}' height='{h:.3}' fill='none' stroke='#64748b' stroke-dasharray='4 3'/>").unwrap();
    if let Some([tool, finish, rough]) = radii {
        // SVG muestra la misma union geometrica de interior y banda circular.
        // No se utiliza el SVG para consultas ni como poligono booleano.
        let mut path = String::new();
        for chain in &topology.chains {
            check_cancel(cancel)?;
            if !chain.closed {
                continue;
            }
            for (j, &id) in chain.vertices.iter().enumerate() {
                check_cancel(cancel)?;
                let [a, b] = project(topology.points[id].map(f64::from_bits));
                let command = if j == 0 { 'M' } else { 'L' };
                write!(path, "{command}{a:.6},{b:.6} ").unwrap();
            }
            path.push_str("Z ");
        }
        if !path.is_empty() {
            for (r, color) in [(rough, "#fbbf24"), (finish, "#93c5fd")] {
                let width = 2.0 * r * 350.0 / span;
                if !width.is_finite() {
                    return Err("Offset SVG no representable".into());
                }
                write!(svg,"<path d='{path}' fill='{color}' fill-rule='evenodd' stroke='{color}' stroke-width='{width:.6}' stroke-linecap='round' stroke-linejoin='round'/>").unwrap();
            }
            write!(svg, "<path d='{path}' fill='#64748b' fill-rule='evenodd'/>").unwrap();
        }
        for &obstacle in inputs.obstacles {
            check_cancel(cancel)?;
            if !probe_section_obstacle(obstacle, z) {
                continue;
            }
            let [a, b, w, h] = rect(obstacle);
            let width = 2.0 * tool * 350.0 / span;
            write!(svg,"<rect x='{a:.3}' y='{b:.3}' width='{w:.3}' height='{h:.3}' fill='#fca5a5' stroke='#fca5a5' stroke-width='{width:.6}' stroke-linejoin='round'/>").unwrap();
        }
    } else {
        write!(
            svg,
            "<text x='{}' y='{}' font-size='12' fill='#b91c1c'>Offsets no evaluados</text>",
            x + 22.0,
            y + 52.0
        )
        .unwrap();
    }
    for &obstacle in inputs.obstacles {
        check_cancel(cancel)?;
        if probe_section_obstacle(obstacle, z) {
            let [a, b, w, h] = rect(obstacle);
            write!(svg,"<rect x='{a:.3}' y='{b:.3}' width='{w:.3}' height='{h:.3}' fill='#ef4444' fill-opacity='.35' stroke='#b91c1c'/>").unwrap();
        }
    }
    for chain in &topology.chains {
        check_cancel(cancel)?;
        let color = if chain.closed { "#1d4ed8" } else { "#d97706" };
        write!(
            svg,
            "<polyline fill='none' stroke='{color}' stroke-width='1.5' points='"
        )
        .unwrap();
        for &id in &chain.vertices {
            check_cancel(cancel)?;
            let [a, b] = project(topology.points[id].map(f64::from_bits));
            if !a.is_finite() || !b.is_finite() {
                return Err("Coordenada SVG no representable".into());
            }
            write!(svg, "{a:.3},{b:.3} ").unwrap();
        }
        svg.push_str("'/>");
    }
    for (id, edges) in topology.adjacency.iter().enumerate() {
        check_cancel(cancel)?;
        if edges.len() == 2 {
            continue;
        }
        let [a, b] = project(topology.points[id].map(f64::from_bits));
        let color = if edges.len() == 1 {
            "#d97706"
        } else {
            "#be185d"
        };
        write!(
            svg,
            "<circle cx='{a:.3}' cy='{b:.3}' r='3' fill='{color}'/>"
        )
        .unwrap();
    }
    if let Some(plan) = plan {
        // Vista de la trayectoria seleccionada (no NC). Entradas proyectadas
        // a XY, enlaces y pasadas reales del planificador, no intervalos brutos.
        let mut draw =
            |points: &[XY], color: &str, width: f64, dashed: bool| -> Result<(), String> {
                check_cancel(cancel)?;
                if points.len() < 2 {
                    return Ok(());
                }
                write!(
                    svg,
                    "<polyline fill='none' stroke='{color}' stroke-width='{width}'{} points='",
                    if dashed {
                        " stroke-dasharray='3 2'"
                    } else {
                        ""
                    }
                )
                .unwrap();
                for &point in points {
                    check_cancel(cancel)?;
                    let [a, b] = project(point);
                    write!(svg, "{a:.3},{b:.3} ").unwrap();
                }
                svg.push_str("'/>");
                Ok(())
            };
        for pass in &plan.main.passes {
            if let Some(e) = &pass.entry {
                let points: Vec<_> = e.points.iter().map(|&v| xy(v)).collect();
                draw(&points, "#7c3aed", 1.1, true)?;
            }
            if let Some(l) = &pass.link_from_previous {
                draw(&l.points, "#0d9488", 1.1, false)?;
            }
            draw(&pass.points, "#14532d", 0.8, false)?;
        }
        for path in &plan.complementary {
            match &path.access {
                ComplementAccess::Entry(e) => {
                    let points: Vec<_> = e.points.iter().map(|&v| xy(v)).collect();
                    draw(&points, "#7c3aed", 1.1, true)?;
                }
                ComplementAccess::Link { link, .. } => draw(&link.points, "#0d9488", 1.1, false)?,
                ComplementAccess::StoppedLink { points, .. } => draw(points, "#0d9488", 1.1, true)?,
            }
            draw(&path.points, "#0369a1", 1.4, false)?;
        }
    }
    svg.push_str("</g>");
    Ok(())
}

#[test]
fn rough_z_slice_probe_topology_preserves_open_and_closed_edges() {
    let c = AtomicBool::new(false);
    let p = |x: f64, y: f64| [x.to_bits(), y.to_bits()];
    let (a, b, d, e) = (p(0.0, 0.0), p(1.0, 0.0), p(1.0, 1.0), p(0.0, 1.0));
    let (f, g, h) = (p(2.0, 0.0), p(3.0, 0.0), p(4.0, 0.0));
    let t = probe_topology(&[a, b, d, e, b, d, e, a, f, g, g, h], &c).unwrap();
    assert_eq!(t.chains.iter().filter(|v| v.closed).count(), 1);
    assert_eq!(t.chains.iter().filter(|v| !v.closed).count(), 1);
    assert_eq!(
        t.chains.iter().map(|v| v.vertices.len() - 1).sum::<usize>(),
        t.edges.len()
    );
    assert_eq!(t.adjacency.iter().filter(|v| v.len() == 1).count(), 2);
    let branch = probe_topology(&[a, b, b, d, b, e], &c).unwrap();
    assert_eq!(branch.chains.len(), 3);
    assert!(branch.chains.iter().all(|v| !v.closed));
    let duplicate = probe_topology(&[a, b, b, a], &c).unwrap();
    assert!(!duplicate.chains[0].closed);
    assert!(probe_topology(&[a], &c).is_err());
    assert!(probe_topology(&[a, b], &AtomicBool::new(true)).is_err());
}

/// Entrada de produccion unica para desbaste Z. La seccion horizontal y su
/// planificacion no consultan el solver de contacto continuo; solo simulacion.
pub(crate) fn plan_sections(
    path: &Path,
    affine: GeometryAffine,
    inputs: LevelInputs<'_>,
    p: LayerParameters,
    limits: LayerLimits,
    projection_budget_bytes: usize,
    progress: &dyn Fn(usize, usize, f64),
    cancel: &AtomicBool,
) -> Result<(String, LayeredPlan), String> {
    let (svg, plan) = measure_slice_probe(
        path,
        affine,
        inputs,
        p,
        limits,
        projection_budget_bytes,
        true,
        progress,
        cancel,
    )?;
    Ok((svg, plan.ok_or("Falta trayectoria multinivel 2D")?))
}

// El modo de medida sin planificar solo se usa en las regresiones de seccionado.
// No se cierran huecos. La planificacion incorpora las bandas superiores;
// la medida aislada conserva la seccion original.
// La vista SVG no interviene en la trayectoria.
fn measure_slice_probe(
    path: &Path,
    affine: GeometryAffine,
    inputs: LevelInputs<'_>,
    p: LayerParameters,
    limits: LayerLimits,
    projection_budget_bytes: usize,
    planar_preview: bool,
    progress: &dyn Fn(usize, usize, f64),
    cancel: &AtomicBool,
) -> Result<(String, Option<LayeredPlan>), String> {
    use std::{
        fs::OpenOptions,
        io::{BufReader, Read},
        time::Instant,
    };
    check_cancel(cancel)?;
    // El material de entrada permanece inmutable. La copia local solo refleja
    // el techo nominal de cada paso del algoritmo 2D existente, no acredita
    // que la propia operacion haya retirado toda la capa anterior.
    let mut local_heights = Vec::new();
    let mut entry_top = inputs.stock.max[2];
    let residual_cells = match inputs.material {
        MaterialInput::Original => None,
        MaterialInput::UpperHeightCells { cells, upper_z } => {
            if !planar_preview {
                return Err("Medida aislada de seccionado: solo bruto original".into());
            }
            let material = super::Material::new(inputs.stock, inputs.material, cancel)?;
            if upper_z.len() > limits.material.max_cells {
                return Err("Plan 2D: presupuesto de celdas de material previo agotado".into());
            }
            entry_top = material.max_upper_z;
            if upper_z.iter().all(|&h| h == inputs.stock.max[2]) {
                // Prefijo vacio o material sin retirada acreditada: misma ruta original.
                None
            } else {
                local_heights
                    .try_reserve_exact(upper_z.len())
                    .map_err(|_| "Memoria insuficiente para alturas Z")?;
                for block in upper_z.chunks(4096) {
                    check_cancel(cancel)?;
                    local_heights.extend_from_slice(block);
                }
                Some(cells)
            }
        }
    };
    let top = entry_top.min(inputs.operation.max[2]);
    if residual_cells.is_some() && top <= inputs.stock.min[2].max(inputs.operation.min[2]) {
        return Err("Desbaste Z: no queda material por encima de la cota final".into());
    }
    let targets = levels(
        top,
        inputs.stock.min[2].max(inputs.operation.min[2]),
        p.entries.max_axial_mm,
        limits.max_levels,
        cancel,
    )?;
    if residual_cells.is_some()
        && local_heights
            .len()
            .checked_mul(targets.len().saturating_mul(4).saturating_add(2))
            .is_none_or(|visits| visits > limits.max_height_cell_visits)
    {
        return Err("Plan 2D: presupuesto de visitas de alturas de material previo agotado".into());
    }
    if planar_preview {
        let safe = p.entries.approach_z_mm;
        if !safe.is_finite()
            || safe <= inputs.stock.max[2]
            || inputs.obstacles.iter().any(|b| b.max[2] >= safe)
        {
            return Err("Despeje global insuficiente sobre bruto u obstaculos".into());
        }
        if let Some(&first) = targets.first() {
            if entry_top - first > p.entries.max_axial_mm {
                return Err(
                    "La primera capa supera el paso Z desde la cota superior del material de entrada"
                        .into(),
                );
            }
        }
        trace_line(format_args!(
            "NOMINAL_LEVELS count={} max_step_mm={} stock_top={} clearance_z={} axial_certification=none",
            targets.len(),
            p.entries.max_axial_mm,
            inputs.stock.max[2],
            safe
        ));
    }
    let mut sections = Vec::new();
    sections
        .try_reserve_exact(targets.len())
        .map_err(|_| "Memoria insuficiente para ensayo STL")?;
    sections.resize_with(targets.len(), ProbeSection::default);
    // Sobrematerial axial una sola vez; la dilatacion XY se aplica en consulta.
    let projection_cuts: Vec<f64> = targets.iter().map(|z| z - inputs.allowance_mm).collect();
    if projection_cuts.iter().any(|z| !z.is_finite())
        || projection_cuts.windows(2).any(|w| w[0] <= w[1])
    {
        return Err("Cotas de proyeccion superior no representables".into());
    }
    let mut upper_bands = vec![Vec::<UpperPolygon>::new(); targets.len()];
    let mut upper_total = 0_usize;
    let mut upper_memory = ProjectionMemory::new(projection_budget_bytes);
    let mut upper_clip_s = 0.0;
    let started = Instant::now();
    let mut options = OpenOptions::new();
    options.read(true);
    #[cfg(windows)]
    {
        use std::os::windows::fs::OpenOptionsExt;
        options.share_mode(1);
    }
    let file = options.open(path).map_err(|e| e.to_string())?;
    let size = file.metadata().map_err(|e| e.to_string())?.len();
    let mut reader = BufReader::with_capacity(64 * 1024, file);
    let mut header = [0_u8; 84];
    reader.read_exact(&mut header).map_err(|e| e.to_string())?;
    let triangles = u32::from_le_bytes(header[80..84].try_into().unwrap());
    if triangles == 0 || size != 84 + 50 * u64::from(triangles) {
        return Err("STL binario con longitud invalida para el ensayo".into());
    }
    trace_line(format_args!(
        "SLICE_BEGIN triangles={triangles} levels={} axial_mm={} mode=raw_intersection",
        targets.len(),
        p.entries.max_axial_mm
    ));
    // Acotar la memoria temporal: hasta 524288 extremos (8 MiB de datos,
    // mas capacidad reservada por Vec). Nunca degradar la geometria CAM.
    const MAX_ENDPOINTS: usize = 524_288;
    let mut endpoint_count = 0_usize;
    let mut record = [0_u8; 50];
    for _ in 0..triangles {
        check_cancel(cancel)?;
        reader.read_exact(&mut record).map_err(|e| e.to_string())?;
        let mut tri = [[0.0; 3]; 3];
        for (i, vertex) in tri.iter_mut().enumerate() {
            let point = std::array::from_fn(|axis| {
                let offset = 12 + i * 12 + axis * 4;
                f64::from(f32::from_le_bytes(
                    record[offset..offset + 4].try_into().unwrap(),
                ))
            });
            *vertex = affine
                .transform_point(point)
                .map_err(|e| format!("Transformacion STL: {e:?}"))?;
        }
        let lo = tri[0][2].min(tri[1][2]).min(tri[2][2]);
        let hi = tri[0][2].max(tri[1][2]).max(tri[2][2]);
        if planar_preview {
            let t = Instant::now();
            upper_add_triangle(
                tri,
                &projection_cuts,
                &mut upper_bands,
                &mut upper_total,
                &mut upper_memory,
                cancel,
            )?;
            upper_clip_s += t.elapsed().as_secs_f64();
        }
        let first = targets.partition_point(|&z| z > hi);
        let end = targets.partition_point(|&z| z >= lo);
        for i in first..end {
            check_cancel(cancel)?;
            let section = &mut sections[i];
            section.add_triangle(tri, targets[i], &mut endpoint_count, MAX_ENDPOINTS)?;
        }
    }
    let cut_s = started.elapsed().as_secs_f64();
    let mut planar_s = 0.0;
    let mut upper = UpperProjection::default();
    if planar_preview {
        trace_line(format_args!(
            "UPPER_BEGIN bands={} polygons={upper_total} clip_s={upper_clip_s:.6} capacity_bytes={} peak_bytes={} budget_bytes={}",
            targets.len(),
            upper_memory.used_bytes,
            upper_memory.peak_bytes,
            upper_memory.limit_bytes
        ));
    }
    let mut planar_levels = 0_usize;
    let mut planar_passes = 0_usize;
    let mut planar_complements = 0_usize;
    let mut planar_deferred = 0_usize;
    let mut previous = top;
    // Planificacion nominal por secciones y proyeccion superior. Sin acumular
    // barridos propios entre niveles; si existe prefijo, conserva su relieve.
    let mut planar_context = PlanarExecution {
        scale: inputs
            .stock
            .min
            .into_iter()
            .chain(inputs.stock.max)
            .map(f64::abs)
            .fold(1.0, f64::max),
    };
    let mut planar_budget = Budget {
        cells: 0,
        queries: 0,
        limits,
    };
    let mut planar_out = Execution {
        level_links: None,
        start: None,
        position: None,
        moves: Vec::new(),
        raised: 0,
        global: 0,
        cap: limits.max_moves,
    };
    let mut planar_records = Vec::new();
    let mut planar_status = LayerStatus::ReachedFloor;
    let mut topology_s = 0.0;
    let mut render_s = 0.0;
    let mut reserved_bytes = 0_usize;
    let mut total_closed = 0_usize;
    let mut total_other = 0_usize;
    let mut offset_prepare_s = 0.0;
    let mut offset_rows_s = 0.0;
    let mut offset_levels = 0_usize;
    let tool = match inputs.cutter {
        CutterGeometry::Flat { diameter_model }
        | CutterGeometry::BullNose { diameter_model, .. } => diameter_model * 0.5,
        _ => return Err("Ensayo 2D: fresa no soportada".into()),
    };
    let finish = tool + inputs.allowance_mm;
    let rough = finish + inputs.radial_reserve_mm;
    let pitch = 2.0 * tool * p.passes.max_step_percent / 100.0;
    if !positive(tool)
        || !positive(finish)
        || !positive(rough)
        || !positive(pitch)
        || finish < tool
        || rough < finish
    {
        return Err("Parametros de offset 2D invalidos".into());
    }
    let swap = matches!(p.passes.axis, super::passes::PassAxis::Y);
    trace_line(format_args!(
        "SLICE_OFFSET_BEGIN tool_radius={tool} finish_radius={finish} rough_radius={rough} pitch_mm={pitch} axis={:?} projection=accumulated_for_planning",
        p.passes.axis
    ));
    let height = 100 + 395 * targets.len().div_ceil(3);
    let mut svg = format!(
        "<svg xmlns='http://www.w3.org/2000/svg' width='1190' height='{height}' viewBox='0 0 1190 {height}' font-family='sans-serif'><rect width='100%' height='100%' fill='#e2e8f0'/><text x='20' y='32' font-size='22' font-weight='bold' fill='#172554'>LaguCAM · Offsets de secciones horizontales</text><text x='20' y='57' font-size='13' fill='#334155'>Gris: modelo · Azul claro: radio + sobrematerial · Amarillo: reserva lateral · Rojo: obstáculos de la sección + radio</text><text x='20' y='75' font-size='12' fill='#334155'>Radio={tool:.3} mm · offset final={finish:.3} · offset desbaste={rough:.3} · Vista de sección original (proyección superior aplicada al cálculo, no dibujada); sin certificación 3D</text>"
    );
    // Consumir las secciones: sus extremos se liberan al terminar cada nivel.
    for (i, (section, &z)) in sections.into_iter().zip(&targets).enumerate() {
        progress(i, targets.len(), z);
        if planar_preview {
            let t = Instant::now();
            let added = upper_bands[i].len();
            upper.add_band(&mut upper_bands[i], &mut upper_memory, cancel)?;
            trace_line(format_args!(
                "UPPER_LEVEL level={}/{} z={z} added={added} polygons={} nodes={} index_s={:.6} capacity_bytes={} peak_bytes={} budget_bytes={}",
                i + 1,
                targets.len(),
                upper.polygons.len(),
                upper.nodes.len(),
                t.elapsed().as_secs_f64(),
                upper_memory.used_bytes,
                upper_memory.peak_bytes,
                upper_memory.limit_bytes
            ));
        }
        check_cancel(cancel)?;
        let t = Instant::now();
        reserved_bytes = reserved_bytes.saturating_add(
            section
                .endpoints
                .capacity()
                .saturating_mul(std::mem::size_of::<[u64; 2]>()),
        );
        reserved_bytes = reserved_bytes.saturating_add(
            section
                .plane_edges
                .capacity()
                .saturating_mul(std::mem::size_of::<([[u64; 2]; 2], bool)>()),
        );
        let (topology, upper_limit) = section.topology(planar_preview, cancel)?;
        if planar_preview && (section.coplanar != 0 || section.tangencies != 0 || upper_limit) {
            trace_line(format_args!(
                "SLICE_CRITICAL z={z} coplanar={} tangent={} upper_limit={upper_limit}",
                section.coplanar, section.tangencies
            ));
        }
        let segments = topology.edges.len();
        let open = topology.adjacency.iter().filter(|v| v.len() == 1).count();
        let degree_two = topology.adjacency.iter().filter(|v| v.len() == 2).count();
        let junctions = topology.adjacency.iter().filter(|v| v.len() > 2).count();
        let closed = topology.chains.iter().filter(|v| v.closed).count();
        let other = topology.chains.len() - closed;
        let relevant_obstacles = inputs
            .obstacles
            .iter()
            .filter(|b| probe_section_obstacle(**b, z))
            .count();
        total_closed += closed;
        total_other += other;
        let elapsed = t.elapsed().as_secs_f64();
        topology_s += elapsed;
        trace_line(format_args!(
            "SLICE_CUT level={}/{} z={z} segments={segments} tangent={} coplanar={} degree_two={degree_two} open={open} junctions={junctions} obstacles_in_section={relevant_obstacles}",
            i + 1,
            targets.len(),
            section.tangencies,
            section.coplanar
        ));
        trace_line(format_args!(
            "SLICE_TOPOLOGY level={}/{} z={z} closed_cycles={closed} other_chains={other} reconstruct_s={elapsed:.6}",
            i + 1,
            targets.len()
        ));
        if open == 2 {
            let mut ends = topology
                .adjacency
                .iter()
                .enumerate()
                .filter(|(_, edges)| edges.len() == 1)
                .map(|(id, _)| topology.points[id].map(f64::from_bits));
            if let (Some(a), Some(b)) = (ends.next(), ends.next()) {
                let gap = (a[0] - b[0]).hypot(a[1] - b[1]);
                trace_line(format_args!(
                    "SLICE_GAP z={z} a={a:?} b={b:?} distance_mm={gap:.12}"
                ));
            }
        }
        // El modo nominal protege las caras y tangencias en la proyeccion
        // superior. Solo rechazar topologia abierta/ramificada; no rechazar
        // una tapa valida por el mero hecho de coincidir con una cota Z.
        let radii = if other != 0
            || (!planar_preview && (section.coplanar != 0 || section.tangencies != 0))
        {
            trace_line(format_args!(
                "SLICE_OFFSET_SKIP z={z} other_chains={other} coplanar={} tangent={}",
                section.coplanar, section.tangencies
            ));
            None
        } else {
            let evaluated = (|| -> Result<(), String> {
                let stages = if rough == finish {
                    vec![("both", finish)]
                } else {
                    vec![("rough", rough), ("finish", finish)]
                };
                for (kind, r) in stages {
                    let t = Instant::now();
                    let offset = probe_prepare_offset(&topology, inputs, z, swap, r, tool, cancel)?;
                    let prepare = t.elapsed().as_secs_f64();
                    offset_prepare_s += prepare;
                    let t = Instant::now();
                    let (rows, intervals) =
                        probe_offset_rows(&offset, inputs, swap, pitch, cancel)?;
                    let elapsed = t.elapsed().as_secs_f64();
                    offset_rows_s += elapsed;
                    trace_line(format_args!(
                        "SLICE_OFFSET z={z} kind={kind} radius_mm={r} edges={} strips={} disks={} obstacles={} rows={rows} excluded_intervals={intervals} prepare_s={prepare:.6} rows_s={elapsed:.6}",
                        offset.edges.len(),
                        offset.strips.len(),
                        offset.vertices.len(),
                        offset.boxes.len()
                    ));
                }
                Ok(())
            })();
            match evaluated {
                Ok(()) => {
                    offset_levels += 1;
                    Some([tool, finish, rough])
                }
                Err(error) => {
                    check_cancel(cancel)?;
                    trace_line(format_args!("SLICE_OFFSET_SKIP z={z} error={error}"));
                    None
                }
            }
        };
        let plan = if planar_preview {
            if radii.is_none() {
                return Err(format!(
                    "Plan 2D: seccion Z={z} no apta; no se publica trayectoria"
                ));
            }
            let t = Instant::now();
            let mut stock = inputs.stock;
            stock.max[2] = previous;
            let mut operation = inputs.operation;
            operation.max[2] = previous;
            // El dominio se obtiene antes de planificar: seccion compensada y
            // proyeccion de la geometria superior. El paso Z es nominal;
            // no se certifica el espesor de material de cada movimiento.
            let material = if let Some(cells) = residual_cells {
                for block in local_heights.chunks_mut(4096) {
                    check_cancel(cancel)?;
                    for h in block {
                        *h = h.min(previous);
                    }
                }
                MaterialInput::UpperHeightCells {
                    cells,
                    upper_z: &local_heights,
                }
            } else {
                MaterialInput::Original
            };
            let local = LevelInputs {
                stock,
                operation,
                z_mm: z,
                material,
                ..inputs
            };
            let mut planar = PlanarSection::new(&topology, local, p.passes.axis, tool, cancel)?;
            planar.upper = std::mem::take(&mut upper);
            let mut geometry = LevelGeometry {
                level: Level::new(local, cancel)?,
                solver: None,
                planar: Some(planar),
            };
            let plan = geometry.plan_complemented_level(
                p.passes,
                limits.passes,
                p.material,
                limits.material,
                p.sense,
                limits.planning,
                p.turns,
                limits.turns,
                p.entries,
                limits.entries,
                p.complements,
                limits.complements,
                cancel,
            )?;
            let elapsed = t.elapsed().as_secs_f64();
            planar_s += elapsed;
            planar_levels += 1;
            planar_passes += plan.main.passes.len();
            planar_complements += plan.complementary.len();
            planar_deferred += plan.main.deferred.len() + plan.counts.entry_not_found;
            trace_line(format_args!(
                "PLANAR_LEVEL level={}/{} z={z} selected={} passes={} complements={} deferred={} entry_not_found={} residual_mm2={:.6} contour_cells={} elapsed_s={elapsed:.6}",
                i + 1,
                targets.len(),
                plan.selected_lab_candidate + 1,
                plan.main.passes.len(),
                plan.complementary.len(),
                plan.main.deferred.len(),
                plan.counts.entry_not_found,
                plan.residual.unresolved_estimate_mm2,
                plan.counts.grid_cells
            ));
            if plan.main.deferred.len() != 0 || plan.counts.entry_not_found != 0 {
                return Err(format!(
                    "Plan 2D bloqueado en Z={z}: pasadas pendientes={}, entradas fallidas={}",
                    plan.main.deferred.len(),
                    plan.counts.entry_not_found
                ));
            }
            let unresolved = plan.residual.unresolved_estimate_mm2 > 0.0
                || (p.complements.contour && plan.residual.reserve_band_estimate_mm2 > 0.0);
            if unresolved {
                planar_status = LayerStatus::Incomplete;
            }
            let begin = planar_out.moves.len();
            let t = Instant::now();
            let step = previous - z;
            execute(
                &plan,
                &mut geometry,
                &mut planar_context,
                z,
                step,
                p,
                &mut planar_budget,
                &mut planar_out,
                cancel,
            )?;
            trace_line(format_args!(
                "NOMINAL_LEVEL_OK level={}/{} z={z} step_mm={step} candidate={}",
                i + 1,
                targets.len(),
                plan.selected_lab_candidate + 1
            ));
            // Reutilizar la proyeccion, no duplicarla para el siguiente nivel.
            upper = std::mem::take(
                &mut geometry
                    .planar
                    .as_mut()
                    .ok_or("Falta dominio planar")?
                    .upper,
            );
            push(
                &mut planar_records,
                LayerRecord {
                    quality: LayerQuality::measure(&plan, p.passes.max_step_percent / 100., cancel)?,
                    z_mm: z,
                    step_mm: step,
                    moves: begin..planar_out.moves.len(),
                    main_passes: plan.main.passes.len(),
                    complements: plan.complementary.len(),
                    deferred: plan.main.deferred.len(),
                    pending_xy: plan.main.deferred.first().map(|d| d.start_mm).or_else(|| {
                        (plan.counts.entry_not_found > 0)
                            .then_some(plan.counts.last_failed_start)
                            .flatten()
                    }),
                    entry_not_found: plan.counts.entry_not_found,
                    remaining: plan.remaining,
                    residual: plan.residual,
                },
            )?;
            trace_line(format_args!(
                "PLANAR_XYZ level={}/{} z={z} moves={} total_moves={} elapsed_s={:.6}",
                i + 1,
                targets.len(),
                planar_out.moves.len() - begin,
                planar_out.moves.len(),
                t.elapsed().as_secs_f64()
            ));
            Some(plan)
        } else {
            None
        };
        previous = z;
        let t = Instant::now();
        probe_svg_panel(
            &mut svg,
            &topology,
            inputs,
            i,
            z,
            radii,
            plan.as_ref(),
            cancel,
        )?;
        render_s += t.elapsed().as_secs_f64();
    }
    svg.push_str("</svg>");
    let layered = if planar_preview {
        if let Some(pos) = planar_out.position {
            planar_out.stop();
            planar_out.move_to(
                xyz(xy(pos), p.entries.approach_z_mm),
                MoveKind::Lift,
                p.complements.feed.void_mm_min,
                true,
                cancel,
            )?;
            if let Some(last) = planar_records.last_mut() {
                last.moves.end = planar_out.moves.len();
            }
        }
        check_cancel(cancel)?;
        let residual: f64 = planar_records
            .iter()
            .map(|l| l.residual.unresolved_estimate_mm2)
            .sum();
        trace_line(format_args!(
            "PLANAR_END levels={planar_levels}/{} passes={planar_passes} complements={planar_complements} deferred={planar_deferred} moves={} residual_sum_mm2={residual:.6} status={:?} planning_s={planar_s:.6} total_s={:.6} publication=pending_neutral",
            targets.len(),
            planar_out.moves.len(),
            planar_status,
            started.elapsed().as_secs_f64()
        ));
        Some(LayeredPlan {
            start_mm: planar_out.start,
            moves: planar_out.moves,
            layers: planar_records,
            status: planar_status,
            #[cfg(test)]
            height_cells: [0, 0],
            #[cfg(test)]
            upper_z_mm: Vec::new(),
            raised_transfers: planar_out.raised,
            global_transfers: planar_out.global,
            height_cell_visits: 0,
            transfer_queries: planar_budget.queries,
        })
    } else {
        None
    };
    trace_line(format_args!(
        "SLICE_OFFSET_END levels_ok={offset_levels}/{} prepare_s={offset_prepare_s:.6} rows_s={offset_rows_s:.6} offset_total_s={:.6}",
        targets.len(),
        offset_prepare_s + offset_rows_s
    ));
    trace_line(format_args!(
        "SLICE_END levels={} triangles={triangles} segments={} closed_cycles={total_closed} other_chains={total_other} read_transform_cut_s={cut_s:.6} topology_s={topology_s:.6} svg_s={render_s:.6} total_s={:.6} endpoint_capacity_bytes={reserved_bytes} svg_bytes={}",
        targets.len(),
        endpoint_count / 2,
        started.elapsed().as_secs_f64(),
        svg.len()
    ));
    Ok((svg, layered))
}

#[test]
fn rough_z_slice_probe_critical_caps_and_seam() {
    let c = AtomicBool::new(false);
    // Caja con una costura horizontal triangulada en Z=1, sin cara interna.
    let ring = [[0.0, 0.0], [8.0, 0.0], [8.0, 6.0], [0.0, 6.0]];
    let mut tris = vec![
        [xyz(ring[0], 0.0), xyz(ring[2], 0.0), xyz(ring[1], 0.0)],
        [xyz(ring[0], 0.0), xyz(ring[3], 0.0), xyz(ring[2], 0.0)],
        [xyz(ring[0], 2.0), xyz(ring[1], 2.0), xyz(ring[2], 2.0)],
        [xyz(ring[0], 2.0), xyz(ring[2], 2.0), xyz(ring[3], 2.0)],
    ];
    for (lo, hi) in [(0.0, 1.0), (1.0, 2.0)] {
        for i in 0..4 {
            let a = ring[i];
            let b = ring[(i + 1) % 4];
            tris.push([xyz(a, lo), xyz(b, lo), xyz(b, hi)]);
            tris.push([xyz(a, lo), xyz(b, hi), xyz(a, hi)]);
        }
    }
    for z in [0.0, 0.5, 1.0, 1.5, 2.0] {
        let mut section = ProbeSection::default();
        let mut count = 0;
        for &tri in &tris {
            section.add_triangle(tri, z, &mut count, 1024).unwrap();
        }
        let (topo, upper_limit) = section.topology(true, &c).unwrap();
        assert_eq!(upper_limit, z == 1.0);
        assert_eq!(topo.chains.len(), 1, "Z={z}");
        assert!(topo.chains[0].closed, "Z={z}");
        assert!(topo.adjacency.iter().all(|e| e.len() == 2));
        let area: f64 = topo.chains[0]
            .vertices
            .windows(2)
            .map(|w| {
                xy_cross(
                    topo.points[w[0]].map(f64::from_bits),
                    topo.points[w[1]].map(f64::from_bits),
                )
            })
            .sum();
        assert_eq!(area.abs() * 0.5, 48.0, "Z={z}");
        if z == 0.0 || z == 2.0 {
            assert_eq!(section.coplanar, 2);
            assert_eq!(topo.edges.len(), 4);
        }
    }
}

#[test]
fn rough_z_slice_probe_critical_nested_rings_and_open() {
    let c = AtomicBool::new(false);
    let mut section = ProbeSection::default();
    let mut count = 0;
    // Dos anillos anidados (pared exterior y cavidad) en una costura Z.
    for ring in [
        [[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]],
        [[3.0, 3.0], [7.0, 3.0], [7.0, 7.0], [3.0, 7.0]],
    ] {
        for i in 0..4 {
            let a = ring[i];
            let b = ring[(i + 1) % 4];
            for z in [-1.0, 1.0] {
                section
                    .add_triangle([xyz(a, 0.0), xyz(b, 0.0), xyz(a, z)], 0.0, &mut count, 1024)
                    .unwrap();
            }
        }
    }
    let (topo, upper_limit) = section.topology(true, &c).unwrap();
    assert!(upper_limit);
    assert_eq!(topo.chains.len(), 2);
    assert!(topo.chains.iter().all(|chain| chain.closed));
    assert_eq!(topo.edges.len(), 8);
    // Una seccion genuinamente abierta no se cierra ni se acepta.
    let mut open = ProbeSection::default();
    let mut count = 0;
    open.add_triangle(
        [[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
        0.0,
        &mut count,
        1024,
    )
    .unwrap();
    let (topo, upper_limit) = open.topology(true, &c).unwrap();
    assert!(!upper_limit && topo.chains.iter().any(|chain| !chain.closed));
    let mut below = ProbeSection::default();
    let mut count = 0;
    below
        .add_triangle(
            [[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 0.0, -1.0]],
            0.0,
            &mut count,
            1024,
        )
        .unwrap();
    let (topo, upper_limit) = below.topology(true, &c).unwrap();
    assert!(!upper_limit && topo.chains.iter().any(|chain| !chain.closed));
    // Dos caras de arriba que comparten una arista tangente se anulan
    // topologicamente, pero el segmento queda en la proyeccion superior.
    let mut tangent = ProbeSection::default();
    let mut count = 0;
    for tri in [
        [[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 1.0, 1.0]],
        [[2.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, -1.0, 1.0]],
    ] {
        tangent.add_triangle(tri, 0.0, &mut count, 1024).unwrap();
    }
    let (topo, upper_limit) = tangent.topology(true, &c).unwrap();
    assert!(upper_limit && topo.chains.is_empty());
}

#[test]
fn rough_z_slice_probe_critical_projection_protects_faces_and_contacts() {
    let c = AtomicBool::new(false);
    let cuts = [1.0, 0.0];
    let mut bands = vec![Vec::new(); 2];
    let mut total = 0;
    let mut memory = ProjectionMemory::new(TEST_PROJECTION_BYTES);
    for tri in [
        [[0.0, 0.0, 0.0], [4.0, 0.0, 0.0], [0.0, 4.0, 0.0]],
        [[8.0, 0.0, 0.0], [10.0, 0.0, 0.0], [8.0, 0.0, -1.0]],
        [[14.0, 0.0, 0.0], [14.0, 1.0, -1.0], [15.0, 0.0, -1.0]],
    ] {
        upper_add_triangle(tri, &cuts, &mut bands, &mut total, &mut memory, &c).unwrap();
    }
    let mut upper = UpperProjection::default();
    upper.add_band(&mut bands[0], &mut memory, &c).unwrap();
    assert!(!upper.blocked([1.0, 1.0], [1.0, 1.0], 0.5, &c).unwrap());
    upper.add_band(&mut bands[1], &mut memory, &c).unwrap();
    for p in [[1.0, 1.0], [9.0, 0.0], [14.0, 0.0]] {
        assert!(upper.blocked(p, p, 0.5, &c).unwrap(), "{p:?}");
    }
    assert!(!upper.blocked([6.0, 5.0], [6.0, 5.0], 0.5, &c).unwrap());
}

#[test]
fn rough_z_slice_probe_intersection() {
    let a = [0.0, 0.0, -1.0];
    let b = [2.0, 0.0, 1.0];
    let c = [0.0, 2.0, 1.0];
    let cut = probe_cut([a, b, c], 0.0).unwrap();
    assert_eq!(cut, ProbeCut::Segment([[1.0, 0.0], [0.0, 1.0]]));
    assert_eq!(probe_cut([a, b, c], -1.0).unwrap(), ProbeCut::Tangent);
    assert_eq!(probe_cut([a, b, c], -2.0).unwrap(), ProbeCut::Empty);
    assert_eq!(
        probe_cut([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], 0.0).unwrap(),
        ProbeCut::Coplanar
    );
}

/// Rejilla uniforme sobre el bruto, como MaterialInput::UpperHeightCells.
/// Una columna solo baja si TODA la celda esta dentro de una capsula real.
// Altura nominal de los centros para el limite axial. Los traslados
// siguen usando exclusivamente las cotas conservadoras de celda completa.
struct CutStock {
    removed_mm3: f64,
    centers: Vec<f64>,
    max_depth: f64,
}
struct Heights {
    cut: Option<CutStock>,
    stock: Bounds,
    dims: [usize; 2],
    values: Vec<f64>,
    step: XY,
    scale: f64,
}
impl Heights {
    fn new(
        inputs: LevelInputs<'_>,
        cell: f64,
        cap: usize,
        cancel: &AtomicBool,
    ) -> Result<Self, String> {
        let stock = inputs.stock;
        // Valida tambien alturas, dimensiones y representabilidad de la fuente.
        Material::new(stock, inputs.material, cancel)?;
        if !positive(cell) || cap == 0 {
            return Err("Resolucion de alturas invalida".into());
        }
        let source = match inputs.material {
            MaterialInput::Original => [1, 1],
            MaterialInput::UpperHeightCells { cells, .. } => cells,
        };
        let mut dims = [0; 2];
        for i in 0..2 {
            let n = ((stock.max[i] - stock.min[i]) / source[i] as f64 / cell)
                .ceil()
                .max(1.0);
            if !n.is_finite() || n >= usize::MAX as f64 || n > cap as f64 {
                return Err("Presupuesto de alturas agotado".into());
            }
            dims[i] = source[i]
                .checked_mul(n as usize)
                .ok_or("Dimensiones de alturas fuera de rango")?;
        }
        let n = dims[0]
            .checked_mul(dims[1])
            .ok_or("Dimensiones de alturas fuera de rango")?;
        if n > cap {
            return Err("Presupuesto de alturas agotado".into());
        }
        let step = std::array::from_fn(|i| (stock.max[i] - stock.min[i]) / dims[i] as f64);
        let scale = stock
            .min
            .into_iter()
            .chain(stock.max)
            .map(f64::abs)
            .fold(1.0, f64::max)
            .max(step[0])
            .max(step[1]);
        let mut result = Self {
            cut: None,
            stock,
            dims,
            values: Vec::new(),
            step,
            scale,
        };
        result
            .values
            .try_reserve_exact(n)
            .map_err(|_| "Memoria insuficiente para alturas")?;
        for i in 0..2 {
            if step[i] <= 16.0 * f64::EPSILON * scale || !positive(step[i]) {
                return Err("Celda de altura no representable".into());
            }
        }
        for y in 0..dims[1] {
            for x in 0..dims[0] {
                if result.values.len() % 4096 == 0 {
                    check_cancel(cancel)?;
                }
                let (lo, hi) = result.bounds(x, y);
                let h = match inputs.material {
                    MaterialInput::Original => stock.max[2],
                    MaterialInput::UpperHeightCells { cells, upper_z } => {
                        // Maximo de las celdas fuente que intersectan el rectangulo.
                        // Tambien conserva columnas altas en desalineaciones de redondeo.
                        let old_step: XY = std::array::from_fn(|i| {
                            (stock.max[i] - stock.min[i]) / cells[i] as f64
                        });
                        let edge = |i: usize, k: usize| {
                            if k == cells[i] {
                                stock.max[i]
                            } else {
                                stock.min[i] + old_step[i] * k as f64
                            }
                        };
                        let a: [usize; 2] = std::array::from_fn(|i| {
                            (((lo[i] - stock.min[i]) / old_step[i]).floor() as usize)
                                .saturating_sub(1)
                                .min(cells[i] - 1)
                        });
                        let b: [usize; 2] = std::array::from_fn(|i| {
                            (((hi[i] - stock.min[i]) / old_step[i]).floor() as usize)
                                .saturating_add(1)
                                .min(cells[i] - 1)
                        });
                        let mut h = stock.min[2];
                        for j in a[1]..=b[1] {
                            for k in a[0]..=b[0] {
                                if edge(0, k) < hi[0]
                                    && edge(0, k + 1) > lo[0]
                                    && edge(1, j) < hi[1]
                                    && edge(1, j + 1) > lo[1]
                                {
                                    h = h.max(upper_z[j * cells[0] + k]);
                                }
                            }
                        }
                        h
                    }
                };
                result.values.push(h);
            }
        }
        Ok(result)
    }
    #[cfg(test)]
    fn input(&self) -> MaterialInput<'_> {
        MaterialInput::UpperHeightCells {
            cells: self.dims,
            upper_z: &self.values,
        }
    }
    #[cfg(test)]
    fn copy(&self) -> Result<Self, String> {
        let mut values = Vec::new();
        values
            .try_reserve_exact(self.values.len())
            .map_err(|_| "Memoria insuficiente para alturas de trabajo")?;
        values.extend_from_slice(&self.values);
        Ok(Self {
            cut: None,
            stock: self.stock,
            dims: self.dims,
            values,
            step: self.step,
            scale: self.scale,
        })
    }
    fn bounds(&self, x: usize, y: usize) -> (XY, XY) {
        let edge = |i: usize, k: usize| {
            if k == self.dims[i] {
                self.stock.max[i]
            } else {
                self.stock.min[i] + self.step[i] * k as f64
            }
        };
        ([edge(0, x), edge(1, y)], [edge(0, x + 1), edge(1, y + 1)])
    }
    fn range(&self, a: XY, b: XY, r: f64) -> ([usize; 2], [usize; 2]) {
        (
            std::array::from_fn(|i| {
                (((a[i].min(b[i]) - r - self.stock.min[i]) / self.step[i]).floor() as usize)
                    .saturating_sub(1)
                    .min(self.dims[i] - 1)
            }),
            std::array::from_fn(|i| {
                (((a[i].max(b[i]) + r - self.stock.min[i]) / self.step[i]).floor() as usize)
                    .saturating_add(1)
                    .min(self.dims[i] - 1)
            }),
        )
    }
    fn envelope(&self, x: usize, y: usize) -> Result<(XY, f64), String> {
        let (lo, hi) = self.bounds(x, y);
        cell_envelope(AreaXY {
            x_min: lo[0],
            x_max: hi[0],
            y_min: lo[1],
            y_max: hi[1],
        })
    }
    fn mark(
        &mut self,
        a: XY,
        b: XY,
        r: f64,
        z: f64,
        budget: &mut Budget,
        cancel: &AtomicBool,
    ) -> Result<(), String> {
        let c = Capsule::new(a, b, r, self.scale)?;
        let (lo, hi) = self.range(a, b, r + c.guard);
        for y in lo[1]..=hi[1] {
            for x in lo[0]..=hi[0] {
                budget.cell(cancel)?;
                let k = y * self.dims[0] + x;
                if self.values[k] <= z {
                    continue;
                }
                let (p, half) = self.envelope(x, y)?;
                let dist = c.distance(p)?;
                if let Some(cut) = &mut self.cut
                    && dist <= r
                    && cut.centers[k] > z
                {
                    if cut.centers[k] - z > cut.max_depth + 1e-8 {
                        return Err(format!(
                            "Desbaste Z: material alto en {p:?}, cota {z:.3} supera la profundidad axial"
                        ));
                    }
                    // Cada centro aporta solo el espesor nuevo, sin sumar solapes.
                    cut.removed_mm3 += (cut.centers[k] - z) * self.step[0] * self.step[1];
                    cut.centers[k] = z;
                }
                if dist + half + 2.0 * c.guard <= r {
                    self.values[k] = z;
                }
            }
        }
        Ok(())
    }
    fn clear(
        &self,
        a: XY,
        b: XY,
        r: f64,
        z: f64,
        budget: &mut Budget,
        cancel: &AtomicBool,
    ) -> Result<bool, String> {
        if z >= self.stock.max[2] {
            return Ok(true);
        }
        let c = Capsule::new(a, b, r, self.scale)?;
        let (lo, hi) = self.range(a, b, r + c.guard);
        for y in lo[1]..=hi[1] {
            for x in lo[0]..=hi[0] {
                budget.cell(cancel)?;
                if self.values[y * self.dims[0] + x] <= z {
                    continue;
                }
                let (p, half) = self.envelope(x, y)?;
                if c.distance(p)? <= r + half + c.guard {
                    return Ok(false);
                }
            }
        }
        Ok(true)
    }
}
// Z-grid mantiene alturas conservadoras para certificar traslados locales.
trait StockState {
    fn top(&self) -> f64 {
        f64::INFINITY
    }
    fn scale(&self) -> f64;
    fn clear(
        &self,
        a: XY,
        b: XY,
        r: f64,
        z: f64,
        budget: &mut Budget,
        cancel: &AtomicBool,
    ) -> Result<bool, String>;
    fn mark(
        &mut self,
        a: XY,
        b: XY,
        r: f64,
        z: f64,
        budget: &mut Budget,
        cancel: &AtomicBool,
    ) -> Result<(), String>;
}
struct PlanarExecution {
    scale: f64,
}
impl StockState for PlanarExecution {
    fn scale(&self) -> f64 {
        self.scale
    }
    fn clear(
        &self,
        _a: XY,
        _b: XY,
        _r: f64,
        _z: f64,
        _budget: &mut Budget,
        cancel: &AtomicBool,
    ) -> Result<bool, String> {
        check_cancel(cancel)?;
        Ok(false)
    }
    fn mark(
        &mut self,
        _a: XY,
        _b: XY,
        _r: f64,
        _z: f64,
        _budget: &mut Budget,
        _cancel: &AtomicBool,
    ) -> Result<(), String> {
        Err("Actualizacion de alturas fuera del modo historico".into())
    }
}
impl StockState for Heights {
    fn top(&self) -> f64 {
        self.stock.max[2]
    }
    fn scale(&self) -> f64 {
        self.scale
    }
    fn clear(
        &self,
        a: XY,
        b: XY,
        r: f64,
        z: f64,
        budget: &mut Budget,
        cancel: &AtomicBool,
    ) -> Result<bool, String> {
        Heights::clear(self, a, b, r, z, budget, cancel)
    }
    fn mark(
        &mut self,
        a: XY,
        b: XY,
        r: f64,
        z: f64,
        budget: &mut Budget,
        cancel: &AtomicBool,
    ) -> Result<(), String> {
        Heights::mark(self, a, b, r, z, budget, cancel)
    }
}

struct Budget {
    cells: usize,
    queries: usize,
    limits: LayerLimits,
}
impl Budget {
    fn cell(&mut self, cancel: &AtomicBool) -> Result<(), String> {
        if self.cells >= self.limits.max_height_cell_visits {
            return Err("Presupuesto de celdas multinivel agotado".into());
        }
        self.cells += 1;
        if self.cells % 4096 == 0 {
            check_cancel(cancel)?;
        }
        Ok(())
    }
    fn query(&mut self, cancel: &AtomicBool) -> Result<(), String> {
        check_cancel(cancel)?;
        if self.queries >= self.limits.max_transfer_queries {
            return Err("Presupuesto de traslados multinivel agotado".into());
        }
        self.queries += 1;
        Ok(())
    }
}

/// Geometria a la altura REAL del traslado (no a la Z final del nivel).
/// Envolvente del cilindro nominal ascendente, con subdivisiones acotadas.
fn geometry_clear(
    g: &mut LevelGeometry<'_>,
    a: XY,
    b: XY,
    z: f64,
    resolution: f64,
    budget: &mut Budget,
    cancel: &AtomicBool,
) -> Result<bool, String> {
    let mut pending = Vec::new();
    push(&mut pending, (a, b))?;
    while let Some((a, b)) = pending.pop() {
        budget.query(cancel)?;
        let (p, extra) = segment_envelope(a, b)?;
        let r = g.level.footprint(p, extra)?;
        let i = g.level.inputs;
        let mut clear = Rect::area(i.workspace).contains_disk(p, r)
            && !i
                .obstacles
                .iter()
                .any(|o| o.max[2] >= z && Rect::of(*o).touches(p, r));
        if clear {
            let h = g
                .solver
                .as_mut()
                .ok_or("Falta solver STL para traslado XYZ")?
                .solve(
                    ContactQuery {
                        x_model: p[0],
                        y_model: p[1],
                        cutter: CutterGeometry::Flat {
                            diameter_model: 2.0 * r,
                        },
                        allowance_model: i.allowance_mm,
                    },
                    cancel,
                )
                .map_err(|e| e.to_string())?
                .tip_z_model;
            if h.is_some_and(|h| !h.is_finite()) {
                return Err("Contacto de traslado no finito".into());
            }
            clear = h.is_none_or(|h| h <= z);
        }
        if clear {
            continue;
        }
        let d = (a[0] - b[0]).hypot(a[1] - b[1]);
        if d <= resolution {
            return Ok(false);
        }
        let m = std::array::from_fn(|i| a[i] + (b[i] - a[i]) * 0.5);
        if m == a || m == b {
            return Err("Subdivision de traslado no representable".into());
        }
        push(&mut pending, (m, b))?;
        push(&mut pending, (a, m))?;
    }
    Ok(true)
}
// Un enlace a cota constante no puede retirar material nuevo. Se acepta
// exclusivamente la huella ya cubierta o exterior al bruto nominal.
fn outside_stock(a: XY, b: XY, r: f64, stock: Bounds) -> bool {
    (0..2).any(|i| stock.min[i] - a[i].max(b[i]) >= r || a[i].min(b[i]) - stock.max[i] >= r)
}

// Un nodo solo es una propuesta. Validar siempre en el sentido del recorrido:
// swept_link presupone que el disco inicial ya esta libre.
fn detour(
    moves: &[LayerMove],
    a: XY,
    b: XY,
    z: f64,
    r: f64,
    stock: Bounds,
    extra: f64,
    cancel: &AtomicBool,
    mut clear: impl FnMut(XY, XY) -> Result<bool, String>,
) -> Result<Vec<XY>, String> {
    let len = |p: XY, q: XY| (p[0] - q[0]).hypot(p[1] - q[1]);
    let mut best = len(a, b) + extra;
    let mut nodes = Vec::new();
    let mut add = |p: XY| {
        let cost = len(a, p) + len(p, b);
        if p != a && p != b && cost < best && nodes.len() < 4096 {
            nodes.push((cost, p));
        }
    };
    add([a[0], b[1]]);
    add([b[0], a[1]]);
    for i in 0..2 {
        for edge in [stock.min[i] - r, stock.max[i] + r] {
            for mut p in [a, b] {
                p[i] = edge;
                add(p);
            }
        }
    }
    for m in moves.iter().rev().take(8192) {
        check_cancel(cancel)?;
        if m.kind != MoveKind::Cut {
            continue;
        }
        if m.from_mm[2] != z || m.to_mm[2] != z {
            break;
        }
        let (p, q) = (xy(m.from_mm), xy(m.to_mm));
        add(p);
        add(q);
        for i in 0..2 {
            if p[i] == q[i] {
                let j = 1 - i;
                for t in [
                    a[j],
                    b[j],
                    a[j] - r,
                    a[j] + r,
                    b[j] - r,
                    b[j] + r,
                    (a[j] + b[j]) * 0.5,
                ] {
                    if t > p[j].min(q[j]) && t < p[j].max(q[j]) {
                        let mut v = p;
                        v[j] = t;
                        add(v);
                    }
                }
            }
        }
    }
    nodes.sort_unstable_by(|x, y| {
        x.0.total_cmp(&y.0)
            .then(x.1[0].total_cmp(&y.1[0]))
            .then(x.1[1].total_cmp(&y.1[1]))
    });
    nodes.dedup_by(|x, y| x.1 == y.1);
    let mut route = Vec::new();
    let mut starts = Vec::new();
    let mut ends = Vec::new();
    for &(cost, p) in nodes.iter().take(64) {
        check_cancel(cancel)?;
        if clear(a, p)? {
            if clear(p, b)? {
                best = cost;
                route.push(p);
                break;
            }
            starts.push(p);
        } else {
            ends.push(p);
        }
    }
    let mut pairs = Vec::new();
    for &p in &starts {
        for &q in &ends {
            let cost = len(a, p) + len(p, q) + len(q, b);
            if cost < best {
                pairs.push((cost, p, q));
            }
        }
    }
    pairs.sort_by(|x, y| x.0.total_cmp(&y.0));
    for &(_, p, q) in pairs.iter().take(64) {
        check_cancel(cancel)?;
        if clear(p, q)? && clear(q, b)? {
            return Ok(vec![p, q]);
        }
    }
    Ok(route)
}

fn swept_link(
    moves: &[LayerMove],
    a: XY,
    b: XY,
    z: f64,
    r: f64,
    stock: Bounds,
    scale: f64,
    cancel: &AtomicBool,
) -> Result<bool, String> {
    use super::material::on_saved_segment;
    check_cancel(cancel)?;
    if a == b || outside_stock(a, b, r, stock) {
        return Ok(true);
    }
    let link = Capsule::new(a, b, r, scale)?;
    let mut end_clear = outside_stock(b, b, r, stock);
    let mut sweeps = Vec::new();
    // Revisar las cadenas anteriores de este nivel. Solo se usa corte
    // ejecutado, nunca la entrada siguiente ni el material de una previsión.
    for mv in moves.iter().rev() {
        check_cancel(cancel)?;
        if mv.kind != MoveKind::Cut {
            continue;
        }
        if mv.to_mm[2] != z || mv.from_mm[2] != z {
            break;
        }
        let (p, q) = (xy(mv.from_mm), xy(mv.to_mm));
        if on_saved_segment(b, p, q) {
            end_clear = true;
            if on_saved_segment(a, p, q) {
                return Ok(true);
            }
        }
        if (0..2).any(|i| {
            p[i].min(q[i]) > a[i].max(b[i]) + 2. * r || p[i].max(q[i]) < a[i].min(b[i]) - 2. * r
        }) {
            continue;
        }
        if sweeps.len() >= 4096 || sweeps.try_reserve(1).is_err() {
            return Ok(false);
        }
        sweeps.push(Capsule::new(p, q, r, scale)?);
    }
    if !end_clear || sweeps.is_empty() {
        return Ok(false);
    }
    // Los discos de los extremos estan libres. Falta el rectangulo central
    // completo. Cada subrectangulo debe estar fuera del bruto o totalmente
    // contenido en un barrido. El centro solo no demuestra cobertura.
    let len = (b[0] - a[0]).hypot(b[1] - a[1]);
    if len <= link.guard {
        return Ok(false);
    }
    let u = [(b[0] - a[0]) / len, (b[1] - a[1]) / len];
    let mut stack = vec![(0., len, -r, r, 0u8)];
    let mut left = 250_000usize;
    while let Some((lo, hi, bot, top, depth)) = stack.pop() {
        check_cancel(cancel)?;
        let x = lo + (hi - lo) * 0.5;
        let y = bot + (top - bot) * 0.5;
        let c = [a[0] + x * u[0] - y * u[1], a[1] + x * u[1] + y * u[0]];
        let half = (hi - lo).hypot(top - bot) * 0.5 + 4. * link.guard;
        if outside_stock(c, c, half, stock) {
            continue;
        }
        let mut covered = false;
        for sweep in &sweeps {
            if left == 0 {
                return Ok(false);
            }
            left -= 1;
            if sweep.distance(c)? + half + 2. * sweep.guard <= r {
                covered = true;
                break;
            }
        }
        if covered {
            continue;
        }
        if depth >= 18 {
            return Ok(false);
        }
        if hi - lo > top - bot {
            stack.push((lo, x, bot, top, depth + 1));
            stack.push((x, hi, bot, top, depth + 1));
        } else {
            stack.push((lo, hi, bot, y, depth + 1));
            stack.push((lo, hi, y, top, depth + 1));
        }
    }
    Ok(true)
}

struct Execution {
    level_links: Option<LevelLinks>,
    start: Option<XYZ>,
    position: Option<XYZ>,
    moves: Vec<LayerMove>,
    raised: usize,
    global: usize,
    cap: usize,
}
impl Execution {
    // Solo sobre el plan definitivo. La comparacion de candidatos conserva
    // los costes anteriores para no modificar el orden ni los cortes.
    fn try_level_link(
        &mut self,
        limit: f64,
        e: &EntryPath,
        g: &LevelGeometry<'_>,
        heights: &mut impl StockState,
        z: f64,
        p: LayerParameters,
        budget: &mut Budget,
        cancel: &AtomicBool,
    ) -> Result<bool, String> {
        let Some(old) = self.position else { return Ok(false) };
        let Some(stats) = self.level_links.as_mut() else { return Ok(false) };
        if old[2] != z {
            stats.changes += 1;
            return Ok(false);
        }
        if !matches!(e.kind, EntryKind::Air | EntryKind::Lateral)
            || e.level_start != 1
            || xy(e.points[0]) != xy(e.points[1])
            || e.points[0][2] != p.entries.approach_z_mm
            || !g.level.inputs.obstacles.is_empty()
            || p.void_height_percent <= 0.
        {
            stats.excluded += 1;
            return Ok(false);
        }
        let Some(grid) = g.planar.as_ref().and_then(|v| v.grid.as_ref()) else {
            return Ok(false);
        };
        let a = xy(old);
        let b = xy(e.points[1]);
        let r = g.level.radius;
        let mut via = Vec::new();
        // Solo alturas superiores de celda completa, nunca centros nominales.
        if !heights.clear(a,b,r,z,budget,cancel)?
            && !swept_link(&self.moves,a,b,z,r,g.level.inputs.stock,heights.scale(),cancel)? {
            let stock = g.level.inputs.stock;
            let scale = heights.scale();
            // El ultimo tramo necesita el disco de destino certificado por
            // celdas, por un corte de esta capa o por el exterior del bruto.
            if !outside_stock(b,b,r,stock) && !heights.clear(b,b,r,z,budget,cancel)? {
                let mut known = false;
                for m in self.moves.iter().rev() {
                    check_cancel(cancel)?;
                    if m.kind != MoveKind::Cut {continue;}
                    if m.from_mm[2] != z || m.to_mm[2] != z {break;}
                    if super::material::on_saved_segment(b,xy(m.from_mm),xy(m.to_mm)) {
                        known = true;
                        break;
                    }
                }
                if !known {
                    stats.stock += 1;
                    return Ok(false);
                }
            }
            via = detour(&self.moves, a, b, z, r, stock, limit, cancel, |u,v| {
                Ok((heights.clear(u,v,r,z,budget,cancel)?
                    || swept_link(&self.moves,u,v,z,r,stock,scale,cancel)?)
                    && grid.free_transfer(u,v,r,g.level.inputs.allowance_mm,z,cancel)?)
            })?;
            if via.is_empty() {
                stats.stock += 1;
                return Ok(false);
            }
            stats.indirect += 1;
        } else if !grid.free_transfer(a,b,r,g.level.inputs.allowance_mm,z,cancel)? {
            stats.model += 1;
            return Ok(false);
        }
        if a == b {stats.stationary += 1;}
        match e.kind {
            EntryKind::Air => stats.air += 1,
            _ => stats.lateral += 1,
        }
        self.stop();
        for point in via {
            self.move_to(xyz(point,z),MoveKind::Traverse,p.complements.feed.void_mm_min,true,cancel)?;
        }
        self.move_to(e.points[1],MoveKind::Traverse,p.complements.feed.void_mm_min,true,cancel)?;
        heights.mark(b,b,r,z,budget,cancel)?;
        Ok(true)
    }

    fn stop(&mut self) {
        if let Some(last) = self.moves.last_mut() {
            last.stop_after = true;
        }
    }
    fn move_to(
        &mut self,
        to: XYZ,
        kind: MoveKind,
        feed: f64,
        stop_after: bool,
        cancel: &AtomicBool,
    ) -> Result<(), String> {
        check_cancel(cancel)?;
        if !to.into_iter().all(f64::is_finite) || !positive(feed) {
            return Err("Movimiento multinivel invalido".into());
        }
        let from = self.position.ok_or("Movimiento sin posicion inicial")?;
        if from == to {
            if stop_after {
                self.stop();
            }
            return Ok(());
        }
        if self.moves.len() >= self.cap {
            return Err("Presupuesto de movimientos multinivel agotado".into());
        }
        push(
            &mut self.moves,
            LayerMove {
                from_mm: from,
                to_mm: to,
                kind,
                feed_mm_min: feed,
                stop_after,
            },
        )?;
        self.position = Some(to);
        Ok(())
    }
    fn transfer(
        &mut self,
        e: &EntryPath,
        g: &mut LevelGeometry<'_>,
        heights: &impl StockState,
        z: f64,
        step: f64,
        p: LayerParameters,
        budget: &mut Budget,
        cancel: &AtomicBool,
    ) -> Result<(), String> {
        let first = *e.points.first().ok_or("Entrada sin puntos")?;
        let second = *e.points.get(1).ok_or("Entrada sin descenso")?;
        let safe = p.entries.approach_z_mm;
        let feed = p.complements.feed.void_mm_min;
        if first[2] != safe || xy(first) != xy(second) || second[2] >= safe {
            return Err("Entrada incompatible con traslado XYZ".into());
        }
        let dest = xy(first);
        let resolution = p.entries.boundary_resolution_mm;
        let planar_preview = g.planar.is_some();
        if self.position.is_none() {
            if !planar_preview && !geometry_clear(g, dest, dest, safe, resolution, budget, cancel)?
            {
                return Err("Inicio a Z global no certificado".into());
            }
            self.start = Some(first);
            self.position = Some(first);
            return Ok(());
        }
        let old = self.position.unwrap();
        let source = xy(old);
        let mut local = (z + step * p.void_height_percent / 100.0)
            .max(old[2])
            .max(second[2]);
        let r = g.level.radius;
        // Sin prueba de material libre, las entradas independientes usan el despeje global.
        let grid = g.planar.as_ref().and_then(|v| v.grid.as_ref());
        let use_local = if let Some(grid) = grid {
            // Buscar una cota intermedia certificada antes del despeje global.
            let mut found = false;
            if p.void_height_percent > 0. && g.level.inputs.obstacles.is_empty() {
                let base = local + resolution;

                // Acotar la menor altura comprobada. El despeje global sigue
                // siendo el respaldo si ninguna sonda local supera ambas pruebas.
                let mut low = base;
                let mut high = safe;
                let mut h = base;
                let mut delta = step;
                for _ in 0..14 {
                    if h >= safe {
                        break;
                    }
                    if heights.clear(source, dest, r, h - resolution, budget, cancel)?
                        && grid.free_transfer(
                            source,
                            dest,
                            r,
                            g.level.inputs.allowance_mm,
                            h,
                            cancel,
                        )?
                    {
                        found = true;
                        high = h;
                        local = h;
                    } else {
                        low = h;
                    }
                    if high - low <= resolution.max(0.25) {
                        break;
                    }
                    if found || h + delta >= high {
                        h = low + (high - low) * 0.5;
                    } else {
                        h += delta;
                        delta *= 2.;
                    }
                }
            }
            found
        } else {
            !planar_preview
                && !matches!(e.kind, EntryKind::Ramp | EntryKind::Helix)
                && local > z
                && local < safe
                && heights.clear(source, dest, r, local, budget, cancel)?
                && geometry_clear(g, source, dest, local, resolution, budget, cancel)?
        };
        let h = if use_local {
            self.raised += 1;
            local
        } else {
            // Vista experimental: usar despeje global configurado, sin consulta STL 3D.
            if !planar_preview
                && !geometry_clear(g, source, dest, safe, resolution, budget, cancel)?
            {
                return Err("Traslado a Z global no certificado".into());
            }
            self.global += 1;
            safe
        };
        self.stop();
        // La elevacion vertical conserva XY de un barrido ya confirmado.
        self.move_to(xyz(source, h), MoveKind::Lift, feed, true, cancel)?;
        self.move_to(xyz(dest, h), MoveKind::Traverse, feed, true, cancel)?;
        Ok(())
    }
    fn entry(
        &mut self,
        e: &EntryPath,
        block: &FeedBlock,
        g: &mut LevelGeometry<'_>,
        heights: &mut impl StockState,
        z: f64,
        step: f64,
        p: LayerParameters,
        budget: &mut Budget,
        cancel: &AtomicBool,
    ) -> Result<(), String> {
        let feed = block
            .entry_feed_mm_min
            .ok_or("Entrada sin avance especifico")?;
        if e.level_start == 0
            || e.level_start >= e.points.len()
            || e.points[e.level_start][2] != z
            || e.points[..e.level_start].iter().any(|q| q[2] <= z)
            || e.points[e.level_start..].iter().any(|q| q[2] != z)
            || e.stop_at.iter().any(|&i| i >= e.points.len())
        {
            return Err("Indice de entrada multinivel invalido".into());
        }
        // Cota inferior del tiempo original, expresada en mm al avance de vacío.
        let void = p.complements.feed.void_mm_min;
        let dz = (step * p.void_height_percent / 100.).min(p.entries.approach_z_mm - z);
        let mut descent = dz.min(step + p.entries.boundary_resolution_mm);
        let top = heights.top() + p.entries.boundary_resolution_mm - z;
        if top > 0. {
            descent = descent.min(top);
        }
        let limit = 2. * dz + (void / feed - 1.) * if void >= feed { descent } else { dz };
        if self.try_level_link(limit, e, g, heights, z, p, budget, cancel)? {
            return Ok(());
        }
        self.transfer(e, g, heights, z, step, p, budget, cancel)?;
        // Separar aproximación en aire de la penetración. La bajada final conserva
        // su F de entrada. Nunca atravesar a F de vacío una columna sin verificar.
        if let Some(grid) = g.planar.as_ref().and_then(|v| v.grid.as_ref())
            && g.level.inputs.obstacles.is_empty()
        {
            let dest = xy(e.points[0]);
            let current = self.position.unwrap()[2];
            let end = e.points[1][2];
            for height in [
                end.max(z + step) + p.entries.boundary_resolution_mm,
                heights.top() + p.entries.boundary_resolution_mm,
            ] {
                if height > end
                    && height < current
                    && heights.clear(
                        dest,
                        dest,
                        g.level.radius,
                        height - p.entries.boundary_resolution_mm,
                        budget,
                        cancel,
                    )?
                    && grid.free_transfer(
                        dest,
                        dest,
                        g.level.radius,
                        g.level.inputs.allowance_mm,
                        height,
                        cancel,
                    )?
                {
                    self.move_to(
                        xyz(dest, height),
                        MoveKind::Entry,
                        p.complements.feed.void_mm_min,
                        false,
                        cancel,
                    )?;
                    break;
                }
            }
        }
        for i in 1..=e.level_start {
            self.move_to(
                e.points[i],
                MoveKind::Entry,
                feed,
                e.stop_at.contains(&i),
                cancel,
            )?;
        }
        // Al terminar el descenso solo se confirma el disco en la cota final.
        if g.planar.as_ref().is_none_or(|v| v.uses_grid()) {
            let q = xy(e.points[e.level_start]);
            heights.mark(q, q, g.level.radius, z, budget, cancel)?;
        }
        Ok(())
    }
    fn cut(
        &mut self,
        points: &[(XY, bool)],
        block: &FeedBlock,
        r: f64,
        z: f64,
        sample_mm: f64,
        record_height: bool,
        heights: &mut impl StockState,
        budget: &mut Budget,
        cancel: &AtomicBool,
    ) -> Result<(), String> {
        let (first, stop) = *points.first().ok_or("Bloque XY vacio")?;
        if self.position != Some(xyz(first, z)) {
            return Err("Bloque XY multinivel discontinuo".into());
        }
        if stop {
            self.stop();
        }
        let mut samples = block.samples.iter().peekable();
        for w in points.windows(2) {
            let a = w[0].0;
            let b = w[1].0;
            let c = Capsule::new(a, b, r, heights.scale())?;
            let n = ((a[0] - b[0]).hypot(a[1] - b[1]) / sample_mm)
                .ceil()
                .max(1.0);
            if !n.is_finite() || n > samples.len() as f64 {
                return Err("Muestras de avance insuficientes".into());
            }
            let n = n as usize;
            let mut cursor = a;
            for j in 1..=n {
                let sample = samples.next().ok_or("Muestras de avance insuficientes")?;
                let t = j as f64 / n as f64;
                let q = if j == n {
                    b
                } else {
                    [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]
                };
                let [from, to] = sample.points_mm;
                if from != cursor || to != q || from == to || c.distance(q)? > c.guard * 0.25 {
                    return Err("Muestra de avance discontinua o fuera de su recta".into());
                }
                // Una sola recta por tramo de avance constante. Nunca unir
                // esquinas, paradas o bloques, ni omitir la validación de muestras.
                if j == n
                    || samples
                        .peek()
                        .is_none_or(|next| next.feed_mm_min != sample.feed_mm_min)
                {
                    self.move_to(
                        xyz(to, z),
                        MoveKind::Cut,
                        sample.feed_mm_min,
                        j == n && w[1].1,
                        cancel,
                    )?;
                }
                cursor = to;
            }
            // Certificado de la recta original completa; los puntos de avance
            // son subdivisiones de esta recta, no cambian su geometria.
            if record_height {
                heights.mark(a, b, r, z, budget, cancel)?;
            }
        }
        if samples.next().is_some() {
            return Err("Muestras de avance sobrantes".into());
        }
        Ok(())
    }
}
fn append_points(path: &mut Vec<(XY, bool)>, points: &[XY], stops: &[usize]) -> Result<(), String> {
    let first = *points.first().ok_or("Tramo XY vacio")?;
    if path.last().is_some_and(|q| q.0 != first) || stops.iter().any(|&i| i >= points.len()) {
        return Err("Tramo XY discontinuo o parada invalida".into());
    }
    for (i, &q) in points.iter().enumerate() {
        let stop = stops.contains(&i);
        if let Some(last) = path.last_mut()
            && last.0 == q
        {
            last.1 |= stop;
        } else {
            push(path, (q, stop))?;
        }
    }
    Ok(())
}
fn entry_points(path: &mut Vec<(XY, bool)>, e: &EntryPath) -> Result<(), String> {
    let points = e.points.get(e.level_start..).ok_or("Entrada XY invalida")?;
    if points.is_empty() {
        return Err("Entrada XY vacia".into());
    }
    for (i, &p) in points.iter().enumerate() {
        let q = xy(p);
        let stop = e.stop_at.contains(&(i + e.level_start));
        if let Some(last) = path.last_mut()
            && last.0 == q
        {
            last.1 |= stop;
        } else {
            push(path, (q, stop))?;
        }
    }
    Ok(())
}
fn execute(
    plan: &ComplementedLevel,
    g: &mut LevelGeometry<'_>,
    heights: &mut impl StockState,
    z: f64,
    step: f64,
    p: LayerParameters,
    budget: &mut Budget,
    out: &mut Execution,
    cancel: &AtomicBool,
) -> Result<(), String> {
    if plan.feed.blocks.len() != plan.main.passes.len() + plan.complementary.len() {
        return Err("Bloques de avance multinivel incoherentes".into());
    }
    let r = g.level.radius;
    let mut blocks = plan.feed.blocks.iter();
    for pass in &plan.main.passes {
        check_cancel(cancel)?;
        let block = blocks.next().ok_or("Falta bloque principal")?;
        let mut points = Vec::new();
        match (&pass.entry, &pass.link_from_previous) {
            (Some(e), None) => {
                out.entry(e, block, g, heights, z, step, p, budget, cancel)?;
                entry_points(&mut points, e)?;
            }
            (None, Some(l)) if block.entry_feed_mm_min.is_none() => {
                let stops: &[usize] = if l.stop_at_ends { &[0, 1] } else { &[] };
                append_points(&mut points, &l.points, stops)?;
            }
            _ => return Err("Acceso principal multinivel incoherente".into()),
        }
        append_points(&mut points, &pass.points, &[])?;
        out.cut(
            &points,
            block,
            r,
            z,
            p.material.load_sample_mm,
            g.planar.as_ref().is_none_or(|v| v.uses_grid()),
            heights,
            budget,
            cancel,
        )?;
    }
    for pass in &plan.complementary {
        check_cancel(cancel)?;
        let block = blocks.next().ok_or("Falta bloque complementario")?;
        let mut points = Vec::new();
        match &pass.access {
            ComplementAccess::Entry(e) => {
                out.entry(e, block, g, heights, z, step, p, budget, cancel)?;
                entry_points(&mut points, e)?;
            }
            ComplementAccess::Link { link, .. } if block.entry_feed_mm_min.is_none() => {
                append_points(&mut points, &link.points, &[])?
            }
            ComplementAccess::StoppedLink { points: link, .. }
                if block.entry_feed_mm_min.is_none() =>
            {
                append_points(&mut points, link, &[0, 1])?
            }
            _ => return Err("Acceso complementario multinivel incoherente".into()),
        }
        append_points(&mut points, &pass.points, &pass.stop_at)?;
        out.cut(
            &points,
            block,
            r,
            z,
            p.material.load_sample_mm,
            g.planar.as_ref().is_none_or(|v| v.uses_grid()),
            heights,
            budget,
            cancel,
        )?;
    }
    Ok(())
}

/// Referencia continua conservada exclusivamente para regresiones del solver
/// anterior y de alturas nominales; no es una ruta de produccion.
#[cfg(test)]
pub fn plan_layered(
    path: &Path,
    affine: GeometryAffine,
    inputs: LevelInputs<'_>,
    engine: ContactEngineLimits,
    p: LayerParameters,
    limits: LayerLimits,
    cancel: &AtomicBool,
) -> Result<LayeredPlan, String> {
    check_cancel(cancel)?;
    if !valid_bounds(inputs.stock)
        || !valid_bounds(inputs.operation)
        || !positive(p.entries.max_axial_mm)
        || !positive(p.entries.boundary_resolution_mm)
        || !p.void_height_percent.is_finite()
        || !(0.0..=200.0).contains(&p.void_height_percent)
        || !p.entries.approach_z_mm.is_finite()
        || p.entries.approach_z_mm <= inputs.stock.max[2]
        || inputs
            .obstacles
            .iter()
            .any(|b| b.max[2] >= p.entries.approach_z_mm)
        || !positive(p.complements.feed.void_mm_min)
        || limits.max_moves == 0
        || limits.max_height_cell_visits == 0
        || limits.max_transfer_queries == 0
    {
        return Err("Parametros o despeje global multinivel invalidos".into());
    }
    let floor = inputs.operation.min[2].max(inputs.stock.min[2]);
    let ceiling = inputs.operation.max[2].min(inputs.stock.max[2]);
    if floor >= ceiling {
        return Err("Area Z sin interseccion con bruto".into());
    }
    let trace = TracePhase::start("height_grid_and_levels", None, None);
    let mut heights = Heights::new(
        inputs,
        p.material.cell_mm,
        limits.material.max_cells,
        cancel,
    )?;
    let top = heights
        .values
        .iter()
        .copied()
        .fold(floor, f64::max)
        .min(ceiling);
    let targets = levels(
        top,
        floor,
        p.entries.max_axial_mm,
        limits.max_levels,
        cancel,
    )?;
    trace_line(format_args!(
        "DOMAIN stock_min={:?} stock_max={:?} operation_min={:?} operation_max={:?} cells={:?} levels={} top={} floor={} axial_mm={} clearance_z={}",
        inputs.stock.min,
        inputs.stock.max,
        inputs.operation.min,
        inputs.operation.max,
        heights.dims,
        targets.len(),
        top,
        floor,
        p.entries.max_axial_mm,
        p.entries.approach_z_mm
    ));
    trace.finish();
    let trace = TracePhase::start("stl_index", None, None);
    let LevelGeometry { mut solver, .. } = LevelGeometry::from_stl(
        path,
        affine,
        LevelInputs {
            z_mm: targets.first().copied().unwrap_or(floor),
            ..inputs
        },
        engine,
        cancel,
    )?;
    trace.finish();
    let mut budget = Budget {
        cells: 0,
        queries: 0,
        limits,
    };
    let mut out = Execution {
        level_links: None,
        start: None,
        position: None,
        moves: Vec::new(),
        raised: 0,
        global: 0,
        cap: limits.max_moves,
    };
    let mut records = Vec::new();
    let mut status = LayerStatus::ReachedFloor;
    let mut previous = top;
    // Evitar refinamiento espurio por redondeo cuando la rejilla de alturas
    // ya satisface la resolucion solicitada (solo diferencia de ULP).
    let material = MaterialParameters {
        cell_mm: p.material.cell_mm.max(heights.step[0]).max(heights.step[1]),
        ..p.material
    };
    let total_levels = targets.len();
    for (index, z) in targets.into_iter().enumerate() {
        check_cancel(cancel)?;
        let step = previous - z;
        trace_line(format_args!(
            "LEVEL_BEGIN level={}/{} z={z} step_mm={step}",
            index + 1,
            total_levels
        ));
        let level_trace = TracePhase::start("level_total", Some(z), None);
        let trace = TracePhase::start("level_prepare", Some(z), None);
        let mut next = heights.copy()?;
        // El solver STL se conserva; el material inicial de cada nivel es el
        // ultimo estado confirmado, no una copia del bruto original.
        let source = if index == 0 {
            inputs.material
        } else {
            heights.input()
        };
        let mut g = LevelGeometry {
            level: Level::new(
                LevelInputs {
                    z_mm: z,
                    material: source,
                    ..inputs
                },
                cancel,
            )?,
            solver,
            planar: None,
        };
        trace.finish();
        let trace = TracePhase::start("level_plan", Some(z), None);
        let plan = g.plan_complemented_level(
            p.passes,
            limits.passes,
            material,
            limits.material,
            p.sense,
            limits.planning,
            p.turns,
            limits.turns,
            p.entries,
            limits.entries,
            p.complements,
            limits.complements,
            cancel,
        )?;
        trace.finish();
        let trace = TracePhase::start("execute_height_updates", Some(z), None);
        let begin = out.moves.len();
        execute(
            &plan,
            &mut g,
            &mut next,
            z,
            step,
            p,
            &mut budget,
            &mut out,
            cancel,
        )?;
        trace.finish();
        let deferred = plan.main.deferred.len();
        let entry_not_found = plan.counts.entry_not_found;
        let unresolved = plan.residual.unresolved_estimate_mm2 > 0.0
            || (p.complements.contour && plan.residual.reserve_band_estimate_mm2 > 0.0);
        let blocked = deferred != 0
            || entry_not_found != 0
            || (unresolved && plan.main.passes.is_empty() && plan.complementary.is_empty());
        let deferred_entry = plan
            .main
            .deferred
            .iter()
            .filter(|d| d.reason == super::entries::DeferredReason::EntryNotFound)
            .count();
        trace_line(format_args!(
            "LEVEL_END level={}/{} z={z} candidate={} blocked={blocked} unresolved={unresolved} passes={} complements={} deferred={} deferred_entry={} deferred_uncertified={} complement_entry_not_found={}",
            index + 1,
            total_levels,
            plan.selected_lab_candidate + 1,
            plan.main.passes.len(),
            plan.complementary.len(),
            deferred,
            deferred_entry,
            deferred - deferred_entry,
            entry_not_found
        ));
        trace_line(format_args!(
            "LEVEL_RESIDUAL level={}/{} z={z} residual_mm2={} reserve_mm2={} protected_mm2={} mounting_blocked_mm2={} outside_mm2={} residual_samples={}",
            index + 1,
            total_levels,
            plan.residual.unresolved_estimate_mm2,
            plan.residual.reserve_band_estimate_mm2,
            plan.residual.protected_estimate_mm2,
            plan.residual.blocked_estimate_mm2,
            plan.residual.outside_operation_estimate_mm2,
            plan.residual.samples
        ));
        trace_line(format_args!(
            "LEVEL_WORK level={}/{} z={z} moves={} height_cell_visits_total={} transfer_queries_total={}",
            index + 1,
            total_levels,
            out.moves.len() - begin,
            budget.cells,
            budget.queries
        ));
        push(
            &mut records,
            LayerRecord {
                quality: LayerQuality::measure(&plan, p.passes.max_step_percent / 100., cancel)?,
                z_mm: z,
                step_mm: step,
                moves: begin..out.moves.len(),
                main_passes: plan.main.passes.len(),
                complements: plan.complementary.len(),
                pending_xy: None,
                deferred,
                entry_not_found,
                remaining: plan.remaining,
                residual: plan.residual,
            },
        )?;
        solver = g.solver;
        heights = next;
        previous = z;
        level_trace.finish();
        if blocked {
            status = LayerStatus::Blocked { z_mm: z };
            break;
        }
        if unresolved {
            status = LayerStatus::Incomplete;
        }
    }
    if let Some(pos) = out.position {
        out.stop();
        out.move_to(
            xyz(xy(pos), p.entries.approach_z_mm),
            MoveKind::Lift,
            p.complements.feed.void_mm_min,
            true,
            cancel,
        )?;
        if let Some(last) = records.last_mut() {
            last.moves.end = out.moves.len();
        }
    }
    check_cancel(cancel)?;
    trace_line(format_args!(
        "RESULT status={status:?} levels={} moves={} height_cell_visits={} transfer_queries={}",
        records.len(),
        out.moves.len(),
        budget.cells,
        budget.queries
    ));
    Ok(LayeredPlan {
        start_mm: out.start,
        moves: out.moves,
        layers: records,
        status,
        height_cells: heights.dims,
        upper_z_mm: heights.values,
        raised_transfers: out.raised,
        global_transfers: out.global,
        height_cell_visits: budget.cells,
        transfer_queries: budget.queries,
    })
}

#[cfg(test)]
mod tests {
    use super::super::{contours::FeedParameters, entries::EntryFallback, passes::PassAxis};
    use super::*;
    #[test]
    fn rough_z_detour_checks_every_leg_in_order() {
        let stock = inputs(MaterialInput::Original).stock;
        let c = AtomicBool::new(false);
        let (a,b,u,v) = ([2.,2.],[6.,5.],[6.,2.],[2.,5.]);
        let run = |edges: &[(XY,XY)], limit| {
            detour(&[],a,b,-1.,1.,stock,limit,&c,|p,q| Ok(edges.contains(&(p,q))))
        };
        assert_eq!(run(&[(a,u),(u,b)],3.).unwrap(),vec![u]);
        assert!(run(&[(a,u),(u,b)],2.).unwrap().is_empty());
        assert_eq!(run(&[(a,u),(u,v),(v,b)],12.).unwrap(),vec![u,v]);
        assert!(run(&[(a,u),(v,b)],12.).unwrap().is_empty());
        assert!(run(&[(a,u),(u,v)],12.).unwrap().is_empty());
        c.store(true, std::sync::atomic::Ordering::Relaxed);
        assert!(run(&[(a,u),(u,b)],3.).is_err());
    }

    #[test]
    fn rough_z_level_link_exact_geometry_and_cancellation() {
        let stock = inputs(MaterialInput::Original).stock;
        let c = AtomicBool::new(false);
        let link = |a, b, m: &[LayerMove]| swept_link(m, a, b, -1., 1., stock, 10., &c).unwrap();
        assert!(link([-1., 0.], [-1., 5.], &[]));
        assert!(!link([-1., 0.], [-0.999, 5.], &[]));
        assert!(link([3., 2.], [3., 2.], &[]));
        let cut = LayerMove {
            from_mm: [1., 2., -1.],
            to_mm: [6., 2., -1.],
            kind: MoveKind::Cut,
            feed_mm_min: 100.,
            stop_after: false,
        };
        assert!(link([6., 2.], [3., 2.], &[cut]));
        assert!(!link([6., 2.], [3., 2.001], &[cut]));
        assert!(!link(
            [6., 2.],
            [3., 2.],
            &[LayerMove {
                kind: MoveKind::Traverse,
                ..cut
            }]
        ));
        assert!(!link(
            [6., 2.],
            [3., 2.],
            &[LayerMove {
                from_mm: [1., 2., 0.],
                to_mm: [6., 2., 0.],
                ..cut
            }]
        ));
        assert!(
            swept_link(
                &[],
                [0., 0.],
                [0., 0.],
                -1.,
                1.,
                stock,
                10.,
                &AtomicBool::new(true)
            )
            .is_err()
        );
    }
    #[test]
    fn rough_z_level_link_requires_whole_strip_not_just_endpoints() {
        let stock = inputs(MaterialInput::Original).stock;
        let c = AtomicBool::new(false);
        let row = |y| LayerMove {
            from_mm: [1., y, -1.],
            to_mm: [7., y, -1.],
            kind: MoveKind::Cut,
            feed_mm_min: 100.,
            stop_after: false,
        };
        let mut m = vec![row(2.), row(4.5)];
        let covered =
            |m: &[LayerMove]| swept_link(m, [4., 4.5], [4., 2.], -1., 1., stock, 10., &c).unwrap();
        assert!(!covered(&m));
        m.push(row(3.));
        assert!(covered(&m));
    }
    fn parameters() -> LayerParameters {
        LayerParameters {
            passes: PassParameters {
                axis: PassAxis::X,
                max_step_percent: 40.0,
                boundary_resolution_mm: 0.05,
            },
            material: MaterialParameters {
                cell_mm: 0.25,
                load_sample_mm: 0.5,
                boundary_resolution_mm: 0.01,
            },
            sense: PassSense::Bidirectional,
            turns: TurnParameters {
                min_radius_mm: 0.25,
                chord_error_mm: 0.01,
                max_link_length_mm: 15.0,
            },
            entries: EntryParameters {
                prefer_lateral: true,
                max_lateral_mm: 5.0,
                fallback: EntryFallback::Vertical,
                approach_z_mm: 5.0,
                max_axial_mm: 1.0,
                boundary_resolution_mm: 0.01,
            },
            complements: ComplementParameters {
                contour: false,
                contour_cell_mm: 0.5,
                recovery_step_percent: 20.0,
                feed: FeedParameters::default(),
            },
            void_height_percent: 100.0,
        }
    }
    fn limits() -> LayerLimits {
        LayerLimits {
            passes: PassLimits {
                max_rows: 100,
                max_queries: 100_000,
                max_edges: 10_000,
            },
            material: MaterialLimits {
                max_cells: 20_000,
                max_cell_visits: 2_000_000,
                max_samples: 10_000,
                max_geometry_queries: 200_000,
                max_saved_segments: 20_000,
            },
            planning: PlanningLimits {
                max_intervals: 2000,
                max_previews: 10_000,
            },
            turns: TurnLimits {
                max_points_per_link: 1000,
                max_geometry_queries: 200_000,
                max_previews: 10_000,
            },
            entries: EntryLimits {
                max_points_per_entry: 2000,
                max_geometry_queries: 200_000,
                max_candidates: 20_000,
            },
            complements: ComplementLimits {
                max_contour_layers: 10,
                max_grid_cells: 20_000,
                max_paths: 2000,
                max_points_per_path: 2000,
                max_previews: 10_000,
                max_residual_samples: 20_000,
                max_feed_samples: 100_000,
            },
            max_levels: 10,
            max_moves: 100_000,
            max_height_cell_visits: 5_000_000,
            max_transfer_queries: 100_000,
        }
    }
    fn inputs(material: MaterialInput<'_>) -> LevelInputs<'_> {
        let stock = Bounds {
            min: [0.0, 0.0, -2.0],
            max: [8.0, 6.0, 0.0],
        };
        LevelInputs {
            stock,
            operation: stock,
            workspace: AreaXY {
                x_min: -5.0,
                x_max: 13.0,
                y_min: -5.0,
                y_max: 11.0,
            },
            obstacles: &[],
            cutter: CutterGeometry::Flat {
                diameter_model: 2.0,
            },
            allowance_mm: 0.0,
            radial_reserve_mm: 0.0,
            z_mm: -1.0,
            material,
        }
    }
    #[test]
    fn rough_z_multilevel_levels_and_limits() {
        let c = AtomicBool::new(false);
        assert_eq!(
            levels(0.0, -2.5, 1.0, 3, &c).unwrap(),
            vec![-1.0, -2.0, -2.5]
        );
        assert!(levels(0.0, -2.5, 1.0, 2, &c).is_err());
        let mut prev = 0.1;
        let zs = levels(prev, -1.0, 0.3, 10, &c).unwrap();
        for z in zs {
            assert!(prev - z <= 0.3 && z < prev);
            prev = z;
        }
        assert_eq!(prev, -1.0);
        assert!(levels(0.0, -1.0, 0.0, 10, &c).is_err());
    }
    #[test]
    fn rough_z_multilevel_heights_require_whole_cells() {
        let c = AtomicBool::new(false);
        let mut h = Heights::new(inputs(MaterialInput::Original), 0.25, 20_000, &c).unwrap();
        let mut budget = Budget {
            cells: 0,
            queries: 0,
            limits: limits(),
        };
        h.mark([1.0, 3.0], [7.0, 3.0], 1.0, -1.0, &mut budget, &c)
            .unwrap();
        assert_eq!(h.values[12 * h.dims[0] + 16], -1.0);
        assert_eq!(h.values[15 * h.dims[0] + 16], 0.0); // Centro dentro, esquina en frontera.
        assert_eq!(h.values[0], 0.0);
        assert!(
            h.clear([3.0, 3.0], [5.0, 3.0], 0.5, -1.0, &mut budget, &c)
                .unwrap()
        );
        assert!(
            !h.clear([3.0, 5.0], [5.0, 5.0], 0.5, -1.0, &mut budget, &c)
                .unwrap()
        );
        let irregular = Heights::new(
            inputs(MaterialInput::UpperHeightCells {
                cells: [2, 1],
                upper_z: &[0.0, -1.0],
            }),
            0.25,
            20_000,
            &c,
        )
        .unwrap();
        assert_eq!(irregular.values[0], 0.0);
        assert_eq!(*irregular.values.last().unwrap(), -1.0);
        let next = Level::new(
            LevelInputs {
                cutter: CutterGeometry::Flat {
                    diameter_model: 1.0,
                },
                z_mm: -2.0,
                material: h.input(),
                ..inputs(MaterialInput::Original)
            },
            &c,
        )
        .unwrap();
        assert!(next.axial_clear_region([4.0, 3.0], 0.0, -1.0, &c).unwrap());
        assert!(!next.axial_clear_region([4.0, 5.0], 0.0, -1.0, &c).unwrap());
        assert!(budget.cells > 0);
    }
    // Tres escenarios acotados, sin reutilizar las consultas del planificador
    // en la auditoria de movimientos. Solo el acceso STL real exige Windows.
    #[cfg(windows)]
    mod functional {
        use super::*;
        use std::{io::Write, path::PathBuf};

        type Box3 = [[f32; 3]; 2];
        const BASE: Box3 = [[0.0, 0.0, -4.0], [8.0, 6.0, -3.0]];

        struct Temp(PathBuf);
        impl Drop for Temp {
            fn drop(&mut self) {
                let _ = std::fs::remove_file(&self.0);
            }
        }
        #[test]
        fn rough_z_grid_keeps_uncut_stock_and_skips_only_protected_layers() {
            use cam_libre_visor::cam_geometry::zgrid::GridSource;
            use std::sync::Arc;
            let file = stl(&[[[0., 0., -4.], [8., 6., -1.5]]]);
            let c = AtomicBool::new(false);
            let source =
                Arc::new(GridSource::open(&file.0, 0.125, 32 * 1024 * 1024, None, &c).unwrap());
            let input = inputs(MaterialInput::Original);
            let mut domain = grid_plan::GridDomain::new(source.clone(), -1., 100000, 1000).unwrap();
            assert!(!domain.covered(input.stock, &c).unwrap());
            let deep = grid_plan::GridDomain::new(source.clone(), -2., 100000, 1000).unwrap();
            assert!(deep.covered(input.stock, &c).unwrap());
            let mut wider = input.stock;
            wider.max[0] += 1.;
            assert!(!deep.covered(wider, &c).unwrap());
            let mut h = Heights::new(input, 0.25, 20000, &c).unwrap();
            h.cut = Some(CutStock {
                removed_mm3: 0.,
                centers: h.values.clone(),
                max_depth: 1.,
            });
            let mut budget = Budget {
                cells: 0,
                queries: 0,
                limits: limits(),
            };
            h.mark([1., 2.], [7., 2.], 1., -1., &mut budget, &c)
                .unwrap();
            let volume = h.cut.as_ref().unwrap().removed_mm3;
            assert!(volume > 0.);
            h.mark([1., 2.], [7., 2.], 1., -1., &mut budget, &c).unwrap();
            assert_eq!(h.cut.as_ref().unwrap().removed_mm3, volume);
            domain.index_high(&h, -1., &c).unwrap();
            assert!(!domain.high_stock([2., 2.], [6., 2.], 0.8, &c).unwrap());
            assert!(domain.high_stock([2., 2.], [6., 4.], 0.8, &c).unwrap());
            assert!(
                h.mark([4., 4.], [5., 4.], 1., -2., &mut budget, &c)
                    .is_err()
            );
            for axis in 0..2 {
                let mut out = Vec::new();
                domain
                    .append_intervals(
                        axis,
                        4.,
                        0.,
                        6.,
                        0.8,
                        &mut out,
                        &mut Vec::new(),
                        &mut 0,
                        100000,
                        &c,
                    )
                    .unwrap();
                assert!(out.iter().any(|q| q[0] <= 4. && q[1] >= 4.));
            }
            let mut p = parameters();
            p.complements.contour = true;
            let result = plan_grid(&source, input, p, limits(), 1000, &|_,_,_| {}, &mut None, &c).unwrap();
            assert_eq!(result.layers.len(), 2);
            assert!(result.layers[0].main_passes > 0);
            assert_eq!(result.layers[1].main_passes, 0);
            assert_eq!(result.layers[1].complements, 0);
            assert!(result.layers[1].residual.protected_estimate_mm2 > 47.99);
            assert!(result.moves.iter().all(|m| m.to_mm[2] >= -1.));
            assert!(result.upper_z_mm.iter().any(|&v| v == -1.));
            assert!(domain.covered(input.stock, &AtomicBool::new(true)).is_err());
        }
        fn stl(boxes: &[Box3]) -> Temp {
            let tmp = Temp(std::env::temp_dir().join(format!(
                "lagucam-layered-functional-{}.stl",
                uuid::Uuid::new_v4()
            )));
            let mut f = std::fs::File::create(&tmp.0).unwrap();
            f.write_all(&[0_u8; 80]).unwrap();
            f.write_all(&(12 * boxes.len() as u32).to_le_bytes())
                .unwrap();
            for &[a, b] in boxes {
                let vertices = [
                    [a[0], a[1], a[2]],
                    [b[0], a[1], a[2]],
                    [b[0], b[1], a[2]],
                    [a[0], b[1], a[2]],
                    [a[0], a[1], b[2]],
                    [b[0], a[1], b[2]],
                    [b[0], b[1], b[2]],
                    [a[0], b[1], b[2]],
                ];
                for face in [
                    [0, 2, 1],
                    [0, 3, 2],
                    [4, 5, 6],
                    [4, 6, 7],
                    [0, 1, 5],
                    [0, 5, 4],
                    [1, 2, 6],
                    [1, 6, 5],
                    [2, 3, 7],
                    [2, 7, 6],
                    [3, 0, 4],
                    [3, 4, 7],
                ] {
                    f.write_all(&[0_u8; 12]).unwrap();
                    for i in face {
                        for v in vertices[i] {
                            f.write_all(&v.to_le_bytes()).unwrap();
                        }
                    }
                    f.write_all(&[0_u8; 2]).unwrap();
                }
            }
            tmp
        }
        // Auditoria geometrica independiente: distancia punto-segmento
        // por proyeccion escalar, sin Capsule ni consultas ContactSolver.
        fn distance(p: XY, a: XY, b: XY) -> f64 {
            let d = [b[0] - a[0], b[1] - a[1]];
            let l2 = d[0] * d[0] + d[1] * d[1];
            let t = if l2 == 0.0 {
                0.0
            } else {
                (((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / l2).clamp(0.0, 1.0)
            };
            (p[0] - a[0] - d[0] * t).hypot(p[1] - a[1] - d[1] * t)
        }
        fn audit(r: &LayeredPlan, boxes: &[Box3], initial: impl Fn(XY) -> f64) {
            const EPS: f64 = 1e-7;
            let [nx, ny] = r.height_cells;
            assert!(nx > 0 && ny > 0);
            assert_eq!(r.upper_z_mm.len(), nx * ny);
            let points: Vec<XY> = (0..ny)
                .flat_map(|y| {
                    (0..nx).map(move |x| {
                        [
                            8.0 * (x as f64 + 0.5) / nx as f64,
                            6.0 * (y as f64 + 0.5) / ny as f64,
                        ]
                    })
                })
                .collect();
            let mut height: Vec<f64> = points.iter().map(|&q| initial(q)).collect();
            let mut previous = 0.0;
            let mut begin = 0;
            for layer in &r.layers {
                assert_eq!(layer.moves.start, begin);
                assert!(layer.moves.end <= r.moves.len());
                assert!(layer.z_mm < previous && previous - layer.z_mm <= 1.0 + EPS);
                assert!((layer.step_mm - (previous - layer.z_mm)).abs() <= EPS);
                let prior = height.clone();
                for m in &r.moves[layer.moves.clone()] {
                    let a = xy(m.from_mm);
                    let b = xy(m.to_mm);
                    let low = m.from_mm[2].min(m.to_mm[2]);
                    assert!(m.from_mm.into_iter().chain(m.to_mm).all(f64::is_finite));
                    assert!(positive(m.feed_mm_min));
                    assert!(low >= layer.z_mm - EPS);
                    match m.kind {
                        MoveKind::Cut => {
                            assert!(m.from_mm[2] == layer.z_mm && m.to_mm[2] == layer.z_mm)
                        }
                        MoveKind::Entry => assert!(m.to_mm[2] <= m.from_mm[2]),
                        MoveKind::Lift => assert!(a == b && m.to_mm[2] >= m.from_mm[2]),
                        MoveKind::Traverse => assert_eq!(m.from_mm[2], m.to_mm[2]),
                    }
                    // Muestreo 3D del cilindro nominal frente a cajas analiticas.
                    let len = (b[0] - a[0])
                        .hypot(b[1] - a[1])
                        .hypot(m.to_mm[2] - m.from_mm[2]);
                    let n = (len / 0.05).ceil().max(1.0) as usize;
                    for j in 0..=n {
                        let t = j as f64 / n as f64;
                        let q: XYZ =
                            std::array::from_fn(|i| m.from_mm[i] + (m.to_mm[i] - m.from_mm[i]) * t);
                        for &[lo, hi] in boxes {
                            let d = [0, 1].map(|i| {
                                (f64::from(lo[i]) - q[i])
                                    .max(q[i] - f64::from(hi[i]))
                                    .max(0.0)
                            });
                            assert!(
                                q[2] >= f64::from(hi[2]) - EPS || d[0].hypot(d[1]) >= 1.0 - EPS,
                                "Interferencia muestreada: Z={} punto={q:?}",
                                layer.z_mm
                            );
                        }
                    }
                    for (k, &q) in points.iter().enumerate() {
                        if distance(q, a, b) >= 1.0 - EPS {
                            continue;
                        }
                        match m.kind {
                            MoveKind::Cut | MoveKind::Entry => {
                                assert!(
                                    prior[k] <= layer.z_mm + 1.0 + EPS || prior[k] <= low + EPS,
                                    "Exceso axial muestreado: Z={} XY={q:?} material={}",
                                    layer.z_mm,
                                    prior[k]
                                );
                                if m.kind == MoveKind::Cut
                                    || (m.to_mm[2] == layer.z_mm && distance(q, b, b) < 1.0 - EPS)
                                {
                                    height[k] = height[k].min(layer.z_mm);
                                }
                            }
                            MoveKind::Lift | MoveKind::Traverse => {
                                assert!(
                                    height[k] <= low + EPS,
                                    "Traslado sobre material: XY={q:?} Z={low} altura={}",
                                    height[k]
                                );
                            }
                        }
                    }
                }
                begin = layer.moves.end;
                previous = layer.z_mm;
            }
            assert_eq!(begin, r.moves.len());
            assert!(r.moves.windows(2).all(|w| w[0].to_mm == w[1].from_mm));
            if let Some(first) = r.moves.first() {
                assert_eq!(Some(first.from_mm), r.start_mm);
                assert_eq!(first.from_mm[2], 5.0);
                assert_eq!(r.moves.last().unwrap().to_mm[2], 5.0);
                assert!(r.moves.last().unwrap().stop_after);
            } else {
                assert!(r.start_mm.is_none());
            }
            // Una cota superior publicada nunca puede declarar libre un
            // centro que el barrido independiente conserva ocupado.
            for (k, &h) in r.upper_z_mm.iter().enumerate() {
                assert!(
                    h >= height[k] - EPS && h <= initial(points[k]) + EPS,
                    "Altura conservadora incoherente: XY={:?} publicada={h} muestreada={}",
                    points[k],
                    height[k]
                );
            }
        }
        fn run(
            name: &str,
            boxes: &[Box3],
            material: MaterialInput<'_>,
            p: LayerParameters,
        ) -> LayeredPlan {
            let tmp = stl(boxes);
            let cancel = AtomicBool::new(false);
            let start = std::time::Instant::now();
            let r = plan_layered(
                &tmp.0,
                GeometryAffine {
                    columns: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                    offset: [0.0; 3],
                },
                inputs(material),
                ContactEngineLimits {
                    max_triangles: 1024,
                    max_accounted_bytes: 32 * 1024 * 1024,
                    cache_bytes: 1024 * 1024,
                },
                p,
                limits(),
                &cancel,
            )
            .unwrap();
            println!(
                "{name}: estado={:?}, niveles={}, movimientos={}, traslados locales={}, globales={}, calculo={:.3}s",
                r.status,
                r.layers.len(),
                r.moves.len(),
                r.raised_transfers,
                r.global_transfers,
                start.elapsed().as_secs_f64()
            );
            for l in &r.layers {
                println!(
                    "Z={} paso={} pasadas={} complementos={} aplazadas={} sin entrada={} residual={:.3} mm2",
                    l.z_mm,
                    l.step_mm,
                    l.main_passes,
                    l.complements,
                    l.deferred,
                    l.entry_not_found,
                    l.residual.unresolved_estimate_mm2
                );
            }
            r
        }
        #[test]
        fn rough_z_multilevel_functional_terrace() {
            let boxes = [
                BASE,
                [[0.0, 0.0, -3.0], [2.0, 6.0, -0.5]],
                [[2.0, 0.0, -3.0], [4.0, 6.0, -1.5]],
            ];
            let mut p = parameters();
            p.passes.axis = PassAxis::Y;
            let r = run("Terraza", &boxes, MaterialInput::Original, p);
            audit(&r, &boxes, |_| 0.0);
            assert_eq!(
                r.layers.iter().map(|l| l.z_mm).collect::<Vec<_>>(),
                vec![-1.0, -2.0]
            );
            assert!(!matches!(r.status, LayerStatus::Blocked { .. }));
            assert!(
                r.moves
                    .iter()
                    .any(|m| m.kind == MoveKind::Cut && m.to_mm[2] == -2.0 && m.to_mm[0] > 5.0)
            );
            let [nx, ny] = r.height_cells;
            for y in 0..ny {
                for x in 0..nx {
                    let q = 8.0 * (x as f64 + 0.5) / nx as f64;
                    let h = r.upper_z_mm[y * nx + x];
                    if q < 2.0 {
                        assert_eq!(h, 0.0);
                    } else if q < 4.0 {
                        assert!(h >= -1.0);
                    }
                }
            }
        }
        #[test]
        fn rough_z_multilevel_functional_irregular() {
            let p = parameters();
            let r = run(
                "Bruto irregular",
                &[BASE],
                MaterialInput::UpperHeightCells {
                    cells: [2, 1],
                    upper_z: &[0.0, -1.0],
                },
                p,
            );
            audit(&r, &[BASE], |q| if q[0] < 4.0 { 0.0 } else { -1.0 });
            assert_eq!(
                r.layers.iter().map(|l| l.z_mm).collect::<Vec<_>>(),
                vec![-1.0, -2.0]
            );
            assert!(!matches!(r.status, LayerStatus::Blocked { .. }));
            let [nx, ny] = r.height_cells;
            for (lo, hi) in [(0, nx / 2), (nx / 2, nx)] {
                assert!(
                    (0..ny).any(|y| (lo..hi).any(|x| r.upper_z_mm[y * nx + x] == -2.0)),
                    "No se acredita retirada a Z final en la mitad {lo}..{hi}"
                );
            }
        }
        #[test]
        fn rough_z_multilevel_functional_no_entry() {
            // Cavidad 4 x 3 dentro de paredes que llegan sobre el bruto.
            let boxes = [
                BASE,
                [[0.0, 0.0, -3.0], [2.0, 6.0, 0.5]],
                [[6.0, 0.0, -3.0], [8.0, 6.0, 0.5]],
                [[2.0, 0.0, -3.0], [6.0, 1.5, 0.5]],
                [[2.0, 4.5, -3.0], [6.0, 6.0, 0.5]],
            ];
            let mut p = parameters();
            p.entries.fallback = EntryFallback::None;
            let r = run("Cavidad sin entrada", &boxes, MaterialInput::Original, p);
            audit(&r, &boxes, |_| 0.0);
            assert_eq!(r.status, LayerStatus::Blocked { z_mm: -1.0 });
            assert_eq!(r.layers.len(), 1);
            assert!(
                r.layers[0].deferred > 0
                    || r.layers[0].entry_not_found > 0
                    || r.layers[0].residual.unresolved_estimate_mm2 > 0.0
            );
            let [nx, ny] = r.height_cells;
            assert_eq!(r.upper_z_mm[(ny / 2) * nx + nx / 2], 0.0);
        }
    }

    // STL horizontal bajo el bruto: dos niveles completos, no una nueva bateria.
    #[test]
    fn rough_z_multilevel_real_stl_two_layers() {
        use std::io::Write;
        struct Temp(std::path::PathBuf);
        impl Drop for Temp {
            fn drop(&mut self) {
                let _ = std::fs::remove_file(&self.0);
            }
        }
        let tmp = Temp(
            std::env::temp_dir().join(format!("lagucam-layered-{}.stl", uuid::Uuid::new_v4())),
        );
        {
            let mut f = std::fs::File::create(&tmp.0).unwrap();
            f.write_all(&[0_u8; 80]).unwrap();
            f.write_all(&12_u32.to_le_bytes()).unwrap();
            let vertices = [
                [0.0_f32, 0.0, -4.0],
                [8.0, 0.0, -4.0],
                [8.0, 6.0, -4.0],
                [0.0, 6.0, -4.0],
                [0.0, 0.0, -3.0],
                [8.0, 0.0, -3.0],
                [8.0, 6.0, -3.0],
                [0.0, 6.0, -3.0],
            ];
            for face in [
                [0, 2, 1],
                [0, 3, 2],
                [4, 5, 6],
                [4, 6, 7],
                [0, 1, 5],
                [0, 5, 4],
                [1, 2, 6],
                [1, 6, 5],
                [2, 3, 7],
                [2, 7, 6],
                [3, 0, 4],
                [3, 4, 7],
            ] {
                f.write_all(&[0_u8; 12]).unwrap();
                for i in face {
                    for v in vertices[i] {
                        f.write_all(&v.to_le_bytes()).unwrap();
                    }
                }
                f.write_all(&[0_u8; 2]).unwrap();
            }
        }
        let c = AtomicBool::new(false);
        let p = parameters();
        let l = limits();
        // Medir sobre el STL real de la regresion, sin alimentar la trayectoria.
        let mut probe_inputs = inputs(MaterialInput::Original);
        probe_inputs.stock.min[2] = -4.0;
        probe_inputs.stock.max[2] = -2.0;
        probe_inputs.operation = probe_inputs.stock;
        let mut probe_params = p;
        probe_params.entries.max_axial_mm = 0.75;
        measure_slice_probe(
            &tmp.0,
            GeometryAffine {
                columns: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                offset: [0.0; 3],
            },
            probe_inputs,
            probe_params,
            l,
            TEST_PROJECTION_BYTES,
            false,
            &|_, _, _| {},
            &c,
        )
        .unwrap();
        for (axial, expected_levels) in [(2.0, 1), (1.0, 2), (0.75, 3)] {
            let mut planar_params = p;
            planar_params.entries.max_axial_mm = axial;
            let (_, planar) = plan_sections(
                &tmp.0,
                GeometryAffine {
                    columns: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                    offset: [0.0; 3],
                },
                inputs(MaterialInput::Original),
                planar_params,
                l,
                TEST_PROJECTION_BYTES,
                &|_, _, _| {},
                &c,
            )
            .unwrap();
            assert_eq!(planar.layers.len(), expected_levels);
            assert_eq!(planar.layers.last().unwrap().z_mm, -2.0);
            assert!(planar.layers.iter().all(|l| l.step_mm <= axial
                && l.main_passes > 0
                && l.deferred == 0
                && l.entry_not_found == 0));
            assert_eq!(
                planar.moves.first().unwrap().from_mm,
                planar.start_mm.unwrap()
            );
            assert_eq!(
                planar.moves.first().unwrap().from_mm[2],
                p.entries.approach_z_mm
            );
            assert_eq!(
                planar.moves.last().unwrap().to_mm[2],
                p.entries.approach_z_mm
            );
            assert!(planar.moves.windows(2).all(|w| w[0].to_mm == w[1].from_mm));
            assert!(
                planar
                    .layers
                    .windows(2)
                    .all(|w| w[0].moves.end == w[1].moves.start)
            );
            assert_eq!(planar.layers.last().unwrap().moves.end, planar.moves.len());
            assert_eq!(planar.height_cell_visits, 0);
            assert_eq!(planar.raised_transfers, 0);
            assert!(
                planar
                    .moves
                    .iter()
                    .filter(|m| m.kind == MoveKind::Traverse)
                    .all(|m| m.from_mm[2] == planar_params.entries.approach_z_mm
                        && m.to_mm[2] == planar_params.entries.approach_z_mm)
            );
        }
        // La entrada por celdas usa la misma ruta de produccion y no cambia
        // el resultado si representa exactamente el bruto original.
        let affine = GeometryAffine {
            columns: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            offset: [0.0; 3],
        };
        let (_, original) = plan_sections(
            &tmp.0,
            affine,
            inputs(MaterialInput::Original),
            p,
            l,
            TEST_PROJECTION_BYTES,
            &|_, _, _| {},
            &c,
        )
        .unwrap();
        let full = [0.0; 48];
        let (_, same) = plan_sections(
            &tmp.0,
            affine,
            inputs(MaterialInput::UpperHeightCells {
                cells: [8, 6],
                upper_z: &full,
            }),
            p,
            l,
            TEST_PROJECTION_BYTES,
            &|_, _, _| {},
            &c,
        )
        .unwrap();
        assert_eq!(original, same);
        let lowered = [-1.0; 48];
        let (_, remaining) = plan_sections(
            &tmp.0,
            affine,
            inputs(MaterialInput::UpperHeightCells {
                cells: [8, 6],
                upper_z: &lowered,
            }),
            p,
            l,
            TEST_PROJECTION_BYTES,
            &|_, _, _| {},
            &c,
        )
        .unwrap();
        assert_eq!(remaining.layers.len(), 1);
        assert_eq!(remaining.layers[0].z_mm, -2.0);
        assert!(remaining.moves.iter().any(|m| m.kind == MoveKind::Cut));
        assert!(
            plan_sections(
                &tmp.0,
                affine,
                inputs(MaterialInput::UpperHeightCells {
                    cells: [8, 6],
                    upper_z: &[-2.0; 48],
                }),
                p,
                l,
                TEST_PROJECTION_BYTES,
                &|_, _, _| {},
                &c
            )
            .is_err()
        );
        // Regresion real STL: los niveles -3 y -4 coinciden exactamente
        // con las dos caras horizontales. Las capas vacias no abortan el plan.
        let mut exact_inputs = inputs(MaterialInput::Original);
        exact_inputs.stock.min[2] = -4.0;
        exact_inputs.operation = exact_inputs.stock;
        let (_, exact) = plan_sections(
            &tmp.0,
            GeometryAffine {
                columns: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                offset: [0.0; 3],
            },
            exact_inputs,
            p,
            l,
            TEST_PROJECTION_BYTES,
            &|_, _, _| {},
            &c,
        )
        .unwrap();
        assert_eq!(exact.layers.len(), 4);
        assert_eq!(exact.layers.last().unwrap().z_mm, -4.0);
        assert!(!exact.moves.is_empty());
        assert!(
            exact
                .layers
                .iter()
                .all(|layer| layer.deferred == 0 && layer.entry_not_found == 0)
        );
        assert!(exact.moves.windows(2).all(|w| w[0].to_mm == w[1].from_mm));
        assert_eq!(exact.layers.last().unwrap().moves.end, exact.moves.len());
        let result = plan_layered(
            &tmp.0,
            GeometryAffine {
                columns: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                offset: [0.0; 3],
            },
            inputs(MaterialInput::Original),
            ContactEngineLimits {
                max_triangles: 1024,
                max_accounted_bytes: 32 * 1024 * 1024,
                cache_bytes: 1024 * 1024,
            },
            p,
            l,
            &c,
        );
        if cfg!(not(windows)) {
            assert!(result.is_err());
            return;
        }
        let r = result.unwrap();
        // Regresion A/B de candidatos sobre el mismo STL real y el primer nivel.
        // No alterar el resultado multinivel ni reutilizar material de candidatos.
        {
            let mut geometry = LevelGeometry::from_stl(
                &tmp.0,
                GeometryAffine {
                    columns: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                    offset: [0.0; 3],
                },
                inputs(MaterialInput::Original),
                ContactEngineLimits {
                    max_triangles: 1024,
                    max_accounted_bytes: 32 * 1024 * 1024,
                    cache_bytes: 1024 * 1024,
                },
                &c,
            )
            .unwrap();
            super::super::contours::check_candidate_graph_reuse(&mut geometry, p, l, &c);
        }
        assert_eq!(r.layers.len(), 2, "{:?} {:?}", r.status, r.layers);
        assert_eq!(r.layers[0].z_mm, -1.0);
        assert_eq!(r.layers[1].z_mm, -2.0);
        assert!(
            r.layers
                .iter()
                .all(|l| l.step_mm <= 1.0 && l.main_passes > 0)
        );
        assert!(
            r.layers
                .iter()
                .map(|l| l.main_passes + l.complements)
                .sum::<usize>()
                > 0
        );
        assert_eq!(r.moves.first().unwrap().from_mm, r.start_mm.unwrap());
        assert_eq!(r.moves.last().unwrap().to_mm[2], p.entries.approach_z_mm);
        assert!(r.moves.windows(2).all(|w| w[0].to_mm == w[1].from_mm));
        assert!(r.moves.iter().all(|m| positive(m.feed_mm_min)));
        assert!(
            r.moves
                .iter()
                .any(|m| m.kind == MoveKind::Cut && m.to_mm[2] == -2.0)
        );
        assert!(r.upper_z_mm.iter().any(|&z| z == -2.0));
        assert_eq!(r.upper_z_mm.len(), r.height_cells[0] * r.height_cells[1]);
        assert!(r.height_cell_visits > 0 && r.transfer_queries > 0);
        assert!(r.raised_transfers + r.global_transfers > 0);
        assert!(r.moves.last().unwrap().stop_after);
        assert_eq!(r.layers[0].moves.end, r.layers[1].moves.start);
        assert_eq!(r.layers.last().unwrap().moves.end, r.moves.len());
        assert!(r.layers.iter().all(|l| l.deferred == 0
            && l.entry_not_found == 0
            && l.remaining.estimate_mm2 >= 0.0
            && l.residual.total_estimate_mm2() >= 0.0));
        assert!(!matches!(r.status, LayerStatus::Blocked { .. }));
    }
}
