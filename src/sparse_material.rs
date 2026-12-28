//! Motor experimental de material 2.5D disperso, independiente de la UI.
//!
//! Una altura f32 por muestra XY, con paso espacial en mm, no por lado.
//! Conserva la traza NC interpretada (CutSegment) como unica fuente de movimientos.
//! No representa socavados, cavidades cerradas ni mecanizado de 5 ejes.
//! Esta fase NO sustituye material_sim en la UI.
use crate::cam_geometry::generic_contact::line_max;
use crate::material_geometry::{CutterShape, CutterSpec, StockBox};
use crate::material_sim::{CutSegment, MAX_SIM_MOVES, MaterialProgram, MaterialSegments};
use std::collections::{HashMap, HashSet};
use std::sync::{
    Arc,
    atomic::{AtomicBool, AtomicUsize, Ordering},
};

// Shared by the serial and parallel final solvers. The public mono-tool API
// retains the original AtomicUsize contract.
trait SweepProgress: Sync {
    fn store(&self, value: usize, order: Ordering);
    fn fetch_max(&self, value: usize, order: Ordering);
}
impl SweepProgress for AtomicUsize {
    fn store(&self, value: usize, order: Ordering) {
        AtomicUsize::store(self, value, order);
    }
    fn fetch_max(&self, value: usize, order: Ordering) {
        let _ = AtomicUsize::fetch_max(self, value, order);
    }
}
struct IntervalProgress<'a> {
    target: &'a AtomicUsize,
    start: usize,
    len: usize,
}
impl SweepProgress for IntervalProgress<'_> {
    fn store(&self, value: usize, order: Ordering) {
        // Never announce completion before the transactional merge succeeds.
        self.target
            .fetch_max(self.start + value.min(self.len.saturating_sub(1)), order);
    }
    fn fetch_max(&self, value: usize, order: Ordering) {
        self.store(value, order);
    }
}

#[cfg(test)]
#[test]
fn interval_progress_never_regresses_or_completes_before_merge() {
    let target = AtomicUsize::new(12);
    let progress = IntervalProgress {
        target: &target,
        start: 12,
        len: 8,
    };
    progress.store(3, Ordering::Relaxed);
    assert_eq!(target.load(Ordering::Relaxed), 15);
    progress.store(0, Ordering::Relaxed); // resource fallback
    assert_eq!(target.load(Ordering::Relaxed), 15);
    progress.fetch_max(8, Ordering::Relaxed);
    assert_eq!(target.load(Ordering::Relaxed), 19);
}

#[derive(Default)]
struct FinalDiagnostics {
    candidates: u64,
    effective_radius_calls: u64,
    effective_radius_candidates_pruned: u64,
    optimizer_calls: u64,
    optimizer_pruned: u64,
    spatial_groups: u64,
    spatial_groups_pruned: u64,
    spatial_candidates_pruned: u64,
    optimizer_samples: u64,
    optimizer_sample_time: std::time::Duration,
    updates: u64,
    budget_time: std::time::Duration,
}

impl FinalDiagnostics {
    fn merge(&mut self, other: Self) {
        self.candidates += other.candidates;
        self.effective_radius_calls += other.effective_radius_calls;
        self.effective_radius_candidates_pruned += other.effective_radius_candidates_pruned;
        self.optimizer_calls += other.optimizer_calls;
        self.optimizer_pruned += other.optimizer_pruned;
        self.spatial_groups += other.spatial_groups;
        self.spatial_groups_pruned += other.spatial_groups_pruned;
        self.spatial_candidates_pruned += other.spatial_candidates_pruned;
        self.optimizer_samples += other.optimizer_samples;
        self.optimizer_sample_time += other.optimizer_sample_time;
        self.updates += other.updates;
        self.budget_time += other.budget_time;
    }
}

const TILE: usize = 128;
// Independent of the tile size. A group never crosses a tile boundary.
const ROW_GROUP: usize = 32;
const SAMPLES_PER_TILE: usize = TILE * TILE;
const TILE_BYTES: usize = SAMPLES_PER_TILE * std::mem::size_of::<f32>();
const MAX_CELLS_PER_AXIS: usize = 20_000_001;

type Key = (usize, usize);
type Tile = Arc<[f32]>;
type TileMap = HashMap<Key, Tile>;

// Own the immutable NC movements so validation cannot become stale between seeks.
pub struct ValidatedPlaybackSegments(Vec<CutSegment>);

impl ValidatedPlaybackSegments {
    pub fn new(segments: Vec<CutSegment>) -> Result<Self, String> {
        if segments.len() > MAX_SIM_MOVES {
            return Err("Posicion de reproduccion NC invalida".into());
        }
        validate_playback_coordinates(&segments)?;
        Ok(Self(segments))
    }

    pub fn contains_cursor(&self, cursor: f64) -> bool {
        cursor.is_finite() && (0.0..=self.0.len() as f64).contains(&cursor)
    }
}

/// Immutable NC plus the CAM-resolved cutter intervals. Share the program
/// with the final solver without duplicating millions of movements.
pub struct ValidatedPlaybackProgram(Arc<MaterialProgram>);

impl ValidatedPlaybackProgram {
    pub fn new(program: Arc<MaterialProgram>) -> Result<Self, String> {
        let segments = program.segments();
        if segments.is_empty() || segments.len() > MAX_SIM_MOVES {
            return Err("Programa de reproduccion NC invalido".into());
        }
        validate_playback_coordinates(segments)?;
        let mut end = 0;
        for interval in program.intervals() {
            if interval.range.start != end
                || interval.range.end <= end
                || interval.range.end > segments.len()
            {
                return Err("Intervalos de herramienta NC invalidos".into());
            }
            interval.cutter.validate()?;
            end = interval.range.end;
        }
        if end != segments.len() {
            return Err("Intervalos de herramienta NC incompletos".into());
        }
        Ok(Self(program))
    }

    pub fn contains_cursor(&self, cursor: f64) -> bool {
        cursor.is_finite() && (0.0..=self.0.segments().len() as f64).contains(&cursor)
    }

    /// At an exact boundary the next movement owns the tool. At EOF retain
    /// the last tool. This is a geometric display convention, not CNC state.
    pub fn interval_index_at(&self, cursor: f64) -> Option<usize> {
        if !self.contains_cursor(cursor) {
            return None;
        }
        let index = (cursor.floor() as usize).min(self.0.segments().len() - 1);
        Some(
            self.0
                .intervals()
                .partition_point(|span| span.range.end <= index),
        )
    }

    pub fn cutter_at(&self, cursor: f64) -> Option<CutterSpec> {
        self.interval_index_at(cursor)
            .map(|i| self.0.intervals()[i].cutter)
    }

    pub fn operation_len(&self, operation: usize) -> Option<usize> {
        self.0.operation_range(operation).map(|range| range.len())
    }
}

/// Internal indexed read interface. Generic dispatch keeps raw CAM slices
/// specialized, without allocating a decompressed NC vector for the sweep.
trait SegmentRead: Copy + Send + Sync {
    fn segment_count(self) -> usize;
    fn segment_at(self, index: usize) -> CutSegment;
    fn segments_empty(self) -> bool {
        self.segment_count() == 0
    }
    fn segment_iter(self) -> impl ExactSizeIterator<Item = CutSegment> {
        (0..self.segment_count()).map(move |index| self.segment_at(index))
    }
}

impl<T: AsRef<[CutSegment]> + Sync + ?Sized> SegmentRead for &T {
    #[inline]
    fn segment_count(self) -> usize {
        self.as_ref().len()
    }
    #[inline]
    fn segment_at(self, index: usize) -> CutSegment {
        self.as_ref()[index]
    }
}

impl SegmentRead for MaterialSegments<'_> {
    #[inline]
    fn segment_count(self) -> usize {
        self.len()
    }
    #[inline]
    fn segment_at(self, index: usize) -> CutSegment {
        self.at(index)
    }
}

fn validate_playback_coordinates(segments: impl SegmentRead) -> Result<(), String> {
    for segment in segments.segment_iter() {
        if segment
            .from_model_mm
            .iter()
            .chain(segment.to_model_mm.iter())
            .any(|v| !v.is_finite())
        {
            return Err(format!(
                "Linea {}: coordenadas NC invalidas",
                segment.nc_line
            ));
        }
    }
    Ok(())
}

// Experimental final-only index. Bounds refer to the tool TIP, not its swept disk.
const HF_SUB: usize = 16;
const HF_LEAF: usize = 8;
const HF_MAX_LOCAL_REFS: usize = 262_144;
type SampleRect = (usize, usize, usize, usize); // inclusive x0,x1,y0,y1

#[derive(Clone, Copy)]
struct HfEntry {
    id: u32,
    lo: [f64; 3],
    hi: [f64; 3],
}
#[derive(Clone, Copy)]
struct HfNode {
    lo: [f64; 3],
    hi: [f64; 3],
    begin: usize,
    end: usize,
    children: Option<[usize; 2]>,
}
#[derive(Default)]
struct HfTreeStats {
    nodes: u64,
    pruned_nodes: u64,
    pruned_refs: u64,
    leaf_calls: u64,
    fallback_tiles: u64,
    effective_radius: bool,
}

// Read-only experiment: exact axis-aligned contiguous, monotone NC runs.
// A compatible run is a candidate, not a proof of numerical equivalence.
const HF_MIN_PASS_SEGMENTS: usize = 8;

#[derive(Default, Debug, PartialEq, Eq)]
struct HfPassStats {
    passes: [usize; 2],
    moves: [usize; 2],
    reverse_passes: [usize; 2],
    longest: [usize; 2],
    short_moves: usize,
    other_moves: usize,
    rapid_moves: usize,
}

fn hf_pass_direction(m: &CutSegment) -> Option<(usize, bool)> {
    if m.rapid
        || !m
            .from_model_mm
            .iter()
            .chain(m.to_model_mm.iter())
            .all(|v| v.is_finite())
    {
        return None;
    }
    let dx = m.to_model_mm[0] - m.from_model_mm[0];
    let dy = m.to_model_mm[1] - m.from_model_mm[1];
    let dz = m.to_model_mm[2] - m.from_model_mm[2];
    if !dx.is_finite() || !dy.is_finite() || !dz.is_finite() {
        return None;
    }
    // Same nonvertical threshold as the continuous sweep. No snapping.
    if dy == 0.0 && dx.abs() > 1e-8 && (dx * dx).is_finite() {
        Some((0, dx < 0.0))
    } else if dx == 0.0 && dy.abs() > 1e-8 && (dy * dy).is_finite() {
        Some((1, dy < 0.0))
    } else {
        None
    }
}

fn hf_classify_passes(
    segments: impl SegmentRead,
    cancel: &AtomicBool,
) -> Result<HfPassStats, String> {
    let mut stats = HfPassStats::default();
    let mut i = 0;
    while i < segments.segment_count() {
        if cancel.load(Ordering::Relaxed) {
            return Err("Analisis de pasadas cancelado".into());
        }
        let Some((axis, reverse)) = hf_pass_direction(&segments.segment_at(i)) else {
            stats.other_moves += 1;
            if segments.segment_at(i).rapid {
                stats.rapid_moves += 1;
            }
            i += 1;
            continue;
        };
        let start = i;
        i += 1;
        while i < segments.segment_count()
            && segments.segment_at(i - 1).to_model_mm == segments.segment_at(i).from_model_mm
            && hf_pass_direction(&segments.segment_at(i)) == Some((axis, reverse))
        {
            if cancel.load(Ordering::Relaxed) {
                return Err("Analisis de pasadas cancelado".into());
            }
            i += 1;
        }
        let len = i - start;
        if len >= HF_MIN_PASS_SEGMENTS {
            stats.passes[axis] += 1;
            stats.moves[axis] += len;
            stats.longest[axis] = stats.longest[axis].max(len);
            stats.reverse_passes[axis] += usize::from(reverse);
        } else {
            stats.short_moves += len;
        }
    }
    Ok(stats)
}

// Conservative initial profitability heuristic, not a geometric guarantee.
// Local run detection and all existing row/tangency fallbacks remain active.
const HF_MIN_AUTO_MOVES: usize = 64;

fn hf_select_monotone(
    shape: CutterShape,
    segments: impl SegmentRead,
    cancel: &AtomicBool,
    mode: &str,
) -> Result<(bool, bool), String> {
    if cancel.load(Ordering::Relaxed) {
        return Err("Analisis de pasadas cancelado".into());
    }
    if !matches!(shape, CutterShape::Profile(_)) {
        return Ok((false, false));
    }
    match mode {
        "0" | "bvh" => Ok((false, false)),
        "1" | "verify" => Ok((true, true)),
        "hybrid" => Ok((true, false)),
        _ => {
            if segments.segment_count() < HF_MIN_AUTO_MOVES {
                return Ok((false, false));
            }
            let stats = hf_classify_passes(segments, cancel)?;
            let compatible = stats.moves[0] + stats.moves[1];
            Ok((
                compatible >= HF_MIN_AUTO_MOVES
                    && compatible >= segments.segment_count().div_ceil(2),
                false,
            ))
        }
    }
}

fn hf_index_resource_limit(error: &str) -> bool {
    matches!(
        error,
        "Demasiados tiles en indice NC experimental"
            | "Indice NC supera 128 MiB de referencias"
            | "Memoria insuficiente para indice NC"
            | "Memoria insuficiente para referencias NC"
            | "Indice NC demasiado grande"
            | "Presupuesto de alturas insuficiente para calculo por tiles"
    )
}

// Hybrid sweep. The ordering property is mathematical; floating-point contact
// bounds and disk tangencies can break numerical order. Verification is retained
// as an explicit development mode.
#[derive(Default)]
struct HfMonotoneStats {
    runs: usize,
    run_refs: usize,
    general_refs: usize,
    run_fallbacks: usize,
    rows: u64,
    rows_pruned: u64,
    blocks_tested: u64,
    blocks_pruned: u64,
    block_samples_pruned: u64,
    row_fallbacks: u64,
    calls: u64,
    compared_tiles: usize,
    budget_tiles: usize,
    compared_slots: u64,
    different_tiles: usize,
    different_bits: u64,
    lower_samples: u64,
    higher_samples: u64,
    max_error_mm: f64,
    hybrid_s: f64,
    reference_s: f64,
    compare_s: f64,
}

impl HfMonotoneStats {
    fn merge(&mut self, other: Self) {
        self.runs += other.runs;
        self.run_refs += other.run_refs;
        self.general_refs += other.general_refs;
        self.run_fallbacks += other.run_fallbacks;
        self.rows += other.rows;
        self.rows_pruned += other.rows_pruned;
        self.blocks_tested += other.blocks_tested;
        self.blocks_pruned += other.blocks_pruned;
        self.block_samples_pruned += other.block_samples_pruned;
        self.row_fallbacks += other.row_fallbacks;
        self.calls += other.calls;
        self.compared_tiles += other.compared_tiles;
        self.budget_tiles += other.budget_tiles;
        self.compared_slots += other.compared_slots;
        self.different_tiles += other.different_tiles;
        self.different_bits += other.different_bits;
        self.lower_samples += other.lower_samples;
        self.higher_samples += other.higher_samples;
        self.max_error_mm = self.max_error_mm.max(other.max_error_mm);
        self.hybrid_s += other.hybrid_s;
        self.reference_s += other.reference_s;
        self.compare_s += other.compare_s;
    }
}

struct HfMonoRun {
    begin: usize,
    end: usize,
    axis: usize,
    reverse: bool,
    z_min: f64,
}

// Same canonical projection and contact solver as the generic production
// sweep. The index has already excluded segments outside the stock in Z.
fn hf_mono_value(
    profile: &crate::cam_geometry::tool_profile::CutterProfile,
    m: &CutSegment,
    p: [f64; 2],
    bottom: f64,
) -> Result<f64, String> {
    let a = m.from_model_mm;
    let b = m.to_model_mm;
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let dz = b[2] - a[2];
    let px = p[0] - a[0];
    let py = p[1] - a[1];
    let horizontal2 = dx * dx + dy * dy;
    let horizontal = horizontal2.sqrt();
    let t0 = (px * dx + py * dy) / horizontal2;
    let perpendicular2 = (px * px + py * py - t0 * t0 * horizontal2).max(0.0);
    let r = profile.radius();
    let r2 = r * r;
    if perpendicular2 > r2 {
        return Ok(f64::INFINITY);
    }
    let window = (r2 - perpendicular2).max(0.0).sqrt() / horizontal;
    let lo = (t0 - window).max(0.0);
    let hi = (t0 + window).min(1.0);
    if lo > hi {
        return Ok(f64::INFINITY);
    }
    let perpendicular = perpendicular2.sqrt();
    let z0 = a[2] - bottom;
    if dz == 0.0 {
        let t = t0.clamp(lo, hi);
        let rho = perpendicular.hypot((t - t0) * horizontal).min(r);
        return Ok(z0 + profile.height_at(rho).ok_or("Perfil radial invalido")?);
    }
    let bounds = line_max(
        profile,
        (lo - t0) * horizontal,
        (hi - t0) * horizontal,
        -(z0 + dz * lo),
        -(z0 + dz * hi),
        0.0,
        perpendicular,
        1e-6,
    )
    .map_err(|e| format!("Linea {}: envolvente monotona: {e:?}", m.nc_line))?;
    Ok(-bounds.lower)
}

struct HfMonoRow<'a, S: SegmentRead> {
    ids: &'a [u32],
    segments: S,
    profile: &'a crate::cam_geometry::tool_profile::CutterProfile,
    cancel: &'a AtomicBool,
    axis: usize,
    reverse: bool,
    first: usize,
    origin: f64,
    spacing: f64,
    fixed: f64,
    bottom: f64,
    top: f64,
    reach: f64,
    guard: f64,
    values: [f32; TILE],
    calls: u64,
}

impl<S: SegmentRead> HfMonoRow<'_, S> {
    fn segment(&self, i: usize) -> CutSegment {
        let j = if self.reverse {
            self.ids.len() - 1 - i
        } else {
            i
        };
        self.segments.segment_at(self.ids[j] as usize)
    }
    fn sample(&self, j: usize) -> f64 {
        self.origin + (self.first + j) as f64 * self.spacing
    }
    // Ordered raw segment endpoints; the guard covers canonical endpoint
    // rounding. Reverse runs change search order, never NC parametrization.
    fn edge(&self, i: usize, upper: bool) -> f64 {
        let m = self.segment(i);
        let a = m.from_model_mm[self.axis];
        let b = m.to_model_mm[self.axis];
        if upper { a.max(b) } else { a.min(b) }
    }
    fn bound(&self, x: f64, upper: bool) -> usize {
        let mut a = 0;
        let mut b = self.ids.len();
        while a < b {
            let mid = a + (b - a) / 2;
            let before = if upper {
                self.edge(mid, false) <= x
            } else {
                self.edge(mid, true) < x
            };
            if before {
                a = mid + 1;
            } else {
                b = mid;
            }
        }
        a
    }
    fn scan(&mut self, j: usize, a: usize, b: usize) -> Result<Option<usize>, String> {
        if self.cancel.load(Ordering::Relaxed) {
            return Err("Calculo final cancelado".into());
        }
        let x = self.sample(j);
        let lo = self.bound(x - self.reach - self.guard, false).max(a);
        let hi = self.bound(x + self.reach + self.guard, true).min(b + 1);
        let mut p = [0.0; 2];
        p[self.axis] = x;
        p[1 - self.axis] = self.fixed;
        let mut best = f64::INFINITY;
        let mut winner = None;
        for i in lo..hi {
            if i % 256 == 0 && self.cancel.load(Ordering::Relaxed) {
                return Err("Calculo final cancelado".into());
            }
            self.calls += 1;
            let v = hf_mono_value(self.profile, &self.segment(i), p, self.bottom)?;
            if v < best {
                best = v;
                winner = Some(i);
            }
        }
        self.values[j] = best.clamp(0.0, self.top) as f32;
        Ok(winner)
    }
    fn visit(&mut self, left: usize, right: usize, a: usize, b: usize) -> Result<bool, String> {
        if left > right {
            return Ok(true);
        }
        let j = left + (right - left) / 2;
        let Some(w) = self.scan(j, a, b)? else {
            return Ok(false);
        };
        if j > left && !self.visit(left, j - 1, a, w)? {
            return Ok(false);
        }
        if j < right && !self.visit(j + 1, right, w, b)? {
            return Ok(false);
        }
        Ok(true)
    }
    fn solve_range(&mut self, mut l: usize, mut end: usize) -> Result<bool, String> {
        let last = self.ids.len() - 1;
        let min = self.edge(0, false) - self.reach - self.guard;
        let max = self.edge(last, true) + self.reach + self.guard;
        while l < end && self.sample(l) < min {
            l += 1;
        }
        while end > l && self.sample(end - 1) > max {
            end -= 1;
        }
        // Unlike the synthetic diagnostic, a tile/run can have no contact at
        // its ends. Find the first/last feasible sample without assuming one.
        let mut a = None;
        while l < end {
            a = self.scan(l, 0, last)?;
            if a.is_some() {
                break;
            }
            l += 1;
        }
        let Some(a) = a else {
            return Ok(true);
        };
        let mut r = end - 1;
        while r > l {
            if let Some(b) = self.scan(r, 0, last)? {
                if b < a {
                    return Ok(false);
                }
                return if r - l > 1 {
                    self.visit(l + 1, r - 1, a, b)
                } else {
                    Ok(true)
                };
            }
            r -= 1;
        }
        Ok(true)
    }
}

fn hf_build(entries: &mut [HfEntry], base: usize, nodes: &mut Vec<HfNode>) -> usize {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for e in entries.iter() {
        for j in 0..3 {
            lo[j] = lo[j].min(e.lo[j]);
            hi[j] = hi[j].max(e.hi[j]);
        }
    }
    let id = nodes.len();
    nodes.push(HfNode {
        lo,
        hi,
        begin: base,
        end: base + entries.len(),
        children: None,
    });
    if entries.len() > HF_LEAF {
        let axis = if hi[0] - lo[0] >= hi[1] - lo[1] { 0 } else { 1 };
        let mid = entries.len() / 2;
        entries.select_nth_unstable_by(mid, |a, b| {
            (a.lo[axis] * 0.5 + a.hi[axis] * 0.5)
                .total_cmp(&(b.lo[axis] * 0.5 + b.hi[axis] * 0.5))
                .then(a.id.cmp(&b.id))
        });
        let (left, right) = entries.split_at_mut(mid);
        let l = hf_build(left, base, nodes);
        let r = hf_build(right, base + mid, nodes);
        nodes[id].children = Some([l, r]);
    }
    id
}

/// Rectangulo de alturas modificado, medido en muestras XY del bruto.
/// `values` contiene `width * height` alturas RELATIVAS a Z minima,
/// en orden de filas. La coordenada global del primer pixel es (x, y).
/// El consumidor debe aplicar regiones con version de cursor NC coherente.
#[derive(Clone, Debug)]
pub struct MaterialRegion {
    pub x: usize,
    pub y: usize,
    pub width: usize,
    pub height: usize,
    pub values: Vec<f32>,
}

#[derive(Clone, Copy, Debug)]
pub struct SparseConfig {
    pub stock: StockBox,
    pub cutter: CutterSpec,
    /// Paso maximo en XY en milimetros, independiente del tamano del bruto.
    pub spacing_mm: f64,
    /// Separacion en movimientos entre puntos de control.
    pub checkpoint_every: usize,
    /// Numero maximo de puntos de control retenidos.
    pub max_checkpoints: usize,
    /// Presupuesto de alturas (estado actual + snapshots) en MiB.
    /// Si el estado activo por si mismo lo supera, la operacion devuelve error.
    pub height_budget_mib: usize,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct SparseStats {
    pub tiles: usize,
    pub checkpoints: usize,
    pub height_bytes: usize,
    pub replayed_moves: usize,
    pub cursor: f64,
}

#[derive(Clone)]
struct Snapshot {
    completed: usize,
    tiles: TileMap,
}

/// Hasta ocho intervalos de retirada en un movimiento horizontal con fresa plana.
pub const PLAYBACK_CUT_PARTS: usize = u8::BITS as usize;

/// Ventana de retirada para el cursor NC confirmado. El bit menos significativo
/// corresponde al principio. Los demas movimientos conservan el color global.
/// Los indices son locales al programa/operacion que se esta reproduciendo.
#[derive(Default)]
pub struct PlaybackCutWindow {
    first: usize,
    end: usize,
    masks: Vec<u8>,
}

impl PlaybackCutWindow {
    pub fn removed(&self, index: usize) -> Option<bool> {
        self.removal_mask(index).map(|mask| mask != 0)
    }

    pub fn removal_mask(&self, index: usize) -> Option<u8> {
        if !(self.first..self.end).contains(&index) {
            return None;
        }
        self.masks.get(index - self.first).copied()
    }
}

pub struct SparseMaterial {
    config: SparseConfig,
    cells: [usize; 2],
    spacing: [f64; 2],
    tiles: TileMap,
    dirty_tiles: HashSet<Key>,
    snapshots: Vec<Snapshot>,
    // Immutable input of a local playback; never evicted with checkpoints.
    playback_base: Option<TileMap>,
    cursor: f64,
    replayed_moves: usize,
    operation_mode: bool,
    // Solo se reserva historial al reproducir NC, nunca al calcular un final.
    playback_cut_masks: Vec<u8>,
    playback_move_parts: Option<u8>,
}

/// Material estimated from neutral CAM paths and material simulated from final NC
/// must never share cached results, even if their operation keys coincide.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MaterialCacheDomain {
    Cam,
    Nc,
}

/// The caller fingerprints the immutable setup and the exact operation inputs.
/// In NC mode this includes the interpreted motions and their incoming links;
/// in CAM mode it includes neutral planned motions. Never use a tree index,
/// name, visibility flag or T/M6 alone as an identity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MaterialCacheContext {
    pub domain: MaterialCacheDomain,
    pub setup: [u8; 32],
}

/// Stable fingerprint of a resolved operation's material-affecting inputs.
pub type MaterialOperationKey = [u8; 32];

struct CachedMaterialPrefix {
    completed: usize,
    tiles: TileMap,
}

/// RAM-only cache of complete accumulated operation boundaries. Prefix 0 is
/// always implicit (original stock). Not a playback history or a rest solver.
/// The retention budget counts UNIQUE height blocks across cached prefixes;
/// the working solver has its own existing height budget. Map metadata, GPU
/// buffers and temporary solver allocations are not included in this counter.
/// A caller must serialize access and synchronize provenance before use.
pub struct MaterialPrefixCache {
    config: SparseConfig,
    context: MaterialCacheContext,
    keys: Vec<MaterialOperationKey>,
    prefixes: Vec<CachedMaterialPrefix>,
    retention_bytes: usize,
    max_prefixes: usize,
}

impl MaterialPrefixCache {
    pub fn new(
        config: SparseConfig,
        context: MaterialCacheContext,
        retention_mib: usize,
        max_prefixes: usize,
    ) -> Result<Self, String> {
        SparseMaterial::new(config)?;
        let retention_bytes = retention_mib
            .checked_mul(1024 * 1024)
            .filter(|&bytes| bytes > 0)
            .ok_or("Presupuesto de cache invalido")?;
        if max_prefixes == 0 {
            return Err("Limite de estados de cache invalido".into());
        }
        Ok(Self {
            config,
            context,
            keys: Vec::new(),
            prefixes: Vec::new(),
            retention_bytes,
            max_prefixes,
        })
    }

    /// Keep only the longest unchanged ordered prefix. Changing setup, domain,
    /// stock or grid invalidates everything. Eviction never changes provenance.
    /// Returns the number of matching operation keys, not the number cached.
    pub fn synchronize(
        &mut self,
        config: SparseConfig,
        context: MaterialCacheContext,
        keys: &[MaterialOperationKey],
    ) -> Result<usize, String> {
        SparseMaterial::new(config)?;
        let same_setup = self.context == context
            && self.config.stock == config.stock
            && self.config.spacing_mm == config.spacing_mm
            && self.config.cutter == config.cutter
            && self.config.checkpoint_every == config.checkpoint_every
            && self.config.max_checkpoints == config.max_checkpoints
            && self.config.height_budget_mib == config.height_budget_mib;
        let common = if same_setup {
            self.keys
                .iter()
                .zip(keys)
                .take_while(|(a, b)| a == b)
                .count()
        } else {
            0
        };
        // Allocate the new provenance before changing the current cache.
        let mut next = Vec::new();
        next.try_reserve_exact(keys.len())
            .map_err(|_| "Memoria insuficiente para procedencia de cache")?;
        next.extend_from_slice(keys);
        self.prefixes.retain(|entry| entry.completed <= common);
        self.keys = next;
        self.config = config;
        self.context = context;
        Ok(common)
    }

    /// Read a verified shorter view without dropping the longer ordered cache.
    pub fn matches_nc_prefix(
        &self,
        config: SparseConfig,
        context: MaterialCacheContext,
        keys: &[MaterialOperationKey],
    ) -> bool {
        self.context == context
            && context.domain == MaterialCacheDomain::Nc
            && self.config.stock == config.stock
            && self.config.spacing_mm == config.spacing_mm
            && self.config.cutter == config.cutter
            && self.config.checkpoint_every == config.checkpoint_every
            && self.config.max_checkpoints == config.max_checkpoints
            && self.config.height_budget_mib == config.height_budget_mib
            && self.keys.starts_with(keys)
    }

    /// Publish only a complete local playback of the synchronized operation.
    /// The caller verifies the exact immutable NC program and its provenance.
    pub fn publish_completed_playback(
        &mut self,
        completed: usize,
        key: MaterialOperationKey,
        move_count: usize,
        field: &SparseMaterial,
    ) -> bool {
        if self.context.domain != MaterialCacheDomain::Nc
            || completed == 0
            || self.keys.get(completed - 1) != Some(&key)
            || move_count == 0
            || field.cursor != move_count as f64
            || field.operation_mode
            || field.playback_base.is_none()
            || field.config.stock != self.config.stock
            || field.config.spacing_mm != self.config.spacing_mm
        {
            return false;
        }
        if self
            .prefixes
            .iter()
            .any(|entry| entry.completed == completed)
        {
            return true;
        }
        self.retain_boundary(completed, field)
    }

    pub fn retained_height_bytes(&self) -> usize {
        let mut unique = HashSet::new();
        for entry in &self.prefixes {
            for tile in entry.tiles.values() {
                unique.insert(tile.as_ptr() as usize);
            }
        }
        unique.len().saturating_mul(TILE_BYTES)
    }

    pub fn retained_prefixes(&self) -> usize {
        self.prefixes.len()
    }

    /// Read only a complete NC result matching the actual ordered motion keys.
    /// A miss never runs the material solver or changes cache provenance.
    pub fn restore_matching_nc_output(
        &self,
        context: MaterialCacheContext,
        keys: &[MaterialOperationKey],
        spacing_mm: f64,
        completed: usize,
    ) -> Result<Option<SparseMaterial>, String> {
        if completed == 0
            || completed > keys.len()
            || context.domain != MaterialCacheDomain::Nc
            || self.context != context
            || self.config.spacing_mm != spacing_mm
            || !self.keys.starts_with(keys)
        {
            return Ok(None);
        }
        self.restore(completed)
    }

    /// Find a reusable input for the requested boundary. Prefix 0 is free.
    pub fn nearest_prefix(&self, completed: usize) -> Option<usize> {
        if completed > self.keys.len() {
            return None;
        }
        Some(
            self.prefixes
                .iter()
                .filter(|e| e.completed <= completed)
                .map(|e| e.completed)
                .max()
                .unwrap_or(0),
        )
    }

    /// Material at exactly this boundary, not a silently substituted earlier
    /// state. Returned tiles are shared COW; caller owns this working state.
    /// It is an operation-mode field, not a seekable playback baseline yet.
    pub fn restore(&self, completed: usize) -> Result<Option<SparseMaterial>, String> {
        if completed > self.keys.len() {
            return Ok(None);
        }
        let mut field = SparseMaterial::new(self.config)?;
        if completed != 0 {
            let Some(entry) = self.prefixes.iter().find(|e| e.completed == completed) else {
                return Ok(None);
            };
            field.tiles = entry.tiles.clone();
            field.dirty_tiles.extend(field.tiles.keys().copied());
            field.operation_mode = true;
        }
        Ok(Some(field))
    }

    /// Compute one complete operation from an exact retained boundary. The
    /// caller guarantees cutter and segments match the synchronized key at
    /// `completed` (zero-based operation index). Failure/cancellation leaves
    /// the cache unchanged. If retention is impossible, return the valid
    /// working result with `retained == false`, rather than treating a cache
    /// miss as a geometry failure. No partial material is cached.
    pub fn calculate_next(
        &mut self,
        completed: usize,
        cutter: CutterSpec,
        segments: &[CutSegment],
        cancel: &AtomicBool,
        progress: &AtomicUsize,
    ) -> Result<(SparseMaterial, bool), String> {
        if completed >= self.keys.len() {
            return Err("Operacion fuera de la cache sincronizada".into());
        }
        if cancel.load(Ordering::Relaxed) {
            return Err("Operacion cancelada".into());
        }
        if segments.segments_empty() {
            return Err("Operacion sin movimientos".into());
        }
        if let Some(field) = self.restore(completed + 1)? {
            progress.store(segments.segment_count(), Ordering::Relaxed);
            return Ok((field, true));
        }
        let mut field = self
            .restore(completed)?
            .ok_or("Material de entrada no retenido")?;
        field.apply_operation_with_cutter(cutter, segments, cancel, progress)?;
        if cancel.load(Ordering::Relaxed) {
            return Err("Operacion cancelada".into());
        }
        let retained = self.retain_boundary(completed + 1, &field);
        Ok((field, retained))
    }

    /// Resolve an exact boundary from a synchronized NC program. The working
    /// field survives retention misses: cache capacity is not a requirement
    /// for correctness. Complete boundaries alone are published.
    pub fn resolve_nc_prefix(
        &mut self,
        program: &MaterialProgram,
        completed: usize,
        cancel: &AtomicBool,
        progress: &AtomicUsize,
    ) -> Result<SparseMaterial, String> {
        self.resolve_nc_boundary(program, completed, cancel, progress, true)
    }

    /// Prepare a temporary playback baseline without publishing or evicting
    /// any completed material result, even if its input boundary was evicted.
    pub fn resolve_nc_playback_input(
        &mut self,
        program: &MaterialProgram,
        completed: usize,
        cancel: &AtomicBool,
        progress: &AtomicUsize,
    ) -> Result<SparseMaterial, String> {
        self.resolve_nc_boundary(program, completed, cancel, progress, false)
    }

    fn resolve_nc_boundary(
        &mut self,
        program: &MaterialProgram,
        completed: usize,
        cancel: &AtomicBool,
        progress: &AtomicUsize,
        retain_completed: bool,
    ) -> Result<SparseMaterial, String> {
        let spans = program.intervals();
        let segments = program.segments();
        if self.context.domain != MaterialCacheDomain::Nc
            || program.operation_count() > self.keys.len()
            || completed > program.operation_count()
        {
            return Err("Programa incompatible con la cache NC sincronizada".into());
        }
        let mut end = 0;
        for span in spans {
            if span.range.start != end
                || span.range.end <= end
                || span.range.end > segments.segment_count()
            {
                return Err("Intervalos de herramienta NC invalidos".into());
            }
            span.cutter.validate()?;
            end = span.range.end;
        }
        if end != segments.segment_count() {
            return Err("Intervalos NC incompletos".into());
        }
        if cancel.load(Ordering::Relaxed) {
            return Err("Operacion cancelada".into());
        }
        let start = self.nearest_prefix(completed).ok_or("Limite NC invalido")?;
        let mut field = self.restore(start)?.ok_or("Prefijo NC no disponible")?;
        let boundary = |n: usize| -> Result<usize, String> {
            if n == 0 {
                Ok(0)
            } else {
                program
                    .operation_range(n - 1)
                    .map(|range| range.end)
                    .ok_or_else(|| "Limite NC fuera de rango".into())
            }
        };
        let total = boundary(completed)?;
        progress.store(boundary(start)?, Ordering::Relaxed);
        for index in start..completed {
            let range = program
                .operation_range(index)
                .ok_or("Operacion NC fuera de rango")?;
            // Publish only after every cutter subrange of this operation succeeds.
            // The standard CAM entry now uses the destination cutter.
            let mut cursor = range.start;
            for span in spans {
                let a = range.start.max(span.range.start);
                let b = range.end.min(span.range.end);
                if a >= b {
                    continue;
                }
                if a != cursor || cancel.load(Ordering::Relaxed) {
                    return Err("Intervalo NC incompleto o cancelado".into());
                }
                let local = AtomicUsize::new(0);
                field.apply_operation_with_cutter_progress(
                    span.cutter,
                    segments.range(a..b).ok_or("Intervalo NC fuera de rango")?,
                    cancel,
                    &local,
                )?;
                cursor = b;
                progress.store(b, Ordering::Relaxed);
            }
            if cursor != range.end || cancel.load(Ordering::Relaxed) {
                return Err("Operacion NC incompleta o cancelada".into());
            }
            if retain_completed {
                self.retain_boundary(index + 1, &field);
            }
        }
        progress.store(total, Ordering::Relaxed);
        Ok(field)
    }

    fn retain_boundary(&mut self, completed: usize, field: &SparseMaterial) -> bool {
        // A single state that exceeds retention must not evict useful entries.
        if field.tiles.len().saturating_mul(TILE_BYTES) > self.retention_bytes {
            return false;
        }
        self.prefixes.retain(|e| e.completed != completed);
        self.prefixes.push(CachedMaterialPrefix {
            completed,
            tiles: field.tiles.clone(),
        });
        // Prefer the newly computed boundary, then the deepest older prefixes.
        // Dropping references releases only blocks no longer shared elsewhere.
        while self.prefixes.len() > self.max_prefixes
            || self.retained_height_bytes() > self.retention_bytes
        {
            let victim = self
                .prefixes
                .iter()
                .enumerate()
                .filter(|(_, e)| e.completed != completed)
                .min_by_key(|(_, e)| e.completed)
                .map(|(i, _)| i)
                .expect("New boundary fits retention by itself");
            self.prefixes.remove(victim);
        }
        true
    }
}

impl SparseMaterial {
    pub fn new(config: SparseConfig) -> Result<Self, String> {
        config.stock.validate()?;
        config.cutter.validate()?;
        if !config.spacing_mm.is_finite() || config.spacing_mm <= 0.0 {
            return Err("Resolucion espacial invalida".into());
        }
        if config.checkpoint_every == 0
            || config.max_checkpoints == 0
            || config.height_budget_mib == 0
        {
            return Err("Configuracion de checkpoints o presupuesto invalida".into());
        }
        let mut cells = [0; 2];
        let mut spacing = [0.0; 2];
        for axis in 0..2 {
            let intervals = (config.stock.size_mm[axis] / config.spacing_mm).ceil();
            if !intervals.is_finite() || intervals < 1.0 || intervals >= MAX_CELLS_PER_AXIS as f64 {
                return Err("Tamano de malla fuera del rango permitido".into());
            }
            cells[axis] = intervals as usize + 1;
            spacing[axis] = config.stock.size_mm[axis] / (cells[axis] - 1) as f64;
        }
        Ok(Self {
            config,
            cells,
            spacing,
            tiles: HashMap::new(),
            dirty_tiles: HashSet::new(),
            snapshots: Vec::new(),
            playback_base: None,
            cursor: 0.0,
            replayed_moves: 0,
            operation_mode: false,
            playback_cut_masks: Vec::new(),
            playback_move_parts: None,
        })
    }

    /// Calcula un unico resultado final sin snapshots ni rebobinado NC.
    /// Solo publica el resultado cuando TODOS los movimientos han terminado.
    /// El avance se informa por movimiento; no se presenta una pieza parcial.
    pub fn calculate_final(
        &mut self,
        segments: &[CutSegment],
        cancel: &AtomicBool,
        progress: &AtomicUsize,
    ) -> Result<(), String> {
        self.calculate_final_progress(segments, cancel, progress)
    }

    fn calculate_final_progress(
        &mut self,
        segments: impl SegmentRead,
        cancel: &AtomicBool,
        progress: &dyn SweepProgress,
    ) -> Result<(), String> {
        if self.playback_base.is_some()
            || self.operation_mode
            || self.cursor != 0.0
            || !self.tiles.is_empty()
        {
            return Err("El calculo final requiere un bruto nuevo".into());
        }
        if segments.segment_count() > MAX_SIM_MOVES {
            return Err("El programa NC excede el limite de movimientos".into());
        }
        if std::env::var_os("LAGUCAM_HEIGHTFIELD_PASS_DIAG").is_some_and(|v| v == "1") {
            let start = std::time::Instant::now();
            let s = hf_classify_passes(segments, cancel)?;
            let compatible = s.moves[0] + s.moves[1];
            let percent = 100.0 * compatible as f64 / segments.segment_count().max(1) as f64;
            eprintln!(
                "[HF PASSES] seconds={:.6} moves={} min_segments={} x_passes={} y_passes={} x_moves={} y_moves={} x_reverse={} y_reverse={} x_longest={} y_longest={} short_moves={} other_moves={} rapid_moves={} compatible={} compatible_pct={percent:.4}",
                start.elapsed().as_secs_f64(),
                segments.segment_count(),
                HF_MIN_PASS_SEGMENTS,
                s.passes[0],
                s.passes[1],
                s.moves[0],
                s.moves[1],
                s.reverse_passes[0],
                s.reverse_passes[1],
                s.longest[0],
                s.longest[1],
                s.short_moves,
                s.other_moves,
                s.rapid_moves,
                compatible
            );
        }
        // Tiled calculation is the normal path; explicit 0 retains the
        // chronological reference. Small programs avoid index construction.
        let tiled_mode = std::env::var("LAGUCAM_HEIGHTFIELD_TILED").unwrap_or_default();
        let automatic = tiled_mode != "0" && tiled_mode != "1";
        if tiled_mode == "1" || (automatic && segments.segment_count() >= HF_MIN_AUTO_MOVES) {
            match self.calculate_final_tiled(segments, cancel, progress) {
                Ok(()) => return Ok(()),
                // The indexed candidate is private until success. Only known
                // resource limits may select the chronological fallback.
                Err(error) if automatic && hf_index_resource_limit(&error) => {
                    if cancel.load(Ordering::Relaxed) {
                        return Err("Calculo final cancelado".into());
                    }
                    eprintln!("[HF SELECT] algorithm=sequential reason={error}");
                }
                Err(error) => return Err(error),
            }
        } else {
            eprintln!(
                "[HF SELECT] algorithm=sequential reason=small_or_explicit moves={}",
                segments.segment_count()
            );
        }
        // Also keep the chronological path transactional on failure.
        let mut candidate = Self::new(self.config)?;
        candidate.calculate_final_sequential(segments, cancel, progress)?;
        *self = candidate;
        Ok(())
    }

    fn calculate_final_sequential(
        &mut self,
        segments: impl SegmentRead,
        cancel: &AtomicBool,
        progress: &dyn SweepProgress,
    ) -> Result<(), String> {
        let enabled = std::env::var_os("LAGUCAM_HEIGHTFIELD_DIAG").is_some_and(|v| v == "1");
        let mut diag = enabled.then(FinalDiagnostics::default);
        let prune = !std::env::var_os("LAGUCAM_HEIGHTFIELD_NO_PRUNE").is_some_and(|v| v == "1");
        let spatial =
            prune && !std::env::var_os("LAGUCAM_HEIGHTFIELD_NO_SPATIAL").is_some_and(|v| v == "1");
        let start = std::time::Instant::now();
        if enabled {
            eprintln!(
                "[HF START] cutter={:?} stock={:?} cells={:?} spacing_mm={:?} moves={}",
                self.config.cutter,
                self.config.stock,
                self.cells,
                self.spacing,
                segments.segment_count()
            );
        }
        progress.store(0, Ordering::Relaxed);
        for (index, segment) in segments.segment_iter().enumerate() {
            if cancel.load(Ordering::Relaxed) {
                return Err("Calculo final cancelado".into());
            }
            self.apply_profiled(&segment, 0.0, 1.0, diag.as_mut(), prune, spatial)?;
            progress.store(index + 1, Ordering::Relaxed);
            if (index + 1) % 64 == 0 {
                let tick = enabled.then(std::time::Instant::now);
                self.trim_snapshots()?;
                if let (Some(d), Some(t)) = (diag.as_mut(), tick) {
                    d.budget_time += t.elapsed();
                }
            }
        }
        if cancel.load(Ordering::Relaxed) {
            return Err("Calculo final cancelado".into());
        }
        self.cursor = segments.segment_count() as f64;
        self.replayed_moves = segments.segment_count();
        let tick = enabled.then(std::time::Instant::now);
        self.trim_snapshots()?;
        if let (Some(mut d), Some(t)) = (diag, tick) {
            d.budget_time += t.elapsed();
            let elapsed = start.elapsed().as_secs_f64();
            let estimated_optimizer_s = if d.optimizer_samples == 0 {
                0.0
            } else {
                d.optimizer_sample_time.as_secs_f64() * d.optimizer_calls as f64
                    / d.optimizer_samples as f64
            };
            eprintln!(
                "[HF FINAL] seconds={elapsed:.6} moves={} candidates={} updates={} optimizer_calls={} optimizer_pruned={} prune={prune} spatial={spatial} optimizer_samples={} optimizer_estimated_s={estimated_optimizer_s:.6} budget_s={:.6} tiles={} height_bytes={} spatial_groups={} spatial_groups_pruned={} spatial_candidates_pruned={}",
                segments.segment_count(),
                d.candidates,
                d.updates,
                d.optimizer_calls,
                d.optimizer_pruned,
                d.optimizer_samples,
                d.budget_time.as_secs_f64(),
                self.tiles.len(),
                self.height_bytes(),
                d.spatial_groups,
                d.spatial_groups_pruned,
                d.spatial_candidates_pruned
            );
            // Hash the exact f32 height bits, including tile keys, in a stable order.
            // Outside the timed sweep; for A/B diagnostics, not a security hash.
            eprintln!("[HF HASH] fnv64={:016x}", self.height_fingerprint());
        }
        Ok(())
    }
    /// Index by tile. The same sweep and global sample coordinates are used
    /// by the general and monotone paths.
    fn calculate_final_tiled(
        &mut self,
        segments: impl SegmentRead,
        cancel: &AtomicBool,
        progress: &dyn SweepProgress,
    ) -> Result<(), String> {
        let hierarchical =
            !std::env::var_os("LAGUCAM_HEIGHTFIELD_HIERARCHY").is_some_and(|v| v == "0");
        self.calculate_final_tiled_impl(segments, cancel, progress, hierarchical)
    }

    fn calculate_final_tiled_impl(
        &mut self,
        segments: impl SegmentRead,
        cancel: &AtomicBool,
        progress: &dyn SweepProgress,
        hierarchical: bool,
    ) -> Result<(), String> {
        let workers = std::env::var("LAGUCAM_HEIGHTFIELD_THREADS")
            .ok()
            .and_then(|v| v.parse::<usize>().ok())
            .unwrap_or_else(|| std::thread::available_parallelism().map_or(1, |n| n.get()))
            .clamp(1, 8);
        let mode = std::env::var("LAGUCAM_HEIGHTFIELD_MONOTONE").unwrap_or_default();
        let (hybrid, verify) =
            hf_select_monotone(self.config.cutter.shape, segments, cancel, &mode)?;
        eprintln!(
            "[HF SELECT] algorithm={} moves={} requested_workers={workers} hierarchical={hierarchical} verify={verify}",
            if hybrid {
                "hybrid"
            } else if hierarchical {
                "bvh"
            } else {
                "tiled"
            },
            segments.segment_count()
        );
        if hybrid {
            self.calculate_final_tiled_experiment(
                segments,
                cancel,
                progress,
                hierarchical,
                workers,
                true,
                verify,
            )
        } else {
            self.calculate_final_tiled_workers(segments, cancel, progress, hierarchical, workers)
        }
    }

    fn calculate_final_tiled_workers(
        &mut self,
        segments: impl SegmentRead,
        cancel: &AtomicBool,
        progress: &dyn SweepProgress,
        hierarchical: bool,
        requested_workers: usize,
    ) -> Result<(), String> {
        self.calculate_final_tiled_mode(
            segments,
            cancel,
            progress,
            hierarchical,
            requested_workers,
            false,
        )
    }

    fn calculate_final_tiled_mode(
        &mut self,
        segments: impl SegmentRead,
        cancel: &AtomicBool,
        progress: &dyn SweepProgress,
        hierarchical: bool,
        requested_workers: usize,
        hybrid: bool,
    ) -> Result<(), String> {
        self.calculate_final_tiled_experiment(
            segments,
            cancel,
            progress,
            hierarchical,
            requested_workers,
            hybrid,
            true,
        )
    }

    fn calculate_final_tiled_experiment(
        &mut self,
        segments: impl SegmentRead,
        cancel: &AtomicBool,
        progress: &dyn SweepProgress,
        hierarchical: bool,
        requested_workers: usize,
        hybrid: bool,
        verify: bool,
    ) -> Result<(), String> {
        if self.playback_base.is_some()
            || self.operation_mode
            || self.cursor != 0.0
            || !self.tiles.is_empty()
            || segments.segment_count() > MAX_SIM_MOVES
        {
            return Err("Estado inicial o longitud NC invalida".into());
        }
        progress.store(0, Ordering::Relaxed);
        if cancel.load(Ordering::Relaxed) {
            return Err("Calculo final cancelado".into());
        }
        let start = std::time::Instant::now();
        let enabled = std::env::var_os("LAGUCAM_HEIGHTFIELD_DIAG").is_some_and(|v| v == "1");
        let prune = !std::env::var_os("LAGUCAM_HEIGHTFIELD_NO_PRUNE").is_some_and(|v| v == "1");
        let spatial =
            prune && !std::env::var_os("LAGUCAM_HEIGHTFIELD_NO_SPATIAL").is_some_and(|v| v == "1");
        let stock = self.config.stock;
        let r = self.config.cutter.nominal_profile()?.radius();
        // Bound index payload separately from height storage. HashMap and Vec
        // metadata/allocator overhead are not included in this payload limit.
        const MAX_INDEX_BYTES: usize = 128 * 1024 * 1024;
        const MAX_INDEX_TILES: usize = 65_536;
        let mut index: HashMap<Key, Vec<u32>> = HashMap::new();
        let mut refs = 0usize;
        let mut index_bytes = 0usize;
        let cell = |axis: usize, p: f64, upper: bool| {
            let q = ((p - stock.min_mm[axis]) / self.spacing[axis])
                .clamp(0.0, (self.cells[axis] - 1) as f64);
            if upper {
                q.ceil() as usize
            } else {
                q.floor() as usize
            }
        };
        for (i, segment) in segments.segment_iter().enumerate() {
            if cancel.load(Ordering::Relaxed) {
                return Err("Indice NC cancelado".into());
            }
            let a = segment.from_model_mm;
            let delta: [f64; 3] = std::array::from_fn(|j| segment.to_model_mm[j] - a[j]);
            let b: [f64; 3] = std::array::from_fn(|j| a[j] + delta[j]);
            if a.iter()
                .chain(delta.iter())
                .chain(b.iter())
                .any(|v| !v.is_finite())
            {
                return Err(format!(
                    "Linea {}: movimiento NC no finito",
                    segment.nc_line
                ));
            }
            if a[2].min(b[2]) >= stock.min_mm[2] + stock.size_mm[2]
                || a[2].max(b[2]) + self.config.cutter.cutting_length_mm <= stock.min_mm[2]
            {
                continue;
            }
            let lo = [a[0].min(b[0]) - r, a[1].min(b[1]) - r];
            let hi = [a[0].max(b[0]) + r, a[1].max(b[1]) + r];
            if lo.iter().chain(hi.iter()).any(|v| !v.is_finite()) {
                return Err("Limites del indice NC no finitos".into());
            }
            if (0..2).any(|j| hi[j] < stock.min_mm[j] || lo[j] > stock.min_mm[j] + stock.size_mm[j])
            {
                continue;
            }
            let id = u32::try_from(i).map_err(|_| "Indice NC fuera de rango")?;
            for ty in cell(1, lo[1], false) / TILE..=cell(1, hi[1], true) / TILE {
                for tx in cell(0, lo[0], false) / TILE..=cell(0, hi[0], true) / TILE {
                    if cancel.load(Ordering::Relaxed) {
                        return Err("Indice NC cancelado".into());
                    }
                    let key = (tx, ty);
                    if !index.contains_key(&key) {
                        if index.len() >= MAX_INDEX_TILES {
                            return Err("Demasiados tiles en indice NC experimental".into());
                        }
                        index
                            .try_reserve(1)
                            .map_err(|_| "Memoria insuficiente para indice NC")?;
                    }
                    let list = index.entry(key).or_default();
                    if list.len() == list.capacity() {
                        let old = list.capacity();
                        let grow = old.max(4);
                        let target = old.checked_add(grow).ok_or("Indice NC demasiado grande")?;
                        if index_bytes.saturating_add(grow * 4) > MAX_INDEX_BYTES {
                            return Err("Indice NC supera 128 MiB de referencias".into());
                        }
                        list.try_reserve_exact(target - list.len())
                            .map_err(|_| "Memoria insuficiente para referencias NC")?;
                        index_bytes = index_bytes.saturating_add((list.capacity() - old) * 4);
                        if index_bytes > MAX_INDEX_BYTES {
                            return Err("Indice NC supera 128 MiB de referencias".into());
                        }
                    }
                    list.push(id);
                    refs += 1;
                }
            }
        }
        let index_s = start.elapsed().as_secs_f64();
        if enabled {
            eprintln!(
                "[HF INDEX] seconds={index_s:.6} moves={} tiles={} refs={refs} index_payload_bytes={index_bytes}",
                segments.segment_count(),
                index.len()
            );
        }
        let mut keys: Vec<_> = index.keys().copied().collect();
        keys.sort_unstable();
        let mut candidate = Self::new(self.config)?;
        let mut diag = enabled.then(FinalDiagnostics::default);
        let done = AtomicUsize::new(0);
        let mut tree_stats = HfTreeStats {
            effective_radius: !std::env::var_os("LAGUCAM_HEIGHTFIELD_NO_EFFECTIVE_RADIUS")
                .is_some_and(|v| v == "1"),
            ..HfTreeStats::default()
        };
        // Every indexed tile may allocate one height block. If the worst case
        // exceeds the height budget, retain the original sparse serial path.
        // This budget does not include index/BVH scratch or allocator metadata.
        let target_workers = requested_workers.clamp(1, 8).min(keys.len().max(1));
        // Reserve one additional reference tile per concurrent verifier.
        let extra = if hybrid && verify { target_workers } else { 0 };
        let budget_fallback =
            keys.len().saturating_add(extra).saturating_mul(TILE_BYTES) > self.budget_bytes();
        let workers = if budget_fallback { 1 } else { target_workers };
        let mut mono_stats = HfMonotoneStats::default();
        let sweep_start = std::time::Instant::now();
        if workers == 1 {
            for key in keys {
                if candidate
                    .tiles
                    .len()
                    .saturating_add(1)
                    .saturating_mul(TILE_BYTES)
                    > self.budget_bytes()
                {
                    return Err("Presupuesto de alturas insuficiente para calculo por tiles".into());
                }
                candidate.hf_dispatch_tile(
                    key,
                    &index[&key],
                    segments,
                    cancel,
                    &mut diag,
                    hierarchical,
                    prune,
                    spatial,
                    &mut tree_stats,
                    &done,
                    refs,
                    progress,
                    hybrid,
                    verify,
                    &mut mono_stats,
                )?;
            }
        } else {
            // Schedule heavier tiles first, then dynamically claim remaining
            // jobs. A tile belongs to exactly one worker for the entire sweep.
            keys.sort_unstable_by(|a, b| index[b].len().cmp(&index[a].len()).then(a.cmp(b)));
            let next = AtomicUsize::new(0);
            let abort = AtomicBool::new(false);
            let config = self.config;
            let effective_radius = tree_stats.effective_radius;
            std::thread::scope(|scope| -> Result<(), String> {
                let mut handles = Vec::with_capacity(workers);
                let mut error = None;
                for _ in 0..workers {
                    let (keys, index, next, abort, done) = (&keys, &index, &next, &abort, &done);
                    let spawn = std::thread::Builder::new().spawn_scoped(scope, move || {
                        let result = (|| -> Result<_, String> {
                            let mut local = Self::new(config)?;
                            let mut local_diag = enabled.then(FinalDiagnostics::default);
                            let mut stats = HfTreeStats {
                                effective_radius,
                                ..HfTreeStats::default()
                            };
                            let mut mono = HfMonotoneStats::default();
                            loop {
                                if abort.load(Ordering::Relaxed) {
                                    break;
                                }
                                if cancel.load(Ordering::Relaxed) {
                                    return Err("Calculo final cancelado".into());
                                }
                                let i = next.fetch_add(1, Ordering::Relaxed);
                                let Some(&key) = keys.get(i) else {
                                    break;
                                };
                                local.hf_dispatch_tile(
                                    key,
                                    &index[&key],
                                    segments,
                                    cancel,
                                    &mut local_diag,
                                    hierarchical,
                                    prune,
                                    spatial,
                                    &mut stats,
                                    done,
                                    refs,
                                    progress,
                                    hybrid,
                                    verify,
                                    &mut mono,
                                )?;
                            }
                            Ok((local, local_diag, stats, mono))
                        })();
                        if result.is_err() {
                            abort.store(true, Ordering::Relaxed);
                        }
                        result
                    });
                    match spawn {
                        Ok(handle) => handles.push(handle),
                        Err(e) => {
                            abort.store(true, Ordering::Relaxed);
                            error = Some(format!("No se pudo iniciar trabajador Heightfield: {e}"));
                            break;
                        }
                    }
                }
                // Join every worker even after an error. Move Arc blocks; do not
                // clone heights. All merged state remains private until success.
                for handle in handles {
                    match handle.join() {
                        Ok(Ok((local, local_diag, stats, mono))) => {
                            if error.is_none() {
                                candidate.tiles.extend(local.tiles);
                                candidate.dirty_tiles.extend(local.dirty_tiles);
                                if let (Some(a), Some(b)) = (diag.as_mut(), local_diag) {
                                    a.merge(b);
                                }
                                mono_stats.merge(mono);
                                tree_stats.nodes += stats.nodes;
                                tree_stats.pruned_nodes += stats.pruned_nodes;
                                tree_stats.pruned_refs += stats.pruned_refs;
                                tree_stats.leaf_calls += stats.leaf_calls;
                                tree_stats.fallback_tiles += stats.fallback_tiles;
                            }
                        }
                        Ok(Err(e)) => {
                            abort.store(true, Ordering::Relaxed);
                            if error.is_none() {
                                error = Some(e);
                            }
                        }
                        Err(_) => {
                            abort.store(true, Ordering::Relaxed);
                            if error.is_none() {
                                error = Some("Fallo de trabajador Heightfield".into());
                            }
                        }
                    }
                }
                if let Some(e) = error {
                    return Err(e);
                }
                Ok(())
            })?;
        }
        if done.load(Ordering::Relaxed) != refs {
            return Err("Calculo final incompleto".into());
        }
        if enabled {
            eprintln!(
                "[HF THREADS] requested={} workers={} tiles={} budget_fallback={} sweep_s={:.6}",
                requested_workers,
                workers,
                index.len(),
                budget_fallback,
                sweep_start.elapsed().as_secs_f64()
            );
        }
        if cancel.load(Ordering::Relaxed) {
            return Err("Calculo final cancelado".into());
        }
        candidate.trim_snapshots()?;
        candidate.cursor = segments.segment_count() as f64;
        candidate.replayed_moves = segments.segment_count();
        if let Some(d) = diag {
            if hierarchical {
                eprintln!(
                    "[HF TREE] nodes={} pruned_nodes={} pruned_refs={} leaf_calls={} fallback_tiles={}",
                    tree_stats.nodes,
                    tree_stats.pruned_nodes,
                    tree_stats.pruned_refs,
                    tree_stats.leaf_calls,
                    tree_stats.fallback_tiles
                );
                eprintln!(
                    "[HF RADIUS] enabled={} narrowed_calls={} candidates_pruned={}",
                    tree_stats.effective_radius,
                    d.effective_radius_calls,
                    d.effective_radius_candidates_pruned
                );
            }
            eprintln!(
                "[HF TILED] seconds={:.6} index_s={index_s:.6} moves={} refs={refs} candidates={} updates={} optimizer_calls={} optimizer_pruned={} spatial_candidates_pruned={} height_bytes={}",
                start.elapsed().as_secs_f64(),
                segments.segment_count(),
                d.candidates,
                d.updates,
                d.optimizer_calls,
                d.optimizer_pruned,
                d.spatial_candidates_pruned,
                candidate.height_bytes()
            );
            eprintln!("[HF HASH] fnv64={:016x}", candidate.height_fingerprint());
        }
        if hybrid {
            eprintln!(
                "[HF MONOTONE THREADS] requested={requested_workers} workers={workers} budget_fallback={budget_fallback} sweep_wall_s={:.6}",
                sweep_start.elapsed().as_secs_f64()
            );
            let s = &mono_stats;
            let speedup = if verify && s.hybrid_s > 0.0 {
                s.reference_s / s.hybrid_s
            } else {
                0.0
            };
            eprintln!(
                "[HF MONOTONE PERF] moves={} index_s={index_s:.6} hybrid_s={:.6} reference_s={:.6} compare_s={:.6} speedup={speedup:.4} total_s={:.6} reference_diag={enabled} workers={workers} verify={verify} timing=worker_sum",
                segments.segment_count(),
                s.hybrid_s,
                s.reference_s,
                s.compare_s,
                start.elapsed().as_secs_f64()
            );
            eprintln!(
                "[HF MONOTONE WORK] runs={} run_refs={} general_refs={} run_fallbacks={} rows={} rows_pruned={} row_fallbacks={} candidate_calls={} refs={refs}",
                s.runs,
                s.run_refs,
                s.general_refs,
                s.run_fallbacks,
                s.rows,
                s.rows_pruned,
                s.row_fallbacks,
                s.calls
            );
            eprintln!(
                "[HF MONOTONE BLOCKS] tested={} pruned={} samples_pruned={}",
                s.blocks_tested, s.blocks_pruned, s.block_samples_pruned
            );
            eprintln!(
                "[HF MONOTONE CHECK] compared_tiles={} budget_tiles={} compared_slots={} different_tiles={} different_bits={} lower_samples={} higher_samples={} max_error_mm={:.12} published_reference_equivalent={verify}",
                s.compared_tiles,
                s.budget_tiles,
                s.compared_slots,
                s.different_tiles,
                s.different_bits,
                s.lower_samples,
                s.higher_samples,
                s.max_error_mm
            );
            eprintln!(
                "[HF MONOTONE HASH] fnv64={:016x}",
                candidate.height_fingerprint()
            );
        }
        *self = candidate;
        progress.store(segments.segment_count(), Ordering::Relaxed);
        Ok(())
    }

    // One dispatch path for serial and parallel execution. Each tile belongs
    // to one worker; verification remains private until comparison completes.
    #[allow(clippy::too_many_arguments)]
    fn hf_dispatch_tile(
        &mut self,
        key: Key,
        ids: &[u32],
        segments: impl SegmentRead,
        cancel: &AtomicBool,
        diag: &mut Option<FinalDiagnostics>,
        hierarchical: bool,
        prune: bool,
        spatial: bool,
        tree_stats: &mut HfTreeStats,
        done: &AtomicUsize,
        refs: usize,
        progress: &dyn SweepProgress,
        hybrid: bool,
        verify: bool,
        mono: &mut HfMonotoneStats,
    ) -> Result<(), String> {
        if hybrid
            && self
                .tiles
                .len()
                .saturating_add(if verify { 2 } else { 1 })
                .saturating_mul(TILE_BYTES)
                <= self.budget_bytes()
        {
            let tick = std::time::Instant::now();
            self.hf_monotone_tile(
                key,
                ids,
                segments,
                cancel,
                hierarchical,
                prune,
                spatial,
                tree_stats.effective_radius,
                mono,
            )?;
            mono.hybrid_s += tick.elapsed().as_secs_f64();
            if verify {
                let tick = std::time::Instant::now();
                let mut reference = Self::new(self.config)?;
                reference.hf_calculate_tile(
                    key,
                    ids,
                    segments,
                    cancel,
                    diag,
                    hierarchical,
                    prune,
                    spatial,
                    tree_stats,
                    done,
                    refs,
                    progress,
                )?;
                mono.reference_s += tick.elapsed().as_secs_f64();
                let tick = std::time::Instant::now();
                self.hf_verify_monotone_tile(&mut reference, key, mono);
                mono.compare_s += tick.elapsed().as_secs_f64();
            } else {
                let completed = done.fetch_add(ids.len(), Ordering::Relaxed) + ids.len();
                let scaled = ((completed as u128 * segments.segment_count() as u128)
                    / refs.max(1) as u128) as usize;
                progress.fetch_max(
                    scaled.min(segments.segment_count().saturating_sub(1)),
                    Ordering::Relaxed,
                );
            }
        } else {
            if hybrid {
                mono.budget_tiles += 1;
            }
            let tick = std::time::Instant::now();
            self.hf_calculate_tile(
                key,
                ids,
                segments,
                cancel,
                diag,
                hierarchical,
                prune,
                spatial,
                tree_stats,
                done,
                refs,
                progress,
            )?;
            if hybrid {
                mono.reference_s += tick.elapsed().as_secs_f64();
            }
        }
        Ok(())
    }

    // Shared tile kernel for serial and parallel final calculations.
    #[allow(clippy::too_many_arguments)]
    fn hf_calculate_tile(
        &mut self,
        key: Key,
        ids: &[u32],
        segments: impl SegmentRead,
        cancel: &AtomicBool,
        diag: &mut Option<FinalDiagnostics>,
        hierarchical: bool,
        prune: bool,
        spatial: bool,
        stats: &mut HfTreeStats,
        done: &AtomicUsize,
        refs: usize,
        progress: &dyn SweepProgress,
    ) -> Result<(), String> {
        if cancel.load(Ordering::Relaxed) {
            return Err("Calculo final cancelado".into());
        }
        let advance = |n: usize| {
            let completed = done.fetch_add(n, Ordering::Relaxed) + n;
            let scaled = ((completed as u128 * segments.segment_count() as u128)
                / refs.max(1) as u128) as usize;
            // Another worker may publish a later value before this one.
            progress.fetch_max(
                scaled.min(segments.segment_count().saturating_sub(1)),
                Ordering::Relaxed,
            );
        };
        let rect = (
            key.0 * TILE,
            key.0 * TILE + TILE - 1,
            key.1 * TILE,
            key.1 * TILE + TILE - 1,
        );
        if hierarchical && prune && ids.len() <= HF_MAX_LOCAL_REFS {
            self.hf_tree_tile(key, ids, segments, cancel, diag, spatial, stats)?;
            advance(ids.len());
        } else {
            if hierarchical {
                stats.fallback_tiles += 1;
            }
            // Preserve responsive progress without atomics for every reference.
            let mut pending = 0;
            for &id in ids {
                if cancel.load(Ordering::Relaxed) {
                    return Err("Calculo final cancelado".into());
                }
                self.apply_profiled_region(
                    &segments.segment_at(id as usize),
                    0.0,
                    1.0,
                    diag.as_mut(),
                    prune,
                    spatial,
                    Some(rect),
                    None,
                )?;
                pending += 1;
                if pending == 256 {
                    advance(pending);
                    pending = 0;
                }
            }
            if pending != 0 {
                advance(pending);
            }
        }
        Ok(())
    }

    // Experimental serial hybrid, with optional external tile verification.
    // The existing index supplies original NC ids in chronological order.
    fn hf_monotone_tile(
        &mut self,
        key: Key,
        ids: &[u32],
        segments: impl SegmentRead,
        cancel: &AtomicBool,
        hierarchical: bool,
        prune: bool,
        spatial: bool,
        effective_radius: bool,
        stats: &mut HfMonotoneStats,
    ) -> Result<(), String> {
        let profile = self.config.cutter.nominal_profile()?;
        let stock = self.config.stock;
        let top = stock.size_mm[2] as f32;
        let r = profile.radius();
        let lo = [key.0 * TILE, key.1 * TILE];
        let hi = [
            (lo[0] + TILE - 1).min(self.cells[0] - 1),
            (lo[1] + TILE - 1).min(self.cells[1] - 1),
        ];
        let rect = (lo[0], hi[0], lo[1], hi[1]);
        let mut runs = Vec::new();
        let mut general = Vec::new();
        runs.try_reserve_exact(ids.len() / HF_MIN_PASS_SEGMENTS)
            .map_err(|_| "Memoria insuficiente para pasadas locales")?;
        general
            .try_reserve_exact(ids.len())
            .map_err(|_| "Memoria insuficiente para movimientos generales")?;
        let mut i = 0;
        while i < ids.len() {
            if cancel.load(Ordering::Relaxed) {
                return Err("Calculo final cancelado".into());
            }
            let start = i;
            let m = &segments.segment_at(ids[i] as usize);
            let Some((axis, reverse)) = hf_pass_direction(m) else {
                general.push(ids[i]);
                i += 1;
                continue;
            };
            let mut z_min =
                (m.from_model_mm[2] - stock.min_mm[2]).min(m.to_model_mm[2] - stock.min_mm[2]);
            i += 1;
            while i < ids.len()
                && ids[i - 1].checked_add(1) == Some(ids[i])
                && segments.segment_at(ids[i - 1] as usize).to_model_mm
                    == segments.segment_at(ids[i] as usize).from_model_mm
                && hf_pass_direction(&segments.segment_at(ids[i] as usize)) == Some((axis, reverse))
            {
                if i % 256 == 0 && cancel.load(Ordering::Relaxed) {
                    return Err("Calculo final cancelado".into());
                }
                let m = &segments.segment_at(ids[i] as usize);
                z_min = z_min
                    .min(m.from_model_mm[2] - stock.min_mm[2])
                    .min(m.to_model_mm[2] - stock.min_mm[2]);
                i += 1;
            }
            if i - start >= HF_MIN_PASS_SEGMENTS {
                runs.push(HfMonoRun {
                    begin: start,
                    end: i,
                    axis,
                    reverse,
                    z_min,
                });
            } else {
                general.extend_from_slice(&ids[start..i]);
            }
        }
        // General motions still use the original tile kernel. No original
        // movement is modified, and every indexed reference is assigned once.
        stats.general_refs += general.len();
        if !general.is_empty() {
            let mut d = None;
            let mut tree = HfTreeStats {
                effective_radius,
                ..HfTreeStats::default()
            };
            let done = AtomicUsize::new(0);
            let progress = AtomicUsize::new(0);
            self.hf_calculate_tile(
                key,
                &general,
                segments,
                cancel,
                &mut d,
                hierarchical,
                prune,
                spatial,
                &mut tree,
                &done,
                general.len(),
                &progress,
            )?;
        }
        // Prepare fixed longitudinal bounds once per run. Rows can then
        // schedule runs by their own transverse contact lower bound.
        const MONO_BLOCK: usize = 16;
        const MONO_BLOCKS: usize = TILE.div_ceil(MONO_BLOCK);
        let block_prune = prune
            && !std::env::var_os("LAGUCAM_HEIGHTFIELD_NO_MONO_BLOCKS").is_some_and(|v| v == "1");
        let mut prepared = Vec::new();
        prepared
            .try_reserve_exact(runs.len())
            .map_err(|_| "Memoria insuficiente para cotas de pasadas")?;
        for run in runs {
            if cancel.load(Ordering::Relaxed) {
                return Err("Calculo final cancelado".into());
            }
            let axis = run.axis;
            let transverse = 1 - axis;
            let pass = &ids[run.begin..run.end];
            let a = segments.segment_at(pass[0] as usize).from_model_mm;
            let b = segments
                .segment_at(*pass.last().unwrap() as usize)
                .to_model_mm;
            let scale = a
                .iter()
                .chain(b.iter())
                .chain(stock.min_mm.iter())
                .chain(stock.size_mm.iter())
                .map(|v| v.abs())
                .fold(
                    r.max(profile.nominal_max_height().abs())
                        .max(run.z_min.abs())
                        .max(1.0),
                    f64::max,
                );
            let guard = 1e-6 + 256.0 * f64::EPSILON.sqrt() * scale;
            // Extreme coordinates or near-degenerate geometry: keep the
            // canonical general sweep rather than trusting a narrow bound.
            if !guard.is_finite() || guard >= r * 0.05 {
                stats.run_fallbacks += 1;
                stats.general_refs += pass.len();
                for &id in pass {
                    if cancel.load(Ordering::Relaxed) {
                        return Err("Calculo final cancelado".into());
                    }
                    self.apply_profiled_region(
                        &segments.segment_at(id as usize),
                        0.0,
                        1.0,
                        None,
                        prune,
                        spatial,
                        Some(rect),
                        None,
                    )?;
                }
                continue;
            }
            stats.runs += 1;
            stats.run_refs += pass.len();
            // Fixed longitudinal blocks; precompute a conservative local tip-Z
            // minimum once per run. Nominal radius, NOT an effective radius,
            // bounds the support, independent of transverse row or material.
            let n = hi[axis] - lo[axis] + 1;
            let blocks = n.div_ceil(MONO_BLOCK);
            let mut floors = [f64::INFINITY; MONO_BLOCKS];
            if block_prune {
                for &id in pass {
                    if cancel.load(Ordering::Relaxed) {
                        return Err("Calculo final cancelado".into());
                    }
                    let m = &segments.segment_at(id as usize);
                    let a = m.from_model_mm;
                    let b: [f64; 3] = std::array::from_fn(|j| a[j] + (m.to_model_mm[j] - a[j]));
                    let z = (a[2] - stock.min_mm[2]).min(b[2] - stock.min_mm[2]);
                    let left = a[axis].min(b[axis]) - r - guard;
                    let right = a[axis].max(b[axis]) + r + guard;
                    for block in 0..blocks {
                        let begin = lo[axis] + block * MONO_BLOCK;
                        let end = (begin + MONO_BLOCK - 1).min(hi[axis]);
                        let x0 = stock.min_mm[axis] + begin as f64 * self.spacing[axis];
                        let x1 = stock.min_mm[axis] + end as f64 * self.spacing[axis];
                        if left <= x1 && right >= x0 {
                            floors[block] = floors[block].min(z);
                        }
                    }
                }
            }
            prepared.push((run, a[transverse], guard, floors));
        }
        // Evaluate the lowest potential height first for each transverse row.
        // Ordering is a heuristic only; pruning still uses conservative bounds.
        // All original references remain assigned to exactly one path.
        let mut candidates = Vec::new();
        candidates
            .try_reserve_exact(prepared.len())
            .map_err(|_| "Memoria insuficiente para orden transversal")?;
        for axis in 0..2 {
            if !prepared.iter().any(|(run, _, _, _)| run.axis == axis) {
                continue;
            }
            let transverse = 1 - axis;
            let n = hi[axis] - lo[axis] + 1;
            let blocks = n.div_ceil(MONO_BLOCK);
            for k in lo[transverse]..=hi[transverse] {
                if cancel.load(Ordering::Relaxed) {
                    return Err("Calculo final cancelado".into());
                }
                let fixed = stock.min_mm[transverse] + k as f64 * self.spacing[transverse];
                let row_rect = if axis == 0 {
                    (lo[0], hi[0], k, k)
                } else {
                    (k, k, lo[1], hi[1])
                };
                let mut current = self.hf_rect_max(key, row_rect);
                candidates.clear();
                for (i, (run, position, guard, _)) in prepared.iter().enumerate() {
                    if run.axis != axis {
                        continue;
                    }
                    if i % 256 == 0 && cancel.load(Ordering::Relaxed) {
                        return Err("Calculo final cancelado".into());
                    }
                    let d = (fixed - *position).abs();
                    if d > r + *guard {
                        continue;
                    }
                    stats.rows += 1;
                    if current == 0.0 {
                        stats.rows_pruned += 1;
                        continue;
                    }
                    let h = profile
                        .height_at((d - *guard).max(0.0).min(r))
                        .ok_or("Perfil radial invalido")?;
                    let bound = run.z_min + h - *guard;
                    if prune && bound > current as f64 {
                        stats.rows_pruned += 1;
                        continue;
                    }
                    candidates.push((i, d, h, bound));
                }
                if prune {
                    candidates.sort_unstable_by(|a, b| a.3.total_cmp(&b.3).then(a.0.cmp(&b.0)));
                }
                for &(i, d, h, bound) in &candidates {
                    if cancel.load(Ordering::Relaxed) {
                        return Err("Calculo final cancelado".into());
                    }
                    if current == 0.0 || (prune && bound > current as f64) {
                        stats.rows_pruned += 1;
                        continue;
                    }
                    let (run, _, guard, floors) = &prepared[i];
                    let guard = *guard;
                    let pass = &ids[run.begin..run.end];
                    let mut row = HfMonoRow {
                        ids: pass,
                        segments,
                        profile: &profile,
                        cancel,
                        axis,
                        reverse: run.reverse,
                        first: lo[axis],
                        origin: stock.min_mm[axis],
                        spacing: self.spacing[axis],
                        fixed,
                        bottom: stock.min_mm[2],
                        top: stock.size_mm[2],
                        reach: ((r - d).max(0.0) * (r + d)).sqrt(),
                        guard,
                        values: [top; TILE],
                        calls: 0,
                    };
                    // Near disk tangency retain the general sweep. Else only
                    // skip a block if every point is already below its bound.
                    // Solve consecutive surviving blocks as one interval: this
                    // preserves monotone search across adjacent active blocks.
                    let mut solved = d < r - guard;
                    if solved && block_prune {
                        let mut active = [true; MONO_BLOCKS];
                        for block in 0..blocks {
                            let begin = lo[axis] + block * MONO_BLOCK;
                            let end = (begin + MONO_BLOCK - 1).min(hi[axis]);
                            let subrect = if axis == 0 {
                                (begin, end, k, k)
                            } else {
                                (k, k, begin, end)
                            };
                            let local_top = self.hf_rect_max(key, subrect);
                            let bound = floors[block] + h - guard;
                            stats.blocks_tested += 1;
                            if local_top == 0.0 || (bound.is_finite() && bound > local_top as f64) {
                                active[block] = false;
                                stats.blocks_pruned += 1;
                                stats.block_samples_pruned += (end - begin + 1) as u64;
                            }
                        }
                        let mut block = 0;
                        while block < blocks {
                            if !active[block] {
                                block += 1;
                                continue;
                            }
                            let begin = block;
                            while block < blocks && active[block] {
                                block += 1;
                            }
                            if !row.solve_range(begin * MONO_BLOCK, (block * MONO_BLOCK).min(n))? {
                                solved = false;
                                break;
                            }
                        }
                    } else if solved {
                        solved = row.solve_range(0, n)?;
                    }
                    stats.calls += row.calls;
                    if !solved {
                        stats.row_fallbacks += 1;
                        for &id in pass {
                            if cancel.load(Ordering::Relaxed) {
                                return Err("Calculo final cancelado".into());
                            }
                            self.apply_profiled_region(
                                &segments.segment_at(id as usize),
                                0.0,
                                1.0,
                                None,
                                prune,
                                spatial,
                                Some(row_rect),
                                None,
                            )?;
                        }
                        current = self.hf_rect_max(key, row_rect);
                    } else {
                        let mut changed = false;
                        for j in 0..n {
                            let (x, y) = if axis == 0 {
                                (lo[0] + j, k)
                            } else {
                                (k, lo[1] + j)
                            };
                            changed |= self.lower_sample(x, y, row.values[j], top);
                        }
                        if changed {
                            current = self.hf_rect_max(key, row_rect);
                        }
                    }
                }
            }
        }
        Ok(())
    }

    // Compare the entire tile representation, including its padding and
    // existence. Any discrepancy is measured and replaced by the reference.
    fn hf_verify_monotone_tile(
        &mut self,
        reference: &mut Self,
        key: Key,
        stats: &mut HfMonotoneStats,
    ) {
        let top = self.config.stock.size_mm[2] as f32;
        let mut differences = 0u64;
        let presence_diff = {
            let a = self.tiles.get(&key);
            let b = reference.tiles.get(&key);
            for i in 0..SAMPLES_PER_TILE {
                let x = a.map_or(top, |tile| tile[i]);
                let y = b.map_or(top, |tile| tile[i]);
                if x.to_bits() != y.to_bits() {
                    differences += 1;
                    stats.lower_samples += u64::from(x < y);
                    stats.higher_samples += u64::from(x > y);
                    stats.max_error_mm = stats.max_error_mm.max((x as f64 - y as f64).abs());
                }
            }
            a.is_some() != b.is_some()
        };
        stats.compared_tiles += 1;
        stats.compared_slots += SAMPLES_PER_TILE as u64;
        stats.different_bits += differences;
        if differences != 0 || presence_diff {
            stats.different_tiles += 1;
            self.tiles.remove(&key);
            self.dirty_tiles.remove(&key);
            if let Some(tile) = reference.tiles.remove(&key) {
                self.tiles.insert(key, tile);
                if reference.dirty_tiles.contains(&key) {
                    self.dirty_tiles.insert(key);
                }
            }
        }
    }

    // Build one local BVH at a time per worker; no duplication of CutSegment payloads.
    fn hf_tree_tile(
        &mut self,
        key: Key,
        ids: &[u32],
        segments: impl SegmentRead,
        cancel: &AtomicBool,
        diag: &mut Option<FinalDiagnostics>,
        spatial: bool,
        stats: &mut HfTreeStats,
    ) -> Result<(), String> {
        let mut entries = Vec::new();
        entries
            .try_reserve_exact(ids.len())
            .map_err(|_| "Memoria insuficiente para BVH local")?;
        for &id in ids {
            if cancel.load(Ordering::Relaxed) {
                return Err("Calculo final cancelado".into());
            }
            let segment = segments.segment_at(id as usize);
            let a = segment.from_model_mm;
            let b: [f64; 3] = std::array::from_fn(|j| a[j] + (segment.to_model_mm[j] - a[j]));
            entries.push(HfEntry {
                id,
                lo: std::array::from_fn(|j| a[j].min(b[j])),
                hi: std::array::from_fn(|j| a[j].max(b[j])),
            });
        }
        if entries.is_empty() {
            return Ok(());
        }
        let mut nodes = Vec::new();
        // Binary median splits; every leaf has at least four entries except a small root.
        nodes
            .try_reserve_exact(ids.len().div_ceil(2).max(1))
            .map_err(|_| "Memoria insuficiente para nodos BVH")?;
        hf_build(&mut entries, 0, &mut nodes);
        let profile = self.config.cutter.nominal_profile()?;
        let radius = profile.radius();
        let profile_height = |rho: f64| profile.height_at(rho);
        let max_x = (key.0 * TILE + TILE - 1).min(self.cells[0] - 1);
        let max_y = (key.1 * TILE + TILE - 1).min(self.cells[1] - 1);
        for y in (key.1 * TILE..=max_y).step_by(HF_SUB) {
            for x in (key.0 * TILE..=max_x).step_by(HF_SUB) {
                let rect = (
                    x,
                    (x + HF_SUB - 1).min(max_x),
                    y,
                    (y + HF_SUB - 1).min(max_y),
                );
                let mut top = self.hf_rect_max(key, rect);
                self.hf_visit(
                    0,
                    &nodes,
                    &entries,
                    segments,
                    key,
                    rect,
                    radius,
                    profile.nominal_max_height(),
                    &profile_height,
                    &mut top,
                    cancel,
                    diag,
                    spatial,
                    stats,
                )?;
            }
        }
        Ok(())
    }

    fn hf_rect_max(&self, key: Key, rect: SampleRect) -> f32 {
        let Some(tile) = self.tiles.get(&key) else {
            return self.config.stock.size_mm[2] as f32;
        };
        let mut h = f32::NEG_INFINITY;
        for y in rect.2..=rect.3 {
            let a = (y % TILE) * TILE + rect.0 % TILE;
            h = tile[a..a + rect.1 - rect.0 + 1]
                .iter()
                .copied()
                .fold(h, f32::max);
        }
        h
    }

    #[allow(clippy::too_many_arguments)]
    fn hf_visit(
        &mut self,
        id: usize,
        nodes: &[HfNode],
        entries: &[HfEntry],
        segments: impl SegmentRead,
        key: Key,
        rect: SampleRect,
        radius: f64,
        profile_max: f64,
        profile_height: &impl Fn(f64) -> Option<f64>,
        top: &mut f32,
        cancel: &AtomicBool,
        diag: &mut Option<FinalDiagnostics>,
        spatial: bool,
        stats: &mut HfTreeStats,
    ) -> Result<(), String> {
        if cancel.load(Ordering::Relaxed) {
            return Err("Calculo final cancelado".into());
        }
        let n = nodes[id];
        stats.nodes += 1;
        let stock = self.config.stock;
        let lo = [
            stock.min_mm[0] + rect.0 as f64 * self.spacing[0],
            stock.min_mm[1] + rect.2 as f64 * self.spacing[1],
        ];
        let hi = [
            stock.min_mm[0] + rect.1 as f64 * self.spacing[0],
            stock.min_mm[1] + rect.3 as f64 * self.spacing[1],
        ];
        let gap = |j: usize| (lo[j] - n.hi[j]).max(n.lo[j] - hi[j]).max(0.0);
        let distance = gap(0).hypot(gap(1));
        // Conservative floating-point guard, including global coordinates and
        // the scale of the original projection. Disable pruning on overflow.
        let scale =
            n.lo.iter()
                .chain(n.hi.iter())
                .chain(lo.iter())
                .chain(hi.iter())
                .chain(stock.min_mm.iter())
                .chain(stock.size_mm.iter())
                .fold(radius.abs().max(profile_max.abs()).max(1.0), |a, b| {
                    a.max(b.abs())
                });
        let guard = 1e-6 + 256.0 * f64::EPSILON.sqrt() * scale;
        let z = n.lo[2] - stock.min_mm[2];
        let mut skip = false;
        if scale < 1e100 && distance.is_finite() && guard.is_finite() && z.is_finite() {
            let rho = (distance - guard).max(0.0);
            // Flat/ball sweep accepts a small squared-radius tolerance.
            // Keep an extra radial margin before rejecting on distance alone.
            if rho > radius + 1e-5 {
                skip = true;
            } else {
                // Near the radial edge the analytic flat/ball branch may
                // accept a tangent outside radius. Clamping is conservative.
                if let Some(h) = profile_height(rho.min(radius)) {
                    let bound = z + h - guard;
                    skip = bound.is_finite() && bound > *top as f64;
                }
            }
        }
        if skip {
            stats.pruned_nodes += 1;
            stats.pruned_refs += (n.end - n.begin) as u64;
            return Ok(());
        }
        if let Some([a, b]) = n.children {
            // Visit low tip heights first to establish a useful upper bound.
            let order = if nodes[a].lo[2] <= nodes[b].lo[2] {
                [a, b]
            } else {
                [b, a]
            };
            for child in order {
                self.hf_visit(
                    child,
                    nodes,
                    entries,
                    segments,
                    key,
                    rect,
                    radius,
                    profile_max,
                    profile_height,
                    top,
                    cancel,
                    diag,
                    spatial,
                    stats,
                )?;
            }
        } else {
            for e in &entries[n.begin..n.end] {
                if cancel.load(Ordering::Relaxed) {
                    return Err("Calculo final cancelado".into());
                }
                stats.leaf_calls += 1;
                // The rectangle maximum may be stale within this leaf, but
                // heights only decrease, so it remains a conservative upper bound.
                let effective = (stats.effective_radius && scale < 1e100 && guard.is_finite())
                    .then_some((*top, guard));
                self.apply_profiled_region(
                    &segments.segment_at(e.id as usize),
                    0.0,
                    1.0,
                    diag.as_mut(),
                    true,
                    spatial,
                    Some(rect),
                    effective,
                )?;
            }
            *top = self.hf_rect_max(key, rect);
        }
        Ok(())
    }

    /// Aplica una operacion sobre el material restante sin modificar el estado
    /// de entrada en caso de error o cancelacion. El resultado se publica solo
    /// despues de completar todos los movimientos y verificar el presupuesto.
    /// La fresa es la de esta instancia: la resolucion multiherramienta queda
    /// pendiente de un contrato propio. No modifica el cursor NC de reproduccion.
    pub fn apply_operation(
        &mut self,
        segments: &[CutSegment],
        cancel: &AtomicBool,
        progress: &AtomicUsize,
    ) -> Result<(), String> {
        self.apply_operation_with_cutter(self.config.cutter, segments, cancel, progress)
    }

    /// Apply one tool's moves to the existing material. The cutter is an input
    /// of the operation, not a property of the accumulated heights. Retain the
    /// configured cutter for the existing mono-tool playback/compatibility API.
    /// A failed or cancelled operation leaves the previous field and dirty set intact.
    pub fn apply_operation_with_cutter(
        &mut self,
        cutter: CutterSpec,
        segments: &[CutSegment],
        cancel: &AtomicBool,
        progress: &AtomicUsize,
    ) -> Result<(), String> {
        self.apply_operation_with_cutter_progress(cutter, segments, cancel, progress)
    }

    fn apply_operation_with_cutter_progress(
        &mut self,
        cutter: CutterSpec,
        segments: impl SegmentRead,
        cancel: &AtomicBool,
        progress: &dyn SweepProgress,
    ) -> Result<(), String> {
        if self.playback_base.is_some()
            || self.cursor != 0.0
            || !self.snapshots.is_empty()
            || (!self.operation_mode && !self.tiles.is_empty())
        {
            return Err("El material de operaciones no admite historial NC activo".into());
        }
        if segments.segment_count() > MAX_SIM_MOVES {
            return Err("La operacion excede el limite de movimientos".into());
        }
        progress.store(0, Ordering::Relaxed);
        if cancel.load(Ordering::Relaxed) {
            return Err("Operacion cancelada".into());
        }
        cutter.validate()?;
        validate_playback_coordinates(segments)?;

        // Each height is min(previous height, current tool envelope). Thus the
        // existing optimized final solver can compute this operation alone,
        // without replaying previous NC or modifying its geometry. Reserve the
        // live previous tiles before allocating the temporary envelope.
        let mut operation_config = self.config;
        operation_config.cutter = cutter;
        let previous_bytes = self.tiles.len().saturating_mul(TILE_BYTES);
        let scratch_mib = self.budget_bytes().saturating_sub(previous_bytes) / (1024 * 1024);
        if segments.segment_count() >= HF_MIN_AUTO_MOVES && scratch_mib > 0 {
            let mut envelope_config = operation_config;
            envelope_config.height_budget_mib = scratch_mib;
            let mut envelope = Self::new(envelope_config)?;
            match envelope.calculate_final_progress(segments, cancel, progress) {
                Ok(()) => return self.merge_operation_envelope(envelope, cancel),
                // The direct COW sweep can fit when a full independent envelope
                // cannot, especially if most of the material is already removed.
                Err(error)
                    if matches!(
                        error.as_str(),
                        "El estado activo supera el presupuesto de alturas"
                            | "Presupuesto de alturas insuficiente para calculo por tiles"
                    ) =>
                {
                    if cancel.load(Ordering::Relaxed) {
                        return Err("Operacion cancelada".into());
                    }
                    eprintln!("[HF OPERATION] direct_cow_fallback reason={error}");
                    progress.store(0, Ordering::Relaxed);
                }
                Err(error) => return Err(error),
            }
        }

        // Small operations and tight budgets: apply directly to a private COW
        // candidate. No full independent envelope is required on this path.
        let mut candidate = Self {
            config: operation_config,
            cells: self.cells,
            spacing: self.spacing,
            tiles: self.tiles.clone(),
            dirty_tiles: HashSet::new(),
            snapshots: Vec::new(),
            playback_base: None,
            cursor: 0.0,
            replayed_moves: 0,
            operation_mode: true,
            playback_cut_masks: Vec::new(),
            playback_move_parts: None,
        };
        for (index, segment) in segments.segment_iter().enumerate() {
            if cancel.load(Ordering::Relaxed) {
                return Err("Operacion cancelada".into());
            }
            candidate.apply(&segment, 0.0, 1.0)?;
            if (index + 1) % 64 == 0 {
                candidate.check_operation_budget(self)?;
            }
            progress.store(index + 1, Ordering::Relaxed);
        }
        if cancel.load(Ordering::Relaxed) {
            return Err("Operacion cancelada".into());
        }
        candidate.check_operation_budget(self)?;
        self.tiles = candidate.tiles;
        self.dirty_tiles.extend(candidate.dirty_tiles);
        self.operation_mode = true;
        Ok(())
    }

    /// Consume the independent envelope. Unchanged tiles keep their original
    /// Arc; changed tiles reuse the envelope allocation rather than allocating
    /// a third height block. Publish only after every merge succeeds.
    fn merge_operation_envelope(
        &mut self,
        envelope: Self,
        cancel: &AtomicBool,
    ) -> Result<(), String> {
        if self
            .tiles
            .len()
            .saturating_add(envelope.tiles.len())
            .saturating_mul(TILE_BYTES)
            > self.budget_bytes()
        {
            return Err("La transaccion supera el presupuesto de alturas".into());
        }
        let mut merged = self.tiles.clone();
        let mut changed = HashSet::new();
        for (key, mut tile) in envelope.tiles {
            if cancel.load(Ordering::Relaxed) {
                return Err("Operacion cancelada".into());
            }
            if let Some(previous) = self.tiles.get(&key) {
                if !tile.iter().zip(previous.iter()).any(|(new, old)| new < old) {
                    continue;
                }
                // Final-only calculation owns its tiles, without snapshots.
                let values = Arc::get_mut(&mut tile)
                    .ok_or("Envolvente de operacion compartida inesperadamente")?;
                for (value, old) in values.iter_mut().zip(previous.iter()) {
                    if *old <= *value {
                        *value = *old;
                    }
                }
            }
            merged.insert(key, tile);
            changed.insert(key);
        }
        if cancel.load(Ordering::Relaxed) {
            return Err("Operacion cancelada".into());
        }
        self.tiles = merged;
        self.dirty_tiles.extend(changed);
        self.operation_mode = true;
        Ok(())
    }

    fn check_operation_budget(&self, previous: &Self) -> Result<(), String> {
        // Contar una sola vez las tiles compartidas entre ambos estados.
        let copied = self
            .tiles
            .iter()
            .filter(|(key, tile)| {
                previous
                    .tiles
                    .get(*key)
                    .is_none_or(|old| !Arc::ptr_eq(old, tile))
            })
            .count();
        let bytes = previous
            .tiles
            .len()
            .saturating_add(copied)
            .saturating_mul(TILE_BYTES);
        if bytes > self.budget_bytes() {
            return Err("La transaccion supera el presupuesto de alturas".into());
        }
        Ok(())
    }

    /// Final-only NC calculation with resolved tool intervals. All intervals
    /// run on a private candidate; the original field is never partially
    /// published. This result cannot be rewound by the mono-tool playback API.
    /// Progress estimates completed movement work across all tool intervals.
    pub fn calculate_final_program(
        &mut self,
        program: &MaterialProgram,
        cancel: &AtomicBool,
        progress: &AtomicUsize,
    ) -> Result<(), String> {
        if self.playback_base.is_some()
            || self.operation_mode
            || self.cursor != 0.0
            || !self.tiles.is_empty()
            || !self.snapshots.is_empty()
        {
            return Err("El calculo final multiherramienta requiere un bruto nuevo".into());
        }
        progress.store(0, Ordering::Relaxed);
        if cancel.load(Ordering::Relaxed) {
            return Err("Calculo final cancelado".into());
        }
        let segments = program.segments();
        if segments.segment_count() > MAX_SIM_MOVES {
            return Err("El programa NC excede el limite de movimientos".into());
        }
        // Defensive validation before any sweep, even though MaterialProgram
        // is constructed by the validated NC adapter.
        let mut end = 0;
        for interval in program.intervals() {
            if cancel.load(Ordering::Relaxed) {
                return Err("Calculo final cancelado".into());
            }
            if interval.range.start != end
                || interval.range.end <= end
                || interval.range.end > segments.segment_count()
            {
                return Err("Intervalos de herramienta NC invalidos".into());
            }
            interval.cutter.validate()?;
            end = interval.range.end;
        }
        if end != segments.segment_count() {
            return Err("Intervalos de herramienta NC incompletos".into());
        }
        let mut candidate = Self::new(self.config)?;
        for interval in program.intervals() {
            if cancel.load(Ordering::Relaxed) {
                return Err("Calculo final cancelado".into());
            }
            // Reuse the production incremental operation; its budget includes
            // both previous accumulated tiles and the current operation.
            let interval_progress = IntervalProgress {
                target: progress,
                start: interval.range.start,
                len: interval.range.len(),
            };
            candidate.apply_operation_with_cutter_progress(
                interval.cutter,
                segments
                    .range(interval.range.clone())
                    .ok_or("Intervalo NC fuera de rango")?,
                cancel,
                &interval_progress,
            )?;
            progress.store(
                interval
                    .range
                    .end
                    .min(segments.segment_count().saturating_sub(1)),
                Ordering::Relaxed,
            );
        }
        if cancel.load(Ordering::Relaxed) {
            return Err("Calculo final cancelado".into());
        }
        candidate.trim_snapshots()?;
        candidate.operation_mode = true;
        candidate.cursor = segments.segment_count() as f64;
        candidate.replayed_moves = segments.segment_count();
        *self = candidate;
        progress.store(segments.segment_count(), Ordering::Relaxed);
        Ok(())
    }

    /// Consume an exact operation boundary (or original stock), making its
    /// heights the immutable zero of a local playback. The configured cutter
    /// belongs to the new operation, not to the previous material.
    pub fn into_playback_base(mut self, cutter: CutterSpec) -> Result<Self, String> {
        cutter.validate()?;
        if self.playback_base.is_some()
            || self.cursor != 0.0
            || !self.snapshots.is_empty()
            || (!self.operation_mode && !self.tiles.is_empty())
        {
            return Err("Se requiere un limite completo de operaciones".into());
        }
        self.config.cutter = cutter;
        self.playback_base = Some(self.tiles.clone());
        self.operation_mode = false;
        self.replayed_moves = 0;
        self.playback_cut_masks.clear();
        self.playback_move_parts = None;
        self.dirty_tiles.extend(self.tiles.keys().copied());
        self.trim_snapshots()?;
        Ok(self)
    }

    /// A clean local playback at cursor zero. Shares immutable input blocks,
    /// not the current swept heights or the old checkpoints.
    pub fn fresh_playback_base(&self) -> Result<Self, String> {
        let mut field = Self::new(self.config)?;
        if let Some(base) = &self.playback_base {
            field.tiles = base.clone();
            field.playback_base = Some(base.clone());
            field.dirty_tiles.extend(field.tiles.keys().copied());
            field.trim_snapshots()?;
        }
        Ok(field)
    }

    pub fn fresh(&self) -> Result<Self, String> {
        Self::new(self.config)
    }

    pub fn stock(&self) -> StockBox {
        self.config.stock
    }
    pub fn cells(&self) -> [usize; 2] {
        self.cells
    }
    pub fn spacing_mm(&self) -> [f64; 2] {
        self.spacing
    }

    /// Altura almacenada respecto al fondo del bruto. Permite comparar con
    /// otra rejilla relativa sin perder precision por un origen Z grande.
    pub fn relative_z_at(&self, ix: usize, iy: usize) -> Option<f32> {
        if ix >= self.cells[0] || iy >= self.cells[1] {
            return None;
        }
        let top = self.config.stock.size_mm[2] as f32;
        Some(
            self.tiles
                .get(&(ix / TILE, iy / TILE))
                .map(|tile| tile[(iy % TILE) * TILE + ix % TILE])
                .unwrap_or(top),
        )
    }

    pub fn height_at(&self, ix: usize, iy: usize) -> Option<f64> {
        self.relative_z_at(ix, iy)
            .map(|rel| self.config.stock.min_mm[2] + f64::from(rel))
    }

    /// Devuelve UNICAMENTE los bloques cuyo material cambio desde la ultima lectura.
    /// Al retroceder tambien incluye bloques que deben restaurarse a bruto intacto.
    /// No lee la rejilla completa y no altera la resolucion de calculo.
    pub fn take_dirty_regions(&mut self) -> Vec<MaterialRegion> {
        let keys = std::mem::take(&mut self.dirty_tiles).into_iter().collect();
        self.regions_for_keys(keys)
    }

    /// Volver a publicar un estado inmutable en una textura nueva. Los tiles
    /// ausentes siguen siendo el bruto inicial. No consume marcas de suciedad,
    /// no modifica alturas ni repite el barrido.
    pub fn all_regions(&self) -> Vec<MaterialRegion> {
        self.regions_for_keys(self.tiles.keys().copied().collect())
    }

    fn regions_for_keys(&self, mut keys: Vec<Key>) -> Vec<MaterialRegion> {
        keys.sort_unstable();
        let top = self.config.stock.size_mm[2] as f32;
        let mut output = Vec::with_capacity(keys.len());
        for (tx, ty) in keys {
            let x = tx * TILE;
            let y = ty * TILE;
            if x >= self.cells[0] || y >= self.cells[1] {
                continue;
            }
            let width = TILE.min(self.cells[0] - x);
            let height = TILE.min(self.cells[1] - y);
            let mut values = Vec::with_capacity(width * height);
            if let Some(tile) = self.tiles.get(&(tx, ty)) {
                for row in 0..height {
                    let start = row * TILE;
                    values.extend_from_slice(&tile[start..start + width]);
                }
            } else {
                values.resize(width * height, top);
            }
            output.push(MaterialRegion {
                x,
                y,
                width,
                height,
                values,
            });
        }
        output
    }

    fn height_bytes(&self) -> usize {
        let mut unique = HashSet::new();
        for tile in self.tiles.values() {
            unique.insert(tile.as_ptr() as *const f32 as usize);
        }
        if let Some(base) = &self.playback_base {
            for tile in base.values() {
                unique.insert(tile.as_ptr() as *const f32 as usize);
            }
        }
        for snapshot in &self.snapshots {
            for tile in snapshot.tiles.values() {
                unique.insert(tile.as_ptr() as *const f32 as usize);
            }
        }
        unique.len().saturating_mul(TILE_BYTES)
    }

    pub fn stats(&self) -> SparseStats {
        SparseStats {
            tiles: self.tiles.len(),
            checkpoints: self.snapshots.len(),
            height_bytes: self.height_bytes(),
            replayed_moves: self.replayed_moves,
            cursor: self.cursor,
        }
    }

    fn budget_bytes(&self) -> usize {
        self.config.height_budget_mib.saturating_mul(1024 * 1024)
    }

    fn trim_snapshots(&mut self) -> Result<(), String> {
        while (self.snapshots.len() > self.config.max_checkpoints
            || self.height_bytes() > self.budget_bytes())
            && !self.snapshots.is_empty()
        {
            self.snapshots.remove(0);
        }
        if self.height_bytes() > self.budget_bytes() {
            return Err("El estado activo supera el presupuesto de alturas".into());
        }
        Ok(())
    }

    fn remember(&mut self, completed: usize) -> Result<(), String> {
        if !self
            .snapshots
            .iter()
            .any(|snap| snap.completed == completed)
        {
            self.snapshots.push(Snapshot {
                completed,
                tiles: self.tiles.clone(),
            });
            self.snapshots.sort_unstable_by_key(|snap| snap.completed);
        }
        self.trim_snapshots()
    }

    /// Envolvente geometrica CONTINUA del segmento NC entre dos fracciones.
    /// Cada altura XY se visita a lo sumo una vez por intervalo del segmento.
    /// No depende de M3/M4/M5 ni del tipo de movimiento (G0/G1).
    fn apply(
        &mut self,
        segment: &CutSegment,
        from_fraction: f64,
        to_fraction: f64,
    ) -> Result<(), String> {
        self.apply_profiled(segment, from_fraction, to_fraction, None, false, false)
    }

    fn apply_profiled(
        &mut self,
        segment: &CutSegment,
        from_fraction: f64,
        to_fraction: f64,
        diag: Option<&mut FinalDiagnostics>,
        prune: bool,
        spatial: bool,
    ) -> Result<(), String> {
        self.apply_profiled_region(
            segment,
            from_fraction,
            to_fraction,
            diag,
            prune,
            spatial,
            None,
            None,
        )
    }

    fn apply_profiled_region(
        &mut self,
        segment: &CutSegment,
        from_fraction: f64,
        to_fraction: f64,
        mut diag: Option<&mut FinalDiagnostics>,
        prune: bool,
        spatial: bool,
        region: Option<SampleRect>,
        effective: Option<(f32, f64)>, // conservative rectangle maximum and numerical guard
    ) -> Result<(), String> {
        let delta: [f64; 3] =
            std::array::from_fn(|i| segment.to_model_mm[i] - segment.from_model_mm[i]);
        if delta.iter().any(|v| !v.is_finite()) {
            return Err(format!(
                "Linea {}: movimiento NC no finito",
                segment.nc_line
            ));
        }
        let a: [f64; 3] =
            std::array::from_fn(|i| segment.from_model_mm[i] + delta[i] * from_fraction);
        let b: [f64; 3] =
            std::array::from_fn(|i| segment.from_model_mm[i] + delta[i] * to_fraction);
        // Parametrizacion CANONICA del movimiento NC completo, incluso cuando
        // el trabajador ejecuta unicamente un tramo fraccionario. Reparametrizar
        // cada tramo cambiaba la precision numerica cerca de la tangencia.
        let dx = delta[0];
        let dy = delta[1];
        let dz = delta[2];
        let stock = self.config.stock;
        let cutter = self.config.cutter;
        let profile = cutter.nominal_profile()?;
        let r = profile.radius();
        let r2 = r * r;
        let top = stock.size_mm[2] as f32;
        let absolute_top = stock.min_mm[2] + stock.size_mm[2];
        if a[2].min(b[2]) >= absolute_top
            || a[2].max(b[2]) + cutter.cutting_length_mm <= stock.min_mm[2]
        {
            return Ok(());
        }
        let lo_x = a[0].min(b[0]) - r;
        let hi_x = a[0].max(b[0]) + r;
        let lo_y = a[1].min(b[1]) - r;
        let hi_y = a[1].max(b[1]) + r;
        if hi_x < stock.min_mm[0]
            || lo_x > stock.min_mm[0] + stock.size_mm[0]
            || hi_y < stock.min_mm[1]
            || lo_y > stock.min_mm[1] + stock.size_mm[1]
        {
            return Ok(());
        }
        let index = |axis: usize, p: f64, upper: bool| {
            let q = ((p - stock.min_mm[axis]) / self.spacing[axis])
                .clamp(0.0, (self.cells[axis] - 1) as f64);
            if upper {
                q.ceil() as usize
            } else {
                q.floor() as usize
            }
        };
        let mut x0 = index(0, lo_x, false);
        let mut x1 = index(0, hi_x, true);
        let mut y0 = index(1, lo_y, false);
        let mut y1 = index(1, hi_y, true);
        if let Some((rx0, rx1, ry0, ry1)) = region {
            x0 = x0.max(rx0);
            x1 = x1.min(rx1);
            y0 = y0.max(ry0);
            y1 = y1.min(ry1);
            if x0 > x1 || y0 > y1 {
                return Ok(());
            }
        }
        // Narrow only the search rectangle, never the nominal cutter or its
        // contact equations. Keep the unpruned and chronological paths intact.
        if let Some((remaining_top, guard)) = effective {
            if matches!(cutter.shape, CutterShape::Profile(_)) && prune && guard >= 0.0 {
                let z0 = segment.from_model_mm[2] - stock.min_mm[2];
                let z_floor = (z0 + dz * from_fraction).min(z0 + dz * to_fraction);
                let limit = remaining_top as f64 - z_floor + guard;
                if limit.is_finite() && profile.height_at(r).is_some_and(|h| h > limit) {
                    // The upper bracket always has h(upper) > limit. No inverse
                    // approximation is used as a contact height. Eight steps
                    // merely control how tightly the search box is bounded.
                    let mut lower = 0.0;
                    let mut upper = r;
                    for _ in 0..8 {
                        let middle = lower + (upper - lower) * 0.5;
                        if profile.height_at(middle).is_some_and(|h| h > limit) {
                            upper = middle;
                        } else {
                            lower = middle;
                        }
                    }
                    let search = (upper + guard).min(r);
                    if search < r {
                        let before = (x1 - x0 + 1) as u64 * (y1 - y0 + 1) as u64;
                        x0 = x0.max(index(0, a[0].min(b[0]) - search, false));
                        x1 = x1.min(index(0, a[0].max(b[0]) + search, true));
                        y0 = y0.max(index(1, a[1].min(b[1]) - search, false));
                        y1 = y1.min(index(1, a[1].max(b[1]) + search, true));
                        let after = if x0 > x1 || y0 > y1 {
                            0
                        } else {
                            (x1 - x0 + 1) as u64 * (y1 - y0 + 1) as u64
                        };
                        if let Some(d) = diag.as_deref_mut() {
                            d.effective_radius_calls += 1;
                            d.effective_radius_candidates_pruned += before - after;
                        }
                        if after == 0 {
                            return Ok(());
                        }
                    }
                }
            }
        }
        let horizontal2 = dx * dx + dy * dy;
        let horizontal = horizontal2.sqrt();
        let locate_removal = self.playback_move_parts.is_some()
            && matches!(cutter.shape, CutterShape::Flat)
            && dz == 0.0
            && horizontal2 > 1e-16;
        let axial_slope = if horizontal > 1e-8 {
            dz / horizontal
        } else {
            0.0
        };
        let slope_div = (1.0 + axial_slope * axial_slope).sqrt();
        if let Some(d) = diag.as_deref_mut() {
            d.candidates = d
                .candidates
                .saturating_add((x1 - x0 + 1) as u64 * (y1 - y0 + 1) as u64);
        }
        // Spatial pruning is restricted to the final, inclined, generic-profile
        // path, where the per-sample optimizer and pruning are expensive.
        let grouped = spatial
            && prune
            && dz != 0.0
            && horizontal2 > 1e-16
            && horizontal2.is_finite()
            && r2.is_finite()
            && matches!(cutter.shape, CutterShape::Profile(_));
        let z0_rel = segment.from_model_mm[2] - stock.min_mm[2];
        let z_floor = (z0_rel + dz * from_fraction).min(z0_rel + dz * to_fraction);
        let seg_x = [dx * from_fraction, dx * to_fraction];
        let seg_y = [dy * from_fraction, dy * to_fraction];
        // Bound the loss of precision of the existing squared-distance
        // projection. Work in the same relative XY system as the sweep.
        let geometry_scale = dx.abs().max(dy.abs()).max(r).max(1.0);
        let z_scale = z0_rel
            .abs()
            .max(dz.abs())
            .max(profile.nominal_max_height().abs())
            .max(geometry_scale);
        let z_guard = 1e-6 + 64.0 * f64::EPSILON.sqrt() * z_scale;
        let interval_gap = |a: f64, b: f64, c: f64, d: f64| {
            (a.min(b) - c.max(d)).max(c.min(d) - a.max(b)).max(0.0)
        };
        for iy in y0..=y1 {
            let py = stock.min_mm[1] + iy as f64 * self.spacing[1] - segment.from_model_mm[1];
            let mut next_x = x0;
            while next_x <= x1 {
                let begin = next_x;
                let count = if grouped {
                    ROW_GROUP.min(TILE - begin % TILE).min(x1 - begin + 1)
                } else {
                    x1 - begin + 1
                };
                let end = begin + count - 1;
                next_x = end + 1;
                let mut row_heights = [top; ROW_GROUP];
                if grouped {
                    if let Some(d) = diag.as_deref_mut() {
                        d.spatial_groups += 1;
                    }
                    let px0 =
                        stock.min_mm[0] + begin as f64 * self.spacing[0] - segment.from_model_mm[0];
                    let px1 =
                        stock.min_mm[0] + end as f64 * self.spacing[0] - segment.from_model_mm[0];
                    let scale = geometry_scale.max(px0.abs()).max(px1.abs()).max(py.abs());
                    let radial_guard = 64.0 * f64::EPSILON.sqrt() * scale;
                    // Distance between the row interval and the segment's XY
                    // bounding rectangle is a LOWER bound on every true radius.
                    // Subtract a radial guard before evaluating the monotone
                    // profile; steep conical flanks amplify radial roundoff.
                    let gap_x = interval_gap(px0, px1, seg_x[0], seg_x[1]);
                    let gap_y = interval_gap(py, py, seg_y[0], seg_y[1]);
                    let distance = gap_x.hypot(gap_y);
                    let bound = if distance.is_finite()
                        && radial_guard.is_finite()
                        && z_guard.is_finite()
                        && z_floor.is_finite()
                        && [px0, px1, py, seg_x[0], seg_x[1], seg_y[0], seg_y[1]]
                            .iter()
                            .all(|v| v.is_finite())
                    {
                        let rho = (distance - radial_guard).max(0.0);
                        if rho > r {
                            Some(f64::INFINITY)
                        } else {
                            profile
                                .height_at(rho)
                                .map(|h| z_floor + h - z_guard)
                                .filter(|v| v.is_finite())
                        }
                    } else {
                        None
                    };
                    // First compare against the original stock. Only then
                    // look up the tile, once per surviving row group.
                    let mut skip = bound.is_some_and(|b| b > top as f64);
                    if !skip {
                        if let Some(tile) = self.tiles.get(&(begin / TILE, iy / TILE)) {
                            let offset = (iy % TILE) * TILE + begin % TILE;
                            row_heights[..count].copy_from_slice(&tile[offset..offset + count]);
                        }
                        if let Some(b) = bound {
                            let row_max = row_heights[..count]
                                .iter()
                                .copied()
                                .fold(f32::NEG_INFINITY, f32::max);
                            skip = b > row_max as f64;
                        }
                    }
                    if skip {
                        if let Some(d) = diag.as_deref_mut() {
                            d.spatial_groups_pruned += 1;
                            d.spatial_candidates_pruned += count as u64;
                        }
                        continue;
                    }
                }
                for ix in begin..=end {
                    let px =
                        stock.min_mm[0] + ix as f64 * self.spacing[0] - segment.from_model_mm[0];
                    let mut contact_fraction = None;
                    let min_height = if horizontal2 <= 1e-16 {
                        let rr = px * px + py * py;
                        if rr > r2 {
                            continue;
                        }
                        let bowl = match cutter.shape {
                            CutterShape::Flat => 0.0,
                            CutterShape::Ball => r - (r2 - rr).max(0.0).sqrt(),
                            CutterShape::Profile(_) => profile
                                .height_at(rr.sqrt().min(r))
                                .ok_or("Perfil radial invalido")?,
                        };
                        a[2].min(b[2]) + bowl
                    } else {
                        let t0 = (px * dx + py * dy) / horizontal2;
                        let perpendicular2 = (px * px + py * py - t0 * t0 * horizontal2).max(0.0);
                        let q2 = r2 - perpendicular2;
                        if q2 < -1e-10 {
                            continue;
                        }
                        let q = q2.max(0.0).sqrt();
                        let window = q / horizontal;
                        // Restringir el intervalo de contacto AL TRAMO solicitado,
                        // pero en coordenadas globales de la linea NC [0, 1].
                        let lower = (t0 - window).clamp(from_fraction, to_fraction);
                        let upper = (t0 + window).clamp(from_fraction, to_fraction);
                        if lower > upper {
                            continue;
                        }
                        if let CutterShape::Profile(_) = cutter.shape {
                            // Interseccion real del disco con el intervalo temporal.
                            let lo = (t0 - window).max(from_fraction);
                            let hi = (t0 + window).min(to_fraction);
                            if lo > hi || perpendicular2 > r2 {
                                continue;
                            }
                            let perpendicular = perpendicular2.sqrt();
                            let z0 = segment.from_model_mm[2] - stock.min_mm[2];
                            let min_rel = if dz == 0.0 {
                                let t = t0.clamp(lo, hi);
                                let rho = perpendicular.hypot((t - t0) * horizontal).min(r);
                                z0 + profile.height_at(rho).ok_or("Perfil radial invalido")?
                            } else {
                                // min(z+h) = -max(-z-h). Reutilizar el solver de aristas.
                                // Coordenada longitudinal centrada para evitar cancelacion.
                                // The radial profile is nondecreasing. On the clipped
                                // interval, min(Z) + h(min(rho)) bounds the sweep below.
                                // Use the same longitudinal coordinates as line_max.
                                if prune {
                                    let u0 = (lo - t0) * horizontal;
                                    let u1 = (hi - t0) * horizontal;
                                    let rho = perpendicular.hypot(0.0_f64.clamp(u0, u1)).min(r);
                                    let zl = (z0 + dz * lo).min(z0 + dz * hi);
                                    let h =
                                        profile.height_at(rho).ok_or("Perfil radial invalido")?;
                                    // Allow for arithmetic and radial endpoint roundoff.
                                    // Never prune a near-equality or non-finite bound.
                                    let scale = zl
                                        .abs()
                                        .max(h.abs())
                                        .max(profile.nominal_max_height().abs())
                                        .max(r)
                                        .max(u0.abs())
                                        .max(u1.abs())
                                        .max(1.0);
                                    let guard = 1e-6 + 16.0 * f64::EPSILON.sqrt() * scale;
                                    let bound = zl + h - guard;
                                    if bound.is_finite() {
                                        let current = if bound > top as f64 {
                                            top
                                        } else if grouped {
                                            row_heights[ix - begin]
                                        } else {
                                            self.tiles
                                                .get(&(ix / TILE, iy / TILE))
                                                .map(|tile| tile[(iy % TILE) * TILE + ix % TILE])
                                                .unwrap_or(top)
                                        };
                                        if bound > current as f64 {
                                            if let Some(d) = diag.as_deref_mut() {
                                                d.optimizer_pruned += 1;
                                            }
                                            continue;
                                        }
                                    }
                                }
                                // One timing per 1024 calls; all calls are counted.
                                let tick = if let Some(d) = diag.as_deref_mut() {
                                    d.optimizer_calls += 1;
                                    (d.optimizer_calls % 1024 == 1).then(std::time::Instant::now)
                                } else {
                                    None
                                };
                                let bounds = line_max(
                                    &profile,
                                    (lo - t0) * horizontal,
                                    (hi - t0) * horizontal,
                                    -(z0 + dz * lo),
                                    -(z0 + dz * hi),
                                    0.0,
                                    perpendicular,
                                    1e-6,
                                )
                                .map_err(|e| {
                                    format!("Linea {}: barrido continuo: {e:?}", segment.nc_line)
                                })?;
                                // Usar una estimacion superior de la altura minima para no
                                // eliminar material adicional por la tolerancia del solver.
                                if let (Some(d), Some(t)) = (diag.as_deref_mut(), tick) {
                                    d.optimizer_samples += 1;
                                    d.optimizer_sample_time += t.elapsed();
                                }
                                -bounds.lower
                            };
                            let z = min_rel.clamp(0.0, stock.size_mm[2]) as f32;
                            if self.lower_sample(ix, iy, z, top) {
                                if let Some(parts) = self.playback_move_parts.as_mut() {
                                    *parts = u8::MAX;
                                }
                                if let Some(d) = diag.as_deref_mut() {
                                    d.updates += 1;
                                }
                            }
                            continue;
                        }
                        let t = match cutter.shape {
                            CutterShape::Flat => {
                                if dz >= 0.0 {
                                    lower
                                } else {
                                    upper
                                }
                            }
                            CutterShape::Ball => {
                                let optimal = t0 - (axial_slope * q / slope_div) / horizontal;
                                optimal.clamp(lower, upper)
                            }
                            CutterShape::Profile(_) => unreachable!(),
                        };
                        let residual_x = px - dx * t;
                        let residual_y = py - dy * t;
                        let rr = residual_x * residual_x + residual_y * residual_y;
                        // Clamp() puede alcanzar el extremo temporal aunque el
                        // disco no lo alcance: validar el radio de contacto real.
                        // Tolerancia numerica submicrometrica para tangencias exactas.
                        if rr > r2 + 1.0e-10 {
                            continue;
                        }
                        if locate_removal {
                            // A Z constante, la plana baja esta muestra al entrar
                            // el disco. Usar la fraccion del bloque completo.
                            contact_fraction = Some(lower);
                        }
                        let bowl = match cutter.shape {
                            CutterShape::Flat => 0.0,
                            CutterShape::Ball => r - (r2 - rr).max(0.0).sqrt(),
                            CutterShape::Profile(_) => unreachable!(),
                        };
                        segment.from_model_mm[2] + dz * t + bowl
                    };
                    let z = ((min_height - stock.min_mm[2]).clamp(0.0, stock.size_mm[2])) as f32;
                    if self.lower_sample(ix, iy, z, top) {
                        if let Some(parts) = self.playback_move_parts.as_mut() {
                            if let Some(t) = contact_fraction {
                                let band = ((t * PLAYBACK_CUT_PARTS as f64) as usize)
                                    .min(PLAYBACK_CUT_PARTS - 1);
                                *parts |= 1 << band;
                            } else {
                                *parts = u8::MAX;
                            }
                        }
                        if let Some(d) = diag.as_deref_mut() {
                            d.updates += 1;
                        }
                    }
                }
            }
        }
        Ok(())
    }

    fn height_fingerprint(&self) -> u64 {
        let mut keys: Vec<_> = self.tiles.keys().copied().collect();
        keys.sort_unstable();
        let mut hash = 0xcbf29ce484222325_u64;
        let mut mix = |word: u64| {
            // FNV-1a, on little-endian bytes of each word.
            for byte in word.to_le_bytes() {
                hash ^= u64::from(byte);
                hash = hash.wrapping_mul(0x100000001b3);
            }
        };
        for key in keys {
            mix(key.0 as u64);
            mix(key.1 as u64);
            for value in self.tiles[&key].iter() {
                mix(u64::from(value.to_bits()));
            }
        }
        hash
    }

    fn lower_sample(&mut self, ix: usize, iy: usize, z: f32, top: f32) -> bool {
        if z >= top {
            return false;
        }
        let key = (ix / TILE, iy / TILE);
        let entry = self
            .tiles
            .entry(key)
            .or_insert_with(|| Arc::from(vec![top; SAMPLES_PER_TILE]));
        let pixel = (iy % TILE) * TILE + (ix % TILE);
        if z < entry[pixel] {
            Arc::make_mut(entry)[pixel] = z;
            self.dirty_tiles.insert(key);
            true
        } else {
            false
        }
    }
    /// Posicion de reproduccion: parte entera = movimientos completos,
    /// fraccion = parte del movimiento siguiente.
    /// El estado anterior permanece sin cambios si falla la validacion.
    pub fn seek(&mut self, segments: &[CutSegment], target: f64) -> Result<(), String> {
        self.seek_impl(segments, target, true, None)
    }

    /// Same sweep and cursor contract, with immutable prevalidated NC.
    pub fn seek_validated(
        &mut self,
        segments: &ValidatedPlaybackSegments,
        target: f64,
    ) -> Result<(), String> {
        self.seek_impl(&segments.0, target, false, None)
    }

    /// The caller must keep the same immutable program for the life of this
    /// field, as with the original mono-tool seek API. Use a fresh field for
    /// another program. Checkpoints contain only heights, not tool state.
    pub fn seek_program(
        &mut self,
        program: &ValidatedPlaybackProgram,
        target: f64,
    ) -> Result<(), String> {
        self.seek_impl(program.0.segments(), target, false, Some((program, 0)))
    }

    /// Local cursor zero is the selected operation's input boundary, not the
    /// beginning of the combined NC. The program and its cutter provenance
    /// remain shared; no large movement vector is copied.
    pub fn seek_program_operation(
        &mut self,
        program: &ValidatedPlaybackProgram,
        operation: usize,
        target: f64,
    ) -> Result<(), String> {
        let range = program
            .0
            .operation_range(operation)
            .ok_or("Operacion NC fuera de rango")?;
        self.seek_impl(
            program
                .0
                .segments()
                .range(range.clone())
                .ok_or("Operacion NC fuera de rango")?,
            target,
            false,
            Some((program, range.start)),
        )
    }

    fn apply_playback_move(
        &mut self,
        index: usize,
        segment: &CutSegment,
        start: f64,
        end: f64,
        cutter: Option<CutterSpec>,
    ) -> Result<(), String> {
        let original = self.config.cutter;
        if let Some(cutter) = cutter {
            self.config.cutter = cutter;
        }
        self.playback_move_parts = Some(0);
        let result = self.apply(segment, start, end);
        let removed = self.playback_move_parts.take().unwrap_or_default();
        self.config.cutter = original;
        result?;
        // Al reproducir una fraccion, conservar lo retirado en la parte
        // anterior. Tras rebobinar, el barrido desde cero sustituye la mascara.
        let mask = &mut self.playback_cut_masks[index];
        *mask = if start == 0.0 { removed } else { *mask | removed };
        Ok(())
    }

    /// Publicar una copia acotada del historial, sincronizada con el material.
    /// Los checkpoints solo restauran alturas: los bits de los movimientos
    /// completos anteriores al checkpoint siguen siendo validos para este NC.
    pub fn playback_cut_window(&self, max_moves: usize) -> PlaybackCutWindow {
        let end = self.cursor.ceil() as usize;
        let first = end.saturating_sub(max_moves);
        if first == end || end > self.playback_cut_masks.len() {
            return PlaybackCutWindow::default();
        }
        PlaybackCutWindow {
            first,
            end,
            masks: self.playback_cut_masks[first..end].to_vec(),
        }
    }

    fn seek_impl(
        &mut self,
        segments: impl SegmentRead,
        target: f64,
        validate_all: bool,
        program: Option<(&ValidatedPlaybackProgram, usize)>,
    ) -> Result<(), String> {
        if self.operation_mode {
            return Err("El material de operaciones no admite reproduccion NC".into());
        }
        if segments.segment_count() > MAX_SIM_MOVES
            || !target.is_finite()
            || !(0.0..=segments.segment_count() as f64).contains(&target)
        {
            return Err("Posicion de reproduccion NC invalida".into());
        }
        if validate_all {
            validate_playback_coordinates(segments)?;
        }
        if target == self.cursor {
            return Ok(());
        }
        // Una mascara de un byte por movimiento visitado. Reservar antes
        // de tocar alturas, con el limite MAX_SIM_MOVES ya comprobado.
        let visited = target.ceil() as usize;
        if visited > self.playback_cut_masks.len() {
            self.playback_cut_masks
                .try_reserve(visited - self.playback_cut_masks.len())
                .map_err(|_| "Memoria insuficiente para historial de retirada NC")?;
            self.playback_cut_masks.resize(visited, 0);
        }
        // Un seek hacia atras invalida las regiones previamente modificadas.
        let rewinding = target < self.cursor;
        if rewinding {
            self.dirty_tiles.extend(self.tiles.keys().copied());
        }
        let completed = target.floor() as usize;
        let fraction = target - completed as f64;

        // Las alturas solo disminuyen: las aplicaciones repetidas de una misma
        // fraccion de barrido son idempotentes. Si avanzamos, continuar desde
        // el estado actual incluso cuando el cursor anterior es fraccionario.
        // Solo rebobinar desde checkpoint si el cursor retrocede.
        let forward = target >= self.cursor;
        let baseline = if forward {
            self.cursor.floor() as usize
        } else {
            let best = self
                .snapshots
                .iter()
                .filter(|snap| snap.completed <= completed)
                .max_by_key(|snap| snap.completed);
            if let Some(snapshot) = best {
                self.tiles = snapshot.tiles.clone();
                snapshot.completed
            } else {
                if let Some(base) = &self.playback_base {
                    self.tiles = base.clone();
                } else {
                    self.tiles.clear();
                }
                0
            }
        };
        self.replayed_moves = completed.saturating_sub(baseline);
        for index in baseline..completed {
            let start = if forward && index == baseline {
                self.cursor.fract()
            } else {
                0.0
            };
            let cutter = program.and_then(|(p, offset)| p.cutter_at((index + offset) as f64));
            self.apply_playback_move(index, &segments.segment_at(index), start, 1.0, cutter)?;
            if (index + 1) % self.config.checkpoint_every == 0 {
                self.remember(index + 1)?;
            }
        }
        if fraction > 0.0 && completed < segments.segment_count() {
            let start = if forward && completed == baseline {
                self.cursor.fract()
            } else {
                0.0
            };
            let cutter = program.and_then(|(p, offset)| p.cutter_at((completed + offset) as f64));
            self.apply_playback_move(completed, &segments.segment_at(completed), start, fraction, cutter)?;
        }
        self.cursor = target;
        if rewinding {
            self.dirty_tiles.extend(self.tiles.keys().copied());
        }
        self.trim_snapshots()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn automatic_heightfield_selection_and_overrides() {
        use crate::cam_geometry::tool_profile::CutterGeometry;
        let shape = CutterShape::Profile(CutterGeometry::ConicalBall {
            diameter_model: 2.0,
            tip_sphere_radius_model: 0.1,
            included_angle_deg: 9.0,
        });
        let cancel = AtomicBool::new(false);
        let mut moves = Vec::new();
        for i in 0..128 {
            let x = i as f64 * 0.125;
            moves.push(CutSegment {
                from_model_mm: [x, 2., 3.],
                to_model_mm: [x + 0.125, 2., 3.],
                spindle_on: true,
                rapid: false,
                nc_line: u32::try_from(i + 1).unwrap(),
            });
        }
        assert_eq!(
            hf_select_monotone(shape, &moves, &cancel, "auto").unwrap(),
            (true, false)
        );
        assert_eq!(
            hf_select_monotone(shape, &moves[..63], &cancel, "").unwrap(),
            (false, false)
        );
        assert_eq!(
            hf_select_monotone(CutterShape::Flat, &moves, &cancel, "hybrid").unwrap(),
            (false, false)
        );
        assert_eq!(
            hf_select_monotone(CutterShape::Ball, &moves, &cancel, "").unwrap(),
            (false, false)
        );
        assert_eq!(
            hf_select_monotone(shape, &moves, &cancel, "0").unwrap(),
            (false, false)
        );
        assert_eq!(
            hf_select_monotone(shape, &moves, &cancel, "verify").unwrap(),
            (true, true)
        );
        assert_eq!(
            hf_select_monotone(shape, &moves, &cancel, "hybrid").unwrap(),
            (true, false)
        );
        for i in 0..129 {
            moves.push(CutSegment {
                from_model_mm: [0., 0., 3.],
                to_model_mm: [1., 1., 3.],
                spindle_on: true,
                rapid: false,
                nc_line: u32::try_from(129 + i).unwrap(),
            });
        }
        assert_eq!(
            hf_select_monotone(shape, &moves, &cancel, "").unwrap(),
            (false, false)
        );
        cancel.store(true, Ordering::Relaxed);
        assert!(hf_select_monotone(shape, &moves, &cancel, "").is_err());
        assert!(hf_index_resource_limit(
            "Indice NC supera 128 MiB de referencias"
        ));
        assert!(!hf_index_resource_limit("Calculo final cancelado"));
        assert!(!hf_index_resource_limit("Linea 1: movimiento NC no finito"));
    }

    #[test]
    fn pass_classification_exact_axes_and_fallback() {
        let mut moves = Vec::new();
        let mut push = |a, b, rapid| {
            moves.push(CutSegment {
                from_model_mm: a,
                to_model_mm: b,
                spindle_on: true,
                rapid,
                nc_line: 1,
            })
        };
        for i in 0..10 {
            let x = i as f64;
            push([x, 0., 1.], [x + 1., 0., 1.], false);
        }
        push([10., 0., 1.], [10., 1., 1.], true);
        for i in 0..9 {
            let x = 10. - i as f64;
            push([x, 1., 1.], [x - 1., 1., 1.], false);
        }
        for i in 0..8 {
            let y = 1. + i as f64;
            push([1., y, 1.], [1., y + 1., 1.], false);
        }
        push([1., 9., 1.], [2., 9. + 1e-10, 1.], false);
        push([2., 9., 1.], [3., 9., 1.], false);
        push([4., 9., 1.], [5., 9., 1.], false);
        push([5., 9., 1.], [5., 9., 2.], false);
        let s = hf_classify_passes(&moves, &AtomicBool::new(false)).unwrap();
        assert_eq!(s.passes, [2, 1]);
        assert_eq!(s.moves, [19, 8]);
        assert_eq!(s.reverse_passes, [1, 0]);
        assert_eq!(s.longest, [10, 8]);
        assert_eq!(s.short_moves, 2);
        assert_eq!(s.other_moves, 3);
        assert_eq!(s.rapid_moves, 1);
        assert_eq!(
            s.moves.iter().sum::<usize>() + s.short_moves + s.other_moves,
            moves.len()
        );
    }

    #[test]
    fn pass_classification_cancel_and_nonfinite() {
        let mut m = movements()[0];
        m.from_model_mm[0] = f64::NAN;
        assert_eq!(
            hf_classify_passes(&[m], &AtomicBool::new(false))
                .unwrap()
                .other_moves,
            1
        );
        assert!(hf_classify_passes(&[m], &AtomicBool::new(true)).is_err());
    }

    // Raw final calculation: no verification replacement is permitted here.
    // Flat and ball retain their dedicated analytical solver, as in production.
    fn production_geometry_case(shape: CutterShape) {
        let hybrid = matches!(shape, CutterShape::Profile(_));
        let cancel = AtomicBool::new(false);
        let progress = AtomicUsize::new(0);
        for (spacing, offset) in [(0.125, [0.0, 0.0, 0.0]), (0.13, [-4.25, 3.125, -2.75])] {
            let mut cfg = config(shape, spacing);
            cfg.cutter.cutting_length_mm = 30.0;
            cfg.stock.min_mm = offset;
            cfg.stock.size_mm = [34.0, 34.0, 8.0];
            cfg.height_budget_mib = 64;
            let grid = SparseMaterial::new(cfg).unwrap();
            let step = grid.spacing_mm();
            let radius = cfg.cutter.nominal_profile().unwrap().radius();
            let mut moves = Vec::new();
            let mut push = |a: [f64; 3], b: [f64; 3], rapid: bool| {
                moves.push(CutSegment {
                    from_model_mm: std::array::from_fn(|j| a[j] + offset[j]),
                    to_model_mm: std::array::from_fn(|j| b[j] + offset[j]),
                    spindle_on: !rapid,
                    rapid,
                    nc_line: u32::try_from(moves.len() + 1).unwrap(),
                });
            };
            // Cross tile boundaries with exact continuity and opposite directions.
            // Separate bands avoid hiding all errors under a single deeper pass.
            for (axis, reverse, fixed, mode) in [
                (0usize, false, 4.0, 0usize),
                (0, true, 4.3, 1),
                (1, false, 18.0, 2),
                (1, true, 18.4, 3),
                (0, false, 128.0 * step[1] - radius, 1),
                (0, true, 128.0 * step[1] + radius + 1e-8, 2),
                (1, false, 128.0 * step[0] + radius - 1e-8, 0),
                (0, false, 33.9, 3),
            ] {
                let point = |i: usize| {
                    let j = if reverse { 272 - i } else { i };
                    let q = -0.5 + j as f64 * 0.125;
                    let z = match mode {
                        0 => 3.5,
                        1 => 2.5 + 0.08 * q,
                        2 => 5.0 - 0.09 * q,
                        _ => 3.0 + 0.35 * (q * 1.7).sin(),
                    };
                    if axis == 0 {
                        [q, fixed, z]
                    } else {
                        [fixed, q, z]
                    }
                };
                for i in 0..272 {
                    push(point(i), point(i + 1), false);
                }
            }
            // General path fallback, zero motion, very short motion, rapid,
            // above stock, and below the stock bottom.
            push([1., 25., 6.], [6., 29., 2.], true);
            push([6., 29., 2.], [6., 29., -0.25], false);
            push([6., 29., -0.25], [6., 29., -0.25], false);
            push([9., 29., 3.], [9. + 1e-9, 29., 2.], false);
            push([0., 0., 9.], [34., 34., 9.], true);
            let mut reference = SparseMaterial::new(cfg).unwrap();
            for m in &moves {
                reference
                    .apply_profiled(m, 0.0, 1.0, None, false, false)
                    .unwrap();
            }
            assert!(!reference.tiles.is_empty());
            let compare = |actual: &SparseMaterial, mode: &str, workers: usize| {
                let mut count = 0usize;
                let mut max_error = 0.0_f64;
                let mut first = None;
                for y in 0..reference.cells[1] {
                    for x in 0..reference.cells[0] {
                        let a = actual.height_at(x, y).unwrap();
                        let b = reference.height_at(x, y).unwrap();
                        if a.to_bits() != b.to_bits() {
                            count += 1;
                            max_error = max_error.max((a - b).abs());
                            if first.is_none() {
                                first = Some((x, y, a, b));
                            }
                        }
                    }
                }
                eprintln!(
                    "[HF GEOMETRY] shape={shape:?} spacing={spacing} offset={offset:?} mode={mode} workers={workers} differences={count} max_error_mm={max_error:.12} first={first:?}"
                );
                assert_eq!(
                    count, 0,
                    "{shape:?} {mode} workers={workers} spacing={spacing} first={first:?} max_error={max_error}"
                );
                assert_eq!(
                    actual.height_fingerprint(),
                    reference.height_fingerprint(),
                    "tile representation differs: {shape:?} {mode} {workers}"
                );
                assert_eq!(actual.dirty_tiles, reference.dirty_tiles);
                assert_eq!(actual.stats().checkpoints, 0);
                assert_eq!(actual.stats().cursor, moves.len() as f64);
                assert_eq!(progress.load(Ordering::Relaxed), moves.len());
            };
            let mut bvh = SparseMaterial::new(cfg).unwrap();
            bvh.calculate_final_tiled_workers(&moves, &cancel, &progress, true, 1)
                .unwrap();
            compare(&bvh, "bvh", 1);
            for workers in [1, 2, 4, 8] {
                let mut actual = SparseMaterial::new(cfg).unwrap();
                actual
                    .calculate_final_tiled_experiment(
                        &moves, &cancel, &progress, true, workers, hybrid, false,
                    )
                    .unwrap();
                compare(
                    &actual,
                    if hybrid { "raw_hybrid" } else { "analytic_bvh" },
                    workers,
                );
            }
        }
    }

    #[test]
    fn production_geometry_flat() {
        production_geometry_case(CutterShape::Flat);
    }
    #[test]
    fn production_geometry_ball() {
        production_geometry_case(CutterShape::Ball);
    }
    #[test]
    fn production_geometry_bull_nose() {
        use crate::cam_geometry::tool_profile::CutterGeometry;
        production_geometry_case(CutterShape::Profile(CutterGeometry::BullNose {
            diameter_model: 2.0,
            corner_radius_model: 0.3,
        }));
    }
    #[test]
    fn production_geometry_vbit() {
        use crate::cam_geometry::tool_profile::CutterGeometry;
        production_geometry_case(CutterShape::Profile(CutterGeometry::VBit {
            diameter_model: 2.0,
            included_angle_deg: 60.0,
        }));
    }
    #[test]
    fn production_geometry_conical_flat() {
        use crate::cam_geometry::tool_profile::CutterGeometry;
        production_geometry_case(CutterShape::Profile(CutterGeometry::ConicalFlat {
            diameter_model: 2.0,
            tip_diameter_model: 0.2,
            included_angle_deg: 60.0,
        }));
    }
    #[test]
    fn production_geometry_conical_ball() {
        use crate::cam_geometry::tool_profile::CutterGeometry;
        production_geometry_case(CutterShape::Profile(CutterGeometry::ConicalBall {
            diameter_model: 2.0,
            tip_sphere_radius_model: 0.1,
            included_angle_deg: 9.0,
        }));
    }

    #[test]
    fn production_geometry_raw_hybrid_rejects_invalid_and_cancelled() {
        use crate::cam_geometry::tool_profile::CutterGeometry;
        let mut cfg = config(
            CutterShape::Profile(CutterGeometry::ConicalBall {
                diameter_model: 2.0,
                tip_sphere_radius_model: 0.1,
                included_angle_deg: 9.0,
            }),
            0.125,
        );
        cfg.cutter.cutting_length_mm = 30.0;
        let mut field = SparseMaterial::new(cfg).unwrap();
        let cancel = AtomicBool::new(true);
        let progress = AtomicUsize::new(0);
        let mut moves = movements();
        let original = field.height_fingerprint();
        assert!(
            field
                .calculate_final_tiled_experiment(&moves, &cancel, &progress, true, 8, true, false)
                .is_err()
        );
        cancel.store(false, Ordering::Relaxed);
        moves[3].to_model_mm[0] = f64::NAN;
        assert!(
            field
                .calculate_final_tiled_experiment(&moves, &cancel, &progress, true, 8, true, false)
                .is_err()
        );
        assert_eq!(field.height_fingerprint(), original);
        assert!(field.tiles.is_empty() && field.dirty_tiles.is_empty());
        assert_eq!(field.cursor, 0.0);
    }

    #[test]
    fn production_geometry_raw_hybrid_budget_failure_is_atomic() {
        use crate::cam_geometry::tool_profile::CutterGeometry;
        let mut cfg = config(
            CutterShape::Profile(CutterGeometry::ConicalBall {
                diameter_model: 2.0,
                tip_sphere_radius_model: 0.1,
                included_angle_deg: 9.0,
            }),
            0.25,
        );
        cfg.cutter.cutting_length_mm = 30.0;
        cfg.stock.size_mm = [160.0, 160.0, 8.0];
        cfg.height_budget_mib = 1;
        let mut moves = Vec::new();
        // 5x5 fully distinct tiles, each actually cut: 25*64 KiB > 1 MiB.
        for y in [16., 48., 80., 112., 144.] {
            for i in 0..160 {
                moves.push(CutSegment {
                    from_model_mm: [i as f64, y, 2.0],
                    to_model_mm: [(i + 1) as f64, y, 2.0],
                    spindle_on: true,
                    rapid: false,
                    nc_line: u32::try_from(moves.len() + 1).unwrap(),
                });
            }
        }
        let cancel = AtomicBool::new(false);
        let progress = AtomicUsize::new(0);
        let mut field = SparseMaterial::new(cfg).unwrap();
        let original = field.height_fingerprint();
        let err = field
            .calculate_final_tiled_experiment(&moves, &cancel, &progress, true, 8, true, false)
            .unwrap_err();
        assert!(
            err.to_lowercase().contains("presupuesto"),
            "unexpected error: {err}"
        );
        assert_eq!(field.height_fingerprint(), original);
        assert!(field.tiles.is_empty() && field.dirty_tiles.is_empty());
        assert_eq!(field.cursor, 0.0);
    }

    #[test]
    fn monotone_hybrid_verified_mixed_nc() {
        use crate::cam_geometry::tool_profile::CutterGeometry;
        let mut cfg = config(
            CutterShape::Profile(CutterGeometry::ConicalBall {
                diameter_model: 2.0,
                tip_sphere_radius_model: 0.1,
                included_angle_deg: 9.0,
            }),
            0.1,
        );
        cfg.cutter.cutting_length_mm = 30.0;
        cfg.stock.min_mm = [-2.0, 1.0, -3.0];
        cfg.stock.size_mm = [20.0, 16.0, 20.0];
        let mut moves = Vec::new();
        let mut push = |a, b, rapid| {
            moves.push(CutSegment {
                from_model_mm: a,
                to_model_mm: b,
                spindle_on: true,
                rapid,
                nc_line: 1,
            })
        };
        for (axis, reverse, fixed) in [
            (0usize, false, 4.0),
            (0, true, 4.3),
            (1, false, 7.0),
            (1, true, 7.2),
        ] {
            let point = |i: usize| {
                let t = if reverse { 120 - i } else { i };
                let q = 2.0 + t as f64 * 0.1;
                let z = 5.0 + 0.3 * (q * 2.7).sin();
                if axis == 0 {
                    [q, fixed, z]
                } else {
                    [fixed, q, z]
                }
            };
            for i in 0..120 {
                push(point(i), point(i + 1), false);
            }
        }
        push([2., 2., 9.], [8., 8., 3.], true);
        push([8., 8., 3.], [8., 8., 1.], false);
        let cancel = AtomicBool::new(false);
        let progress = AtomicUsize::new(0);
        let mut reference = SparseMaterial::new(cfg).unwrap();
        reference
            .calculate_final_tiled_workers(&moves, &cancel, &progress, true, 1)
            .unwrap();
        let mut experiment = SparseMaterial::new(cfg).unwrap();
        experiment
            .calculate_final_tiled_mode(&moves, &cancel, &progress, true, 1, true)
            .unwrap();
        assert_eq!(
            reference.height_fingerprint(),
            experiment.height_fingerprint()
        );
        assert_eq!(reference.dirty_tiles, experiment.dirty_tiles);
        assert_eq!(progress.load(Ordering::Relaxed), moves.len());
        let mut raw = SparseMaterial::new(cfg).unwrap();
        let mut stats = HfMonotoneStats::default();
        let ids: Vec<u32> = (0..moves.len() as u32).collect();
        raw.hf_monotone_tile(
            (0, 0),
            &ids,
            &moves,
            &cancel,
            true,
            true,
            true,
            true,
            &mut stats,
        )
        .unwrap();
        assert_eq!(stats.runs, 4);
        assert_eq!(stats.run_refs, 480);
        assert_eq!(stats.general_refs, 2);
        assert!(stats.calls > 0);
    }

    #[test]
    fn monotone_longitudinal_block_pruning_matches_reference() {
        use crate::cam_geometry::tool_profile::CutterGeometry;
        let mut cfg = config(
            CutterShape::Profile(CutterGeometry::ConicalBall {
                diameter_model: 2.0,
                tip_sphere_radius_model: 0.1,
                included_angle_deg: 9.0,
            }),
            0.1,
        );
        cfg.cutter.cutting_length_mm = 30.0;
        cfg.stock.size_mm = [12.7, 2.4, 8.0];
        let mut moves = Vec::new();
        for pass in 0..2 {
            let p = |i: usize| {
                let x = i as f64 * 0.1;
                let z = if pass == 0 {
                    1.0 + ((x - 5.0).clamp(0.0, 1.0)) * 5.0
                } else {
                    3.0
                };
                [x, 1.2, z]
            };
            for i in 0..127 {
                moves.push(CutSegment {
                    from_model_mm: p(i),
                    to_model_mm: p(i + 1),
                    spindle_on: true,
                    rapid: false,
                    nc_line: u32::try_from(moves.len() + 1).unwrap(),
                });
            }
        }
        let ids: Vec<u32> = (0..moves.len() as u32).collect();
        let cancel = AtomicBool::new(false);
        let mut raw = SparseMaterial::new(cfg).unwrap();
        let mut stats = HfMonotoneStats::default();
        raw.hf_monotone_tile(
            (0, 0),
            &ids,
            &moves,
            &cancel,
            true,
            true,
            true,
            true,
            &mut stats,
        )
        .unwrap();
        if !std::env::var_os("LAGUCAM_HEIGHTFIELD_NO_MONO_BLOCKS").is_some_and(|v| v == "1") {
            assert!(stats.blocks_tested > 0);
            assert!(stats.blocks_pruned > 0);
        }
        let mut reference = SparseMaterial::new(cfg).unwrap();
        let mut tree = HfTreeStats {
            effective_radius: true,
            ..HfTreeStats::default()
        };
        reference
            .hf_tree_tile((0, 0), &ids, &moves, &cancel, &mut None, true, &mut tree)
            .unwrap();
        assert_eq!(raw.height_fingerprint(), reference.height_fingerprint());
        let mut single = SparseMaterial::new(cfg).unwrap();
        let progress = AtomicUsize::new(0);
        single
            .calculate_final_tiled_experiment(&moves, &cancel, &progress, true, 1, true, false)
            .unwrap();
        assert_eq!(single.height_fingerprint(), reference.height_fingerprint());
        assert_eq!(progress.load(Ordering::Relaxed), moves.len());
    }

    #[test]
    fn monotone_transverse_order_matches_reference() {
        use crate::cam_geometry::tool_profile::CutterGeometry;
        let mut cfg = config(
            CutterShape::Profile(CutterGeometry::ConicalBall {
                diameter_model: 2.0,
                tip_sphere_radius_model: 0.1,
                included_angle_deg: 9.0,
            }),
            0.125,
        );
        cfg.cutter.cutting_length_mm = 30.0;
        cfg.stock.size_mm = [8.0, 4.0, 8.0];
        let mut moves = Vec::new();
        // Deliberately non-spatial NC order, close parallel passes, both
        // directions and different heights. Exact binary XY increments.
        for (p, y) in [1.75, 1.0, 2.0, 1.25, 1.5].into_iter().enumerate() {
            let point = |i: usize| {
                let j = if p % 2 == 0 { i } else { 64 - i };
                [j as f64 * 0.125, y, 3.0 + (p % 3) as f64 * 0.125]
            };
            for i in 0..64 {
                moves.push(CutSegment {
                    from_model_mm: point(i),
                    to_model_mm: point(i + 1),
                    spindle_on: true,
                    rapid: false,
                    nc_line: u32::try_from(moves.len() + 1).unwrap(),
                });
            }
        }
        let ids: Vec<u32> = (0..moves.len() as u32).collect();
        let cancel = AtomicBool::new(false);
        let mut raw = SparseMaterial::new(cfg).unwrap();
        let mut stats = HfMonotoneStats::default();
        raw.hf_monotone_tile(
            (0, 0),
            &ids,
            &moves,
            &cancel,
            true,
            true,
            true,
            true,
            &mut stats,
        )
        .unwrap();
        assert_eq!(stats.runs, 5);
        assert!(stats.rows_pruned > 0);
        assert!(stats.calls > 0);
        let mut reference = SparseMaterial::new(cfg).unwrap();
        let mut tree = HfTreeStats {
            effective_radius: true,
            ..HfTreeStats::default()
        };
        reference
            .hf_tree_tile((0, 0), &ids, &moves, &cancel, &mut None, true, &mut tree)
            .unwrap();
        assert_eq!(raw.height_fingerprint(), reference.height_fingerprint());
        for y in 0..raw.cells()[1] {
            for x in 0..raw.cells()[0] {
                assert_eq!(raw.height_at(x, y), reference.height_at(x, y));
            }
        }
    }

    #[test]
    fn monotone_verification_replaces_different_tile() {
        let cfg = config(CutterShape::Flat, 0.1);
        let mut a = SparseMaterial::new(cfg).unwrap();
        let mut b = SparseMaterial::new(cfg).unwrap();
        let top = cfg.stock.size_mm[2] as f32;
        a.lower_sample(0, 0, 1.0, top);
        b.lower_sample(0, 0, 2.0, top);
        a.lower_sample(1, 0, 3.0, top);
        let mut stats = HfMonotoneStats::default();
        a.hf_verify_monotone_tile(&mut b, (0, 0), &mut stats);
        assert_eq!(stats.different_tiles, 1);
        assert_eq!(stats.different_bits, 2);
        assert_eq!(stats.lower_samples, 2);
        assert_eq!(stats.max_error_mm, 5.0);
        assert_eq!(a.height_at(0, 0), Some(2.0));
        assert_eq!(a.height_at(1, 0), Some(top as f64));
        let mut empty = SparseMaterial::new(cfg).unwrap();
        a.hf_verify_monotone_tile(&mut empty, (0, 0), &mut stats);
        assert!(a.tiles.is_empty());
        assert!(a.dirty_tiles.is_empty());
    }

    #[test]
    fn monotone_parallel_matches_serial_raw_and_verified() {
        use crate::cam_geometry::tool_profile::CutterGeometry;
        let mut cfg = config(
            CutterShape::Profile(CutterGeometry::ConicalBall {
                diameter_model: 2.0,
                tip_sphere_radius_model: 0.1,
                included_angle_deg: 9.0,
            }),
            0.125,
        );
        cfg.cutter.cutting_length_mm = 30.0;
        cfg.stock.size_mm = [40.0, 40.0, 8.0];
        let mut moves = Vec::new();
        for (axis, reverse, fixed) in [
            (0usize, false, 4.0),
            (0, true, 17.0),
            (0, false, 33.0),
            (1, true, 19.0),
        ] {
            let point = |i: usize| {
                let j = if reverse { 320 - i } else { i };
                let q = j as f64 * 0.125;
                let z = 3.0 + 0.2 * (q * 0.7).sin();
                if axis == 0 {
                    [q, fixed, z]
                } else {
                    [fixed, q, z]
                }
            };
            for i in 0..320 {
                moves.push(CutSegment {
                    from_model_mm: point(i),
                    to_model_mm: point(i + 1),
                    spindle_on: true,
                    rapid: false,
                    nc_line: u32::try_from(moves.len() + 1).unwrap(),
                });
            }
        }
        moves.push(CutSegment {
            from_model_mm: [0., 0., 6.],
            to_model_mm: [40., 40., 3.],
            spindle_on: true,
            rapid: true,
            nc_line: u32::try_from(moves.len() + 1).unwrap(),
        });
        let cancel = AtomicBool::new(false);
        let progress = AtomicUsize::new(0);
        for verify in [false, true] {
            let mut serial = SparseMaterial::new(cfg).unwrap();
            serial
                .calculate_final_tiled_experiment(&moves, &cancel, &progress, true, 1, true, verify)
                .unwrap();
            for workers in [2, 4, 8] {
                let mut parallel = SparseMaterial::new(cfg).unwrap();
                parallel
                    .calculate_final_tiled_experiment(
                        &moves, &cancel, &progress, true, workers, true, verify,
                    )
                    .unwrap();
                assert_eq!(serial.height_fingerprint(), parallel.height_fingerprint());
                assert_eq!(serial.dirty_tiles, parallel.dirty_tiles);
                for y in 0..serial.cells[1] {
                    for x in 0..serial.cells[0] {
                        assert_eq!(serial.height_at(x, y), parallel.height_at(x, y));
                    }
                }
                assert_eq!(progress.load(Ordering::Relaxed), moves.len());
            }
        }
    }

    #[test]
    fn monotone_hybrid_cancel_does_not_publish() {
        let mut field = SparseMaterial::new(config(CutterShape::Flat, 0.1)).unwrap();
        let cancel = AtomicBool::new(true);
        let progress = AtomicUsize::new(0);
        assert!(
            field
                .calculate_final_tiled_mode(&movements(), &cancel, &progress, true, 1, true)
                .is_err()
        );
        assert!(field.tiles.is_empty());
        assert_eq!(field.cursor, 0.0);
        assert!(field.dirty_tiles.is_empty());
    }

    #[test]
    fn tiled_final_matches_sequential_all_profiles() {
        use crate::cam_geometry::tool_profile::CutterGeometry;
        let shapes = [
            CutterShape::Flat,
            CutterShape::Ball,
            CutterShape::Profile(CutterGeometry::BullNose {
                diameter_model: 2.0,
                corner_radius_model: 0.3,
            }),
            CutterShape::Profile(CutterGeometry::VBit {
                diameter_model: 2.0,
                included_angle_deg: 60.0,
            }),
            CutterShape::Profile(CutterGeometry::ConicalFlat {
                diameter_model: 2.0,
                tip_diameter_model: 0.2,
                included_angle_deg: 60.0,
            }),
            CutterShape::Profile(CutterGeometry::ConicalBall {
                diameter_model: 2.0,
                tip_sphere_radius_model: 0.1,
                included_angle_deg: 9.0,
            }),
        ];
        let cancel = AtomicBool::new(false);
        let progress = AtomicUsize::new(0);
        for shape in shapes {
            let mut cfg = config(shape, 0.1);
            cfg.cutter.cutting_length_mm = 30.0;
            cfg.stock.min_mm = [-4.0, 3.0, -2.0];
            let paths = [
                ([0., 0., 9.], [0., 0., 3.]),
                ([0., 0., 3.], [20., 20., 2.]),
                ([20., 20., 2.], [0., 20., 4.]),
                ([0., 12.8, 2.], [20., 12.8, 2.]),
                ([12.8, 12.8, 7.], [12.8, 12.8, 1.]),
                ([-3., 5., 2.], [-3., 15., 1.]),
                ([20., 0., 9.], [0., 20., 9.]),
            ];
            let moves: Vec<_> = paths
                .into_iter()
                .enumerate()
                .map(|(i, (a, b))| CutSegment {
                    from_model_mm: std::array::from_fn(|j| a[j] + cfg.stock.min_mm[j]),
                    to_model_mm: std::array::from_fn(|j| b[j] + cfg.stock.min_mm[j]),
                    spindle_on: true,
                    rapid: false,
                    nc_line: u32::try_from(i + 1).unwrap(),
                })
                .collect();
            let mut reference = SparseMaterial::new(cfg).unwrap();
            for m in &moves {
                reference
                    .apply_profiled(m, 0.0, 1.0, None, false, false)
                    .unwrap();
            }
            let mut tiled = SparseMaterial::new(cfg).unwrap();
            tiled
                .calculate_final_tiled(&moves, &cancel, &progress)
                .unwrap();
            for y in 0..tiled.cells()[1] {
                for x in 0..tiled.cells()[0] {
                    assert_eq!(
                        reference.height_at(x, y),
                        tiled.height_at(x, y),
                        "{shape:?} {x},{y}"
                    );
                }
            }
            assert_eq!(reference.height_fingerprint(), tiled.height_fingerprint());
            let mut hierarchical = SparseMaterial::new(cfg).unwrap();
            hierarchical
                .calculate_final_tiled_impl(&moves, &cancel, &progress, true)
                .unwrap();
            for y in 0..hierarchical.cells()[1] {
                for x in 0..hierarchical.cells()[0] {
                    assert_eq!(
                        reference.height_at(x, y),
                        hierarchical.height_at(x, y),
                        "hierarchy {shape:?} {x},{y}"
                    );
                }
            }
            assert_eq!(
                reference.height_fingerprint(),
                hierarchical.height_fingerprint()
            );
            assert_eq!(progress.load(Ordering::Relaxed), moves.len());
            assert_eq!(tiled.stats().checkpoints, 0);
        }
    }

    #[test]
    fn effective_radius_matches_nominal_sweep() {
        use crate::cam_geometry::tool_profile::CutterGeometry;
        let shapes = [
            CutterGeometry::BullNose {
                diameter_model: 2.0,
                corner_radius_model: 0.5,
            },
            CutterGeometry::VBit {
                diameter_model: 2.0,
                included_angle_deg: 9.0,
            },
            CutterGeometry::ConicalFlat {
                diameter_model: 2.0,
                tip_diameter_model: 0.2,
                included_angle_deg: 9.0,
            },
            CutterGeometry::ConicalBall {
                diameter_model: 2.0,
                tip_sphere_radius_model: 0.1,
                included_angle_deg: 9.0,
            },
        ];
        for geometry in shapes {
            let mut cfg = config(CutterShape::Profile(geometry), 0.05);
            cfg.cutter.cutting_length_mm = 30.0;
            cfg.stock.min_mm = [-4.0, 3.0, -2.0];
            let mut reference = SparseMaterial::new(cfg).unwrap();
            let mut clipped = SparseMaterial::new(cfg).unwrap();
            let rect = (0, 127, 0, 127);
            let mut diag = FinalDiagnostics::default();
            let paths = [
                ([1.0, 2.0, 7.9], [5.0, 2.0, 7.8]),
                ([1.0, 2.0, 7.7], [5.0, 2.0, 7.7]),
                ([3.0, 3.0, 8.0], [3.0, 3.0, 7.6]),
                ([3.0, 3.0, 7.6], [3.00001, 3.00001, 7.5]),
            ];
            for (i, (a, b)) in paths.into_iter().enumerate() {
                let m = CutSegment {
                    from_model_mm: std::array::from_fn(|j| a[j] + cfg.stock.min_mm[j]),
                    to_model_mm: std::array::from_fn(|j| b[j] + cfg.stock.min_mm[j]),
                    spindle_on: true,
                    rapid: false,
                    nc_line: u32::try_from(i + 1).unwrap(),
                };
                let top = clipped.hf_rect_max((0, 0), rect);
                reference
                    .apply_profiled_region(&m, 0.0, 1.0, None, false, false, Some(rect), None)
                    .unwrap();
                clipped
                    .apply_profiled_region(
                        &m,
                        0.0,
                        1.0,
                        Some(&mut diag),
                        true,
                        true,
                        Some(rect),
                        Some((top, 0.001)),
                    )
                    .unwrap();
                for y in rect.2..=rect.3 {
                    for x in rect.0..=rect.1 {
                        assert_eq!(
                            reference.height_at(x, y),
                            clipped.height_at(x, y),
                            "{geometry:?} {x},{y}"
                        );
                    }
                }
            }
            assert_eq!(reference.height_fingerprint(), clipped.height_fingerprint());
            assert!(diag.effective_radius_candidates_pruned > 0, "{geometry:?}");
        }
    }

    #[test]
    fn hierarchy_repeated_paths_match_unpruned() {
        use crate::cam_geometry::tool_profile::CutterGeometry;
        let mut cfg = config(
            CutterShape::Profile(CutterGeometry::ConicalBall {
                diameter_model: 2.0,
                tip_sphere_radius_model: 0.1,
                included_angle_deg: 9.0,
            }),
            0.1,
        );
        cfg.cutter.cutting_length_mm = 30.0;
        let mut moves = Vec::new();
        for i in 0..48 {
            let y = 4.0 + (i % 12) as f64 * 0.35;
            let z = 1.0 + (i / 12) as f64 * 0.6;
            moves.push(CutSegment {
                from_model_mm: [2.0, y, z],
                to_model_mm: [18.0, y + 0.15, z + 0.2],
                spindle_on: true,
                rapid: false,
                nc_line: u32::try_from(i + 1).unwrap(),
            });
        }
        let mut reference = SparseMaterial::new(cfg).unwrap();
        for m in &moves {
            reference
                .apply_profiled(m, 0.0, 1.0, None, false, false)
                .unwrap();
        }
        let mut field = SparseMaterial::new(cfg).unwrap();
        let cancel = AtomicBool::new(false);
        let progress = AtomicUsize::new(0);
        field
            .calculate_final_tiled_impl(&moves, &cancel, &progress, true)
            .unwrap();
        assert_eq!(reference.height_fingerprint(), field.height_fingerprint());
        for y in 0..field.cells()[1] {
            for x in 0..field.cells()[0] {
                assert_eq!(reference.height_at(x, y), field.height_at(x, y), "{x},{y}");
            }
        }
    }

    #[test]
    fn parallel_tiles_match_serial_all_profiles() {
        use crate::cam_geometry::tool_profile::CutterGeometry;
        let shapes = [
            CutterShape::Flat,
            CutterShape::Ball,
            CutterShape::Profile(CutterGeometry::BullNose {
                diameter_model: 2.0,
                corner_radius_model: 0.3,
            }),
            CutterShape::Profile(CutterGeometry::VBit {
                diameter_model: 2.0,
                included_angle_deg: 60.0,
            }),
            CutterShape::Profile(CutterGeometry::ConicalFlat {
                diameter_model: 2.0,
                tip_diameter_model: 0.2,
                included_angle_deg: 60.0,
            }),
            CutterShape::Profile(CutterGeometry::ConicalBall {
                diameter_model: 2.0,
                tip_sphere_radius_model: 0.1,
                included_angle_deg: 9.0,
            }),
        ];
        let cancel = AtomicBool::new(false);
        let progress = AtomicUsize::new(0);
        for shape in shapes {
            let mut cfg = config(shape, 0.1);
            cfg.cutter.cutting_length_mm = 30.0;
            cfg.stock.min_mm = [-4.0, 3.0, -2.0];
            cfg.stock.size_mm = [40.0, 30.0, 8.0];
            let paths = [
                ([0., 0., 9.], [0., 0., 3.]),
                ([0., 0., 3.], [40., 30., 2.]),
                ([40., 30., 2.], [0., 30., 4.]),
                ([0., 12.8, 2.], [40., 12.8, 2.]),
                ([12.8, 12.8, 7.], [12.8, 12.8, 1.]),
                ([40., 0., 7.], [0., 30., 6.]),
            ];
            let moves: Vec<_> = paths
                .into_iter()
                .enumerate()
                .map(|(i, (a, b))| CutSegment {
                    from_model_mm: std::array::from_fn(|j| a[j] + cfg.stock.min_mm[j]),
                    to_model_mm: std::array::from_fn(|j| b[j] + cfg.stock.min_mm[j]),
                    spindle_on: true,
                    rapid: false,
                    nc_line: u32::try_from(i + 1).unwrap(),
                })
                .collect();
            for hierarchical in [false, true] {
                let mut serial = SparseMaterial::new(cfg).unwrap();
                serial
                    .calculate_final_tiled_workers(&moves, &cancel, &progress, hierarchical, 1)
                    .unwrap();
                for workers in [2, 4, 8] {
                    let mut parallel = SparseMaterial::new(cfg).unwrap();
                    parallel
                        .calculate_final_tiled_workers(
                            &moves,
                            &cancel,
                            &progress,
                            hierarchical,
                            workers,
                        )
                        .unwrap();
                    assert_eq!(
                        serial.height_fingerprint(),
                        parallel.height_fingerprint(),
                        "{shape:?} {workers} {hierarchical}"
                    );
                    for y in 0..serial.cells()[1] {
                        for x in 0..serial.cells()[0] {
                            assert_eq!(serial.height_at(x, y), parallel.height_at(x, y));
                        }
                    }
                    assert_eq!(serial.stats().tiles, parallel.stats().tiles);
                    assert_eq!(serial.dirty_tiles, parallel.dirty_tiles);
                    assert_eq!(progress.load(Ordering::Relaxed), moves.len());
                }
            }
        }
    }

    #[test]
    fn parallel_tiles_cancelled_or_invalid_do_not_publish() {
        let mut field = SparseMaterial::new(config(CutterShape::Flat, 0.1)).unwrap();
        let cancel = AtomicBool::new(true);
        let progress = AtomicUsize::new(0);
        assert!(
            field
                .calculate_final_tiled_workers(&movements(), &cancel, &progress, true, 4)
                .is_err()
        );
        cancel.store(false, Ordering::Relaxed);
        let mut moves = movements();
        moves[3].to_model_mm[0] = f64::NAN;
        assert!(
            field
                .calculate_final_tiled_workers(&moves, &cancel, &progress, true, 4)
                .is_err()
        );
        assert_eq!(field.stats().tiles, 0);
        assert_eq!(field.stats().cursor, 0.0);
        assert!(field.dirty_tiles.is_empty());
    }

    #[test]
    fn tiled_final_rejects_invalid_and_cancelled_without_publication() {
        let mut field = SparseMaterial::new(config(CutterShape::Flat, 0.1)).unwrap();
        let cancel = AtomicBool::new(true);
        let progress = AtomicUsize::new(0);
        assert!(
            field
                .calculate_final_tiled(&movements(), &cancel, &progress)
                .is_err()
        );
        assert!(
            field
                .calculate_final_tiled_impl(&movements(), &cancel, &progress, true)
                .is_err()
        );
        assert_eq!(field.stats().tiles, 0);
        cancel.store(false, Ordering::Relaxed);
        let mut moves = movements();
        moves[3].to_model_mm[0] = f64::NAN;
        assert!(
            field
                .calculate_final_tiled(&moves, &cancel, &progress)
                .is_err()
        );
        assert!(
            field
                .calculate_final_tiled_impl(&moves, &cancel, &progress, true)
                .is_err()
        );
        assert_eq!(field.stats().tiles, 0);
        assert_eq!(field.stats().cursor, 0.0);
    }

    #[test]
    fn final_without_history_matches_full_seek() {
        for shape in [CutterShape::Flat, CutterShape::Ball] {
            let segments = movements();
            let mut timeline = SparseMaterial::new(config(shape, 0.1)).unwrap();
            timeline.seek(&segments, segments.len() as f64).unwrap();
            let mut final_field = SparseMaterial::new(config(shape, 0.1)).unwrap();
            let cancelled = AtomicBool::new(false);
            let progress = AtomicUsize::new(0);
            final_field
                .calculate_final(&segments, &cancelled, &progress)
                .unwrap();
            assert_eq!(progress.load(Ordering::Relaxed), segments.len());
            assert_eq!(final_field.stats().checkpoints, 0);
            for y in (0..201).step_by(13) {
                for x in (0..201).step_by(11) {
                    assert_eq!(final_field.height_at(x, y), timeline.height_at(x, y));
                }
            }
        }
    }

    #[test]
    fn final_regions_can_be_republished_after_dirty_regions_are_consumed() {
        let mut final_field = SparseMaterial::new(config(CutterShape::Ball, 0.1)).unwrap();
        let segments = movements();
        final_field
            .calculate_final(&segments, &AtomicBool::new(false), &AtomicUsize::new(0))
            .unwrap();
        let original = final_field.take_dirty_regions();
        assert!(!original.is_empty());
        assert!(final_field.take_dirty_regions().is_empty());
        let mut playback = final_field.fresh().unwrap();
        playback.seek(&segments, 0.5).unwrap();
        for _ in 0..2 {
            let restored = final_field.all_regions();
            assert_eq!(restored.len(), original.len());
            for (a, b) in restored.iter().zip(&original) {
                assert_eq!((a.x, a.y, a.width, a.height), (b.x, b.y, b.width, b.height));
                assert_eq!(a.values, b.values);
            }
        }
        assert_eq!(final_field.stats().cursor, segments.len() as f64);
        assert!(final_field.take_dirty_regions().is_empty());
    }

    #[test]
    fn final_cancel_does_not_publish_a_result() {
        let mut field = SparseMaterial::new(config(CutterShape::Ball, 0.1)).unwrap();
        let cancelled = AtomicBool::new(true);
        let progress = AtomicUsize::new(0);
        assert!(
            field
                .calculate_final(&movements(), &cancelled, &progress)
                .is_err()
        );
        assert_eq!(progress.load(Ordering::Relaxed), 0);
    }

    #[test]
    fn operations_preserve_material_and_match_one_continuous_sweep() {
        for shape in [CutterShape::Flat, CutterShape::Ball] {
            let moves = movements();
            let mut field = SparseMaterial::new(config(shape, 0.1)).unwrap();
            let mut reference = SparseMaterial::new(config(shape, 0.1)).unwrap();
            let cancel = AtomicBool::new(false);
            let progress = AtomicUsize::new(0);
            field
                .apply_operation(&moves[..2], &cancel, &progress)
                .unwrap();
            assert_eq!(progress.load(Ordering::Relaxed), 2);
            assert!(field.height_at(100, 50).unwrap() < 8.0);
            let first = field.height_at(100, 50).unwrap();
            field
                .apply_operation(&moves[2..], &cancel, &progress)
                .unwrap();
            reference
                .calculate_final(&moves, &cancel, &progress)
                .unwrap();
            for y in 0..201 {
                for x in 0..201 {
                    assert_eq!(field.height_at(x, y), reference.height_at(x, y));
                }
            }
            assert!(field.height_at(100, 50).unwrap() <= first);
            assert_eq!(field.stats().cursor, 0.0);
            assert_eq!(field.stats().checkpoints, 0);
            assert!(field.seek(&moves, 1.0).is_err());
            assert!(field.calculate_final(&moves, &cancel, &progress).is_err());
        }
    }

    #[test]
    fn operations_multiple_cutters_match_unpruned_reference() {
        use crate::cam_geometry::tool_profile::CutterGeometry;
        let cfg = config(CutterShape::Flat, 0.125);
        let cutters = [
            CutterSpec {
                diameter_mm: 4.0,
                cutting_length_mm: 8.0,
                shape: CutterShape::Flat,
            },
            CutterSpec {
                diameter_mm: 3.0,
                cutting_length_mm: 8.0,
                shape: CutterShape::Ball,
            },
            CutterSpec {
                diameter_mm: 2.0,
                cutting_length_mm: 30.0,
                shape: CutterShape::Profile(CutterGeometry::BullNose {
                    diameter_model: 2.0,
                    corner_radius_model: 0.3,
                }),
            },
            CutterSpec {
                diameter_mm: 2.0,
                cutting_length_mm: 30.0,
                shape: CutterShape::Profile(CutterGeometry::VBit {
                    diameter_model: 2.0,
                    included_angle_deg: 60.0,
                }),
            },
            CutterSpec {
                diameter_mm: 2.0,
                cutting_length_mm: 30.0,
                shape: CutterShape::Profile(CutterGeometry::ConicalFlat {
                    diameter_model: 2.0,
                    tip_diameter_model: 0.2,
                    included_angle_deg: 9.0,
                }),
            },
            CutterSpec {
                diameter_mm: 2.0,
                cutting_length_mm: 30.0,
                shape: CutterShape::Profile(CutterGeometry::ConicalBall {
                    diameter_model: 2.0,
                    tip_sphere_radius_model: 0.1,
                    included_angle_deg: 9.0,
                }),
            },
        ];
        let mut actual = SparseMaterial::new(cfg).unwrap();
        let mut reference = SparseMaterial::new(cfg).unwrap();
        let cancel = AtomicBool::new(false);
        let progress = AtomicUsize::new(0);
        // Return to the first tool after all six profiles; both short and dense
        // operations, overlapping cuts and fresh material, multiple tiles.
        for (op, cutter) in cutters.into_iter().chain([cutters[0]]).enumerate() {
            let point = |i: usize| {
                let x = 1.0 + i as f64 * 0.125;
                [
                    x,
                    5.0 + op as f64 * 1.5,
                    5.0 - op as f64 * 0.5 + 0.125 * (x * 0.5).sin(),
                ]
            };
            let count = if op == 6 { 32 } else { 144 };
            let moves: Vec<_> = (0..count)
                .map(|i| CutSegment {
                    from_model_mm: point(i),
                    to_model_mm: point(i + 1),
                    spindle_on: true,
                    rapid: false,
                    nc_line: u32::try_from(i + 1).unwrap(),
                })
                .collect();
            let before = actual.tiles.clone();
            actual.take_dirty_regions();
            actual
                .apply_operation_with_cutter(cutter, &moves, &cancel, &progress)
                .unwrap();
            reference.config.cutter = cutter;
            for m in &moves {
                reference
                    .apply_profiled(m, 0.0, 1.0, None, false, false)
                    .unwrap();
            }
            assert_eq!(
                actual.height_fingerprint(),
                reference.height_fingerprint(),
                "operation {op}"
            );
            for y in 0..actual.cells[1] {
                for x in 0..actual.cells[0] {
                    assert_eq!(
                        actual.height_at(x, y),
                        reference.height_at(x, y),
                        "operation {op} at {x},{y}"
                    );
                }
            }
            for (key, old) in before {
                let now = &actual.tiles[&key];
                assert!(now.iter().zip(old.iter()).all(|(a, b)| a <= b));
                if now.as_ref() == old.as_ref() {
                    assert!(Arc::ptr_eq(now, &old));
                    assert!(!actual.dirty_tiles.contains(&key));
                } else {
                    assert!(actual.dirty_tiles.contains(&key));
                }
            }
            assert_eq!(actual.config.cutter, cfg.cutter);
            assert_eq!(progress.load(Ordering::Relaxed), moves.len());
            assert_eq!(actual.cursor, 0.0);
            assert!(actual.snapshots.is_empty());
        }
    }

    #[test]
    fn operation_new_cutter_failure_keeps_previous_state() {
        let cfg = config(CutterShape::Flat, 0.125);
        let mut field = SparseMaterial::new(cfg).unwrap();
        let cancel = AtomicBool::new(false);
        let progress = AtomicUsize::new(0);
        field
            .apply_operation(&movements()[..2], &cancel, &progress)
            .unwrap();
        let hash = field.height_fingerprint();
        let old = field.tiles.clone();
        let dirty = field.dirty_tiles.clone();
        let ball = CutterSpec {
            shape: CutterShape::Ball,
            diameter_mm: 1.0,
            cutting_length_mm: 5.0,
        };
        let mut invalid_cutter = ball;
        invalid_cutter.diameter_mm = 0.0;
        assert!(
            field
                .apply_operation_with_cutter(invalid_cutter, &movements(), &cancel, &progress)
                .is_err()
        );
        let mut moves = movements();
        moves[3].to_model_mm[0] = f64::NAN;
        assert!(
            field
                .apply_operation_with_cutter(ball, &moves, &cancel, &progress)
                .is_err()
        );
        cancel.store(true, Ordering::Relaxed);
        assert!(
            field
                .apply_operation_with_cutter(ball, &movements(), &cancel, &progress)
                .is_err()
        );
        // Also exercise cancellation at the envelope merge boundary directly.
        let envelope = SparseMaterial::new(cfg).unwrap();
        assert!(field.merge_operation_envelope(envelope, &cancel).is_err());
        assert_eq!(field.height_fingerprint(), hash);
        assert_eq!(field.dirty_tiles, dirty);
        assert_eq!(field.config.cutter, cfg.cutter);
        for (key, tile) in old {
            assert!(Arc::ptr_eq(&field.tiles[&key], &tile));
        }
    }

    #[test]
    fn operation_new_cutter_tight_budget_retains_old_material() {
        let mut cfg = config(CutterShape::Flat, 0.1);
        cfg.height_budget_mib = 1;
        cfg.stock.size_mm = [200.0, 200.0, 8.0];
        let mut field = SparseMaterial::new(cfg).unwrap();
        let cancel = AtomicBool::new(false);
        let progress = AtomicUsize::new(0);
        let row = CutSegment {
            from_model_mm: [1.0, 1.0, 4.0],
            to_model_mm: [199.0, 1.0, 4.0],
            spindle_on: true,
            rapid: false,
            nc_line: 1,
        };
        field.apply_operation(&[row], &cancel, &progress).unwrap();
        assert_eq!(field.height_bytes(), 1024 * 1024);
        field.take_dirty_regions();
        let before = field.height_fingerprint();
        let ball = CutterSpec {
            shape: CutterShape::Ball,
            diameter_mm: 1.0,
            cutting_length_mm: 5.0,
        };
        // No effective removal: direct COW can reuse the full previous budget.
        field
            .apply_operation_with_cutter(ball, &[row], &cancel, &progress)
            .unwrap();
        assert_eq!(field.height_fingerprint(), before);
        assert!(field.dirty_tiles.is_empty());
        let mut deep = row;
        deep.from_model_mm[2] = 2.0;
        deep.to_model_mm[2] = 2.0;
        assert!(
            field
                .apply_operation_with_cutter(ball, &[deep], &cancel, &progress)
                .is_err()
        );
        assert_eq!(field.height_fingerprint(), before);
        assert!(field.dirty_tiles.is_empty());
    }

    #[test]
    fn operation_failure_and_cancellation_preserve_previous_material() {
        let moves = movements();
        let mut field = SparseMaterial::new(config(CutterShape::Flat, 0.1)).unwrap();
        let cancel = AtomicBool::new(false);
        let progress = AtomicUsize::new(0);
        field
            .apply_operation(&moves[..2], &cancel, &progress)
            .unwrap();
        field.take_dirty_regions();
        let previous = field.height_at(100, 50);
        let previous_tiles = field.stats().tiles;
        let before: Vec<_> = (0..201)
            .flat_map(|y| (0..201).map(move |x| (x, y)))
            .map(|(x, y)| field.height_at(x, y))
            .collect();
        let mut deeper = moves[1];
        deeper.from_model_mm[2] = 2.0;
        deeper.to_model_mm[2] = 2.0;
        let mut invalid = deeper;
        invalid.to_model_mm[0] = f64::NAN;
        assert!(
            field
                .apply_operation(&[deeper, invalid], &cancel, &progress)
                .is_err()
        );
        for (index, expected) in before.into_iter().enumerate() {
            assert_eq!(field.height_at(index % 201, index / 201), expected);
        }
        assert_eq!(field.height_at(100, 50), previous);
        assert_eq!(field.stats().tiles, previous_tiles);
        assert!(field.take_dirty_regions().is_empty());
        cancel.store(true, Ordering::Relaxed);
        assert!(
            field
                .apply_operation(&moves[2..], &cancel, &progress)
                .is_err()
        );
        assert_eq!(field.height_at(100, 50), previous);
        assert!(field.take_dirty_regions().is_empty());
    }

    #[test]
    fn operation_budget_failure_preserves_previous_material() {
        let mut cfg = config(CutterShape::Flat, 0.1);
        cfg.height_budget_mib = 1;
        cfg.stock.size_mm = [200.0, 200.0, 8.0];
        let mut field = SparseMaterial::new(cfg).unwrap();
        let cancel = AtomicBool::new(false);
        let progress = AtomicUsize::new(0);
        let row = CutSegment {
            from_model_mm: [1.0, 1.0, 4.0],
            to_model_mm: [199.0, 1.0, 4.0],
            spindle_on: true,
            rapid: false,
            nc_line: 1,
        };
        field.apply_operation(&[row], &cancel, &progress).unwrap();
        let height = field.height_at(1000, 10);
        field.take_dirty_regions();
        let rows: Vec<_> = (0..160)
            .map(|i| CutSegment {
                from_model_mm: [1.0, 2.0 + i as f64 * 1.2, 3.0],
                to_model_mm: [199.0, 2.0 + i as f64 * 1.2, 3.0],
                spindle_on: true,
                rapid: false,
                nc_line: u32::try_from(i + 2).unwrap(),
            })
            .collect();
        assert!(field.apply_operation(&rows, &cancel, &progress).is_err());
        assert_eq!(field.height_at(1000, 10), height);
        assert!(field.take_dirty_regions().is_empty());
    }
    #[test]
    fn shared_profiles_sweep_horizontal_vertical_and_inclined() {
        use crate::cam_geometry::tool_profile::CutterGeometry;
        let shapes = [
            CutterGeometry::BullNose {
                diameter_model: 2.0,
                corner_radius_model: 0.3,
            },
            CutterGeometry::VBit {
                diameter_model: 2.0,
                included_angle_deg: 90.0,
            },
            CutterGeometry::ConicalFlat {
                diameter_model: 2.0,
                tip_diameter_model: 0.4,
                included_angle_deg: 90.0,
            },
            CutterGeometry::ConicalBall {
                diameter_model: 2.0,
                tip_sphere_radius_model: 0.2,
                included_angle_deg: 60.0,
            },
        ];
        for geometry in shapes {
            let cfg = config(CutterShape::Profile(geometry), 0.1);
            let profile = cfg.cutter.nominal_profile().unwrap();
            let mut field = SparseMaterial::new(cfg).unwrap();
            let cancel = AtomicBool::new(false);
            let progress = AtomicUsize::new(0);
            let line = CutSegment {
                from_model_mm: [2.0, 10.0, 3.0],
                to_model_mm: [18.0, 10.0, 3.0],
                spindle_on: true,
                rapid: false,
                nc_line: 1,
            };
            field.calculate_final(&[line], &cancel, &progress).unwrap();
            for i in [0, 2, 5, 10] {
                let expected = 3.0 + profile.height_at(i as f64 * 0.1).unwrap();
                assert!(
                    (field.height_at(100, 100 + i).unwrap() - expected).abs() < 2e-6,
                    "{geometry:?}"
                );
            }
            assert_eq!(field.height_at(100, 112), Some(8.0));
            let vertical = CutSegment {
                from_model_mm: [10.0, 10.0, 7.0],
                to_model_mm: [10.0, 10.0, 2.0],
                ..line
            };
            let mut field = SparseMaterial::new(cfg).unwrap();
            field
                .calculate_final(&[vertical], &cancel, &progress)
                .unwrap();
            assert!(
                (field.height_at(100, 105).unwrap() - 2.0 - profile.height_at(0.5).unwrap()).abs()
                    < 2e-6
            );
            let ramp = CutSegment {
                from_model_mm: [8.0, 10.0, 3.0],
                to_model_mm: [12.0, 10.0, 4.0],
                ..line
            };
            let mut final_field = SparseMaterial::new(cfg).unwrap();
            final_field
                .calculate_final(&[ramp], &cancel, &progress)
                .unwrap();
            let mut replay = SparseMaterial::new(cfg).unwrap();
            replay.seek(&[ramp], 0.5).unwrap();
            replay.seek(&[ramp], 1.0).unwrap();
            let mut ops = SparseMaterial::new(cfg).unwrap();
            ops.apply_operation(&[ramp], &cancel, &progress).unwrap();
            for y in 90..=110 {
                for x in 70..=130 {
                    let z = final_field.height_at(x, y).unwrap();
                    assert!((z - replay.height_at(x, y).unwrap()).abs() < 3e-6);
                    assert_eq!(Some(z), ops.height_at(x, y));
                }
            }
            // Independent dense temporal reference at a noncentral sample.
            let mut reference = 8.0_f64;
            for i in 0..=100_000 {
                let t = i as f64 / 100_000.0;
                let rho = (10.0_f64 - (8.0 + 4.0 * t)).hypot(0.5);
                if let Some(h) = profile.height_at(rho) {
                    reference = reference.min(3.0 + t + h);
                }
            }
            assert!((final_field.height_at(100, 105).unwrap() - reference).abs() < 1e-5);
        }
    }

    #[test]
    fn final_pruning_matches_unpruned_profiles() {
        use crate::cam_geometry::tool_profile::CutterGeometry;
        let cutters = [
            CutterGeometry::BullNose {
                diameter_model: 2.0,
                corner_radius_model: 0.3,
            },
            CutterGeometry::VBit {
                diameter_model: 2.0,
                included_angle_deg: 60.0,
            },
            CutterGeometry::ConicalFlat {
                diameter_model: 2.0,
                tip_diameter_model: 0.2,
                included_angle_deg: 60.0,
            },
            CutterGeometry::ConicalBall {
                diameter_model: 2.0,
                tip_sphere_radius_model: 0.1,
                included_angle_deg: 60.0,
            },
        ];
        for geometry in cutters {
            let cfg = config(CutterShape::Profile(geometry), 0.1);
            let mut reference = SparseMaterial::new(cfg).unwrap();
            let mut pruned = SparseMaterial::new(cfg).unwrap();
            let mut d = FinalDiagnostics::default();
            let mut rd = FinalDiagnostics::default();
            let mut moves = Vec::new();
            for i in 0..8 {
                let a = [3.0, 6.0 + i as f64 * 0.15, 2.0 + i as f64 * 0.1];
                let b = [17.0, 7.0 + i as f64 * 0.15, 4.0 + i as f64 * 0.1];
                for (from, to) in [(a, b), (b, a)] {
                    moves.push(CutSegment {
                        from_model_mm: from,
                        to_model_mm: to,
                        spindle_on: true,
                        rapid: false,
                        nc_line: u32::try_from(moves.len() + 1).unwrap(),
                    });
                }
            }
            for segment in &moves {
                reference
                    .apply_profiled(segment, 0.0, 1.0, Some(&mut rd), false, false)
                    .unwrap();
                pruned
                    .apply_profiled(segment, 0.0, 1.0, Some(&mut d), true, false)
                    .unwrap();
                for y in 0..reference.cells()[1] {
                    for x in 0..reference.cells()[0] {
                        assert_eq!(
                            reference.height_at(x, y),
                            pruned.height_at(x, y),
                            "{geometry:?} at {x},{y}"
                        );
                    }
                }
            }
            assert!(d.optimizer_pruned > 0, "{geometry:?}");
            assert_eq!(rd.optimizer_calls, d.optimizer_calls + d.optimizer_pruned);
            assert_eq!(rd.updates, d.updates);
        }
    }

    #[test]
    fn final_spatial_pruning_matches_reference() {
        use crate::cam_geometry::tool_profile::CutterGeometry;
        let cutters = [
            CutterGeometry::BullNose {
                diameter_model: 2.0,
                corner_radius_model: 0.3,
            },
            CutterGeometry::VBit {
                diameter_model: 2.0,
                included_angle_deg: 60.0,
            },
            CutterGeometry::ConicalFlat {
                diameter_model: 2.0,
                tip_diameter_model: 0.2,
                included_angle_deg: 60.0,
            },
            CutterGeometry::ConicalBall {
                diameter_model: 2.0,
                tip_sphere_radius_model: 0.1,
                included_angle_deg: 60.0,
            },
            CutterGeometry::ConicalBall {
                diameter_model: 2.0,
                tip_sphere_radius_model: 0.1,
                included_angle_deg: 9.0,
            },
        ];
        for geometry in cutters {
            let mut cfg = config(CutterShape::Profile(geometry), 0.1);
            cfg.cutter.cutting_length_mm = 20.0;
            cfg.stock.min_mm = [1000.25, -2000.5, -3.0];
            let mut reference = SparseMaterial::new(cfg).unwrap();
            let mut scalar = SparseMaterial::new(cfg).unwrap();
            let mut grouped = SparseMaterial::new(cfg).unwrap();
            let mut rd = FinalDiagnostics::default();
            let mut sd = FinalDiagnostics::default();
            let mut gd = FinalDiagnostics::default();
            // Both sweep directions, tile boundaries, diagonal and axis-aligned
            // segments, repeated/raised passes, a tangent and stock edges.
            let paths = [
                ([1.0, 12.7, 1.0], [19.0, 12.7, 3.0]),
                ([19.0, 12.7, 3.0], [1.0, 12.7, 1.0]),
                ([1.0, 12.7, 1.3], [19.0, 12.7, 3.3]),
                ([12.8, 0.0, 2.0], [12.8, 20.0, 1.0]),
                ([0.0, 0.0, 1.0], [20.0, 20.0, 3.0]),
                ([20.0, 20.0, 3.0], [0.0, 0.0, 1.0]),
                ([-1.0, 0.0, 1.0], [-1.0, 20.0, 2.0]),
                ([8.0, 8.0, 3.0], [8.0, 8.0, 1.0]),
                ([1.0, 12.7, 1.0], [19.0, 12.7, 1.0]),
                ([19.0, 12.7, 4.0], [1.0, 12.7, 5.0]),
            ];
            for (i, (a, b)) in paths.into_iter().enumerate() {
                let segment = CutSegment {
                    from_model_mm: std::array::from_fn(|j| cfg.stock.min_mm[j] + a[j]),
                    to_model_mm: std::array::from_fn(|j| cfg.stock.min_mm[j] + b[j]),
                    spindle_on: true,
                    rapid: false,
                    nc_line: u32::try_from(i + 1).unwrap(),
                };
                reference
                    .apply_profiled(&segment, 0.0, 1.0, Some(&mut rd), false, false)
                    .unwrap();
                scalar
                    .apply_profiled(&segment, 0.0, 1.0, Some(&mut sd), true, false)
                    .unwrap();
                grouped
                    .apply_profiled(&segment, 0.0, 1.0, Some(&mut gd), true, true)
                    .unwrap();
                for y in 0..reference.cells()[1] {
                    for x in 0..reference.cells()[0] {
                        let h = reference.height_at(x, y);
                        assert_eq!(
                            h,
                            scalar.height_at(x, y),
                            "scalar {geometry:?} move {i} at {x},{y}"
                        );
                        assert_eq!(
                            h,
                            grouped.height_at(x, y),
                            "spatial {geometry:?} move {i} at {x},{y}"
                        );
                    }
                }
            }
            assert!(gd.spatial_groups_pruned > 0, "{geometry:?}");
            assert!(gd.spatial_candidates_pruned > 0, "{geometry:?}");
            assert!(gd.optimizer_calls <= sd.optimizer_calls, "{geometry:?}");
            assert_eq!(rd.updates, gd.updates);
            assert_eq!(reference.height_fingerprint(), grouped.height_fingerprint());
        }
    }

    fn config(shape: CutterShape, spacing_mm: f64) -> SparseConfig {
        SparseConfig {
            stock: StockBox {
                min_mm: [0.0; 3],
                size_mm: [20.0, 20.0, 8.0],
            },
            cutter: CutterSpec {
                shape,
                diameter_mm: 2.0,
                cutting_length_mm: 5.0,
            },
            spacing_mm,
            checkpoint_every: 2,
            max_checkpoints: 3,
            height_budget_mib: 16,
        }
    }
    fn movements() -> [CutSegment; 4] {
        [
            CutSegment {
                from_model_mm: [2.0, 5.0, 10.0],
                to_model_mm: [2.0, 5.0, 4.0],
                spindle_on: true,
                rapid: false,
                nc_line: 1,
            },
            CutSegment {
                from_model_mm: [2.0, 5.0, 4.0],
                to_model_mm: [18.0, 5.0, 4.0],
                spindle_on: true,
                rapid: false,
                nc_line: 2,
            },
            CutSegment {
                from_model_mm: [18.0, 5.0, 4.0],
                to_model_mm: [18.0, 10.0, 10.0],
                spindle_on: true,
                rapid: true,
                nc_line: 3,
            },
            CutSegment {
                from_model_mm: [18.0, 10.0, 10.0],
                to_model_mm: [2.0, 10.0, 10.0],
                spindle_on: false,
                rapid: true,
                nc_line: 4,
            },
        ]
    }
    fn multi_nc_program(
        text: &str,
        position: [f64; 3],
        bindings: &[crate::material_sim::NcCutterBinding],
        initial: Option<CutterSpec>,
    ) -> MaterialProgram {
        use crate::nc_contract::{NcDistanceMode, NcInitialState, NcSpindleMode, NcUnits};
        let trace = crate::nc_interpreter::interpret_program(
            text,
            NcInitialState {
                position_work_mm: position,
                units: NcUnits::Millimeters,
                distance_mode: NcDistanceMode::Absolute,
                feed_mm_min: None,
                spindle_rpm: None,
                spindle_mode: NcSpindleMode::Stopped,
                tool_number: None,
            },
        )
        .unwrap();
        crate::material_sim::material_program_from_trace(&trace, initial, bindings, Ok).unwrap()
    }

    #[test]
    fn final_program_multitool_matches_chronological_reference() {
        use crate::material_sim::NcCutterBinding;
        let cfg = config(CutterShape::Flat, 0.125);
        let ball = CutterSpec {
            shape: CutterShape::Ball,
            diameter_mm: 1.0,
            cutting_length_mm: 5.0,
        };
        let bindings = [
            NcCutterBinding {
                number: 1,
                cutter: cfg.cutter,
            },
            NcCutterBinding {
                number: 2,
                cutter: ball,
            },
        ];
        let p = multi_nc_program(
            "G21\nG90\nG94\nT1 M6\nG1 X18 F600\nT2\nG0 X17\nM6\nG1 X2 Z2 F600\nT1 M6\nG1 X18 Y8 Z3\nM30\n",
            [2.0, 5.0, 4.0],
            &bindings,
            None,
        );
        let cancel = AtomicBool::new(false);
        let progress = AtomicUsize::new(0);
        let mut actual = SparseMaterial::new(cfg).unwrap();
        actual
            .calculate_final_program(&p, &cancel, &progress)
            .unwrap();
        let mut reference = SparseMaterial::new(cfg).unwrap();
        assert_eq!(p.segments().len(), 4);
        for (m, cutter) in p
            .segments()
            .iter()
            .zip([cfg.cutter, cfg.cutter, ball, cfg.cutter])
        {
            reference.config.cutter = cutter;
            reference
                .apply_profiled(&m, 0.0, 1.0, None, false, false)
                .unwrap();
        }
        assert_eq!(actual.height_fingerprint(), reference.height_fingerprint());
        for y in 0..actual.cells[1] {
            for x in 0..actual.cells[0] {
                assert_eq!(actual.height_at(x, y), reference.height_at(x, y));
            }
        }
        assert_eq!(progress.load(Ordering::Relaxed), 4);
        assert_eq!(actual.stats().cursor, 4.0);
        assert_eq!(actual.stats().replayed_moves, 4);
        assert!(actual.snapshots.is_empty());
        assert!(actual.seek_impl(p.segments(), 0.0, true, None).is_err());
        assert!(!actual.take_dirty_regions().is_empty());
    }

    #[test]
    fn final_program_single_tool_matches_existing_final_solver() {
        use std::fmt::Write;
        let cfg = config(CutterShape::Ball, 0.125);
        let mut nc = String::from("G21\nG90\nG94\nF600\n");
        for i in 1..=80 {
            writeln!(&mut nc, "G1 X{:.3}", 2.0 + i as f64 * 0.125).unwrap();
        }
        nc.push_str("M30\n");
        let p = multi_nc_program(&nc, [2.0, 5.0, 3.0], &[], Some(cfg.cutter));
        let cancel = AtomicBool::new(false);
        let progress = AtomicUsize::new(0);
        let mut actual = SparseMaterial::new(cfg).unwrap();
        let mut reference = SparseMaterial::new(cfg).unwrap();
        actual
            .calculate_final_program(&p, &cancel, &progress)
            .unwrap();
        reference
            .calculate_final_progress(&p.segments().iter().collect::<Vec<_>>(), &cancel, &progress)
            .unwrap();
        assert_eq!(actual.height_fingerprint(), reference.height_fingerprint());
        assert_eq!(progress.load(Ordering::Relaxed), 80);
    }

    #[test]
    fn compact_nc_matches_raw_sweep_and_fractional_playback() {
        use crate::cam_geometry::tool_profile::CutterGeometry;
        use std::fmt::Write;
        let mut cfg = config(
            CutterShape::Profile(CutterGeometry::ConicalBall {
                diameter_model: 2.0,
                tip_sphere_radius_model: 0.1,
                included_angle_deg: 9.0,
            }),
            0.25,
        );
        cfg.cutter.cutting_length_mm = 30.0;
        let mut nc = String::from("G21\nG90\nG94\nS8000 M3\nF600\n");
        for i in 1..=128 {
            writeln!(&mut nc, "G1 X{:.3}", 2.0 + i as f64 * 0.125).unwrap();
        }
        nc.push_str("M5\nM30\n");
        let p = Arc::new(multi_nc_program(
            &nc,
            [2.0, 5.0, 3.0],
            &[],
            Some(cfg.cutter),
        ));
        let packed = p.segments();
        let raw = packed.iter().collect::<Vec<_>>();
        assert_eq!(packed.payload_bytes(), 128 * 32);
        let cancel = AtomicBool::new(false);
        let progress = AtomicUsize::new(0);
        let mut reference = SparseMaterial::new(cfg).unwrap();
        reference
            .calculate_final_sequential(&raw, &cancel, &progress)
            .unwrap();
        let mut sequential = SparseMaterial::new(cfg).unwrap();
        sequential
            .calculate_final_sequential(packed, &cancel, &progress)
            .unwrap();
        assert_eq!(
            reference.height_fingerprint(),
            sequential.height_fingerprint()
        );
        for (hybrid, workers) in [(false, 1), (true, 2)] {
            let mut a = SparseMaterial::new(cfg).unwrap();
            let mut b = SparseMaterial::new(cfg).unwrap();
            a.calculate_final_tiled_experiment(
                &raw, &cancel, &progress, true, workers, hybrid, false,
            )
            .unwrap();
            b.calculate_final_tiled_experiment(
                packed, &cancel, &progress, true, workers, hybrid, false,
            )
            .unwrap();
            assert_eq!(a.height_fingerprint(), b.height_fingerprint());
        }
        let validated = ValidatedPlaybackProgram::new(p.clone()).unwrap();
        let mut a = SparseMaterial::new(cfg).unwrap();
        let mut b = SparseMaterial::new(cfg).unwrap();
        for target in [12.5, 80., 17.25, 0., 128.] {
            a.seek(&raw, target).unwrap();
            b.seek_program(&validated, target).unwrap();
            assert_eq!(a.height_fingerprint(), b.height_fingerprint());
        }
    }

    #[test]
    fn final_program_cancellation_and_nonfresh_state_are_rejected() {
        let cfg = config(CutterShape::Flat, 0.125);
        let p = multi_nc_program(
            "G21\nG90\nG1 X18 F600\nM30\n",
            [2.0, 5.0, 4.0],
            &[],
            Some(cfg.cutter),
        );
        let cancel = AtomicBool::new(true);
        let progress = AtomicUsize::new(0);
        let mut field = SparseMaterial::new(cfg).unwrap();
        assert!(
            field
                .calculate_final_program(&p, &cancel, &progress)
                .is_err()
        );
        assert!(field.tiles.is_empty() && field.dirty_tiles.is_empty());
        assert_eq!(field.cursor, 0.0);
        cancel.store(false, Ordering::Relaxed);
        field
            .apply_operation(&movements()[..2], &cancel, &progress)
            .unwrap();
        let before = field.height_fingerprint();
        let dirty = field.dirty_tiles.clone();
        assert!(
            field
                .calculate_final_program(&p, &cancel, &progress)
                .is_err()
        );
        assert_eq!(field.height_fingerprint(), before);
        assert_eq!(field.dirty_tiles, dirty);
    }

    #[test]
    fn final_program_late_budget_failure_never_publishes_first_interval() {
        use crate::material_sim::NcCutterBinding;
        let mut cfg = config(CutterShape::Flat, 0.1);
        cfg.stock.size_mm = [200.0, 200.0, 8.0];
        cfg.height_budget_mib = 1;
        let ball = CutterSpec {
            shape: CutterShape::Ball,
            diameter_mm: 1.0,
            cutting_length_mm: 5.0,
        };
        let bindings = [
            NcCutterBinding {
                number: 1,
                cutter: cfg.cutter,
            },
            NcCutterBinding {
                number: 2,
                cutter: ball,
            },
        ];
        let p = multi_nc_program(
            "G21\nG90\nG94\nT1 M6\nG1 X199 F600\nT2 M6\nG1 X1 Z2\nM30\n",
            [1.0, 1.0, 4.0],
            &bindings,
            None,
        );
        let cancel = AtomicBool::new(false);
        let progress = AtomicUsize::new(0);
        let mut field = SparseMaterial::new(cfg).unwrap();
        assert!(
            field
                .calculate_final_program(&p, &cancel, &progress)
                .is_err()
        );
        assert_eq!(progress.load(Ordering::Relaxed), 1);
        assert!(field.tiles.is_empty() && field.dirty_tiles.is_empty());
        assert_eq!(field.cursor, 0.0);
        assert!(!field.operation_mode);
        assert_eq!(field.height_at(1000, 10), Some(8.0));
    }

    // Build the same internal CAM program with or without CNC tool requests.
    fn playback_cam_program(with_m6: bool, cutters: &[CutterSpec]) -> Arc<MaterialProgram> {
        playback_cam_program_at_clearance(with_m6, cutters, 8.0)
    }

    fn playback_cam_program_at_clearance(
        with_m6: bool,
        cutters: &[CutterSpec],
        clearance: f64,
    ) -> Arc<MaterialProgram> {
        use crate::cam_contract::ConfiguredCuttingConditions;
        use crate::nc_post::{
            PostBatchOperation, PostMove, PostProcessorProfile, PostToolChange,
            generate_batch_program_with_provenance,
        };
        use crate::toolpath_links::PlannedMoveKind;
        let path = |y: f64, z: f64| {
            [
                PostMove {
                    kind: PlannedMoveKind::Approach,
                    from_work_mm: [2., y, clearance],
                    to_work_mm: [2., y, z],
                    pass_index: 0,
                    feed_mm_min: None,
                    stop_after: false,
                },
                PostMove {
                    kind: PlannedMoveKind::Cutting,
                    from_work_mm: [2., y, z],
                    to_work_mm: [18., y, z],
                    pass_index: 0,
                    feed_mm_min: None,
                    stop_after: false,
                },
                PostMove {
                    kind: PlannedMoveKind::Retract,
                    from_work_mm: [18., y, z],
                    to_work_mm: [18., y, clearance],
                    pass_index: 0,
                    feed_mm_min: None,
                    stop_after: false,
                },
            ]
        };
        let a = path(5., 4.);
        let b = path(10., 2.);
        let conditions = ConfiguredCuttingConditions {
            feed_mm_min: 100.,
            spindle_rpm: 8000.,
        };
        let mut profile = PostProcessorProfile::grbl_3axis_mm();
        if with_m6 {
            profile.tool_change = PostToolChange::M6;
        }
        let batch = generate_batch_program_with_provenance(
            &profile,
            &[
                PostBatchOperation {
                    moves_work_mm: &a,
                    conditions,
                    tool_number: with_m6.then_some(1),
                    clearance_z_work_mm: clearance,
                },
                PostBatchOperation {
                    moves_work_mm: &b,
                    conditions,
                    tool_number: with_m6.then_some(2),
                    clearance_z_work_mm: clearance,
                },
            ],
        )
        .unwrap();
        let (_, program) =
            crate::material_sim::material_program_from_generated_batch(&batch, cutters, Ok)
                .unwrap();
        Arc::new(program)
    }

    #[test]
    fn progressive_program_resolves_exact_boundaries_without_m6() {
        let cfg = config(CutterShape::Flat, 0.125);
        let ball = CutterSpec {
            shape: CutterShape::Ball,
            diameter_mm: 1.0,
            ..cfg.cutter
        };
        let p = playback_cam_program(false, &[cfg.cutter, ball]);
        let boundary = p.intervals()[1].range.start as f64;
        let end = p.segments().len() as f64;
        let v = ValidatedPlaybackProgram::new(p).unwrap();
        assert_eq!(v.interval_index_at(0.), Some(0));
        assert_eq!(v.cutter_at(boundary - 0.25), Some(cfg.cutter));
        assert_eq!(v.interval_index_at(boundary), Some(1));
        assert_eq!(v.cutter_at(boundary), Some(ball));
        assert_eq!(v.cutter_at(end), Some(ball));
        assert_eq!(v.cutter_at(end + 1.), None);
        assert_eq!(v.cutter_at(f64::NAN), None);
    }

    #[test]
    fn progressive_program_rewind_matches_fresh_prefix() {
        let cfg = config(CutterShape::Flat, 0.125);
        let ball = CutterSpec {
            shape: CutterShape::Ball,
            diameter_mm: 1.0,
            ..cfg.cutter
        };
        let p = playback_cam_program(false, &[cfg.cutter, ball]);
        let v = ValidatedPlaybackProgram::new(Arc::clone(&p)).unwrap();
        let boundary = p.intervals()[1].range.start as f64;
        let end = p.segments().len() as f64;
        let mut actual = SparseMaterial::new(cfg).unwrap();
        for target in [
            1.5,
            boundary,
            boundary + 1.5,
            end,
            boundary - 0.5,
            1.5,
            0.,
            end,
        ] {
            actual.seek_program(&v, target).unwrap();
            let mut reference = SparseMaterial::new(cfg).unwrap();
            // Independent chronological reference, no snapshots or seek.
            for (index, motion) in p.segments().iter().enumerate() {
                let fraction = (target - index as f64).clamp(0., 1.);
                if fraction == 0. {
                    break;
                }
                reference.config.cutter = if (index as f64) < boundary {
                    cfg.cutter
                } else {
                    ball
                };
                reference.apply(&motion, 0., fraction).unwrap();
            }
            for y in 0..actual.cells[1] {
                for x in 0..actual.cells[0] {
                    let a = actual.height_at(x, y).unwrap();
                    let b = reference.height_at(x, y).unwrap();
                    assert!(
                        (a - b).abs() <= 1e-5,
                        "cursor={target} sample=({x},{y}) {a} != {b}"
                    );
                }
            }
            assert_eq!(actual.stats().cursor, target);
            assert!(actual.stats().height_bytes <= cfg.height_budget_mib * 1024 * 1024);
            assert_eq!(actual.config.cutter, cfg.cutter);
        }
        assert!(actual.seek_program(&v, end + 1.).is_err());
        assert_eq!(actual.stats().cursor, end);
    }

    #[test]
    fn progressive_program_matches_final_with_or_without_m6() {
        let cfg = config(CutterShape::Flat, 0.125);
        let ball = CutterSpec {
            shape: CutterShape::Ball,
            diameter_mm: 1.0,
            ..cfg.cutter
        };
        let a = playback_cam_program(false, &[cfg.cutter, ball]);
        let b = playback_cam_program(true, &[cfg.cutter, ball]);
        let va = ValidatedPlaybackProgram::new(Arc::clone(&a)).unwrap();
        let vb = ValidatedPlaybackProgram::new(Arc::clone(&b)).unwrap();
        let mut x = SparseMaterial::new(cfg).unwrap();
        let mut y = SparseMaterial::new(cfg).unwrap();
        let mut final_field = SparseMaterial::new(cfg).unwrap();
        let end = a.segments().len() as f64;
        assert_eq!(a.intervals(), b.intervals());
        x.seek_program(&va, end).unwrap();
        y.seek_program(&vb, end).unwrap();
        final_field
            .calculate_final_program(&a, &AtomicBool::new(false), &AtomicUsize::new(0))
            .unwrap();
        for iy in 0..x.cells[1] {
            for ix in 0..x.cells[0] {
                let hx = x.height_at(ix, iy).unwrap();
                assert_eq!(Some(hx), y.height_at(ix, iy));
                assert!((hx - final_field.height_at(ix, iy).unwrap()).abs() <= 1e-5);
            }
        }
        assert!(final_field.seek_program(&va, 0.).is_err());
    }

    #[test]
    fn temporary_playback_input_does_not_evict_final_boundary() {
        let cfg = config(CutterShape::Flat, 0.125);
        let program = playback_cam_program(false, &[cfg.cutter, cfg.cutter]);
        let context = MaterialCacheContext {
            domain: MaterialCacheDomain::Nc,
            setup: [7; 32],
        };
        let cancel = AtomicBool::new(false);
        let progress = AtomicUsize::new(0);
        let mut cache = MaterialPrefixCache::new(cfg, context, 16, 1).unwrap();
        cache
            .synchronize(cfg, context, &[[1; 32], [2; 32]])
            .unwrap();
        let final_field = cache
            .resolve_nc_prefix(&program, 2, &cancel, &progress)
            .unwrap();
        let fingerprint = final_field.height_fingerprint();
        assert!(cache.restore(1).unwrap().is_none());
        assert_eq!(cache.retained_prefixes(), 1);
        let entry = cache
            .resolve_nc_playback_input(&program, 1, &cancel, &progress)
            .unwrap();
        let mut local = entry.into_playback_base(cfg.cutter).unwrap();
        let validated = ValidatedPlaybackProgram::new(Arc::clone(&program)).unwrap();
        local.seek_program_operation(&validated, 1, 0.5).unwrap();
        drop(local);
        assert!(cache.restore(1).unwrap().is_none());
        assert_eq!(cache.retained_prefixes(), 1);
        assert_eq!(
            cache.restore(2).unwrap().unwrap().height_fingerprint(),
            fingerprint
        );
    }

    #[test]
    fn local_nc_playback_starts_from_cached_input_and_rewinds_with_or_without_m6() {
        let cfg = config(CutterShape::Flat, 0.125);
        let ball = CutterSpec {
            shape: CutterShape::Ball,
            diameter_mm: 1.0,
            ..cfg.cutter
        };
        let cancel = AtomicBool::new(false);
        let progress = AtomicUsize::new(0);
        for with_m6 in [false, true] {
            let program = playback_cam_program(with_m6, &[cfg.cutter, ball]);
            let context = MaterialCacheContext {
                domain: MaterialCacheDomain::Nc,
                setup: [7; 32],
            };
            let mut cache = MaterialPrefixCache::new(cfg, context, 16, 8).unwrap();
            cache
                .synchronize(cfg, context, &[[1; 32], [2; 32]])
                .unwrap();
            let entry = cache
                .resolve_nc_prefix(&program, 1, &cancel, &progress)
                .unwrap();
            let mut local = entry.into_playback_base(ball).unwrap();
            let validated = ValidatedPlaybackProgram::new(Arc::clone(&program)).unwrap();
            let start = program.operation_range(1).unwrap().start as f64;
            let length = validated.operation_len(1).unwrap() as f64;
            assert_eq!(start, program.intervals()[1].range.start as f64);
            assert!(!cache.publish_completed_playback(2, [2; 32], length as usize, &local));
            for target in [0.0, 1.5, length, 0.0, length / 2.0, length] {
                local.seek_program_operation(&validated, 1, target).unwrap();
                let mut reference = SparseMaterial::new(cfg).unwrap();
                reference.seek_program(&validated, start + target).unwrap();
                for y in 0..local.cells[1] {
                    for x in 0..local.cells[0] {
                        assert!(
                            (local.height_at(x, y).unwrap() - reference.height_at(x, y).unwrap())
                                .abs()
                                <= 1e-5,
                            "M6={with_m6} cursor={target} sample=({x},{y})"
                        );
                    }
                }
            }
            assert!(
                local
                    .seek_program_operation(&validated, 1, length + 1.0)
                    .is_err()
            );
            assert!(cache.restore(1).unwrap().is_some());
            assert!(cache.publish_completed_playback(2, [2; 32], length as usize, &local));
            let published = cache.restore(2).unwrap().unwrap();
            let mut direct = SparseMaterial::new(cfg).unwrap();
            direct
                .calculate_final_program(&program, &cancel, &progress)
                .unwrap();
            for y in 0..local.cells[1] {
                for x in 0..local.cells[0] {
                    assert!(
                        (published.height_at(x, y).unwrap() - direct.height_at(x, y).unwrap())
                            .abs()
                            <= 1e-5
                    );
                }
            }
            assert!(cache.matches_nc_prefix(cfg, context, &[[1; 32]]));
            assert!(!cache.matches_nc_prefix(cfg, context, &[[9; 32]]));
        }
    }

    #[test]
    fn incoming_nc_link_changes_destination_not_preceding_boundary() {
        let cfg = config(CutterShape::Flat, 0.125);
        let ball = CutterSpec {
            shape: CutterShape::Ball,
            diameter_mm: 1.0,
            ..cfg.cutter
        };
        let cancel = AtomicBool::new(false);
        let progress = AtomicUsize::new(0);
        let context = prefix_context(MaterialCacheDomain::Nc);
        for with_m6 in [false, true] {
            let program = playback_cam_program_at_clearance(with_m6, &[cfg.cutter, ball], 6.0);
            let validated = ValidatedPlaybackProgram::new(Arc::clone(&program)).unwrap();
            let range = program.operation_range(1).unwrap();
            assert_eq!(program.operation_range(0).unwrap().end, range.start);
            assert_eq!(range.start, program.intervals()[1].range.start);
            assert_eq!(validated.cutter_at(range.start as f64), Some(ball));
            let mut cache = MaterialPrefixCache::new(cfg, context, 16, 8).unwrap();
            cache
                .synchronize(cfg, context, &[[1; 32], [2; 32]])
                .unwrap();
            let previous = cache
                .resolve_nc_prefix(&program, 1, &cancel, &progress)
                .unwrap();
            // XY=(10,7.5) on the diagonal incoming link: ball tip at Z=6.
            // XY=(10,8.25) is outside the ball radius but inside the old flat.
            let (ix, iy) = (80, 60);
            assert_eq!(previous.height_at(ix, iy), Some(8.0));
            let mut local = previous.into_playback_base(ball).unwrap();
            let length = range.len();
            local.seek_program_operation(&validated, 1, 1.0).unwrap();
            assert!((local.height_at(ix, iy).unwrap() - 6.0).abs() <= 1e-5);
            assert_eq!(local.height_at(80, 66), Some(8.0));
            assert!(!cache.publish_completed_playback(2, [2; 32], length, &local));
            local
                .seek_program_operation(&validated, 1, length as f64)
                .unwrap();
            assert!(!cache.publish_completed_playback(2, [9; 32], length, &local));
            assert!(cache.publish_completed_playback(2, [2; 32], length, &local));
            let published = cache.restore(2).unwrap().unwrap();
            assert!((published.height_at(ix, iy).unwrap() - 6.0).abs() <= 1e-5);
            assert_eq!(published.height_at(80, 66), Some(8.0));
            assert_eq!(
                cache.restore(1).unwrap().unwrap().height_at(ix, iy),
                Some(8.0)
            );
            local.seek_program_operation(&validated, 1, 0.0).unwrap();
            assert_eq!(local.height_at(ix, iy), Some(8.0));
            let mut direct = SparseMaterial::new(cfg).unwrap();
            direct
                .calculate_final_program(&program, &cancel, &progress)
                .unwrap();
            for y in 0..direct.cells[1] {
                for x in 0..direct.cells[0] {
                    assert!(
                        (published.height_at(x, y).unwrap() - direct.height_at(x, y).unwrap())
                            .abs()
                            <= 1e-5
                    );
                }
            }
        }
    }

    fn prefix_context(domain: MaterialCacheDomain) -> MaterialCacheContext {
        MaterialCacheContext {
            domain,
            setup: [42; 32],
        }
    }

    fn prefix_moves(y: f64, z: f64) -> [CutSegment; 1] {
        [CutSegment {
            from_model_mm: [2., y, z],
            to_model_mm: [18., y, z],
            spindle_on: true,
            rapid: false,
            nc_line: 1,
        }]
    }

    #[test]
    fn cached_nc_output_lookup_is_exact_and_read_only() {
        let cfg = config(CutterShape::Flat, 0.125);
        let ctx = prefix_context(MaterialCacheDomain::Nc);
        let keys = [[1; 32], [2; 32]];
        let mut cache = MaterialPrefixCache::new(cfg, ctx, 16, 8).unwrap();
        cache.synchronize(cfg, ctx, &keys).unwrap();
        let (calculated, retained) = cache
            .calculate_next(
                0,
                cfg.cutter,
                &prefix_moves(3., 4.),
                &AtomicBool::new(false),
                &AtomicUsize::new(0),
            )
            .unwrap();
        assert!(retained);
        let restored = cache
            .restore_matching_nc_output(ctx, &keys[..1], cfg.spacing_mm, 1)
            .unwrap()
            .unwrap();
        assert_eq!(
            restored.height_fingerprint(),
            calculated.height_fingerprint()
        );
        assert!(
            cache
                .restore_matching_nc_output(ctx, &keys, cfg.spacing_mm, 2)
                .unwrap()
                .is_none()
        );
        assert!(
            cache
                .restore_matching_nc_output(ctx, &[[9; 32]], cfg.spacing_mm, 1)
                .unwrap()
                .is_none()
        );
        assert!(
            cache
                .restore_matching_nc_output(ctx, &keys, 0.25, 1)
                .unwrap()
                .is_none()
        );
        assert!(
            cache
                .restore_matching_nc_output(ctx, &keys, cfg.spacing_mm, 0)
                .unwrap()
                .is_none()
        );
        assert_eq!(cache.retained_prefixes(), 1);
    }

    #[test]
    fn prefix_cache_reuses_only_common_ordered_prefix() {
        let cfg = config(CutterShape::Flat, 0.125);
        let ctx = prefix_context(MaterialCacheDomain::Nc);
        let keys = [[1; 32], [2; 32], [3; 32]];
        let cancel = AtomicBool::new(false);
        let progress = AtomicUsize::new(0);
        let mut cache = MaterialPrefixCache::new(cfg, ctx, 16, 8).unwrap();
        assert_eq!(cache.synchronize(cfg, ctx, &keys).unwrap(), 0);
        for i in 0..3 {
            let (_, retained) = cache
                .calculate_next(
                    i,
                    cfg.cutter,
                    &prefix_moves(3. + i as f64 * 5., 4.),
                    &cancel,
                    &progress,
                )
                .unwrap();
            assert!(retained);
        }
        let old_a = cache.restore(1).unwrap().unwrap().height_fingerprint();
        assert_eq!(
            cache
                .synchronize(cfg, ctx, &[[1; 32], [3; 32], [2; 32]])
                .unwrap(),
            1
        );
        assert_eq!(cache.retained_prefixes(), 1);
        assert_eq!(cache.nearest_prefix(3), Some(1));
        assert!(cache.restore(2).unwrap().is_none());
        assert_eq!(
            cache.restore(1).unwrap().unwrap().height_fingerprint(),
            old_a
        );
        assert_eq!(cache.synchronize(cfg, ctx, &[[1; 32]]).unwrap(), 1);
        assert_eq!(cache.nearest_prefix(2), None);
    }

    #[test]
    fn prefix_cache_isolates_domain_setup_and_resolution() {
        let cfg = config(CutterShape::Flat, 0.125);
        let nc = prefix_context(MaterialCacheDomain::Nc);
        let cam = prefix_context(MaterialCacheDomain::Cam);
        let keys = [[1; 32]];
        let cancel = AtomicBool::new(false);
        let progress = AtomicUsize::new(0);
        let mut cache = MaterialPrefixCache::new(cfg, nc, 16, 8).unwrap();
        cache.synchronize(cfg, nc, &keys).unwrap();
        cache
            .calculate_next(0, cfg.cutter, &prefix_moves(4., 3.), &cancel, &progress)
            .unwrap();
        assert_eq!(cache.synchronize(cfg, cam, &keys).unwrap(), 0);
        assert!(cache.restore(1).unwrap().is_none());
        cache
            .calculate_next(0, cfg.cutter, &prefix_moves(4., 3.), &cancel, &progress)
            .unwrap();
        let changed = MaterialCacheContext {
            setup: [43; 32],
            ..cam
        };
        assert_eq!(cache.synchronize(cfg, changed, &keys).unwrap(), 0);
        cache
            .calculate_next(0, cfg.cutter, &prefix_moves(4., 3.), &cancel, &progress)
            .unwrap();
        let fine = SparseConfig {
            spacing_mm: 0.1,
            ..cfg
        };
        assert_eq!(cache.synchronize(fine, changed, &keys).unwrap(), 0);
        assert_eq!(cache.retained_height_bytes(), 0);
        assert_eq!(cache.restore(0).unwrap().unwrap().spacing_mm(), [0.1, 0.1]);
    }

    #[test]
    fn prefix_cache_shares_unchanged_tiles_and_matches_direct_sweep() {
        let cfg = config(CutterShape::Flat, 0.125);
        let ctx = prefix_context(MaterialCacheDomain::Nc);
        let cancel = AtomicBool::new(false);
        let progress = AtomicUsize::new(0);
        let mut cache = MaterialPrefixCache::new(cfg, ctx, 16, 8).unwrap();
        cache
            .synchronize(cfg, ctx, &[[1; 32], [2; 32], [3; 32]])
            .unwrap();
        let a = prefix_moves(4., 3.);
        let b = prefix_moves(18., 2.);
        let ball = CutterSpec {
            shape: CutterShape::Ball,
            ..cfg.cutter
        };
        cache
            .calculate_next(0, cfg.cutter, &a, &cancel, &progress)
            .unwrap();
        let first = cache.restore(1).unwrap().unwrap();
        cache
            .calculate_next(1, ball, &b, &cancel, &progress)
            .unwrap();
        let second = cache.restore(2).unwrap().unwrap();
        assert!(
            first
                .tiles
                .iter()
                .all(|(k, t)| Arc::ptr_eq(t, &second.tiles[k]))
        );
        assert_eq!(
            cache.retained_height_bytes(),
            second.tiles.len() * TILE_BYTES
        );
        let (third, _) = cache
            .calculate_next(2, cfg.cutter, &prefix_moves(4., 1.), &cancel, &progress)
            .unwrap();
        assert_eq!(first.height_at(32, 32), Some(3.));
        assert_eq!(third.height_at(32, 32), Some(1.));
        let mut direct = SparseMaterial::new(cfg).unwrap();
        direct
            .apply_operation_with_cutter(cfg.cutter, &a, &cancel, &progress)
            .unwrap();
        direct
            .apply_operation_with_cutter(ball, &b, &cancel, &progress)
            .unwrap();
        direct
            .apply_operation_with_cutter(cfg.cutter, &prefix_moves(4., 1.), &cancel, &progress)
            .unwrap();
        assert_eq!(direct.height_fingerprint(), third.height_fingerprint());
    }

    #[test]
    fn prefix_cache_eviction_counts_unique_blocks_and_keeps_newest() {
        let cfg = config(CutterShape::Flat, 0.125);
        let ctx = prefix_context(MaterialCacheDomain::Nc);
        let mut cache = MaterialPrefixCache::new(cfg, ctx, 1, 2).unwrap();
        cache
            .synchronize(cfg, ctx, &[[1; 32], [2; 32], [3; 32], [4; 32]])
            .unwrap();
        // Synthetic tile maps exercise retention accounting only, not geometry.
        let mut field = SparseMaterial::new(cfg).unwrap();
        for i in 0..16 {
            field
                .tiles
                .insert((i, 0), Arc::from(vec![1.; SAMPLES_PER_TILE]));
        }
        assert!(cache.retain_boundary(1, &field));
        assert!(cache.retain_boundary(2, &field));
        assert_eq!(cache.retained_height_bytes(), 1024 * 1024);
        field
            .tiles
            .insert((0, 0), Arc::from(vec![0.; SAMPLES_PER_TILE]));
        assert!(cache.retain_boundary(3, &field));
        assert_eq!(cache.retained_prefixes(), 1);
        assert_eq!(cache.nearest_prefix(2), Some(0));
        assert_eq!(cache.nearest_prefix(3), Some(3));
        field
            .tiles
            .insert((16, 0), Arc::from(vec![0.; SAMPLES_PER_TILE]));
        assert!(!cache.retain_boundary(4, &field));
        assert_eq!(cache.retained_prefixes(), 1);
        assert_eq!(cache.retained_height_bytes(), 1024 * 1024);
    }

    #[test]
    fn prefix_cache_cancel_and_invalid_geometry_do_not_publish() {
        let cfg = config(CutterShape::Flat, 0.125);
        let ctx = prefix_context(MaterialCacheDomain::Cam);
        let cancel = AtomicBool::new(false);
        let progress = AtomicUsize::new(0);
        let mut cache = MaterialPrefixCache::new(cfg, ctx, 16, 8).unwrap();
        cache.synchronize(cfg, ctx, &[[1; 32], [2; 32]]).unwrap();
        cache
            .calculate_next(0, cfg.cutter, &prefix_moves(4., 3.), &cancel, &progress)
            .unwrap();
        let before = cache.restore(1).unwrap().unwrap().height_fingerprint();
        cancel.store(true, Ordering::Relaxed);
        assert!(
            cache
                .calculate_next(1, cfg.cutter, &prefix_moves(4., 1.), &cancel, &progress)
                .is_err()
        );
        cancel.store(false, Ordering::Relaxed);
        let bad = CutterSpec {
            diameter_mm: 0.,
            ..cfg.cutter
        };
        assert!(
            cache
                .calculate_next(1, bad, &prefix_moves(4., 1.), &cancel, &progress)
                .is_err()
        );
        assert!(cache.restore(2).unwrap().is_none());
        assert_eq!(cache.retained_prefixes(), 1);
        assert_eq!(
            cache.restore(1).unwrap().unwrap().height_fingerprint(),
            before
        );
    }

    #[test]
    fn local_playback_restores_cached_input_after_checkpoint_eviction() {
        let mut cfg = config(CutterShape::Flat, 0.125);
        cfg.checkpoint_every = 1;
        cfg.max_checkpoints = 1;
        let cancel = AtomicBool::new(false);
        let progress = AtomicUsize::new(0);
        let ctx = prefix_context(MaterialCacheDomain::Nc);
        let mut cache = MaterialPrefixCache::new(cfg, ctx, 16, 8).unwrap();
        cache.synchronize(cfg, ctx, &[[1; 32]]).unwrap();
        cache
            .calculate_next(0, cfg.cutter, &prefix_moves(5., 4.), &cancel, &progress)
            .unwrap();
        let original = cache.restore(1).unwrap().unwrap();
        let hash = original.height_fingerprint();
        let ball = CutterSpec {
            shape: CutterShape::Ball,
            ..cfg.cutter
        };
        let mut local = original.into_playback_base(ball).unwrap();
        let moves = [prefix_moves(5., 2.)[0], prefix_moves(8., 3.)[0]];
        local.seek(&moves, 2.0).unwrap();
        assert_eq!(local.stats().checkpoints, 1);
        let final_hash = local.height_fingerprint();
        assert_ne!(hash, final_hash);
        local.seek(&moves, 0.0).unwrap();
        assert_eq!(hash, local.height_fingerprint());
        local.seek(&moves, 2.0).unwrap();
        assert_eq!(final_hash, local.height_fingerprint());
        assert_eq!(
            cache.restore(1).unwrap().unwrap().height_fingerprint(),
            hash
        );
        let display = local.fresh_playback_base().unwrap();
        assert_eq!(display.stats().cursor, 0.0);
        assert_eq!(display.height_fingerprint(), hash);
        assert_eq!(display.config.cutter, ball);
    }

    #[test]
    fn local_playback_counts_pinned_blocks_and_keeps_fractional_origin() {
        let cfg = config(CutterShape::Flat, 0.125);
        let cancel = AtomicBool::new(false);
        let progress = AtomicUsize::new(0);
        let mut input = SparseMaterial::new(cfg).unwrap();
        input
            .apply_operation(&prefix_moves(5., 4.), &cancel, &progress)
            .unwrap();
        let hash = input.height_fingerprint();
        let mut local = input.into_playback_base(cfg.cutter).unwrap();
        let initial_bytes = local.stats().height_bytes;
        let moves = prefix_moves(5., 2.);
        local.seek(&moves, 0.5).unwrap();
        assert!(local.stats().height_bytes > initial_bytes);
        let partial_hash = local.height_fingerprint();
        local.seek(&moves, 1.0).unwrap();
        local.seek(&moves, 0.5).unwrap();
        assert_eq!(partial_hash, local.height_fingerprint());
        local.seek(&moves, 0.0).unwrap();
        assert_eq!(hash, local.height_fingerprint());
        assert!(local.apply_operation(&moves, &cancel, &progress).is_err());
        assert!(local.calculate_final(&moves, &cancel, &progress).is_err());
    }

    #[test]
    fn nc_prefix_resolution_works_without_retention_and_reuses_boundaries() {
        use crate::material_sim::NcCutterBinding;
        let cfg = config(CutterShape::Flat, 0.125);
        let ctx = prefix_context(MaterialCacheDomain::Nc);
        let ball = CutterSpec {
            shape: CutterShape::Ball,
            ..cfg.cutter
        };
        let bindings = [
            NcCutterBinding {
                number: 1,
                cutter: cfg.cutter,
            },
            NcCutterBinding {
                number: 2,
                cutter: ball,
            },
        ];
        let program = multi_nc_program(
            "G21\nG90\nG94\nT1 M6\nG1 X18 F600\nT2 M6\nG1 Y15 Z2 F600\nM30\n",
            [2., 5., 4.],
            &bindings,
            None,
        );
        assert_eq!(program.intervals().len(), 2);
        let cancel = AtomicBool::new(false);
        let progress = AtomicUsize::new(0);
        let mut cache = MaterialPrefixCache::new(cfg, ctx, 16, 8).unwrap();
        cache.synchronize(cfg, ctx, &[[1; 32], [2; 32]]).unwrap();
        cache.retention_bytes = 1; // Force every nonempty height state to miss retention.
        let cold = cache
            .resolve_nc_prefix(&program, 2, &cancel, &progress)
            .unwrap();
        assert_eq!(cache.retained_prefixes(), 0);
        assert_eq!(progress.load(Ordering::Relaxed), program.segments().len());
        let mut direct = SparseMaterial::new(cfg).unwrap();
        direct
            .calculate_final_program(&program, &cancel, &progress)
            .unwrap();
        assert_eq!(cold.height_fingerprint(), direct.height_fingerprint());
        cache.retention_bytes = 16 * 1024 * 1024;
        let first = cache
            .resolve_nc_prefix(&program, 1, &cancel, &progress)
            .unwrap();
        assert_eq!(cache.nearest_prefix(2), Some(1));
        let warm = cache
            .resolve_nc_prefix(&program, 2, &cancel, &progress)
            .unwrap();
        assert_eq!(warm.height_fingerprint(), cold.height_fingerprint());
        assert_eq!(
            cache
                .resolve_nc_prefix(&program, 1, &cancel, &progress)
                .unwrap()
                .height_fingerprint(),
            first.height_fingerprint()
        );
        cancel.store(true, Ordering::Relaxed);
        assert!(
            cache
                .resolve_nc_prefix(&program, 2, &cancel, &progress)
                .is_err()
        );
    }

    #[test]
    fn resolution_does_not_change_with_stock_size() {
        let mut small = config(CutterShape::Flat, 0.05);
        small.stock.size_mm[0] = 20.0;
        let a = SparseMaterial::new(small).unwrap();
        small.stock.size_mm[0] = 1000.0;
        let b = SparseMaterial::new(small).unwrap();
        assert!((a.spacing_mm()[0] - 0.05).abs() < 1e-10);
        assert!((b.spacing_mm()[0] - 0.05).abs() < 1e-10);
        assert_eq!(b.stats().tiles, 0);
    }
    #[test]
    fn rollback_and_replay_match_for_both_cutters() {
        for shape in [CutterShape::Flat, CutterShape::Ball] {
            let mut s = SparseMaterial::new(config(shape, 0.1)).unwrap();
            let m = movements();
            s.seek(&m, 4.0).unwrap();
            let initial_final = s.height_at(100, 50).unwrap();
            assert!(initial_final < 8.0);
            s.seek(&m, 0.0).unwrap();
            assert_eq!(s.height_at(100, 50), Some(8.0));
            s.seek(&m, 4.0).unwrap();
            assert_eq!(s.height_at(100, 50).unwrap(), initial_final);
            s.seek(&m, 1.5).unwrap();
            assert!(s.height_at(50, 50).unwrap() < 8.0);
        }
    }
    #[test]
    fn validated_playback_matches_regular_seek() {
        let moves = movements();
        let mut invalid = moves.to_vec();
        invalid[0].from_model_mm[0] = f64::NAN;
        assert!(ValidatedPlaybackSegments::new(invalid).is_err());
        let validated = ValidatedPlaybackSegments::new(moves.to_vec()).unwrap();
        use crate::cam_geometry::tool_profile::CutterGeometry;
        let shapes = [
            CutterShape::Flat,
            CutterShape::Ball,
            CutterShape::Profile(CutterGeometry::BullNose {
                diameter_model: 2.0,
                corner_radius_model: 0.3,
            }),
            CutterShape::Profile(CutterGeometry::VBit {
                diameter_model: 2.0,
                included_angle_deg: 90.0,
            }),
            CutterShape::Profile(CutterGeometry::ConicalFlat {
                diameter_model: 2.0,
                tip_diameter_model: 0.4,
                included_angle_deg: 90.0,
            }),
            CutterShape::Profile(CutterGeometry::ConicalBall {
                diameter_model: 2.0,
                tip_sphere_radius_model: 0.2,
                included_angle_deg: 60.0,
            }),
        ];
        assert!(!validated.contains_cursor(5.0));
        for shape in shapes {
            let mut a = SparseMaterial::new(config(shape, 0.1)).unwrap();
            let mut b = SparseMaterial::new(config(shape, 0.1)).unwrap();
            for target in [0.1, 0.3, 1.0, 2.0, 4.0, 1.5, 0.0, 4.0] {
                a.seek(&moves, target).unwrap();
                b.seek_validated(&validated, target).unwrap();
                assert_eq!(a.height_fingerprint(), b.height_fingerprint());
                assert_eq!(a.dirty_tiles, b.dirty_tiles);
                assert_eq!(a.cursor, b.cursor);
            }
            assert!(b.seek_validated(&validated, f64::NAN).is_err());
        }
    }

    #[test]
    fn fractional_forward_seek_reuses_current_material_state() {
        for shape in [CutterShape::Flat, CutterShape::Ball] {
            let moves = movements();
            let mut incremental = SparseMaterial::new(config(shape, 0.1)).unwrap();
            // Cada comparacion parte de un estado nuevo.
            // Comprobamos fracciones consecutivas dentro y entre movimientos.
            for target in [0.1, 0.3, 0.9, 1.0, 1.1, 1.3, 1.9, 2.0, 2.6, 3.0, 4.0] {
                incremental.seek(&moves, target).unwrap();
                let mut direct = SparseMaterial::new(config(shape, 0.1)).unwrap();
                direct.seek(&moves, target).unwrap();

                for y in 0..201 {
                    for x in 0..201 {
                        assert_eq!(
                            incremental.height_at(x, y),
                            direct.height_at(x, y),
                            "Shape {shape:?} seek {target} sample {x},{y}"
                        );
                    }
                }
            }
            incremental.seek(&moves, 0.0).unwrap();
            assert_eq!(incremental.height_at(100, 50), Some(8.0));
        }
    }
    #[test]
    fn trail_cut_tracks_removal_empty_pass_partial_and_rewind() {
        let cfg = config(CutterShape::Flat, 0.25);
        let mut field = SparseMaterial::new(cfg).unwrap();
        // G0 penetra el bruto, G1 recorre la primera pasada, G1 repite la
        // pasada en vacio y G0 retira. El tipo NC no decide el color.
        let points = [
            [2.0, 5.0, 10.0], [2.0, 5.0, 4.0], [18.0, 5.0, 4.0],
            [2.0, 5.0, 4.0], [2.0, 5.0, 10.0],
        ];
        let moves: Vec<_> = points.windows(2).enumerate().map(|(i, p)| CutSegment {
            from_model_mm: p[0], to_model_mm: p[1],
            spindle_on: i != 0, rapid: i == 0 || i == 3, nc_line: (i + 1) as u32,
        }).collect();
        assert_eq!(field.playback_cut_window(8).removed(0), None);
        for (cursor, index, removed) in [
            (0.25, 0, false), (0.5, 0, true), (0.9, 0, true),
            (1.0, 0, true), (2.0, 1, true), (2.5, 2, false),
            (4.0, 3, false), (2.25, 2, false), (0.25, 0, false),
            (0.5, 0, true), (4.0, 2, false),
        ] {
            field.seek(&moves, cursor).unwrap();
            let window = field.playback_cut_window(8);
            assert_eq!(window.removed(index), Some(removed), "cursor {cursor}");
            assert_eq!(window.removed(cursor.ceil() as usize), None);
            let mut direct = SparseMaterial::new(cfg).unwrap();
            direct.seek(&moves, cursor).unwrap();
            assert_eq!(field.height_fingerprint(), direct.height_fingerprint());
            for i in 0..cursor.ceil() as usize {
                assert_eq!(window.removed(i), direct.playback_cut_window(8).removed(i));
            }
        }
        let window = field.playback_cut_window(1);
        assert_eq!(window.removed(2), None);
        assert_eq!(window.removed(3), Some(false));
        field.seek(&moves, 0.0).unwrap();
        assert_eq!(field.playback_cut_window(8).removed(0), None);
    }

    #[test]
    fn trail_separates_cleared_prefix_from_horizontal_flat_cut() {
        let cfg = config(CutterShape::Flat, 0.25);
        let moves = [
            CutSegment {
                from_model_mm: [10., 5., 4.],
                to_model_mm: [2., 5., 4.],
                spindle_on: true,
                rapid: false,
                nc_line: 1,
            },
            CutSegment {
                from_model_mm: [2., 5., 4.],
                to_model_mm: [18., 5., 4.],
                spindle_on: true,
                rapid: false,
                nc_line: 2,
            },
        ];
        let mut field = SparseMaterial::new(cfg).unwrap();
        for (cursor, expected) in [(1.25, 0), (1.75, 0b0111_0000), (2., 0b1111_0000),
                                   (1.25, 0), (2., 0b1111_0000)] {
            field.seek(&moves, cursor).unwrap();
            assert_eq!(field.playback_cut_window(8).removal_mask(1), Some(expected));
            let mut reference = SparseMaterial::new(cfg).unwrap();
            reference.apply(&moves[0], 0., 1.).unwrap();
            reference.apply(&moves[1], 0., cursor - 1.).unwrap();
            assert_eq!(field.height_fingerprint(), reference.height_fingerprint());
        }
    }

    #[test]
    fn trail_cut_window_clips_masks_without_future_moves() {
        let mut field = SparseMaterial::new(config(CutterShape::Flat, 0.25)).unwrap();
        field.cursor = 130.5;
        field.playback_cut_masks = vec![0; 140];
        field.playback_cut_masks[127] = 0b1100_0000;
        field.playback_cut_masks[130] = 0b0000_0010;
        field.playback_cut_masks[131] = u8::MAX;
        let window = field.playback_cut_window(5);
        assert_eq!(window.removed(125), None);
        assert_eq!(window.removed(126), Some(false));
        assert_eq!(window.removed(127), Some(true));
        assert_eq!(window.removed(128), Some(false));
        assert_eq!(window.removed(130), Some(true));
        assert_eq!(window.removal_mask(127), Some(0b1100_0000));
        assert_eq!(window.removal_mask(130), Some(0b0000_0010));
        assert_eq!(window.removal_mask(131), None);
    }

    #[test]
    fn material_regions_are_incremental_and_restore_on_rewind() {
        let mut s = SparseMaterial::new(config(CutterShape::Flat, 0.1)).unwrap();
        let moves = movements();
        assert!(s.take_dirty_regions().is_empty());
        s.seek(&moves, 4.0).unwrap();
        let changed = s.take_dirty_regions();
        assert!(!changed.is_empty(), "una pasada debe modificar bloques");
        for region in &changed {
            assert_eq!(region.values.len(), region.width * region.height);
            assert!(region.values.iter().all(|z| z.is_finite()));
            assert!(region.x + region.width <= s.cells()[0]);
            assert!(region.y + region.height <= s.cells()[1]);
        }
        assert!(
            s.take_dirty_regions().is_empty(),
            "sin cambios no hay transferencias"
        );
        s.seek(&moves, 0.0).unwrap();
        let restored = s.take_dirty_regions();
        assert!(
            !restored.is_empty(),
            "rebobinar debe invalidar bloques previamente fresados"
        );
        assert!(restored.iter().all(|r| r.values.iter().all(|v| *v == 8.0)));
        assert!(s.take_dirty_regions().is_empty());
    }

    #[test]
    fn geometric_cut_independent_of_spindle() {
        let mut s = SparseMaterial::new(config(CutterShape::Flat, 0.1)).unwrap();
        let mut moves = movements();
        assert!(!moves.is_empty());
        for segment in &mut moves {
            segment.spindle_on = false;
        }
        s.seek(&moves, moves.len() as f64).unwrap();
        assert!(s.height_at(100, 50).unwrap() < 8.0);
        assert!(!s.take_dirty_regions().is_empty());
    }
    #[test]
    fn advancing_fractionally_matches_independent_seek() {
        for shape in [CutterShape::Flat, CutterShape::Ball] {
            let moves = movements();
            let mut sequential = SparseMaterial::new(config(shape, 0.1)).unwrap();
            for target in [0.10, 0.25, 0.63, 0.92, 1.0, 1.3, 1.9, 2.0, 2.7, 3.3, 4.0] {
                sequential.seek(&moves, target).unwrap();
                let mut direct = SparseMaterial::new(config(shape, 0.1)).unwrap();
                direct.seek(&moves, target).unwrap();
                for y in 0..201 {
                    for x in 0..201 {
                        assert_eq!(
                            sequential.height_at(x, y),
                            direct.height_at(x, y),
                            "Fraccion {target} en {x},{y}"
                        );
                    }
                }
            }
        }
    }
    #[test]
    fn continuous_swept_cutter_has_analytical_profile_and_rewinds() {
        let line = [CutSegment {
            from_model_mm: [2.0, 10.0, 3.0],
            to_model_mm: [18.0, 10.0, 3.0],
            spindle_on: false,
            rapid: true,
            nc_line: 1,
        }];
        for shape in [CutterShape::Flat, CutterShape::Ball] {
            let mut s = SparseMaterial::new(config(shape, 0.1)).unwrap();
            s.seek(&line, 1.0).unwrap();
            assert!((s.height_at(100, 100).unwrap() - 3.0).abs() < 1e-5);
            let off_center = s.height_at(100, 105).unwrap();
            let expected = match shape {
                CutterShape::Flat => 3.0,
                CutterShape::Ball => 3.0 + 1.0 - (1.0_f64 - 0.5_f64 * 0.5).sqrt(),
                CutterShape::Profile(_) => unreachable!(),
            };
            assert!((off_center - expected).abs() < 1e-5);
            assert_eq!(s.height_at(100, 120), Some(8.0));
            s.seek(&line, 0.0).unwrap();
            assert_eq!(s.height_at(100, 100), Some(8.0));
        }
    }
    #[test]
    fn rejects_invalid_config_and_seek() {
        let mut cfg = config(CutterShape::Flat, 0.1);
        cfg.spacing_mm = 0.0;
        assert!(SparseMaterial::new(cfg).is_err());
        let mut s = SparseMaterial::new(config(CutterShape::Flat, 0.1)).unwrap();
        assert!(s.seek(&movements(), 5.0).is_err());
        assert!(s.seek(&movements(), f64::NAN).is_err());
        assert_eq!(s.stats().cursor, 0.0);
    }
}
