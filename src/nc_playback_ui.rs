//! P2-C2: reproduccion visual del programa NC FINAL, no de PlannedToolpath.
//! El nucleo de interpretacion es P2-C1; aqui solo hay tiempo visual, UI y dibujo.
//! La velocidad es movimientos/segundo, NO tiempo real de la maquina.
//! El cursor se interpola entre endpoints del NC interpretado; no cambia el STL.

#[path = "deviation_view.rs"]
mod deviation_view;
#[cfg(test)]
use crate::simulation_clock::material_limited_cursor;
use crate::simulation_clock::{
    ClockState, CompactPlaybackClock, MotionTimeline, ProgramStops, SharedSlice, next_tick,
};
use deviation_view::DeviationView;

use crate::{
    cam_combined_nc::{BatchSimulationInput, BatchSimulationStamp},
    material_ui::MaterialUi,
    navigation::Projection,
    nc_tool_link::{evaluate_tool_link, trace_changes_tool},
    project::{
        Project, cam_coordinates::WorkFrame, model_transform::ModelTransform,
        persistence::sample_identity,
    },
    tools::cam_adapter::ToolSignature,
    tools::model::{Tool, ToolLibrary},
};
use cam_libre_visor::nc_verify::{
    CutterEnvelope, StockEnvelope, VerificationReport, VerificationSeverity, verify_trace,
};
use cam_libre_visor::{
    material_sim::{MaterialProgram, material_program_from_generated_batch},
    nc_contract::{
        NcDistanceMode, NcEventKind, NcInitialState, NcMotion, NcMotionKind, NcSpindleMode,
        NcTrace, NcUnits,
    },
    nc_interpreter::interpret_program,
    nc_post::PostProcessorProfile,
    sparse_material::{
        MaterialCacheContext, MaterialCacheDomain, MaterialOperationKey, PLAYBACK_CUT_PARTS, SparseMaterial,
    },
};
use eframe::egui;
use sha2::{Digest, Sha256};
use std::{
    collections::VecDeque,
    fs,
    path::{Path, PathBuf},
    sync::Arc,
    time::{Duration, Instant, SystemTime},
};

/// NC-only cache identity. Tool requests (T/M6), operation names and path
/// visibility are intentionally excluded: interpreted geometry is authoritative.
pub(crate) fn material_cache_context(project: &Project) -> MaterialCacheContext {
    let mut setup = Sha256::new();
    setup.update(project.clearance_mm.to_bits().to_le_bytes());
    setup.update(
        format!(
            "{:?}{:?}{:?}{:?}{:?}{:?}{:?}",
            project.model_session,
            project.model_transform,
            project.origin.reference,
            project.origin.point,
            project.origin.offset,
            project.origin.rotation_degrees,
            project.model
        )
        .as_bytes(),
    );
    if let Some(stock) = &project.stock {
        for value in stock.min.into_iter().chain(stock.size) {
            setup.update(value.to_bits().to_le_bytes());
        }
    }
    MaterialCacheContext {
        domain: MaterialCacheDomain::Nc,
        setup: setup.finalize().into(),
    }
}

fn material_cache_keys(
    project: &Project,
    program: &MaterialProgram,
    work: &crate::nc_job::Work,
) -> Result<(MaterialCacheContext, Vec<MaterialOperationKey>), String> {
    let mut keys = Vec::with_capacity(program.operation_count());
    for index in 0..program.operation_count() {
        let range = program
            .operation_range(index)
            .expect("Procedencia NC validada");
        let mut hash = Sha256::new();
        // Fingerprint incoming link + own path with actual cutter of each subrange.
        for interval in program.intervals() {
            let start = range.start.max(interval.range.start);
            let end = range.end.min(interval.range.end);
            if start >= end {
                continue;
            }
            hash.update(format!("{:?}", interval.cutter).as_bytes());
            hash.update(((end - start) as u64).to_le_bytes());
            for (offset, movement) in program
                .segments()
                .range(start..end)
                .ok_or("Intervalo NC fuera de rango")?
                .iter()
                .enumerate()
            {
                if offset % 4096 == 0 {
                    work.check()?;
                }
                for value in movement
                    .from_model_mm
                    .into_iter()
                    .chain(movement.to_model_mm)
                {
                    hash.update(value.to_bits().to_le_bytes());
                }
                hash.update([u8::from(movement.rapid), u8::from(movement.spindle_on)]);
            }
        }
        keys.push(hash.finalize().into());
    }
    Ok((material_cache_context(project), keys))
}

const MAX_FILE_BYTES: u64 = 64 * 1024 * 1024;
const MAX_VISIBLE_SEGMENTS: usize = 12_000;
// Presupuesto grafico para piezas de estela, incluso al subdividir un movimiento.
const MAX_TRAIL_SEGMENTS: usize = crate::sparse_runtime::PLAYBACK_CUT_WINDOW_MOVES;

struct TrailSegment {
    from: [f64; 3],
    to: [f64; 3],
    kind: NcMotionKind,
    removed: Option<bool>,
}

// La retirada de material tiene prioridad sobre el tipo de movimiento.
fn trail_color(
    settings: crate::options::TrailSettings,
    kind: NcMotionKind,
    removed: Option<bool>,
) -> [f32; 3] {
    let rgb = |value: [u8; 3]| value.map(|v| f32::from(v) / 255.0);
    match (kind, removed) {
        (_, Some(true)) => rgb(settings.material_rgb),
        (NcMotionKind::Rapid, Some(false)) => rgb(settings.rapid_rgb),
        (NcMotionKind::LinearFeed, Some(false)) => rgb(settings.feed_rgb),
        (_, None) => [0.6, 0.6, 0.6],
    }
}

// La estela es una vista efimera del NC ya interpretado, no un historial del
// render ni un nuevo estado de simulacion. Retroceder no deja trazos futuros.
fn trail_segments(
    moves: &DisplayPath,
    cursor: f64,
    horizon: f64,
    removal: impl Fn(usize) -> Option<u8>,
) -> Vec<TrailSegment> {
    if !cursor.is_finite() || !horizon.is_finite() || horizon <= 0.0 {
        return Vec::new();
    }
    let cursor = cursor.clamp(0.0, moves.len() as f64);
    let end = cursor.ceil() as usize;
    let first = end.saturating_sub(MAX_TRAIL_SEGMENTS);
    let mut segments = Vec::new();
    let mut age = 0.0_f64;
    for i in (first..end).rev() {
        let Some(item) = moves.get(i) else { break };
        let motion = item.motion;
        let delta: [f64; 3] = std::array::from_fn(|axis| {
            motion.to_work_mm[axis] - motion.from_work_mm[axis]
        });
        let measure = delta[0].hypot(delta[1]).hypot(delta[2]);
        if !measure.is_finite() || measure <= 0.0 {
            continue;
        }
        let hi = (cursor - i as f64).clamp(0.0, 1.0);
        let used = (hi * measure).min(horizon - age);
        if used <= 0.0 { break; }
        let lo = (hi - used / measure).max(0.0);
        let at = |t: f64| -> [f64; 3] {
            std::array::from_fn(|axis| motion.from_work_mm[axis] + delta[axis] * t)
        };
        let mask = removal(i);
        let mut end_fraction = hi;
        while end_fraction > lo && segments.len() < MAX_TRAIL_SEGMENTS {
            let (start_fraction, removed) = match mask {
                None => (lo, None),
                Some(0) => (lo, Some(false)),
                Some(u8::MAX) => (lo, Some(true)),
                Some(bits) => {
                    let parts = PLAYBACK_CUT_PARTS as f64;
                    let mut band = ((end_fraction * parts).ceil() as usize).saturating_sub(1);
                    let removed = (bits >> band) & 1;
                    // Fusionar intervalos contiguos del mismo color.
                    while band > 0 && ((bits >> (band - 1)) & 1) == removed {
                        band -= 1;
                    }
                    (lo.max(band as f64 / parts), Some(removed != 0))
                }
            };
            segments.push(TrailSegment {
                from: at(start_fraction),
                to: at(end_fraction),
                kind: motion.kind,
                removed,
            });
            end_fraction = start_fraction;
        }
        age += used;
        if age >= horizon || segments.len() == MAX_TRAIL_SEGMENTS {
            break;
        }
    }
    // Corte neto en el horizonte o en el limite de segmentos.
    segments.reverse();
    segments
}
/// Velocidad nominal de referencia para G0; NO describe la maquina real.
const RAPID_ESTIMATE_MM_MIN: f64 = 6_000.0;

#[derive(Clone, Copy, Debug, PartialEq)]
struct DisplayMotion {
    motion: NcMotion,
    line: usize,
}

/// El FROM de cada movimiento es el TO anterior; conservarlo una sola vez.
/// F=0 representa G0; G1 exige F finito y positivo en el contrato NC.
/// La linea fisica cabe en u32 (limite del texto NC: 512 MiB).
/// No se cuantizan coordenadas ni avances del NC interpretado.
#[derive(Clone, Copy, Debug)]
struct StoredDisplayMotion {
    to_work_mm: [f64; 3],
    feed_mm_min: f64,
    line: u32,
}

/// Una posicion inicial por buffer, y vistas con indices absolutos compartidos.
#[derive(Clone, Debug)]
struct DisplayPath {
    initial_work_mm: [f64; 3],
    points: SharedSlice<StoredDisplayMotion>,
}

impl DisplayPath {
    fn len(&self) -> usize {
        self.points.len()
    }

    fn is_empty(&self) -> bool {
        self.points.is_empty()
    }

    fn capacity(&self) -> usize {
        self.points.capacity()
    }

    fn view(&self, range: std::ops::Range<usize>) -> Result<Self, String> {
        Ok(Self {
            initial_work_mm: self.initial_work_mm,
            points: self.points.view(range)?,
        })
    }

    fn get(&self, index: usize) -> Option<DisplayMotion> {
        let point = self.points.get(index)?;
        let absolute = self.points.range.start + index;
        let from_work_mm = if absolute == 0 {
            self.initial_work_mm
        } else {
            self.points.data[absolute - 1].to_work_mm
        };
        let rapid = point.feed_mm_min == 0.0;
        Some(DisplayMotion {
            motion: NcMotion {
                kind: if rapid {
                    NcMotionKind::Rapid
                } else {
                    NcMotionKind::LinearFeed
                },
                from_work_mm,
                to_work_mm: point.to_work_mm,
                effective_feed_mm_min: (!rapid).then_some(point.feed_mm_min),
            },
            line: point.line as usize,
        })
    }

    fn first(&self) -> Option<DisplayMotion> {
        self.get(0)
    }

    fn last(&self) -> Option<DisplayMotion> {
        self.len().checked_sub(1).and_then(|i| self.get(i))
    }

    fn iter(&self) -> impl ExactSizeIterator<Item = DisplayMotion> + '_ {
        (0..self.len()).map(move |i| self.get(i).expect("Indice de reproduccion valido"))
    }
}

fn motion_list(trace: &NcTrace) -> Result<DisplayPath, String> {
    let count = trace
        .events
        .iter()
        .filter(|event| matches!(event.kind, NcEventKind::Motion(_)))
        .count();
    let mut points = Vec::new();
    points
        .try_reserve_exact(count)
        .map_err(|_| "Memoria insuficiente para reproduccion NC")?;
    let mut previous = trace.initial.position_work_mm;
    for event in &trace.events {
        if let NcEventKind::Motion(motion) = event.kind {
            // El interprete mantiene tambien la identidad binaria del endpoint.
            // Rechazar una traza ajena que no admita esta compactacion exacta.
            if motion.from_work_mm.map(f64::to_bits) != previous.map(f64::to_bits) {
                return Err(format!(
                    "Linea {}: movimiento NC discontinuo",
                    event.source_line
                ));
            }
            let feed_mm_min = match (motion.kind, motion.effective_feed_mm_min) {
                (NcMotionKind::Rapid, None) => 0.0,
                (NcMotionKind::LinearFeed, Some(feed)) if feed.is_finite() && feed > 0.0 => feed,
                _ => return Err(format!("Linea {}: avance NC invalido", event.source_line)),
            };
            let line = u32::try_from(event.source_line).map_err(|_| {
                format!(
                    "Linea {}: numero de linea NC fuera de rango",
                    event.source_line
                )
            })?;
            points.push(StoredDisplayMotion {
                to_work_mm: motion.to_work_mm,
                feed_mm_min,
                line,
            });
            previous = motion.to_work_mm;
        }
    }
    Ok(DisplayPath {
        initial_work_mm: trace.initial.position_work_mm,
        points: SharedSlice::new(points),
    })
}

fn position_at(initial: [f64; 3], motions: &DisplayPath, playhead: f64) -> [f64; 3] {
    if motions.is_empty() || playhead <= 0.0 {
        return initial;
    }
    if playhead >= motions.len() as f64 {
        return motions.last().expect("lista no vacia").motion.to_work_mm;
    }
    let i = playhead.floor() as usize;
    let f = playhead - i as f64;
    let m = motions.get(i).expect("cursor NC valido").motion;
    std::array::from_fn(|axis| {
        m.from_work_mm[axis] + (m.to_work_mm[axis] - m.from_work_mm[axis]) * f
    })
}

impl MotionTimeline {
    fn from_motions(motions: &DisplayPath) -> Result<Self, String> {
        let mut cumulative_secs = Vec::with_capacity(motions.len() + 1);
        cumulative_secs.push(0.0);
        for item in motions.iter() {
            let motion = item.motion;
            let delta: [f64; 3] =
                std::array::from_fn(|axis| motion.to_work_mm[axis] - motion.from_work_mm[axis]);
            let distance_mm = delta[0].hypot(delta[1]).hypot(delta[2]);
            let feed_mm_min = match motion.kind {
                NcMotionKind::Rapid => RAPID_ESTIMATE_MM_MIN,
                NcMotionKind::LinearFeed => motion.effective_feed_mm_min.ok_or_else(|| {
                    format!(
                        "Linea {}: falta F efectivo para estimar el tiempo",
                        item.line
                    )
                })?,
            };
            if !distance_mm.is_finite() || !feed_mm_min.is_finite() || feed_mm_min <= 0.0 {
                return Err(format!("Linea {}: distancia o avance no valido", item.line));
            }
            let duration = distance_mm * 60.0 / feed_mm_min;
            let next = cumulative_secs.last().copied().unwrap_or(0.0) + duration;
            if !next.is_finite() {
                return Err("La duracion NC supera el rango numerico".into());
            }
            cumulative_secs.push(next);
        }
        Ok(Self {
            cumulative_secs: SharedSlice::new(cumulative_secs),
        })
    }
}

fn estimated_clock(seconds: f64) -> String {
    let s = seconds.max(0.0).floor() as u64;
    format!("{:02}:{:02}:{:02}", s / 3600, (s / 60) % 60, s % 60)
}

fn validate_source_file(path: &Path) -> Result<String, String> {
    let meta = fs::metadata(path).map_err(|e| format!("No se puede leer el archivo NC: {e}"))?;
    if !meta.is_file() || meta.len() > MAX_FILE_BYTES {
        return Err("El archivo NC no es regular o excede 64 MiB".into());
    }
    let bytes = fs::read(path).map_err(|e| format!("Error leyendo NC: {e}"))?;
    if bytes.len() as u64 > MAX_FILE_BYTES {
        return Err("El archivo NC supera 64 MiB".into());
    }
    String::from_utf8(bytes).map_err(|_| "El archivo NC no esta codificado como UTF-8".into())
}

/// Identidad de archivo de origen: ruta, metadatos y firma muestreada como CamProvenance.
/// La firma se repite cada 5 segundos, no una vez por frame con STL gigantes.
#[derive(Clone, Debug, PartialEq, Eq)]
struct SourceStamp {
    requested_path: PathBuf,
    canonical_path: PathBuf,
    len: u64,
    triangles: u32,
    modified: SystemTime,
    sampled_fnv: String,
}

impl SourceStamp {
    fn capture(path: Option<&Path>, project: &Project) -> Result<Self, String> {
        let path = path.ok_or("No consta el archivo de origen STL en la sesion")?;
        let model = project.model.as_ref().ok_or("No hay modelo STL cargado")?;
        let canonical_path = path
            .canonicalize()
            .map_err(|e| format!("No se puede identificar el STL: {e}"))?;
        let (len, triangles, sampled_fnv, _) = sample_identity(&canonical_path)?;
        if len != model.size_bytes || triangles != model.triangles {
            return Err("El STL ya no coincide con el modelo importado".into());
        }
        let metadata = fs::metadata(&canonical_path).map_err(|e| e.to_string())?;
        let modified = metadata.modified().map_err(|e| e.to_string())?;
        Ok(Self {
            requested_path: path.to_path_buf(),
            canonical_path,
            len,
            triangles,
            modified,
            sampled_fnv,
        })
    }

    fn metadata_current(&self, selected_path: Option<&Path>) -> bool {
        let Some(path) = selected_path else {
            return false;
        };
        if path != self.requested_path
            && path.canonicalize().ok().as_deref() != Some(self.canonical_path.as_path())
        {
            return false;
        }
        fs::metadata(&self.canonical_path).is_ok_and(|m| {
            m.is_file() && m.len() == self.len && m.modified().is_ok_and(|v| v == self.modified)
        })
    }

    fn samples_current(&self) -> bool {
        sample_identity(&self.canonical_path).is_ok_and(|(len, triangles, signature, _)| {
            len == self.len && triangles == self.triangles && signature == self.sampled_fnv
        })
    }
}

/// Procedencia de la via individual no acumulable (operacion inactiva o post
/// incompatible con lote). Se conserva separada de los prefijos activos.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct IndependentSimulationStamp {
    index: usize,
    result_id: u64,
    active: bool,
    tool_number: Option<u32>,
    signature: ToolSignature,
    profile: PostProcessorProfile,
}

impl IndependentSimulationStamp {
    pub(crate) fn capture(
        project: &Project,
        results: &crate::cam_results::CamResults,
        post: &crate::post_ui::PostUi,
        index: usize,
    ) -> Result<Self, String> {
        let op = project
            .operations
            .items
            .get(index)
            .ok_or("Operacion inexistente")?;
        if op.status != crate::project::operations::OperationStatus::Ready {
            return Err("Trayectoria CAM no vigente".into());
        }
        Ok(Self {
            index,
            result_id: results
                .simulation_result_id(index)
                .ok_or("Identidad CAM no disponible")?,
            active: op.active,
            tool_number: op.tool_number,
            signature: results
                .simulation_tool_signature(index)
                .ok_or("Fresa CAM no disponible")?,
            profile: post
                .profiles_for_export()
                .into_iter()
                .next()
                .ok_or("Post no disponible")?,
        })
    }

    fn is_current(
        &self,
        project: &Project,
        results: &crate::cam_results::CamResults,
        library: &ToolLibrary,
        post: &crate::post_ui::PostUi,
    ) -> bool {
        Self::capture(project, results, post, self.index).is_ok_and(|stamp| stamp == *self)
            && project.operations.items.get(self.index).is_some_and(|op| {
                crate::tools::cam_adapter::signature_current(
                    library,
                    op.tool_id.as_deref(),
                    &self.signature,
                )
            })
    }
}

#[derive(Clone, Debug, PartialEq)]
enum FinalInput {
    Batch {
        stamp: BatchSimulationStamp,
        operation: Option<usize>,
    },
    Independent {
        stamp: IndependentSimulationStamp,
        nc_hash: [u8; 32],
        initial: [f64; 3],
        tool: Tool,
    },
}

#[derive(Clone, Debug, PartialEq)]
struct FinalIdentity {
    source: SourceStamp,
    context: MaterialCacheContext,
    spacing_mm: f64,
    input: FinalInput,
}

impl FinalIdentity {
    fn selection(&self) -> crate::project::selection::Selection {
        use crate::project::selection::Selection;
        match &self.input {
            FinalInput::Batch { stamp, .. } => stamp.selection(),
            FinalInput::Independent { stamp, .. } => Selection::Operation(stamp.index),
        }
    }

    fn setup_current(&self, project: &Project, path: Option<&Path>, spacing_mm: f64) -> bool {
        self.context == material_cache_context(project)
            && self.spacing_mm == spacing_mm
            && self.source.metadata_current(path)
    }

    fn operations_current(
        &self,
        project: &Project,
        results: &crate::cam_results::CamResults,
        library: &ToolLibrary,
        post: &crate::post_ui::PostUi,
    ) -> bool {
        match &self.input {
            FinalInput::Batch { stamp, .. } => stamp.is_current(project, results, library, post),
            FinalInput::Independent { stamp, tool, .. } => {
                stamp.is_current(project, results, library, post)
                    && library.get(&tool.id) == Some(tool)
            }
        }
    }
}

/// Identidad de los datos geometricos y del texto NC que originaron la reproduccion.
#[derive(Clone, Debug)]
struct PlaybackSession {
    source: SourceStamp,
    model_session: u64,
    model_transform: ModelTransform,
    model_name: String,
    model_triangles: u32,
    model_size_bytes: u64,
    model_bounds: crate::stl::Bounds,
    model_raw_bounds: crate::stl::Bounds,
    stock_min: [f64; 3],
    stock_size: [f64; 3],
    nc_text_version: u64,
}

impl PlaybackSession {
    fn capture(
        project: &Project,
        source: Option<&Path>,
        nc_text_version: u64,
    ) -> Result<Self, String> {
        let model = project.model.as_ref().ok_or("No hay modelo STL cargado")?;
        let stock = project.stock.as_ref().ok_or("No hay bruto definido")?;
        stock.validate().map_err(str::to_owned)?;
        Ok(Self {
            source: SourceStamp::capture(source, project)?,
            model_session: project.model_session,
            model_transform: project.model_transform,
            model_name: model.name.clone(),
            model_triangles: model.triangles,
            model_size_bytes: model.size_bytes,
            model_bounds: model.bounds,
            model_raw_bounds: model.raw_bounds,
            stock_min: stock.min,
            stock_size: stock.size,
            nc_text_version,
        })
    }

    fn is_current(
        &self,
        project: &Project,
        source_path: Option<&Path>,
        nc_text_version: u64,
    ) -> bool {
        let (Some(model), Some(stock)) = (&project.model, &project.stock) else {
            return false;
        };
        self.model_session == project.model_session
            && self.model_transform == project.model_transform
            && self.model_name == model.name
            && self.model_triangles == model.triangles
            && self.model_size_bytes == model.size_bytes
            && self.model_bounds.min == model.bounds.min
            && self.model_bounds.max == model.bounds.max
            && self.model_raw_bounds.min == model.raw_bounds.min
            && self.model_raw_bounds.max == model.raw_bounds.max
            && self.stock_min == stock.min
            && self.stock_size == stock.size
            && self.nc_text_version == nc_text_version
            && self.source.metadata_current(source_path)
    }
}

fn program_stops(trace: &NcTrace) -> Vec<(usize, usize)> {
    let mut moves = 0;
    let mut stops = Vec::new();
    for event in &trace.events {
        match event.kind {
            NcEventKind::Motion(_) => moves += 1,
            NcEventKind::ProgramStop => stops.push((moves, event.source_line)),
            _ => {}
        }
    }
    stops
}

#[derive(Clone)]
struct Playback {
    stops: Arc<Vec<(usize, usize)>>,
    source: PlaybackSource,
    moves: DisplayPath,
    timeline: Arc<MotionTimeline>,
    frame: WorkFrame,
    identity: PlaybackSession,
}

/// El NC tecnico y la via individual necesitan la traza completa.
/// El lote ya tiene un MaterialProgram y movimientos derivados del NC definitivo.
#[derive(Clone)]
enum PlaybackSource {
    Full(Arc<NcTrace>),
    Batch { initial_work_mm: [f64; 3] },
}

impl PlaybackSource {
    fn batch(trace: NcTrace) -> Self {
        Self::Batch {
            initial_work_mm: trace.initial.position_work_mm,
        }
    }

    fn trace(&self) -> Option<&Arc<NcTrace>> {
        match self {
            Self::Full(trace) => Some(trace),
            Self::Batch { .. } => None,
        }
    }

    fn initial_work_mm(&self) -> [f64; 3] {
        match self {
            Self::Full(trace) => trace.initial.position_work_mm,
            Self::Batch { initial_work_mm } => *initial_work_mm,
        }
    }
}

// Only CPU data crosses the channel. The renderer and caches remain in the UI.
#[derive(Clone)]
struct PreparedSimulation {
    playback: Playback,
    // Solo se conserva el texto en la via individual que necesita la traza.
    text: Arc<String>,
    initial: [f64; 3],
    final_identity: FinalIdentity,
    batch: Option<PreparedBatch>,
    signature: Option<ToolSignature>,
}
#[derive(Clone)]
struct PreparedBatch {
    // Some solo cuando los movimientos y tiempos abarcan el lote completo.
    all_stops: Option<Arc<Vec<(usize, usize)>>>,
    program: std::sync::Arc<MaterialProgram>,
    operation: Option<usize>,
    stamp: BatchSimulationStamp,
    tools: Vec<Tool>,
    keys: (MaterialCacheContext, Vec<MaterialOperationKey>),
}
// Retencion de datos CPU preparados, sin material ni estado de reproduccion.
// El limite es una estimacion de las asignaciones principales, no del RSS.
const PREPARED_NC_MAX_BYTES: usize = 1024 * 1024 * 1024;
const PREPARED_NC_MAX_ENTRIES: usize = 8;

impl PreparedSimulation {
    fn can_share_batch(&self) -> bool {
        self.batch
            .as_ref()
            .is_some_and(|batch| batch.all_stops.is_some())
    }

    fn select_batch_prefix(&mut self, index: Option<usize>) -> Result<(), String> {
        let batch = self.batch.as_mut().ok_or("No hay lote NC")?;
        let all_stops = batch
            .all_stops
            .as_ref()
            .ok_or("Lote NC sin reproduccion completa")?;
        let (stamp, operation) = batch
            .stamp
            .for_prefix_selection(index)
            .ok_or("Seleccion NC incompatible")?;
        let old_count = batch.program.operation_count();
        let count = operation.map_or(old_count, |i| i + 1);
        if count == 0
            || count > old_count
            || batch.keys.1.len() != old_count
            || batch.tools.len() != old_count
        {
            return Err("Procedencia NC de prefijo incompleta".into());
        }
        // El programa visible termina en la operacion pedida, incluso si su
        // buffer pertenece a un lote mas largo. No exponer movimientos futuros.
        let program = if count < old_count {
            Arc::new(batch.program.prefix(count)?)
        } else {
            Arc::clone(&batch.program)
        };
        let end = program.segments().len();
        let range = if let Some(operation) = operation {
            program
                .operation_range(operation)
                .ok_or("Operacion NC fuera de rango")?
        } else {
            0..end
        };
        let moves = self.playback.moves.view(range.clone())?;
        let timeline = Arc::new(self.playback.timeline.view(range.clone())?);
        let all_stops = if count < old_count {
            Arc::new(
                all_stops
                    .iter()
                    .copied()
                    .filter(|(position, _)| *position <= end)
                    .collect(),
            )
        } else {
            Arc::clone(all_stops)
        };
        let stops = if operation.is_none() {
            Arc::clone(&all_stops)
        } else {
            Arc::new(local_program_stops(&all_stops, &range))
        };
        self.initial = moves.first().map_or_else(
            || self.playback.source.initial_work_mm(),
            |m| m.motion.from_work_mm,
        );
        self.playback.moves = moves;
        self.playback.timeline = timeline;
        self.playback.stops = stops;
        batch.all_stops = Some(all_stops);
        batch.program = program;
        batch.tools.truncate(count);
        batch.keys.1.truncate(count);
        batch.operation = operation;
        batch.stamp = stamp.clone();
        self.final_identity.input = FinalInput::Batch { stamp, operation };
        Ok(())
    }

    fn stops_bytes(&self) -> usize {
        let stops = &self.playback.stops;
        let mut count = stops.capacity();
        if let Some(all) = self
            .batch
            .as_ref()
            .and_then(|batch| batch.all_stops.as_ref())
            && !Arc::ptr_eq(stops, all)
        {
            count = count.saturating_add(all.capacity());
        }
        count.saturating_mul(std::mem::size_of::<(usize, usize)>())
    }

    fn retained_bytes(&self) -> usize {
        fn vec_bytes<T>(v: &Vec<T>) -> usize {
            v.capacity().saturating_mul(std::mem::size_of::<T>())
        }
        let pb = &self.playback;
        let mut bytes = std::mem::size_of::<Self>()
            .saturating_add(self.text.capacity())
            .saturating_add(
                pb.source
                    .trace()
                    .map_or(0, |trace| vec_bytes(&trace.events)),
            )
            .saturating_add(vec_bytes(&pb.moves.points.data))
            .saturating_add(self.stops_bytes())
            .saturating_add(vec_bytes(&pb.timeline.cumulative_secs.data))
            .saturating_add(16 * 1024); // margen para procedencia y metadatos
        if let Some(batch) = &self.batch {
            bytes = bytes
                .saturating_add(batch.program.retained_bytes())
                .saturating_add(vec_bytes(&batch.keys.1))
                .saturating_add(batch.tools.len().saturating_mul(16 * 1024));
        }
        bytes
    }

    /// Diagnostico de las asignaciones ya existentes. No recorre el NC ni el material.
    fn log_retained_memory(&self, total_bytes: usize, budget_bytes: usize) {
        fn vec_bytes<T>(v: &Vec<T>) -> usize {
            v.capacity().saturating_mul(std::mem::size_of::<T>())
        }
        let pb = &self.playback;
        let text_bytes = self.text.capacity();
        let trace_bytes = pb
            .source
            .trace()
            .map_or(0, |trace| vec_bytes(&trace.events));
        let display_bytes = vec_bytes(&pb.moves.points.data);
        let timeline_bytes = vec_bytes(&pb.timeline.cumulative_secs.data);
        let stops_bytes = self.stops_bytes();
        let (
            program_bytes,
            keys_bytes,
            program_moves,
            program_ops,
            earlier_moves,
            segment_payload_bytes,
        ) = self.batch.as_ref().map_or((0, 0, 0, 0, 0, 0), |batch| {
            let earlier = batch
                .operation
                .and_then(|op| batch.program.operation_range(op))
                .map_or(0, |range| range.start);
            (
                batch.program.retained_bytes(),
                vec_bytes(&batch.keys.1),
                batch.program.segments().len(),
                batch.program.operation_count(),
                earlier,
                batch.program.segments().payload_bytes(),
            )
        });
        let accounted = text_bytes
            .saturating_add(trace_bytes)
            .saturating_add(display_bytes)
            .saturating_add(timeline_bytes)
            .saturating_add(stops_bytes)
            .saturating_add(program_bytes)
            .saturating_add(keys_bytes);
        let other_estimated_bytes = total_bytes.saturating_sub(accounted);
        crate::diagnostics::record(format!(
            "[NC MEM] selection={:?} total_bytes={total_bytes} budget_bytes={budget_bytes} fits={} text_bytes={text_bytes} trace_bytes={trace_bytes} program_bytes={program_bytes} display_bytes={display_bytes} timeline_bytes={timeline_bytes} stops_bytes={stops_bytes} keys_bytes={keys_bytes} other_estimated_bytes={other_estimated_bytes}",
            self.final_identity.selection(),
            total_bytes <= budget_bytes,
        ));
        crate::diagnostics::record(format!(
            "[NC MEM COUNTS] selection={:?} text_len={} text_capacity={} trace_events={} trace_capacity={} display_moves={} display_capacity={} timeline_values={} timeline_capacity={} program_ops={program_ops} program_moves={program_moves} earlier_moves={earlier_moves} segment_payload_bytes={segment_payload_bytes}",
            self.final_identity.selection(),
            self.text.len(),
            self.text.capacity(),
            pb.source.trace().map_or(0, |trace| trace.events.len()),
            pb.source.trace().map_or(0, |trace| trace.events.capacity()),
            pb.moves.len(),
            pb.moves.capacity(),
            pb.timeline.cumulative_secs.len(),
            pb.timeline.cumulative_secs.capacity(),
        ));
    }
}

struct PreparedNcEntry {
    revision: crate::nc_job::Revision,
    prepared: PreparedSimulation,
    bytes: usize,
}

#[derive(Default)]
struct PreparedNcCache {
    entries: VecDeque<PreparedNcEntry>, // LRU: el mas reciente al final
    budget: usize,
    memory_settings: Option<crate::options::MemorySettings>,
}

impl PreparedNcCache {
    fn refresh_budget(&mut self, memory: crate::options::MemorySettings, allocate: bool) {
        // Consultar memoria al reservar otro programa o cambiar la configuracion.
        // Una vista compartida no reserva otro buffer de millones de movimientos.
        if allocate || self.memory_settings != Some(memory) {
            self.memory_settings = Some(memory);
            self.set_budget(memory.budget_bytes().unwrap_or(0) / 4);
        }
    }

    fn bytes(&self) -> usize {
        self.entries
            .iter()
            .fold(0usize, |n, e| n.saturating_add(e.bytes))
    }

    fn set_budget(&mut self, budget: usize) {
        self.budget = budget.min(PREPARED_NC_MAX_BYTES);
        self.trim();
    }

    fn trim(&mut self) {
        while self.entries.len() > PREPARED_NC_MAX_ENTRIES || self.bytes() > self.budget {
            self.entries.pop_front();
        }
    }

    fn retain(&mut self, mut current: impl FnMut(&PreparedNcEntry) -> bool) {
        self.entries.retain(|entry| current(entry));
    }

    /// Los programas acumulados conservan su prefijo comun si cambia el sufijo.
    /// El buffer completo sigue contabilizado mientras alguna vista lo retenga.
    fn prune_current(
        &mut self,
        project: &Project,
        results: &crate::cam_results::CamResults,
        library: &ToolLibrary,
        post: &crate::post_ui::PostUi,
        source_path: Option<&Path>,
    ) {
        self.entries.retain_mut(|entry| {
            if !entry
                .prepared
                .playback
                .identity
                .is_current(project, source_path, 0)
            {
                return false;
            }
            if entry.revision.current(project, results, library, post) {
                return true;
            }
            if !entry.prepared.can_share_batch() {
                return false;
            }
            let Some((revision, index)) = entry
                .revision
                .current_batch_prefix(project, results, library, post)
            else {
                return false;
            };
            if entry.prepared.select_batch_prefix(Some(index)).is_err()
                || !entry
                    .prepared
                    .final_identity
                    .operations_current(project, results, library, post)
            {
                return false;
            }
            entry.revision = revision;
            entry.bytes = entry.prepared.retained_bytes();
            crate::diagnostics::record(format!(
                "[NC PREPARED] prefix=retained index={index} bytes={}",
                entry.bytes
            ));
            true
        });
        self.trim();
    }

    fn get(&mut self, revision: &crate::nc_job::Revision) -> Option<PreparedSimulation> {
        // Preferir una entrada exacta. Las vistas de prefijo no se insertan:
        // una sola entrada contabiliza el programa y sus buffers compartidos.
        let index = self
            .entries
            .iter()
            .position(|e| &e.revision == revision)
            .or_else(|| {
                self.entries.iter().position(|e| {
                    e.prepared.can_share_batch() && e.revision.covers_batch_prefix(revision)
                })
            })?;
        let entry = self.entries.remove(index)?;
        let prepared = entry.prepared.clone(); // Arc: no copiar texto, traza ni movimientos
        self.entries.push_back(entry);
        Some(prepared)
    }

    fn insert(&mut self, revision: crate::nc_job::Revision, prepared: &PreparedSimulation) {
        // Una sola version por seleccion. No desalojar otros resultados por una
        // entrada que por si sola no cabe.
        let selection = prepared.final_identity.selection();
        let bytes = prepared.retained_bytes();
        prepared.log_retained_memory(bytes, self.budget);
        if bytes > self.budget {
            crate::diagnostics::record(format!(
                "[NC PREPARED] cache=skip bytes={bytes} budget={}",
                self.budget
            ));
            return;
        }
        // Un lote que cabe sustituye los prefijos que ya contiene. Si no cabe,
        // el retorno anterior deja intactos los prefijos pequenos existentes.
        self.retain(|entry| {
            entry.prepared.final_identity.selection() != selection
                && !(prepared.can_share_batch()
                    && entry.prepared.can_share_batch()
                    && revision.covers_batch_prefix(&entry.revision))
        });
        self.entries.push_back(PreparedNcEntry {
            revision,
            prepared: prepared.clone(),
            bytes,
        });
        self.trim();
        crate::diagnostics::record(format!(
            "[NC PREPARED] retained={} bytes={} budget={}",
            self.entries.len(),
            self.bytes(),
            self.budget
        ));
    }
}

fn local_program_stops(
    stops: &[(usize, usize)],
    range: &std::ops::Range<usize>,
) -> Vec<(usize, usize)> {
    stops
        .iter()
        .filter_map(|&(position, line)| {
            if position > range.start && position <= range.end {
                Some((position - range.start, line))
            } else {
                None
            }
        })
        .collect()
}

struct PendingPreparation {
    job: crate::nc_job::Job<PreparedSimulation>,
    selection: crate::project::selection::Selection,
    calculate: bool,
}

type VerificationSnapshot = (VerificationReport, Tool, [f64; 3], [f64; 3]);

#[cfg(test)]
mod compact_material_cursor_tests {
    use super::{MotionTimeline, ProgramStops, SharedSlice, material_limited_cursor};

    #[test]
    fn stops_wait_for_material_and_resume_in_order() {
        let stops = [(0, 1), (2, 4), (2, 5), (4, 8)];
        let mut s = ProgramStops::default();
        assert_eq!(s.limit(&stops, 1.0, 0.0), 0.0);
        assert_eq!(s.paused_line.take(), Some(1));
        assert_eq!(s.limit(&stops, 4.0, 1.75), 2.0);
        assert_eq!(s.paused_line, None);
        assert_eq!(s.limit(&stops, 4.0, 2.0), 2.0);
        assert_eq!(s.paused_line.take(), Some(4));
        assert_eq!(s.limit(&stops, 4.0, 2.0), 2.0);
        assert_eq!(s.paused_line.take(), Some(5));
        assert_eq!(s.limit(&stops, 4.0, 4.0), 4.0);
        assert_eq!(s.paused_line.take(), Some(8));
        assert!(!s.pending(&stops));
        s.seek(&stops, 2.5);
        assert_eq!(s.next, 3);
        s.seek(&stops, 0.0);
        assert_eq!(s.next, 0);
    }

    #[test]
    fn material_delay_never_rewinds_tool() {
        let timeline = MotionTimeline {
            cumulative_secs: SharedSlice::new((0..=20).map(|i| i as f64).collect()),
        };
        assert_eq!(
            material_limited_cursor(10.0, 12.0, 0.0, 1.0, &timeline),
            10.0
        );
    }

    #[test]
    fn progress_stays_close_to_confirmed_material() {
        let timeline = MotionTimeline {
            cumulative_secs: SharedSlice::new((0..=20).map(|i| i as f64).collect()),
        };
        assert_eq!(material_limited_cursor(0.0, 4.0, 1.0, 1.0, &timeline), 1.25);
        assert_eq!(
            material_limited_cursor(1.25, 1.4, 1.25, 1.0, &timeline),
            1.4
        );
    }

    #[test]
    fn dense_nc_horizon_respects_speed_and_program_stop() {
        let timeline = MotionTimeline {
            cumulative_secs: SharedSlice::new((0..=10000).map(|i| i as f64 * 0.001).collect()),
        };
        let slow = material_limited_cursor(0.0, 10000.0, 0.0, 1.0, &timeline);
        let fast = material_limited_cursor(0.0, 10000.0, 0.0, 20.0, &timeline);
        assert!((slow - 250.0).abs() < 1e-8);
        assert!((fast - 5000.0).abs() < 1e-8);
        let mut stops = ProgramStops::default();
        assert_eq!(stops.limit(&[(1000, 7)], fast, 0.0), 1000.0);
        assert_eq!(stops.paused_line, None);
        assert_eq!(stops.limit(&[(1000, 7)], fast, 1000.0), 1000.0);
        assert_eq!(stops.paused_line, Some(7));
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum InputPreparation {
    CachedOnly,
    AllowRebuild,
}

pub struct NcPlaybackUi {
    pub open: bool,
    // Visibilidad del panel CAM, no propiedad de una sesion ni de un trabajo.
    simulator_panel_open: bool,
    panel_error: Option<(crate::project::selection::Selection, String)>,
    compact_generated: bool,
    compact_progressive: bool,
    preparation: Option<PendingPreparation>,
    prepared_nc: PreparedNcCache,
    simulation_progress: Option<std::sync::Arc<crate::task_progress::PhaseProgress>>,
    // La apertura siempre inicia en pausa; una seleccion solo recupera cache.
    start_at_input: Option<InputPreparation>,
    batch_keys: Option<(MaterialCacheContext, Vec<MaterialOperationKey>)>,
    batch_program: Option<std::sync::Arc<MaterialProgram>>,
    batch_operation: Option<usize>,
    prefix_cache: std::sync::Arc<std::sync::Mutex<Option<crate::material_ui::NcPrefixState>>>,
    prefix_source: Option<SourceStamp>,
    final_request: Option<FinalIdentity>,
    // Ultimo resultado completo; Arc comparte las alturas publicadas, no otro barrido.
    // Se conserva al cerrar y al reproducir; los demas prefijos siguen acotados.
    retained_final: Option<(FinalIdentity, std::sync::Arc<SparseMaterial>)>,
    // Solo una superficie de entrada visual; no una segunda cache de mecanizado.
    input_preview: Option<(
        std::sync::Arc<BatchSimulationStamp>,
        usize,
        Option<std::sync::Arc<crate::sparse_scene_gpu::Surface>>,
    )>,
    batch_stamp: Option<BatchSimulationStamp>,
    batch_tools: Vec<Tool>,
    /// Se incrementa en cada carga de texto NC; el texto no es editable directamente.
    nc_text_version: u64,
    source_path: Option<PathBuf>,
    last_source_check: Option<Instant>,
    nc_text: Arc<String>,
    source_name: String,
    proposed_start: Option<[f64; 3]>,
    initial_xyz: [f64; 3],
    initial_confirmed: bool,
    playback: Option<Playback>,
    playhead: f64,
    program_stops: ProgramStops,
    playing: bool,
    speed: f64,
    last_update: Option<Instant>,
    material_pending_since: Option<Instant>,
    visible: bool,
    show_cutter: bool,
    scene_renderer:
        std::sync::Arc<egui::mutex::Mutex<Option<Result<crate::nc_scene_gl::Renderer, String>>>>,
    material: MaterialUi,
    deviation: DeviationView,
    source_tool: Option<ToolSignature>,
    verify_tool_id: Option<String>,
    verification: Option<VerificationSnapshot>,
    verify_message: String,
    message: String,
}

impl Default for NcPlaybackUi {
    fn default() -> Self {
        Self {
            open: false,
            simulator_panel_open: false,
            panel_error: None,
            compact_generated: false,
            preparation: None,
            prepared_nc: PreparedNcCache::default(),
            simulation_progress: None,
            start_at_input: None,
            batch_keys: None,
            compact_progressive: false,
            batch_program: None,
            batch_operation: None,
            prefix_cache: std::sync::Arc::new(std::sync::Mutex::new(None)),
            prefix_source: None,
            final_request: None,
            retained_final: None,
            input_preview: None,
            batch_stamp: None,
            batch_tools: Vec::new(),
            nc_text_version: 0,
            source_path: None,
            last_source_check: None,
            nc_text: Arc::new(String::new()),
            source_name: String::new(),
            proposed_start: None,
            initial_xyz: [0.0; 3],
            initial_confirmed: false,
            playback: None,
            playhead: 0.0,
            program_stops: ProgramStops::default(),
            playing: false,
            speed: 1.0,
            last_update: None,
            material_pending_since: None,
            visible: true,
            show_cutter: true,
            scene_renderer: std::sync::Arc::new(egui::mutex::Mutex::new(None)),
            material: MaterialUi::default(),
            deviation: DeviationView::default(),
            source_tool: None,
            verify_tool_id: None,
            verification: None,
            verify_message: String::new(),
            message: String::new(),
        }
    }
}

impl NcPlaybackUi {
    /// (None = visual normal, Some(true) = entrada vigente, Some(false) = provisional).
    /// Una seleccion nunca lanza un barrido, interpreta NC ni espera al trabajador.
    pub(crate) fn operation_input_preview(
        &mut self,
        project: &Project,
        results: &crate::cam_results::CamResults,
        library: &ToolLibrary,
        post: &crate::post_ui::PostUi,
        ctx: &egui::Context,
    ) -> (
        Option<bool>,
        Option<std::sync::Arc<crate::sparse_scene_gpu::Surface>>,
    ) {
        use crate::project::selection::Selection;
        let Selection::Operation(index) = project.selection else {
            self.input_preview = None;
            return (None, None);
        };
        if self.compact_visible(project)
            || !project.stock.as_ref().is_some_and(|s| s.visible)
            || !project
                .operations
                .items
                .get(index)
                .is_some_and(|o| o.active)
        {
            self.input_preview = None;
            return (None, None);
        }
        if !project.operations.items[..index].iter().any(|o| o.active) {
            self.input_preview = None;
            return (Some(true), None);
        }
        let Ok(guard) = self.prefix_cache.try_lock() else {
            self.input_preview = None;
            ctx.request_repaint_after(Duration::from_millis(50));
            return (Some(false), None);
        };
        let Some(state) = guard.as_ref() else {
            self.input_preview = None;
            return (Some(false), None);
        };
        let boundary = if state.context == material_cache_context(project)
            && state.spacing_mm == self.material.spacing_mm()
        {
            state
                .stamp
                .input_boundary(project, results, library, post, index)
        } else {
            None
        };
        let Some(boundary) = boundary else {
            self.input_preview = None;
            return (Some(false), None);
        };
        if state.cache.nearest_prefix(boundary) != Some(boundary) {
            self.input_preview = None;
            return (Some(false), None);
        }
        if self.input_preview.as_ref().is_none_or(|(stamp, at, _)| {
            !std::sync::Arc::ptr_eq(stamp, &state.stamp) || *at != boundary
        }) {
            let surface = state
                .cache
                .restore(boundary)
                .ok()
                .flatten()
                .and_then(|mut field| {
                    let surface = crate::sparse_scene_gpu::Surface::build(project, &field).ok()?;
                    surface.queue_regions(field.take_dirty_regions());
                    Some(std::sync::Arc::new(surface))
                });
            self.input_preview = Some((std::sync::Arc::clone(&state.stamp), boundary, surface));
        }
        let surface = self
            .input_preview
            .as_ref()
            .and_then(|(_, _, surface)| surface.clone());
        (Some(surface.is_some()), surface)
    }

    /// Solo una sesion compacta realmente preparada bloquea Simular.
    /// La ventana tecnica con texto NC cargado puede ser reemplazada.
    pub fn simulation_open(&self) -> bool {
        self.compact_active()
    }

    pub(crate) fn simulator_panel_open(&self) -> bool {
        self.simulator_panel_open
    }

    pub(crate) fn set_simulator_panel_open(&mut self, open: bool) {
        self.simulator_panel_open = open;
        self.panel_error = None;
        if !open {
            self.deviation.clear();
            if self.compact_generated && self.compact_progressive {
                self.close_compact(); // solo descartar la reproduccion temporal
            }
        }
    }

    pub(crate) fn compact_visible(&self, project: &Project) -> bool {
        self.simulator_panel_open
            && self.compact_active()
            && self
                .final_request
                .as_ref()
                .is_some_and(|key| key.selection() == project.selection)
    }

    pub(crate) fn material_calculation_running(&self) -> bool {
        self.preparation.is_some()
            || (self.simulation_open()
                && !self.compact_progressive
                && self.material.processing_progress().is_some())
    }

    /// El trabajo de material no depende del dibujo del panel.
    pub(crate) fn tick_detached(
        &mut self,
        ctx: &egui::Context,
        project: &Project,
        library: &ToolLibrary,
    ) {
        if !self.compact_active() || self.compact_visible(project) {
            return;
        }
        if self.compact_progressive {
            self.close_compact();
        } else {
            self.material
                .tick_compact(ctx, project, library, self.playhead);
            self.remember_final();
            // Una vez publicado, liberar el NC y los recursos de visualizacion
            // si no corresponden al panel. Los prefijos y el Arc sobreviven.
            if self.material.final_sparse_field().is_some() && self.cached_final().is_some() {
                self.close_compact();
            }
        }
    }

    pub(crate) fn detached_progress(
        &self,
        _project: &Project,
    ) -> Option<(&'static str, Option<f32>)> {
        // Explicit material jobs own the shared progress window, even if the simulator closes.
        // Automatic cache restoration remains an internal status-bar task.
        self.preparation
            .as_ref()
            .filter(|pending| !pending.calculate)
            .map(|pending| (pending.job.label(), None))
    }

    pub(crate) fn show_simulation_progress(
        &mut self,
        ctx: &egui::Context,
        project: &Project,
        cam_active: bool,
    ) {
        use crate::project::selection::Selection;
        use crate::task_progress::{PhaseProgress, show_window};
        let (anchor, offset) = if cam_active {
            (egui::Align2::LEFT_TOP, egui::vec2(16.0, 52.0))
        } else {
            (egui::Align2::RIGHT_TOP, egui::vec2(-16.0, 52.0))
        };
        let detail = |selection: Selection| -> String {
            match selection {
                Selection::Operations => "Todas las operaciones".into(),
                Selection::Operation(i) => project
                    .operations
                    .items
                    .get(i)
                    .map_or_else(|| "Operación individual".into(), |op| op.name.clone()),
                _ => "Simulación".into(),
            }
        };
        if let Some(pending) = &self.preparation {
            if pending.calculate {
                let snapshot = pending.job.phases().snapshot();
                let cancelling = pending.job.cancelling();
                if show_window(
                    ctx,
                    "Calculando simulación",
                    "lagucam_simulation_progress",
                    snapshot.elapsed_seconds(),
                    &detail(pending.selection.clone()),
                    cancelling,
                    anchor,
                    offset,
                    |ui| snapshot.show(ui, None, cancelling),
                ) {
                    pending.job.cancel();
                }
            }
            return;
        }
        if !self.material_calculation_running() {
            if let Some(progress) = self.simulation_progress.take() {
                progress.stop();
            }
            return;
        }
        let Some((_, fraction)) = self.material.processing_progress() else {
            return;
        };
        let progress = self.simulation_progress.get_or_insert_with(|| {
            std::sync::Arc::new(PhaseProgress::new(&["Calculando material"]))
        });
        let snapshot = progress.snapshot();
        let selection = self
            .final_request
            .as_ref()
            .map(|key| key.selection())
            .unwrap_or_else(|| project.selection.clone());
        if show_window(
            ctx,
            "Calculando simulación",
            "lagucam_simulation_progress",
            snapshot.elapsed_seconds(),
            &detail(selection),
            false,
            anchor,
            offset,
            |ui| snapshot.show(ui, fraction, false),
        ) {
            self.cancel_material_calculation();
        }
    }

    pub(crate) fn cancel_material_calculation(&mut self) {
        if let Some(pending) = &self.preparation {
            pending.job.cancel();
        } else {
            self.close_compact();
        }
    }

    pub(crate) fn detached_error(&self, project: &Project) -> Option<String> {
        if let Some((selection, error)) = &self.panel_error {
            if !self.simulator_panel_open || *selection != project.selection {
                return Some(format!("ERROR: {error}"));
            }
        }
        if !self.compact_active() || self.compact_visible(project) {
            return None;
        }
        let status = self.material.compact_status();
        status.contains("ERROR").then_some(status)
    }

    /// Metadatos de la cache, sin recorrer movimientos ni hacer barridos.
    pub(crate) fn cached_material_available(
        &self,
        project: &Project,
        results: &crate::cam_results::CamResults,
        library: &ToolLibrary,
        post: &crate::post_ui::PostUi,
    ) -> bool {
        if self
            .panel_error
            .as_ref()
            .is_some_and(|(selection, _)| *selection == project.selection)
        {
            return false;
        }
        // No iniciar preparacion implicita si falta el material exacto de entrada.
        // Para primera operacion, inactivas y conjunto, la entrada es el bruto.
        use crate::project::selection::Selection;
        if let Selection::Operation(index) = project.selection
            && project
                .operations
                .items
                .get(index)
                .is_some_and(|op| op.active)
            && project.operations.items[..index].iter().any(|op| op.active)
        {
            if !self
                .prefix_source
                .as_ref()
                .is_some_and(|source| source.metadata_current(self.source_path.as_deref()))
            {
                return false;
            }
            let Ok(guard) = self.prefix_cache.try_lock() else {
                return false;
            };
            if !guard.as_ref().is_some_and(|state| {
                state.context == material_cache_context(project)
                    && state.spacing_mm == self.material.spacing_mm()
                    && state
                        .stamp
                        .input_boundary(project, results, library, post, index)
                        .is_some_and(|boundary| {
                            state.cache.nearest_prefix(boundary) == Some(boundary)
                        })
            }) {
                return false;
            }
        }
        if self.retained_final.as_ref().is_some_and(|(key, _)| {
            key.selection() == project.selection
                && key.setup_current(
                    project,
                    self.source_path.as_deref(),
                    self.material.spacing_mm(),
                )
                && key.operations_current(project, results, library, post)
        }) {
            return true;
        }
        if !self
            .prefix_source
            .as_ref()
            .is_some_and(|source| source.metadata_current(self.source_path.as_deref()))
        {
            return false;
        }
        let Ok(guard) = self.prefix_cache.try_lock() else {
            return false;
        };
        guard.as_ref().is_some_and(|state| {
            state.context == material_cache_context(project)
                && state.spacing_mm == self.material.spacing_mm()
                && state
                    .stamp
                    .output_boundary(project, results, library, post)
                    .is_some_and(|boundary| state.cache.nearest_prefix(boundary) == Some(boundary))
        })
    }

    pub(crate) fn set_panel_error(&mut self, project: &Project, error: String) {
        self.panel_error = Some((project.selection, error));
    }

    fn simulator_title(project: &Project) -> String {
        use crate::project::selection::Selection;
        match project.selection {
            Selection::Operations => "Todas".into(),
            Selection::Operation(index) => project
                .operations
                .items
                .get(index)
                .map_or_else(|| "Simulador".into(), |op| op.name.clone()),
            _ => "Simulador".into(),
        }
    }

    /// Panel persistente cuando no hay una sesion visual para la seleccion.
    /// Solo devuelve una peticion explicita: seleccionar nunca calcula.
    pub(crate) fn idle_simulator_panel(
        &mut self,
        ctx: &egui::Context,
        viewport: egui::Rect,
        project: &Project,
        busy: bool,
    ) -> Option<crate::project_ui::OperationCommand> {
        use crate::{project::selection::Selection, project_ui::OperationCommand};
        if !self.simulator_panel_open || self.compact_visible(project) {
            return None;
        }
        if self
            .panel_error
            .as_ref()
            .is_some_and(|(selection, _)| *selection != project.selection)
        {
            self.panel_error = None;
        }
        let command = match project.selection {
            Selection::Operations if project.operations.items.iter().any(|op| op.active) => {
                Some(OperationCommand::SimulateAll)
            }
            Selection::Operation(index)
                if project.operations.items.get(index).is_some_and(|op| {
                    matches!(
                        op.kind,
                        crate::project::operations::OperationKind::ParallelTest(_)
                            | crate::project::operations::OperationKind::RoughZ(_)
                            | crate::project::operations::OperationKind::Adaptive(_)
                            | crate::project::operations::OperationKind::Rough3D(_)
                    )
                }) =>
            {
                Some(OperationCommand::Simulate(index))
            }
            _ => None,
        };
        let mut close = false;
        let mut calculate = false;
        let pending = self.material_calculation_running();
        let width = 360.0_f32.min((viewport.width() - 36.0).max(100.0));
        egui::Area::new(egui::Id::unique("lagucam_simulation_controls"))
            .order(egui::Order::Foreground)
            .pivot(egui::Align2::CENTER_BOTTOM)
            .default_pos(egui::pos2(viewport.center().x, viewport.bottom() - 8.0))
            .constrain_to(viewport)
            .movable(true)
            .show(ctx, |ui| {
                egui::Frame::default()
                    .fill(ui.visuals().window_fill())
                    .stroke(ui.visuals().window_stroke())
                    .corner_radius(8)
                    .inner_margin(egui::Margin::symmetric(10, 8))
                    .show(ui, |ui| {
                        ui.set_width(width);
                        ui.horizontal(|ui| {
                            ui.strong(Self::simulator_title(project)).on_hover_cursor(egui::CursorIcon::Grab);
                            ui.with_layout(
                                egui::Layout::right_to_left(egui::Align::Center),
                                |ui| {
                                    close = crate::icons::button(
                                        ui,
                                        crate::icons::CLOSE,
                                        true,
                                        "Cerrar simulador",
                                    )
                                    .clicked();
                                },
                            );
                        });
                        ui.add_enabled_ui(!busy && !pending && command.is_some(), |ui| {
                            ui.horizontal(|ui| {
                                ui.label("Paso XY");
                                if self.material.spacing_selector(ui) {
                                    self.retained_final = None;
                                    self.panel_error = None;
                                    self.input_preview = None;
                                    self.deviation.clear();
                                    ctx.request_repaint();
                                }
                            });
                            if command.is_some() {
                                calculate = ui.button("Calcular material").clicked();
                            }
                        });
                        if !pending && command.is_none() {
                            ui.small("Selecciona una operacion o el nodo Operaciones");
                        } else if !pending {
                            ui.small("Material no calculado o no retenido");
                        }
                        if let Some((_, error)) = &self.panel_error {
                            ui.colored_label(ui.visuals().error_fg_color, error);
                        }
                    });
            });
        if close {
            self.set_simulator_panel_open(false);
            return None;
        }
        if calculate {
            self.panel_error = None;
            command
        } else {
            None
        }
    }

    /// Solo invalida el NC derivado de una trayectoria CAM; conserva archivos externos.
    pub fn invalidate_generated(&mut self) {
        if self.preparation.is_some() || self.source_tool.is_some() || self.batch_stamp.is_some() {
            self.clear();
            self.open = false;
        }
    }

    pub fn clear(&mut self) {
        self.start_at_input = None;
        self.preparation = None;
        if let Some(progress) = self.simulation_progress.take() {
            progress.stop();
        }
        self.batch_keys = None;
        self.final_request = None;
        self.program_stops = ProgramStops::default();
        self.deviation.clear();
        self.material_pending_since = None;
        self.compact_generated = false;
        self.compact_progressive = false;
        self.batch_program = None;
        self.batch_operation = None;
        // Prefix cache is deliberately NOT cleared with the playback session.
        self.batch_stamp = None;
        self.batch_tools.clear();
        self.nc_text_version = self.nc_text_version.wrapping_add(1);
        self.last_source_check = None;
        self.verification = None;
        self.verify_message.clear();
        self.verify_tool_id = None;
        self.source_tool = None;
        self.material.select_source_tool(None);
        self.playback = None;
        self.playing = false;
        self.last_update = None;
        self.playhead = 0.0;
        self.initial_confirmed = false;
        self.proposed_start = None;
        self.nc_text = Arc::new(String::new());
        self.source_name.clear();
        self.message.clear();
    }

    /// Validar antes del visor, independientemente de la pestana activa.
    pub fn sync_session(
        &mut self,
        project: &Project,
        library: &ToolLibrary,
        source_path: Option<&Path>,
    ) {
        if self.source_path.as_deref() != source_path {
            self.prepared_nc.entries.clear();
        } else {
            self.prepared_nc.retain(|entry| {
                entry.prepared.playback.identity.model_session == project.model_session
            });
        }
        self.source_path = source_path.map(Path::to_path_buf);
        if self
            .prefix_source
            .as_ref()
            .is_some_and(|s| !s.metadata_current(source_path))
        {
            self.reset_prefix_source(None);
        }
        if self.retained_final.as_ref().is_some_and(|(key, _)| {
            !key.setup_current(project, source_path, self.material.spacing_mm())
        }) {
            self.retained_final = None;
        }
        if self
            .final_request
            .as_ref()
            .is_some_and(|key| !key.setup_current(project, source_path, self.material.spacing_mm()))
        {
            self.invalidate_derived("Entradas del material final modificadas");
            return;
        }
        self.deviation
            .sync_target(project, source_path, self.material.spacing_mm());
        if self.playback.is_some() && !self.projection_current(project) {
            self.invalidate_derived(
                "STL, transformacion, bruto, origen o NC modificados: vuelve a interpretar",
            );
            return;
        }
        if self.playback.is_some()
            && self
                .last_source_check
                .is_none_or(|time| time.elapsed() >= Duration::from_secs(5))
        {
            self.last_source_check = Some(Instant::now());
            if !self
                .playback
                .as_ref()
                .is_some_and(|pb| pb.identity.source.samples_current())
            {
                self.invalidate_derived(
                    "El archivo STL de origen ha cambiado: vuelve a importarlo y a interpretar NC",
                );
                return;
            }
        }
        self.material.refresh(project, library);
        if self
            .verification
            .as_ref()
            .is_some_and(|(_, tool, min, max)| {
                library.get(&tool.id) != Some(tool)
                    || project
                        .stock
                        .as_ref()
                        .and_then(|stock| stock.max().map(|limit| (stock.min, limit)))
                        != Some((*min, *max))
            })
        {
            self.verification = None;
            self.verify_message =
                "Fresa o bruto modificados: vuelve a verificar el programa NC".into();
        }
    }

    pub(crate) fn sync_batch_session(
        &mut self,
        project: &Project,
        results: &crate::cam_results::CamResults,
        library: &ToolLibrary,
        post: &crate::post_ui::PostUi,
    ) -> bool {
        if self
            .retained_final
            .as_ref()
            .is_some_and(|(key, _)| !key.operations_current(project, results, library, post))
        {
            self.retained_final = None;
        }
        if self
            .final_request
            .as_ref()
            .is_some_and(|key| !key.operations_current(project, results, library, post))
            || self
                .batch_stamp
                .as_ref()
                .is_some_and(|stamp| !stamp.is_current(project, results, library, post))
        {
            self.close_compact();
            return true;
        }
        false
    }

    fn invalidate_derived(&mut self, message: &str) {
        self.retained_final = None;
        self.final_request = None;
        self.reset_prefix_source(None);
        self.deviation.clear();
        if self.batch_stamp.is_some() {
            self.close_compact();
            self.message = message.into();
            return;
        }
        self.material_pending_since = None;
        self.material.clear(); // Cancela los calculos en segundo plano.
        self.verification = None;
        self.verify_message.clear();
        self.playback = None;
        self.playhead = 0.0;
        self.playing = false;
        self.last_update = None;
        self.last_source_check = None;
        self.message = message.into();
    }

    /// Recibe exactamente la salida textual del postprocesador, no el camino CAM.
    /// La posicion sugerida NO se adopta automaticamente: Start podria mover la herramienta.
    pub fn load_generated(
        &mut self,
        text: String,
        first_cam_position: [f64; 3],
        tool_signature: ToolSignature,
    ) {
        self.clear();
        self.material
            .select_source_tool(Some(&tool_signature.tool_id));
        self.verify_tool_id = Some(tool_signature.tool_id.clone());
        self.source_tool = Some(tool_signature);
        self.nc_text = Arc::new(text);
        self.source_name = "Vista previa NC de LaguCAM".into();
        self.proposed_start = Some(first_cam_position);
        self.open = true;
        self.message =
            "Indica y confirma la posicion real de la herramienta ANTES de Start.".into();
    }

    /// Capture only immutable CAM references and lightweight metadata on the UI.
    pub(crate) fn start_preparation(
        &mut self,
        project: &Project,
        results: &crate::cam_results::CamResults,
        library: &ToolLibrary,
        post: &crate::post_ui::PostUi,
        source_path: Option<&Path>,
        index: Option<usize>,
        calculate: bool,
        memory: crate::options::MemorySettings,
    ) -> Result<(), String> {
        use crate::{
            nc_job::{Job, Revision, Scope},
            project::selection::Selection,
        };
        if self.material_calculation_running() {
            return Err("Hay un calculo de material en curso".into());
        }
        if index.is_some_and(|i| project.operations.items.get(i).is_none()) {
            return Err("Operacion inexistente".into());
        }
        let selection = index.map_or(Selection::Operations, Selection::Operation);
        let scope = Scope::Prefix(index);
        let revision = Revision::capture(project, results, library, post, scope);
        // Reusar la preferencia global, sin introducir una opcion nueva.
        // Un fallo al consultar memoria desactiva la retencion, no la simulacion.
        self.prepared_nc.refresh_budget(memory, false);
        self.prepared_nc
            .prune_current(project, results, library, post, source_path);
        if let Some(mut prepared) = self.prepared_nc.get(&revision) {
            let shared = prepared.final_identity.selection() != selection;
            let before = prepared
                .batch
                .as_ref()
                .map_or(0, |batch| batch.program.operation_count());
            let view_valid = !shared || prepared.select_batch_prefix(index).is_ok();
            let prefix = prepared
                .batch
                .as_ref()
                .is_some_and(|batch| batch.program.operation_count() < before);
            // El paso XY solo pertenece al material. El NC interpretado no cambia.
            let valid = view_valid
                && prepared.final_identity.setup_current(
                    project,
                    source_path,
                    prepared.final_identity.spacing_mm,
                )
                && prepared
                    .final_identity
                    .operations_current(project, results, library, post)
                && Self::frame(project).is_ok_and(|frame| frame == prepared.playback.frame)
                && prepared.playback.identity.source.samples_current();
            if valid {
                prepared.final_identity.spacing_mm = self.material.spacing_mm();
                crate::diagnostics::record(if prefix {
                    "[NC PREPARED] cache=hit shared=prefix"
                } else if shared {
                    "[NC PREPARED] cache=hit shared=batch"
                } else {
                    "[NC PREPARED] cache=hit"
                });
                self.panel_error = None;
                return self.publish_preparation(prepared, project, library, calculate);
            }
            self.prepared_nc.retain(|entry| {
                entry.revision != revision
                    && !(entry.prepared.can_share_batch()
                        && entry.revision.covers_batch_prefix(&revision))
            });
        }
        self.prepared_nc.refresh_budget(memory, true);
        crate::diagnostics::record("[NC PREPARED] cache=miss");
        let results = scope.snapshot(project, results);
        let project = project.clone();
        let library = library.clone();
        let post = post.clone();
        let source_path = source_path.map(Path::to_path_buf);
        let spacing_mm = self.material.spacing_mm();
        let labels: &'static [&'static str] = if calculate {
            &[
                "Generando NC",
                "Interpretando NC",
                "Preparando reproducción",
                "Calculando material",
            ]
        } else {
            &[
                "Generando NC",
                "Interpretando NC",
                "Preparando reproducción",
            ]
        };
        let job = Job::start_with_completion(revision, labels, 3, move |work| {
            use crate::cam_combined_nc::NcBatchExportUi;
            let identity = PlaybackSession::capture(&project, source_path.as_deref(), 0);
            let batch = match index {
                None => Some(NcBatchExportUi::simulation_input(
                    &project, &results, &library, &post,
                )?),
                Some(i) if project.operations.items[i].active => {
                    let accumulated = project.operations.items[..i].iter().any(|op| op.active);
                    match NcBatchExportUi::simulation_input_until(
                        &project, &results, &library, &post, i,
                    ) {
                        Ok(input) => Some(input),
                        Err(error) if accumulated => return Err(error),
                        Err(_) => None,
                    }
                }
                Some(_) => None,
            };
            let prepared = if let Some(input) = batch {
                work.advance(1)?;
                let selected = index.map(|i| {
                    project.operations.items[..i]
                        .iter()
                        .filter(|op| op.active)
                        .count()
                });
                Self::prepare_batch(input, &project, selected, identity?, spacing_mm, work)?
            } else {
                let i = index.ok_or("Operacion inexistente")?;
                work.check()?;
                let (text, xyz, signature) =
                    crate::nc_export_ui::NcExportUi::playback_for_operation(
                        i, &project, &results, &post,
                    )?;
                let stamp = IndependentSimulationStamp::capture(&project, &results, &post, i)?;
                work.advance(1)?;
                Self::prepare_independent(
                    text, xyz, signature, &project, &library, stamp, identity?, spacing_mm, work,
                )?
            };
            work.check()?;
            if !prepared.playback.identity.source.samples_current() {
                return Err("El STL cambio durante la preparacion NC".into());
            }
            Ok(prepared)
        })?;
        self.close_compact(); // retained_final and prefix_cache deliberately survive.
        self.panel_error = None;
        self.preparation = Some(PendingPreparation {
            job,
            selection,
            calculate,
        });
        Ok(())
    }

    pub(crate) fn poll_preparation(
        &mut self,
        ctx: &egui::Context,
        project: &Project,
        results: &crate::cam_results::CamResults,
        library: &ToolLibrary,
        post: &crate::post_ui::PostUi,
    ) {
        let Some(pending) = self.preparation.as_ref() else {
            return;
        };
        let current = pending
            .job
            .revision
            .current(project, results, library, post);
        if !current {
            pending.job.cancel();
        }
        let Some(result) = pending.job.poll(ctx) else {
            return;
        };
        let pending = self.preparation.take().expect("Preparacion NC pendiente");
        let progress = pending.job.phases();
        // Check again before touching any published session or prefix cache.
        let result = if !current {
            Err("Entradas NC modificadas durante la preparacion".into())
        } else {
            result.and_then(|prepared| {
                if !prepared.final_identity.setup_current(
                    project,
                    self.source_path.as_deref(),
                    self.material.spacing_mm(),
                ) || !prepared
                    .final_identity
                    .operations_current(project, results, library, post)
                    || !prepared.playback.identity.is_current(
                        project,
                        self.source_path.as_deref(),
                        0,
                    )
                    || !Self::frame(project).is_ok_and(|frame| frame == prepared.playback.frame)
                {
                    return Err("Preparacion NC obsoleta; resultado descartado".into());
                }
                // Retener solo una preparacion completa y vigente. Incluso si el
                // usuario cambio de seleccion, los datos CPU siguen siendo validos.
                self.prepared_nc
                    .insert(pending.job.revision.clone(), &prepared);
                // Implicit cache restoration follows the visible selection; explicit
                // material calculations can finish even with the panel closed.
                if !pending.calculate
                    && (!self.simulator_panel_open || project.selection != pending.selection)
                {
                    return Ok(());
                }
                self.publish_preparation(prepared, project, library, pending.calculate)
            })
        };
        if let Err(error) = result {
            progress.stop();
            self.panel_error = Some((pending.selection, error));
        } else if pending.calculate && self.material_calculation_running() {
            self.simulation_progress = Some(progress);
        } else {
            // Cache hit or implicit lookup: do not claim a material sweep occurred.
            progress.stop();
        }
        ctx.request_repaint();
    }

    fn prepare_independent(
        text: String,
        initial: [f64; 3],
        signature: ToolSignature,
        project: &Project,
        library: &ToolLibrary,
        stamp: IndependentSimulationStamp,
        identity: PlaybackSession,
        spacing_mm: f64,
        work: &crate::nc_job::Work,
    ) -> Result<PreparedSimulation, String> {
        if stamp.signature != signature {
            return Err("Procedencia NC individual incompatible".into());
        }
        let tool = library
            .get(&signature.tool_id)
            .ok_or("Fresa de simulacion no disponible")?
            .clone();
        if !initial.iter().all(|v| v.is_finite()) {
            return Err("La posicion inicial CAM contiene valores invalidos".into());
        }
        let interpretation_span =
            crate::diagnostics::Span::event("Worker interpretar NC individual");
        let frame = Self::frame(project)?;
        let trace = interpret_program(&text, Self::initial_at(initial))
            .map_err(|error| format!("No se pudo interpretar el NC generado: {error}"))?;
        drop(interpretation_span);
        work.advance(2)?;
        let _span = crate::diagnostics::Span::event("Worker preparar reproducción NC individual");
        let moves = motion_list(&trace)?;
        let timeline = MotionTimeline::from_motions(&moves)?;
        let stops = program_stops(&trace);
        let final_identity = FinalIdentity {
            source: identity.source.clone(),
            context: material_cache_context(project),
            spacing_mm,
            input: FinalInput::Independent {
                stamp,
                nc_hash: Sha256::digest(text.as_bytes()).into(),
                initial,
                tool,
            },
        };
        Ok(PreparedSimulation {
            playback: Playback {
                stops: Arc::new(stops),
                source: PlaybackSource::Full(Arc::new(trace)),
                moves,
                timeline: Arc::new(timeline),
                frame,
                identity,
            },
            text: Arc::new(text),
            initial,
            final_identity,
            batch: None,
            signature: Some(signature),
        })
    }

    fn prepare_batch(
        input: BatchSimulationInput,
        project: &Project,
        selected: Option<usize>,
        identity: PlaybackSession,
        spacing_mm: f64,
        work: &crate::nc_job::Work,
    ) -> Result<PreparedSimulation, String> {
        use crate::project::selection::Selection;
        let BatchSimulationInput {
            batch,
            cutters,
            tools,
            stamp,
        } = input;
        let frame = Self::frame(project)?;
        let model = project.model.as_ref().ok_or("No hay modelo STL")?;
        let stock = project.stock.as_ref().ok_or("Define un bruto")?;
        let interpretation_span = crate::diagnostics::Span::event(
            "Worker interpretar NC conjunto y convertir coordenadas",
        );
        let (trace, program) =
            material_program_from_generated_batch(&batch, &cutters, |work_xyz| {
                project
                    .origin
                    .work_to_model(stock, &model.bounds, work_xyz)
                    .map_err(|error| format!("Transformacion NC -> modelo: {error}"))
            })?;
        let required_start = batch.nc().required_first_move_position_work_mm;
        drop(batch);
        drop(interpretation_span);
        work.advance(2)?;
        let _span = crate::diagnostics::Span::event("Worker preparar reproduccion NC");
        let index = match stamp.selection() {
            Selection::Operations => None,
            Selection::Operation(index) => Some(index),
            _ => return Err("Seleccion de lote NC invalida".into()),
        };
        // Retener una sola reproduccion por lote logico. Cualquier operacion
        // anterior puede tomar una vista sin volver a generar su prefijo.
        let moves = motion_list(&trace)?;
        if moves.len() != program.segments().len() || tools.len() != program.intervals().len() {
            return Err("Reproduccion NC y procedencia CAM no coinciden".into());
        }
        let stops = Arc::new(program_stops(&trace));
        let all_stops = Some(Arc::clone(&stops));
        let source = PlaybackSource::batch(trace);
        let timeline = MotionTimeline::from_motions(&moves)?;
        work.check()?;
        let keys = material_cache_keys(project, &program, work)?;
        let initial = moves
            .first()
            .map_or(required_start, |m| m.motion.from_work_mm);
        let final_identity = FinalIdentity {
            source: identity.source.clone(),
            context: keys.0,
            spacing_mm,
            input: FinalInput::Batch {
                stamp: stamp.clone(),
                operation: selected,
            },
        };
        let mut prepared = PreparedSimulation {
            playback: Playback {
                stops,
                source,
                moves,
                timeline: Arc::new(timeline),
                frame,
                identity,
            },
            text: Arc::new(String::new()),
            initial,
            final_identity,
            signature: None,
            batch: Some(PreparedBatch {
                all_stops,
                program: Arc::new(program),
                operation: selected,
                stamp,
                tools,
                keys,
            }),
        };
        prepared.select_batch_prefix(index)?;
        Ok(prepared)
    }

    fn publish_preparation(
        &mut self,
        prepared: PreparedSimulation,
        project: &Project,
        library: &ToolLibrary,
        calculate: bool,
    ) -> Result<(), String> {
        let _span = crate::diagnostics::Span::event("UI publicar preparacion NC");
        let PreparedSimulation {
            mut playback,
            text,
            initial,
            final_identity,
            batch,
            signature,
        } = prepared;
        self.clear();
        self.open = false;
        playback.identity.nc_text_version = self.nc_text_version;
        self.reset_prefix_source(Some(final_identity.source.clone()));
        self.final_request = Some(final_identity);
        self.initial_xyz = initial;
        self.initial_confirmed = true;
        self.nc_text = text;
        self.playback = Some(playback);
        self.compact_generated = true;
        self.last_source_check = Some(Instant::now());
        if let Some(batch) = batch {
            self.source_name = if batch.operation.is_some() {
                "NC de operacion sobre material acumulado"
            } else {
                "NC conjunto de LaguCAM"
            }
            .into();
            self.batch_program = Some(batch.program);
            self.batch_operation = batch.operation;
            self.batch_stamp = Some(batch.stamp);
            self.batch_tools = batch.tools;
            self.batch_keys = Some(batch.keys);
            self.visible = false;
        } else if let Some(signature) = signature {
            self.material.select_source_tool(Some(&signature.tool_id));
            self.verify_tool_id = Some(signature.tool_id.clone());
            self.source_tool = Some(signature);
            self.source_name = "Vista previa NC de LaguCAM".into();
            self.proposed_start = Some(initial);
            self.visible = true;
            self.message =
                "Simulacion geometrica: posicion inicial teorica CAM; no verifica la maquina"
                    .into();
        }
        if let Err(error) = self.prepare_final_mode(project, library, calculate) {
            self.close_compact();
            return Err(error);
        }
        self.start_at_input = Some(if calculate {
            InputPreparation::AllowRebuild
        } else {
            InputPreparation::CachedOnly
        });
        self.open = true;
        Ok(())
    }

    fn reset_prefix_source(&mut self, source: Option<SourceStamp>) {
        if self.prefix_source != source {
            // No esperar a un trabajador cancelado: el anterior Arc queda aislado.
            self.prefix_cache = std::sync::Arc::new(std::sync::Mutex::new(None));
            self.input_preview = None;
            self.prefix_source = source;
        }
    }

    fn cached_final(&self) -> Option<std::sync::Arc<SparseMaterial>> {
        self.retained_final.as_ref().and_then(|(key, field)| {
            (self.final_request.as_ref() == Some(key)).then(|| field.clone())
        })
    }

    fn remember_final(&mut self) {
        if !self.compact_progressive && self.material.final_sparse_field().is_some() {
            if let Some(progress) = self.simulation_progress.take() {
                if let Some(index) = progress.snapshot().active_index() {
                    progress.advance(index + 1);
                }
                progress.snapshot().log("SIM", "complete");
            }
        }
        if !self.compact_progressive
            && let (Some(key), Some(field)) =
                (&self.final_request, self.material.final_sparse_field())
            && self
                .retained_final
                .as_ref()
                .is_none_or(|(old, cached)| old != key || !std::sync::Arc::ptr_eq(cached, &field))
        {
            self.retained_final = Some((key.clone(), field));
        }
    }

    /// Calcular solo si no existe el estado final vigente. Volver de Play
    /// usa directamente el Arc retenido; el visor repone sus regiones.
    fn prepare_final(&mut self, project: &Project, library: &ToolLibrary) -> Result<(), String> {
        self.prepare_final_mode(project, library, true)
    }

    /// El mismo camino para Inicio, Play y el arranque automatico tras calcular.
    /// No modifica el Arc final retenido ni regenera el programa NC.
    fn prepare_progressive(
        &mut self,
        project: &Project,
        library: &ToolLibrary,
        cache_only: bool,
    ) -> Result<(), String> {
        if let (Some(program), Some(operation)) = (&self.batch_program, self.batch_operation) {
            let (context, keys) = self
                .batch_keys
                .as_ref()
                .expect("Claves NC de sesion local")
                .clone();
            self.material.prepare_local(
                project,
                program.clone(),
                operation,
                self.prefix_cache.clone(),
                self.batch_stamp
                    .clone()
                    .expect("Procedencia NC de sesion local"),
                context,
                keys,
                false,
                cache_only,
            )
        } else if let Some(program) = &self.batch_program {
            self.material
                .prepare_batch_progressive(project, program.clone())
        } else {
            match self.playback.as_ref() {
                Some(pb) => self.material.prepare_progressive_compact(
                    project,
                    library,
                    pb.source.trace().ok_or("No hay traza NC individual")?,
                ),
                None => Err("No hay programa NC interpretado".into()),
            }
        }
    }

    fn take_start_at_input(&mut self, final_ready: bool) -> Option<InputPreparation> {
        if final_ready {
            self.start_at_input.take()
        } else {
            None
        }
    }

    fn prepare_final_mode(
        &mut self,
        project: &Project,
        library: &ToolLibrary,
        calculate: bool,
    ) -> Result<(), String> {
        if calculate {
            self.panel_error = None;
        }
        self.compact_progressive = false;
        self.playing = false;
        self.show_cutter = false;
        self.last_update = None;
        self.playhead = self
            .playback
            .as_ref()
            .map_or(0.0, |pb| pb.moves.len() as f64);
        if let Some(field) = self.cached_final() {
            eprintln!("[HF FINAL] cache=hit");
            crate::diagnostics::record("[HF FINAL] cache=hit");
            return self.material.restore_compact_final(project, library, field);
        }
        if let Some(program) = &self.batch_program {
            let (context, keys) = self
                .batch_keys
                .as_ref()
                .ok_or("Claves NC no preparadas")?
                .clone();
            let operation = self
                .batch_operation
                .unwrap_or(program.operation_count() - 1);
            // Confirmar las claves del NC interpretado, no solo el indice del arbol.
            let restored = {
                if let Ok(guard) = self.prefix_cache.try_lock() {
                    if let (Some(state), Some(stamp)) = (guard.as_ref(), self.batch_stamp.as_ref())
                    {
                        if state.stamp.covers_prefix(stamp) && state.context == context {
                            state.cache.restore_matching_nc_output(
                                context,
                                &keys,
                                self.material.spacing_mm(),
                                operation + 1,
                            )?
                        } else {
                            None
                        }
                    } else {
                        None
                    }
                } else {
                    None
                }
            };
            if let Some(field) = restored {
                eprintln!("[HF FINAL] prefix=hit");
                crate::diagnostics::record("[HF FINAL] prefix=hit");
                return self.material.restore_compact_final(
                    project,
                    library,
                    std::sync::Arc::new(field),
                );
            }
            if !calculate {
                return Err("Material vigente no retenido; pulsa Calcular material".into());
            }
            self.material.prepare_local(
                project,
                program.clone(),
                operation,
                self.prefix_cache.clone(),
                self.batch_stamp.clone().ok_or("Procedencia NC ausente")?,
                context,
                keys,
                true,
                false,
            )
        } else {
            if !calculate {
                return Err("Material vigente no retenido; pulsa Calcular material".into());
            }
            let pb = self
                .playback
                .as_ref()
                .ok_or("No hay programa NC interpretado")?;
            self.material.prepare_compact(
                project,
                library,
                pb.source.trace().ok_or("No hay traza NC individual")?,
            )
        }
    }

    pub fn compact_active(&self) -> bool {
        self.compact_generated && self.open && self.playback.is_some()
    }

    pub fn processing_progress(&self) -> Option<(&'static str, Option<f32>)> {
        if !self.compact_active() {
            return None;
        }
        self.material
            .processing_progress()
            .or_else(|| {
                self.deviation
                    .processing()
                    .then_some(("Calculando desviaciones", None))
            })
            .or_else(|| {
                (self.compact_progressive
                    && !self.playing
                    && self.material.cursor_update_pending(self.playhead)
                    && self
                        .material_pending_since
                        .is_some_and(|since| since.elapsed() >= Duration::from_millis(150)))
                .then_some(("Actualizando simulacion", None))
            })
    }

    pub fn close_compact(&mut self) {
        self.clear();
        self.open = false;
    }

    /// Controles de reproduccion superpuestos al visor, sin ventana de NC.
    /// Devuelve true cuando el usuario solicita cerrar la simulacion.
    /// Simulacion CAM orientativa: resultado final al abrir, reproduccion bajo demanda.
    /// La reproduccion NC tecnica se gestiona por separado.
    /// Un solo Heightfield 2.5D: resultado final o reproduccion progresiva.
    /// El visor tecnico NC, los modelos y las trayectorias quedan intactos.
    pub fn compact_controls(
        &mut self,
        ctx: &egui::Context,
        viewport: egui::Rect,
        project: &Project,
        library: &ToolLibrary,
    ) -> bool {
        if !self.compact_visible(project) {
            return false;
        }

        let total = self.playback.as_ref().map_or(0, |pb| pb.moves.len());
        if self.compact_progressive {
            if let Some(state) = self.material.compact_clock_state() {
                self.playhead = state.playhead;
                self.playing = state.playing;
                self.speed = state.speed;
                self.program_stops = state.program_stops;
            }
            if self.playing {
                ctx.request_repaint_after(Duration::from_millis(16));
            }
            self.last_update = None;
        } else {
            self.playing = false;
            self.last_update = None;
            self.playhead = total as f64;
        }
        self.material
            .tick_compact(ctx, project, library, self.playhead);
        self.remember_final();
        // La salida final ya esta retenida. Preparar la entrada con el mismo
        // camino que Inicio, sin iniciar Play ni barrer de nuevo la operacion.
        let final_ready =
            self.material.final_sparse_field().is_some() && self.cached_final().is_some();
        if let Some(mode) = self.take_start_at_input(final_ready) {
            self.playing = false;
            self.last_update = None;
            self.material_pending_since = None;
            self.deviation.clear();
            match self.prepare_progressive(project, library, mode == InputPreparation::CachedOnly) {
                Ok(()) => {
                    self.compact_progressive = true;
                    self.show_cutter = true;
                    self.playhead = 0.0;
                    if let Some(pb) = &self.playback {
                        self.program_stops.seek(&pb.stops, 0.0);
                    }
                }
                Err(error) => {
                    // Si no se puede preparar la entrada, conservar el resultado
                    // exacto y el cursor al final, en lugar de simular un inicio.
                    let restore = self.prepare_final_mode(project, library, false);
                    self.message = match restore {
                        Ok(()) => format!("No se pudo cambiar la simulacion: {error}"),
                        Err(restore_error) => {
                            format!("No se pudo cambiar la simulacion: {error}; {restore_error}")
                        }
                    };
                }
            }
            ctx.request_repaint();
        }
        // Play completo vuelve al resultado exacto del barrido final, sin
        // sustituirlo por el estado temporal ni repetir su calculo.
        if self.compact_progressive
            && self.material.progressive_ready()
            && self.playhead >= total as f64
            && self.material.visual_cursor(self.playhead) >= total as f64
            && self.program_stops.paused_line.is_none()
            && self
                .playback
                .as_ref()
                .is_some_and(|pb| !self.program_stops.pending(&pb.stops))
            && self.cached_final().is_some()
        {
            self.deviation.clear();
            if let Err(error) = self.prepare_final(project, library) {
                self.message = format!("No se pudo cambiar la simulacion: {error}");
            }
            ctx.request_repaint();
        }
        let final_ready = self.cached_final().is_some();
        let preparing = self.material.processing_progress().is_some();
        let before_playing = self.playing;
        let before_speed = self.speed;
        let mut start_playback = false;

        let mut close = false;
        let mut selected_progressive = self.compact_progressive;
        let mut spacing_changed = false;
        let mut seek_target: Option<f64> = None;
        let panel_width = 360.0_f32.min((viewport.width() - 36.0).max(100.0));

        egui::Area::new(egui::Id::unique("lagucam_simulation_controls"))
            .order(egui::Order::Foreground)
            .pivot(egui::Align2::CENTER_BOTTOM)
            .default_pos(egui::pos2(viewport.center().x, viewport.bottom() - 8.0))
            .constrain_to(viewport)
            .movable(true)
            .show(ctx, |ui| {
                egui::Frame::default()
                    .fill(ui.visuals().window_fill())
                    .stroke(ui.visuals().window_stroke())
                    .corner_radius(8)
                    .inner_margin(egui::Margin::symmetric(10, 8))
                    .show(ui, |ui| {
                        ui.set_width(panel_width);
                        ui.horizontal(|ui| {
                            ui.strong(Self::simulator_title(project)).on_hover_cursor(egui::CursorIcon::Grab);
                            ui.with_layout(
                                egui::Layout::right_to_left(egui::Align::Center),
                                |ui| {
                                    if crate::icons::button(
                                        ui,
                                        crate::icons::CLOSE,
                                        true,
                                        "Cerrar simulacion",
                                    )
                                    .clicked()
                                    {
                                        close = true;
                                    }
                                    // Preparacion progresiva: mismo espacio con o sin trabajo.
                                    if preparing && self.compact_progressive {
                                        ui.add(egui::Spinner::new().size(16.0));
                                    } else {
                                        let _ = ui.allocate_space(egui::vec2(16.0, 16.0));
                                    }
                                },
                            );
                        });
                        // Una sola indicacion de progreso, en el panel que posee la tarea.
                        if !self.material_calculation_running()
                            && !(preparing && self.compact_progressive)
                            && let Some((label, fraction)) = self.processing_progress()
                        {
                            ui.horizontal(|ui| {
                                if fraction.is_none() {
                                    ui.spinner();
                                }
                                ui.label(label);
                            });
                            if let Some(fraction) = fraction {
                                ui.add(
                                    egui::ProgressBar::new(fraction)
                                        .desired_width(ui.available_width())
                                        .show_percentage(),
                                );
                            }

                            ctx.request_repaint_after(Duration::from_millis(80));
                        }
                        ui.add_enabled_ui(!preparing, |ui| {
                            ui.horizontal(|ui| {
                                ui.label("Paso XY");
                                spacing_changed = self.material.spacing_selector(ui);
                            });
                        });
                        let ready = self.material.progressive_ready();
                        ui.add_enabled_ui(!preparing && final_ready, |ui| {
                            ui.horizontal(|ui| {
                                let reset_help = if self.batch_operation.is_some() {
                                    "Volver al material de entrada de la operacion y pausar"
                                } else {
                                    "Volver al bruto inicial y pausar"
                                };
                                if crate::icons::button(
                                    ui,
                                    crate::icons::START,
                                    final_ready,
                                    reset_help,
                                )
                                .clicked()
                                {
                                    selected_progressive = true;
                                    seek_target = Some(0.0);
                                }
                                let pending = self
                                    .playback
                                    .as_ref()
                                    .is_some_and(|pb| self.program_stops.pending(&pb.stops));
                                let can_play = final_ready
                                    && total > 0
                                    && (!self.compact_progressive
                                        || self.playing
                                        || (ready
                                            && self.material.visual_cursor(self.playhead)
                                                == self.playhead
                                            && (self.playhead < total as f64 || pending)));
                                if crate::icons::button(
                                    ui,
                                    if self.playing {
                                        crate::icons::PAUSE
                                    } else {
                                        crate::icons::PLAY
                                    },
                                    can_play,
                                    if self.playing { "Pausar" } else { "Reproducir" },
                                )
                                .clicked()
                                {
                                    if self.compact_progressive {
                                        self.playing = !self.playing;
                                        if self.playing {
                                            self.program_stops.paused_line = None;
                                        }
                                    } else {
                                        selected_progressive = true;
                                        seek_target = Some(0.0);
                                        start_playback = true;
                                    }
                                    self.last_update = None;
                                    ctx.request_repaint();
                                }
                                if crate::icons::button(
                                    ui,
                                    crate::icons::END,
                                    self.compact_progressive && final_ready,
                                    "Mostrar resultado final guardado",
                                )
                                .clicked()
                                {
                                    selected_progressive = false;
                                    seek_target = Some(total as f64);
                                }
                                let speed_width = (ui.available_width() - 64.0).max(20.0);
                                ui.spacing_mut().slider_width = speed_width;
                                ui.add(
                                    egui::Slider::new(&mut self.speed, 0.1..=20.0)
                                        .logarithmic(true)
                                        .suffix("×"),
                                )
                                .on_hover_text("Velocidad de reproduccion");
                            });
                            let mut requested = self.playhead;
                            let progress_width = ui.available_width();
                            ui.spacing_mut().slider_width = progress_width;
                            if ui
                                .add_enabled(
                                    total > 0
                                        && final_ready
                                        && (!self.compact_progressive || ready),
                                    egui::Slider::new(&mut requested, 0.0..=total as f64)
                                        .show_value(false),
                                )
                                .on_hover_text("Avanzar o retroceder en la simulacion")
                                .changed()
                            {
                                selected_progressive = requested < total as f64;
                                seek_target = Some(requested);
                            }
                        }); // controles de reproduccion
                        if self.compact_progressive {
                            if let Some(line) = self.program_stops.paused_line {
                                ui.small(format!("Pausa programada (M0) · linea {line}"));
                            }
                        }
                        if !self.compact_progressive && !spacing_changed {
                            let field = self.material.final_sparse_field();
                            if field.is_none() {
                                let mut unavailable = false;
                                ui.add_enabled(
                                    false,
                                    egui::Checkbox::new(&mut unavailable, "Mapa de desviaciones"),
                                );
                            }
                            self.deviation.show(
                                ui,
                                field,
                                project,
                                self.playback.as_ref().map(|pb| &pb.identity.source),
                                self.material.spacing_mm(),
                            );
                        }
                        let status = self.material.compact_status();
                        if status.contains("ERROR") || status.contains("Fresa o bruto modificado") {
                            ui.colored_label(ui.visuals().error_fg_color, status);
                        }
                        if self
                            .message
                            .starts_with("No se pudo cambiar la simulacion:")
                        {
                            ui.colored_label(ui.visuals().error_fg_color, &self.message);
                        }
                    });
            });

        // El cambio de modalidad reemplaza solo el material de la sesion.
        // No se reinterpreta el NC ni se regeneran operaciones CAM.

        if close {
            self.material.update_compact_clock(Some(false), None, None);
            return true;
        }
        if spacing_changed {
            // Una nueva resolucion exige un resultado final nuevo, no un
            // estado parcial de reproduccion con la rejilla anterior.
            if let Some(key) = self.final_request.as_mut() {
                key.spacing_mm = self.material.spacing_mm();
            }
            self.retained_final = None;
            selected_progressive = false;
            start_playback = false;
            seek_target = Some(total as f64);
        }
        if let Some(target) = seek_target {
            self.playing = false;
            self.last_update = None;
            self.playhead = target.clamp(0.0, total as f64);
            if let Some(pb) = &self.playback {
                self.program_stops.seek(&pb.stops, self.playhead);
            }
            ctx.request_repaint();
        }
        // Reutilizar el trabajador para los seeks, excepto si hay que prepararlo.
        if spacing_changed
            || selected_progressive != self.compact_progressive
            || (selected_progressive && seek_target.is_some() && !self.material.progressive_ready())
        {
            self.playing = false;
            self.last_update = None;
            self.show_cutter = selected_progressive;
            self.deviation.clear();
            let result = if !selected_progressive {
                self.prepare_final(project, library)
            } else {
                self.prepare_progressive(project, library, false)
            };
            self.compact_progressive = selected_progressive;
            if let Err(error) = result {
                self.message = format!("No se pudo cambiar la simulacion: {error}");
            } else {
                // Cambiar el paso XY es un calculo nuevo; pulsar Fin no lo es.
                if spacing_changed {
                    self.start_at_input = Some(InputPreparation::AllowRebuild);
                }
                self.playing = start_playback;
                if self
                    .message
                    .starts_with("No se pudo cambiar la simulacion:")
                {
                    self.message.clear();
                }
            }
            ctx.request_repaint();
        }
        // Install once per prepared material runtime. Afterwards only commands
        // from the controls may modify its independent clock.
        if self.compact_progressive && self.material.progressive_ready() {
            if self.material.compact_clock_state().is_none() {
                let pb = self.playback.as_ref().expect("Sesion compacta");
                self.material
                    .install_compact_clock(CompactPlaybackClock::new(
                        Arc::clone(&pb.timeline),
                        Arc::clone(&pb.stops),
                        ClockState {
                            playhead: self.playhead,
                            program_stops: self.program_stops.clone(),
                            playing: self.playing,
                            speed: self.speed,
                        },
                    ));
            } else {
                let seek = seek_target.map(|_| self.playhead);
                let playing =
                    (before_playing != self.playing || seek.is_some()).then_some(self.playing);
                let speed = (before_speed != self.speed).then_some(self.speed);
                self.material.update_compact_clock(playing, speed, seek);
            }
        }
        // El indicador sigue el material confirmado, no el movimiento del slider.
        // Durante Play el pequeno desfase es normal y no debe generar parpadeos.
        if self.compact_progressive
            && !self.playing
            && self.material.cursor_update_pending(self.playhead)
        {
            self.material_pending_since.get_or_insert_with(Instant::now);
            ctx.request_repaint_after(Duration::from_millis(24));
        } else {
            self.material_pending_since = None;
        }
        close
    }

    fn load_file(&mut self) -> Result<(), String> {
        let Some(path) = rfd::FileDialog::new()
            .add_filter("Programa CNC", &["nc", "gcode", "tap", "txt"])
            .pick_file()
        else {
            return Ok(());
        };
        let text = validate_source_file(&path)?;
        self.clear();
        self.source_name = path.file_name().map_or_else(
            || "Archivo NC".into(),
            |name| name.to_string_lossy().into_owned(),
        );
        self.nc_text = Arc::new(text);
        self.open = true;
        self.message =
            "Archivo cargado. Introduce la posicion inicial conocida y pulsa Interpretar NC."
                .into();
        Ok(())
    }

    fn initial_state(&self) -> NcInitialState {
        Self::initial_at(self.initial_xyz)
    }

    #[cfg(all(test, windows))]
    pub(crate) fn assert_material_removed(
        text: &str,
        initial: [f64; 3],
        project: &Project,
        tool: &Tool,
    ) {
        use cam_libre_visor::{
            material_sim::{StockBox, segments_from_trace},
            sparse_material::SparseConfig,
        };
        use std::sync::atomic::{AtomicBool, AtomicUsize};

        let trace = interpret_program(text, Self::initial_at(initial)).unwrap();
        let stock = project.stock.as_ref().unwrap();
        let bounds = &project.model.as_ref().unwrap().bounds;
        let segments = segments_from_trace(&trace, |xyz| {
            project
                .origin
                .work_to_model(stock, bounds, xyz)
                .map_err(str::to_owned)
        })
        .unwrap();
        let top = stock.max().unwrap()[2];
        assert!(
            segments
                .iter()
                .any(|s| { !s.rapid && s.spindle_on && s.to_model_mm[2] < top })
        );
        let mut field = SparseMaterial::new(SparseConfig {
            stock: StockBox {
                min_mm: stock.min,
                size_mm: stock.size,
            },
            cutter: crate::material_ui::supported_spec(tool).unwrap(),
            spacing_mm: 0.25,
            checkpoint_every: 25,
            max_checkpoints: 4,
            height_budget_mib: 16,
        })
        .unwrap();
        let [nx, ny] = field.cells();
        field
            .calculate_final(&segments, &AtomicBool::new(false), &AtomicUsize::new(0))
            .unwrap();
        assert_eq!(field.stats().cursor, segments.len() as f64);
        assert!((0..ny).any(|y| (0..nx).any(|x| field.height_at(x, y).unwrap() < top)));
    }

    fn initial_at(position_work_mm: [f64; 3]) -> NcInitialState {
        NcInitialState {
            position_work_mm,
            units: NcUnits::Millimeters,
            distance_mode: NcDistanceMode::Absolute,
            feed_mm_min: None,
            spindle_rpm: None,
            spindle_mode: NcSpindleMode::Stopped,
            tool_number: None,
        }
    }

    fn frame(project: &Project) -> Result<WorkFrame, String> {
        let model = project
            .model
            .as_ref()
            .ok_or("Abre un modelo STL para proyectar el NC en 3D")?;
        let stock = project
            .stock
            .as_ref()
            .ok_or("Define un bruto para proyectar el NC")?;
        WorkFrame::new(&project.origin, stock, &model.bounds)
            .map_err(|e| format!("Origen de trabajo no admitido: {e}"))
    }

    fn interpret(&mut self, project: &Project) -> Result<(), String> {
        let _span = crate::diagnostics::Span::event("UI interpretar NC individual");
        self.verification = None;
        self.verify_message.clear();
        self.material.clear();
        if self.nc_text.is_empty() {
            return Err("Selecciona un archivo NC o abrelo desde Postprocesar NC".into());
        }
        if !self.initial_confirmed {
            return Err("Debes confirmar expresamente la posicion inicial ANTES de Start".into());
        }
        let frame = Self::frame(project)?;
        let trace =
            interpret_program(&self.nc_text, self.initial_state()).map_err(|e| e.to_string())?;
        let moves = motion_list(&trace)?;
        let timeline = MotionTimeline::from_motions(&moves)?;
        let identity =
            PlaybackSession::capture(project, self.source_path.as_deref(), self.nc_text_version)?;
        self.program_stops = ProgramStops::default();
        self.playback = Some(Playback {
            stops: Arc::new(program_stops(&trace)),
            source: PlaybackSource::Full(Arc::new(trace)),
            moves,
            timeline: Arc::new(timeline),
            frame,
            identity,
        });
        self.last_source_check = Some(Instant::now());
        self.playing = false;
        self.last_update = None;
        self.playhead = 0.0;
        Ok(())
    }

    fn projection_current(&self, project: &Project) -> bool {
        let Some(playback) = &self.playback else {
            return false;
        };
        playback
            .identity
            .is_current(project, self.source_path.as_deref(), self.nc_text_version)
            && Self::frame(project).is_ok_and(|frame| frame == playback.frame)
    }

    /// Ventana flotante anterior, preservada y apoyada en el contenido compartido.
    pub fn show(
        &mut self,
        ctx: &egui::Context,
        project: &Project,
        tool_library: &crate::tools::model::ToolLibrary,
    ) {
        if !self.open {
            self.playing = false;
            self.last_update = None;
            return;
        }
        let mut open = self.open;
        egui::Window::new("Reproduccion NC (G-code interpretado)")
            .open(&mut open)
            .default_size([570.0, 510.0])
            .min_width(460.0)
            .resizable(true)
            .show(ctx, |ui| self.show_embedded(ui, project, tool_library));
        self.open = open;
    }

    /// Una sola implementacion del reproductor y del verificador P2-E1.
    fn show_embedded(
        &mut self,
        ui: &mut egui::Ui,
        project: &Project,
        tool_library: &crate::tools::model::ToolLibrary,
    ) {
        let ctx = ui.ctx().clone();
        if self.playback.is_some() && !self.projection_current(project) {
            self.invalidate_derived(
                "STL, transformacion, bruto, origen o NC modificados: vuelve a interpretar",
            );
        }
        let now = Instant::now();
        if self.playing
            && let Some(pb) = &self.playback
        {
            let secs = self.last_update.map_or(0.0, |last| {
                now.saturating_duration_since(last).as_secs_f64()
            });
            let proposed = next_tick(self.playhead, secs, self.speed, &pb.timeline);
            let limited = self.program_stops.limit(&pb.stops, proposed, f64::NAN);
            self.playhead = self.program_stops.limit(&pb.stops, limited, limited);
            if self.program_stops.paused_line.is_some()
                || (self.playhead >= pb.moves.len() as f64
                    && !self.program_stops.pending(&pb.stops))
            {
                self.playing = false;
            } else {
                ctx.request_repaint_after(std::time::Duration::from_millis(16));
            }
        }
        self.last_update = Some(now);
        let mut load_file = false;
        let mut interpret = false;
        let mut copy_proposal = false;
        let mut change_initial = false;
        let mut verify_requested = false;

        {
            ui.horizontal(|ui| {
                if ui.button("Abrir archivo NC...").clicked() {
                    load_file = true;
                }
                ui.label(&self.source_name);
            });
            ui.colored_label(ui.visuals().warn_fg_color,
                    "Reproduccion geometrica; NO verifica colisiones, aceleraciones ni seguridad de maquina.");
            ui.separator();
            ui.label("Posicion inicial de la punta de herramienta, en coordenadas de trabajo (mm), ANTES de Start:");
            ui.horizontal(|ui| {
                for axis in 0..3 {
                    ui.label(["X", "Y", "Z"][axis]);
                    if ui
                        .add(
                            egui::DragValue::new(&mut self.initial_xyz[axis])
                                .speed(0.1)
                                .max_decimals(6),
                        )
                        .changed()
                    {
                        change_initial = true;
                    }
                }
            });
            if let Some(suggested) = self.proposed_start {
                ui.horizontal_wrapped(|ui| {
                        if ui.button("Copiar posicion inicial CAM propuesta").clicked() {
                            copy_proposal = true;
                        }
                        ui.small(format!("X{:.3} Y{:.3} Z{:.3} mm; puede ser incorrecta si Start contiene movimientos.",
                            suggested[0], suggested[1], suggested[2]));
                    });
            }
            if ui
                .checkbox(
                    &mut self.initial_confirmed,
                    "He comprobado la posicion inicial y entiendo que no se deduce del G-code",
                )
                .changed()
            {
                change_initial = true;
            }
            if ui.button("Interpretar NC y preparar trayectoria").clicked() {
                interpret = true;
            }
            if let Some(pb) = &self.playback
                && let Some(trace) = pb.source.trace()
            {
                ui.separator();
                ui.label(format!(
                    "{} movimientos NC · {} eventos interpretados · {} lineas NC",
                    pb.moves.len(),
                    trace.events.len(),
                    self.nc_text.lines().count()
                ));
                if let Some(line) = self.program_stops.paused_line {
                    ui.label(format!("Pausa programada (M0) · linea {line}"));
                }
                if pb.moves.is_empty() && pb.stops.is_empty() {
                    ui.label("El archivo no contiene desplazamientos XYZ.");
                } else {
                    ui.horizontal(|ui| {
                        if ui
                            .button(if self.playing { "Pausar" } else { "Reproducir" })
                            .clicked()
                        {
                            self.playing = !self.playing;
                            if self.playing {
                                self.program_stops.paused_line = None;
                            }
                            self.last_update = None;
                            ctx.request_repaint();
                        }
                        if ui.button("Reiniciar").clicked() {
                            self.playhead = 0.0;
                            self.playing = false;
                            self.program_stops.seek(&pb.stops, self.playhead);
                        }
                        if ui.button("Anterior").clicked() {
                            self.playing = false;
                            self.playhead = (self.playhead.ceil() - 1.0).max(0.0);
                            self.program_stops.seek(&pb.stops, self.playhead);
                        }
                        if ui.button("Siguiente").clicked() {
                            self.playing = false;
                            self.playhead =
                                (self.playhead.floor() + 1.0).min(pb.moves.len() as f64);
                            self.program_stops.seek(&pb.stops, self.playhead);
                        }
                    });
                    if ui
                        .add(
                            egui::Slider::new(&mut self.playhead, 0.0..=pb.moves.len() as f64)
                                .text("Movimiento NC"),
                        )
                        .changed()
                    {
                        self.playing = false;
                        self.program_stops.seek(&pb.stops, self.playhead);
                    }
                    ui.add(
                        egui::Slider::new(&mut self.speed, 0.1..=20.0)
                            .logarithmic(true)
                            .text("Velocidad x (tiempo estimado)"),
                    );
                    ui.small(format!(
                        "Tiempo estimado {} / {}  ·  G0 ref. {:.0} mm/min  ·  Sin aceleraciones",
                        estimated_clock(pb.timeline.seconds_at(self.playhead)),
                        estimated_clock(pb.timeline.total()),
                        RAPID_ESTIMATE_MM_MIN,
                    ));
                    let i = self.playhead.floor() as usize;
                    let line = pb
                        .moves
                        .get(i)
                        .or_else(|| pb.moves.last())
                        .map_or(0, |m| m.line);
                    let xyz = position_at(
                        pb.moves
                            .first()
                            .map_or_else(|| pb.source.initial_work_mm(), |m| m.motion.from_work_mm),
                        &pb.moves,
                        self.playhead,
                    );
                    ui.monospace(format!(
                        "Linea NC: {line}  ·  X{:.4} Y{:.4} Z{:.4} mm",
                        xyz[0], xyz[1], xyz[2]
                    ));
                }
                ui.checkbox(&mut self.visible, "Mostrar trayectoria NC en visor 3D");
                ui.checkbox(
                    &mut self.show_cutter,
                    "Mostrar fresa 3D (herramienta de simulacion)",
                );
                ui.small("La fresa se superpone al material: aun no hay ocultacion por profundidad ni control de colisiones.");
                ui.small("G0 en cian; G1 en naranja. El marcador representa la punta, no la geometria completa de la fresa.");
                if pb.moves.len() > MAX_VISIBLE_SEGMENTS {
                    ui.small("Vista de trazos simplificada por rendimiento; reproduccion y posicion conservan todos los movimientos.");
                }
            }
            if let Some(trace) = self.playback.as_ref().and_then(|pb| pb.source.trace()) {
                self.material
                    .show(ui, project, tool_library, trace, self.playhead);
                let selected_tool = self
                    .material
                    .selected_tool_id()
                    .and_then(|id| tool_library.get(id));
                let link = evaluate_tool_link(
                    self.source_tool.as_ref(),
                    selected_tool,
                    trace_changes_tool(trace),
                );
                ui.colored_label(
                    link.color(ui.visuals()),
                    format!("Fresa de simulacion: {}", link.label()),
                );
            }
        }
        if self
            .playback
            .as_ref()
            .is_some_and(|pb| pb.source.trace().is_some())
        {
            ui.separator();
            egui::CollapsingHeader::new("Verificacion preliminar del programa NC")
                        .default_open(true)
                        .show(ui, |ui| {
                        ui.small("Comprueba el G-code interpretado frente al bruto ORIGINAL. G0 = posible contacto; no confirma colision ni material remanente.");
                        let simulated_id = self.material.simulated_tool().map(|tool| tool.id.clone());
                        let mut chosen = self.verify_tool_id.clone().or(simulated_id);
                        let tool_name = chosen.as_deref().and_then(|id| tool_library.get(id))
                            .map_or("Seleccionar fresa plana o esferica".to_owned(), |tool| tool.name.clone());
                        egui::ComboBox::from_label("Fresa para verificacion")
                            .selected_text(tool_name)
                            .show_ui(ui, |ui| {
                                for tool in &tool_library.tools {
                                    if matches!(&tool.geometry,
                                        crate::tools::model::ToolGeometry::Flat { .. }
                                            | crate::tools::model::ToolGeometry::BallNose { .. }) {
                                        ui.selectable_value(&mut chosen, Some(tool.id.clone()), &tool.name);
                                    }
                                }
                            });
                        let selected_tool = chosen.as_deref().and_then(|id| tool_library.get(id));
                        let link = evaluate_tool_link(
                            self.source_tool.as_ref(), selected_tool, self.playback.as_ref().and_then(|pb| pb.source.trace()).is_some_and(|trace| trace_changes_tool(trace))
                        );
                        ui.colored_label(link.color(ui.visuals()), format!(
                            "Fresa de verificacion: {}", link.label()
                        ));
                        if chosen != self.verify_tool_id {
                            self.verify_tool_id = chosen;
                            self.verification = None;
                        }
                        if ui.button("Verificar movimientos del G-code").clicked() {
                            verify_requested = true;
                        }
                        if let Some((report, verified_tool, stock_min, stock_max)) = &self.verification
                            && tool_library.get(&verified_tool.id) == Some(verified_tool)
                            && project.stock.as_ref().and_then(|stock| stock.max().map(|max| (stock.min, max)))
                                .is_some_and(|(min, max)| min == *stock_min && max == *stock_max)
                        {
                            ui.label(format!("{} movimientos examinados · {} avisos ({} mostrados)",
                                report.checked_moves, report.total_issues(), report.issues.len()));
                            ui.label(format!("G0 con posible contacto: {} · G1 bajo la base: {} · G1 fuera de XY: {}",
                                report.rapid_stock_candidates, report.feed_below_base, report.feed_outside_xy));
                            ui.label(format!("G1 con husillo parado: {} · comandos T no asociados: {}",
                                report.feed_spindle_stopped, report.unverified_tool_commands));
                            if report.omitted_issues > 0 {
                                ui.colored_label(ui.visuals().warn_fg_color,
                                    format!("{} avisos adicionales no mostrados; recuentos completos conservados", report.omitted_issues));
                            }
                            egui::ScrollArea::vertical().max_height(185.0).show(ui, |ui| {
                                for issue in &report.issues {
                                    let caption = format!("L{} · {}", issue.source_line, issue.code.label());
                                    let color = if issue.severity == VerificationSeverity::Warning {
                                        ui.visuals().warn_fg_color
                                    } else {
                                        ui.visuals().text_color()
                                    };
                                    if ui.add(egui::Button::new(egui::RichText::new(caption).color(color))).clicked() {
                                        let Some(index) = issue.move_index else { continue; };
                                            self.playhead = index as f64;
                                            if let Some(pb) = &self.playback {
                                                self.program_stops.seek(&pb.stops, self.playhead);
                                            }
                                            self.playing = false;
                                            self.last_update = None;
                                            ui.ctx().request_repaint();
                                    }
                                }
                            });
                        }
                        if !self.verify_message.is_empty() {
                            ui.colored_label(ui.visuals().warn_fg_color, &self.verify_message);
                        }
                    });
        }
        if !self.message.is_empty() {
            ui.separator();
            ui.label(&self.message);
        }
        if copy_proposal && let Some(suggested) = self.proposed_start {
            self.initial_xyz = suggested;
            self.initial_confirmed = false;
            change_initial = true;
        }
        if change_initial {
            self.verification = None;
            self.playing = false;
            self.last_update = None;
            self.playback = None;
            self.material.clear();
        }
        if load_file && let Err(e) = self.load_file() {
            self.message = format!("ERROR: {e}");
        }
        if interpret {
            match self.interpret(project) {
                Ok(()) => self.message = "NC interpretado sin instrucciones desconocidas. No es una validacion fisica de la maquina.".into(),
                Err(e) => {
                    self.playback = None;
                    self.playing = false;
                    self.message = format!("ERROR: {e}");
                }
            }
        }
        if verify_requested {
            let result = (|| -> Result<VerificationSnapshot, String> {
                let playback = self
                    .playback
                    .as_ref()
                    .ok_or("Interpreta primero el programa NC")?;
                let model = project.model.as_ref().ok_or("No hay STL abierto")?;
                let stock = project.stock.as_ref().ok_or("No hay bruto definido")?;
                let tool_id = self
                    .verify_tool_id
                    .as_deref()
                    .ok_or("Selecciona una fresa plana o esferica de la biblioteca")?;
                let tool = tool_library
                    .get(tool_id)
                    .ok_or("La fresa seleccionada ya no existe")?;
                tool.validate()?;
                if !matches!(
                    &tool.geometry,
                    crate::tools::model::ToolGeometry::Flat { .. }
                        | crate::tools::model::ToolGeometry::BallNose { .. }
                ) {
                    return Err(
                        "La verificacion admite por ahora solo fresas planas y esfericas".into(),
                    );
                }
                let max = stock.max().ok_or("Limites del bruto invalidos")?;
                let report = verify_trace(
                    playback
                        .source
                        .trace()
                        .ok_or("No hay traza NC para verificar")?,
                    StockEnvelope {
                        min_mm: stock.min,
                        max_mm: max,
                    },
                    CutterEnvelope {
                        radius_mm: tool.geometry.diameter_mm() * 0.5,
                        cutting_length_mm: tool.cutting_length_mm,
                    },
                    |point| {
                        project
                            .origin
                            .work_to_model(stock, &model.bounds, point)
                            .map_err(str::to_owned)
                    },
                )?;
                Ok((report, tool.clone(), stock.min, max))
            })();
            match result {
                Ok(report) => {
                    self.verification = Some(report);
                    self.verify_message = "Analisis conservador completado. No es una certificacion de seguridad CNC.".into();
                }
                Err(error) => {
                    self.verification = None;
                    self.verify_message = format!("ERROR verificando NC: {error}");
                }
            }
        }
    }

    /// Liberar los recursos GL en el hilo de la ventana, antes de cerrar contexto.
    pub fn destroy_scene_gl(&mut self, gl: &eframe::glow::Context) {
        let mut renderer = self.scene_renderer.lock();
        if let Some(Ok(renderer)) = renderer.take() {
            renderer.destroy(gl);
        }
    }
    /// Pinta un overlay de la traza NC. El modulo no consulta CAM ni ContactSolver.
    #[expect(
        clippy::too_many_arguments,
        reason = "Contrato de proyeccion del visor 3D existente"
    )]
    fn displayed_tool(&self) -> Option<&Tool> {
        if let Some(program) = &self.batch_program {
            if !self.compact_progressive || !self.material.progressive_ready() {
                return None;
            }
            let local_cursor = self.material.visual_cursor(self.playhead);
            let cursor = if let Some(operation) = self.batch_operation {
                let range = program.operation_range(operation)?;
                if !local_cursor.is_finite() || !(0.0..=range.len() as f64).contains(&local_cursor)
                {
                    return None;
                }
                // At the local final boundary do not switch to a following operation.
                (range.start as f64 + local_cursor).min((range.end - 1) as f64)
            } else {
                local_cursor
            };
            let count = program.segments().len();
            if count == 0 || !cursor.is_finite() || !(0.0..=count as f64).contains(&cursor) {
                return None;
            }
            let movement = (cursor.floor() as usize).min(count - 1);
            let interval = program
                .intervals()
                .partition_point(|span| span.range.end <= movement);
            self.batch_tools.get(interval)
        } else {
            self.material.simulated_tool()
        }
    }

    pub(crate) fn scene_visible(&self, project: &Project) -> bool {
        self.open && self.projection_current(project)
            && (!self.compact_generated || self.compact_visible(project))
            && project.model.is_some() && project.stock.is_some()
    }

    pub fn paint(
        &self,
        ui: &egui::Ui,
        rect: egui::Rect,
        project: &Project,
        yaw: f32,
        pitch: f32,
        distance: f32,
        pan: glam::Vec3,
        projection: Projection,
        trail_settings: crate::options::TrailSettings,
        relief_mode: crate::options::ReliefMode,
    ) {
        if !self.scene_visible(project) {
            return;
        }
        let Some(pb) = &self.playback else {
            return;
        };
        let Some(model) = &project.model else {
            return;
        };
        let Some(stock) = &project.stock else {
            return;
        };
        let mvp = crate::navigation::view_projection_mode(
            yaw,
            pitch,
            distance,
            rect.width() / rect.height().max(1.0),
            pan,
            projection,
        );
        let point = |work_xyz: [f64; 3]| -> Option<egui::Pos2> {
            let model_xyz = project
                .origin
                .work_to_model(stock, &model.bounds, work_xyz)
                .ok()?;
            let pos = model.visual_point(model_xyz)?;
            let clip = mvp * pos.extend(1.0);
            if !clip.is_finite() || clip.w <= 0.0 {
                return None;
            }
            let ndc = clip.truncate() / clip.w;
            if !ndc.is_finite()
                || ndc.x.abs() > 1.0
                || ndc.y.abs() > 1.0
                || !(-1.0..=1.0).contains(&ndc.z)
            {
                return None;
            }
            Some(
                rect.center()
                    + egui::vec2(ndc.x * rect.width() * 0.5, -ndc.y * rect.height() * 0.5),
            )
        };
        // P2-D3: todos los solidos de la simulacion usan la MISMA profundidad GL.
        // El modelo STL original queda fuera de la vista de simulacion. Nunca se
        // triangula material en pantalla (Pos2) ni se ordenan las caras por Z media.
        let sparse_scene = self
            .material
            .render_sparse_surface(project)
            .ok()
            .flatten()
            .map(|surface| {
                let overlay = if self.compact_active() && !self.compact_progressive {
                    self.deviation.overlay(self.material.final_sparse_field())
                } else {
                    None
                };
                crate::nc_scene_gl::Scene::from_sparse_surface(surface)
                    .with_deviation(overlay)
                    .with_relief_mode(relief_mode)
            });
        let dense_scene = self
            .material
            .render_field()
            .and_then(|field| crate::nc_scene_gl::Scene::from_material(project, field));
        if let Some(mut scene) = sparse_scene
            .or(dense_scene)
            .or_else(|| crate::nc_scene_gl::Scene::from_stock(project))
        {
            let visual_cursor = self.material.visual_cursor(self.playhead);
            let tip = position_at(
                pb.moves
                    .first()
                    .map_or_else(|| pb.source.initial_work_mm(), |m| m.motion.from_work_mm),
                &pb.moves,
                visual_cursor,
            );
            if self.show_cutter
                && let Some(tool) = self.displayed_tool()
            {
                scene.append_tool(project, tool, tip);
            }
            let trail_active = self.compact_generated && self.compact_progressive
                && trail_settings.enabled;
            if trail_active && self.material.progressive_ready() {
                for segment in trail_segments(
                    &pb.moves, visual_cursor, trail_settings.distance_mm,
                    |index| self.material.playback_removal_mask(index),
                ) {
                    let a = project.origin.work_to_model(stock, &model.bounds, segment.from);
                    let b = project.origin.work_to_model(stock, &model.bounds, segment.to);
                    if let (Ok(a), Ok(b)) = (a, b) {
                        let color = trail_color(
                            trail_settings,
                            segment.kind,
                            segment.removed,
                        );
                        scene.add_trail_line(project, a, b, color, [1.0; 2]);
                    }
                }
            }
            // No superponer la trayectoria completa a la ventana de estela.
            if self.visible && !trail_active {
                let stride = pb.moves.len().div_ceil(MAX_VISIBLE_SEGMENTS).max(1);
                if let (Some(model), Some(stock)) = (&project.model, &project.stock) {
                    for item in pb.moves.iter().step_by(stride) {
                        let a = project.origin.work_to_model(
                            stock,
                            &model.bounds,
                            item.motion.from_work_mm,
                        );
                        let b = project.origin.work_to_model(
                            stock,
                            &model.bounds,
                            item.motion.to_work_mm,
                        );
                        if let (Ok(a), Ok(b)) = (a, b) {
                            let color = match item.motion.kind {
                                NcMotionKind::Rapid => [0.18, 0.80, 0.96],
                                NcMotionKind::LinearFeed => [1.0, 0.58, 0.11],
                            };
                            scene.add_line(project, a, b, color);
                        }
                    }
                }
            }
            let scene_renderer = std::sync::Arc::clone(&self.scene_renderer);
            let camera = crate::stock_render::Camera {
                yaw,
                pitch,
                zoom: distance,
                aspect: rect.width() / rect.height().max(1.0),
                pan,
                projection,
            };
            ui.painter().with_clip_rect(rect).add(egui::PaintCallback {
                rect,
                callback: std::sync::Arc::new(eframe::egui_glow::CallbackFn::new(
                    move |info, painter| {
                        let _span =
                            crate::diagnostics::Span::slow("GL dibujar material y herramienta");
                        use eframe::glow::HasContext as _;
                        let gl = painter.gl();
                        let clip = egui::PaintCallbackInfo {
                            clip_rect: info.clip_rect.intersect(info.viewport),
                            ..info
                        }
                        .clip_rect_in_pixels();
                        unsafe {
                            gl.enable(eframe::glow::SCISSOR_TEST);
                            gl.scissor(
                                clip.left_px,
                                clip.from_bottom_px,
                                clip.width_px,
                                clip.height_px,
                            );
                            // Apartar el STL y dibujar fondo+material en el mismo FBO.
                            gl.clear_color(0.62, 0.81, 0.91, 1.0);
                            gl.depth_mask(true);
                            gl.clear(
                                eframe::glow::COLOR_BUFFER_BIT | eframe::glow::DEPTH_BUFFER_BIT,
                            );
                        }
                        let mut cache = scene_renderer.lock();
                        if cache.is_none() {
                            *cache = Some(crate::nc_scene_gl::Renderer::new(gl));
                            if let Some(Err(error)) = cache.as_ref() {
                                eprintln!("LaguCAM P2-D3: {}", error);
                            }
                        }
                        if let Some(Ok(renderer)) = cache.as_mut() {
                            renderer.paint(gl, &scene, camera);
                        }
                    },
                )),
            });
            return;
        }
        if !self.visible
            && !self.material.isolated_view_active()
            && !(self.show_cutter && self.displayed_tool().is_some())
        {
            return;
        }
        let painter = ui.painter().with_clip_rect(rect);
        if !self.material.isolated_view_active() {
            let stride = pb.moves.len().div_ceil(MAX_VISIBLE_SEGMENTS).max(1);
            for (i, item) in pb.moves.iter().enumerate().step_by(stride) {
                let Some(a) = point(item.motion.from_work_mm) else {
                    continue;
                };
                let Some(b) = point(item.motion.to_work_mm) else {
                    continue;
                };
                let played = i as f64 <= self.playhead;
                let color = match (item.motion.kind, played) {
                    (NcMotionKind::Rapid, true) => egui::Color32::from_rgb(55, 210, 245),
                    (NcMotionKind::LinearFeed, true) => egui::Color32::from_rgb(245, 163, 64),
                    (NcMotionKind::Rapid, false) => egui::Color32::from_rgb(48, 111, 136),
                    (NcMotionKind::LinearFeed, false) => egui::Color32::from_rgb(155, 107, 58),
                };
                painter.line_segment([a, b], egui::Stroke::new(1.2, color));
            }
            let index = self.playhead.floor() as usize;
            if let Some(current) = pb.moves.get(index)
                && let (Some(a), Some(b)) = (
                    point(current.motion.from_work_mm),
                    point(current.motion.to_work_mm),
                )
            {
                painter.line_segment([a, b], egui::Stroke::new(2.8, egui::Color32::WHITE));
            }
        }
        let tip = position_at(
            pb.moves
                .first()
                .map_or_else(|| pb.source.initial_work_mm(), |m| m.motion.from_work_mm),
            &pb.moves,
            self.material.visual_cursor(self.playhead),
        );
        if self.show_cutter
            && let Some(tool) = self.displayed_tool()
        {
            crate::nc_tool_overlay::paint(
                ui,
                rect,
                project,
                tool,
                tip,
                crate::nc_tool_overlay::Camera {
                    yaw,
                    pitch,
                    distance,
                    pan,
                    projection,
                },
            );
        }
        if let Some(pos) = point(tip) {
            painter.circle_filled(pos, 6.0, egui::Color32::from_rgb(235, 55, 62));
            painter.circle_stroke(pos, 8.0, egui::Stroke::new(1.6, egui::Color32::WHITE));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        project::{model::ModelReference, stock::Stock},
        stl::Bounds,
    };
    use std::sync::atomic::{AtomicU64, Ordering};

    static NEXT_TMP: AtomicU64 = AtomicU64::new(0);

    #[test]
    fn technical_nc_preview_does_not_block_compact_simulation() {
        let mut playback = NcPlaybackUi {
            open: true,
            nc_text: Arc::new("G21\nM30\n".into()),
            ..Default::default()
        };
        assert!(!playback.simulation_open());
        // Sin interpretar el NC, tampoco hay sesion compacta reproducible.
        playback.compact_generated = true;
        assert!(!playback.simulation_open());
        playback.close_compact();
        assert!(!playback.simulation_open());
    }

    #[test]
    fn simulator_panel_is_independent_of_session_lifetime() {
        let mut player = NcPlaybackUi::default();
        assert!(!player.simulator_panel_open());
        player.set_simulator_panel_open(true);
        assert!(player.simulator_panel_open());
        assert!(!player.compact_active());
        player.close_compact();
        assert!(player.simulator_panel_open());
        assert!(!player.material_calculation_running());
        player.set_simulator_panel_open(false);
        assert!(!player.simulator_panel_open());
    }

    #[test]
    fn input_is_requested_once_after_final_is_ready_for_both_opening_modes() {
        let mut player = NcPlaybackUi::default();
        assert_eq!(player.take_start_at_input(true), None);
        for mode in [InputPreparation::CachedOnly, InputPreparation::AllowRebuild] {
            player.start_at_input = Some(mode);
            assert_eq!(player.take_start_at_input(false), None);
            assert_eq!(player.start_at_input, Some(mode));
            assert_eq!(player.take_start_at_input(true), Some(mode));
            assert_eq!(player.take_start_at_input(true), None);
        }
        player.start_at_input = Some(InputPreparation::CachedOnly);
        player.close_compact();
        assert_eq!(player.take_start_at_input(true), None);
    }

    #[test]
    fn prepared_nc_cache_shares_large_buffers_and_evicts_lru() {
        use crate::nc_job::{Revision, Scope};
        let path = std::env::temp_dir().join(format!(
            "lagucam_prepared_nc_{}_{}.stl",
            std::process::id(),
            NEXT_TMP.fetch_add(1, Ordering::Relaxed)
        ));
        let mut bytes = vec![0u8; 134];
        bytes[80..84].copy_from_slice(&1u32.to_le_bytes());
        fs::write(&path, bytes).unwrap();
        let bounds = Bounds {
            min: [0.0; 3],
            max: [4.0; 3],
        };
        let project = Project {
            model: Some(ModelReference {
                name: "cache.stl".into(),
                bounds,
                raw_bounds: bounds,
                triangles: 1,
                size_bytes: 134,
            }),
            stock: Some(Stock::from_bounds(&bounds)),
            ..Project::default()
        };
        let post = crate::post_ui::PostUi::test_default();
        let results = crate::cam_results::CamResults::default();
        let library = ToolLibrary::default();
        let mut player = NcPlaybackUi {
            source_path: Some(path.clone()),
            nc_text: Arc::new("G21\nG90\nG94\nS8000 M3\nG0 X1 Y0 Z5\nF600 G1 Z0\nM5\nM30\n".into()),
            initial_xyz: [0.0, 0.0, 5.0],
            initial_confirmed: true,
            ..NcPlaybackUi::default()
        };
        player.interpret(&project).unwrap();
        let playback = player.playback.take().unwrap();
        let profile = post.profiles_for_export().into_iter().next().unwrap();
        let tool = Tool::blank(crate::tools::model::ToolKind::BallNose);
        let signature = ToolSignature {
            tool_id: tool.id.clone(),
            geometry_hash: [0; 32],
        };
        let mut prepared = PreparedSimulation {
            text: player.nc_text.clone(),
            initial: player.initial_xyz,
            final_identity: FinalIdentity {
                source: playback.identity.source.clone(),
                context: material_cache_context(&project),
                spacing_mm: 0.1,
                input: FinalInput::Independent {
                    stamp: IndependentSimulationStamp {
                        index: 0,
                        result_id: 1,
                        active: false,
                        tool_number: None,
                        signature: signature.clone(),
                        profile,
                    },
                    nc_hash: [0; 32],
                    initial: player.initial_xyz,
                    tool,
                },
            },
            playback,
            batch: None,
            signature: Some(signature),
        };
        let mut cache = PreparedNcCache::default();
        let size = prepared.retained_bytes();
        cache.set_budget(size * 2);
        let revision =
            |i| Revision::capture(&project, &results, &library, &post, Scope::Prefix(Some(i)));
        for i in 0..2 {
            if let FinalInput::Independent { stamp, .. } = &mut prepared.final_identity.input {
                stamp.index = i;
            }
            cache.insert(revision(i), &prepared);
        }
        let hit = cache.get(&revision(0)).unwrap();
        assert!(Arc::ptr_eq(&hit.text, &prepared.text));
        assert!(Arc::ptr_eq(
            hit.playback.source.trace().unwrap(),
            prepared.playback.source.trace().unwrap()
        ));
        assert!(Arc::ptr_eq(
            &hit.playback.moves.points.data,
            &prepared.playback.moves.points.data
        ));
        assert!(Arc::ptr_eq(
            &hit.playback.timeline,
            &prepared.playback.timeline
        ));
        cache.set_budget(size);
        assert!(cache.get(&revision(1)).is_none());
        assert!(cache.get(&revision(0)).is_some());
        cache.set_budget(0);
        assert!(cache.entries.is_empty());
        assert!(!hit.playback.moves.is_empty()); // la sesion sobrevive al desalojo
        fs::remove_file(path).unwrap();
    }

    #[test]
    fn batch_playback_releases_trace_preserving_initial_position() {
        let initial = [1.0, 2.0, 5.0];
        let trace = interpret_program(
            "G21\nG90\nG94\nG0 X2 Y2 Z5\nM30\n",
            NcPlaybackUi::initial_at(initial),
        )
        .unwrap();
        let full = PlaybackSource::Full(Arc::new(trace.clone()));
        let batch = PlaybackSource::batch(trace);
        assert!(batch.trace().is_none());
        assert_eq!(batch.initial_work_mm(), initial);
        assert_eq!(batch.initial_work_mm(), full.initial_work_mm());
        assert!(!full.trace().unwrap().events.is_empty());
    }

    #[test]
    fn compact_without_program_is_closed() {
        let mut playback = NcPlaybackUi::default();
        assert!(!playback.compact_active());
        playback.close_compact();
        assert!(!playback.open);
        assert!(!playback.compact_active());
    }

    #[test]
    fn rotation_with_identical_bounds_invalidates_nc_and_material() {
        let path = std::env::temp_dir().join(format!(
            "lagucam_nc_session_{}_{}.stl",
            std::process::id(),
            NEXT_TMP.fetch_add(1, Ordering::Relaxed)
        ));
        let mut bytes = vec![0u8; 134];
        bytes[80..84].copy_from_slice(&1u32.to_le_bytes());
        fs::write(&path, bytes).unwrap();
        let bounds = Bounds {
            min: [-2.0, -2.0, 0.0],
            max: [2.0, 2.0, 4.0],
        };
        let mut project = Project {
            model_session: 7,
            model: Some(ModelReference {
                name: "symmetric.stl".into(),
                bounds,
                raw_bounds: bounds,
                triangles: 1,
                size_bytes: 134,
            }),
            stock: Some(Stock::from_bounds(&bounds)),
            ..Project::default()
        };
        let mut player = NcPlaybackUi {
            source_path: Some(path.clone()),
            nc_text: Arc::new("G21\nG90\nG94\nS8000 M3\nG0 X1 Y0 Z5\nF600 G1 Z0\nM5\nM30\n".into()),
            initial_xyz: [0.0, 0.0, 5.0],
            initial_confirmed: true,
            ..NcPlaybackUi::default()
        };
        player.interpret(&project).unwrap();
        player.open = true;
        assert!(!player.simulation_open());
        player.compact_generated = true;
        assert!(player.simulation_open());
        player.compact_generated = false;
        assert!(player.projection_current(&project));

        let initial_bounds = project.model.as_ref().unwrap().bounds;
        let mut rotated = project.model_transform;
        rotated.rotation_degrees[2] = 180.0;
        // Construir explicitamente el peor caso: distinto transform, mismo AABB bit a bit.
        project.model_transform = rotated;
        assert_eq!(
            initial_bounds.min,
            project.model.as_ref().unwrap().bounds.min
        );
        assert_eq!(
            initial_bounds.max,
            project.model.as_ref().unwrap().bounds.max
        );
        assert!(!player.projection_current(&project));

        project.model_transform = ModelTransform::default();
        assert!(player.projection_current(&project));
        project.model_session += 1;
        assert!(!player.projection_current(&project));
        project.model_session -= 1;
        assert!(player.projection_current(&project));
        player.nc_text_version += 1;
        assert!(!player.projection_current(&project));
        fs::remove_file(path).unwrap();
    }

    fn simple() -> NcTrace {
        interpret_program(
            "G21\nG90\nG94\nS8000 M3\nG0 X10 Y0 Z5\nF600 G1 Z0\nM5\nM30\n",
            NcInitialState {
                position_work_mm: [0.0, 0.0, 5.0],
                units: NcUnits::Millimeters,
                distance_mode: NcDistanceMode::Absolute,
                feed_mm_min: None,
                spindle_rpm: None,
                spindle_mode: NcSpindleMode::Stopped,
                tool_number: None,
            },
        )
        .unwrap()
    }

    #[test]
    fn shared_batch_views_reuse_allocations_and_rebase_clock_and_stops() {
        let all = motion_list(&simple()).unwrap();
        let clock = MotionTimeline::from_motions(&all).unwrap();
        let local = all.view(1..2).unwrap();
        let local_clock = clock.view(1..2).unwrap();
        assert!(Arc::ptr_eq(&all.points.data, &local.points.data));
        assert!(Arc::ptr_eq(
            &clock.cumulative_secs.data,
            &local_clock.cumulative_secs.data
        ));
        assert_eq!(
            local.iter().collect::<Vec<_>>(),
            all.iter().skip(1).collect::<Vec<_>>()
        );
        assert_eq!(local_clock.seconds_at(0.0), 0.0);
        assert!((local_clock.total() - 0.5).abs() < 1e-12);
        assert!((local_clock.seconds_at(0.5) - 0.25).abs() < 1e-12);
        assert!((local_clock.playhead_at(0.25) - 0.5).abs() < 1e-12);
        let back = local.view(0..2).unwrap();
        let back_clock = local_clock.view(0..2).unwrap();
        assert!(Arc::ptr_eq(&all.points.data, &back.points.data));
        assert_eq!(
            all.iter().collect::<Vec<_>>(),
            back.iter().collect::<Vec<_>>()
        );
        assert_eq!(clock.total(), back_clock.total());
        assert!(all.view(0..3).is_err());
        assert!(clock.view(0..3).is_err());
        assert_eq!(
            local_program_stops(&[(0, 1), (1, 2), (2, 3), (3, 4)], &(1..2)),
            vec![(1, 3)]
        );
    }

    #[test]
    fn selected_motion_interval_matches_original_display_sequence() {
        let trace = simple();
        let all = motion_list(&trace).unwrap();
        let moves = all.view(1..all.len()).unwrap();
        let original: Vec<_> = trace
            .events
            .iter()
            .filter_map(|event| match event.kind {
                NcEventKind::Motion(motion) => Some(DisplayMotion {
                    motion,
                    line: event.source_line,
                }),
                _ => None,
            })
            .collect();
        assert_eq!(all.iter().collect::<Vec<_>>(), original);
        assert_eq!(moves.iter().collect::<Vec<_>>(), original[1..]);
        assert!(Arc::ptr_eq(&all.points.data, &moves.points.data));
        for (actual, expected) in all.iter().zip(&original) {
            assert_eq!(
                actual.motion.from_work_mm.map(f64::to_bits),
                expected.motion.from_work_mm.map(f64::to_bits)
            );
            assert_eq!(
                actual.motion.to_work_mm.map(f64::to_bits),
                expected.motion.to_work_mm.map(f64::to_bits)
            );
            assert_eq!(
                actual.motion.effective_feed_mm_min.map(f64::to_bits),
                expected.motion.effective_feed_mm_min.map(f64::to_bits)
            );
        }
        assert!(all.get(all.len()).is_none());
        let empty = all.view(1..1).unwrap();
        assert!(empty.is_empty());
        assert!(empty.first().is_none() && empty.last().is_none());
        assert_eq!(empty.iter().count(), 0);
        assert_eq!(std::mem::size_of::<StoredDisplayMotion>(), 40);
        assert_eq!(
            std::mem::size_of::<DisplayMotion>() - std::mem::size_of::<StoredDisplayMotion>(),
            40
        );
    }

    #[test]
    fn compact_display_rejects_discontinuous_trace() {
        let mut trace = simple();
        let event = trace
            .events
            .iter_mut()
            .find(|event| matches!(event.kind, NcEventKind::Motion(_)))
            .unwrap();
        if let NcEventKind::Motion(ref mut motion) = event.kind {
            motion.from_work_mm[0] += 1.0;
        }
        assert!(motion_list(&trace).is_err());
    }

    #[test]
    fn compact_display_rejects_invalid_feed_and_line() {
        for (kind, feed) in [
            (NcMotionKind::Rapid, Some(100.0)),
            (NcMotionKind::LinearFeed, None),
            (NcMotionKind::LinearFeed, Some(0.0)),
            (NcMotionKind::LinearFeed, Some(-1.0)),
            (NcMotionKind::LinearFeed, Some(f64::NAN)),
            (NcMotionKind::LinearFeed, Some(f64::INFINITY)),
        ] {
            let mut trace = simple();
            let event = trace
                .events
                .iter_mut()
                .find(|event| matches!(event.kind, NcEventKind::Motion(_)))
                .unwrap();
            if let NcEventKind::Motion(ref mut motion) = event.kind {
                motion.kind = kind;
                motion.effective_feed_mm_min = feed;
            }
            assert!(motion_list(&trace).is_err());
        }
        let mut trace = simple();
        let event = trace
            .events
            .iter_mut()
            .find(|event| matches!(event.kind, NcEventKind::Motion(_)))
            .unwrap();
        if let Ok(line) = usize::try_from(u64::from(u32::MAX) + 1) {
            event.source_line = line;
            assert!(motion_list(&trace).is_err());
        }
    }

    #[test]
    fn motion_list_comes_from_nc_events_and_retains_source_lines() {
        let list = motion_list(&simple()).unwrap();
        assert_eq!(list.len(), 2);
        assert_eq!(
            [list.get(0).unwrap().line, list.get(1).unwrap().line],
            [5, 6]
        );
        assert_eq!(list.get(0).unwrap().motion.kind, NcMotionKind::Rapid);
        assert_eq!(list.get(1).unwrap().motion.kind, NcMotionKind::LinearFeed);
    }

    #[test]
    fn cursor_interpolates_nc_and_never_invents_an_initial_move() {
        let trace = simple();
        let list = motion_list(&trace).unwrap();
        assert_eq!(
            position_at(trace.initial.position_work_mm, &list, 0.0),
            [0.0, 0.0, 5.0]
        );
        assert_eq!(
            position_at(trace.initial.position_work_mm, &list, 0.5),
            [5.0, 0.0, 5.0]
        );
        assert_eq!(
            position_at(trace.initial.position_work_mm, &list, 1.5),
            [10.0, 0.0, 2.5]
        );
        assert_eq!(
            position_at(trace.initial.position_work_mm, &list, 2.0),
            [10.0, 0.0, 0.0]
        );
    }

    #[test]
    fn trail_clips_distance_and_confirmed_cursor() {
        let moves = motion_list(&simple()).unwrap();
        let trail = trail_segments(&moves, 1.5, 5.0, |_| None);
        assert_eq!(trail.len(), 2);
        assert_eq!(trail[0].kind, NcMotionKind::Rapid);
        assert_eq!(trail[1].kind, NcMotionKind::LinearFeed);
        assert_eq!(trail[0].from, [7.5, 0.0, 5.0]);
        assert_eq!(trail[1].to, [10.0, 0.0, 2.5]);
        assert_eq!(trail[0].to, trail[1].from);
        assert!(trail_segments(&moves, 0.0, 5.0, |_| None).is_empty());
        assert!(trail_segments(&moves, 1.5, 0.0, |_| None).is_empty());
        let rewound = trail_segments(&moves, 0.5, 5.0, |_| None);
        assert_eq!(rewound.last().unwrap().to, [5.0, 0.0, 5.0]);
    }

    #[test]
    fn trail_splits_mixed_motion_between_horizon_and_cursor() {
        let moves = motion_list(&simple()).unwrap();
        let trail = trail_segments(&moves, 0.75, 5., |_| Some(0b1111_0000));
        assert_eq!(trail.len(), 2);
        assert_eq!(trail[0].from, [2.5, 0., 5.]);
        assert_eq!(trail[0].to, [5., 0., 5.]);
        assert_eq!(trail[0].removed, Some(false));
        assert_eq!(trail[1].from, trail[0].to);
        assert_eq!(trail[1].to, [7.5, 0., 5.]);
        assert_eq!(trail[1].removed, Some(true));
    }

    #[test]
    fn trail_color_material_has_priority_over_rapid() {
        let settings = crate::options::TrailSettings::default();
        assert_eq!(trail_color(settings, NcMotionKind::Rapid, Some(true)), [1.0, 0.0, 1.0]);
        assert_eq!(trail_color(settings, NcMotionKind::Rapid, Some(false)), [1.0, 0.0, 0.0]);
        assert_eq!(trail_color(settings, NcMotionKind::Rapid, None), [0.6, 0.6, 0.6]);
        assert_eq!(trail_color(settings, NcMotionKind::LinearFeed, Some(true)), [1.0, 0.0, 1.0]);
        assert_eq!(trail_color(settings, NcMotionKind::LinearFeed, Some(false)), [0.0, 1.0, 0.0]);
        assert_eq!(trail_color(settings, NcMotionKind::LinearFeed, None), [0.6, 0.6, 0.6]);
    }

    #[test]
    fn trail_color_uses_configured_rgb_and_preserves_priority() {
        let settings = crate::options::TrailSettings {
            material_rgb: [255, 255, 0],
            rapid_rgb: [0, 0, 255],
            feed_rgb: [0, 255, 255],
            ..Default::default()
        };
        assert_eq!(trail_color(settings, NcMotionKind::Rapid, Some(true)), [1.0, 1.0, 0.0]);
        assert_eq!(trail_color(settings, NcMotionKind::LinearFeed, Some(true)), [1.0, 1.0, 0.0]);
        assert_eq!(trail_color(settings, NcMotionKind::Rapid, Some(false)), [0.0, 0.0, 1.0]);
        assert_eq!(trail_color(settings, NcMotionKind::LinearFeed, Some(false)), [0.0, 1.0, 1.0]);
        assert_eq!(trail_color(settings, NcMotionKind::Rapid, None), [0.6, 0.6, 0.6]);
    }

    #[test]
    fn trail_budget_is_bounded_and_clips_at_truncation() {
        let count = MAX_TRAIL_SEGMENTS + 10;
        let moves = DisplayPath {
            initial_work_mm: [0.0; 3],
            points: SharedSlice::new((1..=count).map(|i| StoredDisplayMotion {
                to_work_mm: [i as f64, 0.0, 0.0], feed_mm_min: 60.0, line: 1,
            }).collect()),
        };
        let trail = trail_segments(&moves, count as f64, count as f64, |_| None);
        assert_eq!(trail.len(), MAX_TRAIL_SEGMENTS);
        assert_eq!(trail[0].from, [10.0, 0.0, 0.0]);
        assert_eq!(trail.last().unwrap().to, [count as f64, 0.0, 0.0]);
        assert!(trail.windows(2).all(|pair| pair[0].to == pair[1].from));
        let mixed = trail_segments(&moves, count as f64, count as f64, |_| Some(0b1010_1010));
        assert_eq!(mixed.len(), MAX_TRAIL_SEGMENTS);
        assert!(mixed[0].from[0] > trail[0].from[0]);
        assert_eq!(mixed.last().unwrap().to, trail.last().unwrap().to);
        assert!(mixed.windows(2).all(|pair| pair[0].to == pair[1].from));
    }

    #[test]
    fn playback_time_uses_nc_feed_and_rapid_reference() {
        let motions = motion_list(&simple()).unwrap();
        let timeline = MotionTimeline::from_motions(&motions).unwrap();
        // G0 10 mm a 6000 mm/min = 0.1 s.
        // G1 5 mm a F600 mm/min = 0.5 s.
        assert!((timeline.total() - 0.6).abs() < 1e-12);
        assert!((timeline.seconds_at(1.5) - 0.35).abs() < 1e-12);
        assert!((timeline.playhead_at(0.35) - 1.5).abs() < 1e-12);
        assert!((next_tick(0.0, 0.01, 1.0, &timeline) - 0.1).abs() < 1e-12);
        assert_eq!(next_tick(0.0, 600.0, 1.0, &timeline), 1.0);
        assert_eq!(next_tick(1.9, 1.0, 20.0, &timeline), 2.0);
    }

    #[test]
    fn timeline_preserves_short_and_long_moves_with_different_feed() {
        let trace = interpret_program(
            "G21 G90 G94\nF60 G1 X1\nF600 G1 X101\nM30\n",
            NcInitialState {
                position_work_mm: [0.0; 3],
                units: NcUnits::Millimeters,
                distance_mode: NcDistanceMode::Absolute,
                feed_mm_min: None,
                spindle_rpm: None,
                spindle_mode: NcSpindleMode::Stopped,
                tool_number: None,
            },
        )
        .unwrap();
        let timing = MotionTimeline::from_motions(&motion_list(&trace).unwrap()).unwrap();
        assert!((timing.total() - 11.0).abs() < 1e-9);
        assert!((timing.playhead_at(1.0) - 1.0).abs() < 1e-9);
        assert!((timing.playhead_at(6.0) - 1.5).abs() < 1e-9);
    }

    #[test]
    fn code_with_unknown_instruction_does_not_create_playable_trace() {
        let result = interpret_program(
            "G21\nG54\nM30\n",
            NcInitialState {
                position_work_mm: [0.0; 3],
                units: NcUnits::Millimeters,
                distance_mode: NcDistanceMode::Absolute,
                feed_mm_min: None,
                spindle_rpm: None,
                spindle_mode: NcSpindleMode::Stopped,
                tool_number: None,
            },
        );
        assert!(result.is_err());
    }
}
