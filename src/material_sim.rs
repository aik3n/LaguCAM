//! P2-D2: simulacion de material para 3 ejes por superficie de alturas.
//! La unica entrada de movimiento es la traza NC interpretada (nunca PlannedToolpath).
//! Una altura Z por XY: no representa socavados, cavidades cerradas ni 5 ejes.
//! El barrido se discretiza sobre el segmento NC; es una aproximacion, no certificacion CNC.

use crate::cam_geometry::tool_profile::{CutterGeometry, CutterProfile};
use crate::nc_contract::{NcEventKind, NcMotionKind, NcSpindleMode, NcTrace};
use std::sync::{
    Arc,
    atomic::{AtomicBool, AtomicUsize, Ordering},
};

// Presupuesto de segmentos de la simulacion dispersa; el motor denso antiguo
// conserva su limite de trabajo independiente.
pub const MAX_SIM_MOVES: usize = (1024 * 1024 * 1024) / std::mem::size_of::<CutSegment>();
const MAX_DENSE_SIM_MOVES: usize = 100_000;

const MAX_SWEEP_SAMPLES: usize = 8_000_000;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CutterShape {
    Flat,
    Ball,
    Profile(CutterGeometry),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CutterSpec {
    pub shape: CutterShape,
    pub diameter_mm: f64,
    pub cutting_length_mm: f64,
}

impl CutterSpec {
    pub fn validate(self) -> Result<(), String> {
        if !self.diameter_mm.is_finite()
            || self.diameter_mm <= 0.0
            || !self.cutting_length_mm.is_finite()
            || self.cutting_length_mm <= 0.0
            || (self.shape == CutterShape::Ball && self.cutting_length_mm < self.diameter_mm * 0.5)
        {
            return Err("Fresa plana o esferica no valida para simulacion".into());
        }
        let profile = self.nominal_profile()?;
        if self.cutting_length_mm < profile.nominal_max_height() {
            return Err("Longitud de corte insuficiente para el perfil nominal".into());
        }
        Ok(())
    }

    pub fn nominal_profile(self) -> Result<CutterProfile, String> {
        let geometry = match self.shape {
            CutterShape::Flat => CutterGeometry::Flat {
                diameter_model: self.diameter_mm,
            },
            CutterShape::Ball => CutterGeometry::BallNose {
                diameter_model: self.diameter_mm,
            },
            CutterShape::Profile(geometry) => geometry,
        };
        let profile = CutterProfile::new(geometry, 0.0)?;
        if profile.radius() != self.diameter_mm * 0.5 {
            return Err("Diametro del perfil incompatible con la fresa".into());
        }
        Ok(profile)
    }

    /// Altura minima de la superficie cortante sobre la punta para un radio XY.
    fn bottom_at_radius(self, radius_sq: f64) -> Option<f64> {
        let radius = self.diameter_mm * 0.5;
        if radius_sq > radius * radius {
            return None;
        }
        match self.shape {
            CutterShape::Flat => Some(0.0),
            CutterShape::Ball => Some(radius - (radius * radius - radius_sq).max(0.0).sqrt()),
            CutterShape::Profile(_) => self
                .nominal_profile()
                .ok()?
                .height_at(radius_sq.sqrt().min(radius)),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StockBox {
    pub min_mm: [f64; 3],
    pub size_mm: [f64; 3],
}

impl StockBox {
    pub fn validate(self) -> Result<(), String> {
        if !self.min_mm.iter().all(|x| x.is_finite())
            || !self.size_mm.iter().all(|x| x.is_finite() && *x > 0.0)
            || !(0..3).all(|i| (self.min_mm[i] + self.size_mm[i]).is_finite())
            || self.size_mm[2] > f32::MAX as f64
        {
            return Err("Dimensiones del bruto no validas".into());
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CutSegment {
    pub from_model_mm: [f64; 3],
    pub to_model_mm: [f64; 3],
    pub spindle_on: bool,
    pub rapid: bool,
    // El texto NC admitido no supera 512 MiB; la linea fisica cabe en u32.
    pub nc_line: u32,
}

/// Explicit binding from a program T number to nominal cutter geometry.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NcCutterBinding {
    pub number: u32,
    pub cutter: CutterSpec,
}

/// Half-open range into a single movement array. None denotes an unnumbered cutter.
/// For generated CAM this is independent of controller T/M6 requests.
#[derive(Clone, Debug, PartialEq)]
pub struct CutterInterval {
    pub range: std::ops::Range<usize>,
    pub number: Option<u32>,
    pub cutter: CutterSpec,
}

/// Segmento NC continuo: el origen se recupera del extremo anterior.
/// Los metadatos siguen siendo independientes del husillo y del tipo de movimiento.
#[derive(Clone, Copy, Debug)]
struct StoredCutSegment {
    to_model_mm: [f64; 3],
    spindle_on: bool,
    rapid: bool,
    nc_line: u32,
}

impl StoredCutSegment {
    #[inline]
    fn decode(&self, from_model_mm: [f64; 3]) -> CutSegment {
        CutSegment {
            from_model_mm,
            to_model_mm: self.to_model_mm,
            spindle_on: self.spindle_on,
            rapid: self.rapid,
            nc_line: self.nc_line,
        }
    }
}

#[derive(Debug)]
enum SegmentStorage {
    Full(Vec<CutSegment>),
    Continuous {
        initial: [f64; 3],
        points: Vec<StoredCutSegment>,
    },
}

/// Vista inmutable de segmentos, sin asignaciones ni descompresion masiva.
/// La primera posicion de una subvista es el extremo anterior a su rango.
#[derive(Clone, Copy, Debug)]
pub struct MaterialSegments<'a> {
    data: SegmentView<'a>,
}

#[derive(Clone, Copy, Debug)]
enum SegmentView<'a> {
    Full(&'a [CutSegment]),
    Continuous {
        initial: [f64; 3],
        points: &'a [StoredCutSegment],
    },
}

impl<'a> MaterialSegments<'a> {
    #[inline]
    pub fn len(self) -> usize {
        match self.data {
            SegmentView::Full(segments) => segments.len(),
            SegmentView::Continuous { points, .. } => points.len(),
        }
    }

    pub fn is_empty(self) -> bool {
        self.len() == 0
    }

    #[inline]
    pub fn get(self, index: usize) -> Option<CutSegment> {
        match self.data {
            SegmentView::Full(segments) => segments.get(index).copied(),
            SegmentView::Continuous { initial, points } => {
                let point = points.get(index)?;
                let from = if index == 0 {
                    initial
                } else {
                    points[index - 1].to_model_mm
                };
                Some(point.decode(from))
            }
        }
    }

    #[inline]
    pub fn at(self, index: usize) -> CutSegment {
        self.get(index).expect("Indice de segmento NC valido")
    }

    pub fn iter(self) -> impl ExactSizeIterator<Item = CutSegment> + 'a {
        (0..self.len()).map(move |index| self.at(index))
    }

    pub fn range(self, range: std::ops::Range<usize>) -> Option<Self> {
        let data = match self.data {
            SegmentView::Full(segments) => SegmentView::Full(segments.get(range)?),
            SegmentView::Continuous { initial, points } => {
                let view = points.get(range.clone())?;
                let initial = if range.start == 0 {
                    initial
                } else {
                    points[range.start - 1].to_model_mm
                };
                SegmentView::Continuous {
                    initial,
                    points: view,
                }
            }
        };
        Some(Self { data })
    }

    /// Bytes logicos de los segmentos visibles; la cache cuenta el buffer entero.
    pub fn payload_bytes(self) -> usize {
        match self.data {
            SegmentView::Full(segments) => std::mem::size_of_val(segments),
            SegmentView::Continuous { points, .. } => std::mem::size_of_val(points),
        }
    }
}

impl SegmentStorage {
    fn new(count: usize, compact: bool) -> Result<Self, String> {
        let error = |_| "Memoria insuficiente para preparar los segmentos NC".to_owned();
        if compact {
            let mut points = Vec::new();
            points.try_reserve_exact(count).map_err(error)?;
            Ok(Self::Continuous {
                initial: [0.0; 3],
                points,
            })
        } else {
            let mut segments = Vec::new();
            segments.try_reserve_exact(count).map_err(error)?;
            Ok(Self::Full(segments))
        }
    }

    fn view(&self) -> MaterialSegments<'_> {
        MaterialSegments {
            data: match self {
                Self::Full(segments) => SegmentView::Full(segments),
                Self::Continuous { initial, points } => SegmentView::Continuous {
                    initial: *initial,
                    points,
                },
            },
        }
    }

    fn len(&self) -> usize {
        self.view().len()
    }

    fn retained_bytes(&self) -> usize {
        match self {
            Self::Full(segments) => segments
                .capacity()
                .saturating_mul(std::mem::size_of::<CutSegment>()),
            Self::Continuous { points, .. } => points
                .capacity()
                .saturating_mul(std::mem::size_of::<StoredCutSegment>()),
        }
    }

    fn push(&mut self, segment: CutSegment, total: usize) -> Result<(), String> {
        if let Self::Continuous { initial, points } = self {
            if points.is_empty() {
                *initial = segment.from_model_mm;
            }
            let previous = points.last().map_or(*initial, |point| point.to_model_mm);
            if previous.map(f64::to_bits) == segment.from_model_mm.map(f64::to_bits) {
                points.push(StoredCutSegment {
                    to_model_mm: segment.to_model_mm,
                    spindle_on: segment.spindle_on,
                    rapid: segment.rapid,
                    nc_line: segment.nc_line,
                });
                return Ok(());
            }
            // Una conversion FnMut ajena puede ser discontinua. Preservar todos
            // sus valores originales, incluido el signo del cero, sin rechazarlos.
            let mut full = Vec::new();
            full.try_reserve_exact(total)
                .map_err(|_| "Memoria insuficiente para segmentos NC discontinuos")?;
            let mut from = *initial;
            for point in points.iter() {
                full.push(point.decode(from));
                from = point.to_model_mm;
            }
            *self = Self::Full(full);
        }
        match self {
            Self::Full(segments) => segments.push(segment),
            Self::Continuous { .. } => unreachable!("Formato de segmentos NC"),
        }
        Ok(())
    }
}

#[derive(Debug)]
pub struct MaterialProgram {
    // El buffer es inmutable; un prefijo no puede leer el sufijo retenido.
    segments: Arc<SegmentStorage>,
    segment_count: usize,
    intervals: Vec<CutterInterval>,
    // Generated CAM: incoming link + own path. Cutter intervals remain independent.
    operation_ranges: Vec<std::ops::Range<usize>>,
}

impl MaterialProgram {
    /// Memoria de las asignaciones principales retenidas por un programa.
    /// No incluye el asignador ni el resto del estado de simulacion.
    pub fn retained_bytes(&self) -> usize {
        std::mem::size_of::<Self>()
            .saturating_add(std::mem::size_of::<SegmentStorage>())
            .saturating_add(self.segments.retained_bytes())
            .saturating_add(
                self.intervals
                    .capacity()
                    .saturating_mul(std::mem::size_of::<CutterInterval>()),
            )
            .saturating_add(
                self.operation_ranges
                    .capacity()
                    .saturating_mul(std::mem::size_of::<std::ops::Range<usize>>()),
            )
    }

    pub fn segments(&self) -> MaterialSegments<'_> {
        self.segments
            .view()
            .range(0..self.segment_count)
            .expect("Prefijo NC valido")
    }

    /// Vista de un prefijo CAM completo. Comparte las asignaciones grandes y
    /// recorta los limites de operacion y herramienta. No admite NC externo.
    /// retained_bytes sigue contando TODO el buffer retenido, no solo la vista.
    pub fn prefix(&self, completed: usize) -> Result<Self, String> {
        if completed == 0
            || completed > self.operation_ranges.len()
            || self.intervals.len() != self.operation_ranges.len()
        {
            return Err("Prefijo de programa CAM invalido".into());
        }
        let segment_count = self.operation_ranges[completed - 1].end;
        if segment_count > self.segment_count {
            return Err("Limite de prefijo CAM invalido".into());
        }
        Ok(Self {
            segments: Arc::clone(&self.segments),
            segment_count,
            intervals: self.intervals[..completed].to_vec(),
            operation_ranges: self.operation_ranges[..completed].to_vec(),
        })
    }
    pub fn intervals(&self) -> &[CutterInterval] {
        &self.intervals
    }
    /// Generated CAM operations own their incoming link, not their outgoing link.
    /// External NC has no CAM operation provenance: use its cutter intervals.
    pub fn operation_range(&self, index: usize) -> Option<std::ops::Range<usize>> {
        if self.operation_ranges.is_empty() {
            self.intervals.get(index).map(|span| span.range.clone())
        } else {
            self.operation_ranges.get(index).cloned()
        }
    }
    pub fn operation_count(&self) -> usize {
        if self.operation_ranges.is_empty() {
            self.intervals.len()
        } else {
            self.operation_ranges.len()
        }
    }
    pub fn into_parts(self) -> (Vec<CutSegment>, Vec<CutterInterval>) {
        let segments = match Arc::try_unwrap(self.segments) {
            Ok(SegmentStorage::Full(mut segments)) => {
                segments.truncate(self.segment_count);
                segments
            }
            Ok(storage) => storage.view().iter().take(self.segment_count).collect(),
            Err(shared) => shared.view().iter().take(self.segment_count).collect(),
        };
        (segments, self.intervals)
    }
}

/// Legacy single-cutter adapter: retain its rejection of T and M6.
/// Preserve every interpreted motion, including G0 and spindle-off motions.
pub fn segments_from_trace(
    trace: &NcTrace,
    to_model: impl FnMut([f64; 3]) -> Result<[f64; 3], String>,
) -> Result<Vec<CutSegment>, String> {
    Ok(convert_material_trace(trace, to_model, None, false, false)?
        .into_parts()
        .0)
}

/// Resolve geometry only on M6. A T selection alone never replaces the mounted
/// cutter. Initial modal T is not proof of a mounted cutter: the caller must
/// explicitly provide initial geometry if there are motions before the first M6.
/// Bindings refer to the specific generated NC, not library position or UUID.
pub fn material_program_from_trace(
    trace: &NcTrace,
    initial_cutter: Option<CutterSpec>,
    bindings: &[NcCutterBinding],
    to_model: impl FnMut([f64; 3]) -> Result<[f64; 3], String>,
) -> Result<MaterialProgram, String> {
    let mut table = std::collections::BTreeMap::new();
    if let Some(cutter) = initial_cutter {
        cutter.validate()?;
    }
    for binding in bindings {
        if !(1..=9999).contains(&binding.number) {
            return Err(format!("Numero T{} fuera de rango", binding.number));
        }
        binding.cutter.validate()?;
        if let Some(old) = table.insert(binding.number, binding.cutter) {
            if old != binding.cutter {
                return Err(format!(
                    "T{} tiene geometrias incompatibles",
                    binding.number
                ));
            }
        }
    }
    convert_material_trace(trace, to_model, Some((initial_cutter, &table)), false, true)
}

/// Generated CAM uses operation provenance, not controller tool-change events.
/// Interpret the exact final text here, so a trace from another program cannot
/// accidentally be paired with the recorded physical source-line spans.
/// Cutters must be supplied in the same order as the batch operations.
pub fn material_program_from_generated_batch(
    batch: &crate::nc_post::GeneratedBatchNc,
    cutters: &[CutterSpec],
    to_model: impl FnMut([f64; 3]) -> Result<[f64; 3], String>,
) -> Result<(NcTrace, MaterialProgram), String> {
    use crate::nc_contract::{NcDistanceMode, NcInitialState, NcUnits};
    let nc = batch.nc();
    let spans = batch.spans();
    if cutters.len() != spans.len() || spans.is_empty() {
        return Err("Geometrias CAM e intervalos NC no coinciden".into());
    }
    for cutter in cutters {
        cutter.validate()?;
    }
    let trace = crate::nc_interpreter::interpret_program(
        &nc.text,
        NcInitialState {
            position_work_mm: nc.required_first_move_position_work_mm,
            units: NcUnits::Millimeters,
            distance_mode: NcDistanceMode::Absolute,
            feed_mm_min: None,
            spindle_rpm: None,
            spindle_mode: NcSpindleMode::Stopped,
            tool_number: None,
        },
    )
    .map_err(|error| error.to_string())?;
    let mut program = convert_material_trace(&trace, to_model, None, true, true)?;
    let mut cursor = 0usize;
    let mut previous_end = 0usize;
    program
        .operation_ranges
        .try_reserve_exact(spans.len())
        .map_err(|_| "Memoria insuficiente para limites de operaciones CAM")?;
    program
        .intervals
        .try_reserve_exact(spans.len())
        .map_err(|_| "Memoria insuficiente para intervalos CAM")?;
    for (index, span) in spans.iter().enumerate() {
        if span.operation_index != index
            || span.lines.start < previous_end
            || span.lines.start == 0
            || span.lines.is_empty()
            || span.motion_count == 0
        {
            return Err("Procedencia NC de operaciones invalida".into());
        }
        let end = cursor
            .checked_add(span.motion_count)
            .ok_or("Intervalo NC fuera de rango")?;
        let movements = program
            .segments()
            .range(cursor..end)
            .ok_or("Faltan movimientos NC de la operacion")?;
        if movements
            .iter()
            .any(|m| !span.lines.contains(&(m.nc_line as usize)))
        {
            return Err("Movimientos NC fuera de su operacion de origen".into());
        }
        if span.own_motion_count == 0 || span.own_motion_count > span.motion_count {
            return Err("Limite de mecanizado NC invalido".into());
        }
        // La entrada se ejecuta tras preparar la herramienta de destino.
        // El limite de material sigue estando antes de la entrada siguiente.
        program.operation_ranges.push(cursor..end);
        program.intervals.push(CutterInterval {
            range: cursor..end,
            number: None,
            cutter: cutters[index],
        });
        cursor = end;
        previous_end = span.lines.end;
    }
    if cursor != program.segments().len() || cursor != nc.cam_move_count {
        return Err("Hay movimientos NC sin procedencia CAM".into());
    }
    Ok((trace, program))
}

fn convert_material_trace(
    trace: &NcTrace,
    mut to_model: impl FnMut([f64; 3]) -> Result<[f64; 3], String>,
    tools: Option<(
        Option<CutterSpec>,
        &std::collections::BTreeMap<u32, CutterSpec>,
    )>,
    use_cam_provenance: bool,
    compact: bool,
) -> Result<MaterialProgram, String> {
    trace.validate().map_err(|error| error.to_string())?;
    let mut spindle_on = trace.initial.spindle_mode != NcSpindleMode::Stopped;
    let motion_count = trace
        .events
        .iter()
        .filter(|event| matches!(event.kind, NcEventKind::Motion(_)))
        .count();
    if motion_count > MAX_SIM_MOVES {
        return Err("Los segmentos NC superan el presupuesto de 1 GiB de simulacion".into());
    }
    let mut segments = SegmentStorage::new(motion_count, compact)?;
    let mut intervals: Vec<CutterInterval> = Vec::new();
    let mut selected = trace.initial.tool_number;
    let mut active = tools.and_then(|(initial, _)| initial.map(|c| (None, c)));
    for event in &trace.events {
        match event.kind {
            NcEventKind::Spindle(mode) => spindle_on = mode != NcSpindleMode::Stopped,
            NcEventKind::SelectTool(_) | NcEventKind::ToolChange(_) if use_cam_provenance => {}
            NcEventKind::SelectTool(number) => {
                if tools.is_none() {
                    return Err(format!(
                        "Linea {}: cambio de herramienta no soportado en simulacion mono-herramienta",
                        event.source_line
                    ));
                }
                selected = Some(number);
            }
            NcEventKind::ToolChange(number) => {
                let Some((_, table)) = tools else {
                    return Err(format!(
                        "Linea {}: cambio de herramienta no soportado en simulacion mono-herramienta",
                        event.source_line
                    ));
                };
                if selected != Some(number) {
                    return Err(format!(
                        "Linea {}: M6 no coincide con T seleccionado",
                        event.source_line
                    ));
                }
                let cutter = *table.get(&number).ok_or_else(|| {
                    format!(
                        "Linea {}: herramienta T{} sin geometria",
                        event.source_line, number
                    )
                })?;
                active = Some((Some(number), cutter));
            }
            NcEventKind::Motion(motion) => {
                if segments.len() >= MAX_SIM_MOVES {
                    return Err(
                        "Los segmentos NC superan el presupuesto de 1 GiB de simulacion".into(),
                    );
                }
                let from_model_mm = to_model(motion.from_work_mm)?;
                let to_model_mm = to_model(motion.to_work_mm)?;
                if !from_model_mm
                    .iter()
                    .chain(to_model_mm.iter())
                    .all(|v| v.is_finite())
                {
                    return Err(format!(
                        "Linea {}: coordenadas no finitas",
                        event.source_line
                    ));
                }
                if tools.is_some() {
                    let (number, cutter) = active.ok_or_else(|| {
                        format!(
                            "Linea {}: movimiento sin herramienta activa conocida",
                            event.source_line
                        )
                    })?;
                    let index = segments.len();
                    if let Some(last) = intervals
                        .last_mut()
                        .filter(|last| last.number == number && last.cutter == cutter)
                    {
                        last.range.end = index + 1;
                    } else {
                        intervals
                            .try_reserve(1)
                            .map_err(|_| "Memoria insuficiente para intervalos de herramienta")?;
                        intervals.push(CutterInterval {
                            range: index..index + 1,
                            number,
                            cutter,
                        });
                    }
                }
                segments.push(
                    CutSegment {
                        from_model_mm,
                        to_model_mm,
                        spindle_on,
                        rapid: motion.kind == NcMotionKind::Rapid,
                        nc_line: u32::try_from(event.source_line).map_err(|_| {
                            format!(
                                "Linea {}: numero de linea NC fuera de rango",
                                event.source_line
                            )
                        })?,
                    },
                    motion_count,
                )?;
            }
            _ => {}
        }
    }
    Ok(MaterialProgram {
        segment_count: segments.len(),
        segments: Arc::new(segments),
        intervals,
        operation_ranges: Vec::new(),
    })
}

/// Cambio cronologico de una muestra. El historial guarda valores anteriores
/// para el rebobinado exacto respecto de ESTA discretizacion, no de la CNC.
#[derive(Clone, Copy, Debug)]
struct HeightChange {
    at: f64,
    index: u32,
    before: f32,
    after: f32,
}

/// Historial cronologico con bloques pequenos: la RAM se consume por demanda.
/// Nunca guarda copias completas del bruto por movimiento.
const HISTORY_CHUNK_SIZE: usize = 4096;
const MIB: usize = 1024 * 1024;
const DEFAULT_HISTORY_BUDGET_MIB: usize = 256;

#[derive(Debug)]
struct ChangeLog {
    blocks: Vec<Vec<HeightChange>>,
    len: usize,
    max_entries: usize,
    budget_bytes: usize,
}

impl ChangeLog {
    fn new(budget_mib: usize) -> Result<Self, String> {
        if !matches!(budget_mib, 128 | 256 | 512) {
            return Err("Presupuesto de RAM no valido: elige 128, 256 o 512 MiB".into());
        }
        let budget_bytes = budget_mib
            .checked_mul(MIB)
            .ok_or("Presupuesto de RAM fuera de rango")?;
        Ok(Self {
            blocks: Vec::new(),
            len: 0,
            max_entries: budget_bytes / std::mem::size_of::<HeightChange>(),
            budget_bytes,
        })
    }

    fn push(&mut self, change: HeightChange) -> Result<(), String> {
        if self.len >= self.max_entries {
            return Err(
                "Presupuesto RAM del historial agotado. Aumenta el limite o baja resolucion".into(),
            );
        }
        if self.len.is_multiple_of(HISTORY_CHUNK_SIZE) {
            self.blocks
                .try_reserve(1)
                .map_err(|_| "No se pudo ampliar el indice del historial")?;
            let mut block = Vec::new();
            let capacity = (self.max_entries - self.len).min(HISTORY_CHUNK_SIZE);
            block
                .try_reserve_exact(capacity)
                .map_err(|_| "Sin RAM suficiente para un bloque del historial")?;
            self.blocks.push(block);
        }
        self.blocks
            .last_mut()
            .ok_or("Bloque de historial ausente")?
            .push(change);
        self.len += 1;
        Ok(())
    }

    fn get(&self, index: usize) -> HeightChange {
        self.blocks[index / HISTORY_CHUNK_SIZE][index % HISTORY_CHUNK_SIZE]
    }

    fn allocated_bytes(&self) -> usize {
        self.blocks
            .iter()
            .map(|block| block.capacity() * std::mem::size_of::<HeightChange>())
            .sum()
    }
}

#[derive(Debug)]
pub struct MaterialHeightfield {
    pub stock: StockBox,
    pub cells: [usize; 2],
    /// Alturas respecto a Z minima del bruto: preserva precision con STL desplazados.
    heights: Vec<f32>,
    history: ChangeLog,
    cursor: usize,
    pub total_moves: usize,
    pub rapid_cut_moves: usize,
    removed_mm3: f64,
    top_rel: f32,
}

impl MaterialHeightfield {
    /// Mantener la API anterior para tests y clientes que usan el limite por defecto.
    pub fn simulate(
        stock: StockBox,
        cutter: CutterSpec,
        resolution: usize,
        segments: &[CutSegment],
        cancelled: &AtomicBool,
        completed_moves: &AtomicUsize,
    ) -> Result<Self, String> {
        Self::simulate_with_budget(
            stock,
            cutter,
            resolution,
            DEFAULT_HISTORY_BUDGET_MIB,
            segments,
            cancelled,
            completed_moves,
        )
    }

    pub fn simulate_with_budget(
        stock: StockBox,
        cutter: CutterSpec,
        resolution: usize,
        budget_mib: usize,
        segments: &[CutSegment],
        cancelled: &AtomicBool,
        completed_moves: &AtomicUsize,
    ) -> Result<Self, String> {
        stock.validate()?;
        cutter.validate()?;
        if !(128..=1024).contains(&resolution) || segments.len() > MAX_DENSE_SIM_MOVES {
            return Err("Resolucion fuera de 128..1024 o demasiados movimientos NC".into());
        }
        let side = stock.size_mm[0].max(stock.size_mm[1]);
        let cells: [usize; 2] = std::array::from_fn(|i| {
            ((stock.size_mm[i] / side * resolution as f64).ceil() as usize).clamp(2, resolution)
        });
        let count = cells[0]
            .checked_mul(cells[1])
            .ok_or("Demasiadas muestras XY")?;
        let top_rel = stock.size_mm[2] as f32;
        let mut heights = vec![top_rel; count];
        let mut history = ChangeLog::new(budget_mib)?;
        let mut rapid_cut_moves = 0;
        let dx = stock.size_mm[0] / (cells[0] - 1) as f64;
        let dy = stock.size_mm[1] / (cells[1] - 1) as f64;
        let step = dx.min(dy) * 0.5;
        let mut sweep_samples = 0usize;
        completed_moves.store(0, Ordering::Relaxed);
        for (move_index, segment) in segments.iter().enumerate() {
            if cancelled.load(Ordering::Relaxed) {
                return Err("Simulacion cancelada".into());
            }
            let delta: [f64; 3] =
                std::array::from_fn(|axis| segment.to_model_mm[axis] - segment.from_model_mm[axis]);
            if !delta.iter().all(|v| v.is_finite()) {
                return Err(format!(
                    "Linea {}: movimiento fuera del rango numerico",
                    segment.nc_line
                ));
            }
            // El paso incluye Z: las entradas verticales y rampas no se omiten.
            let length = delta.iter().map(|v| v * v).sum::<f64>().sqrt();
            if !length.is_finite() {
                return Err("Longitud NC fuera de rango".into());
            }
            if !segment.spindle_on || !Self::intersects_stock(stock, cutter, segment) {
                completed_moves.store(move_index + 1, Ordering::Relaxed);
                continue;
            }
            let required = (length / step).ceil();
            if !required.is_finite() || required > MAX_SWEEP_SAMPLES as f64 {
                return Err(format!(
                    "Linea {}: barrido demasiado largo para la resolucion",
                    segment.nc_line
                ));
            }
            let steps = (required as usize).max(1);
            sweep_samples = sweep_samples
                .checked_add(steps + 1)
                .ok_or("Muestras desbordadas")?;
            if sweep_samples > MAX_SWEEP_SAMPLES {
                return Err(
                    "Presupuesto de barrido superado; baja la resolucion o divide el programa"
                        .into(),
                );
            }
            let mut rapid_removed = false;
            for s in 0..=steps {
                if cancelled.load(Ordering::Relaxed) {
                    return Err("Simulacion cancelada".into());
                }
                let fraction = s as f64 / steps as f64;
                let tip: [f64; 3] = std::array::from_fn(|axis| {
                    segment.from_model_mm[axis] + delta[axis] * fraction
                });
                let stamp = move_index as f64 + fraction.max(1.0e-9);
                let changed =
                    Self::apply_tip(&mut heights, &mut history, stock, cells, cutter, tip, stamp)?;
                rapid_removed |= changed;
            }
            if segment.rapid && rapid_removed {
                rapid_cut_moves += 1;
            }
            completed_moves.store(move_index + 1, Ordering::Relaxed);
        }
        Ok(Self {
            stock,
            cells,
            heights: vec![top_rel; count],
            history,
            cursor: 0,
            total_moves: segments.len(),
            rapid_cut_moves,
            removed_mm3: 0.0,
            top_rel,
        })
    }

    fn intersects_stock(stock: StockBox, cutter: CutterSpec, seg: &CutSegment) -> bool {
        let radius = cutter.diameter_mm * 0.5;
        (0..3).all(|axis| {
            let below = if axis == 2 { 0.0 } else { radius };
            let above = if axis == 2 {
                cutter.cutting_length_mm
            } else {
                radius
            };
            let low = seg.from_model_mm[axis].min(seg.to_model_mm[axis]) - below;
            let high = seg.from_model_mm[axis].max(seg.to_model_mm[axis]) + above;
            low <= stock.min_mm[axis] + stock.size_mm[axis] && high >= stock.min_mm[axis]
        })
    }

    fn apply_tip(
        heights: &mut [f32],
        history: &mut ChangeLog,
        stock: StockBox,
        cells: [usize; 2],
        cutter: CutterSpec,
        tip: [f64; 3],
        at: f64,
    ) -> Result<bool, String> {
        let radius = cutter.diameter_mm * 0.5;
        if tip[2] >= stock.min_mm[2] + stock.size_mm[2]
            || tip[2] + cutter.cutting_length_mm <= stock.min_mm[2]
        {
            return Ok(false);
        }
        let [nx, ny] = cells;
        let spacing = [
            stock.size_mm[0] / (nx - 1) as f64,
            stock.size_mm[1] / (ny - 1) as f64,
        ];
        let low = [tip[0] - radius, tip[1] - radius];
        let high = [tip[0] + radius, tip[1] + radius];
        if (0..2).any(|axis| {
            high[axis] < stock.min_mm[axis] || low[axis] > stock.min_mm[axis] + stock.size_mm[axis]
        }) {
            return Ok(false);
        }
        let bounds = [nx, ny];
        let lo: [usize; 2] = std::array::from_fn(|axis| {
            (((low[axis] - stock.min_mm[axis]) / spacing[axis]).floor() as isize)
                .clamp(0, bounds[axis] as isize - 1) as usize
        });
        let hi: [usize; 2] = std::array::from_fn(|axis| {
            (((high[axis] - stock.min_mm[axis]) / spacing[axis]).ceil() as isize)
                .clamp(0, bounds[axis] as isize - 1) as usize
        });
        let mut changed = false;
        for iy in lo[1]..=hi[1] {
            let y = stock.min_mm[1] + iy as f64 * spacing[1];
            let dy = y - tip[1];
            for ix in lo[0]..=hi[0] {
                let x = stock.min_mm[0] + ix as f64 * spacing[0];
                let dx = x - tip[0];
                let Some(bottom) = cutter.bottom_at_radius(dx * dx + dy * dy) else {
                    continue;
                };
                let new_rel =
                    ((tip[2] + bottom - stock.min_mm[2]).clamp(0.0, stock.size_mm[2])) as f32;
                let index = iy * nx + ix;
                let old_rel = heights[index];
                if new_rel < old_rel {
                    history.push(HeightChange {
                        at,
                        index: index as u32,
                        before: old_rel,
                        after: new_rel,
                    })?;
                    heights[index] = new_rel;
                    changed = true;
                }
            }
        }
        Ok(changed)
    }

    /// Avance y retroceso sobre el mismo historial ordenado por G-code interpretado.
    pub fn seek(&mut self, playhead: f64) {
        let target = if playhead.is_finite() {
            playhead.clamp(0.0, self.total_moves as f64)
        } else {
            0.0
        };
        let cell_area = self.stock.size_mm[0] * self.stock.size_mm[1]
            / ((self.cells[0] - 1) * (self.cells[1] - 1)) as f64;
        while self.cursor < self.history.len && self.history.get(self.cursor).at <= target {
            let event = self.history.get(self.cursor);
            self.heights[event.index as usize] = event.after;
            self.removed_mm3 += (event.before - event.after) as f64 * cell_area;
            self.cursor += 1;
        }
        while self.cursor > 0 && self.history.get(self.cursor - 1).at > target {
            self.cursor -= 1;
            let event = self.history.get(self.cursor);
            self.heights[event.index as usize] = event.before;
            self.removed_mm3 -= (event.before - event.after) as f64 * cell_area;
        }
        if self.cursor == 0 {
            self.removed_mm3 = 0.0;
        }
    }

    pub fn height_at(&self, ix: usize, iy: usize) -> f64 {
        self.stock.min_mm[2] + self.heights[iy * self.cells[0] + ix] as f64
    }

    pub fn is_cut(&self, ix: usize, iy: usize) -> bool {
        self.heights[iy * self.cells[0] + ix] < self.top_rel
    }

    pub fn removed_mm3(&self) -> f64 {
        self.removed_mm3.max(0.0)
    }
    pub fn history_len(&self) -> usize {
        self.history.len
    }
    pub fn history_memory_bytes(&self) -> usize {
        self.history.allocated_bytes()
    }
    pub fn history_budget_mib(&self) -> usize {
        self.history.budget_bytes / MIB
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        nc_contract::{NcDistanceMode, NcInitialState, NcUnits},
        nc_interpreter::interpret_program,
    };
    fn stock() -> StockBox {
        StockBox {
            min_mm: [0.0, 0.0, 0.0],
            size_mm: [10.0, 10.0, 5.0],
        }
    }
    fn tool(shape: CutterShape) -> CutterSpec {
        CutterSpec {
            shape,
            diameter_mm: 3.0,
            cutting_length_mm: 4.0,
        }
    }
    fn cut() -> [CutSegment; 1] {
        [CutSegment {
            from_model_mm: [2.0, 5.0, 2.0],
            to_model_mm: [8.0, 5.0, 2.0],
            spindle_on: true,
            rapid: false,
            nc_line: 8,
        }]
    }
    fn run(shape: CutterShape) -> MaterialHeightfield {
        MaterialHeightfield::simulate(
            stock(),
            tool(shape),
            128,
            &cut(),
            &AtomicBool::new(false),
            &AtomicUsize::new(0),
        )
        .unwrap()
    }
    fn interval_trace(text: &str, selected: Option<u32>) -> NcTrace {
        interpret_program(
            text,
            NcInitialState {
                position_work_mm: [0.0, 0.0, 10.0],
                units: NcUnits::Millimeters,
                distance_mode: NcDistanceMode::Absolute,
                feed_mm_min: None,
                spindle_rpm: None,
                spindle_mode: NcSpindleMode::Stopped,
                tool_number: selected,
            },
        )
        .unwrap()
    }

    fn interval_bindings() -> [NcCutterBinding; 2] {
        [
            NcCutterBinding {
                number: 1,
                cutter: tool(CutterShape::Flat),
            },
            NcCutterBinding {
                number: 2,
                cutter: tool(CutterShape::Ball),
            },
        ]
    }

    #[test]
    fn material_intervals_preserve_preselection_links_and_return_to_tool() {
        let trace = interval_trace(
            "G21\nG90\nG94\nT1 M6\nS8000 M3\nG1 X1 F600\nT2\nM5\nG0 X2\nM6\nG0 X3\nT1 M6\nG1 X4 F600\nM30\n",
            None,
        );
        let bindings = interval_bindings();
        let p = material_program_from_trace(&trace, None, &bindings, |xyz| {
            Ok([xyz[0] + 10.0, xyz[1], xyz[2]])
        })
        .unwrap();
        assert_eq!(p.segments().len(), 4);
        assert_eq!(
            p.intervals(),
            &[
                CutterInterval {
                    range: 0..2,
                    number: Some(1),
                    cutter: bindings[0].cutter
                },
                CutterInterval {
                    range: 2..3,
                    number: Some(2),
                    cutter: bindings[1].cutter
                },
                CutterInterval {
                    range: 3..4,
                    number: Some(1),
                    cutter: bindings[0].cutter
                },
            ]
        );
        assert!(p.segments().at(0).spindle_on);
        assert!(p.segments().at(1).rapid && !p.segments().at(1).spindle_on);
        assert_eq!(p.segments().at(1).nc_line, 9);
        assert_eq!(p.segments().at(0).from_model_mm, [10.0, 0.0, 10.0]);
        assert_eq!(p.segments().at(3).to_model_mm, [14.0, 0.0, 10.0]);
        assert!(segments_from_trace(&trace, Ok).is_err());
    }

    #[test]
    fn material_intervals_require_explicit_initial_mounted_geometry() {
        let trace = interval_trace("G21\nG90\nG0 X1\nM6\nG0 X2\nM30\n", Some(2));
        let bindings = interval_bindings();
        assert!(material_program_from_trace(&trace, None, &bindings, Ok).is_err());
        let p =
            material_program_from_trace(&trace, Some(bindings[0].cutter), &bindings, Ok).unwrap();
        assert_eq!(
            p.intervals()[0],
            CutterInterval {
                range: 0..1,
                number: None,
                cutter: bindings[0].cutter
            }
        );
        assert_eq!(
            p.intervals()[1],
            CutterInterval {
                range: 1..2,
                number: Some(2),
                cutter: bindings[1].cutter
            }
        );
    }

    #[test]
    fn material_intervals_merge_repeated_changes_and_skip_empty_ranges() {
        let trace = interval_trace(
            "G21\nG90\nT1 M6\nG0 X1\nT2 M6\nT1 M6\nG0 X2\nT1 M6\nG0 X3\nT2 M6\nM30\n",
            None,
        );
        let bindings = interval_bindings();
        let p = material_program_from_trace(&trace, None, &bindings, Ok).unwrap();
        assert_eq!(
            p.intervals(),
            &[CutterInterval {
                range: 0..3,
                number: Some(1),
                cutter: bindings[0].cutter
            }]
        );
        let empty = interval_trace("T1 M6\nM30\n", None);
        let p = material_program_from_trace(&empty, None, &bindings, Ok).unwrap();
        assert!(p.segments().is_empty() && p.intervals().is_empty());
    }

    #[test]
    fn material_intervals_reject_missing_conflicting_and_invalid_geometry() {
        let trace = interval_trace("G21\nG90\nT2 M6\nG0 X1\nM30\n", None);
        let bindings = interval_bindings();
        assert!(material_program_from_trace(&trace, None, &bindings[..1], Ok).is_err());
        let conflict = [
            bindings[0],
            NcCutterBinding {
                number: 1,
                cutter: bindings[1].cutter,
            },
            bindings[1],
        ];
        assert!(material_program_from_trace(&trace, None, &conflict, Ok).is_err());
        let invalid = [NcCutterBinding {
            number: 2,
            cutter: CutterSpec {
                diameter_mm: 0.0,
                ..bindings[1].cutter
            },
        }];
        assert!(material_program_from_trace(&trace, None, &invalid, Ok).is_err());
        let mut malformed = trace.clone();
        for event in &mut malformed.events {
            if matches!(event.kind, NcEventKind::ToolChange(_)) {
                event.kind = NcEventKind::ToolChange(1);
            }
        }
        assert!(material_program_from_trace(&malformed, None, &bindings, Ok).is_err());
    }

    #[test]
    fn material_intervals_single_tool_matches_legacy_conversion() {
        let trace = interval_trace("G21\nG90\nG0 X1\nG1 X2 F600\nM30\n", None);
        let cutter = tool(CutterShape::Flat);
        let p = material_program_from_trace(&trace, Some(cutter), &[], Ok).unwrap();
        assert_eq!(
            p.segments().iter().collect::<Vec<_>>(),
            segments_from_trace(&trace, Ok).unwrap()
        );
        assert_eq!(
            p.intervals(),
            &[CutterInterval {
                range: 0..2,
                number: None,
                cutter
            }]
        );
        assert!(
            material_program_from_trace(&trace, Some(cutter), &[], |_| Ok([f64::NAN, 0.0, 0.0]))
                .is_err()
        );
        assert!(
            material_program_from_trace(
                &trace,
                Some(cutter),
                &[],
                |_| Err("transformacion".into())
            )
            .is_err()
        );
    }

    #[test]
    fn change_log_uses_bounded_chunks_and_keeps_event_order() {
        let mut log = ChangeLog::new(256).unwrap();
        for i in 0..(HISTORY_CHUNK_SIZE + 3) {
            log.push(HeightChange {
                at: i as f64,
                index: i as u32,
                before: 5.0,
                after: 2.0,
            })
            .unwrap();
        }
        assert_eq!(log.blocks.len(), 2);
        assert_eq!(log.len, HISTORY_CHUNK_SIZE + 3);
        assert_eq!(
            log.get(HISTORY_CHUNK_SIZE + 2).index,
            (HISTORY_CHUNK_SIZE + 2) as u32
        );
        assert_eq!(
            log.allocated_bytes(),
            2 * HISTORY_CHUNK_SIZE * std::mem::size_of::<HeightChange>()
        );
        assert!(ChangeLog::new(64).is_err());
        assert!(ChangeLog::new(1024).is_err());
    }
    #[test]
    fn flat_cut_produces_a_visible_continuous_channel() {
        let mut field = run(CutterShape::Flat);
        assert!(field.history_len() > 0);
        assert_eq!(field.height_at(64, 64), 5.0);
        field.seek(1.0);
        assert!(field.height_at(64, 64) <= 2.0 + 1.0e-3);
        assert!(field.removed_mm3() > 0.0);
        field.seek(0.0);
        assert_eq!(field.height_at(64, 64), 5.0);
        assert_eq!(field.removed_mm3(), 0.0);
    }
    #[test]
    fn ball_has_rounder_profile_than_flat() {
        let mut flat = run(CutterShape::Flat);
        let mut ball = run(CutterShape::Ball);
        flat.seek(1.0);
        ball.seek(1.0);
        // El centro del barrido es 2 mm; lejos del eje, la esfera quita menos.
        assert!(flat.height_at(64, 76) < ball.height_at(64, 76));
        assert!(flat.removed_mm3() > ball.removed_mm3());
    }
    #[test]
    fn cut_is_continuous_along_each_nc_segment_and_rewinds() {
        let mut field = run(CutterShape::Flat);
        field.seek(0.25);
        assert!(field.height_at(35, 64) < 5.0);
        assert_eq!(field.height_at(110, 64), 5.0);
        field.seek(1.0);
        assert!(field.height_at(96, 64) < 5.0);
        field.seek(0.0);
        assert!(!field.is_cut(64, 64));
    }
    #[test]
    fn spindle_off_does_not_fake_cutting_and_g0_rapid_removal_is_flagged() {
        let mut off = cut();
        off[0].spindle_on = false;
        let v = MaterialHeightfield::simulate(
            stock(),
            tool(CutterShape::Flat),
            128,
            &off,
            &AtomicBool::new(false),
            &AtomicUsize::new(0),
        )
        .unwrap();
        assert_eq!(v.history_len(), 0);
        let mut fast = cut();
        fast[0].rapid = true;
        let v = MaterialHeightfield::simulate(
            stock(),
            tool(CutterShape::Flat),
            128,
            &fast,
            &AtomicBool::new(false),
            &AtomicUsize::new(0),
        )
        .unwrap();
        assert_eq!(v.rapid_cut_moves, 1);
    }
    #[test]
    fn coordinates_with_large_offsets_preserve_surface_detail() {
        let s = StockBox {
            min_mm: [1.0e9, 1.0e9, 1.0e9],
            size_mm: [10.0, 10.0, 5.0],
        };
        let seg = [CutSegment {
            from_model_mm: [1.0e9 + 2.0, 1.0e9 + 5.0, 1.0e9 + 2.0],
            to_model_mm: [1.0e9 + 8.0, 1.0e9 + 5.0, 1.0e9 + 2.0],
            spindle_on: true,
            rapid: false,
            nc_line: 2,
        }];
        let mut result = MaterialHeightfield::simulate(
            s,
            tool(CutterShape::Flat),
            128,
            &seg,
            &AtomicBool::new(false),
            &AtomicUsize::new(0),
        )
        .unwrap();
        result.seek(1.0);
        assert!((result.height_at(64, 64) - (1.0e9 + 2.0)).abs() < 0.01);
    }
    #[test]
    fn nc_interpreter_is_the_source_of_segments() {
        let text = "G21\nG90\nG94\nS8000 M3\nF600 G1 X8 Y5 Z2\nM5\nM30\n";
        let initial = NcInitialState {
            position_work_mm: [2.0, 5.0, 2.0],
            units: NcUnits::Millimeters,
            distance_mode: NcDistanceMode::Absolute,
            feed_mm_min: None,
            spindle_rpm: None,
            spindle_mode: NcSpindleMode::Stopped,
            tool_number: None,
        };
        let trace = interpret_program(text, initial).unwrap();
        let segs = segments_from_trace(&trace, Ok).unwrap();
        assert_eq!(segs.len(), 1);
        assert!(segs[0].spindle_on);
        assert_eq!(segs[0].nc_line, 5);
    }
    #[test]
    fn cut_segment_compact_line_preserves_coordinates_and_checks_range() {
        #[cfg(target_pointer_width = "64")]
        assert_eq!(std::mem::size_of::<CutSegment>(), 56);
        let mut trace = interval_trace("G21 G90 G94\nG0 X1\nM30\n", None);
        // A synthetically large source line checks the conversion boundary;
        // real interpreted programs are limited to 512 MiB of NC text.
        for event in &mut trace.events {
            event.source_line = u32::MAX as usize;
        }
        let segments = segments_from_trace(&trace, Ok).unwrap();
        assert_eq!(segments.len(), 1);
        assert_eq!(segments[0].nc_line, u32::MAX);
        assert_eq!(
            segments[0].from_model_mm.map(f64::to_bits),
            [0.0_f64, 0.0, 10.0].map(f64::to_bits)
        );
        assert_eq!(
            segments[0].to_model_mm.map(f64::to_bits),
            [1.0_f64, 0.0, 10.0].map(f64::to_bits)
        );
        assert!(segments[0].rapid);
        assert!(!segments[0].spindle_on);
        if let Ok(line) = usize::try_from(u64::from(u32::MAX) + 1) {
            for event in &mut trace.events {
                event.source_line = line;
            }
            assert!(
                segments_from_trace(&trace, Ok)
                    .unwrap_err()
                    .contains("fuera de rango")
            );
        }
    }

    fn provenance_batch(with_m6: bool) -> crate::nc_post::GeneratedBatchNc {
        provenance_batch_count(with_m6, 2)
    }

    fn provenance_batch_count(with_m6: bool, count: usize) -> crate::nc_post::GeneratedBatchNc {
        use crate::cam_contract::ConfiguredCuttingConditions;
        use crate::nc_post::{
            PostBatchOperation, PostMove, PostProcessorProfile, PostToolChange,
            generate_batch_program_with_provenance,
        };
        use crate::toolpath_links::PlannedMoveKind;
        let make = |x: f64, z: f64| {
            [
                PostMove {
                    kind: PlannedMoveKind::Approach,
                    from_work_mm: [x, 5.0, 8.0],
                    to_work_mm: [x, 5.0, z],
                    pass_index: 0,
                    feed_mm_min: None,
                    stop_after: false,
                },
                PostMove {
                    kind: PlannedMoveKind::Retract,
                    from_work_mm: [x, 5.0, z],
                    to_work_mm: [x, 5.0, 8.0],
                    pass_index: 0,
                    feed_mm_min: None,
                    stop_after: false,
                },
            ]
        };
        let a = make(2.0, 3.0);
        let b = make(8.0, 2.0);
        let conditions = ConfiguredCuttingConditions {
            feed_mm_min: 100.0,
            spindle_rpm: 8000.0,
        };
        let mut profile = PostProcessorProfile::grbl_3axis_mm();
        if with_m6 {
            profile.tool_change = PostToolChange::M6;
        }
        generate_batch_program_with_provenance(
            &profile,
            &[
                PostBatchOperation {
                    moves_work_mm: &a,
                    conditions,
                    tool_number: with_m6.then_some(1),
                    clearance_z_work_mm: 8.0,
                },
                PostBatchOperation {
                    moves_work_mm: &b,
                    conditions,
                    tool_number: with_m6.then_some(2),
                    clearance_z_work_mm: 8.0,
                },
            ][..count],
        )
        .unwrap()
    }

    #[test]
    fn shared_material_prefix_matches_independently_generated_nc() {
        let cutters = [tool(CutterShape::Flat), tool(CutterShape::Ball)];
        for with_m6 in [false, true] {
            let full_nc = provenance_batch(with_m6);
            let prefix_nc = provenance_batch_count(with_m6, 1);
            let (full_trace, full) =
                material_program_from_generated_batch(&full_nc, &cutters, Ok).unwrap();
            let (short_trace, short) =
                material_program_from_generated_batch(&prefix_nc, &cutters[..1], Ok).unwrap();
            let prefix = full.prefix(1).unwrap();
            assert!(Arc::ptr_eq(&prefix.segments, &full.segments));
            assert!(prefix.segments().iter().eq(short.segments().iter()));
            assert!(matches!(&*full.segments, SegmentStorage::Continuous { .. }));
            assert_eq!(prefix.intervals(), short.intervals());
            assert_eq!(prefix.operation_count(), 1);
            assert_eq!(prefix.operation_range(1), None);
            assert!(prefix.prefix(2).is_err());
            assert!(full.prefix(0).is_err());
            assert!(full.prefix(3).is_err());
            let a = full_trace
                .events
                .iter()
                .filter(|e| matches!(e.kind, NcEventKind::Motion(_)))
                .take(short.segments().len());
            let b = short_trace
                .events
                .iter()
                .filter(|e| matches!(e.kind, NcEventKind::Motion(_)));
            assert!(a.eq(b));
            let (segments, intervals) = prefix.into_parts();
            assert!(segments.iter().copied().eq(short.segments().iter()));
            assert_eq!(intervals.as_slice(), short.intervals());
            assert_eq!(full.operation_count(), 2);
        }
    }

    #[test]
    fn compact_material_views_preserve_bits_and_fallback_for_discontinuity() {
        let trace = interval_trace(
            "G21 G90 G94\nS8000 M3\nF600 G1 X1\nG1 X2\nM5\nG0 Z9\nM30\n",
            None,
        );
        let mut count = 0;
        let raw = convert_material_trace(&trace, Ok, None, false, false).unwrap();
        let packed = convert_material_trace(&trace, Ok, None, false, true).unwrap();
        assert_eq!(std::mem::size_of::<StoredCutSegment>(), 32);
        assert!(matches!(
            &*packed.segments,
            SegmentStorage::Continuous { .. }
        ));
        assert_eq!(packed.segments().payload_bytes(), 3 * 32);
        for (actual, expected) in packed.segments().iter().zip(raw.segments().iter()) {
            assert_eq!(actual, expected);
            assert_eq!(
                actual.from_model_mm.map(f64::to_bits),
                expected.from_model_mm.map(f64::to_bits)
            );
            assert_eq!(
                actual.to_model_mm.map(f64::to_bits),
                expected.to_model_mm.map(f64::to_bits)
            );
            count += 1;
        }
        assert_eq!(count, 3);
        for start in 0..=3 {
            let view = packed.segments().range(start..3).unwrap();
            assert!(view.iter().eq(raw.segments().iter().skip(start)));
            assert!(view.get(view.len()).is_none());
        }
        assert!(packed.segments().range(0..4).is_none());
        assert!(packed.segments().range(2..1).is_none());
        let convert = || {
            let mut calls = 0;
            move |mut xyz: [f64; 3]| -> Result<[f64; 3], String> {
                calls += 1;
                xyz[0] += calls as f64 * 0.125;
                Ok(xyz)
            }
        };
        let full = convert_material_trace(&trace, convert(), None, false, false).unwrap();
        let fallback = convert_material_trace(&trace, convert(), None, false, true).unwrap();
        assert!(matches!(&*fallback.segments, SegmentStorage::Full(_)));
        assert!(fallback.segments().iter().eq(full.segments().iter()));
    }

    #[test]
    fn generated_cam_tools_are_independent_of_m6() {
        let cutters = [tool(CutterShape::Flat), tool(CutterShape::Ball)];
        let without = provenance_batch(false);
        let with = provenance_batch(true);
        let (_, a) = material_program_from_generated_batch(&without, &cutters, Ok).unwrap();
        let (_, b) = material_program_from_generated_batch(&with, &cutters, Ok).unwrap();
        assert_eq!(a.intervals(), b.intervals());
        assert_eq!(a.intervals()[0].range, 0..2);
        assert_eq!(a.intervals()[1].range, 2..5);
        assert_eq!(a.operation_range(0), Some(0..2));
        assert_eq!(a.operation_range(1), Some(2..5));
        assert_eq!(a.operation_range(0), b.operation_range(0));
        assert_eq!(a.operation_range(1), b.operation_range(1));
        assert_eq!(a.intervals()[0].cutter, cutters[0]);
        assert_eq!(a.intervals()[1].cutter, cutters[1]);
        for (x, y) in a.segments().iter().zip(b.segments().iter()) {
            assert_eq!(x.from_model_mm, y.from_model_mm);
            assert_eq!(x.to_model_mm, y.to_model_mm);
            assert_eq!(x.rapid, y.rapid);
        }
        use crate::sparse_material::{SparseConfig, SparseMaterial};
        let cfg = SparseConfig {
            stock: stock(),
            cutter: cutters[0],
            spacing_mm: 0.1,
            checkpoint_every: 2,
            max_checkpoints: 3,
            height_budget_mib: 16,
        };
        let cancel = AtomicBool::new(false);
        let progress = AtomicUsize::new(0);
        let mut x = SparseMaterial::new(cfg).unwrap();
        let mut y = SparseMaterial::new(cfg).unwrap();
        x.calculate_final_program(&a, &cancel, &progress).unwrap();
        y.calculate_final_program(&b, &cancel, &progress).unwrap();
        for iy in 0..x.cells()[1] {
            for ix in 0..x.cells()[0] {
                assert_eq!(x.height_at(ix, iy), y.height_at(ix, iy));
            }
        }
        assert_eq!(x.height_at(20, 50), Some(3.0));
        assert_eq!(x.height_at(80, 50), Some(2.0));
    }

    #[test]
    fn generated_cam_requires_all_valid_operation_cutters() {
        let batch = provenance_batch(false);
        let flat = tool(CutterShape::Flat);
        assert!(material_program_from_generated_batch(&batch, &[flat], Ok).is_err());
        let invalid = CutterSpec {
            diameter_mm: 0.0,
            ..flat
        };
        assert!(material_program_from_generated_batch(&batch, &[flat, invalid], Ok).is_err());
        let (_, program) =
            material_program_from_generated_batch(&batch, &[flat, flat], Ok).unwrap();
        // Operation boundaries remain distinct even if both use the same cutter.
        assert_eq!(program.intervals().len(), 2);
    }

    #[test]
    fn invalid_resolution_and_cancelled_job_are_rejected() {
        let cancelled = AtomicBool::new(true);
        assert!(
            MaterialHeightfield::simulate(
                stock(),
                tool(CutterShape::Flat),
                64,
                &cut(),
                &AtomicBool::new(false),
                &AtomicUsize::new(0)
            )
            .is_err()
        );
        assert!(
            MaterialHeightfield::simulate(
                stock(),
                tool(CutterShape::Flat),
                256,
                &cut(),
                &cancelled,
                &AtomicUsize::new(0)
            )
            .is_err()
        );
    }
}
