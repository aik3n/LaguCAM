//! P2-B1: motor de postprocesado NC determinista, independiente de GUI y disco.
//!
//! Recibe movimientos ya convertidos a coordenadas DE TRABAJO en mm fisicos.
//! Nunca convierte directamente triangulos STL ni transforma el origen CNC.
//! Los bloques Start/End son texto libre del perfil y se conservan en orden;
//! pueden modificar estados modales y ejecutar movimientos. Este modulo NO
//! interpreta ese texto y nunca certifica su seguridad ni su simulacion.
//!
//! Cada operacion posiciona explicitamente Z y despues XY segun el plan neutral.
//! No se conoce la posicion inicial real: para interpretar el NC generado se
//! supone el FROM de la primera operacion, redondeado a la precision del NC.
//! El programa devuelto debe interpretarse desde el texto NC final en P2-C,
//! incluyendo Start/End y los redondeos, antes de simular movimiento o material.

use crate::cam_contract::ConfiguredCuttingConditions;
use crate::cam_plan::{BatchPlan, PlannedBatchOperation, plan_batch, plan_single};
use crate::nc_contract::{MAX_NC_TEXT_BYTES, NcUnits};
use crate::toolpath_links::{PlannedMoveKind, valid_move_feed};
use serde::{Deserialize, Serialize};
use std::fmt;

pub use crate::cam_plan::{CamBatchOperation as PostBatchOperation, CamMove as PostMove};

pub const POST_PROFILE_VERSION: u32 = 1;
// Presupuesto de la representacion de entrada al post, no de todo el CAM.
pub const MAX_POST_MOVES: usize = (1024 * 1024 * 1024) / std::mem::size_of::<PostMove>();
const MAX_CUSTOM_BYTES: usize = 32 * 1024;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PostUnits {
    Millimeters,
    Inches,
}

impl PostUnits {
    pub const fn code(self) -> &'static str {
        match self {
            Self::Millimeters => "G21",
            Self::Inches => "G20",
        }
    }

    pub const fn as_nc_units(self) -> NcUnits {
        match self {
            Self::Millimeters => NcUnits::Millimeters,
            Self::Inches => NcUnits::Inches,
        }
    }

    fn mm_per_unit(self) -> f64 {
        match self {
            Self::Millimeters => 1.0,
            Self::Inches => 25.4,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PostSpindleDirection {
    Clockwise,
    CounterClockwise,
}

impl PostSpindleDirection {
    fn code(self) -> &'static str {
        match self {
            Self::Clockwise => "M3",
            Self::CounterClockwise => "M4",
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PostToolChange {
    #[default]
    Unsupported,
    M6,
}

impl PostToolChange {
    pub fn is_unsupported(&self) -> bool {
        *self == Self::Unsupported
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PostLineEnding {
    Lf,
    CrLf,
}

impl PostLineEnding {
    fn as_str(self) -> &'static str {
        match self {
            Self::Lf => "\n",
            Self::CrLf => "\r\n",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PostLineNumbers {
    pub start: u32,
    pub step: u32,
}

/// Perfil versionado. La biblioteca de perfiles y su interfaz corresponden a
/// P2-B2; aqui no se crean archivos, ni se almacena el perfil en el proyecto.
/// Cada perfil determina sus unidades NC, independientemente de Options.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PostProcessorProfile {
    pub version: u32,
    pub id: String,
    pub name: String,
    pub controller: String,
    /// Extension sin punto ni ruta (ej. "nc").
    pub extension: String,
    pub units: PostUnits,
    pub xyz_decimals: u8,
    pub feed_decimals: u8,
    pub spindle_decimals: u8,
    pub suppress_unchanged_axes: bool,
    pub line_numbers: Option<PostLineNumbers>,
    pub line_ending: PostLineEnding,
    /// Texto G-code del usuario ANTES de la cabecera modal garantizada.
    pub start_commands: String,
    /// Texto G-code del usuario DESPUES de los movimientos CAM.
    pub end_commands: String,
    pub spindle_direction: PostSpindleDirection,
    pub auto_start_spindle: bool,
    pub auto_stop_spindle: bool,
    pub auto_program_end: bool,
    #[serde(default, skip_serializing_if = "PostToolChange::is_unsupported")]
    pub tool_change: PostToolChange,
}

impl PostProcessorProfile {
    /// Perfil de referencia GRBL 1.1, tres ejes: deliberadamente no incluye
    /// G53, G54, G28, G92 ni posicionamientos de maquina no configurados.
    pub fn grbl_3axis_mm() -> Self {
        Self {
            version: POST_PROFILE_VERSION,
            id: "grbl_3axis_mm_v1".into(),
            name: "GRBL 1.1 - tres ejes (mm)".into(),
            controller: "GRBL 1.1".into(),
            extension: "nc".into(),
            units: PostUnits::Millimeters,
            xyz_decimals: 3,
            feed_decimals: 3,
            spindle_decimals: 0,
            suppress_unchanged_axes: false,
            line_numbers: None,
            line_ending: PostLineEnding::Lf,
            start_commands: String::new(),
            end_commands: String::new(),
            spindle_direction: PostSpindleDirection::Clockwise,
            auto_start_spindle: true,
            auto_stop_spindle: true,
            auto_program_end: true,
            tool_change: PostToolChange::Unsupported,
        }
    }

    pub fn validate(&self) -> Result<(), PostError> {
        if self.version != POST_PROFILE_VERSION {
            return Err(PostError::UnsupportedProfileVersion);
        }
        if self.id.is_empty()
            || self.id.len() > 64
            || !self
                .id
                .bytes()
                .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-')
            || self.name.trim().is_empty()
            || self.name.len() > 128
            || self.controller.trim().is_empty()
            || self.controller.len() > 128
            || self.name.chars().any(char::is_control)
            || self.controller.chars().any(char::is_control)
            || self.extension.is_empty()
            || self.extension.len() > 8
            || !self.extension.bytes().all(|b| b.is_ascii_alphanumeric())
        {
            return Err(PostError::InvalidProfile);
        }
        if self.xyz_decimals > 8 || self.feed_decimals > 6 || self.spindle_decimals > 3 {
            return Err(PostError::InvalidPrecision);
        }
        if let Some(numbering) = self.line_numbers
            && (numbering.start == 0 || numbering.step == 0)
        {
            return Err(PostError::InvalidLineNumbers);
        }
        validate_user_block(&self.start_commands)?;
        validate_user_block(&self.end_commands)?;
        Ok(())
    }
}

/// Condiciones ya resueltas y una unica secuencia de herramienta, antes de
/// introducir un procedimiento explicito de cambios de herramienta en P2-B2.
#[derive(Clone, Copy, Debug)]
pub struct PostInput<'a> {
    pub moves_work_mm: &'a [PostMove],
    pub conditions: ConfiguredCuttingConditions,
}

#[derive(Clone, Debug, PartialEq)]
pub struct GeneratedNc {
    pub text: String,
    pub profile_id: String,
    pub units: NcUnits,
    /// Posicion teorica inicial usada para interpretar el NC generado, en mm.
    /// Es el destino del primer posicionamiento, redondeado como el NC.
    /// No acredita la posicion fisica anterior a Start ni a la primera entrada.
    pub required_first_move_position_work_mm: [f64; 3],
    pub last_cam_position_work_mm: [f64; 3],
    pub cam_move_count: usize,
    /// Siempre true: debe releerse el G-code definitivo para simularlo.
    pub requires_nc_interpretation: bool,
    pub has_custom_blocks: bool,
}

/// Provenance of motions in the final batch NC. Physical line numbers, not N words.
/// Each span includes the entry of its destination operation, after tool preparation.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct NcOperationSpan {
    pub operation_index: usize,
    pub lines: std::ops::Range<usize>,
    /// Number of actual displacements under the nominal initial state; not NC blocks.
    pub motion_count: usize,
    /// Number of this operation's own motions, excluding its incoming link.
    pub own_motion_count: usize,
}

/// The text and provenance are produced together by the same emitter.
/// No changes to the exported NC text are necessary for simulation.
#[derive(Debug)]
pub struct GeneratedBatchNc {
    nc: GeneratedNc,
    spans: Vec<NcOperationSpan>,
}

impl GeneratedBatchNc {
    pub fn nc(&self) -> &GeneratedNc {
        &self.nc
    }
    pub fn into_nc(self) -> GeneratedNc {
        self.nc
    }
    pub fn spans(&self) -> &[NcOperationSpan] {
        &self.spans
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PostError {
    UnsupportedProfileVersion,
    InvalidProfile,
    InvalidPrecision,
    InvalidLineNumbers,
    InvalidCustomCommands,
    InvalidCuttingConditions,
    EmptyToolpath,
    TooManyMoves,
    InvalidToolNumber,
    UnsupportedToolChange,
    BatchToolChange,
    UnsafeBatchLink,
    InvalidCoordinates,
    DiscontinuousPath,
    UnsupportedExactStop,
    ZeroLengthMotion,
    RoundedMotionLost,
    NumericRange,
    OutputTooLarge,
}

impl fmt::Display for PostError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let label = match self {
            Self::UnsupportedProfileVersion => "Version del perfil de postprocesador no soportada",
            Self::InvalidProfile => "Identidad o extension del perfil no valida",
            Self::InvalidPrecision => "Precision numerica NC fuera de rango",
            Self::InvalidLineNumbers => "Numeracion de lineas NC no valida",
            Self::InvalidCustomCommands => "Start/End contienen caracteres o lineas invalidos",
            Self::InvalidCuttingConditions => "Avance F o velocidad S no validos",
            Self::EmptyToolpath => "No hay movimientos CAM para postprocesar",
            Self::TooManyMoves => {
                "Los movimientos CAM superan el presupuesto de 1 GiB del postprocesador"
            }
            Self::InvalidToolNumber => "Numero de herramienta CNC invalido (T1..T9999)",
            Self::UnsupportedToolChange => {
                "El postprocesador global no tiene M6 habilitado: configuralo solo si el controlador admite Tn M6"
            }
            Self::BatchToolChange => {
                "El lote requiere un cambio fisico de herramienta no configurado"
            }
            Self::UnsafeBatchLink => {
                "El enlace entre operaciones no tiene extremos de Z segura verificables o usa Start/End personalizado"
            }
            Self::InvalidCoordinates => "Movimiento CAM con coordenadas no finitas",
            Self::DiscontinuousPath => "Los movimientos CAM no son continuos",
            Self::UnsupportedExactStop => {
                "El perfil no implementa la parada exacta solicitada; solo simulacion nominal"
            }
            Self::ZeroLengthMotion => "Movimiento CAM de longitud nula",
            Self::RoundedMotionLost => {
                "La precision NC hace desaparecer todos los movimientos propios de una operacion"
            }
            Self::NumericRange => "Valor NC fuera de rango representable",
            Self::OutputTooLarge => {
                "El programa NC supera el presupuesto de 512 MiB o no hay memoria para reservarlo"
            }
        };
        f.write_str(label)
    }
}

impl std::error::Error for PostError {}

fn validate_user_block(code: &str) -> Result<(), PostError> {
    if code.len() > MAX_CUSTOM_BYTES {
        return Err(PostError::InvalidCustomCommands);
    }
    // Texto libre, pero sin caracteres de control que puedan ocultar lineas
    // o corromper la representacion (el tabulador esta permitido).
    if code
        .chars()
        .any(|c| c.is_control() && c != '\n' && c != '\r' && c != '\t')
    {
        return Err(PostError::InvalidCustomCommands);
    }
    let normalized = code.replace("\r\n", "\n");
    if normalized.contains('\r') {
        return Err(PostError::InvalidCustomCommands);
    }
    let mut count = 0usize;
    for line in normalized.split('\n') {
        count += 1;
        if line.len() > 512 || count > 256 {
            return Err(PostError::InvalidCustomCommands);
        }
    }
    Ok(())
}

fn finite_positive(value: f64) -> bool {
    value.is_finite() && value > 0.0 && value <= 1_000_000.0
}

/// Redondea a la precision real emitida, sin suponer que el valor calculado
/// coincide exactamente con la coordenada legible por el controlador.
fn format_number(value: f64, decimals: u8) -> Result<String, PostError> {
    if !value.is_finite() || value.abs() > 1.0e12 {
        return Err(PostError::NumericRange);
    }
    let mut rendered = format!("{:.*}", usize::from(decimals), value);
    if rendered.len() > 48 {
        return Err(PostError::NumericRange);
    }
    if rendered.starts_with('-') && rendered.parse::<f64>().ok() == Some(0.0) {
        rendered.remove(0); // Evitar -0.000 en NC.
    }
    Ok(rendered)
}

fn formatted_position(
    p: [f64; 3],
    units: PostUnits,
    decimals: u8,
) -> Result<[String; 3], PostError> {
    let scale = units.mm_per_unit();
    let mut result = [String::new(), String::new(), String::new()];
    for i in 0..3 {
        if !p[i].is_finite() {
            return Err(PostError::InvalidCoordinates);
        }
        result[i] = format_number(p[i] / scale, decimals)?;
    }
    Ok(result)
}

struct NcWriter {
    physical_lines: usize,
    text: String,
    line_ending: &'static str,
    next_line: Option<(u64, u64)>,
}

impl NcWriter {
    fn new(profile: &PostProcessorProfile) -> Self {
        Self {
            text: String::new(),
            physical_lines: 0,
            line_ending: profile.line_ending.as_str(),
            next_line: profile
                .line_numbers
                .map(|n| (u64::from(n.start), u64::from(n.step))),
        }
    }

    fn line(&mut self, command: &str) -> Result<(), PostError> {
        let numbering = match self.next_line {
            Some((number, step)) => {
                if number > u64::from(u32::MAX) {
                    return Err(PostError::InvalidLineNumbers);
                }
                self.next_line = Some((number + step, step));
                format!("N{number} {command}")
            }
            None => command.to_owned(),
        };
        let bytes = numbering.len() + self.line_ending.len();
        if self
            .text
            .len()
            .checked_add(bytes)
            .is_none_or(|n| n > MAX_NC_TEXT_BYTES)
        {
            return Err(PostError::OutputTooLarge);
        }
        let required = self.text.len() + bytes; // comprobado arriba
        if required > self.text.capacity() {
            let target = self
                .text
                .capacity()
                .saturating_mul(2)
                .max(required)
                .min(MAX_NC_TEXT_BYTES);
            self.text
                .try_reserve_exact(target - self.text.len())
                .map_err(|_| PostError::OutputTooLarge)?;
        }
        self.text.push_str(&numbering);
        self.text.push_str(self.line_ending);
        self.physical_lines += 1;
        Ok(())
    }

    fn custom(&mut self, block: &str) -> Result<(), PostError> {
        if block.is_empty() {
            return Ok(());
        }
        let normalized = block.replace("\r\n", "\n");
        for line in normalized.split_terminator('\n') {
            self.line(line)?;
        }
        Ok(())
    }
}

fn validate_moves(moves_work_mm: &[PostMove], nominal_simulation: bool) -> Result<(), PostError> {
    for (index, move_) in moves_work_mm.iter().enumerate() {
        if move_.stop_after && !nominal_simulation {
            return Err(PostError::UnsupportedExactStop);
        }
        if !valid_move_feed(move_.kind, move_.feed_mm_min) {
            return Err(PostError::InvalidCuttingConditions);
        }
        if !move_
            .from_work_mm
            .iter()
            .chain(move_.to_work_mm.iter())
            .all(|v| v.is_finite())
        {
            return Err(PostError::InvalidCoordinates);
        }
        if move_.from_work_mm == move_.to_work_mm {
            return Err(PostError::ZeroLengthMotion);
        }
        if index > 0 && moves_work_mm[index - 1].to_work_mm != move_.from_work_mm {
            return Err(PostError::DiscontinuousPath);
        }
    }
    Ok(())
}

/// Entrada individual: conserva Start/End y sus propias condiciones de
/// rechazo; el plan neutral contiene una sola operacion y ningun despeje ficticio.
pub fn generate_program(
    profile: &PostProcessorProfile,
    input: PostInput<'_>,
) -> Result<GeneratedNc, PostError> {
    generate_program_for_purpose(profile, input, false)
}

/// Solo para interpretar y simular geometria nominal, nunca exportar ni enviar.
/// Una parada requerida se conserva como anotacion, no como orden ejecutable.
pub fn generate_simulation_program(
    profile: &PostProcessorProfile,
    input: PostInput<'_>,
) -> Result<GeneratedNc, PostError> {
    generate_program_for_purpose(profile, input, true)
}

fn generate_program_for_purpose(
    profile: &PostProcessorProfile,
    input: PostInput<'_>,
    nominal_simulation: bool,
) -> Result<GeneratedNc, PostError> {
    profile.validate()?;
    if !finite_positive(input.conditions.feed_mm_min)
        || !finite_positive(input.conditions.spindle_rpm)
    {
        return Err(PostError::InvalidCuttingConditions);
    }
    if input.moves_work_mm.is_empty() {
        return Err(PostError::EmptyToolpath);
    }
    if input.moves_work_mm.len() > MAX_POST_MOVES {
        return Err(PostError::TooManyMoves);
    }
    validate_moves(input.moves_work_mm, nominal_simulation)?;
    let plan = plan_single(input.moves_work_mm, input.conditions);
    emit_plan(profile, &plan, NcGenerationMode::Individual).map(|(nc, _)| nc)
}

fn emit_move(
    output: &mut NcWriter,
    profile: &PostProcessorProfile,
    movement: &PostMove,
    last_written: &mut Option<[String; 3]>,
    feed: Option<&str>,
) -> Result<bool, PostError> {
    if movement.from_work_mm == movement.to_work_mm {
        return Err(PostError::ZeroLengthMotion);
    }
    let from = formatted_position(movement.from_work_mm, profile.units, profile.xyz_decimals)?;
    let to = formatted_position(movement.to_work_mm, profile.units, profile.xyz_decimals)?;
    if last_written
        .as_ref()
        .is_some_and(|previous| previous != &from)
    {
        return Err(PostError::DiscontinuousPath);
    }
    if from == to {
        // Cuantizacion exclusiva de salida. No modifica la trayectoria CAM.
        // Conservar F modal y la anotacion de parada nominal, sin inventar XYZ.
        let mut line = String::new();
        if movement.kind != PlannedMoveKind::RapidTraverse
            && let Some(feed) = feed
        {
            line.push('F');
            line.push_str(feed);
        }
        if movement.stop_after {
            if !line.is_empty() {
                line.push(' ');
            }
            line.push_str("(CAM STOP REQUIRED - NOMINAL SIMULATION ONLY)");
        }
        if !line.is_empty() {
            output.line(&line)?;
        }
        // No adelantar last_written: el primer desplazamiento real conserva XYZ.
        return Ok(false);
    }
    let first = last_written.is_none();
    let mut line = if movement.kind == PlannedMoveKind::RapidTraverse {
        "G0".to_owned()
    } else {
        "G1".to_owned()
    };
    for (axis, i) in [('X', 0), ('Y', 1), ('Z', 2)] {
        if first
            || !profile.suppress_unchanged_axes
            || last_written
                .as_ref()
                .is_some_and(|previous| previous[i] != to[i])
        {
            line.push(' ');
            line.push(axis);
            line.push_str(&to[i]);
        }
    }
    if movement.kind != PlannedMoveKind::RapidTraverse
        && let Some(feed) = feed
    {
        line.push_str(" F");
        line.push_str(feed);
    }
    // El modo normal ha rechazado estas marcas antes de emitir. El modo
    // nominal no inventa G61/G4/M0 ni atribuye dinamica de parada al NC.
    if movement.stop_after {
        line.push_str(" (CAM STOP REQUIRED - NOMINAL SIMULATION ONLY)");
    }
    output.line(&line)?;
    *last_written = Some(to);
    Ok(true)
}

/// Emite el posicionamiento definido por el planificador. Las ordenes Z y XY
/// se escriben siempre, incluso si coinciden con la posicion nominal. Solo
/// los desplazamientos no nulos del plan incrementan el contador de movimientos.
fn emit_entry(
    output: &mut NcWriter,
    profile: &PostProcessorProfile,
    planned: &PlannedBatchOperation<'_>,
) -> Result<([String; 3], usize), PostError> {
    let target = planned
        .operation
        .moves_work_mm
        .first()
        .ok_or(PostError::EmptyToolpath)?
        .from_work_mm;
    let target_words = formatted_position(target, profile.units, profile.xyz_decimals)?;
    let top_z = format_number(
        planned.entry_top_z_work_mm / profile.units.mm_per_unit(),
        profile.xyz_decimals,
    )?;
    let mut count = 0;
    for movement in planned.transition.iter().flatten() {
        let from = formatted_position(movement.from_work_mm, profile.units, profile.xyz_decimals)?;
        let to = formatted_position(movement.to_work_mm, profile.units, profile.xyz_decimals)?;
        // Se conservan las ordenes explicitas Z/XY de entrada. Solo contar
        // desplazamientos que realmente existen en el NC redondeado.
        if from != to {
            count += 1;
        }
    }
    output.line(&format!("G0 Z{top_z}"))?;
    output.line(&format!("G0 X{} Y{}", target_words[0], target_words[1]))?;
    if planned.transition[2].is_some() {
        output.line(&format!("G0 Z{}", target_words[2]))?;
    }
    Ok((target_words, count))
}

/// NC conjunto: las operaciones definen T opcional; el post traduce cada
/// solicitud en Tn M6 si el perfil lo admite. No deduplica numeros repetidos
/// ni infiere cambios desde la identidad geometrica.
/// Cada enlace mantiene Z segura (subir, XY, bajar), sin validar fijaciones.
/// La entrada se emite despues de T/M6. La macro M6 debe restablecer el sistema
/// de trabajo y los modos del perfil; para la simulacion nominal se supone
/// que retorna a la misma posicion. No se simulan movimientos internos de M6.
pub fn generate_batch_program(
    profile: &PostProcessorProfile,
    operations: &[PostBatchOperation<'_>],
) -> Result<GeneratedNc, PostError> {
    generate_batch_program_with_provenance(profile, operations).map(|batch| batch.nc)
}

/// Keep the same export rules; the additional provenance is independent of T/M6.
pub fn generate_batch_program_with_provenance(
    profile: &PostProcessorProfile,
    operations: &[PostBatchOperation<'_>],
) -> Result<GeneratedBatchNc, PostError> {
    generate_batch_for_purpose(profile, operations, false)
}

/// Misma autoridad del texto NC interpretado, sin permiso de exportacion.
pub fn generate_simulation_batch_with_provenance(
    profile: &PostProcessorProfile,
    operations: &[PostBatchOperation<'_>],
) -> Result<GeneratedBatchNc, PostError> {
    generate_batch_for_purpose(profile, operations, true)
}

fn generate_batch_for_purpose(
    profile: &PostProcessorProfile,
    operations: &[PostBatchOperation<'_>],
    nominal_simulation: bool,
) -> Result<GeneratedBatchNc, PostError> {
    profile.validate()?;
    if operations.is_empty() {
        return Err(PostError::EmptyToolpath);
    }
    if !profile.start_commands.trim().is_empty() || !profile.end_commands.trim().is_empty() {
        return Err(PostError::UnsafeBatchLink);
    }
    let mut total_moves = 0usize;
    for operation in operations {
        if let Some(number) = operation.tool_number {
            if !(1..=9999).contains(&number) {
                return Err(PostError::InvalidToolNumber);
            }
            if profile.tool_change != PostToolChange::M6 {
                return Err(PostError::UnsupportedToolChange);
            }
        }
        if !finite_positive(operation.conditions.feed_mm_min)
            || !finite_positive(operation.conditions.spindle_rpm)
        {
            return Err(PostError::InvalidCuttingConditions);
        }
        let first = operation
            .moves_work_mm
            .first()
            .ok_or(PostError::EmptyToolpath)?;
        let last = operation
            .moves_work_mm
            .last()
            .ok_or(PostError::EmptyToolpath)?;
        if !operation.clearance_z_work_mm.is_finite()
            || first.kind != PlannedMoveKind::Approach
            || last.kind != PlannedMoveKind::Retract
            || first.from_work_mm[2] != operation.clearance_z_work_mm
            || last.to_work_mm[2] != operation.clearance_z_work_mm
        {
            return Err(PostError::UnsafeBatchLink);
        }
        validate_moves(operation.moves_work_mm, nominal_simulation)?;
        total_moves = total_moves
            .checked_add(operation.moves_work_mm.len())
            .ok_or(PostError::TooManyMoves)?;
    }
    let reserved = operations.len().saturating_sub(1).saturating_mul(3);
    if total_moves.saturating_add(reserved) > MAX_POST_MOVES {
        return Err(PostError::TooManyMoves);
    }
    let plan = plan_batch(operations);
    let (nc, spans) = emit_plan(profile, &plan, NcGenerationMode::Batch)?;
    Ok(GeneratedBatchNc { nc, spans })
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum NcGenerationMode {
    Individual,
    Batch,
}

/// Unico emisor: recibe movimientos neutrales ya planificados y validados.
/// La modalidad solo conserva diferencias existentes de cabecera y T/M6.
fn emit_plan(
    profile: &PostProcessorProfile,
    plan: &BatchPlan<'_>,
    mode: NcGenerationMode,
) -> Result<(GeneratedNc, Vec<NcOperationSpan>), PostError> {
    let mut output = NcWriter::new(profile);
    let mut spans: Vec<NcOperationSpan> = Vec::new();
    if mode == NcGenerationMode::Batch {
        spans
            .try_reserve_exact(plan.operations.len())
            .map_err(|_| PostError::OutputTooLarge)?;
    }
    if mode == NcGenerationMode::Individual {
        output.custom(&profile.start_commands)?;
    }
    output.line(profile.units.code())?;
    output.line("G90")?;
    output.line("G94")?;
    output.line("G17")?;
    let mut last_written = None;
    let mut count = 0;
    for (i, planned) in plan.operations.iter().enumerate() {
        let operation = &planned.operation;
        if mode == NcGenerationMode::Batch {
            // M6 depende exclusivamente del perfil, no de la identidad geometrica.
            if let Some(number) = operation.tool_number {
                if i > 0 && profile.auto_stop_spindle {
                    output.line("M5")?;
                }
                output.line(&format!("T{number} M6"))?;
            }
        }
        let rpm = format_number(operation.conditions.spindle_rpm, profile.spindle_decimals)?;
        if rpm.parse::<f64>().ok().is_none_or(|value| value <= 0.0) {
            return Err(PostError::InvalidCuttingConditions);
        }
        output.line(&format!("S{rpm}"))?;
        if profile.auto_start_spindle {
            output.line(profile.spindle_direction.code())?;
        }
        let feed = format_number(
            operation.conditions.feed_mm_min / profile.units.mm_per_unit(),
            profile.feed_decimals,
        )?;
        if feed.parse::<f64>().ok().is_none_or(|value| value <= 0.0) {
            return Err(PostError::InvalidCuttingConditions);
        }
        let first_motion_line = output.physical_lines + 1;
        let (entry_words, incoming_moves) = emit_entry(&mut output, profile, planned)?;
        count += incoming_moves;
        // Conservar XYZ explicito en el primer movimiento propio del programa.
        // En las siguientes operaciones, los ejes modales parten de la entrada.
        if i > 0 {
            last_written = Some(entry_words);
        }
        // El estado modal de F se reinicia por operacion, tambien tras M6.
        // None en G1 recupera el avance general, NO el ultimo override.
        // Comparar las palabras realmente redondeadas; no emitir F en G0.
        let mut last_effective: Option<f64> = None;
        let mut modal_feed: Option<String> = None;
        let mut own_motion_count = 0;
        for movement in operation.moves_work_mm {
            let effective = movement
                .feed_mm_min
                .unwrap_or(operation.conditions.feed_mm_min);
            let next_feed = if movement.kind != PlannedMoveKind::RapidTraverse
                && last_effective != Some(effective)
            {
                let word = if effective == operation.conditions.feed_mm_min {
                    feed.clone()
                } else {
                    format_number(
                        effective / profile.units.mm_per_unit(),
                        profile.feed_decimals,
                    )?
                };
                if word.parse::<f64>().ok().is_none_or(|value| value <= 0.0) {
                    return Err(PostError::InvalidCuttingConditions);
                }
                last_effective = Some(effective);
                Some(word)
            } else {
                None
            };
            let print_feed = next_feed
                .as_deref()
                .filter(|word| modal_feed.as_deref() != Some(*word));
            let emitted = emit_move(
                &mut output,
                profile,
                movement,
                &mut last_written,
                print_feed,
            )?;
            if let Some(word) = next_feed {
                modal_feed = Some(word);
            }
            if emitted {
                own_motion_count += 1;
            }
        }
        if own_motion_count == 0 {
            return Err(PostError::RoundedMotionLost);
        }
        count += own_motion_count;
        if mode == NcGenerationMode::Batch {
            spans.push(NcOperationSpan {
                operation_index: i,
                lines: first_motion_line..output.physical_lines + 1,
                motion_count: incoming_moves + own_motion_count,
                own_motion_count,
            });
        }
    }
    if mode == NcGenerationMode::Individual {
        output.custom(&profile.end_commands)?;
    }
    if profile.auto_stop_spindle {
        output.line("M5")?;
    }
    if profile.auto_program_end {
        output.line("M30")?;
    }
    let first = plan
        .operations
        .first()
        .and_then(|op| op.operation.moves_work_mm.first())
        .ok_or(PostError::EmptyToolpath)?
        .from_work_mm;
    // El interprete convierte las palabras emitidas a mm. Usar exactamente
    // esa misma posicion inicial evita inventar un desplazamiento de redondeo.
    let first_words = formatted_position(first, profile.units, profile.xyz_decimals)?;
    let mut first = [0.0; 3];
    for (axis, word) in first_words.iter().enumerate() {
        first[axis] =
            word.parse::<f64>().map_err(|_| PostError::NumericRange)? * profile.units.mm_per_unit();
    }
    let last = plan
        .operations
        .last()
        .and_then(|op| op.operation.moves_work_mm.last())
        .ok_or(PostError::EmptyToolpath)?
        .to_work_mm;
    Ok((
        GeneratedNc {
            text: output.text,
            profile_id: profile.id.clone(),
            units: profile.units.as_nc_units(),
            required_first_move_position_work_mm: first,
            last_cam_position_work_mm: last,
            cam_move_count: count,
            requires_nc_interpretation: true,
            has_custom_blocks: mode == NcGenerationMode::Individual
                && (!profile.start_commands.is_empty() || !profile.end_commands.is_empty()),
        },
        spans,
    ))
}

#[cfg(test)]
mod batch_generation_tests {
    use super::*;

    fn operation(at: [f64; 3], tip: [f64; 3]) -> [PostMove; 2] {
        [
            PostMove {
                kind: PlannedMoveKind::Approach,
                from_work_mm: at,
                to_work_mm: tip,
                pass_index: 0,
                feed_mm_min: None,
                stop_after: false,
            },
            PostMove {
                kind: PlannedMoveKind::Retract,
                from_work_mm: tip,
                to_work_mm: at,
                pass_index: 0,
                feed_mm_min: None,
                stop_after: false,
            },
        ]
    }

    fn conditions(f: f64, s: f64) -> ConfiguredCuttingConditions {
        ConfiguredCuttingConditions {
            feed_mm_min: f,
            spindle_rpm: s,
        }
    }

    fn op<'a>(moves: &'a [PostMove], t: Option<u32>, f: f64, z: f64) -> PostBatchOperation<'a> {
        PostBatchOperation {
            moves_work_mm: moves,
            conditions: conditions(f, 8000.0),
            tool_number: t,
            clearance_z_work_mm: z,
        }
    }

    // Regresion integral: superar el antiguo millon sin saltarse la interpretacion.
    #[test]
    fn large_nc_roundtrip_above_legacy_limits() {
        use crate::nc_contract::{NcDistanceMode, NcEventKind, NcInitialState, NcSpindleMode};
        use crate::nc_interpreter::interpret_program;
        let count = 1_000_001usize;
        let moves: Vec<PostMove> = (0..count)
            .map(|i| PostMove {
                kind: PlannedMoveKind::Cutting,
                from_work_mm: [(i % 2) as f64, 0.0, 0.0],
                to_work_mm: [((i + 1) % 2) as f64, 0.0, 0.0],
                pass_index: 0,
                feed_mm_min: None,
                stop_after: false,
            })
            .collect();
        let nc = generate_program(
            &PostProcessorProfile::grbl_3axis_mm(),
            PostInput {
                moves_work_mm: &moves,
                conditions: conditions(100.0, 8000.0),
            },
        )
        .unwrap();
        assert_eq!(nc.cam_move_count, count);
        drop(moves);
        let trace = interpret_program(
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
        .unwrap();
        assert_eq!(
            trace
                .events
                .iter()
                .filter(|e| matches!(e.kind, NcEventKind::Motion(_)))
                .count(),
            count
        );
        let segments = crate::material_sim::segments_from_trace(&trace, Ok).unwrap();
        assert_eq!(segments.len(), count);
        assert_eq!(segments.first().unwrap().from_model_mm, [0.0, 0.0, 0.0]);
        assert_eq!(segments.last().unwrap().to_model_mm, [1.0, 0.0, 0.0]);
    }

    #[test]
    fn precision_batch_counts_only_interpreted_displacements() {
        let a = operation([0.0, 0.0, 12.0], [0.0, 0.0, 1.0]);
        let b = operation([0.00001, 0.0, 12.0], [0.00001, 0.0, 2.0]);
        let mut b = b.to_vec();
        let extra = PostMove {
            kind: PlannedMoveKind::Cutting,
            from_work_mm: b[0].to_work_mm,
            to_work_mm: [0.00002, 0.0, 2.0],
            pass_index: 0,
            feed_mm_min: Some(125.0),
            stop_after: false,
        };
        b[1].from_work_mm = extra.to_work_mm;
        // Retract at the same XY; both XY coordinates round identically.
        b[1].to_work_mm[0] = extra.to_work_mm[0];
        b.insert(1, extra);
        let profile = PostProcessorProfile::grbl_3axis_mm();
        let paths = [op(&a, None, 100.0, 12.0), op(&b, None, 220.0, 12.0)];
        let nc = generate_simulation_batch_with_provenance(&profile, &paths).unwrap();
        assert_eq!(nc.nc().cam_move_count, 4);
        assert!(
            nc.spans()
                .iter()
                .all(|s| s.motion_count == 2 && s.own_motion_count == 2)
        );
        use crate::material_sim::{CutterShape, CutterSpec, material_program_from_generated_batch};
        let cutter = CutterSpec {
            shape: CutterShape::Flat,
            diameter_mm: 1.0,
            cutting_length_mm: 12.0,
        };
        let (_, program) =
            material_program_from_generated_batch(&nc, &[cutter, cutter], Ok).unwrap();
        assert_eq!(program.operation_range(0).unwrap().len(), 2);
        assert_eq!(program.operation_range(1).unwrap().len(), 2);
    }

    #[test]
    fn batch_provenance_preserves_text_and_incoming_links() {
        let a = operation([0.0, 0.0, 12.0], [0.0, 0.0, 1.0]);
        let b = operation([5.0, 0.0, 20.0], [5.0, 0.0, 2.0]);
        let mut profile = PostProcessorProfile::grbl_3axis_mm();
        profile.line_numbers = Some(PostLineNumbers {
            start: 10,
            step: 10,
        });
        let paths = [op(&a, None, 100.0, 12.0), op(&b, None, 220.0, 20.0)];
        let batch = generate_batch_program_with_provenance(&profile, &paths).unwrap();
        assert_eq!(
            batch.nc(),
            &generate_batch_program(&profile, &paths).unwrap()
        );
        assert!(!batch.nc().text.contains("M6"));
        assert_eq!(batch.spans().len(), 2);
        assert_eq!(batch.spans()[0].motion_count, 2);
        assert_eq!(batch.spans()[1].motion_count, 4);
        let lines: Vec<_> = batch.nc().text.lines().collect();
        for (i, span) in batch.spans().iter().enumerate() {
            assert_eq!(span.operation_index, i);
            assert_eq!(span.own_motion_count, 2);
            let motion_lines = &lines[span.lines.start - 1..span.lines.end - 1];
            // La primera entrada nominal es nula pero conserva las dos ordenes.
            assert_eq!(
                motion_lines.len(),
                span.motion_count + if i == 0 { 2 } else { 0 }
            );
            assert!(motion_lines[0].contains(" G0 Z"));
            assert!(motion_lines[1].contains(" G0 X"));
        }
        assert!(lines[batch.spans()[1].lines.start].contains("G0 X5.000 Y0.000"));
    }

    #[test]
    fn every_explicit_t_emits_m6_even_when_repeated() {
        let a = operation([0.0, 0.0, 12.0], [0.0, 0.0, 1.0]);
        let b = operation([5.0, 0.0, 20.0], [5.0, 0.0, 2.0]);
        let mut profile = PostProcessorProfile::grbl_3axis_mm();
        profile.tool_change = PostToolChange::M6;
        let paths = [op(&a, Some(3), 100.0, 12.0), op(&b, Some(3), 220.0, 20.0)];
        let nc = generate_batch_program(&profile, &paths).unwrap();
        assert_eq!(nc.text.lines().filter(|line| *line == "T3 M6").count(), 2);
        assert_eq!(nc.text.lines().filter(|line| *line == "M3").count(), 2);
        assert_eq!(nc.text.lines().filter(|line| *line == "M30").count(), 1);
        assert!(
            nc.text
                .contains("T3 M6\nS8000\nM3\nG0 Z20.000\nG0 X5.000 Y0.000\n")
        );
        assert!(nc.text.contains("G0 Z12.000\nG0 X0.000 Y0.000\n"));
        assert!(nc.text.contains("F220.000"));
        assert_eq!(nc.cam_move_count, 6);
    }

    #[test]
    fn shared_clearance_entries_are_explicit_even_with_coincident_xy() {
        use crate::nc_contract::{NcDistanceMode, NcEventKind, NcInitialState, NcSpindleMode};
        use crate::nc_interpreter::interpret_program;
        let a = operation([1.123456, 2.0, 10.123456], [1.123456, 2.0, 1.0]);
        let b = operation([5.0, 2.0, 10.123456], [5.0, 2.0, 2.0]);
        let mut profile = PostProcessorProfile::grbl_3axis_mm();
        profile.tool_change = PostToolChange::M6;
        profile.suppress_unchanged_axes = true;
        let batch = generate_batch_program_with_provenance(
            &profile,
            &[
                op(&a, Some(1), 100.0, 10.123456),
                op(&b, Some(2), 100.0, 10.123456),
                op(&b, Some(2), 100.0, 10.123456),
            ],
        )
        .unwrap();
        let nc = batch.nc();
        assert_eq!(
            nc.required_first_move_position_work_mm,
            [1.123, 2.0, 10.123]
        );
        assert_eq!(nc.text.matches("G0 Z10.123\n").count(), 3);
        assert_eq!(nc.text.matches("G0 X5.000 Y2.000\n").count(), 2);
        assert_eq!(nc.cam_move_count, 7);
        assert_eq!(
            batch
                .spans()
                .iter()
                .map(|s| s.motion_count)
                .collect::<Vec<_>>(),
            vec![2, 3, 2]
        );
        let initial = NcInitialState {
            position_work_mm: nc.required_first_move_position_work_mm,
            units: NcUnits::Millimeters,
            distance_mode: NcDistanceMode::Absolute,
            feed_mm_min: None,
            spindle_rpm: None,
            spindle_mode: NcSpindleMode::Stopped,
            tool_number: None,
        };
        let trace = interpret_program(&nc.text, initial).unwrap();
        assert_eq!(
            trace
                .events
                .iter()
                .filter(|e| matches!(e.kind, NcEventKind::Motion(_)))
                .count(),
            7
        );
        // Desde otra posicion conocida, el NC ejecuta primero Z y luego XY.
        let trace = interpret_program(
            &nc.text,
            NcInitialState {
                position_work_mm: [20.0, 30.0, 5.0],
                ..initial
            },
        )
        .unwrap();
        let motions: Vec<_> = trace
            .events
            .iter()
            .filter_map(|e| {
                if let NcEventKind::Motion(m) = e.kind {
                    Some(m)
                } else {
                    None
                }
            })
            .collect();
        assert_eq!(motions[0].to_work_mm, [20.0, 30.0, 10.123]);
        assert_eq!(motions[1].to_work_mm, [1.123, 2.0, 10.123]);
        assert_eq!(motions.len(), 9);
    }

    #[test]
    fn mixed_and_distinct_t_keep_explicit_requests_in_order() {
        let a = operation([0.0, 0.0, 10.0], [0.0, 0.0, 1.0]);
        let b = operation([2.0, 0.0, 10.0], [2.0, 0.0, 1.0]);
        let mut profile = PostProcessorProfile::grbl_3axis_mm();
        profile.tool_change = PostToolChange::M6;
        let paths = [
            op(&a, Some(1), 100.0, 10.0),
            op(&b, None, 150.0, 10.0),
            op(&a, Some(5), 200.0, 10.0),
        ];
        let nc = generate_batch_program(&profile, &paths).unwrap();
        let requests = nc
            .text
            .lines()
            .filter(|line| line.contains(" M6"))
            .collect::<Vec<_>>();
        assert_eq!(requests, vec!["T1 M6", "T5 M6"]);
    }

    #[test]
    fn no_t_is_valid_for_builtin_grbl_and_has_no_tool_request() {
        let a = operation([0.0, 0.0, 10.0], [0.0, 0.0, 1.0]);
        let batch = [op(&a, None, 100.0, 10.0)];
        let nc = generate_batch_program(&PostProcessorProfile::grbl_3axis_mm(), &batch).unwrap();
        assert!(
            !nc.text
                .lines()
                .any(|line| line.contains("M6") || line.starts_with('T'))
        );
    }

    #[test]
    fn t_requires_explicit_post_support_without_guessing_controller() {
        let a = operation([0.0, 0.0, 10.0], [0.0, 0.0, 1.0]);
        let batch = [op(&a, Some(1), 100.0, 10.0)];
        assert_eq!(
            generate_batch_program(&PostProcessorProfile::grbl_3axis_mm(), &batch).unwrap_err(),
            PostError::UnsupportedToolChange
        );
    }

    #[test]
    fn invalid_number_or_clearance_is_rejected() {
        let a = operation([0.0, 0.0, 10.0], [0.0, 0.0, 1.0]);
        let mut profile = PostProcessorProfile::grbl_3axis_mm();
        profile.tool_change = PostToolChange::M6;
        let bad = [op(&a, Some(0), 100.0, 10.0)];
        assert_eq!(
            generate_batch_program(&profile, &bad).unwrap_err(),
            PostError::InvalidToolNumber
        );
        let bad = [op(&a, Some(4), 100.0, 8.0)];
        assert_eq!(
            generate_batch_program(&profile, &bad).unwrap_err(),
            PostError::UnsafeBatchLink
        );
    }

    #[test]
    fn line_numbering_continues_through_repeated_m6() {
        let a = operation([0.0, 0.0, 10.0], [0.0, 0.0, 1.0]);
        let mut profile = PostProcessorProfile::grbl_3axis_mm();
        profile.tool_change = PostToolChange::M6;
        profile.line_numbers = Some(PostLineNumbers {
            start: 10,
            step: 10,
        });
        let batch = [op(&a, Some(1), 100.0, 10.0), op(&a, Some(1), 100.0, 10.0)];
        let nc = generate_batch_program(&profile, &batch).unwrap();
        for (i, line) in nc.text.lines().enumerate() {
            assert!(line.starts_with(&format!("N{} ", (i + 1) * 10)));
        }
        assert_eq!(
            nc.text
                .lines()
                .filter(|line| line.ends_with("T1 M6"))
                .count(),
            2
        );
    }

    #[test]
    fn serialized_legacy_profile_defaults_to_no_tool_change() {
        let profile = PostProcessorProfile::grbl_3axis_mm();
        let json = serde_json::to_value(&profile).unwrap();
        assert!(json.get("tool_change").is_none());
        let mut clone = json;
        clone["tool_change"] = serde_json::json!("m6");
        let decoded: PostProcessorProfile = serde_json::from_value(clone).unwrap();
        assert_eq!(decoded.tool_change, PostToolChange::M6);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn moves() -> Vec<PostMove> {
        vec![
            PostMove {
                kind: PlannedMoveKind::RapidTraverse,
                from_work_mm: [0.0, 0.0, 25.4],
                to_work_mm: [25.4, 0.0, 25.4],
                pass_index: 0,
                feed_mm_min: None,
                stop_after: false,
            },
            PostMove {
                kind: PlannedMoveKind::Approach,
                from_work_mm: [25.4, 0.0, 25.4],
                to_work_mm: [25.4, 0.0, 12.7],
                pass_index: 0,
                feed_mm_min: None,
                stop_after: false,
            },
            PostMove {
                kind: PlannedMoveKind::Cutting,
                from_work_mm: [25.4, 0.0, 12.7],
                to_work_mm: [50.8, 0.0, 12.7],
                pass_index: 0,
                feed_mm_min: None,
                stop_after: false,
            },
            PostMove {
                kind: PlannedMoveKind::Retract,
                from_work_mm: [50.8, 0.0, 12.7],
                to_work_mm: [50.8, 0.0, 25.4],
                pass_index: 0,
                feed_mm_min: None,
                stop_after: false,
            },
        ]
    }

    fn conditions() -> ConfiguredCuttingConditions {
        ConfiguredCuttingConditions {
            feed_mm_min: 254.0,
            spindle_rpm: 14000.0,
        }
    }

    #[test]
    fn d6_move_feed_override_restores_operation_feed_and_uses_post_units() {
        use crate::nc_contract::{
            NcDistanceMode, NcEventKind, NcInitialState, NcMotionKind, NcSpindleMode,
        };
        use crate::nc_interpreter::interpret_program;
        let mut path = moves();
        path[1].feed_mm_min = Some(63.5);
        path[2].feed_mm_min = Some(63.5);
        for units in [PostUnits::Millimeters, PostUnits::Inches] {
            let mut profile = PostProcessorProfile::grbl_3axis_mm();
            profile.units = units;
            let nc = generate_program(
                &profile,
                PostInput {
                    moves_work_mm: &path,
                    conditions: conditions(),
                },
            )
            .unwrap();
            let words: Vec<_> = nc
                .text
                .lines()
                .filter(|line| line.starts_with("G1 ") && line.contains(" F"))
                .collect();
            assert_eq!(words.len(), 2);
            assert!(words[0].ends_with(if units == PostUnits::Millimeters {
                " F63.500"
            } else {
                " F2.500"
            }));
            assert!(words[1].ends_with(if units == PostUnits::Millimeters {
                " F254.000"
            } else {
                " F10.000"
            }));
            assert!(
                nc.text
                    .lines()
                    .filter(|line| line.starts_with("G0 "))
                    .all(|line| !line.contains(" F"))
            );
            let trace = interpret_program(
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
            .unwrap();
            let actual: Vec<_> = trace
                .events
                .iter()
                .filter_map(|event| match event.kind {
                    NcEventKind::Motion(m) if m.kind == NcMotionKind::LinearFeed => {
                        m.effective_feed_mm_min
                    }
                    _ => None,
                })
                .collect();
            assert_eq!(actual, vec![63.5, 63.5, 254.0]);
        }
    }

    #[test]
    fn d6_invalid_move_feed_and_rounded_zero_are_rejected() {
        let mut profile = PostProcessorProfile::grbl_3axis_mm();
        let mut path = moves();
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY, 1_000_001.0] {
            path[1].feed_mm_min = Some(bad);
            assert_eq!(
                generate_program(
                    &profile,
                    PostInput {
                        moves_work_mm: &path,
                        conditions: conditions()
                    }
                ),
                Err(PostError::InvalidCuttingConditions)
            );
        }
        path[1].feed_mm_min = None;
        path[0].feed_mm_min = Some(100.0);
        assert_eq!(
            generate_program(
                &profile,
                PostInput {
                    moves_work_mm: &path,
                    conditions: conditions()
                }
            ),
            Err(PostError::InvalidCuttingConditions)
        );
        path[0].feed_mm_min = None;
        profile.feed_decimals = 0;
        path[1].feed_mm_min = Some(0.001);
        assert_eq!(
            generate_program(
                &profile,
                PostInput {
                    moves_work_mm: &path,
                    conditions: conditions()
                }
            ),
            Err(PostError::InvalidCuttingConditions)
        );
    }

    #[test]
    fn grbl_defaults_generate_continuous_g0_g1_f_s_and_end() {
        let path = moves();
        let output = generate_program(
            &PostProcessorProfile::grbl_3axis_mm(),
            PostInput {
                moves_work_mm: &path,
                conditions: conditions(),
            },
        )
        .unwrap();
        assert_eq!(output.units, NcUnits::Millimeters);
        assert_eq!(
            output.required_first_move_position_work_mm,
            [0.0, 0.0, 25.4]
        );
        assert_eq!(output.cam_move_count, 4);
        assert_eq!(
            output.text,
            concat!(
                "G21\nG90\nG94\nG17\nS14000\nM3\n",
                "G0 Z25.400\nG0 X0.000 Y0.000\n",
                "G0 X25.400 Y0.000 Z25.400\n",
                "G1 X25.400 Y0.000 Z12.700 F254.000\n",
                "G1 X50.800 Y0.000 Z12.700\n",
                "G1 X50.800 Y0.000 Z25.400\nM5\nM30\n",
            )
        );
        assert!(output.requires_nc_interpretation);
        assert!(!output.has_custom_blocks);
    }

    #[test]
    fn inch_code_converts_geometry_and_feed_not_spindle() {
        let path = moves();
        let mut profile = PostProcessorProfile::grbl_3axis_mm();
        profile.units = PostUnits::Inches;
        let output = generate_program(
            &profile,
            PostInput {
                moves_work_mm: &path,
                conditions: conditions(),
            },
        )
        .unwrap();
        assert_eq!(output.units, NcUnits::Inches);
        assert!(output.text.starts_with("G20\nG90\n"));
        assert!(output.text.contains("G0 X1.000 Y0.000 Z1.000"));
        assert!(output.text.contains("G1 X1.000 Y0.000 Z0.500 F10.000"));
        assert!(output.text.contains("S14000\nM3\n"));
    }

    #[test]
    fn start_and_end_preserve_user_line_order_and_modal_reset() {
        let path = moves();
        let mut profile = PostProcessorProfile::grbl_3axis_mm();
        profile.start_commands = "(Usuario)\r\nG91 G1 Z1 F10\r\n".into();
        profile.end_commands = "(Terminado)\nM9\n".into();
        let output = generate_program(
            &profile,
            PostInput {
                moves_work_mm: &path,
                conditions: conditions(),
            },
        )
        .unwrap();
        assert!(
            output
                .text
                .starts_with("(Usuario)\nG91 G1 Z1 F10\nG21\nG90\n")
        );
        assert!(output.text.ends_with("(Terminado)\nM9\nM5\nM30\n"));
        assert!(output.has_custom_blocks);
        assert!(output.requires_nc_interpretation);
    }

    #[test]
    fn optional_line_numbers_and_crlf_are_applied_to_all_lines() {
        let path = moves();
        let mut profile = PostProcessorProfile::grbl_3axis_mm();
        profile.line_numbers = Some(PostLineNumbers { start: 5, step: 5 });
        profile.line_ending = PostLineEnding::CrLf;
        profile.start_commands = "(Cabecera)".into();
        let output = generate_program(
            &profile,
            PostInput {
                moves_work_mm: &path,
                conditions: conditions(),
            },
        )
        .unwrap();
        assert!(
            output
                .text
                .starts_with("N5 (Cabecera)\r\nN10 G21\r\nN15 G90\r\n")
        );
        assert!(!output.text.contains("\nG1"));
        assert!(output.text.contains("\r\n"));
    }

    #[test]
    fn modal_coordinates_can_be_suppressed_but_first_xyz_are_explicit() {
        let path = moves();
        let mut profile = PostProcessorProfile::grbl_3axis_mm();
        profile.suppress_unchanged_axes = true;
        let output = generate_program(
            &profile,
            PostInput {
                moves_work_mm: &path,
                conditions: conditions(),
            },
        )
        .unwrap();
        assert!(output.text.contains("G0 X25.400 Y0.000 Z25.400\n"));
        assert!(output.text.contains("G1 Z12.700 F254.000\n"));
        assert!(output.text.contains("G1 X50.800\n"));
    }

    #[test]
    fn discontinuity_and_zero_length_are_rejected() {
        let mut path = moves();
        path[1].from_work_mm[0] = 42.0;
        assert_eq!(
            generate_program(
                &PostProcessorProfile::grbl_3axis_mm(),
                PostInput {
                    moves_work_mm: &path,
                    conditions: conditions()
                }
            )
            .unwrap_err(),
            PostError::DiscontinuousPath
        );
        let mut path = moves();
        path[0].to_work_mm = path[0].from_work_mm;
        assert_eq!(
            generate_program(
                &PostProcessorProfile::grbl_3axis_mm(),
                PostInput {
                    moves_work_mm: &path,
                    conditions: conditions()
                }
            )
            .unwrap_err(),
            PostError::ZeroLengthMotion
        );
    }

    #[test]
    fn precision_rejects_an_operation_without_any_representable_motion() {
        let path = [PostMove {
            kind: PlannedMoveKind::Cutting,
            from_work_mm: [0.0, 0.0, 0.0],
            to_work_mm: [0.0001, 0.0, 0.0],
            pass_index: 0,
            feed_mm_min: None,
            stop_after: false,
        }];
        assert_eq!(
            generate_program(
                &PostProcessorProfile::grbl_3axis_mm(),
                PostInput {
                    moves_work_mm: &path,
                    conditions: conditions()
                }
            )
            .unwrap_err(),
            PostError::RoundedMotionLost
        );
    }

    #[test]
    fn precision_skips_only_equal_rounded_positions_and_preserves_feed() {
        use crate::nc_contract::{NcDistanceMode, NcEventKind, NcInitialState, NcSpindleMode};
        use crate::nc_interpreter::interpret_program;
        let mut path = vec![
            PostMove {
                kind: PlannedMoveKind::Cutting,
                from_work_mm: [0.0, 0.0, 0.0],
                to_work_mm: [0.00001, 0.0, 0.0],
                pass_index: 0,
                feed_mm_min: Some(125.0),
                stop_after: false,
            },
            PostMove {
                kind: PlannedMoveKind::Cutting,
                from_work_mm: [0.00001, 0.0, 0.0],
                to_work_mm: [25.4, 0.0, 0.0],
                pass_index: 0,
                feed_mm_min: Some(125.0),
                stop_after: false,
            },
            PostMove {
                kind: PlannedMoveKind::Cutting,
                from_work_mm: [25.4, 0.0, 0.0],
                to_work_mm: [25.40001, 0.0, 0.0],
                pass_index: 0,
                feed_mm_min: None,
                stop_after: false,
            },
            PostMove {
                kind: PlannedMoveKind::Cutting,
                from_work_mm: [25.40001, 0.0, 0.0],
                to_work_mm: [50.8, 0.0, 0.0],
                pass_index: 0,
                feed_mm_min: None,
                stop_after: false,
            },
        ];
        for units in [PostUnits::Millimeters, PostUnits::Inches] {
            for decimals in 1..=4 {
                let mut profile = PostProcessorProfile::grbl_3axis_mm();
                profile.units = units;
                profile.xyz_decimals = decimals;
                profile.suppress_unchanged_axes = true;
                let before = path.clone();
                let nc = generate_program(
                    &profile,
                    PostInput {
                        moves_work_mm: &path,
                        conditions: conditions(),
                    },
                )
                .unwrap();
                assert_eq!(path, before);
                assert_eq!(nc.cam_move_count, 2);
                let trace = interpret_program(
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
                .unwrap();
                let motion: Vec<_> = trace
                    .events
                    .iter()
                    .filter_map(|e| match e.kind {
                        NcEventKind::Motion(m) => Some(m),
                        _ => None,
                    })
                    .collect();
                assert_eq!(motion.len(), 2);
                assert_eq!(motion[0].to_work_mm, [25.4, 0.0, 0.0]);
                assert_eq!(motion[1].to_work_mm, [50.8, 0.0, 0.0]);
                let expected = 125.0 / units.mm_per_unit();
                let expected = format_number(expected, profile.feed_decimals)
                    .unwrap()
                    .parse::<f64>()
                    .unwrap()
                    * units.mm_per_unit();
                assert_eq!(motion[0].effective_feed_mm_min, Some(expected));
                assert_eq!(motion[1].effective_feed_mm_min, Some(254.0));
                assert!(
                    nc.text
                        .lines()
                        .find(|line| line.starts_with("G1 "))
                        .is_some_and(|line| line.contains(" Y") && line.contains(" Z"))
                );
            }
        }
        path[2].stop_after = true;
        let profile = PostProcessorProfile::grbl_3axis_mm();
        let input = PostInput {
            moves_work_mm: &path,
            conditions: conditions(),
        };
        assert_eq!(
            generate_program(&profile, input),
            Err(PostError::UnsupportedExactStop)
        );
        let nc = generate_simulation_program(&profile, input).unwrap();
        assert_eq!(nc.cam_move_count, 2);
        assert!(
            nc.text
                .contains("(CAM STOP REQUIRED - NOMINAL SIMULATION ONLY)")
        );
    }

    #[test]
    fn profile_is_versioned_and_serializes_without_hidden_defaults() {
        let profile = PostProcessorProfile::grbl_3axis_mm();
        let text = serde_json::to_string(&profile).unwrap();
        let decoded: PostProcessorProfile = serde_json::from_str(&text).unwrap();
        assert_eq!(profile, decoded);
        let mut old = profile.clone();
        old.version = 42;
        assert_eq!(old.validate(), Err(PostError::UnsupportedProfileVersion));
        let extra = text.replacen("\"version\":1", "\"version\":1,\"extra\":true", 1);
        assert!(serde_json::from_str::<PostProcessorProfile>(&extra).is_err());
    }

    #[test]
    fn arbitrary_user_commands_are_kept_but_not_claimed_safe() {
        let path = moves();
        let mut profile = PostProcessorProfile::grbl_3axis_mm();
        profile.start_commands = "G54\nG92 X2\nM8".into();
        profile.end_commands = "G91 G1 Z1 F10".into();
        profile.auto_program_end = false;
        let output = generate_program(
            &profile,
            PostInput {
                moves_work_mm: &path,
                conditions: conditions(),
            },
        )
        .unwrap();
        assert!(output.text.starts_with("G54\nG92 X2\nM8\nG21\n"));
        assert!(output.text.contains("G91 G1 Z1 F10\nM5\n"));
        assert!(!output.text.ends_with("M30\n"));
        assert!(output.requires_nc_interpretation);
    }

    #[test]
    fn invalid_profile_and_controls_are_rejected_before_writing() {
        let path = moves();
        let mut profile = PostProcessorProfile::grbl_3axis_mm();
        profile.extension = "../exe".into();
        assert_eq!(profile.validate(), Err(PostError::InvalidProfile));
        profile = PostProcessorProfile::grbl_3axis_mm();
        profile.start_commands = "G90\0M30".into();
        assert_eq!(profile.validate(), Err(PostError::InvalidCustomCommands));
        profile = PostProcessorProfile::grbl_3axis_mm();
        profile.xyz_decimals = 99;
        assert_eq!(profile.validate(), Err(PostError::InvalidPrecision));
        profile = PostProcessorProfile::grbl_3axis_mm();
        profile.line_numbers = Some(PostLineNumbers { start: 1, step: 0 });
        assert_eq!(profile.validate(), Err(PostError::InvalidLineNumbers));
        profile = PostProcessorProfile::grbl_3axis_mm();
        let mut cond = conditions();
        cond.feed_mm_min = f64::NAN;
        assert_eq!(
            generate_program(
                &profile,
                PostInput {
                    moves_work_mm: &path,
                    conditions: cond
                }
            )
            .unwrap_err(),
            PostError::InvalidCuttingConditions
        );
    }

    #[test]
    fn tiny_feeds_that_round_to_zero_must_be_rejected() {
        let path = moves();
        let mut profile = PostProcessorProfile::grbl_3axis_mm();
        profile.feed_decimals = 0;
        let cond = ConfiguredCuttingConditions {
            feed_mm_min: 0.001,
            spindle_rpm: 14000.0,
        };
        assert_eq!(
            generate_program(
                &profile,
                PostInput {
                    moves_work_mm: &path,
                    conditions: cond
                }
            )
            .unwrap_err(),
            PostError::InvalidCuttingConditions
        );
    }

    #[test]
    fn unsupported_tool_changes_are_not_invented() {
        let path = moves();
        let output = generate_program(
            &PostProcessorProfile::grbl_3axis_mm(),
            PostInput {
                moves_work_mm: &path,
                conditions: conditions(),
            },
        )
        .unwrap();
        assert!(!output.text.contains("M6"));
        assert!(!output.text.contains("G53"));
        assert!(!output.text.contains("G28"));
    }
}
