//! Formato de proyecto independiente de egui, de los hilos y de OpenGL.
//! Las coordenadas originales se guardan como f64 en JSON; el STL sigue externo.
pub use super::operation_persistence::SavedOperation;
use crate::{
    project::{
        DEFAULT_CLEARANCE_MM, Project,
        display::{StockColor, StockDisplay, StockMode},
        model_transform::ModelTransform,
        obstacle::{Obstacle, validate_all},
        operations::{Operations, ParallelTestParameters},
        origin::{OriginPoint, OriginReference, WorkOrigin},
        selection::Selection,
        stock::Stock,
        validate_clearance_mm,
        workspace::Workspace,
    },
    stl::{Bounds, StlInfo},
};
use serde::{Deserialize, Serialize};
use std::{
    fs::{self, File, OpenOptions},
    io::{Read, Seek, SeekFrom, Write},
    path::{Component, Path, PathBuf},
    time::UNIX_EPOCH,
};

pub const FORMAT_VERSION: u32 = 3;
const MAX_PROJECT_FILE: u64 = 16 * 1024 * 1024;
const SAMPLE_LENGTH: usize = 65_536;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ProjectDocument {
    pub format: String,
    pub version: u32,
    pub units: String,
    pub stl: Option<StlReference>,
    pub state: ProjectState,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StlReference {
    pub path: PathBuf,
    pub size_bytes: u64,
    pub triangles: u32,
    pub bounds_min: [f64; 3],
    pub bounds_max: [f64; 3],
    /// FNV-1a de cinco muestras de hasta 64 KiB: barato, no criptográfico.
    pub sample_fnv64: String,
    /// Marca temporal informativa; puede cambiar al copiar el STL.
    pub modified_unix_ms: Option<u64>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ProjectState {
    pub stock: Option<SavedStock>,
    #[serde(default, skip_serializing_if = "Workspace::is_default")]
    pub workspace: Workspace,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub obstacles: Vec<Obstacle>,
    pub clearance_mm: f64,
    #[serde(default, skip_serializing_if = "ModelTransform::is_identity")]
    pub model_transform: ModelTransform,
    pub stock_display: SavedDisplay,
    pub origin: SavedOrigin,
    pub model_color: [u8; 3],
    pub operations: Vec<SavedOperation>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SavedStock {
    pub min: [f64; 3],
    pub size: [f64; 3],
    pub visible: bool,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SavedDisplay {
    pub mode: String,
    pub color: String,
    pub opacity_percent: u8,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SavedOrigin {
    pub reference: String,
    pub point: SavedPoint,
    pub offset: [f64; 3],
    pub rotation_degrees: [f64; 3],
    pub visible: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", content = "index", rename_all = "snake_case")]
pub enum SavedPoint {
    Corner(u8),
    TopCenter,
    Center,
}

fn valid_bounds(min: [f64; 3], max: [f64; 3]) -> bool {
    min.iter()
        .zip(max)
        .all(|(a, b)| a.is_finite() && b.is_finite() && b >= *a && (b - *a).is_finite())
}

fn same_f64(a: [f64; 3], b: [f64; 3]) -> bool {
    a.into_iter()
        .zip(b)
        .all(|(a, b)| a.to_bits() == b.to_bits())
}

impl ProjectState {
    /// Proyección de los datos de negocio; no incluye selección, cámara ni GPU.
    pub fn capture(project: &Project) -> Self {
        let stock = project.stock.as_ref().map(|s| SavedStock {
            min: s.min,
            size: s.size,
            visible: s.visible,
        });
        let display = project.stock_display;
        let origin = &project.origin;
        Self {
            stock,
            workspace: project.workspace,
            obstacles: project.obstacles.clone(),
            clearance_mm: project.clearance_mm,
            model_transform: project.model_transform,
            stock_display: SavedDisplay {
                mode: match display.mode {
                    StockMode::Solid => "solid",
                    StockMode::Edges => "edges",
                    StockMode::SolidEdges => "solid_edges",
                }
                .into(),
                color: match display.color {
                    StockColor::Amber => "amber",
                    StockColor::Blue => "blue",
                    StockColor::Gray => "gray",
                    StockColor::Green => "green",
                }
                .into(),
                opacity_percent: display.opacity_percent,
            },
            origin: SavedOrigin {
                reference: match origin.reference {
                    OriginReference::Stock => "stock",
                    OriginReference::Model => "model",
                }
                .into(),
                point: match origin.point {
                    OriginPoint::Corner(i) => SavedPoint::Corner(i),
                    OriginPoint::TopCenter => SavedPoint::TopCenter,
                    OriginPoint::Center => SavedPoint::Center,
                },
                offset: origin.offset,
                rotation_degrees: origin.rotation_degrees,
                visible: origin.visible,
            },
            model_color: project.model_color,
            operations: project
                .operations
                .items
                .iter()
                .map(SavedOperation::capture)
                .collect(),
        }
    }

    pub fn validate(&self, model_bounds: Option<Bounds>) -> Result<(), String> {
        self.model_transform.validate()?;
        self.workspace.validate().map_err(str::to_owned)?;
        validate_clearance_mm(self.clearance_mm)?;
        // P1-M2: el mismo contrato transforma geometria en visor y CAM.
        if self.stock_display.opacity_percent > 100 {
            return Err("Opacidad del bruto fuera del rango 0..100".into());
        }
        if !["solid", "edges", "solid_edges"].contains(&self.stock_display.mode.as_str()) {
            return Err("Modo de visualización desconocido".into());
        }
        if !["amber", "blue", "gray", "green"].contains(&self.stock_display.color.as_str()) {
            return Err("Color del bruto desconocido".into());
        }
        let stock = self.stock.as_ref().map(|s| Stock {
            min: s.min,
            size: s.size,
            visible: s.visible,
        });
        if let Some(stock) = &stock {
            stock.validate().map_err(str::to_owned)?;
        }
        validate_all(&self.obstacles, stock.as_ref().map(|s| s.min))?;
        let origin = self.to_origin()?;
        origin.rotation_basis().map_err(str::to_owned)?;
        if !origin.offset.iter().all(|v| v.is_finite()) {
            return Err("Offset CNC no finito".into());
        }
        if model_bounds.is_none() && !self.model_transform.is_identity() {
            return Err("No puede aplicarse transformacion sin STL".into());
        }
        let physical_bounds = model_bounds
            .map(|raw| self.model_transform.transformed_bounds(&raw))
            .transpose()?;
        if let (Some(stock), Some(bounds)) = (&stock, physical_bounds) {
            origin
                .model_position(stock, &bounds)
                .map_err(str::to_owned)?;
        } else if stock.is_some() || physical_bounds.is_some() {
            return Err("El bruto y el modelo deben existir juntos".into());
        }
        for op in &self.operations {
            op.validate(self.clearance_mm)?;
        }
        Ok(())
    }

    fn to_origin(&self) -> Result<WorkOrigin, String> {
        let reference = match self.origin.reference.as_str() {
            "stock" => OriginReference::Stock,
            "model" => OriginReference::Model,
            _ => return Err("Referencia del origen CNC desconocida".into()),
        };
        let point = match self.origin.point {
            SavedPoint::Corner(i) if i < 8 => OriginPoint::Corner(i),
            SavedPoint::Corner(_) => return Err("Esquina CNC fuera del rango 0..7".into()),
            SavedPoint::TopCenter => OriginPoint::TopCenter,
            SavedPoint::Center => OriginPoint::Center,
        };
        Ok(WorkOrigin {
            reference,
            point,
            offset: self.origin.offset,
            rotation_degrees: self.origin.rotation_degrees,
            visible: self.origin.visible,
        })
    }

    pub fn restore(&self, name: String, info: Option<StlInfo>) -> Result<Project, String> {
        self.validate(info.map(|i| i.bounds))?;
        let mut project = Project::default();
        if let Some(info) = info {
            project.loaded(name, info);
        }
        project.model_transform = self.model_transform;
        project.workspace = self.workspace;
        project.obstacles = self.obstacles.clone();
        project.clearance_mm = self.clearance_mm;
        if let Some(model) = &mut project.model {
            model.bounds = self.model_transform.transformed_bounds(&model.raw_bounds)?;
        }
        project.stock = self.stock.as_ref().map(|s| Stock {
            min: s.min,
            size: s.size,
            visible: s.visible,
        });
        project.stock_display = StockDisplay {
            mode: match self.stock_display.mode.as_str() {
                "solid" => StockMode::Solid,
                "edges" => StockMode::Edges,
                _ => StockMode::SolidEdges,
            },
            color: match self.stock_display.color.as_str() {
                "amber" => StockColor::Amber,
                "blue" => StockColor::Blue,
                "gray" => StockColor::Gray,
                _ => StockColor::Green,
            },
            opacity_percent: self.stock_display.opacity_percent,
        };
        project.model_color = self.model_color;
        project.origin = self.to_origin()?;
        project.operations = Operations {
            items: self
                .operations
                .iter()
                .map(SavedOperation::restore)
                .collect::<Result<Vec<_>, String>>()?,
        };
        project.selection = Selection::Model;
        Ok(project)
    }
}

impl ProjectDocument {
    pub fn validate(&self) -> Result<(), String> {
        if self.format != "LaguCAM" {
            return Err("No es un proyecto LaguCAM".into());
        }
        if self.version != FORMAT_VERSION {
            return Err(format!(
                "Versión .lagucam incompatible: {} (soportada: {})",
                self.version, FORMAT_VERSION
            ));
        }
        if self.units != "mm" {
            return Err("Unidades de proyecto no soportadas (solo mm)".into());
        }
        let bounds = self.stl.as_ref().map(|s| Bounds {
            min: s.bounds_min,
            max: s.bounds_max,
        });
        if let Some(stl) = &self.stl
            && (stl.path.as_os_str().is_empty()
                || stl.triangles == 0
                || stl.size_bytes != 84 + u64::from(stl.triangles) * 50
                || !valid_bounds(stl.bounds_min, stl.bounds_max)
                || stl.sample_fnv64.len() != 16
                || !stl.sample_fnv64.bytes().all(|b| b.is_ascii_hexdigit()))
        {
            return Err("Identidad STL inválida en el proyecto".into());
        }
        self.state.validate(bounds)
    }

    pub fn from_project(
        project: &Project,
        path: Option<&Path>,
        project_file: &Path,
    ) -> Result<Self, String> {
        let state = ProjectState::capture(project);
        let stl = match (&project.model, path) {
            (Some(model), Some(path)) => {
                let (size, count, signature, modified) = sample_identity(path)?;
                if size != model.size_bytes || count != model.triangles {
                    return Err("El STL cambió desde su importación; no se guarda una referencia incorrecta".into());
                }
                Some(StlReference {
                    path: make_relative(path, project_file),
                    size_bytes: size,
                    triangles: count,
                    bounds_min: model.raw_bounds.min,
                    bounds_max: model.raw_bounds.max,
                    sample_fnv64: signature,
                    modified_unix_ms: modified,
                })
            }
            (None, None) => None,
            _ => return Err("Referencia STL incompleta".into()),
        };
        let doc = Self {
            format: "LaguCAM".into(),
            version: FORMAT_VERSION,
            units: "mm".into(),
            stl,
            state,
        };
        doc.validate()?;
        Ok(doc)
    }

    pub fn resolve_stl(&self, project_file: &Path) -> Option<PathBuf> {
        self.stl.as_ref().map(|s| {
            if s.path.is_absolute() {
                s.path.clone()
            } else {
                project_file
                    .parent()
                    .unwrap_or_else(|| Path::new("."))
                    .join(&s.path)
            }
        })
    }

    pub fn check_stl(&self, path: &Path) -> Result<Option<String>, String> {
        let expected = self.stl.as_ref().ok_or("El proyecto no contiene STL")?;
        let (size, count, hash, modified) = sample_identity(path)?;
        if expected.size_bytes != size
            || expected.triangles != count
            || expected.sample_fnv64 != hash
        {
            return Ok(Some(
                "El STL asociado ha cambiado; se abrirá el archivo actual y se conservará la configuración del proyecto."
                    .into(),
            ));
        }
        if expected.modified_unix_ms != modified {
            Ok(Some("La fecha del STL cambió, pero las muestras coinciden; se verificarán sus límites al cargar".into()))
        } else {
            Ok(None)
        }
    }

    pub fn check_loaded(&self, info: StlInfo) -> Result<Option<String>, String> {
        let expected = self.stl.as_ref().ok_or("Proyecto sin STL")?;
        if expected.size_bytes != info.size_bytes
            || expected.triangles != info.triangles
            || !same_f64(expected.bounds_min, info.bounds.min)
            || !same_f64(expected.bounds_max, info.bounds.max)
        {
            return Ok(Some(
                "Los límites o metadatos del STL han cambiado; se usa la geometría actual y se conserva la configuración."
                    .into(),
            ));
        }
        Ok(None)
    }
}

/// Firma económica: ~320 KiB de lectura como máximo por comprobación, sin hash de 1 GiB.
pub(crate) fn sample_identity(path: &Path) -> Result<(u64, u32, String, Option<u64>), String> {
    let mut file =
        File::open(path).map_err(|e| format!("No se puede leer STL {}: {e}", path.display()))?;
    let metadata = file.metadata().map_err(|e| e.to_string())?;
    let size = metadata.len();
    if !metadata.is_file() || size < 84 {
        return Err("STL inexistente, vacío o inválido".into());
    }
    let mut head = [0; 84];
    file.read_exact(&mut head).map_err(|e| e.to_string())?;
    let triangles = u32::from_le_bytes(
        head[80..84]
            .try_into()
            .map_err(|_| "Cabecera STL incorrecta")?,
    );
    if triangles == 0 || size != 84 + u64::from(triangles) * 50 {
        return Err("Cabecera o longitud STL incorrecta".into());
    }
    let width = SAMPLE_LENGTH as u64;
    let locations = [
        0,
        size / 4,
        size / 2,
        size.saturating_mul(3) / 4,
        size.saturating_sub(width),
    ];
    let mut digest = 0xcbf29ce484222325_u64;
    for location in locations {
        file.seek(SeekFrom::Start(location))
            .map_err(|e| e.to_string())?;
        let count = (size - location).min(width) as usize;
        let mut sample = vec![0u8; count];
        file.read_exact(&mut sample).map_err(|e| e.to_string())?;
        for b in location.to_le_bytes().into_iter().chain(sample) {
            digest = (digest ^ u64::from(b)).wrapping_mul(0x100000001b3);
        }
    }
    let after = file.metadata().map_err(|e| e.to_string())?;
    if metadata.len() != after.len() || metadata.modified().ok() != after.modified().ok() {
        return Err("El STL cambió durante la comprobación".into());
    }
    let modified = metadata
        .modified()
        .ok()
        .and_then(|v| v.duration_since(UNIX_EPOCH).ok())
        .and_then(|v| u64::try_from(v.as_millis()).ok());
    Ok((size, triangles, format!("{digest:016x}"), modified))
}

/// Devuelve ruta relativa siempre que origen y proyecto compartan un volumen.
fn make_relative(source: &Path, project_file: &Path) -> PathBuf {
    let source = source
        .canonicalize()
        .unwrap_or_else(|_| source.to_path_buf());
    let base = project_file.parent().unwrap_or_else(|| Path::new("."));
    let base = base.canonicalize().unwrap_or_else(|_| base.to_path_buf());
    let left: Vec<_> = source.components().collect();
    let right: Vec<_> = base.components().collect();
    if left.first() != right.first() || left.is_empty() || right.is_empty() {
        return source;
    }
    let common = left.iter().zip(&right).take_while(|(a, b)| a == b).count();
    let mut path = PathBuf::new();
    for part in &right[common..] {
        if matches!(part, Component::Normal(_)) {
            path.push("..");
        } else {
            return source;
        }
    }
    for part in &left[common..] {
        path.push(part.as_os_str());
    }
    if path.as_os_str().is_empty() {
        source
    } else {
        path
    }
}

/// Convert the previous on-disk schema in memory. Keep the highest explicitly
/// configured (or old default) operation clearance; never lower a configured margin.
/// The file stays untouched until the operator explicitly saves the project.
fn migrate_v2_clearance(value: &mut serde_json::Value) -> Result<(), String> {
    let state = value
        .get_mut("state")
        .and_then(serde_json::Value::as_object_mut)
        .ok_or("Proyecto v2 sin estado valido")?;
    if state.contains_key("clearance_mm") {
        return Err("Proyecto v2 con despeje global inesperado".into());
    }
    let operations = state
        .get_mut("operations")
        .and_then(serde_json::Value::as_array_mut)
        .ok_or("Proyecto v2 sin operaciones validas")?;
    let mut global: Option<f64> = None;
    for op in operations {
        let Some(params) = op.get_mut("parallel_test") else {
            continue;
        };
        if params.is_null() {
            continue;
        }
        let params = params.as_object_mut().ok_or("Parametros v2 invalidos")?;
        let old = match params.remove("clearance_mm") {
            Some(v) => v.as_f64().ok_or("Despeje v2 invalido")?,
            None => DEFAULT_CLEARANCE_MM,
        };
        validate_clearance_mm(old)?;
        let approach = match params.get("approach_mm") {
            Some(v) => v.as_f64().ok_or("Aproximacion v2 invalida")?,
            None => ParallelTestParameters::default().approach_mm,
        };
        if !approach.is_finite() || approach <= 0.0 || approach >= old {
            return Err("Alturas de movimiento v2 invalidas".into());
        }
        global = Some(global.map_or(old, |previous| previous.max(old)));
    }
    state.insert(
        "clearance_mm".into(),
        serde_json::json!(global.unwrap_or(DEFAULT_CLEARANCE_MM)),
    );
    value["version"] = serde_json::json!(FORMAT_VERSION);
    Ok(())
}

pub fn read_project(path: &Path) -> Result<ProjectDocument, String> {
    let size = fs::metadata(path)
        .map_err(|e| format!("No se encuentra el proyecto: {e}"))?
        .len();
    if size > MAX_PROJECT_FILE {
        return Err("Proyecto demasiado grande (máximo 16 MiB)".into());
    }
    let bytes = fs::read(path).map_err(|e| format!("No se puede leer el proyecto: {e}"))?;
    let mut value: serde_json::Value =
        serde_json::from_slice(&bytes).map_err(|e| format!("JSON .lagucam inválido: {e}"))?;
    let version = value
        .get("version")
        .and_then(serde_json::Value::as_u64)
        .ok_or("Proyecto sin versión válida")?;
    if version == 2 {
        migrate_v2_clearance(&mut value)?;
    } else if version != u64::from(FORMAT_VERSION) {
        return Err(format!(
            "Versión .lagucam incompatible: {version} (soportada: {FORMAT_VERSION})"
        ));
    }
    let doc: ProjectDocument =
        serde_json::from_value(value).map_err(|e| format!("Datos .lagucam inválidos: {e}"))?;
    doc.validate()?;
    Ok(doc)
}

pub fn write_project(path: &Path, doc: &ProjectDocument) -> Result<(), String> {
    write_project_with(path, doc, replace_file)
}

fn write_project_with<F>(path: &Path, doc: &ProjectDocument, replace: F) -> Result<(), String>
where
    F: FnOnce(&Path, &Path, u128) -> Result<(), String>,
{
    doc.validate()?;
    let data = serde_json::to_vec_pretty(doc).map_err(|e| e.to_string())?;
    let parent = path.parent().ok_or("Ruta de proyecto sin carpeta")?;
    let parent = if parent.as_os_str().is_empty() {
        Path::new(".")
    } else {
        parent
    };
    if !parent.is_dir() {
        return Err("No existe el directorio de destino".into());
    }
    let name = path
        .file_name()
        .ok_or("Nombre de proyecto vacío")?
        .to_string_lossy();
    let stamp = std::time::SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_err(|e| e.to_string())?
        .as_nanos();
    let tmp = parent.join(format!(".{name}.{}.{}.tmp", std::process::id(), stamp));
    let result = (|| -> Result<(), String> {
        let mut file = OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&tmp)
            .map_err(|e| format!("No se puede crear archivo temporal: {e}"))?;
        file.write_all(&data)
            .map_err(|e| format!("Error al escribir temporal: {e}"))?;
        file.sync_all()
            .map_err(|e| format!("No se pudo sincronizar proyecto: {e}"))?;
        drop(file);
        replace(&tmp, path, stamp)?;
        Ok(())
    })();
    if result.is_err() {
        let _ = fs::remove_file(&tmp);
    }
    result
}

#[cfg(windows)]
fn replace_file(tmp: &Path, target: &Path, _stamp: u128) -> Result<(), String> {
    use std::os::windows::ffi::OsStrExt;
    #[link(name = "Kernel32")]
    unsafe extern "system" {
        #[link_name = "ReplaceFileW"]
        fn replace_file_w(
            old_name: *const u16,
            new_name: *const u16,
            backup_name: *const u16,
            flags: u32,
            exclude: *const std::ffi::c_void,
            reserved: *const std::ffi::c_void,
        ) -> i32;
    }
    if !target.exists() {
        return fs::rename(tmp, target).map_err(|e| e.to_string());
    }
    let wide = |path: &Path| {
        path.as_os_str()
            .encode_wide()
            .chain(Some(0))
            .collect::<Vec<u16>>()
    };
    let old = wide(target);
    let new = wide(tmp);
    // SAFETY: punteros UTF-16 terminados en cero; buffers viven durante la llamada síncrona.
    if unsafe {
        replace_file_w(
            old.as_ptr(),
            new.as_ptr(),
            std::ptr::null(),
            0,
            std::ptr::null(),
            std::ptr::null(),
        )
    } == 0
    {
        return Err(format!(
            "No se pudo reemplazar el proyecto: {}",
            std::io::Error::last_os_error()
        ));
    }
    Ok(())
}

#[cfg(not(windows))]
fn replace_file(tmp: &Path, target: &Path, _stamp: u128) -> Result<(), String> {
    fs::rename(tmp, target).map_err(|e| format!("Error en renombrado atómico: {e}"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::project::operations::{Operation, OperationKind, OperationStatus};
    use std::sync::atomic::{AtomicU64, Ordering};
    static RUN: AtomicU64 = AtomicU64::new(0);

    fn workspace() -> PathBuf {
        let n = RUN.fetch_add(1, Ordering::Relaxed);
        let dir =
            std::env::temp_dir().join(format!("lagucam_persist_test_{}_{}", std::process::id(), n));
        fs::create_dir_all(&dir).unwrap();
        dir
    }
    fn test_stl(path: &Path) -> StlInfo {
        let tris = [[[0.0f32, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 2.0]]];
        fs::write(path, crate::stl::tests::binary(&tris)).unwrap();
        StlInfo {
            triangles: 1,
            size_bytes: 134,
            bounds: Bounds {
                min: [0.0; 3],
                max: [1.0, 1.0, 2.0],
            },
        }
    }
    fn configured(info: StlInfo) -> Project {
        let mut project = Project::default();
        project.loaded("modelo.stl".into(), info);
        project.stock = Some(Stock {
            min: [-1.125, -0.25, -1.0],
            size: [4.25, 6.75, 8.875],
            visible: false,
        });
        project.stock_display = StockDisplay {
            mode: StockMode::SolidEdges,
            color: StockColor::Blue,
            opacity_percent: 62,
        };
        project.model_color = [12, 220, 33];
        project.origin = WorkOrigin {
            reference: OriginReference::Model,
            point: OriginPoint::Corner(7),
            offset: [-0.125, 0.25, 1.23456789012345],
            rotation_degrees: [30.0, -45.25, 12.75],
            visible: false,
        };
        project.operations.items = vec![
            Operation {
                name: "Primera".into(),
                active: true,
                visible: true,
                kind: OperationKind::Placeholder,
                area: Default::default(),
                conditions: Default::default(),
                status: OperationStatus::Ready,
                tool_id: Some("550e8400-e29b-41d4-a716-446655440000".into()),
                tool_number: Some(7),
                toolpath_id: None,
            },
            Operation {
                name: "Segunda".into(),
                active: true,
                visible: true,
                kind: OperationKind::Placeholder,
                area: Default::default(),
                conditions: Default::default(),
                status: OperationStatus::Error,
                tool_id: None,
                tool_number: None,
                toolpath_id: Some(7),
            },
        ];
        project
    }
    #[test]
    fn workspace_roundtrip_and_legacy_default() {
        let dir = workspace();
        let file = dir.join("workspace.lagucam");
        let mut project = Project::default();
        let legacy = ProjectDocument::from_project(&project, None, &file).unwrap();
        write_project(&file, &legacy).unwrap();
        let value: serde_json::Value = serde_json::from_slice(&fs::read(&file).unwrap()).unwrap();
        assert!(value["state"].get("workspace").is_none());
        let restored = read_project(&file)
            .unwrap()
            .state
            .restore(String::new(), None)
            .unwrap();
        assert_eq!(restored.workspace, Workspace::default());

        project.workspace = Workspace {
            margins: [1.25, 2.5, 3.75, 4.125],
            visible: true,
        };
        let doc = ProjectDocument::from_project(&project, None, &file).unwrap();
        write_project(&file, &doc).unwrap();
        let restored = read_project(&file)
            .unwrap()
            .state
            .restore(String::new(), None)
            .unwrap();
        assert_eq!(restored.workspace, project.workspace);
        assert_ne!(ProjectState::capture(&project), legacy.state);

        let mut invalid = serde_json::to_value(&doc).unwrap();
        invalid["state"]["workspace"]["margins"][0] = serde_json::json!(-1.0);
        fs::write(&file, serde_json::to_vec(&invalid).unwrap()).unwrap();
        assert!(read_project(&file).is_err());
        fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn obstacles_roundtrip_and_legacy_default() {
        let dir = workspace();
        let file = dir.join("obstacles.lagucam");
        let mut project = Project::default();
        let legacy = ProjectDocument::from_project(&project, None, &file).unwrap();
        write_project(&file, &legacy).unwrap();
        let value: serde_json::Value = serde_json::from_slice(&fs::read(&file).unwrap()).unwrap();
        assert!(value["state"].get("obstacles").is_none());
        assert!(read_project(&file).unwrap().state.obstacles.is_empty());
        let mut obstacle = Obstacle::new("Mordaza".into());
        obstacle.offset = [-20.25, 30.5, 0.125];
        obstacle.visible = false;
        obstacle.active = false;
        project.obstacles.push(obstacle);
        let doc = ProjectDocument::from_project(&project, None, &file).unwrap();
        write_project(&file, &doc).unwrap();
        let loaded = read_project(&file)
            .unwrap()
            .state
            .restore(String::new(), None)
            .unwrap();
        assert_eq!(loaded.obstacles, project.obstacles);
        assert!(!loaded.obstacles[0].active);
        assert!(!loaded.obstacles[0].visible);
        // Los archivos anteriores no tenian active: incluir el obstaculo aunque estuviese oculto.
        let mut legacy_json = serde_json::to_value(&doc).unwrap();
        legacy_json["state"]["obstacles"][0]
            .as_object_mut()
            .unwrap()
            .remove("active");
        fs::write(&file, serde_json::to_vec(&legacy_json).unwrap()).unwrap();
        let restored = read_project(&file)
            .unwrap()
            .state
            .restore(String::new(), None)
            .unwrap();
        assert!(restored.obstacles[0].active);
        assert!(!restored.obstacles[0].visible);
        assert_ne!(ProjectState::capture(&project), legacy.state);
        // Cotas Z negativas de proyectos anteriores: conservar sin migracion silenciosa.
        let mut old = doc.clone();
        old.state.obstacles[0].offset[2] = -3.0;
        write_project(&file, &old).unwrap();
        let reloaded = read_project(&file)
            .unwrap()
            .state
            .restore(String::new(), None)
            .unwrap();
        assert_eq!(reloaded.obstacles[0].offset[2], -3.0);
        let mut invalid = doc.clone();
        invalid
            .state
            .obstacles
            .push(invalid.state.obstacles[0].clone());
        assert!(invalid.validate().is_err());
        let mut invalid = doc;
        invalid.state.obstacles[0].size[2] = 0.0;
        assert!(invalid.validate().is_err());
        fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn roundtrip_all_settings_and_exact_f64() {
        let dir = workspace();
        let stl = dir.join("modelo.stl");
        let info = test_stl(&stl);
        let project = configured(info);
        let file = dir.join("ejemplo.lagucam");
        let doc = ProjectDocument::from_project(&project, Some(&stl), &file).unwrap();
        write_project(&file, &doc).unwrap();
        let restored = read_project(&file).unwrap();
        assert_eq!(doc, restored);
        assert_eq!(restored.units, "mm");
        assert_eq!(
            restored.stl.as_ref().unwrap().path.as_path(),
            Path::new("modelo.stl")
        );
        let reloaded = restored
            .state
            .restore("modelo.stl".into(), Some(info))
            .unwrap();
        assert_eq!(
            ProjectState::capture(&reloaded),
            ProjectState::capture(&project)
        );
        for (a, b) in reloaded
            .stock
            .unwrap()
            .min
            .into_iter()
            .zip(project.stock.unwrap().min)
        {
            assert_eq!(a.to_bits(), b.to_bits());
        }
        fs::remove_dir_all(dir).unwrap();
    }
    #[test]
    fn operation_active_roundtrips_and_legacy_defaults_to_active() {
        let mut project = Project::default();
        let index = project.operations.add_new().unwrap();
        project.operations.items[index].active = false;
        let saved = ProjectState::capture(&project);
        let mut json = serde_json::to_value(&saved).unwrap();
        assert_eq!(json["operations"][0]["active"], false);
        let restored: ProjectState = serde_json::from_value(json.clone()).unwrap();
        let restored = restored.restore(String::new(), None).unwrap();
        assert!(!restored.operations.items[0].active);

        json["operations"][0]
            .as_object_mut()
            .unwrap()
            .remove("active");
        let legacy: ProjectState = serde_json::from_value(json).unwrap();
        let legacy = legacy.restore(String::new(), None).unwrap();
        assert!(legacy.operations.items[0].active);
    }

    #[test]
    fn operation_visibility_roundtrips_and_legacy_defaults_visible() {
        let mut project = Project::default();
        let index = project.operations.add_new().unwrap();
        project.operations.items[index].visible = false;
        let saved = ProjectState::capture(&project);
        let mut json = serde_json::to_value(&saved).unwrap();
        assert_eq!(json["operations"][0]["visible"], false);
        let restored: ProjectState = serde_json::from_value(json.clone()).unwrap();
        assert!(
            !restored
                .restore(String::new(), None)
                .unwrap()
                .operations
                .items[0]
                .visible
        );
        json["operations"][0]
            .as_object_mut()
            .unwrap()
            .remove("visible");
        let legacy: ProjectState = serde_json::from_value(json).unwrap();
        assert!(
            legacy
                .restore(String::new(), None)
                .unwrap()
                .operations
                .items[0]
                .visible
        );
    }

    #[test]
    fn tool_number_is_optional_and_survives_project_roundtrip() {
        let mut project = Project::default();
        let index = project.operations.add_new().unwrap();
        let saved_legacy = ProjectState::capture(&project);
        let json_legacy = serde_json::to_value(&saved_legacy).unwrap();
        assert!(json_legacy["operations"][0].get("tool_number").is_none());

        project.operations.items[index].tool_number = Some(18);
        let saved = ProjectState::capture(&project);
        let json = serde_json::to_value(&saved).unwrap();
        assert_eq!(json["operations"][0]["tool_number"], 18);
        let loaded: ProjectState = serde_json::from_value(json.clone()).unwrap();
        assert_eq!(
            loaded
                .restore(String::new(), None)
                .unwrap()
                .operations
                .items[0]
                .tool_number,
            Some(18)
        );

        let legacy: ProjectState = serde_json::from_value(json_legacy).unwrap();
        assert_eq!(
            legacy
                .restore(String::new(), None)
                .unwrap()
                .operations
                .items[0]
                .tool_number,
            None
        );

        for invalid in [0, 10_000] {
            let mut changed = loaded.clone();
            changed.operations[0].tool_number = Some(invalid);
            assert!(changed.validate(None).is_err());
        }
    }
    #[test]
    fn operation_tool_id_is_uuid_in_json_and_restores_without_conversion() {
        const UUID: &str = "550e8400-e29b-41d4-a716-446655440000";
        let mut project = Project::default();
        project.operations.items.push(Operation {
            name: "Acabado".into(),
            active: true,
            visible: true,
            kind: OperationKind::Placeholder,
            area: Default::default(),
            conditions: Default::default(),
            status: OperationStatus::NotCalculated,
            tool_id: Some(UUID.into()),
            tool_number: None,
            toolpath_id: None,
        });
        let saved = ProjectState::capture(&project);
        let value = serde_json::to_value(&saved).unwrap();
        assert_eq!(value["operations"][0]["tool_id"].as_str(), Some(UUID));
        let loaded: ProjectState = serde_json::from_value(value.clone()).unwrap();
        let restored = loaded.restore(String::new(), None).unwrap();
        assert_eq!(restored.operations.items[0].tool_id.as_deref(), Some(UUID));

        let mut malformed = loaded;
        malformed.operations[0].tool_id = Some("not-a-uuid".into());
        assert!(malformed.validate(None).is_err());
        let mut numeric = value;
        numeric["operations"][0]["tool_id"] = serde_json::json!(42);
        assert!(serde_json::from_value::<ProjectState>(numeric).is_err());
    }

    #[test]
    fn global_clearance_roundtrip_and_v2_migration() {
        let dir = workspace();
        let file = dir.join("p.lagucam");
        let mut project = Project::default();
        project.operations.add_parallel_test().unwrap();
        project.operations.add_parallel_test().unwrap();
        project.clearance_mm = 21.0;
        let document = ProjectDocument::from_project(&project, None, &file).unwrap();
        write_project(&file, &document).unwrap();
        let loaded = read_project(&file).unwrap();
        assert_eq!(
            loaded
                .state
                .restore(String::new(), None)
                .unwrap()
                .clearance_mm,
            21.0
        );
        let mut v2 = serde_json::to_value(document).unwrap();
        v2["version"] = serde_json::json!(2);
        v2["state"].as_object_mut().unwrap().remove("clearance_mm");
        v2["state"]["operations"][0]["parallel_test"]["clearance_mm"] = serde_json::json!(14.0);
        v2["state"]["operations"][1]["parallel_test"]["clearance_mm"] = serde_json::json!(19.0);
        let bytes = serde_json::to_vec(&v2).unwrap();
        fs::write(&file, &bytes).unwrap();
        let migrated = read_project(&file).unwrap();
        assert_eq!(migrated.version, FORMAT_VERSION);
        assert_eq!(migrated.state.clearance_mm, 19.0);
        assert_eq!(fs::read(&file).unwrap(), bytes);
        v2["state"]["operations"][0]["parallel_test"]["clearance_mm"] = serde_json::json!(1.0);
        fs::write(&file, serde_json::to_vec(&v2).unwrap()).unwrap();
        assert!(read_project(&file).is_err());
        fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn old_numeric_project_schema_is_explicitly_rejected() {
        let dir = workspace();
        let file = dir.join("v1.lagucam");
        let mut document = ProjectDocument::from_project(&Project::default(), None, &file).unwrap();
        document.version = 1;
        fs::write(&file, serde_json::to_vec(&document).unwrap()).unwrap();
        assert!(read_project(&file).unwrap_err().contains("Versión"));
        fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn relative_move_and_modified_stl_detection() {
        let dir = workspace();
        let sub = dir.join("saved");
        fs::create_dir_all(&sub).unwrap();
        let stl = dir.join("modelo.stl");
        let info = test_stl(&stl);
        let file = sub.join("p.lagucam");
        let doc = ProjectDocument::from_project(&configured(info), Some(&stl), &file).unwrap();
        assert!(doc.stl.as_ref().unwrap().path.is_relative());
        assert_eq!(
            doc.resolve_stl(&file).unwrap().canonicalize().unwrap(),
            stl.canonicalize().unwrap()
        );
        let relocated = dir.join("another_location");
        fs::create_dir_all(relocated.join("saved")).unwrap();
        fs::copy(&stl, relocated.join("modelo.stl")).unwrap();
        let relocated_file = relocated.join("saved").join("p.lagucam");
        assert_eq!(
            doc.resolve_stl(&relocated_file)
                .unwrap()
                .canonicalize()
                .unwrap(),
            relocated.join("modelo.stl").canonicalize().unwrap()
        );
        assert!(doc.check_stl(&stl).is_ok());
        let bytes = fs::read(&stl).unwrap();
        let mut changed = bytes.clone();
        changed[4] ^= 0x20;
        fs::write(&stl, changed).unwrap();
        assert!(doc.check_stl(&stl).unwrap().is_some());
        fs::remove_file(&stl).unwrap();
        assert!(doc.check_stl(&stl).is_err());
        fs::remove_dir_all(dir).unwrap();
    }
    #[test]
    fn corrupt_json_version_and_geometry_fail_without_overwrite() {
        let dir = workspace();
        let file = dir.join("p.lagucam");
        fs::write(&file, b"{broken").unwrap();
        assert!(read_project(&file).is_err());
        let stl = dir.join("m.stl");
        let info = test_stl(&stl);
        let project = configured(info);
        let mut doc = ProjectDocument::from_project(&project, Some(&stl), &file).unwrap();
        doc.version += 1;
        let incompatible = serde_json::to_vec(&doc).unwrap();
        fs::write(&file, &incompatible).unwrap();
        assert!(read_project(&file).is_err());
        fs::write(&file, b"{broken").unwrap();
        assert!(write_project(&file, &doc).is_err());
        doc.version = FORMAT_VERSION;
        doc.state.stock.as_mut().unwrap().size[1] = -2.0;
        assert!(write_project(&file, &doc).is_err());
        doc.state.stock.as_mut().unwrap().size[1] = 6.75;
        doc.state.origin.point = SavedPoint::Corner(11);
        assert!(write_project(&file, &doc).is_err());
        doc.state.origin.point = SavedPoint::Corner(7);
        doc.state.origin.offset[0] = f64::NAN;
        assert!(write_project(&file, &doc).is_err());
        assert_eq!(fs::read(&file).unwrap(), b"{broken");
        fs::remove_dir_all(dir).unwrap();
    }
    #[test]
    fn repeated_saves_replace_project_without_recovery_files() {
        let dir = workspace();
        let file = dir.join("repeated.lagucam");
        let mut doc = ProjectDocument::from_project(&Project::default(), None, &file).unwrap();
        write_project(&file, &doc).unwrap();
        doc.state.model_color = [7, 11, 13];
        write_project(&file, &doc).unwrap();
        assert_eq!(read_project(&file).unwrap(), doc);
        let files: Vec<_> = fs::read_dir(&dir)
            .unwrap()
            .map(|entry| entry.unwrap().file_name())
            .collect();
        assert_eq!(files, vec![std::ffi::OsString::from("repeated.lagucam")]);
        fs::remove_dir_all(dir).unwrap();
    }
    #[test]
    fn failed_replacement_preserves_existing_document() {
        let dir = workspace();
        let file = dir.join("p.lagucam");
        let doc = ProjectDocument::from_project(&Project::default(), None, &file).unwrap();
        write_project(&file, &doc).unwrap();
        let before = fs::read(&file).unwrap();
        // Sin permisos de escribir en carpeta o destino inválido debe conservar el anterior.
        let invalid = dir.join("no_existe").join("p.lagucam");
        assert!(write_project(&invalid, &doc).is_err());
        let mut replacement = doc.clone();
        replacement.state.model_color = [1, 2, 3];
        assert!(
            write_project_with(&file, &replacement, |_, _, _| {
                Err("Fallo simulado durante la sustitución".into())
            })
            .is_err()
        );
        assert_eq!(fs::read(&file).unwrap(), before);
        fs::remove_dir_all(dir).unwrap();
    }
    #[test]
    fn mismatched_metadata_warns_without_changing_saved_state() {
        let dir = workspace();
        let path = dir.join("m.stl");
        let info = test_stl(&path);
        let doc =
            ProjectDocument::from_project(&configured(info), Some(&path), &dir.join("p.lagucam"))
                .unwrap();
        let previous = ProjectState::capture(&configured(info));
        let mismatched = StlInfo {
            triangles: 2,
            ..info
        };
        assert!(doc.check_loaded(mismatched).unwrap().is_some());
        assert_eq!(ProjectState::capture(&configured(info)), previous);
        fs::remove_dir_all(dir).unwrap();
    }
    #[test]
    fn updated_stl_bounds_keep_saved_project_settings() {
        let dir = workspace();
        let path = dir.join("modelo.stl");
        let original = test_stl(&path);
        let doc = ProjectDocument::from_project(
            &configured(original),
            Some(&path),
            &dir.join("p.lagucam"),
        )
        .unwrap();
        let altered = [[[0.0f32, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 1.0, 3.0]]];
        fs::write(&path, crate::stl::tests::binary(&altered)).unwrap();
        assert!(doc.check_stl(&path).unwrap().is_some());
        let current = StlInfo {
            bounds: Bounds {
                min: [0.0; 3],
                max: [2.0, 1.0, 3.0],
            },
            ..original
        };
        assert!(doc.check_loaded(current).unwrap().is_some());
        let restored = doc
            .state
            .restore("modelo.stl".into(), Some(current))
            .unwrap();
        assert_eq!(ProjectState::capture(&restored), doc.state);
        assert_eq!(restored.model.unwrap().bounds.max, [2.0, 1.0, 3.0]);
        fs::remove_dir_all(dir).unwrap();
    }
}

#[cfg(test)]
mod parallel_test_persistence_tests {
    use super::*;
    use crate::project::operations::{OperationKind, OperationStatus};

    #[test]
    fn saves_independent_parameters_and_restores_without_cached_toolpath() {
        let mut project = Project::default();
        project.operations.add_parallel_test().unwrap();
        project.operations.add_parallel_test().unwrap();
        if let OperationKind::ParallelTest(ref mut p) = project.operations.items[1].kind {
            p.stepover = 3.75;
            p.along_x = false;
        }
        project.operations.items[0].status = OperationStatus::Ready;
        let saved = ProjectState::capture(&project);
        saved.validate(None).unwrap();
        assert_eq!(saved.operations[0].status, "not_calculated");
        let bytes = serde_json::to_vec(&saved).unwrap();
        let decoded: ProjectState = serde_json::from_slice(&bytes).unwrap();
        let restored = decoded.restore(String::new(), None).unwrap();
        assert_eq!(
            restored.operations.items[0].status,
            OperationStatus::NotCalculated
        );
        assert_eq!(
            restored.operations.items[1].status,
            OperationStatus::NotCalculated
        );
        match &restored.operations.items[1].kind {
            OperationKind::ParallelTest(p) => {
                assert_eq!(p.stepover, 3.75);
                assert!(!p.along_x);
            }
            _ => panic!("No se restauro la estrategia TEST"),
        }
    }

    #[test]
    fn project_roundtrip_keeps_cutting_conditions_per_operation() {
        let mut project = Project::default();
        let a = project.operations.add_parallel_test().unwrap();
        let b = project.operations.add_parallel_test().unwrap();
        project.operations.items[a].conditions.feed_mm_min = Some(1234.25);
        project.operations.items[a].conditions.spindle_rpm = Some(14000.5);
        project.operations.items[b].conditions.feed_mm_min = None;
        project.operations.items[b].conditions.spindle_rpm = Some(8123.0);
        let saved = ProjectState::capture(&project);
        let json = serde_json::to_value(&saved).unwrap();
        assert_eq!(
            json["operations"][a]["parallel_test"]["cutting_feed_mm_min"].as_f64(),
            Some(1234.25)
        );
        assert!(
            json["operations"][b]["parallel_test"]
                .get("cutting_feed_mm_min")
                .is_none()
        );
        let decoded: ProjectState = serde_json::from_value(json.clone()).unwrap();
        let restored = decoded.restore(String::new(), None).unwrap();
        for i in [a, b] {
            assert_eq!(
                restored.operations.items[i].conditions,
                project.operations.items[i].conditions
            );
            assert_eq!(
                restored.operations.items[i].kind,
                project.operations.items[i].kind
            );
        }
        assert_eq!(
            serde_json::to_value(ProjectState::capture(&restored)).unwrap(),
            json
        );
    }

    #[test]
    fn rejects_missing_or_bad_parallel_parameters() {
        let mut project = Project::default();
        project.operations.add_parallel_test().unwrap();
        let mut saved = ProjectState::capture(&project);
        saved.operations[0].parallel_test = None;
        assert!(saved.validate(None).is_err());
        saved = ProjectState::capture(&project);
        saved.operations[0].parallel_test.as_mut().unwrap().diameter = f64::INFINITY;
        assert!(saved.validate(None).is_err());
    }
}

#[cfg(test)]
mod g23_project_persistence_tests {
    use super::*;
    use crate::project::operations::OperationKind;

    #[test]
    fn project_keeps_independent_allowances_and_legacy_defaults() {
        let mut project = Project::default();
        let first = project.operations.add_parallel_test().unwrap();
        let second = project.operations.add_parallel_test().unwrap();
        if let OperationKind::ParallelTest(ref mut p) = project.operations.items[first].kind {
            p.allowance_mm = 3.0;
        }
        if let OperationKind::ParallelTest(ref mut p) = project.operations.items[second].kind {
            p.allowance_mm = 1.0;
        }
        let saved = ProjectState::capture(&project);
        saved.validate(None).unwrap();
        let json = serde_json::to_value(&saved).unwrap();
        assert_eq!(
            json["operations"][0]["parallel_test"]["allowance_mm"].as_f64(),
            Some(3.0)
        );
        assert_eq!(
            json["operations"][1]["parallel_test"]["allowance_mm"].as_f64(),
            Some(1.0)
        );
        let loaded: ProjectState = serde_json::from_value(json.clone()).unwrap();
        let restored = loaded.restore(String::new(), None).unwrap();
        let get = |i: usize| match &restored.operations.items[i].kind {
            OperationKind::ParallelTest(p) => p.allowance_mm,
            _ => panic!("Missing TEST operation"),
        };
        assert_eq!((get(0), get(1)), (3.0, 1.0));

        // Proyecto anterior: se omite la clave en ambas operaciones.
        let mut legacy = json;
        for op in legacy["operations"].as_array_mut().unwrap() {
            op["parallel_test"]
                .as_object_mut()
                .unwrap()
                .remove("allowance_mm");
        }
        let decoded: ProjectState = serde_json::from_value(legacy).unwrap();
        decoded.validate(None).unwrap();
        let restored = decoded.restore(String::new(), None).unwrap();
        for op in &restored.operations.items {
            match &op.kind {
                OperationKind::ParallelTest(p) => assert_eq!(p.allowance_mm, 0.0),
                _ => panic!("Expected TEST"),
            }
        }
    }

    #[test]
    fn malformed_allowance_does_not_validate_project() {
        let mut project = Project::default();
        project.operations.add_parallel_test().unwrap();
        let mut saved = ProjectState::capture(&project);
        saved.operations[0]
            .parallel_test
            .as_mut()
            .unwrap()
            .allowance_mm = -1.0;
        assert!(saved.validate(None).is_err());
        saved.operations[0]
            .parallel_test
            .as_mut()
            .unwrap()
            .allowance_mm = f64::NAN;
        assert!(saved.validate(None).is_err());
    }
}
