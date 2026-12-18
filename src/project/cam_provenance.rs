//! Procedencia comun e invalidacion de los resultados CAM.
//!
//! No almacena trayectorias en .lagucam ni certifica colisiones. Se conserva
//! la hipotesis actual: una unidad STL equivale a un milimetro.

use super::{Project, cam_mounting::CamMounting, persistence::sample_identity};
use crate::tools::{
    cam_adapter::{ToolSignature, signature_current},
    model::ToolLibrary,
};
use crate::{
    cam_material_prefix::CamMaterialIdentity,
    strategies::{MaterialRequirement, StrategyCalculationInputs},
};
use std::{
    fs,
    path::{Path, PathBuf},
    time::SystemTime,
};

/// Instantanea inmutable de los datos realmente usados por un calculo.
/// El origen CNC no pertenece aqui: se reproyecta sin alterar contactos.
#[derive(Clone, Debug)]
pub struct CamProvenance {
    model_session: u64,
    source_path: PathBuf,
    source_len: u64,
    source_triangles: u32,
    source_sample_fnv64: String,
    source_modified: SystemTime,
    model_bounds_min: [f64; 3],
    model_bounds_max: [f64; 3],
    model_transform: super::model_transform::ModelTransform,
    stock_min: [f64; 3],
    stock_size: [f64; 3],
    tool: ToolSignature,
    calculation: StrategyCalculationInputs,
    material_identity: Option<CamMaterialIdentity>,
    mounting: Option<CamMounting>,
    area: super::operations::OperationArea,
    area_in_model: super::operations::AreaBounds,
    clearance_mm: f64,
    geometry_step_mm: Option<f64>,
    version: u32,
}

impl CamProvenance {
    /// Firma efectiva conservada junto al resultado CAM, no tomada de una seleccion UI.
    pub fn tool_signature(&self) -> &ToolSignature {
        &self.tool
    }

    pub fn capture(
        project: &Project,
        operation_index: usize,
        source_path: &Path,
        tool: ToolSignature,
        geometry_step_mm: Option<f64>,
    ) -> Result<Self, String> {
        Self::capture_with_material(
            project,
            operation_index,
            source_path,
            tool,
            geometry_step_mm,
            None,
        )
    }

    /// La identidad debe proceder del prefijo capturado antes de lanzar el trabajo.
    /// La sesion verifica su vigencia al sincronizar y al publicar.
    pub(crate) fn capture_with_material(
        project: &Project,
        operation_index: usize,
        source_path: &Path,
        tool: ToolSignature,
        geometry_step_mm: Option<f64>,
        material_identity: Option<CamMaterialIdentity>,
    ) -> Result<Self, String> {
        crate::options::validate_geometry_step(geometry_step_mm)?;
        let model = project.model.as_ref().ok_or("Falta el STL del proyecto")?;
        let stock = project.stock.as_ref().ok_or("Falta configurar el bruto")?;
        stock.validate().map_err(str::to_owned)?;
        let operation = project
            .operations
            .items
            .get(operation_index)
            .ok_or("No existe la operacion CAM")?;
        let calculation =
            StrategyCalculationInputs::from_kind(&operation.kind, operation.conditions)?
                .ok_or("La operacion no tiene una estrategia CAM")?;
        operation
            .kind
            .validate_with_clearance(project.clearance_mm)?;
        operation
            .kind
            .validate_area_for_calculation(operation.area, project)?;
        let area_in_model = operation.area.model_bounds(project)?;
        let requirement = calculation.material_requirement();
        if material_identity.is_none() {
            requirement.ensure_supported()?;
        } else if requirement != MaterialRequirement::PreviousActiveOperations {
            return Err("Una estrategia independiente no admite material CAM previo".into());
        }
        let mounting = calculation.capture_mounting(project)?;
        if operation.tool_id.as_deref() != Some(tool.tool_id.as_str()) {
            return Err("La herramienta CAM no coincide con la operacion".into());
        }
        let path = source_path
            .canonicalize()
            .map_err(|e| format!("No se puede resolver el STL para CAM: {e}"))?;
        let metadata =
            fs::metadata(&path).map_err(|e| format!("No se pueden leer metadatos STL: {e}"))?;
        if !metadata.is_file() {
            return Err("La referencia STL no es un archivo".into());
        }
        let modified = metadata
            .modified()
            .map_err(|e| format!("No se puede verificar la fecha del STL: {e}"))?;
        let (source_len, source_triangles, signature, _) = sample_identity(&path)?;
        if source_len != model.size_bytes || source_triangles != model.triangles {
            return Err("El STL ha cambiado desde que se importo".into());
        }
        Ok(Self {
            model_session: project.model_session,
            source_path: path,
            source_len,
            source_triangles,
            source_sample_fnv64: signature,
            source_modified: modified,
            model_bounds_min: model.bounds.min,
            model_bounds_max: model.bounds.max,
            model_transform: project.model_transform,
            stock_min: stock.min,
            stock_size: stock.size,
            tool,
            calculation,
            material_identity,
            mounting,
            area: operation.area,
            area_in_model,
            clearance_mm: project.clearance_mm,
            geometry_step_mm,
            version: calculation.version(),
        })
    }

    /// Comprobacion barata para cada ciclo UI: no recorre ni relee el STL.
    /// Una modificacion de archivo que falsee tambien fecha y tamano puede
    /// escapar a esta comprobacion; la firma muestreada se revisa al terminar.
    pub fn is_current(
        &self,
        project: &Project,
        operation_index: usize,
        library: &ToolLibrary,
        geometry_step_mm: Option<f64>,
    ) -> bool {
        // Sin el registro de resultados no se puede acreditar un prefijo.
        self.material_identity.is_none()
            && self.local_current(project, operation_index, library, geometry_step_mm)
    }

    pub(crate) fn material_identity(&self) -> Option<&CamMaterialIdentity> {
        self.material_identity.as_ref()
    }

    /// Vigencia de las entradas propias. No acredita las dependencias externas.
    /// CamResults valida el prefijo en orden, sin recursion.
    pub(crate) fn local_current(
        &self,
        project: &Project,
        operation_index: usize,
        library: &ToolLibrary,
        geometry_step_mm: Option<f64>,
    ) -> bool {
        let Some(model) = &project.model else {
            return false;
        };
        let Some(stock) = &project.stock else {
            return false;
        };
        let Some(op) = project.operations.items.get(operation_index) else {
            return false;
        };
        let Ok(Some(calculation)) = StrategyCalculationInputs::from_kind(&op.kind, op.conditions)
        else {
            return false;
        };
        if (calculation.material_requirement() == MaterialRequirement::PreviousActiveOperations)
            != self.material_identity.is_some()
            || self.model_session != project.model_session
            || self.version != calculation.version()
            || self.geometry_step_mm != geometry_step_mm
            || model.size_bytes != self.source_len
            || model.triangles != self.source_triangles
            || model.bounds.min != self.model_bounds_min
            || model.bounds.max != self.model_bounds_max
            || project.model_transform != self.model_transform
            || stock.min != self.stock_min
            || stock.size != self.stock_size
            || self.clearance_mm != project.clearance_mm
            || self.calculation != calculation
            || self
                .mounting
                .as_ref()
                .is_some_and(|mount| !mount.is_current(project))
            || self.area != op.area
            || op.area.model_bounds(project).ok() != Some(self.area_in_model)
            || !signature_current(library, op.tool_id.as_deref(), &self.tool)
        {
            return false;
        }
        let Ok(metadata) = fs::metadata(&self.source_path) else {
            return false;
        };
        metadata.is_file()
            && metadata.len() == self.source_len
            && metadata
                .modified()
                .is_ok_and(|date| date == self.source_modified)
    }

    /// Identidad de la geometria objetivo, independiente de la operacion.
    pub(crate) fn same_target_geometry(&self, other: &Self) -> bool {
        self.model_session == other.model_session
            && self.source_path == other.source_path
            && self.source_len == other.source_len
            && self.source_triangles == other.source_triangles
            && self.source_modified == other.source_modified
            && self.source_sample_fnv64 == other.source_sample_fnv64
            && self.model_transform == other.model_transform
            && self.model_bounds_min == other.model_bounds_min
            && self.model_bounds_max == other.model_bounds_max
            && self.geometry_step_mm == other.geometry_step_mm
    }

    pub(crate) fn target_geometry_current(&self, project: &Project, step: Option<f64>) -> bool {
        self.model_session == project.model_session
            && project.model.as_ref().is_some_and(|model| {
                model.size_bytes == self.source_len
                    && model.triangles == self.source_triangles
                    && model.bounds.min == self.model_bounds_min
                    && model.bounds.max == self.model_bounds_max
                    && project.model_transform == self.model_transform
                    && step == self.geometry_step_mm
            })
            && fs::metadata(&self.source_path).is_ok_and(|m| {
                m.len() == self.source_len && m.modified().is_ok_and(|t| t == self.source_modified)
            })
    }

    /// Revision de la firma muestreada del STL antes de aceptar el resultado.
    /// No es un hash completo ni una comprobacion anticolisiones.
    pub fn source_samples_current(&self) -> bool {
        sample_identity(&self.source_path).is_ok_and(|(len, triangles, signature, _)| {
            len == self.source_len
                && triangles == self.source_triangles
                && signature == self.source_sample_fnv64
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        project::{
            model::ModelReference, operations::OperationKind, origin::WorkOrigin, stock::Stock,
        },
        stl::Bounds,
        tools::{
            cam_adapter::resolve_cutter,
            model::{Tool, ToolGeometry, ToolKind},
        },
    };
    use std::sync::atomic::{AtomicUsize, Ordering};

    static NEXT_TEST: AtomicUsize = AtomicUsize::new(0);

    fn sample_fixture() -> (Project, ToolLibrary, PathBuf, CamProvenance) {
        let path = std::env::temp_dir().join(format!(
            "lagucam_p1a_{}_{}.stl",
            std::process::id(),
            NEXT_TEST.fetch_add(1, Ordering::Relaxed)
        ));
        let mut stl = vec![0u8; 134];
        stl[80..84].copy_from_slice(&1u32.to_le_bytes());
        fs::write(&path, stl).unwrap();
        let bounds = Bounds {
            min: [0.0; 3],
            max: [3.0; 3],
        };
        let mut project = Project {
            model: Some(ModelReference {
                name: "patron.stl".into(),
                bounds,
                raw_bounds: bounds,
                triangles: 1,
                size_bytes: 134,
            }),
            stock: Some(Stock::from_bounds(&bounds)),
            ..Default::default()
        };
        let index = project.operations.add_parallel_test().unwrap();
        let mut library = ToolLibrary::default();
        let mut cutter = Tool::blank(ToolKind::BallNose);
        cutter.name = "Fresa esferica de prueba".into();
        cutter.geometry = ToolGeometry::BallNose {
            cutting_diameter_mm: 4.0,
        };
        cutter.cutting_length_mm = 15.0;
        cutter.shank_diameter_mm = 4.0;
        cutter.total_length_mm = 30.0;
        let id = library.add(cutter).unwrap();
        project.operations.items[index].tool_id = Some(id.clone());
        let signature = resolve_cutter(&library, Some(&id), 1.0).unwrap().signature;
        let provenance = CamProvenance::capture(&project, index, &path, signature, None).unwrap();
        (project, library, path, provenance)
    }

    #[test]
    fn rough_z_registration_provenance_tracks_feed_mount_and_parameters() {
        use crate::project::{obstacle::Obstacle, operations::OperationArea};
        use crate::strategies::rough_z_params::MaterialSource;
        let (mut project, mut library, path, parallel) = sample_fixture();
        let id = project.operations.items[0].tool_id.clone().unwrap();
        let mut tool = library.get(&id).unwrap().clone();
        tool.geometry = ToolGeometry::Flat {
            cutting_diameter_mm: 4.0,
        };
        library.replace(tool).unwrap();
        let signature = resolve_cutter(&library, Some(&id), 1.0).unwrap().signature;
        project.operations.items[0].kind = OperationKind::RoughZ(Default::default());
        project.operations.items[0].area = OperationArea::Stock;
        let mut obstacle = Obstacle::new("Mordaza".into());
        obstacle.size = [1.0; 3];
        obstacle.offset = [1.0, 1.0, 0.0];
        project.obstacles.push(obstacle);
        let stamp = CamProvenance::capture(&project, 0, &path, signature.clone(), None).unwrap();
        assert!(stamp.same_target_geometry(&parallel));
        assert!(stamp.is_current(&project, 0, &library, None));
        project.obstacles[0].visible = false;
        project.obstacles[0].name = "Renombrado".into();
        project.workspace.visible = true;
        project.operations.items[0].conditions.spindle_rpm = Some(16000.0);
        assert!(stamp.is_current(&project, 0, &library, None));
        let feed = project.operations.items[0].conditions.feed_mm_min;
        project.operations.items[0].conditions.feed_mm_min = Some(1200.0);
        assert!(!stamp.is_current(&project, 0, &library, None));
        project.operations.items[0].conditions.feed_mm_min = feed;
        project.workspace.margins[0] = 2.0;
        assert!(!stamp.is_current(&project, 0, &library, None));
        project.workspace.margins[0] = 0.0;
        project.obstacles[0].offset[0] += 1.0;
        assert!(!stamp.is_current(&project, 0, &library, None));
        project.obstacles[0].offset[0] -= 1.0;
        project.obstacles[0].active = false;
        assert!(!stamp.is_current(&project, 0, &library, None));
        project.obstacles[0].active = true;
        assert!(stamp.is_current(&project, 0, &library, None));
        let mut inactive = Obstacle::new("Inactivo".into());
        inactive.active = false;
        project.obstacles.push(inactive);
        assert!(stamp.is_current(&project, 0, &library, None));
        if let OperationKind::RoughZ(p) = &mut project.operations.items[0].kind {
            p.max_axial_mm = 2.0;
        }
        assert!(!stamp.is_current(&project, 0, &library, None));
        if let OperationKind::RoughZ(p) = &mut project.operations.items[0].kind {
            p.material = MaterialSource::PreviousActiveOperations;
        }
        assert!(CamProvenance::capture(&project, 0, &path, signature, None).is_err());
        fs::remove_file(path).unwrap();
    }

    #[test]
    fn parallel_provenance_tracks_mounting_not_visibility() {
        use crate::project::obstacle::Obstacle;
        let (mut project, library, path, stamp) = sample_fixture();
        project.workspace.visible = !project.workspace.visible;
        assert!(stamp.is_current(&project, 0, &library, None));
        project.workspace.margins[0] = 50.0;
        assert!(!stamp.is_current(&project, 0, &library, None));
        assert!(stamp.target_geometry_current(&project, None));
        project.workspace.margins[0] = 0.0;
        let mut obstacle = Obstacle::new("Mordaza".into());
        obstacle.size = [1.0; 3];
        obstacle.active = false;
        project.obstacles.push(obstacle);
        assert!(stamp.is_current(&project, 0, &library, None));
        project.obstacles[0].active = true;
        assert!(!stamp.is_current(&project, 0, &library, None));
        let mounted =
            CamProvenance::capture(&project, 0, &path, stamp.tool_signature().clone(), None)
                .unwrap();
        assert!(mounted.same_target_geometry(&stamp));
        project.obstacles[0].visible = false;
        assert!(mounted.is_current(&project, 0, &library, None));
        project.obstacles[0].offset[0] += 1.0;
        assert!(!mounted.is_current(&project, 0, &library, None));
        fs::remove_file(path).unwrap();
    }

    #[test]
    fn target_geometry_ignores_operation_and_stock_but_tracks_transform_and_step() {
        let (mut project, _library, path, original) = sample_fixture();
        let tool = original.tool_signature().clone();
        let first = CamProvenance::capture(&project, 0, &path, tool.clone(), Some(0.025)).unwrap();
        project.stock.as_mut().unwrap().min[2] += 1.0;
        if let OperationKind::ParallelTest(ref mut p) = project.operations.items[0].kind {
            p.stepover += 0.1;
            p.allowance_mm += 0.1;
        }
        let second = CamProvenance::capture(&project, 0, &path, tool.clone(), Some(0.025)).unwrap();
        assert!(first.same_target_geometry(&second));
        assert!(first.target_geometry_current(&project, Some(0.025)));
        assert!(!first.target_geometry_current(&project, Some(0.05)));
        let different_step =
            CamProvenance::capture(&project, 0, &path, tool.clone(), Some(0.05)).unwrap();
        assert!(!first.same_target_geometry(&different_step));
        project.model_transform.rotation_degrees[2] = 180.0;
        assert!(!first.target_geometry_current(&project, Some(0.025)));
        let transformed = CamProvenance::capture(&project, 0, &path, tool, Some(0.025)).unwrap();
        assert!(!first.same_target_geometry(&transformed));
        fs::remove_file(path).unwrap();
    }

    #[test]
    fn independent_strategy_ignores_previous_operations_and_order() {
        let (mut project, library, path, stamp) = sample_fixture();
        let earlier = project.operations.add_parallel_test().unwrap();
        assert!(project.operations.move_item(earlier, 0));
        assert!(stamp.is_current(&project, 1, &library, None));
        if let OperationKind::ParallelTest(p) = &mut project.operations.items[0].kind {
            p.stepover += 0.25;
        }
        project.operations.items[0].active = false;
        project.operations.items[0].visible = false;
        assert!(stamp.is_current(&project, 1, &library, None));
        project.operations.items[0].active = true;
        project.operations.items[0].kind = OperationKind::Placeholder;
        assert!(stamp.is_current(&project, 1, &library, None));
        project.operations.items.remove(0);
        assert!(stamp.is_current(&project, 0, &library, None));
        project.stock.as_mut().unwrap().min[2] += 1.0;
        assert!(!stamp.is_current(&project, 0, &library, None));
        fs::remove_file(path).unwrap();
    }

    #[test]
    fn placeholder_cannot_capture_or_reuse_cam_provenance() {
        let (mut project, library, path, stamp) = sample_fixture();
        project.operations.items[0].kind = OperationKind::Placeholder;
        assert!(!stamp.is_current(&project, 0, &library, None));
        assert!(
            CamProvenance::capture(&project, 0, &path, stamp.tool_signature().clone(), None,)
                .is_err()
        );
        fs::remove_file(path).unwrap();
    }

    #[test]
    fn geometry_preferences_expire_results() {
        let (project, library, path, stamp) = sample_fixture();
        assert!(stamp.is_current(&project, 0, &library, None));
        assert!(!stamp.is_current(&project, 0, &library, Some(0.025)));
        let grid = CamProvenance::capture(
            &project,
            0,
            &path,
            stamp.tool_signature().clone(),
            Some(0.025),
        )
        .unwrap();
        assert!(grid.is_current(&project, 0, &library, Some(0.025)));
        assert!(!grid.is_current(&project, 0, &library, Some(0.05)));
        assert!(!grid.is_current(&project, 0, &library, None));
        fs::remove_file(path).unwrap();
    }

    #[test]
    fn operation_area_expires_trajectory_not_target_geometry() {
        use crate::project::operations::{AreaBounds, OperationArea};
        let (mut project, library, path, stamp) = sample_fixture();
        let original = project.operations.items[0].area;
        assert!(stamp.is_current(&project, 0, &library, None));
        project.operations.items[0].area = OperationArea::Custom {
            bounds: AreaBounds {
                min: [0., 0., -3.],
                max: [1., 1., 0.],
            },
        };
        assert!(!stamp.is_current(&project, 0, &library, None));
        assert!(stamp.target_geometry_current(&project, None));
        let custom =
            CamProvenance::capture(&project, 0, &path, stamp.tool_signature().clone(), None)
                .unwrap();
        assert!(custom.is_current(&project, 0, &library, None));
        project.origin.offset[0] += 0.5;
        assert!(!custom.is_current(&project, 0, &library, None));
        assert!(custom.target_geometry_current(&project, None));
        project.origin.offset[0] -= 0.5;
        project.operations.items[0].area = original;
        assert!(stamp.is_current(&project, 0, &library, None));
        fs::remove_file(path).unwrap();
    }

    #[test]
    fn global_clearance_change_expires_results_but_keeps_target_geometry() {
        let (mut project, library, path, stamp) = sample_fixture();
        assert!(stamp.is_current(&project, 0, &library, None));
        project.clearance_mm += 1.0;
        assert!(!stamp.is_current(&project, 0, &library, None));
        assert!(stamp.target_geometry_current(&project, None));
        fs::remove_file(path).unwrap();
    }

    #[test]
    fn stock_strategy_and_tool_changes_expire_results() {
        let (mut project, mut library, path, stamp) = sample_fixture();
        assert!(stamp.is_current(&project, 0, &library, None));
        project.stock.as_mut().unwrap().min[2] += 1.0;
        assert!(!stamp.is_current(&project, 0, &library, None));
        project.stock.as_mut().unwrap().min[2] -= 1.0;
        if let OperationKind::ParallelTest(ref mut p) = project.operations.items[0].kind {
            p.stepover += 1.0;
        }
        assert!(!stamp.is_current(&project, 0, &library, None));
        if let OperationKind::ParallelTest(ref mut p) = project.operations.items[0].kind {
            p.stepover -= 1.0;
        }
        let id = project.operations.items[0].tool_id.clone().unwrap();
        let mut tool = library.get(&id).unwrap().clone();
        tool.geometry = ToolGeometry::BallNose {
            cutting_diameter_mm: 5.0,
        };
        library.replace(tool).unwrap();
        assert!(!stamp.is_current(&project, 0, &library, None));
        fs::remove_file(path).unwrap();
    }

    #[test]
    fn display_origin_feeds_and_legacy_diameter_do_not_change_contacts() {
        let (mut project, library, path, stamp) = sample_fixture();
        project.stock.as_mut().unwrap().visible = false;
        project.origin = WorkOrigin {
            offset: [2.0, 0.0, 0.0],
            ..WorkOrigin::default()
        };
        if let OperationKind::ParallelTest(ref mut p) = project.operations.items[0].kind {
            p.diameter += 1.0;
        }
        project.operations.items[0].conditions.feed_mm_min = Some(1200.0);
        project.operations.items[0].conditions.spindle_rpm = Some(16000.0);
        assert!(stamp.is_current(&project, 0, &library, None));
        fs::remove_file(path).unwrap();
    }

    #[test]
    fn changing_transform_always_invalidates_even_with_equal_aabb() {
        let (mut project, library, path, stamp) = sample_fixture();
        assert!(stamp.is_current(&project, 0, &library, None));
        project.model_transform.rotation_degrees[2] = 180.0;
        assert!(!stamp.is_current(&project, 0, &library, None));
        fs::remove_file(path).unwrap();
    }

    #[test]
    fn model_session_change_expires_results_and_target_geometry() {
        let (mut project, library, path, stamp) = sample_fixture();
        assert!(stamp.is_current(&project, 0, &library, None));
        project.model_session += 1;
        assert!(!stamp.is_current(&project, 0, &library, None));
        assert!(!stamp.target_geometry_current(&project, None));
        let reopened =
            CamProvenance::capture(&project, 0, &path, stamp.tool_signature().clone(), None)
                .unwrap();
        assert!(!stamp.same_target_geometry(&reopened));
        assert!(reopened.is_current(&project, 0, &library, None));
        fs::remove_file(path).unwrap();
    }

    #[test]
    fn source_change_or_missing_operation_is_not_current() {
        let (mut project, library, path, stamp) = sample_fixture();
        assert!(stamp.source_samples_current());
        let mut modified = fs::read(&path).unwrap();
        modified.push(0);
        fs::write(&path, modified).unwrap();
        assert!(!stamp.source_samples_current());
        assert!(!stamp.is_current(&project, 0, &library, None));
        project.operations.items.clear();
        assert!(!stamp.is_current(&project, 0, &library, None));
        fs::remove_file(path).unwrap();
    }
}
