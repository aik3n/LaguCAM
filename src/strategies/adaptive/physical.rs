//! Adaptador de entradas fisicas Z. No ejecuta el nucleo ni publica resultados.
//! Las cotas son mm del modelo transformado, no coordenadas del cero CNC.
use super::{
    adaptive_domain::{AdaptiveMounting, resolve_clearance, resolve_operation, resolve_stock},
    adaptive_params::{AdaptiveCalculationInputs, AdaptiveParameters},
};
use crate::{
    project::{Project, operations::OperationArea, persistence::sample_identity},
    tools::{
        cam_adapter::{ResolvedCutter, resolve_cutter},
        model::ToolLibrary,
    },
};
use cam_libre_visor::{
    cam_contract::CuttingConditions,
    cam_geometry::{stl::GeometryAffine, tool_profile::CutterGeometry},
    cam_inputs::{AreaXY, Bounds},
};
use std::path::{Path, PathBuf};

#[derive(Debug)]
pub(super) struct AdaptivePhysicalInputs {
    pub source_path: PathBuf,
    pub affine: GeometryAffine,
    pub stock: Bounds,
    pub operation: Bounds,
    pub workspace: AreaXY,
    pub obstacles: Vec<Bounds>,
    pub tool: ResolvedCutter,
    pub calculation: AdaptiveCalculationInputs,
    pub clearance_z: f64,
    pub nominal_cutter: CutterGeometry,
}

impl AdaptivePhysicalInputs {
    /// Resolver los datos fisicos de la operacion sin modificar el proyecto.
    /// Esta comprobacion de la fuente no sustituye la procedencia CAM ni la
    /// comprobacion de identidad durante y despues del futuro trabajo cancelable.
    pub(super) fn resolve(
        project: &Project,
        area: OperationArea,
        source: &Path,
        library: &ToolLibrary,
        tool_id: Option<&str>,
        parameters: AdaptiveParameters,
        conditions: CuttingConditions,
    ) -> Result<Self, String> {
        let calculation = AdaptiveCalculationInputs::capture(parameters, conditions)?;
        let model = project.model.as_ref().ok_or("Falta el STL del proyecto")?;
        let stock = resolve_stock(project)?;
        let affine = project.model_transform.affine(&model.raw_bounds)?;
        let transformed = project
            .model_transform
            .transformed_bounds(&model.raw_bounds)?;
        if transformed.min != model.bounds.min || transformed.max != model.bounds.max {
            return Err("Limites STL transformados incoherentes con el proyecto".into());
        }
        let operation = resolve_operation(project, area, stock)?;
        let clearance_z = resolve_clearance(project, stock)?;
        let AdaptiveMounting {
            workspace,
            obstacles,
        } = AdaptiveMounting::capture(project, stock, clearance_z)?;
        let tool = resolve_cutter(library, tool_id, 1.0)?;
        tool.ensure_supported()?;
        let nominal_cutter = match tool.cutter {
            CutterGeometry::Flat { diameter_model } => CutterGeometry::Flat { diameter_model },
            _ => return Err("Desbaste adaptativo: solo fresa plana".into()),
        };
        let source_path = source
            .canonicalize()
            .map_err(|e| format!("No se puede resolver el STL para Z: {e}"))?;
        let (size, triangles, _, _) = sample_identity(&source_path)?;
        if size != model.size_bytes || triangles != model.triangles {
            return Err("El STL ha cambiado desde que se importo".into());
        }
        Ok(Self {
            source_path,
            affine,
            stock,
            operation,
            workspace,
            obstacles,
            tool,
            calculation,
            clearance_z,
            nominal_cutter,
        })
    }
}
