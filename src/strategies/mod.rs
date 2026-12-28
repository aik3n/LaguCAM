//! Estrategias CAM incorporadas.
pub(crate) mod parallel;

#[path = "rough_3d/compensation.rs"]
mod rough_3d_compensation;
#[path = "rough_3d/levels.rs"]
mod rough_3d_levels;
#[path = "rough_3d/regions.rs"]
mod rough_3d_regions;
#[path = "rough_3d/clearing.rs"]
mod rough_3d_clearing;
#[path = "rough_3d/quality.rs"]
mod rough_3d_quality;
#[path = "rough_3d/xyz.rs"]
mod rough_3d_xyz;
#[path = "rough_3d/params.rs"]
pub(crate) mod rough_3d_params;
#[path = "rough_3d/editor.rs"]
pub(crate) mod rough_3d_editor;
#[path = "rough_3d/job.rs"]
pub(crate) mod rough_3d_job;

// Adaptadores de la aplicacion alrededor del nucleo Z independiente.
#[path = "rough_z/domain.rs"]
pub(crate) mod rough_z_domain;
#[path = "rough_z/editor.rs"]
pub(crate) mod rough_z_editor;
#[path = "rough_z/geometry.rs"]
mod rough_z_geometry;
#[path = "rough_z/job.rs"]
mod rough_z_job;
#[path = "rough_z/neutral.rs"]
mod rough_z_neutral;
#[path = "rough_z/params.rs"]
pub(crate) mod rough_z_params;
#[path = "rough_z/physical.rs"]
mod rough_z_physical;

#[cfg(all(test, windows))]
#[test]
fn rough_z_project_transform_matches_effective_domain() {
    let transform = crate::project::model_transform::ModelTransform {
        scale_xyz: [2.0, 2.0, 1.0],
        rotation_degrees: [0.0, 0.0, 90.0],
        translation_mm: [14.0, 6.0, 2.0],
        ..Default::default()
    };
    let raw = crate::stl::Bounds {
        min: [0.0; 3],
        max: [4.0, 3.0, 3.0],
    };
    rough_z_geometry::check_transformed_stl(transform.affine(&raw).unwrap());
}

use crate::{
    cam_session::CamSession,
    project::{Project, operations::OperationKind},
    tools::model::ToolLibrary,
};
use std::path::Path;

/// Comprueba el area y delega el trabajo en la estrategia seleccionada.
pub(crate) fn calculate_operation(
    cam: &mut CamSession,
    index: usize,
    project: &mut Project,
    stl_path: Option<&Path>,
    tool_library: &ToolLibrary,
    ctx: &egui::Context,
) -> Result<(), String> {
    if cam.calculation_running() {
        return Err("Ya hay un calculo CAM en curso".into());
    }
    let operation = project
        .operations
        .items
        .get(index)
        .ok_or("La operacion ya no existe")?;
    let params = match &operation.kind {
        OperationKind::ParallelTest(params) => *params,
        OperationKind::Placeholder => return Err("Selecciona primero una estrategia".into()),
        OperationKind::RoughZ(_) => {
            return rough_z_job::start(cam, index, project, stl_path, tool_library, ctx);
        }
        OperationKind::Rough3D(_) => {
            return rough_3d_job::start(cam, index, project, stl_path, tool_library, ctx);
        }
        OperationKind::Adaptive(_) => {
            return adaptive_job::start(cam, index, project, stl_path, tool_library, ctx);
        }
    };
    let area = operation.area;
    operation
        .kind
        .validate_area_for_calculation(area, project)?;
    crate::strategies::parallel::job::start(
        cam,
        index,
        project,
        stl_path,
        tool_library,
        ctx,
        params,
    )
}

/// Contrato de material CAM, distinto de la simulacion del NC definitivo.
/// Independent sigue dependiendo del STL, bruto inicial y herramienta efectiva;
/// solo excluye la dependencia respecto a otras operaciones.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum MaterialRequirement {
    Independent,
    /// Requiere el estado completo del prefijo activo anterior, en orden.
    /// Sin predecesores, corresponde al bruto inicial. Nunca usar NC simulado
    /// ni bruto provisional como sustituto de un prefijo pendiente.
    PreviousActiveOperations,
}

impl MaterialRequirement {
    /// La captura sin identidad de material solo admite estrategias independientes.
    pub(crate) fn ensure_supported(self) -> Result<(), String> {
        match self {
            Self::Independent => Ok(()),
            Self::PreviousActiveOperations => {
                Err("La estrategia requiere una identidad de material CAM previo".into())
            }
        }
    }
}

/// Huella tipada de las entradas geometricas de cada estrategia.
/// La procedencia comun no contiene parametros ni reglas del raster.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum StrategyCalculationInputs {
    Parallel(parallel::params::ParallelCalculationInputs),
    RoughZ(rough_z_params::RoughZCalculationInputs),
    Adaptive(adaptive_params::AdaptiveCalculationInputs),
    Rough3D(rough_3d_params::Rough3DCalculationInputs),
}

impl StrategyCalculationInputs {
    pub(crate) fn from_kind(
        kind: &OperationKind,
        conditions: cam_libre_visor::cam_contract::CuttingConditions,
    ) -> Result<Option<Self>, String> {
        match kind {
            OperationKind::Placeholder => Ok(None),
            OperationKind::ParallelTest(p) => Ok(Some(Self::Parallel((*p).into()))),
            OperationKind::RoughZ(p) => Ok(Some(Self::RoughZ(
                rough_z_params::RoughZCalculationInputs::capture(*p, conditions)?,
            ))),
            OperationKind::Rough3D(p) => Ok(Some(Self::Rough3D(
                rough_3d_params::Rough3DCalculationInputs::capture(*p, conditions)?,
            ))),
            OperationKind::Adaptive(p) => Ok(Some(Self::Adaptive(
                adaptive_params::AdaptiveCalculationInputs::capture(*p, conditions)?,
            ))),
        }
    }

    pub(crate) fn capture_mounting(
        self,
        project: &Project,
    ) -> Result<Option<crate::project::cam_mounting::CamMounting>, String> {
        use crate::project::cam_mounting::{CamMounting, resolve_clearance, resolve_stock};
        match self {
            Self::Parallel(_) | Self::Adaptive(_) | Self::RoughZ(_) | Self::Rough3D(_) => {
                let stock = resolve_stock(project)?;
                let clearance_z = resolve_clearance(project, stock)?;
                Ok(Some(CamMounting::capture(project, stock, clearance_z)?))
            }
        }
    }

    pub(crate) fn version(self) -> u32 {
        match self {
            Self::Parallel(_) => parallel::params::CALCULATION_VERSION,
            Self::Adaptive(p) => p.version,
            Self::Rough3D(p) => p.version,
            Self::RoughZ(p) => p.version,
        }
    }

    pub(crate) fn material_requirement(self) -> MaterialRequirement {
        match self {
            Self::Adaptive(_) => MaterialRequirement::Independent,
            Self::Rough3D(_) => MaterialRequirement::Independent,
            Self::Parallel(_) => MaterialRequirement::Independent,
            Self::RoughZ(p) => match p.parameters.material {
                rough_z_params::MaterialSource::OriginalStock => MaterialRequirement::Independent,
                rough_z_params::MaterialSource::PreviousActiveOperations => {
                    MaterialRequirement::PreviousActiveOperations
                }
            },
        }
    }
}

#[cfg(test)]
mod material_requirement_tests {
    use super::*;

    #[test]
    fn material_contract_rejects_unimplemented_prefix() {
        let kind = OperationKind::ParallelTest(Default::default());
        let inputs = StrategyCalculationInputs::from_kind(&kind, Default::default())
            .unwrap()
            .unwrap();
        assert_eq!(
            inputs.material_requirement(),
            MaterialRequirement::Independent
        );
        assert!(inputs.material_requirement().ensure_supported().is_ok());
        assert!(
            MaterialRequirement::PreviousActiveOperations
                .ensure_supported()
                .is_err()
        );
        assert!(
            StrategyCalculationInputs::from_kind(&OperationKind::Placeholder, Default::default())
                .unwrap()
                .is_none()
        );
    }
}

/// Detalles tipados; el resultado comun no depende de campos del raster.
/// Despacho estatico: al incorporar otra estrategia se amplian las variantes.
#[derive(Debug)]
pub(crate) enum StrategyResultDetails {
    Parallel(parallel::result::ParallelResultDetails),
    Adaptive(adaptive_core::Stats),
    Rough3D(rough_3d_xyz::Stats),
    RoughZ(rough_z_job::RoughZResultDetails),
}

impl StrategyResultDetails {
    pub(crate) fn parallel(&self) -> Option<&parallel::result::ParallelResultDetails> {
        match self {
            Self::Parallel(details) => Some(details),
            Self::RoughZ(_) => None,
            Self::Adaptive(_) => None,
            Self::Rough3D(_) => None,
        }
    }
}

#[path = "adaptive/core.rs"]
pub(crate) mod adaptive_core;
#[path = "adaptive/domain.rs"]
pub(crate) mod adaptive_domain;
#[path = "adaptive/editor.rs"]
pub(crate) mod adaptive_editor;
#[path = "adaptive/job.rs"]
pub(crate) mod adaptive_job;
#[path = "adaptive/params.rs"]
pub(crate) mod adaptive_params;
#[path = "adaptive/physical.rs"]
pub(crate) mod adaptive_physical;
