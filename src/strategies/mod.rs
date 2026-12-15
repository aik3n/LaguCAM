//! Estrategias CAM incorporadas.
pub(crate) mod parallel;

// Regresion de la preparacion geometrica con la transformacion real del proyecto.
// La operacion de desbaste todavia no se registra en el despachador.
#[cfg(all(test, windows))]
#[path = "rough_z/geometry.rs"]
mod rough_z_geometry;
#[cfg(all(test, windows))]
#[path = "rough_z/params.rs"]
mod rough_z_params;
#[cfg(all(test, windows))]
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
    #[allow(
        dead_code,
        reason = "Contrato reservado hasta la primera estrategia dependiente"
    )]
    PreviousActiveOperations,
}

impl MaterialRequirement {
    /// Mientras no exista el adaptador CAM de material, fallar de forma cerrada.
    pub(crate) fn ensure_supported(self) -> Result<(), String> {
        match self {
            Self::Independent => Ok(()),
            Self::PreviousActiveOperations => Err(
                "La estrategia requiere material CAM previo; adaptador aun no implementado".into(),
            ),
        }
    }
}

/// Huella tipada de las entradas geometricas de cada estrategia.
/// La procedencia comun no contiene parametros ni reglas del raster.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum StrategyCalculationInputs {
    Parallel(parallel::params::ParallelCalculationInputs),
}

impl StrategyCalculationInputs {
    pub(crate) fn from_kind(kind: &OperationKind) -> Option<Self> {
        match kind {
            OperationKind::Placeholder => None,
            OperationKind::ParallelTest(p) => Some(Self::Parallel((*p).into())),
        }
    }

    pub(crate) fn version(self) -> u32 {
        match self {
            Self::Parallel(_) => parallel::params::CALCULATION_VERSION,
        }
    }

    pub(crate) fn material_requirement(self) -> MaterialRequirement {
        match self {
            Self::Parallel(_) => MaterialRequirement::Independent,
        }
    }
}

#[cfg(test)]
mod material_requirement_tests {
    use super::*;

    #[test]
    fn material_contract_rejects_unimplemented_prefix() {
        let kind = OperationKind::ParallelTest(Default::default());
        let inputs = StrategyCalculationInputs::from_kind(&kind).unwrap();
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
        assert!(StrategyCalculationInputs::from_kind(&OperationKind::Placeholder).is_none());
    }
}

/// Detalles tipados; el resultado comun no depende de campos del raster.
/// Despacho estatico: al incorporar otra estrategia se amplian las variantes.
#[derive(Debug)]
pub(crate) enum StrategyResultDetails {
    Parallel(parallel::result::ParallelResultDetails),
}

impl StrategyResultDetails {
    pub(crate) fn parallel(&self) -> Option<&parallel::result::ParallelResultDetails> {
        match self {
            Self::Parallel(details) => Some(details),
        }
    }
}
