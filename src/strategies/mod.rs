//! Estrategias CAM incorporadas.
pub(crate) mod parallel;
pub(crate) mod roughing;

use roughing::result::RoughingResultDetails;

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
        OperationKind::Roughing(_) => {
            return Err("La estrategia de desbaste anterior no esta disponible".into());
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
    Roughing(roughing::params::RoughingParameters),
}

impl StrategyCalculationInputs {
    pub(crate) fn from_kind(kind: &OperationKind) -> Option<Self> {
        match kind {
            OperationKind::Placeholder => None,
            OperationKind::ParallelTest(p) => Some(Self::Parallel((*p).into())),
            OperationKind::Roughing(p) => Some(Self::Roughing(*p)),
        }
    }

    pub(crate) fn version(self) -> u32 {
        match self {
            Self::Parallel(_) => parallel::params::CALCULATION_VERSION,
            Self::Roughing(_) => 2,
        }
    }

    pub(crate) fn contour_feed(
        self,
        conditions: cam_libre_visor::cam_contract::CuttingConditions,
    ) -> Option<f64> {
        match self {
            Self::Roughing(p) if p.algorithm == roughing::params::RoughingAlgorithm::Contours => {
                conditions.feed_mm_min
            }
            _ => None,
        }
    }

    pub(crate) fn material_requirement(self) -> MaterialRequirement {
        match self {
            Self::Parallel(_) | Self::Roughing(_) => MaterialRequirement::Independent,
        }
    }
}

#[cfg(test)]
mod material_requirement_tests {
    use super::*;

    #[test]
    fn retired_roughing_cannot_start_a_calculation() {
        use super::roughing::params::{RoughingAlgorithm, RoughingParameters};

        for algorithm in [RoughingAlgorithm::Legacy, RoughingAlgorithm::Contours] {
            let mut project = Project::default();
            let index = project.operations.add_new().unwrap();
            project.operations.items[index].kind = OperationKind::Roughing(RoughingParameters {
                algorithm,
                ..Default::default()
            });
            let mut cam = CamSession::default();
            let error = calculate_operation(
                &mut cam,
                index,
                &mut project,
                None,
                &ToolLibrary::default(),
                &egui::Context::default(),
            )
            .unwrap_err();
            assert_eq!(
                error,
                "La estrategia de desbaste anterior no esta disponible"
            );
            assert!(!cam.calculation_running());
            assert!(cam.results().get(&index).is_none());
        }
    }

    #[test]
    fn roughing_identity_changes_with_stepdown() {
        let p = roughing::params::RoughingParameters::default();
        let a = StrategyCalculationInputs::from_kind(&OperationKind::Roughing(p)).unwrap();
        let b = StrategyCalculationInputs::from_kind(&OperationKind::Roughing(
            roughing::params::RoughingParameters {
                stepdown: p.stepdown + 1.0,
                ..p
            },
        ))
        .unwrap();
        assert_ne!(a, b);
        assert_eq!(a.material_requirement(), MaterialRequirement::Independent);
    }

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
    Roughing(RoughingResultDetails),
}

impl StrategyResultDetails {
    pub(crate) fn parallel(&self) -> Option<&parallel::result::ParallelResultDetails> {
        match self {
            Self::Parallel(details) => Some(details),
            Self::Roughing(_) => None,
        }
    }
}

#[cfg(test)]
mod roughing_result_tests {
    use super::*;

    #[test]
    fn roughing_does_not_expose_parallel_details() {
        let details = RoughingResultDetails {
            geometry_step_mm: Some(0.25),
            skipped_interior: 3,
            elapsed_seconds: 1.0,
            phase_seconds: [0.1, 0.2, 0.3, 0.3, 0.1],
            queries: 100,
            row_levels: 20,
            contour_preview: None,
        };
        assert!(details.full_text().contains("skipped_interior=3"));
        assert!(details.full_text().contains("engine=Z-grid"));
        assert!(details.full_text().contains("queries=100 row_levels=20"));
        assert!(details.full_text().contains("contacts_s=0.300000"));
        assert!(
            StrategyResultDetails::Roughing(details)
                .parallel()
                .is_none()
        );
    }
}
