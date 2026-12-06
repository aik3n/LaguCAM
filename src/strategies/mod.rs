//! Estrategias CAM incorporadas.
pub(crate) mod layers;
pub(crate) mod parallel;
pub(crate) mod roughing_bvh;
pub(crate) mod roughing_params;
pub(crate) mod roughing_spans;

use crate::project::operations::OperationKind;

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
    /// Solo para los consumidores que conocen la estrategia paralelo.
    pub(crate) fn parallel(&self) -> &parallel::result::ParallelResultDetails {
        match self {
            Self::Parallel(details) => details,
        }
    }
}
