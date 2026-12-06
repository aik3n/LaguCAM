//! Estrategias CAM incorporadas.
pub(crate) mod parallel;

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
