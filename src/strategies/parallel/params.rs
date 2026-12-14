//! Adaptador de persistencia y procedencia del acabado paralelo.
pub use super::core_params::ParallelTestParameters;
use super::core_params::{allowance_is_zero, approach_is_default, default_approach_mm};
use crate::project::operations::AreaXY;
use cam_libre_visor::cam_contract::CuttingConditions;
use cam_libre_visor::toolpath::RasterPattern;
use serde::{Deserialize, Serialize};

/// Representacion de disco v3. F/S conservan su ubicacion historica en
/// parallel_test exclusivamente en este adaptador; el modelo los posee en Operation.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SavedParallelParameters {
    pub diameter: f64,
    pub stepover: f64,
    pub longitudinal: f64,
    pub along_x: bool,
    #[serde(default, skip_serializing_if = "allowance_is_zero")]
    pub allowance_mm: f64,
    #[serde(default, skip_serializing_if = "allowance_is_zero")]
    pub offset_z_mm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cutting_feed_mm_min: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spindle_rpm: Option<f64>,
    #[serde(default, skip_serializing_if = "RasterPattern::is_unidirectional")]
    pub pass_pattern: RasterPattern,
    #[serde(
        default = "default_approach_mm",
        skip_serializing_if = "approach_is_default"
    )]
    pub approach_mm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub area_xy: Option<AreaXY>, // Solo migracion de proyectos anteriores.
}

impl SavedParallelParameters {
    pub(crate) fn from_parts(p: ParallelTestParameters, conditions: CuttingConditions) -> Self {
        Self {
            diameter: p.diameter,
            stepover: p.stepover,
            longitudinal: p.longitudinal,
            along_x: p.along_x,
            allowance_mm: p.allowance_mm,
            offset_z_mm: p.offset_z_mm,
            cutting_feed_mm_min: conditions.feed_mm_min,
            spindle_rpm: conditions.spindle_rpm,
            pass_pattern: p.pass_pattern,
            approach_mm: p.approach_mm,
            area_xy: None,
        }
    }

    pub(crate) fn parameters(self) -> ParallelTestParameters {
        ParallelTestParameters {
            diameter: self.diameter,
            stepover: self.stepover,
            longitudinal: self.longitudinal,
            along_x: self.along_x,
            allowance_mm: self.allowance_mm,
            offset_z_mm: self.offset_z_mm,
            pass_pattern: self.pass_pattern,
            approach_mm: self.approach_mm,
        }
    }

    pub(crate) fn conditions(self) -> CuttingConditions {
        CuttingConditions {
            feed_mm_min: self.cutting_feed_mm_min,
            spindle_rpm: self.spindle_rpm,
        }
    }
}

// Cambiar al modificar la semantica del muestreo o la planificacion de enlaces.
pub(crate) const CALCULATION_VERSION: u32 = 4;

/// Parametros que determinan el contacto y los movimientos en coordenadas modelo.
/// No incluye F/S (tecnologia), nombre ni el diametro legado: la herramienta
/// efectiva procede exclusivamente del UUID resuelto en la biblioteca.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct ParallelCalculationInputs {
    stepover: f64,
    longitudinal: f64,
    along_x: bool,
    allowance_mm: f64,
    offset_z_mm: f64,
    pass_pattern: RasterPattern,
    approach_mm: f64,
}

impl From<ParallelTestParameters> for ParallelCalculationInputs {
    fn from(p: ParallelTestParameters) -> Self {
        Self {
            stepover: p.stepover,
            longitudinal: p.longitudinal,
            along_x: p.along_x,
            allowance_mm: p.allowance_mm,
            offset_z_mm: p.offset_z_mm,
            pass_pattern: p.pass_pattern,
            approach_mm: p.approach_mm,
        }
    }
}
