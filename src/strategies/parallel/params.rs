//! Parametros persistentes y validacion de entradas del acabado paralelo.
use cam_libre_visor::cam_contract::CuttingConditions;
use cam_libre_visor::toolpath::RasterPattern;
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TestAreaXY {
    pub x_min: f64,
    pub x_max: f64,
    pub y_min: f64,
    pub y_max: f64,
}

impl TestAreaXY {
    pub fn validate(self) -> Result<(), String> {
        if ![self.x_min, self.x_max, self.y_min, self.y_max]
            .iter()
            .all(|v| v.is_finite())
            || self.x_min >= self.x_max
            || self.y_min >= self.y_max
        {
            return Err("Zona XY invalida: minimo inferior al maximo y valores finitos".into());
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ParallelTestParameters {
    pub diameter: f64,
    pub stepover: f64,
    pub longitudinal: f64,
    pub along_x: bool,
    /// Sobrematerial radial y axial respecto al STL nominal, del mismo valor en ambas direcciones. No es acumulativo.
    /// La estrategia TEST presupone que las coordenadas del STL son milimetros.
    #[serde(default, skip_serializing_if = "allowance_is_zero")]
    pub allowance_mm: f64,
    #[serde(default, skip_serializing_if = "allowance_is_zero")]
    pub offset_z_mm: f64,
    /// Orden de corte de las pasadas: el patrón predeterminado es unidireccional.
    #[serde(default, skip_serializing_if = "RasterPattern::is_unidirectional")]
    pub pass_pattern: RasterPattern,
    /// Distancia positiva de aproximacion sobre la referencia local de contactos.
    #[serde(
        default = "default_approach_mm",
        skip_serializing_if = "approach_is_default"
    )]
    pub approach_mm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub area_xy: Option<TestAreaXY>,
}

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
    pub area_xy: Option<TestAreaXY>,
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
            area_xy: p.area_xy,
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
            area_xy: self.area_xy,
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
    area_xy: Option<TestAreaXY>,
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
            area_xy: p.area_xy,
        }
    }
}

fn allowance_is_zero(value: &f64) -> bool {
    *value == 0.0
}

fn default_approach_mm() -> f64 {
    2.0
}
fn approach_is_default(value: &f64) -> bool {
    *value == default_approach_mm()
}

impl Default for ParallelTestParameters {
    fn default() -> Self {
        Self {
            diameter: 4.0,
            stepover: 10.0,
            longitudinal: 2.0,
            along_x: true,
            allowance_mm: 0.0,
            offset_z_mm: 0.0,
            pass_pattern: RasterPattern::Unidirectional,
            approach_mm: default_approach_mm(),
            area_xy: None,
        }
    }
}

impl ParallelTestParameters {
    pub fn validate(self) -> Result<(), String> {
        for (label, value) in [
            ("Diametro", self.diameter),
            ("Paso lateral", self.stepover),
            ("Resolucion longitudinal", self.longitudinal),
        ] {
            if !value.is_finite() || value <= 0.0 || value > 1_000_000.0 {
                return Err(format!("{label} de la estrategia paralelo TEST invalido"));
            }
        }
        if !self.diameter.powi(2).is_finite() {
            return Err("Diametro fuera del rango del motor".into());
        }
        if !self.allowance_mm.is_finite()
            || self.allowance_mm < 0.0
            || self.allowance_mm > 1_000_000.0
        {
            return Err("Sobreespesor de la estrategia paralelo TEST invalido".into());
        }
        if !self.offset_z_mm.is_finite() || self.offset_z_mm.abs() > 1_000_000.0 {
            return Err("Offset Z invalido".into());
        }
        if !self.approach_mm.is_finite()
            || self.approach_mm <= 0.0
            || self.approach_mm >= 1_000_000.0
        {
            return Err("Altura de aproximacion invalida".into());
        }
        if let Some(area) = self.area_xy {
            area.validate()?;
        }
        Ok(())
    }

    pub fn validate_with_clearance(self, clearance_mm: f64) -> Result<(), String> {
        self.validate()?;
        crate::project::validate_clearance_mm(clearance_mm)?;
        if self.approach_mm >= clearance_mm {
            return Err("La aproximacion debe ser inferior al despeje global".into());
        }
        Ok(())
    }
}
