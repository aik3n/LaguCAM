//! Parametros y validacion propios del nucleo de acabado paralelo.
use cam_libre_visor::cam_inputs::validate_clearance_mm;
use cam_libre_visor::toolpath::RasterPattern;
use serde::{Deserialize, Serialize};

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
}

pub(super) fn allowance_is_zero(value: &f64) -> bool {
    *value == 0.0
}

pub(super) fn default_approach_mm() -> f64 {
    2.0
}
pub(super) fn approach_is_default(value: &f64) -> bool {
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
        Ok(())
    }

    pub fn validate_with_clearance(self, clearance_mm: f64) -> Result<(), String> {
        self.validate()?;
        validate_clearance_mm(clearance_mm)?;
        if self.approach_mm >= clearance_mm {
            return Err("La aproximacion debe ser inferior al despeje global".into());
        }
        Ok(())
    }
}
