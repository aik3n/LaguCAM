//! Parametros persistentes del Desbaste 3D. No contiene montaje ni ejecucion.
use cam_libre_visor::cam_contract::CuttingConditions;
use serde::{Deserialize, Serialize};

pub(crate) const CALCULATION_VERSION: u32 = 1;

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Rough3DParameters {
    pub max_axial_mm: f64,
    pub max_step_percent: f64,
    pub allowance_mm: f64,
    pub ramp_angle_deg: f64,
    pub entry_percent: f64,
}

impl Default for Rough3DParameters {
    fn default() -> Self {
        // Valores de laboratorio, no recomendaciones de mecanizado.
        Self { max_axial_mm: 3., max_step_percent: 40., allowance_mm: 0.5,
            ramp_angle_deg: 5., entry_percent: 50. }
    }
}
impl Rough3DParameters {
    pub(crate) fn validate(self) -> Result<(), String> {
        if !self.max_axial_mm.is_finite() || self.max_axial_mm <= 0.
            || !self.max_step_percent.is_finite() || self.max_step_percent <= 0. || self.max_step_percent > 100.
            || !self.allowance_mm.is_finite() || self.allowance_mm < 0.
            || !self.ramp_angle_deg.is_finite() || self.ramp_angle_deg <= 0. || self.ramp_angle_deg >= 90.
            || !self.entry_percent.is_finite() || self.entry_percent <= 0. || self.entry_percent > 100. {
            return Err("Parametros Desbaste 3D invalidos: paso positivo, sobrematerial no negativo, rampa (0,90) y porcentajes (0,100]".into());
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Rough3DCalculationInputs {
    pub parameters: Rough3DParameters,
    pub nominal_feed_mm_min: f64,
    pub entry_feed_mm_min: f64,
    pub version: u32,
}
impl Rough3DCalculationInputs {
    pub(crate) fn capture(parameters: Rough3DParameters, conditions: CuttingConditions) -> Result<Self,String> {
        parameters.validate()?;
        conditions.validate_optional().map_err(|e| e.to_string())?;
        let nominal_feed_mm_min = conditions.feed_mm_min.ok_or("Desbaste 3D: configura el avance F")?;
        let entry_feed_mm_min = nominal_feed_mm_min * (parameters.entry_percent / 100.);
        if !entry_feed_mm_min.is_finite() || entry_feed_mm_min <= 0. || entry_feed_mm_min > 1_000_000. {
            return Err("Avance de entrada 3D no representable".into());
        }
        Ok(Self {parameters, nominal_feed_mm_min, entry_feed_mm_min, version: CALCULATION_VERSION})
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn rough_3d_parameters_validate_and_capture_feed() {
        let p = Rough3DParameters::default();
        assert!(p.validate().is_ok());
        assert!(Rough3DCalculationInputs::capture(p, CuttingConditions::default()).is_err());
        let c = CuttingConditions {feed_mm_min:Some(1000.), spindle_rpm:Some(5000.)};
        let captured = Rough3DCalculationInputs::capture(p,c).unwrap();
        assert_eq!(captured.entry_feed_mm_min, 500.);
        assert!(Rough3DParameters {ramp_angle_deg:90.,..p}.validate().is_err());
        assert!(Rough3DParameters {max_step_percent:f64::NAN,..p}.validate().is_err());
    }
}
