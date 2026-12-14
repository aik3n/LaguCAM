//! Datos legados de desbaste para leer y conservar proyectos anteriores.
use cam_libre_visor::toolpath::RasterPattern;
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub(crate) enum RoughingAlgorithm {
    #[default]
    Legacy,
    Contours,
}
impl RoughingAlgorithm {
    pub(crate) fn is_legacy(&self) -> bool {
        *self == Self::Legacy
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub(crate) enum DirectEntryPolicy {
    Yes,
    No,
    #[default]
    OnlyIfNecessary,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub(crate) enum ProgressiveEntry {
    #[default]
    Ramp,
    Helix,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub(crate) enum CutDirection {
    #[default]
    Climb,
    Conventional,
}

// Valores numericos sin configurar hasta que el operador los introduzca.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub(crate) struct ContourParameters {
    pub(crate) direct: DirectEntryPolicy,
    pub(crate) progressive: ProgressiveEntry,
    pub(crate) direction: CutDirection,
    pub(crate) direct_feed_percent: Option<f64>,
    pub(crate) ramp_travel_mm: Option<f64>,
    pub(crate) ramp_pitch_mm: Option<f64>,
    pub(crate) helix_radius_mm: Option<f64>,
    pub(crate) helix_pitch_mm: Option<f64>,
}
impl ContourParameters {
    pub(crate) fn is_default(&self) -> bool {
        *self == Self::default()
    }
    fn validate(self, active: bool) -> Result<(), String> {
        for (label, value, max, required) in [
            (
                "Avance de penetracion (%)",
                self.direct_feed_percent,
                100.0,
                self.direct != DirectEntryPolicy::No,
            ),
            (
                "Recorrido XY de rampa",
                self.ramp_travel_mm,
                1_000_000.0,
                self.direct != DirectEntryPolicy::Yes && self.progressive == ProgressiveEntry::Ramp,
            ),
            (
                "Paso Z de rampa",
                self.ramp_pitch_mm,
                1_000_000.0,
                self.direct != DirectEntryPolicy::Yes && self.progressive == ProgressiveEntry::Ramp,
            ),
            (
                "Radio de helice",
                self.helix_radius_mm,
                1_000_000.0,
                self.direct != DirectEntryPolicy::Yes
                    && self.progressive == ProgressiveEntry::Helix,
            ),
            (
                "Paso Z por revolucion",
                self.helix_pitch_mm,
                1_000_000.0,
                self.direct != DirectEntryPolicy::Yes
                    && self.progressive == ProgressiveEntry::Helix,
            ),
        ] {
            match value {
                Some(v) if !v.is_finite() || v <= 0.0 || v > max => {
                    return Err(format!("{label}: valor invalido"));
                }
                None if active && required => return Err(format!("Configura {label}")),
                _ => {}
            }
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct RoughingParameters {
    pub(crate) stepover: f64,
    pub(crate) longitudinal: f64,
    pub(crate) stepdown: f64,
    pub(crate) allowance_mm: f64,
    pub(crate) lateral_gap_mm: f64,
    pub(crate) approach_mm: f64,
    pub(crate) along_x: bool,
    pub(crate) pass_pattern: RasterPattern,
    #[serde(default, skip_serializing_if = "RoughingAlgorithm::is_legacy")]
    pub(crate) algorithm: RoughingAlgorithm,
    #[serde(default, skip_serializing_if = "ContourParameters::is_default")]
    pub(crate) contours: ContourParameters,
}

impl Default for RoughingParameters {
    fn default() -> Self {
        Self {
            stepover: 1.0,
            longitudinal: 1.0,
            stepdown: 2.0,
            allowance_mm: 0.0,
            lateral_gap_mm: 1.0,
            approach_mm: 2.0,
            along_x: true,
            pass_pattern: RasterPattern::Zigzag,
            algorithm: RoughingAlgorithm::Legacy,
            contours: ContourParameters::default(),
        }
    }
}

impl RoughingParameters {
    pub(crate) fn validate(self) -> Result<(), String> {
        for (label, value) in [
            ("Paso lateral", self.stepover),
            ("Paso longitudinal", self.longitudinal),
            ("Profundidad por capa", self.stepdown),
            ("Holgura lateral", self.lateral_gap_mm),
            ("Aproximacion", self.approach_mm),
        ] {
            if !value.is_finite() || value <= 0.0 || value > 1_000_000.0 {
                return Err(format!("{label} de desbaste invalido"));
            }
        }
        if !self.allowance_mm.is_finite()
            || self.allowance_mm < 0.0
            || self.allowance_mm > 1_000_000.0
        {
            return Err("Sobreespesor de desbaste invalido".into());
        }
        self.contours
            .validate(self.algorithm == RoughingAlgorithm::Contours)?;
        Ok(())
    }

    pub(crate) fn validate_with_clearance(self, clearance_mm: f64) -> Result<(), String> {
        self.validate()?;
        crate::project::validate_clearance_mm(clearance_mm)?;
        if self.approach_mm >= clearance_mm {
            return Err("La aproximacion debe ser inferior al despeje global".into());
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn defaults_roundtrip_without_tool_diameter() {
        let p = RoughingParameters::default();
        p.validate().unwrap();
        let json = serde_json::to_value(p).unwrap();
        assert!(json.get("diameter").is_none());
        assert_eq!(
            serde_json::from_value::<RoughingParameters>(json).unwrap(),
            p
        );
    }
    #[test]
    fn rejects_invalid_parameters() {
        for bad in [0., -1., f64::NAN, f64::INFINITY] {
            assert!(
                RoughingParameters {
                    stepdown: bad,
                    ..Default::default()
                }
                .validate()
                .is_err()
            );
        }
        assert!(
            RoughingParameters {
                allowance_mm: -1.,
                ..Default::default()
            }
            .validate()
            .is_err()
        );
    }
}
