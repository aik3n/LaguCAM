//! Parametros propios del desbaste por niveles; sin herramienta duplicada.
use super::geometry::RoughingBvhParams;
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

    pub(crate) fn to_geometry(
        self,
        depth_mm: f64,
        stock_min: [f64; 3],
        stock_max: [f64; 3],
        model_top: f64,
        diameter: f64,
        clearance_mm: f64,
    ) -> Result<RoughingBvhParams, String> {
        self.validate()?;
        crate::project::validate_clearance_mm(clearance_mm)?;
        if stock_min
            .iter()
            .zip(stock_max)
            .any(|(a, b)| !a.is_finite() || !b.is_finite() || *a >= b)
            || !model_top.is_finite()
            || !diameter.is_finite()
            || diameter <= 0.0
            || self.stepover > diameter
            || self.approach_mm >= clearance_mm
        {
            return Err("Bruto, herramienta o alturas de desbaste invalidos".into());
        }
        if !depth_mm.is_finite() || depth_mm <= 0.0 || depth_mm > 1_000_000.0 {
            return Err("Profundidad total invalida".into());
        }
        let bottom_z = stock_max[2] - depth_mm;
        if !bottom_z.is_finite() || bottom_z < stock_min[2] || bottom_z >= stock_max[2] {
            return Err("Profundidad fuera del bruto".into());
        }
        Ok(RoughingBvhParams {
            stock_min,
            stock_max,
            model_top,
            bottom_z,
            diameter,
            allowance: self.allowance_mm,
            longitudinal_step: self.longitudinal,
            lateral_step: self.stepover,
            stepdown: self.stepdown,
            gap: self.lateral_gap_mm,
            approach_mm: self.approach_mm,
            clearance_mm,
            along_x: self.along_x,
            zigzag: self.pass_pattern == RasterPattern::Zigzag,
        })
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
    fn maps_depth_and_effective_tool() {
        let p = RoughingParameters::default();
        let g = p
            .to_geometry(5., [0., 0., -10.], [10., 10., 10.], 10., 6., 5.)
            .unwrap();
        assert_eq!(g.bottom_z, 5.);
        assert_eq!(g.diameter, 6.);
        assert!(g.zigzag);
        assert!(
            p.to_geometry(5., [0., 0., 8.], [10., 10., 10.], 10., 6., 5.)
                .is_err()
        );
        assert!(
            p.to_geometry(5., [0., 0., -10.], [10., 10., 10.], 10., 0.5, 5.)
                .is_err()
        );
        assert!(
            p.to_geometry(5., [0., 0., -10.], [10., 10., 10.], 10., 6., 2.)
                .is_err()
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
