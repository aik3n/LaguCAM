//! Parametros de operacion y procedencia especifica del desbaste Z.
//! No contiene geometria efectiva, datos de montaje ni politicas de otras estrategias.
#[cfg(test)]
use super::rough_z_geometry::contours::FeedParameters;
use cam_libre_visor::cam_contract::CuttingConditions;
use serde::{Deserialize, Serialize};

// Incrementar si cambia la semantica de calculo o sus constantes internas.
pub(crate) const CALCULATION_VERSION: u32 = 1;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub(crate) enum MaterialSource {
    #[default]
    OriginalStock,
    PreviousActiveOperations,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub(crate) enum RoughZDirection {
    #[default]
    X,
    Y,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub(crate) enum RoughZSense {
    Unidirectional,
    #[default]
    Bidirectional,
}

/// Solo se conservan las dimensiones que intervienen en la alternativa elegida.
/// La tolerancia de discretizacion pertenece al futuro adaptador geometrico.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub(crate) enum RoughZEntry {
    #[default]
    None,
    Vertical,
    Ramp {
        length_mm: f64,
        max_drop_per_pass_mm: f64,
    },
    Helix {
        radius_mm: f64,
        max_drop_per_turn_mm: f64,
    },
}

/// F nominal y S son CuttingConditions de la operacion, sin duplicarlos aqui.
/// Bruto, herramienta, area, montaje y despeje global se resuelven aparte.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct RoughZParameters {
    pub material: MaterialSource,
    pub direction: RoughZDirection,
    pub sense: RoughZSense,
    pub max_step_percent: f64,
    pub max_axial_mm: f64,
    pub allowance_mm: f64,
    pub reduced_feed_percent: f64,
    pub prefer_lateral: bool,
    pub entry: RoughZEntry,
    pub entry_feed_mm_min: f64,
    pub contour: bool,
    pub radial_reserve_mm: f64,
    pub void_height_percent: f64,
    pub void_feed_mm_min: f64,
}

impl Default for RoughZParameters {
    fn default() -> Self {
        // Valores de partida del formulario del laboratorio, no recomendaciones CNC.
        Self {
            material: MaterialSource::OriginalStock,
            direction: RoughZDirection::X,
            sense: RoughZSense::Bidirectional,
            max_step_percent: 40.0,
            max_axial_mm: 1.0,
            allowance_mm: 0.0,
            reduced_feed_percent: 50.0,
            prefer_lateral: true,
            entry: RoughZEntry::None,
            entry_feed_mm_min: 200.0,
            contour: true,
            radial_reserve_mm: 0.0,
            void_height_percent: 100.0,
            void_feed_mm_min: 2500.0,
        }
    }
}

fn positive(value: f64) -> bool {
    value.is_finite() && value > 0.0
}

fn nonnegative(value: f64) -> bool {
    value.is_finite() && value >= 0.0
}

fn feed(value: f64) -> bool {
    positive(value) && value <= 1_000_000.0
}

impl RoughZParameters {
    /// Validacion de configuracion independiente de la geometria y la maquina.
    /// Permite configurar material previo, pero no calcularlo hasta fase 5.
    pub(crate) fn validate(self) -> Result<(), String> {
        if !positive(self.max_step_percent) || self.max_step_percent > 100.0 {
            return Err("Paso lateral Z: debe estar en (0, 100] %".into());
        }
        if !positive(self.max_axial_mm) {
            return Err("Paso axial Z invalido".into());
        }
        if !nonnegative(self.allowance_mm) || !nonnegative(self.radial_reserve_mm) {
            return Err("Sobrematerial o reserva Z invalidos".into());
        }
        if !positive(self.reduced_feed_percent) || self.reduced_feed_percent > 100.0 {
            return Err("Avance reducido Z: debe estar en (0, 100] %".into());
        }
        if !feed(self.entry_feed_mm_min) || !feed(self.void_feed_mm_min) {
            return Err("Avance de entrada o traslado Z invalido".into());
        }
        if !self.void_height_percent.is_finite()
            || !(0.0..=200.0).contains(&self.void_height_percent)
        {
            return Err("Elevacion en vacio Z: debe estar en [0, 200] %".into());
        }
        let entry_ok = match self.entry {
            RoughZEntry::None | RoughZEntry::Vertical => true,
            RoughZEntry::Ramp {
                length_mm,
                max_drop_per_pass_mm,
            } => positive(length_mm) && positive(max_drop_per_pass_mm),
            RoughZEntry::Helix {
                radius_mm,
                max_drop_per_turn_mm,
            } => positive(radius_mm) && positive(max_drop_per_turn_mm),
        };
        if !entry_ok {
            return Err("Dimensiones de rampa o helice Z invalidas".into());
        }
        Ok(())
    }
}

/// Instantanea tipada de las entradas especificas que afectan a la planificacion.
/// S no participa en el algoritmo; F si modifica el coste de alternativas y
/// los avances efectivos. CamProvenance la compara junto al montaje,
/// herramienta, STL, bruto, dominio efectivo, despeje y version del calculo.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct RoughZCalculationInputs {
    pub parameters: RoughZParameters,
    pub nominal_feed_mm_min: f64,
    pub version: u32,
}

impl RoughZCalculationInputs {
    pub(crate) fn capture(
        parameters: RoughZParameters,
        conditions: CuttingConditions,
    ) -> Result<Self, String> {
        parameters.validate()?;
        conditions.validate_optional().map_err(|e| e.to_string())?;
        if parameters.material != MaterialSource::OriginalStock {
            return Err(
                "Material CAM previo Z aun no disponible; no se sustituye por bruto original"
                    .into(),
            );
        }
        let nominal_feed_mm_min = conditions
            .feed_mm_min
            .ok_or("Avance nominal Z sin configurar")?;
        let reduced = nominal_feed_mm_min * (parameters.reduced_feed_percent / 100.0);
        if !feed(reduced) {
            return Err("Avance reducido efectivo Z no representable".into());
        }
        Ok(Self {
            parameters,
            nominal_feed_mm_min,
            version: CALCULATION_VERSION,
        })
    }

    /// Mismo tipo que consume el nucleo, sin introducir valores por defecto.
    #[cfg(test)]
    pub(crate) fn feed_parameters(self) -> FeedParameters {
        FeedParameters {
            nominal_mm_min: self.nominal_feed_mm_min,
            reduced_percent: self.parameters.reduced_feed_percent,
            entry_mm_min: self.parameters.entry_feed_mm_min,
            void_mm_min: self.parameters.void_feed_mm_min,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn conditions() -> CuttingConditions {
        CuttingConditions {
            feed_mm_min: Some(1000.0),
            spindle_rpm: Some(5000.0),
        }
    }

    #[test]
    fn rough_z_parameters_defaults_and_effective_feed() {
        let p = RoughZParameters::default();
        let input = RoughZCalculationInputs::capture(p, conditions()).unwrap();
        assert_eq!(input.parameters, p);
        assert_eq!(input.version, CALCULATION_VERSION);
        assert_eq!(input.feed_parameters(), FeedParameters::default());
        assert_eq!(p.material, MaterialSource::OriginalStock);
        assert_eq!(p.direction, RoughZDirection::X);
        assert_eq!(p.sense, RoughZSense::Bidirectional);
        assert_eq!(p.entry, RoughZEntry::None);
        assert!(p.prefer_lateral && p.contour);
        assert_eq!(p.max_step_percent, 40.0);
        assert_eq!(p.max_axial_mm, 1.0);
    }

    #[test]
    fn rough_z_parameters_refuse_invalid_numeric_values() {
        let d = RoughZParameters::default();
        for p in [
            RoughZParameters {
                max_step_percent: 0.0,
                ..d
            },
            RoughZParameters {
                max_step_percent: 100.1,
                ..d
            },
            RoughZParameters {
                max_axial_mm: f64::NAN,
                ..d
            },
            RoughZParameters {
                max_axial_mm: -1.0,
                ..d
            },
            RoughZParameters {
                allowance_mm: -0.01,
                ..d
            },
            RoughZParameters {
                radial_reserve_mm: f64::INFINITY,
                ..d
            },
            RoughZParameters {
                reduced_feed_percent: 0.0,
                ..d
            },
            RoughZParameters {
                reduced_feed_percent: 101.0,
                ..d
            },
            RoughZParameters {
                entry_feed_mm_min: f64::INFINITY,
                ..d
            },
            RoughZParameters {
                void_feed_mm_min: 1_000_001.0,
                ..d
            },
            RoughZParameters {
                void_height_percent: -0.1,
                ..d
            },
            RoughZParameters {
                void_height_percent: 200.1,
                ..d
            },
            RoughZParameters {
                void_height_percent: f64::NAN,
                ..d
            },
        ] {
            assert!(p.validate().is_err(), "{p:?}");
        }
        for h in [0.0, 200.0] {
            assert!(
                RoughZParameters {
                    void_height_percent: h,
                    max_step_percent: 100.0,
                    reduced_feed_percent: 100.0,
                    ..d
                }
                .validate()
                .is_ok()
            );
        }
    }

    #[test]
    fn rough_z_parameters_entry_alternatives_are_validated() {
        let d = RoughZParameters::default();
        for entry in [
            RoughZEntry::None,
            RoughZEntry::Vertical,
            RoughZEntry::Ramp {
                length_mm: 8.0,
                max_drop_per_pass_mm: 0.5,
            },
            RoughZEntry::Helix {
                radius_mm: 2.0,
                max_drop_per_turn_mm: 0.5,
            },
        ] {
            assert!(RoughZParameters { entry, ..d }.validate().is_ok());
        }
        for entry in [
            RoughZEntry::Ramp {
                length_mm: 0.0,
                max_drop_per_pass_mm: 0.5,
            },
            RoughZEntry::Ramp {
                length_mm: 8.0,
                max_drop_per_pass_mm: f64::NAN,
            },
            RoughZEntry::Helix {
                radius_mm: -2.0,
                max_drop_per_turn_mm: 0.5,
            },
            RoughZEntry::Helix {
                radius_mm: 2.0,
                max_drop_per_turn_mm: 0.0,
            },
        ] {
            assert!(RoughZParameters { entry, ..d }.validate().is_err());
        }
    }

    #[test]
    fn rough_z_parameters_previous_material_and_missing_feed_fail_closed() {
        let d = RoughZParameters::default();
        let p = RoughZParameters {
            material: MaterialSource::PreviousActiveOperations,
            ..d
        };
        assert!(p.validate().is_ok());
        assert!(
            RoughZCalculationInputs::capture(p, conditions())
                .unwrap_err()
                .contains("no se sustituye")
        );
        assert!(RoughZCalculationInputs::capture(d, CuttingConditions::default()).is_err());
        assert!(
            RoughZCalculationInputs::capture(
                d,
                CuttingConditions {
                    feed_mm_min: Some(f64::NAN),
                    ..conditions()
                }
            )
            .is_err()
        );
        assert!(
            RoughZCalculationInputs::capture(
                d,
                CuttingConditions {
                    feed_mm_min: Some(f64::from_bits(1)),
                    ..conditions()
                }
            )
            .is_err()
        );
        assert!(
            RoughZCalculationInputs::capture(
                d,
                CuttingConditions {
                    spindle_rpm: None,
                    ..conditions()
                }
            )
            .is_ok()
        );
    }

    #[test]
    fn rough_z_parameters_provenance_tracks_planning_but_not_spindle() {
        let d = RoughZParameters::default();
        let base = RoughZCalculationInputs::capture(d, conditions()).unwrap();
        for p in [
            RoughZParameters {
                direction: RoughZDirection::Y,
                ..d
            },
            RoughZParameters {
                sense: RoughZSense::Unidirectional,
                ..d
            },
            RoughZParameters {
                max_step_percent: 41.0,
                ..d
            },
            RoughZParameters {
                max_axial_mm: 2.0,
                ..d
            },
            RoughZParameters {
                allowance_mm: 0.1,
                ..d
            },
            RoughZParameters {
                reduced_feed_percent: 60.0,
                ..d
            },
            RoughZParameters {
                prefer_lateral: false,
                ..d
            },
            RoughZParameters {
                entry: RoughZEntry::Vertical,
                ..d
            },
            RoughZParameters {
                entry_feed_mm_min: 210.0,
                ..d
            },
            RoughZParameters {
                contour: false,
                ..d
            },
            RoughZParameters {
                radial_reserve_mm: 0.1,
                ..d
            },
            RoughZParameters {
                void_height_percent: 110.0,
                ..d
            },
            RoughZParameters {
                void_feed_mm_min: 2600.0,
                ..d
            },
        ] {
            assert_ne!(
                base,
                RoughZCalculationInputs::capture(p, conditions()).unwrap()
            );
        }
        let faster = RoughZCalculationInputs::capture(
            d,
            CuttingConditions {
                feed_mm_min: Some(1200.0),
                ..conditions()
            },
        )
        .unwrap();
        assert_ne!(base, faster);
        assert_eq!(faster.feed_parameters().nominal_mm_min, 1200.0);
        assert_eq!(
            base,
            RoughZCalculationInputs::capture(
                d,
                CuttingConditions {
                    spindle_rpm: Some(6000.0),
                    ..conditions()
                }
            )
            .unwrap()
        );
        let ramp = RoughZParameters {
            entry: RoughZEntry::Ramp {
                length_mm: 8.0,
                max_drop_per_pass_mm: 0.5,
            },
            ..d
        };
        let other_ramp = RoughZParameters {
            entry: RoughZEntry::Ramp {
                length_mm: 9.0,
                max_drop_per_pass_mm: 0.5,
            },
            ..d
        };
        assert_ne!(
            RoughZCalculationInputs::capture(ramp, conditions()).unwrap(),
            RoughZCalculationInputs::capture(other_ramp, conditions()).unwrap()
        );
    }

    #[test]
    fn rough_z_parameters_serde_roundtrip_and_unknown_fields() {
        let p = RoughZParameters {
            material: MaterialSource::PreviousActiveOperations,
            entry: RoughZEntry::Helix {
                radius_mm: 2.0,
                max_drop_per_turn_mm: 0.5,
            },
            ..Default::default()
        };
        let mut json = serde_json::to_value(p).unwrap();
        assert_eq!(
            serde_json::from_value::<RoughZParameters>(json.clone()).unwrap(),
            p
        );
        json["unexpected"] = serde_json::json!(1);
        assert!(serde_json::from_value::<RoughZParameters>(json).is_err());
        let mut json = serde_json::to_value(p).unwrap();
        json["entry"]["unexpected"] = serde_json::json!(1);
        assert!(serde_json::from_value::<RoughZParameters>(json).is_err());
    }
}
