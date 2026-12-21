//! Parametros de operacion y procedencia especifica del desbaste adaptativo.
//! No contiene geometria efectiva, datos de montaje ni politicas de otras estrategias.
use cam_libre_visor::cam_contract::CuttingConditions;
use serde::{Deserialize, Serialize};

// Incrementar si cambia la semantica de calculo o sus constantes internas.
pub(crate) const CALCULATION_VERSION: u32 = 1;
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub(crate) enum AdaptiveSense {
    Climb,
    Conventional,
    #[default]
    Both,
}

/// Solo se conservan las dimensiones que intervienen en la alternativa elegida.
/// La tolerancia de discretizacion pertenece al futuro adaptador geometrico.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub(crate) enum AdaptiveEntry {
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
pub(crate) struct AdaptiveParameters {
    pub min_radius_mm: f64,
    pub sense: AdaptiveSense,
    pub max_step_percent: f64,
    pub max_axial_mm: f64,
    pub allowance_mm: f64,
    pub entry_percent: f64,
    pub entry: AdaptiveEntry,
}

impl Default for AdaptiveParameters {
    fn default() -> Self {
        // Valores de partida del formulario del laboratorio, no recomendaciones CNC.
        Self {
            min_radius_mm: 1.0,
            sense: AdaptiveSense::Both,
            max_step_percent: 30.0,
            max_axial_mm: 1.0,
            allowance_mm: 0.0,
            entry_percent: 50.0,
            entry: AdaptiveEntry::None,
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

impl AdaptiveParameters {
    /// Validacion de configuracion independiente de la geometria y la maquina.
    pub(crate) fn validate(self) -> Result<(), String> {
        if !positive(self.max_step_percent) || self.max_step_percent > 100.0 {
            return Err("Paso lateral Z: debe estar en (0, 100] %".into());
        }
        if !positive(self.max_axial_mm) {
            return Err("Paso axial Z invalido".into());
        }
        if !nonnegative(self.allowance_mm) {
            return Err("Sobrematerial inválido".into());
        }
        if !positive(self.entry_percent) || self.entry_percent > 100.0 {
            return Err("Avance de entrada Z: debe estar en (0, 100] %".into());
        }
        if self.entry_percent < 10. || !positive(self.min_radius_mm) {
            return Err("Entrada 10–100 % y radio positivo requeridos".into());
        }
        let entry_ok = match self.entry {
            AdaptiveEntry::None | AdaptiveEntry::Vertical => true,
            AdaptiveEntry::Ramp {
                length_mm,
                max_drop_per_pass_mm,
            } => positive(length_mm) && positive(max_drop_per_pass_mm),
            AdaptiveEntry::Helix {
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
/// S no participa en el algoritmo. F modifica
/// los avances efectivos. CamProvenance la compara junto al montaje,
/// herramienta, STL, bruto, dominio efectivo, despeje y version del calculo.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct AdaptiveCalculationInputs {
    pub parameters: AdaptiveParameters,
    pub nominal_feed_mm_min: f64,
    pub version: u32,
}

impl AdaptiveCalculationInputs {
    pub(crate) fn capture(
        parameters: AdaptiveParameters,
        conditions: CuttingConditions,
    ) -> Result<Self, String> {
        parameters.validate()?;
        conditions.validate_optional().map_err(|e| e.to_string())?;
        let nominal_feed_mm_min = conditions
            .feed_mm_min
            .ok_or("Avance nominal Z sin configurar")?;
        let reduced = nominal_feed_mm_min * (parameters.entry_percent / 100.0);
        if !feed(reduced) {
            return Err("Avance de entrada efectivo Z no representable".into());
        }
        Ok(Self {
            parameters,
            nominal_feed_mm_min,
            version: CALCULATION_VERSION,
        })
    }
}
