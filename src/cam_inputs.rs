//! Entradas fisicas CAM compartidas: cotas, dominio XY y validaciones numericas.
//! Sin proyecto, configuracion de interfaz, almacenamiento ni estrategias.
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy)]
pub struct Bounds {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

impl Bounds {
    pub fn dimensions(&self) -> [f64; 3] {
        std::array::from_fn(|i| self.max[i] - self.min[i])
    }
    pub fn center(&self) -> [f64; 3] {
        std::array::from_fn(|i| self.min[i] + (self.max[i] - self.min[i]) * 0.5)
    }
}

/// Region XY en coordenadas del modelo transformado (mm), no del cero CNC.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AreaXY {
    pub x_min: f64,
    pub x_max: f64,
    pub y_min: f64,
    pub y_max: f64,
}

impl AreaXY {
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

pub const DEFAULT_CLEARANCE_MM: f64 = 10.0;

pub fn validate_clearance_mm(value: f64) -> Result<(), String> {
    if !value.is_finite() || value <= 0.0 || value > 1_000_000.0 {
        return Err("Despeje global invalido: requiere un valor positivo y finito".into());
    }
    Ok(())
}

pub fn validate_geometry_step(step: Option<f64>) -> Result<(), String> {
    if step.is_some_and(|s| !s.is_finite() || !(0.001..=1000.0).contains(&s)) {
        return Err("Resolucion geometrica Z-grid invalida (0.001..1000 mm)".into());
    }
    Ok(())
}
