//! Cajas del montaje en mm, referidas a la esquina minima del bruto.
//! No depende de Stock, origen CNC, visor ni estrategias.
use serde::{Deserialize, Serialize};
use std::collections::HashSet;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Obstacle {
    pub id: String,
    pub name: String,
    pub offset: [f64; 3],
    pub size: [f64; 3],
    pub visible: bool,
}

impl Obstacle {
    pub fn new(name: String) -> Self {
        Self {
            id: uuid::Uuid::new_v4().to_string(),
            name,
            offset: [0.0; 3],
            size: [20.0, 20.0, 10.0],
            visible: true,
        }
    }

    pub fn duplicate(&self) -> Self {
        Self {
            id: uuid::Uuid::new_v4().to_string(),
            name: format!("{} (copia)", self.name),
            ..self.clone()
        }
    }

    pub fn validate(&self) -> Result<(), &'static str> {
        let id =
            uuid::Uuid::parse_str(&self.id).map_err(|_| "Identificador de obstaculo invalido")?;
        if id.is_nil() || self.id != id.to_string() {
            return Err("Identificador de obstaculo invalido");
        }
        if self.name.trim().is_empty() {
            return Err("El nombre del obstaculo no puede estar vacio");
        }
        if !(0..3).all(|i| {
            self.offset[i].is_finite()
                && self.size[i].is_finite()
                && self.size[i] > 0.0
                && (self.offset[i] + self.size[i]).is_finite()
                && self.offset[i] + self.size[i] > self.offset[i]
        }) {
            return Err("Posicion o dimensiones del obstaculo no validas");
        }
        Ok(())
    }

    /// Limites en coordenadas fisicas del proyecto. No depende de visibilidad.
    pub fn bounds(&self, stock_min: [f64; 3]) -> Result<([f64; 3], [f64; 3]), &'static str> {
        self.validate()?;
        let min = std::array::from_fn(|i| stock_min[i] + self.offset[i]);
        let max = std::array::from_fn(|i| min[i] + self.size[i]);
        if !(0..3).all(|i| min[i].is_finite() && max[i].is_finite() && max[i] > min[i]) {
            return Err("Limites fisicos del obstaculo fuera del rango numerico");
        }
        Ok((min, max))
    }
}

pub fn validate_all(obstacles: &[Obstacle], stock_min: Option<[f64; 3]>) -> Result<(), String> {
    let mut ids = HashSet::new();
    for obstacle in obstacles {
        obstacle
            .validate()
            .map_err(|e| format!("{}: {e}", obstacle.name))?;
        if !ids.insert(obstacle.id.as_str()) {
            return Err("Identificador de obstaculo duplicado".into());
        }
        if let Some(min) = stock_min {
            obstacle
                .bounds(min)
                .map_err(|e| format!("{}: {e}", obstacle.name))?;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bounds_follow_stock_min_but_not_visibility() {
        let mut o = Obstacle::new("Mordaza".into());
        o.offset = [-15.0, 25.0, -2.0];
        o.size = [10.0, 20.0, 5.0];
        assert_eq!(
            o.bounds([10.0, 20.0, 3.0]).unwrap(),
            ([-5.0, 45.0, 1.0], [5.0, 65.0, 6.0])
        );
        o.visible = false;
        assert_eq!(
            o.bounds([20.0, 10.0, 5.0]).unwrap(),
            ([5.0, 35.0, 3.0], [15.0, 55.0, 8.0])
        );
    }

    #[test]
    fn invalid_geometry_and_duplicate_ids_rejected() {
        let o = Obstacle::new("Tope".into());
        let copy = o.duplicate();
        assert_ne!(o.id, copy.id);
        assert_eq!(o.offset, copy.offset);
        assert_eq!(o.size, copy.size);
        assert!(validate_all(&[o.clone(), copy], None).is_ok());
        assert!(validate_all(&[o.clone(), o.clone()], None).is_err());
        for value in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            let mut bad = o.clone();
            bad.size[0] = value;
            assert!(bad.validate().is_err());
        }
        let mut bad = o.clone();
        bad.offset[0] = f64::NAN;
        assert!(bad.validate().is_err());
        assert!(o.bounds([f64::MAX, 0.0, 0.0]).is_err());
    }
}
