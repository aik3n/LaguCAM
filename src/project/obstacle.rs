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
    /// Inclusion futura en las restricciones CAM, independiente de visible.
    #[serde(default = "default_active")]
    pub active: bool,
}

fn default_active() -> bool {
    true
}

impl Obstacle {
    pub fn new(name: String) -> Self {
        Self {
            id: uuid::Uuid::new_v4().to_string(),
            name,
            offset: [0.0; 3],
            size: [20.0, 20.0, 10.0],
            visible: true,
            active: true,
        }
    }

    /// Limite de una nueva cota Z introducida por el usuario.
    /// No modifica ni invalida las cotas legadas al cargar o representar.
    pub fn edited_z(value: f64) -> f64 {
        if value.is_finite() {
            value.max(0.0)
        } else {
            value
        }
    }

    /// Intercambia solo las dimensiones horizontales, sin mover el origen.
    pub fn swap_xy_dimensions(&mut self) {
        self.size.swap(0, 1);
    }

    pub fn duplicate(&self) -> Self {
        Self {
            id: uuid::Uuid::new_v4().to_string(),
            name: format!("{} (copia)", self.name),
            // Una copia es un obstaculo nuevo: no hereda una Z negativa legada.
            offset: [
                self.offset[0],
                self.offset[1],
                Self::edited_z(self.offset[2]),
            ],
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

    /// Limites en coordenadas fisicas del proyecto. No depende de visible ni active.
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
    fn active_and_visible_are_independent_and_legacy_defaults_to_active() {
        let mut obstacle = Obstacle::new("Mordaza".into());
        assert!(obstacle.active);
        assert!(obstacle.visible);
        let bounds = obstacle.bounds([0.0; 3]).unwrap();
        for active in [false, true] {
            for visible in [false, true] {
                obstacle.active = active;
                obstacle.visible = visible;
                assert_eq!(obstacle.bounds([0.0; 3]).unwrap(), bounds);
                let copy = obstacle.duplicate();
                assert_eq!(copy.active, active);
                assert_eq!(copy.visible, visible);
                let mut json = serde_json::to_value(&obstacle).unwrap();
                let restored: Obstacle = serde_json::from_value(json.clone()).unwrap();
                assert_eq!(restored, obstacle);
                json.as_object_mut().unwrap().remove("active");
                let legacy: Obstacle = serde_json::from_value(json).unwrap();
                assert!(legacy.active);
                assert_eq!(legacy.visible, visible);
            }
        }
    }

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
    fn z_edit_floor_preserves_legacy_geometry_until_an_edit() {
        let mut o = Obstacle::new("Tope".into());
        o.offset = [-2.0, -4.0, -3.0];
        assert!(o.validate().is_ok());
        assert_eq!(o.bounds([0.0; 3]).unwrap().0, [-2.0, -4.0, -3.0]);
        assert_eq!(Obstacle::edited_z(-1.5), 0.0);
        assert_eq!(Obstacle::edited_z(0.0), 0.0);
        assert_eq!(Obstacle::edited_z(2.5), 2.5);
        assert!(Obstacle::edited_z(f64::NAN).is_nan());
        let copy = o.duplicate();
        assert_eq!(copy.offset, [-2.0, -4.0, 0.0]);
        assert_eq!(o.offset, [-2.0, -4.0, -3.0]);
        o.offset[2] = Obstacle::edited_z(o.offset[2]);
        assert_eq!(o.offset, [-2.0, -4.0, 0.0]);
    }

    #[test]
    fn swapping_xy_dimensions_keeps_origin_and_height() {
        let mut o = Obstacle::new("Tope".into());
        o.offset = [-12.5, 6.0, 3.0];
        o.size = [70.0, 20.0, 15.0];
        let original = o.clone();
        o.swap_xy_dimensions();
        assert_eq!(o.offset, original.offset);
        assert_eq!(o.size, [20.0, 70.0, 15.0]);
        assert!(o.validate().is_ok());
        o.swap_xy_dimensions();
        assert_eq!(o, original);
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

impl Obstacle {
    pub(crate) fn information(
        &self,
        stock_min: Option<[f64; 3]>,
        length: &dyn Fn(f64) -> String,
    ) -> String {
        use std::fmt::Write as _;
        let mut text = format!(
            "Nombre: {}\nActivo: {}\nVisible: {}\n\nPOSICIÓN RELATIVA AL BRUTO Y DIMENSIONES\n",
            self.name,
            if self.active { "Sí" } else { "No" },
            if self.visible { "Sí" } else { "No" }
        );
        for (i, axis) in ["X", "Y", "Z"].iter().enumerate() {
            let _ = writeln!(
                text,
                "{axis}: offset {} · dimensión {}",
                length(self.offset[i]),
                length(self.size[i])
            );
        }
        if let Some(stock_min) = stock_min {
            match self.bounds(stock_min) {
                Ok((min, max)) => {
                    text.push_str("\nLÍMITES FÍSICOS (ejes del modelo)\n");
                    for (i, axis) in ["X", "Y", "Z"].iter().enumerate() {
                        let _ = writeln!(text, "{axis}: {} .. {}", length(min[i]), length(max[i]));
                    }
                }
                Err(error) => {
                    let _ = writeln!(text, "Límites no disponibles: {error}");
                }
            }
        }
        text.push_str("\nLa activación interviene en las restricciones nominales de montaje CAM; no certifica colisiones.");
        text
    }
}
