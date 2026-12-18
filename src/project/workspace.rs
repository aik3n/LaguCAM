//! Configuracion del plano XY de trabajo. Sin dependencias del bruto, origen o CAM.
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Workspace {
    /// Margenes exteriores en mm: X-, X+, Y-, Y+.
    pub margins: [f64; 4],
    pub visible: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WorkspaceRect {
    pub min: [f64; 2],
    pub max: [f64; 2],
    pub z: f64,
}

impl Workspace {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }

    pub fn validate(&self) -> Result<(), &'static str> {
        if !self.margins.iter().all(|v| v.is_finite() && *v >= 0.0) {
            return Err("Los margenes del area de trabajo deben ser finitos y no negativos");
        }
        if !(self.margins[0] + self.margins[1]).is_finite()
            || !(self.margins[2] + self.margins[3]).is_finite()
        {
            return Err("Los margenes del area de trabajo exceden el rango numerico");
        }
        Ok(())
    }

    /// Limites fisicos del bruto; no utiliza el cero CNC ni su visibilidad.
    pub fn rectangle(
        &self,
        stock_min: [f64; 3],
        stock_max: [f64; 3],
    ) -> Result<WorkspaceRect, &'static str> {
        self.validate()?;
        if !(0..3).all(|i| {
            stock_min[i].is_finite()
                && stock_max[i].is_finite()
                && stock_max[i] > stock_min[i]
                && (stock_max[i] - stock_min[i]).is_finite()
        }) {
            return Err("Limites del bruto no validos para el area de trabajo");
        }
        let rect = WorkspaceRect {
            min: [
                stock_min[0] - self.margins[0],
                stock_min[1] - self.margins[2],
            ],
            max: [
                stock_max[0] + self.margins[1],
                stock_max[1] + self.margins[3],
            ],
            z: stock_min[2],
        };
        if !(0..2).all(|i| {
            rect.min[i].is_finite()
                && rect.max[i].is_finite()
                && rect.max[i] > rect.min[i]
                && (rect.max[i] - rect.min[i]).is_finite()
        }) {
            return Err("Los limites del area de trabajo exceden el rango numerico");
        }
        Ok(rect)
    }
}

impl WorkspaceRect {
    /// Cuatro esquinas en sentido antihorario vistas desde +Z.
    pub fn corners(self) -> [[f64; 3]; 4] {
        let [x0, y0] = self.min;
        let [x1, y1] = self.max;
        [
            [x0, y0, self.z],
            [x1, y0, self.z],
            [x1, y1, self.z],
            [x0, y1, self.z],
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn asymmetric_margins_and_bottom_z() {
        let area = Workspace {
            margins: [5.0, 10.0, 15.0, 20.0],
            visible: true,
        };
        let r = area
            .rectangle([10.0, 20.0, -4.0], [110.0, 70.0, 6.0])
            .unwrap();
        assert_eq!(r.min, [5.0, 5.0]);
        assert_eq!(r.max, [120.0, 90.0]);
        assert_eq!(r.z, -4.0);
        assert_eq!(r.corners()[2], [120.0, 90.0, -4.0]);
    }

    #[test]
    fn follows_stock_and_visibility_is_not_geometry() {
        let mut area = Workspace::default();
        let a = area.rectangle([0.0; 3], [10.0, 20.0, 5.0]).unwrap();
        area.visible = true;
        assert_eq!(a, area.rectangle([0.0; 3], [10.0, 20.0, 5.0]).unwrap());
        let b = area.rectangle([-4.0, 2.0, 3.0], [16.0, 42.0, 9.0]).unwrap();
        assert_eq!(b.min, [-4.0, 2.0]);
        assert_eq!(b.max, [16.0, 42.0]);
        assert_eq!(b.z, 3.0);
    }

    #[test]
    fn rejects_invalid_margins_stock_and_overflow() {
        for invalid in [-1.0, f64::NAN, f64::INFINITY] {
            let area = Workspace {
                margins: [invalid, 0.0, 0.0, 0.0],
                ..Default::default()
            };
            assert!(area.validate().is_err());
        }
        let area = Workspace {
            margins: [0.0, f64::MAX, 0.0, 0.0],
            ..Default::default()
        };
        assert!(area.rectangle([0.0; 3], [f64::MAX, 1.0, 1.0]).is_err());
        assert!(
            Workspace::default()
                .rectangle([0.0; 3], [0.0, 1.0, 1.0])
                .is_err()
        );
    }
}

impl Workspace {
    pub(crate) fn information(
        &self,
        stock_limits: Option<([f64; 3], [f64; 3])>,
        length: &dyn Fn(f64) -> String,
    ) -> String {
        use std::fmt::Write as _;
        let mut text = format!(
            "Visible: {}\n\nMÁRGENES RESPECTO AL BRUTO\n",
            if self.visible { "Sí" } else { "No" }
        );
        for (i, axis) in ["X", "Y"].iter().enumerate() {
            let _ = writeln!(
                text,
                "{axis}-: {} · {axis}+: {}",
                length(self.margins[i * 2]),
                length(self.margins[i * 2 + 1])
            );
        }
        if let Some((min, max)) = stock_limits {
            match self.rectangle(min, max) {
                Ok(rect) => {
                    let _ = writeln!(
                        text,
                        "\nDimensiones XY: {} × {}\nZ: {}",
                        length(rect.max[0] - rect.min[0]),
                        length(rect.max[1] - rect.min[1]),
                        length(rect.z)
                    );
                }
                Err(error) => {
                    let _ = writeln!(text, "Límites no disponibles: {error}");
                }
            }
        } else {
            text.push_str("\nSin bruto válido para resolver los límites.\n");
        }
        text.push_str("\nLimita los centros de herramienta según las restricciones de la estrategia CAM. No certifica colisiones.");
        text
    }
}
