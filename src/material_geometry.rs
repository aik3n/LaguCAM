//! Geometria fisica nominal compartida para el calculo de material.
//! No depende de trayectorias, interpretacion NC ni estado de simulacion.

use crate::cam_geometry::tool_profile::{CutterGeometry, CutterProfile};

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CutterShape {
    Flat,
    Ball,
    Profile(CutterGeometry),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CutterSpec {
    pub shape: CutterShape,
    pub diameter_mm: f64,
    pub cutting_length_mm: f64,
}

impl CutterSpec {
    pub fn validate(self) -> Result<(), String> {
        if !self.diameter_mm.is_finite()
            || self.diameter_mm <= 0.0
            || !self.cutting_length_mm.is_finite()
            || self.cutting_length_mm <= 0.0
            || (self.shape == CutterShape::Ball && self.cutting_length_mm < self.diameter_mm * 0.5)
        {
            return Err("Fresa plana o esferica no valida para simulacion".into());
        }
        let profile = self.nominal_profile()?;
        if self.cutting_length_mm < profile.nominal_max_height() {
            return Err("Longitud de corte insuficiente para el perfil nominal".into());
        }
        Ok(())
    }

    pub fn nominal_profile(self) -> Result<CutterProfile, String> {
        let geometry = match self.shape {
            CutterShape::Flat => CutterGeometry::Flat {
                diameter_model: self.diameter_mm,
            },
            CutterShape::Ball => CutterGeometry::BallNose {
                diameter_model: self.diameter_mm,
            },
            CutterShape::Profile(geometry) => geometry,
        };
        let profile = CutterProfile::new(geometry, 0.0)?;
        if profile.radius() != self.diameter_mm * 0.5 {
            return Err("Diametro del perfil incompatible con la fresa".into());
        }
        Ok(profile)
    }

    /// Altura minima de la superficie cortante sobre la punta para un radio XY.
    pub(crate) fn bottom_at_radius(self, radius_sq: f64) -> Option<f64> {
        let radius = self.diameter_mm * 0.5;
        if radius_sq > radius * radius {
            return None;
        }
        match self.shape {
            CutterShape::Flat => Some(0.0),
            CutterShape::Ball => Some(radius - (radius * radius - radius_sq).max(0.0).sqrt()),
            CutterShape::Profile(_) => self
                .nominal_profile()
                .ok()?
                .height_at(radius_sq.sqrt().min(radius)),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StockBox {
    pub min_mm: [f64; 3],
    pub size_mm: [f64; 3],
}

impl StockBox {
    pub fn validate(self) -> Result<(), String> {
        if !self.min_mm.iter().all(|x| x.is_finite())
            || !self.size_mm.iter().all(|x| x.is_finite() && *x > 0.0)
            || !(0..3).all(|i| (self.min_mm[i] + self.size_mm[i]).is_finite())
            || self.size_mm[2] > f32::MAX as f64
        {
            return Err("Dimensiones del bruto no validas".into());
        }
        Ok(())
    }
}
