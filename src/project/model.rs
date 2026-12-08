use crate::stl::{Bounds, StlInfo};

#[derive(Clone, Debug)]
pub struct ModelReference {
    pub name: String,
    /// AABB tras la transformacion fisica, expresada en mm internos.
    pub bounds: Bounds,
    /// AABB original del STL, sin reinterpretacion de unidades.
    pub raw_bounds: Bounds,
    pub triangles: u32,
    pub size_bytes: u64,
}

impl ModelReference {
    pub fn from_stl(name: String, info: StlInfo) -> Self {
        Self {
            name,
            bounds: info.bounds,
            raw_bounds: info.bounds,
            triangles: info.triangles,
            size_bytes: info.size_bytes,
        }
    }

    /// Only for drawing. Returns normalized GPU coordinates; never use for CAM.
    pub fn visual_point(&self, point: [f64; 3]) -> Option<glam::Vec3> {
        if !point.iter().all(|v| v.is_finite()) {
            return None;
        }
        let dim = self.bounds.dimensions();
        let span = dim.into_iter().fold(0.0_f64, f64::max);
        if !span.is_finite() || span <= 0.0 {
            return None;
        }
        let center = self.bounds.center();
        let result = std::array::from_fn::<_, 3, _>(|axis| {
            ((point[axis] - center[axis]) / span * 2.0) as f32
        });
        if !result.iter().all(|v| v.is_finite()) {
            return None;
        }
        Some(glam::Vec3::from_array(result))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn visual_transform_does_not_modify_real_bounds() {
        let bounds = Bounds {
            min: [1_000_000.0, -100.0, 0.0],
            max: [1_000_200.0, 100.0, 30.0],
        };
        let model = ModelReference {
            name: "test".into(),
            bounds,
            raw_bounds: bounds,
            triangles: 2,
            size_bytes: 0,
        };
        assert_eq!(
            model.visual_point([1_000_100.0, 0.0, 15.0]).unwrap(),
            glam::Vec3::ZERO
        );
        assert_eq!(model.bounds.min, bounds.min);
        assert_eq!(model.bounds.max, bounds.max);
    }
}

impl ModelReference {
    pub(crate) fn information(&self, length: &dyn Fn(f64) -> String) -> String {
        use std::fmt::Write as _;
        let mut text = format!(
            "Archivo: {}\nTriángulos: {}\nTamaño STL: {} bytes\n\nLÍMITES FÍSICOS (ejes del modelo)\n",
            self.name, self.triangles, self.size_bytes
        );
        for (i, axis) in ["X", "Y", "Z"].iter().enumerate() {
            let _ = writeln!(
                text,
                "{axis}: {} .. {} · dimensión {}",
                length(self.bounds.min[i]),
                length(self.bounds.max[i]),
                length(self.bounds.max[i] - self.bounds.min[i])
            );
        }
        text
    }
}
