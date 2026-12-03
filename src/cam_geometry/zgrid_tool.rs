//! Z02: lower-envelope tool kernel for a cell-based upper-envelope grid.
//! Tool axis at a cell centre; arbitrary subcell phases are not handled here.
use cam_libre_visor::cam_geometry::contact_solver::CutterGeometry;

#[derive(Clone, Copy, Debug)]
pub struct Tap { pub dx: i32, pub dy: i32, pub z: f64 }

#[derive(Debug)]
pub struct Kernel { pub step: f64, pub radius: f64, pub taps: Vec<Tap> }

impl Kernel {
    pub fn build(cutter: CutterGeometry, step: f64, budget: usize) -> Result<Self, String> {
        let (diameter, corner) = match cutter {
            CutterGeometry::Flat { diameter_model } => (diameter_model, 0.0),
            CutterGeometry::BallNose { diameter_model } => (diameter_model, diameter_model * 0.5),
            CutterGeometry::BullNose { diameter_model, corner_radius_model } => {
                if !corner_radius_model.is_finite() || corner_radius_model <= 0.0 || corner_radius_model > diameter_model * 0.5 {
                    return Err("Radio toroidal invalido".into());
                }
                (diameter_model, corner_radius_model)
            }
            _ => return Err("Geometria no soportada en Z02".into()),
        };
        let radius = diameter * 0.5;
        if !radius.is_finite() || radius <= 0.0 || !step.is_finite() || step <= 0.0 {
            return Err("Diametro o paso invalido".into());
        }
        // Include cells whose closed square touches the disk. Work in grid units
        // to avoid cancellation and retain tangencies near integer offsets.
        let ratio = radius / step;
        let tol = 32.0 * f64::EPSILON * ratio.max(1.0);
        let extent = (ratio + 0.5 + tol).floor();
        if !extent.is_finite() || extent >= i32::MAX as f64 { return Err("Extension fuera de rango".into()); }
        let n = extent as i32;
        let side = (n as usize).checked_mul(2).and_then(|v| v.checked_add(1)).ok_or("Dimension fuera de rango")?;
        let count = side.checked_mul(side).ok_or("Dimension fuera de rango")?;
        if count.checked_mul(std::mem::size_of::<Tap>()).ok_or("Memoria fuera de rango")? > budget {
            return Err("Presupuesto de matriz de herramienta excedido".into());
        }
        let mut taps = Vec::new();
        taps.try_reserve_exact(count).map_err(|_| "Memoria insuficiente")?;
        for dy in -n..=n {
            for dx in -n..=n {
                let a = (f64::from(dx).abs() - 0.5).max(0.0);
                let b = (f64::from(dy).abs() - 0.5).max(0.0);
                let distance = a.hypot(b);
                if distance > ratio + tol { continue; }
                // The lower profile is nondecreasing in radial distance.
                // Subtract a small floating-point margin at radial boundaries.
                let rho = ((distance - tol).max(0.0) * step).min(radius);
                let q = (rho - (radius - corner)).max(0.0).min(corner);
                // Stable form of corner - sqrt(corner^2 - q^2).
                let z = if corner == 0.0 { 0.0 } else {
                    let u = (q / corner).clamp(0.0, 1.0);
                    corner * (u*u / (1.0 + ((1.0-u)*(1.0+u)).sqrt()))
                };
                if !z.is_finite() { return Err("Altura fuera de rango".into()); }
                taps.push(Tap { dx, dy, z });
            }
        }
        Ok(Self { step, radius, taps })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn ball(d: f64) -> CutterGeometry { CutterGeometry::BallNose { diameter_model: d } }
    fn at(k: &Kernel, x: i32, y: i32) -> Option<f64> { k.taps.iter().find(|t| t.dx==x && t.dy==y).map(|t| t.z) }
    #[test] fn tangent_and_origin() {
        let k=Kernel::build(ball(0.1),0.1,4096).unwrap();
        assert_eq!(k.taps.len(),5); assert_eq!(at(&k,0,0),Some(0.0));
        assert!((at(&k,1,0).unwrap()-0.05).abs()<1e-7); assert!(at(&k,1,1).is_none());
    }
    #[test] fn radial_profile_and_symmetry() {
        let k=Kernel::build(ball(0.1),0.025,4096).unwrap();
        let expected=0.05_f64-(0.05_f64.powi(2)-0.0125_f64.powi(2)).sqrt();
        assert!((at(&k,1,0).unwrap()-expected).abs()<1e-12);
        for t in &k.taps { assert_eq!(Some(t.z),at(&k,-t.dx,t.dy)); assert_eq!(Some(t.z),at(&k,t.dy,t.dx)); }
    }
    #[test] fn flat_and_bull() {
        let f=Kernel::build(CutterGeometry::Flat{diameter_model:0.1},0.025,4096).unwrap();
        let b=Kernel::build(CutterGeometry::BullNose{diameter_model:0.1,corner_radius_model:0.025},0.025,4096).unwrap();
        assert_eq!(f.taps.len(),b.taps.len()); assert!(f.taps.iter().all(|t|t.z==0.0));
        assert_eq!(at(&b,1,0),Some(0.0)); assert!(at(&b,2,0).unwrap()>0.0);
    }
    #[test] fn limits() {
        assert!(Kernel::build(ball(0.1),0.0,4096).is_err());
        assert!(Kernel::build(ball(0.1),0.00001,4096).is_err());
        assert!(Kernel::build(CutterGeometry::BullNose{diameter_model:0.1,corner_radius_model:0.06},0.025,4096).is_err());
    }
}
