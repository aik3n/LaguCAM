//! Z02: lower-envelope tool kernel for a cell-based upper-envelope grid.
//! Cell-centred kernels and conservative subcell phase intervals.
use cam_libre_visor::cam_geometry::contact_solver::CutterGeometry;

#[derive(Clone, Copy, Debug)]
pub struct Tap { pub dx: i32, pub dy: i32, pub z: f64 }

#[derive(Debug)]
pub struct Kernel { pub step: f64, pub radius: f64, pub taps: Vec<Tap> }

// All angles are full included angles, as in the tool library.
fn half_angle(deg: f64) -> Result<f64, String> {
    if !deg.is_finite() || deg <= 0.0 || deg >= 180.0 {
        return Err("Angulo incluido invalido".into());
    }
    let a = deg.to_radians() * 0.5;
    if a <= 0.0 || a >= std::f64::consts::FRAC_PI_2 || !a.tan().is_finite() {
        return Err("Angulo fuera de rango".into());
    }
    Ok(a)
}

#[derive(Clone, Copy)]
enum Profile {
    Round(f64),
    Cone { core: f64, slope: f64 },
    ConeBall { sphere: f64, tangent: f64, height: f64, slope: f64 },
}
fn sphere_height(r: f64, rho: f64) -> f64 {
    let u = (rho / r).clamp(0.0, 1.0);
    r * (u*u / (1.0 + ((1.0-u)*(1.0+u)).sqrt()))
}
impl Profile {
    fn height(self, radius: f64, rho: f64) -> f64 {
        match self {
            Self::Round(0.0) => 0.0,
            Self::Round(corner) => sphere_height(corner, (rho-(radius-corner)).max(0.0).min(corner)),
            Self::Cone { core, slope } => (rho-core).max(0.0)*slope,
            Self::ConeBall { sphere, tangent, height, slope } => {
                if rho <= tangent { sphere_height(sphere, rho) }
                else { height + (rho-tangent)*slope }
            }
        }
    }
}

impl Kernel {
    pub fn build(cutter: CutterGeometry, step: f64, budget: usize) -> Result<Self, String> {
        Self::build_phase(cutter, step, budget, [0.0; 2], [0.0; 2])
    }

    /// Axis offsets relative to the anchor cell centre, in grid units.
    /// A closed interval bounds all axis positions in a phase bin.
    pub fn build_phase(cutter: CutterGeometry, step: f64, budget: usize,
                       lo: [f64; 2], hi: [f64; 2]) -> Result<Self, String> {
        if (0..2).any(|i| !lo[i].is_finite() || !hi[i].is_finite() || lo[i] < -0.5 || hi[i] > 0.5 || lo[i] > hi[i]) {
            return Err("Fase XY invalida".into());
        }
        let (diameter, profile) = match cutter {
            CutterGeometry::Flat { diameter_model } => (diameter_model, Profile::Round(0.0)),
            CutterGeometry::BallNose { diameter_model } => (diameter_model, Profile::Round(diameter_model * 0.5)),
            CutterGeometry::BullNose { diameter_model, corner_radius_model } => {
                if !corner_radius_model.is_finite() || corner_radius_model <= 0.0 || corner_radius_model > diameter_model * 0.5 {
                    return Err("Radio toroidal invalido".into());
                }
                (diameter_model, Profile::Round(corner_radius_model))
            }
            CutterGeometry::VBit { diameter_model, included_angle_deg } => {
                let a = half_angle(included_angle_deg)?;
                (diameter_model, Profile::Cone { core: 0.0, slope: 1.0/a.tan() })
            }
            CutterGeometry::ConicalFlat { diameter_model, tip_diameter_model, included_angle_deg } => {
                let a = half_angle(included_angle_deg)?;
                if !tip_diameter_model.is_finite() || tip_diameter_model <= 0.0 || tip_diameter_model >= diameter_model {
                    return Err("Diametro de punta plana invalido".into());
                }
                (diameter_model, Profile::Cone { core: tip_diameter_model*0.5, slope: 1.0/a.tan() })
            }
            CutterGeometry::ConicalBall { diameter_model, tip_sphere_radius_model: sphere, included_angle_deg } => {
                let a = half_angle(included_angle_deg)?;
                let tangent = sphere*a.cos();
                if !sphere.is_finite() || sphere <= 0.0 || tangent <= 0.0 || tangent >= diameter_model*0.5 {
                    return Err("Radio de punta esferica invalido".into());
                }
                (diameter_model, Profile::ConeBall { sphere, tangent, height: sphere_height(sphere,tangent), slope: 1.0/a.tan() })
            }
        };
        let radius = diameter * 0.5;
        if !radius.is_finite() || radius <= 0.0 || !step.is_finite() || step <= 0.0 {
            return Err("Diametro o paso invalido".into());
        }
        if !profile.height(radius, radius).is_finite() {
            return Err("Altura del perfil fuera de rango".into());
        }
        // Include cells whose closed square touches the disk. Work in grid units
        // to avoid cancellation and retain tangencies near integer offsets.
        let ratio = radius / step;
        let tol = 32.0 * f64::EPSILON * ratio.max(1.0);
        let phase_extent = lo.iter().chain(hi.iter()).map(|x| x.abs()).fold(0.0_f64, f64::max);
        let extent = (ratio + 0.5 + phase_extent + tol).floor();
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
                let gap = |d: i32, axis: usize| {
                    let d = f64::from(d);
                    (d - 0.5 - hi[axis]).max(lo[axis] - d - 0.5).max(0.0)
                };
                let a = gap(dx, 0);
                let b = gap(dy, 1);
                let distance = a.hypot(b);
                if distance > ratio + tol { continue; }
                // The lower profile is nondecreasing in radial distance.
                // Subtract a small floating-point margin at radial boundaries.
                let rho = ((distance - tol).max(0.0) * step).min(radius);
                let z = profile.height(radius, rho);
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
    #[test] fn cones_and_vbit() {
        let v=Kernel::build(CutterGeometry::VBit{diameter_model:0.1,included_angle_deg:90.0},0.025,4096).unwrap();
        let f=Kernel::build(CutterGeometry::ConicalFlat{diameter_model:0.1,tip_diameter_model:0.025,included_angle_deg:90.0},0.025,4096).unwrap();
        assert!((at(&v,1,0).unwrap()-0.0125).abs()<1e-12);
        assert_eq!(at(&f,1,0),Some(0.0));
        assert!((at(&f,2,0).unwrap()-0.025).abs()<1e-12);
        assert_eq!(v.taps.len(),f.taps.len());
    }
    #[test] fn conical_ball_tangency() {
        let r=0.025_f64; let a=std::f64::consts::FRAC_PI_4;
        let t=r*a.cos(); let h=r*(1.0-a.sin());
        let p=Profile::ConeBall{sphere:r,tangent:t,height:sphere_height(r,t),slope:1.0/a.tan()};
        assert!((p.height(0.05,t)-h).abs()<1e-14);
        let e=1e-7;
        assert!(((p.height(0.05,t)-p.height(0.05,t-e))/e-1.0).abs()<1e-4);
        assert!(((p.height(0.05,t+e)-p.height(0.05,t))/e-1.0).abs()<1e-8);
        let k=Kernel::build(CutterGeometry::ConicalBall{diameter_model:0.1,tip_sphere_radius_model:r,included_angle_deg:90.0},0.025,4096).unwrap();
        assert!((at(&k,1,0).unwrap()-sphere_height(r,0.0125)).abs()<1e-12);
        assert!((at(&k,2,0).unwrap()-(h+0.0375-t)).abs()<1e-12);
    }
    #[test] fn phase_interval_contains_endpoint_kernels() {
        let k=Kernel::build_phase(ball(0.1),0.025,4096,[-0.5,0.0],[-0.25,0.25]).unwrap();
        for x in [-0.5,-0.375,-0.25] { for y in [0.0,0.125,0.25] {
            let exact=Kernel::build_phase(ball(0.1),0.025,4096,[x,y],[x,y]).unwrap();
            for t in exact.taps { assert!(at(&k,t.dx,t.dy).unwrap() <= t.z+1e-14); }
        }}
        assert!(Kernel::build_phase(ball(0.1),0.025,4096,[0.1,0.0],[-0.1,0.0]).is_err());
    }
    #[test] fn invalid_cones() {
        for angle in [0.0,180.0,f64::NAN,-1.0] {
            assert!(Kernel::build(CutterGeometry::VBit{diameter_model:0.1,included_angle_deg:angle},0.025,4096).is_err());
        }
        assert!(Kernel::build(CutterGeometry::ConicalFlat{diameter_model:0.1,tip_diameter_model:0.1,included_angle_deg:90.0},0.025,4096).is_err());
        assert!(Kernel::build(CutterGeometry::ConicalBall{diameter_model:0.1,tip_sphere_radius_model:0.1,included_angle_deg:90.0},0.025,4096).is_err());
    }

}
