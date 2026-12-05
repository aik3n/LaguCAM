//! Continuous radial cutting profiles shared by CAM geometry engines.
//! All lengths are in model units; there is no discretisation of the tool.
//! This lower envelope models vertical access, not complete collision checking.

/// Geometria matematica de la herramienta, en las unidades del modelo.
/// El eje es +Z; el origen del perfil es la punta nominal.
/// No incluye UUID, avances, RPM, mango ni portaherramientas.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CutterGeometry {
    BallNose {
        diameter_model: f64,
    },
    Flat {
        diameter_model: f64,
    },
    BullNose {
        diameter_model: f64,
        corner_radius_model: f64,
    },
    VBit {
        diameter_model: f64,
        included_angle_deg: f64,
    },
    ConicalFlat {
        diameter_model: f64,
        tip_diameter_model: f64,
        included_angle_deg: f64,
    },
    ConicalBall {
        diameter_model: f64,
        tip_sphere_radius_model: f64,
        included_angle_deg: f64,
    },
}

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

#[derive(Clone, Copy, Debug)]
enum Profile {
    Round(f64),
    Cone {
        core: f64,
        slope: f64,
    },
    ConeBall {
        sphere: f64,
        tangent: f64,
        height: f64,
        slope: f64,
    },
}
fn sphere_height(r: f64, rho: f64) -> f64 {
    let u = (rho / r).clamp(0.0, 1.0);
    r * (u * u / (1.0 + ((1.0 - u) * (1.0 + u)).sqrt()))
}
impl Profile {
    fn height(self, radius: f64, rho: f64) -> f64 {
        match self {
            Self::Round(0.0) => 0.0,
            Self::Round(corner) => {
                sphere_height(corner, (rho - (radius - corner)).max(0.0).min(corner))
            }
            Self::Cone { core, slope } => (rho - core).max(0.0) * slope,
            Self::ConeBall {
                sphere,
                tangent,
                height,
                slope,
            } => {
                if rho <= tangent {
                    sphere_height(sphere, rho)
                } else {
                    height + (rho - tangent) * slope
                }
            }
        }
    }
}

/// Perfil radial continuo de la envolvente inferior de una herramienta.
/// No hay muestreo ni discretizacion. El sobreespesor desplaza el perfil
/// radial y axialmente, conservando la referencia de la punta nominal.
/// El dominio de height_at es el intervalo cerrado [0, radius()].
#[derive(Clone, Copy, Debug)]
pub struct CutterProfile {
    profile: Profile,
    nominal_radius: f64,
    radius: f64,
    allowance: f64,
    max_height: f64,
}

/// Radial interval of a continuous lower-envelope component.
#[derive(Clone, Copy)]
pub(super) enum ComponentShape {
    Linear { slope: f64 },
    Arc { core: f64, radius: f64 },
}
#[derive(Clone, Copy)]
pub(super) struct RadialComponent {
    pub lo: f64,
    pub hi: f64,
    pub shape: ComponentShape,
}

impl CutterProfile {
    /// Intervals and shape parameters of the same profile used by height_at.
    /// The fixed array avoids allocations during contact queries. Empty
    /// intervals are omitted, except an entirely horizontal profile.
    pub(super) fn components(&self) -> ([RadialComponent; 4], usize) {
        use ComponentShape::{Arc, Linear};
        let empty = RadialComponent {
            lo: 0.0,
            hi: 0.0,
            shape: Linear { slope: 0.0 },
        };
        let mut out = [empty; 4];
        let mut count = 0;
        let mut push = |lo: f64, hi: f64, shape: ComponentShape| {
            if hi > lo {
                out[count] = RadialComponent { lo, hi, shape };
                count += 1;
            }
        };
        let r = self.nominal_radius;
        let a = self.allowance;
        match self.profile {
            Profile::Round(corner) => {
                let core = if corner == 0.0 {
                    self.radius
                } else {
                    (r - corner) + a
                };
                push(0.0, core, Linear { slope: 0.0 });
                push(
                    core,
                    self.radius,
                    Arc {
                        core,
                        radius: corner,
                    },
                );
            }
            Profile::Cone { core, slope } => {
                let start = core + a;
                push(0.0, start, Linear { slope: 0.0 });
                push(start, self.radius, Linear { slope });
            }
            Profile::ConeBall {
                sphere,
                tangent,
                slope,
                ..
            } => {
                let end = tangent + a;
                push(0.0, a, Linear { slope: 0.0 });
                push(
                    a,
                    end,
                    Arc {
                        core: a,
                        radius: sphere,
                    },
                );
                push(end, self.radius, Linear { slope });
            }
        }
        (out, count)
    }

    /// Todas las magnitudes de longitud usan las unidades del modelo.
    pub fn new(cutter: CutterGeometry, allowance: f64) -> Result<Self, String> {
        if !allowance.is_finite() || allowance < 0.0 {
            return Err("Sobreespesor invalido".into());
        }
        let (diameter, profile) = match cutter {
            CutterGeometry::Flat { diameter_model } => (diameter_model, Profile::Round(0.0)),
            CutterGeometry::BallNose { diameter_model } => {
                (diameter_model, Profile::Round(diameter_model * 0.5))
            }
            CutterGeometry::BullNose {
                diameter_model,
                corner_radius_model,
            } => {
                if !corner_radius_model.is_finite()
                    || corner_radius_model <= 0.0
                    || corner_radius_model > diameter_model * 0.5
                {
                    return Err("Radio toroidal invalido".into());
                }
                (diameter_model, Profile::Round(corner_radius_model))
            }
            CutterGeometry::VBit {
                diameter_model,
                included_angle_deg,
            } => {
                let a = half_angle(included_angle_deg)?;
                (
                    diameter_model,
                    Profile::Cone {
                        core: 0.0,
                        slope: 1.0 / a.tan(),
                    },
                )
            }
            CutterGeometry::ConicalFlat {
                diameter_model,
                tip_diameter_model,
                included_angle_deg,
            } => {
                let a = half_angle(included_angle_deg)?;
                if !tip_diameter_model.is_finite()
                    || tip_diameter_model <= 0.0
                    || tip_diameter_model >= diameter_model
                {
                    return Err("Diametro de punta plana invalido".into());
                }
                (
                    diameter_model,
                    Profile::Cone {
                        core: tip_diameter_model * 0.5,
                        slope: 1.0 / a.tan(),
                    },
                )
            }
            CutterGeometry::ConicalBall {
                diameter_model,
                tip_sphere_radius_model: sphere,
                included_angle_deg,
            } => {
                let a = half_angle(included_angle_deg)?;
                let tangent = sphere * a.cos();
                if !sphere.is_finite()
                    || sphere <= 0.0
                    || tangent <= 0.0
                    || tangent >= diameter_model * 0.5
                {
                    return Err("Radio de punta esferica invalido".into());
                }
                (
                    diameter_model,
                    Profile::ConeBall {
                        sphere,
                        tangent,
                        height: sphere_height(sphere, tangent),
                        slope: 1.0 / a.tan(),
                    },
                )
            }
        };
        let nominal_radius = diameter * 0.5;
        let radius = nominal_radius + allowance;
        if !nominal_radius.is_finite() || nominal_radius <= 0.0 || !radius.is_finite() {
            return Err("Diametro de herramienta invalido".into());
        }
        let max_height = profile.height(nominal_radius, nominal_radius);
        if !max_height.is_finite() || !(radius + max_height.abs()).is_finite() {
            return Err("Altura del perfil fuera de rango".into());
        }
        Ok(Self {
            profile,
            nominal_radius,
            radius,
            allowance,
            max_height,
        })
    }

    pub fn nominal_radius(&self) -> f64 {
        self.nominal_radius
    }
    pub fn radius(&self) -> f64 {
        self.radius
    }
    pub fn allowance(&self) -> f64 {
        self.allowance
    }
    pub fn nominal_max_height(&self) -> f64 {
        self.max_height
    }

    /// Altura relativa a la punta nominal. Fuera del disco de influencia
    /// no existe perfil de corte. El sobrematerial no se suma solo en Z.
    /// El resultado es continuo y no decreciente dentro del dominio.
    pub fn height_at(&self, rho: f64) -> Option<f64> {
        if !rho.is_finite() || rho < 0.0 || rho > self.radius {
            return None;
        }
        // Preserve the nominal endpoint even when (R+a)-a rounds below R.
        let radial = if rho == self.radius {
            self.nominal_radius
        } else {
            (rho - self.allowance).max(0.0).min(self.nominal_radius)
        };
        let z = self.profile.height(self.nominal_radius, radial) - self.allowance;
        z.is_finite().then_some(z)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn radial_axial_allowance_keeps_flat_bottom_and_original_arc() {
        let flat = CutterProfile::new(
            CutterGeometry::Flat {
                diameter_model: 2.0,
            },
            0.25,
        )
        .unwrap();
        assert_eq!(flat.radius(), 1.25);
        assert_eq!(flat.height_at(1.25), Some(-0.25));
        let ball = CutterProfile::new(
            CutterGeometry::BallNose {
                diameter_model: 2.0,
            },
            0.25,
        )
        .unwrap();
        assert_eq!(ball.height_at(0.25), Some(-0.25));
        assert_eq!(ball.height_at(1.25), Some(0.75));
        assert!((ball.height_at(0.75).unwrap() - (1.0 - 0.75_f64.sqrt() - 0.25)).abs() < 1e-12);
    }
    #[test]
    fn continuous_profiles_cover_the_six_cutters() {
        let cutters = [
            CutterGeometry::Flat {
                diameter_model: 6.0,
            },
            CutterGeometry::BallNose {
                diameter_model: 6.0,
            },
            CutterGeometry::BullNose {
                diameter_model: 6.0,
                corner_radius_model: 0.5,
            },
            CutterGeometry::VBit {
                diameter_model: 6.0,
                included_angle_deg: 30.0,
            },
            CutterGeometry::ConicalFlat {
                diameter_model: 6.0,
                tip_diameter_model: 0.2,
                included_angle_deg: 30.0,
            },
            CutterGeometry::ConicalBall {
                diameter_model: 6.0,
                tip_sphere_radius_model: 0.1,
                included_angle_deg: 30.0,
            },
        ];
        for cutter in cutters {
            let nominal = CutterProfile::new(cutter, 0.0).unwrap();
            assert_eq!(nominal.radius(), 3.0);
            for allowance in [0.0, 0.2, 1.0] {
                let p = CutterProfile::new(cutter, allowance).unwrap();
                assert_eq!(p.nominal_radius(), 3.0);
                assert_eq!(p.radius(), 3.0 + allowance);
                assert_eq!(p.allowance(), allowance);
                assert_eq!(p.height_at(0.0), Some(-allowance));
                assert_eq!(p.height_at(-0.1), None);
                assert_eq!(p.height_at(f64::NAN), None);
                assert_eq!(p.height_at(p.radius().next_up()), None);
                assert!(
                    (p.height_at(p.radius()).unwrap() - (nominal.nominal_max_height() - allowance))
                        .abs()
                        < 1e-6
                );
                let mut last = -allowance;
                for i in 1..=512 {
                    let rho = if i == 512 {
                        p.radius()
                    } else {
                        p.radius() * i as f64 / 512.0
                    };
                    let z = p.height_at(rho).unwrap();
                    assert!(
                        z >= last - 1e-12,
                        "nonmonotone: {cutter:?}, r={rho}, a={allowance}"
                    );
                    last = z;
                    let shifted = (rho - allowance).max(0.0).min(nominal.radius());
                    if i != 512 {
                        assert!(
                            (z - (nominal.height_at(shifted).unwrap() - allowance)).abs() < 1e-12
                        );
                    }
                    if let Some(h) = nominal.height_at(rho) {
                        assert!(z <= h + 1e-12, "offset above nominal: {cutter:?}");
                    }
                }
            }
        }
    }

    #[test]
    fn conical_ball_uses_the_full_cutting_diameter() {
        let p = CutterProfile::new(
            CutterGeometry::ConicalBall {
                diameter_model: 6.0,
                tip_sphere_radius_model: 0.1,
                included_angle_deg: 30.0,
            },
            0.0,
        )
        .unwrap();
        let alpha = 15_f64.to_radians();
        let tangent = 0.1 * alpha.cos();
        let h = 0.1 * (1.0 - alpha.sin());
        assert!((p.height_at(tangent).unwrap() - h).abs() < 1e-12);
        assert!((p.height_at(3.0).unwrap() - (h + (3.0 - tangent) / alpha.tan())).abs() < 1e-12);
        assert_eq!(p.height_at(3.001), None);
    }

    #[test]
    fn invalid_continuous_profiles_fail_before_sampling() {
        for cutter in [
            CutterGeometry::BallNose {
                diameter_model: 0.0,
            },
            CutterGeometry::Flat {
                diameter_model: f64::NAN,
            },
            CutterGeometry::BullNose {
                diameter_model: 2.0,
                corner_radius_model: 2.0,
            },
            CutterGeometry::VBit {
                diameter_model: 6.0,
                included_angle_deg: 180.0,
            },
            CutterGeometry::ConicalFlat {
                diameter_model: 6.0,
                tip_diameter_model: 6.0,
                included_angle_deg: 30.0,
            },
            CutterGeometry::ConicalBall {
                diameter_model: 6.0,
                tip_sphere_radius_model: 6.0,
                included_angle_deg: 30.0,
            },
        ] {
            assert!(CutterProfile::new(cutter, 0.0).is_err());
        }
        for allowance in [-0.1, f64::NAN, f64::INFINITY] {
            assert!(
                CutterProfile::new(
                    CutterGeometry::Flat {
                        diameter_model: 6.0
                    },
                    allowance
                )
                .is_err()
            );
        }
    }
}
