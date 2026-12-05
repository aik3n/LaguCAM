//! Contacto de herramienta sobre la geometria original del STL.
//! Todas las longitudes usan el sistema de coordenadas del indice CAM.
//! El sobreespesor es radial y axial respecto a la punta nominal.
//! Una altura de contacto no certifica colisiones ni movimientos seguros.

use super::service::{
    BallContactEngine, ContactEngineError, ContactEngineLimits, ContactEngineOpenReport,
};
use super::stl::{G16AccessMode, GeometryAffine};
pub use super::tool_profile::CutterGeometry;
use super::tool_profile::CutterProfile;
use std::fmt;
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactQuery {
    pub x_model: f64,
    pub y_model: f64,
    pub cutter: CutterGeometry,
    pub allowance_model: f64,
}

impl ContactQuery {
    fn checked_profile(self) -> Result<CutterProfile, ContactSolverError> {
        if !self.x_model.is_finite()
            || !self.y_model.is_finite()
            || !self.allowance_model.is_finite()
            || self.allowance_model < 0.0
        {
            return Err(ContactSolverError::InvalidQuery(
                "XY y sobreespesor invalidos",
            ));
        }
        let diameter = match self.cutter {
            CutterGeometry::Flat { diameter_model }
            | CutterGeometry::BallNose { diameter_model }
            | CutterGeometry::BullNose { diameter_model, .. }
            | CutterGeometry::VBit { diameter_model, .. }
            | CutterGeometry::ConicalFlat { diameter_model, .. }
            | CutterGeometry::ConicalBall { diameter_model, .. } => diameter_model,
        };
        if !diameter.is_finite() || diameter <= 0.0 || diameter * 0.5 == 0.0 {
            return Err(ContactSolverError::InvalidQuery("Diametro invalido"));
        }
        let radius = diameter * 0.5 + self.allowance_model;
        if !(radius * radius).is_finite() || radius * radius == 0.0 {
            return Err(ContactSolverError::ArithmeticRange);
        }
        CutterProfile::new(self.cutter, self.allowance_model)
            .map_err(|_| ContactSolverError::InvalidQuery("Perfil de herramienta invalido"))
    }
}

#[derive(Debug)]
pub enum ContactSolverError {
    InvalidQuery(&'static str),
    ArithmeticRange,
    Engine(ContactEngineError),
}
impl fmt::Display for ContactSolverError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidQuery(message) => write!(f, "Consulta de contacto invalida: {message}"),
            Self::ArithmeticRange => f.write_str("Sobreespesor o coordenadas fuera de rango"),
            Self::Engine(error) => write!(f, "Motor geometrico: {error}"),
        }
    }
}
impl std::error::Error for ContactSolverError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Engine(error) => Some(error),
            _ => None,
        }
    }
}
impl From<ContactEngineError> for ContactSolverError {
    fn from(value: ContactEngineError) -> Self {
        Self::Engine(value)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactSolution {
    /// Cota superior del contacto dentro de la tolerancia numerica del solver.
    pub tip_z_model: Option<f64>,
    pub triangles_considered: usize,
    pub nodes_visited: usize,
    pub physical_block_reads: usize,
    pub mode: G16AccessMode,
}

pub struct ContactSolver {
    engine: BallContactEngine,
    // Cada trabajador reutiliza su perfil mientras no cambie la herramienta.
    profile: Option<(CutterGeometry, f64, CutterProfile)>,
}
impl ContactSolver {
    pub fn open_stl(
        path: &Path,
        limits: ContactEngineLimits,
        cancelled: &AtomicBool,
    ) -> Result<(Self, ContactEngineOpenReport), ContactEngineError> {
        let (engine, report) = BallContactEngine::open_stl(path, limits, cancelled)?;
        Ok((
            Self {
                engine,
                profile: None,
            },
            report,
        ))
    }
    pub fn open_stl_transformed(
        path: &Path,
        limits: ContactEngineLimits,
        cancelled: &AtomicBool,
        affine: GeometryAffine,
    ) -> Result<(Self, ContactEngineOpenReport), ContactEngineError> {
        let (engine, report) =
            BallContactEngine::open_stl_transformed(path, limits, cancelled, affine)?;
        Ok((
            Self {
                engine,
                profile: None,
            },
            report,
        ))
    }
    pub fn release_read_cache(&mut self) {
        self.profile = None;
        self.engine.release_read_cache();
    }
    pub fn prepare_reuse(
        &mut self,
        limits: ContactEngineLimits,
    ) -> Result<super::stl::G16MemoryEstimate, ContactEngineError> {
        self.profile = None;
        self.engine.prepare_reuse(limits)
    }
    pub fn split_workers(
        self,
        count: usize,
        limits: ContactEngineLimits,
    ) -> Result<(Vec<Self>, super::stl::G16MemoryEstimate), ContactEngineError> {
        let profile = self.profile;
        let (workers, memory) = self.engine.split_workers(count, limits)?;
        Ok((
            workers
                .into_iter()
                .map(|engine| Self { engine, profile })
                .collect(),
            memory,
        ))
    }
    pub fn solve(
        &mut self,
        query: ContactQuery,
        cancelled: &AtomicBool,
    ) -> Result<ContactSolution, ContactSolverError> {
        if cancelled.load(Ordering::Relaxed) {
            return Err(ContactSolverError::Engine(ContactEngineError::Cancelled));
        }
        if !query.x_model.is_finite() || !query.y_model.is_finite() {
            return Err(ContactSolverError::InvalidQuery("XY invalidas"));
        }
        let profile = match self.profile {
            Some((cutter, allowance, profile))
                if cutter == query.cutter && allowance == query.allowance_model =>
            {
                profile
            }
            _ => {
                let profile = query.checked_profile()?;
                self.profile = Some((query.cutter, query.allowance_model, profile));
                profile
            }
        };
        let raw = self
            .engine
            .query_profile(query.x_model, query.y_model, &profile, cancelled)?;
        Ok(ContactSolution {
            tip_z_model: raw.tip_z_model,
            triangles_considered: raw.triangles_considered,
            nodes_visited: raw.nodes_visited,
            physical_block_reads: raw.physical_block_reads,
            mode: raw.mode,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn query(cutter: CutterGeometry, allowance_model: f64) -> ContactQuery {
        ContactQuery {
            x_model: 0.,
            y_model: 0.,
            cutter,
            allowance_model,
        }
    }
    #[test]
    fn invalid_inputs_are_rejected() {
        for a in [-1., f64::NAN, f64::INFINITY] {
            assert!(matches!(
                query(CutterGeometry::BallNose { diameter_model: 4. }, a).checked_profile(),
                Err(ContactSolverError::InvalidQuery(_))
            ));
        }
        assert!(matches!(
            query(CutterGeometry::Flat { diameter_model: 0. }, 0.).checked_profile(),
            Err(ContactSolverError::InvalidQuery(_))
        ));
        assert!(matches!(
            query(
                CutterGeometry::Flat {
                    diameter_model: f64::MAX
                },
                0.
            )
            .checked_profile(),
            Err(ContactSolverError::ArithmeticRange)
        ));
    }
    #[test]
    fn all_profiles_have_a_valid_contact_domain() {
        for c in [
            CutterGeometry::Flat { diameter_model: 6. },
            CutterGeometry::BallNose { diameter_model: 6. },
            CutterGeometry::BullNose {
                diameter_model: 6.,
                corner_radius_model: 0.5,
            },
            CutterGeometry::VBit {
                diameter_model: 6.,
                included_angle_deg: 30.,
            },
            CutterGeometry::ConicalFlat {
                diameter_model: 6.,
                tip_diameter_model: 0.2,
                included_angle_deg: 30.,
            },
            CutterGeometry::ConicalBall {
                diameter_model: 6.,
                tip_sphere_radius_model: 0.1,
                included_angle_deg: 30.,
            },
        ] {
            let p = query(c, 0.2).checked_profile().unwrap();
            assert_eq!(p.radius(), 3.2);
            assert_eq!(p.height_at(0.), Some(-0.2));
        }
    }
}
