//! Cache de geometria objetivo compartida por los calculos CAM.
//! No contiene material restante, ni trayectorias, ni estado de interfaz.
use crate::project::cam_provenance::CamProvenance;
use cam_libre_visor::cam_geometry::{
    contact_solver::ContactSolver, service::ContactEngineOpenReport, zgrid::GridSource,
};

pub(crate) enum CachedSource {
    Grid(GridSource),
    Bvh(ContactSolver, ContactEngineOpenReport),
}
pub(crate) struct GeometryCache {
    pub(crate) provenance: CamProvenance,
    pub(crate) source: CachedSource,
}
