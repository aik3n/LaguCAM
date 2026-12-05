//! Servicios geométricos independientes de la interfaz LaguCAM.

pub mod cam_contract;
pub mod cam_geometry;
pub mod cam_plan;
pub mod deviation;
pub mod material_sim;
pub mod nc_contract;
pub mod nc_interpreter;
pub mod nc_post;
pub mod nc_verify;
pub mod sparse_material;
pub mod sparse_nc;
pub mod target_heightfield;
pub mod toolpath;
pub mod toolpath_links;
pub mod toolpath_validation;

#[cfg(test)]
#[path = "../tests/diagnostics/diagnostico_envolvente_monotona.rs"]
mod diagnostico_envolvente_monotona;
