//! Servicios geométricos independientes de la interfaz LaguCAM.

pub mod cam_contract;
pub mod cam_geometry;
pub mod cam_inputs;
pub mod cam_material;
pub mod cam_plan;
pub mod deviation;
pub mod material_geometry;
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

// La biblioteca no depende de estrategias en produccion.
// Compilar el nucleo real y sus reglas solo en las regresiones aisladas.
#[cfg(test)]
extern crate self as cam_libre_visor;
#[cfg(test)]
#[path = "strategies/parallel/core_params.rs"]
mod core_params;
#[cfg(test)]
#[path = "strategies/parallel/links.rs"]
mod links;
#[cfg(test)]
#[path = "strategies/parallel/kernel.rs"]
mod parallel_kernel_test;
#[cfg(test)]
#[path = "strategies/parallel/validation.rs"]
mod validation;

#[cfg(test)]
#[path = "strategies/rough_z/geometry.rs"]
mod rough_z_geometry;
#[cfg(test)]
#[path = "strategies/rough_z/neutral.rs"]
mod rough_z_neutral;
#[cfg(test)]
#[path = "strategies/rough_z/params.rs"]
mod rough_z_params;

#[cfg(test)]
#[path = "../tests/diagnostics/diagnostico_envolvente_monotona.rs"]
mod diagnostico_envolvente_monotona;

#[cfg(test)]
#[path = "strategies/rough_3d/compensation.rs"]
mod rough_3d_compensation;

#[cfg(test)]
#[path = "strategies/rough_3d/levels.rs"]
mod rough_3d_levels;
#[cfg(test)]
#[path = "strategies/rough_3d/regions.rs"]
mod rough_3d_regions;

#[cfg(test)]
#[path = "strategies/rough_3d/clearing.rs"]
mod rough_3d_clearing;

#[cfg(test)]
#[path = "strategies/rough_3d/quality.rs"]
mod rough_3d_quality;

#[cfg(test)]
#[path = "strategies/rough_3d/xyz.rs"]
mod rough_3d_xyz;

#[cfg(test)]
#[path = "strategies/rough_3d/params.rs"]
mod rough_3d_params;
