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

// La biblioteca no depende de estrategias en produccion.
// Reutilizar enlaces y reglas reales solo en las regresiones de estrategia.
#[cfg(test)]
extern crate self as cam_libre_visor;
#[cfg(test)]
#[path = "strategies/parallel/links.rs"]
mod links;
#[cfg(test)]
#[path = "strategies/parallel/validation.rs"]
mod parallel_validation_test;

#[cfg(test)]
#[path = "../tests/diagnostics/diagnostico_envolvente_monotona.rs"]
mod diagnostico_envolvente_monotona;
