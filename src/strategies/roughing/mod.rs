//! Desbaste por niveles Z.

#[cfg(test)]
mod benchmark;
#[allow(dead_code, reason = "D6: campo aun no conectado a las trayectorias")]
mod contact_field;
#[allow(dead_code, reason = "D6: grafo aun no conectado a las trayectorias")]
mod contour_graph;
mod contour_job;
#[allow(dead_code, reason = "D6: enlaces aun no conectados a las trayectorias")]
mod contour_links;
#[allow(
    dead_code,
    reason = "D6: contornos aun no conectados a las trayectorias"
)]
mod contours;
pub(crate) mod editor;
#[allow(
    dead_code,
    reason = "D6: entradas aun no conectadas a las trayectorias"
)]
mod entry;
mod exterior_access;
#[cfg(test)]
mod fixtures;
mod geometry;
#[allow(dead_code, reason = "D6: helices aun no conectadas a las trayectorias")]
mod helix_entry;
#[cfg(test)]
mod integration;
#[allow(
    dead_code,
    reason = "D6: accesibilidad interior aun no conectada a las trayectorias"
)]
mod interior_access;
#[allow(
    dead_code,
    reason = "D6: vaciado interior aun no conectado a las trayectorias"
)]
mod interior_pocket;
pub(crate) mod job;
mod layers;
#[allow(
    dead_code,
    reason = "D6: integracion experimental aun sin adaptador operativo"
)]
mod level_integration;
#[allow(dead_code, reason = "D6: material aun no conectado a las trayectorias")]
mod material;
#[cfg(test)]
mod metrics;
#[allow(
    dead_code,
    reason = "D6: adaptador experimental; metodos de ensayo y diagnostico"
)]
mod operational;
pub(crate) mod params;
#[allow(
    dead_code,
    reason = "D6: operaciones vectoriales aun no conectadas a las trayectorias"
)]
mod polygons;
#[cfg(test)]
mod protection;
#[allow(dead_code, reason = "D6: rampas aun no conectadas a las trayectorias")]
mod ramp_entry;
#[allow(
    dead_code,
    reason = "D6: regiones aun no conectadas a las trayectorias"
)]
mod regions;
#[allow(
    dead_code,
    reason = "D6: residuos aun no conectados a las trayectorias"
)]
mod residuals;
pub(crate) mod result;
mod spans;
#[allow(
    dead_code,
    reason = "D6: barridos aun no conectados a las trayectorias"
)]
mod sweep;
#[allow(
    dead_code,
    reason = "D6: topologia aun no conectada a las trayectorias"
)]
mod topology;
