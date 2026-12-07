//! Desbaste por niveles Z.

#[cfg(test)]
mod benchmark;
#[allow(dead_code, reason = "D6: campo aun no conectado a las trayectorias")]
mod contact_field;
pub(crate) mod editor;
#[cfg(test)]
mod fixtures;
mod geometry;
#[cfg(test)]
mod integration;
pub(crate) mod job;
mod layers;
#[cfg(test)]
mod metrics;
pub(crate) mod params;
#[cfg(test)]
mod protection;
pub(crate) mod result;
mod spans;
