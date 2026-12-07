//! Cache de geometria objetivo compartida por los calculos CAM.
//! No contiene material restante, ni trayectorias, ni estado de interfaz.
use crate::project::cam_provenance::CamProvenance;
use cam_libre_visor::cam_geometry::{
    contact_solver::ContactSolver,
    service::{ContactEngineError, ContactEngineLimits, ContactEngineOpenReport},
    stl::GeometryAffine,
    zgrid::GridSource,
};

pub(crate) enum CachedSource {
    Grid(GridSource),
    Bvh(ContactSolver, ContactEngineOpenReport),
}
pub(crate) struct GeometryCache {
    pub(crate) provenance: CamProvenance,
    pub(crate) source: CachedSource,
}

/// Consume solo una geometria con la misma identidad objetivo. El llamante
/// conserva sus comprobaciones de vigencia del STL y de publicacion.
pub(crate) fn take_matching_source(
    cache: &mut Option<GeometryCache>,
    stamp: &CamProvenance,
) -> Option<CachedSource> {
    cache
        .take()
        .filter(|entry| entry.provenance.same_target_geometry(stamp))
        .map(|entry| entry.source)
}

/// Preparacion BVH comun. Cada estrategia aporta su presupuesto y conserva
/// sus comprobaciones de procedencia, trabajadores y calculo de contactos.
/// Una reutilizacion fallida descarta el indice antes de intentar reconstruirlo.
pub(crate) fn prepare_bvh(
    path: &std::path::Path,
    limits: ContactEngineLimits,
    affine: Option<GeometryAffine>,
    cancelled: &std::sync::atomic::AtomicBool,
    cached: Option<CachedSource>,
) -> Result<(ContactSolver, ContactEngineOpenReport, bool), ContactEngineError> {
    use std::sync::atomic::Ordering;
    if cancelled.load(Ordering::Relaxed) {
        return Err(ContactEngineError::Cancelled);
    }
    let reused = match cached {
        Some(CachedSource::Bvh(mut solver, mut report)) => match solver.prepare_reuse(limits) {
            Ok(memory) => {
                report.memory = memory;
                Some((solver, report))
            }
            Err(_) => None,
        },
        _ => None,
    };
    let hit = reused.is_some();
    let (solver, report) = match reused {
        Some(pair) => pair,
        None => match affine {
            Some(matrix) => ContactSolver::open_stl_transformed(path, limits, cancelled, matrix),
            None => ContactSolver::open_stl(path, limits, cancelled),
        }?,
    };
    if cancelled.load(Ordering::Relaxed) {
        return Err(ContactEngineError::Cancelled);
    }
    let diagnostics = format!(
        "[BVH CACHE] cache={} index_bytes={}",
        if hit { "hit" } else { "miss" },
        report.memory.index_capacity_bytes
    );
    eprintln!("{diagnostics}");
    crate::diagnostics::record(&diagnostics);
    Ok((solver, report, hit))
}
