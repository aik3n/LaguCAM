//! Adaptadores de desbaste plano sobre geometria BVH o Z-grid ya preparada.
//! Sin UI, cache de proyecto, postprocesado ni simulacion.
use super::{
    layers::LevelPlan,
    spans::{LateralPlan, MOVES_PER_ROW_LEVEL, build_flat_row, movement_capacity, plan_lateral},
};
use cam_libre_visor::cam_geometry::contact_solver::{ContactQuery, ContactSolver, CutterGeometry};
use cam_libre_visor::cam_geometry::zgrid::{Grid, PhaseBank};
use std::sync::atomic::{AtomicBool, Ordering};

#[derive(Clone, Copy)]
pub(crate) struct RoughingBvhParams {
    pub(crate) stock_min: [f64; 3],
    pub(crate) stock_max: [f64; 3],
    pub(crate) model_top: f64,
    pub(crate) bottom_z: f64,
    pub(crate) diameter: f64,
    pub(crate) allowance: f64,
    pub(crate) longitudinal_step: f64,
    pub(crate) lateral_step: f64,
    pub(crate) stepdown: f64,
    pub(crate) gap: f64,
    pub(crate) approach_mm: f64,
    pub(crate) clearance_mm: f64,
    pub(crate) along_x: bool,
    pub(crate) zigzag: bool,
}

const MIN_GEOMETRY_BYTES: usize = 32 * 1024 * 1024;
const WORKSPACE_MARGIN_BYTES: usize = 64 * 1024 * 1024;
// Contabilizar los dos buffers de movimientos durante el crecimiento.
const MOVE_SLOT_BYTES: usize =
    2 * std::mem::size_of::<cam_libre_visor::toolpath_links::PlannedMove>();

fn intervals(lo: f64, hi: f64, step: f64) -> Result<usize, String> {
    let n = ((hi - lo) / step).ceil().max(1.0);
    if !lo.is_finite()
        || !hi.is_finite()
        || lo >= hi
        || !step.is_finite()
        || step <= 0.0
        || !(hi - lo).is_finite()
        || !n.is_finite()
        // El indice y el denominador deben ser representables exactamente en f64.
        // Ademas debe poder existir el Vec de n+1 coordenadas.
        || n > ((1_u64 << 53) - 1) as f64
        || n >= (isize::MAX as usize / std::mem::size_of::<f64>()) as f64
    {
        return Err("Dominio o resolucion de desbaste invalido".into());
    }
    Ok(n as usize)
}

fn coordinates(lo: f64, hi: f64, n: usize) -> Result<Vec<f64>, String> {
    let mut result = Vec::new();
    let count = n.checked_add(1).ok_or("Coordenadas fuera de rango")?;
    if n == 0 {
        return Err("Dominio sin intervalos".into());
    }
    result.try_reserve_exact(count).map_err(|e| e.to_string())?;
    for i in 0..=n {
        let x = if i == n {
            hi
        } else {
            lo + (hi - lo) * (i as f64 / n as f64)
        };
        if !x.is_finite() || result.last().is_some_and(|p| *p >= x) {
            return Err("Resolucion de coordenadas insuficiente".into());
        }
        result.push(x);
    }
    Ok(result)
}

/// Recuento y presupuesto del dominio, calculados una sola vez antes de reservar.
/// Conserva los parametros junto con sus recuentos para impedir discrepancias.
/// La estimacion contabiliza payload y temporales; no es una garantia de RSS.
#[derive(Clone, Copy)]
pub(crate) struct RoughingWorkPlan {
    params: RoughingBvhParams,
    levels: LevelPlan,
    lo: f64,
    hi: f64,
    across: usize,
    nx: usize,
    ny: usize,
    workspace_bytes: usize,
}

impl RoughingWorkPlan {
    pub(crate) fn new(
        p: RoughingBvhParams,
        total: usize,
        cancelled: &AtomicBool,
    ) -> Result<Self, String> {
        check_cancelled(cancelled)?;
        let axis = if p.along_x { 0 } else { 1 };
        let across = 1 - axis;
        let margin = (p.diameter * 0.5 + p.gap).next_up();
        let lo = (p.stock_min[axis] - margin).next_down();
        let hi = (p.stock_max[axis] + margin).next_up();
        let nx = intervals(lo, hi, p.longitudinal_step)?;
        let ny = intervals(p.stock_min[across], p.stock_max[across], p.lateral_step)?;
        let x_points = nx.checked_add(1).ok_or("Coordenadas X/Y fuera de rango")?;
        let row_count = ny.checked_add(1).ok_or("Numero de filas fuera de rango")?;
        let queries = nx
            .checked_mul(row_count)
            .ok_or("Consultas de desbaste fuera de rango")?;
        let coord_bytes = x_points
            .checked_add(row_count)
            .and_then(|n| n.checked_mul(std::mem::size_of::<f64>()))
            .ok_or("Memoria de coordenadas fuera de rango")?;
        let contact_bytes = queries
            .checked_mul(std::mem::size_of::<Option<f64>>())
            .ok_or("Memoria de contactos fuera de rango")?;
        let row_bytes = row_count
            .checked_mul(std::mem::size_of::<super::spans::RowBounds<'_>>())
            .ok_or("Memoria de filas fuera de rango")?;
        // Una clasificacion a la vez: spans puede crecer geometricamente hasta
        // ceil(nx/2). Contar simultaneamente buffer antiguo y nuevo, y 2 tramos accesibles.
        let scratch_bytes = nx
            .div_ceil(2)
            .checked_mul(2)
            .and_then(|n| n.checked_add(2))
            .and_then(|n| n.checked_mul(std::mem::size_of::<[f64; 2]>()))
            .ok_or("Memoria de clasificacion fuera de rango")?;
        let base_bytes = coord_bytes
            .checked_add(contact_bytes)
            .and_then(|n| n.checked_add(row_bytes))
            .and_then(|n| n.checked_add(scratch_bytes))
            .and_then(|n| n.checked_add(WORKSPACE_MARGIN_BYTES))
            .ok_or("Memoria de desbaste fuera de rango")?;
        let available_moves = total
            .min(isize::MAX as usize)
            .checked_sub(base_bytes)
            .and_then(|n| n.checked_sub(MIN_GEOMETRY_BYTES))
            .ok_or("Presupuesto insuficiente para filas y geometria de desbaste")?;
        // Como maximo dos tramos por fila/nivel, seis plazas por tramo
        // (incluidos enlaces), mas la retirada final. No se asigna aqui.
        let per_level = row_count
            .checked_mul(MOVES_PER_ROW_LEVEL)
            .ok_or("Movimientos por nivel fuera de rango")?;
        let slots = available_moves / MOVE_SLOT_BYTES;
        let max_levels = slots
            .checked_sub(1)
            .ok_or("Presupuesto insuficiente para movimientos de desbaste")?
            / per_level;
        let levels = LevelPlan::new(
            p.stock_max[2],
            p.bottom_z,
            p.stepdown,
            max_levels,
            cancelled,
        )
        .map_err(|e| match e {
            super::layers::LayerError::TooManyLevels => {
                "Presupuesto o rango numerico insuficiente para los niveles de desbaste".to_owned()
            }
            super::layers::LayerError::Cancelled => "Calculo cancelado".to_owned(),
            _ => format!("Niveles de desbaste: {e:?}"),
        })?;
        let moves = movement_capacity(row_count, levels.len())?;
        let move_bytes = moves
            .checked_mul(MOVE_SLOT_BYTES)
            .ok_or("Memoria de movimientos fuera de rango")?;
        let workspace_bytes = base_bytes
            .checked_add(move_bytes)
            .filter(|n| *n <= isize::MAX as usize)
            .ok_or("Memoria de desbaste fuera de rango")?;
        if workspace_bytes > total.min(isize::MAX as usize) - MIN_GEOMETRY_BYTES {
            return Err("Presupuesto insuficiente para movimientos de desbaste".into());
        }
        Ok(Self {
            params: p,
            levels,
            lo,
            hi,
            across,
            nx,
            ny,
            workspace_bytes,
        })
    }

    /// Ambos productos fueron comprobados al construir el plan de recursos.
    pub(crate) fn counts(&self) -> (usize, usize) {
        (self.nx * (self.ny + 1), (self.ny + 1) * self.levels.len())
    }

    pub(crate) fn geometry_budget(&self, total: usize) -> Result<usize, String> {
        let budget = total
            .checked_sub(self.workspace_bytes)
            .ok_or("Presupuesto insuficiente para las trayectorias de desbaste")?;
        if budget < MIN_GEOMETRY_BYTES {
            return Err("Presupuesto insuficiente para la geometria de desbaste".into());
        }
        Ok(budget)
    }
}

fn check_cancelled(cancelled: &AtomicBool) -> Result<(), String> {
    if cancelled.load(Ordering::Relaxed) {
        Err("Calculo cancelado".into())
    } else {
        Ok(())
    }
}

/// El solver debe corresponder al STL original en coordenadas modelo.
/// No crea otro indice ni usa la malla de visualizacion.
#[allow(dead_code, reason = "Pendiente de integrar en el trabajo CAM")]
pub(crate) fn compute_bvh(
    solver: &mut ContactSolver,
    work: &RoughingWorkPlan,
    cancelled: &AtomicBool,
    phases: Option<&crate::task_progress::PhaseProgress>,
) -> Result<LateralPlan, String> {
    compute_with_query(work, cancelled, phases, |q, _| {
        solver
            .solve(q, cancelled)
            .map(|h| h.tip_z_model)
            .map_err(|e| e.to_string())
    })
}

/// Una sola matriz de fases para el mayor diametro de envolvente real de la fila.
/// El presupuesto cubre exclusivamente las matrices; el Grid ya esta preparado.
#[allow(dead_code, reason = "Pendiente de integrar en el trabajo CAM")]
pub(crate) fn compute_zgrid(
    grid: &Grid,
    work: &RoughingWorkPlan,
    kernel_budget: usize,
    cancelled: &AtomicBool,
    phases: Option<&crate::task_progress::PhaseProgress>,
) -> Result<LateralPlan, String> {
    let mut bank = None;
    let p = &work.params;
    compute_with_query(work, cancelled, phases, |q, max_diameter| {
        check_cancelled(cancelled)?;
        let CutterGeometry::Flat { diameter_model } = q.cutter else {
            return Err("Envolvente no plana".into());
        };
        if diameter_model > max_diameter || q.allowance_model != p.allowance {
            return Err("Envolvente fuera del kernel conservador".into());
        }
        if bank.is_none() {
            bank = Some(PhaseBank::with_allowance(
                CutterGeometry::Flat {
                    diameter_model: max_diameter,
                },
                grid.step(),
                kernel_budget,
                p.allowance,
            )?);
        }
        check_cancelled(cancelled)?;
        grid.query(bank.as_ref().unwrap(), q.x_model, q.y_model)
    })
}

fn compute_with_query(
    work: &RoughingWorkPlan,
    cancelled: &AtomicBool,
    phases: Option<&crate::task_progress::PhaseProgress>,
    mut query: impl FnMut(ContactQuery, f64) -> Result<Option<f64>, String>,
) -> Result<LateralPlan, String> {
    check_cancelled(cancelled)?;
    let p = &work.params;
    let levels = work.levels;
    if p.stock_min
        .iter()
        .zip(p.stock_max)
        .any(|(a, b)| !a.is_finite() || !b.is_finite() || *a >= b)
        || !p.model_top.is_finite()
        || !p.bottom_z.is_finite()
        || p.bottom_z < p.stock_min[2]
        || p.bottom_z > p.stock_max[2]
        || !p.diameter.is_finite()
        || p.diameter * 0.5 <= 0.0
        || !p.allowance.is_finite()
        || p.allowance < 0.0
        || !p.gap.is_finite()
        || p.gap <= 0.0
        || !p.lateral_step.is_finite()
        || p.lateral_step <= 0.0
        || p.lateral_step > p.diameter
        || !p.approach_mm.is_finite()
        || p.approach_mm <= 0.0
        || !p.clearance_mm.is_finite()
        || p.clearance_mm <= p.approach_mm
        || p.clearance_mm > 1_000_000.0
    {
        return Err("Parametros geometricos de desbaste invalidos".into());
    }
    if !levels.matches(p.stock_max[2], p.bottom_z, p.stepdown) {
        return Err("Plan de niveles incompatible con el desbaste".into());
    }
    let positions = coordinates(work.lo, work.hi, work.nx)?;
    // Mismo redondeo hacia fuera que build_flat_row. El adaptador verifica
    // cada diametro solicitado contra este maximo antes de consultar el grid.
    let max_diameter = positions
        .windows(2)
        .map(|pair| {
            let mid = pair[0].midpoint(pair[1]);
            let half = (mid - pair[0]).max(pair[1] - mid).next_up();
            (p.diameter + (2.0 * half).next_up()).next_up()
        })
        .fold(0.0_f64, f64::max);
    if !max_diameter.is_finite() || max_diameter <= 0.0 {
        return Err("Diametro de envolvente fuera de rango".into());
    }
    let across = work.across;
    let transverse = coordinates(p.stock_min[across], p.stock_max[across], work.ny)?;
    let mut rows = Vec::new();
    rows.try_reserve_exact(transverse.len())
        .map_err(|e| e.to_string())?;
    let (query_total, _) = work.counts();
    let mut query_done = 0usize;
    if let Some(phases) = phases {
        phases.begin_measurement(2, query_total);
    }
    for t in transverse {
        check_cancelled(cancelled)?;
        rows.push(build_flat_row(
            &positions,
            t,
            p.along_x,
            p.diameter,
            p.allowance,
            |q| {
                check_cancelled(cancelled)?;
                let bound = query(q, max_diameter)?;
                query_done += 1;
                if (query_done % 256 == 0 || query_done == query_total)
                    && let Some(phases) = phases
                {
                    phases.measure_done(2, query_done);
                }
                Ok(bound)
            },
        )?);
    }
    check_cancelled(cancelled)?;
    if let Some(phases) = phases {
        phases.advance(3);
    }
    let result = plan_lateral(
        &rows,
        p.stock_min,
        p.stock_max,
        p.model_top,
        levels,
        p.gap,
        p.approach_mm,
        p.clearance_mm,
        p.zigzag,
        phases,
        &|| check_cancelled(cancelled),
    )?;
    check_cancelled(cancelled)?;
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;
    use cam_libre_visor::cam_geometry::service::ContactEngineLimits;
    use cam_libre_visor::toolpath_links::PlannedMoveKind as K;
    struct TempStl(std::path::PathBuf);
    impl Drop for TempStl {
        fn drop(&mut self) {
            let _ = std::fs::remove_file(&self.0);
        }
    }
    fn strip() -> TempStl {
        // Estrecha superficie horizontal en x=5..5.1, y=-2..12, z=0.
        let a = [5.0_f32, -2., 0.];
        let b = [5.1_f32, -2., 0.];
        let c = [5.1_f32, 12., 0.];
        let d = [5.0_f32, 12., 0.];
        let mut bytes = vec![0u8; 80];
        bytes.extend(2u32.to_le_bytes());
        for tri in [[a, b, c], [a, c, d]] {
            for v in [[0.0_f32, 0., 1.], tri[0], tri[1], tri[2]] {
                for x in v {
                    bytes.extend(x.to_le_bytes());
                }
            }
            bytes.extend(0u16.to_le_bytes());
        }
        let file = TempStl(
            std::env::temp_dir().join(format!("lagucam-roughing-{}.stl", uuid::Uuid::new_v4())),
        );
        std::fs::write(&file.0, bytes).unwrap();
        file
    }
    fn params() -> RoughingBvhParams {
        RoughingBvhParams {
            stock_min: [0., 0., -10.],
            stock_max: [10., 10., 0.],
            model_top: 0.,
            bottom_z: -10.,
            diameter: 1.,
            allowance: 0.,
            longitudinal_step: 2.,
            lateral_step: 1.,
            stepdown: 5.,
            gap: 0.5,
            approach_mm: 2.,
            clearance_mm: 5.,
            along_x: true,
            zigzag: true,
        }
    }
    #[test]
    fn shared_bvh_preparation_reuses_index_and_preserves_roughing_result() {
        use crate::cam_geometry_cache::{CachedSource, prepare_bvh};
        use cam_libre_visor::cam_geometry::service::ContactEngineError;
        let file = strip();
        let cancel = AtomicBool::new(false);
        let limits = ContactEngineLimits {
            max_triangles: 100,
            max_accounted_bytes: 64 * 1024 * 1024,
            cache_bytes: 8 * 1024 * 1024,
        };
        let (mut solver, report, hit) = prepare_bvh(&file.0, limits, None, &cancel, None).unwrap();
        assert!(!hit);
        let work = RoughingWorkPlan::new(params(), isize::MAX as usize, &cancel).unwrap();
        let cold = compute_bvh(&mut solver, &work, &cancel, None).unwrap();
        solver.release_read_cache();
        let new_limits = ContactEngineLimits {
            cache_bytes: 32 * 1024 * 1024,
            ..limits
        };
        let (mut solver, reused_report, hit) = prepare_bvh(
            &file.0,
            new_limits,
            None,
            &cancel,
            Some(CachedSource::Bvh(solver, report)),
        )
        .unwrap();
        assert!(hit);
        assert_eq!(report.triangles, reused_report.triangles);
        assert_eq!(report.nodes, reused_report.nodes);
        let warm = compute_bvh(&mut solver, &work, &cancel, None).unwrap();
        assert_eq!(cold.path, warm.path);
        assert_eq!(cold.validation, warm.validation);
        assert_eq!(cold.skipped_interior, warm.skipped_interior);
        solver.release_read_cache();
        cancel.store(true, Ordering::Relaxed);
        assert!(matches!(
            prepare_bvh(
                &file.0,
                new_limits,
                None,
                &cancel,
                Some(CachedSource::Bvh(solver, reused_report))
            ),
            Err(ContactEngineError::Cancelled)
        ));
        assert!(matches!(
            prepare_bvh(&file.0, limits, None, &cancel, None),
            Err(ContactEngineError::Cancelled)
        ));
    }

    #[test]
    fn real_bvh_strip_blocks_crossing_between_samples() {
        let file = strip();
        let cancel = AtomicBool::new(false);
        let limits = ContactEngineLimits {
            max_triangles: 100,
            max_accounted_bytes: 2_000_000,
            cache_bytes: 50 * 1024,
        };
        let (mut solver, _) = ContactSolver::open_stl(&file.0, limits, &cancel).unwrap();
        let p = params();
        let work = RoughingWorkPlan::new(p, isize::MAX as usize, &cancel).unwrap();
        let result = compute_bvh(&mut solver, &work, &cancel, None).unwrap();
        let mut wrong = work;
        wrong.levels =
            LevelPlan::new(p.stock_max[2], p.bottom_z, p.stepdown * 2.0, 100, &cancel).unwrap();
        assert!(compute_bvh(&mut solver, &wrong, &cancel, None).is_err());
        let cuts: Vec<_> = result
            .path
            .moves
            .iter()
            .filter(|m| m.kind == K::Cutting)
            .collect();
        assert!(!cuts.is_empty());
        assert!(cuts.iter().any(|m| m.from[0] < 0.));
        assert!(cuts.iter().any(|m| m.from[0] > 10.));
        for m in cuts {
            assert!(m.from[0].max(m.to[0]) <= 4.5 || m.from[0].min(m.to[0]) >= 5.6);
            assert!(m.from[2] == -5. || m.from[2] == -10.);
        }
        cancel.store(true, Ordering::Relaxed);
        assert!(compute_bvh(&mut solver, &work, &cancel, None).is_err());
    }
    #[test]
    fn shared_zgrid_preparation_reuses_grid_and_preserves_roughing_result() {
        use crate::cam_geometry_cache::{CachedSource, grid_cache_fits, prepare_zgrid};
        let file = strip();
        let cancel = AtomicBool::new(false);
        let grid_budget = 16 * 1024 * 1024;
        let kernel_budget = 32 * 1024 * 1024;
        let (source, hit, diagnostics) =
            prepare_zgrid(&file.0, 0.25, grid_budget, None, &cancel, 1, None).unwrap();
        assert!(!hit);
        assert!(diagnostics.contains("cache=miss"));
        let work = RoughingWorkPlan::new(params(), isize::MAX as usize, &cancel).unwrap();
        let cold = compute_zgrid(source.grid(), &work, kernel_budget, &cancel, None).unwrap();
        let bytes = source.grid().bytes();
        assert!(bytes > 0);
        let cached = CachedSource::Grid(source);
        assert!(grid_cache_fits(&cached, grid_budget));
        assert!(!grid_cache_fits(&cached, bytes - 1));
        let (source, hit, diagnostics) =
            prepare_zgrid(&file.0, 0.25, grid_budget, None, &cancel, 2, Some(cached)).unwrap();
        assert!(hit);
        assert!(diagnostics.contains("cache=hit"));
        assert_eq!(source.grid().bytes(), bytes);
        let warm = compute_zgrid(source.grid(), &work, kernel_budget, &cancel, None).unwrap();
        assert_eq!(cold.path, warm.path);
        assert_eq!(cold.validation, warm.validation);
        assert_eq!(cold.skipped_interior, warm.skipped_interior);
        let (fresh, hit, diagnostics) =
            prepare_zgrid(&file.0, 0.25, grid_budget, None, &cancel, 2, None).unwrap();
        assert!(!hit);
        assert!(diagnostics.contains("cache=miss"));
        let parallel = compute_zgrid(fresh.grid(), &work, kernel_budget, &cancel, None).unwrap();
        assert_eq!(cold.path, parallel.path);
        assert_eq!(cold.validation, parallel.validation);
        assert_eq!(cold.skipped_interior, parallel.skipped_interior);
        drop(fresh);
        cancel.store(true, Ordering::Relaxed);
        assert!(
            prepare_zgrid(
                &file.0,
                0.25,
                grid_budget,
                None,
                &cancel,
                1,
                Some(CachedSource::Grid(source)),
            )
            .is_err()
        );
        assert!(prepare_zgrid(&file.0, 0.25, grid_budget, None, &cancel, 1, None).is_err());
    }

    #[test]
    fn real_zgrid_strip_blocks_crossing_and_stays_within_bvh_cuts() {
        use cam_libre_visor::cam_geometry::zgrid::GridSource;
        let file = strip();
        let cancel = AtomicBool::new(false);
        let source = GridSource::open(&file.0, 0.25, 16 * 1024 * 1024, None, &cancel).unwrap();
        let p = params();
        let work = RoughingWorkPlan::new(p, isize::MAX as usize, &cancel).unwrap();
        let result = compute_zgrid(source.grid(), &work, 32 * 1024 * 1024, &cancel, None).unwrap();
        let cuts: Vec<_> = result
            .path
            .moves
            .iter()
            .filter(|m| m.kind == K::Cutting)
            .collect();
        assert!(!cuts.is_empty());
        assert!(cuts.iter().any(|m| m.from[0] < 0.));
        assert!(cuts.iter().any(|m| m.from[0] > 10.));
        for m in &cuts {
            assert!(m.from[0].max(m.to[0]) <= 4.5 || m.from[0].min(m.to[0]) >= 5.6);
        }
        let limits = ContactEngineLimits {
            max_triangles: 100,
            max_accounted_bytes: 2_000_000,
            cache_bytes: 50 * 1024,
        };
        let (mut solver, _) = ContactSolver::open_stl(&file.0, limits, &cancel).unwrap();
        let reference = compute_bvh(&mut solver, &work, &cancel, None).unwrap();
        for m in cuts {
            assert!(reference.path.moves.iter().any(|r| {
                r.kind == K::Cutting
                    && r.from[1] == m.from[1]
                    && r.from[2] == m.from[2]
                    && r.from[0].min(r.to[0]) <= m.from[0].min(m.to[0])
                    && r.from[0].max(r.to[0]) >= m.from[0].max(m.to[0])
            }));
        }
        assert!(compute_zgrid(source.grid(), &work, 1, &cancel, None).is_err());
        cancel.store(true, Ordering::Relaxed);
        assert!(compute_zgrid(source.grid(), &work, 32 * 1024 * 1024, &cancel, None).is_err());
    }

    #[test]
    fn measured_work_matches_queries_and_preserves_path() {
        let p = params();
        let cancel = AtomicBool::new(false);
        let work = RoughingWorkPlan::new(p, isize::MAX as usize, &cancel).unwrap();
        let phases = crate::task_progress::PhaseProgress::new(&[
            "recursos",
            "geometria",
            "contactos",
            "pasadas",
            "validacion",
        ]);
        phases.advance(1);
        phases.advance(2);
        let mut count = 0usize;
        let measured = compute_with_query(&work, &cancel, Some(&phases), |_, _| {
            count += 1;
            Ok(None)
        })
        .unwrap();
        assert_eq!(count, work.counts().0);
        assert_eq!(work.counts().1, 22);
        assert_eq!(phases.snapshot().active_index(), Some(4));
        assert!(phases.snapshot().completed_seconds(3).is_some());
        let reference = compute_with_query(&work, &cancel, None, |_, _| Ok(None)).unwrap();
        assert_eq!(measured.path, reference.path);
        assert_eq!(measured.validation, reference.validation);
    }

    #[test]
    fn grid_includes_both_edges_and_rejects_excessive_resolution() {
        let n = intervals(-1., 10., 3.).unwrap();
        let points = coordinates(-1., 10., n).unwrap();
        assert_eq!(points[0], -1.);
        assert_eq!(points[n], 10.);
        assert!(points.windows(2).all(|p| p[1] - p[0] <= 3.));
        assert!(intervals(0., 10., 0.).is_err());
        assert_eq!(intervals(0., 1_000_001., 1.).unwrap(), 1_000_001);
        assert!(intervals(0., 10., 1e-30).is_err());
    }
    #[test]
    fn workspace_uses_resource_budget_instead_of_fixed_query_limit() {
        let mut p = params();
        p.longitudinal_step = 0.00001;
        let work = RoughingWorkPlan::new(p, isize::MAX as usize, &AtomicBool::new(false)).unwrap();
        assert!(work.nx > 1_000_000);
        assert!(work.nx.checked_mul(work.ny + 1).unwrap() > 5_000_000);
        assert!(work.geometry_budget(1).is_err());
        assert!(
            work.geometry_budget(work.workspace_bytes + 32 * 1024 * 1024 - 1)
                .is_err()
        );
        assert_eq!(
            work.geometry_budget(work.workspace_bytes + 32 * 1024 * 1024)
                .unwrap(),
            32 * 1024 * 1024
        );
        assert_eq!(work.ny, 10);
        // No se reservan las filas para esta prueba de preflight.
    }

    #[test]
    fn workspace_rejects_overflow_and_insufficient_budget() {
        let cancel = AtomicBool::new(false);
        let mut p = params();
        p.longitudinal_step = 1e-30;
        assert!(RoughingWorkPlan::new(p, isize::MAX as usize, &cancel).is_err());
        let mut p = params();
        p.lateral_step = 0.000001;
        assert!(RoughingWorkPlan::new(p, 128 * 1024 * 1024, &cancel).is_err());
    }

    #[test]
    fn movement_budget_is_checked_before_allocations() {
        let cancel = AtomicBool::new(false);
        let mut p = params();
        p.stepdown = 0.0001;
        let work = RoughingWorkPlan::new(p, isize::MAX as usize, &cancel).unwrap();
        assert!(movement_capacity(work.ny + 1, work.levels.len()).unwrap() > 5_000_000);
        let exact = work.workspace_bytes + MIN_GEOMETRY_BYTES;
        assert!(RoughingWorkPlan::new(p, exact - 1, &cancel).is_err());
        assert_eq!(
            RoughingWorkPlan::new(p, exact, &cancel)
                .unwrap()
                .geometry_budget(exact)
                .unwrap(),
            MIN_GEOMETRY_BYTES
        );
        assert!(movement_capacity(usize::MAX, 2).is_err());
        cancel.store(true, Ordering::Relaxed);
        assert!(RoughingWorkPlan::new(p, exact, &cancel).is_err());
    }

    #[cfg(target_pointer_width = "64")]
    #[test]
    fn row_levels_can_exceed_old_limit_when_budget_permits() {
        let cancel = AtomicBool::new(false);
        let mut p = params();
        p.stepdown = 0.00002;
        let work = RoughingWorkPlan::new(p, isize::MAX as usize, &cancel).unwrap();
        assert!((work.ny + 1) * work.levels.len() > 5_000_000);
        assert!(RoughingWorkPlan::new(p, 128 * 1024 * 1024, &cancel).is_err());
        // Solo preflight, no reservar los vectores gigantes para esta prueba.
    }
}
