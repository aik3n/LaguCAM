//! Benchmark optativo del desbaste sintetico, sin alterar el motor de produccion.
use super::{
    fixtures::Fixture,
    geometry::{RoughingWorkPlan, compute_bvh, compute_zgrid},
    protection::{assert_case, params},
    spans::LateralPlan,
};
use crate::{
    cam_geometry_cache::{CachedSource, prepare_bvh, prepare_zgrid},
    task_progress::PhaseProgress,
};
use cam_libre_visor::cam_geometry::service::ContactEngineLimits;
use std::{path::Path, sync::atomic::AtomicBool};

const MIB: usize = 1024 * 1024;
const BUDGET: usize = 128 * MIB;
const GRID_STEP: f64 = 0.25;
const REPEATS: usize = 3;
const PHASES: &[&str] = &[
    "recursos",
    "geometria",
    "contactos",
    "pasadas",
    "validacion",
];

#[derive(Clone, Copy, Debug)]
enum Engine {
    Bvh,
    ZGrid,
}

#[derive(Clone, Copy, Debug)]
struct Sample {
    phases: [f64; 5],
    queries: usize,
    row_levels: usize,
    workspace_estimate: usize,
    geometry_budget: usize,
    index_bytes: usize,
    // BVH contabiliza limites de cache y temporales; no es RSS real.
    bvh_accounted_bytes: Option<usize>,
    grid_bytes: Option<usize>,
    kernel_budget: Option<usize>,
}

fn run(
    file: &Path,
    fixture: Fixture,
    along_x: bool,
    engine: Engine,
    cached: Option<CachedSource>,
    cancel: &AtomicBool,
) -> (LateralPlan, CachedSource, Sample) {
    let expect_hit = cached.is_some();
    let phases = PhaseProgress::new(PHASES);
    let work = RoughingWorkPlan::new(params(fixture, along_x), BUDGET, cancel).unwrap();
    let budget = work.geometry_budget(BUDGET).unwrap();
    let (queries, row_levels) = work.counts();
    let mut sample = Sample {
        phases: [0.0; 5],
        queries,
        row_levels,
        workspace_estimate: BUDGET - budget,
        geometry_budget: budget,
        index_bytes: 0,
        bvh_accounted_bytes: None,
        grid_bytes: None,
        kernel_budget: None,
    };
    phases.advance(1);
    let (plan, cache) = match engine {
        Engine::Bvh => {
            let limits = ContactEngineLimits {
                max_triangles: u32::MAX as usize,
                max_accounted_bytes: budget,
                cache_bytes: 8 * MIB,
            };
            let (mut solver, report, hit) =
                prepare_bvh(file, limits, None, cancel, cached).unwrap();
            assert_eq!(hit, expect_hit);
            sample.index_bytes = report.memory.index_capacity_bytes;
            sample.bvh_accounted_bytes = Some(report.memory.accounted_bytes);
            assert!(report.memory.accounted_bytes <= budget);
            phases.advance(2);
            let result = compute_bvh(&mut solver, &work, cancel, Some(&phases)).unwrap();
            solver.release_read_cache();
            (result, CachedSource::Bvh(solver, report))
        }
        Engine::ZGrid => {
            let available = budget.checked_sub(16 * MIB).unwrap();
            let grid_budget = available / 2;
            let (source, hit, _) =
                prepare_zgrid(file, GRID_STEP, grid_budget, None, cancel, 1, cached).unwrap();
            assert_eq!(hit, expect_hit);
            let bytes = source.grid().bytes();
            assert!(bytes <= grid_budget);
            let kernel_budget = available.checked_sub(bytes).unwrap();
            sample.grid_bytes = Some(bytes);
            sample.kernel_budget = Some(kernel_budget);
            phases.advance(2);
            let result =
                compute_zgrid(source.grid(), &work, kernel_budget, cancel, Some(&phases)).unwrap();
            source.check_source().unwrap();
            (result, CachedSource::Grid(source))
        }
    };
    phases.advance(5);
    let snapshot = phases.snapshot();
    assert_eq!(snapshot.active_index(), None);
    sample.phases = std::array::from_fn(|i| snapshot.completed_seconds(i).unwrap());
    (plan, cache, sample)
}

fn median(mut v: [f64; REPEATS]) -> f64 {
    v.sort_by(f64::total_cmp);
    v[REPEATS / 2]
}

fn report(
    fixture: Fixture,
    along_x: bool,
    engine: Engine,
    mode: &str,
    samples: &[Sample; REPEATS],
) {
    let phase: [f64; 5] = std::array::from_fn(|i| median(samples.map(|s| s.phases[i])));
    let total = median(samples.map(|s| s.phases.iter().sum::<f64>()));
    let queries = samples[0].queries;
    let rate = if phase[2] > 0.0 {
        queries as f64 / phase[2]
    } else {
        0.0
    };
    eprintln!(
        "[ROUGHING BENCH MEDIAN] fixture={fixture:?} along_x={along_x} engine={engine:?} mode={mode} repeats={REPEATS} total_s={total:.6} resources_s={:.6} geometry_s={:.6} contacts_s={:.6} planning_s={:.6} validation_finalize_s={:.6} queries={queries} row_levels={} queries_per_s={rate:.3} workspace_estimate_bytes={} geometry_budget_bytes={} bvh_index_bytes={} bvh_accounted_bytes={:?} grid_bytes={:?} kernel_budget_bytes={:?}",
        phase[0],
        phase[1],
        phase[2],
        phase[3],
        phase[4],
        samples[0].row_levels,
        samples[0].workspace_estimate,
        samples[0].geometry_budget,
        samples[0].index_bytes,
        samples[0].bvh_accounted_bytes,
        samples[0].grid_bytes,
        samples[0].kernel_budget,
    );
    for (i, sample) in samples.iter().enumerate() {
        eprintln!(
            "[ROUGHING BENCH RAW] fixture={fixture:?} along_x={along_x} engine={engine:?} mode={mode} repeat={} phases_s={:?}",
            i + 1,
            sample.phases,
        );
    }
}

#[test]
#[ignore = "Benchmark optativo; ejecutar con cargo test --release --bin cam-libre-visor roughing_benchmark -- --ignored --nocapture --test-threads=1"]
fn roughing_benchmark() {
    assert!(
        !cfg!(debug_assertions),
        "Ejecutar el benchmark con --release"
    );
    eprintln!(
        "[ROUGHING BENCH CONFIG] version={} os={} arch={} logical_cpus={} repeats={REPEATS} workers=1 total_budget_bytes={BUDGET} stock_mm=24x24x12 diameter_mm=2 allowance_mm=0 longitudinal_mm=0.5 lateral_mm=1 stepdown_mm=3 bottom_z_mm=3 gap_mm=0.5 approach_mm=2 clearance_mm=5 zigzag=true grid_step_mm={GRID_STEP}",
        env!("CARGO_PKG_VERSION"),
        std::env::consts::OS,
        std::env::consts::ARCH,
        std::thread::available_parallelism().map_or(1, |n| n.get()),
    );
    let cancel = AtomicBool::new(false);
    for fixture in Fixture::ALL {
        let file = fixture.write_stl().unwrap();
        for along_x in [true, false] {
            for engine in [Engine::Bvh, Engine::ZGrid] {
                let mut reference: Option<LateralPlan> = None;
                let mut cold_samples = Vec::with_capacity(REPEATS);
                let mut warm_samples = Vec::with_capacity(REPEATS);
                for _ in 0..REPEATS {
                    let (cold, cache, cold_sample) =
                        run(file.path(), fixture, along_x, engine, None, &cancel);
                    let (warm, cache, warm_sample) =
                        run(file.path(), fixture, along_x, engine, Some(cache), &cancel);
                    drop(cache);
                    assert_eq!(cold.path, warm.path);
                    assert_eq!(cold.validation, warm.validation);
                    assert_eq!(cold.skipped_interior, warm.skipped_interior);
                    if let Some(baseline) = &reference {
                        assert_eq!(baseline.path, cold.path);
                        assert_eq!(baseline.validation, cold.validation);
                        assert_eq!(baseline.skipped_interior, cold.skipped_interior);
                    } else {
                        reference = Some(cold);
                    }
                    cold_samples.push(cold_sample);
                    warm_samples.push(warm_sample);
                }
                let reference = reference.as_ref().unwrap();
                let label = match engine {
                    Engine::Bvh => "BVH",
                    Engine::ZGrid => "Z-grid",
                };
                // Fuera de las fases medidas: oraculo, cobertura y metricas.
                assert_case(fixture, along_x, label, reference);
                let cold: [Sample; REPEATS] = cold_samples.try_into().unwrap();
                let warm: [Sample; REPEATS] = warm_samples.try_into().unwrap();
                report(fixture, along_x, engine, "new_index", &cold);
                report(fixture, along_x, engine, "reused_index", &warm);
            }
        }
    }
}
