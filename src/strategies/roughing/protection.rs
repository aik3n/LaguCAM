//! Referencias independientes del contacto y de la simulacion CAM.
//! Fresa plana vertical, sobrematerial cero; solo geometrias sinteticas.
use super::{
    fixtures::{Fixture, STOCK_MAX, STOCK_MIN},
    geometry::{RoughingBvhParams, RoughingWorkPlan, compute_bvh, compute_zgrid},
    metrics::PathMetrics,
    spans::LateralPlan,
};
use cam_libre_visor::{
    cam_geometry::{
        contact_solver::ContactSolver, service::ContactEngineLimits, zgrid::GridSource,
    },
    toolpath_links::{PlannedMove, PlannedMoveKind, PlannedToolpath},
};
use std::sync::atomic::AtomicBool;

const RADIUS: f64 = 1.0;
const EPS: f64 = 1e-8;
const LEVELS: [f64; 3] = [9.0, 6.0, 3.0];
const SAMPLE: f64 = 0.5;
const CELLS: usize = 48;
const BUDGET: usize = 128 * 1024 * 1024;

// Rectangulos XY de objetivo estrictamente por encima de la punta.
// La rampa tambien es un rectangulo al intersectarla con un semiespacio Z.
// No usa la malla, el solver, el grid ni las cotas calculadas por la estrategia.
fn forbidden(fixture: Fixture, z: f64) -> Vec<[f64; 4]> {
    let full = [0.0, 0.0, 24.0, 24.0];
    match fixture {
        Fixture::Flat if z < 8.0 => vec![full],
        Fixture::Flat => vec![],
        _ if z < 4.0 => vec![full],
        _ if z >= 12.0 => vec![],
        Fixture::Step => vec![[12.0, 0.0, 24.0, 24.0]],
        Fixture::Ramp => vec![[3.0 * (z - 4.0), 0.0, 24.0, 24.0]],
        Fixture::Island => vec![[8.0, 8.0, 16.0, 16.0]],
        Fixture::Pocket => vec![
            [0.0, 0.0, 8.0, 24.0],
            [16.0, 0.0, 24.0, 24.0],
            [8.0, 0.0, 16.0, 8.0],
            [8.0, 16.0, 16.0, 24.0],
        ],
        Fixture::Channel => vec![[0.0, 0.0, 8.0, 24.0], [12.0, 0.0, 24.0, 24.0]],
    }
}

fn bounds_xy(m: &PlannedMove) -> [f64; 4] {
    [
        m.from[0].min(m.to[0]),
        m.from[1].min(m.to[1]),
        m.from[0].max(m.to[0]),
        m.from[1].max(m.to[1]),
    ]
}

fn rect_distance2(a: [f64; 4], b: [f64; 4]) -> f64 {
    let dx = (a[0] - b[2]).max(b[0] - a[2]).max(0.0);
    let dy = (a[1] - b[3]).max(b[1] - a[3]).max(0.0);
    dx * dx + dy * dy
}

// Bajo la cima del bruto, el algoritmo actual solo produce segmentos
// horizontales paralelos a un eje o verticales. Su caja XY es el segmento
// exacto (no una envolvente aproximada). Rechazar otros movimientos aqui:
// una estrategia futura debera ampliar el oraculo, no omitir su comprobacion.
fn low_segment(m: &PlannedMove) -> Option<([f64; 4], f64)> {
    assert!(m.from.iter().chain(&m.to).all(|x| x.is_finite()));
    let z = m.from[2].min(m.to[2]);
    if z >= STOCK_MAX[2] {
        return None;
    }
    let xy = bounds_xy(m);
    assert!(
        xy[0] == xy[2] || xy[1] == xy[3],
        "Movimiento diagonal bajo bruto: {m:?}"
    );
    assert!(
        m.from[2] == m.to[2] || (xy[0] == xy[2] && xy[1] == xy[3]),
        "Movimiento XYZ no soportado por el oraculo: {m:?}"
    );
    Some((xy, z))
}

fn protected(fixture: Fixture, m: &PlannedMove) -> bool {
    let Some((xy, z)) = low_segment(m) else {
        return true;
    };
    forbidden(fixture, z + EPS)
        .into_iter()
        .all(|region| rect_distance2(xy, region) >= (RADIUS - EPS).powi(2))
}

// Altura restante en un punto por barrido exacto del disco nominal sobre
// los segmentos del banco. Se incluyen entradas, retiradas y travesias;
// no se usa el Heightfield de produccion ni se recorta contra el objetivo.
fn remaining_at(path: &PlannedToolpath, x: f64, y: f64) -> f64 {
    let point = [x, y, x, y];
    path.moves
        .iter()
        .filter_map(low_segment)
        .filter_map(|(xy, z)| (rect_distance2(xy, point) <= RADIUS * RADIUS).then_some(z))
        .fold(STOCK_MAX[2], f64::min)
}

#[derive(Debug)]
struct Coverage {
    eligible: usize,
    reached: usize,
    removed_mm3: f64,
    residual_mm3: f64,
}

// Cobertura puntual de los niveles programados, no accesibilidad global.
// El volumen se estima con cuadratura de puntos medios XY de 0.5 mm.
// El material restante sobre el objetivo puede ser intencional (stepdown).
fn coverage(fixture: Fixture, path: &PlannedToolpath) -> Coverage {
    let mut result = Coverage {
        eligible: 0,
        reached: 0,
        removed_mm3: 0.0,
        residual_mm3: 0.0,
    };
    for iy in 0..CELLS {
        for ix in 0..CELLS {
            let x = (ix as f64 + 0.5) * SAMPLE;
            let y = (iy as f64 + 0.5) * SAMPLE;
            let target = fixture.height_at(x, y).unwrap();
            let remaining = remaining_at(path, x, y);
            assert!(
                remaining + EPS >= target,
                "{fixture:?} ({x},{y}): {remaining} < {target}"
            );
            let required = LEVELS
                .into_iter()
                .filter(|z| *z >= target - EPS)
                .fold(STOCK_MAX[2], f64::min);
            if required < STOCK_MAX[2] {
                result.eligible += 1;
                if remaining <= required + EPS {
                    result.reached += 1;
                }
            }
            result.removed_mm3 += (STOCK_MAX[2] - remaining) * SAMPLE * SAMPLE;
            result.residual_mm3 += (remaining - target) * SAMPLE * SAMPLE;
        }
    }
    assert!(
        (result.removed_mm3 + result.residual_mm3 - (24.0 * 24.0 * 12.0 - fixture.volume())).abs()
            < 1e-6
    );
    result
}

pub(super) fn params(fixture: Fixture, along_x: bool) -> RoughingBvhParams {
    RoughingBvhParams {
        stock_min: STOCK_MIN,
        stock_max: STOCK_MAX,
        model_top: if fixture == Fixture::Flat { 8.0 } else { 12.0 },
        bottom_z: 3.0,
        diameter: RADIUS * 2.0,
        allowance: 0.0,
        longitudinal_step: 0.5,
        lateral_step: 1.0,
        stepdown: 3.0,
        gap: 0.5,
        approach_mm: 2.0,
        clearance_mm: 5.0,
        along_x,
        zigzag: true,
    }
}

pub(super) fn assert_case(fixture: Fixture, along_x: bool, engine: &str, plan: &LateralPlan) {
    assert!(plan.validation.is_structurally_valid());
    for (i, m) in plan.path.moves.iter().enumerate() {
        assert!(
            protected(fixture, m),
            "{engine} {fixture:?} along_x={along_x} move={i}: {m:?}"
        );
    }
    let metrics = PathMetrics::measure(&plan.path);
    assert_eq!(metrics.segment_count(), plan.path.moves.len());
    assert!(metrics.reverse_cut.distance_mm <= metrics.cutting.distance_mm);
    eprintln!(
        "[ROUGHING MOTION] engine={engine} fixture={fixture:?} along_x={along_x} {}",
        metrics.full_text()
    );
    let c = coverage(fixture, &plan.path);
    eprintln!(
        "[ROUGHING COVERAGE] engine={engine} fixture={fixture:?} along_x={along_x} eligible={} reached={} removed_mm3={:.3} residual_mm3={:.3} skipped_interior={}",
        c.eligible, c.reached, c.removed_mm3, c.residual_mm3, plan.skipped_interior
    );
    assert!(c.eligible > 0);
    // Referencias funcionales de zonas amplias, lejos de paredes y limites.
    let witness = match fixture {
        Fixture::Flat => {
            assert_eq!(metrics.reverse_cut.count, 0);
            assert_eq!(c.reached, c.eligible);
            assert_eq!(c.removed_mm3, 24.0 * 24.0 * 3.0);
            Some(([12.0, 12.0], 9.0))
        }
        Fixture::Step => Some(([4.0, 12.0], 6.0)),
        Fixture::Ramp => Some(([2.0, 12.0], 6.0)),
        Fixture::Island => Some(([2.0, 12.0], 6.0)),
        // Limitacion vigente: solo entrada por extremos de fila. Estas
        // expectativas documentan la base y se revisaran al ampliar el acceso.
        Fixture::Pocket => None,
        Fixture::Channel if along_x => None,
        Fixture::Channel => Some(([10.0, 12.0], 6.0)),
    };
    if let Some(([x, y], z)) = witness {
        assert!(c.reached > 0, "{engine} {fixture:?}");
        assert!(
            remaining_at(&plan.path, x, y) <= z + EPS,
            "{engine} {fixture:?} along_x={along_x} witness=({x},{y})"
        );
    } else {
        assert!(plan.skipped_interior > 0, "{engine} {fixture:?}");
        assert_eq!(c.reached, 0);
        assert_eq!(c.removed_mm3, 0.0);
    }
}

#[test]
fn synthetic_protection_and_coverage_bvh_zgrid() {
    let cancel = AtomicBool::new(false);
    let limits = ContactEngineLimits {
        max_triangles: 10_000,
        max_accounted_bytes: BUDGET,
        cache_bytes: 8 * 1024 * 1024,
    };
    for fixture in Fixture::ALL {
        let file = fixture.write_stl().unwrap();
        let (mut solver, _) = ContactSolver::open_stl(file.path(), limits, &cancel).unwrap();
        let source = GridSource::open(file.path(), 0.25, 32 * 1024 * 1024, None, &cancel).unwrap();
        for along_x in [true, false] {
            let work = RoughingWorkPlan::new(params(fixture, along_x), BUDGET, &cancel).unwrap();
            let bvh = compute_bvh(&mut solver, &work, &cancel, None).unwrap();
            let grid =
                compute_zgrid(source.grid(), &work, 32 * 1024 * 1024, &cancel, None).unwrap();
            assert_case(fixture, along_x, "BVH", &bvh);
            assert_case(fixture, along_x, "Z-grid", &grid);
        }
    }
}

#[test]
fn protection_oracle_rejects_crossing_and_detects_remaining_material() {
    let cutting = |from, to| PlannedMove {
        kind: PlannedMoveKind::Cutting,
        from,
        to,
        pass_index: 0,
        feed_mm_min: None,
    };
    let crossing = cutting([2.0, 12.0, 6.0], [22.0, 12.0, 6.0]);
    assert!(!protected(Fixture::Island, &crossing));
    assert!(protected(
        Fixture::Island,
        &cutting([2.0, 12.0, 6.0], [6.0, 12.0, 6.0])
    ));
    assert!(protected(
        Fixture::Island,
        &cutting([2.0, 12.0, 12.0], [22.0, 12.0, 12.0])
    ));
    assert!(!protected(
        Fixture::Ramp,
        &cutting([2.0, 12.0, 6.0], [10.0, 12.0, 6.0])
    ));
    assert!(!protected(
        Fixture::Pocket,
        &cutting([8.5, 12.0, 6.0], [8.5, 12.0, 6.0])
    ));
    let path = PlannedToolpath {
        moves: vec![crossing],
        ..Default::default()
    };
    assert_eq!(remaining_at(&path, 12.0, 12.0), 6.0);
    assert_eq!(remaining_at(&path, 12.0, 14.0), 12.0);
    assert_eq!(remaining_at(&PlannedToolpath::default(), 12.0, 12.0), 12.0);
}

#[test]
fn d6_operational_protection_from_stl_both_engines() {
    use super::{
        contact_field::{FieldPlan, FieldSpec},
        layers::LevelPlan,
        operational::{protection_layers, test_limits},
    };
    let cancel = AtomicBool::new(false);
    let file = Fixture::Flat.write_stl().unwrap();
    let limits = ContactEngineLimits {
        max_triangles: 10_000,
        max_accounted_bytes: BUDGET,
        cache_bytes: 8 * 1024 * 1024,
    };
    let (mut solver, _) = ContactSolver::open_stl(file.path(), limits, &cancel).unwrap();
    let source = GridSource::open(file.path(), 0.125, 32 * 1024 * 1024, None, &cancel).unwrap();
    let spec = FieldSpec {
        min: [0.0; 2],
        max: [24.0; 2],
        max_step: 1.0,
        diameter: 0.1,
        allowance: 0.0,
    };
    let bvh = FieldPlan::new(spec, 1024 * 1024, &cancel)
        .unwrap()
        .compute_bvh(&mut solver, &cancel)
        .unwrap();
    let grid = FieldPlan::new(spec, 1024 * 1024, &cancel)
        .unwrap()
        .compute_zgrid(source.grid(), 32 * 1024 * 1024, &cancel)
        .unwrap();
    let levels = LevelPlan::new(12.0, 6.0, 3.0, 2, &cancel).unwrap();
    for field in [&bvh, &grid] {
        let layers = protection_layers(
            field,
            levels,
            [0.0, 0.0, 24.0, 24.0],
            test_limits(),
            &cancel,
        )
        .unwrap();
        assert!(layers[0].protected().paths().is_empty());
        assert_eq!(layers[1].protected().area_mm2(), 576.0);
        assert!(layers[1].pending().paths().is_empty());
    }
}

#[test]
fn d6_contact_field_protects_complete_cells_bvh_zgrid() {
    use super::contact_field::{ContactField, FieldPlan, FieldSpec};

    let cancel = AtomicBool::new(false);
    let limits = ContactEngineLimits {
        max_triangles: 10_000,
        max_accounted_bytes: BUDGET,
        cache_bytes: 8 * 1024 * 1024,
    };
    for fixture in Fixture::ALL {
        let file = fixture.write_stl().unwrap();
        let (mut solver, _) = ContactSolver::open_stl(file.path(), limits, &cancel).unwrap();
        let source = GridSource::open(file.path(), 0.125, 32 * 1024 * 1024, None, &cancel).unwrap();
        for allowance in [0.0, 0.2] {
            let spec = FieldSpec {
                min: [-2.0; 2],
                max: [26.0; 2],
                max_step: 0.5,
                diameter: RADIUS * 2.0,
                allowance,
            };
            let make_plan = || FieldPlan::new(spec, 1024 * 1024, &cancel).unwrap();
            let first = make_plan().compute_bvh(&mut solver, &cancel).unwrap();
            let second = make_plan().compute_bvh(&mut solver, &cancel).unwrap();
            assert_eq!(first, second, "BVH {fixture:?}");
            let grid = || {
                make_plan()
                    .compute_zgrid(source.grid(), 32 * 1024 * 1024, &cancel)
                    .unwrap()
            };
            let g1 = grid();
            assert_eq!(g1, grid(), "Z-grid {fixture:?}");
            for (engine, field) in [("BVH", &first), ("Z-grid", &g1)] {
                let [nx, ny] = field.dimensions();
                assert_eq!([nx, ny], [56, 56]);
                for z in LEVELS {
                    let admitted_rows =
                        super::regions::AdmissibleRows::extract(field, z, 1024 * 1024, &cancel)
                            .unwrap();
                    use super::topology::{ExteriorSpec, RegionKind, Topology};
                    let topology = Topology::classify(
                        &admitted_rows,
                        ExteriorSpec {
                            min: [STOCK_MIN[0], STOCK_MIN[1]],
                            max: [STOCK_MAX[0], STOCK_MAX[1]],
                            clearance: RADIUS + 0.25,
                        },
                        1024 * 1024,
                        &cancel,
                    )
                    .unwrap();
                    assert_eq!(topology.cell_kind(0, 0), Some(Some(RegionKind::Exterior)));
                    if z == 9.0 {
                        match fixture {
                            Fixture::Pocket => assert_eq!(
                                topology.cell_kind(28, 28),
                                Some(Some(RegionKind::Interior))
                            ),
                            Fixture::Channel if allowance == 0.0 => assert_eq!(
                                topology.cell_kind(24, 28),
                                Some(Some(RegionKind::Exterior))
                            ),
                            Fixture::Flat => assert_eq!(
                                topology.cell_kind(28, 28),
                                Some(Some(RegionKind::Exterior))
                            ),
                            Fixture::Island => assert_eq!(topology.cell_kind(28, 28), Some(None)),
                            _ => {}
                        }
                    }
                    use super::polygons::PolygonSet;
                    let polygons = topology
                        .components()
                        .iter()
                        .enumerate()
                        .map(|(id, c)| {
                            let polygon =
                                PolygonSet::from_component(&topology, id, 100_000, &cancel)
                                    .unwrap();
                            // La rejilla del banco tiene celdas exactas de 0,5 mm.
                            assert_eq!(
                                polygon.area_mm2(),
                                c.cells as f64 * 0.25,
                                "{engine} {fixture:?} Z={z} component={id}"
                            );
                            assert_eq!(
                                polygon,
                                PolygonSet::from_component(&topology, id, 100_000, &cancel)
                                    .unwrap()
                            );
                            assert!(PolygonSet::from_component(&topology, id, 0, &cancel).is_err());
                            polygon
                        })
                        .collect::<Vec<_>>();
                    let regions = forbidden(fixture, z - allowance + EPS);
                    if z == 9.0 {
                        use super::contours::{ContourFamily, ContourLimits};
                        let limits = ContourLimits {
                            levels: 100,
                            vertices: 100_000,
                            row_checks: 1_000_000,
                        };
                        let mut verified = 0usize;
                        for id in 0..topology.components().len() {
                            let family =
                                ContourFamily::generate(&topology, id, 3.0, limits, &cancel)
                                    .unwrap();
                            assert_eq!(family.z, z);
                            use super::contour_graph::{ContourGraph, GraphLimits};
                            let graph = ContourGraph::build(
                                &family,
                                GraphLimits {
                                    nodes: 100_000,
                                    edges: 100_000,
                                    vertices: 100_000,
                                    pair_checks: 1_000_000,
                                },
                                &cancel,
                            )
                            .unwrap();
                            assert_eq!(graph.component, id);
                            use super::contour_links::{Direction, LinkLimits, LinkedContours};
                            let plan = LinkedContours::build(
                                &topology,
                                &family,
                                &graph,
                                Direction::AsGenerated,
                                6.0,
                                LinkLimits {
                                    segments: 200_000,
                                    candidates: 1_000_000,
                                    row_checks: 2_000_000,
                                },
                                &cancel,
                            )
                            .unwrap();
                            let mut seen = vec![0usize; graph.nodes.len()];
                            for chain in &plan.chains {
                                assert!(chain.segments.windows(2).all(|s| s[0].to == s[1].from));
                                for &node in &chain.nodes {
                                    seen[node] += 1;
                                }
                                for s in &chain.segments {
                                    let n = ((s.to[0] - s.from[0]).hypot(s.to[1] - s.from[1]) / 0.1)
                                        .ceil()
                                        .max(1.0)
                                        as usize;
                                    for i in 0..=n {
                                        let t = i as f64 / n as f64;
                                        let x = s.from[0] + (s.to[0] - s.from[0]) * t;
                                        let y = s.from[1] + (s.to[1] - s.from[1]) * t;
                                        assert!(
                                            regions.iter().all(|&r| rect_distance2(
                                                [x, y, x, y],
                                                r
                                            ) >= (RADIUS + allowance
                                                - EPS)
                                                .powi(2)),
                                            "{engine} {fixture:?} Z={z} enlace ({x},{y})"
                                        );
                                    }
                                }
                            }
                            for &node in &plan.rejected {
                                seen[node] += 1;
                            }
                            assert!(seen.iter().all(|&n| n == 1));
                            assert_eq!(graph.z, z);
                            assert_eq!(
                                graph.nodes.len(),
                                family
                                    .levels
                                    .iter()
                                    .map(|l| l.contours.len())
                                    .sum::<usize>()
                            );
                            assert_eq!(
                                graph.nodes.iter().map(|n| n.children).sum::<usize>(),
                                graph.edges.len()
                            );
                            assert_eq!(
                                graph.nodes.iter().map(|n| n.parents).sum::<usize>(),
                                graph.edges.len()
                            );
                            for e in &graph.edges {
                                let (a, b) = (&graph.nodes[e.from], &graph.nodes[e.to]);
                                assert_eq!(a.level + 1, b.level);
                                assert_eq!(a.kind, b.kind);
                            }
                            for level in &family.levels {
                                for c in &level.contours {
                                    if !c.admissible {
                                        continue;
                                    }
                                    verified += 1;
                                    // Oraculo analitico del banco: muestreo independiente
                                    // de puntos sobre cada segmento, no prueba continua.
                                    for (&a, &b) in
                                        c.points.iter().zip(c.points.iter().cycle().skip(1))
                                    {
                                        let n = ((b[0] - a[0]).hypot(b[1] - a[1]) / 0.1)
                                            .ceil()
                                            .max(1.0)
                                            as usize;
                                        for i in 0..=n {
                                            let t = i as f64 / n as f64;
                                            let x = a[0] + (b[0] - a[0]) * t;
                                            let y = a[1] + (b[1] - a[1]) * t;
                                            assert!(
                                                regions.iter().all(|&r| rect_distance2(
                                                    [x, y, x, y],
                                                    r
                                                ) >= (RADIUS + allowance
                                                    - EPS)
                                                    .powi(2)),
                                                "{engine} {fixture:?} Z={z} contorno {id} ({x},{y})"
                                            );
                                        }
                                    }
                                }
                            }
                        }
                        assert!(
                            verified > 0,
                            "{engine} {fixture:?} sin contornos admisibles"
                        );
                    }
                    let mut admitted = 0;
                    for y in 0..ny {
                        for x in 0..nx {
                            let admitted_cell = admitted_rows.contains(x, y);
                            assert_eq!(admitted_cell, field.is_admissible(x, y, z));
                            assert_eq!(
                                topology.cell_label(x, y).unwrap().is_some(),
                                admitted_cell.unwrap()
                            );
                            let label = topology.cell_label(x, y).unwrap();
                            let bounds = field.cell_bounds(x, y).unwrap();
                            for (id, polygon) in polygons.iter().enumerate() {
                                assert_eq!(
                                    polygon.contains_sample(
                                        bounds[0].midpoint(bounds[2]),
                                        bounds[1].midpoint(bounds[3])
                                    ),
                                    label == Some(id),
                                    "{engine} {fixture:?} Z={z} cell=({x},{y}) component={id}"
                                );
                            }
                            if admitted_cell != Some(true) {
                                continue;
                            }
                            admitted += 1;
                            let xy = field.cell_bounds(x, y).unwrap();
                            assert!(
                                regions.iter().all(|&region| {
                                    rect_distance2(xy, region) >= (RADIUS + allowance - EPS).powi(2)
                                }),
                                "{engine} {fixture:?} Z={z} allowance={allowance} cell={xy:?}"
                            );
                        }
                    }
                    assert_eq!(
                        topology.components().iter().map(|c| c.cells).sum::<usize>(),
                        admitted
                    );
                    assert_eq!(
                        topology.components().iter().map(|c| c.runs).sum::<usize>(),
                        admitted_rows.run_count()
                    );
                    // No aceptar una implementacion trivial que prohíba todo.
                    assert!(admitted > 0);
                    eprintln!(
                        "[D6 CONTACT FIELD] {engine} {fixture:?} Z={z} allowance={allowance} admitted={admitted}/{}",
                        nx * ny
                    );
                }
                let check_witness = |field: &ContactField, x, y, expected| {
                    assert_eq!(
                        field.is_admissible(x, y, 9.0),
                        Some(expected),
                        "{engine} {fixture:?}"
                    );
                };
                check_witness(field, 0, 0, true); // completamente exterior
                match fixture {
                    Fixture::Flat => check_witness(field, 28, 28, true),
                    Fixture::Step => check_witness(field, 44, 28, false),
                    Fixture::Ramp => check_witness(field, 8, 28, true),
                    Fixture::Island => check_witness(field, 28, 28, false),
                    Fixture::Pocket => check_witness(field, 28, 28, true),
                    Fixture::Channel if allowance == 0.0 || engine == "BVH" => {
                        check_witness(field, 24, 28, true)
                    }
                    Fixture::Channel => {}
                }
                for y in 0..ny {
                    for x in 0..nx {
                        let states = LEVELS.map(|z| field.is_admissible(x, y, z).unwrap());
                        assert!(!states[1] || states[0]);
                        assert!(!states[2] || states[1]);
                    }
                }
            }
        }
    }
}
