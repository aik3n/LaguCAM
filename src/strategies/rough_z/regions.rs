//! Regiones definidas por barridos que comparten material a la cota actual.
//! Solo se selecciona geometria candidata. El acceso y el material confirmado
//! siguen a cargo del planificador de cadenas y del replay del nivel.
use super::{
    check_cancel,
    material::LevelMaterial,
    passes::{PassGraph, PassLimits, PassRow, build_edges},
    trace_line,
};
use std::sync::atomic::AtomicBool;

type XY = [f64; 2];
const NONE: usize = usize::MAX;
const LINES: u8 = 1;
const BOUNDARY: u8 = 2;
const BOTH: u8 = LINES | BOUNDARY;
#[derive(Clone, Copy)]
struct Sample {
    owner: usize,
    families: u8,
}
#[derive(Clone, Copy, Default)]
struct Cost {
    raster: f64,
    contour: f64,
    mixed: f64,
    required: u8,
}
#[derive(Clone, Copy, PartialEq, Debug)]
enum Choice {
    Raster,
    Contour,
    Mixed,
}
impl Cost {
    fn choose(self) -> Choice {
        // Una familia solo se puede omitir si no deja muestras exclusivas.
        match self.required {
            0 if self.raster <= self.contour => Choice::Raster,
            0 | BOUNDARY => Choice::Contour,
            LINES if self.raster <= self.mixed => Choice::Raster,
            _ => Choice::Mixed,
        }
    }
}
fn root(parent: &mut [usize], mut i: usize) -> usize {
    while parent[i] != i {
        parent[i] = parent[parent[i]];
        i = parent[i]
    }
    i
}
fn filled<T: Clone>(n: usize, v: T) -> Result<Vec<T>, String> {
    let mut out = Vec::new();
    out.try_reserve_exact(n)
        .map_err(|_| "Sin memoria para regiones de desbaste")?;
    out.resize(n, v);
    Ok(out)
}
pub(super) fn select(
    graph: &PassGraph,
    paths: &mut Vec<Vec<XY>>,
    domain: &LevelMaterial<'_, '_>,
    limits: PassLimits,
    z: f64,
    cancel: &AtomicBool,
) -> Result<PassGraph, String> {
    check_cancel(cancel)?;
    let n = graph.rows.iter().map(|r| r.intervals.len()).sum::<usize>();
    let size = n
        .checked_add(paths.len())
        .ok_or("Numero de recorridos fuera de rango")?;
    let mut labels = filled(
        domain.sample_count(),
        Sample {
            owner: NONE,
            families: 0,
        },
    )?;
    let mut parent = filled(size, NONE)?;
    let mut cost = filled(size, Cost::default())?;
    let mut active = filled(size, false)?;
    let mut keep = filled(size, false)?;
    let mut distance = filled(size, 0.)?;
    let radius = domain.nominal_radius_mm();
    let mut visits = 0;
    let mut register = |id: usize, points: &[XY], family: u8| -> Result<(), String> {
        parent[id] = id;
        let mut length = 0.;
        for segment in points.windows(2) {
            check_cancel(cancel)?;
            let a = segment[0];
            let b = segment[1];
            length += (a[0] - b[0]).hypot(a[1] - b[1]);
            domain.footprint(a, b, &mut visits, cancel, |k| {
                active[id] = true;
                let sample = &mut labels[k];
                if family == LINES && sample.families & BOUNDARY == 0 {
                    keep[id] = true;
                }
                sample.families |= family;
                if sample.owner == NONE {
                    sample.owner = id
                } else {
                    let x = root(&mut parent, sample.owner);
                    let y = root(&mut parent, id);
                    if x != y {
                        parent[y.max(x)] = x.min(y)
                    }
                }
            })?;
        }
        // A cada linea se le imputa el paso a la siguiente; a cada contorno,
        // una aproximacion independiente. Son costes de seleccion, no tiempos CNC.
        distance[id] = length
            + if family == LINES {
                graph.pitch_mm.unwrap_or(radius)
            } else {
                2. * radius
            };
        Ok(())
    };
    // Registrar primero los contornos para detectar en una sola visita las
    // filas con material exclusivo. No se altera el orden real de mecanizado.
    for (i, p) in paths.iter().enumerate() {
        register(n + i, p, BOUNDARY)?;
    }
    let mut index = 0;
    for row in &graph.rows {
        for iv in &row.intervals {
            let pair = iv.along_mm.map(|v| graph.axis.point(v, row.across_mm));
            register(index, if iv.possible_cut { &pair[..] } else { &[] }, LINES)?;
            index += 1;
        }
    }
    for (k, sample) in labels.iter().enumerate() {
        if k % 4096 == 0 {
            check_cancel(cancel)?
        }
        if sample.owner == NONE {
            continue;
        }
        let id = root(&mut parent, sample.owner);
        if sample.families != BOTH {
            cost[id].required |= sample.families;
        }
    }
    for i in 0..size {
        if i % 1024 == 0 {
            check_cancel(cancel)?
        }
        if !active[i] {
            continue;
        }
        let c = &mut cost[root(&mut parent, i)];
        if i < n {
            c.raster += distance[i]
        } else {
            c.contour += distance[i]
        }
        if i >= n || keep[i] {
            c.mixed += distance[i]
        }
    }
    let mut stats = [0usize; 3];
    for i in 0..size {
        if i % 1024 == 0 {
            check_cancel(cancel)?
        }
        if !active[i] {
            continue;
        }
        let region = root(&mut parent, i);
        let choice = cost[region].choose();
        if region == i {
            stats[choice as usize] += 1;
        }
        keep[i] = match choice {
            Choice::Raster => i < n,
            Choice::Contour => i >= n,
            Choice::Mixed => i >= n || keep[i],
        };
    }
    let mut rows = Vec::new();
    rows.try_reserve_exact(graph.rows.len())
        .map_err(|_| "Sin memoria para filas de regiones")?;
    let mut i = 0;
    for row in &graph.rows {
        check_cancel(cancel)?;
        let mut intervals = Vec::new();
        intervals
            .try_reserve_exact(row.intervals.len())
            .map_err(|_| "Sin memoria para intervalos de regiones")?;
        for iv in &row.intervals {
            if keep[i] {
                intervals.push(*iv)
            }
            i += 1;
        }
        rows.push(PassRow {
            across_mm: row.across_mm,
            intervals,
            uncertified: row.uncertified.clone(),
        });
    }
    let before = paths.len();
    paths.retain(|_| {
        let take = keep[i];
        i += 1;
        take
    });
    let edges = build_edges(&rows, limits, cancel)?;
    trace_line(format_args!(
        "REGIONS z={z} raster={} contour={} mixed={} rows={}/{} paths={}/{}",
        stats[0],
        stats[1],
        stats[2],
        keep[..n].iter().filter(|v| **v).count(),
        n,
        paths.len(),
        before
    ));
    Ok(PassGraph {
        axis: graph.axis,
        pitch_mm: graph.pitch_mm,
        rows,
        edges,
        queries: graph.queries,
    })
}

#[cfg(test)]
mod tests {
    use super::super::{
        Level, LevelGeometry, LevelInputs, MaterialInput,
        material::{MaterialLimits, MaterialParameters},
        passes::{PassAxis, PassInterval},
    };
    use super::*;
    use cam_libre_visor::{
        cam_geometry::tool_profile::CutterGeometry,
        cam_inputs::{AreaXY, Bounds},
    };
    #[test]
    fn separate_regions_select_by_coverage_without_committing_stock() {
        let cancel = AtomicBool::new(false);
        let stock = Bounds {
            min: [0.; 3],
            max: [20., 20., 10.],
        };
        for axis in [PassAxis::X, PassAxis::Y] {
            let mut geometry = LevelGeometry {
                level: Level::new(
                    LevelInputs {
                        stock,
                        operation: stock,
                        workspace: AreaXY {
                            x_min: -5.,
                            x_max: 25.,
                            y_min: -5.,
                            y_max: 25.,
                        },
                        obstacles: &[],
                        cutter: CutterGeometry::Flat { diameter_model: 2. },
                        allowance_mm: 0.,
                        radial_reserve_mm: 0.,
                        z_mm: 5.,
                        material: MaterialInput::Original,
                    },
                    &cancel,
                )
                .unwrap(),
                solver: None,
                planar: None,
            };
            let material = geometry
                .level_material(
                    MaterialParameters {
                        cell_mm: 0.25,
                        load_sample_mm: 0.5,
                        boundary_resolution_mm: 0.02,
                    },
                    MaterialLimits {
                        max_cells: 10000,
                        max_cell_visits: 100000,
                        max_samples: 5000,
                        max_geometry_queries: 10000,
                        max_saved_segments: 1000,
                    },
                    &cancel,
                )
                .unwrap();
            let before = material.areas();
            let rows = [(2., [1., 12.]), (8., [3., 7.]), (14., [1., 8.])]
                .into_iter()
                .map(|(across_mm, along_mm)| PassRow {
                    across_mm,
                    intervals: vec![PassInterval {
                        along_mm,
                        possible_cut: true,
                    }],
                    uncertified: vec![],
                })
                .collect();
            let graph = PassGraph {
                axis,
                pitch_mm: Some(0.8),
                rows,
                edges: vec![],
                queries: 0,
            };
            let limits = PassLimits {
                max_rows: 100,
                max_queries: 10000,
                max_edges: 100,
            };
            let path = |y, a, b| vec![axis.point(a, y), axis.point(b, y)];
            let mut contours = vec![
                path(2., 3., 7.),
                path(8., 1., 12.),
                path(14., 6., 13.),
                path(23., 2., 5.),
            ];
            let selected = select(&graph, &mut contours, &material, limits, 5., &cancel).unwrap();
            assert_eq!(selected.rows[0].intervals, graph.rows[0].intervals);
            assert!(selected.rows[1].intervals.is_empty());
            assert_eq!(selected.rows[2].intervals, graph.rows[2].intervals);
            assert_eq!(contours, vec![path(8., 1., 12.), path(14., 6., 13.)]);
            assert_eq!(material.areas(), before);
            assert!(
                select(
                    &graph,
                    &mut contours,
                    &material,
                    limits,
                    5.,
                    &AtomicBool::new(true)
                )
                .is_err()
            );
        }
    }
    #[test]
    fn equal_coverage_uses_shorter_family() {
        assert_eq!(
            Cost {
                raster: 5.,
                contour: 8.,
                mixed: 8.,
                required: 0
            }
            .choose(),
            Choice::Raster
        );
        assert_eq!(
            Cost {
                raster: 9.,
                contour: 8.,
                mixed: 8.,
                required: 0
            }
            .choose(),
            Choice::Contour
        );
        assert_eq!(
            Cost {
                raster: 1.,
                contour: 1.,
                mixed: 2.,
                required: 3
            }
            .choose(),
            Choice::Mixed
        );
    }
}
