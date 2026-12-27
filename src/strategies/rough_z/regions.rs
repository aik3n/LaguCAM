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
    slot: Option<XY>,
    rings: &mut usize,
    graph: &PassGraph,
    paths: &mut Vec<Vec<XY>>,
    domain: &LevelMaterial<'_, '_>,
    limits: PassLimits,
    z: f64,
    cancel: &AtomicBool,
) -> Result<PassGraph, String> {
    check_cancel(cancel)?;
    if *rings > paths.len() {
        return Err("Recuento de anillos invalido".into());
    }
    let trim = *rings > 0;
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
    let mut spans = filled(if trim { n } else { 0 }, [f64::INFINITY, f64::NEG_INFINITY])?;
    let axis = match graph.axis {
        super::passes::PassAxis::X => 0,
        super::passes::PassAxis::Y => 1,
    };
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
                    if trim {
                        let t = domain.sample_center(k)[axis];
                        spans[id][0] = spans[id][0].min(t);
                        spans[id][1] = spans[id][1].max(t);
                    }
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
            // Mantener las pasadas de apoyo locales alrededor del ranurado detectado
            // en el replay. El nuevo plan se verifica de nuevo de principio a fin.
            let support = iv.possible_cut
                && slot.is_some_and(|p| {
                    let delta = p[axis] - p[axis].clamp(iv.along_mm[0], iv.along_mm[1]);
                    delta.hypot(p[1 - axis] - row.across_mm) <= radius * 6.
                });
            if keep[i] || support {
                let mut part = *iv;
                // Conservar las aproximaciones cortas y el solape con el anillo.
                if !support && trim && cost[root(&mut parent, i)].choose() == Choice::Mixed {
                    let [a, b] = iv.along_mm;
                    let lo = spans[i][0].clamp(a, b);
                    let hi = spans[i][1].clamp(a, b);
                    if hi > lo {
                        if lo - a > radius * 1.5 {
                            part.along_mm[0] = lo - radius * 0.3;
                        }
                        if b - hi > radius * 1.5 {
                            part.along_mm[1] = hi + radius * 0.3;
                        }
                    }
                }
                intervals.push(part)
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
    *rings = keep[n..n + *rings].iter().filter(|&&b| b).count();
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

// Componentes de cuatro vecinos. Cada borde izquierdo inicia un tramo X;
// cada borde inferior inicia uno Y. Ponderar por el paso real de celda.
pub(super) fn orient(
    mut mask: Vec<u8>,
    nx: usize,
    step: XY,
    axis: super::passes::PassAxis,
    diameter: f64,
    cancel: &AtomicBool,
) -> Result<Vec<u8>, String> {
    let mut queue = Vec::new();
    let mut regions = 0;
    let mut cross = 0;
    for seed in 0..mask.len() {
        if seed % 4096 == 0 {
            check_cancel(cancel)?;
        }
        if mask[seed] != 1 {
            continue;
        }
        queue.clear();
        queue
            .try_reserve(1)
            .map_err(|_| "Sin memoria para la region")?;
        queue.push(seed);
        mask[seed] = 2;
        let mut head = 0;
        let mut runs = [0., 0.];
        while head < queue.len() {
            if head % 4096 == 0 {
                check_cancel(cancel)?;
            }
            let k = queue[head];
            head += 1;
            let x = k % nx;
            if x == 0 || mask[k - 1] == 0 {
                runs[0] += step[1];
            }
            if k < nx || mask[k - nx] == 0 {
                runs[1] += step[0];
            }
            queue
                .try_reserve(4)
                .map_err(|_| "Sin memoria para vecinos")?;
            for j in [
                if x > 0 { k - 1 } else { k },
                if x + 1 < nx { k + 1 } else { k },
                k.checked_sub(nx).unwrap_or(k),
                k + nx,
            ] {
                if j < mask.len() && mask[j] == 1 {
                    mask[j] = 2;
                    queue.push(j);
                }
            }
        }
        regions += 1;
        let i = usize::from(axis == super::passes::PassAxis::Y);
        if runs[i] - runs[1 - i] > diameter && runs[1 - i] < 0.85 * runs[i] {
            cross += 1;
            for &k in &queue {
                mask[k] = 3;
            }
        }
    }
    trace_line(format_args!(
        "PENDING_REGIONS regions={regions} transverse={cross}"
    ));
    if cross == 0 {
        mask.clear();
    }
    Ok(mask)
}
// El eje preferido proporciona la cobertura de referencia. Cada muestra que
// no resuelve el contorno se asigna a una pasada transversal. Agrupar filas
// que necesiten la misma transversal para contabilizar su coste una sola vez.
pub(super) fn cross_axes(
    mask: &[u8],
    primary: &mut PassGraph,
    other: &mut PassGraph,
    paths: &[Vec<XY>],
    domain: &LevelMaterial<'_, '_>,
    limits: PassLimits,
    cancel: &AtomicBool,
) -> Result<usize, String> {
    let d = 2. * domain.nominal_radius_mm();
    let mut owner = filled(domain.sample_count(), NONE)?;
    let mut visits = 0;
    let boundary = NONE - 1;
    for path in paths {
        for w in path.windows(2) {
            domain.footprint(w[0], w[1], &mut visits, cancel, |k| owner[k] = boundary)?;
        }
    }
    let mut price = Vec::new();
    price
        .try_reserve_exact(other.rows.iter().map(|r| r.intervals.len()).sum())
        .map_err(|_| "Sin memoria para precios XY")?;
    for row in &other.rows {
        check_cancel(cancel)?;
        for iv in &row.intervals {
            let id = price.len();
            let [a, b] = iv.along_mm;
            price.push(b - a + 2. * d);
            if !iv.possible_cut {
                continue;
            }
            domain.footprint(
                other.axis.point(a, row.across_mm),
                other.axis.point(b, row.across_mm),
                &mut visits,
                cancel,
                |k| {
                    if mask[k] != 3 {
                        return;
                    }
                    let prev = owner[k];
                    if prev == NONE || (prev != boundary && price[id] < price[prev]) {
                        owner[k] = id;
                    }
                },
            )?;
        }
    }
    let n = primary
        .rows
        .iter()
        .map(|r| r.intervals.len())
        .sum::<usize>();
    let size = n
        .checked_add(price.len())
        .ok_or("Numero de cruces fuera de rango")?;
    let mut parent = filled(size, 0)?;
    for (i, p) in parent.iter_mut().enumerate() {
        *p = i;
    }
    let mut savings = filled(n, 0.)?;
    let mut i = 0;
    let mut seen = filled(price.len(), NONE)?;
    let mut ids = Vec::new();
    ids.try_reserve_exact(price.len())
        .map_err(|_| "Sin memoria para cruces XY")?;
    for row in &primary.rows {
        check_cancel(cancel)?;
        for iv in &row.intervals {
            let [a, b] = iv.along_mm;
            let mut missing = false;
            ids.clear();
            domain.footprint(
                primary.axis.point(a, row.across_mm),
                primary.axis.point(b, row.across_mm),
                &mut visits,
                cancel,
                |k| match owner[k] {
                    NONE => missing = true,
                    v if v != boundary && seen[v] != i => {
                        seen[v] = i;
                        ids.push(v)
                    }
                    _ => {}
                },
            )?;
            if !missing && !ids.is_empty() {
                savings[i] = b - a + 2. * d;
                for &v in &ids {
                    let x = root(&mut parent, i);
                    let y = root(&mut parent, n + v);
                    if x != y {
                        parent[x.max(y)] = x.min(y);
                    }
                }
            }
            i += 1;
        }
    }
    let mut cost = filled(n, (0., 0.))?;
    for (i, p) in savings.iter().enumerate() {
        cost[root(&mut parent, i)].0 += p;
    }
    for (i, p) in price.iter().enumerate() {
        let j = root(&mut parent, n + i);
        if j < n {
            cost[j].1 += p;
        }
    }
    // Exigir el 15 % de margen sobre longitud mas dos diametros por acceso.
    if !cost.iter().any(|&(a, b)| b < 0.85 * a) {
        return Ok(0);
    }
    let mut count = 0;
    let mut id = 0;
    for (g, cross) in [(primary, false), (other, true)] {
        for row in &mut g.rows {
            check_cancel(cancel)?;
            row.intervals.retain(|_| {
                let j = root(&mut parent, id);
                id += 1;
                let switch = j < n && cost[j].1 < 0.85 * cost[j].0;
                if switch && cross {
                    count += 1;
                }
                switch == cross
            });
        }
        g.edges = build_edges(&g.rows, limits, cancel)?;
    }
    Ok(count)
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
    fn pending_regions_choose_axes_before_passes() {
        let mut mask = vec![0; 400];
        for i in 1..13 {
            mask[i * 20 + 1] = 1;
            mask[17 * 20 + i] = 1;
        }
        for (axis, vertical, horizontal) in [(PassAxis::X, 3, 2), (PassAxis::Y, 2, 3)] {
            let result = orient(
                mask.clone(),
                20,
                [1., 1.],
                axis,
                2.,
                &AtomicBool::new(false),
            )
            .unwrap();
            assert_eq!(result[21], vertical);
            assert_eq!(result[341], horizontal);
            assert_eq!(result[0], 0);
        }
        assert!(orient(mask, 20, [1., 1.], PassAxis::X, 2., &AtomicBool::new(true)).is_err());
    }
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

            // Un racimo estrecho se puede cubrir con una sola transversal.
            // La fila aislada debe conservarse, en ambos sentidos de ejes.
            let mut rows: Vec<_> = (0..8)
                .map(|i| PassRow {
                    across_mm: 3. + i as f64 * 0.5,
                    intervals: vec![PassInterval {
                        along_mm: [4.99, 5.01],
                        possible_cut: true,
                    }],
                    uncertified: vec![],
                })
                .collect();
            rows.push(PassRow {
                across_mm: 16.,
                intervals: vec![PassInterval {
                    along_mm: [12., 17.],
                    possible_cut: true,
                }],
                uncertified: vec![],
            });
            let mut base = PassGraph {
                axis,
                pitch_mm: Some(0.5),
                rows,
                edges: vec![],
                queries: 0,
            };
            let mut other = PassGraph {
                axis: if axis == PassAxis::X {
                    PassAxis::Y
                } else {
                    PassAxis::X
                },
                pitch_mm: Some(0.5),
                rows: vec![PassRow {
                    across_mm: 5.,
                    intervals: vec![PassInterval {
                        along_mm: [2., 8.],
                        possible_cut: true,
                    }],
                    uncertified: vec![],
                }],
                edges: vec![],
                queries: 0,
            };
            assert_eq!(
                cross_axes(
                    &vec![3; material.sample_count()],
                    &mut base,
                    &mut other,
                    &[],
                    &material,
                    limits,
                    &cancel
                )
                .unwrap(),
                1
            );
            assert!(base.rows[..8].iter().all(|r| r.intervals.is_empty()));
            assert_eq!(base.rows[8].intervals.len(), 1);
            assert_eq!(other.rows[0].intervals.len(), 1);
            assert_eq!(material.areas(), before);
            let path = |y, a, b| vec![axis.point(a, y), axis.point(b, y)];
            let mut contours = vec![
                path(2., 3., 7.),
                path(8., 1., 12.),
                path(14., 6., 13.),
                path(23., 2., 5.),
            ];
            let mut trial = contours.clone();
            let mut count = 2;
            let supported = select(
                Some(axis.point(5., 8.)),
                &mut count,
                &graph,
                &mut trial,
                &material,
                limits,
                5.,
                &cancel,
            )
            .unwrap();
            assert_eq!(supported.rows[1].intervals, graph.rows[1].intervals);
            assert_eq!(count, 1);
            assert_eq!(material.areas(), before);
            let selected = select(
                None,
                &mut 0,
                &graph,
                &mut contours,
                &material,
                limits,
                5.,
                &cancel,
            )
            .unwrap();
            assert_eq!(selected.rows[0].intervals, graph.rows[0].intervals);
            assert!(selected.rows[1].intervals.is_empty());
            assert_eq!(selected.rows[2].intervals, graph.rows[2].intervals);
            assert_eq!(contours, vec![path(8., 1., 12.), path(14., 6., 13.)]);
            assert_eq!(material.areas(), before);
            assert!(
                select(
                    None,
                    &mut 0,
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
