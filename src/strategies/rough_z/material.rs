//! Material interno de un nivel XY, bajo la hipotesis de cilindro nominal.
//! No es material fisico transferible ni certifica una entrada o un enlace XYZ.

use super::{CenterClass, Level, LevelGeometry, MaterialInput, check_cancel};
use std::sync::atomic::AtomicBool;

const ESTIMATE: u8 = 1;
const POSSIBLE: u8 = 2;

#[derive(Clone, Copy, Debug)]
pub struct MaterialParameters {
    /// Tamano maximo de celda. Refinar sin perder las fronteras de entrada.
    pub cell_mm: f64,
    /// Longitud maxima de cada muestra de carga sobre una recta.
    pub load_sample_mm: f64,
    /// Si una envolvente rechazada alcanza esta longitud, no se acepta.
    pub boundary_resolution_mm: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct MaterialLimits {
    pub max_cells: usize,
    pub max_cell_visits: usize,
    pub max_samples: usize,
    pub max_geometry_queries: usize,
    pub max_saved_segments: usize,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PathStart {
    /// Hipotesis explicita de entrada ya ejecutada; se contabiliza su disco
    /// aparte. No demuestra acceso ni autoriza penetrar verticalmente.
    AssumeEntry,
    /// Continuacion exacta desde el ultimo extremo confirmado.
    Continue,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LoadSample {
    /// Extremos exactos del segmento muestreado y confirmado.
    pub points_mm: [[f64; 2]; 2],
    pub length_mm: f64,
    pub removed_estimate_mm2: f64,
    /// Area nueva estimada / (diametro nominal * longitud). No limitar a 1.
    pub load_ratio: f64,
}

#[derive(Debug, PartialEq)]
pub struct SweepReport {
    pub entry_estimate_mm2: f64,
    pub samples: Vec<LoadSample>,
    pub removed_estimate_mm2: f64,
    pub remaining_estimate_mm2: f64,
    pub remaining_possible_mm2: f64,
    pub geometry_queries: usize,
    pub cell_visits: usize,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MaterialAreas {
    /// Incluye material del modelo, reserva y material fuera de operacion.
    /// No es denominador de cobertura accesible.
    pub estimate_mm2: f64,
    pub possible_mm2: f64,
}

/// Particion ESTIMADA por centros de las celdas de material que quedan.
/// No convierte la clasificacion de una muestra en certificado de celda,
/// ni prueba que el residual fuera del modelo sea fisicamente inaccesible.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ResidualBreakdown {
    pub protected_estimate_mm2: f64,
    /// Banda del modelo con reserva original, sin incluir sobrematerial XYZ.
    /// Si el contorno esta habilitado, es reserva pendiente, no intencional.
    pub reserve_band_estimate_mm2: f64,
    pub outside_operation_estimate_mm2: f64,
    /// Muestras fuera del espacio XY o dentro de la proyeccion de montaje.
    pub blocked_estimate_mm2: f64,
    /// Otras muestras: no se acredita acceso ni imposibilidad fisica.
    pub unresolved_estimate_mm2: f64,
    pub samples: usize,
}
impl ResidualBreakdown {
    pub fn total_estimate_mm2(&self) -> f64 {
        self.protected_estimate_mm2
            + self.reserve_band_estimate_mm2
            + self.outside_operation_estimate_mm2
            + self.blocked_estimate_mm2
            + self.unresolved_estimate_mm2
    }
}

struct Grid {
    edges: [Vec<f64>; 2],
    cells: Vec<u8>,
    radius: f64,
    areas: MaterialAreas,
    position: Option<[f64; 2]>,
    sweeps: Vec<([f64; 2], [f64; 2])>,
    params: MaterialParameters,
    limits: MaterialLimits,
}

fn margin(scale: f64) -> f64 {
    1e-6_f64.max(256.0 * f64::EPSILON * scale.max(1.0))
}

fn push<T>(v: &mut Vec<T>, value: T) -> Result<(), String> {
    v.try_reserve(1)
        .map_err(|_| "Memoria insuficiente para material del nivel".to_string())?;
    v.push(value);
    Ok(())
}

fn positive(v: f64) -> bool {
    v.is_finite() && v > 0.0
}

// La misma aritmetica de fronteras de entrada que Material::flags.
fn axis_edges(
    lo: f64,
    hi: f64,
    source: usize,
    refine: usize,
    cancel: &AtomicBool,
) -> Result<Vec<f64>, String> {
    let n = source.checked_mul(refine).ok_or("Rejilla fuera de rango")?;
    let mut edges = Vec::new();
    edges
        .try_reserve_exact(n.checked_add(1).ok_or("Rejilla fuera de rango")?)
        .map_err(|_| "Memoria insuficiente para ejes de material")?;
    let step = (hi - lo) / source as f64;
    let edge = |i: usize| {
        if i == source {
            hi
        } else {
            lo + step * i as f64
        }
    };
    for i in 0..source {
        let a = edge(i);
        let b = edge(i + 1);
        for j in 0..refine {
            if edges.len() % 4096 == 0 {
                check_cancel(cancel)?;
            }
            let p = a + (b - a) * (j as f64 / refine as f64);
            if !p.is_finite() || edges.last().is_some_and(|&last| last >= p) {
                return Err("Celda de material no representable".into());
            }
            edges.push(p);
        }
    }
    if edges.last().is_none_or(|&last| last >= hi) {
        return Err("Celda final de material no representable".into());
    }
    edges.push(hi);
    Ok(edges)
}

pub(super) struct Capsule {
    a: [f64; 2],
    b: [f64; 2],
    unit: [f64; 2],
    length: f64,
    pub(super) guard: f64,
}

impl Capsule {
    pub(super) fn new(
        a: [f64; 2],
        b: [f64; 2],
        radius: f64,
        grid_scale: f64,
    ) -> Result<Self, String> {
        let d = [b[0] - a[0], b[1] - a[1]];
        let length = d[0].hypot(d[1]);
        let scale = a
            .into_iter()
            .chain(b)
            .map(f64::abs)
            .fold(grid_scale.max(radius).max(length), f64::max);
        let guard = margin(scale);
        if !a.into_iter().chain(b).all(f64::is_finite)
            || !length.is_finite()
            || guard >= radius * 0.25
            || !(radius + guard).is_finite()
            || !a
                .into_iter()
                .chain(b)
                .all(|p| (p - radius - guard).is_finite() && (p + radius + guard).is_finite())
        {
            return Err("Barrido fuera de rango numerico".into());
        }
        let unit = if length == 0.0 {
            [0.0; 2]
        } else {
            [d[0] / length, d[1] / length]
        };
        Ok(Self {
            a,
            b,
            unit,
            length,
            guard,
        })
    }

    pub(super) fn distance(&self, p: [f64; 2]) -> Result<f64, String> {
        let v = [p[0] - self.a[0], p[1] - self.a[1]];
        let t = (v[0] * self.unit[0] + v[1] * self.unit[1]).clamp(0.0, self.length);
        let d = (v[0] - t * self.unit[0]).hypot(v[1] - t * self.unit[1]);
        if !d.is_finite() {
            return Err("Distancia de barrido no finita".into());
        }
        Ok(d)
    }
}

struct Cell {
    center: [f64; 2],
    half_diagonal: f64,
    area: f64,
}

impl Grid {
    fn new(
        level: &Level<'_>,
        params: MaterialParameters,
        limits: MaterialLimits,
        cancel: &AtomicBool,
    ) -> Result<Self, String> {
        check_cancel(cancel)?;
        if !positive(params.cell_mm)
            || !positive(params.load_sample_mm)
            || !positive(params.boundary_resolution_mm)
            || limits.max_cells == 0
            || limits.max_cell_visits == 0
            || limits.max_samples == 0
            || limits.max_geometry_queries == 0
            || limits.max_saved_segments == 0
        {
            return Err("Parametros o presupuesto de material invalidos".into());
        }
        let stock = level.inputs.stock;
        let source = match level.inputs.material {
            MaterialInput::Original => [1, 1],
            MaterialInput::UpperHeightCells { cells, .. } => cells,
        };
        let mut refine = [0; 2];
        let mut dims = [0; 2];
        for i in 0..2 {
            let width = stock.max[i] - stock.min[i];
            let count = (width / source[i] as f64 / params.cell_mm).ceil().max(1.0);
            if !count.is_finite() || count >= usize::MAX as f64 || count > limits.max_cells as f64 {
                return Err("Presupuesto de celdas de material agotado".into());
            }
            refine[i] = count as usize;
            dims[i] = source[i]
                .checked_mul(refine[i])
                .ok_or("Rejilla fuera de rango")?;
        }
        let n = dims[0]
            .checked_mul(dims[1])
            .ok_or("Rejilla fuera de rango")?;
        if n > limits.max_cells {
            return Err("Presupuesto de celdas de material agotado".into());
        }
        let edges = [
            axis_edges(stock.min[0], stock.max[0], source[0], refine[0], cancel)?,
            axis_edges(stock.min[1], stock.max[1], source[1], refine[1], cancel)?,
        ];
        let mut grid = Self {
            edges,
            cells: Vec::new(),
            radius: level.radius,
            areas: MaterialAreas {
                estimate_mm2: 0.0,
                possible_mm2: 0.0,
            },
            position: None,
            sweeps: Vec::new(),
            params,
            limits,
        };
        grid.cells
            .try_reserve_exact(n)
            .map_err(|_| "Memoria insuficiente para celdas de material")?;
        if margin(grid.scale().max(grid.radius)) >= grid.radius * 0.25 {
            return Err("Radio no representable para material del nivel".into());
        }
        for y in 0..dims[1] {
            for x in 0..dims[0] {
                if grid.cells.len() % 4096 == 0 {
                    check_cancel(cancel)?;
                }
                let height = match level.inputs.material {
                    MaterialInput::Original => stock.max[2],
                    MaterialInput::UpperHeightCells { upper_z, .. } => {
                        upper_z[(y / refine[1]) * source[0] + x / refine[0]]
                    }
                };
                let cell = grid.cell(x, y)?;
                let present = height > level.inputs.z_mm;
                grid.cells
                    .push(if present { ESTIMATE | POSSIBLE } else { 0 });
                if present {
                    grid.areas.estimate_mm2 += cell.area;
                }
            }
        }
        grid.areas.possible_mm2 = grid.areas.estimate_mm2;
        if !grid.areas.estimate_mm2.is_finite() {
            return Err("Area de material fuera de rango".into());
        }
        check_cancel(cancel)?;
        Ok(grid)
    }

    fn scale(&self) -> f64 {
        self.edges
            .iter()
            .flat_map(|e| [e[0].abs(), e[e.len() - 1].abs(), e[e.len() - 1] - e[0]])
            .fold(1.0, f64::max)
    }

    fn cell(&self, x: usize, y: usize) -> Result<Cell, String> {
        let lo = [self.edges[0][x], self.edges[1][y]];
        let hi = [self.edges[0][x + 1], self.edges[1][y + 1]];
        let d = [hi[0] - lo[0], hi[1] - lo[1]];
        let center = [lo[0] + d[0] * 0.5, lo[1] + d[1] * 0.5];
        let half_diagonal = (center[0] - lo[0])
            .max(hi[0] - center[0])
            .hypot((center[1] - lo[1]).max(hi[1] - center[1]))
            .next_up();
        let area = d[0] * d[1];
        if !positive(area)
            || !half_diagonal.is_finite()
            || !(0..2).all(|i| lo[i] < center[i] && center[i] < hi[i])
        {
            return Err("Celda de material degenerada".into());
        }
        Ok(Cell {
            center,
            half_diagonal,
            area,
        })
    }

    fn ranges(&self, c: &Capsule) -> [std::ops::Range<usize>; 2] {
        std::array::from_fn(|i| {
            let e = &self.edges[i];
            let n = e.len() - 1;
            let lo = c.a[i].min(c.b[i]) - self.radius - c.guard;
            let hi = c.a[i].max(c.b[i]) + self.radius + c.guard;
            let first = e.partition_point(|&p| p < lo).saturating_sub(1).min(n);
            let last = e.partition_point(|&p| p <= hi).min(n);
            first..last
        })
    }

    fn visit(&self, count: &mut usize, cancel: &AtomicBool) -> Result<(), String> {
        if *count >= self.limits.max_cell_visits {
            return Err("Presupuesto de barridos agotado".into());
        }
        *count += 1;
        if *count % 1024 == 0 {
            check_cancel(cancel)?;
        }
        Ok(())
    }

    fn clear(&self, a: [f64; 2], b: [f64; 2], cancel: &AtomicBool) -> Result<bool, String> {
        check_cancel(cancel)?;
        let c = Capsule::new(a, b, self.radius, self.scale())?;
        // Reutilizar exactamente un barrido confirmado evita falsos rechazos
        // en su frontera. Sin tolerancia que amplie el tramo certificado.
        for (i, &(p, q)) in self.sweeps.iter().enumerate() {
            if i % 1024 == 0 {
                check_cancel(cancel)?;
            }
            if on_saved_segment(a, p, q) && on_saved_segment(b, p, q) {
                check_cancel(cancel)?;
                return Ok(true);
            }
        }
        let [xs, ys] = self.ranges(&c);
        let stride = self.edges[0].len() - 1;
        let mut visits = 0;
        for y in ys {
            for x in xs.clone() {
                self.visit(&mut visits, cancel)?;
                if self.cells[y * stride + x] & POSSIBLE == 0 {
                    continue;
                }
                let cell = self.cell(x, y)?;
                // No basta con que el centro de una celda este fuera del disco.
                if c.distance(cell.center)? <= self.radius + cell.half_diagonal + c.guard {
                    return Ok(false);
                }
            }
        }
        check_cancel(cancel)?;
        Ok(true)
    }

    fn sweep(
        &mut self,
        a: [f64; 2],
        b: [f64; 2],
        tx: &mut Transaction,
        certificate_only: bool,
        cancel: &AtomicBool,
    ) -> Result<f64, String> {
        check_cancel(cancel)?;
        let c = Capsule::new(a, b, self.radius, self.scale())?;
        let [xs, ys] = self.ranges(&c);
        let stride = self.edges[0].len() - 1;
        let mut removed = 0.0;
        for y in ys {
            for x in xs.clone() {
                self.visit(&mut tx.visits, cancel)?;
                let k = y * stride + x;
                let old = self.cells[k];
                if old == 0 {
                    continue;
                }
                let cell = self.cell(x, y)?;
                let d = c.distance(cell.center)?;
                let mut new = old;
                if !certificate_only && d <= self.radius {
                    new &= !ESTIMATE;
                }
                // Certificado suficiente: toda la celda esta dentro de UNA
                // capsula. La union de barridos puede cubrir mas celdas.
                if d + cell.half_diagonal + c.guard <= self.radius {
                    new = 0;
                }
                if new == old {
                    continue;
                }
                push(&mut tx.journal, (k, old))?;
                self.cells[k] = new;
                if old & ESTIMATE != 0 && new & ESTIMATE == 0 {
                    removed += cell.area;
                    self.areas.estimate_mm2 -= cell.area;
                }
                if old & POSSIBLE != 0 && new & POSSIBLE == 0 {
                    self.areas.possible_mm2 -= cell.area;
                }
            }
        }
        check_cancel(cancel)?;
        Ok(removed)
    }

    fn remember(&self, tx: &mut Transaction, a: [f64; 2], b: [f64; 2]) -> Result<(), String> {
        if tx.sweeps.len() >= self.limits.max_saved_segments - self.sweeps.len() {
            return Err("Presupuesto de barridos confirmados agotado".into());
        }
        push(&mut tx.sweeps, (a, b))
    }

    fn evaluate(
        &mut self,
        points: &[[f64; 2]],
        start: PathStart,
        commit: bool,
        cancel: &AtomicBool,
        classify: impl FnMut([f64; 2], [f64; 2]) -> Result<CenterClass, String>,
    ) -> Result<SweepReport, String> {
        self.evaluate_inner(points, start, commit, false, cancel, classify)
    }

    // La anticipacion de dos pasadas usa un unico diario transaccional.
    // La discontinuidad se interpreta como entrada hipotetica, no un corte.
    fn evaluate_inner(
        &mut self,
        points: &[[f64; 2]],
        start: PathStart,
        commit: bool,
        independent_pair: bool,
        cancel: &AtomicBool,
        mut classify: impl FnMut([f64; 2], [f64; 2]) -> Result<CenterClass, String>,
    ) -> Result<SweepReport, String> {
        check_cancel(cancel)?;
        if independent_pair && (commit || start != PathStart::AssumeEntry || points.len() != 4) {
            return Err("Anticipacion discontinua invalida".into());
        }
        let Some(&first) = points.first() else {
            return Err("Recorrido vacio".into());
        };
        if start == PathStart::Continue && self.position != Some(first) {
            return Err("Continuacion de material discontinua".into());
        }
        if points.len().saturating_sub(1) > self.limits.max_samples {
            return Err("Presupuesto de segmentos agotado".into());
        }
        let previous_areas = self.areas;
        let mut tx = Transaction {
            journal: Vec::new(),
            sweeps: Vec::new(),
            visits: 0,
            queries: 0,
        };
        let result = (|| {
            let mut entry = 0.0;
            let mut samples = Vec::new();
            if start == PathStart::AssumeEntry {
                certify(
                    first,
                    first,
                    self.params,
                    self.limits,
                    &mut tx.queries,
                    cancel,
                    &mut classify,
                )?;
                entry = self.sweep(first, first, &mut tx, false, cancel)?;
                if commit {
                    self.remember(&mut tx, first, first)?;
                }
            }
            let mut total = entry;
            for (index, pair) in points.windows(2).enumerate() {
                check_cancel(cancel)?;
                let a = pair[0];
                let b = pair[1];
                if independent_pair && index == 1 {
                    // No barrer a->b: el acceso a la segunda pasada aun no
                    // existe. Solo contabilizar el disco bajo esa hipotesis.
                    certify(
                        b,
                        b,
                        self.params,
                        self.limits,
                        &mut tx.queries,
                        cancel,
                        &mut classify,
                    )?;
                    let removed = self.sweep(b, b, &mut tx, false, cancel)?;
                    entry += removed;
                    total += removed;
                    continue;
                }
                let c = Capsule::new(a, b, self.radius, self.scale())?;
                if c.length == 0.0 {
                    continue;
                }
                certify(
                    a,
                    b,
                    self.params,
                    self.limits,
                    &mut tx.queries,
                    cancel,
                    &mut classify,
                )?;
                let n = (c.length / self.params.load_sample_mm).ceil().max(1.0);
                if !n.is_finite()
                    || n >= usize::MAX as f64
                    || n > (self.limits.max_samples - samples.len()) as f64
                {
                    return Err("Presupuesto de muestras de carga agotado".into());
                }
                let n = n as usize;
                let mut p = a;
                for j in 1..=n {
                    let t = j as f64 / n as f64;
                    let q = if j == n {
                        b
                    } else {
                        [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]
                    };
                    let part = Capsule::new(p, q, self.radius, self.scale())?;
                    let denom = 2.0 * self.radius * part.length;
                    if part.length <= part.guard || !positive(denom) {
                        return Err("Muestra de carga no representable".into());
                    }
                    let removed = self.sweep(p, q, &mut tx, false, cancel)?;
                    let load = removed / denom;
                    if !load.is_finite() {
                        return Err("Carga fuera de rango".into());
                    }
                    total += removed;
                    push(
                        &mut samples,
                        LoadSample {
                            points_mm: [p, q],
                            length_mm: part.length,
                            removed_estimate_mm2: removed,
                            load_ratio: load,
                        },
                    )?;
                    p = q;
                }
                // Tambien certificar celdas con la capsula de la recta completa:
                // el muestreo de carga no debe degradar esta evidencia.
                if n > 1 && self.sweep(a, b, &mut tx, true, cancel)? != 0.0 {
                    return Err("Inconsistencia numerica entre barrido y muestras".into());
                }
                if commit {
                    self.remember(&mut tx, a, b)?;
                }
            }
            check_cancel(cancel)?;
            if !total.is_finite() {
                return Err("Area barrida fuera de rango".into());
            }
            if commit {
                if tx.sweeps.len() > self.limits.max_saved_segments - self.sweeps.len() {
                    return Err("Presupuesto de barridos confirmados agotado".into());
                }
                self.sweeps
                    .try_reserve(tx.sweeps.len())
                    .map_err(|_| "Memoria insuficiente para barridos confirmados")?;
            }
            check_cancel(cancel)?;
            Ok(SweepReport {
                entry_estimate_mm2: entry,
                samples,
                removed_estimate_mm2: total,
                remaining_estimate_mm2: self.areas.estimate_mm2.max(0.0),
                remaining_possible_mm2: self.areas.possible_mm2.max(0.0),
                geometry_queries: tx.queries,
                cell_visits: tx.visits,
            })
        })();
        if commit && result.is_ok() {
            self.sweeps.append(&mut tx.sweeps);
            self.position = points.last().copied();
        } else {
            for (k, old) in tx.journal.into_iter().rev() {
                self.cells[k] = old;
            }
            self.areas = previous_areas;
        }
        result
    }
}

// Comparaciones exactas, sin epsilon de colinealidad. Para segmentos
// oblicuos solo se certifican extremos exactos o la repeticion completa.
pub(super) fn on_saved_segment(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> bool {
    p == a
        || p == b
        || (0..2).any(|i| {
            a[i] == b[i]
                && p[i] == a[i]
                && p[1 - i] >= a[1 - i].min(b[1 - i])
                && p[1 - i] <= a[1 - i].max(b[1 - i])
        })
}

struct Transaction {
    journal: Vec<(usize, u8)>,
    sweeps: Vec<([f64; 2], [f64; 2])>,
    visits: usize,
    queries: usize,
}

fn certify(
    a: [f64; 2],
    b: [f64; 2],
    params: MaterialParameters,
    limits: MaterialLimits,
    queries: &mut usize,
    cancel: &AtomicBool,
    classify: &mut impl FnMut([f64; 2], [f64; 2]) -> Result<CenterClass, String>,
) -> Result<(), String> {
    let mut pending = Vec::new();
    push(&mut pending, (a, b))?;
    while let Some((a, b)) = pending.pop() {
        check_cancel(cancel)?;
        if *queries >= limits.max_geometry_queries {
            return Err("Presupuesto geometrico de barridos agotado".into());
        }
        *queries += 1;
        if matches!(
            classify(a, b)?,
            CenterClass::PossibleCut | CenterClass::Transit
        ) {
            continue;
        }
        let length = (b[0] - a[0]).hypot(b[1] - a[1]);
        if length <= params.boundary_resolution_mm {
            return Err("Barrido no certificado geometricamente".into());
        }
        let mid = std::array::from_fn(|i| a[i] + (b[i] - a[i]) * 0.5);
        if mid == a || mid == b {
            return Err("Subdivision de barrido no representable".into());
        }
        push(&mut pending, (mid, b))?;
        push(&mut pending, (a, mid))?;
    }
    Ok(())
}

/// El prestamo exclusivo vincula estado y geometria del mismo nivel.
/// No publica estado CAM, ni usa resultados del motor de simulacion.
pub struct LevelMaterial<'g, 'a> {
    geometry: &'g mut LevelGeometry<'a>,
    grid: Grid,
}

impl<'a> LevelGeometry<'a> {
    pub fn level_material<'g>(
        &'g mut self,
        params: MaterialParameters,
        limits: MaterialLimits,
        cancel: &AtomicBool,
    ) -> Result<LevelMaterial<'g, 'a>, String> {
        let grid = Grid::new(&self.level, params, limits, cancel)?;
        Ok(LevelMaterial {
            geometry: self,
            grid,
        })
    }
}

impl LevelMaterial<'_, '_> {
    // Solo para elegir orientacion. El barrido y la certificacion siguen
    // usando la geometria y el material completo del nivel.
    pub(super) fn pending_mask(
        &self,
        cancel: &AtomicBool,
    ) -> Result<(Vec<u8>, usize, [f64; 2]), String> {
        use super::Rect;
        let grid = &self.grid;
        let nx = grid.edges[0].len() - 1;
        let step = std::array::from_fn(|i| {
            (grid.edges[i].last().unwrap() - grid.edges[i][0]) / (grid.edges[i].len() - 1) as f64
        });
        let mut mask = Vec::new();
        mask.try_reserve_exact(grid.cells.len())
            .map_err(|_| "Sin memoria para material pendiente")?;
        let input = &self.geometry.level.inputs;
        for (k, &v) in grid.cells.iter().enumerate() {
            if k % 4096 == 0 {
                check_cancel(cancel)?;
            }
            let mut pending = v & ESTIMATE != 0;
            if pending {
                let p = grid.cell(k % nx, k / nx)?.center;
                pending = Rect::of(input.operation).contains_disk(p, 0.)
                    && Rect::area(input.workspace).contains_disk(p, 0.)
                    && !self.geometry.planar.as_ref().is_some_and(|s| {
                        s.protected_sample(k, nx, p, margin(p[0].abs().max(p[1].abs())))
                    })
                    && !input.obstacles.iter().any(|b| {
                        b.max[2] >= input.z_mm
                            && b.min[2] <= input.z_mm
                            && Rect::of(*b).touches(p, 0.)
                    });
            }
            mask.push(u8::from(pending));
        }
        Ok((mask, nx, step))
    }
    pub(super) fn sample_center(&self, k: usize) -> [f64; 2] {
        let edges = &self.grid.edges;
        let nx = edges[0].len() - 1;
        let [x, y] = [k % nx, k / nx];
        [
            (edges[0][x] + edges[0][x + 1]) * 0.5,
            (edges[1][y] + edges[1][y + 1]) * 0.5,
        ]
    }

    pub(super) fn sample_count(&self) -> usize {
        self.grid.cells.len()
    }
    // Misma discretizacion y radio que sweep, sin editar celdas ni enlaces.
    pub(super) fn footprint(
        &self,
        a: [f64; 2],
        b: [f64; 2],
        visits: &mut usize,
        cancel: &AtomicBool,
        mut visit: impl FnMut(usize),
    ) -> Result<(), String> {
        let grid = &self.grid;
        let c = Capsule::new(a, b, grid.radius, grid.scale())?;
        let [xs, ys] = grid.ranges(&c);
        let stride = grid.edges[0].len() - 1;
        for y in ys {
            for x in xs.clone() {
                grid.visit(visits, cancel)?;
                let k = y * stride + x;
                if grid.cells[k] & ESTIMATE == 0 {
                    continue;
                }
                let index = [x, y];
                let p = std::array::from_fn(|i| {
                    let v = index[i];
                    let e = &grid.edges[i];
                    e[v] + (e[v + 1] - e[v]) * 0.5
                });
                if c.distance(p)? <= grid.radius {
                    visit(k)
                }
            }
        }
        Ok(())
    }

    // Semillas sobre barridos confirmados. La selección no sustituye
    // la comprobación de disco libre, cota axial y recorrido de acceso.
    pub(super) fn nearby_sweeps(
        &self,
        end: [f64; 2],
        limit: f64,
        cancel: &AtomicBool,
    ) -> Result<Vec<[f64; 2]>, String> {
        let mut seeds = Vec::new();
        for (i, &(a, b)) in self.grid.sweeps.iter().enumerate() {
            if i % 1024 == 0 {
                check_cancel(cancel)?;
            }
            if (0..2).any(|j| end[j] < a[j].min(b[j]) - limit || end[j] > a[j].max(b[j]) + limit) {
                continue;
            }
            let q = [
                end[0].clamp(a[0].min(b[0]), a[0].max(b[0])),
                end[1].clamp(a[1].min(b[1]), a[1].max(b[1])),
            ];
            for v in [q, a, b] {
                if v != end
                    && on_saved_segment(v, a, b)
                    && (v[0] - end[0]).hypot(v[1] - end[1]) <= limit
                {
                    push(&mut seeds, v)?
                }
            }
        }
        let cost = |p: [f64; 2]| (p[0] - end[0]).powi(2) + (p[1] - end[1]).powi(2);
        seeds.sort_unstable_by(|a, b| {
            cost(*a)
                .total_cmp(&cost(*b))
                .then(a[0].total_cmp(&b[0]))
                .then(a[1].total_cmp(&b[1]))
        });
        seeds.dedup();
        Ok(seeds)
    }
    pub fn areas(&self) -> MaterialAreas {
        MaterialAreas {
            estimate_mm2: self.grid.areas.estimate_mm2.max(0.0),
            possible_mm2: self.grid.areas.possible_mm2.max(0.0),
        }
    }

    /// Solo evidencia de ausencia de material nominal a esta Z. No valida
    /// modelo, obstaculos, profundidad, ni el perfil fisico de una toroidal.
    pub fn nominal_material_clear(
        &self,
        a: [f64; 2],
        b: [f64; 2],
        cancel: &AtomicBool,
    ) -> Result<bool, String> {
        self.grid.clear(a, b, cancel)
    }

    /// Un cruce paralelo a la cara del bruto puede ser tangente sin penetrar
    /// material. Dentro de esa envolvente se exige evidencia del barrido.
    pub(super) fn transverse_clear(&self, a: [f64; 2], b: [f64; 2], cancel: &AtomicBool)
        -> Result<bool, String>
    {
        check_cancel(cancel)?;
        let stock = self.geometry.level.inputs.stock;
        let radius = self.nominal_radius_mm();
        if (0..2).any(|axis| {
            a[axis] == b[axis]
                && (a[axis] - stock.max[axis] >= radius || stock.min[axis] - a[axis] >= radius)
        }) {
            return Ok(true);
        }
        self.nominal_material_clear(a, b, cancel)
    }

    /// Evalua una alternativa y restaura exactamente el estado inicial.
    pub fn preview_path(
        &mut self,
        points: &[[f64; 2]],
        start: PathStart,
        cancel: &AtomicBool,
    ) -> Result<SweepReport, String> {
        let geometry = &mut self.geometry;
        self.grid.evaluate(points, start, false, cancel, |a, b| {
            geometry.classify_segment_envelope(a, b, cancel)
        })
    }

    /// Dos pasadas hipoteticas independientes, con material actualizado entre
    /// ellas y restauracion al terminar. No se mecaniza el hueco entre ambas.
    #[cfg(test)]
    pub(super) fn preview_independent_pair(
        &mut self,
        first: [[f64; 2]; 2],
        second: [[f64; 2]; 2],
        cancel: &AtomicBool,
    ) -> Result<SweepReport, String> {
        let geometry = &mut self.geometry;
        self.grid.evaluate_inner(
            &[first[0], first[1], second[0], second[1]],
            PathStart::AssumeEntry,
            false,
            true,
            cancel,
            |a, b| geometry.classify_segment_envelope(a, b, cancel),
        )
    }

    /// Consultar la misma geometria vinculada al material de este nivel.
    /// No modifica material ni convierte un candidato en movimiento.
    #[cfg(test)]
    pub(super) fn classify_link_segment(
        &mut self,
        a: [f64; 2],
        b: [f64; 2],
        cancel: &AtomicBool,
    ) -> Result<CenterClass, String> {
        self.geometry.classify_segment_envelope(a, b, cancel)
    }

    /// La proyeccion se comprueba a la Z final: el cilindro superior de
    /// cualquier punto de descenso es subconjunto del de esa Z. Ademas,
    /// no permitir material inicial por encima de la cota axial autorizada.
    pub(super) fn classify_access_segment(
        &mut self,
        a: [f64; 2],
        b: [f64; 2],
        cut_top: f64,
        cancel: &AtomicBool,
    ) -> Result<(CenterClass, bool), String> {
        if let Some(section) = &self.geometry.planar {
            let class = section.classify(
                a,
                b,
                0.0,
                self.geometry.level.inputs.radial_reserve_mm,
                cancel,
            )?;
            // En la vista 2D cada capa empieza en el techo del paso nominal.
            let axial = self.geometry.level.material.max_upper_z <= cut_top;
            return Ok((class, axial));
        }
        let (p, extra) = super::passes::segment_envelope(a, b)?;
        let class = self.geometry.classify_region(p, extra, cancel)?;
        if !matches!(class, CenterClass::PossibleCut | CenterClass::Transit) {
            return Ok((class, false));
        }
        let axial_clear = self
            .geometry
            .level
            .axial_clear_region(p, extra, cut_top, cancel)?;
        Ok((class, axial_clear))
    }

    /// Usar envolvente de las cuatro esquinas, incluso con redondeo del centro.
    pub(super) fn classify_access_cell(
        &mut self,
        lo: [f64; 2],
        hi: [f64; 2],
        cut_top: f64,
        cancel: &AtomicBool,
    ) -> Result<(CenterClass, bool), String> {
        let (p, extra) = super::cell_envelope(super::AreaXY {
            x_min: lo[0],
            x_max: hi[0],
            y_min: lo[1],
            y_max: hi[1],
        })?;
        let class = self.geometry.classify_region(p, extra, cancel)?;
        if !matches!(class, CenterClass::PossibleCut | CenterClass::Transit) {
            return Ok((class, false));
        }
        Ok((
            class,
            self.geometry
                .level
                .axial_clear_region(p, extra, cut_top, cancel)?,
        ))
    }

    /// Relajar SOLO la reserva lateral durante un contorno. Restablecerla
    /// tambien al devolver error; el estado del plan es privado al llamante.
    pub(super) fn with_radial_reserve<T>(
        &mut self,
        reserve: f64,
        f: impl FnOnce(&mut Self) -> Result<T, String>,
    ) -> Result<T, String> {
        let saved = self.geometry.level.inputs.radial_reserve_mm;
        if !reserve.is_finite() || reserve < 0.0 || reserve > saved {
            return Err("Reserva complementaria invalida".into());
        }
        self.geometry.level.inputs.radial_reserve_mm = reserve;
        let result = f(self);
        self.geometry.level.inputs.radial_reserve_mm = saved;
        result
    }

    /// Muestras del material restante, no centros admisibles de herramienta.
    /// Usar radio numerico pequeno para clasificar el punto fisico, no D/2.
    /// Las areas se estiman con las mismas celdas que el barrido nominal.
    pub(super) fn residual_breakdown(
        &mut self,
        max_samples: usize,
        cancel: &AtomicBool,
    ) -> Result<ResidualBreakdown, String> {
        self.residual_impl(max_samples, None, cancel)
    }
    pub(super) fn residual_targets(
        &mut self,
        max_samples: usize,
        cancel: &AtomicBool,
    ) -> Result<Vec<[f64; 2]>, String> {
        let mut points = Vec::new();
        self.residual_impl(max_samples, Some(&mut points), cancel)?;
        Ok(points)
    }
    /// Ultimo segmento confirmado, no una posicion hipotetica de entrada.
    pub(super) fn last_confirmed_motion(&self) -> Option<[[f64; 2]; 2]> {
        let &(a, b) = self.grid.sweeps.last()?;
        (a != b && self.grid.position == Some(b)).then_some([a, b])
    }
    pub(super) fn planar_contours(
        &self,
        reserve: f64,
        max_points: usize,
        cancel: &AtomicBool,
    ) -> Result<Option<Vec<Vec<[f64; 2]>>>, String> {
        self.geometry
            .planar
            .as_ref()
            .filter(|section| !section.uses_grid())
            .map(|section| section.contours(reserve, max_points, cancel))
            .transpose()
    }

    pub(super) fn uses_z_grid(&self) -> bool {
        self.geometry.planar.as_ref().is_some_and(|p| p.uses_grid())
    }

    pub(super) fn nominal_radius_mm(&self) -> f64 {
        self.grid.radius
    }
    fn residual_impl(
        &mut self,
        max_samples: usize,
        mut targets: Option<&mut Vec<[f64; 2]>>,
        cancel: &AtomicBool,
    ) -> Result<ResidualBreakdown, String> {
        use super::{ContactQuery, CutterGeometry, Rect};
        let geometry = &mut *self.geometry;
        let grid = &self.grid;
        let input = geometry.level.inputs;
        let mut out = ResidualBreakdown::default();
        let nx = grid.edges[0].len() - 1;
        for (index, &flags) in grid.cells.iter().enumerate() {
            if index % 1024 == 0 {
                check_cancel(cancel)?;
            }
            if flags & ESTIMATE == 0 {
                continue;
            }
            check_cancel(cancel)?;
            if out.samples >= max_samples {
                return Err("Presupuesto de muestras de residual agotado".into());
            }
            out.samples += 1;
            let cell = grid.cell(index % nx, index / nx)?;
            let p = cell.center;
            let (inside, outside) =
                geometry
                    .level
                    .material
                    .flags(p, 0.0, input.z_mm, input.operation, cancel)?;
            if !inside || outside {
                out.outside_operation_estimate_mm2 += cell.area;
                continue;
            }
            // La muestra no puede estar bajo el disco de un centro autorizado
            // si ella misma esta fuera del espacio XY o bajo un obstaculo.
            let mut blocked = !Rect::area(input.workspace).contains_disk(p, 0.0);
            for (i, &obstacle) in input.obstacles.iter().enumerate() {
                if i % 4096 == 0 {
                    check_cancel(cancel)?;
                }
                let present = obstacle.max[2] >= input.z_mm
                    && (geometry.planar.is_none() || obstacle.min[2] <= input.z_mm);
                blocked |= present && Rect::of(obstacle).touches(p, 0.0);
            }
            if blocked {
                out.blocked_estimate_mm2 += cell.area;
                continue;
            }
            let guard = margin(p[0].abs().max(p[1].abs()));
            let known_protected = geometry
                .planar
                .as_ref()
                .is_some_and(|s| s.protected_sample(index, nx, p, guard));
            let mut protected = |reserve: f64| -> Result<bool, String> {
                let r = (guard + reserve).next_up();
                let diameter = 2.0 * r;
                if !diameter.is_finite()
                    || !((r + input.allowance_mm) * (r + input.allowance_mm)).is_finite()
                {
                    return Err("Consulta de residual fuera de rango".into());
                }
                if let Some(section) = &geometry.planar {
                    return section.model_blocked(p, p, r + input.allowance_mm, cancel);
                }
                let q = ContactQuery {
                    x_model: p[0],
                    y_model: p[1],
                    cutter: CutterGeometry::Flat {
                        diameter_model: diameter,
                    },
                    allowance_model: input.allowance_mm,
                };
                let h = geometry
                    .solver
                    .as_mut()
                    .ok_or("Falta solver STL de residual")?
                    .solve(q, cancel)
                    .map_err(|e| e.to_string())?
                    .tip_z_model;
                if h.is_some_and(|v| !v.is_finite()) {
                    return Err("Contacto de residual no finito".into());
                }
                Ok(h.is_some_and(|v| v > input.z_mm))
            };
            if known_protected || protected(0.0)? {
                out.protected_estimate_mm2 += cell.area;
            } else if input.radial_reserve_mm > 0.0 && protected(input.radial_reserve_mm)? {
                out.reserve_band_estimate_mm2 += cell.area;
            } else {
                out.unresolved_estimate_mm2 += cell.area;
                if let Some(points) = targets.as_deref_mut() {
                    push(points, p)?;
                }
            }
        }
        check_cancel(cancel)?;
        if !out.total_estimate_mm2().is_finite() {
            return Err("Area de residual fuera de rango".into());
        }
        Ok(out)
    }

    /// Confirma exclusivamente material interno de planificacion. El acceso
    /// inicial y los movimientos XYZ deben validarse en etapas posteriores.
    pub fn commit_path(
        &mut self,
        points: &[[f64; 2]],
        start: PathStart,
        cancel: &AtomicBool,
    ) -> Result<SweepReport, String> {
        let geometry = &mut self.geometry;
        self.grid.evaluate(points, start, true, cancel, |a, b| {
            geometry.classify_segment_envelope(a, b, cancel)
        })
    }
}

#[cfg(test)]
mod tests {
    use super::super::LevelInputs;
    use super::*;
    use cam_libre_visor::cam_geometry::tool_profile::CutterGeometry;
    use cam_libre_visor::cam_inputs::{AreaXY, Bounds};
    use std::sync::atomic::Ordering;

    fn inputs() -> LevelInputs<'static> {
        let stock = Bounds {
            min: [0.0; 3],
            max: [20.0, 20.0, 10.0],
        };
        LevelInputs {
            stock,
            operation: stock,
            workspace: AreaXY {
                x_min: -5.0,
                x_max: 25.0,
                y_min: -5.0,
                y_max: 25.0,
            },
            obstacles: &[],
            cutter: CutterGeometry::Flat {
                diameter_model: 2.0,
            },
            allowance_mm: 0.0,
            radial_reserve_mm: 0.0,
            z_mm: 4.0,
            material: MaterialInput::Original,
        }
    }

    fn params() -> MaterialParameters {
        MaterialParameters {
            cell_mm: 0.1,
            load_sample_mm: 0.5,
            boundary_resolution_mm: 0.025,
        }
    }

    fn limits() -> MaterialLimits {
        MaterialLimits {
            max_cells: 100_000,
            max_cell_visits: 1_000_000,
            max_samples: 1_000,
            max_geometry_queries: 10_000,
            max_saved_segments: 1_000,
        }
    }

    fn grid(
        input: LevelInputs<'_>,
        params: MaterialParameters,
        limits: MaterialLimits,
        cancel: &AtomicBool,
    ) -> Grid {
        Grid::new(&Level::new(input, cancel).unwrap(), params, limits, cancel).unwrap()
    }

    fn free(_: [f64; 2], _: [f64; 2]) -> Result<CenterClass, String> {
        Ok(CenterClass::PossibleCut)
    }

    fn close(a: f64, b: f64) {
        assert!((a - b).abs() < 1e-7, "{a} != {b}");
    }

    #[test]
    fn rough_z_material_slot_stepover_and_repeated_path() {
        let cancel = AtomicBool::new(false);
        let mut g = grid(inputs(), params(), limits(), &cancel);
        close(g.areas.estimate_mm2, 400.0);
        let first = [[-2.0, 5.0], [22.0, 5.0]];
        let r = g
            .evaluate(&first, PathStart::AssumeEntry, true, &cancel, free)
            .unwrap();
        close(r.entry_estimate_mm2, 0.0);
        close(r.removed_estimate_mm2, 40.0);
        assert_eq!(r.samples.len(), 48);
        assert_eq!(r.samples.first().unwrap().points_mm[0], first[0]);
        assert_eq!(r.samples.last().unwrap().points_mm[1], first[1]);
        for pair in r.samples.windows(2) {
            assert_eq!(pair[0].points_mm[1], pair[1].points_mm[0]);
        }
        for s in &r.samples[10..38] {
            close(s.load_ratio, 1.0);
        }
        assert!(r.remaining_possible_mm2 >= r.remaining_estimate_mm2);
        assert!(g.clear([22.0, 5.0], [-1.0, 5.0], &cancel).unwrap());
        assert!(!g.clear([2.0, 6.0], [18.0, 6.0], &cancel).unwrap());
        let repeated = g
            .evaluate(
                &[first[1], first[0]],
                PathStart::Continue,
                true,
                &cancel,
                free,
            )
            .unwrap();
        assert_eq!(repeated.removed_estimate_mm2, 0.0);
        assert!(repeated.samples.iter().all(|s| s.load_ratio == 0.0));
        let next = g
            .evaluate(
                &[[-2.0, 6.0], [22.0, 6.0]],
                PathStart::AssumeEntry,
                true,
                &cancel,
                free,
            )
            .unwrap();
        close(next.removed_estimate_mm2, 20.0);
        for s in &next.samples[10..38] {
            close(s.load_ratio, 0.5);
        }
        close(g.areas.estimate_mm2, 340.0);
    }

    #[test]
    fn rough_z_material_independent_pair_without_bridge() {
        let cancel = AtomicBool::new(false);
        let mut g = grid(inputs(), params(), limits(), &cancel);
        let before = g.cells.clone();
        let areas = g.areas;
        for (y, expected) in [(6.0, 60.0), (10.0, 80.0)] {
            let first = [[-2.0, 5.0], [22.0, 5.0]];
            let second = [[-2.0, y], [22.0, y]];
            let points = [first[0], first[1], second[0], second[1]];
            let preview = g
                .evaluate_inner(&points, PathStart::AssumeEntry, false, true, &cancel, free)
                .unwrap();
            close(preview.removed_estimate_mm2, expected);
            close(preview.entry_estimate_mm2, 0.0);
            assert_eq!(preview.samples.len(), 96);
            assert_eq!(g.cells, before);
            assert_eq!(g.areas, areas);
            assert_eq!(g.position, None);
            assert!(g.sweeps.is_empty());
            let mut reference = grid(inputs(), params(), limits(), &cancel);
            let a = reference
                .evaluate(&first, PathStart::AssumeEntry, true, &cancel, free)
                .unwrap();
            let b = reference
                .evaluate(&second, PathStart::AssumeEntry, true, &cancel, free)
                .unwrap();
            close(
                preview.removed_estimate_mm2,
                a.removed_estimate_mm2 + b.removed_estimate_mm2,
            );
            close(preview.remaining_possible_mm2, b.remaining_possible_mm2);
            assert!(
                g.evaluate_inner(&points, PathStart::AssumeEntry, true, true, &cancel, free)
                    .is_err()
            );
            // Fallo al certificar la segunda entrada: revertir tambien la primera.
            assert!(
                g.evaluate_inner(
                    &points,
                    PathStart::AssumeEntry,
                    false,
                    true,
                    &cancel,
                    |a, b| {
                        if a == second[0] && b == second[0] {
                            Err("Fallo de prueba".into())
                        } else {
                            free(a, b)
                        }
                    }
                )
                .is_err()
            );
            assert_eq!(g.cells, before);
            assert_eq!(g.areas, areas);
            assert_eq!(g.position, None);
            assert!(g.sweeps.is_empty());
        }
    }

    #[test]
    fn rough_z_material_preview_exact_rollback_and_commit() {
        let cancel = AtomicBool::new(false);
        let mut g = grid(inputs(), params(), limits(), &cancel);
        let before = (g.cells.clone(), g.areas, g.position, g.sweeps.clone());
        let path = [[5.0, 5.0], [10.0, 5.0], [10.0, 10.0]];
        let preview = g
            .evaluate(&path, PathStart::AssumeEntry, false, &cancel, free)
            .unwrap();
        assert!(preview.entry_estimate_mm2 > 0.0);
        close(
            preview.removed_estimate_mm2,
            preview.entry_estimate_mm2
                + preview
                    .samples
                    .iter()
                    .map(|s| s.removed_estimate_mm2)
                    .sum::<f64>(),
        );
        assert_eq!(
            (&g.cells, g.areas, g.position, &g.sweeps),
            (&before.0, before.1, before.2, &before.3)
        );
        let commit = g
            .evaluate(&path, PathStart::AssumeEntry, true, &cancel, free)
            .unwrap();
        assert_eq!(preview, commit);
        assert_eq!(g.position, Some(path[2]));
        assert!(
            g.evaluate(&[path[0]], PathStart::Continue, true, &cancel, free)
                .is_err()
        );
    }

    #[test]
    fn rough_z_material_irregular_source_preserves_cell_boundaries() {
        let cancel = AtomicBool::new(false);
        let upper_z = [0.0, 8.0, 0.0, 8.0, 0.0, 0.0];
        let g = grid(
            LevelInputs {
                material: MaterialInput::UpperHeightCells {
                    cells: [3, 2],
                    upper_z: &upper_z,
                },
                ..inputs()
            },
            MaterialParameters {
                cell_mm: 8.0,
                ..params()
            },
            limits(),
            &cancel,
        );
        close(g.areas.estimate_mm2, 400.0 / 3.0);
        assert_eq!(g.areas.estimate_mm2, g.areas.possible_mm2);
        assert_eq!(g.edges[0][1], 20.0 / 3.0);
        assert_eq!(g.edges[1][2], 10.0);
        // Large cells can conservatively reject clearance near a border.
        assert!(g.clear([-3.0, 5.0], [-3.0, 15.0], &cancel).unwrap());
        assert!(!g.clear([10.0, 5.0], [10.0, 5.0], &cancel).unwrap());
        let fine = grid(
            LevelInputs {
                material: MaterialInput::UpperHeightCells {
                    cells: [3, 2],
                    upper_z: &upper_z,
                },
                ..inputs()
            },
            params(),
            limits(),
            &cancel,
        );
        assert!(fine.clear([3.0, 5.0], [3.0, 5.0], &cancel).unwrap());
        assert!(!fine.clear([10.0, 5.0], [10.0, 5.0], &cancel).unwrap());
    }

    #[test]
    fn rough_z_material_sample_removed_is_not_cell_clearance() {
        let cancel = AtomicBool::new(false);
        let mut g = grid(
            inputs(),
            MaterialParameters {
                cell_mm: 1.0,
                ..params()
            },
            limits(),
            &cancel,
        );
        let r = g
            .evaluate(&[[0.5, 0.5]], PathStart::AssumeEntry, true, &cancel, free)
            .unwrap();
        assert_eq!(r.entry_estimate_mm2, 3.0);
        assert_eq!(g.cells[1], POSSIBLE); // centro en el disco, esquinas fuera
        assert!(g.clear([0.5, 0.5], [0.5, 0.5], &cancel).unwrap()); // repeticion exacta
        assert!(!g.clear([1.6, 0.5], [1.6, 0.5], &cancel).unwrap());
    }

    #[test]
    fn rough_z_material_geometry_rejection_and_cancel_are_atomic() {
        let cancel = AtomicBool::new(false);
        let mut g = grid(inputs(), params(), limits(), &cancel);
        let before = (g.cells.clone(), g.areas);
        let path = [[-2.0, 5.0], [8.0, 5.0], [12.0, 5.0]];
        let err = g.evaluate(&path, PathStart::AssumeEntry, true, &cancel, |a, b| {
            Ok(if a[0].max(b[0]) > 10.0 {
                CenterClass::ProtectedModel
            } else {
                CenterClass::PossibleCut
            })
        });
        assert!(err.is_err());
        assert_eq!((&g.cells, g.areas), (&before.0, before.1));
        assert!(g.sweeps.is_empty() && g.position.is_none());
        let mut calls = 0;
        assert!(
            g.evaluate(&path, PathStart::AssumeEntry, true, &cancel, |_, _| {
                calls += 1;
                if calls == 3 {
                    cancel.store(true, Ordering::Relaxed);
                }
                Ok(CenterClass::PossibleCut)
            })
            .is_err()
        );
        assert_eq!((&g.cells, g.areas), (&before.0, before.1));
        assert!(g.sweeps.is_empty() && g.position.is_none());
    }

    #[test]
    fn rough_z_material_subdivision_and_budgets() {
        let cancel = AtomicBool::new(false);
        let path = [[-2.0, 5.0], [22.0, 5.0]];
        let mut g = grid(inputs(), params(), limits(), &cancel);
        let r = g
            .evaluate(&path, PathStart::AssumeEntry, false, &cancel, |a, b| {
                Ok(if (a[0] - b[0]).abs() <= 2.0 {
                    CenterClass::PossibleCut
                } else {
                    CenterClass::OutsideWorkspace
                })
            })
            .unwrap();
        assert!(r.geometry_queries > 2);
        for limit in [
            MaterialLimits {
                max_cell_visits: 100,
                ..limits()
            },
            MaterialLimits {
                max_samples: 1,
                ..limits()
            },
            MaterialLimits {
                max_geometry_queries: 1,
                ..limits()
            },
            MaterialLimits {
                max_saved_segments: 1,
                ..limits()
            },
        ] {
            let mut g = grid(inputs(), params(), limit, &cancel);
            let before = (g.cells.clone(), g.areas);
            assert!(
                g.evaluate(&path, PathStart::AssumeEntry, true, &cancel, free)
                    .is_err()
            );
            assert_eq!((&g.cells, g.areas), (&before.0, before.1));
            assert!(g.position.is_none() && g.sweeps.is_empty());
        }
        let level = Level::new(inputs(), &cancel).unwrap();
        assert!(
            Grid::new(
                &level,
                params(),
                MaterialLimits {
                    max_cells: 10,
                    ..limits()
                },
                &cancel
            )
            .is_err()
        );
        assert!(
            Grid::new(
                &level,
                MaterialParameters {
                    cell_mm: f64::NAN,
                    ..params()
                },
                limits(),
                &cancel
            )
            .is_err()
        );
    }

    #[test]
    fn rough_z_material_lab_simple_stock_straight_passes() {
        // Caso 09: 100 x 66, D6, 40 %. Solo barridos de las 30 rectas;
        // no es un ensayo de giros, enlaces, entradas ni tiempo de ciclo.
        let cancel = AtomicBool::new(false);
        let stock = Bounds {
            min: [0.0; 3],
            max: [100.0, 66.0, 10.0],
        };
        let mut g = grid(
            LevelInputs {
                stock,
                operation: stock,
                workspace: AreaXY {
                    x_min: -18.0,
                    x_max: 118.0,
                    y_min: -18.0,
                    y_max: 84.0,
                },
                cutter: CutterGeometry::Flat {
                    diameter_model: 6.0,
                },
                ..inputs()
            },
            MaterialParameters {
                cell_mm: 0.25,
                load_sample_mm: 1.0,
                ..params()
            },
            MaterialLimits {
                max_cells: 200_000,
                ..limits()
            },
            &cancel,
        );
        let mut removed = 0.0;
        for row in 0..30 {
            let y = -3.0 + (row as f64 + 0.5) * 2.4;
            let path = [[-3.0, y], [103.0, y]];
            let report = g
                .evaluate(&path, PathStart::AssumeEntry, true, &cancel, free)
                .unwrap();
            removed += report.removed_estimate_mm2;
        }
        close(removed, 6600.0);
        close(g.areas.estimate_mm2, 0.0);
        assert!(g.areas.possible_mm2 >= 0.0);
    }

    #[test]
    fn rough_z_material_empty_level_and_nominal_toroidal_equivalence() {
        let cancel = AtomicBool::new(false);
        let mut empty = grid(
            LevelInputs {
                z_mm: 10.0,
                ..inputs()
            },
            params(),
            limits(),
            &cancel,
        );
        assert_eq!(empty.areas.estimate_mm2, 0.0);
        assert!(empty.clear([0.0, 0.0], [20.0, 20.0], &cancel).unwrap());
        let path = [[-2.0, 5.0], [22.0, 5.0]];
        assert_eq!(
            empty
                .evaluate(&path, PathStart::AssumeEntry, true, &cancel, free)
                .unwrap()
                .removed_estimate_mm2,
            0.0
        );
        let mut flat = grid(inputs(), params(), limits(), &cancel);
        let mut torus = grid(
            LevelInputs {
                cutter: CutterGeometry::BullNose {
                    diameter_model: 2.0,
                    corner_radius_model: 0.5,
                },
                ..inputs()
            },
            params(),
            limits(),
            &cancel,
        );
        let a = flat
            .evaluate(&path, PathStart::AssumeEntry, true, &cancel, free)
            .unwrap();
        let b = torus
            .evaluate(&path, PathStart::AssumeEntry, true, &cancel, free)
            .unwrap();
        assert_eq!(a, b);
        assert_eq!(flat.cells, torus.cells);
    }
}
