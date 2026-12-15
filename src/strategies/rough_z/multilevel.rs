//! Ejecucion nominal multinivel. No genera NC ni transfiere material fisico
//! a otras operaciones. Cada nivel utiliza el planificador Z existente.
use super::contours::{
    ComplementAccess, ComplementLimits, ComplementParameters, ComplementedLevel, FeedBlock,
};
use super::entries::{EntryKind, EntryLimits, EntryParameters, EntryPath};
use super::material::{
    Capsule, MaterialAreas, MaterialLimits, MaterialParameters, ResidualBreakdown,
};
use super::passes::{PassLimits, PassParameters, segment_envelope};
use super::planning::{PassSense, PlanningLimits};
use super::turns::{TurnLimits, TurnParameters};
use super::{
    AreaXY, Bounds, ContactEngineLimits, ContactQuery, CutterGeometry, GeometryAffine, Level,
    LevelGeometry, LevelInputs, Material, MaterialInput, Rect, cell_envelope, check_cancel,
    valid_bounds,
};
use std::{ops::Range, path::Path, sync::atomic::AtomicBool};

type XY = [f64; 2];
type XYZ = [f64; 3];

#[derive(Clone, Copy, Debug)]
pub struct LayerParameters {
    pub passes: PassParameters,
    pub material: MaterialParameters,
    pub sense: PassSense,
    pub turns: TurnParameters,
    pub entries: EntryParameters,
    pub complements: ComplementParameters,
    /// Porcentaje del paso Z efectivo. approach_z_mm es el despeje global.
    pub void_height_percent: f64,
}
#[derive(Clone, Copy, Debug)]
pub struct LayerLimits {
    pub passes: PassLimits,
    pub material: MaterialLimits,
    pub planning: PlanningLimits,
    pub turns: TurnLimits,
    pub entries: EntryLimits,
    pub complements: ComplementLimits,
    pub max_levels: usize,
    pub max_moves: usize,
    /// Presupuestos acumulados de la ejecucion multinivel.
    pub max_height_cell_visits: usize,
    pub max_transfer_queries: usize,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MoveKind {
    Lift,
    Traverse,
    Entry,
    Cut,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LayerMove {
    pub from_mm: XYZ,
    pub to_mm: XYZ,
    pub kind: MoveKind,
    /// Todos son desplazamientos controlados; no se emiten rapidos NC.
    pub feed_mm_min: f64,
    pub stop_after: bool,
}
#[derive(Clone, Debug, PartialEq)]
pub struct LayerRecord {
    pub z_mm: f64,
    pub step_mm: f64,
    pub moves: Range<usize>,
    pub main_passes: usize,
    pub complements: usize,
    pub deferred: usize,
    pub entry_not_found: usize,
    pub remaining: MaterialAreas,
    pub residual: ResidualBreakdown,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LayerStatus {
    ReachedFloor,
    /// Se alcanzo la ultima cota, pero quedan residuos sin resolver.
    Incomplete,
    /// Se ha ejecutado solo el prefijo certificado, con retirada final.
    Blocked {
        z_mm: f64,
    },
}
#[derive(Debug, PartialEq)]
pub struct LayeredPlan {
    pub start_mm: Option<XYZ>,
    pub moves: Vec<LayerMove>,
    pub layers: Vec<LayerRecord>,
    pub status: LayerStatus,
    /// Alturas nominales conservadoras, solo para esta estrategia.
    pub height_cells: [usize; 2],
    pub upper_z_mm: Vec<f64>,
    pub raised_transfers: usize,
    pub global_transfers: usize,
    pub height_cell_visits: usize,
    pub transfer_queries: usize,
}
fn push<T>(v: &mut Vec<T>, x: T) -> Result<(), String> {
    v.try_reserve(1)
        .map_err(|_| "Memoria insuficiente para multinivel Z")?;
    v.push(x);
    Ok(())
}
fn positive(x: f64) -> bool {
    x.is_finite() && x > 0.0
}
fn xy(p: XYZ) -> XY {
    [p[0], p[1]]
}
fn xyz(p: XY, z: f64) -> XYZ {
    [p[0], p[1], z]
}
fn levels(
    top: f64,
    floor: f64,
    max_step: f64,
    cap: usize,
    cancel: &AtomicBool,
) -> Result<Vec<f64>, String> {
    if !top.is_finite() || !floor.is_finite() || !positive(max_step) || cap == 0 {
        return Err("Cotas o presupuesto multinivel invalidos".into());
    }
    let mut out = Vec::new();
    let mut previous = top;
    while previous > floor {
        check_cancel(cancel)?;
        let mut z = (previous - max_step).max(floor);
        if previous - z > max_step || z + max_step < previous {
            z = z.next_up();
        }
        if !z.is_finite() || z >= previous || previous - z > max_step || out.len() >= cap {
            return Err("Paso Z no representable o presupuesto de niveles agotado".into());
        }
        push(&mut out, z)?;
        previous = z;
    }
    Ok(out)
}

/// Rejilla uniforme sobre el bruto, como MaterialInput::UpperHeightCells.
/// Una columna solo baja si TODA la celda esta dentro de una capsula real.
struct Heights {
    stock: Bounds,
    dims: [usize; 2],
    values: Vec<f64>,
    step: XY,
    scale: f64,
}
impl Heights {
    fn new(
        inputs: LevelInputs<'_>,
        cell: f64,
        cap: usize,
        cancel: &AtomicBool,
    ) -> Result<Self, String> {
        let stock = inputs.stock;
        // Valida tambien alturas, dimensiones y representabilidad de la fuente.
        Material::new(stock, inputs.material, cancel)?;
        if !positive(cell) || cap == 0 {
            return Err("Resolucion de alturas invalida".into());
        }
        let source = match inputs.material {
            MaterialInput::Original => [1, 1],
            MaterialInput::UpperHeightCells { cells, .. } => cells,
        };
        let mut dims = [0; 2];
        for i in 0..2 {
            let n = ((stock.max[i] - stock.min[i]) / source[i] as f64 / cell)
                .ceil()
                .max(1.0);
            if !n.is_finite() || n >= usize::MAX as f64 || n > cap as f64 {
                return Err("Presupuesto de alturas agotado".into());
            }
            dims[i] = source[i]
                .checked_mul(n as usize)
                .ok_or("Dimensiones de alturas fuera de rango")?;
        }
        let n = dims[0]
            .checked_mul(dims[1])
            .ok_or("Dimensiones de alturas fuera de rango")?;
        if n > cap {
            return Err("Presupuesto de alturas agotado".into());
        }
        let step = std::array::from_fn(|i| (stock.max[i] - stock.min[i]) / dims[i] as f64);
        let scale = stock
            .min
            .into_iter()
            .chain(stock.max)
            .map(f64::abs)
            .fold(1.0, f64::max)
            .max(step[0])
            .max(step[1]);
        let mut result = Self {
            stock,
            dims,
            values: Vec::new(),
            step,
            scale,
        };
        result
            .values
            .try_reserve_exact(n)
            .map_err(|_| "Memoria insuficiente para alturas")?;
        for i in 0..2 {
            if step[i] <= 16.0 * f64::EPSILON * scale || !positive(step[i]) {
                return Err("Celda de altura no representable".into());
            }
        }
        for y in 0..dims[1] {
            for x in 0..dims[0] {
                if result.values.len() % 4096 == 0 {
                    check_cancel(cancel)?;
                }
                let (lo, hi) = result.bounds(x, y);
                let h = match inputs.material {
                    MaterialInput::Original => stock.max[2],
                    MaterialInput::UpperHeightCells { cells, upper_z } => {
                        // Maximo de las celdas fuente que intersectan el rectangulo.
                        // Tambien conserva columnas altas en desalineaciones de redondeo.
                        let old_step: XY = std::array::from_fn(|i| {
                            (stock.max[i] - stock.min[i]) / cells[i] as f64
                        });
                        let edge = |i: usize, k: usize| {
                            if k == cells[i] {
                                stock.max[i]
                            } else {
                                stock.min[i] + old_step[i] * k as f64
                            }
                        };
                        let a: [usize; 2] = std::array::from_fn(|i| {
                            (((lo[i] - stock.min[i]) / old_step[i]).floor() as usize)
                                .saturating_sub(1)
                                .min(cells[i] - 1)
                        });
                        let b: [usize; 2] = std::array::from_fn(|i| {
                            (((hi[i] - stock.min[i]) / old_step[i]).floor() as usize)
                                .saturating_add(1)
                                .min(cells[i] - 1)
                        });
                        let mut h = stock.min[2];
                        for j in a[1]..=b[1] {
                            for k in a[0]..=b[0] {
                                if edge(0, k) < hi[0]
                                    && edge(0, k + 1) > lo[0]
                                    && edge(1, j) < hi[1]
                                    && edge(1, j + 1) > lo[1]
                                {
                                    h = h.max(upper_z[j * cells[0] + k]);
                                }
                            }
                        }
                        h
                    }
                };
                result.values.push(h);
            }
        }
        Ok(result)
    }
    fn input(&self) -> MaterialInput<'_> {
        MaterialInput::UpperHeightCells {
            cells: self.dims,
            upper_z: &self.values,
        }
    }
    fn copy(&self) -> Result<Self, String> {
        let mut values = Vec::new();
        values
            .try_reserve_exact(self.values.len())
            .map_err(|_| "Memoria insuficiente para alturas de trabajo")?;
        values.extend_from_slice(&self.values);
        Ok(Self {
            stock: self.stock,
            dims: self.dims,
            values,
            step: self.step,
            scale: self.scale,
        })
    }
    fn bounds(&self, x: usize, y: usize) -> (XY, XY) {
        let edge = |i: usize, k: usize| {
            if k == self.dims[i] {
                self.stock.max[i]
            } else {
                self.stock.min[i] + self.step[i] * k as f64
            }
        };
        ([edge(0, x), edge(1, y)], [edge(0, x + 1), edge(1, y + 1)])
    }
    fn range(&self, a: XY, b: XY, r: f64) -> ([usize; 2], [usize; 2]) {
        (
            std::array::from_fn(|i| {
                (((a[i].min(b[i]) - r - self.stock.min[i]) / self.step[i]).floor() as usize)
                    .saturating_sub(1)
                    .min(self.dims[i] - 1)
            }),
            std::array::from_fn(|i| {
                (((a[i].max(b[i]) + r - self.stock.min[i]) / self.step[i]).floor() as usize)
                    .saturating_add(1)
                    .min(self.dims[i] - 1)
            }),
        )
    }
    fn envelope(&self, x: usize, y: usize) -> Result<(XY, f64), String> {
        let (lo, hi) = self.bounds(x, y);
        cell_envelope(AreaXY {
            x_min: lo[0],
            x_max: hi[0],
            y_min: lo[1],
            y_max: hi[1],
        })
    }
    fn mark(
        &mut self,
        a: XY,
        b: XY,
        r: f64,
        z: f64,
        budget: &mut Budget,
        cancel: &AtomicBool,
    ) -> Result<(), String> {
        let c = Capsule::new(a, b, r, self.scale)?;
        let (lo, hi) = self.range(a, b, r + c.guard);
        for y in lo[1]..=hi[1] {
            for x in lo[0]..=hi[0] {
                budget.cell(cancel)?;
                let k = y * self.dims[0] + x;
                if self.values[k] <= z {
                    continue;
                }
                let (p, half) = self.envelope(x, y)?;
                if c.distance(p)? + half + 2.0 * c.guard <= r {
                    self.values[k] = z;
                }
            }
        }
        Ok(())
    }
    fn clear(
        &self,
        a: XY,
        b: XY,
        r: f64,
        z: f64,
        budget: &mut Budget,
        cancel: &AtomicBool,
    ) -> Result<bool, String> {
        if z >= self.stock.max[2] {
            return Ok(true);
        }
        let c = Capsule::new(a, b, r, self.scale)?;
        let (lo, hi) = self.range(a, b, r + c.guard);
        for y in lo[1]..=hi[1] {
            for x in lo[0]..=hi[0] {
                budget.cell(cancel)?;
                if self.values[y * self.dims[0] + x] <= z {
                    continue;
                }
                let (p, half) = self.envelope(x, y)?;
                if c.distance(p)? <= r + half + c.guard {
                    return Ok(false);
                }
            }
        }
        Ok(true)
    }
}
struct Budget {
    cells: usize,
    queries: usize,
    limits: LayerLimits,
}
impl Budget {
    fn cell(&mut self, cancel: &AtomicBool) -> Result<(), String> {
        if self.cells >= self.limits.max_height_cell_visits {
            return Err("Presupuesto de celdas multinivel agotado".into());
        }
        self.cells += 1;
        if self.cells % 4096 == 0 {
            check_cancel(cancel)?;
        }
        Ok(())
    }
    fn query(&mut self, cancel: &AtomicBool) -> Result<(), String> {
        check_cancel(cancel)?;
        if self.queries >= self.limits.max_transfer_queries {
            return Err("Presupuesto de traslados multinivel agotado".into());
        }
        self.queries += 1;
        Ok(())
    }
}

/// Geometria a la altura REAL del traslado (no a la Z final del nivel).
/// Envolvente del cilindro nominal ascendente, con subdivisiones acotadas.
fn geometry_clear(
    g: &mut LevelGeometry<'_>,
    a: XY,
    b: XY,
    z: f64,
    resolution: f64,
    budget: &mut Budget,
    cancel: &AtomicBool,
) -> Result<bool, String> {
    let mut pending = Vec::new();
    push(&mut pending, (a, b))?;
    while let Some((a, b)) = pending.pop() {
        budget.query(cancel)?;
        let (p, extra) = segment_envelope(a, b)?;
        let r = g.level.footprint(p, extra)?;
        let i = g.level.inputs;
        let mut clear = Rect::area(i.workspace).contains_disk(p, r)
            && !i
                .obstacles
                .iter()
                .any(|o| o.max[2] >= z && Rect::of(*o).touches(p, r));
        if clear {
            let h = g
                .solver
                .solve(
                    ContactQuery {
                        x_model: p[0],
                        y_model: p[1],
                        cutter: CutterGeometry::Flat {
                            diameter_model: 2.0 * r,
                        },
                        allowance_model: i.allowance_mm,
                    },
                    cancel,
                )
                .map_err(|e| e.to_string())?
                .tip_z_model;
            if h.is_some_and(|h| !h.is_finite()) {
                return Err("Contacto de traslado no finito".into());
            }
            clear = h.is_none_or(|h| h <= z);
        }
        if clear {
            continue;
        }
        let d = (a[0] - b[0]).hypot(a[1] - b[1]);
        if d <= resolution {
            return Ok(false);
        }
        let m = std::array::from_fn(|i| a[i] + (b[i] - a[i]) * 0.5);
        if m == a || m == b {
            return Err("Subdivision de traslado no representable".into());
        }
        push(&mut pending, (m, b))?;
        push(&mut pending, (a, m))?;
    }
    Ok(true)
}
struct Execution {
    start: Option<XYZ>,
    position: Option<XYZ>,
    moves: Vec<LayerMove>,
    raised: usize,
    global: usize,
    cap: usize,
}
impl Execution {
    fn stop(&mut self) {
        if let Some(last) = self.moves.last_mut() {
            last.stop_after = true;
        }
    }
    fn move_to(
        &mut self,
        to: XYZ,
        kind: MoveKind,
        feed: f64,
        stop_after: bool,
        cancel: &AtomicBool,
    ) -> Result<(), String> {
        check_cancel(cancel)?;
        if !to.into_iter().all(f64::is_finite) || !positive(feed) {
            return Err("Movimiento multinivel invalido".into());
        }
        let from = self.position.ok_or("Movimiento sin posicion inicial")?;
        if from == to {
            if stop_after {
                self.stop();
            }
            return Ok(());
        }
        if self.moves.len() >= self.cap {
            return Err("Presupuesto de movimientos multinivel agotado".into());
        }
        push(
            &mut self.moves,
            LayerMove {
                from_mm: from,
                to_mm: to,
                kind,
                feed_mm_min: feed,
                stop_after,
            },
        )?;
        self.position = Some(to);
        Ok(())
    }
    fn transfer(
        &mut self,
        e: &EntryPath,
        g: &mut LevelGeometry<'_>,
        heights: &Heights,
        z: f64,
        step: f64,
        p: LayerParameters,
        budget: &mut Budget,
        cancel: &AtomicBool,
    ) -> Result<(), String> {
        let first = *e.points.first().ok_or("Entrada sin puntos")?;
        let second = *e.points.get(1).ok_or("Entrada sin descenso")?;
        let safe = p.entries.approach_z_mm;
        let feed = p.complements.feed.void_mm_min;
        if first[2] != safe || xy(first) != xy(second) || second[2] >= safe {
            return Err("Entrada incompatible con traslado XYZ".into());
        }
        let dest = xy(first);
        let resolution = p.entries.boundary_resolution_mm;
        if self.position.is_none() {
            if !geometry_clear(g, dest, dest, safe, resolution, budget, cancel)? {
                return Err("Inicio a Z global no certificado".into());
            }
            self.start = Some(first);
            self.position = Some(first);
            return Ok(());
        }
        let old = self.position.unwrap();
        let source = xy(old);
        let local = (z + step * p.void_height_percent / 100.0)
            .max(old[2])
            .max(second[2]);
        let r = g.level.radius;
        let use_local = !matches!(e.kind, EntryKind::Ramp | EntryKind::Helix)
            && local > z
            && local < safe
            && heights.clear(source, dest, r, local, budget, cancel)?
            && geometry_clear(g, source, dest, local, resolution, budget, cancel)?;
        let h = if use_local {
            self.raised += 1;
            local
        } else {
            if !geometry_clear(g, source, dest, safe, resolution, budget, cancel)? {
                return Err("Traslado a Z global no certificado".into());
            }
            self.global += 1;
            safe
        };
        self.stop();
        // La elevacion vertical conserva XY de un barrido ya confirmado.
        self.move_to(xyz(source, h), MoveKind::Lift, feed, true, cancel)?;
        self.move_to(xyz(dest, h), MoveKind::Traverse, feed, true, cancel)?;
        Ok(())
    }
    fn entry(
        &mut self,
        e: &EntryPath,
        block: &FeedBlock,
        g: &mut LevelGeometry<'_>,
        heights: &mut Heights,
        z: f64,
        step: f64,
        p: LayerParameters,
        budget: &mut Budget,
        cancel: &AtomicBool,
    ) -> Result<(), String> {
        let feed = block
            .entry_feed_mm_min
            .ok_or("Entrada sin avance especifico")?;
        if e.level_start == 0
            || e.level_start >= e.points.len()
            || e.points[e.level_start][2] != z
            || e.points[..e.level_start].iter().any(|q| q[2] <= z)
            || e.points[e.level_start..].iter().any(|q| q[2] != z)
            || e.stop_at.iter().any(|&i| i >= e.points.len())
        {
            return Err("Indice de entrada multinivel invalido".into());
        }
        self.transfer(e, g, heights, z, step, p, budget, cancel)?;
        for i in 1..=e.level_start {
            self.move_to(
                e.points[i],
                MoveKind::Entry,
                feed,
                e.stop_at.contains(&i),
                cancel,
            )?;
        }
        // Solo disco final: nunca proyectar toda rampa/helice como retirada a Z.
        let q = xy(e.points[e.level_start]);
        heights.mark(q, q, g.level.radius, z, budget, cancel)?;
        Ok(())
    }
    fn cut(
        &mut self,
        points: &[(XY, bool)],
        block: &FeedBlock,
        r: f64,
        z: f64,
        sample_mm: f64,
        heights: &mut Heights,
        budget: &mut Budget,
        cancel: &AtomicBool,
    ) -> Result<(), String> {
        let (first, stop) = *points.first().ok_or("Bloque XY vacio")?;
        if self.position != Some(xyz(first, z)) {
            return Err("Bloque XY multinivel discontinuo".into());
        }
        if stop {
            self.stop();
        }
        let mut samples = block.samples.iter();
        for w in points.windows(2) {
            let a = w[0].0;
            let b = w[1].0;
            let c = Capsule::new(a, b, r, heights.scale)?;
            let n = ((a[0] - b[0]).hypot(a[1] - b[1]) / sample_mm)
                .ceil()
                .max(1.0);
            if !n.is_finite() || n > samples.len() as f64 {
                return Err("Muestras de avance insuficientes".into());
            }
            let n = n as usize;
            let mut cursor = a;
            for j in 1..=n {
                let sample = samples.next().ok_or("Muestras de avance insuficientes")?;
                let t = j as f64 / n as f64;
                let q = if j == n {
                    b
                } else {
                    [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]
                };
                let [from, to] = sample.points_mm;
                if from != cursor || to != q || from == to || c.distance(q)? > c.guard * 0.25 {
                    return Err("Muestra de avance discontinua o fuera de su recta".into());
                }
                self.move_to(
                    xyz(to, z),
                    MoveKind::Cut,
                    sample.feed_mm_min,
                    j == n && w[1].1,
                    cancel,
                )?;
                cursor = to;
            }
            // Certificado de la recta original completa; los puntos de avance
            // son subdivisiones de esta recta, no cambian su geometria.
            heights.mark(a, b, r, z, budget, cancel)?;
        }
        if samples.next().is_some() {
            return Err("Muestras de avance sobrantes".into());
        }
        Ok(())
    }
}
fn append_points(path: &mut Vec<(XY, bool)>, points: &[XY], stops: &[usize]) -> Result<(), String> {
    let first = *points.first().ok_or("Tramo XY vacio")?;
    if path.last().is_some_and(|q| q.0 != first) || stops.iter().any(|&i| i >= points.len()) {
        return Err("Tramo XY discontinuo o parada invalida".into());
    }
    for (i, &q) in points.iter().enumerate() {
        let stop = stops.contains(&i);
        if let Some(last) = path.last_mut()
            && last.0 == q
        {
            last.1 |= stop;
        } else {
            push(path, (q, stop))?;
        }
    }
    Ok(())
}
fn entry_points(path: &mut Vec<(XY, bool)>, e: &EntryPath) -> Result<(), String> {
    let points = e.points.get(e.level_start..).ok_or("Entrada XY invalida")?;
    if points.is_empty() {
        return Err("Entrada XY vacia".into());
    }
    for (i, &p) in points.iter().enumerate() {
        let q = xy(p);
        let stop = e.stop_at.contains(&(i + e.level_start));
        if let Some(last) = path.last_mut()
            && last.0 == q
        {
            last.1 |= stop;
        } else {
            push(path, (q, stop))?;
        }
    }
    Ok(())
}
fn execute(
    plan: &ComplementedLevel,
    g: &mut LevelGeometry<'_>,
    heights: &mut Heights,
    z: f64,
    step: f64,
    p: LayerParameters,
    budget: &mut Budget,
    out: &mut Execution,
    cancel: &AtomicBool,
) -> Result<(), String> {
    if plan.feed.blocks.len() != plan.main.passes.len() + plan.complementary.len() {
        return Err("Bloques de avance multinivel incoherentes".into());
    }
    let r = g.level.radius;
    let mut blocks = plan.feed.blocks.iter();
    for pass in &plan.main.passes {
        check_cancel(cancel)?;
        let block = blocks.next().ok_or("Falta bloque principal")?;
        let mut points = Vec::new();
        match (&pass.entry, &pass.link_from_previous) {
            (Some(e), None) => {
                out.entry(e, block, g, heights, z, step, p, budget, cancel)?;
                entry_points(&mut points, e)?;
            }
            (None, Some(l)) if block.entry_feed_mm_min.is_none() => {
                append_points(&mut points, &l.points, &[])?
            }
            _ => return Err("Acceso principal multinivel incoherente".into()),
        }
        append_points(&mut points, &pass.points, &[])?;
        out.cut(
            &points,
            block,
            r,
            z,
            p.material.load_sample_mm,
            heights,
            budget,
            cancel,
        )?;
    }
    for pass in &plan.complementary {
        check_cancel(cancel)?;
        let block = blocks.next().ok_or("Falta bloque complementario")?;
        let mut points = Vec::new();
        match &pass.access {
            ComplementAccess::Entry(e) => {
                out.entry(e, block, g, heights, z, step, p, budget, cancel)?;
                entry_points(&mut points, e)?;
            }
            ComplementAccess::Link { link, .. } if block.entry_feed_mm_min.is_none() => {
                append_points(&mut points, &link.points, &[])?
            }
            ComplementAccess::StoppedLink { points: link, .. }
                if block.entry_feed_mm_min.is_none() =>
            {
                append_points(&mut points, link, &[0, 1])?
            }
            _ => return Err("Acceso complementario multinivel incoherente".into()),
        }
        append_points(&mut points, &pass.points, &pass.stop_at)?;
        out.cut(
            &points,
            block,
            r,
            z,
            p.material.load_sample_mm,
            heights,
            budget,
            cancel,
        )?;
    }
    Ok(())
}

/// Equivalente a compileLayered para el dominio STL. La entrada z_mm no
/// define la secuencia: se resuelve desde el material y el limite inferior.
/// Un error/cancelacion descarta todo el resultado; Blocked conserva solo
/// movimientos certificados y no significa una operacion exportable.
pub fn plan_layered(
    path: &Path,
    affine: GeometryAffine,
    inputs: LevelInputs<'_>,
    engine: ContactEngineLimits,
    p: LayerParameters,
    limits: LayerLimits,
    cancel: &AtomicBool,
) -> Result<LayeredPlan, String> {
    check_cancel(cancel)?;
    if !valid_bounds(inputs.stock)
        || !valid_bounds(inputs.operation)
        || !positive(p.entries.max_axial_mm)
        || !positive(p.entries.boundary_resolution_mm)
        || !p.void_height_percent.is_finite()
        || !(0.0..=200.0).contains(&p.void_height_percent)
        || !p.entries.approach_z_mm.is_finite()
        || p.entries.approach_z_mm <= inputs.stock.max[2]
        || inputs
            .obstacles
            .iter()
            .any(|b| b.max[2] >= p.entries.approach_z_mm)
        || !positive(p.complements.feed.void_mm_min)
        || limits.max_moves == 0
        || limits.max_height_cell_visits == 0
        || limits.max_transfer_queries == 0
    {
        return Err("Parametros o despeje global multinivel invalidos".into());
    }
    let floor = inputs.operation.min[2].max(inputs.stock.min[2]);
    let ceiling = inputs.operation.max[2].min(inputs.stock.max[2]);
    if floor >= ceiling {
        return Err("Area Z sin interseccion con bruto".into());
    }
    let mut heights = Heights::new(
        inputs,
        p.material.cell_mm,
        limits.material.max_cells,
        cancel,
    )?;
    let top = heights
        .values
        .iter()
        .copied()
        .fold(floor, f64::max)
        .min(ceiling);
    let targets = levels(
        top,
        floor,
        p.entries.max_axial_mm,
        limits.max_levels,
        cancel,
    )?;
    let LevelGeometry { mut solver, .. } = LevelGeometry::from_stl(
        path,
        affine,
        LevelInputs {
            z_mm: targets.first().copied().unwrap_or(floor),
            ..inputs
        },
        engine,
        cancel,
    )?;
    let mut budget = Budget {
        cells: 0,
        queries: 0,
        limits,
    };
    let mut out = Execution {
        start: None,
        position: None,
        moves: Vec::new(),
        raised: 0,
        global: 0,
        cap: limits.max_moves,
    };
    let mut records = Vec::new();
    let mut status = LayerStatus::ReachedFloor;
    let mut previous = top;
    // Evitar refinamiento espurio por redondeo cuando la rejilla de alturas
    // ya satisface la resolucion solicitada (solo diferencia de ULP).
    let material = MaterialParameters {
        cell_mm: p.material.cell_mm.max(heights.step[0]).max(heights.step[1]),
        ..p.material
    };
    for (index, z) in targets.into_iter().enumerate() {
        check_cancel(cancel)?;
        let step = previous - z;
        let mut next = heights.copy()?;
        // El solver STL se conserva; el material inicial de cada nivel es el
        // ultimo estado confirmado, no una copia del bruto original.
        let source = if index == 0 {
            inputs.material
        } else {
            heights.input()
        };
        let mut g = LevelGeometry {
            level: Level::new(
                LevelInputs {
                    z_mm: z,
                    material: source,
                    ..inputs
                },
                cancel,
            )?,
            solver,
        };
        let plan = g.plan_complemented_level(
            p.passes,
            limits.passes,
            material,
            limits.material,
            p.sense,
            limits.planning,
            p.turns,
            limits.turns,
            p.entries,
            limits.entries,
            p.complements,
            limits.complements,
            cancel,
        )?;
        let begin = out.moves.len();
        execute(
            &plan,
            &mut g,
            &mut next,
            z,
            step,
            p,
            &mut budget,
            &mut out,
            cancel,
        )?;
        let deferred = plan.main.deferred.len();
        let entry_not_found = plan.counts.entry_not_found;
        let unresolved = plan.residual.unresolved_estimate_mm2 > 0.0
            || (p.complements.contour && plan.residual.reserve_band_estimate_mm2 > 0.0);
        let blocked = deferred != 0
            || entry_not_found != 0
            || (unresolved && plan.main.passes.is_empty() && plan.complementary.is_empty());
        push(
            &mut records,
            LayerRecord {
                z_mm: z,
                step_mm: step,
                moves: begin..out.moves.len(),
                main_passes: plan.main.passes.len(),
                complements: plan.complementary.len(),
                deferred,
                entry_not_found,
                remaining: plan.remaining,
                residual: plan.residual,
            },
        )?;
        solver = g.solver;
        heights = next;
        previous = z;
        if blocked {
            status = LayerStatus::Blocked { z_mm: z };
            break;
        }
        if unresolved {
            status = LayerStatus::Incomplete;
        }
    }
    if let Some(pos) = out.position {
        out.stop();
        out.move_to(
            xyz(xy(pos), p.entries.approach_z_mm),
            MoveKind::Lift,
            p.complements.feed.void_mm_min,
            true,
            cancel,
        )?;
        if let Some(last) = records.last_mut() {
            last.moves.end = out.moves.len();
        }
    }
    check_cancel(cancel)?;
    Ok(LayeredPlan {
        start_mm: out.start,
        moves: out.moves,
        layers: records,
        status,
        height_cells: heights.dims,
        upper_z_mm: heights.values,
        raised_transfers: out.raised,
        global_transfers: out.global,
        height_cell_visits: budget.cells,
        transfer_queries: budget.queries,
    })
}

#[cfg(test)]
mod tests {
    use super::super::{contours::FeedParameters, entries::EntryFallback, passes::PassAxis};
    use super::*;
    fn parameters() -> LayerParameters {
        LayerParameters {
            passes: PassParameters {
                axis: PassAxis::X,
                max_step_percent: 40.0,
                boundary_resolution_mm: 0.05,
            },
            material: MaterialParameters {
                cell_mm: 0.25,
                load_sample_mm: 0.5,
                boundary_resolution_mm: 0.01,
            },
            sense: PassSense::Bidirectional,
            turns: TurnParameters {
                min_radius_mm: 0.25,
                chord_error_mm: 0.01,
                max_link_length_mm: 15.0,
            },
            entries: EntryParameters {
                prefer_lateral: true,
                max_lateral_mm: 5.0,
                fallback: EntryFallback::Vertical,
                approach_z_mm: 5.0,
                max_axial_mm: 1.0,
                boundary_resolution_mm: 0.01,
            },
            complements: ComplementParameters {
                contour: false,
                contour_cell_mm: 0.5,
                recovery_step_percent: 20.0,
                feed: FeedParameters::default(),
            },
            void_height_percent: 100.0,
        }
    }
    fn limits() -> LayerLimits {
        LayerLimits {
            passes: PassLimits {
                max_rows: 100,
                max_queries: 100_000,
                max_edges: 10_000,
            },
            material: MaterialLimits {
                max_cells: 20_000,
                max_cell_visits: 2_000_000,
                max_samples: 10_000,
                max_geometry_queries: 200_000,
                max_saved_segments: 20_000,
            },
            planning: PlanningLimits {
                max_intervals: 2000,
                max_previews: 10_000,
            },
            turns: TurnLimits {
                max_points_per_link: 1000,
                max_geometry_queries: 200_000,
                max_previews: 10_000,
            },
            entries: EntryLimits {
                max_points_per_entry: 2000,
                max_geometry_queries: 200_000,
                max_candidates: 20_000,
            },
            complements: ComplementLimits {
                max_contour_layers: 10,
                max_grid_cells: 20_000,
                max_paths: 2000,
                max_points_per_path: 2000,
                max_previews: 10_000,
                max_residual_samples: 20_000,
                max_feed_samples: 100_000,
            },
            max_levels: 10,
            max_moves: 100_000,
            max_height_cell_visits: 5_000_000,
            max_transfer_queries: 100_000,
        }
    }
    fn inputs(material: MaterialInput<'_>) -> LevelInputs<'_> {
        let stock = Bounds {
            min: [0.0, 0.0, -2.0],
            max: [8.0, 6.0, 0.0],
        };
        LevelInputs {
            stock,
            operation: stock,
            workspace: AreaXY {
                x_min: -5.0,
                x_max: 13.0,
                y_min: -5.0,
                y_max: 11.0,
            },
            obstacles: &[],
            cutter: CutterGeometry::Flat {
                diameter_model: 2.0,
            },
            allowance_mm: 0.0,
            radial_reserve_mm: 0.0,
            z_mm: -1.0,
            material,
        }
    }
    #[test]
    fn rough_z_multilevel_levels_and_limits() {
        let c = AtomicBool::new(false);
        assert_eq!(
            levels(0.0, -2.5, 1.0, 3, &c).unwrap(),
            vec![-1.0, -2.0, -2.5]
        );
        assert!(levels(0.0, -2.5, 1.0, 2, &c).is_err());
        let mut prev = 0.1;
        let zs = levels(prev, -1.0, 0.3, 10, &c).unwrap();
        for z in zs {
            assert!(prev - z <= 0.3 && z < prev);
            prev = z;
        }
        assert_eq!(prev, -1.0);
        assert!(levels(0.0, -1.0, 0.0, 10, &c).is_err());
    }
    #[test]
    fn rough_z_multilevel_heights_require_whole_cells() {
        let c = AtomicBool::new(false);
        let mut h = Heights::new(inputs(MaterialInput::Original), 0.25, 20_000, &c).unwrap();
        let mut budget = Budget {
            cells: 0,
            queries: 0,
            limits: limits(),
        };
        h.mark([1.0, 3.0], [7.0, 3.0], 1.0, -1.0, &mut budget, &c)
            .unwrap();
        assert_eq!(h.values[12 * h.dims[0] + 16], -1.0);
        assert_eq!(h.values[15 * h.dims[0] + 16], 0.0); // Centro dentro, esquina en frontera.
        assert_eq!(h.values[0], 0.0);
        assert!(
            h.clear([3.0, 3.0], [5.0, 3.0], 0.5, -1.0, &mut budget, &c)
                .unwrap()
        );
        assert!(
            !h.clear([3.0, 5.0], [5.0, 5.0], 0.5, -1.0, &mut budget, &c)
                .unwrap()
        );
        let irregular = Heights::new(
            inputs(MaterialInput::UpperHeightCells {
                cells: [2, 1],
                upper_z: &[0.0, -1.0],
            }),
            0.25,
            20_000,
            &c,
        )
        .unwrap();
        assert_eq!(irregular.values[0], 0.0);
        assert_eq!(*irregular.values.last().unwrap(), -1.0);
        let next = Level::new(
            LevelInputs {
                cutter: CutterGeometry::Flat {
                    diameter_model: 1.0,
                },
                z_mm: -2.0,
                material: h.input(),
                ..inputs(MaterialInput::Original)
            },
            &c,
        )
        .unwrap();
        assert!(next.axial_clear_region([4.0, 3.0], 0.0, -1.0, &c).unwrap());
        assert!(!next.axial_clear_region([4.0, 5.0], 0.0, -1.0, &c).unwrap());
        assert!(budget.cells > 0);
    }
    // Tres escenarios acotados, sin reutilizar las consultas del planificador
    // en la auditoria de movimientos. Solo el acceso STL real exige Windows.
    #[cfg(windows)]
    mod functional {
        use super::*;
        use std::{io::Write, path::PathBuf};

        type Box3 = [[f32; 3]; 2];
        const BASE: Box3 = [[0.0, 0.0, -4.0], [8.0, 6.0, -3.0]];

        struct Temp(PathBuf);
        impl Drop for Temp {
            fn drop(&mut self) {
                let _ = std::fs::remove_file(&self.0);
            }
        }
        fn stl(boxes: &[Box3]) -> Temp {
            let tmp = Temp(std::env::temp_dir().join(format!(
                "lagucam-layered-functional-{}.stl",
                uuid::Uuid::new_v4()
            )));
            let mut f = std::fs::File::create(&tmp.0).unwrap();
            f.write_all(&[0_u8; 80]).unwrap();
            f.write_all(&(12 * boxes.len() as u32).to_le_bytes())
                .unwrap();
            for &[a, b] in boxes {
                let vertices = [
                    [a[0], a[1], a[2]],
                    [b[0], a[1], a[2]],
                    [b[0], b[1], a[2]],
                    [a[0], b[1], a[2]],
                    [a[0], a[1], b[2]],
                    [b[0], a[1], b[2]],
                    [b[0], b[1], b[2]],
                    [a[0], b[1], b[2]],
                ];
                for face in [
                    [0, 2, 1],
                    [0, 3, 2],
                    [4, 5, 6],
                    [4, 6, 7],
                    [0, 1, 5],
                    [0, 5, 4],
                    [1, 2, 6],
                    [1, 6, 5],
                    [2, 3, 7],
                    [2, 7, 6],
                    [3, 0, 4],
                    [3, 4, 7],
                ] {
                    f.write_all(&[0_u8; 12]).unwrap();
                    for i in face {
                        for v in vertices[i] {
                            f.write_all(&v.to_le_bytes()).unwrap();
                        }
                    }
                    f.write_all(&[0_u8; 2]).unwrap();
                }
            }
            tmp
        }
        // Auditoria geometrica independiente: distancia punto-segmento
        // por proyeccion escalar, sin Capsule ni consultas ContactSolver.
        fn distance(p: XY, a: XY, b: XY) -> f64 {
            let d = [b[0] - a[0], b[1] - a[1]];
            let l2 = d[0] * d[0] + d[1] * d[1];
            let t = if l2 == 0.0 {
                0.0
            } else {
                (((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / l2).clamp(0.0, 1.0)
            };
            (p[0] - a[0] - d[0] * t).hypot(p[1] - a[1] - d[1] * t)
        }
        fn audit(r: &LayeredPlan, boxes: &[Box3], initial: impl Fn(XY) -> f64) {
            const EPS: f64 = 1e-7;
            let [nx, ny] = r.height_cells;
            assert!(nx > 0 && ny > 0);
            assert_eq!(r.upper_z_mm.len(), nx * ny);
            let points: Vec<XY> = (0..ny)
                .flat_map(|y| {
                    (0..nx).map(move |x| {
                        [
                            8.0 * (x as f64 + 0.5) / nx as f64,
                            6.0 * (y as f64 + 0.5) / ny as f64,
                        ]
                    })
                })
                .collect();
            let mut height: Vec<f64> = points.iter().map(|&q| initial(q)).collect();
            let mut previous = 0.0;
            let mut begin = 0;
            for layer in &r.layers {
                assert_eq!(layer.moves.start, begin);
                assert!(layer.moves.end <= r.moves.len());
                assert!(layer.z_mm < previous && previous - layer.z_mm <= 1.0 + EPS);
                assert!((layer.step_mm - (previous - layer.z_mm)).abs() <= EPS);
                let prior = height.clone();
                for m in &r.moves[layer.moves.clone()] {
                    let a = xy(m.from_mm);
                    let b = xy(m.to_mm);
                    let low = m.from_mm[2].min(m.to_mm[2]);
                    assert!(m.from_mm.into_iter().chain(m.to_mm).all(f64::is_finite));
                    assert!(positive(m.feed_mm_min));
                    assert!(low >= layer.z_mm - EPS);
                    match m.kind {
                        MoveKind::Cut => {
                            assert!(m.from_mm[2] == layer.z_mm && m.to_mm[2] == layer.z_mm)
                        }
                        MoveKind::Entry => assert!(m.to_mm[2] <= m.from_mm[2]),
                        MoveKind::Lift => assert!(a == b && m.to_mm[2] >= m.from_mm[2]),
                        MoveKind::Traverse => assert_eq!(m.from_mm[2], m.to_mm[2]),
                    }
                    // Muestreo 3D del cilindro nominal frente a cajas analiticas.
                    let len = (b[0] - a[0])
                        .hypot(b[1] - a[1])
                        .hypot(m.to_mm[2] - m.from_mm[2]);
                    let n = (len / 0.05).ceil().max(1.0) as usize;
                    for j in 0..=n {
                        let t = j as f64 / n as f64;
                        let q: XYZ =
                            std::array::from_fn(|i| m.from_mm[i] + (m.to_mm[i] - m.from_mm[i]) * t);
                        for &[lo, hi] in boxes {
                            let d = [0, 1].map(|i| {
                                (f64::from(lo[i]) - q[i])
                                    .max(q[i] - f64::from(hi[i]))
                                    .max(0.0)
                            });
                            assert!(
                                q[2] >= f64::from(hi[2]) - EPS || d[0].hypot(d[1]) >= 1.0 - EPS,
                                "Interferencia muestreada: Z={} punto={q:?}",
                                layer.z_mm
                            );
                        }
                    }
                    for (k, &q) in points.iter().enumerate() {
                        if distance(q, a, b) >= 1.0 - EPS {
                            continue;
                        }
                        match m.kind {
                            MoveKind::Cut | MoveKind::Entry => {
                                assert!(
                                    prior[k] <= layer.z_mm + 1.0 + EPS || prior[k] <= low + EPS,
                                    "Exceso axial muestreado: Z={} XY={q:?} material={}",
                                    layer.z_mm,
                                    prior[k]
                                );
                                if m.kind == MoveKind::Cut
                                    || (m.to_mm[2] == layer.z_mm && distance(q, b, b) < 1.0 - EPS)
                                {
                                    height[k] = height[k].min(layer.z_mm);
                                }
                            }
                            MoveKind::Lift | MoveKind::Traverse => {
                                assert!(
                                    height[k] <= low + EPS,
                                    "Traslado sobre material: XY={q:?} Z={low} altura={}",
                                    height[k]
                                );
                            }
                        }
                    }
                }
                begin = layer.moves.end;
                previous = layer.z_mm;
            }
            assert_eq!(begin, r.moves.len());
            assert!(r.moves.windows(2).all(|w| w[0].to_mm == w[1].from_mm));
            if let Some(first) = r.moves.first() {
                assert_eq!(Some(first.from_mm), r.start_mm);
                assert_eq!(first.from_mm[2], 5.0);
                assert_eq!(r.moves.last().unwrap().to_mm[2], 5.0);
                assert!(r.moves.last().unwrap().stop_after);
            } else {
                assert!(r.start_mm.is_none());
            }
            // Una cota superior publicada nunca puede declarar libre un
            // centro que el barrido independiente conserva ocupado.
            for (k, &h) in r.upper_z_mm.iter().enumerate() {
                assert!(
                    h >= height[k] - EPS && h <= initial(points[k]) + EPS,
                    "Altura conservadora incoherente: XY={:?} publicada={h} muestreada={}",
                    points[k],
                    height[k]
                );
            }
        }
        fn run(
            name: &str,
            boxes: &[Box3],
            material: MaterialInput<'_>,
            p: LayerParameters,
        ) -> LayeredPlan {
            let tmp = stl(boxes);
            let cancel = AtomicBool::new(false);
            let start = std::time::Instant::now();
            let r = plan_layered(
                &tmp.0,
                GeometryAffine {
                    columns: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                    offset: [0.0; 3],
                },
                inputs(material),
                ContactEngineLimits {
                    max_triangles: 1024,
                    max_accounted_bytes: 32 * 1024 * 1024,
                    cache_bytes: 1024 * 1024,
                },
                p,
                limits(),
                &cancel,
            )
            .unwrap();
            println!(
                "{name}: estado={:?}, niveles={}, movimientos={}, traslados locales={}, globales={}, calculo={:.3}s",
                r.status,
                r.layers.len(),
                r.moves.len(),
                r.raised_transfers,
                r.global_transfers,
                start.elapsed().as_secs_f64()
            );
            for l in &r.layers {
                println!(
                    "Z={} paso={} pasadas={} complementos={} aplazadas={} sin entrada={} residual={:.3} mm2",
                    l.z_mm,
                    l.step_mm,
                    l.main_passes,
                    l.complements,
                    l.deferred,
                    l.entry_not_found,
                    l.residual.unresolved_estimate_mm2
                );
            }
            r
        }
        #[test]
        fn rough_z_multilevel_functional_terrace() {
            let boxes = [
                BASE,
                [[0.0, 0.0, -3.0], [2.0, 6.0, -0.5]],
                [[2.0, 0.0, -3.0], [4.0, 6.0, -1.5]],
            ];
            let mut p = parameters();
            p.passes.axis = PassAxis::Y;
            let r = run("Terraza", &boxes, MaterialInput::Original, p);
            audit(&r, &boxes, |_| 0.0);
            assert_eq!(
                r.layers.iter().map(|l| l.z_mm).collect::<Vec<_>>(),
                vec![-1.0, -2.0]
            );
            assert!(!matches!(r.status, LayerStatus::Blocked { .. }));
            assert!(
                r.moves
                    .iter()
                    .any(|m| m.kind == MoveKind::Cut && m.to_mm[2] == -2.0 && m.to_mm[0] > 5.0)
            );
            let [nx, ny] = r.height_cells;
            for y in 0..ny {
                for x in 0..nx {
                    let q = 8.0 * (x as f64 + 0.5) / nx as f64;
                    let h = r.upper_z_mm[y * nx + x];
                    if q < 2.0 {
                        assert_eq!(h, 0.0);
                    } else if q < 4.0 {
                        assert!(h >= -1.0);
                    }
                }
            }
        }
        #[test]
        fn rough_z_multilevel_functional_irregular() {
            let p = parameters();
            let r = run(
                "Bruto irregular",
                &[BASE],
                MaterialInput::UpperHeightCells {
                    cells: [2, 1],
                    upper_z: &[0.0, -1.0],
                },
                p,
            );
            audit(&r, &[BASE], |q| if q[0] < 4.0 { 0.0 } else { -1.0 });
            assert_eq!(
                r.layers.iter().map(|l| l.z_mm).collect::<Vec<_>>(),
                vec![-1.0, -2.0]
            );
            assert!(!matches!(r.status, LayerStatus::Blocked { .. }));
            let [nx, ny] = r.height_cells;
            for (lo, hi) in [(0, nx / 2), (nx / 2, nx)] {
                assert!(
                    (0..ny).any(|y| (lo..hi).any(|x| r.upper_z_mm[y * nx + x] == -2.0)),
                    "No se acredita retirada a Z final en la mitad {lo}..{hi}"
                );
            }
        }
        #[test]
        fn rough_z_multilevel_functional_no_entry() {
            // Cavidad 4 x 3 dentro de paredes que llegan sobre el bruto.
            let boxes = [
                BASE,
                [[0.0, 0.0, -3.0], [2.0, 6.0, 0.5]],
                [[6.0, 0.0, -3.0], [8.0, 6.0, 0.5]],
                [[2.0, 0.0, -3.0], [6.0, 1.5, 0.5]],
                [[2.0, 4.5, -3.0], [6.0, 6.0, 0.5]],
            ];
            let mut p = parameters();
            p.entries.fallback = EntryFallback::None;
            let r = run("Cavidad sin entrada", &boxes, MaterialInput::Original, p);
            audit(&r, &boxes, |_| 0.0);
            assert_eq!(r.status, LayerStatus::Blocked { z_mm: -1.0 });
            assert_eq!(r.layers.len(), 1);
            assert!(
                r.layers[0].deferred > 0
                    || r.layers[0].entry_not_found > 0
                    || r.layers[0].residual.unresolved_estimate_mm2 > 0.0
            );
            let [nx, ny] = r.height_cells;
            assert_eq!(r.upper_z_mm[(ny / 2) * nx + nx / 2], 0.0);
        }
    }

    // STL horizontal bajo el bruto: dos niveles completos, no una nueva bateria.
    #[test]
    fn rough_z_multilevel_real_stl_two_layers() {
        use std::io::Write;
        struct Temp(std::path::PathBuf);
        impl Drop for Temp {
            fn drop(&mut self) {
                let _ = std::fs::remove_file(&self.0);
            }
        }
        let tmp = Temp(
            std::env::temp_dir().join(format!("lagucam-layered-{}.stl", uuid::Uuid::new_v4())),
        );
        {
            let mut f = std::fs::File::create(&tmp.0).unwrap();
            f.write_all(&[0_u8; 80]).unwrap();
            f.write_all(&12_u32.to_le_bytes()).unwrap();
            let vertices = [
                [0.0_f32, 0.0, -4.0],
                [8.0, 0.0, -4.0],
                [8.0, 6.0, -4.0],
                [0.0, 6.0, -4.0],
                [0.0, 0.0, -3.0],
                [8.0, 0.0, -3.0],
                [8.0, 6.0, -3.0],
                [0.0, 6.0, -3.0],
            ];
            for face in [
                [0, 2, 1],
                [0, 3, 2],
                [4, 5, 6],
                [4, 6, 7],
                [0, 1, 5],
                [0, 5, 4],
                [1, 2, 6],
                [1, 6, 5],
                [2, 3, 7],
                [2, 7, 6],
                [3, 0, 4],
                [3, 4, 7],
            ] {
                f.write_all(&[0_u8; 12]).unwrap();
                for i in face {
                    for v in vertices[i] {
                        f.write_all(&v.to_le_bytes()).unwrap();
                    }
                }
                f.write_all(&[0_u8; 2]).unwrap();
            }
        }
        let c = AtomicBool::new(false);
        let p = parameters();
        let l = limits();
        let result = plan_layered(
            &tmp.0,
            GeometryAffine {
                columns: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                offset: [0.0; 3],
            },
            inputs(MaterialInput::Original),
            ContactEngineLimits {
                max_triangles: 1024,
                max_accounted_bytes: 32 * 1024 * 1024,
                cache_bytes: 1024 * 1024,
            },
            p,
            l,
            &c,
        );
        if cfg!(not(windows)) {
            assert!(result.is_err());
            return;
        }
        let r = result.unwrap();
        assert_eq!(r.layers.len(), 2, "{:?} {:?}", r.status, r.layers);
        assert_eq!(r.layers[0].z_mm, -1.0);
        assert_eq!(r.layers[1].z_mm, -2.0);
        assert!(
            r.layers
                .iter()
                .all(|l| l.step_mm <= 1.0 && l.main_passes > 0)
        );
        assert!(
            r.layers
                .iter()
                .map(|l| l.main_passes + l.complements)
                .sum::<usize>()
                > 0
        );
        assert_eq!(r.moves.first().unwrap().from_mm, r.start_mm.unwrap());
        assert_eq!(r.moves.last().unwrap().to_mm[2], p.entries.approach_z_mm);
        assert!(r.moves.windows(2).all(|w| w[0].to_mm == w[1].from_mm));
        assert!(r.moves.iter().all(|m| positive(m.feed_mm_min)));
        assert!(
            r.moves
                .iter()
                .any(|m| m.kind == MoveKind::Cut && m.to_mm[2] == -2.0)
        );
        assert!(r.upper_z_mm.iter().any(|&z| z == -2.0));
        assert_eq!(r.upper_z_mm.len(), r.height_cells[0] * r.height_cells[1]);
        assert!(r.height_cell_visits > 0 && r.transfer_queries > 0);
        assert!(r.raised_transfers + r.global_transfers > 0);
        assert!(r.moves.last().unwrap().stop_after);
        assert_eq!(r.layers[0].moves.end, r.layers[1].moves.start);
        assert_eq!(r.layers.last().unwrap().moves.end, r.moves.len());
        assert!(r.layers.iter().all(|l| l.deferred == 0
            && l.entry_not_found == 0
            && l.remaining.estimate_mm2 >= 0.0
            && l.residual.total_estimate_mm2() >= 0.0));
        assert!(!matches!(r.status, LayerStatus::Blocked { .. }));
    }
}
