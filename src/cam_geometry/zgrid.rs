//! Shared cell-envelope geometry and point contacts (not NC verification).
//! Coordinates are in the physical model frame; no UI or toolpath dependency.

#[path = "zgrid_protection.rs"]
pub mod protection;
use super::{
    contact_solver::CutterGeometry,
    stl::GeometryAffine,
    zgrid_tool::{self, Kernel},
};
use std::{
    fs::{File, OpenOptions},
    io::{BufReader, Read, Seek, SeekFrom},
    path::Path,
    sync::atomic::{AtomicBool, AtomicU32, Ordering},
    time::{Instant, SystemTime},
};
fn check_cancel(cancel: Option<&AtomicBool>) -> Result<(), String> {
    if cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
        Err("Calculo cancelado".into())
    } else {
        Ok(())
    }
}
fn transformed_triangle(r: &[u8; 50], affine: Option<GeometryAffine>) -> Result<[P; 3], String> {
    let mut p = triangle(r)?;
    if let Some(a) = affine {
        for v in &mut p {
            let [x, y, z] = a
                .transform_point([v.x, v.y, v.z])
                .map_err(|e| format!("Transformacion STL: {e:?}"))?;
            *v = P { x, y, z };
        }
    }
    Ok(p)
}
#[derive(Clone, Copy, Debug)]
struct P {
    x: f64,
    y: f64,
    z: f64,
}
// Clip a convex polygon against one axis-aligned half-plane. Fixed buffers:
// a triangle clipped by a rectangle has at most seven vertices.
fn clip(src: &[P], dst: &mut [P; 12], axis: usize, bound: f64, lower: bool) -> usize {
    if src.is_empty() {
        return 0;
    }
    let coord = |p: P| if axis == 0 { p.x } else { p.y };
    let inside = |p: P| {
        if lower {
            coord(p) >= bound
        } else {
            coord(p) <= bound
        }
    };
    let mut n = 0;
    let mut a = src[src.len() - 1];
    for &b in src {
        if inside(a) != inside(b) {
            let t = ((bound - coord(a)) / (coord(b) - coord(a))).clamp(0., 1.);
            let mut p = P {
                x: a.x + (b.x - a.x) * t,
                y: a.y + (b.y - a.y) * t,
                z: a.z + (b.z - a.z) * t,
            };
            if axis == 0 {
                p.x = bound;
            } else {
                p.y = bound;
            }
            dst[n] = p;
            n += 1;
        }
        if inside(b) {
            dst[n] = b;
            n += 1;
        }
        a = b;
    }
    n
}
fn triangle(r: &[u8; 50]) -> Result<[P; 3], String> {
    let mut p = [P {
        x: 0.,
        y: 0.,
        z: 0.,
    }; 3];
    for (i, v) in p.iter_mut().enumerate() {
        let f = |j| f32::from_le_bytes(r[j..j + 4].try_into().unwrap()) as f64;
        *v = P {
            x: f(12 + i * 12),
            y: f(16 + i * 12),
            z: f(20 + i * 12),
        };
        if !v.x.is_finite() || !v.y.is_finite() || !v.z.is_finite() {
            return Err("STL no finito".into());
        }
    }
    Ok(p)
}
// The bottom level summarizes 4x4 grid cells, then each successive level
// summarizes 2x2 children. The original f32 cells remain unchanged.
const GRID_BLOCK: usize = 4;
struct MaxLevel {
    nx: usize,
    ny: usize,
    span: usize,
    z: Vec<f32>,
}

fn hierarchy_layout(mut nx: usize, mut ny: usize) -> Result<(usize, usize), String> {
    let mut count = 0usize;
    let mut bytes = 0usize;
    let mut factor = GRID_BLOCK;
    loop {
        nx = nx.div_ceil(factor);
        ny = ny.div_ceil(factor);
        count += 1;
        bytes = nx
            .checked_mul(ny)
            .and_then(|n| n.checked_mul(std::mem::size_of::<f32>()))
            .and_then(|n| bytes.checked_add(n))
            .and_then(|n| n.checked_add(std::mem::size_of::<MaxLevel>()))
            .ok_or("Memoria de jerarquia fuera de rango")?;
        if nx == 1 && ny == 1 {
            break;
        }
        factor = 2;
    }
    if bytes > isize::MAX as usize {
        return Err("Jerarquia fuera del rango de asignacion".into());
    }
    Ok((count, bytes))
}

pub struct Grid {
    origin: [f64; 2],
    step: f64,
    nx: usize,
    ny: usize,
    z: Vec<f32>,
    levels: Vec<MaxLevel>,
}
impl Grid {
    pub fn origin(&self) -> [f64; 2] {
        self.origin
    }
    pub fn step(&self) -> f64 {
        self.step
    }
    pub fn dimensions(&self) -> [usize; 2] {
        [self.nx, self.ny]
    }
    /// Maximum Z of each closed XY cell, in row-major order (X fast).
    /// Negative infinity means no STL coverage. The slice is immutable.
    pub fn upper_cells(&self) -> &[f32] {
        &self.z
    }
    pub fn hierarchy_bytes(&self) -> usize {
        self.levels.capacity() * std::mem::size_of::<MaxLevel>()
            + self
                .levels
                .iter()
                .map(|l| l.z.capacity() * std::mem::size_of::<f32>())
                .sum::<usize>()
    }
    pub fn bytes(&self) -> usize {
        self.z.capacity() * std::mem::size_of::<f32>() + self.hierarchy_bytes()
    }
    /// A point contact only; does not certify tool motion or shank clearance.
    pub fn query(&self, bank: &PhaseBank, x: f64, y: f64) -> Result<Option<f64>, String> {
        self.query_with_stats(bank, x, y).map(|(z, _)| z)
    }
    pub fn query_with_stats(
        &self,
        bank: &PhaseBank,
        x: f64,
        y: f64,
    ) -> Result<(Option<f64>, GridContactStats), String> {
        if bank.kernels.first().is_none_or(|k| k.step != self.step) {
            return Err("Paso de herramienta distinto de la rejilla".into());
        }
        Ok(contact_counted(
            self,
            bank,
            axis_position(x, self.origin[0], self.step)?,
            axis_position(y, self.origin[1], self.step)?,
        ))
    }
    fn layout(lo: [f64; 2], hi: [f64; 2], step: f64) -> Result<(usize, usize, usize), String> {
        if !step.is_finite() || step <= 0. || lo.iter().chain(hi.iter()).any(|x| !x.is_finite()) {
            return Err("Paso o limites invalidos".into());
        }
        let dim = |i: usize| -> Result<usize, String> {
            let n = ((hi[i] - lo[i]) / step).ceil().max(1.);
            if hi[i] < lo[i] || !n.is_finite() || n > u32::MAX as f64 {
                return Err("Dimension invalida".into());
            }
            Ok(n as usize)
        };
        let nx = dim(0)?;
        let ny = dim(1)?;
        let bytes = nx
            .checked_mul(ny)
            .and_then(|n| n.checked_mul(std::mem::size_of::<f32>()))
            .ok_or("Memoria de rejilla fuera de rango")?;
        if bytes > isize::MAX as usize {
            return Err("Rejilla fuera del rango de asignacion".into());
        }
        Ok((nx, ny, bytes))
    }
    pub fn required_bytes(lo: [f64; 2], hi: [f64; 2], step: f64) -> Result<usize, String> {
        Self::layout(lo, hi, step).map(|(_, _, bytes)| bytes)
    }
    /// Includes the spatial maxima and all per-level metadata.
    pub fn required_indexed_bytes(lo: [f64; 2], hi: [f64; 2], step: f64) -> Result<usize, String> {
        let (nx, ny, base) = Self::layout(lo, hi, step)?;
        let (_, index) = hierarchy_layout(nx, ny)?;
        let total = base
            .checked_add(index)
            .ok_or("Memoria Z-grid fuera de rango")?;
        if total > isize::MAX as usize {
            return Err("Z-grid fuera del rango de asignacion".into());
        }
        Ok(total)
    }

    // Called only after rasterization. No cell mutations after construction.
    fn build_hierarchy(
        &mut self,
        budget: usize,
        cancel: Option<&AtomicBool>,
    ) -> Result<(), String> {
        self.levels = Vec::new();
        check_cancel(cancel)?;
        let (count, estimate) = hierarchy_layout(self.nx, self.ny)?;
        if self
            .bytes()
            .checked_add(estimate)
            .is_none_or(|b| b > budget)
        {
            return Err("Presupuesto de jerarquia Z-grid excedido".into());
        }
        let mut levels = Vec::<MaxLevel>::new();
        levels
            .try_reserve_exact(count)
            .map_err(|_| "Memoria insuficiente para jerarquia Z-grid")?;
        let metadata = levels
            .capacity()
            .checked_mul(std::mem::size_of::<MaxLevel>())
            .ok_or("Memoria de jerarquia fuera de rango")?;
        let mut remaining = budget
            .checked_sub(self.bytes())
            .and_then(|b| b.checked_sub(metadata))
            .ok_or("Presupuesto de jerarquia Z-grid excedido")?;
        for level in 0..count {
            check_cancel(cancel)?;
            let (sx, sy, source, factor, span) = if level == 0 {
                (self.nx, self.ny, self.z.as_slice(), GRID_BLOCK, GRID_BLOCK)
            } else {
                let prev = levels.last().unwrap();
                (
                    prev.nx,
                    prev.ny,
                    prev.z.as_slice(),
                    2usize,
                    prev.span
                        .checked_mul(2)
                        .ok_or("Extension de jerarquia fuera de rango")?,
                )
            };
            let nx = sx.div_ceil(factor);
            let ny = sy.div_ceil(factor);
            let n = nx
                .checked_mul(ny)
                .ok_or("Dimension de jerarquia fuera de rango")?;
            if n.checked_mul(4).is_none_or(|b| b > remaining) {
                return Err("Presupuesto de jerarquia Z-grid excedido".into());
            }
            let mut z = Vec::new();
            z.try_reserve_exact(n)
                .map_err(|_| "Memoria insuficiente para nivel Z-grid")?;
            remaining = remaining
                .checked_sub(
                    z.capacity()
                        .checked_mul(4)
                        .ok_or("Memoria de jerarquia fuera de rango")?,
                )
                .ok_or("Presupuesto de jerarquia Z-grid excedido")?;
            for by in 0..ny {
                check_cancel(cancel)?;
                let y0 = by * factor;
                let y1 = y0.saturating_add(factor).min(sy);
                for bx in 0..nx {
                    if bx % 4096 == 0 {
                        check_cancel(cancel)?;
                    }
                    let x0 = bx * factor;
                    let x1 = x0.saturating_add(factor).min(sx);
                    let mut high = f32::NEG_INFINITY;
                    for y in y0..y1 {
                        for &v in &source[y * sx + x0..y * sx + x1] {
                            high = high.max(v);
                        }
                    }
                    z.push(high);
                }
            }
            levels.push(MaxLevel { nx, ny, span, z });
        }
        check_cancel(cancel)?;
        self.levels = levels;
        Ok(())
    }
    fn new(lo: [f64; 2], hi: [f64; 2], step: f64, budget: usize) -> Result<Self, String> {
        let (nx, ny, bytes) = Self::layout(lo, hi, step)?;
        if bytes > budget {
            return Err(format!(
                "Rejilla requiere {:.2} GiB; presupuesto {:.2} GiB",
                bytes as f64 / 1073741824.,
                budget as f64 / 1073741824.
            ));
        }
        let count = nx * ny;
        let mut z = Vec::new();
        z.try_reserve_exact(count)
            .map_err(|_| "Memoria insuficiente")?;
        z.resize(count, f32::NEG_INFINITY);
        Ok(Self {
            origin: lo,
            step,
            nx,
            ny,
            z,
            levels: Vec::new(),
        })
    }
    #[cfg(test)]
    fn raster(&mut self, p: [P; 3]) -> Result<u64, String> {
        self.raster_impl(p, None)
    }
    fn raster_impl(&mut self, p: [P; 3], cancel: Option<&AtomicBool>) -> Result<u64, String> {
        let (origin, step, nx, ny) = (self.origin, self.step, self.nx, self.ny);
        Self::raster_cells(p, origin, step, nx, ny, cancel, |i, f| {
            self.z[i] = self.z[i].max(f)
        })
    }

    // Both execution modes use exactly the same polygon clipping and rounding.
    fn raster_cells(
        mut p: [P; 3],
        origin: [f64; 2],
        step: f64,
        nx: usize,
        ny: usize,
        cancel: Option<&AtomicBool>,
        mut update: impl FnMut(usize, f32),
    ) -> Result<u64, String> {
        for v in &mut p {
            v.x = (v.x - origin[0]) / step;
            v.y = (v.y - origin[1]) / step;
            if !v.x.is_finite() || !v.y.is_finite() {
                return Err("Coordenadas fuera de rango".into());
            }
        }
        let lo = |axis: usize| {
            p.iter()
                .map(|v| if axis == 0 { v.x } else { v.y })
                .fold(f64::INFINITY, f64::min)
        };
        let hi = |axis: usize| {
            p.iter()
                .map(|v| if axis == 0 { v.x } else { v.y })
                .fold(f64::NEG_INFINITY, f64::max)
        };
        let range = |axis: usize, n: usize| {
            let a = (lo(axis).ceil() - 1.).clamp(0., (n - 1) as f64) as usize;
            let b = hi(axis).floor().clamp(0., (n - 1) as f64) as usize;
            a..=b
        };
        let zero = P {
            x: 0.,
            y: 0.,
            z: 0.,
        };
        let mut a = [zero; 12];
        let mut b = [zero; 12];
        let mut c = [zero; 12];
        let mut d = [zero; 12];
        let mut visits = 0u64;
        for y in range(1, ny) {
            check_cancel(cancel)?;
            let n = clip(&p, &mut a, 1, y as f64, true);
            let n = clip(&a[..n], &mut b, 1, y as f64 + 1., false);
            if n == 0 {
                continue;
            }
            let min = b[..n].iter().map(|v| v.x).fold(f64::INFINITY, f64::min);
            let max = b[..n].iter().map(|v| v.x).fold(f64::NEG_INFINITY, f64::max);
            let x0 = (min.ceil() - 1.).clamp(0., (nx - 1) as f64) as usize;
            let x1 = max.floor().clamp(0., (nx - 1) as f64) as usize;
            for x in x0..=x1 {
                if x % 1024 == 0 {
                    check_cancel(cancel)?;
                }
                let m = clip(&b[..n], &mut c, 0, x as f64, true);
                let m = clip(&c[..m], &mut d, 0, x as f64 + 1., false);
                if m == 0 {
                    continue;
                }
                let h = d[..m].iter().map(|v| v.z).fold(f64::NEG_INFINITY, f64::max);
                let mut f = h as f32;
                if (f as f64) < h {
                    f = f.next_up();
                }
                if !f.is_finite() {
                    return Err("Altura fuera de rango".into());
                }
                // Canonical zero makes the maximum independent of arrival order.
                if f == 0.0 {
                    f = 0.0;
                }
                update(y * nx + x, f);
                visits += 1;
            }
        }
        Ok(visits)
    }
}
// One bounded input batch; the existing CAM workspace covers the raw records
// (3.125 MiB), reader and up to eight 2 MiB worker stacks. No second grid.
const RASTER_BATCH: usize = 65_536;

fn atomic_height_max(cell: &AtomicU32, value: f32) {
    let mut old = cell.load(Ordering::Relaxed);
    // Compare floats, not their unsigned representation (negative heights).
    while value > f32::from_bits(old) {
        match cell.compare_exchange_weak(old, value.to_bits(), Ordering::Relaxed, Ordering::Relaxed)
        {
            Ok(_) => break,
            Err(actual) => old = actual,
        }
    }
}

impl Grid {
    fn raster_workers(&self, requested: usize, count: usize) -> usize {
        // Avoid an invalid atomic view on platforms with different alignment.
        if std::mem::size_of::<AtomicU32>() != std::mem::size_of::<f32>()
            || (self.z.as_ptr() as usize) % std::mem::align_of::<AtomicU32>() != 0
            || std::mem::size_of::<f32>() % std::mem::align_of::<AtomicU32>() != 0
        {
            return 1;
        }
        requested.clamp(1, 8).min(count.max(1))
    }

    fn raster_batch(
        &mut self,
        records: &[u8],
        affine: Option<GeometryAffine>,
        cancel: &AtomicBool,
        requested: usize,
    ) -> Result<u64, String> {
        if records.len() % 50 != 0 {
            return Err("Bloque STL incompleto".into());
        }
        check_cancel(Some(cancel))?;
        let count = records.len() / 50;
        if count == 0 {
            return Ok(0);
        }
        let workers = self.raster_workers(requested, count);
        if workers == 1 {
            let mut visits = 0u64;
            for record in records.chunks_exact(50) {
                check_cancel(Some(cancel))?;
                visits = visits
                    .checked_add(self.raster_impl(
                        transformed_triangle(record.try_into().unwrap(), affine)?,
                        Some(cancel),
                    )?)
                    .ok_or("Contador fuera de rango")?;
            }
            return Ok(visits);
        }
        let (origin, step, nx, ny) = (self.origin, self.step, self.nx, self.ny);
        // SAFETY: size/alignment checked above; all f32 bit patterns are valid.
        // The exclusive borrow of self lasts until all scoped workers join.
        // During that interval the cells are accessed only through AtomicU32.
        // No non-atomic access or reallocation can occur; Relaxed is sufficient
        // for independent maxima and thread join publishes the completed grid.
        let cells = unsafe {
            std::slice::from_raw_parts(self.z.as_mut_ptr().cast::<AtomicU32>(), self.z.len())
        };
        let chunk_records = count.div_ceil(workers);
        std::thread::scope(|scope| -> Result<u64, String> {
            let mut handles = Vec::with_capacity(workers);
            let mut error = None;
            for chunk in records.chunks(chunk_records * 50) {
                match std::thread::Builder::new()
                    .stack_size(2 * 1024 * 1024)
                    .spawn_scoped(scope, move || -> Result<u64, String> {
                        let mut visits = 0u64;
                        for record in chunk.chunks_exact(50) {
                            check_cancel(Some(cancel))?;
                            let p = transformed_triangle(record.try_into().unwrap(), affine)?;
                            let n = Self::raster_cells(
                                p,
                                origin,
                                step,
                                nx,
                                ny,
                                Some(cancel),
                                |i, f| atomic_height_max(&cells[i], f),
                            )?;
                            visits = visits.checked_add(n).ok_or("Contador fuera de rango")?;
                        }
                        Ok(visits)
                    }) {
                    Ok(handle) => handles.push(handle),
                    Err(e) => {
                        error = Some(format!("No se pudo iniciar trabajador raster Z-grid: {e}"));
                        break;
                    }
                }
            }
            let mut visits = 0u64;
            // Join every worker even after an error; never expose a partial grid.
            for handle in handles {
                match handle.join() {
                    Ok(Ok(n)) => match visits.checked_add(n) {
                        Some(sum) => visits = sum,
                        None => {
                            if error.is_none() {
                                error = Some("Contador fuera de rango".into());
                            }
                        }
                    },
                    Ok(Err(e)) => {
                        if error.is_none() {
                            error = Some(e);
                        }
                    }
                    Err(_) => {
                        if error.is_none() {
                            error = Some("Trabajador raster Z-grid termino inesperadamente".into());
                        }
                    }
                }
            }
            match error {
                Some(e) => Err(e),
                None => Ok(visits),
            }
        })
    }
}
// The axis remains at the requested XY. Only the tool's lower envelope
// is bounded over a narrow phase interval, never by snapping the toolpath.
pub const PHASES: usize = 16;
// Cada fase conserva su propia tabla de contactos.
pub struct PhaseBank {
    kernels: Vec<Kernel>,
    cutter: CutterGeometry,
    allowance: f64,
}
impl PhaseBank {
    /// Cota superior del almacenamiento reservado: maximo cuadrado de cada fase.
    pub fn estimated_bytes(diameter: f64, step: f64) -> Result<usize, String> {
        let ratio = diameter * 0.5 / step;
        if !diameter.is_finite()
            || diameter <= 0.
            || !step.is_finite()
            || step <= 0.
            || !ratio.is_finite()
        {
            return Err("Diametro o paso invalido".into());
        }
        let extent = (ratio + 1.0 + 32.0 * f64::EPSILON * ratio.max(1.0)).floor();
        if extent >= i32::MAX as f64 {
            return Err("Extension de herramienta fuera de rango".into());
        }
        let side = (extent as usize)
            .checked_mul(2)
            .and_then(|n| n.checked_add(1))
            .ok_or("Dimension de herramienta fuera de rango")?;
        let bytes = side
            .checked_mul(side)
            .and_then(|n| n.checked_mul(std::mem::size_of::<zgrid_tool::Tap>()))
            .and_then(|n| {
                side.checked_mul(std::mem::size_of::<(usize, usize)>())
                    .and_then(|r| n.checked_add(r))
            })
            .and_then(|n| n.checked_add(std::mem::size_of::<Kernel>()))
            .and_then(|n| n.checked_mul(PHASES * PHASES))
            .ok_or("Memoria de herramienta fuera de rango")?;
        if bytes > isize::MAX as usize {
            return Err("Matrices de herramienta fuera del rango de asignacion".into());
        }
        Ok(bytes)
    }
    pub fn new(cutter: CutterGeometry, step: f64) -> Result<Self, String> {
        Self::with_budget(cutter, step, isize::MAX as usize)
    }
    pub fn with_budget(cutter: CutterGeometry, step: f64, budget: usize) -> Result<Self, String> {
        Self::with_allowance(cutter, step, budget, 0.0)
    }
    pub fn with_allowance(
        cutter: CutterGeometry,
        step: f64,
        budget: usize,
        allowance: f64,
    ) -> Result<Self, String> {
        if !allowance.is_finite() || allowance < 0.0 {
            return Err("Sobreespesor invalido".into());
        }
        let mut kernels = Vec::new();
        kernels
            .try_reserve_exact(PHASES * PHASES)
            .map_err(|_| "Memoria insuficiente para las fases")?;
        let mut remaining = budget
            .checked_sub(kernels.capacity() * std::mem::size_of::<Kernel>())
            .ok_or("Presupuesto de fases excedido")?;
        for y in 0..PHASES {
            for x in 0..PHASES {
                let lo = [
                    x as f64 / PHASES as f64 - 0.5,
                    y as f64 / PHASES as f64 - 0.5,
                ];
                let hi = [
                    (x + 1) as f64 / PHASES as f64 - 0.5,
                    (y + 1) as f64 / PHASES as f64 - 0.5,
                ];
                // Enlarge intervals slightly to cover ordinary coordinate roundoff.
                let lo = lo.map(|v| (v - 1e-8).max(-0.5));
                let hi = hi.map(|v| (v + 1e-8).min(0.5));
                let k =
                    Kernel::build_phase_with_allowance(cutter, step, remaining, lo, hi, allowance)?;
                remaining = remaining
                    .checked_sub(k.bytes())
                    .ok_or("Memoria de kernels excedida")?;
                kernels.push(k);
            }
        }
        Ok(Self {
            kernels,
            cutter,
            allowance,
        })
    }
    pub fn tap_count(&self, x: Axis, y: Axis) -> usize {
        self.kernels[y.phase * PHASES + x.phase].taps.len()
    }
    pub fn bytes(&self) -> usize {
        self.kernels.capacity() * std::mem::size_of::<Kernel>()
            + self.kernels.iter().map(Kernel::bytes).sum::<usize>()
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Axis {
    cell: i64,
    phase: usize,
}
pub fn axis_position(value: f64, origin: f64, step: f64) -> Result<Axis, String> {
    let u = (value - origin) / step;
    if !u.is_finite() || u.abs() > u32::MAX as f64 {
        return Err("Posicion fuera de rango".into());
    }
    let cell = u.floor();
    let phase = (((u - cell) * PHASES as f64).floor() as usize).min(PHASES - 1);
    Ok(Axis {
        cell: cell as i64,
        phase,
    })
}
/// Work counters for the same discrete contact model, not machine accuracy.
#[derive(Clone, Copy, Debug, Default)]
pub struct GridContactStats {
    pub blocks_tested: u64,
    pub taps_tested: u64,
    pub exhaustive_taps: u64,
}
impl GridContactStats {
    pub fn accumulate(&mut self, other: Self) {
        self.blocks_tested = self.blocks_tested.saturating_add(other.blocks_tested);
        self.taps_tested = self.taps_tested.saturating_add(other.taps_tested);
        self.exhaustive_taps = self.exhaustive_taps.saturating_add(other.exhaustive_taps);
    }
}

// The short-kernel path is the same exact reduction without spatial indexing.
// Also used if the actual kernel samples fail the monotonicity check.
fn contact_linear(grid: &Grid, k: &Kernel, x: Axis, y: Axis) -> Option<f64> {
    let mut best = f64::NEG_INFINITY;
    for t in &k.taps {
        let ix = x.cell + i64::from(t.dx);
        let iy = y.cell + i64::from(t.dy);
        if ix < 0 || iy < 0 || ix >= grid.nx as i64 || iy >= grid.ny as i64 {
            continue;
        }
        let z = grid.z[iy as usize * grid.nx + ix as usize];
        if z.is_finite() {
            best = best.max(f64::from(z) - t.z);
        }
    }
    best.is_finite().then_some(best)
}

#[derive(Clone, Copy)]
struct BlockCandidate {
    bx: usize,
    by: usize,
    upper: f64,
}
impl BlockCandidate {
    const EMPTY: Self = Self {
        bx: 0,
        by: 0,
        upper: f64::NEG_INFINITY,
    };
}

struct GridSearch<'a> {
    grid: &'a Grid,
    kernel: &'a Kernel,
    x: i64,
    y: i64,
    best: f64,
    stats: GridContactStats,
}
impl GridSearch<'_> {
    fn bound(&mut self, level: usize, bx: usize, by: usize) -> Option<BlockCandidate> {
        let l = &self.grid.levels[level];
        if bx >= l.nx || by >= l.ny {
            return None;
        }
        self.stats.blocks_tested += 1;
        let z = l.z[by * l.nx + bx];
        if !z.is_finite() {
            return None;
        }
        let x0 = bx * l.span;
        let y0 = by * l.span;
        let x1 = x0.saturating_add(l.span).min(self.grid.nx);
        let y1 = y0.saturating_add(l.span).min(self.grid.ny);
        // The nearest offset to the origin in the rectangle is an exact
        // minimum of the stored taps (validated when building the kernel).
        // No recomputation of the tool shape or subcell phase is involved.
        let dx = 0_i64.clamp(x0 as i64 - self.x, x1 as i64 - 1 - self.x);
        let dy = 0_i64.clamp(y0 as i64 - self.y, y1 as i64 - 1 - self.y);
        let t = self.kernel.tap(dx, dy)?;
        // Both extrema are stored values, and subtraction is monotone in
        // its operands, so this bounds every identical f64 leaf subtraction.
        let upper = f64::from(z) - t.z;
        (upper > self.best).then_some(BlockCandidate { bx, by, upper })
    }

    fn visit(&mut self, level: usize, node: BlockCandidate) {
        if node.upper <= self.best {
            return;
        }
        if level == 0 {
            self.leaf(node.bx, node.by);
            return;
        }
        let mut children = [BlockCandidate::EMPTY; 4];
        let mut n = 0;
        for by in node.by * 2..node.by * 2 + 2 {
            for bx in node.bx * 2..node.bx * 2 + 2 {
                if let Some(c) = self.bound(level - 1, bx, by) {
                    children[n] = c;
                    n += 1;
                }
            }
        }
        children[..n].sort_unstable_by(|a, b| b.upper.total_cmp(&a.upper));
        for &c in &children[..n] {
            self.visit(level - 1, c);
        }
    }

    fn leaf(&mut self, bx: usize, by: usize) {
        let x0 = bx * GRID_BLOCK;
        let y0 = by * GRID_BLOCK;
        let x1 = x0.saturating_add(GRID_BLOCK).min(self.grid.nx);
        let y1 = y0.saturating_add(GRID_BLOCK).min(self.grid.ny);
        for iy in y0..y1 {
            let row = self.kernel.row(iy as i64 - self.y);
            let Some(first) = row.first() else {
                continue;
            };
            let start = self.x + i64::from(first.dx);
            let lo = (x0 as i64 - start).clamp(0, row.len() as i64) as usize;
            let hi = (x1 as i64 - start).clamp(0, row.len() as i64) as usize;
            if lo >= hi {
                continue;
            }
            let ix = (start + lo as i64) as usize;
            let values = &self.grid.z[iy * self.grid.nx + ix..iy * self.grid.nx + ix + hi - lo];
            self.stats.taps_tested += (hi - lo) as u64;
            for (&z, t) in values.iter().zip(&row[lo..hi]) {
                if z.is_finite() {
                    self.best = self.best.max(f64::from(z) - t.z);
                }
            }
        }
    }
}

fn contact_counted(
    grid: &Grid,
    bank: &PhaseBank,
    x: Axis,
    y: Axis,
) -> (Option<f64>, GridContactStats) {
    let k = &bank.kernels[y.phase * PHASES + x.phase];
    let stats = GridContactStats {
        exhaustive_taps: k.taps.len() as u64,
        ..Default::default()
    };
    // For small cutters, an index costs more than a short sequential scan.
    if grid.levels.is_empty() || k.taps.len() <= 64 || !k.monotone {
        return (
            contact_linear(grid, k, x, y),
            GridContactStats {
                taps_tested: stats.exhaustive_taps,
                ..stats
            },
        );
    }
    let n = i64::from(k.extent);
    let x0 = (x.cell - n).max(0);
    let y0 = (y.cell - n).max(0);
    let x1 = (x.cell + n + 1).min(grid.nx as i64);
    let y1 = (y.cell + n + 1).min(grid.ny as i64);
    if x0 >= x1 || y0 >= y1 {
        return (None, stats);
    }
    let mut s = GridSearch {
        grid,
        kernel: k,
        x: x.cell,
        y: y.cell,
        best: f64::NEG_INFINITY,
        stats,
    };
    // Seed with a real contact at the closest grid cell to the axis.
    // This often discards whole flat regions before any descent.
    let ix = x.cell.clamp(x0, x1 - 1);
    let iy = y.cell.clamp(y0, y1 - 1);
    if let Some(t) = k.tap(ix - x.cell, iy - y.cell) {
        s.stats.taps_tested += 1;
        let z = grid.z[iy as usize * grid.nx + ix as usize];
        if z.is_finite() {
            s.best = f64::from(z) - t.z;
        }
    }
    // Start near the tool scale, rather than at the global grid root.
    // A footprint of width 2*n+1 meets at most three blocks per axis at
    // this level (unless the whole grid is already a single block).
    let width = (2 * n + 1) as u64;
    let level = grid
        .levels
        .iter()
        .rposition(|l| l.span as u64 <= width)
        .unwrap_or(0);
    let span = grid.levels[level].span;
    let mut roots = [BlockCandidate::EMPTY; 9];
    let mut count = 0;
    for by in y0 as usize / span..=(y1 as usize - 1) / span {
        for bx in x0 as usize / span..=(x1 as usize - 1) / span {
            if let Some(c) = s.bound(level, bx, by) {
                roots[count] = c;
                count += 1;
            }
        }
    }
    roots[..count].sort_unstable_by(|a, b| b.upper.total_cmp(&a.upper));
    for &c in &roots[..count] {
        s.visit(level, c);
    }
    (s.best.is_finite().then_some(s.best), s.stats)
}

pub fn contact(grid: &Grid, bank: &PhaseBank, x: Axis, y: Axis) -> Option<f64> {
    contact_counted(grid, bank, x, y).0
}
// Lower bound from a witnessed maximum in a cell entirely inside
// the cutter disk. No additional grid storage. The next lower f32 bounds
// the original maximum from below (the grid rounds upwards).
/// Experimental witness bound, valid only for a spherical cutter.
pub fn lower_bound_ball(grid: &Grid, bank: &PhaseBank, x: Axis, y: Axis) -> Option<f64> {
    if bank.allowance != 0.0 || !matches!(bank.cutter, CutterGeometry::BallNose { .. }) {
        return None;
    }

    let k = &bank.kernels[y.phase * PHASES + x.phase];
    let radius = k.radius;
    let lo = |a: Axis| (a.phase as f64 / PHASES as f64 - 0.5 - 1e-8).max(-0.5);
    let hi = |a: Axis| ((a.phase + 1) as f64 / PHASES as f64 - 0.5 + 1e-8).min(0.5);
    let far = |d: i32, a: Axis| {
        (f64::from(d) - 0.5 - hi(a))
            .abs()
            .max((f64::from(d) + 0.5 - lo(a)).abs())
    };
    let mut best = f64::NEG_INFINITY;
    for t in &k.taps {
        let ix = x.cell + i64::from(t.dx);
        let iy = y.cell + i64::from(t.dy);
        if ix < 0 || iy < 0 || ix >= grid.nx as i64 || iy >= grid.ny as i64 {
            continue;
        }
        let z = grid.z[iy as usize * grid.nx + ix as usize];
        if !z.is_finite() {
            continue;
        }
        // Inflate distance slightly; never use partially covered cells.
        let d = (far(t.dx, x).hypot(far(t.dy, y)) + 1e-8) * grid.step;
        if d >= radius {
            continue;
        }
        let u = d / radius;
        let h = radius * (u * u / (1.0 + ((1.0 - u) * (1.0 + u)).sqrt()));
        best = best.max(f64::from(z.next_down()) - h - 1e-9);
    }
    best.is_finite().then_some(best)
}
pub fn accept_bound(upper: Option<f64>, lower: Option<f64>, tol: f64) -> bool {
    matches!((upper,lower),(Some(u),Some(l)) if u>=l && u-l<=tol)
}

/// Owns the geometry and keeps the original STL handle alive. On Windows the
/// handle denies sharing for writes/deletion. Elsewhere only metadata checks
/// are performed; this is not an immutable snapshot on those platforms.
pub struct GridSource {
    grid: Grid,
    hi: [f64; 2],
    triangles: usize,
    file: File,
    len: u64,
    modified: SystemTime,
    preparation_diagnostics: String,
}
impl GridSource {
    pub fn grid(&self) -> &Grid {
        &self.grid
    }
    pub fn preparation_diagnostics(&self) -> &str {
        &self.preparation_diagnostics
    }
    pub fn upper_xy(&self) -> [f64; 2] {
        self.hi
    }
    pub fn triangles(&self) -> usize {
        self.triangles
    }
    pub fn source_len(&self) -> u64 {
        self.len
    }
    pub fn check_source(&self) -> Result<(), String> {
        let meta = self.file.metadata().map_err(|e| e.to_string())?;
        if meta.len() != self.len || meta.modified().map_err(|e| e.to_string())? != self.modified {
            return Err("STL cambiado".into());
        }
        Ok(())
    }
    pub fn open(
        path: &Path,
        step: f64,
        budget: usize,
        affine: Option<GeometryAffine>,
        cancel: &AtomicBool,
    ) -> Result<Self, String> {
        Self::open_with_workers(path, step, budget, affine, cancel, 1)
    }
    /// `budget` covers grid/index; the caller separately reserves raster workspace.
    pub fn open_with_workers(
        path: &Path,
        step: f64,
        budget: usize,
        affine: Option<GeometryAffine>,
        cancel: &AtomicBool,
        requested: usize,
    ) -> Result<Self, String> {
        if !step.is_finite() || step <= 0.0 || affine.is_some_and(|a| !a.is_finite()) {
            return Err("Paso o transformacion invalidos".into());
        }
        check_cancel(Some(cancel))?;
        let start = Instant::now();
        let mut opts = OpenOptions::new();
        opts.read(true);
        #[cfg(windows)]
        {
            use std::os::windows::fs::OpenOptionsExt;
            opts.share_mode(1);
        }
        let file = opts.open(path).map_err(|e| e.to_string())?;
        let meta = file.metadata().map_err(|e| e.to_string())?;
        let modified = meta.modified().map_err(|e| e.to_string())?;
        let mut r = BufReader::with_capacity(1024 * 1024, file);
        let mut header = [0; 84];
        r.read_exact(&mut header).map_err(|e| e.to_string())?;
        let count = u32::from_le_bytes(header[80..84].try_into().unwrap()) as usize;
        if count == 0 || meta.len() != 84 + count as u64 * 50 {
            return Err("STL binario invalido".into());
        }
        let mut lo = [f64::INFINITY; 2];
        let mut hi = [f64::NEG_INFINITY; 2];
        let mut rec = [0; 50];
        for i in 0..count {
            if i % 4096 == 0 {
                check_cancel(Some(cancel))?;
            }
            r.read_exact(&mut rec).map_err(|e| e.to_string())?;
            for p in transformed_triangle(&rec, affine)? {
                lo[0] = lo[0].min(p.x);
                lo[1] = lo[1].min(p.y);
                hi[0] = hi[0].max(p.x);
                hi[1] = hi[1].max(p.y);
            }
        }
        let scan = start.elapsed().as_secs_f64();
        if Grid::required_indexed_bytes(lo, hi, step)? > budget {
            return Err("Presupuesto Z-grid con jerarquia excedido".into());
        }
        let mut grid = Grid::new(lo, hi, step, budget)?;
        let scan_diagnostics = format!(
            "[ZGRID] triangles={count} step={step} bounds={lo:?}..{hi:?} nx={} ny={} bytes={} scan_s={scan:.6}",
            grid.nx,
            grid.ny,
            grid.z.capacity() * 4
        );
        eprintln!("{scan_diagnostics}");
        r.seek(SeekFrom::Start(84)).map_err(|e| e.to_string())?;
        let t = Instant::now();
        let mut visits = 0u64;
        let raster_workers = grid.raster_workers(requested, count);
        if raster_workers == 1 {
            for i in 0..count {
                if i % 4096 == 0 {
                    check_cancel(Some(cancel))?;
                }
                r.read_exact(&mut rec).map_err(|e| e.to_string())?;
                visits = visits
                    .checked_add(
                        grid.raster_impl(transformed_triangle(&rec, affine)?, Some(cancel))?,
                    )
                    .ok_or("Contador fuera de rango")?;
                if (i + 1) % 5_000_000 == 0 {
                    eprintln!("[ZGRID] processed={}", i + 1);
                }
            }
        } else {
            let batch_bytes = count.min(RASTER_BATCH) * 50;
            let mut records = Vec::new();
            records
                .try_reserve_exact(batch_bytes)
                .map_err(|_| "Memoria insuficiente para bloque STL")?;
            records.resize(batch_bytes, 0u8);
            let mut done = 0usize;
            while done < count {
                check_cancel(Some(cancel))?;
                let n = (count - done).min(RASTER_BATCH);
                let batch = &mut records[..n * 50];
                r.read_exact(batch).map_err(|e| e.to_string())?;
                visits = visits
                    .checked_add(grid.raster_batch(batch, affine, cancel, raster_workers)?)
                    .ok_or("Contador fuera de rango")?;
                let previous = done;
                done += n;
                if done / 5_000_000 != previous / 5_000_000 {
                    eprintln!("[ZGRID] processed={done}");
                }
            }
        }
        let raster = t.elapsed().as_secs_f64();
        let after = r.get_ref().metadata().map_err(|e| e.to_string())?;
        if after.len() != meta.len() || after.modified().map_err(|e| e.to_string())? != modified {
            return Err("STL cambiado".into());
        }
        let mut filled = 0;
        let mut zmin = f32::INFINITY;
        let mut zmax = f32::NEG_INFINITY;
        for (i, &z) in grid.z.iter().enumerate() {
            if i % 65536 == 0 {
                check_cancel(Some(cancel))?;
            }
            if z.is_finite() {
                filled += 1;
                zmin = zmin.min(z);
                zmax = zmax.max(z);
            }
        }
        let raster_diagnostics = format!(
            "[ZGRID PERF] filled={filled} empty={} cell_visits={visits} zmin={zmin} zmax={zmax} raster_s={raster:.6} total_s={:.6} raster_workers={raster_workers}",
            grid.z.len() - filled,
            start.elapsed().as_secs_f64()
        );
        eprintln!("{raster_diagnostics}");

        let hierarchy_start = Instant::now();
        grid.build_hierarchy(budget, Some(cancel))?;
        let index_diagnostics = format!(
            "[ZGRID INDEX] levels={} hierarchy_bytes={} build_s={:.6}",
            grid.levels.len(),
            grid.hierarchy_bytes(),
            hierarchy_start.elapsed().as_secs_f64()
        );
        eprintln!("{index_diagnostics}");
        check_cancel(Some(cancel))?;
        let after = r.get_ref().metadata().map_err(|e| e.to_string())?;
        if after.len() != meta.len() || after.modified().map_err(|e| e.to_string())? != modified {
            return Err("STL cambiado".into());
        }
        let preparation_diagnostics =
            format!("{scan_diagnostics}\n{raster_diagnostics}\n{index_diagnostics}");
        Ok(Self {
            grid,
            hi,
            triangles: count,
            file: r.into_inner(),
            len: meta.len(),
            modified,
            preparation_diagnostics,
        })
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    fn p(x: f64, y: f64, z: f64) -> P {
        P { x, y, z }
    }
    #[test]
    fn raster_workers_match_all_cells_and_visits() {
        let mut records = Vec::new();
        for i in 0..37 {
            let x = (i % 7) as f32 * 0.25;
            let y = (i % 5) as f32 * 0.25;
            let z = (i % 11) as f32 - 6.0;
            let points = [[x, y, z], [x + 0.5, y, z + 0.25], [x, y + 0.5, z - 0.125]];
            records.extend_from_slice(&[0u8; 12]);
            for point in points {
                for v in point {
                    records.extend_from_slice(&v.to_le_bytes());
                }
            }
            records.extend_from_slice(&[0u8; 2]);
        }
        // Vertical face, boundary and signed zero.
        for points in [
            [[1.0f32, 1.0, -0.0], [1.0, 1.0, 0.0], [1.0, 1.5, -1.0]],
            [[0.0, 0.0, -0.0], [0.25, 0.0, -0.0], [0.0, 0.25, -0.0]],
        ] {
            records.extend_from_slice(&[0u8; 12]);
            for point in points {
                for v in point {
                    records.extend_from_slice(&v.to_le_bytes());
                }
            }
            records.extend_from_slice(&[0u8; 2]);
        }
        let cancel = AtomicBool::new(false);
        let mut reference = Grid::new([0., 0.], [3., 3.], 0.125, 65536).unwrap();
        let expected = reference.raster_batch(&records, None, &cancel, 1).unwrap();
        for workers in [2, 4, 8] {
            let mut actual = Grid::new([0., 0.], [3., 3.], 0.125, 65536).unwrap();
            let mut visits = 0;
            for batch in records.chunks(13 * 50) {
                visits += actual.raster_batch(batch, None, &cancel, workers).unwrap();
            }
            assert_eq!(visits, expected);
            assert_eq!(
                actual.z.iter().map(|v| v.to_bits()).collect::<Vec<_>>(),
                reference.z.iter().map(|v| v.to_bits()).collect::<Vec<_>>()
            );
        }
        cancel.store(true, Ordering::Relaxed);
        assert!(reference.raster_batch(&records, None, &cancel, 8).is_err());
    }
    #[test]
    fn slope_and_empty() {
        let mut g = Grid::new([0., 0.], [3., 3.], 1., 1024).unwrap();
        g.raster([p(0., 0., 0.), p(2., 0., 2.), p(0., 2., 0.)])
            .unwrap();
        assert_eq!(g.z[0], 1.);
        assert_eq!(g.z[1], 2.);
        assert_eq!(g.z[8], f32::NEG_INFINITY);
    }
    #[test]
    fn vertical_and_tiny() {
        let mut g = Grid::new([0., 0.], [2., 2.], 1., 1024).unwrap();
        g.raster([p(0.2, 0.2, 1.), p(0.2, 0.2, 9.), p(0.2, 0.3, 2.)])
            .unwrap();
        assert_eq!(g.z[0], 9.);
        g.raster([p(1.1, 1.1, 5.), p(1.2, 1.1, 5.), p(1.1, 1.2, 5.)])
            .unwrap();
        assert_eq!(g.z[3], 5.);
    }
    #[test]
    fn contact_plane_and_edge() {
        let mut g = Grid::new([0., 0.], [2., 2.], 0.25, 4096).unwrap();
        g.z.fill(5.0);
        let bank = PhaseBank::new(
            CutterGeometry::BallNose {
                diameter_model: 0.1,
            },
            0.25,
        )
        .unwrap();
        for x in [0., 0.013, 0.125, 0.24999, 1., 2.] {
            for y in [0., 0.2, 1.123, 2.] {
                let a = axis_position(x, 0., 0.25).unwrap();
                let b = axis_position(y, 0., 0.25).unwrap();
                assert_eq!(contact(&g, &bank, a, b), Some(5.0));
            }
        }
        let a = axis_position(-1., 0., 0.25).unwrap();
        assert_eq!(contact(&g, &bank, a, a), None);
        g.z.fill(f32::NEG_INFINITY);
        let a = axis_position(1., 0., 0.25).unwrap();
        assert_eq!(contact(&g, &bank, a, a), None);
    }
    #[test]
    fn contact_slope_bound() {
        let mut g = Grid::new([0., 0.], [2., 2.], 0.1, 4096).unwrap();
        g.raster([p(0., 0., 0.), p(2., 0., 2.), p(0., 2., 0.)])
            .unwrap();
        g.raster([p(2., 2., 2.), p(2., 0., 2.), p(0., 2., 0.)])
            .unwrap();
        let bank = PhaseBank::new(
            CutterGeometry::BallNose {
                diameter_model: 0.1,
            },
            0.1,
        )
        .unwrap();
        for x in [0.31, 0.4, 0.499, 0.523, 1.1] {
            let z = contact(
                &g,
                &bank,
                axis_position(x, 0., 0.1).unwrap(),
                axis_position(0.9, 0., 0.1).unwrap(),
            )
            .unwrap();
            let exact = x + 0.05 * (2.0_f64.sqrt() - 1.0);
            assert!(z + 1e-10 >= exact);
            assert!(z - exact < 0.2);
        }
    }
    #[test]
    fn lower_bound_plane() {
        let mut g = Grid::new([0., 0.], [2., 2.], 0.025, 100000).unwrap();
        g.z.fill(5.0);
        let bank = PhaseBank::new(
            CutterGeometry::BallNose {
                diameter_model: 0.1,
            },
            0.025,
        )
        .unwrap();
        for x in [0., 0.013, 0.51, 1.123, 2.] {
            for y in [0., 0.2, 1.123, 2.] {
                let a = axis_position(x, 0., 0.025).unwrap();
                let b = axis_position(y, 0., 0.025).unwrap();
                if let Some(l) = lower_bound_ball(&g, &bank, a, b) {
                    assert!(l <= 5.0);
                }
            }
        }
        let a = axis_position(1.0125, 0., 0.025).unwrap();
        let l = lower_bound_ball(&g, &bank, a, a).unwrap();
        assert!(l > 4.99 && l <= 5.0);
        assert!(accept_bound(Some(5.0), Some(l), 0.01));
        assert!(!accept_bound(Some(5.0), None, 0.01));
        assert!(!accept_bound(Some(5.0), Some(5.1), 0.1));
        g.z.fill(f32::NEG_INFINITY);
        assert!(lower_bound_ball(&g, &bank, a, a).is_none());
    }
    #[test]
    fn partial_cell_not_witness() {
        let mut g = Grid::new([0., 0.], [2., 2.], 0.1, 4096).unwrap();
        g.z.fill(5.0);
        let bank = PhaseBank::new(
            CutterGeometry::BallNose {
                diameter_model: 0.1,
            },
            0.1,
        )
        .unwrap();
        let a = axis_position(1.05, 0., 0.1).unwrap();
        assert!(lower_bound_ball(&g, &bank, a, a).is_none());
    }
    #[test]
    fn budget() {
        assert!(Grid::new([0., 0.], [100., 100.], 0.01, 1024).is_err());
    }
    #[test]
    fn estimate_large_grid_without_allocation() {
        assert_eq!(
            Grid::required_bytes([0., 0.], [255.16, 200.], 0.001).unwrap(),
            204128000000usize
        );
        assert!(Grid::required_bytes([0., 0.], [1e20, 1.], 0.001).is_err());
    }
    #[test]
    fn phase_budget_and_estimate() {
        let cutter = CutterGeometry::BallNose {
            diameter_model: 0.1,
        };
        let estimate = PhaseBank::estimated_bytes(0.1, 0.025).unwrap();
        let bank = PhaseBank::with_budget(cutter, 0.025, estimate).unwrap();
        assert!(bank.bytes() <= estimate);
        assert!(PhaseBank::with_budget(cutter, 0.025, 1).is_err());
    }

    #[test]
    fn hierarchical_contact_matches_exhaustive_for_all_profiles_and_phases() {
        let step = 0.1;
        let mut g = Grid::new([0., 0.], [3.7, 2.9], step, 100000).unwrap();
        let cutters = [
            CutterGeometry::Flat {
                diameter_model: 2.0,
            },
            CutterGeometry::BallNose {
                diameter_model: 2.0,
            },
            CutterGeometry::BullNose {
                diameter_model: 2.0,
                corner_radius_model: 0.25,
            },
            CutterGeometry::VBit {
                diameter_model: 2.0,
                included_angle_deg: 60.0,
            },
            CutterGeometry::ConicalFlat {
                diameter_model: 2.0,
                tip_diameter_model: 0.2,
                included_angle_deg: 60.0,
            },
            CutterGeometry::ConicalBall {
                diameter_model: 2.0,
                tip_sphere_radius_model: 0.15,
                included_angle_deg: 60.0,
            },
        ];
        let banks: Vec<_> = cutters
            .into_iter()
            .flat_map(|c| [0.0, 0.2].into_iter().map(move |a| (c, a)))
            .map(|(c, a)| PhaseBank::with_allowance(c, step, 20_000_000, a).unwrap())
            .collect();
        for bank in &banks {
            assert!(bank.kernels.iter().all(|k| k.monotone && k.taps.len() > 64));
        }
        let cancel = AtomicBool::new(false);
        // Odd grid dimensions, holes, negative and positive heights, equal
        // maxima, sharp peaks, near edges, and axes outside the grid.
        for pattern in 0..4 {
            for (i, z) in g.z.iter_mut().enumerate() {
                let x = (i % g.nx) as f32;
                let y = (i / g.nx) as f32;
                *z = match pattern {
                    0 => 5.0,
                    1 => x * 0.07 - y * 0.09 - 1.0,
                    2 => {
                        if i % 13 == 0 {
                            f32::NEG_INFINITY
                        } else {
                            ((i.wrapping_mul(2654435761usize) % 997) as f32) * 0.013 - 7.0
                        }
                    }
                    _ => f32::NEG_INFINITY,
                };
            }
            g.build_hierarchy(100000, Some(&cancel)).unwrap();
            for bank in &banks {
                for py in 0..PHASES {
                    for px in 0..PHASES {
                        let k = &bank.kernels[py * PHASES + px];
                        for (ix, iy) in [
                            (-12, 10),
                            (-1, -1),
                            (0, 0),
                            (3, 4),
                            (8, 7),
                            (18, 13),
                            (36, 28),
                            (39, 30),
                            (50, 50),
                        ] {
                            let x = Axis {
                                cell: ix,
                                phase: px,
                            };
                            let y = Axis {
                                cell: iy,
                                phase: py,
                            };
                            let expected = contact_linear(&g, k, x, y);
                            let (actual, _) = contact_counted(&g, bank, x, y);
                            // Equal signed zeros are geometrically identical; f64::max
                            // need not preserve their representation when order changes.
                            assert_eq!(
                                actual, expected,
                                "pattern={pattern}, phase={px},{py}, cell={ix},{iy}"
                            );
                            if let (Some(a), Some(b)) = (actual, expected) {
                                if a != 0.0 {
                                    assert_eq!(a.to_bits(), b.to_bits());
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn hierarchy_reduces_work_and_respects_budget_and_cancellation() {
        let step = 0.05;
        let lo = [0., 0.];
        let hi = [5.15, 4.35];
        let estimate = Grid::required_indexed_bytes(lo, hi, step).unwrap();
        let mut g = Grid::new(lo, hi, step, estimate).unwrap();
        g.z.fill(5.0);
        assert!(
            g.build_hierarchy(Grid::required_bytes(lo, hi, step).unwrap(), None)
                .is_err()
        );
        let cancelled = AtomicBool::new(true);
        assert!(g.build_hierarchy(estimate, Some(&cancelled)).is_err());
        cancelled.store(false, Ordering::Relaxed);
        g.build_hierarchy(estimate, Some(&cancelled)).unwrap();
        assert!(g.bytes() <= estimate);
        let bank = PhaseBank::new(
            CutterGeometry::BallNose {
                diameter_model: 4.0,
            },
            step,
        )
        .unwrap();
        let a = Axis { cell: 42, phase: 9 };
        let b = Axis { cell: 45, phase: 4 };
        let (z, stats) = contact_counted(&g, &bank, a, b);
        assert_eq!(z, Some(5.0));
        assert!(stats.blocks_tested > 0);
        assert!(stats.taps_tested < stats.exhaustive_taps / 10, "{stats:?}");
        let small = PhaseBank::new(
            CutterGeometry::Flat {
                diameter_model: 0.1,
            },
            step,
        )
        .unwrap();
        let (z, stats) = contact_counted(&g, &small, a, b);
        assert_eq!(z, Some(5.0));
        assert_eq!(stats.blocks_tested, 0);
        assert_eq!(stats.taps_tested, stats.exhaustive_taps);
    }

    #[test]
    fn transformed_source_and_cancel() {
        use std::io::Write;
        let path = std::env::temp_dir().join(format!(
            "lagucam_transformed_grid_{}_{}.stl",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        struct Cleanup(std::path::PathBuf);
        impl Drop for Cleanup {
            fn drop(&mut self) {
                let _ = std::fs::remove_file(&self.0);
            }
        }
        let _cleanup = Cleanup(path.clone());
        let mut f = OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&path)
            .unwrap();
        let mut header = [0u8; 84];
        header[80..84].copy_from_slice(&1u32.to_le_bytes());
        f.write_all(&header).unwrap();
        let mut rec = [0u8; 50];
        for (i, p) in [[0f32, 0., 2.], [1., 0., 2.], [0., 1., 2.]]
            .iter()
            .enumerate()
        {
            for (j, v) in p.iter().enumerate() {
                let k = 12 + i * 12 + j * 4;
                rec[k..k + 4].copy_from_slice(&v.to_le_bytes());
            }
        }
        f.write_all(&rec).unwrap();
        drop(f);
        let cancel = AtomicBool::new(false);
        let affine = GeometryAffine {
            columns: [[2., 0., 0.], [0., 2., 0.], [0., 0., 2.]],
            offset: [10., 20., 3.],
        };
        let source = GridSource::open(&path, 0.25, 4096, Some(affine), &cancel).unwrap();
        assert_eq!(source.grid().origin(), [10., 20.]);
        assert_eq!(source.upper_xy(), [12., 22.]);
        assert_eq!(source.triangles(), 1);
        assert_eq!(source.source_len(), 134);
        let bank = PhaseBank::new(
            CutterGeometry::BallNose {
                diameter_model: 0.1,
            },
            0.25,
        )
        .unwrap();
        assert_eq!(source.grid().query(&bank, 10.5, 20.5).unwrap(), Some(7.));
        let wrong = PhaseBank::new(
            CutterGeometry::BallNose {
                diameter_model: 0.1,
            },
            0.5,
        )
        .unwrap();
        assert!(source.grid().query(&wrong, 10.5, 20.5).is_err());
        source.check_source().unwrap();
        drop(source);
        cancel.store(true, Ordering::Relaxed);
        assert!(GridSource::open(&path, 0.25, 4096, None, &cancel).is_err());
    }
}
