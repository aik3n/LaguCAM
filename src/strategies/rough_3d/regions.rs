//! Regiones XY del centro de fresa a una cota fija, sobre celdas completas.
//! No es un dominio de material ni una autorizacion de movimientos: faltan
//! bruto, area, montaje, accesos, enlaces y comprobacion del barrido real.
//! La frontera es la union exacta de celdas libres; no interpolar alturas.
use super::rough_3d_compensation::Envelope;
use std::{
    mem::size_of,
    ops::Range,
    sync::atomic::{AtomicBool, Ordering},
};

const FREE: u8 = 1;
const SEEN: u8 = 2;
const EMPTY: f32 = f32::NEG_INFINITY;

#[derive(Clone, Copy, Debug)]
pub(crate) struct Limits {
    /// Buffers adicionales contabilizados (no incluye el mapa prestado).
    pub bytes: usize,
    pub max_boundary_edges: usize,
}

/// Vertice de la rejilla, no centro de celda. X e Y crecen en el modelo.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) struct Vertex {
    pub x: u32,
    pub y: u32,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct Ring {
    /// Cierre implicito. Solo se eliminan vertices colineales.
    pub vertices: Range<usize>,
    /// Doble area orientada en unidades de celda: exterior +, hueco -.
    pub twice_area: i128,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct Region {
    /// Componentes de cuatro vecinos. Los contactos solo por vertice no unen.
    pub rings: Range<usize>,
    pub cells: usize,
    /// Puede haber anillos que se toquen o un anillo con vertice repetido.
    /// No entregar directamente a una biblioteca que exija poligonos simples.
    pub touches_at_vertex: bool,
}

#[derive(Debug)]
pub(crate) struct Regions {
    pub z_mm: f64,
    pub source_origin: [f64; 2],
    pub step_mm: f64,
    pub padding: [usize; 4],
    pub dimensions: [usize; 2],
    pub vertices: Vec<Vertex>,
    pub rings: Vec<Ring>,
    pub regions: Vec<Region>,
    pub free_cells: usize,
    pub boundary_edges: usize,
    /// Pico de capacidades de los buffers durante esta extraccion.
    pub accounted_bytes: usize,
}

impl Regions {
    /// Misma referencia que la compensacion: indice fuente firmado.
    pub(crate) fn corner_mm(&self, v: Vertex) -> [f64; 2] {
        [
            self.source_origin[0] + (f64::from(v.x) - self.padding[0] as f64) * self.step_mm,
            self.source_origin[1] + (f64::from(v.y) - self.padding[2] as f64) * self.step_mm,
        ]
    }
}

fn check(cancel: &AtomicBool) -> Result<(), String> {
    if cancel.load(Ordering::Relaxed) {
        Err("Regiones 3D canceladas".into())
    } else {
        Ok(())
    }
}

struct Budget {
    used: usize,
    limit: usize,
}

impl Budget {
    // Reserva antes de escribir. No hay buffers ocultos de segmentos o hashes.
    fn reserve<T>(&mut self, v: &mut Vec<T>, needed: usize) -> Result<(), String> {
        if needed <= v.capacity() {
            return Ok(());
        }
        let item = size_of::<T>();
        let remaining = (self.limit - self.used) / item;
        let old = v.capacity();
        if needed - old > remaining {
            return Err("Presupuesto de memoria de regiones 3D excedido".into());
        }
        let target = needed.max(old.saturating_mul(2).max(16).min(old.saturating_add(remaining)));
        v.try_reserve_exact(target - v.len())
            .map_err(|_| "Memoria insuficiente para regiones 3D")?;
        let extra = (v.capacity() - old)
            .checked_mul(item)
            .ok_or("Memoria de regiones 3D fuera de rango")?;
        self.used = self.used.checked_add(extra).ok_or("Memoria de regiones 3D fuera de rango")?;
        if self.used > self.limit {
            return Err("Capacidad real de regiones 3D excede el presupuesto".into());
        }
        Ok(())
    }

    fn push<T>(&mut self, v: &mut Vec<T>, item: T) -> Result<(), String> {
        let needed = v.len().checked_add(1).ok_or("Dimension de regiones 3D fuera de rango")?;
        self.reserve(v, needed)?;
        v.push(item);
        Ok(())
    }
}

// E, N, W, S, con la celda libre siempre a la izquierda de la arista.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Edge {
    cell: usize,
    dir: u8,
}

struct Grid {
    w: usize,
    h: usize,
    state: Vec<u8>,
}

impl Grid {
    fn free(&self, i: Option<usize>) -> bool {
        i.is_some_and(|i| self.state[i] & FREE != 0)
    }

    fn neighbors(&self, i: usize) -> [Option<usize>; 4] {
        let x = i % self.w;
        let y = i / self.w;
        [
            (y > 0).then(|| i - self.w),
            (x + 1 < self.w).then(|| i + 1),
            (y + 1 < self.h).then(|| i + self.w),
            (x > 0).then(|| i - 1),
        ]
    }

    fn boundary(&self, edge: Edge) -> bool {
        self.state[edge.cell] & FREE != 0
            && !self.free(self.neighbors(edge.cell)[edge.dir as usize])
    }

    fn used(&self, e: Edge) -> bool {
        self.state[e.cell] & (4u8 << e.dir) != 0
    }

    fn mark(&mut self, e: Edge) {
        self.state[e.cell] |= 4u8 << e.dir;
    }

    fn end(&self, e: Edge) -> Vertex {
        let x = (e.cell % self.w) as u32;
        let y = (e.cell / self.w) as u32;
        match e.dir {
            0 => Vertex { x: x + 1, y },
            1 => Vertex { x: x + 1, y: y + 1 },
            2 => Vertex { x, y: y + 1 },
            _ => Vertex { x, y },
        }
    }

    fn outgoing(&self, v: Vertex, dir: u8) -> Option<Edge> {
        let x = v.x as usize;
        let y = v.y as usize;
        let (cx, cy) = match dir {
            0 => (x, y),
            1 => (x.checked_sub(1)?, y),
            2 => (x.checked_sub(1)?, y.checked_sub(1)?),
            _ => (x, y.checked_sub(1)?),
        };
        if cx >= self.w || cy >= self.h {
            return None;
        }
        let edge = Edge { cell: cy * self.w + cx, dir };
        self.boundary(edge).then_some(edge)
    }

    fn successor(&self, e: Edge, v: Vertex) -> Result<(Edge, bool), String> {
        let mut next = None;
        let mut choices = 0;
        // En una silla diagonal girar a la izquierda: no cruzar a la celda
        // que solo comparte un vertice. No depende del orden de visita.
        for dir in [(e.dir + 1) % 4, e.dir, (e.dir + 3) % 4] {
            if let Some(candidate) = self.outgoing(v, dir) {
                choices += 1;
                if next.is_none() {
                    next = Some(candidate);
                }
            }
        }
        next.map(|edge| (edge, choices > 1)).ok_or_else(|| "Frontera 3D abierta".into())
    }
}

fn trace(
    grid: &mut Grid,
    start: Edge,
    out: &mut Regions,
    budget: &mut Budget,
    max_edges: usize,
    cancel: &AtomicBool,
) -> Result<bool, String> {
    let first = out.vertices.len();
    let mut edge = start;
    let mut touching = false;
    loop {
        if out.boundary_edges % 4096 == 0 {
            check(cancel)?;
        }
        if out.boundary_edges >= max_edges {
            return Err("Presupuesto de aristas de regiones 3D excedido".into());
        }
        if grid.used(edge) {
            return Err("Frontera 3D repite una arista".into());
        }
        grid.mark(edge);
        out.boundary_edges += 1;
        let end = grid.end(edge);
        let (next, saddle) = grid.successor(edge, end)?;
        touching |= saddle;
        if edge.dir != next.dir {
            budget.push(&mut out.vertices, end)?;
        }
        if next == start {
            break;
        }
        edge = next;
    }
    let end = out.vertices.len();
    let vertices = &out.vertices[first..end];
    if vertices.len() < 4 {
        return Err("Anillo de regiones 3D degenerado".into());
    }
    let mut twice_area = 0i128;
    for (i, a) in vertices.iter().enumerate() {
        if i % 4096 == 0 {
            check(cancel)?;
        }
        let b = vertices[(i + 1) % vertices.len()];
        twice_area += i128::from(a.x) * i128::from(b.y) - i128::from(a.y) * i128::from(b.x);
    }
    if twice_area == 0 {
        return Err("Anillo de regiones 3D sin area".into());
    }
    budget.push(&mut out.rings, Ring { vertices: first..end, twice_area })?;
    Ok(touching)
}

/// Solo se admiten celdas cuyo maximo compensado <= Z. Fuera del mapa no se
/// presupone espacio libre. Un valor -infinito significa ausencia de objetivo,
/// no ausencia de bruto. Se procesa una sola capa; el mapa no se modifica.
pub(crate) fn extract(
    map: &Envelope,
    z_mm: f64,
    limits: Limits,
    cancel: &AtomicBool,
) -> Result<Regions, String> {
    check(cancel)?;
    let [w, h] = map.dimensions;
    let n = w.checked_mul(h).ok_or("Dimension de regiones 3D fuera de rango")?;
    if w == 0
        || h == 0
        || n > u32::MAX as usize
        || n != map.upper.len()
        || !z_mm.is_finite()
        || !map.step_mm.is_finite()
        || map.step_mm <= 0.0
        || map.source_origin.iter().any(|v| !v.is_finite())
        || map.padding[0].checked_add(map.padding[1]).is_none_or(|p| p >= w)
        || map.padding[2].checked_add(map.padding[3]).is_none_or(|p| p >= h)
    {
        return Err("Entradas de regiones 3D invalidas".into());
    }
    for (origin, dim, pad) in [(map.source_origin[0], w, map.padding[0]), (map.source_origin[1], h, map.padding[2])] {
        let lo = origin - pad as f64 * map.step_mm;
        let hi = origin + (dim - pad) as f64 * map.step_mm;
        if !lo.is_finite() || !hi.is_finite() || lo + map.step_mm <= lo || hi - map.step_mm >= hi {
            return Err("Coordenadas de regiones 3D no representables".into());
        }
    }
    let mut budget = Budget { used: 0, limit: limits.bytes };
    let mut grid = Grid { w, h, state: Vec::new() };
    budget.reserve(&mut grid.state, n)?;
    let mut free_cells = 0;
    for block in map.upper.chunks(4096) {
        check(cancel)?;
        for &v in block {
            if v != EMPTY && !v.is_finite() {
                return Err("Altura invalida en regiones 3D".into());
            }
            let free = f64::from(v) <= z_mm;
            grid.state.push(if free { FREE } else { 0 });
            free_cells += free as usize;
        }
    }
    let mut out = Regions {
        z_mm,
        source_origin: map.source_origin,
        step_mm: map.step_mm,
        padding: map.padding,
        dimensions: [w, h],
        vertices: Vec::new(),
        rings: Vec::new(),
        regions: Vec::new(),
        free_cells,
        boundary_edges: 0,
        accounted_bytes: 0,
    };
    let mut queue: Vec<u32> = Vec::new();
    let mut counted = 0usize;
    for seed in 0..n {
        if seed % 4096 == 0 {
            check(cancel)?;
        }
        if grid.state[seed] & (FREE | SEEN) != FREE {
            continue;
        }
        queue.clear();
        grid.state[seed] |= SEEN;
        budget.push(&mut queue, seed as u32)?;
        let mut read = 0;
        while read < queue.len() {
            if read % 4096 == 0 {
                check(cancel)?;
            }
            let cell = queue[read] as usize;
            read += 1;
            for i in grid.neighbors(cell).into_iter().flatten() {
                if grid.state[i] & (FREE | SEEN) == FREE {
                    grid.state[i] |= SEEN;
                    budget.push(&mut queue, i as u32)?;
                }
            }
        }
        let first = out.rings.len();
        let mut touching = false;
        for (j, &cell) in queue.iter().enumerate() {
            if j % 4096 == 0 {
                check(cancel)?;
            }
            let cell = cell as usize;
            let neighbors = grid.neighbors(cell);
            for (dir, neighbor) in neighbors.into_iter().enumerate() {
                let edge = Edge { cell, dir: dir as u8 };
                if !grid.free(neighbor) && !grid.used(edge) {
                    touching |= trace(&mut grid, edge, &mut out, &mut budget, limits.max_boundary_edges, cancel)?;
                }
            }
        }
        let last = out.rings.len();
        // Contabilidad exacta de la union. No descartar islas ni huecos pequenos.
        let mut area = 0i128;
        let mut outer = 0;
        for (i, ring) in out.rings[first..last].iter().enumerate() {
            if i % 4096 == 0 { check(cancel)?; }
            area += ring.twice_area;
            outer += (ring.twice_area > 0) as usize;
        }
        if area != 2 * queue.len() as i128 || outer != 1 {
            return Err("Topologia o area inconsistente en regiones 3D".into());
        }
        budget.push(&mut out.regions, Region { rings: first..last, cells: queue.len(), touches_at_vertex: touching })?;
        counted += queue.len();
    }
    if counted != free_cells {
        return Err("Cobertura de regiones 3D inconsistente".into());
    }
    check(cancel)?;
    out.accounted_bytes = budget.used;
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    const LIMITS: Limits = Limits { bytes: 256 * 1024 * 1024, max_boundary_edges: 64_000_000 };

    fn map(w: usize, h: usize, upper: Vec<f32>) -> Envelope {
        Envelope {
            source_origin: [-10., 20.],
            step_mm: 0.5,
            padding: [0; 4],
            dimensions: [w, h],
            upper,
            accounted_bytes: 0,
            work_bound: 0,
        }
    }

    fn at(mask: &[&str]) -> Envelope {
        let w = mask[0].len();
        let h = mask.len();
        let upper = mask.iter().rev().flat_map(|row| {
            assert_eq!(row.len(), w);
            row.bytes().map(|b| if b == b'.' { EMPTY } else { 5.0 })
        }).collect();
        map(w, h, upper)
    }

    // Referencia independiente: numero de vueltas de todas las fronteras en
    // el centro de una celda. Coordenadas dobles enteras, sin tolerancia f64.
    fn winding(r: &Regions, x: usize, y: usize) -> i32 {
        let px = 2 * x as i64 + 1;
        let py = 2 * y as i64 + 1;
        let mut count = 0;
        for ring in &r.rings {
            let vertices = &r.vertices[ring.vertices.clone()];
            for (i, a) in vertices.iter().enumerate() {
                let b = vertices[(i + 1) % vertices.len()];
                assert!(a.x == b.x || a.y == b.y);
                assert_ne!(a, &b);
                if a.x == b.x && 2 * i64::from(a.x) > px {
                    let ay = 2 * i64::from(a.y);
                    let by = 2 * i64::from(b.y);
                    if ay <= py && py < by { count += 1; }
                    if by <= py && py < ay { count -= 1; }
                }
            }
        }
        count
    }

    fn verify(map: &Envelope, r: &Regions) {
        let [w, h] = map.dimensions;
        let mut edges = 0;
        let mut cells = 0;
        for y in 0..h {
            for x in 0..w {
                let free = f64::from(map.upper[y * w + x]) <= r.z_mm;
                assert_eq!(winding(r, x, y), free as i32);
                if free {
                    cells += 1;
                    for (nx, ny) in [(x as isize - 1, y as isize), (x as isize + 1, y as isize), (x as isize, y as isize - 1), (x as isize, y as isize + 1)] {
                        if nx < 0 || ny < 0 || nx >= w as isize || ny >= h as isize || f64::from(map.upper[ny as usize * w + nx as usize]) > r.z_mm {
                            edges += 1;
                        }
                    }
                }
            }
        }
        assert_eq!(r.free_cells, cells);
        assert_eq!(r.boundary_edges, edges);
        assert_eq!(r.rings.iter().map(|r| r.twice_area).sum::<i128>(), 2 * cells as i128);
        for component in &r.regions {
            let rings = &r.rings[component.rings.clone()];
            assert_eq!(rings.iter().filter(|r| r.twice_area > 0).count(), 1);
            assert_eq!(rings.iter().map(|r| r.twice_area).sum::<i128>(), 2 * component.cells as i128);
        }
    }

    #[test]
    fn rough_3d_regions_islands_holes_and_full_rectangle() {
        let c = AtomicBool::new(false);
        let m = at(&[".......", ".##.##.", ".##.##.", "......."]);
        let r = extract(&m, 0., LIMITS, &c).unwrap();
        verify(&m, &r);
        assert_eq!(r.regions.len(), 1);
        assert_eq!(r.rings.len(), 3);
        assert_eq!(r.rings.iter().filter(|r| r.twice_area < 0).count(), 2);
        assert_eq!(r.vertices.len(), 12);
        assert!(!r.regions[0].touches_at_vertex);
        let full = extract(&m, 5., LIMITS, &c).unwrap();
        verify(&m, &full);
        assert_eq!(full.vertices.len(), 4);
        assert_eq!(full.free_cells, 28);
        let nested = at(&[".......", ".#####.", ".#...#.", ".#...#.", ".#####.", "......."]);
        let r = extract(&nested, 0., LIMITS, &c).unwrap();
        verify(&nested, &r);
        assert_eq!(r.regions.len(), 2);
        assert_eq!(r.rings.len(), 3);
    }

    #[test]
    fn rough_3d_regions_diagonal_contacts_are_explicit() {
        let c = AtomicBool::new(false);
        let diagonal = at(&[".#", "#."]);
        let r = extract(&diagonal, 0., LIMITS, &c).unwrap();
        verify(&diagonal, &r);
        assert_eq!(r.regions.len(), 2);
        assert!(r.regions.iter().all(|r| r.touches_at_vertex));
        // Hueco en contacto diagonal con el exterior, componente unica.
        let pinched = at(&["#..", ".#.", "..."]);
        let r = extract(&pinched, 0., LIMITS, &c).unwrap();
        verify(&pinched, &r);
        assert_eq!(r.regions.len(), 1);
        assert!(r.regions[0].touches_at_vertex);
    }

    #[test]
    fn rough_3d_regions_all_binary_3x3_masks() {
        let c = AtomicBool::new(false);
        for bits in 0..512u16 {
            let m = map(3, 3, (0..9).map(|i| if bits & (1 << i) != 0 { EMPTY } else { 1.0 }).collect());
            let r = extract(&m, 0., LIMITS, &c).unwrap();
            verify(&m, &r);
            let again = extract(&m, 0., LIMITS, &c).unwrap();
            assert_eq!(r.vertices, again.vertices);
            assert_eq!(r.rings, again.rings);
            assert_eq!(r.regions, again.regions);
        }
    }

    #[test]
    fn rough_3d_regions_threshold_padding_and_levels() {
        let c = AtomicBool::new(false);
        let mut m = map(4, 2, vec![EMPTY, -1.0, 0.0, 2.0, EMPTY, 0.0, 1.0, 3.0]);
        m.padding = [1, 1, 0, 0];
        let levels = super::super::rough_3d_levels::generate(4., -2., 2., 3, &c).unwrap();
        let counts: Vec<_> = levels.into_iter().map(|z| {
            let r = extract(&m, z, LIMITS, &c).unwrap();
            verify(&m, &r);
            assert_eq!(r.corner_mm(Vertex { x: 0, y: 0 }), [-10.5, 20.]);
            assert_eq!(r.corner_mm(Vertex { x: 4, y: 2 }), [-8.5, 21.]);
            r.free_cells
        }).collect();
        assert_eq!(counts, [7, 5, 2]);
        let solid = at(&["#"]);
        assert!(extract(&solid, 0., LIMITS, &c).unwrap().regions.is_empty());
    }

    #[test]
    fn rough_3d_regions_from_compensated_stl() {
        use cam_libre_visor::cam_geometry::zgrid::GridSource;
        use super::super::rough_3d_compensation as compensation;
        use std::{fs, path::PathBuf};
        struct Temp(PathBuf);
        impl Drop for Temp {
            fn drop(&mut self) { let _ = fs::remove_file(&self.0); }
        }
        let temp = Temp(std::env::temp_dir().join(format!("lagucam-rough3d-regions-{}.stl", uuid::Uuid::new_v4())));
        let triangles = [
            [[0.0f32, 0.0, 0.0], [8.0, 0.0, 0.0], [0.0, 8.0, 0.0]],
            [[3.1, 3.1, 0.0], [3.1, 3.1, 5.0], [3.1, 3.2, 0.0]],
        ];
        let mut data = vec![0u8; 80];
        data.extend_from_slice(&(triangles.len() as u32).to_le_bytes());
        for tri in triangles {
            data.extend_from_slice(&[0; 12]);
            for p in tri { for v in p { data.extend_from_slice(&v.to_le_bytes()); } }
            data.extend_from_slice(&[0; 2]);
        }
        fs::write(&temp.0, data).unwrap();
        let c = AtomicBool::new(false);
        let grid = GridSource::open(&temp.0, 0.5, 1024 * 1024, None, &c).unwrap();
        let m = compensation::from_grid(grid.grid(), compensation::Spec {
            diameter_mm: 1.0, allowance_mm: 0.25, padding: [3; 4],
        }, compensation::Limits { bytes: 1024 * 1024, work: 1_000_000 }, &c).unwrap();
        let r = extract(&m, 1.0, LIMITS, &c).unwrap();
        verify(&m, &r);
        assert_eq!(r.regions.len(), 1);
        assert_eq!(r.rings.len(), 2);
        assert_eq!(winding(&r, 9, 9), 0);
        assert_eq!(winding(&r, 0, 0), 1);
        let all = extract(&m, 5.25, LIMITS, &c).unwrap();
        assert_eq!(all.free_cells, m.upper.len());
        assert_eq!(all.vertices.len(), 4);
        grid.check_source().unwrap();
    }

    #[test]
    fn rough_3d_regions_reject_invalid_budget_and_cancelled_inputs() {
        let c = AtomicBool::new(false);
        let m = at(&["..", ".."]);
        assert!(extract(&m, f64::NAN, LIMITS, &c).is_err());
        assert!(extract(&m, 0., Limits { bytes: 1, ..LIMITS }, &c).is_err());
        assert!(extract(&m, 0., Limits { max_boundary_edges: 7, ..LIMITS }, &c).is_err());
        assert!(extract(&map(2, 1, vec![0.]), 0., LIMITS, &c).is_err());
        assert!(extract(&map(1, 1, vec![f32::INFINITY]), 0., LIMITS, &c).is_err());
        c.store(true, Ordering::Relaxed);
        assert!(extract(&m, 0., LIMITS, &c).is_err());
    }

    #[test]
    #[ignore = "medicion manual release sin umbral dependiente del PC"]
    fn rough_3d_regions_benchmark_200mm() {
        let c = AtomicBool::new(false);
        for step in [0.5f64, 0.25, 0.1, 0.05] {
            let n = (200.0 / step).round() as usize;
            let source = (0..n*n).map(|i| {
                let x = (i % n) as f64 * step;
                let y = (i / n) as f64 * step;
                (20.0 + 8.0 * (x * 0.04).sin() * (y * 0.05).cos()) as f32
            }).collect();
            let mut m = map(n, n, source);
            m.step_mm = step;
            let levels = super::super::rough_3d_levels::generate(32., 8., 3., 8, &c).unwrap();
            let start = std::time::Instant::now();
            let mut regions = 0usize;
            let mut rings = 0usize;
            let mut vertices = 0usize;
            let mut max_bytes = 0usize;
            let mut previous = n*n;
            for z in levels.iter().copied() {
                let r = extract(&m, z, LIMITS, &c).unwrap();
                assert!(r.free_cells <= previous);
                previous = r.free_cells;
                regions += r.regions.len();
                rings += r.rings.len();
                vertices += r.vertices.len();
                max_bytes = max_bytes.max(r.accounted_bytes);
            }
            println!("[ROUGH_3D_REGIONS] step={step} cells={} levels={} regions={regions} rings={rings} vertices={vertices} peak_bytes={max_bytes} elapsed_s={:.6}", n*n, levels.len(), start.elapsed().as_secs_f64());
        }
    }
}
