//! Offsets discretos del dominio XY de centros de fresa (una capa).
//! Distancia euclidea exacta a centros de celdas libres de frontera; no es
//! offset analitico del poligono. Se trazan uniones de celdas sin interpolar.
//! No contiene entradas, enlaces, material, montaje ni permiso NC.
use super::{
    rough_3d_compensation::Envelope,
    rough_3d_regions::{Regions, Vertex},
};
use std::{
    mem::size_of,
    ops::Range,
    sync::atomic::{AtomicBool, Ordering},
};

const INF: i64 = i64::MAX;

#[derive(Clone, Copy, Debug)]
pub(crate) struct Limits {
    pub bytes: usize,
    pub max_bands: usize,
    pub max_edges: usize,
}

#[derive(Debug)]
pub(crate) struct Loop {
    pub band: usize,
    pub vertices: Range<usize>,
    pub twice_area: i128,
    pub touches_at_vertex: bool,
}

#[derive(Debug)]
pub(crate) struct Clearing {
    pub vertices: Vec<Vertex>,
    pub loops: Vec<Loop>,
    pub bands: usize,
    pub edges: usize,
    pub length_mm: f64,
    /// Suma conservadora de capacidades propias (no incluye entradas prestadas).
    pub accounted_bytes: usize,
}

fn check(cancel: &AtomicBool) -> Result<(), String> {
    if cancel.load(Ordering::Relaxed) {
        Err("Offsets 3D cancelados".into())
    } else {
        Ok(())
    }
}

fn periodic(i: usize, cancel: &AtomicBool) -> Result<(), String> {
    if i % 4096 == 0 { check(cancel)?; }
    Ok(())
}

struct Budget { used: usize, limit: usize }

impl Budget {
    fn reserve<T>(&mut self, v: &mut Vec<T>, needed: usize) -> Result<(), String> {
        let old = v.capacity();
        if needed <= old { return Ok(()); }
        let item = size_of::<T>();
        let remaining = (self.limit - self.used) / item;
        if needed - old > remaining { return Err("Presupuesto de memoria de offsets 3D excedido".into()); }
        let target = needed.max(old.saturating_mul(2).max(16).min(old.saturating_add(remaining)));
        v.try_reserve_exact(target - v.len()).map_err(|_| "Memoria insuficiente para offsets 3D")?;
        self.used = (v.capacity() - old).checked_mul(item).and_then(|b| self.used.checked_add(b))
            .ok_or("Memoria de offsets 3D fuera de rango")?;
        if self.used > self.limit { return Err("Capacidad real de offsets 3D excede el presupuesto".into()); }
        Ok(())
    }
    fn push<T>(&mut self, v: &mut Vec<T>, item: T) -> Result<(), String> {
        let needed = v.len().checked_add(1).ok_or("Dimension de offsets 3D fuera de rango")?;
        self.reserve(v, needed)?;
        v.push(item);
        Ok(())
    }
}

fn square(x: i64) -> i64 { x * x }

fn is_free(map: &Envelope, z: f64, i: usize) -> bool {
    f64::from(map.upper[i]) <= z
}

fn seed(map: &Envelope, z: f64, x: usize, y: usize) -> bool {
    let [w, h] = map.dimensions;
    let i = y * w + x;
    is_free(map, z, i) && (x == 0 || y == 0 || x + 1 == w || y + 1 == h
        || !is_free(map, z, i - 1) || !is_free(map, z, i + 1)
        || !is_free(map, z, i - w) || !is_free(map, z, i + w))
}

// Primer entero x en el que la parabola q no supera a p. Aritmetica
// entera exacta, incluidos empates; dimensiones acotadas por el llamante.
fn intersection(p: usize, q: usize, fp: i64, fq: i64) -> i64 {
    let (p, q) = (p as i64, q as i64);
    let a = fq + square(q) - fp - square(p);
    let b = 2 * (q - p);
    a.div_euclid(b) + (a.rem_euclid(b) != 0) as i64
}

// Transformada separable de distancia al conjunto de semillas. La primera
// pasada obtiene distancias horizontales; la segunda usa la envolvente
// inferior de parabolas por columna. O(w*h), sin busqueda radial por celda.
fn distance(map: &Envelope, z: f64, budget: &mut Budget, cancel: &AtomicBool) -> Result<Vec<i64>, String> {
    let [w, h] = map.dimensions;
    let n = w * h;
    let mut field = Vec::new();
    budget.reserve(&mut field, n)?;
    field.resize(n, INF);
    for y in 0..h {
        periodic(y, cancel)?;
        let mut last = None;
        for x in 0..w {
            periodic(x, cancel)?;
            if seed(map, z, x, y) { last = Some(x); }
            if let Some(p) = last { field[y*w+x] = square((x-p) as i64); }
        }
        last = None;
        for x in (0..w).rev() {
            periodic(x, cancel)?;
            if field[y*w+x] == 0 { last = Some(x); }
            if let Some(p) = last { field[y*w+x] = field[y*w+x].min(square((p-x) as i64)); }
        }
    }
    let mut column = Vec::new();
    let mut sites: Vec<usize> = Vec::new();
    let mut starts: Vec<i64> = Vec::new();
    budget.reserve(&mut column, h)?;
    budget.reserve(&mut sites, h)?;
    budget.reserve(&mut starts, h)?;
    column.resize(h, INF);
    for x in 0..w {
        periodic(x, cancel)?;
        sites.clear();
        starts.clear();
        for q in 0..h {
            periodic(q, cancel)?;
            let fq = field[q*w+x];
            column[q] = fq;
            if fq == INF { continue; }
            let mut first = i64::MIN;
            while let Some(&p) = sites.last() {
                first = intersection(p, q, column[p], fq);
                if first > *starts.last().unwrap() { break; }
                sites.pop();
                starts.pop();
                first = i64::MIN;
            }
            sites.push(q);
            starts.push(first);
        }
        if sites.is_empty() { continue; }
        let mut k = 0;
        for y in 0..h {
            periodic(y, cancel)?;
            while k + 1 < sites.len() && starts[k+1] <= y as i64 { k += 1; }
            let p = sites[k];
            field[y*w+x] = column[p] + square(y as i64 - p as i64);
        }
    }
    Ok(field)
}

// E,N,W,S. La celda retenida siempre queda a la izquierda. Bit alto: visitada.
#[derive(Clone, Copy, Debug)]
struct Edge { band: u32, x: u32, y: u32, dir: u8 }

impl Edge {
    fn key(&self) -> (u32, u32, u32, u8) { (self.band, self.y, self.x, self.dir & 3) }
    fn end(&self) -> Vertex {
        let (x, y) = (self.x, self.y);
        match self.dir & 3 {
            0 => Vertex { x: x+1, y },
            1 => Vertex { x, y: y+1 },
            2 => Vertex { x: x-1, y },
            _ => Vertex { x, y: y-1 },
        }
    }
}

fn edge_for(x: u32, y: u32, dir: u8, band: u32) -> Edge {
    let (x,y) = match dir { 0 => (x,y), 1 => (x+1,y), 2 => (x+1,y+1), _ => (x,y+1) };
    Edge { band, x, y, dir }
}

fn next_edge(edges: &[Edge], edge: Edge, end: Vertex) -> Result<(usize, bool), String> {
    let dir = edge.dir & 3;
    let mut next = None;
    let mut choices = 0;
    for d in [(dir+1)%4, dir, (dir+3)%4] {
        let key = (edge.band, end.y, end.x, d);
        if let Ok(i) = edges.binary_search_by_key(&key, Edge::key) {
            choices += 1;
            if next.is_none() { next = Some(i); }
        }
    }
    next.map(|i| (i, choices > 1)).ok_or_else(|| "Offset 3D abierto".into())
}

fn trace(edges: &mut [Edge], start: usize, out: &mut Clearing, budget: &mut Budget, cancel: &AtomicBool) -> Result<(), String> {
    let first = out.vertices.len();
    let mut current = start;
    let mut touching = false;
    let mut walked = 0usize;
    loop {
        periodic(walked, cancel)?;
        let e = edges[current];
        if e.dir & 4 != 0 { return Err("Offset 3D repite una arista".into()); }
        edges[current].dir |= 4;
        walked += 1;
        let end = e.end();
        let (next, saddle) = next_edge(edges, e, end)?;
        touching |= saddle;
        if e.dir != (edges[next].dir & 3) { budget.push(&mut out.vertices, end)?; }
        if next == start { break; }
        current = next;
    }
    let last = out.vertices.len();
    let vs = &out.vertices[first..last];
    if vs.len() < 4 { return Err("Offset 3D degenerado".into()); }
    let mut area = 0i128;
    let mut length = 0usize;
    for (i,a) in vs.iter().enumerate() {
        periodic(i, cancel)?;
        let b = vs[(i+1)%vs.len()];
        if (a.x == b.x) == (a.y == b.y) { return Err("Segmento de offset 3D invalido".into()); }
        area += i128::from(a.x)*i128::from(b.y) - i128::from(a.y)*i128::from(b.x);
        length = length.checked_add(a.x.abs_diff(b.x) as usize + a.y.abs_diff(b.y) as usize).ok_or("Longitud discreta de offsets 3D fuera de rango")?;
    }
    if area == 0 || length != walked { return Err("Offset 3D inconsistente".into()); }
    budget.push(&mut out.loops, Loop { band: edges[start].band as usize, vertices: first..last, twice_area: area, touches_at_vertex: touching })?;
    Ok(())
}

/// El primer contorno es la frontera original (sin compensar dos veces).
/// Los siguientes son fronteras de conjuntos anidados de distancia creciente.
/// Paso nominal: al menos dos celdas; no se cambia silenciosamente. Todavia
/// no garantiza cobertura del barrido ni separacion euclidea maxima entre
/// segmentos. Los anillos son candidatos XY, no movimientos ejecutables.
pub(crate) fn plan(map: &Envelope, base: &Regions, pitch_mm: f64, limits: Limits, cancel: &AtomicBool) -> Result<Clearing, String> {
    check(cancel)?;
    let [w,h] = map.dimensions;
    let n = w.checked_mul(h).ok_or("Dimension de offsets 3D fuera de rango")?;
    if w == 0 || h == 0 || w > 1_000_000_000 || h > 1_000_000_000 || n > u32::MAX as usize
        || n != map.upper.len() || base.dimensions != map.dimensions || base.source_origin != map.source_origin
        || base.padding != map.padding || base.step_mm != map.step_mm || !base.z_mm.is_finite()
        || !map.step_mm.is_finite() || map.step_mm <= 0.0 || !pitch_mm.is_finite()
        || !(pitch_mm / map.step_mm).is_finite() || pitch_mm / map.step_mm < 2.0 || limits.max_bands == 0 || limits.max_bands > u32::MAX as usize
        || limits.max_edges == 0 {
        return Err("Entradas de offsets 3D invalidas (paso lateral minimo: dos celdas)".into());
    }
    let z = base.z_mm;
    let mut free = 0usize;
    for (i,&v) in map.upper.iter().enumerate() {
        periodic(i,cancel)?;
        if v != f32::NEG_INFINITY && !v.is_finite() { return Err("Altura invalida en offsets 3D".into()); }
        free += (f64::from(v) <= z) as usize;
    }
    if free != base.free_cells { return Err("Mapa y regiones 3D incompatibles".into()); }
    let mut out = Clearing { vertices: Vec::new(), loops: Vec::new(), bands: 0, edges: 0, length_mm: 0.0, accounted_bytes: 0 };
    if free == 0 { return Ok(out); }
    let mut budget = Budget { used: 0, limit: limits.bytes };
    let mut field = distance(map, z, &mut budget, cancel)?;
    let mut counts: Vec<usize> = Vec::new();
    let pitch_cells = pitch_mm / map.step_mm;
    for (i,d) in field.iter_mut().enumerate() {
        periodic(i,cancel)?;
        if !is_free(map,z,i) { *d = -1; continue; }
        if *d == INF { return Err("Distancia de offset 3D ausente".into()); }
        let band = ((*d as f64).sqrt() / pitch_cells).floor();
        if band >= limits.max_bands as f64 { return Err("Presupuesto de bandas de offsets 3D excedido".into()); }
        let band = band as usize;
        if counts.len() <= band {
            budget.reserve(&mut counts, band+1)?;
            counts.resize(band+1,0);
        }
        counts[band] += 1;
        *d = band as i64;
    }
    for k in (1..counts.len()).rev() { let count = counts[k]; counts[k-1] += count; }
    out.bands = counts.len();
    // Emitir una sola vez las fronteras de todos los umbrales. Los vecinos
    // libres difieren como maximo una banda (pitch >= 2 celdas).
    let mut edges = Vec::new();
    let mut base_edges = 0usize;
    for y in 0..h {
        periodic(y,cancel)?;
        for x in 0..w {
            periodic(x,cancel)?;
            let i = y*w+x;
            let band = field[i];
            if band < 0 { continue; }
            let neighbors = [if y>0 { field[i-w] } else {-1}, if x+1<w {field[i+1]} else {-1}, if y+1<h {field[i+w]} else {-1}, if x>0 {field[i-1]} else {-1}];
            for (dir,other) in neighbors.into_iter().enumerate() {
                if band-other > 1 { return Err("Salto de bandas de offsets 3D inconsistente".into()); }
                if band > other {
                    if edges.len() >= limits.max_edges { return Err("Presupuesto de aristas de offsets 3D excedido".into()); }
                    base_edges += (band == 0) as usize;
                    budget.push(&mut edges, edge_for(x as u32,y as u32,dir as u8,band as u32))?;
                }
            }
        }
    }
    if base_edges != base.boundary_edges { return Err("Frontera inicial de offsets 3D incompatible".into()); }
    out.edges = edges.len();
    check(cancel)?;
    edges.sort_unstable_by_key(Edge::key);
    check(cancel)?;
    // No mezclar anillos ni unir contactos diagonales. Orden determinista.
    for i in 0..edges.len() {
        periodic(i,cancel)?;
        if edges[i].dir & 4 == 0 { trace(&mut edges,i,&mut out,&mut budget,cancel)?; }
    }
    let mut areas: Vec<i128> = Vec::new();
    budget.reserve(&mut areas,counts.len())?;
    areas.resize(counts.len(),0);
    for (i,path) in out.loops.iter().enumerate() {
        periodic(i,cancel)?;
        areas[path.band] += path.twice_area;
    }
    for (a,c) in areas.into_iter().zip(counts) {
        if a != 2*c as i128 { return Err("Area de banda de offsets 3D inconsistente".into()); }
    }
    out.length_mm = out.edges as f64 * map.step_mm;
    if !out.length_mm.is_finite() { return Err("Longitud de offsets 3D fuera de rango".into()); }
    out.accounted_bytes = budget.used;
    check(cancel)?;
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use super::super::rough_3d_regions as regions;

    const LIMITS: Limits = Limits { bytes: 512 * 1024 * 1024, max_bands: 4096, max_edges: 12_000_000 };
    const REGION_LIMITS: regions::Limits = regions::Limits { bytes: 256 * 1024 * 1024, max_boundary_edges: 64_000_000 };

    fn map(w: usize, h: usize, upper: Vec<f32>) -> Envelope {
        Envelope { source_origin: [-10., 20.], step_mm: 1., padding: [0; 4], dimensions: [w,h], upper, accounted_bytes: 0, work_bound: 0 }
    }

    // Referencia exhaustiva, independiente de la envolvente de parabolas.
    fn reference(m: &Envelope, z: f64) -> Vec<i64> {
        let [w,h] = m.dimensions;
        let mut seeds = Vec::new();
        for y in 0..h {
            for x in 0..w {
                if f64::from(m.upper[y*w+x]) > z { continue; }
                if [(-1,0),(1,0),(0,-1),(0,1)].into_iter().any(|(dx,dy)| {
                    let (u,v) = (x as i64+dx,y as i64+dy);
                    u<0 || v<0 || u>=w as i64 || v>=h as i64 || f64::from(m.upper[v as usize*w+u as usize]) > z
                }) { seeds.push((x as i64,y as i64)); }
            }
        }
        (0..w*h).map(|i| {
            let (x,y) = ((i%w) as i64,(i/w) as i64);
            seeds.iter().map(|&(u,v)| (x-u)*(x-u)+(y-v)*(y-v)).min().unwrap_or(INF)
        }).collect()
    }

    fn verify(m: &Envelope, z: f64, pitch: f64, o: &Clearing) {
        let [w,h] = m.dimensions;
        let d = reference(m,z);
        let mut band = vec![-1i64;w*h];
        for i in 0..w*h {
            if f64::from(m.upper[i]) <= z { band[i] = ((d[i] as f64).sqrt()*m.step_mm/pitch).floor() as i64; }
        }
        let max_band = band.iter().copied().max().unwrap();
        assert_eq!(o.bands, (max_band+1) as usize);
        let mut edges = std::collections::BTreeSet::new();
        for path in &o.loops {
            let k = path.band as i64;
            let vs = &o.vertices[path.vertices.clone()];
            for (i,a) in vs.iter().enumerate() {
                let b = vs[(i+1)%vs.len()];
                assert!((a.x == b.x) != (a.y == b.y));
                let (dx,dy) = ((i64::from(b.x)-i64::from(a.x)).signum(),(i64::from(b.y)-i64::from(a.y)).signum());
                let (mut x,mut y) = (i64::from(a.x),i64::from(a.y));
                while (x,y) != (i64::from(b.x),i64::from(b.y)) {
                    let (lx,ly,rx,ry) = match (dx,dy) {
                        (1,0) => (x,y,x,y-1), (0,1) => (x-1,y,x,y),
                        (-1,0) => (x-1,y-1,x-1,y), (0,-1) => (x,y-1,x-1,y-1), _ => unreachable!(),
                    };
                    let get = |u:i64,v:i64| if u<0 || v<0 || u>=w as i64 || v>=h as i64 {-1} else {band[v as usize*w+u as usize]};
                    assert!(get(lx,ly)>=k && get(rx,ry)<k);
                    assert!(edges.insert((k,x,y,dx,dy)));
                    x+=dx; y+=dy;
                }
            }
        }
        assert_eq!(edges.len(),o.edges);
        for k in 0..o.bands {
            let mut expected = 0;
            for y in 0..h {
                for x in 0..w {
                    let i = y*w+x;
                    if band[i] < k as i64 { continue; }
                    expected += (y==0 || band[i-w]<k as i64) as usize;
                    expected += (x+1==w || band[i+1]<k as i64) as usize;
                    expected += (y+1==h || band[i+w]<k as i64) as usize;
                    expected += (x==0 || band[i-1]<k as i64) as usize;
                }
            }
            assert_eq!(edges.iter().filter(|e| e.0==k as i64).count(),expected);
        }
        assert_eq!(o.length_mm,o.edges as f64*m.step_mm);
    }

    #[test]
    fn rough_3d_clearing_distance_and_boundaries_exhaustive_3x3() {
        let c = AtomicBool::new(false);
        for bits in 0..512u16 {
            let m = map(3,3,(0..9).map(|i| if bits & (1<<i)!=0 {0.} else {5.}).collect());
            let d = distance(&m,0.,&mut Budget {used:0,limit:LIMITS.bytes},&c).unwrap();
            assert_eq!(d,reference(&m,0.));
            let r = regions::extract(&m,0.,REGION_LIMITS,&c).unwrap();
            let o = plan(&m,&r,2.,LIMITS,&c).unwrap();
            verify(&m,0.,2.,&o);
        }
    }

    #[test]
    fn rough_3d_clearing_asymmetric_distance_reference() {
        let c = AtomicBool::new(false);
        let mut state = 342u64;
        for trial in 0..80 {
            let (w,h) = (7 + trial % 13, 5 + trial % 9);
            let upper = (0..w*h).map(|_| {
                state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
                if (state >> 32) % 100 < (trial + 1) as u64 {5.} else {0.}
            }).collect();
            let m = map(w,h,upper);
            let d = distance(&m,0.,&mut Budget {used:0,limit:LIMITS.bytes},&c).unwrap();
            assert_eq!(d,reference(&m,0.));
            let r = regions::extract(&m,0.,REGION_LIMITS,&c).unwrap();
            let o = plan(&m,&r,2.4,LIMITS,&c).unwrap();
            verify(&m,0.,2.4,&o);
        }
    }

    #[test]
    fn rough_3d_clearing_islands_multiple_bands_and_sampled_coverage() {
        let c = AtomicBool::new(false);
        let (w,h) = (37,29);
        let m = map(w,h,(0..w*h).map(|i| {
            let (x,y) = (i%w,i/w);
            if (12..19).contains(&x) && (9..18).contains(&y) {5.} else {0.}
        }).collect());
        let r = regions::extract(&m,0.,REGION_LIMITS,&c).unwrap();
        let o = plan(&m,&r,3.,LIMITS,&c).unwrap();
        verify(&m,0.,3.,&o);
        assert!(o.bands>=3);
        assert!(o.loops.iter().any(|p| p.band==0 && p.twice_area<0));
        let mut worst = 0.0f64;
        // Muestreo de centros: diagnostico independiente de distancia a los
        // segmentos reales. No es una certificacion de volumen retirado.
        for y in 0..h {
            for x in 0..w {
                if m.upper[y*w+x]>0. {continue;}
                let (px,py) = (x as f64+0.5,y as f64+0.5);
                let mut best = f64::INFINITY;
                for p in &o.loops {
                    let vs = &o.vertices[p.vertices.clone()];
                    for (i,a) in vs.iter().enumerate() {
                        let b = vs[(i+1)%vs.len()];
                        let dx = px-px.clamp(a.x.min(b.x) as f64,a.x.max(b.x) as f64);
                        let dy = py-py.clamp(a.y.min(b.y) as f64,a.y.max(b.y) as f64);
                        best=best.min(dx.hypot(dy));
                    }
                }
                worst=worst.max(best);
            }
        }
        assert!(worst<=3.0,"distancia maxima muestreada: {worst}");
    }

    #[test]
    fn rough_3d_clearing_diagonal_and_limits() {
        let c = AtomicBool::new(false);
        let m = map(2,2,vec![0.,5.,5.,0.]);
        let r = regions::extract(&m,0.,REGION_LIMITS,&c).unwrap();
        let o = plan(&m,&r,2.,LIMITS,&c).unwrap();
        verify(&m,0.,2.,&o);
        assert_eq!(o.loops.len(),2);
        assert!(o.loops.iter().all(|p|p.touches_at_vertex));
        assert_eq!(r.corner_mm(o.vertices[0])[0], -9.);
        assert!(plan(&m,&r,1.,LIMITS,&c).is_err());
        assert!(plan(&m,&r,2.,Limits {bytes:1,..LIMITS},&c).is_err());
        assert!(plan(&m,&r,2.,Limits {max_edges:7,..LIMITS},&c).is_err());
        let full = map(9,9,vec![0.;81]);
        let b = regions::extract(&full,0.,REGION_LIMITS,&c).unwrap();
        assert!(plan(&full,&b,2.,Limits {max_bands:1,..LIMITS},&c).is_err());
        c.store(true,Ordering::Relaxed);
        assert!(plan(&m,&r,2.,LIMITS,&c).is_err());
    }

    #[test]
    #[ignore = "medicion manual release sin umbral dependiente del PC"]
    fn rough_3d_clearing_benchmark_200mm() {
        let c = AtomicBool::new(false);
        for step in [0.5f64,0.25,0.1,0.05] {
            let n = (200./step).round() as usize;
            let mut m = map(n,n,(0..n*n).map(|i| {
                let x=(i%n) as f64*step;
                let y=(i/n) as f64*step;
                (20.+8.*(x*0.04).sin()*(y*0.05).cos()) as f32
            }).collect());
            m.step_mm=step;
            let levels = super::super::rough_3d_levels::generate(32.,8.,3.,8,&c).unwrap();
            let (mut bands,mut loops,mut vertices,mut contacts,mut edges,mut bytes)=(0,0,0,0,0,0);
            let (mut time,mut length)=(0.,0.);
            for z in levels.iter().copied() {
                let r = regions::extract(&m,z,REGION_LIMITS,&c).unwrap();
                let start=std::time::Instant::now();
                let o=plan(&m,&r,2.4,LIMITS,&c).unwrap();
                time+=start.elapsed().as_secs_f64();
                bands+=o.bands; loops+=o.loops.len(); vertices+=o.vertices.len(); edges+=o.edges;
                contacts+=o.loops.iter().filter(|p|p.touches_at_vertex).count();
                bytes=bytes.max(o.accounted_bytes); length+=o.length_mm;
            }
            println!("[ROUGH_3D_CLEARING] step={step} cells={} levels={} bands={bands} loops={loops} vertices={vertices} diagonal_loops={contacts} edges={edges} length_mm={length:.3} accounted_bytes={bytes} elapsed_s={time:.6}",n*n,levels.len());
        }
    }
}
