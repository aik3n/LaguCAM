//! Frentes de material residual en una capa. Todas las magnitudes están en mm.
use super::adaptive_params::{AdaptiveCalculationInputs, AdaptiveEntry, AdaptiveSense};
use cam_libre_visor::{
    cam_inputs::{AreaXY, Bounds},
    toolpath_links::{PlannedMove, PlannedMoveKind as K, PlannedToolpath},
};
use std::{
    f64::consts::TAU,
    sync::atomic::{AtomicBool, Ordering},
};
type P = [f64; 2];
type R<T> = Result<T, String>;
fn dist(a: P, b: P) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}
fn mix(a: P, b: P, t: f64) -> P {
    [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]
}
fn xyz(a: P, z: f64) -> [f64; 3] {
    [a[0], a[1], z]
}
fn xy(a: [f64; 3]) -> P {
    [a[0], a[1]]
}
fn gap(p: P, b: Bounds) -> f64 {
    dist(
        p,
        [
            p[0].clamp(b.min[0], b.max[0]),
            p[1].clamp(b.min[1], b.max[1]),
        ],
    )
}
#[derive(Debug, Default)]
pub(crate) struct Stats {
    pub levels: usize,
    pub fronts: usize,
    pub cleanup: usize,
    pub entries: usize,
    pub peak: f64,
    pub rest: f64,
}
struct Field<'a> {
    original: Bounds,
    seeds: Vec<P>,
    w: usize,
    n: usize,
    base: P,
    h: f64,
    r: f64,
    free: Vec<bool>,
    stock: Vec<f64>,
    z: f64,
    top: f64,
    cfg: AdaptiveCalculationInputs,
    path: PlannedToolpath,
    stats: Stats,
    limit: usize,
    cancel: &'a AtomicBool,
}
fn check(c: &AtomicBool) -> R<()> {
    if c.load(Ordering::Relaxed) {
        Err("Desbaste adaptativo cancelado".into())
    } else {
        Ok(())
    }
}
// Transformada de distancia con vecinos axiales y diagonales.
fn distance(w: usize, mut a: Vec<f64>) -> Vec<f64> {
    let n = a.len();
    for rev in [false, true] {
        for k in w + 1..n - w - 1 {
            let i = if rev { n - 1 - k } else { k };
            if i % w == 0 || i % w == w - 1 {
                continue;
            }
            let j = if rev { i + w } else { i - w };
            a[i] = a[i]
                .min(a[if rev { i + 1 } else { i - 1 }] + 1.)
                .min(a[j] + 1.)
                .min(a[j - 1].min(a[j + 1]) + std::f64::consts::SQRT_2);
        }
    }
    a
}
impl Field<'_> {
    fn pt(&self, i: usize) -> P {
        [
            self.base[0] + (i % self.w) as f64 * self.h,
            self.base[1] + (i / self.w) as f64 * self.h,
        ]
    }
    fn idx(&self, p: P) -> Option<usize> {
        let x = ((p[0] - self.base[0]) / self.h).round();
        let y = ((p[1] - self.base[1]) / self.h).round();
        (x >= 0. && y >= 0. && x < self.w as f64 && y < (self.n / self.w) as f64)
            .then(|| y as usize * self.w + x as usize)
    }
    fn valid(&self, p: P) -> bool {
        self.idx(p).is_some_and(|i| self.free[i])
    }
    fn line(&self, a: P, b: P) -> bool {
        let n = (dist(a, b) * 2. / self.h).ceil().max(1.);
        n <= self.n as f64 && (0..=n as usize).all(|k| self.valid(mix(a, b, k as f64 / n)))
    }
    fn disk(&self, p: P, mut visit: impl FnMut(usize)) {
        let i = self.idx(p).unwrap();
        let m = (self.r / self.h).ceil() as usize + 1;
        for y in (i / self.w).saturating_sub(m)..=(i / self.w + m).min(self.n / self.w - 1) {
            for x in (i % self.w).saturating_sub(m)..=(i % self.w + m).min(self.w - 1) {
                let j = y * self.w + x;
                let q = self.pt(j);
                if self.stock[j] > self.z
                    && (q[0] - p[0]).powi(2) + (q[1] - p[1]).powi(2) <= self.r * self.r
                {
                    visit(j)
                }
            }
        }
    }
    fn contact(&self, p: P) -> bool {
        let i = self.idx(p).unwrap();
        let m = (self.r / self.h).ceil() as usize + 1;
        for y in (i / self.w).saturating_sub(m)..=(i / self.w + m).min(self.n / self.w - 1) {
            for x in (i % self.w).saturating_sub(m)..=(i % self.w + m).min(self.w - 1) {
                let j = y * self.w + x;
                if self.stock[j] > self.z {
                    let q = self.pt(j);
                    if (q[0] - p[0]).powi(2) + (q[1] - p[1]).powi(2) <= self.r * self.r {
                        return true;
                    }
                }
            }
        }
        false
    }
    fn sweep(&mut self, a: P, b: P) -> usize {
        let n = (dist(a, b) * 2. / self.h).ceil().max(1.) as usize;
        let mut total = 0;
        let mut ids = Vec::new();
        for k in 1..=n {
            let p = mix(a, b, k as f64 / n as f64);
            self.disk(p, |j| ids.push(j));
            total += ids.len();
            for j in ids.drain(..) {
                self.stock[j] = self.z
            }
        }
        total
    }
    fn pos(&self) -> Option<P> {
        self.path.moves.last().map(|m| xy(m.to))
    }
    fn go(&mut self, p: P, z: f64, kind: K, feed: f64, stop: bool) -> R<()> {
        check(self.cancel)?;
        let from = self
            .path
            .moves
            .last()
            .map_or(xyz(p, self.path.clearance_z), |m| m.to);
        let to = xyz(p, z);
        if from == to {
            return Ok(());
        }
        if self.path.moves.len() >= self.limit {
            return Err("Presupuesto de movimientos adaptativos agotado".into());
        }
        self.path.moves.push(PlannedMove {
            from,
            to,
            kind,
            pass_index: self.stats.levels - 1,
            feed_mm_min: Some(feed),
            stop_after: stop,
        });
        Ok(())
    }
    fn lift(&mut self) -> R<()> {
        if let Some(p) = self.pos() {
            self.go(
                p,
                self.path.clearance_z,
                K::Retract,
                self.cfg.nominal_feed_mm_min,
                true,
            )?
        }
        Ok(())
    }
    fn approach(&mut self, p: P, z: f64) -> R<()> {
        self.lift()?;
        let f = self.cfg.nominal_feed_mm_min;
        self.go(p, self.path.clearance_z, K::ControlledTraverse, f, true)?;
        self.go(p, z, K::Approach, f, true)
    }
    // El descenso alternativo sólo se prueba en componentes sin disco libre.
    fn enter(&mut self, p: P) -> R<bool> {
        let param = self.cfg.parameters;
        let f = self.cfg.nominal_feed_mm_min * param.entry_percent / 100.;
        let dz = self.top - self.z;
        let mut pts = vec![];
        match param.entry {
            AdaptiveEntry::None => return Ok(false),
            AdaptiveEntry::Vertical => pts.push(p),
            AdaptiveEntry::Ramp {
                length_mm: l,
                max_drop_per_pass_mm: drop,
            } => {
                let n = (dz / drop).ceil();
                if n < 1. || n > self.limit as f64 {
                    return Err("Demasiadas pasadas de rampa".into());
                }
                let mut pair = None;
                for k in 0..180 {
                    check(self.cancel)?;
                    let t = TAU * k as f64 / 360.;
                    let a = [p[0] - l * 0.5 * t.cos(), p[1] - l * 0.5 * t.sin()];
                    let b = mix(a, p, 2.);
                    if self.valid(a) && self.valid(b) && self.line(a, b) {
                        pair = Some([a, b]);
                        break;
                    }
                }
                let Some(pair) = pair else { return Ok(false) };
                for i in 0..=n as usize {
                    check(self.cancel)?;
                    pts.push(pair[i % 2]);
                }
            }
            AdaptiveEntry::Helix {
                radius_mm: r,
                max_drop_per_turn_mm: drop,
            } => {
                let steps = (TAU * r / self.h).ceil().max(32.);
                let n = steps * (dz / drop).ceil();
                if n < 1. || n > self.limit as f64 {
                    return Err("Demasiados segmentos de hélice".into());
                }
                for i in 0..=n as usize {
                    check(self.cancel)?;
                    let t = TAU * (i % steps as usize) as f64 / steps;
                    let q = [p[0] + r * t.cos(), p[1] + r * t.sin()];
                    if !self.valid(q) || pts.last().is_some_and(|&a| !self.line(a, q)) {
                        return Ok(false);
                    }
                    pts.push(q)
                }
            }
        }
        self.approach(pts[0], self.top)?;
        let last = pts.len() - 1;
        if last == 0 {
            self.go(p, self.z, K::Approach, f, true)?
        } else {
            for i in 1..=last {
                let z = if i == last {
                    self.z
                } else {
                    self.top - dz * i as f64 / last as f64
                };
                self.go(
                    pts[i],
                    z,
                    K::Approach,
                    f,
                    i == last || matches!(param.entry, AdaptiveEntry::Ramp { .. }),
                )?
            }
        }
        // Sólo la huella final está a profundidad de capa.
        self.sweep(pts[last], pts[last]);
        self.seeds.push(pts[last]);
        self.stats.entries += 1;
        Ok(true)
    }
    fn components(&mut self, box_stock: Bounds) -> R<()> {
        let room = distance(
            self.w,
            self.free
                .iter()
                .map(|&v| if v { f64::INFINITY } else { 0. })
                .collect(),
        );
        let mut seen = vec![false; self.n];
        for i in 0..self.n {
            if !self.free[i] || seen[i] {
                continue;
            }
            let mut cells = vec![i];
            seen[i] = true;
            let mut k = 0;
            let mut lateral = false;
            while k < cells.len() {
                if k % 2048 == 0 {
                    check(self.cancel)?
                }
                let j = cells[k];
                k += 1;
                lateral |= gap(self.pt(j), box_stock) >= self.r;
                for l in [j - 1, j + 1, j - self.w, j + self.w] {
                    if self.free[l] && !seen[l] {
                        seen[l] = true;
                        cells.push(l)
                    }
                }
            }
            if lateral {
                continue;
            }
            cells.sort_unstable_by(|&a, &b| room[b].total_cmp(&room[a]).then(a.cmp(&b)));
            if cells.iter().any(|&j| !self.contact(self.pt(j))) {
                continue;
            }
            let mut ok = false;
            for j in cells {
                check(self.cancel)?;
                if self.enter(self.pt(j))? {
                    ok = true;
                    break;
                }
            }
            if !ok {
                return Err(format!(
                    "Zona cerrada en Z={:.3}. No cabe la entrada superior seleccionada o está desactivada.",
                    self.z
                ));
            }
        }
        Ok(())
    }

    // Aristas dirigidas con la región ya accesible a la izquierda.
    fn loops(&self, mask: &[bool]) -> R<Vec<Vec<P>>> {
        let w = self.w;
        let mut edges = vec![0u8; self.n];
        let mut out = vec![];
        for i in w..self.n - w {
            if !mask[i] {
                continue;
            }
            for (d, j) in [i - w, i + 1, i + w, i - 1].into_iter().enumerate() {
                if !mask[j] {
                    edges[[i, i + 1, i + w + 1, i + w][d]] |= 1 << d
                }
            }
        }
        for start in 0..self.n {
            while edges[start] != 0 {
                check(self.cancel)?;
                let mut i = start;
                let mut d = edges[i].trailing_zeros() as usize;
                let mut ring = vec![];
                loop {
                    edges[i] &= !(1 << d);
                    ring.push(self.pt([i, i - 1, i - w - 1, i - w][d]));
                    i = [i + 1, i + w, i - 1, i - w][d];
                    if i == start {
                        break;
                    }
                    d = [(d + 1) % 4, d, (d + 3) % 4]
                        .into_iter()
                        .find(|&k| edges[i] & (1 << k) != 0)
                        .ok_or("Frente abierto")?;
                }
                if ring.len() >= 4 {
                    out.push(ring)
                }
            }
        }
        Ok(out)
    }
    fn cut(&mut self, q: P, stop: bool) -> R<usize> {
        let a = self.pos().unwrap();
        let len = dist(a, q);
        if len < 1e-8 {
            return Ok(0);
        }
        let removed = self.sweep(a, q);
        let load = removed as f64 * self.h * self.h / (len * 2. * self.r);
        self.stats.peak = self.stats.peak.max(100. * load.min(1.));
        let f = self.cfg.nominal_feed_mm_min
            * (self.cfg.parameters.max_step_percent / (100. * load)).clamp(0.1, 1.);
        self.go(q, self.z, K::Cutting, f, stop)?;
        Ok(removed)
    }

    // Enlace cúbico tangente comprobado antes de modificar el campo de material.
    fn blend(&mut self, a: P, b: P, next: P) -> R<bool> {
        let m = self.path.moves.last().unwrap();
        let prev = xy(m.from);
        let l = dist(a, b);
        let r = self.cfg.parameters.min_radius_mm;
        if m.kind != K::Cutting
            || l < self.h
            || dist(prev, a) < 1e-8
            || dist(next, b) < 1e-8
            || l > 2. * self.r
        {
            return Ok(false);
        }
        for t in [0.6 * l, r, 1.5 * r, 2. * r] {
            if t > 2. * self.r {
                continue;
            }
            let u = mix(a, prev, -t / dist(prev, a));
            let v = mix(b, next, -t / dist(next, b));
            let n = ((2. * t + dist(u, v)) / self.h).ceil().max(6.) as usize;
            let mut pts = vec![prev, a];
            for k in 1..n {
                let x = k as f64 / n as f64;
                let c = mix(u, v, x);
                pts.push(mix(mix(mix(a, u, x), c, x), mix(c, mix(v, b, x), x), x))
            }
            pts.extend([b, next]);
            if pts.windows(3).any(|w| {
                let [a, b, c] = [w[0], w[1], w[2]];
                let cross = ((b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])).abs();
                dist(a, c) < dist(a, b).max(dist(b, c))
                    || dist(a, b) * dist(b, c) * dist(a, c) < 2. * r * cross
            }) {
                continue;
            }
            if pts[1..=n + 1].windows(2).any(|p| !self.line(p[0], p[1])) {
                continue;
            }
            if pts[2..=n].iter().any(|&p| {
                dist(p, b) > self.r * self.cfg.parameters.max_step_percent / 50. && self.contact(p)
            }) {
                continue;
            }
            self.path.moves.last_mut().unwrap().stop_after = false;
            for &p in &pts[2..=n + 1] {
                self.cut(p, false)?;
            }
            return Ok(true);
        }
        Ok(false)
    }
    fn connect(&mut self, q: P, next: P) -> R<bool> {
        if let Some(a) = self.pos() {
            if self.path.moves.last().unwrap().to[2] == self.z
                && dist(a, q) <= self.r * 3.
                && self.line(a, q)
            {
                if self.blend(a, q, next)? {
                    return Ok(true);
                }
                let n = (dist(a, q) / self.h).ceil() as usize;
                if dist(a, q) <= self.r * 2. * self.cfg.parameters.max_step_percent / 100. + self.h
                    || (1..n).all(|k| !self.contact(mix(a, q, k as f64 / n as f64)))
                {
                    self.cut(q, true)?;
                    return Ok(true);
                }
            }
        }
        if !self.contact(q) {
            self.approach(q, self.z)?;
            return Ok(true);
        }
        if let Some(seed) = self
            .seeds
            .iter()
            .copied()
            .find(|&v| dist(v, q) <= self.r && self.line(v, q))
        {
            self.approach(seed, self.z)?;
            self.cut(q, true)?;
            return Ok(true);
        }
        // Buscar una aproximación desde aire, sin perforar el material.
        for k in 1..=(self.r * 2.5 / self.h).ceil() as usize {
            for v in 0..24 {
                let t = TAU * v as f64 / 24.;
                let l = k as f64 * self.h;
                let a = [q[0] + l * t.cos(), q[1] + l * t.sin()];
                if self.valid(a)
                    && (self
                        .path
                        .moves
                        .is_empty()
                        .then(|| gap(a, self.original) >= self.r)
                        .unwrap_or(true))
                    && !self.contact(a)
                    && self.line(a, q)
                {
                    self.approach(a, self.z)?;
                    self.cut(q, true)?;
                    return Ok(true);
                }
            }
        }
        Ok(false)
    }
    fn follow(&mut self, mut ring: Vec<P>, cleanup: bool) -> R<usize> {
        let n = ring.len();
        let cfg = self.cfg.parameters;
        if cfg.sense == AdaptiveSense::Conventional
            || cfg.sense == AdaptiveSense::Both && self.stats.fronts % 2 == 1
        {
            ring.reverse()
        }
        // Suavizado periódico con dos ventanas deslizantes.
        let m = ((cfg.min_radius_mm * (if cleanup { 0.7 } else { 1.35 }) / self.h).ceil() as usize)
            .min(n / 4)
            .max(1);
        for _ in 0..if cleanup { 1 } else { 3 } {
            let mut sum = [0.; 2];
            let mut tmp = Vec::with_capacity(n);
            for k in 0..=2 * m {
                for j in 0..2 {
                    sum[j] += ring[(n + k - m) % n][j]
                }
            }
            for i in 0..n {
                tmp.push([sum[0] / (2 * m + 1) as f64, sum[1] / (2 * m + 1) as f64]);
                for j in 0..2 {
                    sum[j] += ring[(i + m + 1) % n][j] - ring[(n + i - m) % n][j]
                }
            }
            ring = tmp;
        }
        let mut pts = vec![];
        for p in ring {
            if pts.last().is_none_or(|&a| dist(a, p) >= self.h * 0.7) {
                pts.push(p)
            }
        }
        if pts.len() < 3 {
            return Ok(0);
        }
        let n = pts.len();
        let mut active = vec![false; n];
        for i in 0..n {
            if i % 512 == 0 {
                check(self.cancel)?
            }
            let p = pts[i];
            active[i] = self.valid(p) && self.contact(p)
        }
        if !active.iter().any(|&v| v) {
            return Ok(0);
        }
        let start = (0..n)
            .filter(|&i| active[i])
            .min_by_key(|&i| self.pos().map_or(0, |p| (dist(p, pts[i]) * 1000.) as u64))
            .unwrap();
        pts.rotate_left(start);
        active.rotate_left(start);
        let mut count = 0;
        let mut linked = false;
        for i in 0..=n {
            let p = pts[i % n];
            let next = pts[(i + 1) % n];
            let prev = pts[(i + n - 1) % n];
            if !self.valid(p) {
                if linked {
                    self.path.moves.last_mut().unwrap().stop_after = true;
                }
                linked = false;
                continue;
            }
            if !linked {
                if !active[i % n] || !self.contact(p) || !self.connect(p, next)? {
                    continue;
                }
                count += 1;
                linked = true;
            } else {
                let cross = ((p[0] - prev[0]) * (next[1] - p[1])
                    - (p[1] - prev[1]) * (next[0] - p[0]))
                    .abs();
                let tight = dist(prev, p) * dist(p, next) * dist(prev, next)
                    < 2. * cfg.min_radius_mm * cross
                    || dist(prev, next) < dist(prev, p);
                count += self.cut(p, tight)?;
            }
            if i == n
                || !self.line(p, next)
                || !(1..=(self.r / self.h).ceil().min(n as f64) as usize)
                    .any(|k| active[(i + k) % n])
            {
                linked = false;
                if let Some(last) = self.path.moves.last_mut() {
                    last.stop_after = true
                }
            }
        }
        if count > 0 {
            if cleanup {
                self.stats.cleanup += 1
            } else {
                self.stats.fronts += 1
            }
        }
        Ok(count)
    }
    fn layer(&mut self, stock: Bounds) -> R<()> {
        self.seeds.clear();
        self.components(stock)?;
        let target = self.cfg.parameters.max_step_percent * 0.02 * self.r;
        let mut step = target.min(self.r * 0.92);
        for _ in 0..self.n {
            check(self.cancel)?;
            let a = distance(
                self.w,
                self.stock
                    .iter()
                    .map(|&z| if z > self.z { 0. } else { f64::INFINITY })
                    .collect(),
            );
            let mut progress = 0;
            let before = self.path.moves.len();
            for cleanup in [false, true] {
                let mask: Vec<_> = (0..self.n)
                    .map(|i| self.free[i] && (cleanup || a[i] * self.h >= self.r - step))
                    .collect();
                for ring in self.loops(&mask)? {
                    progress += self.follow(ring, cleanup)?
                }
                if progress > 0 {
                    break;
                }
            }
            if progress == 0 {
                break;
            }
            let segment = &self.path.moves[before..];
            let low = segment
                .iter()
                .filter(|m| {
                    m.kind == K::Cutting
                        && m.feed_mm_min.unwrap() < self.cfg.nominal_feed_mm_min * 0.8
                })
                .count();
            step = (step * if low * 5 > segment.len() { 0.88 } else { 1.06 })
                .clamp(target.min(self.r * 0.92) * 0.55, target.min(self.r * 0.92));
        }
        self.lift()?;
        let reachable = distance(
            self.w,
            self.free
                .iter()
                .map(|&v| if v { 0. } else { f64::INFINITY })
                .collect(),
        );
        self.stats.rest += self
            .stock
            .iter()
            .zip(&reachable)
            .filter(|(z, v)| **v * self.h <= self.r && **z > self.z)
            .count() as f64
            * self.h
            * self.h;
        Ok(())
    }
}

#[allow(clippy::too_many_arguments)]
pub(super) fn plan(
    stock: Bounds,
    area: Bounds,
    work: AreaXY,
    obstacles: &[Bounds],
    d: f64,
    h: f64,
    cfg: AdaptiveCalculationInputs,
    clear: f64,
    bytes: usize,
    query: &mut dyn FnMut(f64, f64) -> R<Option<f64>>,
    progress: &dyn Fn(usize, usize, f64),
    cancel: &AtomicBool,
) -> R<(PlannedToolpath, Stats)> {
    check(cancel)?;
    cfg.parameters.validate()?;
    let r = d / 2.;
    let floor = stock.min[2].max(area.min[2]);
    let upper = stock.max[2];
    let dz = cfg.parameters.max_axial_mm;
    let levels = ((upper - floor) / dz).ceil();
    if !(1.0..=100000.).contains(&levels) || !h.is_finite() || h <= 0. || r / h > 512. {
        return Err("Resolución o número de niveles fuera de presupuesto".into());
    }
    let base = [stock.min[0] - d - 3. * h, stock.min[1] - d - 3. * h];
    let dim = |j: usize| ((stock.max[j] - base[j] + d) / h).ceil() as usize;
    let w = dim(0).saturating_add(5);
    let n = w.saturating_mul(dim(1).saturating_add(5));
    if n > bytes / 384 {
        return Err("Memoria insuficiente para el campo adaptativo".into());
    }
    let mut g = Field {
        original: stock,
        seeds: vec![],
        w,
        n,
        base,
        h,
        r,
        free: vec![false; n],
        stock: vec![floor; n],
        z: upper,
        top: upper,
        cfg,
        path: PlannedToolpath {
            moves: vec![],
            reference_z: floor,
            approach_z: clear,
            clearance_z: clear,
        },
        stats: Stats::default(),
        limit: bytes / 384,
        cancel,
    };
    let mut heights = vec![f64::INFINITY; n];
    for (i, height) in heights.iter_mut().enumerate() {
        if i % w == 0 {
            check(cancel)?
        }
        let p = g.pt(i);
        if gap(p, stock) == 0. {
            g.stock[i] = upper
        }
        if gap(p, stock) > r + 2. * h
            || p[0] < work.x_min + r + h
            || p[0] > work.x_max - r - h
            || p[1] < work.y_min + r + h
            || p[1] > work.y_max - r - h
        {
            continue;
        }
        if (0..2).any(|j| {
            area.min[j] > stock.min[j] && p[j] < area.min[j] + r + h
                || area.max[j] < stock.max[j] && p[j] > area.max[j] - r - h
        }) {
            continue;
        }
        if obstacles.iter().any(|&b| gap(p, b) <= r + h) {
            continue;
        }
        *height = query(p[0], p[1])?.unwrap_or(f64::NEG_INFINITY);
    }
    for k in 1..=levels as usize {
        g.stats.levels = k;
        g.top = g.z;
        g.z = if k == levels as usize {
            floor
        } else {
            upper - k as f64 * dz
        };
        progress(k - 1, levels as usize, g.z);
        let high = distance(
            w,
            g.stock
                .iter()
                .map(|&v| if v > g.top { 0. } else { f64::INFINITY })
                .collect(),
        );
        for i in 0..n {
            g.free[i] = heights[i] <= g.z && high[i] * h > r * 1.083
        }
        g.layer(stock)?;
    }
    if g.path.moves.is_empty() {
        return Err("Sin frentes accesibles para esta herramienta y área".into());
    }
    Ok((g.path, g.stats))
}
#[cfg(test)]
mod tests {
    use super::super::adaptive_params::AdaptiveParameters;
    use super::*;
    use cam_libre_visor::toolpath_validation::validate_planned_toolpath;
    fn fixture(
        entry: AdaptiveEntry,
        closed: bool,
        query: &mut dyn FnMut(f64, f64) -> R<Option<f64>>,
    ) -> R<(PlannedToolpath, Stats)> {
        let b = Bounds {
            min: [0., 0., 0.],
            max: [20., 16., 1.],
        };
        let a = if closed { 0. } else { -6. };
        let work = AreaXY {
            x_min: a,
            x_max: 20. - a,
            y_min: a,
            y_max: 16. - a,
        };
        let cfg = AdaptiveCalculationInputs {
            parameters: AdaptiveParameters {
                entry,
                min_radius_mm: 0.6,
                ..Default::default()
            },
            nominal_feed_mm_min: 1000.,
            version: 1,
        };
        let (path, s) = plan(
            b,
            b,
            work,
            &[],
            4.,
            0.2,
            cfg,
            5.,
            64 << 20,
            query,
            &|_,_,_| {},
            &AtomicBool::new(false),
        )?;
        assert!(validate_planned_toolpath(&path).is_structurally_valid());
        assert!(path.moves.windows(2).all(|p| p[0].to == p[1].from));
        eprintln!(
            "{s:?}, {} moves, {} stops",
            path.moves.len(),
            path.moves.iter().filter(|m| m.stop_after).count()
        );
        Ok((path, s))
    }
    #[test]
    fn lateral_first() {
        let (path, s) = fixture(AdaptiveEntry::Vertical, false, &mut |_, _| Ok(None)).unwrap();
        assert_eq!(s.entries, 0);
        assert!(s.fronts > 0);
        assert!(s.rest < 10.);
        let a = path.moves[0].to;
        assert!(
            gap(
                xy(a),
                Bounds {
                    min: [0.; 3],
                    max: [20., 16., 1.]
                }
            ) >= 2.,
            "{a:?}"
        );
    }
    #[test]
    fn closed_modes() {
        assert!(fixture(AdaptiveEntry::None, true, &mut |_, _| Ok(None)).is_err());
        for (mode, n) in [
            (AdaptiveEntry::Vertical, 1),
            (
                AdaptiveEntry::Ramp {
                    length_mm: 6.,
                    max_drop_per_pass_mm: 0.25,
                },
                4,
            ),
            (
                AdaptiveEntry::Helix {
                    radius_mm: 1.5,
                    max_drop_per_turn_mm: 0.5,
                },
                96,
            ),
        ] {
            let (path, s) = fixture(mode, true, &mut |_, _| Ok(None)).unwrap();
            assert_eq!(s.entries, 1);
            let entry: Vec<_> = path
                .moves
                .iter()
                .filter(|m| m.kind == K::Approach && m.feed_mm_min == Some(500.))
                .collect();
            assert_eq!(entry.len(), n);
            assert_eq!(entry.last().unwrap().to[2], 0.);
            assert!(entry.iter().all(|m| m.from[2] > m.to[2]));
            assert!(s.fronts > 0);
        }
    }
    #[test]
    #[cfg(windows)]
    fn both_engines_protect_island() {
        use cam_libre_visor::cam_geometry::{
            contact_solver::{ContactQuery, ContactSolver, CutterGeometry},
            service::ContactEngineLimits,
            zgrid::{GridSource, PhaseBank},
        };
        let file = std::env::temp_dir().join(format!(
            "lagucam-adaptive-{}-{}.stl",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let mut bytes = vec![0u8; 80];
        bytes.extend(2u32.to_le_bytes());
        let a = [8f32, 6., 1.];
        let b = [12., 6., 1.];
        let c = [12., 10., 1.];
        let d = [8., 10., 1.];
        for tri in [[a, b, c], [a, c, d]] {
            bytes.extend([0; 12]);
            for v in tri.into_iter().flatten() {
                bytes.extend(v.to_le_bytes())
            }
            bytes.extend([0; 2]);
        }
        std::fs::File::create_new(&file)
            .and_then(|mut f| std::io::Write::write_all(&mut f, &bytes))
            .unwrap();
        let cancel = AtomicBool::new(false);
        let cutter = CutterGeometry::Flat {
            diameter_model: 4.4,
        };
        let (mut bvh, _) = ContactSolver::open_stl(
            &file,
            ContactEngineLimits {
                max_triangles: 2,
                max_accounted_bytes: 64 << 20,
                cache_bytes: 8 << 20,
            },
            &cancel,
        )
        .unwrap();
        let grid = GridSource::open(&file, 0.2, 64 << 20, None, &cancel).unwrap();
        let bank = PhaseBank::with_allowance(cutter, 0.2, 16 << 20, 0.).unwrap();
        for use_grid in [false, true] {
            let (path, s) = fixture(AdaptiveEntry::None, false, &mut |x, y| {
                if use_grid {
                    grid.grid().query(&bank, x, y)
                } else {
                    Ok(bvh
                        .solve(
                            ContactQuery {
                                x_model: x,
                                y_model: y,
                                cutter,
                                allowance_model: 0.,
                            },
                            &cancel,
                        )
                        .unwrap()
                        .tip_z_model)
                }
            })
            .unwrap();
            assert!(s.fronts > 0);
            assert_eq!(s.entries, 0);
            for m in path.moves.iter().filter(|m| m.kind == K::Cutting) {
                assert!(
                    gap(
                        xy(m.to),
                        Bounds {
                            min: [8., 6., 0.],
                            max: [12., 10., 1.]
                        }
                    ) >= 2.
                )
            }
        }
        drop(bvh);
        drop(grid);
        std::fs::remove_file(file).unwrap();
    }
}

#[cfg(test)]
mod regressions {
    use super::*;
    #[test]
    fn disconnected_and_multilevel() {
        let stock = Bounds {
            min: [0.; 3],
            max: [30., 14., 1.5],
        };
        let work = AreaXY {
            x_min: 0.,
            x_max: 30.,
            y_min: 0.,
            y_max: 14.,
        };
        for sense in [
            AdaptiveSense::Climb,
            AdaptiveSense::Conventional,
            AdaptiveSense::Both,
        ] {
            let mut cfg = AdaptiveCalculationInputs {
                parameters: Default::default(),
                nominal_feed_mm_min: 1000.,
                version: 1,
            };
            cfg.parameters.entry = AdaptiveEntry::Vertical;
            cfg.parameters.sense = sense;
            let (path, s) = plan(
                stock,
                stock,
                work,
                &[],
                4.,
                0.2,
                cfg,
                5.,
                64 << 20,
                &mut |x, _| Ok(((x - 15.).abs() < 3.).then_some(2.)),
                &|_,_,_| {},
                &AtomicBool::new(false),
            )
            .unwrap();
            assert_eq!(s.levels, 2);
            assert_eq!(s.entries, 4);
            for z in [0., 0.5] {
                for sign in [-1., 1.] {
                    assert!(path.moves.iter().any(|m| m.kind == K::Cutting
                        && m.to[2] == z
                        && (m.to[0] - 15.) * sign > 3.));
                }
            }
            assert!(path.moves.windows(2).all(|p| p[0].to == p[1].from));
        }
    }
}
