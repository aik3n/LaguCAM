//! Stock nominal original y barridos planos acumulados de Rough Z.
//! No acredita colisiones 3D ni exportacion NC.
//! Las uniones se consultan por diferencia de poligonos convexos; no hay rejilla.
use std::{
    cell::Cell,
    sync::atomic::{AtomicBool, Ordering},
};

type XY = [f64; 2];
const SIDES: usize = 32;
const MAX_PIECES: usize = 4096;
const MAX_WORK: usize = 2_000_000;

#[derive(Clone, Copy, Debug)]
pub(super) struct Sweep {
    pub a: XY,
    pub b: XY,
    pub radius: f64,
    pub low: f64,
    pub high: f64,
    pub step: f64,
    pub guard: f64,
}
impl Sweep {
    fn valid(self) -> bool {
        self.a
            .into_iter()
            .chain(self.b)
            .chain([self.radius, self.low, self.high, self.step, self.guard])
            .all(f64::is_finite)
            && self.radius > 0.0
            && self.guard > 0.0
            && self.guard < self.radius * 0.25
            && self.step > 0.0
            && self.high >= self.low
            && (self.low + self.step).is_finite()
    }
    fn same(self, other: Self) -> bool {
        if self.radius != other.radius {
            return false;
        }
        if (self.a == other.a && self.b == other.b) || (self.a == other.b && self.b == other.a) {
            return true;
        }
        (0..2).any(|i| {
            let j = 1 - i;
            self.a[j] == self.b[j]
                && other.a[j] == other.b[j]
                && self.a[j] == other.a[j]
                && self.a[i].min(self.b[i]) >= other.a[i].min(other.b[i])
                && self.a[i].max(self.b[i]) <= other.a[i].max(other.b[i])
        })
    }
    fn length(self) -> f64 {
        (self.b[0] - self.a[0]).hypot(self.b[1] - self.a[1])
    }
    fn distance(self, p: XY) -> f64 {
        let d = [self.b[0] - self.a[0], self.b[1] - self.a[1]];
        let l = self.length();
        if l == 0.0 {
            return (p[0] - self.a[0]).hypot(p[1] - self.a[1]);
        }
        let u = [d[0] / l, d[1] / l];
        let q = [p[0] - self.a[0], p[1] - self.a[1]];
        let t = (q[0] * u[0] + q[1] * u[1]).clamp(0.0, l);
        (q[0] - t * u[0]).hypot(q[1] - t * u[1])
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Coverage {
    Initial,
    Identical,
    Union,
    Uncovered,
    Indeterminate,
}
impl Coverage {
    pub fn covered(self) -> bool {
        matches!(self, Self::Initial | Self::Identical | Self::Union)
    }
}
#[derive(Clone, Copy)]
struct Bounds {
    lo: XY,
    hi: XY,
}
impl Bounds {
    fn polygon(p: &[XY]) -> Self {
        let mut b = Self {
            lo: [f64::INFINITY; 2],
            hi: [f64::NEG_INFINITY; 2],
        };
        for q in p {
            for i in 0..2 {
                b.lo[i] = b.lo[i].min(q[i]);
                b.hi[i] = b.hi[i].max(q[i]);
            }
        }
        b
    }
    fn overlaps(self, other: Self, e: f64) -> bool {
        (0..2).all(|i| self.lo[i] <= other.hi[i] + e && other.lo[i] <= self.hi[i] + e)
    }
}
#[derive(Clone, Copy)]
struct Plane {
    a: XY,
    n: XY,
}
impl Plane {
    fn distance(self, p: XY) -> f64 {
        (p[0] - self.a[0]) * self.n[0] + (p[1] - self.a[1]) * self.n[1]
    }
}
fn cross(a: XY, b: XY, c: XY) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}
fn hull(mut v: Vec<XY>) -> Vec<XY> {
    v.sort_unstable_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    v.dedup();
    let mut lower = Vec::new();
    for &p in &v {
        while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], p) <= 0.0 {
            lower.pop();
        }
        lower.push(p);
    }
    let mut upper = Vec::new();
    for &p in v.iter().rev() {
        while upper.len() >= 2 && cross(upper[upper.len() - 2], upper[upper.len() - 1], p) <= 0.0 {
            upper.pop();
        }
        upper.push(p);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}
fn polygon(s: Sweep, outer: bool) -> Vec<XY> {
    // Circumscribed query, inscribed removal, in exact arithmetic.
    let r = if outer {
        (s.radius + s.guard) / (std::f64::consts::PI / SIDES as f64).cos()
    } else {
        s.radius - s.guard
    };
    let mut pts = Vec::with_capacity(SIDES * 2);
    for i in 0..SIDES {
        let t = std::f64::consts::TAU * i as f64 / SIDES as f64;
        let (sin, cos) = t.sin_cos();
        for p in [s.a, s.b] {
            pts.push([p[0] + r * cos, p[1] + r * sin]);
        }
    }
    hull(pts)
}
fn planes(p: &[XY]) -> Result<Vec<Plane>, &'static str> {
    if p.len() < 3 {
        return Err("poligono degenerado");
    }
    p.iter()
        .zip(p.iter().cycle().skip(1))
        .map(|(&a, &b)| {
            let dx = b[0] - a[0];
            let dy = b[1] - a[1];
            let l = dx.hypot(dy);
            if !l.is_finite() || l == 0.0 {
                return Err("arista degenerada");
            }
            Ok(Plane {
                a,
                n: [-dy / l, dx / l],
            })
        })
        .collect()
}
// Clip against a single plane. No area-based deletion of tiny fragments.
fn clip(p: &[XY], plane: Plane, offset: f64, inside: bool) -> Vec<XY> {
    if p.is_empty() {
        return Vec::new();
    }
    let sign = if inside { 1.0 } else { -1.0 };
    let mut out = Vec::with_capacity(p.len() + 1);
    let mut a = *p.last().unwrap();
    let mut da = sign * (plane.distance(a) - offset);
    for &b in p {
        let db = sign * (plane.distance(b) - offset);
        if (da >= 0.0) != (db >= 0.0) {
            let t = (da / (da - db)).clamp(0.0, 1.0);
            let q = [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])];
            if out.last() != Some(&q) {
                out.push(q);
            }
        }
        if db >= 0.0 && out.last() != Some(&b) {
            out.push(b);
        }
        a = b;
        da = db;
    }
    if out.len() > 1 && out.first() == out.last() {
        out.pop();
    }
    out
}
struct Record {
    sweep: Sweep,
    planes: Vec<Plane>,
    bounds: Bounds,
    length: f64,
}
struct Work<'a> {
    count: usize,
    cancel: &'a AtomicBool,
    total: &'a Cell<usize>,
    limit: usize,
}
impl Work<'_> {
    fn add(&mut self, n: usize) -> Result<(), &'static str> {
        self.count = self.count.checked_add(n).ok_or("presupuesto geometrico")?;
        let total = self
            .total
            .get()
            .checked_add(n)
            .ok_or("presupuesto geometrico total")?;
        if total > self.limit {
            return Err("presupuesto geometrico total");
        }
        self.total.set(total);
        if self.count > MAX_WORK {
            return Err("presupuesto geometrico");
        }
        if self.cancel.load(Ordering::Relaxed) {
            return Err("cancelado");
        }
        Ok(())
    }
}
// Complement of one convex certified removal. Split into disjoint convex
// fragments in ideal arithmetic; only discard its inner half-plane intersection.
fn subtract(
    mut p: Vec<XY>,
    r: &Record,
    e: f64,
    out: &mut Vec<Vec<XY>>,
    work: &mut Work<'_>,
) -> Result<(), &'static str> {
    if !Bounds::polygon(&p).overlaps(r.bounds, e) {
        out.push(p);
        return Ok(());
    }
    // Fast reject and complete containment, before any allocations.
    let mut full = true;
    for &plane in &r.planes {
        work.add(p.len())?;
        let mut mn = f64::INFINITY;
        let mut mx = f64::NEG_INFINITY;
        for &q in &p {
            let d = plane.distance(q);
            mn = mn.min(d);
            mx = mx.max(d);
        }
        if mx < e {
            out.push(p);
            return Ok(());
        }
        if mn < e {
            full = false;
        }
    }
    if full {
        return Ok(());
    }
    for &plane in &r.planes {
        if p.is_empty() {
            break;
        }
        work.add(p.len())?;
        let outside = clip(&p, plane, e, false);
        if !outside.is_empty() {
            out.push(outside);
            if out.len() > MAX_PIECES {
                return Err("presupuesto de fragmentos");
            }
        }
        p = clip(&p, plane, e, true);
    }
    Ok(())
}

pub(super) struct SweptStock {
    stock: Bounds,
    top: f64,
    records: Vec<Record>,
    cap: usize,
    epsilon: f64,
    work: Cell<usize>,
    work_limit: usize,
}
impl SweptStock {
    pub fn new(lo: XY, hi: XY, top: f64, cap: usize) -> Result<Self, &'static str> {
        if !lo.into_iter().chain(hi).chain([top]).all(f64::is_finite)
            || !(0..2).all(|i| hi[i] > lo[i])
            || cap == 0
        {
            return Err("bruto invalido");
        }
        let scale = lo.into_iter().chain(hi).map(f64::abs).fold(1.0, f64::max);
        Ok(Self {
            stock: Bounds { lo, hi },
            top,
            records: Vec::new(),
            cap,
            epsilon: (scale * 1024.0 * f64::EPSILON).max(1e-10),
            work: Cell::new(0),
            work_limit: usize::MAX,
        })
    }
    pub fn count(&self) -> usize {
        self.records.len()
    }
    pub fn truncate(&mut self, n: usize) {
        self.records.truncate(n);
    }
    pub fn work(&self) -> usize {
        self.work.get()
    }
    pub fn set_work_limit(&mut self, n: usize) {
        self.work_limit = n;
    }

    pub fn allocated_bytes(&self) -> usize {
        self.records.capacity() * std::mem::size_of::<Record>()
            + self
                .records
                .iter()
                .map(|r| r.planes.capacity() * std::mem::size_of::<Plane>())
                .sum::<usize>()
    }
    fn check(&self, s: Sweep, cancel: &AtomicBool) -> Result<(), &'static str> {
        if cancel.load(Ordering::Relaxed) {
            return Err("cancelado");
        }
        if !s.valid()
            || s.guard <= self.epsilon * 16.0
            || !s.length().is_finite()
            || s.a
                .into_iter()
                .chain(s.b)
                .chain([s.radius])
                .any(|x| x.abs() > 1e100 || x.abs() * 1024.0 * f64::EPSILON >= s.guard / 16.0)
        {
            return Err("barrido invalido o fuera de precision nominal");
        }
        Ok(())
    }
    pub fn audit(
        &self,
        s: Sweep,
        limit: f64,
        cancel: &AtomicBool,
    ) -> Result<Coverage, &'static str> {
        self.check(s, cancel)?;
        if !limit.is_finite() {
            return Err("cota invalida");
        }
        if limit >= self.top {
            return Ok(Coverage::Initial);
        }
        let e = self.epsilon;
        let mut query = polygon(s, true);
        if query.len() < 3 || query.iter().flatten().any(|v| !v.is_finite()) {
            return Err("poligono de consulta invalido");
        }
        let lo = self.stock.lo;
        let hi = self.stock.hi;
        for plane in [
            Plane { a: lo, n: [1., 0.] },
            Plane { a: lo, n: [0., 1.] },
            Plane {
                a: hi,
                n: [-1., 0.],
            },
            Plane {
                a: hi,
                n: [0., -1.],
            },
        ] {
            query = clip(&query, plane, -e, true);
        }
        if query.is_empty() {
            return Ok(Coverage::Union);
        }
        let bounds = Bounds::polygon(&query);
        let mut candidates = Vec::new();
        let mut work = Work {
            count: 0,
            cancel,
            total: &self.work,
            limit: self.work_limit,
        };
        for r in self.records.iter().rev() {
            work.add(1)?;
            if r.sweep.high > limit {
                continue;
            }
            // Exact nominal identity, including reversed segment orientation.
            if s.same(r.sweep) {
                return Ok(Coverage::Identical);
            }
            if bounds.overlaps(r.bounds, s.guard + e) {
                candidates.push(r);
            }
        }
        candidates.sort_unstable_by(|a, b| b.length.total_cmp(&a.length));
        let mut pieces = vec![query];
        for &r in &candidates {
            let mut next = Vec::new();
            for p in pieces {
                subtract(p, r, e, &mut next, &mut work)?;
                if next.len() > MAX_PIECES {
                    return Ok(Coverage::Indeterminate);
                }
            }
            if next.is_empty() {
                return Ok(Coverage::Union);
            }
            pieces = next;
        }
        // Witness strictly inside query, stock and outside every eligible
        // nominal capsule. 'Uncovered' is relative to this conservative model.
        for p in &pieces {
            if p.is_empty() {
                continue;
            }
            let center = [
                p.iter().map(|q| q[0]).sum::<f64>() / p.len() as f64,
                p.iter().map(|q| q[1]).sum::<f64>() / p.len() as f64,
            ];
            for q in std::iter::once(center).chain(p.iter().copied()) {
                if (0..2).all(|i| q[i] > lo[i] + e && q[i] < hi[i] - e)
                    && s.distance(q) < s.radius - s.guard
                {
                    let mut free = false;
                    for r in &self.records {
                        work.add(1)?;
                        if r.sweep.high <= limit
                            && r.sweep.distance(q) <= r.sweep.radius + r.sweep.guard
                        {
                            free = true;
                            break;
                        }
                    }
                    if !free {
                        return Ok(Coverage::Uncovered);
                    }
                }
            }
        }
        Ok(Coverage::Indeterminate)
    }
    pub fn apply(&mut self, s: Sweep, cancel: &AtomicBool) -> Result<Coverage, &'static str> {
        let mut limit = s.low + s.step;
        if limit - s.low > s.step {
            limit = limit.next_down();
        }
        let result = self.audit(s, limit, cancel)?;
        if !result.covered() {
            return Ok(result);
        }
        if s.high >= self.top {
            return Ok(result);
        }
        if self.records.len() >= self.cap {
            return Err("presupuesto de barridos");
        }
        let p = polygon(s, false);
        let r = Record {
            sweep: s,
            planes: planes(&p)?,
            bounds: Bounds::polygon(&p),
            length: s.length(),
        };
        self.records
            .try_reserve(1)
            .map_err(|_| "memoria de barridos")?;
        if cancel.load(Ordering::Relaxed) {
            return Err("cancelado");
        }
        self.records.push(r);
        Ok(result)
    }
}
