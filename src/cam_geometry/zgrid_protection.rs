//! Conservative XY protection derived from one upper-height grid.
//! No strategy, stock, toolpath, NC, or simulation dependencies.
//! A cell is protected in its entirety if its upper Z reaches the cutoff.
use super::{GRID_BLOCK, Grid, check_cancel};
use std::{ops::Range, sync::atomic::AtomicBool};

#[derive(Clone, Copy, Debug)]
pub struct Limits {
    pub max_visits: usize,
    pub max_intervals: usize,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Stats {
    pub visits: usize,
}

#[derive(Clone, Copy)]
struct Rect {
    lo: [f64; 2],
    hi: [f64; 2],
}

/// Geometry of the closed union of cells reaching `cutoff_z`.
/// Empty cells (-infinity) are never protected. No mask is allocated.
pub struct Protection<'a> {
    grid: &'a Grid,
    cutoff_z: f64,
    bounds: Rect,
}

fn visit(stats: &mut Stats, limits: Limits, cancel: &AtomicBool) -> Result<(), String> {
    if stats.visits >= limits.max_visits {
        return Err("Z-grid protection: query visit budget exceeded".into());
    }
    stats.visits += 1;
    if stats.visits % 1024 == 1 {
        check_cancel(Some(cancel))?;
    }
    Ok(())
}

fn validate(values: &[f64]) -> Result<(), String> {
    // Bound the arithmetic of squared distances, not normal physical dimensions.
    if values.iter().any(|v| !v.is_finite() || v.abs() > 1.0e140) {
        return Err("Z-grid protection: invalid coordinates".into());
    }
    Ok(())
}

fn point_rect_distance(p: [f64; 2], q: Rect) -> f64 {
    let d = [0, 1].map(|i| (q.lo[i] - p[i]).max(p[i] - q.hi[i]).max(0.0));
    d[0].hypot(d[1])
}

fn point_segment_distance(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let d = [b[0] - a[0], b[1] - a[1]];
    let length = d[0].hypot(d[1]);
    if length == 0.0 {
        return (p[0] - a[0]).hypot(p[1] - a[1]);
    }
    let u = [d[0] / length, d[1] / length];
    let t = ((p[0] - a[0]) * u[0] + (p[1] - a[1]) * u[1]).clamp(0.0, length);
    (p[0] - a[0] - t * u[0]).hypot(p[1] - a[1] - t * u[1])
}

fn intersects_rect(a: [f64; 2], b: [f64; 2], q: Rect) -> bool {
    let mut lo: f64 = 0.0;
    let mut hi: f64 = 1.0;
    for i in 0..2 {
        let d = b[i] - a[i];
        if d == 0.0 {
            if a[i] < q.lo[i] || a[i] > q.hi[i] {
                return false;
            }
        } else {
            let t0 = (q.lo[i] - a[i]) / d;
            let t1 = (q.hi[i] - a[i]) / d;
            lo = lo.max(t0.min(t1));
            hi = hi.min(t0.max(t1));
            if lo > hi {
                return false;
            }
        }
    }
    true
}

fn capsule_touches_rect(a: [f64; 2], b: [f64; 2], radius: f64, q: Rect) -> bool {
    if (0..2).any(|i| a[i].max(b[i]) + radius < q.lo[i] || a[i].min(b[i]) - radius > q.hi[i]) {
        return false;
    }
    if intersects_rect(a, b, q)
        || point_rect_distance(a, q) <= radius
        || point_rect_distance(b, q) <= radius
    {
        return true;
    }
    // Disjoint segment and rectangle: minimum at an endpoint or a corner.
    for x in [q.lo[0], q.hi[0]] {
        for y in [q.lo[1], q.hi[1]] {
            if point_segment_distance([x, y], a, b) <= radius {
                return true;
            }
        }
    }
    false
}

impl<'a> Protection<'a> {
    pub fn new(grid: &'a Grid, cutoff_z: f64) -> Result<Self, String> {
        let hi = [
            grid.origin[0] + grid.nx as f64 * grid.step,
            grid.origin[1] + grid.ny as f64 * grid.step,
        ];
        validate(&[
            grid.origin[0],
            grid.origin[1],
            hi[0],
            hi[1],
            grid.step,
            cutoff_z,
        ])?;
        if grid.step <= 0.0
            || grid.nx == 0
            || grid.ny == 0
            || hi[0] <= grid.origin[0]
            || hi[1] <= grid.origin[1]
        {
            return Err("Z-grid protection: invalid grid".into());
        }
        // If a cell edge is not representable distinctly, fail instead of hiding geometry.
        for i in 0..2 {
            if grid.origin[i] + grid.step <= grid.origin[i] || hi[i] - grid.step >= hi[i] {
                return Err("Z-grid protection: grid step not representable".into());
            }
        }
        Ok(Self {
            grid,
            cutoff_z,
            bounds: Rect {
                lo: grid.origin,
                hi,
            },
        })
    }

    fn high_enough(&self, z: f32) -> bool {
        z.is_finite() && f64::from(z) >= self.cutoff_z
    }

    fn radius(&self, radius: f64, coords: &[f64]) -> Result<f64, String> {
        validate(coords)?;
        validate(&[radius])?;
        if radius < 0.0 {
            return Err("Z-grid protection: negative radius".into());
        }
        let scale = self
            .bounds
            .lo
            .iter()
            .chain(self.bounds.hi.iter())
            .chain(coords.iter())
            .fold(radius.max(self.grid.step).max(1.0), |m, x| m.max(x.abs()));
        // Small outward floating-point guard. The cell envelope is already conservative.
        Ok(radius + 16.0 * f64::EPSILON * scale)
    }

    fn dimension(&self, axis: usize) -> usize {
        [self.grid.nx, self.grid.ny][axis]
    }

    fn edge(&self, axis: usize, i: usize) -> f64 {
        self.grid.origin[axis] + i as f64 * self.grid.step
    }

    fn range(&self, axis: usize, lo: f64, hi: f64) -> Range<usize> {
        let n = self.dimension(axis);
        if hi < self.bounds.lo[axis] || lo > self.bounds.hi[axis] {
            return 0..0;
        }
        let a = ((lo - self.bounds.lo[axis]) / self.grid.step).floor() - 1.0;
        let b = ((hi - self.bounds.lo[axis]) / self.grid.step).ceil() + 1.0;
        (a.clamp(0.0, n as f64) as usize)..(b.clamp(0.0, n as f64) as usize)
    }

    fn occupied(&self, axis: usize, along: usize, across: usize) -> bool {
        let (x, y) = if axis == 0 {
            (along, across)
        } else {
            (across, along)
        };
        self.high_enough(self.grid.z[y * self.grid.nx + x])
    }

    /// Protected center intervals along a horizontal (0) or vertical (1) row.
    /// A disk of `radius` is swept against complete occupied rectangles.
    /// Output is clipped to [lo, hi], sorted, disjoint, and overwritten on success.
    /// Caller must discard output on error (it is cleared). No per-level mask.
    pub fn row_intervals(
        &self,
        axis: usize,
        across_mm: f64,
        lo: f64,
        hi: f64,
        radius: f64,
        out: &mut Vec<[f64; 2]>,
        limits: Limits,
        cancel: &AtomicBool,
    ) -> Result<Stats, String> {
        out.clear();
        let result = self.row_intervals_impl(axis, across_mm, lo, hi, radius, out, limits, cancel);
        if result.is_err() {
            out.clear();
        }
        result
    }

    fn row_intervals_impl(
        &self,
        axis: usize,
        across_mm: f64,
        lo: f64,
        hi: f64,
        radius: f64,
        out: &mut Vec<[f64; 2]>,
        limits: Limits,
        cancel: &AtomicBool,
    ) -> Result<Stats, String> {
        check_cancel(Some(cancel))?;
        if axis > 1 || hi < lo {
            return Err("Z-grid protection: invalid row".into());
        }
        let r = self.radius(radius, &[across_mm, lo, hi])?;
        let cross = 1 - axis;
        let columns = self.range(axis, lo - r, hi + r);
        let mut stats = Stats::default();
        for j in self.range(cross, across_mm - r, across_mm + r) {
            check_cancel(Some(cancel))?;
            let dy = (self.edge(cross, j) - across_mm)
                .max(across_mm - self.edge(cross, j + 1))
                .max(0.0);
            if dy > r {
                continue;
            }
            let dx = ((r - dy) * (r + dy)).sqrt();
            let mut i = columns.start;
            while i < columns.end {
                visit(&mut stats, limits, cancel)?;
                if !self.occupied(axis, i, j) {
                    i += 1;
                    continue;
                }
                let begin = i;
                i += 1;
                while i < columns.end {
                    visit(&mut stats, limits, cancel)?;
                    if !self.occupied(axis, i, j) {
                        break;
                    }
                    i += 1;
                }
                let a = (self.edge(axis, begin) - dx).next_down().max(lo);
                let b = (self.edge(axis, i) + dx).next_up().min(hi);
                if a <= b {
                    if out.len() >= limits.max_intervals {
                        return Err("Z-grid protection: interval budget exceeded".into());
                    }
                    if out.len() == out.capacity() {
                        let extra = out.len().max(1).min(limits.max_intervals - out.len());
                        out.try_reserve_exact(extra)
                            .map_err(|_| "Z-grid protection: interval allocation failed")?;
                    }
                    out.push([a, b]);
                }
                // The next cell, if any, was already found empty.
                if i < columns.end {
                    i += 1;
                }
            }
        }
        out.sort_unstable_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
        let mut n = 0;
        for k in 0..out.len() {
            let q = out[k];
            if n > 0 && q[0] <= out[n - 1][1] {
                out[n - 1][1] = out[n - 1][1].max(q[1]);
            } else {
                out[n] = q;
                n += 1;
            }
        }
        out.truncate(n);
        check_cancel(Some(cancel))?;
        Ok(stats)
    }

    /// True if the closed swept disk intersects any protected cell.
    /// Uses the existing hierarchy of maxima; no new spatial index or mask.
    pub fn segment_blocked(
        &self,
        a: [f64; 2],
        b: [f64; 2],
        radius: f64,
        limits: Limits,
        cancel: &AtomicBool,
    ) -> Result<(bool, Stats), String> {
        check_cancel(Some(cancel))?;
        let r = self.radius(radius, &[a[0], a[1], b[0], b[1]])?;
        let mut stats = Stats::default();
        let query = SegmentQuery {
            a,
            b,
            radius: r,
            limits,
            cancel,
        };
        if !capsule_touches_rect(a, b, r, self.bounds) {
            return Ok((false, stats));
        }
        // Consultas puntuales sobre zonas macizas: probar la hoja central
        // con el mismo predicado cerrado. Si falla, conservar la búsqueda completa.
        if a == b && limits.max_visits > 1 {
            let x = ((a[0] - self.bounds.lo[0]) / self.grid.step).floor() as usize;
            let y = ((a[1] - self.bounds.lo[1]) / self.grid.step).floor() as usize;
            if x < self.grid.nx
                && y < self.grid.ny
                && self.occupied(0, x, y)
                && self.node(None, x, y, &query, &mut stats)?
            {
                return Ok((true, stats));
            }
        }
        let blocked = if let Some(top) = self.grid.levels.len().checked_sub(1) {
            let level = &self.grid.levels[top];
            let mut blocked = false;
            'roots: for y in 0..level.ny {
                for x in 0..level.nx {
                    if self.node(Some(top), x, y, &query, &mut stats)? {
                        blocked = true;
                        break 'roots;
                    }
                }
            }
            blocked
        } else {
            // GridSource builds a hierarchy; this fallback is useful for tiny test grids.
            let mut blocked = false;
            'cells: for y in self.range(1, a[1].min(b[1]) - r, a[1].max(b[1]) + r) {
                for x in self.range(0, a[0].min(b[0]) - r, a[0].max(b[0]) + r) {
                    if self.node(None, x, y, &query, &mut stats)? {
                        blocked = true;
                        break 'cells;
                    }
                }
            }
            blocked
        };
        check_cancel(Some(cancel))?;
        Ok((blocked, stats))
    }

    fn node(
        &self,
        level: Option<usize>,
        x: usize,
        y: usize,
        query: &SegmentQuery<'_>,
        stats: &mut Stats,
    ) -> Result<bool, String> {
        visit(stats, query.limits, query.cancel)?;
        let (span, z) = if let Some(k) = level {
            let l = &self.grid.levels[k];
            (l.span, l.z[y * l.nx + x])
        } else {
            (1, self.grid.z[y * self.grid.nx + x])
        };
        if !self.high_enough(z) {
            return Ok(false);
        }
        let q = Rect {
            lo: [self.edge(0, x * span), self.edge(1, y * span)],
            hi: [
                self.edge(0, (x + 1).saturating_mul(span).min(self.grid.nx)),
                self.edge(1, (y + 1).saturating_mul(span).min(self.grid.ny)),
            ],
        };
        if !capsule_touches_rect(query.a, query.b, query.radius, q) {
            return Ok(false);
        }
        let Some(k) = level else {
            return Ok(true);
        };
        let child = k.checked_sub(1);
        let (nx, ny, factor) = if let Some(c) = child {
            let l = &self.grid.levels[c];
            (l.nx, l.ny, 2)
        } else {
            (self.grid.nx, self.grid.ny, GRID_BLOCK)
        };
        for yy in y * factor..((y + 1) * factor).min(ny) {
            for xx in x * factor..((x + 1) * factor).min(nx) {
                if self.node(child, xx, yy, query, stats)? {
                    return Ok(true);
                }
            }
        }
        Ok(false)
    }
}

struct SegmentQuery<'a> {
    a: [f64; 2],
    b: [f64; 2],
    radius: f64,
    limits: Limits,
    cancel: &'a AtomicBool,
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::Ordering;
    const BUDGET: usize = 1024 * 1024;
    const LIMITS: Limits = Limits {
        max_visits: 1_000_000,
        max_intervals: 100_000,
    };

    #[test]
    fn full_cells_and_thresholds_and_capsules() {
        let cancel = AtomicBool::new(false);
        let mut g = Grid::new([0.0, 0.0], [4.0, 4.0], 1.0, BUDGET).unwrap();
        g.z[5] = 10.0; // cell [1,2] x [1,2]
        g.z[6] = 9.0; // adjacent but below cutoff
        g.build_hierarchy(BUDGET, Some(&cancel)).unwrap();
        let p = Protection::new(&g, 10.0).unwrap();
        let mut out = Vec::new();
        for axis in 0..2 {
            p.row_intervals(axis, 1.5, 0.0, 4.0, 0.25, &mut out, LIMITS, &cancel)
                .unwrap();
            assert_eq!(out.len(), 1);
            assert!((out[0][0] - 0.75).abs() < 1e-10);
            assert!((out[0][1] - 2.25).abs() < 1e-10);
        }
        assert!(
            p.segment_blocked([1.0, 1.0], [1.0, 1.0], 0.0, LIMITS, &cancel)
                .unwrap()
                .0
        );
        assert!(
            p.segment_blocked([0.0, 1.5], [4.0, 1.5], 0.0, LIMITS, &cancel)
                .unwrap()
                .0
        );
        assert!(
            !p.segment_blocked([0.0, 0.0], [0.8, 0.8], 0.25, LIMITS, &cancel)
                .unwrap()
                .0
        );
        assert!(
            p.segment_blocked([0.0, 0.0], [0.8, 0.8], 0.3, LIMITS, &cancel)
                .unwrap()
                .0
        );
        assert!(
            !Protection::new(&g, 10.1)
                .unwrap()
                .segment_blocked([0.0, 1.5], [4.0, 1.5], 1.0, LIMITS, &cancel)
                .unwrap()
                .0
        );
        cancel.store(true, Ordering::Relaxed);
        assert!(
            p.row_intervals(0, 1.5, 0.0, 4.0, 0.25, &mut out, LIMITS, &cancel)
                .is_err()
        );
        assert!(out.is_empty());
        assert!(
            p.segment_blocked([0.0, 1.5], [4.0, 1.5], 1.0, LIMITS, &cancel)
                .is_err()
        );
    }

    #[test]
    fn sloping_triangle_is_not_lost_when_rasterized() {
        use super::super::P;
        let cancel = AtomicBool::new(false);
        let mut g = Grid::new([0.0, 0.0], [4.0, 4.0], 0.5, BUDGET).unwrap();
        g.raster([
            P {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            P {
                x: 4.0,
                y: 0.0,
                z: 4.0,
            },
            P {
                x: 0.0,
                y: 4.0,
                z: 0.0,
            },
        ])
        .unwrap();
        g.build_hierarchy(BUDGET, Some(&cancel)).unwrap();
        let p = Protection::new(&g, 2.5).unwrap();
        // Sample actual points of the projected triangle at/above the cutoff.
        for ix in 25..=40 {
            for iy in 0..=40 - ix {
                let a = [f64::from(ix) / 10.0, f64::from(iy) / 10.0];
                assert!(p.segment_blocked(a, a, 0.0, LIMITS, &cancel).unwrap().0);
            }
        }
        assert!(
            !p.segment_blocked([0.0, 0.0], [1.0, 1.0], 0.0, LIMITS, &cancel)
                .unwrap()
                .0
        );
    }

    #[test]
    fn hierarchy_matches_exhaustive_and_intervals_match_point_checks() {
        let cancel = AtomicBool::new(false);
        let mut g = Grid::new([-2.0, -3.0], [11.0, 8.0], 1.0, BUDGET).unwrap();
        for (i, h) in g.z.iter_mut().enumerate() {
            if (i * 13 + 7) % 17 < 5 {
                *h = (i % 7) as f32;
            }
        }
        g.build_hierarchy(BUDGET, Some(&cancel)).unwrap();
        for z in [0.0, 2.0, 6.0, 7.0] {
            let p = Protection::new(&g, z).unwrap();
            let mut out = Vec::new();
            for i in 0..31 {
                let a = [-3.0 + f64::from(i) * 0.47, -4.0 + f64::from(i % 7) * 1.3];
                let b = [
                    12.0 - f64::from(i % 9) * 1.2,
                    9.0 - f64::from(i % 11) * 0.85,
                ];
                for r in [0.0, 0.37, 1.6] {
                    let effective = p.radius(r, &[a[0], a[1], b[0], b[1]]).unwrap();
                    let expected = (0..g.ny).any(|y| {
                        (0..g.nx).any(|x| {
                            p.high_enough(g.z[y * g.nx + x])
                                && capsule_touches_rect(
                                    a,
                                    b,
                                    effective,
                                    Rect {
                                        lo: [p.edge(0, x), p.edge(1, y)],
                                        hi: [p.edge(0, x + 1), p.edge(1, y + 1)],
                                    },
                                )
                        })
                    });
                    assert_eq!(
                        p.segment_blocked(a, b, r, LIMITS, &cancel).unwrap().0,
                        expected
                    );
                }
            }
            for axis in 0..2 {
                for j in 0..17 {
                    let row = -3.41 + f64::from(j) * 0.79;
                    p.row_intervals(axis, row, -4.0, 13.0, 0.37, &mut out, LIMITS, &cancel)
                        .unwrap();
                    for i in 0..71 {
                        let s = -3.93 + f64::from(i) * 0.237;
                        let xy = if axis == 0 { [s, row] } else { [row, s] };
                        let interval = out.iter().any(|q| q[0] <= s && s <= q[1]);
                        assert_eq!(
                            interval,
                            p.segment_blocked(xy, xy, 0.37, LIMITS, &cancel).unwrap().0
                        );
                    }
                }
            }
        }
        let p = Protection::new(&g, 0.0).unwrap();
        let mut out = vec![[0.0, 1.0]];
        let tiny = Limits {
            max_visits: 0,
            max_intervals: 0,
        };
        assert!(
            p.row_intervals(0, 0.0, -2.0, 11.0, 0.5, &mut out, tiny, &cancel)
                .is_err()
        );
        assert!(out.is_empty());
    }
}
