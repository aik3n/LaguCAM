//! Aproximacion interior del barrido plano de un segmento XY.
//! El casco convexo de dos discos inscritos se rasteriza en rectangulos
//! enteros contenidos en el casco. No se usa un offset redondeado exterior.
use super::polygons::{MAX_COORD, MAX_VERTICES, PolygonFrame, PolygonSet, SCALE};
use std::sync::atomic::{AtomicBool, Ordering};

const SIDES: usize = 64;
type Point = [i64; 2];

fn check(cancelled: &AtomicBool) -> Result<(), String> {
    if cancelled.load(Ordering::Relaxed) {
        Err("Calculo cancelado".into())
    } else {
        Ok(())
    }
}

fn cross(a: Point, b: Point, c: Point) -> i128 {
    i128::from(b[0] - a[0]) * i128::from(c[1] - a[1])
        - i128::from(b[1] - a[1]) * i128::from(c[0] - a[0])
}

fn hull(mut points: Vec<Point>) -> Vec<Point> {
    points.sort_unstable();
    points.dedup();
    let mut lower = Vec::new();
    let mut upper = Vec::new();
    for &p in &points {
        while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], p) <= 0 {
            lower.pop();
        }
        lower.push(p);
    }
    for &p in points.iter().rev() {
        while upper.len() >= 2 && cross(upper[upper.len() - 2], upper[upper.len() - 1], p) <= 0 {
            upper.pop();
        }
        upper.push(p);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

// Interseccion horizontal del casco convexo. Redondeo hacia dentro exacto
// en aritmetica entera: ceil(izquierda), floor(derecha).
fn section(poly: &[Point], y: i64) -> Result<(i64, i64), String> {
    let mut lo = i64::MAX;
    let mut hi = i64::MIN;
    for (&a, &b) in poly.iter().zip(poly.iter().cycle().skip(1)) {
        let (a, b) = if a[1] <= b[1] { (a, b) } else { (b, a) };
        if y < a[1] || y > b[1] {
            continue;
        }
        if a[1] == b[1] {
            lo = lo.min(a[0].min(b[0]));
            hi = hi.max(a[0].max(b[0]));
        } else {
            let d = i128::from(b[1] - a[1]);
            let n = i128::from(a[0]) * d + i128::from(b[0] - a[0]) * i128::from(y - a[1]);
            let floor = n.div_euclid(d);
            let ceil = floor + if n.rem_euclid(d) != 0 { 1 } else { 0 };
            lo = lo.min(ceil as i64);
            hi = hi.max(floor as i64);
        }
    }
    if lo == i64::MAX || hi == i64::MIN {
        return Err("Seccion de barrido invalida".into());
    }
    Ok((lo, hi))
}

/// Radio nominal (sin sobrematerial), paso maximo de banda en mm. La
/// aproximacion queda dentro de la capsula, no cubre toda su area. La
/// verificacion de la trayectoria contra el objetivo es responsabilidad del CAM.
pub(super) fn flat_segment(
    frame: PolygonFrame,
    from: [f64; 2],
    to: [f64; 2],
    radius: f64,
    max_strip: f64,
    limit: usize,
    cancelled: &AtomicBool,
) -> Result<PolygonSet, String> {
    check(cancelled)?;
    let limit = limit.min(MAX_VERTICES);
    let r = radius * SCALE;
    let step = (max_strip * SCALE).floor();
    if !r.is_finite()
        || r <= 5.0
        || r > (MAX_COORD / 4) as f64
        || !step.is_finite()
        || step < 1.0
        || step > MAX_COORD as f64
    {
        return Err("Radio o resolucion de barrido fuera de rango".into());
    }
    // Margen de cuatro unidades: cubre redondeo de centro y de vertice
    // (cada uno <= sqrt(2)/2 unidades), y error numerico ordinario.
    let inner = r - 4.0;
    let mut points = Vec::with_capacity(2 * SIDES);
    for center in [from, to] {
        let x = frame.encode_axis(0, center[0])?;
        let y = frame.encode_axis(1, center[1])?;
        for i in 0..SIDES {
            let a = std::f64::consts::TAU * i as f64 / SIDES as f64;
            let (s, c) = a.sin_cos();
            let dx = (inner * c).round() as i64;
            let dy = (inner * s).round() as i64;
            // Comprobacion adicional del margen respecto al centro cuantizado.
            if (dx as f64).hypot(dy as f64) > r - 2.0 {
                return Err("Vertice de barrido fuera de envolvente interior".into());
            }
            let p = [x + dx, y + dy];
            if p.iter().any(|v| v.abs() > MAX_COORD) {
                return Err("Barrido fuera del dominio vectorial".into());
            }
            points.push(p);
        }
    }
    let mut poly = hull(points);
    if poly.len() < 3 {
        return Err("Barrido degenerado".into());
    }
    let span = |axis: usize| {
        poly.iter().map(|p| p[axis]).max().unwrap() - poly.iter().map(|p| p[axis]).min().unwrap()
    };
    // Menos bandas si recorremos la dimension menor; no cambia el contrato.
    let swap = span(1) > span(0);
    if swap {
        for p in &mut poly {
            p.swap(0, 1);
        }
    }
    let mut y = poly.iter().map(|p| p[1]).min().unwrap();
    let ymax = poly.iter().map(|p| p[1]).max().unwrap();
    let step = step as i64;
    let count = usize::try_from((ymax - y + step - 1) / step)
        .map_err(|_| "Numero de bandas fuera de rango")?;
    if count.checked_mul(4).is_none_or(|n| n > limit) {
        return Err("Limite de bandas de barrido excedido".into());
    }
    let mut rects: Vec<[i64; 4]> = Vec::new();
    rects.try_reserve_exact(count).map_err(|e| e.to_string())?;
    let mut a = section(&poly, y)?;
    while y < ymax {
        check(cancelled)?;
        let next = (y + step).min(ymax);
        let b = section(&poly, next)?;
        let (lo, hi) = (a.0.max(b.0), a.1.min(b.1));
        // Las cuatro esquinas estan en el casco convexo: todo el rectangulo tambien.
        if lo < hi {
            let rect = if swap {
                [y, lo, next, hi]
            } else {
                [lo, y, hi, next]
            };
            rects.push(rect);
        }
        y = next;
        a = b;
    }
    PolygonSet::from_integer_rectangles(frame, &rects, limit, cancelled)
}

#[cfg(test)]
mod tests {
    use super::*;
    const LIMIT: usize = 100_000;

    fn dist(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
        let d = [b[0] - a[0], b[1] - a[1]];
        let l2 = d[0] * d[0] + d[1] * d[1];
        let t = if l2 == 0.0 {
            0.0
        } else {
            (((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / l2).clamp(0.0, 1.0)
        };
        (p[0] - a[0] - t * d[0]).hypot(p[1] - a[1] - t * d[1])
    }

    #[test]
    fn d6_sweep_inner_capsules_and_disks() {
        let cancel = AtomicBool::new(false);
        let frame = PolygonFrame::new([-12.34567, 25.67891]).unwrap();
        for (a, b) in [
            ([1.12345, 2.56789], [9.98765, 2.56789]),
            ([1.0, 2.0], [1.0, 10.0]),
            ([1.0, 2.0], [9.0, 10.0]),
            ([2.1, 3.2], [-1.3, 9.8]),
            ([3.0, 4.0], [3.0, 4.0]),
        ] {
            let p = flat_segment(frame, a, b, 1.0, 0.02, LIMIT, &cancel).unwrap();
            assert!(p.is_orthogonal());
            assert_eq!(
                p,
                flat_segment(frame, a, b, 1.0, 0.02, LIMIT, &cancel).unwrap()
            );
            let exact = 2.0 * (b[0] - a[0]).hypot(b[1] - a[1]) + std::f64::consts::PI;
            assert!(p.area_mm2() <= exact + 1e-8 && p.area_mm2() > exact * 0.94);
            for v in p.paths().iter().flatten() {
                assert!(dist(frame.decode(*v), a, b) <= 1.0);
            }
        }
        assert_eq!(section(&[[-3, 0], [1, 0], [0, 2]], 1).unwrap(), (-1, 0));
    }

    #[test]
    fn d6_sweep_invalid_inputs_and_limits() {
        let cancel = AtomicBool::new(false);
        let f = PolygonFrame::new([0.0; 2]).unwrap();
        for r in [0.0, -1.0, f64::NAN, f64::INFINITY, 0.00001] {
            assert!(flat_segment(f, [0.0; 2], [1.0; 2], r, 0.02, LIMIT, &cancel).is_err());
        }
        assert!(flat_segment(f, [f64::NAN, 0.0], [1.0; 2], 1.0, 0.02, LIMIT, &cancel).is_err());
        assert!(flat_segment(f, [0.0; 2], [1.0; 2], 1.0, 0.0, LIMIT, &cancel).is_err());
        assert!(flat_segment(f, [0.0; 2], [1.0; 2], 1.0, 0.02, 3, &cancel).is_err());
        cancel.store(true, Ordering::Relaxed);
        assert!(flat_segment(f, [0.0; 2], [1.0; 2], 1.0, 0.02, LIMIT, &cancel).is_err());
    }
}
