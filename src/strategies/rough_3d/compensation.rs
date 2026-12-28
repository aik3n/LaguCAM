//! Envolvente conservadora de punta para desbaste con fresa plana.
//! Las alturas de entrada son maximos de CELDAS cerradas, no muestras puntuales.
//! No genera movimientos ni certifica colisiones o accesibilidad desde arriba.

use cam_libre_visor::cam_geometry::zgrid::Grid;
use std::{
    collections::VecDeque,
    mem::size_of,
    sync::atomic::{AtomicBool, Ordering},
};

const EMPTY: f32 = f32::NEG_INFINITY;

#[derive(Clone, Copy, Debug)]
pub(crate) struct Limits {
    /// Memoria adicional de los tres buffers (no incluye el Grid de entrada).
    pub bytes: usize,
    /// Cota de trabajo: elementos de entrada/salida recorridos por las ventanas.
    /// No es tiempo de CPU ni numero exacto de instrucciones.
    pub work: u64,
}

/// Relleno explicito en celdas [izquierda, derecha, abajo, arriba].
/// Las celdas exteriores al STL no contienen objetivo, no significan Z=0.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Spec {
    pub diameter_mm: f64,
    /// Reserva conservadora: se aplica radialmente Y axialmente, una sola vez.
    pub allowance_mm: f64,
    pub padding: [usize; 4],
}

#[derive(Debug)]
pub(crate) struct Envelope {
    /// Origen de la rejilla fuente; el desplazamiento se conserva como entero.
    pub source_origin: [f64; 2],
    pub step_mm: f64,
    pub padding: [usize; 4],
    pub dimensions: [usize; 2],
    /// f32 redondeado hacia arriba; -infinito significa sin objetivo conocido.
    pub upper: Vec<f32>,
    pub accounted_bytes: usize,
    pub work_bound: u64,
}

impl Envelope {
    /// None: fuera del dominio. Some(-infinito): celda sin objetivo.
    pub(crate) fn upper_at(&self, x: usize, y: usize) -> Option<f32> {
        if x >= self.dimensions[0] || y >= self.dimensions[1] {
            return None;
        }
        Some(self.upper[y * self.dimensions[0] + x])
    }
}

fn check(cancel: &AtomicBool) -> Result<(), String> {
    if cancel.load(Ordering::Relaxed) {
        Err("Compensacion 3D cancelada".into())
    } else {
        Ok(())
    }
}

fn add(a: usize, b: usize) -> Result<usize, String> {
    a.checked_add(b).ok_or_else(|| "Dimension o memoria 3D fuera de rango".into())
}

fn mul(a: usize, b: usize) -> Result<usize, String> {
    a.checked_mul(b).ok_or_else(|| "Dimension o memoria 3D fuera de rango".into())
}

// La distancia minima entre dos celdas cerradas es
// step * hypot(max(|dx|-1,0), max(|dy|-1,0)).
// Incluimos contactos tangentes; el margen numerico amplia, nunca erosiona.
fn span_for(dy: usize, max_dx: usize, radius_cells: f64) -> usize {
    let v = dy.saturating_sub(1) as f64;
    let mut lo = 0;
    let mut hi = max_dx;
    while lo < hi {
        let mid = lo + (hi - lo).div_ceil(2);
        let u = mid.saturating_sub(1) as f64;
        if u.hypot(v) <= radius_cells {
            lo = mid;
        } else {
            hi = mid - 1;
        }
    }
    lo
}

fn axial_upper(z: f32, allowance: f64) -> Result<f32, String> {
    if z == EMPTY || allowance == 0.0 {
        return Ok(z);
    }
    let a = f64::from(z);
    let sum = a + allowance;
    // TwoSum: signo del error de redondeo de la suma f64.
    let b_virtual = sum - a;
    let error = (a - (sum - b_virtual)) + (allowance - b_virtual);
    let bound = if error > 0.0 { sum.next_up() } else { sum };
    let mut out = bound as f32;
    if f64::from(out) < bound {
        out = out.next_up();
    }
    if !out.is_finite() {
        return Err("Altura compensada 3D fuera del rango f32".into());
    }
    Ok(out)
}

/// Maximo de una ventana horizontal centrada en cada celda de salida.
/// Cada indice de la fila fuente entra y sale de la cola como maximo una vez.
fn merge_row(
    source: &[f32],
    target: &mut [f32],
    left: usize,
    span: usize,
    queue: &mut VecDeque<usize>,
    cancel: &AtomicBool,
) -> Result<(), String> {
    queue.clear();
    let mut next = 0;
    for (x, out) in target.iter_mut().enumerate() {
        if x % 4096 == 0 {
            check(cancel)?;
        }
        let lo = x.saturating_sub(left.saturating_add(span)).min(source.len());
        let hi = x
            .saturating_add(span)
            .saturating_add(1)
            .saturating_sub(left)
            .min(source.len());
        while queue.front().is_some_and(|&i| i < lo) {
            queue.pop_front();
        }
        next = next.max(lo);
        while next < hi {
            if next % 4096 == 0 {
                check(cancel)?;
            }
            let z = source[next];
            if z != EMPTY {
                while queue.back().is_some_and(|&i| source[i] <= z) {
                    queue.pop_back();
                }
                queue.push_back(next);
            }
            next += 1;
        }
        if let Some(&i) = queue.front() {
            *out = (*out).max(source[i]);
        }
    }
    Ok(())
}

/// Entrada de produccion prevista: rejilla inmutable de geometria compartida.
/// Todavia se compila unicamente como nucleo de regresion aislado.
pub(crate) fn from_grid(
    grid: &Grid,
    spec: Spec,
    limits: Limits,
    cancel: &AtomicBool,
) -> Result<Envelope, String> {
    compensate(
        grid.origin(),
        grid.step(),
        grid.dimensions(),
        grid.upper_cells(),
        spec,
        limits,
        cancel,
    )
}

pub(crate) fn compensate(
    origin: [f64; 2],
    step: f64,
    [nx, ny]: [usize; 2],
    source: &[f32],
    spec: Spec,
    limits: Limits,
    cancel: &AtomicBool,
) -> Result<Envelope, String> {
    check(cancel)?;
    if nx == 0
        || ny == 0
        || mul(nx, ny)? != source.len()
        || !step.is_finite()
        || step <= 0.0
        || origin.iter().any(|v| !v.is_finite())
        || !spec.diameter_mm.is_finite()
        || spec.diameter_mm <= 0.0
        || !spec.allowance_mm.is_finite()
        || spec.allowance_mm < 0.0
    {
        return Err("Entradas de compensacion 3D invalidas".into());
    }
    let [left, right, bottom, top] = spec.padding;
    let w = add(add(nx, left)?, right)?;
    let h = add(add(ny, bottom)?, top)?;
    // Con indices hasta u32::MAX las diferencias enteras son exactas en f64.
    if w > u32::MAX as usize || h > u32::MAX as usize {
        return Err("Dimensiones de compensacion 3D fuera de rango".into());
    }
    for (o, n, pad) in [(origin[0], w, left), (origin[1], h, bottom)] {
        let lo = o - pad as f64 * step;
        let hi = o + (n - pad) as f64 * step;
        if !lo.is_finite() || !hi.is_finite() || lo + step <= lo || hi - step >= hi {
            return Err("Coordenadas de compensacion 3D no representables".into());
        }
    }
    let r = spec.diameter_mm * 0.5;
    let radius = (r + spec.allowance_mm).next_up();
    let radius_cells = (radius / step).next_up().next_up();
    if r <= 0.0 || !radius_cells.is_finite() {
        return Err("Radio de compensacion 3D fuera de rango".into());
    }
    let reach_y = (radius_cells.floor() as usize).saturating_add(1).min(h - 1);
    let count = mul(w, h)?;
    let spans_len = add(reach_y, 1)?;
    let bytes = add(
        add(mul(count, size_of::<f32>())?, mul(nx, size_of::<usize>())?)?,
        mul(spans_len, size_of::<usize>())?,
    )?;
    if bytes > limits.bytes || bytes > isize::MAX as usize {
        return Err(format!("Compensacion 3D requiere {bytes} bytes; presupuesto {}", limits.bytes));
    }
    let row_range = |y: usize| {
        let lo = y.saturating_sub(bottom.saturating_add(reach_y)).min(ny);
        let hi = y
            .saturating_add(reach_y)
            .saturating_add(1)
            .saturating_sub(bottom)
            .min(ny);
        lo..hi
    };
    // Presupuesto previo: cada ventana examina a lo sumo nx + w elementos.
    // Incluye lectura de fuente, escritura inicial/final y tabla de semianchos.
    let mut windows = 0usize;
    for y in 0..h {
        if y % 4096 == 0 {
            check(cancel)?;
        }
        windows = add(windows, row_range(y).len())?;
    }
    let work = add(
        add(mul(windows, add(nx, w)?)?, add(source.len(), mul(count, 2)?)?)?,
        mul(spans_len, 33)?,
    )?;
    let work_bound = u64::try_from(work).map_err(|_| "Trabajo 3D fuera de rango")?;
    if work_bound > limits.work {
        return Err(format!("Compensacion 3D requiere {work_bound} unidades de trabajo; presupuesto {}", limits.work));
    }
    for block in source.chunks(4096) {
        check(cancel)?;
        if block.iter().any(|&v| v != EMPTY && !v.is_finite()) {
            return Err("Altura de entrada 3D invalida".into());
        }
    }
    let mut spans = Vec::new();
    spans.try_reserve_exact(spans_len).map_err(|_| "Memoria insuficiente para kernel 3D")?;
    for dy in 0..=reach_y {
        if dy % 4096 == 0 {
            check(cancel)?;
        }
        spans.push(span_for(dy, w - 1, radius_cells));
    }
    let mut upper = Vec::new();
    upper.try_reserve_exact(count).map_err(|_| "Memoria insuficiente para envolvente 3D")?;
    // Inicializacion por bloques para mantener cancelacion aun en mapas grandes.
    while upper.len() < count {
        check(cancel)?;
        upper.resize(upper.len().saturating_add(4096).min(count), EMPTY);
    }
    let mut queue = VecDeque::new();
    queue.try_reserve_exact(nx).map_err(|_| "Memoria insuficiente para ventana 3D")?;
    let accounted_bytes = add(
        add(mul(upper.capacity(), size_of::<f32>())?, mul(queue.capacity(), size_of::<usize>())?)?,
        mul(spans.capacity(), size_of::<usize>())?,
    )?;
    if accounted_bytes > limits.bytes {
        return Err("Capacidad real de buffers 3D excede el presupuesto".into());
    }
    for (y, row) in upper.chunks_exact_mut(w).enumerate() {
        check(cancel)?;
        for sy in row_range(y) {
            let dy = y.abs_diff(sy + bottom);
            merge_row(&source[sy * nx..(sy + 1) * nx], row, left, spans[dy], &mut queue, cancel)?;
        }
        for block in row.chunks_mut(4096) {
            check(cancel)?;
            for z in block {
                *z = axial_upper(*z, spec.allowance_mm)?;
            }
        }
    }
    check(cancel)?;
    Ok(Envelope {
        source_origin: origin,
        step_mm: step,
        padding: spec.padding,
        dimensions: [w, h],
        upper,
        accounted_bytes,
        work_bound,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const LIMITS: Limits = Limits { bytes: 256 * 1024 * 1024, work: 4_000_000_000 };

    fn spec(diameter_mm: f64, allowance_mm: f64, padding: [usize; 4]) -> Spec {
        Spec { diameter_mm, allowance_mm, padding }
    }

    // Referencia exhaustiva independiente: distancia euclidea entre rectangulos
    // cerrados; fixtures con cotas y reservas exactamente representables.
    fn reference(source: &[f32], [nx, ny]: [usize; 2], step: f64, p: Spec) -> Vec<f32> {
        let [l, r, b, t] = p.padding;
        let (w, h) = (nx + l + r, ny + b + t);
        let radius = p.diameter_mm / 2.0 + p.allowance_mm;
        let mut out = vec![EMPTY; w * h];
        for y in 0..h {
            for x in 0..w {
                for sy in 0..ny {
                    for sx in 0..nx {
                        let dx = x.abs_diff(sx + l).saturating_sub(1) as f64 * step;
                        let dy = y.abs_diff(sy + b).saturating_sub(1) as f64 * step;
                        if dx * dx + dy * dy <= radius * radius + 1e-12 {
                            out[y * w + x] = out[y * w + x].max(source[sy * nx + sx]);
                        }
                    }
                }
                if out[y * w + x] != EMPTY {
                    out[y * w + x] += p.allowance_mm as f32;
                }
            }
        }
        out
    }

    #[test]
    fn rough_3d_matches_exhaustive_on_asymmetric_maps_and_padding() {
        let cancel = AtomicBool::new(false);
        for [nx, ny] in [[1, 1], [1, 6], [7, 1], [4, 7], [8, 5]] {
            let source: Vec<f32> = (0..nx * ny)
                .map(|i| if i % 5 == 3 { EMPTY } else { ((i * 13 % 19) as f32 - 10.0) * 0.5 })
                .collect();
            for step in [0.125, 0.5, 1.0] {
                for p in [spec(0.125, 0.0, [0; 4]), spec(1.0, 0.25, [3, 0, 1, 4]), spec(3.0, 0.0, [2, 4, 0, 1]), spec(20.0, 0.5, [1; 4])] {
                    let map = compensate([-12.0, 5.0], step, [nx, ny], &source, p, LIMITS, &cancel).unwrap();
                    assert_eq!(map.upper, reference(&source, [nx, ny], step, p));
                    assert_eq!(map.source_origin, [-12.0, 5.0]);
                    assert_eq!(map.step_mm, step);
                    assert_eq!(map.padding, p.padding);
                    assert!(map.accounted_bytes <= LIMITS.bytes && map.work_bound <= LIMITS.work);
                }
            }
        }
    }

    #[test]
    fn rough_3d_keeps_tangencies_and_does_not_invent_background() {
        let cancel = AtomicBool::new(false);
        let map = compensate([0.0; 2], 1.0, [1, 1], &[9.0], spec(2.0, 0.0, [3; 4]), LIMITS, &cancel).unwrap();
        assert_eq!(map.dimensions, [7, 7]);
        assert_eq!(map.upper_at(5, 4), Some(9.0)); // contacto tangente
        assert_eq!(map.upper_at(5, 5), Some(EMPTY)); // esquina fuera del disco
        assert_eq!(map.upper_at(0, 0), Some(EMPTY));
        assert_eq!(map.upper_at(7, 3), None);
        let empty = compensate([0.0; 2], 1.0, [1, 1], &[EMPTY], spec(2.0, 0.5, [1; 4]), LIMITS, &cancel).unwrap();
        assert!(empty.upper.iter().all(|&z| z == EMPTY));
    }

    #[test]
    fn rough_3d_axial_rounding_never_reduces_the_allowance() {
        for z in [-100.0f32, -0.5, 0.0, 1.0, 1e20] {
            for a in [1e-12, 0.1, 0.5, 2.0] {
                let result = axial_upper(z, a).unwrap();
                assert!(f64::from(result) >= f64::from(z) + a);
            }
        }
        assert_eq!(axial_upper(1.0, 1e-30).unwrap(), 1.0f32.next_up());
        assert_eq!(axial_upper(-1.0, 0.0).unwrap(), -1.0);
        assert!(axial_upper(f32::MAX, f64::from(f32::MAX)).is_err());
    }

    #[test]
    fn rough_3d_refuses_invalid_budget_overflow_and_cancelled_inputs() {
        let cancel = AtomicBool::new(false);
        let p = spec(2.0, 0.0, [1; 4]);
        for s in [f32::NAN, f32::INFINITY] {
            assert!(compensate([0.0; 2], 1.0, [1, 1], &[s], p, LIMITS, &cancel).is_err());
        }
        for bad in [spec(0.0, 0.0, [0; 4]), spec(1.0, -0.1, [0; 4]), spec(1.0, 0.0, [usize::MAX, 1, 0, 0])] {
            assert!(compensate([0.0; 2], 1.0, [1, 1], &[1.0], bad, LIMITS, &cancel).is_err());
        }
        assert!(compensate([0.0; 2], 1.0, [2, 1], &[1.0], p, LIMITS, &cancel).is_err());
        assert!(compensate([0.0; 2], 0.0, [1, 1], &[1.0], p, LIMITS, &cancel).is_err());
        for limits in [Limits { bytes: 1, ..LIMITS }, Limits { work: 1, ..LIMITS }] {
            assert!(compensate([0.0; 2], 1.0, [1, 1], &[1.0], p, limits, &cancel).is_err());
        }
        cancel.store(true, Ordering::Relaxed);
        assert!(compensate([0.0; 2], 1.0, [1, 1], &[1.0], p, LIMITS, &cancel).is_err());
    }

    #[test]
    fn rough_3d_uses_real_stl_cell_maxima_including_a_vertical_spike() {
        use cam_libre_visor::cam_geometry::zgrid::GridSource;
        use std::{fs, path::PathBuf};
        struct Temp(PathBuf);
        impl Drop for Temp {
            fn drop(&mut self) { let _ = fs::remove_file(&self.0); }
        }
        let temp = Temp(std::env::temp_dir().join(format!("lagucam-rough3d-{}.stl", uuid::Uuid::new_v4())));
        let triangles = [
            [[0.0f32, 0.0, 1.0], [4.0, 0.0, 1.0], [0.0, 4.0, 1.0]],
            [[1.125, 1.125, 1.0], [1.125, 1.125, 9.0], [1.125, 1.25, 1.0]],
        ];
        let mut data = vec![0u8; 80];
        data.extend_from_slice(&(triangles.len() as u32).to_le_bytes());
        for tri in triangles {
            data.extend_from_slice(&[0; 12]);
            for p in tri { for v in p { data.extend_from_slice(&v.to_le_bytes()); } }
            data.extend_from_slice(&[0; 2]);
        }
        fs::write(&temp.0, data).unwrap();
        let cancel = AtomicBool::new(false);
        let grid = GridSource::open(&temp.0, 0.5, 1024 * 1024, None, &cancel).unwrap();
        assert_eq!(grid.grid().dimensions(), [8, 8]);
        assert_eq!(grid.grid().upper_cells()[2 * 8 + 2], 9.0);
        let p = spec(1.0, 0.25, [3; 4]);
        let result = from_grid(grid.grid(), p, LIMITS, &cancel).unwrap();
        assert_eq!(result.upper, reference(grid.grid().upper_cells(), [8, 8], 0.5, p));
        assert_eq!(result.upper_at(5, 5), Some(9.25));
        assert_eq!(result.upper_at(0, 0), Some(EMPTY));
        grid.check_source().unwrap();
    }

    #[test]
    #[ignore = "medicion manual release, sin umbral de tiempo dependiente del PC"]
    fn rough_3d_benchmark_200mm() {
        let cancel = AtomicBool::new(false);
        for step in [0.5f64, 0.25, 0.1, 0.05] {
            let n = (200.0 / step).round() as usize;
            let source: Vec<f32> = (0..n * n).map(|i| {
                let x = (i % n) as f64 * step;
                let y = (i / n) as f64 * step;
                (20.0 + 8.0 * (x * 0.04).sin() * (y * 0.05).cos()) as f32
            }).collect();
            let p = spec(6.0, 0.5, [0; 4]);
            let start = std::time::Instant::now();
            let map = compensate([0.0; 2], step, [n, n], &source, p, Limits { work: u64::MAX, ..LIMITS }, &cancel).unwrap();
            println!("[ROUGH_3D] step={step} cells={} bytes={} work_bound={} elapsed_s={:.6} center={:?}", map.upper.len(), map.accounted_bytes, map.work_bound, start.elapsed().as_secs_f64(), map.upper_at(n / 2, n / 2));
        }
    }
}
