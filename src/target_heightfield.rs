//! Superficie objetivo 2,5D: maximo Z de las intersecciones verticales con el STL.
//! Muestras puntuales en la rejilla real del material, no maximos por celda CAM.
//! Sin fresa, sobrematerial, origen CNC, malla de visualizacion ni movimientos NC.

use crate::cam_geometry::Vec3;
use crate::cam_geometry::stl::{GeometryAffine, open_read_protected, stl_triangle_affine};
use crate::material_sim::StockBox;
use crate::sparse_material::SparseMaterial;
use std::io::{BufReader, Read};
use std::ops::Range;
use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

const READ_BUFFER_BYTES: usize = 64 * 1024;

/// Identidad fisica de la rejilla de simulacion. No reconstruirla a partir
/// del paso nominal: SparseMaterial ajusta cada eje de forma independiente.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TargetGrid {
    stock: StockBox,
    cells: [usize; 2],
    spacing: [f64; 2],
}

impl TargetGrid {
    pub fn from_material(material: &SparseMaterial) -> Self {
        Self {
            stock: material.stock(),
            cells: material.cells(),
            spacing: material.spacing_mm(),
        }
    }

    pub fn stock(self) -> StockBox {
        self.stock
    }

    pub fn cells(self) -> [usize; 2] {
        self.cells
    }

    pub fn spacing_mm(self) -> [f64; 2] {
        self.spacing
    }

    /// Mismas coordenadas fisicas que el barrido de SparseMaterial.
    pub fn sample_xy_mm(self, ix: usize, iy: usize) -> Option<[f64; 2]> {
        if ix >= self.cells[0] || iy >= self.cells[1] {
            return None;
        }
        Some([self.sample(0, ix), self.sample(1, iy)])
    }

    fn sample(self, axis: usize, i: usize) -> f64 {
        self.stock.min_mm[axis] + i as f64 * self.spacing[axis]
    }

    // Mantener los calculos en un marco local sin cambiar las posiciones
    // fisicas (incluido su redondeo f64) que utiliza el simulador.
    fn local_sample(self, axis: usize, i: usize) -> f64 {
        self.sample(axis, i) - self.stock.min_mm[axis]
    }

    fn count(self) -> Result<usize, String> {
        self.stock.validate()?;
        for axis in 0..2 {
            if self.cells[axis] < 2
                || !self.spacing[axis].is_finite()
                || self.spacing[axis] <= 0.0
                || self.sample(axis, 1) <= self.sample(axis, 0)
                || !self.sample(axis, self.cells[axis] - 1).is_finite()
                || !self.local_sample(axis, self.cells[axis] - 1).is_finite()
                || self.sample(axis, self.cells[axis] - 1)
                    <= self.sample(axis, self.cells[axis] - 2)
            {
                return Err("Rejilla objetivo no representable en coordenadas f64".into());
            }
        }
        self.cells[0]
            .checked_mul(self.cells[1])
            .ok_or_else(|| "Dimensiones del mapa objetivo fuera de rango".into())
    }

    /// Incluye alturas f32 y buffer fijo de lectura STL (no el material existente).
    pub fn required_build_bytes(self) -> Result<usize, String> {
        self.count()?
            .checked_mul(std::mem::size_of::<f32>())
            .and_then(|n| n.checked_add(READ_BUFFER_BYTES))
            .ok_or_else(|| "Memoria del mapa objetivo fuera de rango".into())
    }

    // Buscar indices en las coordenadas reales de muestra. No expandir el
    // triangulo por una celda ni usar un epsilon geometrico de cobertura.
    fn sample_range(self, axis: usize, lo: f64, hi: f64) -> Range<usize> {
        let n = self.cells[axis];
        if hi < self.local_sample(axis, 0) || lo > self.local_sample(axis, n - 1) {
            return 0..0;
        }
        let bound = |v: f64, upper: bool| {
            let (mut a, mut b) = (0, n);
            while a < b {
                let m = a + (b - a) / 2;
                let s = self.local_sample(axis, m);
                if s < v || (upper && s == v) {
                    a = m + 1;
                } else {
                    b = m;
                }
            }
            a
        };
        bound(lo, false)..bound(hi, true)
    }
}

/// Mapa inmutable una vez publicado. f32 relativo al fondo del bruto, igual
/// que el material disperso. NEG_INFINITY es exclusivamente falta de objetivo;
/// se conservan cotas superiores e inferiores a los limites del bruto.
#[derive(Debug)]
pub struct TargetHeightfield {
    grid: TargetGrid,
    relative_z: Vec<f32>,
}

fn check_cancel(cancel: &AtomicBool) -> Result<(), String> {
    if cancel.load(Ordering::Relaxed) {
        Err("Calculo del mapa objetivo cancelado".into())
    } else {
        Ok(())
    }
}

// Interpolacion acotada al segmento. El llamante valida las diferencias.
fn lerp(a: f64, b: f64, t: f64) -> f64 {
    if t == 0.0 {
        a
    } else if t == 1.0 {
        b
    } else {
        t.mul_add(b - a, a).clamp(a.min(b), a.max(b))
    }
}

impl TargetHeightfield {
    fn empty(grid: TargetGrid, budget_bytes: usize) -> Result<Self, String> {
        let required = grid.required_build_bytes()?;
        if required > budget_bytes {
            return Err(format!(
                "Mapa objetivo requiere {required} bytes; presupuesto {budget_bytes}"
            ));
        }
        let count = grid.count()?;
        let mut relative_z = Vec::new();
        relative_z
            .try_reserve_exact(count)
            .map_err(|_| "Memoria insuficiente para mapa objetivo")?;
        if relative_z
            .capacity()
            .checked_mul(4)
            .and_then(|n| n.checked_add(READ_BUFFER_BYTES))
            .is_none_or(|n| n > budget_bytes)
        {
            return Err("Presupuesto de mapa objetivo excedido".into());
        }
        relative_z.resize(count, f32::NEG_INFINITY);
        Ok(Self { grid, relative_z })
    }

    /// Lee el STL binario original en una pasada, con la misma transformacion
    /// fisica que CAM. En Windows reutiliza la apertura protegida del BVH.
    /// No publica una rejilla parcial ni retiene los triangulos en memoria.
    /// El presupuesto es adicional al Heightfield y demas memoria ya retenida.
    /// El progreso cuenta triangulos; el total se publica solo al completar.
    pub fn from_stl(
        path: &Path,
        affine: Option<GeometryAffine>,
        grid: TargetGrid,
        budget_bytes: usize,
        cancel: &AtomicBool,
        progress: &AtomicUsize,
    ) -> Result<Self, String> {
        progress.store(0, Ordering::Relaxed);
        check_cancel(cancel)?;
        if affine.is_some_and(|a| !a.is_finite()) {
            return Err("Transformacion del STL objetivo no valida".into());
        }
        let required = grid.required_build_bytes()?;
        if required > budget_bytes {
            return Err(format!(
                "Mapa objetivo requiere {required} bytes; presupuesto {budget_bytes}"
            ));
        }
        let file = open_read_protected(path).map_err(|e| e.to_string())?;
        let meta = file.metadata().map_err(|e| e.to_string())?;
        let modified = meta.modified().map_err(|e| e.to_string())?;
        let mut reader = BufReader::with_capacity(READ_BUFFER_BYTES, file);
        let mut header = [0u8; 84];
        reader.read_exact(&mut header).map_err(|e| e.to_string())?;
        let count = u32::from_le_bytes(header[80..84].try_into().unwrap()) as usize;
        if count == 0 || meta.len() != 84 + count as u64 * 50 {
            return Err("STL binario objetivo invalido".into());
        }
        let mut result = Self::empty(grid, budget_bytes)?;
        let mut record = [0u8; 50];
        for i in 0..count {
            if i % 4096 == 0 {
                check_cancel(cancel)?;
                progress.store(i, Ordering::Relaxed);
            }
            reader.read_exact(&mut record).map_err(|e| e.to_string())?;
            let triangle = stl_triangle_affine(&record, affine)
                .map_err(|e| format!("Triangulo objetivo {}: {e:?}", i + 1))?;
            result.raster_triangle(triangle, cancel)?;
        }
        // Metadata no es una huella criptografica del contenido. En sistemas
        // sin bloqueo de escritura detecta cambios normales de tamano/fecha.
        for after in [reader.get_ref().metadata(), std::fs::metadata(path)] {
            let after = after.map_err(|e| e.to_string())?;
            if after.len() != meta.len() || after.modified().map_err(|e| e.to_string())? != modified
            {
                return Err("STL objetivo cambiado durante el calculo".into());
            }
        }
        check_cancel(cancel)?;
        progress.store(count, Ordering::Relaxed);
        Ok(result)
    }

    pub fn grid(&self) -> TargetGrid {
        self.grid
    }

    pub fn allocated_bytes(&self) -> usize {
        self.relative_z.capacity() * std::mem::size_of::<f32>()
    }

    /// None distingue una muestra sin superficie objetivo de una altura cero.
    pub fn relative_z_at(&self, ix: usize, iy: usize) -> Option<f32> {
        if ix >= self.grid.cells[0] || iy >= self.grid.cells[1] {
            return None;
        }
        let z = self.relative_z[iy * self.grid.cells[0] + ix];
        z.is_finite().then_some(z)
    }

    pub fn height_at(&self, ix: usize, iy: usize) -> Option<f64> {
        self.relative_z_at(ix, iy)
            .map(|z| self.grid.stock.min_mm[2] + f64::from(z))
    }

    fn raster_triangle(&mut self, triangle: [Vec3; 3], cancel: &AtomicBool) -> Result<(), String> {
        let min = self.grid.stock.min_mm;
        let p = triangle.map(|v| [v.x - min[0], v.y - min[1], v.z - min[2]]);
        if !p.iter().flatten().all(|v| v.is_finite()) {
            return Err("Coordenadas relativas del objetivo fuera de rango".into());
        }
        let extrema = |axis: usize| {
            let (a, b, c) = (p[0][axis], p[1][axis], p[2][axis]);
            (a.min(b).min(c), a.max(b).max(c))
        };
        let (xmin, xmax) = extrema(0);
        let (ymin, ymax) = extrema(1);
        if self.grid.sample_range(0, xmin, xmax).is_empty() {
            return Ok(());
        }
        let rows = self.grid.sample_range(1, ymin, ymax);
        if rows.is_empty() {
            return Ok(());
        }
        for axis in 0..3 {
            let (lo, hi) = extrema(axis);
            if !(hi - lo).is_finite() {
                return Err("Extension de triangulo objetivo fuera de rango".into());
            }
        }
        for iy in rows {
            check_cancel(cancel)?;
            let y = self.grid.local_sample(1, iy);
            // Interseccion de triangulo cerrado con el plano Y=y. En caso
            // normal son dos puntos XZ; si el triangulo esta en el plano,
            // se conservan los tres vertices para cubrir la proyeccion vertical.
            let mut section = [[0.0; 2]; 3];
            let mut n = 0;
            for i in 0..3 {
                let mut a = p[i];
                let mut b = p[(i + 1) % 3];
                if a[1] == y {
                    section[n] = [a[0], a[2]];
                    n += 1;
                }
                // Orden canonico por Y: una arista compartida da la misma
                // interseccion al invertir la orientacion del triangulo.
                if a[1] > b[1] {
                    std::mem::swap(&mut a, &mut b);
                }
                if a[1] < y && y < b[1] {
                    let t = (y - a[1]) / (b[1] - a[1]);
                    section[n] = [lerp(a[0], b[0], t), lerp(a[2], b[2], t)];
                    n += 1;
                }
            }
            match n {
                0 => {}
                1 => self.raster_section(iy, section[0], section[0], cancel)?,
                2 => self.raster_section(iy, section[0], section[1], cancel)?,
                3 => {
                    // En una seccion triangular, el maximo Z esta en una arista.
                    for i in 0..3 {
                        self.raster_section(iy, section[i], section[(i + 1) % 3], cancel)?;
                    }
                }
                _ => unreachable!("Interseccion de un triangulo con un plano"),
            }
        }
        Ok(())
    }

    fn raster_section(
        &mut self,
        iy: usize,
        mut a: [f64; 2],
        mut b: [f64; 2],
        cancel: &AtomicBool,
    ) -> Result<(), String> {
        if a[0] > b[0] {
            std::mem::swap(&mut a, &mut b);
        }
        let columns = self.grid.sample_range(0, a[0], b[0]);
        for ix in columns {
            if ix % 1024 == 0 {
                check_cancel(cancel)?;
            }
            let x = self.grid.local_sample(0, ix);
            let z = if a[0] == b[0] {
                a[1].max(b[1])
            } else {
                lerp(a[1], b[1], (x - a[0]) / (b[0] - a[0]))
            };
            let mut h = z as f32;
            if !h.is_finite() {
                return Err("Altura objetivo fuera del rango f32 relativo".into());
            }
            if h == 0.0 {
                h = 0.0;
            }
            let cell = &mut self.relative_z[iy * self.grid.cells[0] + ix];
            *cell = (*cell).max(h);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::material_sim::{CutterShape, CutterSpec};
    use crate::sparse_material::SparseConfig;
    use std::fs;

    const BUDGET: usize = 1024 * 1024;

    fn grid(min: [f64; 3], size: [f64; 3], step: f64) -> TargetGrid {
        let material = SparseMaterial::new(SparseConfig {
            stock: StockBox {
                min_mm: min,
                size_mm: size,
            },
            cutter: CutterSpec {
                shape: CutterShape::Flat,
                diameter_mm: 2.0,
                cutting_length_mm: 10.0,
            },
            spacing_mm: step,
            checkpoint_every: 1,
            max_checkpoints: 1,
            height_budget_mib: 1,
        })
        .unwrap();
        TargetGrid::from_material(&material)
    }

    fn triangle(p: [[f64; 3]; 3]) -> [Vec3; 3] {
        p.map(|v| Vec3 {
            x: v[0],
            y: v[1],
            z: v[2],
        })
    }

    fn raster(g: TargetGrid, triangles: &[[[f64; 3]; 3]]) -> TargetHeightfield {
        let mut map = TargetHeightfield::empty(g, BUDGET).unwrap();
        for &t in triangles {
            map.raster_triangle(triangle(t), &AtomicBool::new(false))
                .unwrap();
        }
        map
    }

    #[test]
    fn uses_actual_anisotropic_material_grid_and_point_heights() {
        let g = grid([10.0, -4.0, 100.0], [3.0, 2.0, 8.0], 0.8);
        assert_eq!(g.cells(), [5, 4]);
        assert_eq!(g.spacing_mm(), [0.75, 2.0 / 3.0]);
        let map = raster(
            g,
            &[
                [
                    [10.0, -4.0, 101.0],
                    [13.0, -4.0, 107.0],
                    [13.0, -2.0, 106.0],
                ],
                [
                    [10.0, -4.0, 101.0],
                    [13.0, -2.0, 106.0],
                    [10.0, -2.0, 100.0],
                ],
            ],
        );
        for iy in 0..g.cells()[1] {
            for ix in 0..g.cells()[0] {
                let [x, y] = g.sample_xy_mm(ix, iy).unwrap();
                let expected = 101.0 + 2.0 * (x - 10.0) - 0.5 * (y + 4.0);
                assert!((map.height_at(ix, iy).unwrap() - expected).abs() < 1e-6);
            }
        }
        assert_eq!(map.height_at(5, 0), None);
    }

    #[test]
    fn missing_coverage_is_not_zero_and_no_cell_envelope_is_invented() {
        let g = grid([0.0; 3], [4.0, 4.0, 5.0], 1.0);
        let map = raster(
            g,
            &[
                [[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 2.0, 0.0]],
                [[2.1, 2.1, 9.0], [2.9, 2.1, 9.0], [2.1, 2.9, 9.0]],
                [[-4.0, -4.0, 10.0], [-1.0, -4.0, 10.0], [-1.0, -1.0, 10.0]],
            ],
        );
        assert_eq!(map.relative_z_at(0, 0), Some(0.0));
        assert_eq!(map.height_at(1, 1), Some(0.0));
        assert_eq!(map.height_at(2, 1), None);
        assert_eq!(map.height_at(2, 2), None);
        assert_eq!(map.height_at(3, 3), None);
    }

    #[test]
    fn highest_surface_wins_independent_of_order_and_winding_without_clamp() {
        let g = grid([0.0, 0.0, 10.0], [2.0, 2.0, 2.0], 1.0);
        let a = [[0.0, 0.0, 8.0], [2.0, 0.0, 8.0], [0.0, 2.0, 8.0]];
        let b = [[0.0, 0.0, 14.0], [1.0, 0.0, 14.0], [0.0, 1.0, 14.0]];
        let forward = raster(g, &[a, b]);
        let reverse = raster(g, &[[b[2], b[1], b[0]], [a[2], a[1], a[0]]]);
        assert_eq!(forward.relative_z, reverse.relative_z);
        assert_eq!(forward.relative_z_at(0, 0), Some(4.0));
        assert_eq!(forward.relative_z_at(1, 1), Some(-2.0));
        assert_eq!(forward.height_at(1, 1), Some(8.0));
    }

    #[test]
    fn vertical_triangles_and_projected_points_use_highest_intersection_only() {
        let g = grid([0.0; 3], [4.0, 4.0, 10.0], 1.0);
        let map = raster(
            g,
            &[
                [[0.0, 2.0, 0.0], [4.0, 2.0, 4.0], [2.0, 2.0, 8.0]],
                [[1.0, 0.0, 1.0], [1.0, 4.0, 5.0], [1.0, 0.0, 9.0]],
                [[3.0, 3.0, 1.0], [3.0, 3.0, 5.0], [3.0, 3.0, 2.0]],
            ],
        );
        assert_eq!(map.height_at(2, 2), Some(8.0));
        assert_eq!(map.height_at(3, 2), Some(6.0));
        assert_eq!(map.height_at(1, 1), Some(8.0));
        assert_eq!(map.height_at(3, 3), Some(5.0));
        assert_eq!(map.height_at(2, 1), None);
    }

    struct TempStl(std::path::PathBuf);
    impl Drop for TempStl {
        fn drop(&mut self) {
            let _ = fs::remove_file(&self.0);
        }
    }
    fn fixture() -> TempStl {
        static SERIAL: AtomicUsize = AtomicUsize::new(0);
        let path = std::env::temp_dir().join(format!(
            "lagucam_target_{}_{}.stl",
            std::process::id(),
            SERIAL.fetch_add(1, Ordering::Relaxed)
        ));
        let mut bytes = vec![0u8; 134];
        bytes[80..84].copy_from_slice(&1u32.to_le_bytes());
        for (i, v) in [[0.0f32, 0.0, 1.0], [2.0, 0.0, 2.0], [0.0, 2.0, 1.0]]
            .into_iter()
            .flatten()
            .enumerate()
        {
            let offset = 84 + 12 + i * 4;
            bytes[offset..offset + 4].copy_from_slice(&v.to_le_bytes());
        }
        fs::write(&path, bytes).unwrap();
        TempStl(path)
    }

    #[test]
    fn reads_original_stl_with_affine_and_preserves_relative_precision() {
        let source = fixture();
        let g = grid([10.0, 20.0, 1_000_000_000.0], [4.0, 4.0, 10.0], 1.0);
        let affine = GeometryAffine {
            columns: [[2.0, 0.0, 0.0], [0.0, 2.0, 0.0], [0.0, 0.0, 0.5]],
            offset: [10.0, 20.0, 1_000_000_000.0],
        };
        let progress = AtomicUsize::new(0);
        let map = TargetHeightfield::from_stl(
            &source.0,
            Some(affine),
            g,
            BUDGET,
            &AtomicBool::new(false),
            &progress,
        )
        .unwrap();
        assert_eq!(progress.load(Ordering::Relaxed), 1);
        assert_eq!(map.grid(), g);
        assert_eq!(map.relative_z_at(1, 1), Some(0.625));
        assert_eq!(map.relative_z_at(4, 0), Some(1.0));
        assert_eq!(map.relative_z_at(4, 4), None);
    }

    #[test]
    fn rejects_budget_cancellation_and_malformed_sources() {
        let source = fixture();
        let g = grid([0.0; 3], [2.0; 3], 1.0);
        let progress = AtomicUsize::new(99);
        let cancel = AtomicBool::new(false);
        let run =
            |budget| TargetHeightfield::from_stl(&source.0, None, g, budget, &cancel, &progress);
        assert!(run(g.required_build_bytes().unwrap() - 1).is_err());
        assert_eq!(progress.load(Ordering::Relaxed), 0);
        cancel.store(true, Ordering::Relaxed);
        assert!(run(BUDGET).is_err());
        cancel.store(false, Ordering::Relaxed);
        let mut bytes = fs::read(&source.0).unwrap();
        bytes[96..100].copy_from_slice(&f32::NAN.to_le_bytes());
        fs::write(&source.0, &bytes).unwrap();
        assert!(run(BUDGET).is_err());
        bytes.pop();
        fs::write(&source.0, &bytes).unwrap();
        assert!(run(BUDGET).is_err());
        assert_eq!(progress.load(Ordering::Relaxed), 0);
    }
}
