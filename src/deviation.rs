//! Comparacion vertical de material simulado y superficie objetivo 2,5D.
//! No modifica el material, no recalcula CAM y no reserva otra rejilla.
//! Los porcentajes son de muestras XY con objetivo, no de superficie 3D.

use crate::sparse_material::SparseMaterial;
use crate::target_heightfield::{TargetGrid, TargetHeightfield};
use std::sync::atomic::{AtomicBool, Ordering};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DeviationClass {
    Undercut,
    WithinTolerance,
    Excess,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum DeviationSample {
    NoTarget,
    Covered {
        delta_mm: f64,
        class: DeviationClass,
    },
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DeviationStats {
    pub no_target: usize,
    pub undercut: usize,
    pub within_tolerance: usize,
    pub excess: usize,
    /// Extremos firmados de todas las muestras con objetivo, tambien dentro
    /// de tolerancia. None si no hay ninguna muestra comparable.
    pub min_delta_mm: Option<f64>,
    pub max_delta_mm: Option<f64>,
}

impl DeviationStats {
    pub fn covered(&self) -> usize {
        self.undercut + self.within_tolerance + self.excess
    }

    pub fn total(&self) -> usize {
        self.covered() + self.no_target
    }

    /// Orden: negativo, dentro de tolerancia, positivo. Excluye NoTarget.
    pub fn percentages(&self) -> Option<[f64; 3]> {
        let count = self.covered();
        (count != 0).then(|| {
            [self.undercut, self.within_tolerance, self.excess]
                .map(|n| 100.0 * n as f64 / count as f64)
        })
    }

    fn include(&mut self, sample: DeviationSample) {
        match sample {
            DeviationSample::NoTarget => self.no_target += 1,
            DeviationSample::Covered { delta_mm, class } => {
                match class {
                    DeviationClass::Undercut => self.undercut += 1,
                    DeviationClass::WithinTolerance => self.within_tolerance += 1,
                    DeviationClass::Excess => self.excess += 1,
                }
                self.min_delta_mm = Some(self.min_delta_mm.map_or(delta_mm, |v| v.min(delta_mm)));
                self.max_delta_mm = Some(self.max_delta_mm.map_or(delta_mm, |v| v.max(delta_mm)));
            }
        }
    }
}

/// Clasificacion visual de un byte por muestra, sin duplicar alturas.
/// Codigos estables para R8: 0 sin objetivo, 1..=127 negativo,
/// 128 tolerancia inclusiva, 129..=255 positivo. Los extremos saturan.
/// Estadisticas de la misma lectura, sin cuantizar las desviaciones.
pub struct DeviationRaster {
    cells: [usize; 2],
    codes: Vec<u8>,
    stats: DeviationStats,
}
impl DeviationRaster {
    pub fn cells(&self) -> [usize; 2] {
        self.cells
    }
    pub fn codes(&self) -> &[u8] {
        &self.codes
    }
    pub fn stats(&self) -> DeviationStats {
        self.stats
    }
}

/// Referencias prestadas al estado de material elegido por el llamante y al
/// objetivo correspondiente. La UI debe verificar procedencia STL y estado
/// final de simulacion antes de construir el analisis. La rejilla no acredita
/// por si sola la identidad del modelo. No se inventan alturas sin cobertura.
/// Una diferencia negativa puede existir ya en el bruto inicial; no demuestra
/// que una operacion haya causado el defecto. El suelo del bruto limita las
/// cotas del simulador y, por tanto, el sobremecanizado que puede cuantificarse.
pub struct DeviationAnalysis<'a> {
    material: &'a SparseMaterial,
    target: &'a TargetHeightfield,
    tolerance_mm: f64,
}

impl<'a> DeviationAnalysis<'a> {
    pub fn new(
        material: &'a SparseMaterial,
        target: &'a TargetHeightfield,
        tolerance_mm: f64,
    ) -> Result<Self, String> {
        if !tolerance_mm.is_finite() || tolerance_mm < 0.0 {
            return Err("Tolerancia de desviaciones no valida".into());
        }
        if TargetGrid::from_material(material) != target.grid() {
            return Err("Rejillas fisicas de material y objetivo incompatibles".into());
        }
        Ok(Self {
            material,
            target,
            tolerance_mm,
        })
    }

    pub fn tolerance_mm(&self) -> f64 {
        self.tolerance_mm
    }

    /// None: indice fuera de rejilla. NoTarget: indice valido sin superficie.
    pub fn sample_at(&self, ix: usize, iy: usize) -> Option<DeviationSample> {
        let [nx, ny] = self.material.cells();
        if ix >= nx || iy >= ny {
            return None;
        }
        Some(self.sample_in_grid(ix, iy))
    }

    fn sample_in_grid(&self, ix: usize, iy: usize) -> DeviationSample {
        let Some(target) = self.target.relative_z_at(ix, iy) else {
            return DeviationSample::NoTarget;
        };
        let material = self
            .material
            .relative_z_at(ix, iy)
            .expect("Indice de material valido");
        // Restar directamente las alturas relativas (en f64). Sumar primero
        // el origen Z y restar dos alturas absolutas puede perder precision.
        let delta_mm = f64::from(material) - f64::from(target);
        let class = if delta_mm < -self.tolerance_mm {
            DeviationClass::Undercut
        } else if delta_mm > self.tolerance_mm {
            DeviationClass::Excess
        } else {
            DeviationClass::WithinTolerance
        };
        DeviationSample::Covered { delta_mm, class }
    }

    /// Una lectura de las muestras, sin tercera rejilla ni asignaciones
    /// proporcionales al numero de nodos. Error/cancelacion no devuelve
    /// estadisticas parciales. No consume regiones sucias del renderizador.
    pub fn summarize(&self, cancel: &AtomicBool) -> Result<DeviationStats, String> {
        self.scan(cancel, |_| {})
    }

    /// Clasifica y resume en una sola lectura. El presupuesto cubre los bytes
    /// de la textura CPU; ninguna rejilla adicional de alturas.
    pub fn classify(
        &self,
        range_mm: f64,
        budget_bytes: usize,
        cancel: &AtomicBool,
    ) -> Result<DeviationRaster, String> {
        if !range_mm.is_finite() || range_mm <= self.tolerance_mm {
            return Err("El rango de color debe ser mayor que la tolerancia".into());
        }
        let cells = self.material.cells();
        let count = cells[0]
            .checked_mul(cells[1])
            .ok_or("Rejilla fuera de rango")?;
        if count > budget_bytes || cancel.load(Ordering::Relaxed) {
            return Err("Presupuesto de clasificacion excedido o calculo cancelado".into());
        }
        let mut codes = Vec::new();
        codes
            .try_reserve_exact(count)
            .map_err(|_| "Memoria insuficiente para mapa de desviaciones")?;
        if codes.capacity() > budget_bytes {
            return Err("Presupuesto de clasificacion excedido".into());
        }
        let stats = self.scan(cancel, |sample| {
            codes.push(match sample {
                DeviationSample::NoTarget => 0,
                DeviationSample::Covered { delta_mm, class } => {
                    let level = || {
                        let t = ((delta_mm.abs() - self.tolerance_mm)
                            / (range_mm - self.tolerance_mm))
                            .clamp(0.0, 1.0);
                        (t * 126.0).round() as u8
                    };
                    match class {
                        DeviationClass::Undercut => 127 - level(),
                        DeviationClass::WithinTolerance => 128,
                        DeviationClass::Excess => 129 + level(),
                    }
                }
            })
        })?;
        Ok(DeviationRaster {
            cells,
            codes,
            stats,
        })
    }

    fn scan(
        &self,
        cancel: &AtomicBool,
        mut visit: impl FnMut(DeviationSample),
    ) -> Result<DeviationStats, String> {
        let [nx, ny] = self.material.cells();
        let check = || {
            if cancel.load(Ordering::Relaxed) {
                Err("Analisis de desviaciones cancelado".to_owned())
            } else {
                Ok(())
            }
        };
        check()?;
        let mut stats = DeviationStats::default();
        for iy in 0..ny {
            for ix in 0..nx {
                if ix % 4096 == 0 {
                    check()?;
                }
                let sample = self.sample_in_grid(ix, iy);
                stats.include(sample);
                visit(sample);
            }
        }
        check()?;
        Ok(stats)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam_geometry::stl::GeometryAffine;
    use crate::material_sim::{CutSegment, CutterShape, CutterSpec, StockBox};
    use crate::sparse_material::SparseConfig;
    use std::fs;
    use std::sync::atomic::AtomicUsize;

    fn material(min: [f64; 3], size: [f64; 3], step: f64) -> SparseMaterial {
        SparseMaterial::new(SparseConfig {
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
        .unwrap()
    }

    fn stock() -> SparseMaterial {
        material([0.0; 3], [4.0, 4.0, 10.0], 1.0)
    }

    struct TempStl(std::path::PathBuf);
    impl Drop for TempStl {
        fn drop(&mut self) {
            let _ = fs::remove_file(&self.0);
        }
    }

    fn target(
        material: &SparseMaterial,
        triangles: &[[[f32; 3]; 3]],
        affine: Option<GeometryAffine>,
    ) -> TargetHeightfield {
        static SERIAL: AtomicUsize = AtomicUsize::new(0);
        let path = TempStl(std::env::temp_dir().join(format!(
            "lagucam_deviation_{}_{}.stl",
            std::process::id(),
            SERIAL.fetch_add(1, Ordering::Relaxed)
        )));
        let mut bytes = vec![0u8; 84 + 50 * triangles.len()];
        bytes[80..84].copy_from_slice(&(triangles.len() as u32).to_le_bytes());
        for (i, triangle) in triangles.iter().enumerate() {
            for (j, value) in triangle.iter().flatten().enumerate() {
                let offset = 84 + i * 50 + 12 + j * 4;
                bytes[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
            }
        }
        fs::write(&path.0, bytes).unwrap();
        let grid = TargetGrid::from_material(material);
        TargetHeightfield::from_stl(
            &path.0,
            affine,
            grid,
            grid.required_build_bytes().unwrap(),
            &AtomicBool::new(false),
            &AtomicUsize::new(0),
        )
        .unwrap()
    }

    fn plane(left: f32, right: f32) -> [[[f32; 3]; 3]; 2] {
        [
            [[0., 0., left], [4., 0., right], [4., 4., right]],
            [[0., 0., left], [4., 4., right], [0., 4., left]],
        ]
    }

    fn covered(delta_mm: f64, class: DeviationClass) -> Option<DeviationSample> {
        Some(DeviationSample::Covered { delta_mm, class })
    }

    #[test]
    fn signed_deltas_and_inclusive_tolerance_boundaries() {
        let m = stock();
        let t = target(&m, &plane(9.0, 11.0), None);
        let a = DeviationAnalysis::new(&m, &t, 0.5).unwrap();
        assert_eq!(a.tolerance_mm(), 0.5);
        use DeviationClass::*;
        for y in 0..5 {
            assert_eq!(a.sample_at(0, y), covered(1.0, Excess));
            assert_eq!(a.sample_at(1, y), covered(0.5, WithinTolerance));
            assert_eq!(a.sample_at(2, y), covered(0.0, WithinTolerance));
            assert_eq!(a.sample_at(3, y), covered(-0.5, WithinTolerance));
            assert_eq!(a.sample_at(4, y), covered(-1.0, Undercut));
        }
        let s = a.summarize(&AtomicBool::new(false)).unwrap();
        assert_eq!(
            s,
            DeviationStats {
                no_target: 0,
                undercut: 5,
                within_tolerance: 15,
                excess: 5,
                min_delta_mm: Some(-1.0),
                max_delta_mm: Some(1.0)
            }
        );
        assert_eq!(s.percentages(), Some([20.0, 60.0, 20.0]));
        assert_eq!(s.total(), 25);
    }

    #[test]
    fn uncovered_samples_are_excluded_not_zero() {
        let m = stock();
        let t = target(&m, &[[[0., 0., 10.], [2., 0., 10.], [0., 2., 10.]]], None);
        let a = DeviationAnalysis::new(&m, &t, 0.0).unwrap();
        assert_eq!(
            a.sample_at(0, 0),
            covered(0.0, DeviationClass::WithinTolerance)
        );
        assert_eq!(a.sample_at(4, 4), Some(DeviationSample::NoTarget));
        assert_eq!(a.sample_at(5, 0), None);
        let s = a.summarize(&AtomicBool::new(false)).unwrap();
        assert_eq!((s.covered(), s.no_target, s.total()), (6, 19, 25));
        assert_eq!(s.percentages(), Some([0., 100., 0.]));
        let outside = target(&m, &[[[5., 5., 0.], [6., 5., 0.], [5., 6., 0.]]], None);
        let s = DeviationAnalysis::new(&m, &outside, 0.)
            .unwrap()
            .summarize(&AtomicBool::new(false))
            .unwrap();
        assert_eq!(s.no_target, 25);
        assert_eq!(s.percentages(), None);
        assert_eq!(s.min_delta_mm, None);
        assert_eq!(s.max_delta_mm, None);
    }

    #[test]
    fn actual_cut_is_compared_without_mutating_material_or_target() {
        let mut m = stock();
        let t = target(&m, &plane(6., 6.), None);
        let cancel = AtomicBool::new(false);
        assert_eq!(
            DeviationAnalysis::new(&m, &t, 0.).unwrap().sample_at(2, 2),
            covered(4., DeviationClass::Excess)
        );
        m.calculate_final(
            &[CutSegment {
                from_model_mm: [2., 2., 10.],
                to_model_mm: [2., 2., 4.],
                spindle_on: true,
                rapid: false,
                nc_line: 1,
            }],
            &cancel,
            &AtomicUsize::new(0),
        )
        .unwrap();
        let before = m.stats();
        let a = DeviationAnalysis::new(&m, &t, 0.5).unwrap();
        assert_eq!(a.sample_at(2, 2), covered(-2., DeviationClass::Undercut));
        assert_eq!(a.sample_at(0, 0), covered(4., DeviationClass::Excess));
        let s = a.summarize(&cancel).unwrap();
        assert_eq!(s.min_delta_mm, Some(-2.));
        assert_eq!(s.max_delta_mm, Some(4.));
        assert_eq!(
            DeviationAnalysis::new(&m, &t, 4.)
                .unwrap()
                .summarize(&cancel)
                .unwrap()
                .within_tolerance,
            25
        );
        assert_eq!(a.summarize(&cancel).unwrap(), s);
        assert_eq!(m.height_at(2, 2), Some(4.));
        assert_eq!(t.height_at(2, 2), Some(6.));
        let after = m.stats();
        assert_eq!(
            (before.tiles, before.cursor, before.height_bytes),
            (after.tiles, after.cursor, after.height_bytes)
        );
        assert!(!m.take_dirty_regions().is_empty());
    }

    #[test]
    fn rejects_different_physical_grids_even_with_equal_node_count() {
        let m = stock();
        let t = target(&m, &plane(6., 6.), None);
        for other in [
            material([1., 0., 0.], [4., 4., 10.], 1.),
            material([0.; 3], [3.5, 4., 10.], 1.),
            material([0.; 3], [4., 4., 11.], 1.),
            material([0.; 3], [4., 4., 10.], 0.5),
        ] {
            assert!(DeviationAnalysis::new(&other, &t, 0.05).is_err());
        }
    }

    #[test]
    fn visual_codes_match_stats_and_preserve_signed_classes() {
        let m = stock();
        let t = target(&m, &plane(9., 11.), None);
        let a = DeviationAnalysis::new(&m, &t, 0.5).unwrap();
        let cancel = AtomicBool::new(false);
        let raster = a.classify(1.0, 25, &cancel).unwrap();
        assert_eq!(raster.cells(), [5, 5]);
        for row in raster.codes().chunks_exact(5) {
            assert_eq!(row, &[255, 128, 128, 128, 1]);
        }
        assert_eq!(raster.stats(), a.summarize(&cancel).unwrap());
        assert!(a.classify(1.0, 24, &cancel).is_err());
        assert!(a.classify(1.0, 25, &AtomicBool::new(true)).is_err());
    }

    #[test]
    fn uncovered_visual_codes_are_not_within_tolerance() {
        let m = stock();
        let t = target(&m, &[[[0., 0., 10.], [2., 0., 10.], [0., 2., 10.]]], None);
        let raster = DeviationAnalysis::new(&m, &t, 0.)
            .unwrap()
            .classify(1.0, 25, &AtomicBool::new(false))
            .unwrap();
        assert_eq!(raster.codes().iter().filter(|&&c| c == 0).count(), 19);
        assert_eq!(raster.codes().iter().filter(|&&c| c == 128).count(), 6);
        assert_eq!(raster.stats().covered(), 6);
    }

    #[test]
    fn gradient_range_changes_codes_not_statistics() {
        let m = stock();
        let t = target(&m, &plane(8., 12.), None);
        let a = DeviationAnalysis::new(&m, &t, 0.25).unwrap();
        let cancel = AtomicBool::new(false);
        let wide = a.classify(2.0, 25, &cancel).unwrap();
        let narrow = a.classify(0.5, 25, &cancel).unwrap();
        for row in wide.codes().chunks_exact(5) {
            assert_eq!(row, &[255, 183, 128, 73, 1]);
        }
        for row in narrow.codes().chunks_exact(5) {
            assert_eq!(row, &[255, 255, 128, 1, 1]);
        }
        assert_eq!(wide.stats(), narrow.stats());
        assert_eq!(wide.stats(), a.summarize(&cancel).unwrap());
        for bad in [0.25, 0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert!(a.classify(bad, 25, &cancel).is_err());
        }
    }

    #[test]
    fn invalid_tolerance_and_cancel_fail_without_partial_statistics() {
        let m = stock();
        let t = target(&m, &plane(6., 6.), None);
        for bad in [-0.01, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(DeviationAnalysis::new(&m, &t, bad).is_err());
        }
        let a = DeviationAnalysis::new(&m, &t, 0.).unwrap();
        assert!(a.summarize(&AtomicBool::new(true)).is_err());
        assert_eq!(a.summarize(&AtomicBool::new(false)).unwrap().excess, 25);
    }

    #[test]
    fn relative_difference_preserves_small_heights_with_large_z_origin() {
        let m = material([0., 0., 1.0e16], [4., 4., 0.125], 1.);
        let affine = GeometryAffine {
            columns: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
            offset: [0., 0., 1.0e16],
        };
        let t = target(&m, &plane(0., 0.), Some(affine));
        // Absolute f64 heights round to the same value; relative storage does not.
        assert_eq!(m.height_at(1, 1), t.height_at(1, 1));
        let a = DeviationAnalysis::new(&m, &t, 0.01).unwrap();
        assert_eq!(a.sample_at(1, 1), covered(0.125, DeviationClass::Excess));
    }
}
