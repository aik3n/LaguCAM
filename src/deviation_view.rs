// Opcion visual del estado final. El trabajo no altera el material ni la CAM.
use super::SourceStamp;
use crate::{
    project::{Project, model_transform::ModelTransform},
    sparse_scene_gpu::DeviationOverlay,
};
use cam_libre_visor::{
    deviation::DeviationAnalysis,
    sparse_material::SparseMaterial,
    target_heightfield::{TargetGrid, TargetHeightfield},
};
use eframe::egui;
use std::path::Path;
use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicUsize, Ordering},
        mpsc,
    },
    time::Duration,
};

const MAX_SAMPLES: usize = 32_000_000;
const TARGET_BUDGET: usize = 128 * 1024 * 1024;

type ResultMap = Result<(Arc<TargetHeightfield>, Arc<DeviationOverlay>), String>;
#[derive(Clone, Debug, PartialEq)]
struct TargetKey {
    source: SourceStamp,
    model_session: u64,
    transform: ModelTransform,
    grid: TargetGrid,
    spacing_mm: f64,
}
impl TargetKey {
    fn is_current(&self, project: &Project, path: Option<&Path>, spacing_mm: f64) -> bool {
        project.model.is_some()
            && self.model_session == project.model_session
            && self.transform == project.model_transform
            && self.spacing_mm == spacing_mm
            && project.stock.as_ref().is_some_and(|s| {
                let stock = self.grid.stock();
                stock.min_mm == s.min && stock.size_mm == s.size
            })
            && self.source.metadata_current(path)
    }
}
struct Job {
    key: TargetKey,
    cancel: Arc<AtomicBool>,
    rx: mpsc::Receiver<ResultMap>,
}

pub(super) struct DeviationView {
    active: bool,
    tolerance_mm: f64,
    range_mm: f64,
    field: Option<Arc<SparseMaterial>>,
    target: Option<(TargetKey, Arc<TargetHeightfield>)>,
    overlay: Option<Arc<DeviationOverlay>>,
    job: Option<Job>,
    error: Option<String>,
}

impl Default for DeviationView {
    fn default() -> Self {
        Self {
            active: false,
            tolerance_mm: 0.05,
            range_mm: 0.5,
            field: None,
            target: None,
            overlay: None,
            job: None,
            error: None,
        }
    }
}
impl Drop for DeviationView {
    fn drop(&mut self) {
        self.clear();
    }
}
impl DeviationView {
    fn cancel_job(&mut self) {
        if let Some(job) = self.job.take() {
            job.cancel.store(true, Ordering::Relaxed);
        }
    }
    pub(super) fn clear(&mut self) {
        self.cancel_job();
        self.active = false;
        self.field = None;
        // La referencia objetivo no depende del resultado NC ni de la operacion.
        // sync_target elimina la unica entrada si cambian sus datos de origen.
        self.overlay = None;
        self.error = None;
    }
    pub(super) fn sync_target(&mut self, project: &Project, path: Option<&Path>, spacing_mm: f64) {
        if self
            .target
            .as_ref()
            .is_some_and(|(key, _)| !key.is_current(project, path, spacing_mm))
        {
            self.target = None;
            self.clear();
        }
        if self
            .job
            .as_ref()
            .is_some_and(|job| !job.key.is_current(project, path, spacing_mm))
        {
            self.clear();
        }
    }
    pub(super) fn processing(&self) -> bool {
        self.active && self.job.is_some()
    }
    pub(super) fn overlay(
        &self,
        field: Option<Arc<SparseMaterial>>,
    ) -> Option<Arc<DeviationOverlay>> {
        if !self.active
            || !self
                .field
                .as_ref()
                .zip(field.as_ref())
                .is_some_and(|(a, b)| Arc::ptr_eq(a, b))
        {
            return None;
        }
        self.overlay.as_ref().filter(|o| !o.failed()).cloned()
    }
    fn start(
        &mut self,
        project: &Project,
        source: &SourceStamp,
        spacing_mm: f64,
    ) -> Result<(), String> {
        let field = self.field.as_ref().ok_or("Falta resultado final")?.clone();
        let grid = TargetGrid::from_material(&field);
        let [nx, ny] = grid.cells();
        if nx.checked_mul(ny).is_none_or(|n| n > MAX_SAMPLES) {
            return Err("Rejilla de desviaciones excede el limite del visor".into());
        }
        let model = project.model.as_ref().ok_or("Falta STL objetivo")?;
        let affine = if project.model_transform.is_identity() {
            None
        } else {
            Some(project.model_transform.affine(&model.raw_bounds)?)
        };
        let key = TargetKey {
            source: source.clone(),
            model_session: project.model_session,
            transform: project.model_transform,
            grid,
            spacing_mm,
        };
        // Una sola referencia retenida. No construir otra mientras quede
        // una referencia incompatible en la cache del visor.
        if self.target.as_ref().is_some_and(|(old, _)| *old != key) {
            self.target = None;
        }
        let source = source.clone();
        let target = self.target.as_ref().map(|(_, t)| Arc::clone(t));
        let tolerance = self.tolerance_mm;
        let range = self.range_mm;
        let cancel = Arc::new(AtomicBool::new(false));
        let worker_cancel = Arc::clone(&cancel);
        let (tx, rx) = mpsc::channel();
        std::thread::Builder::new()
            .name("lagucam-deviation".into())
            .spawn(move || {
                let result = (|| -> ResultMap {
                    let current = || {
                        source.metadata_current(Some(&source.requested_path))
                            && source.samples_current()
                    };
                    if worker_cancel.load(Ordering::Relaxed) || !current() {
                        return Err("STL objetivo cambiado o calculo cancelado".into());
                    }
                    let start = std::time::Instant::now();
                    let hit = target.is_some();
                    let target = match target {
                        Some(t) => t,
                        None => Arc::new(TargetHeightfield::from_stl(
                            &source.canonical_path,
                            affine,
                            grid,
                            TARGET_BUDGET,
                            &worker_cancel,
                            &AtomicUsize::new(0),
                        )?),
                    };
                    eprintln!(
                        "[DEVIATION TARGET] cache={} bytes={} seconds={:.6}",
                        if hit { "hit" } else { "miss" },
                        target.allocated_bytes(),
                        start.elapsed().as_secs_f64()
                    );
                    let start = std::time::Instant::now();
                    let raster = DeviationAnalysis::new(&field, &target, tolerance)?.classify(
                        range,
                        MAX_SAMPLES,
                        &worker_cancel,
                    )?;
                    eprintln!(
                        "[DEVIATION CLASSIFY] samples={} seconds={:.6}",
                        raster.codes().len(),
                        start.elapsed().as_secs_f64()
                    );
                    if worker_cancel.load(Ordering::Relaxed) || !current() {
                        return Err("STL objetivo cambiado o calculo cancelado".into());
                    }
                    Ok((target, Arc::new(DeviationOverlay::new(raster))))
                })();
                let _ = tx.send(result);
            })
            .map_err(|e| format!("No se pudo iniciar mapa de desviaciones: {e}"))?;
        self.job = Some(Job { key, cancel, rx });
        Ok(())
    }
    pub(super) fn show(
        &mut self,
        ui: &mut egui::Ui,
        field: Option<Arc<SparseMaterial>>,
        project: &Project,
        source: Option<&SourceStamp>,
        spacing_mm: f64,
    ) {
        let Some(field) = field else {
            self.clear();
            return;
        };
        let Some(source) = source else {
            self.clear();
            return;
        };
        if self
            .field
            .as_ref()
            .is_none_or(|old| !Arc::ptr_eq(old, &field))
        {
            self.clear();
            self.field = Some(field);
        }
        match self.job.as_ref().map(|j| j.rx.try_recv()) {
            Some(Ok(Ok((target, overlay)))) => {
                let key = self.job.take().expect("Trabajo de desviaciones activo").key;
                self.target = Some((key, target));
                self.overlay = Some(overlay);
                ui.ctx().request_repaint();
            }
            Some(Ok(Err(e))) => {
                self.job = None;
                self.error = Some(e);
            }
            Some(Err(mpsc::TryRecvError::Disconnected)) => {
                self.job = None;
                self.error = Some("Analisis sin resultado".into());
            }
            Some(Err(mpsc::TryRecvError::Empty)) => {
                ui.ctx().request_repaint_after(Duration::from_millis(90))
            }
            None => {}
        }
        if ui
            .checkbox(&mut self.active, "Mapa de desviaciones")
            .changed()
        {
            if self.active {
                self.error = None;
                if self.overlay.as_ref().is_some_and(|o| o.failed()) {
                    self.overlay = None;
                }
            }
            ui.ctx().request_repaint();
        }
        if !self.active {
            return;
        }
        let previous = (self.tolerance_mm, self.range_mm);
        ui.add_enabled_ui(self.job.is_none(), |ui| {
            ui.horizontal(|ui| {
                ui.label("Tolerancia");
                egui::ComboBox::from_id_salt("deviation_tolerance")
                    .selected_text(format!("±{} mm", self.tolerance_mm))
                    .show_ui(ui, |ui| {
                        for value in [0.01, 0.025, 0.05, 0.10, 0.20, 0.50, 1.0] {
                            ui.selectable_value(
                                &mut self.tolerance_mm,
                                value,
                                format!("±{value} mm"),
                            );
                        }
                    });
            });
            const RANGES: [f64; 8] = [0.025, 0.05, 0.10, 0.25, 0.5, 1.0, 2.0, 5.0];
            if self.range_mm <= self.tolerance_mm {
                self.range_mm = RANGES
                    .into_iter()
                    .find(|r| *r > self.tolerance_mm)
                    .unwrap_or(5.0);
            }
            ui.horizontal(|ui| {
                ui.label("Rango de color");
                egui::ComboBox::from_id_salt("deviation_range")
                    .selected_text(format!("±{} mm", self.range_mm))
                    .show_ui(ui, |ui| {
                        for value in RANGES.into_iter().filter(|r| *r > self.tolerance_mm) {
                            ui.selectable_value(&mut self.range_mm, value, format!("±{value} mm"));
                        }
                    });
            })
            .response
            .on_hover_text(
                "Saturacion del color, independiente de la tolerancia; no altera las estadisticas",
            );
        });
        if previous != (self.tolerance_mm, self.range_mm) {
            self.overlay = None;
            self.error = None;
        }
        if self.overlay.is_none() && self.job.is_none() && self.error.is_none() {
            if let Err(e) = self.start(project, source, spacing_mm) {
                self.error = Some(e);
            }
        }
        if let Some(error) = &self.error {
            ui.colored_label(ui.visuals().error_fg_color, error);
        } else if let Some(overlay) = &self.overlay {
            if overlay.failed() {
                ui.colored_label(
                    ui.visuals().error_fg_color,
                    "No se pudo cargar el mapa en la GPU",
                );
                return;
            }
            // Leyenda de la misma escala firmada que el shader. No usa el
            // valor cuantizado para calcular porcentajes ni extremos.
            let (rect, _) = ui
                .allocate_exact_size(egui::vec2(ui.available_width(), 12.0), egui::Sense::hover());
            let tol = self.tolerance_mm;
            let range = self.range_mm;
            let blend = |a: [f64; 3], b: [f64; 3], t: f64| {
                let rgb =
                    std::array::from_fn::<_, 3, _>(|i| (a[i] + (b[i] - a[i]) * t).round() as u8);
                egui::Color32::from_rgb(rgb[0], rgb[1], rgb[2])
            };
            for i in 0..128 {
                let delta = range * (2.0 * (i as f64 + 0.5) / 128.0 - 1.0);
                let t = ((delta.abs() - tol) / (range - tol)).clamp(0.0, 1.0);
                let color = if delta < -tol {
                    blend([40., 220., 235.], [16., 32., 180.], t)
                } else if delta > tol {
                    blend([255., 235., 0.], [230., 25., 20.], t)
                } else {
                    egui::Color32::from_rgb(85, 185, 119)
                };
                let x = |n: usize| rect.left() + rect.width() * n as f32 / 128.0;
                ui.painter().rect_filled(
                    egui::Rect::from_min_max(
                        egui::pos2(x(i), rect.top()),
                        egui::pos2(x(i + 1), rect.bottom()),
                    ),
                    0.0,
                    color,
                );
            }
            ui.small(format!("−{range} | −{tol} … +{tol} | +{range} mm"));
            let stats = overlay.raster().stats();
            let p = stats.percentages();
            for (i, (rgb, label)) in [
                ([40, 220, 235], "Sobremecanizado"),
                ([85, 185, 119], "Dentro de tolerancia"),
                ([255, 235, 0], "Material sobrante"),
            ]
            .into_iter()
            .enumerate()
            {
                ui.horizontal(|ui| {
                    ui.colored_label(egui::Color32::from_rgb(rgb[0], rgb[1], rgb[2]), "●");
                    ui.small(label);
                    if let Some(p) = p {
                        ui.small(format!("{:.1}%", p[i]));
                    }
                });
            }
            ui.horizontal(|ui| {
                ui.colored_label(egui::Color32::GRAY, "●");
                ui.small("Sin superficie objetivo");
            });
            if let (Some(min), Some(max)) = (stats.min_delta_mm, stats.max_delta_mm) {
                ui.small(format!("ΔZ: {min:+.3} … {max:+.3} mm"))
                    .on_hover_text("Diferencias verticales; porcentajes de muestras XY con objetivo. No mide distancias 3D ni certifica el mecanizado.");
            } else {
                ui.small("No hay muestras comparables");
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        project::{model::ModelReference, stock::Stock},
        stl::Bounds,
    };
    use cam_libre_visor::{
        material_sim::{CutterShape, CutterSpec, StockBox},
        sparse_material::SparseConfig,
    };
    use std::{fs, path::PathBuf};
    struct TempFile(PathBuf);
    impl Drop for TempFile {
        fn drop(&mut self) {
            let _ = fs::remove_file(&self.0);
        }
    }
    #[test]
    fn target_cache_survives_view_clear_and_rejects_changed_inputs() {
        let file = TempFile(
            std::env::temp_dir().join(format!("lagucam_target_cache_{}.stl", std::process::id())),
        );
        let mut bytes = vec![0u8; 134];
        bytes[80..84].copy_from_slice(&1u32.to_le_bytes());
        fs::write(&file.0, &bytes).unwrap();
        let bounds = Bounds {
            min: [0.; 3],
            max: [4.; 3],
        };
        let mut project = Project {
            model_session: 7,
            model: Some(ModelReference {
                name: "cache.stl".into(),
                bounds,
                raw_bounds: bounds,
                triangles: 1,
                size_bytes: 134,
            }),
            stock: Some(Stock::from_bounds(&bounds)),
            ..Project::default()
        };
        let stock = project.stock.as_ref().unwrap();
        let material = SparseMaterial::new(SparseConfig {
            stock: StockBox {
                min_mm: stock.min,
                size_mm: stock.size,
            },
            cutter: CutterSpec {
                shape: CutterShape::Flat,
                diameter_mm: 2.,
                cutting_length_mm: 10.,
            },
            spacing_mm: 1.,
            checkpoint_every: 1,
            max_checkpoints: 1,
            height_budget_mib: 1,
        })
        .unwrap();
        let grid = TargetGrid::from_material(&material);
        let key = TargetKey {
            source: SourceStamp::capture(Some(&file.0), &project).unwrap(),
            model_session: project.model_session,
            transform: project.model_transform,
            grid,
            spacing_mm: 1.,
        };
        let target = Arc::new(
            TargetHeightfield::from_stl(
                &file.0,
                None,
                grid,
                grid.required_build_bytes().unwrap(),
                &AtomicBool::new(false),
                &AtomicUsize::new(0),
            )
            .unwrap(),
        );
        let mut view = DeviationView::default();
        let entry = || Some((key.clone(), Arc::clone(&target)));
        view.target = entry();
        view.clear();
        view.sync_target(&project, Some(&file.0), 1.);
        assert!(Arc::ptr_eq(&view.target.as_ref().unwrap().1, &target));
        view.sync_target(&project, Some(&file.0), 0.5);
        assert!(view.target.is_none());
        view.target = entry();
        project.model_transform.rotation_degrees[2] = 90.;
        view.sync_target(&project, Some(&file.0), 1.);
        assert!(view.target.is_none());
        project.model_transform = key.transform;
        view.target = entry();
        project.stock.as_mut().unwrap().size[2] += 1.;
        view.sync_target(&project, Some(&file.0), 1.);
        assert!(view.target.is_none());
        project.stock.as_mut().unwrap().size[2] -= 1.;
        view.target = entry();
        project.model_session += 1;
        view.sync_target(&project, Some(&file.0), 1.);
        assert!(view.target.is_none());
        project.model_session -= 1;
        view.target = entry();
        bytes.push(0);
        fs::write(&file.0, &bytes).unwrap();
        view.sync_target(&project, Some(&file.0), 1.);
        assert!(view.target.is_none());
    }
}
