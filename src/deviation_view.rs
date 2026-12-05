// Opcion visual del estado final. El trabajo no altera el material ni la CAM.
use super::SourceStamp;
use crate::{project::Project, sparse_scene_gpu::DeviationOverlay};
use cam_libre_visor::{
    deviation::DeviationAnalysis,
    sparse_material::SparseMaterial,
    target_heightfield::{TargetGrid, TargetHeightfield},
};
use eframe::egui;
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
struct Job {
    cancel: Arc<AtomicBool>,
    rx: mpsc::Receiver<ResultMap>,
}

pub(super) struct DeviationView {
    active: bool,
    tolerance_mm: f64,
    field: Option<Arc<SparseMaterial>>,
    target: Option<Arc<TargetHeightfield>>,
    overlay: Option<Arc<DeviationOverlay>>,
    job: Option<Job>,
    error: Option<String>,
}

impl Default for DeviationView {
    fn default() -> Self {
        Self {
            active: false,
            tolerance_mm: 0.05,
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
        self.target = None;
        self.overlay = None;
        self.error = None;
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
    fn start(&mut self, project: &Project, source: &SourceStamp) -> Result<(), String> {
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
        let source = source.clone();
        let target = self.target.clone();
        let tolerance = self.tolerance_mm;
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
                    let raster = DeviationAnalysis::new(&field, &target, tolerance)?
                        .classify(MAX_SAMPLES, &worker_cancel)?;
                    if worker_cancel.load(Ordering::Relaxed) || !current() {
                        return Err("STL objetivo cambiado o calculo cancelado".into());
                    }
                    Ok((target, Arc::new(DeviationOverlay::new(raster))))
                })();
                let _ = tx.send(result);
            })
            .map_err(|e| format!("No se pudo iniciar mapa de desviaciones: {e}"))?;
        self.job = Some(Job { cancel, rx });
        Ok(())
    }
    pub(super) fn show(
        &mut self,
        ui: &mut egui::Ui,
        field: Option<Arc<SparseMaterial>>,
        project: &Project,
        source: Option<&SourceStamp>,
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
                self.job = None;
                self.target = Some(target);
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
        let previous = self.tolerance_mm;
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
        });
        if previous != self.tolerance_mm {
            self.overlay = None;
            self.error = None;
        }
        if self.overlay.is_none() && self.job.is_none() && self.error.is_none() {
            if let Err(e) = self.start(project, source) {
                self.error = Some(e);
            }
        }
        if let Some(error) = &self.error {
            ui.colored_label(egui::Color32::LIGHT_RED, error);
        } else if let Some(overlay) = &self.overlay {
            if overlay.failed() {
                ui.colored_label(
                    egui::Color32::LIGHT_RED,
                    "No se pudo cargar el mapa en la GPU",
                );
                return;
            }
            let stats = overlay.raster().stats();
            let p = stats.percentages();
            for (i, (rgb, label)) in [
                ([66, 133, 237], "Sobremecanizado"),
                ([85, 185, 119], "Dentro de tolerancia"),
                ([232, 173, 53], "Material sobrante"),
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
