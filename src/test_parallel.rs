//! Interfaz del acabado paralelo: editor, trabajos, resultados y previsualizacion.
//! El muestreo y el calculo geometrico residen en strategies::parallel.
use crate::cam_results::{CamResult, CamResults, index_after_delete};
#[cfg(test)]
use crate::strategies::StrategyResultDetails;
use crate::strategies::parallel::result::ParallelCalculationReport;
#[cfg(test)]
use crate::strategies::parallel::result::ParallelResultDetails;
use crate::strategies::parallel::{
    CachedGrid, GIB, SamplingPlan, compute_cached, ensure_geometry_supported,
    params::ParallelTestParameters as Parameters,
};
use crate::task_progress::{PhaseProgress, PhaseSnapshot};

const CAM_PHASES: &[&str] = &[
    "Comprobando entradas",
    "Preparando geometría",
    "Contactos y ensamblado",
    "Finalizando trayectoria",
    "Validando trayectoria",
];
#[cfg(test)]
use crate::stl::Bounds;
use crate::strategies::parallel::CAM_CONTACT_PHASE;
use crate::{
    project::{
        Project,
        cam_coordinates::WorkFrame,
        cam_provenance::CamProvenance,
        model::ModelReference,
        operations::{OperationKind, OperationStatus},
    },
    tools::{
        cam_adapter::{ResolvedCutter, resolve_cutter},
        model::ToolLibrary,
    },
};
#[cfg(test)]
use cam_libre_visor::cam_contract::CuttingConditions;
use cam_libre_visor::cam_geometry::stl::GeometryAffine;
use cam_libre_visor::toolpath::RasterPattern;
#[cfg(test)]
use cam_libre_visor::toolpath::Toolpath;
use cam_libre_visor::toolpath_links::{PlannedMoveKind, PlannedToolpath};
#[cfg(test)]
use cam_libre_visor::toolpath_validation::validate_planned_toolpath;
use cam_libre_visor::toolpath_validation::{Severity, ValidationReport};
use eframe::egui;
use glam::Vec3;
#[cfg(test)]
use std::fs;
use std::{
    path::{Path, PathBuf},
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicUsize, Ordering},
        mpsc::{self, Receiver, TryRecvError},
    },
    thread,
    time::Duration,
};

// Solo visualizacion: nunca modifica los contactos ni los movimientos NC.
const CAM_PREVIEW_MOVE_BUDGET: usize = 50_000;

struct NamedCamReport {
    operation: String,
    validation: String,
    report: ParallelCalculationReport,
}

impl NamedCamReport {
    fn full_text(&self) -> String {
        format!(
            "[CAM OPERATION] name={:?} validation={:?}\n{}",
            self.operation,
            self.validation,
            self.report.full_text()
        )
    }
}

/// Ready indica un calculo estructuralmente valido con corte, NO seguridad CNC.
/// Una operacion sin corte conserva el diagnostico, pero no se anuncia lista.
fn validation_operation_status(report: &ValidationReport) -> OperationStatus {
    if !report.is_structurally_valid() {
        OperationStatus::Error
    } else if report.cutting_moves == 0 {
        OperationStatus::NotCalculated
    } else {
        OperationStatus::Ready
    }
}

fn validation_label(report: &ValidationReport) -> &'static str {
    if !report.is_structurally_valid() {
        "ERROR estructural"
    } else if report.cutting_moves == 0 {
        "SIN MECANIZADO (aviso)"
    } else if report.issues.is_empty() {
        "CORRECTA estructuralmente"
    } else {
        "CORRECTA con avisos"
    }
}

struct Job {
    grid_cache: Arc<std::sync::Mutex<Option<CachedGrid>>>,
    cancel: Arc<AtomicBool>,
    progress: Arc<AtomicUsize>,
    phases: Arc<PhaseProgress>,
    eta_sample: std::sync::Mutex<Option<(std::time::Instant, usize, f64)>>,
    total: usize,
    receiver: Receiver<Result<CamResult, String>>,
    provenance: CamProvenance,
}

impl Drop for Job {
    fn drop(&mut self) {
        self.cancel.store(true, Ordering::Relaxed);
    }
}

impl Job {
    #[expect(
        clippy::too_many_arguments,
        reason = "Contrato existente del trabajo CAM; refactorizacion fuera del alcance UI"
    )]
    fn start(
        path: PathBuf,
        expected_size: u64,
        expected_triangles: u32,
        plan: SamplingPlan,
        tool: ResolvedCutter,
        provenance: CamProvenance,
        affine: Option<GeometryAffine>,
        ctx: egui::Context,
        cached_grid: Option<CachedGrid>,
    ) -> Result<Self, String> {
        let cutter = tool.cutter;
        let cancel = Arc::new(AtomicBool::new(false));
        let token = Arc::clone(&cancel);
        let progress = Arc::new(AtomicUsize::new(0));
        let worker_progress = Arc::clone(&progress);
        let phases = Arc::new(PhaseProgress::new(CAM_PHASES));
        let worker_phases = Arc::clone(&phases);
        let total = plan.total();
        let (sender, receiver) = mpsc::sync_channel(1);
        let grid_cache = Arc::new(std::sync::Mutex::new(None));
        let returned_cache = Arc::clone(&grid_cache);
        let cache_provenance = provenance.clone();
        thread::Builder::new()
            .name("lagucam-parallel-test".into())
            .spawn(move || {
                let mut cached_grid = cached_grid;
                let result = compute_cached(
                    &path,
                    expected_size,
                    expected_triangles,
                    &plan,
                    cutter,
                    affine,
                    &token,
                    &worker_progress,
                    Some((&cache_provenance, &mut cached_grid)),
                    Some(&worker_phases),
                );
                if result.is_ok() && !token.load(Ordering::Relaxed) {
                    *returned_cache.lock().expect("Cache CAM") = cached_grid;
                }
                let status = if token.load(Ordering::Relaxed) {
                    "cancelled"
                } else if result.is_ok() {
                    worker_phases.advance(CAM_PHASES.len());
                    "complete"
                } else {
                    "error"
                };
                worker_phases.stop();
                worker_phases.snapshot().log("CAM", status);
                let _ = sender.try_send(result);
                ctx.request_repaint();
            })
            .map_err(|e| format!("No se pudo iniciar el hilo de calculo: {e}"))?;
        Ok(Self {
            grid_cache,
            cancel,
            progress,
            phases,
            eta_sample: std::sync::Mutex::new(None),
            total,
            receiver,
            provenance,
        })
    }

    fn poll(&self) -> Option<Result<CamResult, String>> {
        match self.receiver.try_recv() {
            Ok(result) => Some(result),
            Err(TryRecvError::Empty) => None,
            Err(TryRecvError::Disconnected) => {
                Some(Err("El proceso termino sin entregar un resultado".into()))
            }
        }
    }
}

/// UI transitoria de operaciones: los parametros residen en Project,
/// los resultados y los hilos viven solamente en memoria.
// Estado del editor: pertenece a la interfaz y no al formato .lagucam.
// Columnas compartidas para el editor de operaciones (egui 0.37).
// La medida de la etiqueta no depende del texto de la fila.
fn operation_editor_label(ui: &mut egui::Ui, label: &str) {
    ui.allocate_ui_with_layout(
        egui::vec2(210.0, 24.0),
        egui::Layout::left_to_right(egui::Align::Center),
        |ui| {
            ui.label(label);
        },
    );
}

fn operation_editor_grid(ui: &mut egui::Ui, id: &'static str, rows: impl FnOnce(&mut egui::Ui)) {
    egui::Grid::new(id)
        .num_columns(3)
        .spacing([10.0, 8.0])
        .show(ui, rows);
}
#[derive(Clone, Copy, Default, PartialEq, Eq)]
enum OperationEditorTab {
    #[default]
    General,
    Estrategia,
    Area,
    Condiciones,
    Movimientos,
}

#[derive(Clone)]
struct OperationEditorDraft {
    name: String,
    kind: OperationKind,
    tool_id: Option<String>,
    tool_number: Option<u32>,
}

impl OperationEditorDraft {
    fn from_operation(op: &crate::project::operations::Operation) -> Self {
        let mut kind = op.kind.clone();
        if let OperationKind::ParallelTest(ref mut p) = kind {
            p.cutting_feed_mm_min.get_or_insert(1000.0);
            p.spindle_rpm.get_or_insert(5000.0);
        }
        Self {
            name: op.name.clone(),
            kind,
            tool_id: op.tool_id.clone(),
            tool_number: op.tool_number,
        }
    }

    fn validate(&self) -> Result<(), String> {
        if self.name.trim().is_empty() || self.name.len() > 4096 {
            return Err("Escribe un nombre valido para la operacion".into());
        }
        if let OperationKind::ParallelTest(p) = &self.kind {
            p.validate()?;
        }
        if !crate::project::operations::nc_tool_number_valid(self.tool_number) {
            return Err("Numero CNC invalido (admitido T1..T9999)".into());
        }
        Ok(())
    }
}

#[derive(Default)]
pub struct TestParallelPanel {
    grid_cache: Option<CachedGrid>,
    geometry_step_mm: Option<f64>,
    memory: crate::options::MemorySettings,
    editing: Option<usize>,
    editor_draft: Option<OperationEditorDraft>,
    editor_tab: OperationEditorTab,
    editor_error: String,
    confirm_delete_operation: bool,
    active_job: Option<(usize, Job)>,
    cancelling: bool,
    results: CamResults,
    message: String,
    last_reports: Vec<NamedCamReport>,
    report_group_pending: bool,
    operation_report: Option<NamedCamReport>,
    report_open: bool,
    report_copied: bool,
}

impl TestParallelPanel {
    /// Las preferencias de memoria no modifican la geometria de un resultado.
    pub(crate) fn set_memory(&mut self, memory: crate::options::MemorySettings) {
        if self.memory != memory {
            self.grid_cache = None;
        }
        self.memory = memory;
    }

    /// Actualiza las preferencias efectivas y descarta resultados de otra geometria.
    pub fn set_geometry(
        &mut self,
        step: Option<f64>,
        project: &mut Project,
        library: &ToolLibrary,
    ) -> bool {
        if self.geometry_step_mm == step {
            return false;
        }
        self.grid_cache = None;
        self.geometry_step_mm = step;
        self.sync_tools(project, library);
        true
    }

    /// Los consumidores NC reciben solo el almacen de resultados, no el panel.
    pub(crate) fn results(&self) -> &CamResults {
        &self.results
    }

    pub fn open_editor(&mut self, index: usize, project: &Project) {
        if let Some(op) = project.operations.items.get(index) {
            // Solo un editor: al editar otra operacion se descarta el borrador anterior.
            self.editing = Some(index);
            self.editor_draft = Some(OperationEditorDraft::from_operation(op));
            self.editor_tab = OperationEditorTab::General;
            self.editor_error.clear();
            self.confirm_delete_operation = false;
        }
    }

    /// El resultado no es parte del proyecto: al borrar una operacion hay
    /// que olvidar su vista previa y desplazar los indices de las posteriores.
    /// Cualquier calculo en curso se cancela para evitar asociar su resultado
    /// a otra operacion despues del cambio de indices.
    /// Cambia solo las claves de los resultados por indice, sin recalcular CAM.
    /// Un trabajo en curso mantiene su operacion despues de la reordenacion.
    pub fn operation_moved(&mut self, from: usize, to: usize) {
        use crate::project::operations::remap_index_after_move as remap;
        if from == to {
            return;
        }
        self.results.operation_moved(from, to);
        self.editing = self.editing.map(|index| remap(index, from, to));
        if let Some((index, _)) = self.active_job.as_mut() {
            *index = remap(*index, from, to);
        }
    }

    pub fn is_calculating(&self, index: usize) -> bool {
        self.active_job.as_ref().is_some_and(|(i, _)| *i == index)
    }

    pub fn calculation_running(&self) -> bool {
        self.active_job.is_some()
    }

    /// Progreso real del trabajo activo, independiente del editor.
    pub fn calculation_progress(&self) -> Option<(usize, usize, bool)> {
        self.active_job.as_ref().map(|(_, job)| {
            (
                job.progress.load(Ordering::Relaxed),
                job.total,
                self.cancelling,
            )
        })
    }

    pub(crate) fn calculation_phases(&self) -> Option<PhaseSnapshot> {
        self.active_job
            .as_ref()
            .map(|(_, job)| job.phases.snapshot())
    }

    pub(crate) fn contact_phase_active(&self, snapshot: &PhaseSnapshot) -> bool {
        snapshot.active_index() == Some(CAM_CONTACT_PHASE)
    }

    /// Estimate from observed contact progress, never from total job elapsed time.
    pub fn calculation_eta_seconds(&self) -> Option<u64> {
        let (_, job) = self.active_job.as_ref()?;
        let done = job.progress.load(Ordering::Relaxed);
        if done == 0 || done >= job.total || self.cancelling {
            return None;
        }
        let now = std::time::Instant::now();
        let mut sample = job.eta_sample.lock().ok()?;
        let Some((previous, count, rate)) = *sample else {
            *sample = Some((now, done, 0.0));
            return None;
        };
        let dt = now.duration_since(previous).as_secs_f64();
        let mut speed = rate;
        if dt >= 1.0 {
            let measured = done.saturating_sub(count) as f64 / dt;
            speed = if rate > 0.0 {
                0.65 * rate + 0.35 * measured
            } else {
                measured
            };
            *sample = Some((now, done, speed));
        }
        if speed <= 0.0 || !speed.is_finite() {
            return None;
        }
        Some(((job.total - done) as f64 / speed).ceil() as u64)
    }

    pub fn calculation_message(&self) -> &str {
        &self.message
    }

    /// Detiene el trabajo actual sin borrar resultados validos anteriores.
    pub fn cancel_current_calculation(&mut self) {
        if let Some((_, job)) = &self.active_job {
            job.cancel.store(true, Ordering::Relaxed);
            self.cancelling = true;
        }
    }

    /// Reutilizado por el editor y por las acciones directas del arbol.
    pub fn calculate_operation(
        &mut self,
        index: usize,
        project: &mut Project,
        stl_path: Option<&Path>,
        tool_library: &ToolLibrary,
        ctx: &egui::Context,
    ) -> Result<(), String> {
        if self.active_job.is_some() {
            return Err("Ya hay un calculo CAM en curso".into());
        }
        let operation = project
            .operations
            .items
            .get(index)
            .ok_or("La operacion ya no existe")?;
        let params = match &operation.kind {
            OperationKind::ParallelTest(params) => *params,
            OperationKind::Placeholder => return Err("Selecciona primero una estrategia".into()),
        };
        params.validate()?;
        let model = project
            .model
            .as_ref()
            .ok_or("No hay un modelo STL cargado")?;
        let path = stl_path.ok_or("No hay un STL de origen disponible")?;
        let tool = resolve_cutter(tool_library, operation.tool_id.as_deref(), 1.0)?;
        ensure_geometry_supported(params, self.geometry_step_mm, &tool)?;
        let provenance = CamProvenance::capture(
            project,
            index,
            path,
            tool.signature.clone(),
            self.geometry_step_mm,
        )?;
        let affine = if project.model_transform.is_identity() {
            None
        } else {
            Some(project.model_transform.affine(&model.raw_bounds)?)
        };
        if self
            .grid_cache
            .as_ref()
            .is_some_and(|entry| !entry.provenance.same_target_geometry(&provenance))
        {
            self.grid_cache = None;
        }
        let mut effective = params;
        effective.diameter = tool.diameter_model();
        let plan = SamplingPlan::for_project(model.bounds, effective, project.clearance_mm)?
            .with_geometry(self.geometry_step_mm)?
            .with_stock(project.stock.as_ref())?
            .with_memory_budget(self.memory.budget_bytes()?, model.triangles)?;
        eprintln!("{}", plan.memory_log(model.triangles)?);
        let job = Job::start(
            path.to_path_buf(),
            model.size_bytes,
            model.triangles,
            plan,
            tool,
            provenance,
            affine,
            ctx.clone(),
            self.grid_cache.take(),
        )?;
        self.active_job = Some((index, job));
        self.cancelling = false;
        self.results.remove(&index);
        self.message = "Preparando motor y calculando...".into();
        if let Some(operation) = project.operations.items.get_mut(index) {
            operation.status = OperationStatus::NotCalculated;
        }
        ctx.request_repaint();
        Ok(())
    }

    pub fn operation_deleted(&mut self, deleted: usize) {
        self.active_job = None;
        self.cancelling = false;
        self.results.operation_deleted(deleted);
        let previous_editor = self.editing;
        self.editing = self
            .editing
            .and_then(|index| index_after_delete(index, deleted));
        if previous_editor != self.editing {
            // Cerrar el editor si la operacion borrada estaba abierta; si
            // era una anterior, conservar el borrador de la que sigue abierta.
            if self.editing.is_none() {
                self.editor_draft = None;
                self.editor_error.clear();
            }
        }
        self.message = "Operación eliminada del proyecto".into();
    }

    pub fn clear_source(&mut self) {
        self.grid_cache = None;
        // Drop del Job solicita cancelacion; el receptor se descarta.
        self.active_job = None;
        self.cancelling = false;
        self.results.clear();
        self.last_reports.clear();
        self.report_group_pending = false;
        self.operation_report = None;
        self.report_open = false;
        self.report_copied = false;
        self.editing = None;
        self.editor_draft = None;
        self.editor_tab = OperationEditorTab::General;
        self.editor_error.clear();
        self.confirm_delete_operation = false;
        self.message.clear();
    }

    /// Contrasta cada resultado (y el trabajo en curso) con sus entradas reales.
    /// Los calculos sin procedencia nunca se conservan como vigentes.
    pub fn sync_tools(&mut self, project: &mut Project, library: &ToolLibrary) {
        let _span = crate::diagnostics::Span::slow("UI sincronizar resultados CAM");
        if self.grid_cache.as_ref().is_some_and(|entry| {
            !entry
                .provenance
                .target_geometry_current(project, self.geometry_step_mm)
        }) {
            self.grid_cache = None;
        }
        let stale: Vec<usize> = self
            .results
            .keys()
            .copied()
            .filter(|&i| {
                self.results.provenance(&i).is_none_or(|stamp| {
                    !stamp.is_current(project, i, library, self.geometry_step_mm)
                })
            })
            .collect();
        let cancel_running = self.active_job.as_ref().is_some_and(|(i, job)| {
            !job.provenance
                .is_current(project, *i, library, self.geometry_step_mm)
        });
        let had_stale = !stale.is_empty();
        for index in stale {
            self.results.remove(&index);
            if let Some(op) = project.operations.items.get_mut(index) {
                op.status = OperationStatus::NotCalculated;
            }
        }
        if cancel_running {
            let (index, _) = self.active_job.take().expect("Trabajo activo invalidado");
            self.cancelling = false;
            self.results.remove(&index);
            if let Some(op) = project.operations.items.get_mut(index) {
                op.status = OperationStatus::NotCalculated;
            }
        }
        if had_stale || cancel_running {
            self.message =
                "Cambio de geometria, STL, bruto, fresa o estrategia: CAM invalidado".into();
        }
    }

    /// Una nueva peticion CAM inicia un grupo, pero conserva el ultimo informe
    /// hasta que haya un resultado nuevo. No depende de la ventana modal.
    pub fn begin_report_group(&mut self) {
        self.report_group_pending = true;
        self.operation_report = None;
        self.report_open = false;
    }

    pub fn poll(&mut self, ctx: &egui::Context, project: &mut Project, show_report: bool) {
        let completed = self.active_job.as_ref().and_then(|(_, job)| job.poll());
        if let Some(result) = completed {
            let _span = crate::diagnostics::Span::event("UI recibir y publicar CAM");
            let (index, job) = self.active_job.take().expect("Existe trabajo terminado");
            let was_cancelling = std::mem::take(&mut self.cancelling);
            if was_cancelling {
                self.results.remove(&index);
                if let Some(op) = project.operations.items.get_mut(index) {
                    op.status = OperationStatus::NotCalculated;
                }
                self.message = "Calculo cancelado.".into();
                return;
            }
            match result {
                Ok(outcome) => {
                    let source_current = {
                        let _span = crate::diagnostics::Span::event("UI comprobar procedencia STL");
                        job.provenance.source_samples_current()
                    };
                    if !source_current {
                        self.results.remove(&index);
                        if let Some(op) = project.operations.items.get_mut(index) {
                            op.status = OperationStatus::NotCalculated;
                        }
                        self.message =
                            "El STL cambio durante el calculo: resultado descartado".into();
                        return;
                    }
                    if job
                        .provenance
                        .target_geometry_current(project, self.geometry_step_mm)
                    {
                        self.grid_cache = job.grid_cache.lock().expect("Cache CAM").take();
                    }
                    let status = validation_operation_status(&outcome.validation);
                    let first_issue = outcome
                        .validation
                        .issues
                        .first()
                        .map(|issue| format!(" Detalle: {}", issue.detail))
                        .unwrap_or_default();
                    let details = outcome.details.parallel();
                    self.message = format!(
                        "{} pasadas, {} puntos por pasada, {} contactos. {}. Aproximacion Z={:.3}, despeje Z={:.3}. Validacion: {}.{}",
                        details.lines_count,
                        details.samples_per_line,
                        details.contacts,
                        details.toolpath.pattern.label(),
                        outcome.linked.approach_z,
                        outcome.linked.clearance_z,
                        validation_label(&outcome.validation),
                        first_issue,
                    );
                    if let Some(report) = details.calculation_report.as_ref().cloned() {
                        if self.report_group_pending {
                            self.last_reports.clear();
                            self.report_group_pending = false;
                        }
                        let operation = project.operations.items.get(index).map_or_else(
                            || format!("Operación {}", index + 1),
                            |op| op.name.clone(),
                        );
                        self.last_reports.push(NamedCamReport {
                            operation,
                            validation: format!(
                                "{}{}",
                                validation_label(&outcome.validation),
                                first_issue
                            ),
                            report,
                        });
                        self.operation_report = None;
                        self.report_open = show_report;
                        self.report_copied = false;
                    }
                    self.results.publish(index, outcome, job.provenance.clone());
                    if let Some(op) = project.operations.items.get_mut(index) {
                        op.status = status;
                    }
                }
                Err(error) => {
                    self.results.remove(&index);
                    if let Some(op) = project.operations.items.get_mut(index) {
                        op.status = OperationStatus::Error;
                    }
                    self.message = format!("ERROR: {error}");
                }
            }
        } else if self.active_job.is_some() {
            ctx.request_repaint_after(Duration::from_millis(150));
        }
    }

    pub fn has_calculation_report(&self) -> bool {
        !self.last_reports.is_empty() && self.active_job.is_none()
    }

    pub fn open_calculation_report(&mut self) {
        if self.has_calculation_report() {
            self.operation_report = None;
            self.report_open = true;
            self.report_copied = false;
        }
    }

    pub fn open_operation_report(&mut self, index: usize, project: &Project) -> Result<(), String> {
        if self.active_job.is_some() {
            return Err("Espera a que termine el calculo CAM".into());
        }
        let operation = project
            .operations
            .items
            .get(index)
            .ok_or("Operacion inexistente")?;
        let outcome = self
            .results
            .get(&index)
            .ok_or("No hay resumen vigente para esta operacion")?;
        let report = outcome
            .details
            .parallel()
            .calculation_report
            .as_ref()
            .cloned()
            .ok_or("No hay resumen para esta operacion")?;
        let first_issue = outcome
            .validation
            .issues
            .first()
            .map(|issue| format!(" Detalle: {}", issue.detail))
            .unwrap_or_default();
        self.operation_report = Some(NamedCamReport {
            operation: operation.name.clone(),
            validation: format!("{}{}", validation_label(&outcome.validation), first_issue),
            report,
        });
        self.report_open = true;
        self.report_copied = false;
        Ok(())
    }

    pub fn show_calculation_report(&mut self, ctx: &egui::Context) {
        if !self.report_open || self.active_job.is_some() {
            return;
        }
        let entries = self
            .operation_report
            .as_ref()
            .map(std::slice::from_ref)
            .unwrap_or(self.last_reports.as_slice());
        if entries.is_empty() {
            return;
        }
        let mut copied = self.report_copied;
        let modal =
            egui::Modal::new(egui::Id::unique("lagucam_cam_calculation_report")).show(ctx, |ui| {
                ui.set_width(460.0);
                let mut close = false;
                ui.horizontal(|ui| {
                    ui.heading("Resumen de cálculo CAM");
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        close =
                            crate::icons::button(ui, crate::icons::CLOSE, true, "Cerrar").clicked();
                    });
                });
                ui.separator();
                egui::ScrollArea::vertical()
                    .max_height(420.0)
                    .show(ui, |ui| {
                        for (i, entry) in entries.iter().enumerate() {
                            ui.push_id(i, |ui| {
                                let r = &entry.report;
                                let t = &r.timings;
                                ui.strong(entry.operation.as_str());
                                ui.heading(format!("{:.2} s", t.total));
                                let resolution = r.geometry_step_mm.map_or_else(
                                    || "Continua (STL)".to_owned(),
                                    |v| format!("{v} mm"),
                                );
                                egui::Grid::new("cam_report_summary")
                                    .num_columns(2)
                                    .striped(true)
                                    .show(ui, |ui| {
                                        for (label, value) in [
                                            ("Motor", r.engine().to_owned()),
                                            ("Trabajadores", r.workers.to_string()),
                                            ("Resolución geométrica", resolution),
                                            ("Herramienta", r.tool_label()),
                                            (
                                                "Sobrematerial",
                                                format!("{} mm", r.params.allowance_mm),
                                            ),
                                            (
                                                "Paso transversal / longitudinal",
                                                format!(
                                                    "{} / {} mm",
                                                    r.params.stepover, r.params.longitudinal
                                                ),
                                            ),
                                            ("Pasadas", r.passes.to_string()),
                                            (
                                                "Contactos / consultas",
                                                format!("{} / {}", r.hits, r.queries),
                                            ),
                                            ("Preparación", format!("{:.2} s", t.prepare)),
                                            ("Contactos", format!("{:.2} s", t.contacts)),
                                            ("Trayectoria", format!("{:.2} s", t.trajectory)),
                                            ("Planificación", format!("{:.2} s", t.planning)),
                                            ("Validación", format!("{:.2} s", t.validation)),
                                            ("Consultas/s", format!("{:.0}", r.queries_per_sec())),
                                        ] {
                                            ui.label(label);
                                            ui.label(value);
                                            ui.end_row();
                                        }
                                    });
                                ui.label(entry.validation.as_str());
                                ui.collapsing("Detalles técnicos", |ui| {
                                    ui.monospace(entry.full_text());
                                });
                            });
                            if i + 1 < entries.len() {
                                ui.separator();
                            }
                        }
                    });
                ui.separator();
                ui.horizontal(|ui| {
                    if ui.button("Copiar al portapapeles").clicked() {
                        ctx.copy_text(
                            entries
                                .iter()
                                .map(NamedCamReport::full_text)
                                .collect::<Vec<_>>()
                                .join("\n\n"),
                        );
                        copied = true;
                    }
                    if copied {
                        ui.small("Copiado");
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        close |= ui.button("Cerrar").clicked();
                    });
                });
                close
            });
        self.report_copied = copied;
        if modal.inner || modal.should_close() {
            self.report_open = false;
            self.operation_report = None;
        }
    }

    pub fn show_editor(
        &mut self,
        ctx: &egui::Context,
        project: &mut Project,
        _stl_path: Option<&Path>,
        tool_library: &ToolLibrary,
        _available: bool,
    ) {
        let Some(index) = self.editing else {
            return;
        };
        let Some(op) = project.operations.items.get(index) else {
            self.editing = None;
            self.editor_draft = None;
            return;
        };
        let Some(mut draft) = self.editor_draft.clone() else {
            self.editing = None;
            return;
        };
        let title = format!("Operacion · {}", op.name);
        let mut tab = self.editor_tab;
        let model_bounds = project.model.as_ref().map(|m| m.bounds);
        let running = self.active_job.is_some();
        let units = crate::work_units::current(ctx);
        let mut accept = false;
        let mut cancel_edit = false;
        let mut delete_now = false;
        let mut confirm_delete = self.confirm_delete_operation;
        let mut window_open = true;

        egui::Window::new(title)
            .open(&mut window_open)
            .resizable(true)
            .default_size(egui::vec2(650.0, 550.0))
            .min_size(egui::vec2(480.0, 330.0))
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    if ui.selectable_label(tab == OperationEditorTab::General, "General").clicked() {
                        tab = OperationEditorTab::General;
                    }
                    if ui.selectable_label(tab == OperationEditorTab::Estrategia, "Estrategia").clicked() {
                        tab = OperationEditorTab::Estrategia;
                    }
                    if ui.selectable_label(tab == OperationEditorTab::Area, "Area").clicked() {
                        tab = OperationEditorTab::Area;
                    }
                    if ui.selectable_label(tab == OperationEditorTab::Condiciones, "Condiciones").clicked() {
                        tab = OperationEditorTab::Condiciones;
                    }
                    if ui.selectable_label(tab == OperationEditorTab::Movimientos, "Movimientos").clicked() {
                        tab = OperationEditorTab::Movimientos;
                    }
                });
                ui.separator();
                let validation = egui::ScrollArea::vertical()
                    .id_salt("operation_editor_stable_content")
                    .auto_shrink([false, false])
                    .max_height((ui.available_height() - 90.0).max(130.0))
                    .show(ui, |ui| {
                        match tab {
                                                        OperationEditorTab::General => {
                                ui.heading("Datos generales");
                                ui.add_enabled_ui(!running, |ui| {
                                    operation_editor_grid(ui, "editor_general", |ui| {
                                        operation_editor_label(ui, "Nombre:");
                                        ui.add_sized([250.0, 24.0], egui::TextEdit::singleline(&mut draft.name));
                                        ui.label("");
                                        ui.end_row();
                                    });
                                    if draft.name.trim().is_empty() {
                                        ui.colored_label(egui::Color32::YELLOW, "Nombre obligatorio");
                                    }
                                });
                                ui.separator();
                                ui.add_enabled_ui(!running, |ui| {
                                    let selected = match draft.tool_id.as_deref() {
                                        None => "Sin seleccionar".to_owned(),
                                        Some(id) => tool_library.get(id)
                                            .map(|tool| tool.name.clone())
                                            .unwrap_or_else(|| "Herramienta no disponible".to_owned()),
                                    };
                                    operation_editor_grid(ui, "editor_tool", |ui| {
                                        operation_editor_label(ui, "Herramienta:");
                                        egui::ComboBox::from_id_salt("operation_editor_tool")
                                            .width(240.0)
                                            .selected_text(selected)
                                            .show_ui(ui, |ui| {
                                                ui.selectable_value(&mut draft.tool_id, None, "Sin seleccionar");
                                                for tool in &tool_library.tools {
                                                    ui.selectable_value(
                                                        &mut draft.tool_id,
                                                        Some(tool.id.clone()),
                                                        format!("{} - {} Ø{}", tool.name,
                                                            tool.geometry.kind().label(),
                                                            units.length(tool.geometry.diameter_mm(), 3)),
                                                    );
                                                }
                                            });
                                        ui.label("");
                                        ui.end_row();
                                    });
                                });
                                ui.separator();
                                ui.add_enabled_ui(!running, |ui| {
                                    operation_editor_grid(ui, "editor_tool_number", |ui| {
                                        operation_editor_label(ui, "Numero CNC:");
                                        ui.horizontal(|ui| {
                                            let mut assigned = draft.tool_number.is_some();
                                            if ui.checkbox(&mut assigned, "Asignar").changed() {
                                                draft.tool_number = assigned.then_some(1);
                                            }
                                            if let Some(number) = draft.tool_number.as_mut() {
                                                ui.add(
                                                    egui::DragValue::new(number)
                                                        .range(1..=crate::project::operations::MAX_NC_TOOL_NUMBER)
                                                        .speed(1)
                                                        .prefix("T"),
                                                );
                                            } else {
                                                ui.small("Sin T");
                                            }
                                        });
                                        ui.label("");
                                        ui.end_row();
                                    });
                                });
                                if let Some(id) = draft.tool_id.as_deref() {
                                    if let Some(tool) = tool_library.get(id) {
                                        ui.small(format!("{} · Diametro Ø{} (biblioteca)",
                                            tool.geometry.kind().label(), units.length(tool.geometry.diameter_mm(), 3)));
                                        if self.geometry_step_mm.is_none() && !matches!(&tool.geometry,
                                            crate::tools::model::ToolGeometry::BallNose { .. }
                                            | crate::tools::model::ToolGeometry::Flat { .. }
                                            | crate::tools::model::ToolGeometry::BullNose { .. }) {
                                            ui.small("Esta geometria requiere el motor Z-grid.");
                                        }
                                    } else {
                                        ui.colored_label(egui::Color32::YELLOW,
                                            "La fresa asignada no existe en la biblioteca.");
                                    }
                                }
                            }
                            OperationEditorTab::Estrategia => {
                                ui.heading("Estrategia de mecanizado");
                                let was_parallel = matches!(&draft.kind, OperationKind::ParallelTest(_));
                                let mut parallel = was_parallel;
                                ui.add_enabled_ui(!running, |ui| {
                                    operation_editor_grid(ui, "editor_strategy_select", |ui| {
                                        operation_editor_label(ui, "Estrategia:");
                                        egui::ComboBox::from_id_salt("operation_editor_strategy")
                                            .width(240.0)
                                            .selected_text(if was_parallel {
                                                "Acabado paralelo - TEST"
                                            } else {
                                                "Sin seleccionar"
                                            })
                                            .show_ui(ui, |ui| {
                                                ui.selectable_value(&mut parallel, false, "Sin seleccionar");
                                                ui.selectable_value(&mut parallel, true, "Acabado paralelo - TEST");
                                            });
                                        ui.label("");
                                        ui.end_row();
                                    });
                                });
                                if parallel != was_parallel {
                                    draft.kind = if parallel {
                                        OperationKind::ParallelTest(Parameters::default())
                                    } else {
                                        OperationKind::Placeholder
                                    };
                                }
                                if let OperationKind::ParallelTest(ref mut p) = draft.kind {
                                    ui.separator();
                                    ui.add_enabled_ui(!running, |ui| {
                                        ui.small(match self.geometry_step_mm {
                                            Some(_) => "Motor CAM: Z-grid (Opciones generales)",
                                            None => "Motor CAM: BVH (Opciones generales)",
                                        });
                                        operation_editor_grid(ui, "editor_strategy_fields", |ui| {
                                            operation_editor_label(ui, "Paso entre pasadas:");
                                            units.drag_mm_sized(ui, &mut p.stepover, 0.5, Some((0.01, 1000.0)), 112.0);
                                            ui.label(units.symbol());
                                            ui.end_row();
                                            operation_editor_label(ui, "Paso longitudinal:");
                                            units.drag_mm_sized(ui, &mut p.longitudinal, 0.1, Some((0.01, 1000.0)), 112.0);
                                            ui.label(units.symbol());
                                            ui.end_row();
                                            operation_editor_label(ui, "Sobrematerial:");
                                            units.drag_mm_sized(ui, &mut p.allowance_mm, 0.1, Some((0.0, 1_000_000.0)), 112.0);
                                            ui.horizontal(|ui| {
                                                ui.label(units.symbol());
                                                crate::icons::help_button(ui,"allowance_help","Sobrematerial",
                                                    "Material reservado para la siguiente operación. Pulsa para más información.",
                                                    "El sobrematerial se aplica radialmente (XY) y axialmente (Z), con el mismo valor en ambas direcciones.\n\nEn superficies planas horizontales o verticales, la separación geométrica ideal es el valor indicado. En superficies inclinadas puede quedar más material: por ejemplo, 0,2 mm producen aproximadamente 0,283 mm de separación normal en un plano a 45°.\n\nEsta definición es común a BVH y Z-grid. La trayectoria, la resolución de la rejilla y la máquina pueden introducir diferencias; no es una certificación de colisiones ni de material restante real.");
                                            });
                                            ui.end_row();
                                            operation_editor_label(ui, "Offset Z:");
                                            units.drag_mm_sized(ui, &mut p.offset_z_mm, 0.1, Some((-1_000_000.0, 1_000_000.0)), 112.0);
                                            ui.horizontal(|ui| {
                                                ui.label(units.symbol());
                                                crate::icons::help_button(ui,"offset_z_help","Offset Z",
                                                    "Desplazamiento vertical de los contactos.",
                                                    "Independiente del sobrematerial radial y axial. Un valor negativo puede provocar sobremecanizado.");
                                            });
                                            ui.end_row();
                                            operation_editor_label(ui, "Direccion:");
                                            ui.horizontal(|ui| {
                                                ui.radio_value(&mut p.along_x, true, "Eje X");
                                                ui.radio_value(&mut p.along_x, false, "Eje Y");
                                            });
                                            ui.label("");
                                            ui.end_row();
                                            operation_editor_label(ui, "Recorrido de pasadas:");
                                            egui::ComboBox::from_id_salt("operation_editor_pass_pattern")
                                                .width(240.0)
                                                .selected_text(p.pass_pattern.label())
                                                .show_ui(ui, |ui| {
                                                    ui.selectable_value(&mut p.pass_pattern,
                                                        RasterPattern::Unidirectional,
                                                        RasterPattern::Unidirectional.label());
                                                    ui.selectable_value(&mut p.pass_pattern,
                                                        RasterPattern::Zigzag,
                                                        RasterPattern::Zigzag.label());
                                                });
                                            ui.label("");
                                            ui.end_row();
                                        });
                                        if !p.stepover.is_finite() || p.stepover <= 0.0 || p.stepover > 1_000_000.0 {
                                            ui.colored_label(egui::Color32::YELLOW, "Paso lateral invalido");
                                        }
                                        if !p.longitudinal.is_finite() || p.longitudinal <= 0.0 || p.longitudinal > 1_000_000.0 {
                                            ui.colored_label(egui::Color32::YELLOW, "Paso longitudinal invalido");
                                        }
                                        if p.offset_z_mm < 0.0 {
                                            ui.colored_label(egui::Color32::YELLOW, "Offset Z negativo: riesgo de sobremecanizado");
                                        }
                                        if !p.allowance_mm.is_finite() || !(0.0..=1_000_000.0).contains(&p.allowance_mm) {
                                            ui.colored_label(egui::Color32::YELLOW, "Sobrematerial inválido");
                                        }
                                    });
                                } else {
                                    ui.small("Selecciona una estrategia para acceder a sus parametros.");
                                }
                            }
                            OperationEditorTab::Area => {
                                ui.heading("Area de mecanizado");
                                if let OperationKind::ParallelTest(ref mut p) = draft.kind {
                                    ui.add_enabled_ui(!running, |ui| {
                                        let mut limited = p.area_xy.is_some();
                                        ui.checkbox(&mut limited, "Limitar zona XY");
                                        if limited != p.area_xy.is_some() {
                                            p.area_xy = if limited {
                                                model_bounds.map(|bounds| {
                                                    crate::project::operations::TestAreaXY {
                                                        x_min: bounds.min[0],
                                                        x_max: bounds.max[0],
                                                        y_min: bounds.min[1],
                                                        y_max: bounds.max[1],
                                                    }
                                                })
                                            } else {
                                                None
                                            };
                                        }
                                        if let Some(area) = p.area_xy.as_mut() {
                                            ui.small(format!("Limites del modelo transformado, en {}.", units.symbol()));
                                            operation_editor_grid(ui, "editor_area_xy", |ui| {
                                                operation_editor_label(ui, "X min:");
                                                units.drag_mm_sized(ui, &mut area.x_min, 0.1, None, 112.0);
                                                ui.label(units.symbol());
                                                ui.end_row();
                                                operation_editor_label(ui, "X max:");
                                                units.drag_mm_sized(ui, &mut area.x_max, 0.1, None, 112.0);
                                                ui.label(units.symbol());
                                                ui.end_row();
                                                operation_editor_label(ui, "Y min:");
                                                units.drag_mm_sized(ui, &mut area.y_min, 0.1, None, 112.0);
                                                ui.label(units.symbol());
                                                ui.end_row();
                                                operation_editor_label(ui, "Y max:");
                                                units.drag_mm_sized(ui, &mut area.y_max, 0.1, None, 112.0);
                                                ui.label(units.symbol());
                                                ui.end_row();
                                            });
                                            if let Err(error) = area.validate() {
                                                ui.colored_label(egui::Color32::YELLOW, error);
                                            }
                                        } else {
                                            ui.small("Se utilizara el rectangulo completo del modelo STL.");
                                        }
                                    });
                                } else {
                                    ui.label("Selecciona primero una estrategia en la pestana Estrategia.");
                                }
                            }
                            OperationEditorTab::Condiciones => {
                                ui.heading("Condiciones de corte");
                                if let OperationKind::ParallelTest(ref mut p) = draft.kind {
                                    ui.add_enabled_ui(!running, |ui| {
                                        operation_editor_grid(ui, "editor_cutting_conditions", |ui| {
                                            operation_editor_label(ui, "Avance F de corte:");
                                            let feed = p.cutting_feed_mm_min.get_or_insert(1000.0);
                                            units.drag_mm_sized(ui, feed, 10.0, Some((0.0, 1_000_000.0)), 112.0);
                                            ui.label(format!("{}/min", units.symbol()));
                                            ui.end_row();
                                            operation_editor_label(ui, "Husillo S:");
                                            let rpm = p.spindle_rpm.get_or_insert(5000.0);
                                            ui.add_sized([112.0, 24.0],
                                                egui::DragValue::new(rpm)
                                                    .speed(100.0)
                                                    .range(0.0..=1_000_000.0));
                                            ui.label("rpm");
                                            ui.end_row();
                                        });
                                        if p.cutting_feed_mm_min.is_some_and(|f| !f.is_finite() || f <= 0.0 || f > 1_000_000.0) {
                                            ui.colored_label(egui::Color32::YELLOW, "F debe ser positivo");
                                        }
                                        if p.spindle_rpm.is_some_and(|s| !s.is_finite() || s <= 0.0 || s > 1_000_000.0) {
                                            ui.colored_label(egui::Color32::YELLOW, "S debe ser positivo");
                                        }
                                    });
                                } else {
                                    ui.small("Selecciona una estrategia para configurar F y S.");
                                }
                            }
                            OperationEditorTab::Movimientos => {
                                ui.heading("Movimientos");
                                if let OperationKind::ParallelTest(ref mut p) = draft.kind {
                                    ui.add_enabled_ui(!running, |ui| {
                                        operation_editor_grid(ui, "editor_motion_heights", |ui| {
                                            operation_editor_label(ui, "Aproximacion sobre bruto (+):");
                                            units.drag_mm_sized(ui, &mut p.approach_mm, 0.1, Some((0.01, 1_000_000.0)), 112.0);
                                            ui.label(units.symbol());
                                            ui.end_row();
                                        });
                                        if let Err(error) = p.validate_with_clearance(project.clearance_mm) {
                                            ui.colored_label(egui::Color32::YELLOW, error);
                                        }
                                    });
                                } else {
                                    ui.small("Selecciona una estrategia para configurar las alturas.");
                                }
                            }
                        }
                ui.separator();
                let validation = draft.validate().and_then(|()| {
                    if let OperationKind::ParallelTest(p) = &draft.kind {
                        p.validate_with_clearance(project.clearance_mm)?;
                    }
                    Ok(())
                });
                if let Err(error) = &validation {
                    ui.colored_label(egui::Color32::YELLOW, error.as_str());
                }
                let plan = if let (Some(bounds), OperationKind::ParallelTest(p)) = (model_bounds, &draft.kind) {
                    Some(resolve_cutter(tool_library, draft.tool_id.as_deref(), 1.0)
                        .and_then(|resolved| {
                            ensure_geometry_supported(*p, self.geometry_step_mm, &resolved)?;
                            let mut effective = *p;
                            // El diametro serializado es legado: no es fuente CAM.
                            effective.diameter = resolved.diameter_model();
                            SamplingPlan::for_project(bounds, effective, project.clearance_mm)
                                .and_then(|plan| plan.with_geometry(self.geometry_step_mm))
                                .and_then(|plan| plan.with_stock(project.stock.as_ref()))
                                .and_then(|plan| plan.with_memory_budget(self.memory.budget_bytes()?, project.model.as_ref().ok_or("Falta STL")?.triangles))
                        }))
                } else {
                    None
                };
                if validation.is_ok() {
                    match &plan {
                        Some(Ok(p)) => {
                            ui.small(format!("{} pasadas x {} puntos = {} consultas", p.lines, p.samples, p.total()));
                            if let Some(model)=&project.model {
                                if let Ok(bytes)=p.estimated_bytes(model.triangles) {
                                    ui.small(format!("Memoria estimada: {:.2} GiB",bytes as f64/GIB));
                                }
                            }
                        }
                        Some(Err(error)) => {
                            ui.colored_label(egui::Color32::YELLOW, error.as_str());
                        }
                        None => {
                            ui.small("Una operacion sin estrategia no puede generar.");
                        }
                    }
                }
                if !self.editor_error.is_empty() {
                    ui.colored_label(egui::Color32::LIGHT_RED, &self.editor_error);
                }
                if !running && !self.message.is_empty() && !self.message.starts_with("ERROR") {
                    ui.small(&self.message);
                }
                if let Some(result) = self.results.get(&index) {
                                        let f = result.conditions.feed_mm_min
                        .map(|n| units.feed(n, 3))
                        .unwrap_or_else(|| "sin definir".into());
                    let s = result.conditions.spindle_rpm
                        .map(|n| format!("{n:.3} rpm"))
                        .unwrap_or_else(|| "sin definir".into());
                                        ui.small(format!("Condiciones de la ultima generacion: F={f}; S={s}; visualizacion: {}", units.symbol()));
                    if result.conditions.require_configured().is_err() {
                        ui.small("F/S pendientes: la previsualizacion funciona, pero el futuro postprocesado necesitara ambos valores.");
                    }
                }
                // No dependemos del mensaje global de la ultima operacion:
                // cada resultado lleva su propio informe, invalidado con el resultado.
                if let Some(result) = self.results.get(&index) {
                    let report = &result.validation;
                    ui.separator();
                    let color = if !report.is_structurally_valid() {
                        egui::Color32::LIGHT_RED
                    } else if report.cutting_moves == 0 {
                        egui::Color32::YELLOW
                    } else {
                        egui::Color32::LIGHT_GREEN
                    };
                    ui.colored_label(
                        color,
                        format!("Validacion: {}", validation_label(report)),
                    );
                    ui.small(format!(
                        "{} movimientos revisados, {} de corte, {} incidencias.",
                        report.checked_moves, report.cutting_moves, report.issues.len()
                    ));
                    for issue in report.issues.iter().take(8) {
                        let location = match (issue.pass_index, issue.move_index) {
                            (Some(pass), Some(movement)) => {
                                format!("Pasada {}, movimiento {}", pass + 1, movement + 1)
                            }
                            (_, Some(movement)) => format!("Movimiento {}", movement + 1),
                            _ => "Operacion".to_owned(),
                        };
                        let issue_color = match issue.severity {
                            Severity::Error => egui::Color32::LIGHT_RED,
                            Severity::Warning => egui::Color32::YELLOW,
                        };
                        ui.colored_label(
                            issue_color,
                            format!("{location} - {:?}: {}", issue.code, issue.detail),
                        );
                    }
                    if report.issues.len() > 8 {
                        ui.small(format!(
                            "{} incidencias adicionales (limite visual de 8).",
                            report.issues.len() - 8
                        ));
                    }
                    ui.small(
                        "Solo integridad estructural: NO verifica colisiones, material restante, fijaciones ni seguridad CNC. Sin G-code.",
                    );
                    // Las posiciones CNC se derivan del cero ACTUAL.
                    // No se cachean: mover el origen no obliga a recalcular el contacto.
                    // La trayectoria para OpenGL sigue en coordenadas STL/modelo.
                    if let (Some(model), Some(stock)) = (&project.model, &project.stock) {
                        match WorkFrame::new(&project.origin, stock, &model.bounds) {
                            Ok(frame) => {
                                if let (Some(first), Some(last)) =
                                    (result.linked.moves.first(), result.linked.moves.last())
                                {
                                    match (
                                        frame.model_to_work(first.from),
                                        frame.model_to_work(last.to),
                                    ) {
                                        (Ok(start), Ok(end)) => {
                                            ui.small(format!(
                                                                                                "Origen trabajo ({}): inicio X{:.3} Y{:.3} Z{:.3}",
                                                units.symbol(), units.display(start[0]), units.display(start[1]), units.display(start[2])
                                            ));
                                            ui.small(format!(
                                                                                                "Fin X{:.3} Y{:.3} Z{:.3} (solo referencia)",
                                                units.display(end[0]), units.display(end[1]), units.display(end[2])
                                            ));
                                        }
                                        _ => {
                                            ui.colored_label(
                                                egui::Color32::LIGHT_RED,
                                                "Error al convertir los extremos al cero de trabajo",
                                            );
                                        }
                                    }
                                } else {
                                    ui.small("Sin movimientos que transformar al origen de trabajo");
                                }
                            }
                            Err(error) => {
                                ui.colored_label(
                                    egui::Color32::YELLOW,
                                    format!("Origen de trabajo: {error}"),
                                );
                            }
                        }
                    }
                }
                validation
                }).inner;
                ui.separator();
                ui.horizontal(|ui| {
                    let can_accept = !running && validation.is_ok();
                    if ui.add_enabled(can_accept, egui::Button::new("Aceptar")).clicked() {
                        accept = true;
                    }
                    if ui.button("Cancelar").clicked() {
                        cancel_edit = true;
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.add_enabled(!running, egui::Button::new("Eliminar")).clicked() {
                            confirm_delete = true;
                        }
                    });
                });
                ui.allocate_ui(egui::vec2(ui.available_width(), ui.spacing().interact_size.y + 8.0), |ui| {
                    if confirm_delete && !running {
                        ui.horizontal(|ui| {
                        ui.colored_label(egui::Color32::LIGHT_RED, "¿Eliminar definitivamente esta operación?");
                        if ui.button("Sí, eliminar").clicked() {
                            delete_now = true;
                        }
                        if ui.button("No").clicked() {
                            confirm_delete = false;
                        }
                        });
                    }
                });
            });

        if delete_now {
            // Se elimina la operacion seleccionada, no los cambios sin confirmar.
            // No se permite borrar mientras un calculo esta en curso.
            self.operation_deleted(index);
            project.operations.items.remove(index);
            project.selection = match project.selection {
                crate::project::selection::Selection::Operation(i) if i == index => {
                    crate::project::selection::Selection::Operations
                }
                crate::project::selection::Selection::Operation(i) if i > index => {
                    crate::project::selection::Selection::Operation(i - 1)
                }
                other => other,
            };
            self.confirm_delete_operation = false;
            ctx.request_repaint();
            return;
        }
        if accept {
            // Aplicar una unica vez: el proyecto solo cambia al aceptar o generar.
            if let Some(op) = project.operations.items.get_mut(index) {
                let modified =
                    op.name != draft.name || op.kind != draft.kind || op.tool_id != draft.tool_id;
                op.tool_number = draft.tool_number;
                if modified {
                    op.name = draft.name.clone();
                    op.kind = draft.kind.clone();
                    op.tool_id = draft.tool_id.clone();
                    op.status = OperationStatus::NotCalculated;
                    self.results.remove(&index);
                    self.message = "Configuracion cambiada. Pendiente de recalcular.".into();
                }
            }
            self.editor_error.clear();
        }
        if !window_open || cancel_edit || accept {
            self.editing = None;
            self.confirm_delete_operation = false;
            self.editor_draft = None;
            self.editor_error.clear();
        } else {
            self.editor_draft = Some(draft);
            self.editor_tab = tab;
            self.confirm_delete_operation = confirm_delete;
        }
    }

    /// Una pareja de SOLIDOS 3D por operacion visible, usando los extremos reales
    /// de la secuencia. El visor normaliza las coordenadas solo para el render.
    pub fn marker_instances_3d(
        &self,
        model: &ModelReference,
        project: &Project,
    ) -> Vec<crate::cam_markers_3d::Marker3d> {
        use crate::cam_markers_3d::{Marker3d, MarkerKind};
        let mut markers = Vec::with_capacity(self.results.len().saturating_mul(2));
        let mut indices: Vec<usize> = self.results.keys().copied().collect();
        indices.sort_unstable();
        for index in indices {
            if !project
                .operations
                .items
                .get(index)
                .is_some_and(|op| op.visible)
            {
                continue;
            }
            let path = &self.results[&index].linked;
            let Some((first, last)) = operation_marker_positions(path) else {
                continue;
            };
            if let (Some(start), Some(finish)) =
                (model.visual_point(first), model.visual_point(last))
            {
                markers.push(Marker3d {
                    position: start,
                    kind: MarkerKind::StartCone,
                    direction: first_marker_motion_direction(path, model),
                });
                markers.push(Marker3d {
                    position: finish,
                    kind: MarkerKind::FinishSphere,
                    direction: Vec3::Z,
                });
            }
        }
        markers
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "Contrato de render existente: camara y contexto explicitos; no modificar la geometria"
    )]
    pub fn paint(
        &self,
        ui: &egui::Ui,
        rect: egui::Rect,
        model: &ModelReference,
        project: &Project,
        show_planner_links: bool,
        yaw: f32,
        pitch: f32,
        zoom: f32,
        pan: Vec3,
        projection: crate::navigation::Projection,
    ) {
        if self.results.is_empty() {
            return;
        }
        let mvp = crate::navigation::view_projection_mode(
            yaw,
            pitch,
            zoom,
            rect.width() / rect.height().max(1.0),
            pan,
            projection,
        );
        let painter = ui.painter().with_clip_rect(rect);
        let project_point = |xyz: [f64; 3]| -> Option<egui::Pos2> {
            let pos = model.visual_point(xyz)?;
            let clip = mvp * pos.extend(1.0);
            if !clip.is_finite() || clip.w <= 0.0 {
                return None;
            }
            let ndc = clip.truncate() / clip.w;
            if !ndc.is_finite()
                || ndc.x.abs() > 1.0
                || ndc.y.abs() > 1.0
                || !(-1.0..=1.0).contains(&ndc.z)
            {
                return None;
            }
            Some(
                rect.center()
                    + egui::vec2(ndc.x * rect.width() * 0.5, -ndc.y * rect.height() * 0.5),
            )
        };
        let mut indices: Vec<_> = self.results.keys().copied().collect();
        indices.sort_unstable();
        for index in indices {
            if !project
                .operations
                .items
                .get(index)
                .is_some_and(|op| op.visible)
            {
                continue;
            }
            let result = &self.results[&index];
            let blue = egui::Color32::from_rgb(45, 150, 250);
            let red = egui::Color32::from_rgb(244, 66, 76);
            // Pintar primero enlaces propuestos azules y despues movimientos
            // controlados rojos. No implican que un G0 sea seguro en maquina.
            let stride = result
                .linked
                .moves
                .len()
                .div_ceil(CAM_PREVIEW_MOVE_BUDGET)
                .max(1);
            for rapid_pass in [true, false] {
                for movement in result.linked.moves.iter().step_by(stride) {
                    let rapid = movement.kind == PlannedMoveKind::RapidTraverse;
                    if rapid != rapid_pass {
                        continue;
                    }
                    if let (Some(a), Some(b)) =
                        (project_point(movement.from), project_point(movement.to))
                    {
                        let color = if rapid { blue } else { red };
                        painter.line_segment([a, b], egui::Stroke::new(1.8, color));
                    }
                }
            }
        }
        if show_planner_links {
            let links = planner_preview_links(project, |index| {
                let (path, _) = self.results.nc_result(index)?;
                let (first, last) = operation_marker_positions(path)?;
                if first[2] != path.clearance_z || last[2] != path.clearance_z {
                    return None;
                }
                Some((first, last))
            });
            let green = egui::Color32::from_rgb(40, 220, 95);
            for (from, to) in links {
                if let (Some(a), Some(b)) = (project_point(from), project_point(to)) {
                    painter.line_segment([a, b], egui::Stroke::new(2.2, green));
                }
            }
        }
        painter.text(
            rect.left_top() + egui::vec2(12.0, 64.0),
            egui::Align2::LEFT_TOP,
            format!(
                "PARALELO TEST · {} operaciones · G0 AZUL · aproximacion/corte/retirada ROJO{} · NO ejecutar",
                self.results.len(),
                if show_planner_links { " · enlaces VERDES" } else { "" }
            ),
            egui::FontId::monospace(12.0),
            egui::Color32::WHITE,
        );
    }
}

/// Proyecta los enlaces neutrales del planificador sin copiar trayectorias CAM.
/// Solo consume extremos de operaciones activas y listas, en orden de proyecto.
/// Una activa pendiente interrumpe la cadena: no se inventan saltos sobre ella.
/// Solo se dibuja el enlace de entrada si su operacion de destino es visible.
/// Una operacion oculta sigue participando en la cadena de extremos activos.
fn planner_preview_links(
    project: &Project,
    mut endpoints: impl FnMut(usize) -> Option<([f64; 3], [f64; 3])>,
) -> Vec<([f64; 3], [f64; 3])> {
    let (Some(model), Some(stock)) = (&project.model, &project.stock) else {
        return Vec::new();
    };
    let Ok(frame) = WorkFrame::new(&project.origin, stock, &model.bounds) else {
        return Vec::new();
    };
    let mut links = Vec::new();
    let mut previous: Option<[f64; 3]> = None;
    for (index, operation) in project.operations.items.iter().enumerate() {
        if !operation.active {
            continue;
        }
        if operation.status != OperationStatus::Ready {
            previous = None;
            continue;
        }
        let current = endpoints(index).and_then(|(first, last)| {
            // Mismo contrato que el NC conjunto: inicio y fin en despeje.
            if first[2] != last[2] {
                return None;
            }
            Some((
                frame.model_to_work(first).ok()?,
                frame.model_to_work(last).ok()?,
            ))
        });
        let Some((first, last)) = current else {
            previous = None;
            continue;
        };
        if operation.visible
            && let Some(from) = previous
        {
            let planned = cam_libre_visor::cam_plan::transition(from, first, from[2], first[2]);
            for movement in planned.into_iter().flatten() {
                let Ok(a) =
                    project
                        .origin
                        .work_to_model(stock, &model.bounds, movement.from_work_mm)
                else {
                    continue;
                };
                let Ok(b) = project
                    .origin
                    .work_to_model(stock, &model.bounds, movement.to_work_mm)
                else {
                    continue;
                };
                links.push((a, b));
            }
        }
        previous = Some(last);
    }
    links
}

#[cfg(test)]
mod planner_preview_tests {
    use super::*;

    fn fixture() -> (Project, [([f64; 3], [f64; 3]); 3]) {
        let mut project = Project::default();
        let bounds = Bounds {
            min: [0.0; 3],
            max: [10.0; 3],
        };
        project.model = Some(ModelReference {
            name: "links.stl".into(),
            bounds,
            raw_bounds: bounds,
            triangles: 1,
            size_bytes: 134,
        });
        project.stock = Some(crate::project::stock::Stock::from_bounds(&bounds));
        for _ in 0..3 {
            let i = project.operations.add_new().unwrap();
            project.operations.items[i].status = OperationStatus::Ready;
            project.operations.items[i].active = true;
        }
        (
            project,
            [
                ([0.0, 1.0, 20.0], [1.0, 1.0, 20.0]),
                ([3.0, 3.0, 20.0], [4.0, 3.0, 20.0]),
                ([6.0, 6.0, 20.0], [7.0, 6.0, 20.0]),
            ],
        )
    }

    #[test]
    fn links_follow_destination_visibility_without_changing_active_order() {
        let (mut project, mut ends) = fixture();
        let expected = vec![(ends[0].1, ends[1].0), (ends[1].1, ends[2].0)];
        for mask in 0..8 {
            for (i, op) in project.operations.items.iter_mut().enumerate() {
                op.visible = mask & (1 << i) != 0;
            }
            let visible: Vec<_> = expected
                .iter()
                .copied()
                .enumerate()
                .filter_map(|(i, link)| (mask & (1 << (i + 1)) != 0).then_some(link))
                .collect();
            assert_eq!(planner_preview_links(&project, |i| Some(ends[i])), visible);
        }
        // Desactivar no equivale a ocultar: el plan enlaza la anterior activa.
        project.operations.items[1].visible = false;
        project.operations.items[1].active = false;
        assert_eq!(
            planner_preview_links(&project, |i| Some(ends[i])),
            vec![(ends[0].1, ends[2].0)]
        );
        project.operations.items[1].active = true;
        project.operations.items[1].visible = true;
        assert!(project.operations.move_item(1, 2));
        ends.swap(1, 2);
        assert_eq!(
            planner_preview_links(&project, |i| Some(ends[i])),
            vec![(ends[0].1, ends[1].0), (ends[1].1, ends[2].0)]
        );
    }

    #[test]
    fn pending_missing_and_coincident_endpoints_do_not_invent_links() {
        let (mut project, mut ends) = fixture();
        project.operations.items[1].status = OperationStatus::NotCalculated;
        assert!(planner_preview_links(&project, |i| Some(ends[i])).is_empty());
        // Ocultar una activa pendiente no permite inventar un enlace sobre ella.
        project.operations.items[1].visible = false;
        assert!(planner_preview_links(&project, |i| Some(ends[i])).is_empty());
        project.operations.items[1].visible = true;
        project.operations.items[1].status = OperationStatus::Ready;
        assert!(planner_preview_links(&project, |i| (i != 1).then_some(ends[i])).is_empty());
        ends[1].0 = ends[0].1;
        ends[2].0 = ends[1].1;
        assert!(planner_preview_links(&project, |i| Some(ends[i])).is_empty());
    }

    #[test]
    fn preview_links_survive_yaw_but_not_unsupported_tilt() {
        let (mut project, ends) = fixture();
        project.origin.rotation_degrees[2] = 37.0;
        let links = planner_preview_links(&project, |i| Some(ends[i]));
        let expected = [(ends[0].1, ends[1].0), (ends[1].1, ends[2].0)];
        assert_eq!(links.len(), expected.len());
        for ((a, b), (x, y)) in links.into_iter().zip(expected) {
            for i in 0..3 {
                assert!((a[i] - x[i]).abs() < 1e-10);
                assert!((b[i] - y[i]).abs() < 1e-10);
            }
        }
        project.origin.rotation_degrees[0] = 15.0;
        assert!(planner_preview_links(&project, |i| Some(ends[i])).is_empty());
    }
}

/// Los extremos pertenecen a la secuencia TOTAL de movimientos de la operacion,
/// no al inicio/final de cada pasada ni al primer/ultimo punto de corte.
/// Direccion 3D del primer movimiento efectivo, no la orientacion de camara.
/// La malla del cono tiene base en el inicio y punta en el sentido de avance.
fn first_marker_motion_direction(path: &PlannedToolpath, model: &ModelReference) -> Vec3 {
    for movement in &path.moves {
        let (Some(from), Some(to)) = (
            model.visual_point(movement.from),
            model.visual_point(movement.to),
        ) else {
            continue;
        };
        let delta = to - from;
        if delta.is_finite() && delta.length_squared() > 1.0e-12 {
            return delta.normalize();
        }
    }
    // Si no hay ningun desplazamiento representable, usar la vertical de entrada.
    Vec3::NEG_Z
}

fn operation_marker_positions(path: &PlannedToolpath) -> Option<([f64; 3], [f64; 3])> {
    Some((path.moves.first()?.from, path.moves.last()?.to))
}

#[cfg(test)]
mod cone_direction_tests {
    use super::*;
    use cam_libre_visor::toolpath_links::PlannedMove;

    fn reference() -> ModelReference {
        ModelReference {
            name: "marker_test".into(),
            bounds: Bounds {
                min: [0.0, 0.0, 0.0],
                max: [10.0, 10.0, 10.0],
            },
            raw_bounds: Bounds {
                min: [0.0, 0.0, 0.0],
                max: [10.0, 10.0, 10.0],
            },
            triangles: 1,
            size_bytes: 0,
        }
    }

    #[test]
    fn cone_points_along_first_nonzero_motion_not_upwards() {
        let path = PlannedToolpath {
            moves: vec![
                PlannedMove {
                    kind: PlannedMoveKind::Approach,
                    from: [2.0, 3.0, 8.0],
                    to: [2.0, 3.0, 8.0],
                    pass_index: 0,
                },
                PlannedMove {
                    kind: PlannedMoveKind::Approach,
                    from: [2.0, 3.0, 8.0],
                    to: [2.0, 3.0, 6.0],
                    pass_index: 0,
                },
            ],
            ..Default::default()
        };
        assert_eq!(
            first_marker_motion_direction(&path, &reference()),
            Vec3::NEG_Z
        );
        let horizontal = PlannedToolpath {
            moves: vec![PlannedMove {
                kind: PlannedMoveKind::Cutting,
                from: [2.0, 3.0, 6.0],
                to: [4.0, 3.0, 6.0],
                pass_index: 0,
            }],
            ..Default::default()
        };
        assert_eq!(
            first_marker_motion_direction(&horizontal, &reference()),
            Vec3::X
        );
        assert_eq!(
            first_marker_motion_direction(&PlannedToolpath::default(), &reference()),
            Vec3::NEG_Z
        );
    }
}

#[cfg(test)]
mod operation_editor_tabs_tests {
    use super::*;

    #[test]
    fn calculate_without_strategy_refuses_to_start() {
        let mut project = Project::default();
        let index = project.operations.add_new().unwrap();
        let mut panel = TestParallelPanel::default();
        let error = panel
            .calculate_operation(
                index,
                &mut project,
                None,
                &ToolLibrary::default(),
                &egui::Context::default(),
            )
            .unwrap_err();
        assert!(error.contains("estrategia"));
        assert!(!panel.calculation_running());
    }

    #[test]
    fn opening_an_empty_operation_preserves_it_until_commit() {
        let mut project = Project::default();
        let index = project.operations.add_new().unwrap();
        let original = project.operations.items[index].name.clone();
        let mut panel = TestParallelPanel::default();
        panel.open_editor(index, &project);
        let draft = panel.editor_draft.as_mut().unwrap();
        draft.name = "Mecanizado personalizado".into();
        draft.kind = OperationKind::ParallelTest(Parameters::default());
        assert_eq!(project.operations.items[index].name, original);
        assert!(matches!(
            &project.operations.items[index].kind,
            OperationKind::Placeholder
        ));
    }

    #[test]
    fn validates_name_and_test_strategy_parameters() {
        let mut draft = OperationEditorDraft {
            name: " ".into(),
            kind: OperationKind::Placeholder,
            tool_id: None,
            tool_number: None,
        };
        assert!(draft.validate().is_err());
        draft.name = "Operacion A".into();
        assert!(draft.validate().is_ok());
        draft.tool_number = Some(0);
        assert!(draft.validate().is_err());
        draft.tool_number = Some(12);
        assert!(draft.validate().is_ok());
        let p = Parameters {
            stepover: -1.0,
            ..Default::default()
        };
        draft.kind = OperationKind::ParallelTest(p);
        assert!(draft.validate().is_err());
    }
}

#[cfg(test)]
mod deletion_index_tests {
    use super::*;

    #[test]
    fn moving_operations_preserves_editor_index() {
        let mut panel = TestParallelPanel {
            editing: Some(2),
            ..Default::default()
        };
        panel.operation_moved(2, 0);
        assert_eq!(panel.editing, Some(0));
        panel.operation_moved(0, 2);
        assert_eq!(panel.editing, Some(2));
    }

    #[test]
    fn deletion_removes_the_entry_and_reindexes_later_operations() {
        assert_eq!(index_after_delete(0, 1), Some(0));
        assert_eq!(index_after_delete(1, 1), None);
        assert_eq!(index_after_delete(2, 1), Some(1));
        assert_eq!(index_after_delete(3, 1), Some(2));
        let mut panel = TestParallelPanel {
            editing: Some(3),
            ..Default::default()
        };
        panel.operation_deleted(1);
        assert_eq!(panel.editing, Some(2));
        assert!(panel.results.is_empty());
    }
}

#[cfg(test)]
mod library_sync_tests {
    use super::*;
    use crate::tools::model::{Tool, ToolGeometry, ToolKind};

    pub(super) fn fixture() -> (Project, ToolLibrary, String, usize, PathBuf, CamProvenance) {
        let mut lib = ToolLibrary::default();
        let mut tool = Tool::blank(ToolKind::BallNose);
        tool.name = "Esferica".into();
        tool.geometry = ToolGeometry::BallNose {
            cutting_diameter_mm: 4.0,
        };
        tool.cutting_length_mm = 15.0;
        tool.shank_diameter_mm = 4.0;
        tool.total_length_mm = 30.0;
        let id = lib.add(tool).unwrap();
        let signature = resolve_cutter(&lib, Some(&id), 1.0).unwrap().signature;
        let mut project = Project::default();
        let bounds = Bounds {
            min: [0.0; 3],
            max: [3.0; 3],
        };
        project.model = Some(crate::project::model::ModelReference {
            name: "patron.stl".into(),
            bounds,
            raw_bounds: bounds,
            triangles: 1,
            size_bytes: 134,
        });
        project.stock = Some(crate::project::stock::Stock::from_bounds(&bounds));
        let index = project.operations.add_new().unwrap();
        project.operations.items[index].kind = OperationKind::ParallelTest(Parameters::default());
        project.operations.items[index].tool_id = Some(id.clone());
        project.operations.items[index].status = OperationStatus::Ready;
        static NEXT_FIXTURE: AtomicUsize = AtomicUsize::new(0);
        let stl_path = std::env::temp_dir().join(format!(
            "lagucam_p1a_sync_{}_{}.stl",
            std::process::id(),
            NEXT_FIXTURE.fetch_add(1, Ordering::Relaxed)
        ));
        let mut bytes = vec![0u8; 134];
        bytes[80..84].copy_from_slice(&1u32.to_le_bytes());
        fs::write(&stl_path, bytes).unwrap();
        let provenance =
            CamProvenance::capture(&project, index, &stl_path, signature, None).unwrap();
        (project, lib, id, index, stl_path, provenance)
    }

    #[test]
    fn changing_geometry_or_deleting_tool_invalidates_cached_preview() {
        let (mut project, mut lib, id, index, stl_path, provenance) = fixture();
        let mut panel = TestParallelPanel::default();
        panel.results.publish(
            index,
            CamResult {
                linked: PlannedToolpath::default(),
                validation: ValidationReport::default(),
                conditions: CuttingConditions::default(),
                details: StrategyResultDetails::Parallel(ParallelResultDetails {
                    calculation_report: None,
                    toolpath: Toolpath::default(),
                    contacts: 0,
                    lines_count: 0,
                    samples_per_line: 0,
                }),
            },
            provenance,
        );
        panel.sync_tools(&mut project, &lib);
        assert!(panel.results.contains_key(&index));

        let mut updated = lib.get(&id).unwrap().clone();
        updated.name = "Nuevo nombre".into();
        lib.replace(updated).unwrap();
        panel.sync_tools(&mut project, &lib);
        assert!(panel.results.contains_key(&index));

        let mut updated = lib.get(&id).unwrap().clone();
        updated.geometry = ToolGeometry::BallNose {
            cutting_diameter_mm: 6.0,
        };
        lib.replace(updated).unwrap();
        panel.sync_tools(&mut project, &lib);
        assert!(!panel.results.contains_key(&index));
        assert!(matches!(
            project.operations.items[index].status,
            OperationStatus::NotCalculated
        ));
        fs::remove_file(stl_path).unwrap();
    }
}

#[cfg(test)]
mod global_marker_tests {
    use super::*;

    #[test]
    fn markers_follow_first_and_last_move_even_with_two_zigzag_passes() {
        let rows = vec![
            vec![Some([0.0, 0.0, 1.0]), Some([1.0, 0.0, 1.0])],
            vec![Some([0.0, 1.0, 2.0]), Some([1.0, 1.0, 2.0])],
        ];
        let path =
            Toolpath::from_contact_grid_with_pattern(rows, 4, RasterPattern::Zigzag).unwrap();
        let movements = PlannedToolpath::from_toolpath(&path, 3.0, 2.0, 10.0).unwrap();
        assert_eq!(
            operation_marker_positions(&movements),
            Some(([0.0, 0.0, 13.0], [0.0, 1.0, 13.0]))
        );
        assert!(movements.moves.len() > 2);
    }

    #[test]
    fn empty_operation_has_no_start_or_finish_marker() {
        assert!(operation_marker_positions(&PlannedToolpath::default()).is_none());
    }
}

#[cfg(test)]
mod validation_integration_tests {
    use super::*;

    fn make_raster(with_cuts: bool) -> Toolpath {
        let points = if with_cuts {
            vec![vec![Some([0.0, 0.0, 1.0]), Some([1.0, 0.0, 1.5])]]
        } else {
            vec![vec![None, None]]
        };
        Toolpath::from_contact_grid_with_pattern(points, 2, RasterPattern::Unidirectional).unwrap()
    }

    fn test_outcome(with_cuts: bool) -> CamResult {
        let toolpath = make_raster(with_cuts);
        let linked = PlannedToolpath::from_toolpath(&toolpath, 4.0, 2.0, 10.0).unwrap();
        let validation = validate_planned_toolpath(&linked);
        CamResult {
            linked,
            validation,
            conditions: CuttingConditions::default(),
            details: StrategyResultDetails::Parallel(ParallelResultDetails {
                calculation_report: None,
                toolpath,
                contacts: if with_cuts { 2 } else { 0 },
                lines_count: 1,
                samples_per_line: 2,
            }),
        }
    }

    #[test]
    fn generated_cutting_path_has_a_report_and_ready_status() {
        let result = test_outcome(true);
        assert!(result.validation.is_structurally_valid());
        assert_eq!(result.validation.checked_moves, result.linked.moves.len());
        assert!(result.validation.cutting_moves > 0);
        assert_eq!(
            validation_operation_status(&result.validation),
            OperationStatus::Ready
        );
        assert_eq!(
            validation_label(&result.validation),
            "CORRECTA estructuralmente"
        );
    }

    #[test]
    fn invalid_toolpath_is_reported_without_changing_geometry() {
        let mut result = test_outcome(true);
        let untouched = result.linked.clone();
        result.linked.moves[0].to[0] += 1.0; // aproximacion oblicua, invalida
        result.validation = validate_planned_toolpath(&result.linked);
        assert_eq!(
            validation_operation_status(&result.validation),
            OperationStatus::Error
        );
        assert!(
            result
                .validation
                .issues
                .iter()
                .any(|x| x.move_index == Some(0))
        );
        assert_eq!(result.details.parallel().toolpath.contact_points, 2);
        assert_ne!(result.linked, untouched); // la alteracion proviene solo del test
    }

    #[test]
    fn no_cut_is_a_warning_and_never_marked_ready() {
        let result = test_outcome(false);
        assert!(result.validation.is_structurally_valid());
        assert_eq!(result.validation.cutting_moves, 0);
        assert_eq!(
            validation_operation_status(&result.validation),
            OperationStatus::NotCalculated
        );
        assert_eq!(
            validation_label(&result.validation),
            "SIN MECANIZADO (aviso)"
        );
    }

    #[test]
    fn nc_snapshot_shares_cam_outcome_without_copying_moves() {
        let (mut project, _library, _tool_id, index, stl_path, provenance) =
            super::library_sync_tests::fixture();
        let second = project.operations.items[0].clone();
        project.operations.items.push(second);
        let third = project.operations.items[0].clone();
        project.operations.items.push(third);
        project.operations.items[1].active = false;
        let mut results = CamResults::default();
        results.publish(index, test_outcome(true), provenance.clone());
        results.publish(1, test_outcome(true), provenance.clone());
        results.publish(2, test_outcome(true), provenance.clone());
        let snapshot = crate::nc_job::Scope::Prefix(Some(1)).snapshot(&project, &results);
        assert_eq!(snapshot.len(), 2);
        assert!(snapshot.get(&2).is_none());
        let active = crate::nc_job::Scope::Prefix(None).snapshot(&project, &results);
        assert!(active.get(&1).is_none());
        let one = crate::nc_job::Scope::One(1).snapshot(&project, &results);
        assert_eq!(one.len(), 1);
        let id = results.nc_result_id(index).unwrap();
        let signature = results.nc_tool_signature(index).unwrap();
        assert!(std::ptr::eq(&results[&index], &snapshot[&index]));
        assert!(std::ptr::eq(
            results.provenance(&index).unwrap(),
            snapshot.provenance(&index).unwrap()
        ));
        results.publish(index, test_outcome(true), provenance);
        assert_ne!(results.nc_result_id(index), Some(id));
        results.clear();
        assert!(!snapshot[&index].linked.moves.is_empty());
        assert_eq!(snapshot.nc_result_id(index), Some(id));
        assert_eq!(snapshot.nc_tool_signature(index), Some(signature));
        fs::remove_file(stl_path).unwrap();
    }

    #[test]
    fn report_is_kept_per_operation_and_reindexed_on_deletion() {
        let (mut project, _library, _tool_id, index, stl_path, provenance) =
            super::library_sync_tests::fixture();
        assert_eq!(index, 0);
        let second = project.operations.items[0].clone();
        project.operations.items.push(second);
        let signature = provenance.tool_signature().clone();
        let second_provenance =
            CamProvenance::capture(&project, 1, &stl_path, signature.clone(), None).unwrap();
        let mut panel = TestParallelPanel::default();
        panel.results.publish(0, test_outcome(false), provenance);
        panel
            .results
            .publish(1, test_outcome(true), second_provenance.clone());
        assert_eq!(panel.results[&0].validation.cutting_moves, 0);
        assert_eq!(panel.results[&1].validation.cutting_moves, 1);
        assert!(panel.results.nc_result(0).is_none());
        assert!(panel.results.nc_result_id(0).is_none());
        assert!(panel.results.nc_tool_signature(0).is_none());
        let id = panel.results.nc_result_id(1).unwrap();
        assert_eq!(panel.results.nc_tool_signature(1), Some(signature.clone()));
        let (path, _) = panel.results.nc_result(1).unwrap();
        assert!(std::ptr::eq(path, &panel.results[&1].linked));
        panel.operation_moved(1, 0);
        assert_eq!(panel.results.nc_result_id(0), Some(id));
        assert_eq!(panel.results.nc_tool_signature(0), Some(signature.clone()));
        assert!(panel.results.nc_result(1).is_none());
        panel.operation_moved(0, 1);
        panel.operation_deleted(0);
        assert_eq!(panel.results.len(), 1);
        assert_eq!(panel.results[&0].validation.cutting_moves, 1);
        assert_eq!(panel.results.nc_result_id(0), Some(id));
        assert_eq!(panel.results.nc_tool_signature(0), Some(signature));
        // Recalcular publica una identidad nueva. Un error conserva el informe,
        // pero no se ofrece como trayectoria NC utilizable.
        panel
            .results
            .publish(0, test_outcome(true), second_provenance.clone());
        assert_ne!(panel.results.nc_result_id(0).unwrap(), id);
        let mut invalid = test_outcome(true);
        invalid.linked.moves[0].to[0] += 1.0;
        invalid.validation = validate_planned_toolpath(&invalid.linked);
        panel.results.publish(0, invalid, second_provenance);
        assert!(panel.results.get(&0).is_some());
        assert!(panel.results.nc_result(0).is_none());
        assert!(panel.results.nc_result_id(0).is_none());
        assert!(panel.results.nc_tool_signature(0).is_none());
        panel.clear_source();
        assert!(panel.results.is_empty());
        fs::remove_file(stl_path).unwrap();
    }
}
