#![cfg_attr(all(not(debug_assertions), not(test)), windows_subsystem = "windows")]

mod cam_batch;
mod cam_combined_nc;
mod cam_execution;
mod cam_geometry_cache;
mod cam_markers_3d;
mod cam_metrics;
// Se conecta al ejecutar las operaciones dependientes en la siguiente fase.
#[allow(
    dead_code,
    reason = "Adaptador de prefijo antes de integrar la invalidacion transitiva"
)]
mod cam_material_prefix;
mod cam_panel;
mod cam_results;
mod cam_session;
mod cnc_files_ui;
mod cube_gesture;
mod diagnostics;
mod gizmo_projection;
mod grid_render;
mod icons;
mod information_ui;
mod local_nc_files;
mod machine_ui;
mod material_ui;
mod motion_height_gizmo;
mod nav_cube;
mod navigation;
mod nc_export_ui;
mod nc_job;
mod nc_playback_ui;
mod nc_scene_gl;
mod nc_tool_link;
mod nc_tool_overlay;
mod obstacle_gizmo;
mod operation_area_gizmo;
mod operation_editor;
mod options;
mod origin_gizmo;
mod overlay;
mod panel_layout;
mod portable;
mod post_ui;
mod preview;
mod project;
mod project_ui;
mod recent_projects;
mod render;
mod ruler_overlay;
#[allow(dead_code)] // Diagnostico experimental fuera de la UI; conservar contratos y pruebas.
mod sample_direct;
#[allow(dead_code)] // Diagnostico experimental fuera de la UI; conservar contratos y pruebas.
mod sample_overlay;
mod scene_pick;
#[allow(dead_code)] // Diagnostico experimental fuera de la UI; conservar contratos y pruebas.
mod section_overlay;
mod simulation_clock;
mod sparse_runtime;
mod sparse_scene_gpu;
mod stl;
mod stock_gizmo;
mod stock_render;
mod strategies;
mod task_progress;
mod tools;
mod tools_profile;
mod tools_ui;
mod work_units;
mod workspace_gizmo;
mod workspace_render;

use eframe::{egui, egui_glow, glow};
use egui::mutex::Mutex;
use preview::LoadEvent;
use project::persistence;
use std::{
    path::PathBuf,
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicU32, Ordering},
        mpsc::{self, Receiver},
    },
    time::{Duration, Instant},
};

struct PendingSuccess {
    info: stl::StlInfo,
    time_seconds: f32,
}

struct OpeningProject {
    document: persistence::ProjectDocument,
    path: PathBuf,
    relocated: bool,
    warning: Option<String>,
}

#[derive(Clone)]
enum FileAction {
    New,
    OpenProject,
    OpenRecent(PathBuf),
    OpenStl,
    Exit,
}

type PickResult = Result<Option<glam::Vec3>, String>;
type PickMailbox = Arc<Mutex<Option<PickResult>>>;

/// El clic se procesa en el callback GL. Un arrastre que llegue antes del
/// resultado se acumula y se ejecuta solo cuando se conoce el nuevo pivote.
/// Este estado pertenece a la UI, no a un formato de geometria.
#[derive(Default)]
struct PivotPress {
    active: bool,
    waiting_for_hit: bool,
    deferred_drag: egui::Vec2,
}

impl PivotPress {
    fn start(&mut self) {
        self.active = true;
        self.waiting_for_hit = true;
        self.deferred_drag = egui::Vec2::ZERO;
    }

    /// La liberacion oculta la marca; no elimina el pivote seleccionado.
    /// Tampoco cancela una consulta GPU pendiente de resultado.
    fn sync_held(&mut self, held: bool) {
        if !held {
            self.active = false;
        }
    }

    fn marker_visible(&self) -> bool {
        self.active && !self.waiting_for_hit
    }

    fn motion(&mut self, delta: egui::Vec2) -> Option<egui::Vec2> {
        if self.waiting_for_hit {
            self.deferred_drag += delta;
            None
        } else {
            Some(delta)
        }
    }

    fn complete(&mut self) -> egui::Vec2 {
        self.waiting_for_hit = false;
        std::mem::take(&mut self.deferred_drag)
    }
}

/// Asigna acciones de navegacion a botones. No depende del tipo de modelo.
/// Las asignaciones son iniciales; una futura UI podra cambiarlas sin reescribir
/// la orbita, el zoom o el selector de superficies.
#[derive(Clone, Copy)]
struct NavigationBindings {
    orbit: egui::PointerButton,
    pan: [egui::PointerButton; 2],
}

impl Default for NavigationBindings {
    fn default() -> Self {
        Self {
            orbit: egui::PointerButton::Primary,
            pan: [egui::PointerButton::Secondary, egui::PointerButton::Middle],
        }
    }
}

impl NavigationBindings {
    fn orbit_down(self, ctx: &egui::Context) -> bool {
        ctx.input(|i| i.pointer.button_down(self.orbit))
    }

    fn orbit_pressed(self, ctx: &egui::Context) -> bool {
        ctx.input(|i| i.pointer.button_pressed(self.orbit))
    }

    fn orbit_dragged(self, response: &egui::Response) -> bool {
        response.dragged_by(self.orbit)
    }

    fn pan_dragged(self, response: &egui::Response) -> bool {
        self.pan.iter().any(|button| response.dragged_by(*button))
    }
}

struct App {
    renderer: Arc<Mutex<render::Render3d>>,
    stock_renderer: Arc<Mutex<stock_render::StockRenderer>>,
    workspace_renderer: Arc<workspace_render::WorkspaceRenderer>,
    grid_renderer: Arc<grid_render::GridRenderer>,
    cam_marker_renderer: Arc<Mutex<cam_markers_3d::MarkerRenderer3d>>,
    project: project::Project,
    property_error: String,
    sample_profiles: Option<sample_overlay::Profiles>,
    section_profiles: Option<section_overlay::Sections>,
    sample_profile_job: Option<sample_direct::ProfileJob>,
    tool_library: tools::model::ToolLibrary,
    tool_library_path: Option<PathBuf>,
    tool_ui: tools_ui::ToolUi,
    post_ui: post_ui::PostUi,
    machine_ui: machine_ui::MachineUi,
    nc_export_ui: nc_export_ui::NcExportUi,
    nc_batch_export: cam_combined_nc::NcBatchExportUi,
    nc_playback_ui: nc_playback_ui::NcPlaybackUi,
    cam: cam_session::CamSession,
    operation_editor: operation_editor::OperationEditor,
    cam_panel: cam_panel::CamPanel,
    pending_cam_command: Option<project_ui::OperationCommand>,
    batch_calculation: Option<cam_batch::BatchCalculation>,
    cam_progress_started: Option<Instant>,
    cam_failure: Option<String>,
    project_path: Option<PathBuf>,
    recent_projects: recent_projects::RecentProjects,
    current_stl_path: Option<PathBuf>,
    pending_stl_path: Option<PathBuf>,
    opening_project: Option<OpeningProject>,
    saved_state: Option<persistence::ProjectState>,
    pending_action: Option<FileAction>,
    ask_unsaved: bool,
    exit_approved: bool,
    receiving: Option<Receiver<LoadEvent>>,
    progress: Arc<AtomicU32>,
    cancel: Arc<AtomicBool>,
    pending_filename: Option<String>,
    pending_success: Option<PendingSuccess>,
    filename: String,
    message: String,
    yaw: f32,
    pitch: f32,
    distance: f32,
    pan: glam::Vec3,
    projection: navigation::Projection,
    pending_pick: Option<egui::Pos2>,
    pick_result: PickMailbox,
    orbit_pivot: Option<glam::Vec3>,
    pivot_press: PivotPress,
    cube_gesture: cube_gesture::CubeGesture,
    cube_transition: Option<nav_cube::Transition>,
    obstacle_gizmo: obstacle_gizmo::ObstacleGizmo,
    origin_gizmo: origin_gizmo::OriginGizmo,
    stock_gizmo: stock_gizmo::StockGizmo,
    workspace_gizmo: workspace_gizmo::WorkspaceGizmo,
    navigation_bindings: NavigationBindings,
    panels: panel_layout::PanelLayout,
    options: options::Options,
}

impl App {
    fn new(cc: &eframe::CreationContext<'_>) -> Result<Self, String> {
        icons::install(&cc.egui_ctx);
        let gl = cc.gl.as_ref().ok_or("Se necesita OpenGL")?;
        let mut mesh_renderer = render::Render3d::new(gl)?;
        let mut stock_renderer = match stock_render::StockRenderer::new(gl) {
            Ok(renderer) => renderer,
            Err(error) => {
                mesh_renderer.destroy(gl);
                return Err(error);
            }
        };
        let marker_renderer = match cam_markers_3d::MarkerRenderer3d::new(gl) {
            Ok(renderer) => renderer,
            Err(error) => {
                stock_renderer.destroy(gl);
                mesh_renderer.destroy(gl);
                return Err(error);
            }
        };
        let workspace_renderer = match workspace_render::WorkspaceRenderer::new(gl) {
            Ok(renderer) => renderer,
            Err(error) => {
                marker_renderer.destroy(gl);
                stock_renderer.destroy(gl);
                mesh_renderer.destroy(gl);
                return Err(error);
            }
        };
        let grid_renderer = match grid_render::GridRenderer::new(gl) {
            Ok(renderer) => renderer,
            Err(error) => {
                workspace_renderer.destroy(gl);
                marker_renderer.destroy(gl);
                stock_renderer.destroy(gl);
                mesh_renderer.destroy(gl);
                return Err(error);
            }
        };
        // Biblioteca independiente de proyectos STL y ficheros .lagucam.
        let (tool_library, tool_library_path, tool_error) = match tools::storage::config_path() {
            Ok(path) => match tools::storage::load(&path) {
                Ok(lib) => (lib, Some(path), None),
                Err(err) => (tools::model::ToolLibrary::default(), Some(path), Some(err)),
            },
            Err(err) => (tools::model::ToolLibrary::default(), None, Some(err)),
        };
        let mut app = Self {
            renderer: Arc::new(Mutex::new(mesh_renderer)),
            stock_renderer: Arc::new(Mutex::new(stock_renderer)),
            workspace_renderer: Arc::new(workspace_renderer),
            grid_renderer: Arc::new(grid_renderer),
            cam_marker_renderer: Arc::new(Mutex::new(marker_renderer)),
            project: project::Project::default(),
            property_error: String::new(),
            sample_profiles: None,
            section_profiles: None,
            sample_profile_job: None,
            tool_library,
            tool_library_path,
            tool_ui: tools_ui::ToolUi::new(tool_error),
            post_ui: post_ui::PostUi::load(),
            machine_ui: machine_ui::MachineUi::load(),
            nc_export_ui: nc_export_ui::NcExportUi::default(),
            nc_batch_export: cam_combined_nc::NcBatchExportUi::default(),
            nc_playback_ui: nc_playback_ui::NcPlaybackUi::default(),
            cam: cam_session::CamSession::default(),
            operation_editor: operation_editor::OperationEditor::default(),
            cam_panel: cam_panel::CamPanel::default(),
            pending_cam_command: None,
            batch_calculation: None,
            cam_progress_started: None,
            cam_failure: None,
            project_path: None,
            recent_projects: recent_projects::RecentProjects::load(),
            current_stl_path: None,
            pending_stl_path: None,
            opening_project: None,
            saved_state: Some(persistence::ProjectState::capture(
                &project::Project::default(),
            )),
            pending_action: None,
            ask_unsaved: false,
            exit_approved: false,
            receiving: None,
            progress: Arc::new(AtomicU32::new(0)),
            cancel: Arc::new(AtomicBool::new(false)),
            pending_filename: None,
            pending_success: None,
            filename: "Ningún STL abierto".into(),
            message: "Selecciona un STL binario o abre el ejemplo incluido.".into(),
            yaw: 45f32.to_radians(),
            pitch: 35f32.to_radians(),
            distance: 1.0,
            pan: glam::Vec3::ZERO,
            projection: navigation::Projection::Perspective,
            pending_pick: None,
            pick_result: Arc::new(Mutex::new(None)),
            orbit_pivot: None,
            pivot_press: PivotPress::default(),
            cube_gesture: cube_gesture::CubeGesture::default(),
            cube_transition: None,
            obstacle_gizmo: obstacle_gizmo::ObstacleGizmo::default(),
            origin_gizmo: origin_gizmo::OriginGizmo::default(),
            stock_gizmo: stock_gizmo::StockGizmo::default(),
            workspace_gizmo: workspace_gizmo::WorkspaceGizmo::default(),
            navigation_bindings: NavigationBindings::default(),
            panels: panel_layout::PanelLayout::load(),
            options: options::Options::load(&cc.egui_ctx),
        };
        app.cam.set_geometry(
            app.options.geometry_step_mm(),
            &mut app.project,
            &app.tool_library,
        );
        app.cam.set_memory(app.options.memory_settings());
        if let Some(path) = std::env::args_os().nth(1) {
            app.open(PathBuf::from(path), cc.egui_ctx.clone());
        }
        Ok(app)
    }

    fn busy(&self) -> bool {
        self.receiving.is_some() || self.pending_success.is_some()
    }

    fn open(&mut self, path: PathBuf, ctx: egui::Context) {
        self.open_with_context(path, ctx, None);
    }

    fn open_with_context(
        &mut self,
        path: PathBuf,
        ctx: egui::Context,
        opening: Option<OpeningProject>,
    ) {
        if self.busy() {
            return;
        }
        self.sample_profile_job = None;
        self.sample_profiles = None;
        self.pending_pick = None;
        *self.pick_result.lock() = None;
        self.pivot_press = PivotPress::default();
        self.opening_project = opening;
        self.cam.clear_source();
        self.operation_editor.clear_source();
        self.cam_panel.clear_source();
        information_ui::clear(&ctx);
        self.pending_cam_command = None;
        self.batch_calculation = None;
        self.pending_stl_path = Some(path.clone());
        self.renderer.lock().begin_upload();
        self.pending_filename = Some(
            path.file_name()
                .unwrap_or_default()
                .to_string_lossy()
                .to_string(),
        );
        self.message = "Leyendo STL y transfiriendo bloques a GPU...".into();
        self.progress.store(0, Ordering::Relaxed);
        self.cancel.store(false, Ordering::Relaxed);
        let (tx, rx) = mpsc::sync_channel(2);
        let progress = Arc::clone(&self.progress);
        let cancel = Arc::clone(&self.cancel);
        self.receiving = Some(rx);
        let worker = std::thread::Builder::new()
            .name("stl-import".into())
            .spawn(move || {
                preview::produce(&path, &progress, &cancel, &tx);
                ctx.request_repaint();
            });
        if let Err(error) = worker {
            self.receiving = None;
            self.pending_filename = None;
            self.pending_stl_path = None;
            self.opening_project = None;
            self.renderer.lock().abort_upload();
            self.message = format!("No se pudo iniciar la importación: {error}");
        }
    }

    #[allow(clippy::collapsible_if)]
    fn poll(&mut self, ctx: &egui::Context) {
        let (error, completed, ready) = {
            let mut renderer = self.renderer.lock();
            (
                renderer.take_error(),
                renderer.take_completed(),
                renderer.can_accept_chunk(),
            )
        };
        if let Some(error) = error {
            self.cancel.store(true, Ordering::Relaxed);
            self.renderer.lock().abort_upload();
            self.pending_success = None;
            self.pending_filename = None;
            self.pending_stl_path = None;
            self.opening_project = None;
            self.message = format!("ERROR GPU: {error}. Se conserva el modelo anterior.");
        }
        if completed {
            if let Some(success) = self.pending_success.take() {
                self.section_profiles = None;
                self.sample_profiles = None; // CSV previo deja de corresponder al modelo cargado.
                self.filename = self.pending_filename.take().unwrap_or_default();
                self.current_stl_path = self.pending_stl_path.take();
                if let Some(opening) = self.opening_project.take() {
                    // Se ha validado el estado y los límites antes del commit GPU.
                    let project = opening
                        .document
                        .state
                        .restore(self.filename.clone(), Some(success.info))
                        .expect("Proyecto verificado antes de finalizar subida GPU");
                    self.project = project;
                    self.saved_state = if opening.relocated {
                        None // Permite guardar la nueva ruta del STL.
                    } else {
                        Some(persistence::ProjectState::capture(&self.project))
                    };
                    self.project_path = Some(opening.path.clone());
                    self.message = match opening.warning {
                        Some(warning) => {
                            format!("Proyecto recuperado: {}. {warning}", self.filename)
                        }
                        None => format!("Proyecto recuperado correctamente: {}", self.filename),
                    };
                    // UI-07: el historial solo cambia al finalizar la carga real en GPU.
                    if let Err(error) = self.recent_projects.record(&opening.path) {
                        self.message
                            .push_str(&format!(" Aviso: recientes no actualizado: {error}"));
                    }
                } else {
                    self.project.loaded(self.filename.clone(), success.info);
                    self.project_path = None;
                    self.saved_state = None;
                    self.message = format!(
                        "STL cargado (CPU {:.1} s). Guarda un proyecto para conservar la configuración.",
                        success.time_seconds
                    );
                }
                self.property_error.clear();
                self.center_view();
            }
        }
        if ready {
            if let Some(rx) = &self.receiving {
                match rx.try_recv() {
                    Ok(LoadEvent::Chunk(chunk)) => {
                        if !self.cancel.load(Ordering::Relaxed) {
                            self.renderer.lock().queue_chunk(chunk);
                            ctx.request_repaint();
                        }
                    }
                    Ok(LoadEvent::Finished { info, time_seconds }) => {
                        self.receiving = None;
                        // Restaurar el proyecto con el STL actual. Sus diferencias solo generan aviso.
                        let validation_error = self.opening_project.as_mut().and_then(|opening| {
                            let check = opening.document.check_loaded(info);
                            if let Ok(Some(warning)) = &check {
                                opening.warning = Some(warning.clone());
                            }
                            check.err().or_else(|| {
                                opening
                                    .document
                                    .state
                                    .restore(
                                        self.pending_filename.clone().unwrap_or_default(),
                                        Some(info),
                                    )
                                    .err()
                            })
                        });
                        let cancelled = self.cancel.load(Ordering::Relaxed);
                        if cancelled || validation_error.is_some() {
                            self.renderer.lock().abort_upload();
                            self.pending_filename = None;
                            self.pending_stl_path = None;
                            self.opening_project = None;
                            self.message = if cancelled {
                                stl::CANCELLED.into()
                            } else {
                                format!(
                                    "ERROR: {}. Se conserva el proyecto anterior.",
                                    validation_error.unwrap_or_default()
                                )
                            };
                        } else {
                            self.pending_success = Some(PendingSuccess { info, time_seconds });
                            self.renderer.lock().finish_upload();
                            self.message = "Finalizando carga en GPU...".into();
                        }
                    }
                    Ok(LoadEvent::Failed(error)) => {
                        self.receiving = None;
                        self.renderer.lock().abort_upload();
                        self.pending_filename = None;
                        self.pending_stl_path = None;
                        self.opening_project = None;
                        if !self.message.starts_with("ERROR GPU:") {
                            self.message = if error == stl::CANCELLED {
                                error
                            } else {
                                format!("ERROR: {error}. Se conserva el modelo anterior.")
                            };
                        }
                    }
                    Err(mpsc::TryRecvError::Disconnected) => {
                        self.receiving = None;
                        self.renderer.lock().abort_upload();
                        self.pending_filename = None;
                        self.pending_stl_path = None;
                        self.opening_project = None;
                        self.message = "ERROR: se interrumpió la lectura".into();
                    }
                    Err(mpsc::TryRecvError::Empty) => {}
                }
            }
        }
        // Resultado de la muestra geométrica calculada en segundo plano.
        let profile_result = self.sample_profile_job.as_ref().and_then(|job| job.poll());
        if let Some(result) = profile_result {
            self.sample_profile_job = None;
            match result {
                Ok(outcome) => {
                    self.section_profiles = None;
                    self.sample_profiles = Some(outcome.profiles);
                    self.message = format!(
                        "5 perfiles calculados: 405 puntos, {} contactos. Solo visualización.",
                        outcome.contact_count
                    );
                }
                Err(error) => {
                    self.sample_profiles = None;
                    self.message = format!("ERROR: {error}");
                }
            }
        } else if self.sample_profile_job.is_some() {
            ctx.request_repaint_after(Duration::from_millis(150));
        }
        // El callback de OpenGL deja el resultado para el siguiente frame egui.
        let hit = { self.pick_result.lock().take() };
        if let Some(hit) = hit {
            match hit {
                Ok(Some(point)) => {
                    self.orbit_pivot = Some(point);
                    self.message = "Pivote seleccionado. Arrastra para girar a su alrededor; Vista > Centrar para restablecer.".into();
                }
                Ok(None) => {
                    self.message =
                        "No hay superficie bajo el clic; pivote anterior conservado.".into();
                }
                Err(error) => {
                    self.message = format!("ERROR: No se pudo establecer el pivote: {error}");
                }
            }
            // Resolver primero el pivote y luego aplicar el movimiento retenido.
            // Si no se encontro superficie, giramos con el pivote anterior.
            let deferred = self.pivot_press.complete();
            if deferred != egui::Vec2::ZERO {
                self.orbit_by(deferred);
            }
            ctx.request_repaint();
        }
        if self.busy() {
            ctx.request_repaint_after(Duration::from_millis(16));
        }
    }

    fn cube_view(&mut self, target: nav_cube::SnapTarget) {
        // La transicion conserva el centro, la escala y el pivote existente.
        self.cube_transition = Some(nav_cube::Transition::new(self.yaw, self.pitch, target));
        self.pending_pick = None;
        *self.pick_result.lock() = None;
        self.pivot_press = PivotPress::default();
    }
    fn advance_cube_transition(&mut self, ctx: &egui::Context) {
        // Cualquier nueva interaccion de camara toma el control inmediatamente.
        let interrupted = ctx.input(|i| {
            !i.raw.focused
                || i.pointer.any_down()
                || i.pointer.any_pressed()
                || i.smooth_scroll_delta != egui::Vec2::ZERO
        });
        if interrupted {
            self.cube_transition = None;
            return;
        }
        if let Some(transition) = &self.cube_transition {
            let (view, finished) = transition.sample();
            self.yaw = view.yaw;
            self.pitch = view.pitch;
            if finished {
                if view.axial {
                    self.projection = navigation::Projection::Orthographic;
                }
                self.cube_transition = None;
            } else {
                ctx.request_repaint();
            }
        }
    }

    fn center_view(&mut self) {
        self.cube_transition = None;
        self.yaw = 45f32.to_radians();
        self.pitch = 35f32.to_radians();
        self.distance = 1.0;
        self.pan = glam::Vec3::ZERO;
        self.orbit_pivot = None;
        self.pending_pick = None;
        *self.pick_result.lock() = None;
        self.pivot_press = PivotPress::default();
    }

    fn orbit_by(&mut self, drag: egui::Vec2) {
        self.cube_transition = None;
        let next_yaw = self.yaw - drag.x * 0.008;
        // Admitir +/-90 grados sin saltar a 83 grados en el primer arrastre.
        let next_pitch = (self.pitch + drag.y * 0.008)
            .clamp(-std::f32::consts::FRAC_PI_2, std::f32::consts::FRAC_PI_2);
        if let Some(pivot) = self.orbit_pivot {
            self.pan = navigation::orbit_target_around_pivot(
                self.pan, pivot, self.yaw, self.pitch, next_yaw, next_pitch,
            );
        }
        self.yaw = next_yaw;
        self.pitch = next_pitch;
    }

    fn file_dialog(&mut self, ctx: egui::Context) {
        self.request_action(FileAction::OpenStl, ctx);
    }
    fn is_dirty(&self) -> bool {
        let current = persistence::ProjectState::capture(&self.project);
        match &self.saved_state {
            Some(saved) => *saved != current,
            None => self.project.model.is_some() || !self.project.operations.items.is_empty(),
        }
    }

    fn request_action(&mut self, action: FileAction, ctx: egui::Context) {
        self.stock_gizmo.cancel(&mut self.project);
        self.workspace_gizmo.cancel(&mut self.project);
        self.origin_gizmo.cancel(&mut self.project);
        self.obstacle_gizmo.cancel(&mut self.project);
        if self.busy() {
            return;
        }
        if self.is_dirty() {
            self.pending_action = Some(action);
            self.ask_unsaved = true;
        } else {
            self.execute_action(action, ctx);
        }
    }

    fn execute_action(&mut self, action: FileAction, ctx: egui::Context) {
        match action {
            FileAction::New => {
                self.cam.clear_source();
                self.operation_editor.clear_source();
                self.cam_panel.clear_source();
                information_ui::clear(&ctx);
                self.pending_cam_command = None;
                self.batch_calculation = None;
                self.section_profiles = None;
                self.sample_profile_job = None;
                self.renderer.lock().clear_scene();
                self.sample_profiles = None;
                self.project = project::Project::default();
                self.saved_state = Some(persistence::ProjectState::capture(&self.project));
                self.current_stl_path = None;
                self.project_path = None;
                self.filename = "Ningún STL abierto".into();
                self.message = "Nuevo proyecto sin guardar".into();
                self.property_error.clear();
                self.center_view();
            }
            FileAction::OpenProject => self.open_project_dialog(ctx),
            FileAction::OpenRecent(path) => self.open_project_path(path, ctx),
            FileAction::OpenStl => self.file_dialog_raw(ctx),
            FileAction::Exit => {
                self.exit_approved = true;
                ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            }
        }
    }

    fn save_project(&mut self, save_as: bool) -> bool {
        self.stock_gizmo.cancel(&mut self.project);
        self.workspace_gizmo.cancel(&mut self.project);
        self.origin_gizmo.cancel(&mut self.project);
        self.obstacle_gizmo.cancel(&mut self.project);
        if self.busy() {
            self.message = "ERROR: espera a que finalice la importación STL".into();
            return false;
        }
        let target = if !save_as {
            self.project_path.clone()
        } else {
            None
        };
        let target = match target {
            Some(path) => path,
            None => {
                let mut dialog =
                    rfd::FileDialog::new().add_filter("Proyecto LaguCAM", &["lagucam"]);
                if let Some(stl) = &self.current_stl_path
                    && let Some(stem) = stl.file_stem().and_then(|v| v.to_str())
                {
                    dialog = dialog.set_file_name(format!("{stem}.lagucam"));
                }
                let Some(path) = dialog.save_file() else {
                    return false;
                };
                if path
                    .extension()
                    .and_then(|ext| ext.to_str())
                    .is_some_and(|ext| ext.eq_ignore_ascii_case("lagucam"))
                {
                    path
                } else {
                    path.with_extension("lagucam")
                }
            }
        };
        let result = (|| -> Result<(), String> {
            let doc = persistence::ProjectDocument::from_project(
                &self.project,
                self.current_stl_path.as_deref(),
                &target,
            )?;
            persistence::write_project(&target, &doc)?;
            Ok(())
        })();
        match result {
            Ok(()) => {
                self.project_path = Some(target.clone());
                self.saved_state = Some(persistence::ProjectState::capture(&self.project));
                self.message = format!("Proyecto guardado: {}", target.display());
                if let Err(error) = self.recent_projects.record(&target) {
                    self.message
                        .push_str(&format!(" Aviso: recientes no actualizado: {error}"));
                }
                true
            }
            Err(error) => {
                self.message = format!("ERROR al guardar proyecto: {error}");
                false
            }
        }
    }

    fn open_project_dialog(&mut self, ctx: egui::Context) {
        let Some(path) = rfd::FileDialog::new()
            .add_filter("Proyecto LaguCAM", &["lagucam"])
            .pick_file()
        else {
            return;
        };
        self.open_project_path(path, ctx);
    }

    fn open_project_path(&mut self, path: PathBuf, ctx: egui::Context) {
        let result = (|| -> Result<(), String> {
            let doc = persistence::read_project(&path)?;
            let Some(mut stl_path) = doc.resolve_stl(&path) else {
                let restored = doc.state.restore(String::new(), None)?;
                self.cam.clear_source();
                self.operation_editor.clear_source();
                self.cam_panel.clear_source();
                information_ui::clear(&ctx);
                self.pending_cam_command = None;
                self.batch_calculation = None;
                self.section_profiles = None;
                self.renderer.lock().clear_scene();
                self.sample_profile_job = None;
                self.sample_profiles = None;
                self.project = restored;
                self.project_path = Some(path.clone());
                self.current_stl_path = None;
                self.saved_state = Some(persistence::ProjectState::capture(&self.project));
                self.filename = "Ningún STL abierto".into();
                self.property_error.clear();
                self.message = format!("Proyecto abierto: {}", path.display());
                if let Err(error) = self.recent_projects.record(&path) {
                    self.message
                        .push_str(&format!(" Aviso: recientes no actualizado: {error}"));
                }
                return Ok(());
            };
            // Si la referencia se perdió o difiere, no importar un STL equivocado.
            // Ofrecemos localizarlo y volvemos a verificar las muestras.
            let warning = if doc.check_stl(&stl_path).is_err() {
                let Some(located) = rfd::FileDialog::new()
                    .set_title("STL no encontrado o diferente: selecciona el original")
                    .add_filter("STL binario", &["stl"])
                    .pick_file()
                else {
                    return Err("No se seleccionó el STL original".into());
                };
                let warning = doc.check_stl(&located)?;
                stl_path = located;
                warning
            } else {
                doc.check_stl(&stl_path)?
            };
            let relocated = doc.resolve_stl(&path).as_deref() != Some(stl_path.as_path());
            // El estado anterior permanece activo hasta confirmar carga y metadatos.
            self.open_with_context(
                stl_path,
                ctx,
                Some(OpeningProject {
                    document: doc,
                    path,
                    relocated,
                    warning,
                }),
            );
            Ok(())
        })();
        if let Err(error) = result {
            self.message = format!("ERROR al abrir proyecto: {error}");
        }
    }

    fn file_dialog_raw(&mut self, ctx: egui::Context) {
        if let Some(path) = rfd::FileDialog::new()
            .add_filter("STL binario", &["stl"])
            .pick_file()
        {
            self.open(path, ctx);
        }
    }

    fn unsaved_dialog(&mut self, ctx: &egui::Context) {
        if !self.ask_unsaved {
            return;
        }
        let mut choice: Option<u8> = None;
        egui::Window::new("Cambios sin guardar")
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, egui::Vec2::ZERO)
            .show(ctx, |ui| {
                ui.label("Este proyecto contiene modificaciones sin guardar.");
                ui.label("¿Quieres guardarlas antes de continuar?");
                ui.horizontal(|ui| {
                    if ui.button("Guardar").clicked() {
                        choice = Some(0);
                    }
                    if ui.button("Descartar").clicked() {
                        choice = Some(1);
                    }
                    if ui.button("Cancelar").clicked() {
                        choice = Some(2);
                    }
                });
            });
        match choice {
            Some(0) => {
                if self.save_project(false) {
                    self.ask_unsaved = false;
                    if let Some(action) = self.pending_action.take() {
                        self.execute_action(action, ctx.clone());
                    }
                }
            }
            Some(1) => {
                self.ask_unsaved = false;
                if let Some(action) = self.pending_action.take() {
                    self.execute_action(action, ctx.clone());
                }
            }
            Some(2) => {
                self.ask_unsaved = false;
                self.pending_action = None;
            }
            _ => {}
        }
    }
    fn menu(&mut self, ui: &mut egui::Ui) {
        egui::MenuBar::new().ui(ui, |ui| {
            ui.menu_button("Archivo", |ui| {
                let enabled = !self.busy();
                if ui
                    .add_enabled(enabled, egui::Button::new("Nuevo"))
                    .clicked()
                {
                    ui.close();
                    self.request_action(FileAction::New, ui.ctx().clone());
                }
                if ui
                    .add_enabled(enabled, egui::Button::new("Abrir…"))
                    .clicked()
                {
                    ui.close();
                    self.request_action(FileAction::OpenProject, ui.ctx().clone());
                }
                if ui
                    .add_enabled(enabled, egui::Button::new("Guardar"))
                    .clicked()
                {
                    ui.close();
                    self.save_project(false);
                }
                if ui
                    .add_enabled(enabled, egui::Button::new("Guardar como…"))
                    .clicked()
                {
                    ui.close();
                    self.save_project(true);
                }
                if !self.recent_projects.entries().is_empty() {
                    ui.separator();
                    // UI-07b: papelera vectorial junto al encabezado de recientes.
                    ui.horizontal(|ui| {
                        ui.label(egui::RichText::new("PROYECTOS RECIENTES").small().weak());
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            let clear = ui
                                .add_enabled(
                                    enabled,
                                    egui::Button::new("")
                                        .min_size(egui::vec2(23.0, 21.0))
                                        .frame(false),
                                )
                                .on_hover_text("Limpiar historial de proyectos recientes");

                            let center = clear.rect.center();
                            let color = if !enabled {
                                ui.visuals().widgets.noninteractive.fg_stroke.color
                            } else if clear.hovered() {
                                ui.visuals().widgets.hovered.fg_stroke.color
                            } else {
                                ui.visuals().widgets.inactive.fg_stroke.color
                            };
                            let stroke = egui::Stroke::new(1.4, color);
                            let point = |x: f32, y: f32| center + egui::vec2(x, y);
                            let painter = ui.painter();
                            painter.line_segment([point(-5.0, -4.5), point(5.0, -4.5)], stroke);
                            painter.line_segment([point(-2.0, -6.0), point(2.0, -6.0)], stroke);
                            painter.line_segment([point(-4.0, -2.7), point(-3.0, 5.5)], stroke);
                            painter.line_segment([point(4.0, -2.7), point(3.0, 5.5)], stroke);
                            painter.line_segment([point(-3.0, 5.5), point(3.0, 5.5)], stroke);
                            painter.line_segment([point(-1.2, -2.0), point(-1.2, 3.7)], stroke);
                            painter.line_segment([point(1.2, -2.0), point(1.2, 3.7)], stroke);

                            if clear.clicked() {
                                ui.close();
                                if let Err(error) = self.recent_projects.clear() {
                                    self.message = format!("ERROR al limpiar recientes: {error}");
                                }
                            }
                        });
                    });
                    // Copiar rutas evita retener una referencia al estado al lanzar la acción.
                    for path in self.recent_projects.entries().to_vec() {
                        let exists = path.is_file();
                        let name = path.file_name().map_or_else(
                            || path.display().to_string(),
                            |name| name.to_string_lossy().into_owned(),
                        );
                        let label = if exists {
                            name
                        } else {
                            format!("{name} (no encontrado)")
                        };
                        if ui
                            .add_enabled(enabled && exists, egui::Button::new(label))
                            .on_hover_text(path.display().to_string())
                            .clicked()
                        {
                            ui.close();
                            self.request_action(FileAction::OpenRecent(path), ui.ctx().clone());
                        }
                    }
                }
                if let Some(error) = self.recent_projects.error() {
                    ui.label(
                        egui::RichText::new("Aviso: historial no disponible")
                            .small()
                            .weak(),
                    )
                    .on_hover_text(error);
                }
                ui.separator();
                if ui
                    .add_enabled(enabled, egui::Button::new("Abrir STL…"))
                    .clicked()
                {
                    ui.close();
                    self.file_dialog(ui.ctx().clone());
                }
                ui.separator();

                if ui.button("Salir").clicked() {
                    ui.close();
                    self.request_action(FileAction::Exit, ui.ctx().clone());
                }
            });
            ui.menu_button("Herramientas", |ui| {
                if ui.button("Gestor de archivos CNC...").clicked() {
                    crate::cnc_files_ui::open_from_menu(ui.ctx());
                    ui.close();
                }
                ui.separator();
                if ui.button("Biblioteca de herramientas...").clicked() {
                    self.tool_ui.open = true;
                    ui.close();
                }
                ui.separator();
                if ui.button("Configuracion de maquina...").clicked() {
                    self.machine_ui.open = true;
                    ui.close();
                }
                if ui.button("Configuracion de postprocesador...").clicked() {
                    self.post_ui.open = true;
                    ui.close();
                }
                ui.separator();
                if ui.button("Opciones…").clicked() {
                    self.options.open = true;
                    ui.close();
                }
            });
            ui.menu_button("Vista", |ui| {
                if ui.button("Diagnóstico").clicked() {
                    diagnostics::open(ui.ctx());
                    ui.close();
                }
                ui.separator();
                let mut simulator = self.nc_playback_ui.simulator_panel_open();
                if ui.checkbox(&mut simulator, "Simulador").changed() {
                    self.nc_playback_ui.set_simulator_panel_open(simulator);
                    ui.ctx().request_repaint();
                }
                ui.separator();
                let mut show_links = self.options.show_planner_links();
                if ui
                    .checkbox(&mut show_links, "Mostrar enlaces")
                    .on_hover_text("Enlaces entre operaciones activas calculadas; se muestran si la operacion de destino es visible")
                    .changed()
                {
                    self.options.set_show_planner_links(show_links);
                    ui.ctx().request_repaint();
                }
                ui.separator();
                if ui
                    .add_enabled(
                        self.cam_panel.has_calculation_report(&self.cam)
                            && self.batch_calculation.is_none(),
                        egui::Button::new("Último resumen CAM…"),
                    )
                    .clicked()
                {
                    self.cam_panel.open_calculation_report(&self.cam);
                    ui.close();
                }
                ui.separator();
                if ui.button("Centrar vista").clicked() {
                    self.center_view();
                    ui.ctx().request_repaint();
                    ui.close();
                }
                if ui.button("Restablecer paneles").clicked() {
                    self.panels.reset();
                    ui.close();
                }
            });
        });
    }
    /// Comandos sobre una sola operacion; el conjunto tiene su propia cola.
    fn execute_ready_cam_command(
        &mut self,
        command: project_ui::OperationCommand,
    ) -> Result<(), String> {
        use project_ui::OperationCommand;
        let Some(index) = command.index() else {
            return Err("La accion conjunta no corresponde a una operacion individual".into());
        };
        let op = self
            .project
            .operations
            .items
            .get(index)
            .ok_or("La operacion solicitada ya no existe")?;
        if op.status != project::operations::OperationStatus::Ready
            || self.cam.results().simulation_result(index).is_none()
        {
            return Err("La operacion no dispone de una trayectoria CAM valida".into());
        }
        match command {
            OperationCommand::Calculate(_) => Ok(()),
            OperationCommand::CalculateAll => {
                Err("El calculo conjunto requiere su propia cola".into())
            }
            OperationCommand::GenerateAllNc | OperationCommand::SimulateAll => {
                Err("La generacion conjunta no corresponde a una operacion individual".into())
            }
            OperationCommand::GenerateNc(_) => {
                if self.cam.results().nc_result(index).is_none() {
                    return Err("Trayectoria experimental: exportacion NC deshabilitada; se permite calcular material".into());
                }
                self.nc_export_ui.open_for_operation(index);
                Ok(())
            }
            OperationCommand::Simulate(_) => self.load_operation_material(index, true),
        }
    }

    /// La misma procedencia NC para calcular o para abrir una vista de cache.
    fn load_operation_material(&mut self, index: usize, calculate: bool) -> Result<(), String> {
        self.nc_playback_ui.start_preparation(
            &self.project,
            self.cam.results(),
            &self.tool_library,
            &self.post_ui,
            self.current_stl_path.as_deref(),
            Some(index),
            calculate,
            self.options.memory_settings(),
        )
    }

    fn sync_simulator_panel(&mut self, ctx: &egui::Context) {
        let _span = diagnostics::Span::slow("UI sincronizar simulador");
        use project::selection::Selection;
        self.nc_playback_ui.poll_preparation(
            ctx,
            &self.project,
            self.cam.results(),
            &self.tool_library,
            &self.post_ui,
        );
        self.nc_playback_ui
            .tick_detached(ctx, &self.project, &self.tool_library);
        if !self.nc_playback_ui.simulator_panel_open()
            || self.nc_playback_ui.material_calculation_running()
            || nc_job::busy()
            || self.nc_playback_ui.compact_visible(&self.project)
        {
            return;
        }
        if self.nc_playback_ui.compact_active() {
            self.nc_playback_ui.close_compact();
        }
        if !self.nc_playback_ui.cached_material_available(
            &self.project,
            self.cam.results(),
            &self.tool_library,
            &self.post_ui,
        ) {
            return;
        }
        let result = match self.project.selection {
            Selection::Operation(index) => self.load_operation_material(index, false),
            Selection::Operations => self.start_batch_simulation(false),
            _ => return,
        };
        if let Err(error) = result {
            self.nc_playback_ui.set_panel_error(&self.project, error);
        }
        ctx.request_repaint();
    }

    fn request_cam_command(&mut self, command: project_ui::OperationCommand, ctx: &egui::Context) {
        use project_ui::OperationCommand;
        if command == OperationCommand::GenerateAllNc {
            if self.project.selection != project::selection::Selection::Operations {
                self.message = "ERROR: Selecciona el nodo Operaciones".into();
            } else if self.batch_calculation.is_some() || self.cam.calculation_running() {
                self.message = "ERROR: Espera a que termine el calculo CAM".into();
            } else {
                self.nc_batch_export.open_for_batch();
                self.message =
                    "Generando NC conjunto: comprueba los resultados en su ventana".into();
            }
            return;
        }
        if matches!(
            command,
            OperationCommand::CalculateAll | OperationCommand::SimulateAll
        ) {
            let simulate = command == OperationCommand::SimulateAll;
            if self.project.selection != project::selection::Selection::Operations {
                self.message = "ERROR: Selecciona el nodo Operaciones".into();
            } else if simulate && self.nc_playback_ui.material_calculation_running() {
                self.message = "ERROR: Hay un calculo de material en curso".into();
            } else {
                self.start_batch_calculation(ctx, simulate);
            }
            return;
        }
        if self.batch_calculation.is_some() {
            self.message =
                "ERROR: Termina o cancela el calculo conjunto antes de iniciar otro".into();
            return;
        }
        let Some(index) = command.index() else {
            return;
        };
        if !matches!(self.project.selection, project::selection::Selection::Operation(i) if i == index)
        {
            self.message = "ERROR: La seleccion de la operacion ha cambiado".into();
            return;
        }
        if matches!(command, OperationCommand::Simulate(_))
            && self.nc_playback_ui.material_calculation_running()
        {
            self.message = "ERROR: Hay un calculo de material en curso".into();
            return;
        }
        if matches!(command, OperationCommand::Simulate(_))
            && self
                .project
                .operations
                .items
                .get(index)
                .is_some_and(|op| op.active)
            && self.project.operations.items[..index]
                .iter()
                .any(|op| op.active)
            && self
                .project
                .operations
                .items
                .iter()
                .enumerate()
                .take(index + 1)
                .any(|(i, op)| {
                    op.active
                        && (op.status != project::operations::OperationStatus::Ready
                            || self.cam.results().simulation_result(i).is_none())
                })
        {
            self.start_individual_accumulated_calculation(index, ctx);
            return;
        }
        if self.cam.results().simulation_result(index).is_some()
            && self
                .project
                .operations
                .items
                .get(index)
                .is_some_and(|op| op.status == project::operations::OperationStatus::Ready)
        {
            if let Err(error) = self.execute_ready_cam_command(command) {
                self.message = format!("ERROR: {error}");
            } else if matches!(command, OperationCommand::Calculate(_)) {
                self.message = "Trayectoria calculada y vigente; no es necesario recalcular".into();
            }
            return;
        }
        if self.cam.is_calculating(index) {
            if !matches!(command, OperationCommand::Calculate(_)) {
                self.pending_cam_command = Some(command);
                self.message = "Calculo en curso; la accion continuara cuando termine".into();
            }
            return;
        }
        if self.cam.calculation_running() {
            self.message = "ERROR: Ya se esta calculando otra operacion".into();
            return;
        }
        self.cam_panel.begin_report_group();
        match strategies::calculate_operation(
            &mut self.cam,
            index,
            &mut self.project,
            self.current_stl_path.as_deref(),
            &self.tool_library,
            ctx,
        ) {
            Ok(()) => {
                self.pending_cam_command = if matches!(command, OperationCommand::Calculate(_)) {
                    None
                } else {
                    Some(command)
                };
                self.message = "Calculo CAM iniciado".into();
            }
            Err(error) => self.message = format!("ERROR: {error}"),
        }
    }

    fn resume_pending_cam_command(&mut self, published: Option<usize>) {
        let Some(command) = self.pending_cam_command else {
            return;
        };
        if self.cam.calculation_running() {
            return;
        }
        self.pending_cam_command = None;
        let Some(index) = command.index() else {
            return;
        };
        if self.project.operations.items.get(index).is_none() {
            self.message = "ERROR: La operacion desaparecio durante el calculo".into();
            return;
        }
        if published != Some(index) || self.cam.results().simulation_result(index).is_none() {
            let detail = self.cam.calculation_message().trim_start_matches("ERROR: ");
            self.message = format!(
                "ERROR: {} · {detail}",
                self.project.operations.items[index].name
            );
            return;
        }
        if let Err(error) = self.execute_ready_cam_command(command) {
            self.message = format!("ERROR: No se pudo continuar tras el calculo: {error}");
        }
    }

    fn start_batch_simulation(&mut self, calculate: bool) -> Result<(), String> {
        self.nc_playback_ui.start_preparation(
            &self.project,
            self.cam.results(),
            &self.tool_library,
            &self.post_ui,
            self.current_stl_path.as_deref(),
            None,
            calculate,
            self.options.memory_settings(),
        )
    }

    fn start_batch_calculation(&mut self, ctx: &egui::Context, simulate_after: bool) {
        if self.busy()
            || self.batch_calculation.is_some()
            || self.cam.calculation_running()
            || self.pending_cam_command.is_some()
        {
            self.message = "ERROR: Ya existe otra tarea CAM en curso".into();
            return;
        }
        if self.current_stl_path.is_none() || self.project.model.is_none() {
            self.message = "ERROR: Abre primero un modelo STL para calcular las operaciones".into();
            return;
        }
        let Some(mut batch) = cam_batch::BatchCalculation::from_project(&self.project) else {
            self.message = "Calculo conjunto: no hay operaciones activas".into();
            return;
        };
        batch.simulate_after = simulate_after;
        self.cam_panel.begin_report_group();
        self.batch_calculation = Some(batch);
        self.continue_batch_calculation(ctx);
    }

    fn start_individual_accumulated_calculation(&mut self, index: usize, ctx: &egui::Context) {
        if self.busy() || self.cam.calculation_running() || self.batch_calculation.is_some() {
            self.message = "ERROR: Ya existe una tarea CAM en curso".into();
            return;
        }
        let Some(mut batch) = cam_batch::BatchCalculation::from_project(&self.project) else {
            self.message = "ERROR: No hay operaciones activas".into();
            return;
        };
        batch.queued.retain(|&i| i <= index);
        batch.total = batch.queued.len();
        batch.simulate_operation = Some(index);
        self.cam_panel.begin_report_group();
        self.batch_calculation = Some(batch);
        self.continue_batch_calculation(ctx);
    }

    /// El solver solo acepta un trabajo: avanzar cuando el anterior termino.
    fn continue_batch_calculation(&mut self, ctx: &egui::Context) {
        let Some(mut batch) = self.batch_calculation.take() else {
            return;
        };
        if self.cam.calculation_running() {
            self.batch_calculation = Some(batch);
            return;
        }
        if let Some(index) = batch.current.take() {
            if self
                .project
                .operations
                .items
                .get(index)
                .is_some_and(|op| op.status == project::operations::OperationStatus::Ready)
                && self.cam.results().simulation_result(index).is_some()
            {
                batch.calculated += 1;
            } else {
                let name = self
                    .project
                    .operations
                    .items
                    .get(index)
                    .map_or_else(|| format!("Operacion {}", index + 1), |op| op.name.clone());
                batch
                    .errors
                    .push(format!("{name}: {}", self.cam.calculation_message()));
            }
        }
        while let Some(index) = batch.queued.pop_front() {
            let Some(operation) = self.project.operations.items.get(index) else {
                batch
                    .errors
                    .push(format!("La operacion {} desaparecio", index + 1));
                continue;
            };
            let name = operation.name.clone();
            if !operation.active {
                batch.skipped += 1;
                continue;
            }
            if operation.status == project::operations::OperationStatus::Ready
                && self.cam.results().simulation_result(index).is_some()
            {
                batch.reused += 1;
                continue;
            }
            match strategies::calculate_operation(
                &mut self.cam,
                index,
                &mut self.project,
                self.current_stl_path.as_deref(),
                &self.tool_library,
                ctx,
            ) {
                Ok(()) => {
                    batch.current = Some(index);
                    self.message = format!(
                        "Calculo conjunto: {} / {} completadas. Calculando {name}",
                        batch.completed(),
                        batch.total
                    );
                    self.batch_calculation = Some(batch);
                    ctx.request_repaint();
                    return;
                }
                Err(error) => batch.errors.push(format!("{name}: {error}")),
            }
        }
        let ready = batch.calculated + batch.reused;
        if let Some(first) = batch.errors.first() {
            self.message = format!(
                "ERROR: Calculo conjunto: {ready}/{} listas ({} nuevas, {} reutilizadas); {} errores, {} desactivadas. Primera: {first}",
                batch.total,
                batch.calculated,
                batch.reused,
                batch.errors.len(),
                batch.skipped
            );
        } else {
            self.message = format!(
                "Calculo conjunto terminado: {ready}/{} listas ({} nuevas, {} reutilizadas, {} desactivadas)",
                batch.total, batch.calculated, batch.reused, batch.skipped
            );
        }
        if !batch.errors.is_empty() {
            self.cam_failure = Some(self.message.clone());
        }
        if let Some(index) = batch.simulate_operation
            && batch.errors.is_empty()
        {
            match self.execute_ready_cam_command(project_ui::OperationCommand::Simulate(index)) {
                Ok(()) => self.message = "Preparando simulacion individual acumulada".into(),
                Err(error) => self.message = format!("ERROR: {error}"),
            }
        }
        if batch.simulate_after && batch.errors.is_empty() {
            match self.start_batch_simulation(true) {
                Ok(()) => self.message = "Calculando simulacion final conjunta".into(),
                Err(error) => self.message = format!("ERROR: {error}"),
            }
        }
        ctx.request_repaint();
    }
    fn status_bar(&mut self, ui: &mut egui::Ui) {
        ui.set_height(28.0);
        ui.horizontal(|ui| {
            if let Some((label, fraction)) = self.nc_playback_ui.detached_progress(&self.project) {
                ui.label(label);
                if let Some(fraction) = fraction {
                    ui.add(
                        egui::ProgressBar::new(fraction)
                            .desired_width(140.0)
                            .show_percentage(),
                    );
                } else {
                    ui.spinner();
                }
                if ui.button("Cancelar").clicked() {
                    self.nc_playback_ui.cancel_material_calculation();
                }
                ui.ctx().request_repaint_after(Duration::from_millis(80));
            } else if let Some(error) = self.nc_playback_ui.detached_error(&self.project) {
                ui.colored_label(ui.visuals().error_fg_color, error);
            } else if self.sample_profile_job.is_some() {
                ui.label("Calculando perfiles");
                ui.spinner();
                ui.ctx().request_repaint_after(Duration::from_millis(80));
            } else if self.message.starts_with("ERROR") {
                ui.colored_label(ui.visuals().error_fg_color, &self.message);
            } else if self.cam.calculation_message().starts_with("ERROR") {
                ui.colored_label(ui.visuals().error_fg_color, self.cam.calculation_message());
            }
        });
    }

    // Una sola presentacion de progreso para tareas explicitas cancelables.
    fn processing_content(
        ui: &mut egui::Ui,
        detail: &str,
        fraction: Option<f32>,
        cancelling: bool,
    ) -> bool {
        ui.set_width(300.0);
        if !detail.is_empty() {
            ui.label(detail);
        }
        if cancelling {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label("Cancelando...");
            });
        } else if let Some(fraction) = fraction {
            ui.add(
                egui::ProgressBar::new(fraction)
                    .desired_width(ui.available_width())
                    .show_percentage(),
            );
        } else {
            ui.spinner();
        }
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.add_enabled(!cancelling, egui::Button::new("Cancelar"))
                .clicked()
        })
        .inner
    }

    fn show_processing(&mut self, ctx: &egui::Context) {
        let cam = self.cam.calculation_progress();
        let phases = self.cam.calculation_phases();
        if cam.is_some() || self.batch_calculation.is_some() {
            self.cam_progress_started.get_or_insert_with(Instant::now);
        } else {
            self.cam_progress_started = None;
        }
        if self.busy() {
            let cancelling = self.cancel.load(Ordering::Relaxed);
            let fraction = (self.progress.load(Ordering::Relaxed) as f32 / 100.0).clamp(0.0, 0.99);
            let detail = self.pending_filename.as_deref().unwrap_or("");
            let cancel = egui::Modal::new(egui::Id::unique("lagucam_import_progress"))
                .show(ctx, |ui| {
                    ui.heading("Importando STL");
                    Self::processing_content(ui, detail, Some(fraction), cancelling)
                })
                .inner;
            if cancel {
                self.cancel.store(true, Ordering::Relaxed);
                self.renderer.lock().abort_upload();
                if self.receiving.is_none() {
                    self.pending_success = None;
                    self.pending_filename = None;
                    self.message = stl::CANCELLED.into();
                } else {
                    self.message = "Cancelando importación...".into();
                }
            }
            ctx.request_repaint_after(Duration::from_millis(80));
            return;
        }
        let cam_active = cam.is_some() || self.batch_calculation.is_some();
        self.nc_playback_ui
            .show_simulation_progress(ctx, &self.project, cam_active);
        if !cam_active {
            if let Some(message) = &self.cam_failure {
                let mut open = true;
                let mut dismiss = false;
                egui::Window::new("Error de cálculo CAM").open(&mut open)
                    .pivot(egui::Align2::RIGHT_TOP)
                    .default_pos(ctx.content_rect().right_top() + egui::vec2(-16., 52.))
                    .collapsible(false).show(ctx, |ui| {
                        ui.set_max_width(360.);
                        ui.label(message);
                        dismiss = ui.button("Cerrar").clicked();
                    });
                if !open || dismiss { self.cam_failure = None; }
            }
            return;
        }
        let elapsed = self
            .cam_progress_started
            .map_or(0, |start| start.elapsed().as_secs());
        let (fraction, cancelling) = cam.map_or((None, false), |(done, total, cancelling)| {
            (
                (total > 0).then(|| (done as f32 / total as f32).clamp(0.0, 1.0)),
                cancelling,
            )
        });
        let detail = self
            .batch_calculation
            .as_ref()
            .map_or_else(String::new, |batch| {
                format!(
                    "Operacion {} / {}",
                    (batch.completed() + 1).min(batch.total),
                    batch.total
                )
            });
        let name = self.project.operations.items.iter().enumerate()
            .find(|(i, _)| self.cam.is_calculating(*i)).map(|(_, op)| op.name.as_str());
        let detail = match name {
            Some(name) if detail.is_empty() => name.to_owned(),
            Some(name) => format!("{detail} · {name}"),
            None => detail,
        };
        let cancel = crate::task_progress::show_window(
            ctx,
            "Calculando CAM",
            "lagucam_cam_progress",
            elapsed,
            &detail,
            cancelling,
            egui::Align2::RIGHT_TOP,
            egui::vec2(-16.0, 52.0),
            |ui| {
                if let Some(phases) = &phases {
                    let contacts = self.cam.contact_phase_active(phases);
                    phases.show(ui, if contacts { fraction } else { None }, cancelling);
                    if contacts && let Some(eta) = self.cam.calculation_eta_seconds() {
                        ui.weak(format!(
                            "Tiempo restante para contactos · {:02}:{:02}:{:02}",
                            eta / 3600,
                            (eta / 60) % 60,
                            eta % 60
                        ));
                    }
                } else {
                    ui.horizontal(|ui| {
                        ui.spinner();
                        ui.label("Preparando siguiente operación…");
                    });
                }
                let mut show = self.options.show_cam_report();
                if ui.checkbox(&mut show, "Mostrar resultados al finalizar")
                    .on_hover_text("Abre el informe al completar el cálculo. Puedes consultarlo después en Propiedades.")
                    .changed() {
                    self.options.set_show_cam_report(show);
                }
            },
        );
        if cancel {
            self.cam.cancel_current_calculation();
            self.batch_calculation = None;
            self.pending_cam_command = None;
        }
        ctx.request_repaint_after(Duration::from_millis(80));
    }

    fn viewport(&mut self, ui: &mut egui::Ui) {
        let _span = diagnostics::Span::slow("UI viewport");
        // El indicador sigue la accion de orbita, no un boton fisico fijo.
        // Si se suelta incluso fuera de la vista, desaparece en el siguiente frame.
        let bindings = self.navigation_bindings;
        self.pivot_press.sync_held(bindings.orbit_down(ui.ctx()));
        let size = ui.available_size();
        if size.x <= 5.0 || size.y <= 5.0 {
            self.cube_gesture.abort();
            self.cube_transition = None;
            self.operation_editor.cancel_area_drag();
            self.operation_editor.cancel_height_drag();
            self.stock_gizmo.cancel(&mut self.project);
            self.workspace_gizmo.cancel(&mut self.project);
            self.origin_gizmo.cancel(&mut self.project);
            self.obstacle_gizmo.cancel(&mut self.project);
            return;
        }
        let (rect, response) = ui.allocate_exact_size(size, egui::Sense::click_and_drag());
        self.advance_cube_transition(ui.ctx());
        // Cubo visible en el visor; se oculta en superficies demasiado estrechas.
        // El selector de proyeccion permanece accesible bajo el cubo.
        let cube_rect = nav_cube::viewport_rect(rect);
        // V3D-06: proyeccion como dos modos excluyentes bajo el cubo.
        // El ancho y centro coinciden con el cubo; en visores pequenos se oculta.
        let projection_top = cube_rect.map_or(rect.top() + 10.0, |area| area.bottom() + 8.0);
        let projection_control_rect = egui::Rect::from_min_size(
            egui::pos2(rect.right() - 126.0, projection_top),
            egui::vec2(114.0, 26.0),
        );
        let show_projection_control =
            rect.width() >= 180.0 && projection_control_rect.bottom() <= rect.bottom() - 8.0;
        let over_projection_control = show_projection_control
            && response
                .hover_pos()
                .is_some_and(|pos| projection_control_rect.contains(pos));
        // El gesto empieza exclusivamente con el boton primario dentro del area del cubo.
        // El area ya estaba reservada para la navegacion del cubo antes de este cambio.
        let (cube_pressed, cube_down, cube_released, cube_position, cube_press_origin, focused) =
            ui.ctx().input(|i| {
                let button = egui::PointerButton::Primary;
                (
                    i.pointer.button_pressed(button),
                    i.pointer.button_down(button),
                    i.pointer.button_released(button),
                    i.pointer.interact_pos(),
                    i.pointer.press_origin(),
                    i.raw.focused,
                )
            });
        let cube_start = if cube_pressed && response.hovered() {
            cube_press_origin
                .or(cube_position)
                .filter(|pos| cube_rect.is_some_and(|area| area.contains(*pos)))
        } else {
            None
        };
        let mut over_nav_cube = self.cube_gesture.active()
            || cube_start.is_some()
            || cube_rect
                .is_some_and(|area| response.hover_pos().is_some_and(|pos| area.contains(pos)));
        // Dibujado antes del callback OpenGL; no se modifica la malla STL.
        // Cuatro vértices: azul más intenso arriba y claro abajo.
        let mut sky = egui::Mesh::default();
        let high = egui::Color32::from_rgb(75, 153, 210);
        let low = egui::Color32::from_rgb(190, 228, 246);
        sky.colored_vertex(rect.left_top(), high);
        sky.colored_vertex(rect.right_top(), high);
        sky.colored_vertex(rect.right_bottom(), low);
        sky.colored_vertex(rect.left_bottom(), low);
        sky.add_triangle(0, 1, 2);
        sky.add_triangle(0, 2, 3);
        ui.painter().add(egui::Shape::mesh(sky));
        // No esperar a clicked(): ese evento llega al SOLTAR y no existe
        // si el mismo gesto se transforma en arrastre.
        // V3D-05: el pivote sigue el puntero tambien al editar Origen CNC.
        // El clic sin arrastre en un marcador rojo sigue gestionado por overlay::paint.
        // El gizmo intercepta solo la pulsacion sobre una de sus flechas.
        let gizmo_mvp = navigation::view_projection_mode(
            self.yaw,
            self.pitch,
            self.distance,
            rect.width() / rect.height(),
            self.pan,
            self.projection,
        );
        let gizmo_enabled = !self.busy();
        let area_gizmo_enabled = gizmo_enabled
            && !self.cam.calculation_running()
            && self.batch_calculation.is_none()
            && self.pending_cam_command.is_none();
        let snap_control_rect = egui::Rect::from_min_size(
            egui::pos2(rect.left() + 10.0, rect.bottom() - 36.0),
            egui::vec2(360.0, 26.0),
        );
        let show_snap_control = rect.width() >= 380.0 && rect.height() >= 80.0
            && ((area_gizmo_enabled && (
                self.operation_editor.snap_context(&self.project)
                || origin_gizmo::snap_context(&self.project)
                || stock_gizmo::snap_context(&self.project)
                || workspace_gizmo::snap_context(&self.project)))
                || (gizmo_enabled && obstacle_gizmo::snap_context(&self.project)))
            && !self.nc_playback_ui.scene_visible(&self.project);
        // Bloquear inicio de gestos del visor cuando la pulsacion pertenece al control.
        let (over_snap_control, snap_press) = if show_snap_control {
            ui.ctx().input(|i| (
                i.pointer.hover_pos().is_some_and(|p| snap_control_rect.contains(p)),
                i.pointer.press_origin().is_some_and(|p| snap_control_rect.contains(p)),
            ))
        } else { (false, false) };
        let over_viewport_control = over_projection_control || over_snap_control || snap_press;
        let area_reserved = [
            cube_rect,
            show_projection_control.then_some(projection_control_rect),
            show_snap_control.then_some(snap_control_rect),
        ];
        let area_blocks_navigation = self.operation_editor.update_area_gizmo(
            ui,
            &self.project,
            rect,
            gizmo_mvp,
            response.hovered() && !over_viewport_control && !over_nav_cube,
            area_gizmo_enabled,
            self.options.gizmo_snap(),
            &area_reserved,
        );
        let height_blocks_navigation = self.operation_editor.update_height_gizmo(
            ui,
            &mut self.project,
            rect,
            gizmo_mvp,
            response.hovered()
                && !over_viewport_control
                && !over_nav_cube
                && !area_blocks_navigation,
            area_gizmo_enabled,
            self.options.gizmo_snap(),
            &area_reserved,
        );
        let origin_blocks_navigation = self.origin_gizmo.update(
            ui,
            &mut self.project,
            rect,
            gizmo_mvp,
            response.hovered()
                && !over_viewport_control
                && !over_nav_cube
                && !area_blocks_navigation
                && !height_blocks_navigation,
            area_gizmo_enabled,
            self.options.gizmo_snap(),
            &area_reserved,
        );
        let stock_blocks_navigation = self.stock_gizmo.update(
            ui,
            &mut self.project,
            rect,
            gizmo_mvp,
            response.hovered()
                && !over_viewport_control
                && !over_nav_cube
                && !area_blocks_navigation
                && !height_blocks_navigation
                && !origin_blocks_navigation,
            area_gizmo_enabled,
            self.options.gizmo_snap(),
            &area_reserved,
        );
        let workspace_blocks_navigation = self.workspace_gizmo.update(
            ui,
            &mut self.project,
            rect,
            gizmo_mvp,
            response.hovered()
                && !over_viewport_control
                && !over_nav_cube
                && !area_blocks_navigation
                && !height_blocks_navigation
                && !origin_blocks_navigation
                && !stock_blocks_navigation,
            area_gizmo_enabled,
            self.options.gizmo_snap(),
            &area_reserved,
        );
        if area_blocks_navigation
            || height_blocks_navigation
            || origin_blocks_navigation
            || stock_blocks_navigation
            || workspace_blocks_navigation
        {
            self.pending_pick = None;
            *self.pick_result.lock() = None;
            self.pivot_press = PivotPress::default();
        }
        let obstacle_blocks_navigation = self.obstacle_gizmo.update(
            ui,
            &mut self.project,
            rect,
            gizmo_mvp,
            bindings.orbit,
            response.hovered()
                && !over_viewport_control
                && !over_nav_cube
                && !area_blocks_navigation
                && !height_blocks_navigation
                && !origin_blocks_navigation
                && !stock_blocks_navigation
                && !workspace_blocks_navigation,
            gizmo_enabled,
            self.options.gizmo_snap(),
        );
        let gizmo_blocks_navigation = obstacle_blocks_navigation
            || area_blocks_navigation
            || height_blocks_navigation
            || origin_blocks_navigation
            || stock_blocks_navigation
            || workspace_blocks_navigation;
        let cube_input = self.cube_gesture.update(
            cube_start,
            cube_position,
            cube_down,
            cube_released,
            focused && cube_rect.is_some() && !gizmo_blocks_navigation,
        );
        over_nav_cube |= cube_input.consumed;
        if cube_input.started {
            // No seleccionar otro pivote sobre la pieza al pulsar el cubo.
            self.pending_pick = None;
            *self.pick_result.lock() = None;
            self.pivot_press = PivotPress::default();
        }
        if cube_input.delta != egui::Vec2::ZERO {
            self.orbit_by(cube_input.delta);
            ui.ctx().request_repaint();
        }
        if !gizmo_blocks_navigation
            && bindings.orbit_pressed(ui.ctx())
            && response.hovered()
            && !over_viewport_control
            && !over_nav_cube
            && !self.busy()
            && self.project.model.is_some()
            && let Some(pos) = response
                .interact_pointer_pos()
                .filter(|p| rect.contains(*p))
        {
            self.pending_pick = Some(pos);
            self.pivot_press.start();
            ui.ctx().request_repaint();
        }
        if !gizmo_blocks_navigation && !over_nav_cube && !snap_press && bindings.orbit_dragged(&response) {
            // La seleccion mediante GL termina antes de ejecutar el arrastre.
            // La primera fraccion de movimiento no se pierde ni usa el pivote viejo.
            if let Some(drag) = self.pivot_press.motion(response.drag_motion()) {
                self.orbit_by(drag);
            }
            ui.ctx().request_repaint();
        }
        if !gizmo_blocks_navigation && !over_nav_cube && !snap_press && bindings.pan_dragged(&response) {
            let drag = response.drag_motion();
            // Usar la misma base que la proyeccion y el zoom:
            // Z x direccion se anula en una vista superior exacta.
            let (right, up, _) = navigation::camera_axes(self.yaw, self.pitch);
            let distance = render::fit_distance(rect.width() / rect.height()) * self.distance;
            let units = 2.0 * distance * (22.5f32.to_radians()).tan() / rect.height();
            self.pan += (-right * drag.x + up * drag.y) * units;
            ui.ctx().request_repaint();
        }
        if !gizmo_blocks_navigation
            && response.hovered()
            && !over_viewport_control
            && !over_nav_cube
        {
            let scroll = ui.ctx().input(|i| i.smooth_scroll_delta.y);
            if scroll.is_finite() && scroll != 0.0 {
                let old_zoom = self.distance;
                let factor = (-scroll * 0.003).clamp(-2.0, 2.0).exp();
                let new_zoom = (old_zoom * factor).clamp(0.05, 20.0);
                if new_zoom != old_zoom
                    && let Some(pointer) = response.hover_pos()
                {
                    // Las posiciones del raton y del viewport son puntos logicos de egui.
                    // Su cociente produce NDC, independiente de DPI y del STL.
                    let cursor = glam::Vec2::new(
                        2.0 * (pointer.x - rect.left()) / rect.width() - 1.0,
                        1.0 - 2.0 * (pointer.y - rect.top()) / rect.height(),
                    );
                    self.pan = navigation::zoom_target_at_cursor(
                        self.pan,
                        self.yaw,
                        self.pitch,
                        old_zoom,
                        new_zoom,
                        rect.width() / rect.height(),
                        cursor,
                    );
                    self.distance = new_zoom;
                    ui.ctx().request_repaint();
                }
            }
        }
        let yaw = self.yaw;
        let pitch = self.pitch;
        let distance = self.distance;
        let pan = self.pan;
        let projection = self.projection;
        let aspect = rect.width() / rect.height().max(1.0);
        let model_color = self.project.model_color;
        let visual_transform = self
            .project
            .model
            .as_ref()
            .and_then(|model| {
                self.project
                    .model_transform
                    .preview_matrix(&model.raw_bounds, &model.bounds)
                    .ok()
            })
            .unwrap_or(glam::Mat4::IDENTITY);
        let renderer = Arc::clone(&self.renderer);
        let stock_renderer = Arc::clone(&self.stock_renderer);
        let workspace_renderer = Arc::clone(&self.workspace_renderer);
        let grid_renderer = Arc::clone(&self.grid_renderer);
        let grid_frame = if self.options.show_grid() {
            self.project
                .model
                .as_ref()
                .and_then(|model| grid_render::GridFrame::new(model, work_units::current(ui.ctx())))
        } else {
            None
        };
        let workspace_geometry = workspace_render::WorkspaceGeometry::from_project(&self.project);
        let mut obstacle_geometries =
            workspace_render::ObstacleGeometry::from_project(&self.project);
        let mount_mvp =
            navigation::view_projection_mode(yaw, pitch, distance, aspect, pan, projection);
        workspace_render::ObstacleGeometry::sort_for_view(&mut obstacle_geometries, mount_mvp);
        let cam_marker_renderer = Arc::clone(&self.cam_marker_renderer);
        let (input_status, input_surface) = self.nc_playback_ui.operation_input_preview(
            &self.project,
            self.cam.results(),
            &self.tool_library,
            &self.post_ui,
            ui.ctx(),
        );
        let stock_geometry = stock_render::StockGeometry::from_project(&self.project)
            .map(|geometry| geometry.with_input_status(input_status));
        let marker_instances = self.project.model.as_ref().map_or_else(Vec::new, |model| {
            cam_panel::CamPanel::marker_instances_3d(self.cam.results(), model, &self.project)
        });
        let lod_enabled = self.options.dynamic_lod();
        let picking = self.pending_pick.take();
        let pick_result = Arc::clone(&self.pick_result);
        let pick_ctx = ui.ctx().clone();
        ui.painter().add(egui::PaintCallback {
            rect,
            callback: Arc::new(egui_glow::CallbackFn::new(move |info, painter| {
                let _span = diagnostics::Span::slow("GL dibujar escena o marcadores CAM");
                use glow::HasContext as _;
                let clip = egui::PaintCallbackInfo {
                    clip_rect: info.clip_rect.intersect(info.viewport),
                    ..info
                }
                .clip_rect_in_pixels();
                unsafe {
                    painter.gl().scissor(
                        clip.left_px,
                        clip.from_bottom_px,
                        clip.width_px,
                        clip.height_px,
                    );
                }
                {
                    let mut mesh = renderer.lock();
                    mesh.set_model_color(model_color);
                    mesh.set_visual_transform(visual_transform);
                    let viewport = info.viewport_in_pixels();
                    let reduced = mesh.paint(
                        painter.gl(),
                        yaw,
                        pitch,
                        distance,
                        aspect,
                        pan,
                        projection,
                        render::CacheTarget {
                            framebuffer: painter.intermediate_fbo(),
                            viewport: [
                                viewport.left_px,
                                viewport.from_bottom_px,
                                viewport.width_px,
                                viewport.height_px,
                            ],
                            clip: [
                                clip.left_px,
                                clip.from_bottom_px,
                                clip.width_px,
                                clip.height_px,
                            ],
                        },
                        picking.is_some() || !lod_enabled,
                    );
                    if reduced {
                        // Asegurar la recuperacion de calidad al cesar el movimiento.
                        pick_ctx.request_repaint_after(Duration::from_millis(100));
                    }
                }
                // Consultar la escena renderizada: no se relee el fichero ni se
                // inspeccionan triángulos desde la UI. Solo una vez por clic sobre el modelo.
                if let Some(pos) = picking {
                    let viewport = info.viewport_in_pixels();
                    let x = (pos.x * info.pixels_per_point).floor() as i32;
                    let y = info.screen_size_px[1] as i32
                        - 1
                        - (pos.y * info.pixels_per_point).floor() as i32;
                    let hit = scene_pick::pick_visible_surface(
                        painter.gl(),
                        painter.intermediate_fbo(),
                        scene_pick::PixelViewport {
                            left: viewport.left_px,
                            bottom: viewport.from_bottom_px,
                            width: viewport.width_px,
                            height: viewport.height_px,
                        },
                        x,
                        y,
                        navigation::view_projection_mode(
                            yaw, pitch, distance, aspect, pan, projection,
                        ),
                    );
                    *pick_result.lock() = Some(hit);
                    pick_ctx.request_repaint();
                }
                // Rejilla despues de STL y picking, sin escribir profundidad.
                if let Some(frame) = grid_frame {
                    grid_renderer.paint(
                        painter.gl(),
                        frame,
                        mount_mvp,
                        pan,
                        info.viewport.height(),
                    );
                }
                // El plano es un overlay independiente; no altera picking ni la malla.
                if let Some(geometry) = &workspace_geometry {
                    workspace_renderer.paint(
                        painter.gl(),
                        geometry,
                        navigation::view_projection_mode(
                            yaw, pitch, distance, aspect, pan, projection,
                        ),
                    );
                }
                // El STL ya ha escrito el depth buffer. No se modifica su importador.
                stock_renderer.lock().paint(
                    painter.gl(),
                    stock_geometry.as_ref(),
                    input_surface.as_deref(),
                    stock_render::Camera {
                        yaw,
                        pitch,
                        zoom: distance,
                        aspect,
                        pan,
                        projection,
                    },
                );
                workspace_renderer.paint_obstacles(painter.gl(), &obstacle_geometries, mount_mvp);
            })),
        });
        // Reglas contextuales proyectadas con la misma camara de la escena.
        let ruler_reserved = [
            cube_rect,
            show_projection_control.then_some(projection_control_rect),
            show_snap_control.then_some(snap_control_rect),
        ];
        let graduated_axes =
            ruler_overlay::paint(ui, rect, &self.project, mount_mvp, &ruler_reserved);
        overlay::paint(
            ui,
            rect,
            &mut self.project,
            overlay::Camera {
                yaw,
                pitch,
                zoom: distance,
                pan,
                projection,
            },
            graduated_axes,
            !gizmo_blocks_navigation && response.clicked() && !over_nav_cube && !over_viewport_control,
            if over_viewport_control || cube_input.consumed
                || area_blocks_navigation
                || height_blocks_navigation
                || origin_blocks_navigation
                || stock_blocks_navigation
            {
                None
            } else {
                response.hover_pos()
            },
        );
        if self.project.model_transform.is_identity()
            && let (Some(profiles), Some(model)) = (&self.sample_profiles, &self.project.model)
        {
            profiles.paint(ui, rect, model, yaw, pitch, distance, pan, projection);
        }
        if self.project.model_transform.is_identity()
            && let (Some(sections), Some(model)) = (&self.section_profiles, &self.project.model)
        {
            sections.paint(ui, rect, model, yaw, pitch, distance, pan, projection);
        }
        if let Some(model) = &self.project.model {
            cam_panel::CamPanel::paint(
                self.cam.results(),
                ui,
                rect,
                model,
                &self.project,
                self.options.show_planner_links(),
                yaw,
                pitch,
                distance,
                pan,
                projection,
            );
        }
        if self.nc_playback_ui.compact_visible(&self.project)
            && self.nc_playback_ui.compact_controls(
                ui.ctx(),
                rect,
                &self.project,
                &self.tool_library,
            )
        {
            self.nc_playback_ui.set_simulator_panel_open(false);
        }
        let material_busy = self.busy()
            || self.cam.calculation_running()
            || self.batch_calculation.is_some()
            || self.pending_cam_command.is_some();
        if let Some(command) =
            self.nc_playback_ui
                .idle_simulator_panel(ui.ctx(), rect, &self.project, material_busy)
        {
            self.request_cam_command(command, ui.ctx());
        }
        self.nc_playback_ui.paint(
            ui,
            rect,
            &self.project,
            yaw,
            pitch,
            distance,
            pan,
            projection,
            self.options.trail_settings(),
            self.options.relief_mode(),
        );
        self.nc_export_ui.paint_issue_focus(
            ui,
            rect,
            &self.project,
            nc_tool_overlay::Camera {
                yaw,
                pitch,
                distance,
                pan,
                projection,
            },
        );
        // Marcadores renderizados tras las lineas egui: sus fragmentos opacos
        // sustituyen visualmente las lineas que quedan por debajo del solido.
        // No se limpia profundidad: se conserva la del STL en este mismo viewport.
        if !marker_instances.is_empty() {
            ui.painter().add(egui::PaintCallback {
                rect,
                callback: Arc::new(egui_glow::CallbackFn::new(move |info, painter| {
                    let _span = diagnostics::Span::slow("GL dibujar escena o marcadores CAM");
                    use glow::HasContext as _;
                    let clip = egui::PaintCallbackInfo {
                        clip_rect: info.clip_rect.intersect(info.viewport),
                        ..info
                    }
                    .clip_rect_in_pixels();
                    unsafe {
                        painter.gl().enable(glow::SCISSOR_TEST);
                        painter.gl().scissor(
                            clip.left_px,
                            clip.from_bottom_px,
                            clip.width_px,
                            clip.height_px,
                        );
                    }
                    cam_marker_renderer.lock().paint(
                        painter.gl(),
                        &marker_instances,
                        stock_render::Camera {
                            yaw,
                            pitch,
                            zoom: distance,
                            aspect,
                            pan,
                            projection,
                        },
                    );
                })),
            });
        }
        if gizmo_enabled {
            self.obstacle_gizmo.paint(
                ui,
                &self.project,
                rect,
                mount_mvp,
                if over_viewport_control || over_nav_cube {
                    None
                } else {
                    response.hover_pos()
                },
            );
        }
        self.operation_editor.paint_area_gizmo(
            ui,
            &self.project,
            rect,
            mount_mvp,
            if over_viewport_control || over_nav_cube || obstacle_blocks_navigation {
                None
            } else {
                response.hover_pos()
            },
            area_gizmo_enabled,
            &area_reserved,
        );
        self.operation_editor.paint_height_gizmo(
            ui,
            &self.project,
            rect,
            mount_mvp,
            if over_viewport_control
                || over_nav_cube
                || obstacle_blocks_navigation
                || area_blocks_navigation
            {
                None
            } else {
                response.hover_pos()
            },
            area_gizmo_enabled,
            &area_reserved,
        );
        self.origin_gizmo.paint(
            ui,
            &self.project,
            rect,
            mount_mvp,
            if over_viewport_control
                || over_nav_cube
                || obstacle_blocks_navigation
                || area_blocks_navigation
                || height_blocks_navigation
            {
                None
            } else {
                response.hover_pos()
            },
            area_gizmo_enabled,
            &area_reserved,
        );
        self.stock_gizmo.paint(
            ui,
            &self.project,
            rect,
            mount_mvp,
            if over_viewport_control
                || over_nav_cube
                || obstacle_blocks_navigation
                || area_blocks_navigation
                || height_blocks_navigation
                || origin_blocks_navigation
            {
                None
            } else {
                response.hover_pos()
            },
            area_gizmo_enabled,
            &area_reserved,
        );
        self.workspace_gizmo.paint(
            ui,
            &self.project,
            rect,
            mount_mvp,
            if over_viewport_control
                || over_nav_cube
                || obstacle_blocks_navigation
                || area_blocks_navigation
                || height_blocks_navigation
                || origin_blocks_navigation
                || stock_blocks_navigation
            {
                None
            } else {
                response.hover_pos()
            },
            area_gizmo_enabled,
            &area_reserved,
        );
        if !gizmo_blocks_navigation
            && self.pivot_press.marker_visible()
            && let Some(pivot) = self.orbit_pivot
        {
            // El indicador marca el punto REAL seleccionado, no el centro de pantalla.
            let mvp = navigation::view_projection_mode(
                self.yaw,
                self.pitch,
                self.distance,
                rect.width() / rect.height().max(1.0),
                self.pan,
                self.projection,
            );
            let clip = mvp * pivot.extend(1.0);
            if clip.is_finite() && clip.w > 0.0 {
                let ndc = clip.truncate() / clip.w;
                if ndc.is_finite()
                    && ndc.x.abs() <= 1.0
                    && ndc.y.abs() <= 1.0
                    && (-1.0..=1.0).contains(&ndc.z)
                {
                    let p = rect.center()
                        + egui::vec2(ndc.x * rect.width() * 0.5, -ndc.y * rect.height() * 0.5);
                    // Dos trazos contrastados: visible sobre cielo y malla oscura.
                    let outside = egui::Stroke::new(3.0, egui::Color32::BLACK);
                    let inside = egui::Stroke::new(1.5, egui::Color32::from_rgb(255, 230, 70));
                    for stroke in [outside, inside] {
                        ui.painter().circle_stroke(p, 6.0, stroke);
                        ui.painter().line_segment(
                            [p + egui::vec2(-10.0, 0.0), p + egui::vec2(10.0, 0.0)],
                            stroke,
                        );
                        ui.painter().line_segment(
                            [p + egui::vec2(0.0, -10.0), p + egui::vec2(0.0, 10.0)],
                            stroke,
                        );
                    }
                }
            }
        }
        ui.painter().text(
            rect.left_top() + egui::vec2(12.0, 12.0),
            egui::Align2::LEFT_TOP,
            "VISTA 3D  ·  Pulsar + arrastrar: pivote y rotación  ·  Zoom: rueda  ·  Desplazar: botón derecho",
            egui::FontId::monospace(12.0),
            egui::Color32::LIGHT_GRAY,
        );
        if let Some(area) = cube_rect
            && let Some(target) = nav_cube::paint(
                ui,
                area,
                yaw,
                pitch,
                if cube_input.dragging {
                    None
                } else {
                    cube_input.click.or_else(|| response.hover_pos())
                },
                !gizmo_blocks_navigation && cube_input.click.is_some(),
            )
        {
            self.cube_view(target);
            ui.ctx().request_repaint();
        }
        if cube_input.dragging {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
        }
        if show_snap_control {
            self.options.paint_gizmo_snap(ui, snap_control_rect, !gizmo_blocks_navigation);
        }
        // Dibujar despues de la escena para que el control quede delante.
        if show_projection_control {
            // Ambos estados permanecen visibles; solo el activo se resalta.
            // Se toman los colores del tema de egui (claro u oscuro).
            let selected_background = ui.visuals().selection.bg_fill;
            let normal_background = ui.visuals().widgets.inactive.bg_fill;
            let selected_foreground = ui.visuals().selection.stroke.color;
            let normal_foreground = ui.visuals().text_color();
            let border = ui.visuals().widgets.inactive.bg_stroke.color;
            let gap = 4.0;
            let segment_width = (projection_control_rect.width() - gap) / 2.0;
            for (index, (mode, label, help)) in [
                (
                    navigation::Projection::Perspective,
                    "Persp",
                    "Proyección en perspectiva. Conserva orientación y zoom.",
                ),
                (
                    navigation::Projection::Orthographic,
                    "Orto",
                    "Proyección ortográfica. Conserva orientación y zoom.",
                ),
            ]
            .into_iter()
            .enumerate()
            {
                let active = self.projection == mode;
                let segment_rect = egui::Rect::from_min_size(
                    egui::pos2(
                        projection_control_rect.left() + index as f32 * (segment_width + gap),
                        projection_control_rect.top(),
                    ),
                    egui::vec2(segment_width, projection_control_rect.height()),
                );
                let text_color = if active {
                    selected_foreground
                } else {
                    normal_foreground
                };
                let fill = if active {
                    selected_background
                } else {
                    normal_background
                };
                let button = egui::Button::new(egui::RichText::new(label).color(text_color))
                    .fill(fill)
                    .stroke(egui::Stroke::new(1.0, border));
                if ui.place(segment_rect, button).on_hover_text(help).clicked()
                    && !active
                    && !gizmo_blocks_navigation
                {
                    self.cube_transition = None;
                    self.projection = mode;
                    ui.ctx().request_repaint();
                }
            }
        }
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let _frame_span = diagnostics::Span::slow("UI frame");
        self.poll(ui.ctx());
        self.cam.sync_tools(&mut self.project, &self.tool_library);
        let was_running = self.cam.calculation_running();
        if was_running { self.cam_failure = None; }
        let published = self.cam.poll(&mut self.project, &self.tool_library);
        if let Some(index) = published {
            self.cam_panel.result_published(
                &mut self.cam,
                index,
                &self.project,
                self.options.show_cam_report(),
            );
        } else if self.cam.calculation_running() {
            ui.ctx().request_repaint_after(Duration::from_millis(150));
        }
        if was_running && !self.cam.calculation_running() && published.is_none()
            && self.batch_calculation.is_none() && self.cam.calculation_message().starts_with("ERROR") {
            self.cam_failure = Some(self.cam.calculation_message().to_owned());
        }
        self.resume_pending_cam_command(published);
        self.continue_batch_calculation(ui.ctx());
        if self.nc_playback_ui.sync_batch_session(
            &self.project,
            self.cam.results(),
            &self.tool_library,
            &self.post_ui,
        ) {
            self.message = "ERROR: Simulacion invalidada; han cambiado las operaciones, herramientas o el postprocesador".into();
        }
        self.nc_playback_ui.sync_session(
            &self.project,
            &self.tool_library,
            self.current_stl_path.as_deref(),
        );
        crate::local_nc_files::publish_project(ui.ctx(), self.project_path.as_deref());
        egui::Panel::top("main_menu").show(ui, |ui| self.menu(ui));
        crate::local_nc_files::publish_project(ui.ctx(), self.project_path.as_deref());
        egui::Panel::bottom("lagucam_status").show(ui, |ui| self.status_bar(ui));
        let enabled = !self.busy();
        let before_transform = self.project.model_transform;
        let before_clearance = self.project.clearance_mm;
        let simulation_open = self.nc_playback_ui.material_calculation_running();
        self.panels.result_rows = match self.project.selection {
            project::selection::Selection::Operation(i) if !self.cam.is_calculating(i) =>
                self.cam.results().result_rows(i).map(|rows| (i, rows)),
            _ => None,
        };
        let open_docked = self.panels.show_docked(
            ui,
            &mut self.project,
            &mut self.property_error,
            enabled,
            simulation_open,
        );
        self.sync_simulator_panel(ui.ctx());
        egui::CentralPanel::default().show(ui, |ui| self.viewport(ui));
        let open_floating = self.panels.show_floating(
            ui.ctx(),
            &mut self.project,
            &mut self.property_error,
            enabled,
            simulation_open,
        );
        // El arbol define el orden de mecanizado. El cambio es solo de indice:
        // conservar las trayectorias calculadas, pero no los indices del exportador.
        if let Some((from, to)) = self.panels.take_move_operation()
            && from != to
            && from < self.project.operations.items.len()
            && to < self.project.operations.items.len()
        {
            use project::operations::remap_index_after_move;
            self.cam.operation_moved(from, to);
            self.operation_editor.operation_moved(from, to);
            if let Some(batch) = self.batch_calculation.as_mut() {
                batch.remap_after_move(from, to);
            }
            self.project.operations.move_item(from, to);
            if let project::selection::Selection::Operation(index) = self.project.selection {
                self.project.selection = project::selection::Selection::Operation(
                    remap_index_after_move(index, from, to),
                );
            }
            self.nc_export_ui.operation_reordered();
            self.nc_batch_export.invalidate();
            ui.ctx().request_repaint();
            if let Some(command) = self.pending_cam_command {
                self.pending_cam_command = command
                    .index()
                    .map(|index| command.with_index(remap_index_after_move(index, from, to)));
            }
        }
        if self.project.clearance_mm != before_clearance {
            self.cam.sync_tools(&mut self.project, &self.tool_library);
            self.nc_batch_export.invalidate();
            self.message = "Z de seguridad global modificada: trayectorias CAM invalidadas".into();
        }
        if self.project.model_transform != before_transform {
            self.section_profiles = None;
            self.sample_profiles = None;
            self.sample_profile_job = None;
            self.cam.sync_tools(&mut self.project, &self.tool_library);
            self.message = "Transformacion STL aplicada: bruto reajustado y CAM invalidado; revisar setup y area de corte".into();
        }
        // Consumir despues de ambos tipos de panel (acoplado y flotante).
        // La sincronizacion existente recupera el material retenido en el siguiente frame.
        if self.panels.take_open_simulator() {
            if !self.nc_playback_ui.simulator_panel_open() {
                self.nc_playback_ui.set_simulator_panel_open(true);
            }
            ui.ctx().request_repaint();
        }
        if let Some(command) = self.panels.take_operation_command() {
            self.request_cam_command(command, ui.ctx());
        }
        if let Some(index) = self.panels.take_report_operation() {
            if let Err(error) =
                self.cam_panel
                    .open_operation_report(&self.cam, index, &self.project)
            {
                self.message = format!("ERROR: {error}");
            }
        }
        if let Some(request) = self.panels.take_edit_operation() {
            match request {
                project_ui::OperationEditorRequest::Edit(index) => {
                    self.operation_editor.open_editor(index, &self.project);
                }
                project_ui::OperationEditorRequest::Delete(index) => {
                    if self.cam.calculation_running() || self.batch_calculation.is_some() {
                        self.message =
                            "ERROR: Espera a que termine el cálculo CAM antes de eliminar".into();
                    } else {
                        self.operation_editor
                            .open_delete_confirmation(index, &self.project);
                    }
                }
            }
        }
        self.operation_editor.show_editor(
            &mut self.cam,
            ui.ctx(),
            &mut self.project,
            &self.tool_library,
        );
        information_ui::show(ui.ctx());
        crate::cnc_files_ui::show(ui.ctx());
        if open_docked || open_floating {
            self.file_dialog(ui.ctx().clone());
        }
        self.panels.save_if_needed(ui.ctx());
        if ui.ctx().input(|i| i.viewport().close_requested()) {
            self.stock_gizmo.cancel(&mut self.project);
            self.workspace_gizmo.cancel(&mut self.project);
            self.origin_gizmo.cancel(&mut self.project);
            self.obstacle_gizmo.cancel(&mut self.project);
        }
        if ui.ctx().input(|i| i.viewport().close_requested())
            && !self.exit_approved
            && self.is_dirty()
        {
            ui.ctx()
                .send_viewport_cmd(egui::ViewportCommand::CancelClose);
            if !self.ask_unsaved {
                self.pending_action = Some(FileAction::Exit);
                self.ask_unsaved = true;
            }
        }
        self.unsaved_dialog(ui.ctx());
        self.tool_ui.show(
            ui.ctx(),
            &mut self.tool_library,
            self.tool_library_path.as_deref(),
        );
        self.cam.sync_tools(&mut self.project, &self.tool_library);
        self.nc_export_ui.show(
            ui.ctx(),
            &self.project,
            self.cam.results(),
            &self.tool_library,
            &self.post_ui,
            &self.machine_ui,
        );
        self.nc_batch_export.show(
            ui.ctx(),
            &self.project,
            self.cam.results(),
            &self.tool_library,
            &self.post_ui,
            &self.machine_ui,
        );
        if let Some((text, xyz, tool_signature)) = self.nc_export_ui.take_playback_request() {
            if self.nc_playback_ui.material_calculation_running() {
                self.message = "ERROR: Hay un calculo de material en curso".into();
            } else {
                self.nc_playback_ui
                    .load_generated(text, xyz, tool_signature);
            }
        }
        if !self.nc_playback_ui.compact_active() {
            self.nc_playback_ui
                .show(ui.ctx(), &self.project, &self.tool_library);
        }
        self.post_ui.show(ui.ctx());
        self.machine_ui.show(ui.ctx());
        let geometry_editable = !self.busy()
            && !self.cam.calculation_running()
            && self.batch_calculation.is_none()
            && self.pending_cam_command.is_none()
            && !self.nc_playback_ui.material_calculation_running();
        self.options.show(ui.ctx(), geometry_editable);
        self.cam.set_memory(self.options.memory_settings());
        if self.cam.set_geometry(
            self.options.geometry_step_mm(),
            &mut self.project,
            &self.tool_library,
        ) {
            self.nc_export_ui = nc_export_ui::NcExportUi::default();
            self.nc_batch_export.invalidate();
            self.nc_playback_ui.invalidate_generated();
            self.message =
                "Configuracion del motor CAM modificada: vuelve a calcular las trayectorias".into();
            ui.ctx().request_repaint();
        }
        self.show_processing(ui.ctx());
        diagnostics::show(ui.ctx());
        let name = self
            .project_path
            .as_deref()
            .and_then(|path| path.file_stem())
            .map(|name| name.to_string_lossy());
        let dirty = self.is_dirty();
        let title = format!(
            "{} - {}{}",
            APP_WINDOW_TITLE,
            if dirty { "* " } else { "" },
            name.as_deref().unwrap_or("Sin título")
        );
        let title_id = egui::Id::unique("lagucam_native_window_title");
        let changed = ui.ctx().data_mut(|data| {
            if data.get_temp::<String>(title_id).as_ref() == Some(&title) {
                false
            } else {
                data.insert_temp(title_id, title.clone());
                true
            }
        });
        if changed {
            ui.ctx()
                .send_viewport_cmd(egui::ViewportCommand::Title(title));
        }
        if !self.busy()
            && self.batch_calculation.is_none()
            && self.pending_cam_command.is_none()
            && !self.ask_unsaved
        {
            self.cam_panel.show_calculation_report(&self.cam, ui.ctx());
        }
    }

    fn on_exit(&mut self, gl: Option<&glow::Context>) {
        self.panels.save();
        self.cancel.store(true, Ordering::Relaxed);
        self.receiving = None;
        if let Some(gl) = gl {
            self.nc_playback_ui.destroy_scene_gl(gl);
            self.cam_marker_renderer.lock().destroy(gl);
            self.grid_renderer.destroy(gl);
            self.workspace_renderer.destroy(gl);
            self.stock_renderer.lock().destroy(gl);
            self.renderer.lock().destroy(gl);
        }
    }
}

const APP_WINDOW_TITLE: &str = concat!("LaguCAM v", env!("CARGO_PKG_VERSION"));

fn main() -> eframe::Result {
    let options = eframe::NativeOptions {
        renderer: eframe::Renderer::Glow,
        depth_buffer: 24,
        multisampling: 4,
        viewport: egui::ViewportBuilder::default()
            .with_title(APP_WINDOW_TITLE)
            .with_icon(
                eframe::icon_data::from_png_bytes(include_bytes!("../assets/lagucam.png"))
                    .expect("Icono LaguCAM integrado invalido"),
            )
            .with_inner_size([1280.0, 800.0])
            .with_maximized(true),
        ..Default::default()
    };
    eframe::run_native(
        "LaguCAM",
        options,
        Box::new(|cc| {
            App::new(cc)
                .map(|app| Box::new(app) as Box<dyn eframe::App>)
                .map_err(|e| std::io::Error::other(e).into())
        }),
    )
}

#[cfg(test)]
mod pivot_press_tests {
    use super::PivotPress;
    use eframe::egui;

    #[test]
    fn buffers_drag_until_hit_is_resolved() {
        let mut press = PivotPress::default();
        press.start();
        assert_eq!(press.motion(egui::vec2(3.0, -1.0)), None);
        assert_eq!(press.motion(egui::vec2(2.0, 4.0)), None);
        assert_eq!(press.complete(), egui::vec2(5.0, 3.0));
        assert_eq!(
            press.motion(egui::vec2(1.0, 2.0)),
            Some(egui::vec2(1.0, 2.0))
        );
    }

    #[test]
    fn cancellation_drops_old_motion_before_next_press() {
        let mut press = PivotPress::default();
        press.start();
        assert_eq!(press.motion(egui::vec2(12.0, 8.0)), None);
        press = PivotPress::default();
        press.start();
        assert_eq!(press.complete(), egui::Vec2::ZERO);
    }

    #[test]
    fn marker_follows_press_release_without_forgetting_pivot_request() {
        let mut press = PivotPress::default();
        assert!(!press.marker_visible());
        press.start();
        assert!(!press.marker_visible()); // Aun esperando la superficie de GL.
        assert_eq!(press.complete(), egui::Vec2::ZERO);
        assert!(press.marker_visible());
        press.sync_held(false);
        assert!(!press.marker_visible());
        press.start();
        assert!(press.waiting_for_hit);
        press.sync_held(false);
        assert!(press.waiting_for_hit); // El clic sigue eligiendo pivote al soltar.
        assert!(!press.marker_visible());
    }

    #[test]
    fn default_action_bindings_match_existing_mouse_controls() {
        let bindings = super::NavigationBindings::default();
        assert_eq!(bindings.orbit, egui::PointerButton::Primary);
        assert_eq!(
            bindings.pan,
            [egui::PointerButton::Secondary, egui::PointerButton::Middle]
        );
    }
}
