//! Opciones globales de LaguCAM, independientes de los proyectos.
use eframe::egui;
use serde::{Deserialize, Serialize};
use std::{fs, io::ErrorKind, path::PathBuf};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
enum Theme {
    #[default]
    Dark,
    Light,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
enum GeometryEngine {
    #[default]
    Bvh,
    ZGrid,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
struct GeometrySettings {
    engine: GeometryEngine,
    resolution_mm: f64,
}

impl Default for GeometrySettings {
    fn default() -> Self {
        Self {
            engine: GeometryEngine::Bvh,
            resolution_mm: 0.025,
        }
    }
}

impl GeometrySettings {
    fn effective_step(self) -> Option<f64> {
        (self.engine == GeometryEngine::ZGrid).then_some(self.resolution_mm)
    }

    fn validate(self) -> Result<(), String> {
        validate_geometry_step(Some(self.resolution_mm))
    }
}

pub(crate) use cam_libre_visor::cam_inputs::validate_geometry_step;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
enum MemoryMode {
    #[default]
    Automatic,
    Manual,
    Unlimited,
}

const GIB: f64 = 1073741824.0;

/// Presupuesto estimado por calculo, no un limite de RSS del proceso.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub(crate) struct MemorySettings {
    mode: MemoryMode,
    manual_gib: f64,
}

impl Default for MemorySettings {
    fn default() -> Self {
        Self {
            mode: MemoryMode::Automatic,
            manual_gib: 8.0,
        }
    }
}

impl MemorySettings {
    fn validate(self) -> Result<(), String> {
        let bytes = self.manual_gib * GIB;
        if !self.manual_gib.is_finite()
            || self.manual_gib < 0.25
            || !bytes.is_finite()
            || bytes >= isize::MAX as f64
        {
            return Err("Limite de memoria manual invalido".into());
        }
        Ok(())
    }

    pub(crate) fn budget_bytes(self) -> Result<usize, String> {
        self.validate()?;
        match self.mode {
            MemoryMode::Automatic => automatic_budget(available_memory_bytes()?),
            MemoryMode::Manual => Ok((self.manual_gib * GIB) as usize),
            // El limite representable de una asignacion Rust no es una cuota de RAM.
            MemoryMode::Unlimited => Ok(isize::MAX as usize),
        }
    }
}

fn automatic_budget(available: u64) -> Result<usize, String> {
    let bytes = available.saturating_sub(available.div_ceil(4));
    let budget = bytes.min(isize::MAX as u64) as usize;
    if budget == 0 {
        return Err("No hay memoria disponible para CAM".into());
    }
    Ok(budget)
}

#[cfg(windows)]
fn available_memory_bytes() -> Result<u64, String> {
    #[repr(C)]
    #[derive(Default)]
    struct MemoryStatus {
        length: u32,
        memory_load: u32,
        total_phys: u64,
        avail_phys: u64,
        total_page_file: u64,
        avail_page_file: u64,
        total_virtual: u64,
        avail_virtual: u64,
        avail_extended_virtual: u64,
    }
    #[link(name = "kernel32")]
    unsafe extern "system" {
        fn GlobalMemoryStatusEx(status: *mut MemoryStatus) -> i32;
    }
    let mut status = MemoryStatus {
        length: std::mem::size_of::<MemoryStatus>() as u32,
        ..Default::default()
    };
    // SAFETY: MEMORYSTATUSEX tiene el layout C esperado y dwLength inicializado.
    if unsafe { GlobalMemoryStatusEx(&mut status) } == 0 {
        return Err(format!(
            "No se puede consultar la memoria disponible: {}",
            std::io::Error::last_os_error()
        ));
    }
    Ok(status
        .avail_phys
        .min(status.avail_page_file)
        .min(status.avail_virtual))
}

#[cfg(target_os = "linux")]
fn available_memory_bytes() -> Result<u64, String> {
    let info = fs::read_to_string("/proc/meminfo").map_err(|e| e.to_string())?;
    let kib = info
        .lines()
        .find_map(|line| {
            let rest = line.strip_prefix("MemAvailable:")?;
            rest.split_whitespace().next()?.parse::<u64>().ok()
        })
        .ok_or("MemAvailable no disponible; selecciona memoria manual")?;
    kib.checked_mul(1024)
        .ok_or_else(|| "Memoria fuera de rango".into())
}

#[cfg(not(any(windows, target_os = "linux")))]
fn available_memory_bytes() -> Result<u64, String> {
    Err("Consulta de memoria no disponible en esta plataforma; selecciona memoria manual".into())
}

/// Ajuste de posicion relativa al bruto o dimension; solo durante el arrastre.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub(crate) enum GizmoSnap {
    Free,
    TenthMm,
    #[default]
    OneMm,
    TenMm,
}

impl GizmoSnap {
    pub(crate) fn step_mm(self) -> Option<f64> {
        match self {
            Self::Free => None,
            Self::TenthMm => Some(0.1),
            Self::OneMm => Some(1.0),
            Self::TenMm => Some(10.0),
        }
    }
}

/// Regla capturada al iniciar un arrastre, independiente de cambios posteriores de UI.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct SnapRule {
    increment: GizmoSnap,
    force_multiple: bool,
}

impl SnapRule {
    pub(crate) fn new(increment: GizmoSnap, force_multiple: bool) -> Self {
        Self { increment, force_multiple }
    }

    pub(crate) fn apply(self, original: f64, delta: f64) -> f64 {
        match self.increment.step_mm() {
            Some(step) if self.force_multiple => ((original + delta) / step).round() * step,
            Some(step) => original + (delta / step).round() * step,
            None => original + delta,
        }
    }

    pub(crate) fn forced_step(self) -> Option<f64> {
        if self.force_multiple { self.increment.step_mm() } else { None }
    }
}

/// Preferencias visuales de reproduccion NC, independientes de los proyectos.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub(crate) struct TrailSettings {
    pub(crate) enabled: bool,
    pub(crate) distance_mm: f64,
    pub(crate) material_rgb: [u8; 3],
    pub(crate) rapid_rgb: [u8; 3],
    pub(crate) feed_rgb: [u8; 3],
}

impl Default for TrailSettings {
    fn default() -> Self {
        Self {
            enabled: true,
            distance_mm: 100.0,
            material_rgb: [255, 0, 255],
            rapid_rgb: [255, 0, 0],
            feed_rgb: [0, 255, 0],
        }
    }
}

impl TrailSettings {
    fn normalize(&mut self) {
        if !(1.0..=2000.0).contains(&self.distance_mm) {
            self.distance_mm = Self::default().distance_mm;
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum OptionsTab {
    #[default]
    General,
    Viewer,
    Cam,
    Simulation,
    Nc,
}

/// Calidad visual del material disperso NC; no afecta al barrido.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
#[repr(i32)]
pub(crate) enum ReliefMode {
    Basic = 0,
    #[default]
    Contrast = 1,
    Enhanced = 2,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
struct Settings {
    version: u32,
    theme: Theme,
    work_units: crate::work_units::WorkUnits,
    geometry: GeometrySettings,
    memory: MemorySettings,
    dynamic_lod: bool,
    gizmo_snap: GizmoSnap,
    gizmo_force_multiple: bool,
    show_grid: bool,
    show_planner_links: bool,
    show_cam_report: bool,
    nc_output_dir: Option<PathBuf>,
    trail: TrailSettings,
    relief_mode: ReliefMode,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            version: 1,
            theme: Theme::Dark,
            work_units: crate::work_units::WorkUnits::Mm,
            geometry: GeometrySettings::default(),
            memory: MemorySettings::default(),
            dynamic_lod: true,
            gizmo_snap: GizmoSnap::default(),
            gizmo_force_multiple: false,
            show_grid: true,
            show_planner_links: true,
            show_cam_report: false,
            nc_output_dir: None,
            trail: TrailSettings::default(),
            relief_mode: ReliefMode::default(),
        }
    }
}

pub struct Options {
    pub open: bool,
    path: Option<PathBuf>,
    settings: Settings,
    tab: OptionsTab,
    error: Option<String>,
}

impl Options {
    pub fn load(ctx: &egui::Context) -> Self {
        let (path, mut error) = match crate::portable::config_file("settings.json") {
            Ok(path) => (Some(path), None),
            Err(error) => (None, Some(error)),
        };
        let mut settings = Settings::default();
        if let Some(path) = &path {
            match fs::read(path) {
                Ok(bytes) => match serde_json::from_slice::<Settings>(&bytes) {
                    Ok(saved) if saved.version == 1 => match saved
                        .geometry
                        .validate()
                        .and_then(|_| saved.memory.validate())
                    {
                        Ok(()) => settings = saved,
                        Err(e) => error = Some(e),
                    },
                    Ok(_) => error = Some("Versión desconocida de config/settings.json".into()),
                    Err(e) => error = Some(format!("config/settings.json no es válido: {e}")),
                },
                Err(e) if e.kind() == ErrorKind::NotFound => {}
                Err(e) => error = Some(format!("No se pueden leer las preferencias: {e}")),
            }
        }
        settings.trail.normalize();
        apply_theme(ctx, settings.theme);
        crate::work_units::publish(ctx, settings.work_units);
        crate::local_nc_files::publish_output(ctx, settings.nc_output_dir.clone());
        Self {
            open: false,
            path,
            settings,
            tab: OptionsTab::default(),
            error,
        }
    }

    fn save(&mut self) {
        let result = (|| -> Result<(), String> {
            let path = self.path.as_ref().ok_or("Carpeta portable no disponible")?;
            let bytes = serde_json::to_vec_pretty(&self.settings).map_err(|e| e.to_string())?;
            crate::portable::atomic_write(path, &bytes)
        })();
        self.error = result.err();
    }

    pub(crate) fn gizmo_snap(&self) -> SnapRule {
        SnapRule::new(self.settings.gizmo_snap, self.settings.gizmo_force_multiple)
    }

    /// Cinco botones iguales, dibujados sobre el visor tras la escena GL.
    pub(crate) fn paint_gizmo_snap(&mut self, ui: &mut egui::Ui, rect: egui::Rect, enabled: bool) {
        let gap = 4.0;
        let width = (rect.width() - 24.0 - 4.0 * gap) / 5.0;
        let mut increment = self.settings.gizmo_snap;
        let mut force = self.settings.gizmo_force_multiple;
        let theme = ui.visuals();
        let active_bg = theme.selection.bg_fill;
        let active_fg = theme.selection.stroke.color;
        let normal_bg = theme.widgets.inactive.bg_fill;
        let normal_fg = theme.text_color();
        let border = theme.widgets.inactive.bg_stroke.color;
        let disabled_fg = theme.widgets.noninteractive.fg_stroke.color;
        for (i, (value, label)) in [
            (None, "Snap"),
            (Some(GizmoSnap::Free), "Libre"),
            (Some(GizmoSnap::TenthMm), "0,1"),
            (Some(GizmoSnap::OneMm), "1"),
            (Some(GizmoSnap::TenMm), "10"),
        ].into_iter().enumerate() {
            let available = enabled && (value.is_some() || increment != GizmoSnap::Free);
            let selected = value.map_or(force && increment != GizmoSnap::Free, |v| v == increment);
            let button_rect = egui::Rect::from_min_size(
                egui::pos2(rect.left() + i as f32 * (width + gap), rect.top()),
                egui::vec2(width, rect.height()),
            );
            let fg = if !available { disabled_fg } else if selected { active_fg } else { normal_fg };
            let fill = if selected { active_bg } else { normal_bg };
            let help = if value.is_none() {
                "Forzar múltiplos exactos de la cota. Desactivado: incrementos relativos al inicio del arrastre."
            } else if value == Some(GizmoSnap::Free) {
                "Movimiento libre, sin ajuste"
            } else {
                "Incremento de ajuste en mm"
            };
            // El iman y la palabra comparten el mismo rectangulo e interaccion.
            let button = egui::Button::new(egui::RichText::new(label).color(fg))
                .min_size(button_rect.size())
                .selected(selected)
                .sense(if available { egui::Sense::click() } else { egui::Sense::hover() })
                .fill(fill).stroke(egui::Stroke::new(1.0, border));
            let button = if value.is_none() {
                button.left_text(egui::RichText::new(crate::icons::MAGNET)
                    .font(crate::icons::font(15.0)).color(fg)).gap(3.0)
            } else { button };
            let response = ui.place(button_rect, button).on_hover_text(help);
            if available && response.clicked() {
                if let Some(value) = value { increment = value; } else { force = !force; }
            }
        }
        ui.painter().text(egui::pos2(rect.right() - 10.0, rect.center().y),
            egui::Align2::CENTER_CENTER, "mm", egui::FontId::proportional(12.0), normal_fg);
        if increment != self.settings.gizmo_snap || force != self.settings.gizmo_force_multiple {
            self.settings.gizmo_snap = increment;
            self.settings.gizmo_force_multiple = force;
            self.save();
            ui.ctx().request_repaint();
        }
    }

    pub(crate) fn show_grid(&self) -> bool {
        self.settings.show_grid
    }

    pub fn dynamic_lod(&self) -> bool {
        self.settings.dynamic_lod
    }

    pub fn show_planner_links(&self) -> bool {
        self.settings.show_planner_links
    }

    pub fn set_show_planner_links(&mut self, value: bool) {
        if self.settings.show_planner_links != value {
            self.settings.show_planner_links = value;
            self.save();
        }
    }

    pub fn set_show_cam_report(&mut self, show: bool) {
        if self.settings.show_cam_report != show {
            self.settings.show_cam_report = show;
            self.save();
        }
    }

    pub fn show_cam_report(&self) -> bool {
        self.settings.show_cam_report
    }

    pub fn geometry_step_mm(&self) -> Option<f64> {
        self.settings.geometry.effective_step()
    }

    pub(crate) fn memory_settings(&self) -> MemorySettings {
        self.settings.memory
    }

    pub(crate) fn trail_settings(&self) -> TrailSettings {
        self.settings.trail
    }

    pub(crate) fn relief_mode(&self) -> ReliefMode {
        self.settings.relief_mode
    }

    fn show_simulation(&mut self, ui: &mut egui::Ui) {
        ui.heading("Visualización del material");
        let mut relief = self.settings.relief_mode;
        ui.radio_value(&mut relief, ReliefMode::Basic, "Básica")
            .on_hover_text("Iluminación lateral, sin contraste por altura ni oclusión.");
        ui.radio_value(&mut relief, ReliefMode::Contrast, "Contraste de altura")
            .on_hover_text("Diferencia las cotas sin lecturas adicionales de textura.");
        ui.radio_value(&mut relief, ReliefMode::Enhanced, "Relieve reforzado")
            .on_hover_text("Contraste de altura y oclusión local suave. Mayor coste GPU.");
        if relief != self.settings.relief_mode {
            self.settings.relief_mode = relief;
            self.save();
            ui.ctx().request_repaint();
        }
        ui.separator();
        let mut trail = self.settings.trail;
        ui.heading("Estela de herramienta");
        ui.checkbox(&mut trail.enabled, "Mostrar estela");
        ui.add_enabled_ui(trail.enabled, |ui| {
            ui.horizontal(|ui| {
                ui.label("Longitud del recorrido");
                let units = self.settings.work_units;
                units.drag_mm(ui, &mut trail.distance_mm, 1.0, Some((1.0, 2000.0)))
                    .on_hover_text("Distancia recorrida en XYZ");
                ui.label(units.symbol());
            });
        });
        ui.separator();
        ui.heading("Colores");
        egui::Grid::new("simulation_trail_colors").show(ui, |ui| {
            ui.label("Retirada de material");
            ui.color_edit_button_srgb(&mut trail.material_rgb);
            ui.end_row();
            ui.label("Movimiento rápido G0");
            ui.color_edit_button_srgb(&mut trail.rapid_rgb);
            ui.end_row();
            ui.label("Avance en vacío G1");
            ui.color_edit_button_srgb(&mut trail.feed_rgb);
            ui.end_row();
        });
        if ui.button("Restablecer colores").clicked() {
            let defaults = TrailSettings::default();
            trail.material_rgb = defaults.material_rgb;
            trail.rapid_rgb = defaults.rapid_rgb;
            trail.feed_rgb = defaults.feed_rgb;
        }
        trail.normalize();
        if trail != self.settings.trail {
            self.settings.trail = trail;
            self.save();
            ui.ctx().request_repaint();
        }
    }

    pub fn show(&mut self, ctx: &egui::Context, geometry_editable: bool) {
        if !self.open {
            return;
        }
        let mut open = self.open;
        egui::Window::new("Opciones de LaguCAM")
            .open(&mut open)
            .default_size([480.0, 440.0])
            .min_size([340.0, 240.0])
            .resizable(true)
            .collapsible(false)
            .show(ctx, |ui| {
                ui.horizontal_wrapped(|ui| {
                    for (tab, label) in [
                        (OptionsTab::General, "General"),
                        (OptionsTab::Viewer, "Visor 3D"),
                        (OptionsTab::Cam, "CAM"),
                        (OptionsTab::Simulation, "Simulación"),
                        (OptionsTab::Nc, "NC"),
                    ] {
                        ui.selectable_value(&mut self.tab, tab, label);
                    }
                });
                ui.separator();
                // El area visible ocupa el espacio elegido por el usuario.
                // Ninguna pestana impone sus dimensiones a la ventana.
                egui::ScrollArea::both()
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                match self.tab {
                OptionsTab::General => {
                ui.heading("Apariencia");
                ui.separator();
                ui.label("Tema de la interfaz");
                let mut theme = self.settings.theme;
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut theme, Theme::Dark, "Oscuro");
                    ui.selectable_value(&mut theme, Theme::Light, "Claro");
                });
                if theme != self.settings.theme {
                    self.settings.theme = theme;
                    apply_theme(ctx, theme);
                    self.save();
                }
                                ui.add_space(8.0);
                ui.small("El cambio se aplica inmediatamente, sin reiniciar.");
                ui.separator();
                ui.heading("Unidades de trabajo");
                ui.small("Afectan solo a la entrada y presentacion; STL, CAM y archivos guardados siguen en mm internos.");
                let mut work_units = self.settings.work_units;
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut work_units, crate::work_units::WorkUnits::Mm, "Milimetros (mm)");
                    ui.selectable_value(&mut work_units, crate::work_units::WorkUnits::Inch, "Pulgadas (in)");
                });
                if work_units != self.settings.work_units {
                    self.settings.work_units = work_units;
                    crate::work_units::publish(ctx, work_units);
                    self.save();
                }
                ui.small("El visor 3D conserva su fondo azul.");
                ui.separator();
                ui.label("Configuración portable");
                if let Some(path) = self.path.as_ref() { ui.monospace(path.display().to_string()); }
                ui.small("Configuración local: fuera de target en desarrollo; junto al ejecutable en distribución.");
                }
                OptionsTab::Viewer => {
                ui.heading("Visor 3D");
                if ui.checkbox(&mut self.settings.show_grid, "Mostrar rejilla XY")
                    .on_hover_text("Rejilla adaptativa en Z=0 del modelo, independiente del origen CNC.")
                    .changed()
                {
                    self.save();
                    ctx.request_repaint();
                }
                if ui.checkbox(&mut self.settings.dynamic_lod, "Nivel de detalle dinámico (LOD)")
                    .on_hover_text("Reduce temporalmente los triángulos durante la navegación; no afecta al CAM.")
                    .changed()
                {
                    self.save();
                    ctx.request_repaint();
                }
                }
                OptionsTab::Cam => {
                ui.heading("Calculo CAM");
                if ui.checkbox(&mut self.settings.show_cam_report, "Mostrar resultados al finalizar el cálculo CAM").changed() {
                    self.save();
                }
                ui.separator();
                ui.heading("Motor CAM");
                let mut geometry = self.settings.geometry;
                ui.add_enabled_ui(geometry_editable, |ui| {
                    ui.radio_value(&mut geometry.engine, GeometryEngine::Bvh, "Geometría continua (BVH)");
                    ui.radio_value(&mut geometry.engine, GeometryEngine::ZGrid, "Geometría discretizada (Z-grid)");
                    if geometry.engine == GeometryEngine::ZGrid {
                        ui.horizontal(|ui| {
                            ui.label("Resolución geométrica XY:");
                            ui.add(egui::DragValue::new(&mut geometry.resolution_mm)
                                .speed(0.001).range(0.001..=1000.0).fixed_decimals(3));
                            ui.label("mm");
                        });
                        ui.small("La resolución XY no equivale a una tolerancia Z.");
                    }
                });
                if !geometry_editable {
                    ui.small("Finaliza el cálculo o la importación antes de cambiar el motor.");
                }
                ui.small("Se aplica a todos los proyectos. Cambiar el motor o la resolución efectiva invalida las trayectorias calculadas.");
                if geometry != self.settings.geometry {
                    match geometry.validate() {
                        Ok(()) => { self.settings.geometry = geometry; self.save(); }
                        Err(error) => self.error = Some(error),
                    }
                }
                ui.separator();
                ui.heading("Memoria CAM");
                let mut memory = self.settings.memory;
                ui.add_enabled_ui(geometry_editable, |ui| {
                    ui.radio_value(&mut memory.mode, MemoryMode::Automatic, "Automática");
                    ui.radio_value(&mut memory.mode, MemoryMode::Manual, "Límite manual");
                    ui.radio_value(&mut memory.mode, MemoryMode::Unlimited, "Sin límite interno");
                    match memory.mode {
                        MemoryMode::Automatic => {
                            ui.small("75 % de la memoria disponible al comenzar cada cálculo.");
                            match memory.budget_bytes() {
                                Ok(bytes) => { ui.small(format!("Presupuesto actual estimado: {:.2} GiB", bytes as f64 / GIB)); }
                                Err(error) => { ui.colored_label(ui.visuals().warn_fg_color, error); }
                            }
                        }
                        MemoryMode::Manual => {
                            ui.horizontal(|ui| {
                                ui.label("Memoria máxima por cálculo:");
                                ui.add(egui::DragValue::new(&mut memory.manual_gib)
                                    .speed(0.25).range(0.25..=(isize::MAX as f64 / GIB - 0.25)).max_decimals(2));
                                ui.label("GiB");
                            });
                        }
                        MemoryMode::Unlimited => {
                            ui.small("Puede agotar la RAM y provocar paginación o cierre del proceso.");
                        }
                    }
                });
                if memory != self.settings.memory {
                    match memory.validate() {
                        Ok(()) => { self.settings.memory = memory; self.save(); }
                        Err(error) => self.error = Some(error),
                    }
                }
                }
                OptionsTab::Simulation => self.show_simulation(ui),
                OptionsTab::Nc => {
                ui.heading("Archivos NC");
                let mut custom = self.settings.nc_output_dir.is_some();
                ui.radio_value(&mut custom, false, "Carpeta de LaguCAM (portable)");
                ui.radio_value(&mut custom, true, "Carpeta personalizada");
                if custom && self.settings.nc_output_dir.is_none() {
                    if let Some(path) = rfd::FileDialog::new().pick_folder() {
                        self.settings.nc_output_dir = Some(path);
                        self.save();
                    }
                } else if !custom && self.settings.nc_output_dir.is_some() {
                    self.settings.nc_output_dir = None;
                    self.save();
                }
                if let Some(path) = &self.settings.nc_output_dir {
                    ui.small(crate::local_nc_files::absolute_label(path));
                    if ui.button("Elegir carpeta...").clicked() {
                        if let Some(path) = rfd::FileDialog::new().set_directory(path).pick_folder() {
                            self.settings.nc_output_dir = Some(path);
                            self.save();
                        }
                    }
                }
                crate::local_nc_files::publish_output(ctx, self.settings.nc_output_dir.clone());
                match crate::local_nc_files::output_root(ctx) {
                    Ok(path) => { ui.small(format!("Ubicacion: {}", crate::local_nc_files::directory_label(ctx, &path))).on_hover_text(crate::local_nc_files::absolute_label(&path)); }
                    Err(error) => { ui.colored_label(ui.visuals().error_fg_color, error); }
                }
                }
                }
                if let Some(error) = &self.error {
                    ui.separator();
                    ui.colored_label(ui.visuals().error_fg_color, error.as_str());
                }
                }); // contenido de la pestaña y errores
            });
        self.open = open;
    }
}

/// Color semantico de exito: legible sobre las superficies de cada tema.
pub(crate) fn success_color(visuals: &egui::Visuals) -> egui::Color32 {
    if visuals.dark_mode {
        egui::Color32::from_rgb(118, 218, 156)
    } else {
        egui::Color32::from_rgb(15, 102, 52)
    }
}

fn apply_theme(ctx: &egui::Context, theme: Theme) {
    let mut visuals = match theme {
        Theme::Dark => egui::Visuals::dark(),
        Theme::Light => egui::Visuals::light(),
    };
    let (panel, window, faint, extreme, inactive, hovered, active, accent) = match theme {
        Theme::Dark => (
            [30, 35, 43],
            [39, 45, 54],
            [47, 55, 66],
            [23, 28, 35],
            [53, 61, 72],
            [67, 80, 96],
            [46, 78, 115],
            [78, 149, 216],
        ),
        Theme::Light => (
            [231, 236, 242],
            [248, 250, 253],
            [218, 226, 236],
            [255, 255, 255],
            [222, 230, 239],
            [205, 219, 234],
            [193, 214, 238],
            [34, 103, 169],
        ),
    };
    visuals.panel_fill = egui::Color32::from_rgb(panel[0], panel[1], panel[2]);
    visuals.window_fill = egui::Color32::from_rgb(window[0], window[1], window[2]);
    visuals.faint_bg_color = egui::Color32::from_rgb(faint[0], faint[1], faint[2]);
    visuals.extreme_bg_color = egui::Color32::from_rgb(extreme[0], extreme[1], extreme[2]);
    visuals.widgets.inactive.bg_fill =
        egui::Color32::from_rgb(inactive[0], inactive[1], inactive[2]);
    visuals.widgets.hovered.bg_fill = egui::Color32::from_rgb(hovered[0], hovered[1], hovered[2]);
    visuals.widgets.active.bg_fill = egui::Color32::from_rgb(active[0], active[1], active[2]);
    // La seleccion y los colores semanticos son pares de fondo/primer plano,
    // independientes del acento de los enlaces.
    let (selection, selection_text, error, warning) = match theme {
        Theme::Dark => (
            [45, 80, 120],
            [235, 243, 250],
            [255, 180, 180],
            [255, 213, 110],
        ),
        Theme::Light => ([199, 220, 241], [22, 46, 74], [160, 24, 34], [122, 75, 0]),
    };
    visuals.selection.bg_fill = egui::Color32::from_rgb(selection[0], selection[1], selection[2]);
    visuals.selection.stroke.color =
        egui::Color32::from_rgb(selection_text[0], selection_text[1], selection_text[2]);
    visuals.error_fg_color = egui::Color32::from_rgb(error[0], error[1], error[2]);
    visuals.warn_fg_color = egui::Color32::from_rgb(warning[0], warning[1], warning[2]);
    visuals.hyperlink_color = egui::Color32::from_rgb(accent[0], accent[1], accent[2]);
    // En egui 0.37 cambiar solo los Visuals NO cambia el tema activo:
    // ThemePreference::System puede seleccionar el tema opuesto al guardado.
    let active_theme = match theme {
        Theme::Dark => egui::Theme::Dark,
        Theme::Light => egui::Theme::Light,
    };
    ctx.set_visuals_of(active_theme, visuals);
    ctx.set_theme(active_theme);
    ctx.request_repaint();
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn relief_mode_settings_legacy_and_roundtrip() {
        let mut settings: Settings = serde_json::from_str(r#"{"version":1}"#).unwrap();
        assert_eq!(settings.relief_mode, ReliefMode::Contrast);
        for (mode, code) in [
            (ReliefMode::Basic, 0),
            (ReliefMode::Contrast, 1),
            (ReliefMode::Enhanced, 2),
        ] {
            settings.relief_mode = mode;
            let restored: Settings = serde_json::from_slice(
                &serde_json::to_vec(&settings).unwrap(),
            ).unwrap();
            assert_eq!(restored.relief_mode, mode);
            assert_eq!(mode as i32, code);
            assert_eq!(restored.version, 1);
        }
    }

    #[test]
    fn trail_settings_legacy_and_roundtrip() {
        let mut settings: Settings = serde_json::from_str(r#"{"version":1}"#).unwrap();
        assert_eq!(settings.trail, TrailSettings::default());
        settings.trail = TrailSettings {
            enabled: false,
            distance_mm: 254.0,
            material_rgb: [10, 20, 30],
            rapid_rgb: [40, 50, 60],
            feed_rgb: [70, 80, 90],
        };
        let restored: Settings = serde_json::from_slice(
            &serde_json::to_vec(&settings).unwrap(),
        ).unwrap();
        assert_eq!(restored.trail, settings.trail);
        assert_eq!(restored.version, 1);
        let partial: TrailSettings = serde_json::from_str(r#"{"enabled":false}"#).unwrap();
        assert!(!partial.enabled);
        assert_eq!(partial.material_rgb, [255, 0, 255]);
        for invalid in [0.0, 2001.0, f64::NAN, f64::INFINITY] {
            settings.trail.distance_mm = invalid;
            settings.trail.normalize();
            assert_eq!(settings.trail.distance_mm, 100.0);
            assert_eq!(settings.trail.material_rgb, [10, 20, 30]);
        }
    }

    #[test]
    fn memory_modes_and_settings_roundtrip() {
        assert_eq!(automatic_budget(1000).unwrap(), 750);
        assert!(automatic_budget(0).is_err());
        let mut settings = Settings::default();
        assert_eq!(settings.memory.mode, MemoryMode::Automatic);
        settings.memory.mode = MemoryMode::Manual;
        settings.memory.manual_gib = 12.5;
        assert_eq!(
            settings.memory.budget_bytes().unwrap(),
            (12.5 * GIB) as usize
        );
        let restored: Settings =
            serde_json::from_slice(&serde_json::to_vec(&settings).unwrap()).unwrap();
        assert_eq!(restored.memory, settings.memory);
        settings.memory.mode = MemoryMode::Unlimited;
        assert_eq!(settings.memory.budget_bytes().unwrap(), isize::MAX as usize);
        settings.memory.manual_gib = f64::NAN;
        assert!(settings.memory.budget_bytes().is_err());
    }

    #[test]
    fn geometry_preferences_roundtrip_and_validate() {
        let mut settings = Settings::default();
        assert_eq!(settings.geometry.effective_step(), None);
        settings.geometry.engine = GeometryEngine::ZGrid;
        settings.geometry.resolution_mm = 0.05;
        let restored: Settings =
            serde_json::from_slice(&serde_json::to_vec(&settings).unwrap()).unwrap();
        assert_eq!(restored.geometry, settings.geometry);
        assert_eq!(restored.geometry.effective_step(), Some(0.05));
        settings.geometry.engine = GeometryEngine::Bvh;
        assert_eq!(settings.geometry.effective_step(), None);
        assert_eq!(settings.geometry.resolution_mm, 0.05);
        for step in [0.0, -0.1, f64::NAN, f64::INFINITY, 0.0001, 1001.0] {
            settings.geometry.resolution_mm = step;
            assert!(settings.geometry.validate().is_err());
        }
    }

    #[test]
    fn gizmo_snap_rule_relative_and_forced() {
        let relative = SnapRule::new(GizmoSnap::OneMm, false);
        let forced = SnapRule::new(GizmoSnap::OneMm, true);
        assert!((relative.apply(12.37, 0.9) - 13.37).abs() < 1e-12);
        assert!((relative.apply(-12.37, -0.9) + 13.37).abs() < 1e-12);
        assert_eq!(relative.apply(12.37, 0.0), 12.37);
        assert_eq!(forced.apply(12.37, 0.9), 13.0);
        assert_eq!(forced.apply(-12.37, -0.9), -13.0);
        assert_eq!(SnapRule::new(GizmoSnap::Free, true).apply(12.25, 0.125), 12.375);
        assert_eq!(relative.forced_step(), None);
        assert_eq!(forced.forced_step(), Some(1.0));
        for increment in [GizmoSnap::TenthMm, GizmoSnap::OneMm, GizmoSnap::TenMm] {
            let step = increment.step_mm().unwrap();
            assert!((SnapRule::new(increment, false).apply(12.37, step) - (12.37 + step)).abs() < 1e-12);
        }
        let mut settings: Settings = serde_json::from_str(r#"{"version":1,"gizmo_snap":"one_mm"}"#).unwrap();
        assert!(!settings.gizmo_force_multiple);
        settings.gizmo_force_multiple = true;
        let restored: Settings = serde_json::from_slice(&serde_json::to_vec(&settings).unwrap()).unwrap();
        assert!(restored.gizmo_force_multiple);
        assert_eq!(restored.gizmo_snap, GizmoSnap::OneMm);
    }

    #[test]
    fn gizmo_snap_defaults_and_roundtrips_all_modes() {
        let mut settings: Settings = serde_json::from_str(r#"{"version":1}"#).unwrap();
        assert_eq!(settings.gizmo_snap, GizmoSnap::OneMm);
        for (snap, step) in [
            (GizmoSnap::Free, None),
            (GizmoSnap::TenthMm, Some(0.1)),
            (GizmoSnap::OneMm, Some(1.0)),
            (GizmoSnap::TenMm, Some(10.0)),
        ] {
            settings.gizmo_snap = snap;
            let restored: Settings =
                serde_json::from_slice(&serde_json::to_vec(&settings).unwrap()).unwrap();
            assert_eq!(restored.gizmo_snap, snap);
            assert_eq!(restored.gizmo_snap.step_mm(), step);
        }
    }

    #[test]
    fn dynamic_lod_defaults_on_and_persists_off() {
        let mut settings: Settings =
            serde_json::from_str(r#"{"version":1,"theme":"dark"}"#).unwrap();
        assert!(settings.dynamic_lod);
        assert!(Settings::default().dynamic_lod);
        settings.dynamic_lod = false;
        let restored: Settings =
            serde_json::from_slice(&serde_json::to_vec(&settings).unwrap()).unwrap();
        assert!(!restored.dynamic_lod);
    }

    #[test]
    fn grid_defaults_visible_and_persists_hidden() {
        let mut settings: Settings = serde_json::from_str(r#"{"version":1}"#).unwrap();
        assert!(settings.show_grid);
        assert!(Settings::default().show_grid);
        settings.show_grid = false;
        let restored: Settings =
            serde_json::from_slice(&serde_json::to_vec(&settings).unwrap()).unwrap();
        assert!(!restored.show_grid);
    }

    #[test]
    fn planner_links_default_visible_and_persist_hidden() {
        let mut settings: Settings =
            serde_json::from_str(r#"{"version":1,"theme":"dark"}"#).unwrap();
        assert!(settings.show_planner_links);
        assert!(Settings::default().show_planner_links);
        settings.show_planner_links = false;
        let restored: Settings =
            serde_json::from_slice(&serde_json::to_vec(&settings).unwrap()).unwrap();
        assert!(!restored.show_planner_links);
    }

    #[test]
    fn cam_report_defaults_off_and_persists_on() {
        let mut settings: Settings =
            serde_json::from_str(r#"{"version":1,"theme":"dark"}"#).unwrap();
        assert!(!settings.show_cam_report);
        assert!(!Settings::default().show_cam_report);
        settings.show_cam_report = true;
        let restored: Settings =
            serde_json::from_slice(&serde_json::to_vec(&settings).unwrap()).unwrap();
        assert!(restored.show_cam_report);
    }

    #[test]
    fn default_theme_is_dark() {
        assert_eq!(Settings::default().theme, Theme::Dark);
    }

    #[test]
    fn settings_file_roundtrips_both_themes() {
        for theme in [Theme::Dark, Theme::Light] {
            let settings = Settings {
                version: 1,
                theme,
                work_units: crate::work_units::WorkUnits::Mm,
                geometry: GeometrySettings::default(),
                memory: MemorySettings::default(),
                dynamic_lod: true,
                gizmo_snap: GizmoSnap::default(),
                gizmo_force_multiple: false,
                show_grid: true,
                show_planner_links: true,
                show_cam_report: false,
                nc_output_dir: None,
                trail: TrailSettings::default(),
                relief_mode: ReliefMode::default(),
            };
            let json = serde_json::to_vec(&settings).unwrap();
            let restored: Settings = serde_json::from_slice(&json).unwrap();
            assert_eq!(restored.theme, theme);
            assert_eq!(restored.version, 1);
        }
    }

    #[test]
    fn legacy_settings_without_work_units_default_to_mm() {
        let settings: Settings = serde_json::from_str(r#"{"version":1,"theme":"dark"}"#).unwrap();
        assert_eq!(settings.work_units, crate::work_units::WorkUnits::Mm);
        assert_eq!(
            serde_json::to_value(Settings {
                work_units: crate::work_units::WorkUnits::Inch,
                ..settings
            })
            .unwrap()["work_units"]
                .as_str(),
            Some("inch")
        );
    }

    #[test]
    fn semantic_text_contrasts_on_configured_surfaces() {
        fn luminance(c: egui::Color32) -> f64 {
            fn linear(v: u8) -> f64 {
                let s = f64::from(v) / 255.0;
                if s <= 0.04045 {
                    s / 12.92
                } else {
                    ((s + 0.055) / 1.055).powf(2.4)
                }
            }
            0.2126 * linear(c.r()) + 0.7152 * linear(c.g()) + 0.0722 * linear(c.b())
        }
        fn contrast(a: egui::Color32, b: egui::Color32) -> f64 {
            let (a, b) = (luminance(a), luminance(b));
            (a.max(b) + 0.05) / (a.min(b) + 0.05)
        }
        let ctx = egui::Context::default();
        for (theme, active) in [
            (Theme::Light, egui::Theme::Light),
            (Theme::Dark, egui::Theme::Dark),
        ] {
            apply_theme(&ctx, theme);
            let style = ctx.style_of(active);
            let v = &style.visuals;
            for fg in [v.error_fg_color, v.warn_fg_color, success_color(v)] {
                for bg in [
                    v.panel_fill,
                    v.window_fill,
                    v.faint_bg_color,
                    v.extreme_bg_color,
                    v.widgets.inactive.bg_fill,
                    v.widgets.hovered.bg_fill,
                    v.widgets.active.bg_fill,
                    v.selection.bg_fill,
                ] {
                    assert!(
                        contrast(fg, bg) >= 4.5,
                        "Contraste insuficiente: {fg:?} / {bg:?}"
                    );
                }
            }
            assert!(contrast(v.selection.stroke.color, v.selection.bg_fill) >= 4.5);
        }
    }

    #[test]
    fn switching_theme_changes_real_egui_theme_and_palette() {
        let ctx = egui::Context::default();
        apply_theme(&ctx, Theme::Light);
        assert_eq!(ctx.theme(), egui::Theme::Light);
        assert_eq!(
            ctx.style_of(egui::Theme::Light).visuals.panel_fill,
            egui::Color32::from_rgb(231, 236, 242)
        );
        apply_theme(&ctx, Theme::Dark);
        assert_eq!(ctx.theme(), egui::Theme::Dark);
        assert_eq!(
            ctx.style_of(egui::Theme::Dark).visuals.panel_fill,
            egui::Color32::from_rgb(30, 35, 43)
        );
    }

    #[test]
    fn saved_preference_restores_real_theme() {
        let ctx = egui::Context::default();
        for theme in [Theme::Light, Theme::Dark] {
            let settings = Settings {
                version: 1,
                theme,
                work_units: crate::work_units::WorkUnits::Mm,
                geometry: GeometrySettings::default(),
                memory: MemorySettings::default(),
                dynamic_lod: true,
                gizmo_snap: GizmoSnap::default(),
                gizmo_force_multiple: false,
                show_grid: true,
                show_planner_links: true,
                show_cam_report: false,
                nc_output_dir: None,
                trail: TrailSettings::default(),
                relief_mode: ReliefMode::default(),
            };
            let json = serde_json::to_vec(&settings).unwrap();
            let restored: Settings = serde_json::from_slice(&json).unwrap();
            apply_theme(&ctx, restored.theme);
            let expected = match theme {
                Theme::Dark => egui::Theme::Dark,
                Theme::Light => egui::Theme::Light,
            };
            assert_eq!(ctx.theme(), expected);
        }
    }
}
