//! Ventana de gestion CNC. Fase UI: no realiza ninguna operacion de red.
use eframe::egui;
use serde::{Deserialize, Serialize};
use std::{
    path::PathBuf,
    time::{Duration, Instant},
};

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
struct Geometry {
    pos: Option<[f32; 2]>,
    size: [f32; 2],
    split: f32,
}
impl Default for Geometry {
    fn default() -> Self {
        Self {
            pos: None,
            size: [650.0, 420.0],
            split: 0.45,
        }
    }
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
struct Preferences {
    vertical: bool,
    horizontal: Geometry,
    stacked: Geometry,
}
impl Default for Preferences {
    fn default() -> Self {
        Self {
            vertical: false,
            horizontal: Geometry::default(),
            stacked: Geometry {
                size: [380.0, 590.0],
                ..Geometry::default()
            },
        }
    }
}
impl Preferences {
    fn geometry(&self, vertical: bool) -> Geometry {
        if vertical {
            self.stacked
        } else {
            self.horizontal
        }
    }
    fn geometry_mut(&mut self, vertical: bool) -> &mut Geometry {
        if vertical {
            &mut self.stacked
        } else {
            &mut self.horizontal
        }
    }
}
fn settings_path() -> Result<PathBuf, String> {
    let p = crate::portable::config_file("settings.json")?;
    Ok(p.with_file_name("cnc_files_ui.json"))
}
fn sanitize(g: &mut Geometry, fallback: Geometry) {
    if !g
        .size
        .iter()
        .all(|v| v.is_finite() && *v >= 200.0 && *v <= 10000.0)
    {
        g.size = fallback.size;
    }
    if g.pos.is_some_and(|p| !p.iter().all(|v| v.is_finite())) {
        g.pos = None;
    }
    if !g.split.is_finite() {
        g.split = fallback.split;
    } else {
        g.split = g.split.clamp(0.25, 0.75);
    }
}
#[derive(Clone)]
struct State {
    open: bool,
    files: Vec<PathBuf>,
    prefs: Preferences,
    saved: Preferences,
    last_change: Option<Instant>,
    error: Option<String>,
    generation: u64,
}
impl State {
    fn load() -> Self {
        let mut error = None;
        let mut prefs = Preferences::default();
        match settings_path().and_then(|p| match std::fs::read(p) {
            Ok(bytes) => serde_json::from_slice::<Preferences>(&bytes)
                .map(Some)
                .map_err(|e| e.to_string()),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(None),
            Err(e) => Err(e.to_string()),
        }) {
            Ok(Some(p)) => prefs = p,
            Ok(None) => {}
            Err(e) => error = Some(format!("Preferencias CNC: {e}")),
        }
        let defaults = Preferences::default();
        sanitize(&mut prefs.horizontal, defaults.horizontal);
        sanitize(&mut prefs.stacked, defaults.stacked);
        Self {
            open: false,
            files: Vec::new(),
            saved: prefs.clone(),
            prefs,
            last_change: None,
            error,
            generation: 0,
        }
    }
}
fn id() -> egui::Id {
    egui::Id::unique("cnc_files_ui_state_v1")
}
fn get(ctx: &egui::Context) -> State {
    ctx.data(|d| d.get_temp::<State>(id()))
        .unwrap_or_else(State::load)
}
fn put(ctx: &egui::Context, s: State) {
    ctx.data_mut(|d| d.insert_temp(id(), s));
}
pub fn open_from_menu(ctx: &egui::Context) {
    let mut s = get(ctx);
    if !s.open {
        s.files.clear();
        s.generation = s.generation.wrapping_add(1);
    }
    s.open = true;
    put(ctx, s);
    ctx.request_repaint();
}
pub fn open_with_files(ctx: &egui::Context, files: Vec<PathBuf>) {
    let mut s = get(ctx);
    if !s.open {
        s.generation = s.generation.wrapping_add(1);
    }
    s.open = true;
    s.files = files;
    s.files.sort();
    s.files.dedup();
    put(ctx, s);
    ctx.request_repaint();
}
fn source(ui: &mut egui::Ui, s: &mut State) {
    ui.horizontal(|ui| {
        ui.strong("Origen");
        if ui
            .small_button("+")
            .on_hover_text("Añadir archivos NC")
            .clicked()
        {
            let mut dialog = rfd::FileDialog::new()
                .add_filter("Programa CNC", &["nc", "gcode", "tap", "ngc", "cnc"]);
            if let Some(p) = s.files.first().and_then(|p| p.parent()) {
                dialog = dialog.set_directory(p);
            }
            if let Some(paths) = dialog.pick_files() {
                s.files.extend(paths);
                s.files.sort();
                s.files.dedup();
            }
        }
        if ui
            .add_enabled(!s.files.is_empty(), egui::Button::new("×"))
            .on_hover_text("Limpiar origen (no elimina archivos)")
            .clicked()
        {
            s.files.clear();
        }
    });
    ui.separator();
    if s.files.is_empty() {
        ui.weak("Ningún archivo seleccionado");
        return;
    }
    let mut remove = None;
    {
        for (i, p) in s.files.iter().enumerate() {
            ui.horizontal(|ui| {
                if ui
                    .small_button("×")
                    .on_hover_text("Retirar de la lista")
                    .clicked()
                {
                    remove = Some(i);
                }
                ui.label(p.file_name().unwrap_or_default().to_string_lossy())
                    .on_hover_text(crate::local_nc_files::absolute_label(p));
            });
        }
    }
    if let Some(i) = remove {
        s.files.remove(i);
    }
    ui.small(format!("{} archivos", s.files.len()));
}
fn destination(ui: &mut egui::Ui) {
    ui.strong("Destino");
    ui.separator();
    ui.label("FluidNC — Desconectado");
    ui.weak("La conexión WebDAV se incorporará en la siguiente fase.");
    ui.add_enabled(false, egui::Button::new("Nueva carpeta"));
    ui.add_enabled(false, egui::Button::new("Renombrar"));
    ui.add_enabled(false, egui::Button::new("Eliminar"));
}
// El rectangulo de cada zona pertenece a la ventana, no al contenido.
fn region(ui: &mut egui::Ui, rect: egui::Rect, key: &str, f: impl FnOnce(&mut egui::Ui)) {
    let mut child = ui.new_child(
        egui::UiBuilder::new()
            .id_salt(key)
            .max_rect(rect)
            .layout(egui::Layout::top_down(egui::Align::Min)),
    );
    child.set_clip_rect(ui.clip_rect().intersect(rect));
    egui::ScrollArea::both()
        .id_salt(key)
        .max_width(rect.width())
        .max_height(rect.height())
        .auto_shrink([false, false])
        .show(&mut child, f);
}
fn save(s: &mut State) {
    let result = (|| -> Result<(), String> {
        let bytes = serde_json::to_vec_pretty(&s.prefs).map_err(|e| e.to_string())?;
        crate::portable::atomic_write(&settings_path()?, &bytes)
    })();
    match result {
        Ok(()) => {
            s.saved = s.prefs.clone();
            s.error = None;
        }
        Err(e) => s.error = Some(format!("No se pudieron guardar preferencias CNC: {e}")),
    }
    s.last_change = None;
}
pub fn show(ctx: &egui::Context) {
    let Some(mut s) = ctx.data(|d| d.get_temp::<State>(id())) else {
        return;
    };
    if !s.open {
        return;
    }
    let old = s.prefs.clone();
    let vertical = s.prefs.vertical;
    let g = s.prefs.geometry(vertical);
    let screen = ctx.content_rect();
    let max_w = (screen.width() - 30.0).max(240.0);
    let max_h = (screen.height() - 70.0).max(220.0);
    let width = g.size[0].clamp(240.0, max_w);
    let height = g.size[1].clamp(220.0, max_h);
    let size = egui::vec2(width, height);
    // fixed_size impide que el contenido modifique las dimensiones. El tirador
    // inferior cambia exclusivamente el tamaño solicitado por el usuario.
    let mut window = egui::Window::new("Gestor de archivos CNC")
        .id(egui::Id::unique((
            "cnc_files_window_fixed",
            vertical,
            s.generation,
        )))
        .fixed_size(size)
        .resizable(false)
        .collapsible(false);
    if let Some(p) = g.pos {
        let x = p[0].clamp(
            screen.left(),
            (screen.right() - width - 20.0).max(screen.left()),
        );
        let y = p[1].clamp(
            screen.top(),
            (screen.bottom() - height - 45.0).max(screen.top()),
        );
        window = window.default_pos(egui::pos2(x, y));
    }
    let mut open = s.open;
    let response = window.open(&mut open).show(ctx, |ui| {
        let (outer, _) = ui.allocate_exact_size(size, egui::Sense::hover());
        let header_h = 30.0;
        let footer_h = 54.0;
        let gap = 8.0;
        let header =
            egui::Rect::from_min_max(outer.min, egui::pos2(outer.right(), outer.top() + header_h));
        let mut head = ui.new_child(
            egui::UiBuilder::new()
                .id_salt("cnc_header")
                .max_rect(header)
                .layout(egui::Layout::left_to_right(egui::Align::Center)),
        );
        head.set_clip_rect(ui.clip_rect().intersect(header));
        head.label("Distribución:");
        head.selectable_value(&mut s.prefs.vertical, false, "↔")
            .on_hover_text("Origen y destino lado a lado");
        head.selectable_value(&mut s.prefs.vertical, true, "↕")
            .on_hover_text("Origen arriba, destino abajo");
        let body = egui::Rect::from_min_max(
            egui::pos2(outer.left(), header.bottom() + 4.0),
            egui::pos2(outer.right(), outer.bottom() - footer_h),
        );
        let mut split = g.split;
        let (a, b, divider) = if vertical {
            let total = (body.height() - gap).max(1.0);
            let y = body.top() + total * g.split;
            (
                egui::Rect::from_min_max(body.min, egui::pos2(body.right(), y)),
                egui::Rect::from_min_max(egui::pos2(body.left(), y + gap), body.max),
                egui::Rect::from_min_max(
                    egui::pos2(body.left(), y),
                    egui::pos2(body.right(), y + gap),
                ),
            )
        } else {
            let total = (body.width() - gap).max(1.0);
            let x = body.left() + total * g.split;
            (
                egui::Rect::from_min_max(body.min, egui::pos2(x, body.bottom())),
                egui::Rect::from_min_max(egui::pos2(x + gap, body.top()), body.max),
                egui::Rect::from_min_max(
                    egui::pos2(x, body.top()),
                    egui::pos2(x + gap, body.bottom()),
                ),
            )
        };
        region(ui, a, "cnc_source", |ui| source(ui, &mut s));
        region(ui, b, "cnc_destination", destination);
        let r = ui.interact(
            divider,
            ui.scope_id().with("cnc_split"),
            egui::Sense::drag(),
        );
        let stroke = ui.visuals().widgets.inactive.fg_stroke;
        if vertical {
            ui.painter()
                .hline(divider.x_range(), divider.center().y, stroke);
            if r.dragged() {
                split += ctx.input(|i| i.pointer.delta().y) / (body.height() - gap).max(1.0);
            }
            r.on_hover_cursor(egui::CursorIcon::ResizeVertical);
        } else {
            ui.painter()
                .vline(divider.center().x, divider.y_range(), stroke);
            if r.dragged() {
                split += ctx.input(|i| i.pointer.delta().x) / (body.width() - gap).max(1.0);
            }
            r.on_hover_cursor(egui::CursorIcon::ResizeHorizontal);
        }
        s.prefs.geometry_mut(vertical).split = split.clamp(0.25, 0.75);
        let footer = egui::Rect::from_min_max(
            egui::pos2(outer.left(), body.bottom() + 4.0),
            egui::pos2(outer.right() - 24.0, outer.bottom()),
        );
        let mut foot = ui.new_child(
            egui::UiBuilder::new()
                .id_salt("cnc_footer")
                .max_rect(footer)
                .layout(egui::Layout::top_down(egui::Align::Min)),
        );
        foot.set_clip_rect(ui.clip_rect().intersect(footer));
        foot.add_enabled(
            false,
            egui::Button::new(format!("Enviar ({})", s.files.len())),
        )
        .on_disabled_hover_text("Transferencia no implementada en esta fase");
        if let Some(e) = &s.error {
            foot.colored_label(foot.visuals().error_fg_color, "Error de preferencias")
                .on_hover_text(e);
        }
        // Tirador manual: no se mide el contenido para guardar las dimensiones.
        let grip = egui::Rect::from_min_max(outer.max - egui::vec2(20.0, 20.0), outer.max);
        let resize = ui.interact(grip, ui.scope_id().with("cnc_resize"), egui::Sense::drag());
        let ink = ui.visuals().widgets.inactive.fg_stroke;
        for d in [5.0, 10.0, 15.0] {
            ui.painter().line_segment(
                [
                    outer.max - egui::vec2(d, 2.0),
                    outer.max - egui::vec2(2.0, d),
                ],
                ink,
            );
        }
        if resize.dragged() {
            let delta = ctx.input(|i| i.pointer.delta());
            s.prefs.geometry_mut(vertical).size = [
                (width + delta.x).clamp(240.0, max_w),
                (height + delta.y).clamp(220.0, max_h),
            ];
            ctx.request_repaint();
        }
        resize
            .on_hover_cursor(egui::CursorIcon::ResizeNwSe)
            .on_hover_text("Redimensionar ventana CNC");
    });
    if let Some(r) = response {
        let rect = r.response.rect;
        s.prefs.geometry_mut(vertical).pos = Some([rect.min.x, rect.min.y]);
    }
    s.open = open;
    if old != s.prefs {
        s.last_change = Some(Instant::now());
    }
    if s.prefs != s.saved
        && (!open
            || s.last_change
                .is_some_and(|t| t.elapsed() >= Duration::from_millis(450)))
    {
        save(&mut s);
    }
    if s.last_change.is_some() {
        ctx.request_repaint_after(Duration::from_millis(500));
    }
    put(ctx, s);
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn preferences_roundtrip() {
        let mut p = Preferences::default();
        p.vertical = true;
        p.stacked.split = 0.6;
        p.stacked.pos = Some([30.0, 40.0]);
        let restored: Preferences =
            serde_json::from_slice(&serde_json::to_vec(&p).unwrap()).unwrap();
        assert_eq!(p, restored);
    }
    #[test]
    fn invalid_geometry_is_normalized() {
        let mut g = Geometry {
            pos: Some([f32::NAN, 0.0]),
            size: [0.0, 0.0],
            split: 2.0,
        };
        sanitize(&mut g, Geometry::default());
        assert_eq!(g.pos, None);
        assert_eq!(g.size, Geometry::default().size);
        assert_eq!(g.split, 0.75);
    }
}
