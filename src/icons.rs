//! Lucide Static 0.577.0 (ISC), fuente integrada en el ejecutable.
use eframe::egui;
const FAMILY: &str = "lagucam-lucide";
pub const FOLDER: &str = "\u{e0d7}";
pub const BOX: &str = "\u{e061}";
pub const STOCK: &str = "\u{e129}";
pub const ORIGIN: &str = "\u{e0ac}";
pub const LIST: &str = "\u{e106}";
pub const ROUTE: &str = "\u{e53e}";
pub const EYE: &str = "\u{e0ba}";
pub const EYE_OFF: &str = "\u{e0bb}";
pub const PLAY: &str = "\u{e13c}";
pub const PAUSE: &str = "\u{e12e}";
pub const START: &str = "\u{e15f}";
pub const END: &str = "\u{e160}";
pub const CLOSE: &str = "\u{e1b2}";
pub const INFO: &str = "\u{e0f9}";
pub const CHECK_CIRCLE: &str = "\u{e226}";
pub const CIRCLE: &str = "\u{e076}";
pub const ARROW_LEFT_RIGHT: &str = "\u{e24a}";
pub const MAGNET: &str = "\u{e2b5}";

pub(crate) fn font(size: f32) -> egui::FontId {
    egui::FontId::new(size, egui::FontFamily::Name(FAMILY.into()))
}

pub fn install(ctx: &egui::Context) {
    let mut fonts = egui::FontDefinitions::default();
    fonts.font_data.insert(
        FAMILY.into(),
        egui::FontData::from_static(include_bytes!("../assets/fonts/lucide.ttf")).into(),
    );
    fonts
        .families
        .insert(egui::FontFamily::Name(FAMILY.into()), vec![FAMILY.into()]);
    ctx.set_fonts(fonts);
}

pub fn paint(ui: &egui::Ui, center: egui::Pos2, glyph: &str, color: egui::Color32, size: f32) {
    ui.painter().text(
        center,
        egui::Align2::CENTER_CENTER,
        glyph,
        font(size),
        color,
    );
}

pub fn button(ui: &mut egui::Ui, glyph: &str, enabled: bool, tip: &str) -> egui::Response {
    ui.add_enabled(
        enabled,
        egui::Button::new(egui::RichText::new(glyph).font(font(18.0)))
            .min_size(egui::vec2(28.0, 24.0)),
    )
    .on_hover_text(tip)
}

/// Ayuda contextual: un icono en la fila y una modal independiente.
pub fn help_button(ui: &mut egui::Ui, key: &str, title: &str, tooltip: &str, content: &str) {
    let id = ui.make_persistent_id(key);
    let clicked = ui
        .add(
            egui::Button::new(egui::RichText::new(INFO).font(font(16.0)))
                .frame(false)
                .min_size(egui::vec2(24.0, 24.0)),
        )
        .on_hover_text(tooltip)
        .clicked();
    let open = clicked || ui.ctx().data(|d| d.get_temp::<bool>(id).unwrap_or(false));
    if !open {
        return;
    }
    let modal = egui::Modal::new(id.with("modal")).show(ui.ctx(), |ui| {
        ui.set_width(360.0);
        let mut close = false;
        ui.horizontal(|ui| {
            ui.heading(title);
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                close = button(ui, CLOSE, true, "Cerrar").clicked();
            });
        });
        ui.separator();
        ui.label(content);
        ui.add_space(8.0);
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            close |= ui.button("Cerrar").clicked();
        });
        close
    });
    let close = modal.inner || (!clicked && modal.should_close());
    ui.ctx().data_mut(|d| d.insert_temp(id, !close));
}

pub fn visibility_button(ui: &mut egui::Ui, visible: bool) -> egui::Response {
    let color = if visible {
        crate::options::success_color(ui.visuals())
    } else if ui.visuals().dark_mode {
        egui::Color32::from_rgb(160, 167, 177)
    } else {
        egui::Color32::from_rgb(79, 91, 105)
    };
    ui.add(
        egui::Button::new(
            egui::RichText::new(if visible { EYE } else { EYE_OFF })
                .font(font(18.0))
                .color(color),
        )
        .frame(false)
        .min_size(egui::vec2(28.0, 24.0))
        .selected(visible),
    )
    .on_hover_text(if visible {
        "Ocultar trayectoria 3D"
    } else {
        "Mostrar trayectoria 3D"
    })
}
