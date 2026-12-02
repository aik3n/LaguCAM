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

fn font(size: f32) -> egui::FontId {
    egui::FontId::new(size, egui::FontFamily::Name(FAMILY.into()))
}

pub fn install(ctx: &egui::Context) {
    let mut fonts = egui::FontDefinitions::default();
    fonts.font_data.insert(FAMILY.into(), egui::FontData::from_static(include_bytes!("../assets/fonts/lucide.ttf")).into());
    fonts.families.insert(egui::FontFamily::Name(FAMILY.into()), vec![FAMILY.into()]);
    ctx.set_fonts(fonts);
}

pub fn paint(ui: &egui::Ui, center: egui::Pos2, glyph: &str, color: egui::Color32, size: f32) {
    ui.painter().text(center, egui::Align2::CENTER_CENTER, glyph, font(size), color);
}

pub fn button(ui: &mut egui::Ui, glyph: &str, enabled: bool, tip: &str) -> egui::Response {
    ui.add_enabled(enabled, egui::Button::new(egui::RichText::new(glyph).font(font(18.0)))
        .min_size(egui::vec2(28.0, 24.0)))
        .on_hover_text(tip)
}

pub fn visibility_button(ui: &mut egui::Ui, visible: bool) -> egui::Response {
    let color = if visible { egui::Color32::from_rgb(49, 183, 106) } else { egui::Color32::from_rgb(133, 139, 149) };
    ui.add(egui::Button::new(egui::RichText::new(if visible { EYE } else { EYE_OFF }).font(font(18.0)).color(color))
        .frame(false).min_size(egui::vec2(28.0, 24.0)).selected(visible))
        .on_hover_text(if visible { "Ocultar trayectoria 3D" } else { "Mostrar trayectoria 3D" })
}
