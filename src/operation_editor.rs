//! Controles compartidos del editor de operaciones CAM.
use eframe::egui;

// Columnas compartidas para el editor de operaciones (egui 0.37).
// La medida de la etiqueta no depende del texto de la fila.
pub(crate) fn operation_editor_label(ui: &mut egui::Ui, label: &str) {
    ui.allocate_ui_with_layout(
        egui::vec2(210.0, 24.0),
        egui::Layout::left_to_right(egui::Align::Center),
        |ui| {
            ui.label(label);
        },
    );
}

pub(crate) fn operation_editor_grid(
    ui: &mut egui::Ui,
    id: &'static str,
    rows: impl FnOnce(&mut egui::Ui),
) {
    egui::Grid::new(id)
        .num_columns(3)
        .spacing([10.0, 8.0])
        .show(ui, rows);
}
