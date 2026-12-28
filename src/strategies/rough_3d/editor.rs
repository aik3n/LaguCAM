//! Editor propio. No modifica proyecto ni ejecuta CAM.
use super::rough_3d_params::Rough3DParameters;
use crate::{operation_editor::{operation_editor_grid, operation_editor_label}, work_units::WorkUnits};
use eframe::egui;

pub(crate) fn show_strategy_fields(ui: &mut egui::Ui, p: &mut Rough3DParameters,
    units: WorkUnits, running: bool, step: Option<f64>) {
    ui.small("Experimental: fresa plana, bruto original completo y motor Z-grid. Solo simulación.");
    if step.is_none() {
        ui.colored_label(ui.visuals().warn_fg_color, "Selecciona una resolución Z-grid en la configuración CAM.");
    }
    ui.add_enabled_ui(!running, |ui| {
        operation_editor_grid(ui, "rough_3d_strategy_fields", |ui| {
            operation_editor_label(ui, "Paso axial:");
            units.drag_mm_sized(ui, &mut p.max_axial_mm, 0.1, None, 112.);
            ui.label(units.symbol()); ui.end_row();
            operation_editor_label(ui, "Paso lateral:");
            ui.add_sized([112.,24.], egui::DragValue::new(&mut p.max_step_percent).speed(1.).range(0.0..=100.0));
            ui.label("% del diámetro"); ui.end_row();
            operation_editor_label(ui, "Sobrematerial XYZ:");
            units.drag_mm_sized(ui, &mut p.allowance_mm, 0.1, None, 112.);
            ui.label(units.symbol()); ui.end_row();
            operation_editor_label(ui, "Ángulo de rampa:");
            ui.add_sized([112.,24.], egui::DragValue::new(&mut p.ramp_angle_deg).speed(0.1).range(0.0..=89.9));
            ui.label("°"); ui.end_row();
            operation_editor_label(ui, "Avance de entrada:");
            ui.add_sized([112.,24.], egui::DragValue::new(&mut p.entry_percent).speed(1.).range(0.0..=100.0));
            ui.label("% de F"); ui.end_row();
        });
    });
}
