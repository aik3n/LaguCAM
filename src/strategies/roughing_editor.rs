//! Editor de parametros de desbaste por niveles Z. No posee el borrador ni el trabajo CAM.
use crate::{
    operation_editor::{operation_editor_grid, operation_editor_label},
    strategies::roughing_params::RoughingParameters,
    work_units::WorkUnits,
};
use cam_libre_visor::toolpath::RasterPattern;
use eframe::egui;

pub(crate) fn show_strategy_fields(
    ui: &mut egui::Ui,
    p: &mut RoughingParameters,
    units: WorkUnits,
    running: bool,
    geometry_step_mm: Option<f64>,
) {
    ui.separator();
    ui.add_enabled_ui(!running, |ui| {
        ui.small(match geometry_step_mm {
            Some(_) => "Motor CAM: Z-grid (Opciones generales)",
            None => "Motor CAM: BVH (Opciones generales)",
        });
        operation_editor_grid(ui, "roughing_strategy_fields", |ui| {
            operation_editor_label(ui, "Paso lateral:");
            units.drag_mm_sized(ui, &mut p.stepover, 0.5, Some((0.01, 1_000_000.0)), 112.0);
            ui.label(units.symbol());
            ui.end_row();

            operation_editor_label(ui, "Paso longitudinal:");
            units.drag_mm_sized(
                ui,
                &mut p.longitudinal,
                0.1,
                Some((0.01, 1_000_000.0)),
                112.0,
            );
            ui.label(units.symbol());
            ui.end_row();

            operation_editor_label(ui, "Profundidad por capa:");
            units.drag_mm_sized(ui, &mut p.stepdown, 0.1, Some((0.01, 1_000_000.0)), 112.0);
            ui.label(units.symbol());
            ui.end_row();

            operation_editor_label(ui, "Sobrematerial:");
            units.drag_mm_sized(
                ui,
                &mut p.allowance_mm,
                0.1,
                Some((0.0, 1_000_000.0)),
                112.0,
            );
            ui.label(units.symbol());
            ui.end_row();

            operation_editor_label(ui, "Direccion:");
            ui.horizontal(|ui| {
                ui.radio_value(&mut p.along_x, true, "Eje X");
                ui.radio_value(&mut p.along_x, false, "Eje Y");
            });
            ui.label("");
            ui.end_row();

            operation_editor_label(ui, "Recorrido de pasadas:");
            egui::ComboBox::from_id_salt("roughing_pass_pattern")
                .width(240.0)
                .selected_text(p.pass_pattern.label())
                .show_ui(ui, |ui| {
                    ui.selectable_value(
                        &mut p.pass_pattern,
                        RasterPattern::Unidirectional,
                        RasterPattern::Unidirectional.label(),
                    );
                    ui.selectable_value(
                        &mut p.pass_pattern,
                        RasterPattern::Zigzag,
                        RasterPattern::Zigzag.label(),
                    );
                });
            ui.label("");
            ui.end_row();
        });
        if let Err(error) = p.validate() {
            ui.colored_label(egui::Color32::YELLOW, error);
        }
    });
}

pub(crate) fn show_area_fields(
    ui: &mut egui::Ui,
    p: &mut RoughingParameters,
    units: WorkUnits,
    running: bool,
) {
    ui.small("Area XY: bruto completo.");
    ui.add_enabled_ui(!running, |ui| {
        operation_editor_grid(ui, "roughing_area", |ui| {
            operation_editor_label(ui, "Profundidad total:");
            units.drag_mm_sized(ui, &mut p.depth_mm, 0.1, Some((0.01, 1_000_000.0)), 112.0);
            ui.label(units.symbol());
            ui.end_row();
        });
        ui.small("Medida desde la cara superior del bruto.");
    });
}

pub(crate) fn show_motion_fields(
    ui: &mut egui::Ui,
    p: &mut RoughingParameters,
    units: WorkUnits,
    running: bool,
    clearance_mm: f64,
) {
    ui.add_enabled_ui(!running, |ui| {
        operation_editor_grid(ui, "roughing_motion", |ui| {
            operation_editor_label(ui, "Altura de aproximacion:");
            units.drag_mm_sized(
                ui,
                &mut p.approach_mm,
                0.1,
                Some((0.01, 1_000_000.0)),
                112.0,
            );
            ui.label(units.symbol());
            ui.end_row();

            operation_editor_label(ui, "Holgura lateral:");
            units.drag_mm_sized(
                ui,
                &mut p.lateral_gap_mm,
                0.1,
                Some((0.01, 1_000_000.0)),
                112.0,
            );
            ui.label(units.symbol());
            ui.end_row();
        });
        ui.small(format!(
            "Despeje global: {} (configurado en el proyecto).",
            units.length(clearance_mm, 3)
        ));
        if let Err(error) = p.validate_with_clearance(clearance_mm) {
            ui.colored_label(egui::Color32::YELLOW, error);
        }
    });
}
