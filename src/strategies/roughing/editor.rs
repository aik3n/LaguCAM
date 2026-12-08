//! Editor de parametros de desbaste por niveles Z. No posee el borrador ni el trabajo CAM.
use crate::{
    operation_editor::{operation_editor_grid, operation_editor_label},
    strategies::roughing::params::{
        CutDirection, DirectEntryPolicy, ProgressiveEntry, RoughingAlgorithm, RoughingParameters,
    },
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
            operation_editor_label(ui, "Algoritmo:");
            egui::ComboBox::from_id_salt("roughing_algorithm")
                .selected_text(match p.algorithm {
                    RoughingAlgorithm::Legacy => "Pasadas paralelas (anterior)",
                    RoughingAlgorithm::Contours => "Contornos (experimental)",
                })
                .show_ui(ui, |ui| {
                    ui.selectable_value(
                        &mut p.algorithm,
                        RoughingAlgorithm::Legacy,
                        "Pasadas paralelas (anterior)",
                    );
                    ui.selectable_value(
                        &mut p.algorithm,
                        RoughingAlgorithm::Contours,
                        "Contornos (experimental)",
                    );
                });
            ui.label("");
            ui.end_row();
            operation_editor_label(ui, "Paso lateral:");
            units.drag_mm_sized(ui, &mut p.stepover, 0.5, Some((0.01, 1_000_000.0)), 112.0);
            ui.label(units.symbol());
            ui.end_row();

            operation_editor_label(
                ui,
                if p.algorithm == RoughingAlgorithm::Contours {
                    "Resolucion geometrica:"
                } else {
                    "Paso longitudinal:"
                },
            );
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

            if p.algorithm == RoughingAlgorithm::Legacy {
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
            }
        });
        if p.algorithm == RoughingAlgorithm::Contours {
            show_contour_fields(ui, p, units);
        }
        if let Err(error) = p.validate() {
            ui.colored_label(ui.visuals().warn_fg_color, error);
        }
    });
}

fn optional_mm(ui: &mut egui::Ui, units: WorkUnits, label: &str, value: &mut Option<f64>) {
    operation_editor_label(ui, label);
    let mut mm = value.unwrap_or(0.0);
    if units
        .drag_mm_sized(ui, &mut mm, 0.1, Some((0.0, 1_000_000.0)), 112.0)
        .changed()
    {
        *value = (mm > 0.0).then_some(mm);
    }
    ui.label(units.symbol());
    ui.end_row();
}

fn show_contour_fields(ui: &mut egui::Ui, p: &mut RoughingParameters, units: WorkUnits) {
    ui.small("Contornos experimental: simulacion orientativa habilitada; exportacion NC bloqueada hasta validacion.");
    ui.small("Sentido referido a husillo horario (M3), visto desde +Z. Los enlaces y residuos no garantizan concordancia.");
    ui.small("0 = sin configurar. Introduce los valores de entrada aplicables.");
    let c = &mut p.contours;
    operation_editor_grid(ui, "roughing_contours_entry", |ui| {
        operation_editor_label(ui, "Sentido de contornos:");
        egui::ComboBox::from_id_salt("roughing_contour_direction")
            .selected_text(match c.direction {
                CutDirection::Climb => "Concordancia (M3)",
                CutDirection::Conventional => "Oposicion (M3)",
            })
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut c.direction, CutDirection::Climb, "Concordancia (M3)");
                ui.selectable_value(
                    &mut c.direction,
                    CutDirection::Conventional,
                    "Oposicion (M3)",
                );
            });
        ui.label("");
        ui.end_row();
        operation_editor_label(ui, "Entrada directa:");
        egui::ComboBox::from_id_salt("roughing_direct_policy")
            .selected_text(match c.direct {
                DirectEntryPolicy::Yes => "Si",
                DirectEntryPolicy::No => "No",
                DirectEntryPolicy::OnlyIfNecessary => "Solo si es necesario",
            })
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut c.direct, DirectEntryPolicy::Yes, "Si");
                ui.selectable_value(&mut c.direct, DirectEntryPolicy::No, "No");
                ui.selectable_value(
                    &mut c.direct,
                    DirectEntryPolicy::OnlyIfNecessary,
                    "Solo si es necesario",
                );
            });
        ui.label("");
        ui.end_row();
        if c.direct != DirectEntryPolicy::No {
            operation_editor_label(ui, "Avance de penetracion:");
            let mut percent = c.direct_feed_percent.unwrap_or(0.0);
            if ui
                .add_sized(
                    [112.0, ui.spacing().interact_size.y],
                    egui::DragValue::new(&mut percent)
                        .speed(1.0)
                        .range(0.0..=100.0),
                )
                .changed()
            {
                c.direct_feed_percent = (percent > 0.0).then_some(percent);
            }
            ui.label("%");
            ui.end_row();
        }
        if c.direct != DirectEntryPolicy::Yes {
            operation_editor_label(ui, "Entrada progresiva:");
            ui.horizontal(|ui| {
                ui.radio_value(&mut c.progressive, ProgressiveEntry::Ramp, "Rampa");
                ui.radio_value(&mut c.progressive, ProgressiveEntry::Helix, "Helice");
            });
            ui.label("");
            ui.end_row();
            match c.progressive {
                ProgressiveEntry::Ramp => {
                    optional_mm(ui, units, "Recorrido XY:", &mut c.ramp_travel_mm);
                    optional_mm(ui, units, "Paso Z:", &mut c.ramp_pitch_mm);
                }
                ProgressiveEntry::Helix => {
                    optional_mm(ui, units, "Radio de helice:", &mut c.helix_radius_mm);
                    optional_mm(ui, units, "Paso Z por revolucion:", &mut c.helix_pitch_mm);
                }
            }
        }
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
            ui.colored_label(ui.visuals().warn_fg_color, error);
        }
    });
}
