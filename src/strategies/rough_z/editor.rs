//! Editor propio del desbaste Z. No ejecuta geometria ni modifica el proyecto.
use super::rough_z_params::{
    MaterialSource, RoughZDirection, RoughZEntry, RoughZParameters, RoughZSense,
};
use crate::{
    operation_editor::{operation_editor_grid, operation_editor_label},
    work_units::WorkUnits,
};
use cam_libre_visor::cam_contract::CuttingConditions;
use eframe::egui;

fn help(ui: &mut egui::Ui, key: &str, title: &str, text: &str) {
    crate::icons::help_button(ui, key, title, "Más información", text);
}

fn length_field(
    ui: &mut egui::Ui,
    units: WorkUnits,
    label: &str,
    value: &mut f64,
    info: (&str, &str),
) {
    operation_editor_label(ui, label);
    // La validacion del parametro decide el rango; no recortar cotas al abrir.
    units.drag_mm_sized(ui, value, 0.1, None, 112.0);
    ui.horizontal(|ui| {
        ui.label(units.symbol());
        help(ui, info.0, label, info.1);
    });
    ui.end_row();
}

fn percent_field(ui: &mut egui::Ui, label: &str, value: &mut f64, max: f64, info: (&str, &str)) {
    operation_editor_label(ui, label);
    ui.add_sized(
        [112.0, 24.0],
        egui::DragValue::new(value).speed(1.0).range(0.0..=max),
    );
    ui.horizontal(|ui| {
        ui.label("%");
        help(ui, info.0, label, info.1);
    });
    ui.end_row();
}

fn feed_field(
    ui: &mut egui::Ui,
    units: WorkUnits,
    label: &str,
    value: &mut f64,
    info: (&str, &str),
) {
    operation_editor_label(ui, label);
    units.drag_mm_sized(ui, value, 10.0, Some((0.0, 1_000_000.0)), 112.0);
    ui.horizontal(|ui| {
        ui.label(format!("{}/min", units.symbol()));
        help(ui, info.0, label, info.1);
    });
    ui.end_row();
}

pub(crate) fn show_strategy_fields(
    ui: &mut egui::Ui,
    p: &mut RoughZParameters,
    conditions: CuttingConditions,
    units: WorkUnits,
    running: bool,
    clearance_mm: f64,
) {
    ui.separator();
    ui.add_enabled_ui(!running, |ui| {
        operation_editor_grid(ui, "rough_z_strategy_fields", |ui| {
            operation_editor_label(ui, "Material de entrada:");
            egui::ComboBox::from_id_salt("rough_z_material").width(240.0)
                .selected_text(match p.material {
                    MaterialSource::OriginalStock => "Bruto original",
                    MaterialSource::PreviousActiveOperations => "Operaciones anteriores",
                }).show_ui(ui, |ui| {
                    ui.selectable_value(&mut p.material, MaterialSource::OriginalStock, "Bruto original");
                    ui.selectable_value(&mut p.material, MaterialSource::PreviousActiveOperations, "Operaciones anteriores");
                });
            help(ui, "rough_z_material_help", "Material de entrada", "Bruto original: caja completa del proyecto. Operaciones anteriores: material CAM estimado a partir de las trayectorias vigentes de todas las operaciones activas anteriores, en orden. Si falta un resultado, no se sustituye por bruto original. Independiente de la resolución de simulación.");
            ui.end_row();
            operation_editor_label(ui, "Dirección principal:");
            ui.horizontal(|ui| {
                ui.radio_value(&mut p.direction, RoughZDirection::X, "Eje X");
                ui.radio_value(&mut p.direction, RoughZDirection::Y, "Eje Y");
            });
            help(ui, "rough_z_direction_help", "Dirección", "Ejes del modelo transformado, no del cero de trabajo. Con contornos activados en Z-grid, es el eje preferido. Cada región del material pendiente elige X o Y. Las alternativas se comparan por cobertura y tiempo de los movimientos XYZ, incluidas las entradas. Sin contornos se usa el eje elegido.");
            ui.end_row();
            operation_editor_label(ui, "Recorrido de pasadas:");
            egui::ComboBox::from_id_salt("rough_z_sense").width(240.0)
                .selected_text(match p.sense {
                    RoughZSense::Unidirectional => "Unidireccional",
                    RoughZSense::Bidirectional => "Bidireccional",
                }).show_ui(ui, |ui| {
                    ui.selectable_value(&mut p.sense, RoughZSense::Unidirectional, "Unidireccional");
                    ui.selectable_value(&mut p.sense, RoughZSense::Bidirectional, "Bidireccional");
                });
            ui.label("");
            ui.end_row();
            operation_editor_label(ui, "Paso lateral:");
            ui.add_sized([112.0, 24.0], egui::DragValue::new(&mut p.max_step_percent).speed(1.0).range(0.0..=100.0));
            ui.label("%");
            ui.end_row();
            operation_editor_label(ui, "Paso axial:");
            units.drag_mm_sized(ui, &mut p.max_axial_mm, 0.1, None, 112.0);
            ui.label(units.symbol());
            ui.end_row();
            length_field(ui, units, "Sobrematerial XYZ:", &mut p.allowance_mm,
                ("rough_z_allowance_help", "Material protegido para operaciones posteriores, aplicado radial y axialmente con el mismo valor."));
            operation_editor_label(ui, "Permitir contornos:");
            ui.checkbox(&mut p.contour, "Activar");
            help(ui, "rough_z_contour_help", "Permitir contornos", "Con Z-grid, el desbaste elige paralelas, contornos o ambos en cada región según el material y el recorrido estimado. Los contornos pueden retirar la reserva lateral. Si se desactivan, la reserva se conserva.");
            ui.end_row();
            length_field(ui, units, "Reserva lateral:", &mut p.radial_reserve_mm,
                ("rough_z_reserve_help", "Banda adicional que conservan las pasadas principales. Solo el contorneado complementario puede retirarla, sin eliminar el sobrematerial XYZ."));
        });
    });
    ui.separator();
    ui.label("Entradas y traslados");
    show_motion_fields(ui, p, units, running, clearance_mm);
    ui.separator();
    ui.label("Avances específicos");
    show_cutting_fields(ui, p, conditions, units, running);
}

fn show_cutting_fields(
    ui: &mut egui::Ui,
    p: &mut RoughZParameters,
    conditions: CuttingConditions,
    units: WorkUnits,
    running: bool,
) {
    ui.add_enabled_ui(!running, |ui| {
        operation_editor_grid(ui, "rough_z_cutting_fields", |ui| {
            percent_field(ui, "Avance reducido:", &mut p.reduced_feed_percent, 100.0,
                ("rough_z_reduced_help", "Porcentaje del avance nominal F aplicado por el planificador según la carga nominal. Cambiar F o este porcentaje obliga a recalcular."));
            if let Some(f) = conditions.feed_mm_min {
                operation_editor_label(ui, "Avance reducido efectivo:");
                ui.label(units.feed(f * (p.reduced_feed_percent / 100.0), 3));
                ui.label("");
                ui.end_row();
            }
            feed_field(ui, units, "Avance de entrada:", &mut p.entry_feed_mm_min,
                ("rough_z_entry_feed_help", "Avance de los movimientos de entrada. No verifica que la fresa pueda penetrar el material."));
            feed_field(ui, units, "Avance en vacío:", &mut p.void_feed_mm_min,
                ("rough_z_void_feed_help", "Avance de los traslados sin corte nominal. Son movimientos controlados, no G0."));
        });
    });
}

fn entry_index(entry: RoughZEntry) -> usize {
    match entry {
        RoughZEntry::None => 0,
        RoughZEntry::Vertical => 1,
        RoughZEntry::Ramp { .. } => 2,
        RoughZEntry::Helix { .. } => 3,
    }
}

fn select_entry(entry: &mut RoughZEntry, selected: usize) {
    if selected == entry_index(*entry) {
        return;
    }
    // Valores iniciales del laboratorio HTML, no recomendaciones de corte.
    *entry = match selected {
        1 => RoughZEntry::Vertical,
        2 => RoughZEntry::Ramp {
            length_mm: 8.0,
            max_drop_per_pass_mm: 0.5,
        },
        3 => RoughZEntry::Helix {
            radius_mm: 2.0,
            max_drop_per_turn_mm: 0.5,
        },
        _ => RoughZEntry::None,
    };
}

fn show_motion_fields(
    ui: &mut egui::Ui,
    p: &mut RoughZParameters,
    units: WorkUnits,
    running: bool,
    clearance_mm: f64,
) {
    ui.add_enabled_ui(!running, |ui| {
        operation_editor_grid(ui, "rough_z_motion_fields", |ui| {
            operation_editor_label(ui, "Entrada lateral preferente:");
            ui.checkbox(&mut p.prefer_lateral, "Activar");
            help(ui, "rough_z_lateral_help", "Entrada lateral", "Intenta acceder lateralmente cuando el planificador acredita el recorrido. Si no puede, usa únicamente la alternativa elegida.");
            ui.end_row();
            operation_editor_label(ui, "Alternativa de entrada:");
            let labels = ["Ninguna", "Vertical", "Rampa", "Helicoidal"];
            let mut selected = entry_index(p.entry);
            egui::ComboBox::from_id_salt("rough_z_entry").width(240.0).selected_text(labels[selected])
                .show_ui(ui, |ui| {
                    for (i, label) in labels.into_iter().enumerate() {
                        ui.selectable_value(&mut selected, i, label);
                    }
                });
            select_entry(&mut p.entry, selected);
            help(ui, "rough_z_entry_help", "Alternativa de entrada", "Selecciona la forma de entrada alternativa. Ninguna impide penetrar si no hay acceso lateral válido. La entrada vertical requiere una fresa apta para penetración. Rampa y hélice se discretizan y verifican geométricamente; no certifican el mecanizado real.");
            ui.end_row();
            match &mut p.entry {
                RoughZEntry::Ramp { length_mm, max_drop_per_pass_mm } => {
                    length_field(ui, units, "Longitud de rampa:", length_mm,
                        ("rough_z_ramp_help", "Longitud horizontal de la rampa."));
                    length_field(ui, units, "Descenso por pasada:", max_drop_per_pass_mm,
                        ("rough_z_ramp_drop_help", "Descenso vertical máximo de cada recorrido de rampa."));
                }
                RoughZEntry::Helix { radius_mm, max_drop_per_turn_mm } => {
                    length_field(ui, units, "Radio de hélice:", radius_mm,
                        ("rough_z_helix_help", "Radio de la trayectoria del centro de la herramienta, no diámetro de la cavidad."));
                    length_field(ui, units, "Descenso por vuelta:", max_drop_per_turn_mm,
                        ("rough_z_helix_drop_help", "Descenso vertical máximo por vuelta de hélice."));
                }
                RoughZEntry::None | RoughZEntry::Vertical => {}
            }
            percent_field(ui, "Elevación en vacío:", &mut p.void_height_percent, 200.0,
                ("rough_z_void_height_help", "Porcentaje del paso Z efectivo del nivel. Los traslados locales requieren verificación geométrica; si no es posible, el planificador utiliza el despeje global o rechaza el recorrido."));
            operation_editor_label(ui, "Despeje global:");
            ui.label(units.length(clearance_mm, 3));
            help(ui, "rough_z_clearance_help", "Despeje global", "Altura sobre el mayor Z del STL y del bruto. Se configura en el nodo Operaciones. El desbaste Z no posee un plano de aproximación independiente.");
            ui.end_row();
        });
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rough_z_editor_entry_defaults_and_unchanged_selection() {
        let mut entry = RoughZEntry::None;
        select_entry(&mut entry, 2);
        assert_eq!(
            entry,
            RoughZEntry::Ramp {
                length_mm: 8.0,
                max_drop_per_pass_mm: 0.5
            }
        );
        entry = RoughZEntry::Ramp {
            length_mm: 12.0,
            max_drop_per_pass_mm: 0.3,
        };
        select_entry(&mut entry, 2);
        assert_eq!(
            entry,
            RoughZEntry::Ramp {
                length_mm: 12.0,
                max_drop_per_pass_mm: 0.3
            }
        );
        select_entry(&mut entry, 3);
        assert_eq!(
            entry,
            RoughZEntry::Helix {
                radius_mm: 2.0,
                max_drop_per_turn_mm: 0.5
            }
        );
        select_entry(&mut entry, 1);
        assert_eq!(entry, RoughZEntry::Vertical);
        select_entry(&mut entry, 0);
        assert_eq!(entry, RoughZEntry::None);
    }
}
