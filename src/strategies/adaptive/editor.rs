//! Editor propio del desbaste adaptativo. No ejecuta geometria ni modifica el proyecto.
use super::adaptive_params::{AdaptiveEntry, AdaptiveParameters, AdaptiveSense};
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

pub(crate) fn show_strategy_fields(
    ui: &mut egui::Ui,
    p: &mut AdaptiveParameters,
    _conditions: CuttingConditions,
    units: WorkUnits,
    running: bool,
    _clearance_mm: f64,
) {
    ui.separator();
    ui.add_enabled_ui(!running, |ui| {
        operation_editor_grid(ui, "adaptive_strategy_fields", |ui| {
            operation_editor_label(ui,"Sentido:");
            ui.horizontal(|ui|{for (v,label) in [(AdaptiveSense::Climb,"Concordancia"),(AdaptiveSense::Conventional,"Oposición"),(AdaptiveSense::Both,"Ambos")]{ui.radio_value(&mut p.sense,v,label);}});ui.label("");ui.end_row();
            operation_editor_label(ui, "Carga objetivo:");
            ui.add_sized([112.0, 24.0], egui::DragValue::new(&mut p.max_step_percent).speed(1.0).range(0.0..=100.0));
            help(ui,"adaptive_load","% del diámetro","Objetivo geométrico de área retirada por longitud y diámetro. El paso se reajusta entre frentes. Puede haber picos de carga.");
            ui.end_row();
            operation_editor_label(ui, "Paso axial:");
            units.drag_mm_sized(ui, &mut p.max_axial_mm, 0.1, None, 112.0);
            ui.label(units.symbol());
            ui.end_row();
            length_field(ui, units, "Sobrematerial XYZ:", &mut p.allowance_mm,
                ("adaptive_allowance_help", "Material protegido para operaciones posteriores, aplicado radial y axialmente con el mismo valor."));
            length_field(ui,units,"Radio objetivo XY:",&mut p.min_radius_mm,("adaptive_radius","Radio de suavizado. Se solicitan paradas en giros más cerrados y en las inversiones de rampa. No garantiza un radio geométrico continuo."));
            operation_editor_label(ui, "Sin acceso lateral:");
            let labels = ["Ninguna", "Directa", "Rampa zigzag", "Helicoidal"];
            let mut selected = entry_index(p.entry);
            egui::ComboBox::from_id_salt("adaptive_entry").width(240.0).selected_text(labels[selected])
                .show_ui(ui, |ui| {
                    for (i, label) in labels.into_iter().enumerate() {
                        ui.selectable_value(&mut selected, i, label);
                    }
                });
            select_entry(&mut p.entry, selected);
            help(ui, "adaptive_entry_help", "Sin acceso lateral", "Selecciona la forma de entrada alternativa. Con «Ninguna», una zona cerrada sin acceso lateral detiene el cálculo. La entrada vertical requiere una fresa apta para penetración. Rampa y hélice se discretizan y verifican geométricamente; no certifican el mecanizado real.");
            ui.end_row();
            match &mut p.entry {
                AdaptiveEntry::Ramp { length_mm, max_drop_per_pass_mm } => {
                    length_field(ui, units, "Longitud de rampa:", length_mm,
                        ("adaptive_ramp_help", "Longitud horizontal de la rampa."));
                    length_field(ui, units, "Descenso por pasada:", max_drop_per_pass_mm,
                        ("adaptive_ramp_drop_help", "Descenso vertical máximo de cada recorrido de rampa."));
                }
                AdaptiveEntry::Helix { radius_mm, max_drop_per_turn_mm } => {
                    length_field(ui, units, "Radio de hélice:", radius_mm,
                        ("adaptive_helix_help", "Radio de la trayectoria del centro de la herramienta, no diámetro de la cavidad."));
                    length_field(ui, units, "Descenso por vuelta:", max_drop_per_turn_mm,
                        ("adaptive_helix_drop_help", "Descenso vertical máximo por vuelta de hélice."));
                }
                AdaptiveEntry::None | AdaptiveEntry::Vertical => {}
            }
            if p.entry!=AdaptiveEntry::None {operation_editor_label(ui,"Avance de entrada:");ui.add(egui::DragValue::new(&mut p.entry_percent).range(10.0..=100.0));ui.label("% de F");ui.end_row();}
        });
    });
}
fn entry_index(entry: AdaptiveEntry) -> usize {
    match entry {
        AdaptiveEntry::None => 0,
        AdaptiveEntry::Vertical => 1,
        AdaptiveEntry::Ramp { .. } => 2,
        AdaptiveEntry::Helix { .. } => 3,
    }
}

fn select_entry(entry: &mut AdaptiveEntry, selected: usize) {
    if selected == entry_index(*entry) {
        return;
    }
    // Valores iniciales del laboratorio HTML, no recomendaciones de corte.
    *entry = match selected {
        1 => AdaptiveEntry::Vertical,
        2 => AdaptiveEntry::Ramp {
            length_mm: 8.0,
            max_drop_per_pass_mm: 0.5,
        },
        3 => AdaptiveEntry::Helix {
            radius_mm: 2.0,
            max_drop_per_turn_mm: 0.5,
        },
        _ => AdaptiveEntry::None,
    };
}
