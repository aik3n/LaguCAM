//! Biblioteca global: listado, editor transaccional y dibujo técnico con egui.
//! Ninguna operación de esta interfaz altera el proyecto abierto ni recursos GL.
use crate::tools::{
    model::{Tool, ToolGeometry, ToolKind, ToolLibrary, ToolQuery, ToolSort},
    storage,
};
use eframe::egui;
use std::path::Path;

#[derive(Default)]
pub struct ToolUi {
    pub open: bool,
    query: ToolQuery,
    selected_id: Option<String>,
    draft: Option<Tool>,
    error: String,
    blocked: bool,
    confirm_delete: bool,
}

impl ToolUi {
    pub fn new(load_error: Option<String>) -> Self {
        Self {
            error: load_error.clone().unwrap_or_default(),
            blocked: load_error.is_some(),
            ..Default::default()
        }
    }

    fn has_pending_edit(&self, lib: &ToolLibrary) -> bool {
        match &self.draft {
            Some(draft) if draft.id.is_empty() => true,
            Some(draft) => lib.get(&draft.id).is_some_and(|original| original != draft),
            None => false,
        }
    }

    fn switch_to(&mut self, lib: &ToolLibrary, id: &str) {
        if self.has_pending_edit(lib) {
            self.error =
                "Guarda o cancela la edición actual antes de seleccionar otra herramienta".into();
            return;
        }
        self.selected_id = Some(id.to_owned());
        self.draft = lib.get(id).cloned();
        self.error.clear();
        self.confirm_delete = false;
    }

    fn begin_new(&mut self, lib: &ToolLibrary) {
        if self.has_pending_edit(lib) {
            self.error =
                "Guarda o cancela la edición actual antes de crear otra herramienta".into();
            return;
        }
        self.selected_id = None;
        self.draft = Some(Tool::blank(ToolKind::Flat));
        self.error.clear();
        self.confirm_delete = false;
    }

    fn duplicate(&mut self, lib: &ToolLibrary) {
        if self.has_pending_edit(lib) {
            self.error = "Guarda o cancela la edición actual antes de duplicar".into();
            return;
        }
        if let Some(id) = &self.selected_id {
            match lib.duplicate(id) {
                Ok(tool) => {
                    self.draft = Some(tool);
                    self.selected_id = None;
                    self.error.clear();
                }
                Err(err) => self.error = err,
            }
        }
        self.confirm_delete = false;
    }

    fn commit(&mut self, lib: &mut ToolLibrary, path: Option<&Path>) {
        let Some(path) = path else {
            self.error = "No hay directorio de configuración; no es posible guardar".into();
            return;
        };
        let Some(draft) = &self.draft else {
            return;
        };
        let mut candidate = lib.clone();
        let result = if draft.id.is_empty() {
            candidate.add(draft.clone())
        } else {
            candidate.replace(draft.clone()).map(|_| draft.id.clone())
        };
        match result.and_then(|id| storage::save(path, &candidate).map(|_| id)) {
            Ok(id) => {
                *lib = candidate;
                self.selected_id = Some(id.clone());
                self.draft = lib.get(&id).cloned();
                self.error.clear();
            }
            Err(err) => self.error = err,
        }
    }

    fn delete(&mut self, lib: &mut ToolLibrary, path: Option<&Path>) {
        let Some(path) = path else {
            self.error = "No hay directorio de configuración; no se puede eliminar".into();
            return;
        };
        let Some(id) = &self.selected_id else {
            return;
        };
        let mut candidate = lib.clone();
        match candidate
            .delete(id)
            .and_then(|_| storage::save(path, &candidate))
        {
            Ok(()) => {
                *lib = candidate;
                self.selected_id = None;
                self.draft = None;
                self.error.clear();
                self.confirm_delete = false;
            }
            Err(err) => self.error = err,
        }
    }

    pub fn show(&mut self, ctx: &egui::Context, lib: &mut ToolLibrary, path: Option<&Path>) {
        if !self.open {
            return;
        }
        let mut window_open = self.open;
        egui::Window::new("Biblioteca global de herramientas")
            .open(&mut window_open)
            .default_size([1130.0, 650.0])
            .min_width(900.0)
            .resizable(true)
            .show(ctx, |ui| {
                if self.blocked {
                    ui.colored_label(
                        egui::Color32::RED,
                        "La biblioteca guardada no se puede leer. No se sobrescribirá.",
                    );
                    ui.small("Revisa o respalda tools.json antes de recuperar la biblioteca.");
                }
                if !self.error.is_empty() {
                    ui.colored_label(egui::Color32::LIGHT_RED, &self.error);
                }
                ui.separator();
                ui.columns(2, |columns| {
                    columns[0].heading("Biblioteca");
                    columns[1].heading("Herramienta");
                    columns[0].separator();
                    columns[1].separator();
                    self.list_panel(&mut columns[0], lib, path);
                    self.editor_panel(&mut columns[1], lib, path);
                });
                ui.separator();
                                ui.small(format!("Biblioteca de usuario independiente de proyectos y máquinas · sin T fijo · vistas en {} (almacenamiento en mm).", crate::work_units::current(ui.ctx()).symbol()));
            });
        self.open = window_open;
    }

    fn list_panel(&mut self, ui: &mut egui::Ui, lib: &mut ToolLibrary, path: Option<&Path>) {
        ui.horizontal(|ui| {
            ui.label("Nombre");
            ui.text_edit_singleline(&mut self.query.search);
        });
        egui::ComboBox::from_label("Tipo")
            .selected_text(self.query.kind.map_or("Todos", ToolKind::label))
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut self.query.kind, None, "Todos");
                for kind in ToolKind::ALL {
                    ui.selectable_value(&mut self.query.kind, Some(kind), kind.label());
                }
            });
        ui.label(format!(
            "Diámetro de corte [{}]",
            crate::work_units::current(ui.ctx()).symbol()
        ));
        ui.horizontal(|ui| {
            ui.label("Mín.");
            crate::work_units::current(ui.ctx()).drag_mm(
                ui,
                &mut self.query.min_diameter_mm,
                0.5,
                Some((0.0, 1.0e100)),
            );
            let mut maximum_enabled = self.query.max_diameter_mm.is_some();
            if ui.checkbox(&mut maximum_enabled, "Máx.").changed() {
                self.query.max_diameter_mm = maximum_enabled.then_some(10.0);
            }
            if let Some(maximum) = &mut self.query.max_diameter_mm {
                crate::work_units::current(ui.ctx()).drag_mm(
                    ui,
                    maximum,
                    0.5,
                    Some((0.0, f64::MAX)),
                );
            }
        });
        egui::ComboBox::from_label("Orden")
            .selected_text(self.query.sort.label())
            .show_ui(ui, |ui| {
                for sort in ToolSort::ALL {
                    ui.selectable_value(&mut self.query.sort, sort, sort.label());
                }
            });
        ui.separator();
        ui.horizontal(|ui| {
            if ui
                .add_enabled(!self.blocked, egui::Button::new("Nueva"))
                .clicked()
            {
                self.begin_new(lib);
            }
            if ui
                .add_enabled(
                    !self.blocked && self.selected_id.is_some(),
                    egui::Button::new("Duplicar"),
                )
                .clicked()
            {
                self.duplicate(lib);
            }
        });
        let list: Vec<_> = self
            .query
            .filtered(lib)
            .into_iter()
            .map(|t| {
                (
                    t.id.clone(),
                    t.name.clone(),
                    t.geometry.kind(),
                    t.geometry.diameter_mm(),
                )
            })
            .collect();
        ui.label(format!(
            "{} herramientas de {}",
            list.len(),
            lib.tools.len()
        ));
        egui::ScrollArea::vertical()
            .max_height(390.0)
            .show(ui, |ui| {
                for (id, name, kind, diameter) in list {
                    let selected = self.selected_id.as_deref() == Some(id.as_str());
                    if ui
                        .selectable_label(
                            selected,
                            format!(
                                "{} · Ø{} · {name}",
                                kind.label(),
                                crate::work_units::current(ui.ctx()).length(diameter, 3)
                            ),
                        )
                        .clicked()
                    {
                        self.switch_to(lib, &id);
                    }
                }
            });
        ui.separator();
        if self.selected_id.is_some() && !self.blocked {
            if !self.confirm_delete {
                if ui.button("Eliminar…").clicked() {
                    self.confirm_delete = true;
                }
            } else {
                ui.colored_label(
                    egui::Color32::YELLOW,
                    "¿Eliminar definitivamente esta herramienta?",
                );
                ui.horizontal(|ui| {
                    if ui.button("Confirmar borrado").clicked() {
                        self.delete(lib, path);
                    }
                    if ui.button("Conservar").clicked() {
                        self.confirm_delete = false;
                    }
                });
            }
        }
    }

    fn editor_panel(&mut self, ui: &mut egui::Ui, lib: &mut ToolLibrary, path: Option<&Path>) {
        let units = crate::work_units::current(ui.ctx());
        let mut save = false;
        let mut cancel = false;
        let Some(draft) = self.draft.as_mut() else {
            ui.label("Selecciona una herramienta o pulsa Nueva.");
            return;
        };
        egui::ScrollArea::vertical()
            .id_salt("tool_editor_scroll")
            .max_height(520.0)
            .show(ui, |ui| {
                ui.label("Nombre");
                ui.text_edit_singleline(&mut draft.name);
                let mut kind = draft.geometry.kind();
                egui::ComboBox::from_label("Geometría")
                    .selected_text(kind.label())
                    .show_ui(ui, |ui| {
                        for option in ToolKind::ALL {
                            ui.selectable_value(&mut kind, option, option.label());
                        }
                    });
                if kind != draft.geometry.kind() {
                    draft.geometry = ToolGeometry::blank(kind);
                }
                ui.separator();
                crate::tools_profile::edit(ui, draft);
                ui.separator();
                ui.collapsing("Datos adicionales", |ui| {
                    ui.label("Referencia comercial (opcional)");
                    ui.text_edit_singleline(&mut draft.commercial_reference);
                    ui.label("Descripción (opcional)");
                    ui.text_edit_multiline(&mut draft.description);
                    ui.separator();
                    ui.label("Tecnología recomendada (opcional, no validada para máquinas)");
                    optional_u32(ui, "Número de filos", &mut draft.flute_count);
                    optional_u32(ui, "RPM recomendadas", &mut draft.recommended_rpm);
                    optional_f64(
                        ui,
                        if units == crate::work_units::WorkUnits::Mm {
                            "Avance recomendado [mm/min]"
                        } else {
                            "Avance recomendado [in/min]"
                        },
                        &mut draft.recommended_feed_mm_min,
                    );
                    ui.label("Material recomendado");
                    ui.text_edit_singleline(&mut draft.recommended_material);
                    ui.label("Notas");
                    ui.text_edit_multiline(&mut draft.notes);
                });
            });
        let validation = validate_draft(draft);
        if let Err(error) = &validation {
            ui.colored_label(egui::Color32::LIGHT_RED, error);
        }
        ui.separator();
        ui.horizontal(|ui| {
            if ui
                .add_enabled(
                    !self.blocked && path.is_some() && validation.is_ok(),
                    egui::Button::new("Guardar herramienta"),
                )
                .clicked()
            {
                save = true;
            }
            if ui.button("Cancelar edición").clicked() {
                cancel = true;
            }
        });
        if save {
            self.commit(lib, path);
        }
        if cancel {
            self.draft = self
                .selected_id
                .as_ref()
                .and_then(|id| lib.get(id))
                .cloned();
            self.confirm_delete = false;
            self.error.clear();
        }
    }
}

/// Validar con el contrato real de biblioteca sin asignar identidad persistente
/// al borrador nuevo. La identidad efectiva solo se genera al guardar.
fn validate_draft(draft: &Tool) -> Result<(), String> {
    if draft.id.is_empty() {
        let mut candidate = draft.clone();
        candidate.id = "00000000-0000-0000-0000-000000000001".into();
        candidate.revision = 1;
        candidate.validate()
    } else {
        draft.validate()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn draft_validation_does_not_assign_identity() {
        let mut draft = Tool::blank(ToolKind::Flat);
        assert!(validate_draft(&draft).is_err());
        draft.name = "Plana 6".into();
        draft.geometry = ToolGeometry::Flat {
            cutting_diameter_mm: 6.0,
        };
        draft.shank_diameter_mm = 6.0;
        draft.cutting_length_mm = 20.0;
        draft.total_length_mm = 50.0;
        assert!(validate_draft(&draft).is_ok());
        assert!(draft.id.is_empty());
        assert_eq!(draft.revision, 0);
        draft.total_length_mm = 10.0;
        assert!(validate_draft(&draft).is_err());
    }
}

fn optional_u32(ui: &mut egui::Ui, label: &str, value: &mut Option<u32>) {
    let mut enabled = value.is_some();
    ui.horizontal(|ui| {
        if ui.checkbox(&mut enabled, label).changed() {
            *value = enabled.then_some(0);
        }
        if let Some(number) = value {
            ui.add(egui::DragValue::new(number).range(0..=u32::MAX).speed(1.0));
        }
    });
}

fn optional_f64(ui: &mut egui::Ui, label: &str, value: &mut Option<f64>) {
    let mut enabled = value.is_some();
    ui.horizontal(|ui| {
        if ui.checkbox(&mut enabled, label).changed() {
            *value = enabled.then_some(0.0);
        }
        if let Some(number) = value {
            let units = crate::work_units::current(ui.ctx());
            units.drag_mm(ui, number, 1.0, None);
            ui.label(format!("{}/min", units.symbol()));
        }
    });
}
