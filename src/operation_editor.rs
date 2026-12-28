//! Editor comun de operaciones CAM: borrador, ventana y controles compartidos.
use crate::{
    cam_results::index_after_delete,
    cam_session::CamSession,
    project::{
        Project,
        cam_coordinates::WorkFrame,
        operations::{OperationArea, OperationKind, default_cutting_conditions},
    },
    strategies::{
        adaptive_editor,
        rough_3d_editor,
        parallel::{editor as parallel_editor, params::ParallelTestParameters as Parameters},
        rough_z_editor,
    },
    tools::model::ToolLibrary,
    work_units::WorkUnits,
};
use cam_libre_visor::cam_contract::CuttingConditions;
use cam_libre_visor::toolpath_validation::{Severity, ValidationReport};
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

pub(crate) fn validation_label(report: &ValidationReport) -> &'static str {
    if !report.is_structurally_valid() {
        "ERROR estructural"
    } else if report.cutting_moves == 0 {
        "SIN MECANIZADO (aviso)"
    } else if report.issues.is_empty() {
        "CORRECTA estructuralmente"
    } else {
        "CORRECTA con avisos"
    }
}

/// UI transitoria de operaciones: los parametros residen en Project,
/// los resultados y los hilos viven solamente en memoria.
// Estado del editor: pertenece a la interfaz y no al formato .lagucam.
#[derive(Clone, Copy, Default, PartialEq, Eq)]
enum OperationEditorTab {
    #[default]
    General,
    Estrategia,
    Area,
    Condiciones,
}

/// Editor unico de seis cotas en el sistema de trabajo.
fn show_area_fields(
    ui: &mut egui::Ui,
    area: &mut OperationArea,
    units: WorkUnits,
    running: bool,
    project: &Project,
) {
    ui.add_enabled_ui(!running, |ui| {
        let old_mode = match area {
            OperationArea::Stock => 0,
            OperationArea::Model => 1,
            _ => 2,
        };
        let mut mode = old_mode;
        ui.radio_value(&mut mode, 0, "Utilizar limites del bruto");
        ui.radio_value(&mut mode, 1, "Utilizar limites del modelo");
        ui.add_enabled_ui(OperationArea::custom_frame_supported(project), |ui| {
            ui.radio_value(&mut mode, 2, "Area rectangular personalizada");
        });
        if mode != old_mode {
            match mode {
                0 => *area = OperationArea::Stock,
                1 => *area = OperationArea::Model,
                _ => {
                    if let Ok(bounds) = area.work_bounds(project) {
                        *area = OperationArea::Custom { bounds };
                    }
                }
            }
        }
        if matches!(area, OperationArea::Legacy { .. }) {
            ui.small("Area migrada de un proyecto anterior.");
            if ui
                .add_enabled(
                    OperationArea::custom_frame_supported(project),
                    egui::Button::new("Convertir a cotas de trabajo"),
                )
                .clicked()
            {
                if let Ok(bounds) = area.work_bounds(project) {
                    *area = OperationArea::Custom { bounds };
                }
            }
        }
        ui.separator();
        let Ok(mut bounds) = area.work_bounds(project) else {
            ui.small("Configura el bruto, el modelo y el cero de trabajo.");
            return;
        };
        let editable = matches!(area, OperationArea::Custom { .. })
            && OperationArea::custom_frame_supported(project);
        ui.add_enabled_ui(editable, |ui| {
            operation_editor_grid(ui, "operation_area_bounds", |ui| {
                operation_editor_label(ui, &format!("Eje ({})", units.symbol()));
                ui.label("Minimo");
                ui.label("Maximo");
                ui.end_row();
                for (i, label) in ["X", "Y", "Z"].iter().enumerate() {
                    operation_editor_label(ui, label);
                    units.drag_mm_sized(ui, &mut bounds.min[i], 0.1, None, 112.0);
                    units.drag_mm_sized(ui, &mut bounds.max[i], 0.1, None, 112.0);
                    ui.end_row();
                }
            });
        });
        if editable {
            *area = OperationArea::Custom { bounds };
            ui.small("Arrastra los tiradores del volumen en el visor para cambiar cada cota.");
        }
        ui.small(
            "Cotas respecto al cero de trabajo. Los modos automaticos muestran la envolvente.",
        );
        if !OperationArea::custom_frame_supported(project) {
            ui.small("Area personalizada: requiere ejes alineados (Rz multiplo de 90 grados).");
        }
    });
}

#[derive(Clone)]
struct OperationEditorDraft {
    name: String,
    // Nombre confirmado en el proyecto al abrir/sincronizar el borrador.
    source_name: String,
    kind: OperationKind,
    area: OperationArea,
    conditions: CuttingConditions,
    tool_id: Option<String>,
    tool_number: Option<u32>,
}

impl OperationEditorDraft {
    fn from_operation(op: &crate::project::operations::Operation) -> Self {
        let kind = op.kind.clone();
        let mut conditions = op.conditions;
        if matches!(
            &kind,
            OperationKind::ParallelTest(_) | OperationKind::RoughZ(_) | OperationKind::Rough3D(_)
        ) {
            // Mantener los valores iniciales del borrador; no alterar el proyecto al abrirlo.
            conditions.feed_mm_min.get_or_insert(1000.0);
            conditions.spindle_rpm.get_or_insert(5000.0);
        }
        Self {
            name: op.name.clone(),
            source_name: op.name.clone(),
            kind,
            area: op.area,
            conditions,
            tool_id: op.tool_id.clone(),
            tool_number: op.tool_number,
        }
    }

    fn sync_source_name(&mut self, current: &str) {
        if self.source_name != current {
            self.name = current.to_owned();
            self.source_name = current.to_owned();
        }
    }

    // La seleccion cambia solo el borrador; conserva area, fresa, nombre y T.
    fn select_strategy(&mut self, selected: usize) {
        self.kind = match selected {
            1 => OperationKind::ParallelTest(Parameters::default()),
            2 => OperationKind::RoughZ(Default::default()),
            3 => OperationKind::Adaptive(Default::default()),
            4 => OperationKind::Rough3D(Default::default()),
            _ => OperationKind::Placeholder,
        };
        self.conditions = if matches!(&self.kind, OperationKind::Placeholder) {
            CuttingConditions::default()
        } else {
            default_cutting_conditions()
        };
    }

    fn validate(&self) -> Result<(), String> {
        if self.name.trim().is_empty() || self.name.len() > 4096 {
            return Err("Escribe un nombre valido para la operacion".into());
        }
        self.kind.validate()?;
        self.area.validate()?;
        self.conditions
            .validate_optional()
            .map_err(|e| e.to_string())?;
        if let OperationKind::Rough3D(p) = &self.kind {
            crate::strategies::rough_3d_params::Rough3DCalculationInputs::capture(*p,self.conditions)?;
        }
        if let OperationKind::Adaptive(p) = &self.kind {
            crate::strategies::adaptive_params::AdaptiveCalculationInputs::capture(
                *p,
                self.conditions,
            )?;
        }
        if let OperationKind::RoughZ(p) = &self.kind {
            let nominal = self
                .conditions
                .feed_mm_min
                .ok_or("Avance nominal Z sin configurar")?;
            let reduced = nominal * (p.reduced_feed_percent / 100.0);
            if !reduced.is_finite() || reduced <= 0.0 {
                return Err("Avance reducido efectivo Z no representable".into());
            }
        }
        if !crate::project::operations::nc_tool_number_valid(self.tool_number) {
            return Err("Numero CNC invalido (admitido T1..T9999)".into());
        }
        Ok(())
    }
}

#[derive(Default)]
pub(crate) struct OperationEditor {
    editing: Option<usize>,
    editor_draft: Option<OperationEditorDraft>,
    editor_tab: OperationEditorTab,
    area_gizmo: crate::operation_area_gizmo::AreaGizmo,
    height_gizmo: crate::motion_height_gizmo::HeightGizmo,
    editor_error: String,
    confirm_delete_operation: bool,
}

impl OperationEditor {
    pub fn open_editor(&mut self, index: usize, project: &Project) {
        if let Some(op) = project.operations.items.get(index) {
            // Solo un editor: al editar otra operacion se descarta el borrador anterior.
            self.height_gizmo.cancel();
            self.area_gizmo = Default::default();
            self.editing = Some(index);
            self.editor_draft = Some(OperationEditorDraft::from_operation(op));
            self.editor_tab = OperationEditorTab::General;
            self.editor_error.clear();
            self.confirm_delete_operation = false;
        }
    }

    /// El menu contextual usa la misma confirmacion y borrado del editor.
    pub fn open_delete_confirmation(&mut self, index: usize, project: &Project) {
        if project.operations.items.get(index).is_some() {
            self.open_editor(index, project);
            self.confirm_delete_operation = true;
        }
    }

    /// Remapea exclusivamente el editor; App remapea la sesion CAM.
    pub fn operation_moved(&mut self, from: usize, to: usize) {
        use crate::project::operations::remap_index_after_move as remap;
        if from == to {
            return;
        }
        self.height_gizmo.cancel();
        self.editing = self.editing.map(|index| remap(index, from, to));
    }

    pub fn operation_deleted(&mut self, deleted: usize) {
        self.height_gizmo.cancel();
        let previous_editor = self.editing;
        self.editing = self
            .editing
            .and_then(|index| index_after_delete(index, deleted));
        if previous_editor != self.editing {
            // Cerrar el editor si la operacion borrada estaba abierta; si
            // era una anterior, conservar el borrador de la que sigue abierta.
            if self.editing.is_none() {
                self.height_gizmo.cancel();
                self.area_gizmo = Default::default();
                self.editor_draft = None;
                self.editor_error.clear();
            }
        }
    }

    pub(crate) fn clear_source(&mut self) {
        self.height_gizmo.cancel();
        self.area_gizmo = Default::default();
        self.editing = None;
        self.editor_draft = None;
        self.editor_tab = OperationEditorTab::General;
        self.editor_error.clear();
        self.confirm_delete_operation = false;
    }

    fn area_context(&self, project: &Project) -> bool {
        self.editor_tab == OperationEditorTab::Area
            && !self.confirm_delete_operation
            && self.editing.is_some_and(|i| {
                project.selection == crate::project::selection::Selection::Operation(i)
                    && project.operations.items.get(i).is_some()
            })
    }

    pub(crate) fn snap_context(&self, project: &Project) -> bool {
        (self.area_context(project) && self.editor_draft.as_ref().is_some_and(|draft|
            crate::operation_area_gizmo::snap_context(project, draft.area)))
            || (self.height_context(project).is_some()
                && crate::motion_height_gizmo::snap_context(project))
    }

    pub(crate) fn cancel_area_drag(&mut self) {
        self.area_gizmo
            .cancel(self.editor_draft.as_mut().map(|d| &mut d.area));
    }

    pub(crate) fn update_area_gizmo(
        &mut self,
        ui: &egui::Ui,
        project: &Project,
        rect: egui::Rect,
        mvp: glam::Mat4,
        can_start: bool,
        enabled: bool,
        snap: crate::options::SnapRule,
        reserved: &[Option<egui::Rect>],
    ) -> bool {
        let enabled = enabled && self.area_context(project);
        self.area_gizmo.update(
            ui,
            project,
            self.editor_draft.as_mut().map(|d| &mut d.area),
            rect,
            mvp,
            can_start,
            enabled,
            snap,
            reserved,
        )
    }

    pub(crate) fn paint_area_gizmo(
        &self,
        ui: &egui::Ui,
        project: &Project,
        rect: egui::Rect,
        mvp: glam::Mat4,
        pointer: Option<egui::Pos2>,
        enabled: bool,
        reserved: &[Option<egui::Rect>],
    ) {
        if self.area_context(project)
            && let Some(draft) = &self.editor_draft
        {
            self.area_gizmo.paint(
                ui, project, draft.area, rect, mvp, pointer, enabled, reserved,
            );
        }
    }

    // La seguridad pertenece al proyecto; la aproximacion, al borrador de cada operacion.
    fn height_context(
        &self,
        project: &Project,
    ) -> Option<(crate::motion_height_gizmo::Target, f64)> {
        use crate::{motion_height_gizmo::Target, project::selection::Selection};
        if project.selection == Selection::Operations {
            return Some((Target::Clearance, project.clearance_mm));
        }
        if self.editor_tab != OperationEditorTab::Estrategia || self.confirm_delete_operation {
            return None;
        }
        let index = self.editing?;
        if project.selection != Selection::Operation(index)
            || project.operations.items.get(index).is_none()
        {
            return None;
        }
        let offset = match &self.editor_draft.as_ref()?.kind {
            OperationKind::ParallelTest(p) => p.approach_mm,
            OperationKind::Placeholder | OperationKind::Adaptive(_) | OperationKind::RoughZ(_) | OperationKind::Rough3D(_) => {
                return None;
            }
        };
        Some((Target::Approach(index), offset))
    }

    pub(crate) fn cancel_height_drag(&mut self) {
        self.height_gizmo.cancel();
    }

    pub(crate) fn update_height_gizmo(
        &mut self,
        ui: &egui::Ui,
        project: &mut Project,
        rect: egui::Rect,
        mvp: glam::Mat4,
        can_start: bool,
        enabled: bool,
        snap: crate::options::SnapRule,
        reserved: &[Option<egui::Rect>],
    ) -> bool {
        use crate::motion_height_gizmo::Target;
        let current = self.height_context(project);
        let (blocked, change) = self.height_gizmo.update(
            ui, project, current, rect, mvp, can_start, enabled, snap, reserved,
        );
        match change {
            // App detecta clearance_mm modificado e invalida el CAM por la via habitual.
            Some((Target::Clearance, value)) => project.clearance_mm = value,
            Some((Target::Approach(_), value)) => {
                if let Some(draft) = &mut self.editor_draft {
                    match &mut draft.kind {
                        OperationKind::ParallelTest(p) => p.approach_mm = value,
                        OperationKind::Placeholder
                        | OperationKind::Adaptive(_)
                        | OperationKind::Rough3D(_)
                        | OperationKind::RoughZ(_) => {}
                    }
                }
            }
            None => {}
        }
        blocked
    }

    pub(crate) fn paint_height_gizmo(
        &self,
        ui: &egui::Ui,
        project: &Project,
        rect: egui::Rect,
        mvp: glam::Mat4,
        pointer: Option<egui::Pos2>,
        enabled: bool,
        reserved: &[Option<egui::Rect>],
    ) {
        self.height_gizmo.paint(
            ui,
            project,
            self.height_context(project),
            rect,
            mvp,
            pointer,
            enabled,
            reserved,
        );
    }

    pub(crate) fn show_editor(
        &mut self,
        cam: &mut CamSession,
        ctx: &egui::Context,
        project: &mut Project,
        tool_library: &ToolLibrary,
    ) {
        let Some(index) = self.editing else {
            return;
        };
        let Some(op) = project.operations.items.get(index) else {
            self.editing = None;
            self.editor_draft = None;
            return;
        };
        let Some(mut draft) = self.editor_draft.clone() else {
            self.editing = None;
            return;
        };
        // Si el arbol confirma otro nombre, no restaurar el anterior al aceptar.
        draft.sync_source_name(&op.name);
        let title = format!("Operacion · {}", op.name);
        let mut tab = self.editor_tab;
        let running = cam.calculation_running();
        let units = crate::work_units::current(ctx);
        let mut accept = false;
        let mut cancel_edit = false;
        let mut delete_now = false;
        let mut confirm_delete = self.confirm_delete_operation;
        let mut window_open = true;

        egui::Window::new(title)
            .id(egui::Id::new(("operation_editor_window", project.model_session, index)))
            .open(&mut window_open)
            .resizable(true)
            .default_size(egui::vec2(650.0, 550.0))
            .min_size(egui::vec2(480.0, 330.0))
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    if ui.selectable_label(tab == OperationEditorTab::General, "General").clicked() {
                        tab = OperationEditorTab::General;
                    }
                    if ui.selectable_label(tab == OperationEditorTab::Estrategia, "Estrategia").clicked() {
                        tab = OperationEditorTab::Estrategia;
                    }
                    if ui.selectable_label(tab == OperationEditorTab::Area, "Area").clicked() {
                        tab = OperationEditorTab::Area;
                    }
                    if ui.selectable_label(tab == OperationEditorTab::Condiciones, "Condiciones").clicked() {
                        tab = OperationEditorTab::Condiciones;
                    }
                });
                ui.separator();
                let validation = egui::ScrollArea::vertical()
                    .id_salt("operation_editor_stable_content")
                    .auto_shrink([false, false])
                    .max_height((ui.available_height() - 90.0).max(130.0))
                    .show(ui, |ui| {
                        match tab {
                                                        OperationEditorTab::General => {
                                ui.heading("Datos generales");
                                ui.add_enabled_ui(!running, |ui| {
                                    operation_editor_grid(ui, "editor_general", |ui| {
                                        operation_editor_label(ui, "Nombre:");
                                        ui.add_sized([250.0, 24.0], egui::TextEdit::singleline(&mut draft.name));
                                        ui.label("");
                                        ui.end_row();
                                    });
                                    if draft.name.trim().is_empty() {
                                        ui.colored_label(ui.visuals().warn_fg_color, "Nombre obligatorio");
                                    }
                                });
                                ui.separator();
                                ui.add_enabled_ui(!running, |ui| {
                                    let selected = match draft.tool_id.as_deref() {
                                        None => "Sin seleccionar".to_owned(),
                                        Some(id) => tool_library.get(id)
                                            .map(|tool| tool.name.clone())
                                            .unwrap_or_else(|| "Herramienta no disponible".to_owned()),
                                    };
                                    operation_editor_grid(ui, "editor_tool", |ui| {
                                        operation_editor_label(ui, "Herramienta:");
                                        egui::ComboBox::from_id_salt("operation_editor_tool")
                                            .width(240.0)
                                            .selected_text(selected)
                                            .show_ui(ui, |ui| {
                                                ui.selectable_value(&mut draft.tool_id, None, "Sin seleccionar");
                                                for tool in &tool_library.tools {
                                                    ui.selectable_value(
                                                        &mut draft.tool_id,
                                                        Some(tool.id.clone()),
                                                        format!("{} - {} Ø{}", tool.name,
                                                            tool.geometry.kind().label(),
                                                            units.length(tool.geometry.diameter_mm(), 3)),
                                                    );
                                                }
                                            });
                                        ui.label("");
                                        ui.end_row();
                                    });
                                });
                                ui.separator();
                                ui.add_enabled_ui(!running, |ui| {
                                    operation_editor_grid(ui, "editor_tool_number", |ui| {
                                        operation_editor_label(ui, "Numero CNC:");
                                        ui.horizontal(|ui| {
                                            let mut assigned = draft.tool_number.is_some();
                                            if ui.checkbox(&mut assigned, "Asignar").changed() {
                                                draft.tool_number = assigned.then_some(1);
                                            }
                                            if let Some(number) = draft.tool_number.as_mut() {
                                                ui.add(
                                                    egui::DragValue::new(number)
                                                        .range(1..=crate::project::operations::MAX_NC_TOOL_NUMBER)
                                                        .speed(1)
                                                        .prefix("T"),
                                                );
                                            } else {
                                                ui.small("Sin T");
                                            }
                                        });
                                        ui.label("");
                                        ui.end_row();
                                    });
                                });
                                if let Some(id) = draft.tool_id.as_deref() {
                                    if let Some(tool) = tool_library.get(id) {
                                        ui.small(format!("{} · Diametro Ø{} (biblioteca)",
                                            tool.geometry.kind().label(), units.length(tool.geometry.diameter_mm(), 3)));
                                        if matches!(&draft.kind, OperationKind::Rough3D(_)) {
                                            if !matches!(&tool.geometry,crate::tools::model::ToolGeometry::Flat{..}) {
                                                ui.colored_label(ui.visuals().warn_fg_color,"Desbaste 3D requiere una fresa plana.");
                                            }
                                        } else if matches!(&draft.kind, OperationKind::Adaptive(_)){if !matches!(&tool.geometry,crate::tools::model::ToolGeometry::Flat{..}){ui.colored_label(ui.visuals().warn_fg_color,"Desbaste adaptativo requiere una fresa plana.");}} else if matches!(&draft.kind, OperationKind::RoughZ(_)) {
                                            if !matches!(&tool.geometry, crate::tools::model::ToolGeometry::Flat { .. } | crate::tools::model::ToolGeometry::BullNose { .. }) {
                                                ui.colored_label(ui.visuals().warn_fg_color, "Desbaste Z: solo fresa plana o toroidal.");
                                            }
                                        } else if cam.geometry_step_mm().is_none() && !matches!(&tool.geometry,
                                            crate::tools::model::ToolGeometry::BallNose { .. }
                                            | crate::tools::model::ToolGeometry::Flat { .. }
                                            | crate::tools::model::ToolGeometry::BullNose { .. }) {
                                            ui.small("Esta geometria requiere el motor Z-grid.");
                                        }
                                    } else {
                                        ui.colored_label(ui.visuals().warn_fg_color,
                                            "La fresa asignada no existe en la biblioteca.");
                                    }
                                }
                            }
                            OperationEditorTab::Estrategia => {
                                ui.heading("Estrategia de mecanizado");
                                let previous = match &draft.kind {
                                    OperationKind::Placeholder => 0,
                                    OperationKind::ParallelTest(_) => 1,
                                    OperationKind::RoughZ(_) => 2,
                                    OperationKind::Adaptive(_) => 3,
                                    OperationKind::Rough3D(_) => 4,
                                };
                                let mut selected = previous;
                                ui.add_enabled_ui(!running, |ui| {
                                    operation_editor_grid(ui, "editor_strategy_select", |ui| {
                                        operation_editor_label(ui, "Estrategia:");
                                        egui::ComboBox::from_id_salt("operation_editor_strategy")
                                            .width(240.0)
                                            .selected_text(match previous {
                                                1 => "Acabado paralelo - TEST",
                                                2 => "Desbaste Z - experimental",
                                                3 => "Desbaste adaptativo",
                                                4 => "Desbaste 3D - experimental",
                                                _ => "Sin seleccionar",
                                            })
                                            .show_ui(ui, |ui| {
                                                ui.selectable_value(&mut selected, 0, "Sin seleccionar");
                                                ui.selectable_value(&mut selected, 1, "Acabado paralelo - TEST");
                                                ui.selectable_value(&mut selected, 2, "Desbaste Z - experimental");
                                                ui.selectable_value(&mut selected, 3, "Desbaste adaptativo");
                                                ui.selectable_value(&mut selected, 4, "Desbaste 3D - experimental");
                                            });
                                        ui.label("");
                                        ui.end_row();
                                    });
                                });
                                if selected != previous {
                                    draft.select_strategy(selected);
                                }
                                match &mut draft.kind {
                                    OperationKind::ParallelTest(p) => parallel_editor::show_strategy_fields(
                                        ui, p, units, running, cam.geometry_step_mm(), project.clearance_mm,
                                    ),
                                    OperationKind::RoughZ(p) => rough_z_editor::show_strategy_fields(
                                        ui, p, draft.conditions, units, running, project.clearance_mm,
                                    ),
                                    OperationKind::Rough3D(p) => rough_3d_editor::show_strategy_fields(
                                        ui, p, units, running, cam.geometry_step_mm(),
                                    ),
                                    OperationKind::Adaptive(p) => adaptive_editor::show_strategy_fields(
                                        ui, p, draft.conditions, units, running, project.clearance_mm,
                                    ),
                                    OperationKind::Placeholder => {
                                        ui.small("Selecciona una estrategia para acceder a sus parametros.");
                                    }
                                }
                            }
                            OperationEditorTab::Area => {
                                ui.heading("Area de mecanizado");
                                show_area_fields(ui, &mut draft.area, units, running, project);
                            }
                            OperationEditorTab::Condiciones => {
                                ui.heading("Condiciones de corte");
                                if matches!(&draft.kind, OperationKind::ParallelTest(_) | OperationKind::RoughZ(_) | OperationKind::Rough3D(_)) {
                                    ui.add_enabled_ui(!running, |ui| {
                                        operation_editor_grid(ui, "editor_cutting_conditions", |ui| {
                                            operation_editor_label(ui, "Avance F de corte:");
                                            let feed = draft.conditions.feed_mm_min.get_or_insert(1000.0);
                                            units.drag_mm_sized(ui, feed, 10.0, Some((0.0, 1_000_000.0)), 112.0);
                                            ui.label(format!("{}/min", units.symbol()));
                                            ui.end_row();
                                            operation_editor_label(ui, "Husillo S:");
                                            let rpm = draft.conditions.spindle_rpm.get_or_insert(5000.0);
                                            ui.add_sized([112.0, 24.0],
                                                egui::DragValue::new(rpm)
                                                    .speed(100.0)
                                                    .range(0.0..=1_000_000.0));
                                            ui.label("rpm");
                                            ui.end_row();
                                        });
                                        if draft.conditions.feed_mm_min.is_some_and(|f| !f.is_finite() || f <= 0.0 || f > 1_000_000.0) {
                                            ui.colored_label(ui.visuals().warn_fg_color, "F debe ser positivo");
                                        }
                                        if draft.conditions.spindle_rpm.is_some_and(|s| !s.is_finite() || s <= 0.0 || s > 1_000_000.0) {
                                            ui.colored_label(ui.visuals().warn_fg_color, "S debe ser positivo");
                                        }
                                    });
                                } else {
                                    ui.small("Selecciona una estrategia disponible para configurar F y S.");
                                }
                            }
                        }
                ui.separator();
                let validation = draft.validate()
                    .and_then(|()| draft.kind.validate_with_clearance(project.clearance_mm));
                if let Err(error) = &validation {
                    ui.colored_label(ui.visuals().warn_fg_color, error.as_str());
                }
                let area_support = draft.kind.validate_area_for_calculation(draft.area, project);
                if validation.is_ok() {
                    if let Err(error) = &area_support {
                        ui.colored_label(ui.visuals().warn_fg_color, error.as_str());
                    }
                }
                match &draft.kind {
                    OperationKind::ParallelTest(p) => parallel_editor::show_estimate(
                        ui, p, draft.area, project, draft.tool_id.as_deref(), tool_library, cam, validation.is_ok() && area_support.is_ok(),
                    ),
                    OperationKind::RoughZ(_) => {
                        ui.small("Desbaste Z experimental: exportacion NC deshabilitada.");
                    }
                    OperationKind::Rough3D(_) => {
                        ui.small("Desbaste 3D experimental: exportacion NC deshabilitada.");
                    }
                    OperationKind::Adaptive(_) => {
                        ui.small("Desbaste adaptativo experimental: exportacion NC deshabilitada.");
                    }
                    OperationKind::Placeholder => {
                        if validation.is_ok() {
                            ui.small("Una operacion sin estrategia no puede generar.");
                        }
                    }
                }
                if !self.editor_error.is_empty() {
                    ui.colored_label(ui.visuals().error_fg_color, &self.editor_error);
                }
                let message = cam.calculation_message();
                if !running && !message.is_empty() && !message.starts_with("ERROR") {
                    ui.small(message);
                }
                if let Some(conditions) = cam.results().conditions(index) {
                    let f = conditions.feed_mm_min
                        .map(|n| units.feed(n, 3))
                        .unwrap_or_else(|| "sin definir".into());
                    let s = conditions.spindle_rpm
                        .map(|n| format!("{n:.3} rpm"))
                        .unwrap_or_else(|| "sin definir".into());
                                        ui.small(format!("Condiciones vigentes para NC: F={f}; S={s}; visualizacion: {}", units.symbol()));
                    if conditions.require_configured().is_err() {
                        ui.small("F/S pendientes: la previsualizacion funciona, pero el futuro postprocesado necesitara ambos valores.");
                    }
                }
                // No dependemos del mensaje global de la ultima operacion:
                // cada resultado lleva su propio informe, invalidado con el resultado.
                if let Some(result) = cam.results().get(&index) {
                    let report = &result.validation;
                    ui.separator();
                    let color = if !report.is_structurally_valid() {
                        ui.visuals().error_fg_color
                    } else if report.cutting_moves == 0 {
                        ui.visuals().warn_fg_color
                    } else {
                        crate::options::success_color(ui.visuals())
                    };
                    ui.colored_label(
                        color,
                        format!("Validacion: {}", validation_label(report)),
                    );
                    ui.small(format!(
                        "{} movimientos revisados, {} de corte, {} incidencias.",
                        report.checked_moves, report.cutting_moves, report.issues.len()
                    ));
                    for issue in report.issues.iter().take(8) {
                        let location = match (issue.pass_index, issue.move_index) {
                            (Some(pass), Some(movement)) => {
                                format!("Pasada {}, movimiento {}", pass + 1, movement + 1)
                            }
                            (_, Some(movement)) => format!("Movimiento {}", movement + 1),
                            _ => "Operacion".to_owned(),
                        };
                        let issue_color = match issue.severity {
                            Severity::Error => ui.visuals().error_fg_color,
                            Severity::Warning => ui.visuals().warn_fg_color,
                        };
                        ui.colored_label(
                            issue_color,
                            format!("{location} - {:?}: {}", issue.code, issue.detail),
                        );
                    }
                    if report.issues.len() > 8 {
                        ui.small(format!(
                            "{} incidencias adicionales (limite visual de 8).",
                            report.issues.len() - 8
                        ));
                    }
                    ui.small(
                        "Solo integridad estructural: NO verifica colisiones, material restante, fijaciones ni seguridad CNC. Sin G-code.",
                    );
                    // Las posiciones CNC se derivan del cero ACTUAL.
                    // No se cachean: mover el origen no obliga a recalcular el contacto.
                    // La trayectoria para OpenGL sigue en coordenadas STL/modelo.
                    if let (Some(model), Some(stock)) = (&project.model, &project.stock) {
                        match WorkFrame::new(&project.origin, stock, &model.bounds) {
                            Ok(frame) => {
                                if let (Some(first), Some(last)) =
                                    (result.linked.moves.first(), result.linked.moves.last())
                                {
                                    match (
                                        frame.model_to_work(first.from),
                                        frame.model_to_work(last.to),
                                    ) {
                                        (Ok(start), Ok(end)) => {
                                            ui.small(format!(
                                                                                                "Origen trabajo ({}): inicio X{:.3} Y{:.3} Z{:.3}",
                                                units.symbol(), units.display(start[0]), units.display(start[1]), units.display(start[2])
                                            ));
                                            ui.small(format!(
                                                                                                "Fin X{:.3} Y{:.3} Z{:.3} (solo referencia)",
                                                units.display(end[0]), units.display(end[1]), units.display(end[2])
                                            ));
                                        }
                                        _ => {
                                            ui.colored_label(
                                                ui.visuals().error_fg_color,
                                                "Error al convertir los extremos al cero de trabajo",
                                            );
                                        }
                                    }
                                } else {
                                    ui.small("Sin movimientos que transformar al origen de trabajo");
                                }
                            }
                            Err(error) => {
                                ui.colored_label(
                                    ui.visuals().warn_fg_color,
                                    format!("Origen de trabajo: {error}"),
                                );
                            }
                        }
                    }
                }
                validation
                }).inner;
                ui.separator();
                ui.horizontal(|ui| {
                    let can_accept = !running && validation.is_ok();
                    if ui.add_enabled(can_accept, egui::Button::new("Aceptar")).clicked() {
                        accept = true;
                    }
                    if ui.button("Cancelar").clicked() {
                        cancel_edit = true;
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.add_enabled(!running, egui::Button::new("Eliminar")).clicked() {
                            confirm_delete = true;
                        }
                    });
                });
                ui.allocate_ui(egui::vec2(ui.available_width(), ui.spacing().interact_size.y + 8.0), |ui| {
                    if confirm_delete && !running {
                        ui.horizontal(|ui| {
                        ui.colored_label(ui.visuals().error_fg_color, "¿Eliminar definitivamente esta operación?");
                        if ui.button("Sí, eliminar").clicked() {
                            delete_now = true;
                        }
                        if ui.button("No").clicked() {
                            confirm_delete = false;
                        }
                        });
                    }
                });
            });

        if delete_now {
            // Se elimina la operacion seleccionada, no los cambios sin confirmar.
            // No se permite borrar mientras un calculo esta en curso.
            cam.operation_deleted(index);
            self.operation_deleted(index);
            project.operations.items.remove(index);
            project.selection = match project.selection {
                crate::project::selection::Selection::Operation(i) if i == index => {
                    crate::project::selection::Selection::Operations
                }
                crate::project::selection::Selection::Operation(i) if i > index => {
                    crate::project::selection::Selection::Operation(i - 1)
                }
                other => other,
            };
            self.confirm_delete_operation = false;
            ctx.request_repaint();
            return;
        }
        if accept {
            // Aplicar una unica vez: el proyecto solo cambia al aceptar o generar.
            if let Some(op) = project.operations.items.get_mut(index) {
                let modified = op.name != draft.name
                    || op.kind != draft.kind
                    || op.area != draft.area
                    || op.tool_id != draft.tool_id
                    || op.conditions != draft.conditions;
                op.tool_number = draft.tool_number;
                if modified {
                    op.name = draft.name.clone();
                    op.kind = draft.kind.clone();
                    op.area = draft.area;
                    op.conditions = draft.conditions;
                    op.tool_id = draft.tool_id.clone();
                    if cam.results().get(&index).is_none() {
                        op.status = crate::project::operations::OperationStatus::NotCalculated;
                    }
                }
            }
            // Una sola autoridad para decidir si el resultado sigue vigente.
            cam.sync_tools(project, tool_library);
            self.editor_error.clear();
        }
        if !window_open || cancel_edit || accept {
            self.height_gizmo.cancel();
            self.area_gizmo = Default::default();
            ctx.request_repaint();
            self.editing = None;
            self.confirm_delete_operation = false;
            self.editor_draft = None;
            self.editor_error.clear();
        } else {
            self.editor_draft = Some(draft);
            if self.editor_tab != tab {
                ctx.request_repaint();
            }
            self.editor_tab = tab;
            self.confirm_delete_operation = confirm_delete;
        }
    }
}

#[cfg(test)]
mod operation_editor_tabs_tests {
    use super::*;

    #[test]
    fn rough_z_editor_selection_preserves_common_draft_fields() {
        let mut project = Project::default();
        let index = project.operations.add_new().unwrap();
        let op = &mut project.operations.items[index];
        op.tool_number = Some(7);
        op.tool_id = Some("00000000-0000-4000-8000-000000000001".into());
        op.area = OperationArea::Model;
        let mut draft = OperationEditorDraft::from_operation(op);
        draft.select_strategy(2);
        assert_eq!(draft.kind, OperationKind::RoughZ(Default::default()));
        assert_eq!(draft.conditions, default_cutting_conditions());
        assert_eq!(draft.area, OperationArea::Model);
        assert_eq!(draft.tool_number, Some(7));
        assert_eq!(draft.tool_id, op.tool_id);
        assert_eq!(draft.name, op.name);
        assert!(matches!(&op.kind, OperationKind::Placeholder));
        assert_eq!(op.conditions, CuttingConditions::default());
        assert!(draft.validate().is_ok());
        draft.select_strategy(1);
        assert!(matches!(&draft.kind, OperationKind::ParallelTest(_)));
        draft.select_strategy(0);
        assert_eq!(draft.conditions, CuttingConditions::default());
    }

    #[test]
    fn rough_z_editor_validates_parameters_and_keeps_previous_material_configurable() {
        use crate::strategies::rough_z_params::{MaterialSource, RoughZEntry, RoughZParameters};
        let mut project = Project::default();
        let index = project.operations.add_new().unwrap();
        let mut draft = OperationEditorDraft::from_operation(&project.operations.items[index]);
        draft.select_strategy(2);
        draft.kind = OperationKind::RoughZ(RoughZParameters {
            max_axial_mm: 0.0,
            ..Default::default()
        });
        assert!(draft.validate().is_err());
        draft.kind = OperationKind::RoughZ(RoughZParameters {
            entry: RoughZEntry::Helix {
                radius_mm: -1.0,
                max_drop_per_turn_mm: 0.5,
            },
            ..Default::default()
        });
        assert!(draft.validate().is_err());
        draft.kind = OperationKind::RoughZ(RoughZParameters {
            material: MaterialSource::PreviousActiveOperations,
            ..Default::default()
        });
        assert!(draft.validate().is_ok());
        draft.conditions.feed_mm_min = None;
        assert!(draft.validate().is_err());
        draft.conditions.feed_mm_min = Some(1000.0);
        assert!(draft.validate().is_ok());
    }

    #[test]
    fn approach_gizmo_belongs_only_to_strategy_tab() {
        use crate::{motion_height_gizmo::Target, project::selection::Selection};
        let mut project = Project::default();
        let index = project.operations.add_parallel_test().unwrap();
        project.selection = Selection::Operation(index);
        let mut editor = OperationEditor::default();
        editor.open_editor(index, &project);
        assert_eq!(editor.height_context(&project), None);
        editor.editor_tab = OperationEditorTab::Estrategia;
        let approach = match &editor.editor_draft.as_ref().unwrap().kind {
            OperationKind::ParallelTest(p) => p.approach_mm,
            _ => panic!("Falta estrategia paralela"),
        };
        assert_eq!(
            editor.height_context(&project),
            Some((Target::Approach(index), approach))
        );
        editor.editor_tab = OperationEditorTab::Condiciones;
        assert_eq!(editor.height_context(&project), None);
        editor.editor_tab = OperationEditorTab::Area;
        assert_eq!(editor.height_context(&project), None);
        editor.editor_tab = OperationEditorTab::Estrategia;
        editor.editor_draft.as_mut().unwrap().select_strategy(2);
        assert_eq!(editor.height_context(&project), None);
        project.selection = Selection::Operations;
        assert_eq!(
            editor.height_context(&project),
            Some((Target::Clearance, project.clearance_mm))
        );
    }

    #[test]
    fn opening_an_empty_operation_preserves_it_until_commit() {
        let mut project = Project::default();
        let index = project.operations.add_new().unwrap();
        let original = project.operations.items[index].name.clone();
        let mut panel = OperationEditor::default();
        panel.open_editor(index, &project);
        let draft = panel.editor_draft.as_mut().unwrap();
        draft.name = "Mecanizado personalizado".into();
        draft.kind = OperationKind::ParallelTest(Parameters::default());
        assert_eq!(project.operations.items[index].name, original);
        assert!(matches!(
            &project.operations.items[index].kind,
            OperationKind::Placeholder
        ));
    }

    #[test]
    fn clearing_editor_discards_draft_without_editing_project() {
        let mut project = Project::default();
        let index = project.operations.add_new().unwrap();
        let original = project.operations.items[index].name.clone();
        let mut editor = OperationEditor::default();
        editor.open_editor(index, &project);
        editor.editor_draft.as_mut().unwrap().name = "Borrador".into();
        editor.clear_source();
        assert!(editor.editing.is_none());
        assert!(editor.editor_draft.is_none());
        assert_eq!(project.operations.items[index].name, original);
    }

    #[test]
    fn opening_legacy_cutting_conditions_changes_only_the_draft() {
        let mut project = Project::default();
        let index = project.operations.add_parallel_test().unwrap();
        project.operations.items[index].conditions.feed_mm_min = None;
        project.operations.items[index].conditions.spindle_rpm = Some(8123.0);
        let draft = OperationEditorDraft::from_operation(&project.operations.items[index]);
        assert_eq!(draft.conditions.feed_mm_min, Some(1000.0));
        assert_eq!(draft.conditions.spindle_rpm, Some(8123.0));
        assert_eq!(project.operations.items[index].conditions.feed_mm_min, None);
    }

    #[test]
    fn inline_rename_syncs_open_operation_draft() {
        let mut project = Project::default();
        let index = project.operations.add_new().unwrap();
        let op = &mut project.operations.items[index];
        let mut draft = OperationEditorDraft::from_operation(op);
        draft.name = "Nombre aun sin aceptar".into();
        draft.tool_number = Some(7);
        draft.sync_source_name(&op.name);
        assert_eq!(draft.name, "Nombre aun sin aceptar");
        op.name = "Nombre confirmado desde el arbol".into();
        draft.sync_source_name(&op.name);
        assert_eq!(draft.name, op.name);
        assert_eq!(draft.source_name, op.name);
        assert_eq!(draft.tool_number, Some(7));
    }

    #[test]
    fn validates_name_and_test_strategy_parameters() {
        let mut draft = OperationEditorDraft {
            name: " ".into(),
            source_name: " ".into(),
            kind: OperationKind::Placeholder,
            area: OperationArea::default(),
            conditions: CuttingConditions::default(),
            tool_id: None,
            tool_number: None,
        };
        assert!(draft.validate().is_err());
        draft.name = "Operacion A".into();
        assert!(draft.validate().is_ok());
        draft.tool_number = Some(0);
        assert!(draft.validate().is_err());
        draft.tool_number = Some(12);
        assert!(draft.validate().is_ok());
        let p = Parameters {
            stepover: -1.0,
            ..Default::default()
        };
        draft.kind = OperationKind::ParallelTest(p);
        assert!(draft.validate().is_err());
    }
}

#[cfg(test)]
mod deletion_index_tests {
    use super::*;

    #[test]
    fn moving_operations_preserves_editor_index() {
        let mut panel = OperationEditor {
            editing: Some(2),
            ..Default::default()
        };
        panel.operation_moved(2, 0);
        assert_eq!(panel.editing, Some(0));
        panel.operation_moved(0, 2);
        assert_eq!(panel.editing, Some(2));
    }

    #[test]
    fn deletion_removes_the_entry_and_reindexes_later_operations() {
        assert_eq!(index_after_delete(0, 1), Some(0));
        assert_eq!(index_after_delete(1, 1), None);
        assert_eq!(index_after_delete(2, 1), Some(1));
        assert_eq!(index_after_delete(3, 1), Some(2));
        let mut panel = OperationEditor {
            editing: Some(3),
            ..Default::default()
        };
        let mut cam = CamSession::default();
        cam.operation_deleted(1);
        panel.operation_deleted(1);
        assert_eq!(panel.editing, Some(2));
        assert!(cam.results().is_empty());
    }
}
