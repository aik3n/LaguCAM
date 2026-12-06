//! Editor comun de operaciones CAM: borrador, ventana y controles compartidos.
use crate::{
    cam_results::index_after_delete,
    cam_session::CamSession,
    project::{
        Project,
        cam_coordinates::WorkFrame,
        operations::{AreaXY, AreaZ, OperationArea, OperationKind, default_cutting_conditions},
    },
    stl::Bounds,
    strategies::{
        parallel::{editor as parallel_editor, params::ParallelTestParameters as Parameters},
        roughing_editor,
        roughing_params::RoughingParameters,
    },
    tools::model::{ToolGeometry, ToolLibrary},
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
    Movimientos,
}

/// Editor comun de la region solicitada por la operacion, incluso sin estrategia.
fn show_area_fields(
    ui: &mut egui::Ui,
    area: &mut OperationArea,
    units: WorkUnits,
    running: bool,
    bounds: Option<Bounds>,
) {
    ui.add_enabled_ui(!running, |ui| {
        let mut limit_xy = area.xy.is_some();
        if ui
            .add_enabled(
                bounds.is_some() || limit_xy,
                egui::Checkbox::new(&mut limit_xy, "Limitar zona XY"),
            )
            .changed()
        {
            area.xy = if limit_xy {
                bounds.map(|b| AreaXY {
                    x_min: b.min[0],
                    x_max: b.max[0],
                    y_min: b.min[1],
                    y_max: b.max[1],
                })
            } else {
                None
            };
        }
        if let Some(xy) = area.xy.as_mut() {
            operation_editor_grid(ui, "operation_area_xy", |ui| {
                for (label, value) in [
                    ("X min:", &mut xy.x_min),
                    ("X max:", &mut xy.x_max),
                    ("Y min:", &mut xy.y_min),
                    ("Y max:", &mut xy.y_max),
                ] {
                    operation_editor_label(ui, label);
                    units.drag_mm_sized(ui, value, 0.1, None, 112.0);
                    ui.label(units.symbol());
                    ui.end_row();
                }
            });
            ui.small("Coordenadas del modelo transformado, no del cero CNC.");
        }
        ui.separator();
        let mut limit_z = area.z.is_some();
        if ui.checkbox(&mut limit_z, "Limitar Z").changed() {
            area.z = limit_z.then(AreaZ::default);
        }
        if let Some(z) = area.z.as_mut() {
            operation_editor_grid(ui, "operation_area_z", |ui| {
                operation_editor_label(ui, "Profundidad inicial (+):");
                units.drag_mm_sized(
                    ui,
                    &mut z.top_depth_mm,
                    0.1,
                    Some((0.0, 1_000_000.0)),
                    112.0,
                );
                ui.label(units.symbol());
                ui.end_row();
                operation_editor_label(ui, "Profundidad final (+):");
                units.drag_mm_sized(
                    ui,
                    &mut z.bottom_depth_mm,
                    0.1,
                    Some((0.01, 1_000_000.0)),
                    112.0,
                );
                ui.label(units.symbol());
                ui.end_row();
            });
            ui.small("Medidas desde la cara superior del bruto.");
            if z.top_depth_mm > 0.0 {
                ui.small(
                    "La profundidad inicial no implica que el material superior este eliminado.",
                );
            }
        }
    });
}

#[derive(Clone)]
struct OperationEditorDraft {
    name: String,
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
        if !matches!(&kind, OperationKind::Placeholder) {
            // Mantener los valores iniciales del borrador; no alterar el proyecto al abrirlo.
            conditions.feed_mm_min.get_or_insert(1000.0);
            conditions.spindle_rpm.get_or_insert(5000.0);
        }
        Self {
            name: op.name.clone(),
            kind,
            area: op.area,
            conditions,
            tool_id: op.tool_id.clone(),
            tool_number: op.tool_number,
        }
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
    editor_error: String,
    confirm_delete_operation: bool,
}

impl OperationEditor {
    pub fn open_editor(&mut self, index: usize, project: &Project) {
        if let Some(op) = project.operations.items.get(index) {
            // Solo un editor: al editar otra operacion se descarta el borrador anterior.
            self.editing = Some(index);
            self.editor_draft = Some(OperationEditorDraft::from_operation(op));
            self.editor_tab = OperationEditorTab::General;
            self.editor_error.clear();
            self.confirm_delete_operation = false;
        }
    }

    /// Remapea exclusivamente el editor; App remapea la sesion CAM.
    pub fn operation_moved(&mut self, from: usize, to: usize) {
        use crate::project::operations::remap_index_after_move as remap;
        if from == to {
            return;
        }
        self.editing = self.editing.map(|index| remap(index, from, to));
    }

    pub fn operation_deleted(&mut self, deleted: usize) {
        let previous_editor = self.editing;
        self.editing = self
            .editing
            .and_then(|index| index_after_delete(index, deleted));
        if previous_editor != self.editing {
            // Cerrar el editor si la operacion borrada estaba abierta; si
            // era una anterior, conservar el borrador de la que sigue abierta.
            if self.editing.is_none() {
                self.editor_draft = None;
                self.editor_error.clear();
            }
        }
    }

    pub(crate) fn clear_source(&mut self) {
        self.editing = None;
        self.editor_draft = None;
        self.editor_tab = OperationEditorTab::General;
        self.editor_error.clear();
        self.confirm_delete_operation = false;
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
        let title = format!("Operacion · {}", op.name);
        let mut tab = self.editor_tab;
        let model_bounds = project.model.as_ref().map(|m| m.bounds);
        let stock_bounds = project.stock.as_ref().and_then(|stock| {
            stock.max().map(|max| Bounds {
                min: stock.min,
                max,
            })
        });
        let running = cam.calculation_running();
        let units = crate::work_units::current(ctx);
        let mut accept = false;
        let mut cancel_edit = false;
        let mut delete_now = false;
        let mut confirm_delete = self.confirm_delete_operation;
        let mut window_open = true;

        egui::Window::new(title)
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
                    if ui.selectable_label(tab == OperationEditorTab::Movimientos, "Movimientos").clicked() {
                        tab = OperationEditorTab::Movimientos;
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
                                        ui.colored_label(egui::Color32::YELLOW, "Nombre obligatorio");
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
                                        if matches!(&draft.kind, OperationKind::Roughing(_))
                                            && !matches!(&tool.geometry, ToolGeometry::Flat { .. })
                                        {
                                            ui.colored_label(egui::Color32::YELLOW,
                                                "Desbaste: selecciona una fresa plana.");
                                        }
                                        if cam.geometry_step_mm().is_none() && !matches!(&tool.geometry,
                                            crate::tools::model::ToolGeometry::BallNose { .. }
                                            | crate::tools::model::ToolGeometry::Flat { .. }
                                            | crate::tools::model::ToolGeometry::BullNose { .. }) {
                                            ui.small("Esta geometria requiere el motor Z-grid.");
                                        }
                                    } else {
                                        ui.colored_label(egui::Color32::YELLOW,
                                            "La fresa asignada no existe en la biblioteca.");
                                    }
                                }
                            }
                            OperationEditorTab::Estrategia => {
                                ui.heading("Estrategia de mecanizado");
                                let previous = match &draft.kind {
                                    OperationKind::Placeholder => 0,
                                    OperationKind::ParallelTest(_) => 1,
                                    OperationKind::Roughing(_) => 2,
                                };
                                let mut selected = previous;
                                ui.add_enabled_ui(!running, |ui| {
                                    operation_editor_grid(ui, "editor_strategy_select", |ui| {
                                        operation_editor_label(ui, "Estrategia:");
                                        egui::ComboBox::from_id_salt("operation_editor_strategy")
                                            .width(240.0)
                                            .selected_text(match previous {
                                                1 => "Acabado paralelo - TEST",
                                                2 => "Desbaste por niveles Z",
                                                _ => "Sin seleccionar",
                                            })
                                            .show_ui(ui, |ui| {
                                                ui.selectable_value(&mut selected, 0, "Sin seleccionar");
                                                ui.selectable_value(&mut selected, 1, "Acabado paralelo - TEST");
                                                ui.selectable_value(&mut selected, 2, "Desbaste por niveles Z");
                                            });
                                        ui.label("");
                                        ui.end_row();
                                    });
                                });
                                if selected != previous {
                                    draft.kind = match selected {
                                        1 => OperationKind::ParallelTest(Parameters::default()),
                                        2 => OperationKind::Roughing(RoughingParameters::default()),
                                        _ => OperationKind::Placeholder,
                                    };
                                    // No reiniciar el area al cambiar de algoritmo. El primer
                                    // desbaste necesita un limite Z: conservar el inicial de 5 mm.
                                    if selected == 2 && draft.area.z.is_none() {
                                        draft.area.z = Some(AreaZ::default());
                                    }
                                    draft.conditions = if selected == 0 {
                                        CuttingConditions::default()
                                    } else {
                                        default_cutting_conditions()
                                    };
                                }
                                match &mut draft.kind {
                                    OperationKind::ParallelTest(p) => parallel_editor::show_strategy_fields(
                                        ui, p, units, running, cam.geometry_step_mm(),
                                    ),
                                    OperationKind::Roughing(p) => roughing_editor::show_strategy_fields(
                                        ui, p, units, running, cam.geometry_step_mm(),
                                    ),
                                    OperationKind::Placeholder => {
                                        ui.small("Selecciona una estrategia para acceder a sus parametros.");
                                    }
                                }
                            }
                            OperationEditorTab::Area => {
                                ui.heading("Area de mecanizado");
                                let bounds = if matches!(&draft.kind, OperationKind::Roughing(_)) {
                                    stock_bounds.or(model_bounds)
                                } else {
                                    model_bounds.or(stock_bounds)
                                };
                                show_area_fields(ui, &mut draft.area, units, running, bounds);
                                if draft.area.xy.is_none() {
                                    ui.small(match &draft.kind {
                                        OperationKind::Roughing(_) => "XY: bruto completo.",
                                        OperationKind::ParallelTest(_) => "XY: rectangulo completo del STL.",
                                        OperationKind::Placeholder => "XY: extension completa segun estrategia.",
                                    });
                                }
                            }
                            OperationEditorTab::Condiciones => {
                                ui.heading("Condiciones de corte");
                                if !matches!(&draft.kind, OperationKind::Placeholder) {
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
                                            ui.colored_label(egui::Color32::YELLOW, "F debe ser positivo");
                                        }
                                        if draft.conditions.spindle_rpm.is_some_and(|s| !s.is_finite() || s <= 0.0 || s > 1_000_000.0) {
                                            ui.colored_label(egui::Color32::YELLOW, "S debe ser positivo");
                                        }
                                    });
                                } else {
                                    ui.small("Selecciona una estrategia para configurar F y S.");
                                }
                            }
                            OperationEditorTab::Movimientos => {
                                ui.heading("Movimientos");
                                match &mut draft.kind {
                                    OperationKind::ParallelTest(p) => parallel_editor::show_motion_fields(
                                        ui, p, units, running, project.clearance_mm,
                                    ),
                                    OperationKind::Roughing(p) => roughing_editor::show_motion_fields(
                                        ui, p, units, running, project.clearance_mm,
                                    ),
                                    OperationKind::Placeholder => {
                                        ui.small("Selecciona una estrategia para configurar las alturas.");
                                    }
                                }
                            }
                        }
                ui.separator();
                let validation = draft.validate()
                    .and_then(|()| draft.kind.validate_with_clearance(project.clearance_mm))
                    .and_then(|()| validate_strategy_tool(&draft, tool_library));
                if let Err(error) = &validation {
                    ui.colored_label(egui::Color32::YELLOW, error.as_str());
                }
                let area_support = draft.kind.validate_area_for_calculation(draft.area);
                if validation.is_ok() {
                    if let Err(error) = &area_support {
                        ui.colored_label(egui::Color32::YELLOW, error.as_str());
                    }
                }
                match &draft.kind {
                    OperationKind::ParallelTest(p) => parallel_editor::show_estimate(
                        ui, p, draft.area.xy, project, draft.tool_id.as_deref(), tool_library, cam, validation.is_ok() && area_support.is_ok(),
                    ),
                    OperationKind::Roughing(_) => {}
                    OperationKind::Placeholder => {
                        if validation.is_ok() {
                            ui.small("Una operacion sin estrategia no puede generar.");
                        }
                    }
                }
                if !self.editor_error.is_empty() {
                    ui.colored_label(egui::Color32::LIGHT_RED, &self.editor_error);
                }
                let message = cam.calculation_message();
                if !running && !message.is_empty() && !message.starts_with("ERROR") {
                    ui.small(message);
                }
                if let Some(result) = cam.results().get(&index) {
                                        let f = result.conditions.feed_mm_min
                        .map(|n| units.feed(n, 3))
                        .unwrap_or_else(|| "sin definir".into());
                    let s = result.conditions.spindle_rpm
                        .map(|n| format!("{n:.3} rpm"))
                        .unwrap_or_else(|| "sin definir".into());
                                        ui.small(format!("Condiciones de la ultima generacion: F={f}; S={s}; visualizacion: {}", units.symbol()));
                    if result.conditions.require_configured().is_err() {
                        ui.small("F/S pendientes: la previsualizacion funciona, pero el futuro postprocesado necesitara ambos valores.");
                    }
                }
                // No dependemos del mensaje global de la ultima operacion:
                // cada resultado lleva su propio informe, invalidado con el resultado.
                if let Some(result) = cam.results().get(&index) {
                    let report = &result.validation;
                    ui.separator();
                    let color = if !report.is_structurally_valid() {
                        egui::Color32::LIGHT_RED
                    } else if report.cutting_moves == 0 {
                        egui::Color32::YELLOW
                    } else {
                        egui::Color32::LIGHT_GREEN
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
                            Severity::Error => egui::Color32::LIGHT_RED,
                            Severity::Warning => egui::Color32::YELLOW,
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
                                                egui::Color32::LIGHT_RED,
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
                                    egui::Color32::YELLOW,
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
                        ui.colored_label(egui::Color32::LIGHT_RED, "¿Eliminar definitivamente esta operación?");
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
                    cam.operation_changed(index, op);
                }
            }
            self.editor_error.clear();
        }
        if !window_open || cancel_edit || accept {
            self.editing = None;
            self.confirm_delete_operation = false;
            self.editor_draft = None;
            self.editor_error.clear();
        } else {
            self.editor_draft = Some(draft);
            self.editor_tab = tab;
            self.confirm_delete_operation = confirm_delete;
        }
    }
}

/// Restricciones de herramienta propias de la estrategia; la sesion CAM vuelve a comprobarlas.
fn validate_strategy_tool(
    draft: &OperationEditorDraft,
    library: &ToolLibrary,
) -> Result<(), String> {
    if matches!(&draft.kind, OperationKind::Roughing(_)) {
        let id = draft
            .tool_id
            .as_deref()
            .ok_or("Selecciona una fresa plana de la biblioteca")?;
        let tool = library
            .get(id)
            .ok_or("La herramienta seleccionada ya no existe")?;
        if !matches!(&tool.geometry, ToolGeometry::Flat { .. }) {
            return Err("El desbaste por niveles Z requiere una fresa plana".into());
        }
    }
    Ok(())
}

#[cfg(test)]
mod operation_editor_tabs_tests {
    use super::*;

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
    fn roughing_draft_requires_flat_tool_and_valid_parameters() {
        let draft = OperationEditorDraft {
            name: "Desbaste".into(),
            kind: OperationKind::Roughing(RoughingParameters::default()),
            area: OperationArea {
                xy: None,
                z: Some(AreaZ::default()),
            },
            conditions: default_cutting_conditions(),
            tool_id: None,
            tool_number: Some(1),
        };
        assert!(draft.validate().is_ok());
        assert!(validate_strategy_tool(&draft, &ToolLibrary::default()).is_err());
        let invalid = OperationEditorDraft {
            kind: OperationKind::Roughing(RoughingParameters {
                stepdown: 0.0,
                ..Default::default()
            }),
            ..draft
        };
        assert!(invalid.validate().is_err());
    }

    #[test]
    fn validates_name_and_test_strategy_parameters() {
        let mut draft = OperationEditorDraft {
            name: " ".into(),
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
