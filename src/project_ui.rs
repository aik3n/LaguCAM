//! UI only: editable properties commit atomically after data-level validation.
use crate::project::{
    Project,
    display::{StockColor, StockMode},
    operations::{OperationKind, OperationStatus},
    origin::{OriginPoint, OriginReference},
    selection::Selection,
};
use eframe::egui;

#[derive(Clone, Copy)]
enum TreeIcon {
    Project,
    Model,
    Stock,
    Workspace,
    Obstacle,
    Origin,
    Operations,
    Operation,
}

fn paint_tree_icon(ui: &egui::Ui, rect: egui::Rect, icon: TreeIcon, header: bool, selected: bool) {
    let center = if header {
        // La cabecera coloca el icono en un rectangulo propio, sin espacios de texto.
        rect.center()
    } else {
        egui::pos2(rect.left() + 9.0, rect.center().y)
    };
    // Identidad de cada nodo, independiente del estado de seleccion y del CAM.
    // En tema claro sin seleccionar se usan tonos mas oscuros para el contraste.
    let (bright, dark) = match icon {
        TreeIcon::Project => ([240, 190, 75], [135, 94, 15]),
        TreeIcon::Model => ([185, 157, 250], [115, 67, 170]),
        TreeIcon::Stock => ([230, 160, 70], [148, 87, 17]),
        TreeIcon::Origin => ([75, 210, 115], [20, 120, 55]),
        TreeIcon::Workspace => ([90, 165, 255], [29, 101, 200]),
        TreeIcon::Obstacle => ([245, 100, 100], [182, 38, 38]),
        TreeIcon::Operations => ([65, 205, 200], [12, 118, 117]),
        TreeIcon::Operation => ([65, 205, 200], [12, 118, 117]),
    };
    let [r, g, b] = if ui.visuals().dark_mode || selected {
        bright
    } else {
        dark
    };
    let color = egui::Color32::from_rgb(r, g, b);
    let glyph = match icon {
        TreeIcon::Project => crate::icons::FOLDER,
        TreeIcon::Model => crate::icons::BOX,
        TreeIcon::Stock => crate::icons::STOCK,
        TreeIcon::Workspace => crate::icons::BOX,
        TreeIcon::Obstacle => crate::icons::BOX,
        TreeIcon::Origin => crate::icons::ORIGIN,
        TreeIcon::Operations => crate::icons::LIST,
        TreeIcon::Operation => crate::icons::ROUTE,
    };
    crate::icons::paint(ui, center, glyph, color, 14.0);
}

fn icon_selectable_label(
    ui: &mut egui::Ui,
    selected: bool,
    label: &str,
    icon: TreeIcon,
) -> egui::Response {
    // El icono va dentro del mismo widget seleccionable: conserva hitbox y doble clic.
    let response = ui.selectable_label(selected, format!("     {label}"));
    paint_tree_icon(ui, response.rect, icon, false, selected);
    response
}
// Cabeceras: 16 puntos de ancho para el icono de 12 puntos.
// El dibujo deja 2 puntos libres dentro del rectangulo por la derecha:
// 6 puntos de espaciado de egui + 2 internos = 8 puntos visuales.
// El espaciado no depende de la fuente, del tema ni de espacios en el texto.
fn tree_header_label(ui: &mut egui::Ui, icon: TreeIcon, title: &str) -> bool {
    ui.spacing_mut().item_spacing.x = 6.0;
    let height = ui.spacing().interact_size.y;
    let (icon_rect, icon_response) =
        ui.allocate_exact_size(egui::vec2(16.0, height), egui::Sense::click());
    paint_tree_icon(ui, icon_rect, icon, true, false);
    let title_response = ui.add(
        egui::Label::new(egui::RichText::new(title).text_style(egui::TextStyle::Button))
            .sense(egui::Sense::click()),
    );
    icon_response.clicked() || title_response.clicked()
}

/// Solo la lista de operaciones acepta este tipo de arrastre.
#[derive(Clone, Copy)]
struct OperationDrag(usize);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OperationCommand {
    Calculate(usize),
    CalculateAll,
    GenerateAllNc,
    SimulateAll,
    GenerateNc(usize),
    Simulate(usize),
}

impl OperationCommand {
    pub fn index(self) -> Option<usize> {
        match self {
            Self::Calculate(index) | Self::GenerateNc(index) | Self::Simulate(index) => Some(index),
            Self::CalculateAll | Self::GenerateAllNc | Self::SimulateAll => None,
        }
    }

    pub fn with_index(self, index: usize) -> Self {
        match self {
            Self::Calculate(_) => Self::Calculate(index),
            Self::CalculateAll => Self::CalculateAll,
            Self::GenerateAllNc => Self::GenerateAllNc,
            Self::SimulateAll => Self::SimulateAll,
            Self::GenerateNc(_) => Self::GenerateNc(index),
            Self::Simulate(_) => Self::Simulate(index),
        }
    }
}

/// Acciones del arbol. No se vuelve a pedir la operacion al generar NC.
pub fn operation_commands(
    ui: &mut egui::Ui,
    project: &Project,
    simulation_open: bool,
) -> Option<OperationCommand> {
    if project.selection == Selection::Operations {
        let active = project
            .operations
            .items
            .iter()
            .filter(|op| op.active)
            .count();
        let mut command = None;
        ui.separator();
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(active > 0, egui::Button::new("Calcular trayectoria"))
                .on_hover_text("Calcular operaciones activas en el orden del arbol")
                .clicked()
            {
                command = Some(OperationCommand::CalculateAll);
            }
            if ui
                .add_enabled(active > 0, egui::Button::new("Generar NC"))
                .on_hover_text("Generar un programa NC con las operaciones activas")
                .clicked()
            {
                command = Some(OperationCommand::GenerateAllNc);
            }
            if ui
                .add_enabled(active > 0 && !simulation_open, egui::Button::new("Calcular material"))
                .on_hover_text("Calcular el material final acumulado de las operaciones activas sin abrir el simulador")
                .clicked()
            {
                command = Some(OperationCommand::SimulateAll);
            }
        });
        if active == 0 {
            ui.small("No hay operaciones activas.");
        } else {
            ui.small("Se reutilizan trayectorias vigentes. Las pendientes se calculan una a una; los errores no impiden continuar con las siguientes.");
        }
        return command;
    }
    let Selection::Operation(index) = project.selection else {
        return None;
    };
    let op = project.operations.items.get(index)?;
    let configured = !matches!(op.kind, OperationKind::Placeholder);
    let mut command = None;
    ui.separator();
    ui.horizontal_wrapped(|ui| {
        if ui
            .add_enabled(configured, egui::Button::new("Calcular trayectoria"))
            .clicked()
        {
            command = Some(OperationCommand::Calculate(index));
        }
        if ui
            .add_enabled(configured, egui::Button::new("Generar NC"))
            .clicked()
        {
            command = Some(OperationCommand::GenerateNc(index));
        }
        if ui
            .add_enabled(
                configured && !simulation_open,
                egui::Button::new("Calcular material"),
            )
            .clicked()
        {
            command = Some(OperationCommand::Simulate(index));
        }
    });
    if !configured {
        ui.small("Define primero una estrategia en el editor de la operacion.");
    }
    command
}

#[derive(Clone, Copy)]
pub enum OperationEditorRequest {
    Edit(usize),
    Delete(usize),
}

#[derive(Default)]
pub struct OperationTreeActions {
    pub edit: Option<OperationEditorRequest>,
    pub open_simulator: bool,
    pub report: Option<usize>,
    pub move_operation: Option<(usize, usize)>,
}

// Una copia es una operacion nueva al final de la lista, nunca un resultado CAM.
fn duplicate_operation(project: &mut Project, index: usize) -> Option<usize> {
    if project.operations.items.len() >= 32 {
        return None;
    }
    let mut copy = project.operations.items.get(index)?.clone();
    let base = format!("{} (copia)", copy.name);
    copy.name = base.clone();
    let mut serial = 2;
    while project
        .operations
        .items
        .iter()
        .any(|op| op.name == copy.name)
    {
        copy.name = format!("{base} {serial}");
        serial += 1;
    }
    // Evitar incorporar inadvertidamente otro mecanizado al conjunto activo.
    copy.active = false;
    copy.status = OperationStatus::NotCalculated;
    copy.toolpath_id = None;
    let index = project.operations.items.len();
    project.operations.items.push(copy);
    Some(index)
}

pub fn tree(ui: &mut egui::Ui, project: &mut Project) -> OperationTreeActions {
    let mut actions = OperationTreeActions::default();
    ui.separator();
    ui.vertical(|ui| {
        // Se mantiene el ID anterior para conservar el estado abierto/cerrado.
        let root_id = ui.make_persistent_id("       LaguCAM");
        let mut root_clicked = false;
        let mut root_header = egui::collapsing_header::CollapsingState::load_with_default_open(
            ui.ctx(),
            root_id,
            true,
        )
        .show_header(ui, |ui| {
            root_clicked = tree_header_label(ui, TreeIcon::Project, "LaguCAM");
        });
        if root_clicked {
            root_header.toggle();
        }
        root_header.body(|ui| {
            let name = project
                .model
                .as_ref()
                .map_or("(sin STL)", |m| m.name.as_str());
            if icon_selectable_label(
                ui,
                project.selection == Selection::Model,
                &format!("Modelo STL · {name}"),
                TreeIcon::Model,
            )
            .clicked()
            {
                project.selection = Selection::Model;
            }
            if icon_selectable_label(
                ui,
                project.selection == Selection::Stock,
                "Bruto",
                TreeIcon::Stock,
            )
            .clicked()
            {
                project.selection = Selection::Stock;
            }
            if icon_selectable_label(
                ui,
                project.selection == Selection::Origin,
                "Origen CNC",
                TreeIcon::Origin,
            )
            .clicked()
            {
                project.selection = Selection::Origin;
            }
            let workspace_id = ui.make_persistent_id("lagucam_workspace_group");
            let workspace_state = egui::collapsing_header::CollapsingState::load_with_default_open(
                ui.ctx(), workspace_id, true,
            );
            let workspace_header = workspace_state.show_header(ui, |ui| {
                let response = icon_selectable_label(
                    ui,
                    project.selection == Selection::Workspace,
                    "Área de trabajo",
                    TreeIcon::Workspace,
                );
                if response.clicked() {
                    project.selection = Selection::Workspace;
                }
                response.context_menu(|ui| {
                    if ui.button("Crear obstáculo").clicked() {
                        create_obstacle(project);
                        ui.close();
                    }
                });
            });
            workspace_header.body(|ui| {
                let mut duplicate = None;
                let mut delete = None;
                for (i, obstacle) in project.obstacles.iter_mut().enumerate() {
                    ui.push_id(&obstacle.id, |ui| {
                        ui.horizontal(|ui| {
                            let tip = if obstacle.active {
                                "Desactivar obstáculo para la futura comprobación CAM"
                            } else {
                                "Activar obstáculo para la futura comprobación CAM"
                            };
                            ui.checkbox(&mut obstacle.active, "").on_hover_text(tip);
                            if crate::icons::visibility_button(ui, obstacle.visible).clicked() {
                                obstacle.visible = !obstacle.visible;
                            }
                            let response = icon_selectable_label(
                                ui,
                                project.selection == Selection::Obstacle(i),
                                &obstacle.name,
                                TreeIcon::Obstacle,
                            );
                            if response.clicked() {
                                project.selection = Selection::Obstacle(i);
                            }
                            response.context_menu(|ui| {
                                if ui.button("Propiedades").clicked() {
                                    project.selection = Selection::Obstacle(i);
                                    ui.close();
                                }
                                if ui.button("Duplicar").clicked() {
                                    duplicate = Some(i);
                                    ui.close();
                                }
                                if ui.button("Eliminar").clicked() {
                                    delete = Some(i);
                                    ui.close();
                                }
                            });
                        });
                    });
                }
                if let Some(i) = delete {
                    project.obstacles.remove(i);
                    project.selection = match project.selection {
                        Selection::Obstacle(j) if j == i => Selection::Workspace,
                        Selection::Obstacle(j) if j > i => Selection::Obstacle(j - 1),
                        other => other,
                    };
                } else if let Some(i) = duplicate {
                    let copy = project.obstacles[i].duplicate();
                    project.obstacles.push(copy);
                    project.selection = Selection::Obstacle(project.obstacles.len() - 1);
                }
            });
            ui.vertical(|ui| {
                let group_id = ui.make_persistent_id("       Operaciones");
                let mut group_selected = false;
                let group_header =
                    egui::collapsing_header::CollapsingState::load_with_default_open(
                        ui.ctx(),
                        group_id,
                        false,
                    )
                    .show_header(ui, |ui| {
                        let response = icon_selectable_label(
                            ui,
                            project.selection == Selection::Operations,
                            "Operaciones",
                            TreeIcon::Operations,
                        );
                        group_selected = response.clicked();
                        response.context_menu(|ui| {
                            if ui.add_enabled(
                                project.model.is_some() && project.operations.items.len() < 32,
                                egui::Button::new("Crear operación"),
                            ).clicked() && let Ok(index) = project.operations.add_new() {
                                project.selection = Selection::Operation(index);
                                actions.edit = Some(OperationEditorRequest::Edit(index));
                                ui.close();
                            }
                            ui.separator();
                            if ui.button("Simulador").clicked() {
                                project.selection = Selection::Operations;
                                actions.open_simulator = true;
                                ui.close();
                            }
                        });
                    });
                if group_selected {
                    project.selection = Selection::Operations;
                }
                group_header.body(|ui| {
                    if project.operations.items.is_empty() {
                        ui.label("(vacía)");
                    }
                    let can_duplicate = project.model.is_some() && project.operations.items.len() < 32;
                    let mut duplicate = None;
                    for (i, op) in project.operations.items.iter_mut().enumerate() {
                        let row = egui::Frame::NONE.show(ui, |ui| {
                            ui.horizontal(|ui| {
                                let tip = if op.active {
                                    "Desactivar operacion en el mecanizado conjunto"
                                } else {
                                    "Activar operacion en el mecanizado conjunto"
                                };
                                ui.checkbox(&mut op.active, "").on_hover_text(tip);
                                if crate::icons::visibility_button(ui, op.visible).clicked() {
                                    op.visible = !op.visible;
                                }
                                ui.dnd_drag_source(
                                    ui.make_persistent_id(("operation_reorder", i)),
                                    OperationDrag(i),
                                    |ui| {
                                        // El propio icono de operacion es el controlador de arrastre.
                                        let (icon_rect, _) = ui.allocate_exact_size(
                                            egui::vec2(22.0, ui.spacing().interact_size.y),
                                            egui::Sense::hover(),
                                        );
                                        let selected = project.selection == Selection::Operation(i);
                                        paint_tree_icon(
                                            ui,
                                            icon_rect,
                                            TreeIcon::Operation,
                                            false,
                                            selected,
                                        );
                                    },
                                );
                                let display_name = match op.tool_number {
                                    Some(number) => format!("{}  T{number}", op.name),
                                    None => op.name.clone(),
                                };
                                let response = ui.selectable_label(
                                    project.selection == Selection::Operation(i),
                                    &display_name,
                                );
                                if response.clicked() {
                                    project.selection = Selection::Operation(i);
                                }
                                if response.double_clicked() {
                                    actions.edit = Some(OperationEditorRequest::Edit(i));
                                }
                                response.context_menu(|ui| {
                                    if ui.button("Propiedades").clicked() {
                                        project.selection = Selection::Operation(i);
                                        actions.edit = Some(OperationEditorRequest::Edit(i));
                                        ui.close();
                                    }
                                    if ui.add_enabled(can_duplicate, egui::Button::new("Duplicar")).clicked() {
                                        duplicate = Some(i);
                                        ui.close();
                                    }
                                    if ui.button("Eliminar").clicked() {
                                        actions.edit = Some(OperationEditorRequest::Delete(i));
                                        ui.close();
                                    }
                                    ui.separator();
                                    if ui.button("Simulador").clicked() {
                                        project.selection = Selection::Operation(i);
                                        actions.open_simulator = true;
                                        ui.close();
                                    }
                                    if ui.add_enabled(
                                        matches!(op.status, crate::project::operations::OperationStatus::Ready | crate::project::operations::OperationStatus::Error),
                                        egui::Button::new("Ver resumen de calculo"),
                                    ).clicked() {
                                        actions.report = Some(i);
                                        ui.close();
                                    }
                                });
                            });
                        });
                        if let Some(source) = row.response.dnd_hover_payload::<OperationDrag>()
                            && source.0 != i
                        {
                            let rect = row.response.rect;
                            let gap = ui.spacing().item_spacing.y;
                            let y = if source.0 < i {
                                rect.bottom() + gap * 0.5
                            } else {
                                rect.top() - gap * 0.5
                            };
                            ui.painter().line_segment(
                                [
                                    egui::pos2(rect.left() + 3.0, y),
                                    egui::pos2(ui.max_rect().right() - 3.0, y),
                                ],
                                egui::Stroke::new(2.0, ui.visuals().selection.stroke.color),
                            );
                        }
                        if let Some(source) = row.response.dnd_release_payload::<OperationDrag>()
                            && source.0 != i
                        {
                            actions.move_operation = Some((source.0, i));
                        }
                    }
                    if let Some(source) = duplicate
                        && let Some(index) = duplicate_operation(project, source)
                    {
                        project.selection = Selection::Operation(index);
                    }
                });
            });
        });
    });
    actions
}

#[cfg(test)]
mod operation_tree_tests {
    use super::*;

    #[test]
    fn duplicate_is_new_inactive_operation_without_calculated_result() {
        let mut project = Project::default();
        let index = project.operations.add_new().unwrap();
        let original = &mut project.operations.items[index];
        original.name = "Desbaste".into();
        original.active = true;
        original.visible = false;
        original.status = OperationStatus::Ready;
        original.toolpath_id = Some(42);
        original.tool_number = Some(3);
        let original = original.clone();
        let copy_index = duplicate_operation(&mut project, index).unwrap();
        assert_eq!(copy_index, 1);
        let copy = &project.operations.items[copy_index];
        assert_eq!(copy.name, "Desbaste (copia)");
        assert_eq!(copy.kind, original.kind);
        assert_eq!(copy.area, original.area);
        assert_eq!(copy.conditions, original.conditions);
        assert_eq!(copy.tool_id, original.tool_id);
        assert_eq!(copy.tool_number, original.tool_number);
        assert_eq!(copy.visible, original.visible);
        assert!(!copy.active);
        assert_eq!(copy.status, OperationStatus::NotCalculated);
        assert_eq!(copy.toolpath_id, None);
        assert_eq!(project.operations.items[index].toolpath_id, Some(42));
        assert!(project.operations.items[index].active);
        let next = duplicate_operation(&mut project, index).unwrap();
        assert_ne!(
            project.operations.items[next].name,
            project.operations.items[copy_index].name
        );
        assert!(duplicate_operation(&mut project, usize::MAX).is_none());
        while project.operations.items.len() < 32 {
            project.operations.add_new().unwrap();
        }
        assert!(duplicate_operation(&mut project, index).is_none());
    }
}

pub fn properties(ui: &mut egui::Ui, project: &mut Project, error: &mut String) -> bool {
    let units = crate::work_units::current(ui.ctx());
    let mut open_model = false;
    match project.selection {
        Selection::Model => {
            if let Some(model) = &project.model {
                ui.label(format!("Archivo: {}", model.name));
                ui.label(format!("Triángulos: {}", model.triangles));
                ui.label(format!("Tamaño STL: {} bytes", model.size_bytes));
                ui.label(format!(
                    "Dimensiones fisicas del modelo ({}):",
                    units.symbol()
                ));
                for (i, axis) in ["X", "Y", "Z"].iter().enumerate() {
                    ui.label(format!(
                        "{axis}: {:.6} .. {:.6} ({:.6} {})",
                        units.display(model.bounds.min[i]),
                        units.display(model.bounds.max[i]),
                        units.display(model.bounds.max[i] - model.bounds.min[i]),
                        units.symbol(),
                    ));
                }
                ui.horizontal(|ui| {
                    ui.label("Color del modelo STL");
                    ui.color_edit_button_srgb(&mut project.model_color);
                });
                ui.small("STL original sin modificar; geometria y CAM expresados en mm.");
                ui.separator();
                ui.heading("Transformacion del modelo");
                let id = ui.make_persistent_id((
                    "lagucam_model_transform_draft",
                    &model.name,
                    model.triangles,
                    model.size_bytes,
                ));
                let mut candidate = ui
                    .ctx()
                    .data_mut(|data| {
                        data.get_temp::<crate::project::model_transform::ModelTransform>(id)
                    })
                    .unwrap_or(project.model_transform);
                ui.label("Unidades del STL importado");
                let mut changed = false;
                egui::ComboBox::from_id_salt("unidad_stl_de_origen")
                    .selected_text(match candidate.source_unit {
                        crate::project::model_transform::StlSourceUnit::Millimeters => {
                            "Milimetros (mm)"
                        }
                        crate::project::model_transform::StlSourceUnit::Inches => "Pulgadas (inch)",
                    })
                    .show_ui(ui, |ui| {
                        use crate::project::model_transform::StlSourceUnit;
                        changed |= ui
                            .selectable_value(
                                &mut candidate.source_unit,
                                StlSourceUnit::Millimeters,
                                "Milimetros (mm)",
                            )
                            .changed();
                        changed |= ui
                            .selectable_value(
                                &mut candidate.source_unit,
                                StlSourceUnit::Inches,
                                "Pulgadas (inch)",
                            )
                            .changed();
                    });
                ui.separator();
                ui.label("Escala (factor adicional sin unidades)");
                let uniform_id = id.with("uniform");
                let mut uniform = ui
                    .ctx()
                    .data_mut(|data| data.get_temp::<bool>(uniform_id))
                    .unwrap_or(true);
                if ui
                    .checkbox(&mut uniform, "Mantener proporciones XYZ")
                    .changed()
                {
                    ui.ctx()
                        .data_mut(|data| data.insert_temp(uniform_id, uniform));
                    if uniform {
                        candidate.scale_xyz = [candidate.scale_xyz[0]; 3];
                        changed = true;
                    }
                }
                if uniform {
                    let mut factor = candidate.scale_xyz[0];
                    if ui
                        .add(
                            egui::DragValue::new(&mut factor)
                                .speed(0.01)
                                .range(0.000001..=1000000.0)
                                .prefix("XYZ: "),
                        )
                        .changed()
                    {
                        candidate.scale_xyz = [factor; 3];
                        changed = true;
                    }
                } else {
                    changed |= vector(ui, &mut candidate.scale_xyz);
                }
                ui.separator();
                ui.label("Rotacion XYZ (grados; Rz · Ry · Rx)");
                changed |= vector(ui, &mut candidate.rotation_degrees);
                ui.label(format!("Desplazamiento XYZ ({})", units.symbol()));
                changed |= vector_length(ui, &mut candidate.translation_mm, units);
                egui::ComboBox::from_label("Pivote de la transformacion")
                    .selected_text(match candidate.pivot {
                        crate::project::model_transform::ModelPivot::StlOrigin => "Origen del STL",
                        crate::project::model_transform::ModelPivot::BoundsCenter => {
                            "Centro del modelo original"
                        }
                    })
                    .show_ui(ui, |ui| {
                        use crate::project::model_transform::ModelPivot;
                        changed |= ui
                            .selectable_value(
                                &mut candidate.pivot,
                                ModelPivot::StlOrigin,
                                "Origen del STL",
                            )
                            .changed();
                        changed |= ui
                            .selectable_value(
                                &mut candidate.pivot,
                                ModelPivot::BoundsCenter,
                                "Centro del modelo original",
                            )
                            .changed();
                    });
                if changed {
                    ui.ctx().data_mut(|data| data.insert_temp(id, candidate));
                }
                if let Err(message) = candidate.validate() {
                    ui.colored_label(egui::Color32::LIGHT_RED, message);
                }
                ui.horizontal(|ui| {
                    if ui.button("Restablecer valores").clicked() {
                        candidate = Default::default();
                        ui.ctx().data_mut(|data| data.insert_temp(id, candidate));
                    }
                    if ui
                        .add_enabled(
                            candidate != project.model_transform,
                            egui::Button::new("Aplicar transformacion al modelo"),
                        )
                        .clicked()
                    {
                        match project.set_model_transform(candidate) {
                            Ok(()) => {
                                error.clear();
                                ui.ctx().data_mut(|data| data.insert_temp(id, candidate));
                            }
                            Err(message) => *error = message,
                        }
                    }
                });
                ui.small("Aplicar reajusta el bruto, elimina las areas XY antiguas e invalida CAM; revisa el cero CNC.");
                ui.small("La unidad de trabajo de la interfaz se configurara independientemente en Opciones.");
            } else {
                ui.label("Abre un modelo para iniciar el proyecto.");
                if ui.button("Abrir modelo…").clicked() {
                    open_model = true;
                }
            }
        }
        Selection::Stock => {
            if let Some(stock) = &mut project.stock {
                ui.checkbox(&mut stock.visible, "Mostrar bruto");
                ui.label("Representación visual");
                egui::ComboBox::from_label("Modo")
                    .selected_text(project.stock_display.mode.label())
                    .show_ui(ui, |ui| {
                        for mode in StockMode::ALL {
                            ui.selectable_value(
                                &mut project.stock_display.mode,
                                mode,
                                mode.label(),
                            );
                        }
                    });
                egui::ComboBox::from_label("Color")
                    .selected_text(project.stock_display.color.label())
                    .show_ui(ui, |ui| {
                        for color in StockColor::ALL {
                            ui.selectable_value(
                                &mut project.stock_display.color,
                                color,
                                color.label(),
                            );
                        }
                    });
                ui.add_enabled(
                    project.stock_display.mode.has_faces(),
                    egui::Slider::new(&mut project.stock_display.opacity_percent, 0..=100)
                        .text("Opacidad (%)"),
                );
                let mut candidate = stock.clone();
                ui.label(format!(
                    "Posición de esquina mínima (modelo, {})",
                    units.symbol()
                ));
                let pos_changed = vector_length(ui, &mut candidate.min, units);
                ui.label(format!("Dimensiones del bruto ({})", units.symbol()));
                let size_changed = vector_length(ui, &mut candidate.size, units);
                if pos_changed || size_changed {
                    match candidate.validate() {
                        Ok(()) => {
                            *stock = candidate;
                            error.clear();
                        }
                        Err(message) => *error = message.into(),
                    }
                }
                if let Some(model) = &project.model {
                    ui.separator();
                    ui.label("Material extra respecto a cada cara del STL");
                    ui.small(format!(
                        "Orden: X-, X+, Y-, Y+, Z-, Z+. Unidades de trabajo: {}.",
                        units.symbol()
                    ));
                    match stock.extras_from_bounds(&model.bounds) {
                        Ok(mut extras) => {
                            if extras.iter().any(|extra| *extra < 0.0) {
                                ui.colored_label(
                                    egui::Color32::YELLOW,
                                    "El bruto manual no contiene completamente el STL. Ajusta sus límites antes de usar extras.",
                                );
                            }
                            let mut changed = false;
                            for (axis, label) in ["X", "Y", "Z"].iter().enumerate() {
                                ui.horizontal(|ui| {
                                    ui.label(format!("{label}-"));
                                    changed |= units
                                        .drag_mm(
                                            ui,
                                            &mut extras[2 * axis],
                                            0.1,
                                            Some((0.0, f64::MAX)),
                                        )
                                        .changed();
                                    ui.label(format!("{label}+"));
                                    changed |= units
                                        .drag_mm(
                                            ui,
                                            &mut extras[2 * axis + 1],
                                            0.1,
                                            Some((0.0, f64::MAX)),
                                        )
                                        .changed();
                                });
                            }
                            if changed {
                                match crate::project::stock::Stock::from_extras(
                                    &model.bounds,
                                    extras,
                                    stock.visible,
                                ) {
                                    Ok(updated) => {
                                        *stock = updated;
                                        error.clear();
                                    }
                                    Err(message) => *error = message.into(),
                                }
                            }
                        }
                        Err(message) => {
                            ui.colored_label(egui::Color32::RED, message);
                        }
                    }
                    if ui.button("Ajustar a límites del STL").clicked() {
                        *stock = crate::project::stock::Stock::from_bounds(&model.bounds);
                        error.clear();
                    }
                }
                ui.small("El bruto conserva coordenadas f64; no altera el STL original.");
            } else {
                ui.label("Abre un STL primero.");
            }
        }
        Selection::Workspace => {
            ui.checkbox(&mut project.workspace.visible, "Mostrar área de trabajo");
            ui.label(format!("Márgenes respecto al bruto ({})", units.symbol()));
            let mut candidate = project.workspace;
            let mut changed = false;
            for (axis, label) in ["X", "Y"].iter().enumerate() {
                ui.horizontal(|ui| {
                    ui.label(format!("{label}-"));
                    changed |= units
                        .drag_mm(
                            ui,
                            &mut candidate.margins[2 * axis],
                            0.1,
                            Some((0.0, f64::MAX)),
                        )
                        .changed();
                    ui.label(format!("{label}+"));
                    changed |= units
                        .drag_mm(
                            ui,
                            &mut candidate.margins[2 * axis + 1],
                            0.1,
                            Some((0.0, f64::MAX)),
                        )
                        .changed();
                });
            }
            if changed {
                match candidate.validate() {
                    Ok(()) => {
                        project.workspace = candidate;
                        error.clear();
                    }
                    Err(message) => *error = message.into(),
                }
            }
            if let Some(stock) = &project.stock {
                let rect = stock
                    .max()
                    .ok_or("Limites del bruto fuera del rango numerico")
                    .and_then(|max| project.workspace.rectangle(stock.min, max));
                match rect {
                    Ok(rect) => {
                        ui.label(format!(
                            "Dimensiones: {} × {} {}",
                            units.display(rect.max[0] - rect.min[0]),
                            units.display(rect.max[1] - rect.min[1]),
                            units.symbol(),
                        ));
                    }
                    Err(message) => {
                        ui.colored_label(egui::Color32::RED, message);
                    }
                }
            } else {
                ui.small("Sin bruto: el área se representará al disponer de él.");
            }
            ui.small("Solo visualización; no limita ni verifica movimientos CAM.");
        }
        Selection::Obstacle(index) => {
            if let Some(obstacle) = project.obstacles.get_mut(index) {
                ui.checkbox(&mut obstacle.visible, "Mostrar obstáculo");
                let mut candidate = obstacle.clone();
                let mut changed = false;
                ui.horizontal(|ui| {
                    ui.label("Nombre");
                    changed |= ui.text_edit_singleline(&mut candidate.name).changed();
                });
                ui.label(format!(
                    "Posición relativa al origen del bruto ({})",
                    units.symbol()
                ));
                ui.horizontal(|ui| {
                    for (i, label) in ["X", "Y", "Z"].iter().enumerate() {
                        ui.label(*label);
                        if units
                            .drag_mm(ui, &mut candidate.offset[i], 0.1, None)
                            .changed()
                        {
                            if i == 2 {
                                candidate.offset[2] = crate::project::obstacle::Obstacle::edited_z(
                                    candidate.offset[2],
                                );
                            }
                            changed = true;
                        }
                    }
                });
                if obstacle.offset[2] < 0.0 {
                    ui.colored_label(egui::Color32::YELLOW, "Z negativa de un proyecto anterior. Edita Z para ajustarla a 0 o más. Una copia tendrá Z = 0.");
                }
                ui.horizontal(|ui| {
                    ui.label(format!("Dimensiones ({})", units.symbol()));
                    if crate::icons::button(
                        ui,
                        crate::icons::ARROW_LEFT_RIGHT,
                        true,
                        "Intercambiar dimensiones X e Y (origen fijo)",
                    )
                    .clicked()
                    {
                        candidate.swap_xy_dimensions();
                        changed = true;
                    }
                });
                changed |= vector_length(ui, &mut candidate.size, units);
                if changed {
                    let validation = candidate.validate().and_then(|()| {
                        if let Some(stock) = &project.stock {
                            candidate.bounds(stock.min)?;
                        }
                        Ok(())
                    });
                    match validation {
                        Ok(()) => {
                            *obstacle = candidate;
                            error.clear();
                        }
                        Err(message) => *error = message.into(),
                    }
                }
                if project.stock.is_none() {
                    ui.small("Sin bruto: el obstáculo se representará al disponer de él.");
                }
                ui.small(
                    "La activación se guarda; aún no interviene en CAM ni verifica colisiones.",
                );
            }
        }
        Selection::Origin => {
            if let (Some(stock), Some(model)) = (&project.stock, &project.model) {
                let mut candidate = project.origin.clone();
                let mut changed = ui
                    .checkbox(&mut candidate.visible, "Mostrar ejes CNC")
                    .changed();
                ui.label("Referencia del cero CNC");
                let old_reference = candidate.reference;
                egui::ComboBox::from_label("Referencia")
                    .selected_text(candidate.reference.label())
                    .show_ui(ui, |ui| {
                        for reference in OriginReference::ALL {
                            ui.selectable_value(
                                &mut candidate.reference,
                                reference,
                                reference.label(),
                            );
                        }
                    });
                changed |= candidate.reference != old_reference;
                let old_point = candidate.point;
                egui::ComboBox::from_label("Punto")
                    .selected_text(candidate.point.label())
                    .show_ui(ui, |ui| {
                        for point in OriginPoint::ALL {
                            ui.selectable_value(&mut candidate.point, point, point.label());
                        }
                    });
                changed |= candidate.point != old_point;
                ui.small("También puedes pulsar los puntos rojos del visor. Aparecen solo al configurar el origen.");
                ui.separator();
                ui.label(format!("Offset XYZ (ejes del modelo, {})", units.symbol()));
                changed |= vector_length(ui, &mut candidate.offset, units);
                if ui.button("Restablecer offset a cero").clicked() {
                    candidate.offset = [0.0; 3];
                    changed = true;
                }
                ui.separator();
                ui.label("Rotación del sistema CNC (grados)");
                changed |= vector(ui, &mut candidate.rotation_degrees);
                ui.small("Convención: R = Rz · Ry · Rx, mano derecha.");
                if ui.button("Restablecer rotación a 0°").clicked() {
                    candidate.rotation_degrees = [0.0; 3];
                    changed = true;
                }
                if changed {
                    match (
                        candidate.model_position(stock, &model.bounds),
                        candidate.rotation_basis(),
                    ) {
                        (Ok(_), Ok(_)) => {
                            project.origin = candidate;
                            error.clear();
                        }
                        (Err(message), _) | (_, Err(message)) => *error = message.into(),
                    }
                }
                if let Ok(point) = project.origin.model_position(stock, &model.bounds) {
                    ui.label(format!(
                        "Origen en modelo ({}): X {:.6}, Y {:.6}, Z {:.6}",
                        units.symbol(),
                        units.display(point[0]),
                        units.display(point[1]),
                        units.display(point[2])
                    ));
                }
                ui.small("Seleccionar un punto rojo restablece el offset a cero. La rotación solo orienta los ejes CNC.");
            } else {
                ui.label("Define primero el modelo y el bruto.");
            }
        }

        Selection::Operations => {
            ui.heading("Movimientos del proyecto");
            let mut clearance = project.clearance_mm;
            ui.horizontal(|ui| {
                ui.label("Z de seguridad sobre bruto/STL (+):");
                if units
                    .drag_mm(ui, &mut clearance, 0.5, Some((0.01, 1_000_000.0)))
                    .changed()
                {
                    let validation =
                        crate::project::validate_clearance_mm(clearance).and_then(|()| {
                            for op in &project.operations.items {
                                op.kind
                                    .validate_with_clearance(clearance)
                                    .map_err(|e| format!("{}: {e}", op.name))?;
                            }
                            Ok(())
                        });
                    match validation {
                        Ok(()) => {
                            project.clearance_mm = clearance;
                            error.clear();
                        }
                        Err(message) => *error = message,
                    }
                }
                ui.label(units.symbol());
            });
            ui.separator();
            ui.label(format!("Operaciones: {}", project.operations.items.len()));
            ui.label(format!(
                "Activas: {}",
                project
                    .operations
                    .items
                    .iter()
                    .filter(|op| op.active)
                    .count()
            ));
        }
        Selection::Operation(i) => {
            if let Some(op) = project.operations.items.get(i) {
                ui.heading(&op.name);
                ui.label(match op.tool_number {
                    Some(number) => format!("Numero de herramienta CNC: T{number}"),
                    None => "Numero de herramienta CNC: sin asignar".to_owned(),
                });
                match &op.kind {
                    OperationKind::Placeholder => {
                        ui.label("Sin estrategia. Doble clic para seleccionar una.");
                    }
                    OperationKind::Roughing(p) => {
                        ui.label("Estrategia: Desbaste por niveles Z");
                        ui.label(format!("Paso lateral: {}", units.length(p.stepover, 3)));
                        ui.label(format!(
                            "Paso longitudinal: {}",
                            units.length(p.longitudinal, 3)
                        ));
                        ui.label(format!(
                            "Profundidad por capa: {}",
                            units.length(p.stepdown, 3)
                        ));
                        if let Ok(b) = op.area.work_bounds(project) {
                            ui.label(format!(
                                "Profundidad total: {}",
                                units.length(b.max[2] - b.min[2], 3)
                            ));
                        }
                        ui.label(format!("Direccion: {}", if p.along_x { "X" } else { "Y" }));
                        match &op.status {
                            OperationStatus::NotCalculated => {
                                ui.label("Estado: pendiente de calcular")
                            }
                            OperationStatus::Ready => ui.label("Estado: calculada (vista previa)"),
                            OperationStatus::Error => ui.label("Estado: error de calculo"),
                        };
                        ui.separator();
                        ui.small("Doble clic en la operacion para editarla.");
                        ui.small("Trayectoria 3D no persistente.");
                    }
                    OperationKind::ParallelTest(p) => {
                        ui.label("Estrategia: Acabado paralelo — TEST");
                        ui.label(format!("Fresa esférica: Ø {}", units.length(p.diameter, 3)));
                        ui.label(format!("Paso lateral: {}", units.length(p.stepover, 3)));
                        ui.label(format!("Resolución: {}", units.length(p.longitudinal, 3)));
                        ui.label(format!("Dirección: {}", if p.along_x { "X" } else { "Y" }));
                        match &op.status {
                            OperationStatus::NotCalculated => {
                                ui.label("Estado: pendiente de calcular")
                            }
                            OperationStatus::Ready => ui.label("Estado: calculada (vista previa)"),
                            OperationStatus::Error => ui.label("Estado: error de cálculo"),
                        };
                        ui.separator();
                        ui.small("Doble clic en la operación para editar y generar.");
                        ui.small("Parámetros guardados; trayectoria 3D no persistente.");
                    }
                };
            }
        }
    }
    if !error.is_empty() {
        ui.colored_label(egui::Color32::RED, error.as_str());
    }
    open_model
}

fn create_obstacle(project: &mut Project) {
    let mut number = 1;
    let name = loop {
        let name = format!("Obstáculo {number}");
        if !project.obstacles.iter().any(|o| o.name == name) {
            break name;
        }
        number += 1;
    };
    project
        .obstacles
        .push(crate::project::obstacle::Obstacle::new(name));
    project.selection = Selection::Obstacle(project.obstacles.len() - 1);
}

fn vector_length(
    ui: &mut egui::Ui,
    values: &mut [f64; 3],
    units: crate::work_units::WorkUnits,
) -> bool {
    let mut changed = false;
    ui.horizontal(|ui| {
        for (i, label) in ["X", "Y", "Z"].iter().enumerate() {
            ui.label(*label);
            changed |= units.drag_mm(ui, &mut values[i], 0.1, None).changed();
        }
    });
    changed
}

fn vector(ui: &mut egui::Ui, values: &mut [f64; 3]) -> bool {
    let mut changed = false;
    ui.horizontal(|ui| {
        for (i, label) in ["X", "Y", "Z"].iter().enumerate() {
            ui.label(*label);
            changed |= ui
                .add(
                    egui::DragValue::new(&mut values[i])
                        .speed(0.1)
                        .max_decimals(6),
                )
                .changed();
        }
    });
    changed
}
