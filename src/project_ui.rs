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

fn paint_tree_icon(ui: &egui::Ui, rect: egui::Rect, icon: TreeIcon, header: bool, _selected: bool) {
    let center = if header {
        // La cabecera coloca el icono en un rectangulo propio, sin espacios de texto.
        rect.center()
    } else {
        egui::pos2(rect.left() + 9.0, rect.center().y)
    };
    // Identidad de cada nodo, independiente del estado de seleccion y del CAM.
    // En tema claro se usan tonos oscuros incluso al seleccionar.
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
    let [r, g, b] = if ui.visuals().dark_mode { bright } else { dark };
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

// El segundo clic separado abre el nombre, no las propiedades. El breve
// aplazamiento permite a egui reconocer primero un doble clic rapido.
const INLINE_RENAME_DELAY: f64 = 0.50;

#[derive(Clone)]
struct InlineRename {
    key: egui::Id,
    original: String,
    draft: String,
    due: Option<f64>,
    rect: egui::Rect,
}

fn inline_name_valid(name: &str, operation: bool) -> bool {
    !name.trim().is_empty() && (!operation || name.len() <= 4096)
}

fn apply_inline_name(name: &mut String, draft: &str, operation: bool) -> bool {
    if !inline_name_valid(draft, operation) {
        return false;
    }
    name.clear();
    name.push_str(draft);
    true
}

// El icono del obstaculo y la indicacion T de la operacion son solo dibujo:
// el TextEdit contiene exclusivamente el nombre persistente.
fn inline_name_rect(
    ui: &egui::Ui,
    rect: egui::Rect,
    icon: Option<TreeIcon>,
    tool_number: Option<u32>,
) -> egui::Rect {
    let mut name_rect = rect;
    if icon.is_some() {
        name_rect.min.x = (rect.left() + 20.0).min(rect.right() - 1.0);
    }
    if let Some(number) = tool_number {
        let suffix = ui.painter().layout_no_wrap(
            format!("  T{number}"),
            egui::TextStyle::Button.resolve(ui.style()),
            ui.visuals().text_color(),
        );
        name_rect.max.x = (rect.right() - suffix.size().x - 3.0).max(name_rect.left() + 1.0);
    }
    name_rect
}

fn inline_tree_name(
    ui: &mut egui::Ui,
    rename: &mut Option<InlineRename>,
    seen: &mut bool,
    key: egui::Id,
    selected: bool,
    name: &mut String,
    icon: Option<TreeIcon>,
    tool_number: Option<u32>,
) -> Option<egui::Response> {
    let operation = icon.is_none();
    let now = ui.input(|i| i.time);
    let edit_id = key.with("edit");
    // La sesion pertenece a una fila concreta y al nombre que tenia al comenzar.
    if rename.as_ref().is_some_and(|r| r.key == key) {
        let mut r = rename.take().unwrap();
        if r.original == *name && ui.is_enabled() {
            let start = r.due.is_some_and(|due| {
                selected && now >= due
                    && !ui.input(|i| i.pointer.any_down() || i.pointer.any_released())
            });
            if start || r.due.is_none() {
                r.due = None;
                *seen = true;
                // Reutilizar exactamente el rectangulo del nombre anterior.
                let (rect, _) = ui.allocate_exact_size(r.rect.size(), egui::Sense::hover());
                r.rect = rect;
                let field = inline_name_rect(ui, rect, icon, tool_number);
                if let Some(icon) = icon {
                    paint_tree_icon(ui, rect, icon, false, selected);
                }
                if let Some(number) = tool_number {
                    ui.painter().text(
                        egui::pos2(rect.right() - 3.0, rect.center().y),
                        egui::Align2::RIGHT_CENTER,
                        format!("T{number}"),
                        egui::TextStyle::Button.resolve(ui.style()),
                        ui.visuals().text_color(),
                    );
                }
                let had_focus = ui.memory(|m| m.has_focus(edit_id));
                let escape = ui.input_mut(|i| {
                    i.consume_key(egui::Modifiers::NONE, egui::Key::Escape)
                });
                let enter = had_focus && ui.input(|i| i.key_pressed(egui::Key::Enter));
                let outside = !start && ui.input(|i| {
                    i.pointer.any_pressed()
                        && i.pointer.interact_pos().is_some_and(|p| !field.contains(p))
                });
                let response = ui.put(
                    field,
                    egui::TextEdit::singleline(&mut r.draft)
                        .id(edit_id)
                        .font(egui::TextStyle::Button)
                        .desired_width((field.width() - 8.0).max(1.0)),
                );
                if start {
                    response.request_focus();
                    if let Some(mut state) = egui::TextEdit::load_state(ui.ctx(), edit_id) {
                        state.cursor.set_char_range(Some(egui::text::CCursorRange::two(
                            egui::text::CCursor::new(0),
                            egui::text::CCursor::new(r.draft.chars().count()),
                        )));
                        state.store(ui.ctx(), edit_id);
                    }
                    ui.ctx().request_repaint();
                }
                if escape {
                    response.surrender_focus();
                    ui.ctx().request_repaint();
                    return None;
                }
                let valid = inline_name_valid(&r.draft, operation);
                if !valid {
                    ui.painter().rect_stroke(
                        response.rect, 2.0,
                        egui::Stroke::new(1.0, ui.visuals().error_fg_color),
                        egui::StrokeKind::Inside,
                    );
                    response.clone().on_hover_text(if operation {
                        "Nombre no vacio, maximo 4096 bytes"
                    } else {
                        "El nombre del obstaculo no puede estar vacio"
                    });
                }
                if enter {
                    if apply_inline_name(name, &r.draft, operation) {
                        response.surrender_focus();
                        ui.ctx().request_repaint();
                        return None;
                    }
                    // Enter invalido: conservar el borrador y permitir corregirlo.
                    response.request_focus();
                } else if !start && (outside || !selected || response.lost_focus() || !response.has_focus()) {
                    // Al salir de la fila, solo se confirma un nombre valido.
                    apply_inline_name(name, &r.draft, operation);
                    response.surrender_focus();
                    ui.ctx().request_repaint();
                    return None;
                }
                *rename = Some(r);
                return None;
            }
            if selected {
                *seen = true;
                let delay = (r.due.unwrap_or(now) - now).max(0.01);
                ui.ctx().request_repaint_after(std::time::Duration::from_secs_f64(delay));
                *rename = Some(r);
            }
        } else {
            // Una carga/reordenacion/cambio externo no debe escribir un nombre antiguo.
            ui.memory_mut(|m| m.surrender_focus(edit_id));
        }
    }

    let display = match tool_number {
        Some(number) => format!("{name}  T{number}"),
        None => name.clone(),
    };
    let response = if let Some(icon) = icon {
        icon_selectable_label(ui, selected, &display, icon)
    } else {
        ui.selectable_label(selected, &display)
    };
    if response.double_clicked() {
        if rename.as_ref().is_some_and(|r| r.key == key) {
            *rename = None;
        }
    } else if selected && response.clicked() && ui.is_enabled()
        && response.interact_pointer_pos().is_some_and(|p| {
            inline_name_rect(ui, response.rect, icon, tool_number).contains(p)
        })
    {
        *seen = true;
        *rename = Some(InlineRename {
            key,
            original: name.clone(),
            draft: name.clone(),
            due: Some(now + INLINE_RENAME_DELAY),
            rect: response.rect,
        });
        ui.ctx().request_repaint_after(std::time::Duration::from_secs_f64(INLINE_RENAME_DELAY));
    } else if let Some(r) = rename.as_mut().filter(|r| r.key == key && r.due.is_some()) {
        r.rect = response.rect;
    }
    Some(response)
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
    let configured = matches!(op.kind, OperationKind::ParallelTest(_));
    let rough_z = matches!(
        op.kind,
        OperationKind::RoughZ(_) | OperationKind::Adaptive(_) | OperationKind::Rough3D(_)
    );
    let mut command = None;
    ui.separator();
    ui.horizontal_wrapped(|ui| {
        if ui
            .add_enabled(
                configured || rough_z,
                egui::Button::new("Calcular trayectoria"),
            )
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
                (configured || rough_z) && !simulation_open,
                egui::Button::new("Calcular material"),
            )
            .clicked()
        {
            command = Some(OperationCommand::Simulate(index));
        }
    });
    if rough_z {
        ui.small("Desbaste experimental: exportacion NC deshabilitada.");
    } else if !configured {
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
    let files_ctx = ui.ctx().clone();
    let mut actions = OperationTreeActions::default();
    let mut information_target = None;
    let rename_id = egui::Id::new("lagucam_project_inline_rename");
    let rename_session = project.model_session;
    let mut rename = ui.ctx().data(|d| d.get_temp::<Option<InlineRename>>(rename_id)).flatten();
    let mut rename_seen = false;
    if !ui.is_enabled() || ui.input(|i| !i.raw.focused)
        || rename.as_ref().is_some_and(|r| r.due.is_some() && ui.input(|i| {
            i.key_pressed(egui::Key::Escape)
                || i.pointer.button_pressed(egui::PointerButton::Secondary)
                || (i.pointer.any_pressed() && i.pointer.interact_pos().is_some_and(|p| !r.rect.contains(p)))
        }))
    {
        if let Some(r) = rename.take() {
            ui.memory_mut(|m| m.surrender_focus(r.key.with("edit")));
        }
    }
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
            let response = icon_selectable_label(
                ui,
                project.selection == Selection::Model,
                &format!("Modelo STL · {name}"),
                TreeIcon::Model,
            );
            if response.clicked() {
                crate::local_nc_files::clear_selection(&files_ctx);
                project.selection = Selection::Model;
            }
            response.context_menu(|ui| {
                if ui.button("Información").clicked() {
                    information_target = Some(Selection::Model);
                    ui.close();
                }
            });
            let response = icon_selectable_label(
                ui,
                project.selection == Selection::Stock,
                "Bruto",
                TreeIcon::Stock,
            );
            if response.clicked() {
                crate::local_nc_files::clear_selection(&files_ctx);
                project.selection = Selection::Stock;
            }
            response.context_menu(|ui| {
                if ui.button("Información").clicked() {
                    information_target = Some(Selection::Stock);
                    ui.close();
                }
            });
            let response = icon_selectable_label(
                ui,
                project.selection == Selection::Origin,
                "Origen CNC",
                TreeIcon::Origin,
            );
            if response.clicked() {
                crate::local_nc_files::clear_selection(&files_ctx);
                project.selection = Selection::Origin;
            }
            response.context_menu(|ui| {
                if ui.button("Información").clicked() {
                    information_target = Some(Selection::Origin);
                    ui.close();
                }
            });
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
                    crate::local_nc_files::clear_selection(&files_ctx);
                    project.selection = Selection::Workspace;
                }
                response.context_menu(|ui| {
                    if ui.button("Crear obstáculo").clicked() {
                        create_obstacle(project);
                        ui.close();
                    }
                    if ui.button("Información").clicked() {
                        information_target = Some(Selection::Workspace);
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
                            let key = egui::Id::new(("obstacle_inline_name", rename_session, &obstacle.id));
                            let Some(response) = inline_tree_name(
                                ui, &mut rename, &mut rename_seen, key,
                                project.selection == Selection::Obstacle(i),
                                &mut obstacle.name, Some(TreeIcon::Obstacle), None,
                            ) else { return; };
                            if response.clicked() {
                                crate::local_nc_files::clear_selection(&files_ctx);
                                project.selection = Selection::Obstacle(i);
                            }
                            response.context_menu(|ui| {
                                if ui.button("Propiedades").clicked() {
                                    crate::local_nc_files::clear_selection(&files_ctx);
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
                                ui.separator();
                                if ui.button("Información").clicked() {
                                    information_target = Some(Selection::Obstacle(i));
                                    ui.close();
                                }
                            });
                        });
                    });
                }
                if let Some(i) = delete {
                    project.obstacles.remove(i);
                    crate::local_nc_files::clear_selection(&files_ctx);
                    project.selection = match project.selection {
                        Selection::Obstacle(j) if j == i => Selection::Workspace,
                        Selection::Obstacle(j) if j > i => Selection::Obstacle(j - 1),
                        other => other,
                    };
                } else if let Some(i) = duplicate {
                    let copy = project.obstacles[i].duplicate();
                    project.obstacles.push(copy);
                    crate::local_nc_files::clear_selection(&files_ctx);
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
                                crate::local_nc_files::clear_selection(&files_ctx);
                                project.selection = Selection::Operation(index);
                                actions.edit = Some(OperationEditorRequest::Edit(index));
                                ui.close();
                            }
                            ui.separator();
                            if ui.button("Simulador").clicked() {
                                crate::local_nc_files::clear_selection(&files_ctx);
                                project.selection = Selection::Operations;
                                actions.open_simulator = true;
                                ui.close();
                            }
                            if ui.button("Información").clicked() {
                                information_target = Some(Selection::Operations);
                                ui.close();
                            }
                        });
                    });
                if group_selected {
                    crate::local_nc_files::clear_selection(&files_ctx);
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
                                let key = egui::Id::new(("operation_inline_name", rename_session, i));
                                let Some(response) = inline_tree_name(
                                    ui, &mut rename, &mut rename_seen, key,
                                    project.selection == Selection::Operation(i),
                                    &mut op.name, None, op.tool_number,
                                ) else { return; };
                                if response.clicked() {
                                    crate::local_nc_files::clear_selection(&files_ctx);
                                    project.selection = Selection::Operation(i);
                                }
                                if response.double_clicked() {
                                    actions.edit = Some(OperationEditorRequest::Edit(i));
                                }
                                response.context_menu(|ui| {
                                    if ui.button("Propiedades").clicked() {
                                        crate::local_nc_files::clear_selection(&files_ctx);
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
                                        crate::local_nc_files::clear_selection(&files_ctx);
                                        project.selection = Selection::Operation(i);
                                        actions.open_simulator = true;
                                        ui.close();
                                    }
                                    if ui.button("Información").clicked() {
                                        information_target = Some(Selection::Operation(i));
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
                        crate::local_nc_files::clear_selection(&files_ctx);
                        project.selection = Selection::Operation(index);
                    }
                });
            });
            crate::local_nc_files::tree(ui);
        });
    });
    // No mantener un editor de una fila oculta, eliminada o reordenada.
    if !rename_seen || actions.move_operation.is_some() {
        if let Some(r) = rename.take() {
            ui.memory_mut(|m| m.surrender_focus(r.key.with("edit")));
        }
    }
    ui.ctx().data_mut(|d| d.insert_temp(rename_id, rename));
    if let Some(target) = information_target {
        let units = crate::work_units::current(ui.ctx());
        let (title, text) = project.information(target, &|v| units.length(v, 6));
        crate::information_ui::open(ui.ctx(), title, text);
    }
    actions
}

#[cfg(test)]
mod operation_tree_tests {
    use super::*;

    #[test]
    fn inline_rename_preserves_operation_result_and_tool() {
        let mut project = Project::default();
        let index = project.operations.add_new().unwrap();
        let op = &mut project.operations.items[index];
        op.status = OperationStatus::Ready;
        op.toolpath_id = Some(42);
        op.tool_number = Some(3);
        let previous = op.clone();
        assert!(!apply_inline_name(&mut op.name, "  ", true));
        assert!(!apply_inline_name(&mut op.name, &"x".repeat(4097), true));
        assert_eq!(op.name, previous.name);
        assert!(apply_inline_name(&mut op.name, "Acabado final", true));
        assert_eq!(op.name, "Acabado final");
        assert_eq!(op.kind, previous.kind);
        assert_eq!(op.area, previous.area);
        assert_eq!(op.conditions, previous.conditions);
        assert_eq!(op.tool_id, previous.tool_id);
        assert_eq!(op.tool_number, previous.tool_number);
        assert_eq!(op.toolpath_id, previous.toolpath_id);
        assert_eq!(op.status, previous.status);
        assert_eq!(op.active, previous.active);
        assert_eq!(op.visible, previous.visible);
    }

    #[test]
    fn inline_rename_preserves_obstacle_identity_and_geometry() {
        let mut obstacle = crate::project::obstacle::Obstacle::new("Tope".into());
        let original = obstacle.clone();
        assert!(!apply_inline_name(&mut obstacle.name, "", false));
        assert_eq!(obstacle, original);
        assert!(apply_inline_name(&mut obstacle.name, "Mordaza izquierda", false));
        let mut expected = original;
        expected.name = "Mordaza izquierda".into();
        assert_eq!(obstacle, expected);
        assert!(obstacle.validate().is_ok());
    }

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
                ui.horizontal(|ui| {
                    ui.label("Color del modelo STL");
                    ui.color_edit_button_srgb(&mut project.model_color);
                });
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
                    ui.colored_label(ui.visuals().error_fg_color, message);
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
                                    ui.visuals().warn_fg_color,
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
                            ui.colored_label(ui.visuals().error_fg_color, message);
                        }
                    }
                    if ui.button("Ajustar a límites del STL").clicked() {
                        *stock = crate::project::stock::Stock::from_bounds(&model.bounds);
                        error.clear();
                    }
                }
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
                    Ok(_) => {}
                    Err(message) => {
                        ui.colored_label(ui.visuals().error_fg_color, message);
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
                    ui.colored_label(ui.visuals().warn_fg_color, "Z negativa de un proyecto anterior. Edita Z para ajustarla a 0 o más. Una copia tendrá Z = 0.");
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
                    let validation = project.validate_clearance_for_operations(clearance);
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
        }
        Selection::Operation(_) => {}
    }
    if !error.is_empty() {
        ui.colored_label(ui.visuals().error_fg_color, error.as_str());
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
