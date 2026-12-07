//! Manipuladores de traslacion y dimensiones del obstaculo seleccionado en el arbol.
//! El calculo es local al visor; no utiliza coordenadas CNC ni geometria CAM.
use crate::project::{Project, selection::Selection};
use eframe::egui;
use glam::{DVec4, Mat4};

const LENGTH: f32 = 76.0;
const HIT_RADIUS: f32 = 8.0;
const MIN_SIZE_MM: f64 = 0.001;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mode {
    Translate,
    Resize,
}

impl Mode {
    fn length(self) -> f32 {
        match self {
            Self::Translate => LENGTH,
            Self::Resize => LENGTH * 0.5,
        }
    }

    fn values(self, obstacle: &crate::project::obstacle::Obstacle) -> [f64; 3] {
        match self {
            Self::Translate => obstacle.offset,
            Self::Resize => obstacle.size,
        }
    }

    fn other(self, obstacle: &crate::project::obstacle::Obstacle) -> [f64; 3] {
        match self {
            Self::Translate => obstacle.size,
            Self::Resize => obstacle.offset,
        }
    }

    fn set(self, obstacle: &mut crate::project::obstacle::Obstacle, values: [f64; 3]) {
        match self {
            Self::Translate => obstacle.offset = values,
            Self::Resize => obstacle.size = values,
        }
    }
}

const AXIS_COLORS: [egui::Color32; 3] = [
    egui::Color32::from_rgb(240, 65, 65),
    egui::Color32::from_rgb(40, 185, 85),
    egui::Color32::from_rgb(65, 135, 250),
];

#[derive(Clone, Copy)]
struct Axis {
    direction: egui::Vec2,
    pixels_per_mm: f64,
    w_rate: f64,
}

impl Axis {
    /// Proyeccion exacta de una recta en perspectiva u ortografica:
    /// d(t) = k*t/(1 + w_rate*t). Evitar la singularidad cerca del ojo.
    fn displacement(self, pixels: f64) -> Option<f64> {
        let denom = self.pixels_per_mm - pixels * self.w_rate;
        if !denom.is_finite() || denom <= self.pixels_per_mm * 0.02 {
            return None;
        }
        let mm = pixels / denom;
        (mm.is_finite() && 1.0 + self.w_rate * mm > 0.02).then_some(mm)
    }
}

/// Centro de la cara +Z, en coordenadas fisicas del proyecto.
fn label_top_center(min: [f64; 3], max: [f64; 3]) -> [f64; 3] {
    [
        min[0] * 0.5 + max[0] * 0.5,
        min[1] * 0.5 + max[1] * 0.5,
        max[2],
    ]
}

/// Proyecta el anclaje sin depender de que los ejes de los gizmos sean visibles.
fn label_screen_point(rect: egui::Rect, mvp: Mat4, point: glam::Vec3) -> Option<egui::Pos2> {
    let clip = mvp * point.extend(1.0);
    if !clip.is_finite() || clip.w <= 0.0 {
        return None;
    }
    let ndc = clip.truncate() / clip.w;
    if !ndc.is_finite() || !(-1.0..=1.0).contains(&ndc.z) {
        return None;
    }
    let pos = rect.center() + egui::vec2(ndc.x * rect.width() * 0.5, -ndc.y * rect.height() * 0.5);
    rect.contains(pos).then_some(pos)
}

/// Seleccion de etiquetas independiente de la visibilidad del plano de trabajo.
fn label_obstacles(project: &Project) -> impl Iterator<Item = &crate::project::obstacle::Obstacle> {
    let obstacles = match project.selection {
        Selection::Workspace => project.obstacles.as_slice(),
        Selection::Obstacle(index) => project
            .obstacles
            .get(index)
            .map_or(&[][..], std::slice::from_ref),
        _ => &[],
    };
    obstacles.iter().filter(|obstacle| obstacle.visible)
}

/// Etiquetas descriptivas; no capturan eventos ni modifican el proyecto.
fn paint_obstacle_names(painter: &egui::Painter, project: &Project, rect: egui::Rect, mvp: Mat4) {
    let (Some(model), Some(stock)) = (&project.model, &project.stock) else {
        return;
    };
    for obstacle in label_obstacles(project) {
        let Ok((min, max)) = obstacle.bounds(stock.min) else {
            continue;
        };
        let Some(point) = model.visual_point(label_top_center(min, max)) else {
            continue;
        };
        let Some(anchor) = label_screen_point(rect, mvp, point) else {
            continue;
        };
        let white = egui::Color32::WHITE;
        let galley = painter.layout_no_wrap(
            obstacle.name.clone(),
            egui::FontId::proportional(12.0),
            white,
        );
        let padding = egui::vec2(5.0, 3.0);
        let size = galley.size() + padding * 2.0;
        // Mantener la etiqueta dentro del visor cuando cabe; los nombres largos se recortan.
        let left =
            (anchor.x - size.x * 0.5).clamp(rect.left(), (rect.right() - size.x).max(rect.left()));
        let top =
            (anchor.y - 10.0 - size.y).clamp(rect.top(), (rect.bottom() - size.y).max(rect.top()));
        let background = egui::Rect::from_min_size(egui::pos2(left, top), size);
        painter.rect_filled(
            background,
            egui::CornerRadius::same(3),
            egui::Color32::from_rgba_unmultiplied(25, 31, 40, 205),
        );
        painter.galley(background.min + padding, galley, white);
    }
}

struct Handles {
    origin: egui::Pos2,
    axes: [Option<Axis>; 3],
}

fn projected_handles(
    rect: egui::Rect,
    mvp: Mat4,
    point: glam::Vec3,
    units_per_mm: f64,
) -> Option<Handles> {
    let matrix = glam::DMat4::from_cols_array(&mvp.to_cols_array().map(f64::from));
    let p = matrix * point.as_dvec3().extend(1.0);
    if !p.is_finite() || p.w <= 0.0 || !units_per_mm.is_finite() || units_per_mm <= 0.0 {
        return None;
    }
    let ndc = p.truncate() / p.w;
    if !ndc.is_finite() || !(-1.0..=1.0).contains(&ndc.z) {
        return None;
    }
    let origin = rect.center()
        + egui::vec2(
            (ndc.x * f64::from(rect.width()) * 0.5) as f32,
            (-ndc.y * f64::from(rect.height()) * 0.5) as f32,
        );
    if !rect.contains(origin) {
        return None;
    }
    let mut axes = std::array::from_fn::<_, 3, _>(|i| {
        let mut v = DVec4::ZERO;
        v[i] = units_per_mm;
        let q = matrix * v;
        // Derivada de la proyeccion en el origen, expresada en puntos/mm.
        let x = (q.x - ndc.x * q.w) / p.w * f64::from(rect.width()) * 0.5;
        let y = -(q.y - ndc.y * q.w) / p.w * f64::from(rect.height()) * 0.5;
        let k = x.hypot(y);
        let rate = q.w / p.w;
        if !k.is_finite() || k <= 0.0 || !rate.is_finite() {
            return None;
        }
        Some(Axis {
            direction: egui::vec2((x / k) as f32, (y / k) as f32),
            pixels_per_mm: k,
            w_rate: rate,
        })
    });
    // Un eje casi paralelo a la vista no proporciona un arrastre estable.
    let strongest = axes
        .iter()
        .flatten()
        .map(|a| a.pixels_per_mm)
        .fold(0.0_f64, f64::max);
    for axis in &mut axes {
        if axis.is_some_and(|a| a.pixels_per_mm < strongest * 0.12) {
            *axis = None;
        }
    }
    Some(Handles { origin, axes })
}

fn handles(project: &Project, rect: egui::Rect, mvp: Mat4, mode: Mode) -> Option<Handles> {
    let Selection::Obstacle(index) = project.selection else {
        return None;
    };
    let obstacle = project.obstacles.get(index)?;
    if !obstacle.visible {
        return None;
    }
    let model = project.model.as_ref()?;
    let stock = project.stock.as_ref()?;
    let (min, max) = obstacle.bounds(stock.min).ok()?;
    let point = match mode {
        Mode::Translate => min,
        Mode::Resize => max,
    };
    let span = model
        .bounds
        .dimensions()
        .into_iter()
        .fold(0.0_f64, f64::max);
    projected_handles(rect, mvp, model.visual_point(point)?, 2.0 / span)
}

impl Handles {
    fn hit(&self, pointer: egui::Pos2, mode: Mode) -> Option<(usize, f32)> {
        let delta = pointer - self.origin;
        let length = mode.length();
        let start = if mode == Mode::Resize { 6.0 } else { 12.0 };
        self.axes
            .iter()
            .enumerate()
            .filter_map(|(i, axis)| {
                let axis = (*axis)?;
                let along = delta.dot(axis.direction);
                // No capturar el centro: solo las flechas, incluido su extremo.
                if !(start..=length + HIT_RADIUS).contains(&along) {
                    return None;
                }
                let distance = (delta - axis.direction * along.clamp(start, length)).length();
                (distance <= HIT_RADIUS).then_some((i, distance))
            })
            .min_by(|a, b| a.1.total_cmp(&b.1))
    }
}

/// Una sola decision de hit para pintar y capturar, incluso si se solapan.
fn pick_handle(
    project: &Project,
    rect: egui::Rect,
    mvp: Mat4,
    pointer: egui::Pos2,
) -> Option<(Mode, usize, Axis)> {
    [Mode::Resize, Mode::Translate]
        .into_iter()
        .filter_map(|mode| {
            let h = handles(project, rect, mvp, mode)?;
            let (index, distance) = h.hit(pointer, mode)?;
            let axis = h.axes[index]?;
            // El terminal cuadrado tiene prioridad cuando se pulsa directamente sobre el.
            let terminal = (pointer - (h.origin + axis.direction * mode.length())).length();
            let priority = if mode == Mode::Resize && terminal <= 6.0 {
                0
            } else {
                1
            };
            Some((priority, distance, mode, index, axis))
        })
        .min_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.total_cmp(&b.1)))
        .map(|(_, _, mode, index, axis)| (mode, index, axis))
}

/// Ajuste de la dimension, independiente del offset y del origen CNC.
fn edited_size(original: f64, delta: f64, snap: crate::options::GizmoSnap) -> f64 {
    let value = original + delta;
    if !value.is_finite() {
        return value;
    }
    match snap.step_mm() {
        Some(step) => {
            let rounded = (value / step).round() * step;
            if rounded.is_finite() {
                rounded.max(step)
            } else {
                rounded
            }
        }
        None => value.max(MIN_SIZE_MM),
    }
}

/// Resuelve el eje respecto al origen del bruto, nunca al comienzo de la cuadricula del arrastre.
fn edited_axis(original: f64, delta: f64, axis: usize, snap: crate::options::GizmoSnap) -> f64 {
    let value = original + delta;
    let value = match snap.step_mm() {
        Some(step) => (value / step).round() * step,
        None => value,
    };
    if axis == 2 {
        crate::project::obstacle::Obstacle::edited_z(value)
    } else {
        value
    }
}

struct Drag {
    mode: Mode,
    other: [f64; 3],
    session: u64,
    snap: crate::options::GizmoSnap,
    moved: bool,
    id: String,
    axis_index: usize,
    axis: Axis,
    start_pointer: egui::Pos2,
    original: [f64; 3],
    last: [f64; 3],
    stock_min: [f64; 3],
    mvp: Mat4,
    rect: egui::Rect,
}

#[derive(Default)]
pub struct ObstacleGizmo {
    drag: Option<Drag>,
    // Tras Escape conservar la captura hasta soltar para no iniciar una orbita.
    captured: bool,
}

impl ObstacleGizmo {
    pub fn cancel(&mut self, project: &mut Project) {
        let Some(drag) = self.drag.take() else {
            return;
        };
        if project.model_session == drag.session
            && let Some(obstacle) = project.obstacles.iter_mut().find(|o| o.id == drag.id)
            && drag.mode.values(obstacle) == drag.last
            && drag.mode.other(obstacle) == drag.other
        {
            drag.mode.set(obstacle, drag.original);
        }
    }

    /// Se llama antes de la navegacion. Devuelve si este gesto pertenece al gizmo.
    /// Se actualiza el dato existente para reflejarlo en propiedades; Escape revierte.
    pub fn update(
        &mut self,
        ui: &egui::Ui,
        project: &mut Project,
        rect: egui::Rect,
        mvp: Mat4,
        button: egui::PointerButton,
        can_start: bool,
        enabled: bool,
        snap: crate::options::GizmoSnap,
    ) -> bool {
        let (pressed, down, released, pointer) = ui.ctx().input(|i| {
            (
                i.pointer.button_pressed(button),
                i.pointer.button_down(button),
                i.pointer.button_released(button),
                i.pointer.interact_pos(),
            )
        });
        let mut blocked = self.captured;
        if self.captured
            && ui
                .ctx()
                .input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Escape))
        {
            self.cancel(project);
            ui.ctx().request_repaint();
        }
        if let Some(drag) = &self.drag {
            let valid = enabled
                && project.model_session == drag.session
                && project
                    .stock
                    .as_ref()
                    .is_some_and(|s| s.min == drag.stock_min)
                && rect == drag.rect
                && mvp == drag.mvp
                && matches!(project.selection, Selection::Obstacle(i) if project.obstacles.get(i).is_some_and(|o| o.visible && o.id == drag.id && drag.mode.values(o) == drag.last && drag.mode.other(o) == drag.other));
            if !valid || (!down && !released) {
                self.cancel(project);
                ui.ctx().request_repaint();
            }
        }
        if !self.captured
            && enabled
            && can_start
            && pressed
            && let Some(pointer) = pointer.filter(|p| rect.contains(*p))
            && let Some((mode, axis_index, axis)) = pick_handle(project, rect, mvp, pointer)
            && let Selection::Obstacle(index) = project.selection
            && let Some(stock) = &project.stock
        {
            let obstacle = &project.obstacles[index];
            self.drag = Some(Drag {
                mode,
                other: mode.other(obstacle),
                session: project.model_session,
                snap,
                moved: false,
                id: obstacle.id.clone(),
                axis_index,
                axis,
                start_pointer: pointer,
                original: mode.values(obstacle),
                last: mode.values(obstacle),
                stock_min: stock.min,
                mvp,
                rect,
            });
            self.captured = true;
            blocked = true;
            ui.ctx().request_repaint();
        }
        if let Some(drag) = &mut self.drag {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
            if let Some(pointer) = pointer
                && let Some(delta) = drag.axis.displacement(f64::from(
                    (pointer - drag.start_pointer).dot(drag.axis.direction),
                ))
                && let Selection::Obstacle(index) = project.selection
            {
                let obstacle = &mut project.obstacles[index];
                let mut candidate = obstacle.clone();
                let mut values = drag.original;
                drag.moved |= delta != 0.0;
                if drag.moved {
                    values[drag.axis_index] = match drag.mode {
                        Mode::Translate => edited_axis(
                            drag.original[drag.axis_index],
                            delta,
                            drag.axis_index,
                            drag.snap,
                        ),
                        Mode::Resize => {
                            edited_size(drag.original[drag.axis_index], delta, drag.snap)
                        }
                    };
                }
                drag.mode.set(&mut candidate, values);
                if candidate.bounds(drag.stock_min).is_ok() && values != drag.mode.values(obstacle)
                {
                    drag.mode.set(obstacle, values);
                    drag.last = values;
                    ui.ctx().request_repaint();
                }
            }
            if released {
                self.drag = None;
                ui.ctx().request_repaint();
            }
        }
        if self.captured && !down {
            self.captured = false;
            ui.ctx().request_repaint();
        }
        blocked
    }

    pub fn paint(
        &self,
        ui: &egui::Ui,
        project: &Project,
        rect: egui::Rect,
        mvp: Mat4,
        pointer: Option<egui::Pos2>,
    ) {
        let hovered = if self.captured {
            None
        } else {
            pointer
                .and_then(|p| pick_handle(project, rect, mvp, p))
                .map(|(mode, index, _)| (mode, index))
        };
        if hovered.is_some() {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grab);
        }
        let painter = ui.painter().with_clip_rect(rect);
        // Primero la etiqueta, despues los tiradores, sin nuevas zonas interactivas.
        paint_obstacle_names(&painter, project, rect, mvp);
        let active = self.drag.as_ref().map(|d| (d.mode, d.axis_index));
        // El gizmo pequeno se pinta al final para que sus cuadrados sean accesibles.
        for mode in [Mode::Translate, Mode::Resize] {
            let Some(h) = handles(project, rect, mvp, mode) else {
                continue;
            };
            let scale = mode.length() / LENGTH;
            for (i, axis) in h.axes.iter().enumerate() {
                let Some(axis) = axis else {
                    continue;
                };
                let direction = axis.direction;
                let normal = egui::vec2(-direction.y, direction.x);
                let tip = h.origin + direction * mode.length();
                let base = tip - direction * (13.0 * scale);
                let color = if active == Some((mode, i)) || hovered == Some((mode, i)) {
                    egui::Color32::YELLOW
                } else {
                    AXIS_COLORS[i]
                };
                painter.line_segment(
                    [h.origin, if mode == Mode::Resize { tip } else { base }],
                    egui::Stroke::new(5.0 * scale, egui::Color32::BLACK),
                );
                painter.line_segment(
                    [h.origin, if mode == Mode::Resize { tip } else { base }],
                    egui::Stroke::new(3.0 * scale, color),
                );
                let terminal = if mode == Mode::Resize {
                    // Cuadrado de 7 puntos centrado en el extremo; hit mayor para usabilidad.
                    let a = direction * 3.5;
                    let b = normal * 3.5;
                    vec![tip + a + b, tip - a + b, tip - a - b, tip + a - b]
                } else {
                    vec![tip, base + normal * 6.0, base - normal * 6.0]
                };
                painter.add(egui::Shape::convex_polygon(
                    terminal,
                    color,
                    egui::Stroke::new(1.0, egui::Color32::BLACK),
                ));
                painter.text(
                    tip + direction * (10.0 * scale + 2.0),
                    egui::Align2::CENTER_CENTER,
                    ["X", "Y", "Z"][i],
                    egui::FontId::proportional(if mode == Mode::Resize { 10.0 } else { 14.0 }),
                    color,
                );
            }
            let radius = 4.0 * scale;
            painter.circle_filled(h.origin, radius, egui::Color32::WHITE);
            painter.circle_stroke(
                h.origin,
                radius,
                egui::Stroke::new(1.0, egui::Color32::BLACK),
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn labels_follow_tree_selection_and_individual_visibility() {
        let mut project = Project::default();
        for name in ["Uno", "Dos", "Tres"] {
            project
                .obstacles
                .push(crate::project::obstacle::Obstacle::new(name.into()));
        }
        project.obstacles[1].visible = false;
        // Un obstaculo inactivo sigue siendo editable y visible si su ojo esta activo.
        project.obstacles[0].active = false;
        project.selection = Selection::Workspace;
        for visible in [false, true] {
            project.workspace.visible = visible;
            assert_eq!(
                label_obstacles(&project)
                    .map(|o| o.name.as_str())
                    .collect::<Vec<_>>(),
                vec!["Uno", "Tres"]
            );
        }
        project.selection = Selection::Obstacle(2);
        assert_eq!(label_obstacles(&project).next().unwrap().name, "Tres");
        assert_eq!(label_obstacles(&project).count(), 1);
        for selection in [
            Selection::Obstacle(1),
            Selection::Obstacle(99),
            Selection::Stock,
            Selection::Origin,
            Selection::Model,
            Selection::Operations,
        ] {
            project.selection = selection;
            assert_eq!(label_obstacles(&project).count(), 0);
        }
    }

    #[test]
    fn selected_label_anchor_and_projection() {
        assert_eq!(
            label_top_center([-10.0, 4.0, 3.0], [20.0, 8.0, 9.0]),
            [5.0, 6.0, 9.0]
        );
        let rect = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(400.0, 200.0));
        assert_eq!(
            label_screen_point(rect, Mat4::IDENTITY, glam::Vec3::ZERO),
            Some(rect.center())
        );
        assert_eq!(
            label_screen_point(rect, Mat4::IDENTITY, glam::Vec3::new(0.5, 0.5, 0.0)),
            Some(egui::pos2(300.0, 50.0))
        );
        assert!(label_screen_point(rect, Mat4::IDENTITY, glam::Vec3::new(0.0, 0.0, 2.0)).is_none());
        assert!(label_screen_point(rect, Mat4::IDENTITY, glam::Vec3::new(2.0, 0.0, 0.0)).is_none());
        let perspective = Mat4::perspective_rh_gl(0.9, 2.0, 0.01, 100.0);
        assert!(label_screen_point(rect, perspective, glam::Vec3::Z).is_none());
        assert_eq!(
            label_screen_point(rect, perspective, -glam::Vec3::Z),
            Some(rect.center())
        );
    }

    #[test]
    fn resize_snap_positive_and_preserves_origin() {
        use crate::options::GizmoSnap::*;
        assert_eq!(Mode::Resize.length(), Mode::Translate.length() * 0.5);
        assert_eq!(edited_size(20.0, -30.0, Free), MIN_SIZE_MM);
        assert_eq!(edited_size(20.0, -30.0, OneMm), 1.0);
        assert_eq!(edited_size(20.0, -30.0, TenMm), 10.0);
        assert!((edited_size(2.25, 0.12, TenthMm) - 2.4).abs() < 1e-12);
        assert_eq!(edited_size(2.25, 0.125, Free), 2.375);
        assert!(edited_size(1.0, f64::INFINITY, OneMm).is_infinite());
        let mut o = crate::project::obstacle::Obstacle::new("Tope".into());
        o.offset = [-2.5, 4.5, 0.0];
        let before = o.offset;
        let mut values = Mode::Resize.values(&o);
        values[2] = edited_size(values[2], 8.0, OneMm);
        Mode::Resize.set(&mut o, values);
        assert_eq!(o.offset, before);
        assert_eq!(o.size, [20.0, 20.0, 18.0]);
        assert!(o.bounds([0.0; 3]).is_ok());
    }

    #[test]
    fn absolute_snap_and_z_floor() {
        use crate::options::GizmoSnap::*;
        assert_eq!(edited_axis(2.25, 0.0, 0, OneMm), 2.0);
        assert_eq!(edited_axis(2.25, 0.5, 0, OneMm), 3.0);
        assert_eq!(edited_axis(-2.25, -0.5, 1, OneMm), -3.0);
        assert_eq!(edited_axis(3.0, 3.0, 0, TenMm), 10.0);
        assert!((edited_axis(2.25, 0.12, 0, TenthMm) - 2.4).abs() < 1e-12);
        assert_eq!(edited_axis(2.25, 0.125, 0, Free), 2.375);
        assert_eq!(edited_axis(2.25, -20.0, 2, Free), 0.0);
        assert_eq!(edited_axis(2.25, -20.0, 2, TenMm), 0.0);
        assert_eq!(edited_axis(2.25, 3.75, 2, OneMm), 6.0);
        // Una edicion Z corrige el valor legado incluso si vuelve al origen del gesto.
        assert_eq!(edited_axis(-3.0, 0.0, 2, OneMm), 0.0);
        assert_eq!(edited_axis(-3.0, 0.2, 2, OneMm), 0.0);
        assert!(edited_axis(1.0, f64::INFINITY, 2, OneMm).is_infinite());
    }

    #[test]
    fn orthographic_scale_and_view_aligned_axis() {
        let rect = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(400.0, 200.0));
        let h = projected_handles(rect, Mat4::IDENTITY, glam::Vec3::ZERO, 0.01).unwrap();
        assert_eq!(h.origin, rect.center());
        assert!(h.axes[2].is_none());
        assert!((h.axes[0].unwrap().displacement(20.0).unwrap() - 10.0).abs() < 1e-10);
        assert!((h.axes[1].unwrap().displacement(-20.0).unwrap() + 20.0).abs() < 1e-10);
        assert_eq!(
            h.hit(h.origin + egui::vec2(50.0, 1.0), Mode::Translate)
                .map(|v| v.0),
            Some(0)
        );
        assert!(h.hit(h.origin, Mode::Translate).is_none());
        assert!(
            h.hit(h.origin + egui::vec2(50.0, 30.0), Mode::Translate)
                .is_none()
        );
        assert!(
            h.hit(h.origin + egui::vec2(50.0, 1.0), Mode::Resize)
                .is_none()
        );
        assert_eq!(
            h.hit(h.origin + egui::vec2(38.0, 0.0), Mode::Resize)
                .map(|v| v.0),
            Some(0)
        );
    }

    #[test]
    fn perspective_inverts_projected_motion_in_both_directions() {
        let rect = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(400.0, 400.0));
        let mvp = Mat4::perspective_rh_gl(0.9, 1.0, 0.01, 100.0);
        let point = glam::Vec3::new(0.8, 0.3, -3.0);
        let scale = 0.01;
        let h = projected_handles(rect, mvp, point, scale).unwrap();
        let axis = h.axes[2].unwrap();
        for mm in [-40.0, 50.0] {
            let moved = point + glam::Vec3::Z * (scale * mm) as f32;
            let after = projected_handles(rect, mvp, moved, scale).unwrap();
            let pixels = f64::from((after.origin - h.origin).dot(axis.direction));
            assert!((axis.displacement(pixels).unwrap() - mm).abs() < 0.001);
        }
        assert!(
            axis.displacement(axis.pixels_per_mm / axis.w_rate)
                .is_none()
        );
    }

    #[test]
    fn cancel_restores_only_original_obstacle_without_overwriting_other_edits() {
        let mut project = Project::default();
        let mut obstacle = crate::project::obstacle::Obstacle::new("Tope".into());
        obstacle.offset = [9.0, 2.0, 3.0];
        let id = obstacle.id.clone();
        project.obstacles.push(obstacle);
        let drag = || Drag {
            mode: Mode::Translate,
            other: [20.0, 20.0, 10.0],
            session: 0,
            snap: crate::options::GizmoSnap::Free,
            moved: false,
            id: id.clone(),
            axis_index: 0,
            axis: Axis {
                direction: egui::vec2(1.0, 0.0),
                pixels_per_mm: 1.0,
                w_rate: 0.0,
            },
            start_pointer: egui::Pos2::ZERO,
            original: [1.0, 2.0, 3.0],
            last: [9.0, 2.0, 3.0],
            stock_min: [0.0; 3],
            mvp: Mat4::IDENTITY,
            rect: egui::Rect::from_min_size(egui::Pos2::ZERO, egui::Vec2::ZERO),
        };
        let mut gizmo = ObstacleGizmo {
            drag: Some(drag()),
            captured: true,
        };
        gizmo.cancel(&mut project);
        assert_eq!(project.obstacles[0].offset, [1.0, 2.0, 3.0]);
        assert!(gizmo.captured);
        project.obstacles[0].offset = [12.0, 2.0, 3.0];
        gizmo.drag = Some(drag());
        gizmo.cancel(&mut project);
        assert_eq!(project.obstacles[0].offset, [12.0, 2.0, 3.0]);
        // La misma captura restaura dimensiones, sin mover el origen.
        let mut resize = drag();
        resize.mode = Mode::Resize;
        resize.other = project.obstacles[0].offset;
        resize.original = [20.0, 20.0, 10.0];
        resize.last = [30.0, 20.0, 10.0];
        project.obstacles[0].size = resize.last;
        gizmo.drag = Some(resize);
        gizmo.cancel(&mut project);
        assert_eq!(project.obstacles[0].size, [20.0, 20.0, 10.0]);
        assert_eq!(project.obstacles[0].offset, [12.0, 2.0, 3.0]);
    }
}
