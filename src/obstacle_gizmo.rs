//! Manipulador de traslacion del obstaculo seleccionado en el arbol.
//! El calculo es local al visor; no utiliza coordenadas CNC ni geometria CAM.
use crate::project::{Project, selection::Selection};
use eframe::egui;
use glam::{DVec4, Mat4};

const LENGTH: f32 = 76.0;
const HIT_RADIUS: f32 = 8.0;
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

fn handles(project: &Project, rect: egui::Rect, mvp: Mat4) -> Option<Handles> {
    let Selection::Obstacle(index) = project.selection else {
        return None;
    };
    let obstacle = project.obstacles.get(index)?;
    if !obstacle.visible {
        return None;
    }
    let model = project.model.as_ref()?;
    let stock = project.stock.as_ref()?;
    let (min, _) = obstacle.bounds(stock.min).ok()?;
    let span = model
        .bounds
        .dimensions()
        .into_iter()
        .fold(0.0_f64, f64::max);
    projected_handles(rect, mvp, model.visual_point(min)?, 2.0 / span)
}

impl Handles {
    fn hit(&self, pointer: egui::Pos2) -> Option<usize> {
        let delta = pointer - self.origin;
        self.axes
            .iter()
            .enumerate()
            .filter_map(|(i, axis)| {
                let axis = (*axis)?;
                let along = delta.dot(axis.direction);
                // No capturar el centro: solo las flechas, incluido su extremo.
                if !(12.0..=LENGTH + HIT_RADIUS).contains(&along) {
                    return None;
                }
                let distance = (delta - axis.direction * along.clamp(12.0, LENGTH)).length();
                (distance <= HIT_RADIUS).then_some((i, distance))
            })
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map(|(i, _)| i)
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
            && obstacle.offset == drag.last
        {
            obstacle.offset = drag.original;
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
                && matches!(project.selection, Selection::Obstacle(i) if project.obstacles.get(i).is_some_and(|o| o.visible && o.id == drag.id && o.offset == drag.last));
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
            && let Some(h) = handles(project, rect, mvp)
            && let Some(axis_index) = h.hit(pointer)
            && let Some(axis) = h.axes[axis_index]
            && let Selection::Obstacle(index) = project.selection
            && let Some(stock) = &project.stock
        {
            let obstacle = &project.obstacles[index];
            self.drag = Some(Drag {
                session: project.model_session,
                snap,
                moved: false,
                id: obstacle.id.clone(),
                axis_index,
                axis,
                start_pointer: pointer,
                original: obstacle.offset,
                last: obstacle.offset,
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
                candidate.offset = drag.original;
                drag.moved |= delta != 0.0;
                if drag.moved {
                    candidate.offset[drag.axis_index] = edited_axis(
                        drag.original[drag.axis_index],
                        delta,
                        drag.axis_index,
                        drag.snap,
                    );
                }
                if candidate.bounds(drag.stock_min).is_ok() && candidate.offset != obstacle.offset {
                    obstacle.offset = candidate.offset;
                    drag.last = candidate.offset;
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
        let Some(h) = handles(project, rect, mvp) else {
            return;
        };
        let hovered = if self.captured {
            None
        } else {
            pointer.and_then(|p| h.hit(p))
        };
        if hovered.is_some() {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grab);
        }
        let painter = ui.painter().with_clip_rect(rect);
        let active = self.drag.as_ref().map(|d| d.axis_index);
        for (i, axis) in h.axes.iter().enumerate() {
            let Some(axis) = axis else {
                continue;
            };
            let direction = axis.direction;
            let normal = egui::vec2(-direction.y, direction.x);
            let tip = h.origin + direction * LENGTH;
            let base = tip - direction * 13.0;
            let color = if active == Some(i) || hovered == Some(i) {
                egui::Color32::YELLOW
            } else {
                AXIS_COLORS[i]
            };
            painter.line_segment(
                [h.origin, base],
                egui::Stroke::new(5.0, egui::Color32::BLACK),
            );
            painter.line_segment([h.origin, base], egui::Stroke::new(3.0, color));
            painter.add(egui::Shape::convex_polygon(
                vec![tip, base + normal * 6.0, base - normal * 6.0],
                color,
                egui::Stroke::new(1.0, egui::Color32::BLACK),
            ));
            painter.text(
                tip + direction * 10.0,
                egui::Align2::CENTER_CENTER,
                ["X", "Y", "Z"][i],
                egui::FontId::proportional(14.0),
                color,
            );
        }
        painter.circle_filled(h.origin, 4.0, egui::Color32::WHITE);
        painter.circle_stroke(h.origin, 4.0, egui::Stroke::new(1.0, egui::Color32::BLACK));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
        assert_eq!(h.hit(h.origin + egui::vec2(50.0, 1.0)), Some(0));
        assert_eq!(h.hit(h.origin), None);
        assert_eq!(h.hit(h.origin + egui::vec2(50.0, 30.0)), None);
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
    }
}
