//! Planos nominales de movimientos; edicion de despejes, nunca verificacion de colisiones.
use crate::{gizmo_projection::Axis, options::SnapRule, project::Project};
use eframe::egui;
use glam::{DMat4, DVec4, Mat4};

const LENGTH: f32 = 34.0;
const HIT: f32 = 8.0;
const SAFETY: egui::Color32 = egui::Color32::from_rgb(125, 246, 202);
const APPROACH: egui::Color32 = egui::Color32::from_rgb(255, 211, 119);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Target {
    Clearance,
    Approach(usize),
}

#[derive(Clone, Copy, PartialEq)]
struct Geometry {
    session: u64,
    model_min: [f64; 3],
    model_max: [f64; 3],
    stock_min: [f64; 3],
    stock_max: [f64; 3],
    min: [f64; 2],
    max: [f64; 2],
    reference: f64,
    scale: f64,
}

fn reference_z(model_top: f64, stock_top: f64) -> Option<f64> {
    (model_top.is_finite() && stock_top.is_finite()).then(|| model_top.max(stock_top))
}

impl Geometry {
    fn new(project: &Project) -> Option<Self> {
        let model = project.model.as_ref()?;
        let stock = project.stock.as_ref()?;
        stock.validate().ok()?;
        let stock_max = stock.max()?;
        let span = model
            .bounds
            .dimensions()
            .into_iter()
            .fold(0.0_f64, f64::max);
        if !span.is_finite() || span <= 0.0 {
            return None;
        }
        let min = std::array::from_fn(|i| model.bounds.min[i].min(stock.min[i]));
        let max = std::array::from_fn(|i| model.bounds.max[i].max(stock_max[i]));
        Some(Self {
            session: project.model_session,
            model_min: model.bounds.min,
            model_max: model.bounds.max,
            stock_min: stock.min,
            stock_max,
            min,
            max,
            reference: reference_z(model.bounds.max[2], stock_max[2])?,
            scale: 2.0 / span,
        })
    }

    fn points(self, offset: f64) -> [[f64; 3]; 4] {
        let z = self.reference + offset;
        let [x0, y0] = self.min;
        let [x1, y1] = self.max;
        [[x0, y0, z], [x1, y0, z], [x1, y1, z], [x0, y1, z]]
    }

    fn center(self, offset: f64) -> [f64; 3] {
        [
            self.min[0] * 0.5 + self.max[0] * 0.5,
            self.min[1] * 0.5 + self.max[1] * 0.5,
            self.reference + offset,
        ]
    }
}

fn matrix(mvp: Mat4) -> DMat4 {
    DMat4::from_cols_array(&mvp.to_cols_array().map(f64::from))
}

fn screen(rect: egui::Rect, p: DVec4) -> Option<egui::Pos2> {
    if !p.is_finite() || p.w <= 0.0 {
        return None;
    }
    let n = p.truncate() / p.w;
    if !n.is_finite() || !(-1.0..=1.0).contains(&n.z) {
        return None;
    }
    let pos = rect.center()
        + egui::vec2(
            (n.x * f64::from(rect.width()) * 0.5) as f32,
            (-n.y * f64::from(rect.height()) * 0.5) as f32,
        );
    (pos.x.is_finite() && pos.y.is_finite() && rect.expand(100_000.0).contains(pos)).then_some(pos)
}

fn project_point(project: &Project, m: DMat4, physical: [f64; 3]) -> Option<DVec4> {
    Some(
        m * project
            .model
            .as_ref()?
            .visual_point(physical)?
            .as_dvec3()
            .extend(1.0),
    )
}

#[derive(Clone, Copy)]
struct Handle {
    origin: egui::Pos2,
    tip: egui::Pos2,
    axis: Axis,
}

fn handle(
    project: &Project,
    g: Geometry,
    offset: f64,
    rect: egui::Rect,
    mvp: Mat4,
    reserved: &[Option<egui::Rect>],
) -> Option<Handle> {
    let m = matrix(mvp);
    let p = project_point(project, m, g.center(offset))?;
    let origin = screen(rect, p)?;
    let axis = Axis::from_clip(rect, p, m * DVec4::new(0.0, 0.0, g.scale, 0.0))?;
    let strongest = [
        DVec4::new(g.scale, 0.0, 0.0, 0.0),
        DVec4::new(0.0, g.scale, 0.0, 0.0),
    ]
    .into_iter()
    .filter_map(|v| Axis::from_clip(rect, p, m * v))
    .map(|a| a.pixels_per_mm)
    .fold(0.0_f64, f64::max);
    if axis.pixels_per_mm < strongest * 0.12 {
        return None;
    }
    let tip = origin + axis.direction * LENGTH;
    if !rect.shrink(HIT).contains(tip)
        || !rect.contains(origin)
        || reserved
            .iter()
            .flatten()
            .any(|r| r.expand(HIT).contains(tip) || r.expand(HIT).contains(origin))
    {
        return None;
    }
    Some(Handle { origin, tip, axis })
}

fn hit(h: Handle, p: egui::Pos2) -> bool {
    let delta = p - h.origin;
    let along = delta.dot(h.axis.direction);
    (10.0..=LENGTH + HIT).contains(&along)
        && (delta - h.axis.direction * along.clamp(10.0, LENGTH)).length() <= HIT
}

pub(crate) fn snap_context(project: &Project) -> bool {
    Geometry::new(project).is_some()
}

fn candidate(original: f64, delta: f64, snap: SnapRule) -> Option<f64> {
    let value = snap.apply(original, delta);
    value.is_finite().then(|| value.clamp(0.01, 1_000_000.0))
}

fn valid(project: &Project, target: Target, g: Geometry, offset: f64) -> bool {
    if !offset.is_finite()
        || offset < 0.01
        || offset > 1_000_000.0
        || !(g.reference + offset).is_finite()
        || g.reference + offset <= g.reference
    {
        return false;
    }
    match target {
        Target::Clearance => project.validate_clearance_for_operations(offset).is_ok(),
        Target::Approach(_) => {
            offset < project.clearance_mm
                && g.reference + offset < g.reference + project.clearance_mm
        }
    }
}

struct Drag {
    target: Target,
    geometry: Geometry,
    original: f64,
    preview: f64,
    clearance: f64,
    axis: Axis,
    pointer: egui::Pos2,
    snap: SnapRule,
    rect: egui::Rect,
    mvp: Mat4,
    moved: bool,
}

#[derive(Default)]
pub(crate) struct HeightGizmo {
    drag: Option<Drag>,
    captured: bool,
}

impl HeightGizmo {
    pub(crate) fn cancel(&mut self) {
        self.drag = None;
    }

    // No escribe durante el gesto. El llamante confirma solo una vez al soltar.
    pub(crate) fn update(
        &mut self,
        ui: &egui::Ui,
        project: &Project,
        current: Option<(Target, f64)>,
        rect: egui::Rect,
        mvp: Mat4,
        can_start: bool,
        enabled: bool,
        snap: SnapRule,
        reserved: &[Option<egui::Rect>],
    ) -> (bool, Option<(Target, f64)>) {
        let (pressed, down, released, pointer, focused) = ui.ctx().input(|i| {
            let b = egui::PointerButton::Primary;
            (
                i.pointer.button_pressed(b),
                i.pointer.button_down(b),
                i.pointer.button_released(b),
                i.pointer.interact_pos(),
                i.raw.focused,
            )
        });
        let mut blocked = self.captured;
        let g = Geometry::new(project);
        if self.captured
            && ui
                .ctx()
                .input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Escape))
        {
            self.cancel();
            ui.ctx().request_repaint();
        }
        if let Some(d) = &self.drag {
            if !enabled
                || !focused
                || (!down && !released)
                || g != Some(d.geometry)
                || current != Some((d.target, d.original))
                || project.clearance_mm != d.clearance
                || d.rect != rect
                || d.mvp != mvp
            {
                self.cancel();
                ui.ctx().request_repaint();
            }
        }
        if !self.captured
            && enabled
            && focused
            && can_start
            && pressed
            && let (Some((target, original)), Some(g), Some(pointer)) = (current, g, pointer)
            && let Some(h) = handle(project, g, original, rect, mvp, reserved)
            && hit(h, pointer)
        {
            self.drag = Some(Drag {
                target,
                geometry: g,
                original,
                preview: original,
                clearance: project.clearance_mm,
                axis: h.axis,
                pointer,
                snap,
                rect,
                mvp,
                moved: false,
            });
            self.captured = true;
            blocked = true;
            ui.ctx().request_repaint();
        }
        let mut change = None;
        if let Some(d) = &mut self.drag {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
            if let Some(pointer) = pointer {
                let pixels = (pointer - d.pointer).dot(d.axis.direction);
                d.moved |= pixels.abs() > 0.5;
                if d.moved
                    && let Some(delta) = d.axis.displacement(f64::from(pixels))
                    && let Some(value) = candidate(d.original, delta, d.snap)
                    && valid(project, d.target, d.geometry, value)
                    && d.preview != value
                {
                    d.preview = value;
                    ui.ctx().request_repaint();
                }
            }
            if released {
                if d.preview != d.original && valid(project, d.target, d.geometry, d.preview) {
                    change = Some((d.target, d.preview));
                }
                self.drag = None;
                ui.ctx().request_repaint();
            }
        }
        if self.captured && !down {
            self.captured = false;
            ui.ctx().request_repaint();
        }
        (blocked, change)
    }

    pub(crate) fn paint(
        &self,
        ui: &egui::Ui,
        project: &Project,
        current: Option<(Target, f64)>,
        rect: egui::Rect,
        mvp: Mat4,
        pointer: Option<egui::Pos2>,
        enabled: bool,
        reserved: &[Option<egui::Rect>],
    ) {
        let Some((target, original)) = current else {
            return;
        };
        let Some(g) = Geometry::new(project) else {
            return;
        };
        let offset = self
            .drag
            .as_ref()
            .filter(|d| d.target == target && d.original == original && d.geometry == g)
            .map_or(original, |d| d.preview);
        let global = if target == Target::Clearance {
            offset
        } else {
            project.clearance_mm
        };
        let m = matrix(mvp);
        let painter = ui.painter().with_clip_rect(rect);
        if matches!(target, Target::Approach(_)) {
            paint_plane(
                ui,
                &painter,
                project,
                g,
                rect,
                m,
                offset,
                APPROACH,
                "Aproximación nominal",
                reserved,
                false,
            );
        }
        paint_plane(
            ui,
            &painter,
            project,
            g,
            rect,
            m,
            global,
            SAFETY,
            "Seguridad global",
            reserved,
            true,
        );
        if !enabled {
            return;
        }
        let Some(h) = handle(project, g, offset, rect, mvp, reserved) else {
            return;
        };
        let active = self.drag.as_ref().is_some_and(|d| d.target == target);
        let hovered = !self.captured && pointer.is_some_and(|p| hit(h, p));
        let color = if target == Target::Clearance {
            SAFETY
        } else {
            APPROACH
        };
        if hovered {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grab);
        }
        if active || hovered {
            painter.circle_filled(
                h.tip,
                11.0,
                egui::Color32::from_rgba_unmultiplied(color.r(), color.g(), color.b(), 64),
            );
            painter.line_segment(
                [h.origin, h.tip],
                egui::Stroke::new(
                    6.0,
                    egui::Color32::from_rgba_unmultiplied(color.r(), color.g(), color.b(), 64),
                ),
            );
        }
        painter.line_segment(
            [h.origin, h.tip],
            egui::Stroke::new(4.0, egui::Color32::from_rgb(32, 54, 65)),
        );
        painter.line_segment([h.origin, h.tip], egui::Stroke::new(2.0, color));
        let square = egui::Rect::from_center_size(h.tip, egui::vec2(9.0, 9.0));
        painter.rect_filled(square.expand(1.0), 2.0, egui::Color32::from_rgb(32, 54, 65));
        painter.rect_filled(square, 1.0, color);
    }
}

#[allow(clippy::too_many_arguments)]
fn paint_plane(
    ui: &egui::Ui,
    painter: &egui::Painter,
    project: &Project,
    g: Geometry,
    rect: egui::Rect,
    m: DMat4,
    offset: f64,
    color: egui::Color32,
    name: &str,
    reserved: &[Option<egui::Rect>],
    upper_label: bool,
) {
    let Some(mut points) = g
        .points(offset)
        .into_iter()
        .map(|p| screen(rect, project_point(project, m, p)?))
        .collect::<Option<Vec<_>>>()
    else {
        return;
    };
    // egui requiere poligonos convexos con orden horario en pantalla.
    let v = points[1] - points[0];
    let w = points[2] - points[0];
    if v.x * w.y - v.y * w.x < 0.0 {
        points.reverse();
    }
    // Overlay: se muestra incluso cuando el STL o el material ocultan el plano.
    painter.add(egui::Shape::convex_polygon(
        points.clone(),
        egui::Color32::from_rgba_unmultiplied(color.r(), color.g(), color.b(), 26),
        egui::Stroke::NONE,
    ));
    for i in 0..4 {
        painter.line_segment(
            [points[i], points[(i + 1) % 4]],
            egui::Stroke::new(1.4, color),
        );
    }
    let units = crate::work_units::current(ui.ctx());
    let text = format!("{} · +{}", name, units.length(offset, 3));
    let galley = painter.layout_no_wrap(text, egui::FontId::proportional(12.0), color);
    let right = points
        .iter()
        .copied()
        .max_by(|a, b| a.x.total_cmp(&b.x))
        .unwrap();
    let size = galley.size() + egui::vec2(10.0, 6.0);
    if size.x > rect.width() || size.y > rect.height() {
        return;
    }
    let preferred = right + egui::vec2(8.0, if upper_label { -size.y - 5.0 } else { 5.0 });
    let left = preferred.x.clamp(rect.left(), rect.right() - size.x);
    let top = preferred.y.clamp(rect.top(), rect.bottom() - size.y);
    let label = egui::Rect::from_min_size(egui::pos2(left, top), size);
    if reserved.iter().flatten().any(|r| r.intersects(label)) {
        return;
    }
    painter.rect_filled(
        label,
        3.0,
        egui::Color32::from_rgba_unmultiplied(25, 39, 49, 205),
    );
    painter.galley(label.min + egui::vec2(5.0, 3.0), galley, color);
}

#[cfg(test)]
mod tests {
    use crate::options::GizmoSnap;
    use super::*;
    #[test]
    fn reference_uses_highest_top_and_rejects_nonfinite() {
        assert_eq!(reference_z(-4.0, -2.0), Some(-2.0));
        assert_eq!(reference_z(12.0, 8.0), Some(12.0));
        assert_eq!(reference_z(f64::NAN, 8.0), None);
    }
    #[test]
    fn snap_is_absolute_offset_not_delta() {
        assert_eq!(candidate(2.3, 0.9, SnapRule::new(GizmoSnap::OneMm, true)), Some(3.0));
        assert!((candidate(2.3, 0.9, SnapRule::new(GizmoSnap::Free, true)).unwrap() - 3.2).abs() < 1e-12);
        assert_eq!(candidate(2.0, -5.0, SnapRule::new(GizmoSnap::OneMm, true)), Some(0.01));
        assert_eq!(candidate(2.0, f64::NAN, SnapRule::new(GizmoSnap::Free, true)), None);
    }
    #[test]
    fn projection_of_vertical_axis_is_exact_in_ortho() {
        let rect = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(200.0, 100.0));
        let axis = Axis::from_clip(
            rect,
            DVec4::new(0.0, 0.0, 0.0, 1.0),
            DVec4::new(0.0, 0.02, 0.0, 0.0),
        )
        .unwrap();
        assert!((axis.displacement(7.0).unwrap() - 7.0).abs() < 1e-10);
    }
}
