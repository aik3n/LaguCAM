//! Edicion grafica de los cuatro margenes exteriores del montaje.
use crate::{
    gizmo_projection::Axis,
    options::SnapRule,
    project::{Project, selection::Selection, workspace::Workspace},
};
use eframe::egui;
use glam::{DMat4, DVec4, Mat4};

const HIT: f32 = 8.0;
const LENGTH: f32 = 34.0;
const ACTIVE: egui::Color32 = egui::Color32::from_rgb(255, 220, 125);
const COLORS: [egui::Color32; 2] = [
    egui::Color32::from_rgb(255, 108, 108),
    egui::Color32::from_rgb(105, 235, 155),
];

#[derive(Clone, Copy, PartialEq)]
struct Frame {
    session: u64,
    stock_min: [f64; 3],
    stock_max: [f64; 3],
    model_min: [f64; 3],
    model_max: [f64; 3],
}
pub(crate) fn snap_context(project: &Project) -> bool {
    context(project).is_some()
}

fn context(project: &Project) -> Option<Frame> {
    if project.selection != Selection::Workspace || !project.workspace.visible {
        return None;
    }
    let stock = project.stock.as_ref()?;
    let model = project.model.as_ref()?;
    let max = stock.max()?;
    project.workspace.rectangle(stock.min, max).ok()?;
    Some(Frame {
        session: project.model_session,
        stock_min: stock.min,
        stock_max: max,
        model_min: model.bounds.min,
        model_max: model.bounds.max,
    })
}
fn edited(original: Workspace, index: usize, delta: f64, snap: SnapRule) -> Option<Workspace> {
    let value = snap.apply(original.margins[index], delta);
    if !value.is_finite() {
        return None;
    }
    let mut next = original;
    next.margins[index] = value.max(0.0);
    next.validate().ok()?;
    Some(next)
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
    rect.expand(100000.0).contains(pos).then_some(pos)
}
#[derive(Clone, Copy)]
struct Handle {
    index: usize,
    start: egui::Pos2,
    tip: egui::Pos2,
    projection: Axis,
    edge: [egui::Pos2; 2],
}
fn handles(
    project: &Project,
    rect: egui::Rect,
    mvp: Mat4,
    reserved: &[Option<egui::Rect>],
) -> Vec<Handle> {
    let Some(f) = context(project) else {
        return Vec::new();
    };
    let Some(model) = project.model.as_ref() else {
        return Vec::new();
    };
    let Ok(r) = project.workspace.rectangle(f.stock_min, f.stock_max) else {
        return Vec::new();
    };
    let span = model
        .bounds
        .dimensions()
        .into_iter()
        .fold(0.0_f64, f64::max);
    if !span.is_finite() || span <= 0.0 {
        return Vec::new();
    }
    let m = DMat4::from_cols_array(&mvp.to_cols_array().map(f64::from));
    let dirs = [0, 1, 2].map(|i| {
        let mut v = DVec4::ZERO;
        v[i] = 2.0 / span;
        m * v
    });
    let mut out = Vec::with_capacity(4);
    for index in 0..4 {
        let axis = index / 2;
        let high = index % 2 == 1;
        let mut center = [
            r.min[0] * 0.5 + r.max[0] * 0.5,
            r.min[1] * 0.5 + r.max[1] * 0.5,
            r.z,
        ];
        center[axis] = if high { r.max[axis] } else { r.min[axis] };
        let Some(v) = model.visual_point(center) else {
            continue;
        };
        let p = m * v.as_dvec3().extend(1.0);
        let Some(start) = screen(rect, p) else {
            continue;
        };
        let Some(projection) = Axis::from_clip(rect, p, dirs[axis] * if high { 1.0 } else { -1.0 })
        else {
            continue;
        };
        let strongest = dirs
            .iter()
            .filter_map(|q| Axis::from_clip(rect, p, *q))
            .map(|a| a.pixels_per_mm)
            .fold(0.0_f64, f64::max);
        if projection.pixels_per_mm < strongest * 0.12 {
            continue;
        }
        let tip = start + projection.direction * LENGTH;
        if !rect.contains(start)
            || !rect.shrink(HIT).contains(tip)
            || reserved
                .iter()
                .flatten()
                .any(|r| r.expand(HIT).contains(tip))
        {
            continue;
        }
        let other = 1 - axis;
        let edge = [r.min[other], r.max[other]].map(|value| {
            let mut q = center;
            q[other] = value;
            screen(rect, m * model.visual_point(q)?.as_dvec3().extend(1.0))
        });
        let [Some(a), Some(b)] = edge else {
            continue;
        };
        out.push(Handle {
            index,
            start,
            tip,
            projection,
            edge: [a, b],
        });
    }
    out
}
fn pick(hs: &[Handle], p: egui::Pos2) -> Option<Handle> {
    hs.iter()
        .copied()
        .filter(|h| h.tip.distance(p) <= HIT)
        .min_by(|a, b| a.tip.distance_sq(p).total_cmp(&b.tip.distance_sq(p)))
}
struct Drag {
    index: usize,
    projection: Axis,
    start: egui::Pos2,
    original: Workspace,
    last: Workspace,
    frame: Frame,
    rect: egui::Rect,
    mvp: Mat4,
    snap: SnapRule,
    moved: bool,
}
#[derive(Default)]
pub(crate) struct WorkspaceGizmo {
    drag: Option<Drag>,
    captured: bool,
}
impl WorkspaceGizmo {
    pub(crate) fn cancel(&mut self, project: &mut Project) {
        if let Some(d) = self.drag.take()
            && project.model_session == d.frame.session
            && project.workspace == d.last
        {
            project.workspace = d.original;
        }
    }
    pub(crate) fn update(
        &mut self,
        ui: &egui::Ui,
        project: &mut Project,
        rect: egui::Rect,
        mvp: Mat4,
        can_start: bool,
        enabled: bool,
        snap: SnapRule,
        reserved: &[Option<egui::Rect>],
    ) -> bool {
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
        if self.captured
            && ui
                .ctx()
                .input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Escape))
        {
            self.cancel(project);
            ui.ctx().request_repaint();
        }
        if let Some(d) = &self.drag {
            if !enabled
                || !focused
                || d.rect != rect
                || d.mvp != mvp
                || context(project) != Some(d.frame)
                || project.workspace != d.last
                || (!down && !released)
            {
                self.cancel(project);
                ui.ctx().request_repaint();
            }
        }
        if !self.captured
            && enabled
            && focused
            && can_start
            && pressed
            && let Some(p) = pointer
            && let Some(h) = pick(&handles(project, rect, mvp, reserved), p)
            && let Some(frame) = context(project)
        {
            self.drag = Some(Drag {
                index: h.index,
                projection: h.projection,
                start: p,
                original: project.workspace,
                last: project.workspace,
                frame,
                rect,
                mvp,
                snap,
                moved: false,
            });
            self.captured = true;
            blocked = true;
            ui.ctx().request_repaint();
        }
        if let Some(d) = &mut self.drag {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
            if let Some(p) = pointer {
                let pixels = (p - d.start).dot(d.projection.direction);
                d.moved |= pixels.abs() >= 1.0;
                if d.moved
                    && let Some(delta) = d.projection.displacement(f64::from(pixels))
                    && let Some(next) = edited(d.original, d.index, delta, d.snap)
                    && next != d.last
                    && let Ok(r) = next.rectangle(d.frame.stock_min, d.frame.stock_max)
                    && let Some(model) = &project.model
                    && r.corners()
                        .into_iter()
                        .all(|p| model.visual_point(p).is_some())
                {
                    project.workspace = next;
                    d.last = next;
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
    pub(crate) fn paint(
        &self,
        ui: &egui::Ui,
        project: &Project,
        rect: egui::Rect,
        mvp: Mat4,
        pointer: Option<egui::Pos2>,
        enabled: bool,
        reserved: &[Option<egui::Rect>],
    ) {
        if !enabled {
            return;
        }
        let hs = handles(project, rect, mvp, reserved);
        let hover = if self.captured {
            None
        } else {
            pointer.and_then(|p| pick(&hs, p)).map(|h| h.index)
        };
        if hover.is_some() {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grab);
        }
        let active = self.drag.as_ref().map(|d| d.index).or(hover);
        let painter = ui.painter().with_clip_rect(rect);
        for h in hs {
            let strong = active == Some(h.index);
            let color = if strong { ACTIVE } else { COLORS[h.index / 2] };
            let dark = egui::Color32::from_rgb(26, 43, 53);
            if strong {
                painter.line_segment(h.edge, egui::Stroke::new(2.5, ACTIVE));
                painter.circle_filled(
                    h.tip,
                    12.0,
                    egui::Color32::from_rgba_unmultiplied(255, 210, 110, 65),
                );
            }
            painter.line_segment([h.start, h.tip], egui::Stroke::new(4.0, dark));
            painter.line_segment([h.start, h.tip], egui::Stroke::new(2.0, color));
            painter.rect_filled(
                egui::Rect::from_center_size(h.tip, egui::vec2(12.0, 12.0)),
                2.0,
                dark,
            );
            painter.rect_filled(
                egui::Rect::from_center_size(h.tip, egui::vec2(8.0, 8.0)),
                1.0,
                color,
            );
            if strong {
                let label = format!(
                    "{}{}: {:.3} mm",
                    ["X", "Y"][h.index / 2],
                    if h.index % 2 == 0 { "−" } else { "+" },
                    project.workspace.margins[h.index]
                );
                let galley = painter.layout_no_wrap(
                    label,
                    egui::FontId::proportional(12.0),
                    egui::Color32::WHITE,
                );
                let pos = egui::pos2(
                    (h.tip.x + 10.0)
                        .min(rect.right() - galley.size().x - 6.0)
                        .max(rect.left() + 6.0),
                    (h.tip.y - 22.0).max(rect.top() + 6.0),
                );
                painter.rect_filled(
                    egui::Rect::from_min_size(pos, galley.size()).expand(4.0),
                    3.0,
                    egui::Color32::from_rgb(26, 43, 53),
                );
                painter.galley(pos, galley, egui::Color32::WHITE);
            }
        }
    }
}
