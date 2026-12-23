//! Edicion de las seis caras del bruto existente, en ejes fisicos del modelo.
use crate::{
    gizmo_projection::Axis,
    options::SnapRule,
    project::{Project, selection::Selection, stock::Stock},
    stl::Bounds,
};
use eframe::egui;
use glam::{DMat4, DVec4, Mat4};

const LENGTH: f32 = 34.0;
const HIT: f32 = 8.0;
const MIN_SIZE: f64 = 0.001;
const COLORS: [egui::Color32; 3] = [
    egui::Color32::from_rgb(255, 108, 108),
    egui::Color32::from_rgb(105, 235, 155),
    egui::Color32::from_rgb(110, 183, 255),
];
const ACTIVE: egui::Color32 = egui::Color32::from_rgb(255, 220, 125);

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
struct Side {
    axis: usize,
    high: bool,
}
impl Side {
    fn sign(self) -> f64 {
        if self.high { 1.0 } else { -1.0 }
    }
    fn reference(self, b: &Bounds) -> f64 {
        if self.high {
            b.max[self.axis]
        } else {
            b.min[self.axis]
        }
    }
    fn extra(self, s: &Stock, b: &Bounds) -> Option<f64> {
        let v = if self.high {
            s.max()?[self.axis]
        } else {
            s.min[self.axis]
        };
        Some((v - self.reference(b)) * self.sign())
    }
    fn label(self) -> String {
        format!(
            "{}{}",
            ["X", "Y", "Z"][self.axis],
            if self.high { "+" } else { "−" }
        )
    }
    fn corners(self) -> [usize; 4] {
        let (a, b) = match self.axis {
            0 => (2, 4),
            1 => (1, 4),
            _ => (1, 2),
        };
        let base = if self.high { 1 << self.axis } else { 0 };
        [base, base | a, base | a | b, base | b]
    }
}
fn sides() -> impl Iterator<Item = Side> {
    (0..3).flat_map(|axis| [false, true].map(move |high| Side { axis, high }))
}

/// El snap actua sobre el extra firmado de la cara respecto al STL. No altera
/// las otras cinco caras ni exige contener el STL (igual que el editor manual).
fn edited(
    stock: &Stock,
    bounds: &Bounds,
    side: Side,
    delta: f64,
    snap: SnapRule,
) -> Option<Stock> {
    let mut next = stock.clone();
    let i = side.axis;
    let max = stock.max()?[i];
    let extra = snap.apply(side.extra(stock, bounds)?, delta);
    let value = side.reference(bounds) + side.sign() * extra;
    if !value.is_finite() {
        return None;
    }
    let gap = MIN_SIZE.min(stock.size[i]);
    if side.high {
        next.size[i] = (value - stock.min[i]).max(gap);
    } else {
        next.min[i] = value.min(max - gap);
        next.size[i] = max - next.min[i];
    }
    next.validate().ok()?;
    if next.max()?[i] <= next.min[i] {
        return None;
    }
    Some(next)
}

pub(crate) fn snap_context(project: &Project) -> bool {
    context(project).is_some()
}

fn context(project: &Project) -> Option<&Stock> {
    (project.selection == Selection::Stock).then_some(())?;
    let s = project.stock.as_ref()?;
    s.visible.then_some(())?;
    s.validate().ok()?;
    project.model.as_ref()?;
    Some(s)
}

fn screen(rect: egui::Rect, p: DVec4) -> Option<(egui::Pos2, f64)> {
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
    (pos.x.is_finite() && pos.y.is_finite() && rect.expand(100_000.0).contains(pos))
        .then_some((pos, n.z))
}
fn matrix(mvp: Mat4) -> DMat4 {
    DMat4::from_cols_array(&mvp.to_cols_array().map(f64::from))
}
#[derive(Clone, Copy)]
struct Handle {
    side: Side,
    start: egui::Pos2,
    tip: egui::Pos2,
    projection: Axis,
    depth: f64,
}
fn handles(
    project: &Project,
    rect: egui::Rect,
    mvp: Mat4,
    reserved: &[Option<egui::Rect>],
) -> Vec<Handle> {
    let Some(stock) = context(project) else {
        return Vec::new();
    };
    let Some(model) = &project.model else {
        return Vec::new();
    };
    let Some(max) = stock.max() else {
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
    let m = matrix(mvp);
    let directions = [0, 1, 2].map(|i| {
        let mut v = DVec4::ZERO;
        v[i] = 2.0 / span;
        m * v
    });
    let mut out = Vec::with_capacity(6);
    for side in sides() {
        let mut center = std::array::from_fn(|i| stock.min[i] * 0.5 + max[i] * 0.5);
        center[side.axis] = if side.high {
            max[side.axis]
        } else {
            stock.min[side.axis]
        };
        let Some(v) = model.visual_point(center) else {
            continue;
        };
        let p = m * v.as_dvec3().extend(1.0);
        let Some((start, depth)) = screen(rect, p) else {
            continue;
        };
        let Some(projection) = Axis::from_clip(rect, p, directions[side.axis] * side.sign()) else {
            continue;
        };
        let strongest = directions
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
        out.push(Handle {
            side,
            start,
            tip,
            projection,
            depth,
        });
    }
    out.sort_by(|a, b| b.depth.total_cmp(&a.depth));
    out
}
fn pick(hs: &[Handle], p: egui::Pos2) -> Option<Handle> {
    hs.iter()
        .copied()
        .filter(|h| h.tip.distance(p) <= HIT)
        .min_by(|a, b| {
            a.tip
                .distance_sq(p)
                .total_cmp(&b.tip.distance_sq(p))
                .then_with(|| a.depth.total_cmp(&b.depth))
        })
}

struct Drag {
    side: Side,
    projection: Axis,
    start: egui::Pos2,
    original: Stock,
    last: Stock,
    session: u64,
    bounds: Bounds,
    rect: egui::Rect,
    mvp: Mat4,
    snap: SnapRule,
    moved: bool,
}
#[derive(Default)]
pub(crate) struct StockGizmo {
    drag: Option<Drag>,
    captured: bool,
}
impl StockGizmo {
    pub(crate) fn cancel(&mut self, project: &mut Project) {
        if let Some(d) = self.drag.take()
            && d.session == project.model_session
            && project
                .model
                .as_ref()
                .is_some_and(|m| m.bounds.min == d.bounds.min && m.bounds.max == d.bounds.max)
            && project.stock.as_ref() == Some(&d.last)
        {
            project.stock = Some(d.original);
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
            let valid = enabled
                && focused
                && d.session == project.model_session
                && d.rect == rect
                && d.mvp == mvp
                && context(project) == Some(&d.last)
                && project
                    .model
                    .as_ref()
                    .is_some_and(|m| m.bounds.min == d.bounds.min && m.bounds.max == d.bounds.max);
            if !valid || (!down && !released) {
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
            && let Some(stock) = context(project)
            && let Some(model) = &project.model
        {
            self.drag = Some(Drag {
                side: h.side,
                projection: h.projection,
                start: p,
                original: stock.clone(),
                last: stock.clone(),
                session: project.model_session,
                bounds: model.bounds,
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
                    && let Some(next) = edited(&d.original, &d.bounds, d.side, delta, d.snap)
                    && next != d.last
                    && let Some(model) = &project.model
                    && model.visual_point(next.min).is_some()
                    && next.max().and_then(|p| model.visual_point(p)).is_some()
                    && project.origin.model_position(&next, &model.bounds).is_ok()
                {
                    project.stock = Some(next.clone());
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
        let Some(stock) = context(project) else {
            return;
        };
        let Some(model) = &project.model else {
            return;
        };
        let hs = handles(project, rect, mvp, reserved);
        let hover = if self.captured {
            None
        } else {
            pointer.and_then(|p| pick(&hs, p)).map(|h| h.side)
        };
        let active = self.drag.as_ref().map(|d| d.side).or(hover);
        if hover.is_some() {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grab);
        }
        let painter = ui.painter().with_clip_rect(rect);
        // Resaltar solo la cara elegida, sin duplicar la caja del renderer de bruto.
        if let Some(side) = active
            && let Some(max) = stock.max()
        {
            let m = matrix(mvp);
            let points = side.corners().map(|bits| {
                let p = std::array::from_fn(|i| {
                    if bits & (1 << i) != 0 {
                        max[i]
                    } else {
                        stock.min[i]
                    }
                });
                screen(rect, m * model.visual_point(p)?.as_dvec3().extend(1.0)).map(|(p, _)| p)
            });
            if let [Some(a), Some(b), Some(c), Some(d)] = points {
                let v = b - a;
                let w = c - a;
                let poly = if v.x * w.y - v.y * w.x < 0.0 {
                    vec![a, d, c, b]
                } else {
                    vec![a, b, c, d]
                };
                painter.add(egui::Shape::convex_polygon(
                    poly,
                    egui::Color32::from_rgba_unmultiplied(255, 195, 70, 42),
                    egui::Stroke::new(1.6, ACTIVE),
                ));
            }
        }
        for h in hs {
            let strong = active == Some(h.side);
            let color = if strong { ACTIVE } else { COLORS[h.side.axis] };
            let dark = egui::Color32::from_rgb(26, 43, 53);
            if strong {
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
            if strong && let Some(extra) = h.side.extra(stock, &model.bounds) {
                let label = format!(
                    "{}: {}",
                    h.side.label(),
                    crate::work_units::current(ui.ctx()).length(extra, 3)
                );
                let text = painter.layout_no_wrap(
                    label,
                    egui::FontId::proportional(12.0),
                    egui::Color32::WHITE,
                );
                let p = h.tip + egui::vec2(11.0, -20.0);
                painter.rect_filled(
                    egui::Rect::from_min_size(
                        p - egui::vec2(4.0, 2.0),
                        text.size() + egui::vec2(8.0, 4.0),
                    ),
                    3.0,
                    dark,
                );
                painter.galley(p, text, egui::Color32::WHITE);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::options::GizmoSnap;
    use super::*;
    fn sample() -> (Stock, Bounds) {
        (
            Stock {
                min: [-2.0, -3.0, -4.0],
                size: [16.0, 17.0, 18.0],
                visible: true,
            },
            Bounds {
                min: [0.0; 3],
                max: [10.0; 3],
            },
        )
    }
    #[test]
    fn each_face_is_independent() {
        let (s, b) = sample();
        for side in sides() {
            let t = edited(&s, &b, side, 2.0, SnapRule::new(GizmoSnap::Free, true)).unwrap();
            for i in 0..3 {
                assert_eq!(
                    t.min[i],
                    s.min[i]
                        - if side.axis == i && !side.high {
                            2.0
                        } else {
                            0.0
                        }
                );
                assert_eq!(
                    t.max().unwrap()[i],
                    s.max().unwrap()[i]
                        + if side.axis == i && side.high {
                            2.0
                        } else {
                            0.0
                        }
                );
            }
        }
    }
    #[test]
    fn signed_extra_and_snap() {
        let (s, b) = sample();
        let side = Side {
            axis: 0,
            high: false,
        };
        let t = edited(&s, &b, side, -3.2, SnapRule::new(GizmoSnap::OneMm, true)).unwrap();
        assert_eq!(t.min[0], 1.0);
        assert_eq!(side.extra(&t, &b), Some(-1.0));
        assert_eq!(t.max(), s.max());
    }
    #[test]
    fn opposite_face_does_not_cross() {
        let (s, b) = sample();
        for side in sides() {
            let t = edited(&s, &b, side, -1000.0, SnapRule::new(GizmoSnap::Free, true)).unwrap();
            assert!(t.validate().is_ok());
            assert!(t.size[side.axis] > 0.0);
            if side.high {
                assert_eq!(t.min, s.min);
            } else {
                assert!((t.max().unwrap()[side.axis] - s.max().unwrap()[side.axis]).abs() < 1e-12);
            }
        }
    }
}
