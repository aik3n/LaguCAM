//! Visualizacion y edicion de las seis cotas del borrador de OperationArea.
//! No cambia el proyecto ni los resultados CAM. No utiliza los datos de obstaculos.
use crate::{
    gizmo_projection::Axis,
    options::SnapRule,
    project::{
        Project,
        operations::{AreaBounds, OperationArea},
    },
};
use eframe::egui;
use glam::{DMat4, DVec3, Mat4, Vec3};

const LENGTH: f32 = 34.0;
const HIT: f32 = 8.0;
const MIN_SPAN: f64 = 0.001;
const AXES: [&str; 3] = ["X", "Y", "Z"];
const COLORS: [egui::Color32; 3] = [
    egui::Color32::from_rgb(255, 108, 108),
    egui::Color32::from_rgb(105, 235, 155),
    egui::Color32::from_rgb(110, 183, 255),
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Side {
    axis: usize,
    high: bool,
}
impl Side {
    fn sign(self) -> f64 {
        if self.high { 1.0 } else { -1.0 }
    }
    fn value(self, b: AreaBounds) -> f64 {
        if self.high {
            b.max[self.axis]
        } else {
            b.min[self.axis]
        }
    }
    fn name(self) -> String {
        format!("{}{}", AXES[self.axis], if self.high { "+" } else { "−" })
    }
    fn indices(self) -> [usize; 4] {
        let (a, b) = match self.axis {
            0 => (2, 4),
            1 => (1, 4),
            _ => (1, 2),
        };
        let base = if self.high { 1 << self.axis } else { 0 };
        let mut points = [base, base | a, base | a | b, base | b];
        if self.high != (self.axis != 1) {
            points.reverse();
        }
        points
    }
}
fn sides() -> impl Iterator<Item = Side> {
    (0..3).flat_map(|axis| [false, true].map(move |high| Side { axis, high }))
}

/// Correspondencia exacta con las permutaciones de OperationArea::model_bounds.
fn basis(quadrant: u8) -> [(usize, f64); 3] {
    match quadrant {
        0 => [(0, 1.0), (1, 1.0), (2, 1.0)],
        1 => [(1, 1.0), (0, -1.0), (2, 1.0)],
        2 => [(0, -1.0), (1, -1.0), (2, 1.0)],
        _ => [(1, -1.0), (0, 1.0), (2, 1.0)],
    }
}

#[derive(Clone, Copy, PartialEq)]
struct Frame {
    session: u64,
    model_min: [f64; 3],
    model_max: [f64; 3],
    origin: [f64; 3],
    quadrant: u8,
}
struct Geometry {
    corners: [Vec3; 8],
    directions: [DVec3; 3],
    frame: Frame,
    editable: bool,
}
impl Geometry {
    fn new(project: &Project, area: OperationArea) -> Option<Self> {
        let model = project.model.as_ref()?;
        let stock = project.stock.as_ref()?;
        let b = area.model_bounds(project).ok()?;
        let editable = matches!(area, OperationArea::Custom { .. });
        let quadrant = if editable {
            (project.origin.rotation_degrees[2].rem_euclid(360.0) / 90.0) as u8
        } else {
            0
        };
        let origin = if editable {
            project.origin.model_position(stock, &model.bounds).ok()?
        } else {
            [0.0; 3]
        };
        let map = basis(quadrant);
        let span = model
            .bounds
            .dimensions()
            .into_iter()
            .fold(0.0_f64, f64::max);
        if !span.is_finite() || span <= 0.0 {
            return None;
        }
        let mut corners = [Vec3::ZERO; 8];
        // Los indices de esquinas de Custom se ordenan en los ejes CNC.
        for (bits, point) in corners.iter_mut().enumerate() {
            let mut p = [0.0; 3];
            for (i, (axis, sign)) in map.into_iter().enumerate() {
                let high = (bits & (1 << i) != 0) == (sign > 0.0);
                p[axis] = if high { b.max[axis] } else { b.min[axis] };
            }
            *point = model.visual_point(p)?;
        }
        let directions = map.map(|(axis, sign)| {
            let mut v = DVec3::ZERO;
            v[axis] = sign * 2.0 / span;
            v
        });
        Some(Self {
            corners,
            directions,
            editable,
            frame: Frame {
                session: project.model_session,
                model_min: model.bounds.min,
                model_max: model.bounds.max,
                origin,
                quadrant,
            },
        })
    }
    fn center(&self, side: Side) -> DVec3 {
        side.indices()
            .into_iter()
            .map(|i| self.corners[i].as_dvec3() * 0.25)
            .sum()
    }
}

fn screen(rect: egui::Rect, p: glam::DVec4) -> Option<(egui::Pos2, f64)> {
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
    // Evitar coordenadas de pantalla extremas cerca del plano de recorte.
    (pos.x.is_finite() && pos.y.is_finite() && rect.expand(100_000.0).contains(pos))
        .then_some((pos, n.z))
}
fn matrix(mvp: Mat4) -> DMat4 {
    DMat4::from_cols_array(&mvp.to_cols_array().map(f64::from))
}

#[derive(Clone, Copy)]
struct Handle {
    side: Side,
    origin: egui::Pos2,
    tip: egui::Pos2,
    axis: Axis,
    depth: f64,
}
pub(crate) fn snap_context(project: &Project, area: OperationArea) -> bool {
    Geometry::new(project, area).is_some_and(|g| g.editable)
}

fn handles(
    g: &Geometry,
    rect: egui::Rect,
    mvp: Mat4,
    reserved: &[Option<egui::Rect>],
) -> Vec<Handle> {
    if !g.editable {
        return Vec::new();
    }
    let m = matrix(mvp);
    let mut out = Vec::with_capacity(6);
    for side in sides() {
        let p = m * g.center(side).extend(1.0);
        let Some((origin, depth)) = screen(rect, p) else {
            continue;
        };
        let q = m * (g.directions[side.axis] * side.sign()).extend(0.0);
        let Some(axis) = Axis::from_clip(rect, p, q) else {
            continue;
        };
        let strongest = g
            .directions
            .iter()
            .filter_map(|v| Axis::from_clip(rect, p, m * v.extend(0.0)))
            .map(|a| a.pixels_per_mm)
            .fold(0.0_f64, f64::max);
        if axis.pixels_per_mm < strongest * 0.12 {
            continue;
        }
        let tip = origin + axis.direction * LENGTH;
        if !rect.shrink(HIT).contains(tip)
            || !rect.contains(origin)
            || reserved
                .iter()
                .flatten()
                .any(|r| r.expand(HIT).contains(tip))
        {
            continue;
        }
        out.push(Handle {
            side,
            origin,
            tip,
            axis,
            depth,
        });
    }
    out.sort_by(|a, b| b.depth.total_cmp(&a.depth));
    out
}
fn pick(handles: &[Handle], p: egui::Pos2) -> Option<Handle> {
    // Solo los terminales capturan: arrastrar una cara normal sigue orbitando.
    handles
        .iter()
        .copied()
        .filter(|h| h.tip.distance(p) <= HIT)
        .min_by(|a, b| {
            a.tip
                .distance_sq(p)
                .total_cmp(&b.tip.distance_sq(p))
                .then_with(|| a.depth.total_cmp(&b.depth))
        })
}

fn edited(
    original: AreaBounds,
    side: Side,
    outward_mm: f64,
    snap: SnapRule,
) -> Option<AreaBounds> {
    let mut b = original;
    // La cota sigue en coordenadas CNC; el modo decide como cuantizarla.
    let v = snap.apply(side.value(original), outward_mm * side.sign());
    if !v.is_finite() {
        return None;
    }
    let i = side.axis;
    let gap = MIN_SPAN.min(original.max[i] - original.min[i]);
    // Nunca mover la cara contraria. Si la cota viola min < max, limitarla.
    if side.high {
        b.max[i] = v.max(b.min[i] + gap);
    } else {
        b.min[i] = v.min(b.max[i] - gap);
    }
    (OperationArea::Custom { bounds: b }).validate().ok()?;
    Some(b)
}

struct Drag {
    side: Side,
    axis: Axis,
    start: egui::Pos2,
    original: AreaBounds,
    last: AreaBounds,
    frame: Frame,
    rect: egui::Rect,
    mvp: Mat4,
    snap: SnapRule,
    moved: bool,
}
#[derive(Default)]
pub(crate) struct AreaGizmo {
    drag: Option<Drag>,
    captured: bool,
}
impl AreaGizmo {
    pub(crate) fn cancel(&mut self, area: Option<&mut OperationArea>) {
        if let Some(d) = self.drag.take()
            && let Some(area) = area
            && *area == (OperationArea::Custom { bounds: d.last })
        {
            *area = OperationArea::Custom { bounds: d.original };
        }
    }

    pub(crate) fn update(
        &mut self,
        ui: &egui::Ui,
        project: &Project,
        mut area: Option<&mut OperationArea>,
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
            self.cancel(area.as_deref_mut());
            ui.ctx().request_repaint();
        }
        if let Some(d) = &self.drag {
            let valid = enabled
                && focused
                && d.rect == rect
                && d.mvp == mvp
                && area.as_deref().is_some_and(|a| {
                    *a == (OperationArea::Custom { bounds: d.last })
                        && Geometry::new(project, *a).is_some_and(|g| g.frame == d.frame)
                });
            if !valid || (!down && !released) {
                self.cancel(area.as_deref_mut());
                ui.ctx().request_repaint();
            }
        }
        if !self.captured
            && enabled
            && focused
            && can_start
            && pressed
            && let Some(p) = pointer
            && let Some(OperationArea::Custom { bounds }) = area.as_deref().copied()
            && let Some(g) = Geometry::new(project, OperationArea::Custom { bounds })
            && let Some(h) = pick(&handles(&g, rect, mvp, reserved), p)
        {
            self.drag = Some(Drag {
                side: h.side,
                axis: h.axis,
                start: p,
                original: bounds,
                last: bounds,
                frame: g.frame,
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
            if let Some(p) = pointer
                && let Some(delta) = d
                    .axis
                    .displacement(f64::from((p - d.start).dot(d.axis.direction)))
            {
                d.moved |= (p - d.start).length() >= 1.0;
                if d.moved
                    && let Some(b) = edited(d.original, d.side, delta, d.snap)
                    && Geometry::new(project, OperationArea::Custom { bounds: b }).is_some()
                    && let Some(a) = area.as_deref_mut()
                    && b != d.last
                {
                    *a = OperationArea::Custom { bounds: b };
                    d.last = b;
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
        area: OperationArea,
        rect: egui::Rect,
        mvp: Mat4,
        pointer: Option<egui::Pos2>,
        enabled: bool,
        reserved: &[Option<egui::Rect>],
    ) {
        let Some(g) = Geometry::new(project, area) else {
            return;
        };
        let painter = ui.painter().with_clip_rect(rect);
        let m = matrix(mvp);
        let points = g
            .corners
            .map(|p| screen(rect, m * p.as_dvec3().extend(1.0)).map(|(p, _)| p));
        let hs = if enabled {
            handles(&g, rect, mvp, reserved)
        } else {
            Vec::new()
        };
        let hovered = if self.captured {
            None
        } else {
            pointer.and_then(|p| pick(&hs, p)).map(|h| h.side)
        };
        let active = self.drag.as_ref().map(|d| d.side);
        let selected = active.or(hovered);
        if hovered.is_some() {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grab);
        }
        let teal = egui::Color32::from_rgb(100, 245, 222);
        for side in sides() {
            let ids = side.indices();
            let [Some(a), Some(b), Some(c), Some(d)] = ids.map(|i| points[i]) else {
                continue;
            };
            let v = b - a;
            let w = c - a;
            let front = v.x * w.y - v.y * w.x < -0.01;
            if front || selected == Some(side) {
                let strong = selected == Some(side);
                let poly = if front {
                    vec![a, d, c, b]
                } else {
                    vec![a, b, c, d]
                };
                painter.add(egui::Shape::convex_polygon(
                    poly,
                    egui::Color32::from_rgba_unmultiplied(
                        57,
                        229,
                        199,
                        if strong { 65 } else { 23 },
                    ),
                    if strong {
                        egui::Stroke::new(2.0, teal)
                    } else {
                        egui::Stroke::NONE
                    },
                ));
            }
        }
        for a in 0..8 {
            for axis in 0..3 {
                let b = a ^ (1 << axis);
                if b > a
                    && let (Some(p), Some(q)) = (points[a], points[b])
                {
                    painter.line_segment(
                        [p, q],
                        egui::Stroke::new(2.5, egui::Color32::from_rgba_unmultiplied(0, 0, 0, 95)),
                    );
                    painter.line_segment([p, q], egui::Stroke::new(1.2, teal));
                }
            }
        }
        for h in hs {
            let strong = selected == Some(h.side);
            let color = if strong { teal } else { COLORS[h.side.axis] };
            if strong {
                painter.circle_filled(
                    h.tip,
                    12.0,
                    egui::Color32::from_rgba_unmultiplied(100, 245, 222, 55),
                );
            }
            painter.line_segment(
                [h.origin, h.tip],
                egui::Stroke::new(4.0, egui::Color32::from_rgb(26, 43, 53)),
            );
            painter.line_segment([h.origin, h.tip], egui::Stroke::new(2.0, color));
            let square = egui::Rect::from_center_size(h.tip, egui::vec2(10.0, 10.0));
            painter.rect_filled(square, 2.0, color);
            painter.rect_stroke(
                square,
                2.0,
                egui::Stroke::new(1.2, egui::Color32::from_rgb(26, 43, 53)),
                egui::StrokeKind::Inside,
            );
            let pos = h.tip + h.axis.direction * 12.0;
            if strong && let OperationArea::Custom { bounds } = area {
                let units = crate::work_units::current(ui.ctx());
                let text = format!(
                    "{}  {}",
                    h.side.name(),
                    units.length(h.side.value(bounds), 3)
                );
                let galley = painter.layout_no_wrap(
                    text,
                    egui::FontId::proportional(12.0),
                    egui::Color32::WHITE,
                );
                let size = galley.size() + egui::vec2(10.0, 6.0);
                let left = (pos.x - size.x * 0.5)
                    .clamp(rect.left(), (rect.right() - size.x).max(rect.left()));
                let top = (pos.y - size.y * 0.5 - 16.0)
                    .clamp(rect.top(), (rect.bottom() - size.y).max(rect.top()));
                let bg = egui::Rect::from_min_size(egui::pos2(left, top), size);
                if !reserved.iter().flatten().any(|r| r.intersects(bg)) {
                    painter.rect_filled(
                        bg,
                        4.0,
                        egui::Color32::from_rgba_unmultiplied(23, 43, 52, 225),
                    );
                    painter.galley(bg.min + egui::vec2(5.0, 3.0), galley, egui::Color32::WHITE);
                }
            } else {
                painter.text(
                    pos + egui::vec2(1.0, 1.0),
                    egui::Align2::CENTER_CENTER,
                    h.side.name(),
                    egui::FontId::proportional(10.0),
                    egui::Color32::BLACK,
                );
                painter.text(
                    pos,
                    egui::Align2::CENTER_CENTER,
                    h.side.name(),
                    egui::FontId::proportional(10.0),
                    egui::Color32::WHITE,
                );
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::options::GizmoSnap;
    use super::*;
    fn box_bounds() -> AreaBounds {
        AreaBounds {
            min: [-10.0, 0.0, -20.0],
            max: [20.0, 30.0, 0.0],
        }
    }
    #[test]
    fn six_faces_change_only_one_bound_and_snap_in_cnc_coordinates() {
        let b = box_bounds();
        for side in sides() {
            let actual = edited(b, side, 2.4, SnapRule::new(GizmoSnap::OneMm, true)).unwrap();
            let mut expected = b;
            if side.high {
                expected.max[side.axis] += 2.0;
            } else {
                expected.min[side.axis] -= 2.0;
            }
            assert_eq!(actual, expected);
        }
    }
    #[test]
    fn faces_cannot_cross_and_negative_z_is_allowed() {
        let b = box_bounds();
        let side = Side {
            axis: 2,
            high: false,
        };
        let a = edited(b, side, -999.0, SnapRule::new(GizmoSnap::Free, true)).unwrap();
        assert_eq!(a.max, b.max);
        assert!(a.min[2] < a.max[2]);
        assert_eq!(edited(b, side, 4.0, SnapRule::new(GizmoSnap::Free, true)).unwrap().min[2], -24.0);
    }
    #[test]
    fn cnc_quadrants_are_exact_signed_permutations() {
        assert_eq!(basis(1), [(1, 1.0), (0, -1.0), (2, 1.0)]);
        assert_eq!(basis(3), [(1, -1.0), (0, 1.0), (2, 1.0)]);
        for q in 0..4 {
            let b = basis(q);
            assert_ne!(b[0].0, b[1].0);
            assert_eq!(b[2], (2, 1.0));
        }
    }
    #[test]
    fn cancel_restores_only_the_matching_draft() {
        let original = box_bounds();
        let side = Side {
            axis: 0,
            high: true,
        };
        let last = edited(original, side, 5.0, SnapRule::new(GizmoSnap::Free, true)).unwrap();
        let mut gizmo = AreaGizmo {
            captured: true,
            drag: Some(Drag {
                side,
                axis: Axis {
                    direction: egui::vec2(1.0, 0.0),
                    pixels_per_mm: 1.0,
                    w_rate: 0.0,
                },
                start: egui::Pos2::ZERO,
                original,
                last,
                frame: Frame {
                    session: 0,
                    model_min: [0.0; 3],
                    model_max: [1.0; 3],
                    origin: [0.0; 3],
                    quadrant: 0,
                },
                rect: egui::Rect::NOTHING,
                mvp: Mat4::IDENTITY,
                snap: SnapRule::new(GizmoSnap::Free, true),
                moved: true,
            }),
        };
        let mut area = OperationArea::Custom { bounds: last };
        gizmo.cancel(Some(&mut area));
        assert_eq!(area, OperationArea::Custom { bounds: original });
        assert!(gizmo.captured);
        assert!(gizmo.drag.is_none());
    }
}
