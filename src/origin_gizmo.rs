//! Edicion grafica del WorkOrigin existente. Los offsets siguen los ejes del modelo.
use crate::{
    gizmo_projection::Axis,
    options::SnapRule,
    project::{Project, origin::WorkOrigin, selection::Selection},
};
use eframe::egui;
use glam::{DMat4, DVec3, DVec4, Mat4};

const ARROW: f32 = 76.0;
const RING: f64 = 43.0;
const HIT: f32 = 8.0;
const N: usize = 64;
const COLOR: [egui::Color32; 3] = [
    egui::Color32::from_rgb(255, 108, 108),
    egui::Color32::from_rgb(105, 235, 155),
    egui::Color32::from_rgb(110, 183, 255),
];
const ROT: egui::Color32 = egui::Color32::from_rgb(102, 236, 226);

#[derive(Clone, Copy, PartialEq)]
struct Frame {
    session: u64,
    model_min: [f64; 3],
    model_max: [f64; 3],
    stock_min: [f64; 3],
    stock_max: [f64; 3],
}
impl Frame {
    fn current(project: &Project) -> Option<Self> {
        let model = project.model.as_ref()?;
        let stock = project.stock.as_ref()?;
        stock.validate().ok()?;
        Some(Self {
            session: project.model_session,
            model_min: model.bounds.min,
            model_max: model.bounds.max,
            stock_min: stock.min,
            stock_max: stock.max()?,
        })
    }
}

fn same_origin(a: &WorkOrigin, b: &WorkOrigin) -> bool {
    a.reference == b.reference
        && a.point == b.point
        && a.offset == b.offset
        && a.rotation_degrees == b.rotation_degrees
        && a.visible == b.visible
}

fn valid_origin(project: &Project, candidate: &WorkOrigin) -> bool {
    let (Some(model), Some(stock)) = (&project.model, &project.stock) else {
        return false;
    };
    candidate
        .model_position(stock, &model.bounds)
        .ok()
        .and_then(|p| model.visual_point(p))
        .is_some()
        && candidate.rotation_basis().is_ok()
}

pub(crate) fn snap_context(project: &Project) -> bool {
    context(project) && project.model.is_some() && project.stock.is_some()
}

fn context(project: &Project) -> bool {
    project.selection == Selection::Origin && project.origin.visible
}

fn screen(rect: egui::Rect, p: DVec4) -> Option<egui::Pos2> {
    if !p.is_finite() || p.w <= 0.0 {
        return None;
    }
    let ndc = p.truncate() / p.w;
    if !ndc.is_finite() || !(-1.0..=1.0).contains(&ndc.z) {
        return None;
    }
    let q = rect.center()
        + egui::vec2(
            (ndc.x * f64::from(rect.width()) * 0.5) as f32,
            (-ndc.y * f64::from(rect.height()) * 0.5) as f32,
        );
    (q.x.is_finite() && q.y.is_finite()).then_some(q)
}

fn allowed(p: egui::Pos2, rect: egui::Rect, reserved: &[Option<egui::Rect>]) -> bool {
    rect.shrink(HIT).contains(p) && !reserved.iter().flatten().any(|r| r.expand(HIT).contains(p))
}

/// Angulo del rayo de pantalla en el plano XY fisico del origen. No depende de la
/// orientacion de la camara ni de la orientacion previa de los ejes CNC.
fn angle_at(rect: egui::Rect, inverse: DMat4, center: DVec3, pointer: egui::Pos2) -> Option<f64> {
    let x = 2.0 * f64::from(pointer.x - rect.center().x) / f64::from(rect.width());
    let y = -2.0 * f64::from(pointer.y - rect.center().y) / f64::from(rect.height());
    let unproject = |z| {
        let p = inverse * DVec4::new(x, y, z, 1.0);
        if !p.is_finite() || p.w.abs() < 1e-14 {
            return None;
        }
        let q = p.truncate() / p.w;
        q.is_finite().then_some(q)
    };
    let a = unproject(-0.5)?;
    let d = unproject(0.5)? - a;
    if !d.is_finite() || d.z.abs() <= d.length() * 1e-8 {
        return None;
    }
    let t = (center.z - a.z) / d.z;
    let v = a + t * d - center;
    if !v.is_finite() || v.x.hypot(v.y) <= 1e-10 {
        return None;
    }
    Some(v.y.atan2(v.x))
}

fn signed_delta(from: f64, to: f64) -> f64 {
    (to - from + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI
}

fn edited_offset(original: f64, delta: f64, snap: SnapRule) -> f64 {
    snap.apply(original, delta)
}

struct Ring {
    center: DVec3,
    inverse: DMat4,
    points: Vec<egui::Pos2>,
}
struct Handles {
    center: egui::Pos2,
    axes: [Option<Axis>; 3],
    ring: Option<Ring>,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Target {
    Offset(usize),
    Rz,
}

impl Handles {
    fn new(
        project: &Project,
        rect: egui::Rect,
        mvp: Mat4,
        reserved: &[Option<egui::Rect>],
    ) -> Option<Self> {
        if !context(project) {
            return None;
        }
        let model = project.model.as_ref()?;
        let stock = project.stock.as_ref()?;
        let pos = project.origin.model_position(stock, &model.bounds).ok()?;
        let center = model.visual_point(pos)?.as_dvec3();
        let span = model
            .bounds
            .dimensions()
            .into_iter()
            .fold(0.0_f64, f64::max);
        if !span.is_finite() || span <= 0.0 {
            return None;
        }
        let m = DMat4::from_cols_array(&mvp.to_cols_array().map(f64::from));
        let p = m * center.extend(1.0);
        let screen_center = screen(rect, p)?;
        if !rect.contains(screen_center) {
            return None;
        }
        let raw: [Option<Axis>; 3] = std::array::from_fn(|i| {
            let mut d = DVec4::ZERO;
            d[i] = 2.0 / span;
            Axis::from_clip(rect, p, m * d)
        });
        let strongest = raw
            .iter()
            .flatten()
            .map(|a| a.pixels_per_mm)
            .fold(0.0_f64, f64::max);
        let axes = raw.map(|a| {
            a.filter(|a| {
                a.pixels_per_mm >= strongest * 0.12
                    && allowed(screen_center + a.direction * ARROW, rect, reserved)
            })
        });
        // Construir un circulo en XY fisico. Ocultarlo de canto o si invade controles.
        let ring = (|| {
            let (x, y) = (raw[0]?, raw[1]?);
            let sine = (x.direction.x * y.direction.y - x.direction.y * y.direction.x).abs();
            if sine < 0.18 || x.pixels_per_mm.min(y.pixels_per_mm) < strongest * 0.18 {
                return None;
            }
            let radius = RING / x.pixels_per_mm.max(y.pixels_per_mm) * 2.0 / span;
            let det = m.determinant();
            if !radius.is_finite() || radius <= 0.0 || !det.is_finite() || det == 0.0 {
                return None;
            }
            let inverse = m.inverse();
            if !inverse.is_finite() {
                return None;
            }
            let mut points = Vec::with_capacity(N + 1);
            for i in 0..=N {
                let a = i as f64 * std::f64::consts::TAU / N as f64;
                let (s, c) = a.sin_cos();
                let q = screen(
                    rect,
                    m * (center + DVec3::new(c * radius, s * radius, 0.0)).extend(1.0),
                )?;
                if !allowed(q, rect, reserved) {
                    return None;
                }
                points.push(q);
            }
            Some(Ring {
                center,
                inverse,
                points,
            })
        })();
        Some(Self {
            center: screen_center,
            axes,
            ring,
        })
    }

    fn hit(&self, pointer: egui::Pos2) -> Option<Target> {
        // Las puntas de las flechas tienen prioridad. El anillo tiene su propia zona.
        if let Some((index, _)) = self
            .axes
            .iter()
            .enumerate()
            .filter_map(|(i, a)| {
                let a = (*a)?;
                let dist = pointer.distance(self.center + a.direction * ARROW);
                (dist <= HIT + 3.0).then_some((i, dist))
            })
            .min_by(|a, b| a.1.total_cmp(&b.1))
        {
            return Some(Target::Offset(index));
        }
        if let Some(ring) = &self.ring {
            let near = ring.points.windows(2).any(|s| {
                let v = s[1] - s[0];
                let f = ((pointer - s[0]).dot(v) / v.length_sq().max(1e-6)).clamp(0.0, 1.0);
                pointer.distance(s[0] + v * f) <= HIT - 2.0
            });
            if near {
                return Some(Target::Rz);
            }
        }
        self.axes
            .iter()
            .enumerate()
            .filter_map(|(i, a)| {
                let a = (*a)?;
                let d = pointer - self.center;
                let along = d.dot(a.direction);
                let dist = (d - a.direction * along).length();
                ((12.0..=ARROW).contains(&along) && dist <= HIT - 2.0).then_some((i, dist))
            })
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map(|(i, _)| Target::Offset(i))
    }
}

enum Motion {
    Offset {
        axis: Axis,
        start: egui::Pos2,
        snap: SnapRule,
    },
    Rotate {
        inverse: DMat4,
        center: DVec3,
        last_angle: f64,
        total: f64,
    },
}
struct Drag {
    target: Target,
    motion: Motion,
    original: WorkOrigin,
    last: WorkOrigin,
    frame: Frame,
    rect: egui::Rect,
    mvp: Mat4,
    moved: bool,
}
#[derive(Default)]
pub(crate) struct OriginGizmo {
    drag: Option<Drag>,
    captured: bool,
}

impl OriginGizmo {
    pub(crate) fn cancel(&mut self, project: &mut Project) {
        if let Some(d) = self.drag.take()
            && project.model_session == d.frame.session
            && same_origin(&project.origin, &d.last)
        {
            project.origin = d.original;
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
        let button = egui::PointerButton::Primary;
        let (pressed, down, released, pointer, focused) = ui.ctx().input(|i| {
            (
                i.pointer.button_pressed(button),
                i.pointer.button_down(button),
                i.pointer.button_released(button),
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
                || !context(project)
                || Frame::current(project) != Some(d.frame)
                || d.rect != rect
                || d.mvp != mvp
                || !same_origin(&project.origin, &d.last)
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
            && let Some(p) = pointer.filter(|p| allowed(*p, rect, reserved))
            && let Some(h) = Handles::new(project, rect, mvp, reserved)
            && let Some(target) = h.hit(p)
            && let Some(frame) = Frame::current(project)
        {
            let motion = match target {
                Target::Offset(i) => h.axes[i].map(|axis| Motion::Offset {
                    axis,
                    start: p,
                    snap,
                }),
                Target::Rz => h.ring.as_ref().and_then(|r| {
                    let a = angle_at(rect, r.inverse, r.center, p)?;
                    Some(Motion::Rotate {
                        inverse: r.inverse,
                        center: r.center,
                        last_angle: a,
                        total: 0.0,
                    })
                }),
            };
            if let Some(motion) = motion {
                self.drag = Some(Drag {
                    target,
                    motion,
                    original: project.origin.clone(),
                    last: project.origin.clone(),
                    frame,
                    rect,
                    mvp,
                    moved: false,
                });
                self.captured = true;
                blocked = true;
                ui.ctx().request_repaint();
            }
        }
        if let Some(d) = &mut self.drag {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
            if let Some(p) = pointer {
                let mut candidate = d.original.clone();
                let mut changed = false;
                match (&mut d.motion, d.target) {
                    (Motion::Offset { axis, start, snap }, Target::Offset(i)) => {
                        let px = (p - *start).dot(axis.direction);
                        d.moved |= px.abs() > 0.5;
                        if d.moved
                            && let Some(mm) = axis.displacement(f64::from(px))
                        {
                            candidate.offset[i] = edited_offset(d.original.offset[i], mm, *snap);
                            changed = true;
                        }
                    }
                    (
                        Motion::Rotate {
                            inverse,
                            center,
                            last_angle,
                            total,
                        },
                        Target::Rz,
                    ) => {
                        if let Some(a) = angle_at(rect, *inverse, *center, p) {
                            *total += signed_delta(*last_angle, a);
                            *last_angle = a;
                            d.moved |= total.abs() > 0.002;
                            if d.moved {
                                candidate.rotation_degrees[2] =
                                    d.original.rotation_degrees[2] + total.to_degrees();
                                changed = true;
                            }
                        }
                    }
                    _ => {}
                }
                if changed
                    && valid_origin(project, &candidate)
                    && !same_origin(&candidate, &project.origin)
                {
                    project.origin = candidate.clone();
                    d.last = candidate;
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
        let Some(h) = Handles::new(project, rect, mvp, reserved) else {
            return;
        };
        let selected = self.drag.as_ref().map(|d| d.target).or_else(|| {
            if self.captured {
                None
            } else {
                pointer.and_then(|p| h.hit(p))
            }
        });
        if selected.is_some() && !self.captured {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grab);
        }
        let painter = ui.painter().with_clip_rect(rect);
        let shadow = egui::Color32::from_rgb(30, 43, 52);
        if let Some(r) = &h.ring {
            let strong = selected == Some(Target::Rz);
            if strong {
                painter.add(egui::Shape::line(
                    r.points.clone(),
                    egui::Stroke::new(8.0, ROT.gamma_multiply(0.25)),
                ));
            }
            painter.add(egui::Shape::line(
                r.points.clone(),
                egui::Stroke::new(4.0, shadow),
            ));
            painter.add(egui::Shape::line(
                r.points.clone(),
                egui::Stroke::new(if strong { 3.0 } else { 1.8 }, ROT),
            ));
            let label = r
                .points
                .iter()
                .copied()
                .max_by(|a, b| a.y.total_cmp(&b.y))
                .unwrap();
            let text = if strong {
                format!("Rz {:.2}°", project.origin.rotation_degrees[2])
            } else {
                "Rz".into()
            };
            painter.text(
                label + egui::vec2(0.0, 8.0),
                egui::Align2::CENTER_TOP,
                text,
                egui::FontId::proportional(12.0),
                ROT,
            );
        }
        for (i, a) in h.axes.iter().enumerate() {
            let Some(a) = a else {
                continue;
            };
            let strong = selected == Some(Target::Offset(i));
            let color = COLOR[i];
            let tip = h.center + a.direction * ARROW;
            let side = egui::vec2(-a.direction.y, a.direction.x);
            let base = tip - a.direction * 12.0;
            if strong {
                painter.line_segment(
                    [h.center, tip],
                    egui::Stroke::new(9.0, color.gamma_multiply(0.28)),
                );
            }
            painter.line_segment([h.center, base], egui::Stroke::new(5.0, shadow));
            painter.line_segment([h.center, base], egui::Stroke::new(2.5, color));
            // Triangulo horario de pantalla, con contorno oscuro.
            painter.add(egui::Shape::convex_polygon(
                vec![tip, base + side * 5.0, base - side * 5.0],
                color,
                egui::Stroke::new(1.0, shadow),
            ));
            let name = ["X", "Y", "Z"][i];
            let label = if strong {
                format!(
                    "{name} {}",
                    crate::work_units::current(ui.ctx()).length(project.origin.offset[i], 3)
                )
            } else {
                name.into()
            };
            painter.text(
                tip + a.direction * 12.0,
                egui::Align2::CENTER_CENTER,
                label,
                egui::FontId::proportional(12.0),
                color,
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::options::GizmoSnap;
    use super::*;
    #[test]
    fn translation_snaps_absolute_offset_and_allows_negative_z() {
        assert_eq!(edited_offset(2.3, 0.9, SnapRule::new(GizmoSnap::OneMm, true)), 3.0);
        assert_eq!(edited_offset(1.0, -4.1, SnapRule::new(GizmoSnap::OneMm, true)), -3.0);
        assert!((edited_offset(2.3, 0.9, SnapRule::new(GizmoSnap::Free, true)) - 3.2).abs() < 1e-12);
    }
    #[test]
    fn rz_wraps_continuously_in_both_directions() {
        assert!(
            (signed_delta(179_f64.to_radians(), -179_f64.to_radians()).to_degrees() - 2.0).abs()
                < 1e-10
        );
        assert!(
            (signed_delta(-179_f64.to_radians(), 179_f64.to_radians()).to_degrees() + 2.0).abs()
                < 1e-10
        );
    }
    #[test]
    fn unprojection_preserves_model_xy_angle() {
        let rect = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(200.0, 100.0));
        let a = angle_at(rect, DMat4::IDENTITY, DVec3::ZERO, egui::pos2(150.0, 50.0)).unwrap();
        let b = angle_at(rect, DMat4::IDENTITY, DVec3::ZERO, egui::pos2(100.0, 25.0)).unwrap();
        assert!(a.abs() < 1e-10);
        assert!((b - std::f64::consts::FRAC_PI_2).abs() < 1e-10);
        assert!(angle_at(rect, DMat4::IDENTITY, DVec3::ZERO, rect.center()).is_none());
    }
}
