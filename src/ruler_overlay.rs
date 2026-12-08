//! Reglas contextuales del visor. Las distancias se calculan en mm f64;
//! la proyeccion y el estilo son exclusivamente graficos.
use crate::{
    project::{Project, model::ModelReference, selection::Selection},
    work_units::{self, WorkUnits},
};
use eframe::egui;
use glam::Mat4;

const AXES: [&str; 3] = ["X", "Y", "Z"];
const MAX_TICKS: usize = 96;
const PAPER: egui::Color32 = egui::Color32::from_rgb(248, 252, 255);
const SHADOW: egui::Color32 = egui::Color32::from_rgba_premultiplied(19, 28, 38, 210);
const CNC_COLORS: [egui::Color32; 3] = [
    egui::Color32::from_rgb(255, 139, 139),
    egui::Color32::from_rgb(145, 243, 174),
    egui::Color32::from_rgb(148, 222, 255),
];

#[derive(Clone, Copy)]
struct ScreenPoint {
    pos: egui::Pos2,
    w: f64,
}

fn project_point(
    model: &ModelReference,
    mvp: Mat4,
    rect: egui::Rect,
    p: [f64; 3],
) -> Option<ScreenPoint> {
    let h = mvp * model.visual_point(p)?.extend(1.0);
    if !h.is_finite() || h.w <= 0.0 {
        return None;
    }
    let ndc = h.truncate() / h.w;
    if !ndc.is_finite() || !(-1.0..=1.0).contains(&ndc.z) {
        return None;
    }
    let pos = rect.center() + egui::vec2(ndc.x * rect.width() * 0.5, -ndc.y * rect.height() * 0.5);
    // Evitar coordenadas extremas de una vista que corta la caja cerca de la camara.
    if !pos.x.is_finite() || !pos.y.is_finite() || pos.x.abs() > 1e7 || pos.y.abs() > 1e7 {
        return None;
    }
    Some(ScreenPoint {
        pos,
        w: f64::from(h.w),
    })
}

// La fraccion fisica t no coincide con la fraccion proyectada s en perspectiva.
fn screen_fraction(t: f64, w0: f64, w1: f64) -> f64 {
    t * w1 / ((1.0 - t) * w0 + t * w1)
}
fn physical_fraction(s: f64, w0: f64, w1: f64) -> f64 {
    s * w0 / ((1.0 - s) * w1 + s * w0)
}

// Intervalo visible de una linea en coordenadas de pantalla. No crea geometria.
fn clip_fraction(a: egui::Pos2, b: egui::Pos2, rect: egui::Rect) -> Option<(f64, f64)> {
    let mut lo: f64 = 0.0;
    let mut hi: f64 = 1.0;
    for (p, q, min, max) in [
        (a.x, b.x, rect.left(), rect.right()),
        (a.y, b.y, rect.top(), rect.bottom()),
    ] {
        let d = f64::from(q) - f64::from(p);
        if d.abs() < 1e-9 {
            if p < min || p > max {
                return None;
            }
        } else {
            let t0 = (f64::from(min) - f64::from(p)) / d;
            let t1 = (f64::from(max) - f64::from(p)) / d;
            lo = lo.max(t0.min(t1));
            hi = hi.min(t0.max(t1));
        }
    }
    (hi > lo).then_some((lo, hi))
}

// Paso 1-2-5, en la unidad de presentacion, siempre >= objetivo.
fn nice_step(target: f64) -> Option<f64> {
    if !target.is_finite() || target <= 0.0 {
        return None;
    }
    let decade = 10_f64.powf(target.log10().floor());
    if !decade.is_finite() || decade <= 0.0 {
        return None;
    }
    for m in [1.0, 2.0, 5.0, 10.0] {
        let step = m * decade;
        if step >= target * (1.0 - 1e-12) && step.is_finite() && step > 0.0 {
            return Some(step);
        }
    }
    None
}

fn number(v: f64, digits: usize) -> String {
    if v == 0.0 {
        return "0".into();
    }
    if v.abs() >= 1e9 || v.abs() < 1e-6 {
        return format!("{v:.3e}");
    }
    let s = format!("{:.*}", digits.min(8), v);
    let s = if s.contains('.') {
        s.trim_end_matches('0').trim_end_matches('.')
    } else {
        &s
    };
    if s == "-0" { "0".into() } else { s.into() }
}

fn corners(min: [f64; 3], max: [f64; 3]) -> [[f64; 3]; 8] {
    std::array::from_fn(|bits| {
        std::array::from_fn(|i| if bits & (1 << i) == 0 { min[i] } else { max[i] })
    })
}

// Intervalo CNC que contiene las proyecciones de las 8 esquinas y el cero.
// Para ejes rotados es una extension de coordenadas, no una arista fisica.
fn coordinate_range(
    points: &[[f64; 3]; 8],
    origin: [f64; 3],
    direction: [f64; 3],
) -> Option<(f64, f64)> {
    let mut lo: f64 = 0.0;
    let mut hi: f64 = 0.0;
    for p in points {
        let value: f64 = (0..3).map(|i| (p[i] - origin[i]) * direction[i]).sum();
        if !value.is_finite() {
            return None;
        }
        lo = lo.min(value);
        hi = hi.max(value);
    }
    ((hi - lo).is_finite() && hi > lo).then_some((lo, hi))
}

#[derive(Clone, Copy)]
struct Ruler {
    a: ScreenPoint,
    b: ScreenPoint,
    lo: f64, // mm
    hi: f64,
    normal: egui::Vec2,
    offset: f32,
    axis: usize,
    stock: bool,
}

fn stock_ruler(
    projected: &[Option<ScreenPoint>; 8],
    center: egui::Pos2,
    rect: egui::Rect,
    axis: usize,
    length: f64,
) -> Option<Ruler> {
    let mut best: Option<(f32, Ruler)> = None;
    for bits in 0..8 {
        if bits & (1 << axis) != 0 {
            continue;
        }
        let (Some(a), Some(b)) = (projected[bits], projected[bits | (1 << axis)]) else {
            continue;
        };
        let d = b.pos - a.pos;
        let len = d.length();
        if len < 24.0 || !len.is_finite() {
            continue;
        }
        let mid = a.pos + d * 0.5;
        let mut n = egui::vec2(-d.y, d.x) / len;
        if n.dot(mid - center) < 0.0 {
            n = -n;
        }
        // Preferir aristas de silueta, bajo el bruto en XY y a la derecha para Z.
        let intrusion = projected
            .iter()
            .flatten()
            .map(|p| n.dot(p.pos - mid))
            .fold(0.0_f32, f32::max);
        let offset = n * 16.0;
        let Some((s0, s1)) = clip_fraction(a.pos + offset, b.pos + offset, rect.shrink(5.0)) else {
            continue;
        };
        let visible = len * (s1 - s0) as f32;
        if visible < 24.0 {
            continue;
        }
        let preferred = if axis == 2 { n.x } else { n.y };
        let score = visible.min(220.0) * 0.1 + preferred * 8.0 - intrusion * 3.0;
        let ruler = Ruler {
            a,
            b,
            lo: 0.0,
            hi: length,
            normal: n,
            offset: 16.0,
            axis,
            stock: true,
        };
        if best.is_none_or(|(old, _)| score > old) {
            best = Some((score, ruler));
        }
    }
    best.map(|(_, ruler)| ruler)
}

fn stroke(painter: &egui::Painter, a: egui::Pos2, b: egui::Pos2, width: f32, color: egui::Color32) {
    painter.line_segment([a, b], egui::Stroke::new(width + 2.0, SHADOW));
    painter.line_segment([a, b], egui::Stroke::new(width, color));
}

fn label(
    painter: &egui::Painter,
    bounds: egui::Rect,
    occupied: &mut Vec<egui::Rect>,
    pos: egui::Pos2,
    text: String,
    size: f32,
    color: egui::Color32,
) {
    let font = egui::FontId::proportional(size);
    let galley = painter.layout_no_wrap(text.clone(), font.clone(), color);
    let area = egui::Rect::from_center_size(pos, galley.size()).expand(3.0);
    if !bounds.contains(area.min)
        || !bounds.contains(area.max)
        || occupied.iter().any(|r| r.intersects(area))
    {
        return;
    }
    occupied.push(area);
    // Contorno fino: legible sobre cielo, madera y material restante sin caja opaca.
    for d in [
        egui::vec2(-1.0, 0.0),
        egui::vec2(1.0, 0.0),
        egui::vec2(0.0, -1.0),
        egui::vec2(0.0, 1.0),
    ] {
        painter.text(
            pos + d,
            egui::Align2::CENTER_CENTER,
            &text,
            font.clone(),
            SHADOW,
        );
    }
    painter.text(pos, egui::Align2::CENTER_CENTER, text, font, color);
}

fn draw_ruler(
    painter: &egui::Painter,
    rect: egui::Rect,
    units: WorkUnits,
    r: Ruler,
    occupied: &mut Vec<egui::Rect>,
) -> bool {
    let n = r.normal;
    let a = r.a.pos + n * r.offset;
    let b = r.b.pos + n * r.offset;
    let d = b - a;
    let color = if r.stock { PAPER } else { CNC_COLORS[r.axis] };
    let Some((s0, s1)) = clip_fraction(a, b, rect.shrink(3.0)) else {
        return false;
    };
    let visible_pixels = f64::from(d.length()) * (s1 - s0);
    if visible_pixels < 24.0 || !visible_pixels.is_finite() {
        return false;
    }
    let t0 = physical_fraction(s0, r.a.w, r.b.w);
    let t1 = physical_fraction(s1, r.a.w, r.b.w);
    let span = r.hi - r.lo;
    if span <= 0.0 || !span.is_finite() {
        return false;
    }
    let u0 = units.display(r.lo + span * t0);
    let u1 = units.display(r.lo + span * t1);
    let visible_units = u1 - u0;
    if !u0.is_finite() || !u1.is_finite() || visible_units <= 0.0 {
        return false;
    }
    let to_screen = |v: f64| {
        let t = (v * units.mm_per_unit() - r.lo) / span;
        a + d * screen_fraction(t.clamp(0.0, 1.0), r.a.w, r.b.w) as f32
    };
    let start = a + d * s0 as f32;
    let end = a + d * s1 as f32;
    stroke(painter, start, end, 1.1, color);
    for (p, original) in [(a, r.a.pos), (b, r.b.pos)] {
        if rect.contains(p) {
            if r.stock {
                stroke(painter, original + n * 3.0, p + n * 4.0, 0.8, color);
            }
            stroke(painter, p - n * 4.0, p + n * 5.0, 1.4, color);
        }
    }
    let middle = start + (end - start) * 0.5;
    if r.stock {
        label(
            painter,
            rect,
            occupied,
            middle + n * 24.0,
            format!(
                "{} · {} {}",
                AXES[r.axis],
                number(units.display(span), 6),
                units.symbol()
            ),
            12.0,
            color,
        );
    } else {
        // Nombre y unidad separados de las graduaciones; las cifras conservan el signo CNC.
        label(
            painter,
            rect,
            occupied,
            middle + n * 24.0,
            format!("{} [{}]", AXES[r.axis], units.symbol()),
            12.0,
            color,
        );
        for (p, value) in [(a, units.display(r.lo)), (b, units.display(r.hi))] {
            if value != 0.0 && rect.contains(p) {
                label(
                    painter,
                    rect,
                    occupied,
                    p + n * 13.0,
                    number(value, 6),
                    10.0,
                    color,
                );
            }
        }
        if u0 <= 0.0 && u1 >= 0.0 {
            let p = to_screen(0.0);
            stroke(painter, p - n * 4.0, p + n * 6.0, 1.4, color);
            label(
                painter,
                rect,
                occupied,
                p + n * 13.0,
                "0".into(),
                11.0,
                color,
            );
        }
    }
    // Aproximar por el tramo menos ampliado de la proyeccion perspectiva.
    // Asi no se amontonan las marcas en la parte mas alejada de la regla.
    let w_at = |t: f64| r.a.w + (r.b.w - r.a.w) * t;
    let (w0, w1) = (w_at(t0), w_at(t1));
    let distortion = (w0.max(w1) / w0.min(w1)).max(1.0);
    let Some(major) =
        nice_step((visible_units * 58.0 / visible_pixels * distortion).max(visible_units / 18.0))
    else {
        return true;
    };
    let minor = if major / visible_units * visible_pixels / distortion >= 60.0 {
        major / 5.0
    } else {
        major / 2.0
    };
    let step = minor;
    // Si la precision del f64 no permite avanzar, omitir graduaciones.
    let first = (u0 / step).ceil() * step;
    if !first.is_finite() || first + step == first {
        return true;
    }
    let digits = (-major.log10().floor()).max(0.0).min(8.0) as usize;
    for i in 0..MAX_TICKS {
        let v = first + i as f64 * step;
        if v > u1 + step * 1e-7 {
            break;
        }
        let p = to_screen(v);
        let k = v / major;
        let big = (k - k.round()).abs() < 1e-6;
        if !r.stock && v.abs() < step * 1e-6 {
            continue;
        }
        // Evitar duplicar terminales de cota.
        if p.distance(a) < 2.0 || p.distance(b) < 2.0 {
            continue;
        }
        let h = if big { 7.0 } else { 3.5 };
        stroke(painter, p, p + n * h, if big { 1.0 } else { 0.7 }, color);
        if big {
            label(
                painter,
                rect,
                occupied,
                p + n * 13.0,
                number(v, digits),
                10.0,
                color,
            );
        }
    }
    true
}

/// No captura eventos ni modifica el proyecto. El bruto y el origen conservan
/// sus interruptores de visibilidad; sin geometria valida no se dibuja nada.
pub fn paint(
    ui: &egui::Ui,
    rect: egui::Rect,
    project: &Project,
    mvp: Mat4,
    reserved: &[Option<egui::Rect>],
) -> [bool; 3] {
    let mut graduated = [false; 3];
    if !matches!(project.selection, Selection::Stock | Selection::Origin) {
        return graduated;
    }
    let (Some(model), Some(stock)) = (&project.model, &project.stock) else {
        return graduated;
    };
    if stock.validate().is_err() {
        return graduated;
    }
    let Some(max) = stock.max() else {
        return graduated;
    };
    let points = corners(stock.min, max);
    let screen = |p| project_point(model, mvp, rect, p);
    let units = work_units::current(ui.ctx());
    let painter = ui.painter_at(rect);
    let mut occupied: Vec<egui::Rect> = reserved.iter().flatten().copied().collect();
    match project.selection {
        Selection::Stock if stock.visible => {
            let center = std::array::from_fn(|i| stock.min[i] + stock.size[i] * 0.5);
            let Some(center) = screen(center) else {
                return graduated;
            };
            let projected = points.map(screen);
            for (axis, length) in stock.size.into_iter().enumerate() {
                if let Some(r) = stock_ruler(&projected, center.pos, rect, axis, length) {
                    draw_ruler(&painter, rect, units, r, &mut occupied);
                }
            }
        }
        Selection::Origin if project.origin.visible => {
            let (Ok(origin), Ok(basis)) = (
                project.origin.model_position(stock, &model.bounds),
                project.origin.rotation_basis(),
            ) else {
                return graduated;
            };
            for (axis, direction) in basis.into_iter().enumerate() {
                let Some((lo, hi)) = coordinate_range(&points, origin, direction) else {
                    continue;
                };
                let at = |v: f64| std::array::from_fn(|i| origin[i] + direction[i] * v);
                let (Some(a), Some(b)) = (screen(at(lo)), screen(at(hi))) else {
                    continue;
                };
                let d = b.pos - a.pos;
                let len = d.length();
                if len < 24.0 || !len.is_finite() {
                    continue;
                }
                let mut n = egui::vec2(-d.y, d.x) / len;
                if (axis == 2 && n.x < 0.0) || (axis != 2 && n.y < 0.0) {
                    n = -n;
                }
                let r = Ruler {
                    a,
                    b,
                    lo,
                    hi,
                    normal: n,
                    offset: 0.0,
                    axis,
                    stock: false,
                };
                graduated[axis] = draw_ruler(&painter, rect, units, r, &mut occupied);
            }
        }
        _ => {}
    }
    graduated
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn graduation_uses_125_series() {
        for (target, expected) in [
            (0.007, 0.01),
            (0.03, 0.05),
            (0.11, 0.2),
            (1.0, 1.0),
            (2.1, 5.0),
            (51.0, 100.0),
        ] {
            assert!((nice_step(target).unwrap() - expected).abs() < 1e-12);
        }
        assert!(nice_step(0.0).is_none());
        assert!(nice_step(f64::INFINITY).is_none());
    }

    #[test]
    fn perspective_marks_follow_physical_distance() {
        assert_eq!(screen_fraction(0.5, 1.0, 1.0), 0.5);
        assert!((screen_fraction(0.5, 1.0, 3.0) - 0.75).abs() < 1e-12);
        for t in [0.0, 0.1, 0.5, 0.9, 1.0] {
            assert!((physical_fraction(screen_fraction(t, 1.0, 3.0), 1.0, 3.0) - t).abs() < 1e-12);
        }
    }

    #[test]
    fn line_is_clipped_to_viewport() {
        let rect = egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(100.0, 100.0));
        assert_eq!(
            clip_fraction(egui::pos2(-50.0, 20.0), egui::pos2(150.0, 20.0), rect),
            Some((0.25, 0.75))
        );
        assert!(clip_fraction(egui::pos2(-10.0, 20.0), egui::pos2(-10.0, 30.0), rect).is_none());
    }

    #[test]
    fn cnc_range_has_signed_coordinates_and_rotation() {
        let pts = corners([10.0, 20.0, 30.0], [110.0, 100.0, 50.0]);
        let origin = [60.0, 60.0, 50.0];
        assert_eq!(
            coordinate_range(&pts, origin, [1.0, 0.0, 0.0]),
            Some((-50.0, 50.0))
        );
        assert_eq!(
            coordinate_range(&pts, origin, [0.0, 0.0, 1.0]),
            Some((-20.0, 0.0))
        );
        assert_eq!(
            coordinate_range(&pts, origin, [0.0, -1.0, 0.0]),
            Some((-40.0, 40.0))
        );
        assert_eq!(
            coordinate_range(&pts, [0.0, 0.0, 0.0], [1.0, 0.0, 0.0]),
            Some((0.0, 110.0))
        );
    }
}
