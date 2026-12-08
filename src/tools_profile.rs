//! Editor visual de la sección axial. Solo modifica el borrador de biblioteca.
//! El perfil válido procede de ToolGeometry::profile; el esquema no se guarda.
use crate::tools::model::{Tool, ToolGeometry, ToolKind};
use eframe::egui;

fn positive(v: f64) -> bool {
    v.is_finite() && v > 0.0
}

fn angle_valid(v: f64) -> bool {
    v.is_finite() && v > 0.0 && v < 180.0
}

fn profile_valid(tool: &Tool) -> bool {
    positive(tool.shank_diameter_mm)
        && positive(tool.total_length_mm)
        && tool.total_length_mm >= tool.cutting_length_mm
        && tool.geometry.validate(tool.cutting_length_mm).is_ok()
}

/// Geometría ilustrativa únicamente para mantener las cotas accesibles durante
/// la introducción de datos incompletos. No se asigna al borrador.
fn schematic(kind: ToolKind) -> Tool {
    let mut tool = Tool::blank(kind);
    tool.geometry = match kind {
        ToolKind::Flat => ToolGeometry::Flat {
            cutting_diameter_mm: 12.0,
        },
        ToolKind::BallNose => ToolGeometry::BallNose {
            cutting_diameter_mm: 12.0,
        },
        ToolKind::BullNose => ToolGeometry::BullNose {
            cutting_diameter_mm: 12.0,
            corner_radius_mm: 2.0,
        },
        ToolKind::VBit => ToolGeometry::VBit {
            cutting_diameter_mm: 12.0,
            included_angle_deg: 60.0,
        },
        ToolKind::ConicalFlat => ToolGeometry::ConicalFlat {
            cutting_diameter_mm: 12.0,
            tip_diameter_mm: 2.0,
            included_angle_deg: 60.0,
        },
        ToolKind::ConicalBall => ToolGeometry::ConicalBall {
            cutting_diameter_mm: 12.0,
            tip_sphere_radius_mm: 2.0,
            included_angle_deg: 60.0,
        },
    };
    tool.shank_diameter_mm = 8.0;
    tool.cutting_length_mm = 20.0;
    tool.total_length_mm = 42.0;
    tool
}

/// Silueta tipológica para la biblioteca. Usa el perfil ilustrativo existente,
/// no la geometría guardada de una herramienta concreta ni datos CAM nuevos.
pub(crate) fn paint_kind_icon(ui: &egui::Ui, rect: egui::Rect, kind: ToolKind) {
    let mut tool = schematic(kind);
    tool.cutting_length_mm = 12.0;
    tool.total_length_mm = 20.0;
    let Ok(points) = tool.geometry.profile(tool.cutting_length_mm) else {
        return;
    };
    let painter = ui.painter_at(rect);
    let width = rect.width() * 0.88 / tool.geometry.diameter_mm() as f32;
    let height = rect.height() * 0.9 / tool.total_length_mm as f32;
    let bottom = rect.bottom() - rect.height() * 0.05;
    let pos = |radius: f64, z: f64| {
        egui::pos2(
            rect.center().x + radius as f32 * width,
            bottom - z as f32 * height,
        )
    };
    let (cut, shaft, edge) = if ui.visuals().dark_mode {
        (
            egui::Color32::from_rgb(95, 185, 221),
            egui::Color32::from_rgb(145, 155, 165),
            egui::Color32::from_gray(215),
        )
    } else {
        (
            egui::Color32::from_rgb(36, 130, 170),
            egui::Color32::from_gray(128),
            egui::Color32::from_gray(60),
        )
    };
    let r = tool.shank_diameter_mm * 0.5;
    painter.rect_filled(
        egui::Rect::from_two_pos(
            pos(-r, tool.total_length_mm),
            pos(r, tool.cutting_length_mm),
        ),
        0.0,
        shaft,
    );
    let mut outline = Vec::with_capacity(points.len() * 2 + 1);
    for p in &points {
        outline.push(pos(p.radius_mm, p.z_mm));
    }
    for p in points.iter().rev() {
        outline.push(pos(-p.radius_mm, p.z_mm));
    }
    for pair in points.windows(2) {
        let a = pair[0];
        let b = pair[1];
        painter.add(egui::Shape::convex_polygon(
            vec![
                pos(-a.radius_mm, a.z_mm),
                pos(a.radius_mm, a.z_mm),
                pos(b.radius_mm, b.z_mm),
                pos(-b.radius_mm, b.z_mm),
            ],
            cut,
            egui::Stroke::NONE,
        ));
    }
    if let Some(first) = outline.first().copied() {
        outline.push(first);
        painter.add(egui::Shape::line(outline, egui::Stroke::new(0.65, edge)));
    }
}

fn line(painter: &egui::Painter, points: [egui::Pos2; 2], color: egui::Color32) {
    painter.line_segment(points, egui::Stroke::new(0.9, color));
}

// Flecha abierta: la punta está exactamente en el extremo medido.
fn arrow(painter: &egui::Painter, tip: egui::Pos2, towards: egui::Vec2, color: egui::Color32) {
    let len = towards.length();
    if !len.is_finite() || len < 0.001 {
        return;
    }
    let u = towards / len;
    let n = egui::vec2(-u.y, u.x);
    let back = tip + u * 6.0;
    line(painter, [back + n * 2.5, tip], color);
    line(painter, [back - n * 2.5, tip], color);
}

fn extension(painter: &egui::Painter, from: egui::Pos2, to: egui::Pos2, color: egui::Color32) {
    let v = to - from;
    let len = v.length();
    if len > 3.0 && len.is_finite() {
        let u = v / len;
        line(painter, [from + u * 2.0, to + u * 4.0], color);
    }
}

/// Cota lineal entre dos extremos. Si es corta, las flechas se ponen fuera.
fn dimension_line(painter: &egui::Painter, a: egui::Pos2, b: egui::Pos2, color: egui::Color32) {
    let v = b - a;
    let len = v.length();
    if !len.is_finite() || len < 0.001 {
        return;
    }
    let u = v / len;
    if len >= 18.0 {
        line(painter, [a, b], color);
        arrow(painter, a, u, color);
        arrow(painter, b, -u, color);
    } else {
        line(painter, [a - u * 9.0, b + u * 9.0], color);
        arrow(painter, a, -u, color);
        arrow(painter, b, u, color);
    }
}

fn horizontal_dimension(
    painter: &egui::Painter,
    a: egui::Pos2,
    b: egui::Pos2,
    y: f32,
    color: egui::Color32,
) {
    let aa = egui::pos2(a.x, y);
    let bb = egui::pos2(b.x, y);
    extension(painter, a, aa, color);
    extension(painter, b, bb, color);
    dimension_line(painter, aa, bb, color);
}

fn vertical_dimension(
    painter: &egui::Painter,
    a: egui::Pos2,
    b: egui::Pos2,
    x: f32,
    color: egui::Color32,
) {
    let aa = egui::pos2(x, a.y);
    let bb = egui::pos2(x, b.y);
    extension(painter, a, aa, color);
    extension(painter, b, bb, color);
    dimension_line(painter, aa, bb, color);
}

fn radius_dimension(
    painter: &egui::Painter,
    center: egui::Pos2,
    contact: egui::Pos2,
    field: egui::Pos2,
    color: egui::Color32,
) {
    let v = contact - center;
    let len = v.length();
    if !len.is_finite() || len < 0.001 {
        return;
    }
    let u = v / len;
    let out = contact + u * 12.0;
    let elbow = egui::pos2(field.x, out.y);
    line(painter, [center, out], color);
    arrow(painter, contact, u, color);
    line(painter, [elbow, out], color);
    line(painter, [elbow, field], color);
    for axis in [egui::vec2(3.0, 0.0), egui::vec2(0.0, 3.0)] {
        line(painter, [center - axis, center + axis], color);
    }
}

/// Arco del ángulo incluido, apoyado en un punto real del flanco derecho.
/// La construcción relativa evita proyectar el vértice virtual, que puede
/// quedar muy lejos de la punta en conos truncados o de ángulo pequeño.
fn angular_points(cx: f32, flank: egui::Pos2, angle: f64) -> Option<Vec<egui::Pos2>> {
    let half = angle.to_radians() * 0.5;
    let dx = f64::from(flank.x - cx);
    if !angle_valid(angle) || !dx.is_finite() || dx <= 0.0 {
        return None;
    }
    let radius = dx / half.sin();
    let points: Vec<_> = (0..=32)
        .map(|i| {
            let t = -half + 2.0 * half * f64::from(i) / 32.0;
            // cos(half) - cos(t), sin cancelación para ángulos pequeños.
            let dy = -2.0 * radius * ((half + t) * 0.5).sin() * ((half - t) * 0.5).sin();
            egui::pos2(cx + (radius * t.sin()) as f32, flank.y + dy as f32)
        })
        .collect();
    if points.iter().all(|p| p.x.is_finite() && p.y.is_finite()) {
        Some(points)
    } else {
        None
    }
}

/// El campo queda junto al cono. En lienzos estrechos utiliza la columna
/// derecha, sin superponerse al campo de longitud de corte.
fn angle_field_position(
    rect: egui::Rect,
    flank: egui::Pos2,
    body_right: f32,
    right_field: egui::Pos2,
    right_x: f32,
    bottom: f32,
) -> egui::Pos2 {
    let inner_max = right_x - 49.0;
    let inner_min = body_right + 53.0;
    let min_y = rect.top() + 46.0;
    let max_y = bottom - 16.0;
    let mut y = (flank.y - 16.0).clamp(min_y, max_y);
    if inner_min <= inner_max {
        let x = (rect.center().x + rect.width() * 0.16).clamp(inner_min, inner_max);
        egui::pos2(x, y)
    } else {
        if (y - right_field.y).abs() < 33.0 {
            let above = right_field.y - 33.0;
            y = if above >= min_y {
                above
            } else {
                (right_field.y + 33.0).min(max_y)
            };
        }
        egui::pos2(right_field.x, y)
    }
}

fn angle_dimension(
    painter: &egui::Painter,
    cx: f32,
    flank: egui::Pos2,
    angle: f64,
    field: egui::Pos2,
    color: egui::Color32,
) {
    // El arco termina en las dos generatrices reales, también en las puntas
    // truncadas y redondeadas. No se dibuja un detalle angular independiente.
    if let Some(points) = angular_points(cx, flank, angle) {
        let left = points[0];
        let right = points[points.len() - 1];
        let half = (angle.to_radians() * 0.5) as f32;
        let tangent_left = egui::vec2(half.cos(), -half.sin());
        let tangent_right = egui::vec2(-half.cos(), -half.sin());
        let span = right.x - left.x;
        painter.add(egui::Shape::line(points, egui::Stroke::new(0.9, color)));
        if span >= 18.0 {
            arrow(painter, left, tangent_left, color);
            arrow(painter, right, tangent_right, color);
        } else if span >= 3.0 {
            // Flechas exteriores para que no se tapen en ángulos pequeños.
            arrow(painter, left, -tangent_left, color);
            arrow(painter, right, -tangent_right, color);
        }
    }
    let edge = field - egui::vec2(44.0, 0.0);
    let elbow = egui::pos2((flank.x + 14.0).min(edge.x - 4.0), edge.y);
    line(painter, [flank, elbow], color);
    line(painter, [elbow, edge], color);
    painter.circle_filled(flank, 1.5, color);
}

/// Identidad estable por cota; conversión exclusivamente de presentación.
fn dimension(
    ui: &mut egui::Ui,
    center: egui::Pos2,
    id: &'static str,
    prefix: &'static str,
    tooltip: &'static str,
    value: &mut f64,
    angle: bool,
    valid: bool,
) {
    let units = crate::work_units::current(ui.ctx());
    let factor = if angle { 1.0 } else { units.mm_per_unit() };
    let mut view = *value / factor;
    let rect = egui::Rect::from_center_size(center, egui::vec2(88.0, 25.0));
    let response = ui
        .push_id(id, |ui| {
            ui.put(
                rect,
                egui::DragValue::new(&mut view)
                    .speed(0.1 / factor)
                    .max_decimals(8)
                    .prefix(prefix)
                    .suffix(if angle { "°" } else { "" }),
            )
        })
        .inner
        .on_hover_text(tooltip);
    if response.changed() {
        let physical = view * factor;
        if physical.is_finite() {
            *value = physical;
        }
        ui.ctx().request_repaint();
    }
    if !valid {
        ui.painter().rect_stroke(
            response.rect,
            3.0,
            egui::Stroke::new(1.5, ui.visuals().error_fg_color),
            egui::StrokeKind::Inside,
        );
    }
}

pub fn edit(ui: &mut egui::Ui, draft: &mut Tool) {
    let valid = profile_valid(draft);
    let fallback;
    let tool = if valid {
        &*draft
    } else {
        fallback = schematic(draft.geometry.kind());
        &fallback
    };
    let width = ui.available_width().max(340.0);
    let (rect, _) = ui.allocate_exact_size(egui::vec2(width, 432.0), egui::Sense::hover());
    let painter = ui.painter_at(rect);
    let (bg, guide, ink, cutter, shaft) = if ui.visuals().dark_mode {
        (
            egui::Color32::from_rgb(25, 30, 36),
            egui::Color32::from_rgb(146, 160, 173),
            egui::Color32::from_rgb(214, 224, 232),
            egui::Color32::from_rgb(95, 185, 221),
            egui::Color32::from_rgb(135, 146, 156),
        )
    } else {
        (
            ui.visuals().extreme_bg_color,
            egui::Color32::from_rgb(79, 98, 113),
            egui::Color32::from_rgb(37, 51, 65),
            egui::Color32::from_rgb(88, 174, 211),
            egui::Color32::from_rgb(166, 177, 188),
        )
    };
    painter.rect_filled(rect, 5.0, bg);
    let cx = rect.center().x;
    let bottom = rect.bottom() - 112.0;
    let max_d = tool.geometry.diameter_mm().max(tool.shank_diameter_mm);
    let usable_width = f64::from((width - 232.0).max(80.0));
    // Normalizar antes de multiplicar: evita desbordar la escala con cotas
    // positivas extremas y conserva la proporción del perfil nominal.
    let drawn_width = (max_d / tool.total_length_mm * 240.0).min(usable_width);
    let drawn_height = (tool.total_length_mm / max_d * usable_width).min(240.0);
    let pos = |r: f64, z: f64| {
        egui::pos2(
            cx + (r / max_d * drawn_width) as f32,
            bottom - (z / tool.total_length_mm * drawn_height) as f32,
        )
    };
    let cut = tool.cutting_length_mm;
    let total = tool.total_length_mm;
    let rd = tool.geometry.diameter_mm() * 0.5;
    let rs = tool.shank_diameter_mm * 0.5;
    let shoulder = pos(0.0, cut).y;
    let top = pos(0.0, total).y;
    let height = tool.geometry.tip_height_mm().unwrap_or(0.0);
    let tip_radius = match &tool.geometry {
        ToolGeometry::Flat { .. } => rd,
        ToolGeometry::BullNose {
            corner_radius_mm, ..
        } => rd - corner_radius_mm,
        ToolGeometry::ConicalFlat {
            tip_diameter_mm, ..
        } => tip_diameter_mm * 0.5,
        _ => 0.0,
    };
    let top_field = egui::pos2(cx, rect.top() + 22.0);
    let bottom_field = egui::pos2(cx, bottom + 83.0);
    let left_field = egui::pos2(rect.left() + 49.0, (top + bottom) * 0.5);
    let right_field = egui::pos2(rect.right() - 49.0, (shoulder + bottom) * 0.5);
    let tip_field = egui::pos2(rect.left() + 49.0, bottom + 20.0);
    let radius_field = egui::pos2(rect.left() + 49.0, bottom + 20.0);
    let left_x = rect.left() + 100.0;
    let right_x = rect.right() - 100.0;
    // Punto situado al 80 % del tramo cónico real, desde la punta o
    // tangencia hasta el diámetro máximo. No depende del vértice virtual.
    let (cone_r, cone_z) = match &tool.geometry {
        ToolGeometry::ConicalFlat {
            tip_diameter_mm, ..
        } => (*tip_diameter_mm * 0.5, 0.0),
        ToolGeometry::ConicalBall {
            tip_sphere_radius_mm: r,
            included_angle_deg: a,
            ..
        } => {
            let half = a.to_radians() * 0.5;
            (r * half.cos(), r * (1.0 - half.sin()))
        }
        _ => (0.0, 0.0),
    };
    let angle_flank = pos(
        cone_r + (rd - cone_r) * 0.8,
        cone_z + (height - cone_z) * 0.8,
    );
    let angle_field = angle_field_position(
        rect,
        angle_flank,
        pos(rd.max(rs), cut).x,
        right_field,
        right_x,
        bottom,
    );
    // Eje de simetría. Las dimensiones se dibujan después del perfil.
    for i in 0..28 {
        let y = rect.top() + 48.0 + i as f32 * 12.0;
        if y < bottom + 10.0 {
            line(
                &painter,
                [egui::pos2(cx, y), egui::pos2(cx, y + 6.0)],
                guide,
            );
        }
    }
    // Perfil nominal exacto; mismo generador que el dibujo anterior.
    if let Ok(points) = tool.geometry.profile(cut) {
        let right: Vec<_> = points.iter().map(|p| pos(p.radius_mm, p.z_mm)).collect();
        let left: Vec<_> = points.iter().map(|p| pos(-p.radius_mm, p.z_mm)).collect();
        for i in 1..points.len() {
            painter.add(egui::Shape::convex_polygon(
                vec![left[i - 1], right[i - 1], right[i], left[i]],
                cutter,
                egui::Stroke::NONE,
            ));
        }
        let stroke = egui::Stroke::new(1.2, ink);
        if let (Some(a), Some(b)) = (left.first(), right.first()) {
            painter.line_segment([*a, *b], stroke);
        }
        painter.add(egui::Shape::line(left, stroke));
        painter.add(egui::Shape::line(right, stroke));
        if total > cut {
            let shaft_rect = egui::Rect::from_two_pos(pos(-rs, total), pos(rs, cut));
            painter.rect_filled(shaft_rect, 0.0, shaft);
            painter.rect_stroke(shaft_rect, 0.0, stroke, egui::StrokeKind::Inside);
        }
        for sign in [-1.0, 1.0] {
            painter.line_segment([pos(sign * rs, cut), pos(sign * rd, cut)], stroke);
        }
    }
    // Diámetros: medir entre los dos laterales, no desde un punto aislado.
    horizontal_dimension(
        &painter,
        pos(-rs, total),
        pos(rs, total),
        top_field.y + 19.0,
        guide,
    );
    vertical_dimension(
        &painter,
        pos(-rs, total),
        pos(-tip_radius, 0.0),
        left_x,
        guide,
    );
    vertical_dimension(&painter, pos(rd, cut), pos(tip_radius, 0.0), right_x, guide);
    horizontal_dimension(
        &painter,
        pos(-rd, height),
        pos(rd, height),
        bottom_field.y - 20.0,
        guide,
    );
    let detail = if ui.visuals().dark_mode {
        egui::Color32::from_rgb(240, 207, 135)
    } else {
        egui::Color32::from_rgb(122, 75, 0)
    };
    match &tool.geometry {
        ToolGeometry::BullNose {
            corner_radius_mm: r,
            ..
        } => {
            let t = std::f64::consts::FRAC_PI_4;
            radius_dimension(
                &painter,
                pos(-rd + r, *r),
                pos(-rd + r - r * t.sin(), r * (1.0 - t.cos())),
                radius_field,
                detail,
            );
        }
        ToolGeometry::ConicalBall {
            tip_sphere_radius_mm: r,
            included_angle_deg: a,
            ..
        } => {
            let alpha = a.to_radians() * 0.5;
            let t = (std::f64::consts::FRAC_PI_2 - alpha) * 0.5;
            radius_dimension(
                &painter,
                pos(0.0, *r),
                pos(-r * t.sin(), r * (1.0 - t.cos())),
                radius_field,
                detail,
            );
            angle_dimension(&painter, cx, angle_flank, *a, angle_field, detail);
        }
        ToolGeometry::ConicalFlat {
            tip_diameter_mm: d,
            included_angle_deg: a,
            ..
        } => {
            horizontal_dimension(
                &painter,
                pos(-d * 0.5, 0.0),
                pos(d * 0.5, 0.0),
                tip_field.y,
                guide,
            );
            line(
                &painter,
                [egui::pos2(pos(-d * 0.5, 0.0).x, tip_field.y), tip_field],
                guide,
            );
            angle_dimension(&painter, cx, angle_flank, *a, angle_field, detail);
        }
        ToolGeometry::VBit {
            included_angle_deg: a,
            ..
        } => {
            angle_dimension(&painter, cx, angle_flank, *a, angle_field, detail);
        }
        _ => {}
    }
    let units = crate::work_units::current(ui.ctx());
    painter.text(
        rect.left_top() + egui::vec2(9.0, 8.0),
        egui::Align2::LEFT_TOP,
        if valid {
            "Perfil nominal"
        } else {
            "Esquema sin escala"
        },
        egui::FontId::proportional(11.0),
        if valid {
            ink
        } else {
            ui.visuals().warn_fg_color
        },
    );
    painter.text(
        rect.right_top() + egui::vec2(-9.0, 8.0),
        egui::Align2::RIGHT_TOP,
        units.symbol(),
        egui::FontId::proportional(11.0),
        ink,
    );
    // Dejar de prestar el perfil antes de editar el borrador.
    let d = draft.geometry.diameter_mm();
    let cut_ok = positive(draft.cutting_length_mm)
        && draft
            .geometry
            .tip_height_mm()
            .map_or(true, |h| draft.cutting_length_mm >= h);
    let total_ok =
        positive(draft.total_length_mm) && draft.total_length_mm >= draft.cutting_length_mm;
    let shaft_ok = positive(draft.shank_diameter_mm);
    dimension(
        ui,
        top_field,
        "shaft",
        "Øm ",
        "Diámetro del mango",
        &mut draft.shank_diameter_mm,
        false,
        shaft_ok,
    );
    dimension(
        ui,
        left_field,
        "total",
        "L ",
        "Longitud total desde la punta; no es la salida de la pinza",
        &mut draft.total_length_mm,
        false,
        total_ok,
    );
    dimension(
        ui,
        right_field,
        "cut",
        "Lc ",
        "Longitud de corte",
        &mut draft.cutting_length_mm,
        false,
        cut_ok,
    );
    let diameter = match &mut draft.geometry {
        ToolGeometry::Flat {
            cutting_diameter_mm,
        }
        | ToolGeometry::BallNose {
            cutting_diameter_mm,
        }
        | ToolGeometry::BullNose {
            cutting_diameter_mm,
            ..
        }
        | ToolGeometry::VBit {
            cutting_diameter_mm,
            ..
        }
        | ToolGeometry::ConicalFlat {
            cutting_diameter_mm,
            ..
        }
        | ToolGeometry::ConicalBall {
            cutting_diameter_mm,
            ..
        } => cutting_diameter_mm,
    };
    dimension(
        ui,
        bottom_field,
        "diameter",
        "Øc ",
        "Diámetro máximo de corte",
        diameter,
        false,
        positive(d),
    );
    let d = draft.geometry.diameter_mm();
    match &mut draft.geometry {
        ToolGeometry::BullNose {
            corner_radius_mm: r,
            ..
        } => {
            let ok = positive(*r) && (!positive(d) || *r <= d * 0.5);
            dimension(
                ui,
                radius_field,
                "corner",
                "R ",
                "Radio de esquina",
                r,
                false,
                ok,
            );
        }
        ToolGeometry::VBit {
            included_angle_deg: a,
            ..
        } => {
            let ok = angle_valid(*a);
            dimension(
                ui,
                angle_field,
                "angle",
                "α ",
                "Ángulo total incluido, no semiángulo",
                a,
                true,
                ok,
            );
        }
        ToolGeometry::ConicalFlat {
            tip_diameter_mm: tip,
            included_angle_deg: a,
            ..
        } => {
            let ok = positive(*tip) && (!positive(d) || *tip < d);
            dimension(
                ui,
                tip_field,
                "tip",
                "Øp ",
                "Diámetro de punta plana",
                tip,
                false,
                ok,
            );
            let ok = angle_valid(*a);
            dimension(
                ui,
                angle_field,
                "angle",
                "α ",
                "Ángulo total incluido, no semiángulo",
                a,
                true,
                ok,
            );
        }
        ToolGeometry::ConicalBall {
            tip_sphere_radius_mm: r,
            included_angle_deg: a,
            ..
        } => {
            let ok = positive(*r)
                && (!positive(d)
                    || !angle_valid(*a)
                    || d * 0.5 > *r * (a.to_radians() * 0.5).cos());
            dimension(
                ui,
                radius_field,
                "sphere",
                "R ",
                "Radio esférico de punta",
                r,
                false,
                ok,
            );
            let ok = angle_valid(*a);
            dimension(
                ui,
                angle_field,
                "angle",
                "α ",
                "Ángulo total incluido, no semiángulo",
                a,
                true,
                ok,
            );
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn angular_arc_joins_both_flanks_at_the_included_angle() {
        for angle in [0.01_f64, 9.0, 60.0, 150.0, 179.0] {
            let p = egui::pos2(112.0, 200.0);
            let points = angular_points(100.0, p, angle).unwrap();
            assert_eq!(points[0], egui::pos2(88.0, 200.0));
            assert_eq!(points[32], p);
            let expected_sag = 12.0 * (angle.to_radians() * 0.25).tan();
            assert!((f64::from(200.0 - points[16].y) - expected_sag).abs() < 2e-5);
            assert!((points[16].x - 100.0).abs() < 1e-5);
        }
    }

    #[test]
    fn angle_field_is_inside_canvas_and_separate_from_cut_length() {
        for width in [340.0_f32, 550.0, 900.0] {
            let rect = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(width, 432.0));
            let cut_field = egui::pos2(width - 49.0, 220.0);
            let field = angle_field_position(
                rect,
                egui::pos2(width * 0.5 + 12.0, 236.0),
                width * 0.5 + 12.0,
                cut_field,
                width - 100.0,
                320.0,
            );
            let size = egui::vec2(88.0, 25.0);
            let box_rect = egui::Rect::from_center_size(field, size);
            assert!(rect.contains(box_rect.min) && rect.contains(box_rect.max));
            assert!(!box_rect.intersects(egui::Rect::from_center_size(cut_field, size)));
        }
    }

    #[test]
    fn schematic_profiles_are_valid_for_all_families() {
        for kind in ToolKind::ALL {
            let sample = schematic(kind);
            assert_eq!(sample.geometry.kind(), kind);
            assert!(profile_valid(&sample));
            assert!(!profile_valid(&Tool::blank(kind)));
        }
    }
}
