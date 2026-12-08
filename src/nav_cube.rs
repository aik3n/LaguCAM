//! Cubo de orientacion del visor (solo UI, no participa en CAM ni en el render STL).
//! Caras axiales, aristas a 45 grados y vertices isometricos; fondo transparente.
use crate::navigation;
use eframe::egui;
use glam::Vec3;

#[derive(Clone, Copy, Debug)]
pub struct SnapTarget {
    pub yaw: f32,
    pub pitch: f32,
    pub axial: bool,
}

impl SnapTarget {
    fn from_direction(dir: Vec3, axial: bool) -> Self {
        let horizontal = dir.x.hypot(dir.y);
        let yaw = if horizontal < 0.0001 {
            navigation::TOP_VIEW_YAW
        } else {
            dir.y.atan2(dir.x)
        };
        let pitch = dir.z.atan2(horizontal);
        Self { yaw, pitch, axial }
    }
}

/// Transicion de orientacion del cubo, no altera centro, zoom ni pivote.
pub struct Transition {
    started: std::time::Instant,
    from_yaw: f32,
    from_pitch: f32,
    yaw_delta: f32,
    target: SnapTarget,
}

impl Transition {
    const SECONDS: f32 = 0.20;

    pub fn new(yaw: f32, pitch: f32, target: SnapTarget) -> Self {
        let pi = std::f32::consts::PI;
        let yaw_delta = (target.yaw - yaw + pi).rem_euclid(2.0 * pi) - pi;
        Self {
            started: std::time::Instant::now(),
            from_yaw: yaw,
            from_pitch: pitch,
            yaw_delta,
            target,
        }
    }

    pub fn sample(&self) -> (SnapTarget, bool) {
        self.sample_at(self.started.elapsed().as_secs_f32())
    }

    fn sample_at(&self, elapsed: f32) -> (SnapTarget, bool) {
        let t = (elapsed / Self::SECONDS).clamp(0.0, 1.0);
        if t >= 1.0 {
            // La vista final es exactamente la vista nominal del cubo.
            return (self.target, true);
        }
        let eased = t * t * (3.0 - 2.0 * t);
        (
            SnapTarget {
                yaw: self.from_yaw + self.yaw_delta * eased,
                pitch: self.from_pitch + (self.target.pitch - self.from_pitch) * eased,
                // Conservar la proyeccion durante el movimiento.
                axial: false,
            },
            false,
        )
    }
}

pub fn viewport_rect(viewport: egui::Rect) -> Option<egui::Rect> {
    (viewport.width() >= 180.0 && viewport.height() >= 178.0).then(|| {
        egui::Rect::from_min_size(
            egui::pos2(viewport.right() - 126.0, viewport.top() + 8.0),
            egui::vec2(114.0, 114.0),
        )
    })
}

#[derive(Clone, Copy)]
struct Face {
    normal: Vec3,
    label: &'static str,
    vertices: [Vec3; 4],
    color: egui::Color32,
}

fn faces() -> [Face; 6] {
    let v = Vec3::new;
    [
        Face {
            normal: Vec3::Z,
            label: "+Z",
            vertices: [
                v(-1., -1., 1.),
                v(1., -1., 1.),
                v(1., 1., 1.),
                v(-1., 1., 1.),
            ],
            color: egui::Color32::from_rgb(141, 161, 185),
        },
        Face {
            normal: -Vec3::Z,
            label: "-Z",
            vertices: [
                v(-1., -1., -1.),
                v(-1., 1., -1.),
                v(1., 1., -1.),
                v(1., -1., -1.),
            ],
            color: egui::Color32::from_rgb(122, 143, 164),
        },
        Face {
            normal: Vec3::X,
            label: "+X",
            vertices: [
                v(1., -1., -1.),
                v(1., 1., -1.),
                v(1., 1., 1.),
                v(1., -1., 1.),
            ],
            color: egui::Color32::from_rgb(95, 123, 151),
        },
        Face {
            normal: -Vec3::X,
            label: "-X",
            vertices: [
                v(-1., -1., -1.),
                v(-1., -1., 1.),
                v(-1., 1., 1.),
                v(-1., 1., -1.),
            ],
            color: egui::Color32::from_rgb(95, 123, 151),
        },
        Face {
            normal: Vec3::Y,
            label: "+Y",
            vertices: [
                v(-1., 1., -1.),
                v(-1., 1., 1.),
                v(1., 1., 1.),
                v(1., 1., -1.),
            ],
            color: egui::Color32::from_rgb(110, 138, 163),
        },
        Face {
            normal: -Vec3::Y,
            label: "-Y",
            vertices: [
                v(-1., -1., -1.),
                v(1., -1., -1.),
                v(1., -1., 1.),
                v(-1., -1., 1.),
            ],
            color: egui::Color32::from_rgb(110, 138, 163),
        },
    ]
}

fn project(point: Vec3, right: Vec3, up: Vec3, center: egui::Pos2) -> egui::Pos2 {
    let scale = 25.5;
    center + egui::vec2(point.dot(right) * scale, -point.dot(up) * scale)
}

fn inside_convex(poly: &[egui::Pos2; 4], p: egui::Pos2) -> bool {
    let mut positive = false;
    let mut negative = false;
    for i in 0..4 {
        let a = poly[i];
        let b = poly[(i + 1) % 4];
        let cross = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
        positive |= cross > 0.001;
        negative |= cross < -0.001;
    }
    !(positive && negative)
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Feature {
    Face(usize),
    Edge(Vec3), // Punto medio: dos componentes ±1 y una cero.
    Corner(Vec3),
}

type ProjectedFace = (usize, [egui::Pos2; 4], f32);

fn visible_features(all: &[Face; 6], visible: &[ProjectedFace]) -> (Vec<Vec3>, Vec<(Vec3, Vec3)>) {
    let mut corners = Vec::with_capacity(8);
    let mut edges = Vec::with_capacity(12);
    for (index, _, _) in visible {
        let vertices = all[*index].vertices;
        for i in 0..4 {
            let a = vertices[i];
            let b = vertices[(i + 1) % 4];
            if !corners.contains(&a) {
                corners.push(a);
            }
            if !edges
                .iter()
                .any(|&(c, d)| (a == c && b == d) || (a == d && b == c))
            {
                edges.push((a, b));
            }
        }
    }
    (corners, edges)
}

fn segment_distance(p: egui::Pos2, a: egui::Pos2, b: egui::Pos2) -> Option<(f32, f32)> {
    let ab = b - a;
    let len2 = ab.length_sq();
    if len2 < 0.01 {
        return None;
    }
    let t = ((p - a).dot(ab) / len2).clamp(0.0, 1.0);
    Some((p.distance(a + ab * t), t))
}

fn nearer(distance: f32, depth: f32, previous: Option<(Feature, f32, f32)>) -> bool {
    previous
        .is_none_or(|(_, d, z)| distance < d - 0.05 || ((distance - d).abs() <= 0.05 && depth > z))
}

fn hit_test(
    pointer: egui::Pos2,
    right: Vec3,
    up: Vec3,
    back: Vec3,
    center: egui::Pos2,
    visible: &[ProjectedFace],
    corners: &[Vec3],
    edges: &[(Vec3, Vec3)],
) -> Option<Feature> {
    // Prioridad fija: vértice, arista, cara. Solo elementos de caras visibles.
    let mut best = None;
    for &corner in corners {
        let distance = pointer.distance(project(corner, right, up, center));
        let depth = corner.dot(back);
        if distance <= 7.5 && nearer(distance, depth, best) {
            best = Some((Feature::Corner(corner), distance, depth));
        }
    }
    if let Some((feature, _, _)) = best {
        return Some(feature);
    }
    for &(a, b) in edges {
        if let Some((distance, t)) = segment_distance(
            pointer,
            project(a, right, up, center),
            project(b, right, up, center),
        ) {
            let depth = a.lerp(b, t).dot(back);
            if distance <= 5.0 && nearer(distance, depth, best) {
                best = Some((Feature::Edge((a + b) * 0.5), distance, depth));
            }
        }
    }
    if let Some((feature, _, _)) = best {
        return Some(feature);
    }
    visible
        .iter()
        .rev()
        .find(|(_, poly, _)| inside_convex(poly, pointer))
        .map(|(index, _, _)| Feature::Face(*index))
}

fn target(feature: Feature, all: &[Face; 6]) -> SnapTarget {
    match feature {
        Feature::Face(index) => SnapTarget::from_direction(all[index].normal, true),
        Feature::Edge(midpoint) | Feature::Corner(midpoint) => {
            SnapTarget::from_direction(midpoint.normalize(), false)
        }
    }
}

fn direction_key(dir: Vec3) -> i32 {
    (dir.x as i32 + 1) * 9 + (dir.y as i32 + 1) * 3 + dir.z as i32 + 1
}

fn glow(ui: &egui::Ui, key: i32, active: bool) -> f32 {
    ui.ctx()
        .animate_bool_with_time(ui.make_persistent_id(("nav_cube_hover", key)), active, 0.12)
}

fn tinted(a: egui::Color32, b: egui::Color32, t: f32) -> egui::Color32 {
    let channel = |x: u8, y: u8| (x as f32 + (y as f32 - x as f32) * t).round() as u8;
    egui::Color32::from_rgb(
        channel(a.r(), b.r()),
        channel(a.g(), b.g()),
        channel(a.b(), b.b()),
    )
}

fn alpha(rgb: [u8; 3], strength: f32, opacity: f32) -> egui::Color32 {
    egui::Color32::from_rgba_unmultiplied(
        rgb[0],
        rgb[1],
        rgb[2],
        (255.0 * strength * opacity).round() as u8,
    )
}

/// Dibuja únicamente la geometría del cubo y su realce local, sin fondo.
/// El viewport conserva la adquisición del clic y las reglas de navegación.
pub fn paint(
    ui: &egui::Ui,
    rect: egui::Rect,
    yaw: f32,
    pitch: f32,
    pointer: Option<egui::Pos2>,
    clicked: bool,
) -> Option<SnapTarget> {
    let painter = ui.painter();
    let (right, up, back) = navigation::camera_axes(yaw, pitch);
    let all = faces();
    let center = rect.center();
    let mut visible: Vec<ProjectedFace> = Vec::with_capacity(3);
    for (index, face) in all.iter().enumerate() {
        let facing = face.normal.dot(back);
        if facing > 0.00001 {
            visible.push((
                index,
                face.vertices.map(|v| project(v, right, up, center)),
                facing,
            ));
        }
    }
    visible.sort_by(|a, b| a.2.total_cmp(&b.2));
    let (corners, edges) = visible_features(&all, &visible);
    let hovered = pointer
        .filter(|p| rect.contains(*p))
        .and_then(|p| hit_test(p, right, up, back, center, &visible, &corners, &edges));
    // Paleta propia del cubo: contrasta con el cielo y con la pieza, sin depender del tema.
    let edge_ink = egui::Color32::from_rgb(46, 65, 81);
    let ink = egui::Color32::from_rgb(23, 35, 48);
    let cyan = [67, 225, 238];
    let mut face_glows = Vec::with_capacity(3);
    for (index, poly, facing) in &visible {
        let face = &all[*index];
        let strength = glow(
            ui,
            direction_key(face.normal),
            hovered == Some(Feature::Face(*index)),
        );
        face_glows.push((*poly, strength));
        let base = tinted(face.color, egui::Color32::from_rgb(240, 248, 253), 0.52);
        let fill = tinted(base, egui::Color32::from_rgb(116, 228, 242), strength);
        painter.add(egui::Shape::convex_polygon(
            poly.to_vec(),
            fill,
            egui::Stroke::new(1.2, edge_ink),
        ));
        if *facing >= 0.21 {
            painter.text(
                project(face.normal, right, up, center),
                egui::Align2::CENTER_CENTER,
                face.label,
                egui::FontId::proportional(11.0),
                ink,
            );
        }
    }
    // Realces por encima de todas las caras. Sin puntos permanentes ni botones extra.
    for (poly, strength) in face_glows {
        if strength > 0.001 {
            let mut contour = poly.to_vec();
            contour.push(poly[0]);
            for (width, opacity) in [(7.0, 0.16), (4.0, 0.30), (1.7, 0.95)] {
                painter.add(egui::Shape::line(
                    contour.clone(),
                    egui::Stroke::new(width, alpha(cyan, strength, opacity)),
                ));
            }
        }
    }
    for &(a, b) in &edges {
        let midpoint = (a + b) * 0.5;
        let strength = glow(
            ui,
            direction_key(midpoint),
            hovered == Some(Feature::Edge(midpoint)),
        );
        if strength > 0.001 {
            let points = [project(a, right, up, center), project(b, right, up, center)];
            for (width, opacity) in [(10.0, 0.12), (7.0, 0.23), (4.0, 0.92)] {
                painter.line_segment(
                    points,
                    egui::Stroke::new(width, alpha(cyan, strength, opacity)),
                );
            }
            painter.line_segment(
                points,
                egui::Stroke::new(1.3, alpha([240, 255, 255], strength, 1.0)),
            );
        }
    }
    for &corner in &corners {
        let strength = glow(
            ui,
            direction_key(corner),
            hovered == Some(Feature::Corner(corner)),
        );
        if strength > 0.001 {
            let pos = project(corner, right, up, center);
            for (radius, opacity) in [(10.0, 0.14), (7.0, 0.28), (4.5, 1.0)] {
                painter.circle_filled(pos, radius, alpha(cyan, strength, opacity));
            }
            painter.circle_stroke(
                pos,
                4.5,
                egui::Stroke::new(1.2, alpha([240, 255, 255], strength, 1.0)),
            );
        }
    }
    if hovered.is_some() {
        ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
    }
    if clicked {
        hovered.map(|feature| target(feature, &all))
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn transition_uses_shortest_yaw_across_wrap() {
        let target = SnapTarget {
            yaw: 10_f32.to_radians(),
            pitch: 30_f32.to_radians(),
            axial: false,
        };
        let transition = Transition::new(350_f32.to_radians(), 0.0, target);
        let (mid, done) = transition.sample_at(0.1);
        assert!(!done);
        assert!((mid.yaw - 360_f32.to_radians()).abs() < 1e-5);
        assert!((mid.pitch - 15_f32.to_radians()).abs() < 1e-5);
        let (end, done) = transition.sample_at(0.2);
        assert!(done);
        assert_eq!(end.yaw, target.yaw);
        assert_eq!(end.pitch, target.pitch);
    }

    #[test]
    fn transition_eases_and_finishes_at_exact_axial_target() {
        let target = SnapTarget::from_direction(Vec3::Z, true);
        let transition = Transition::new(target.yaw, 0.0, target);
        let (start, done) = transition.sample_at(0.0);
        assert!(!done);
        assert_eq!(start.pitch, 0.0);
        let (early, _) = transition.sample_at(0.05);
        assert!(early.pitch < target.pitch * 0.25);
        assert!(!early.axial);
        let (end, done) = transition.sample_at(2.0);
        assert!(done && end.axial);
        assert_eq!(end.pitch, target.pitch);
        assert_eq!(end.yaw, target.yaw);
    }

    #[test]
    fn top_face_is_exact_and_preserves_xy_orientation() {
        let view = SnapTarget::from_direction(Vec3::Z, true);
        assert!((view.yaw - navigation::TOP_VIEW_YAW).abs() < 1e-6);
        assert!((view.pitch - navigation::TOP_VIEW_PITCH).abs() < 1e-6);
        let (right, up, back) = navigation::camera_axes(view.yaw, view.pitch);
        assert!((right - Vec3::X).length() < 1e-5);
        assert!((up - Vec3::Y).length() < 1e-5);
        assert!((back - Vec3::Z).length() < 1e-5);
    }
    #[test]
    fn all_six_faces_and_eight_corners_produce_finite_cameras() {
        for face in faces() {
            let snap = SnapTarget::from_direction(face.normal, true);
            let vp = navigation::view_projection_mode(
                snap.yaw,
                snap.pitch,
                1.0,
                1.4,
                Vec3::ZERO,
                navigation::Projection::Orthographic,
            );
            assert!(vp.is_finite(), "{}", face.label);
        }
        for x in [-1.0, 1.0] {
            for y in [-1.0, 1.0] {
                for z in [-1.0, 1.0] {
                    let snap = SnapTarget::from_direction(Vec3::new(x, y, z), false);
                    assert!(!snap.axial);
                    assert!(snap.yaw.is_finite() && snap.pitch.is_finite());
                }
            }
        }
    }
    #[test]
    fn all_twelve_edges_are_non_axial_and_bisect_adjacent_faces() {
        let all = faces();
        let projected = (0..6)
            .map(|i| (i, [egui::Pos2::ZERO; 4], 1.0))
            .collect::<Vec<_>>();
        let (corners, edges) = visible_features(&all, &projected);
        assert_eq!(corners.len(), 8);
        assert_eq!(edges.len(), 12);
        let mut keys = std::collections::HashSet::new();
        for face in &all {
            assert!(keys.insert(direction_key(face.normal)));
        }
        for corner in corners {
            assert!(keys.insert(direction_key(corner)));
        }
        for (a, b) in edges {
            let m = (a + b) * 0.5;
            assert!(keys.insert(direction_key(m)));
            let view = target(Feature::Edge(m), &all);
            assert!(!view.axial);
            let (_, _, back) = navigation::camera_axes(view.yaw, view.pitch);
            assert!((back - m.normalize()).length() < 1e-5);
            let axes = [Vec3::X, Vec3::Y, Vec3::Z];
            let adjacent = axes.into_iter().filter(|axis| m.dot(*axis).abs() == 1.0);
            for axis in adjacent {
                let normal = axis * m.dot(axis);
                assert!((back.dot(normal) - std::f32::consts::FRAC_1_SQRT_2).abs() < 1e-5);
            }
        }
        assert_eq!(keys.len(), 26);
    }

    #[test]
    fn axial_hit_priority_and_hidden_vertices() {
        let all = faces();
        let (right, up, back) =
            navigation::camera_axes(navigation::TOP_VIEW_YAW, navigation::TOP_VIEW_PITCH);
        let center = egui::pos2(57.0, 57.0);
        let visible = vec![(
            0,
            all[0].vertices.map(|v| project(v, right, up, center)),
            1.0,
        )];
        let (corners, edges) = visible_features(&all, &visible);
        assert_eq!(corners.len(), 4);
        assert!(corners.iter().all(|v| v.z == 1.0));
        let hit = |p| hit_test(p, right, up, back, center, &visible, &corners, &edges);
        let corner = Vec3::new(1.0, 1.0, 1.0);
        let midpoint = Vec3::new(1.0, 0.0, 1.0);
        assert_eq!(
            hit(project(corner, right, up, center)),
            Some(Feature::Corner(corner))
        );
        assert_eq!(
            hit(project(midpoint, right, up, center)),
            Some(Feature::Edge(midpoint))
        );
        assert_eq!(hit(center), Some(Feature::Face(0)));
        assert_eq!(hit(egui::pos2(0.0, 0.0)), None);
    }

    #[test]
    fn polygon_hit_test_respects_visible_face() {
        let poly = [
            egui::pos2(0., 0.),
            egui::pos2(10., 0.),
            egui::pos2(10., 10.),
            egui::pos2(0., 10.),
        ];
        assert!(inside_convex(&poly, egui::pos2(5., 5.)));
        assert!(!inside_convex(&poly, egui::pos2(12., 5.)));
    }
}
