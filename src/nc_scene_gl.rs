//! P2-D3: una escena GL opaca para material 2.5D, fresa y trayectoria NC.
//! La geometria y el render son transitorios: no alteran CAM, NC ni heightfield.
//! Las superficies comparten el mismo depth buffer; sin ordenacion de triangulos 2D.

use crate::sparse_scene_gpu::{DeviationOverlay, GpuSurface, Surface};
use crate::{project::Project, tools::model::Tool};
use cam_libre_visor::material_sim::MaterialHeightfield;
use eframe::glow;
use glow::HasContext as _;
use std::sync::Arc;

// 256x256: la resolucion por defecto de material se representa sin decimacion.
// Limitar a 256 evita multiplicar memoria/CPU al seleccionar 512 o 1024.
const MAX_RENDER_NODES: usize = 256;
const CIRCLE_STEPS: usize = 32;
const STRIDE: usize = 6; // posicion normalizada XYZ + color RGB
const TRAIL_STRIDE: usize = 7; // XYZ + RGBA; no cambia el formato de material
const TRAIL_WIDTH_PX: f32 = 5.0; // ancho total en pixeles fisicos

/// No contiene punteros GPU: se prepara fuera del callback OpenGL.
#[derive(Default)]
pub struct Scene {
    solid: Vec<f32>,
    tool: Vec<f32>,
    lines: Vec<f32>,
    trail: Vec<f32>,
    sparse_surface: Option<Arc<Surface>>,
    deviation: Option<Arc<DeviationOverlay>>,
    relief_mode: crate::options::ReliefMode,
}

fn shade(a: [f64; 3], b: [f64; 3], c: [f64; 3], base: [f32; 3]) -> [f32; 3] {
    let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    let n = [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ];
    let length = n.iter().map(|x| x * x).sum::<f64>().sqrt();
    let light = if length > 1.0e-18 {
        ((n[0] * 0.25 + n[1] * (-0.4) + n[2] * 0.88).abs() / length) as f32
    } else {
        0.0
    };
    let factor = 0.45 + 0.55 * light;
    base.map(|x| x * factor)
}

/// Luz difusa a partir de la pendiente real de la superficie del material.
/// Es una mejora de presentacion: no modifica ni interpola el heightfield.
fn surface_brightness(dz_dx: f64, dz_dy: f64) -> f32 {
    let length = (dz_dx * dz_dx + dz_dy * dz_dy + 1.0).sqrt();
    if !length.is_finite() || length <= 0.0 {
        return 0.48;
    }
    let diffuse = ((dz_dx * 0.25 + dz_dy * 0.4 + 0.88) / length).clamp(0.0, 1.0);
    (0.48 + 0.52 * diffuse) as f32
}

fn surface_vertex_brightness(field: &MaterialHeightfield, ix: usize, iy: usize) -> f32 {
    let [nx, ny] = field.cells;
    let (left, right) = (ix.saturating_sub(1), (ix + 1).min(nx - 1));
    let (down, up) = (iy.saturating_sub(1), (iy + 1).min(ny - 1));
    let dx = field.stock.size_mm[0] * (right - left) as f64 / (nx - 1) as f64;
    let dy = field.stock.size_mm[1] * (up - down) as f64 / (ny - 1) as f64;
    let dz_dx = (field.height_at(right, iy) - field.height_at(left, iy)) / dx;
    let dz_dy = (field.height_at(ix, up) - field.height_at(ix, down)) / dy;
    surface_brightness(dz_dx, dz_dy)
}

impl Scene {
    /// Bruto intacto: representacion provisional hasta que haya una superficie NC.
    /// Ocho esquinas, seis caras; no interpola ni decima el heightfield calculado.
    pub fn from_stock(project: &Project) -> Option<Self> {
        project.model.as_ref()?;
        let stock = project.stock.as_ref()?;
        let [x0, y0, z0] = stock.min;
        let [sx, sy, sz] = stock.size;
        let (x1, y1, z1) = (x0 + sx, y0 + sy, z0 + sz);
        if ![x0, y0, z0, x1, y1, z1].iter().all(|v| v.is_finite()) {
            return None;
        }
        let a = [x0, y0, z0];
        let b = [x1, y0, z0];
        let c = [x1, y1, z0];
        let d = [x0, y1, z0];
        let e = [x0, y0, z1];
        let f = [x1, y0, z1];
        let g = [x1, y1, z1];
        let h = [x0, y1, z1];
        let color = [0.72, 0.51, 0.30];
        let mut scene = Self::default();
        scene.quad(project, e, f, g, h, color, false);
        scene.quad(project, b, a, e, f, color, false);
        scene.quad(project, c, b, f, g, color, false);
        scene.quad(project, d, c, g, h, color, false);
        scene.quad(project, a, d, h, e, color, false);
        scene.quad(project, d, a, b, c, color, false);
        Some(scene)
    }
    pub fn from_sparse_surface(surface: Arc<Surface>) -> Self {
        Self {
            solid: surface.skirts.clone(),
            sparse_surface: Some(surface),
            ..Default::default()
        }
    }

    pub(crate) fn with_relief_mode(mut self, mode: crate::options::ReliefMode) -> Self {
        self.relief_mode = mode;
        self
    }

    pub(crate) fn with_deviation(mut self, overlay: Option<Arc<DeviationOverlay>>) -> Self {
        self.deviation = overlay;
        self
    }

    fn triangle(&mut self, project: &Project, xyz: [[f64; 3]; 3], color: [f32; 3], tool: bool) {
        let Some(model) = &project.model else {
            return;
        };
        let mut points = [[0.0f32; 3]; 3];
        for (index, point) in xyz.iter().enumerate() {
            let Some(normalized) = model.visual_point(*point) else {
                return;
            };
            points[index] = normalized.to_array();
        }
        let rgb = shade(xyz[0], xyz[1], xyz[2], color);
        let target = if tool {
            &mut self.tool
        } else {
            &mut self.solid
        };
        for point in points {
            target.extend_from_slice(&point);
            target.extend_from_slice(&rgb);
        }
    }

    /// Cada vertice de la superficie recibe su propia iluminacion.
    /// El color de la fresa y el de los faldones mantienen su render anterior.
    fn surface_triangle(
        &mut self,
        project: &Project,
        points: [[f64; 3]; 3],
        colors: [[f32; 3]; 3],
    ) {
        let Some(model) = &project.model else {
            return;
        };
        let mut normalized = [[0.0_f32; 3]; 3];
        for (index, point) in points.into_iter().enumerate() {
            let Some(position) = model.visual_point(point) else {
                return;
            };
            normalized[index] = position.to_array();
        }
        for (point, color) in normalized.into_iter().zip(colors) {
            self.solid.extend_from_slice(&point);
            self.solid.extend_from_slice(&color);
        }
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "Primitiva grafica interna: cuatro vertices y atributos explicitos"
    )]
    fn quad(
        &mut self,
        project: &Project,
        a: [f64; 3],
        b: [f64; 3],
        c: [f64; 3],
        d: [f64; 3],
        color: [f32; 3],
        tool: bool,
    ) {
        self.triangle(project, [a, b, c], color, tool);
        self.triangle(project, [a, c, d], color, tool);
    }

    pub fn from_material(project: &Project, field: &MaterialHeightfield) -> Option<Self> {
        project.model.as_ref()?;
        let [nx, ny] = field.cells;
        if nx < 2 || ny < 2 {
            return None;
        }
        let rx = nx.min(MAX_RENDER_NODES);
        let ry = ny.min(MAX_RENDER_NODES);
        let xidx = |i: usize| -> usize { i * (nx - 1) / (rx - 1) };
        let yidx = |j: usize| -> usize { j * (ny - 1) / (ry - 1) };
        let xy = |ix: usize, iy: usize| -> [f64; 2] {
            [
                field.stock.min_mm[0] + field.stock.size_mm[0] * ix as f64 / (nx - 1) as f64,
                field.stock.min_mm[1] + field.stock.size_mm[1] * iy as f64 / (ny - 1) as f64,
            ]
        };
        let point = |ix: usize, iy: usize| -> [f64; 3] {
            let p = xy(ix, iy);
            [p[0], p[1], field.height_at(ix, iy)]
        };
        let mut scene = Self::default();
        // No usar indices fuera de la malla fisica: la GPU recorta los triangulos.
        for j in 0..ry - 1 {
            for i in 0..rx - 1 {
                let (ix0, ix1, iy0, iy1) = (xidx(i), xidx(i + 1), yidx(j), yidx(j + 1));
                let a = point(ix0, iy0);
                let b = point(ix1, iy0);
                let c = point(ix1, iy1);
                let d = point(ix0, iy1);
                // Una celda tiene un material, no una mezcla de material
                // original y mecanizado. Solo se interpola la iluminacion.
                let cut = field.is_cut(ix0, iy0)
                    || field.is_cut(ix1, iy0)
                    || field.is_cut(ix1, iy1)
                    || field.is_cut(ix0, iy1);
                let base: [f32; 3] = if cut {
                    [0.20, 0.65, 0.83]
                } else {
                    [0.72, 0.51, 0.30]
                };
                let color_a = base.map(|v| v * surface_vertex_brightness(field, ix0, iy0));
                let color_b = base.map(|v| v * surface_vertex_brightness(field, ix1, iy0));
                let color_c = base.map(|v| v * surface_vertex_brightness(field, ix1, iy1));
                let color_d = base.map(|v| v * surface_vertex_brightness(field, ix0, iy1));
                scene.surface_triangle(project, [a, b, c], [color_a, color_b, color_c]);
                scene.surface_triangle(project, [a, c, d], [color_a, color_c, color_d]);
            }
        }
        // Faldones en el limite real del bruto. No formar falsos triangulos
        // proyectados a egui ni usar Pos2::ZERO como vertice de respaldo.
        let bottom = field.stock.min_mm[2];
        for j in 0..ry - 1 {
            let (iy0, iy1) = (yidx(j), yidx(j + 1));
            for ix in [0, nx - 1] {
                let a = point(ix, iy0);
                let b = point(ix, iy1);
                scene.quad(
                    project,
                    a,
                    b,
                    [b[0], b[1], bottom],
                    [a[0], a[1], bottom],
                    [0.32, 0.39, 0.43],
                    false,
                );
            }
        }
        for i in 0..rx - 1 {
            let (ix0, ix1) = (xidx(i), xidx(i + 1));
            for iy in [0, ny - 1] {
                let a = point(ix0, iy);
                let b = point(ix1, iy);
                scene.quad(
                    project,
                    a,
                    b,
                    [b[0], b[1], bottom],
                    [a[0], a[1], bottom],
                    [0.32, 0.39, 0.43],
                    false,
                );
            }
        }
        Some(scene)
    }

    fn ring_point(center: [f64; 3], radius: f64, height: f64, step: usize) -> [f64; 3] {
        let angle = std::f64::consts::TAU * step as f64 / CIRCLE_STEPS as f64;
        [
            center[0] + radius * angle.cos(),
            center[1] + radius * angle.sin(),
            center[2] + height,
        ]
    }

    fn band(
        &mut self,
        project: &Project,
        center: [f64; 3],
        lower: (f64, f64),
        upper: (f64, f64),
        color: [f32; 3],
    ) {
        for step in 0..CIRCLE_STEPS {
            let a = Self::ring_point(center, lower.0, lower.1, step);
            let b = Self::ring_point(center, lower.0, lower.1, step + 1);
            let c = Self::ring_point(center, upper.0, upper.1, step + 1);
            let d = Self::ring_point(center, upper.0, upper.1, step);
            self.quad(project, a, b, c, d, color, true);
        }
    }

    pub fn append_tool(&mut self, project: &Project, tool: &Tool, tip_work_mm: [f64; 3]) {
        if tool.validate().is_err() {
            return;
        }
        let (Some(model), Some(stock)) = (&project.model, &project.stock) else {
            return;
        };
        let Ok(center) = project
            .origin
            .work_to_model(stock, &model.bounds, tip_work_mm)
        else {
            return;
        };
        let Ok(profile) = tool.geometry.profile(tool.cutting_length_mm) else {
            return;
        };
        let Some(first) = profile.first() else {
            return;
        };
        let Some(last) = profile.last() else {
            return;
        };
        let sr = tool.shank_diameter_mm / 2.0;
        let cut = tool.cutting_length_mm;
        let total = tool.total_length_mm;
        let gold = [0.96, 0.72, 0.13];
        let steel = [0.67, 0.71, 0.76];
        // Use the same axial profile as the tool library for all six shapes.
        if first.radius_mm > 0.0 {
            let bottom = [center[0], center[1], center[2] + first.z_mm];
            for i in 0..CIRCLE_STEPS {
                self.triangle(
                    project,
                    [
                        bottom,
                        Self::ring_point(center, first.radius_mm, first.z_mm, i + 1),
                        Self::ring_point(center, first.radius_mm, first.z_mm, i),
                    ],
                    gold,
                    true,
                );
            }
        }
        for pair in profile.windows(2) {
            self.band(
                project,
                center,
                (pair[0].radius_mm, pair[0].z_mm),
                (pair[1].radius_mm, pair[1].z_mm),
                gold,
            );
        }
        let (top_radius, top_color) = if total > cut {
            // Close the shoulder between cutting diameter and shank.
            if last.radius_mm != sr {
                self.band(project, center, (last.radius_mm, cut), (sr, cut), steel);
            }
            self.band(project, center, (sr, cut), (sr, total), steel);
            (sr, steel)
        } else {
            (last.radius_mm, gold)
        };
        let top = [center[0], center[1], center[2] + total];
        for i in 0..CIRCLE_STEPS {
            self.triangle(
                project,
                [
                    top,
                    Self::ring_point(center, top_radius, total, i),
                    Self::ring_point(center, top_radius, total, i + 1),
                ],
                top_color,
                true,
            );
        }
    }

    pub fn add_trail_line(&mut self, project: &Project, from: [f64; 3], to: [f64; 3], color: [f32; 3], alpha: [f32; 2]) {
        let Some(model) = &project.model else { return; };
        let (Some(a), Some(b)) = (model.visual_point(from), model.visual_point(to)) else { return; };
        for (v, opacity) in [a, b].into_iter().zip(alpha) {
            self.trail.extend_from_slice(&v.to_array());
            self.trail.extend_from_slice(&color);
            self.trail.push(opacity);
        }
    }

    pub fn add_line(&mut self, project: &Project, from: [f64; 3], to: [f64; 3], color: [f32; 3]) {
        let Some(model) = &project.model else {
            return;
        };
        let (Some(a), Some(b)) = (model.visual_point(from), model.visual_point(to)) else {
            return;
        };
        for v in [a, b] {
            self.lines.extend_from_slice(&v.to_array());
            self.lines.extend_from_slice(&color);
        }
    }
}

pub struct Renderer {
    program: glow::Program,
    vao: glow::VertexArray,
    vbo: glow::Buffer,
    u_mvp: glow::UniformLocation,
    u_trail_half_ndc: glow::UniformLocation,
    sparse_gpu: Option<Result<GpuSurface, String>>,
}

impl Renderer {
    pub fn new(gl: &glow::Context) -> Result<Self, String> {
        unsafe {
            let program = gl.create_program()?;
            let vs = gl
                .create_shader(glow::VERTEX_SHADER)
                .inspect_err(|_| gl.delete_program(program))?;
            let fs = gl.create_shader(glow::FRAGMENT_SHADER).inspect_err(|_| {
                gl.delete_shader(vs);
                gl.delete_program(program);
            })?;
            gl.shader_source(
                vs,
                r#"#version 330 core
layout(location=0) in vec3 position;
layout(location=1) in vec4 color;
layout(location=2) in vec3 trail_end;
layout(location=3) in vec4 trail_end_color;
uniform mat4 u_mvp;
// Cero para la escena opaca; ancho total / viewport para la estela instanciada.
uniform vec2 u_trail_half_ndc;
out vec4 v_color;

// Recorte homogeneo antes de dividir por W (incluye cruces del plano cercano).
bool clip_segment(inout vec4 a, inout vec4 b, inout float aa, inout float ab,
                  float da, float db) {
    if (da < 0.0 && db < 0.0) return false;
    if (da < 0.0) {
        float t = da / (da - db);
        a = mix(a, b, t);
        aa = mix(aa, ab, t);
    } else if (db < 0.0) {
        float t = da / (da - db);
        b = mix(a, b, t);
        ab = mix(aa, ab, t);
    }
    return true;
}

void main() {
    if (u_trail_half_ndc.x <= 0.0) {
        gl_Position = u_mvp * vec4(position, 1.0);
        v_color = color;
        return;
    }
    vec4 a = u_mvp * vec4(position, 1.0);
    vec4 b = u_mvp * vec4(trail_end, 1.0);
    // Elevar solo la estela en +Z fisico: medio ancho de linea convertido
    // a unidades normalizadas a la profundidad de cada extremo. En perspectiva
    // escala con W; en ortografica W=1. La trayectoria NC no se modifica.
    float projection_x = length(vec3(u_mvp[0].x, u_mvp[1].x, u_mvp[2].x));
    if (projection_x > 1e-8) {
        float lift_per_w = u_trail_half_ndc.x / projection_x;
        vec4 lift_z = u_mvp[2] * lift_per_w;
        a += lift_z * max(a.w, 0.0);
        b += lift_z * max(b.w, 0.0);
    }
    float aa = color.a;
    float ab = trail_end_color.a;
    gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
    v_color = vec4(0.0);
    if (!clip_segment(a, b, aa, ab, a.z + a.w, b.z + b.w)) return;
    if (!clip_segment(a, b, aa, ab, a.w - a.z, b.w - b.z)) return;
    if (a.w <= 1e-6 || b.w <= 1e-6) return;

    // Expandir cada segmento a un quad en espacio de pantalla, sin glLineWidth.
    vec2 delta = (b.xy / b.w - a.xy / a.w) / u_trail_half_ndc;
    float len = length(delta);
    vec2 tangent = len > 1e-5 ? delta / len : vec2(1.0, 0.0);
    vec2 normal = vec2(-tangent.y, tangent.x);
    bool at_end = gl_VertexID >= 2;
    float side = (gl_VertexID % 2 == 0) ? -1.0 : 1.0;
    vec4 p = at_end ? b : a;
    // Extremos cuadrados: evitan huecos visibles entre movimientos consecutivos.
    vec2 offset = normal * side + tangent * (at_end ? 1.0 : -1.0);
    p.xy += offset * u_trail_half_ndc * p.w;
    gl_Position = p;
    // El color de cada tramo procede de la retirada de material confirmada.
    // Ambos extremos tienen el mismo RGB; solo se interpola la opacidad.
    v_color = vec4(color.rgb, at_end ? ab : aa);
}
"#,
            );
            gl.shader_source(
                fs,
                r#"#version 330 core
in vec4 v_color;
out vec4 fragColor;
void main(){ fragColor=v_color; }
"#,
            );
            gl.compile_shader(vs);
            gl.compile_shader(fs);
            let mut error = String::new();
            if !gl.get_shader_compile_status(vs) {
                error = gl.get_shader_info_log(vs);
            }
            if !gl.get_shader_compile_status(fs) {
                error = gl.get_shader_info_log(fs);
            }
            if error.is_empty() {
                gl.attach_shader(program, vs);
                gl.attach_shader(program, fs);
                gl.link_program(program);
                if !gl.get_program_link_status(program) {
                    error = gl.get_program_info_log(program);
                }
            }
            gl.delete_shader(vs);
            gl.delete_shader(fs);
            if !error.is_empty() {
                gl.delete_program(program);
                return Err(format!("Simulacion GL: {error}"));
            }
            let Some(u_mvp) = gl.get_uniform_location(program, "u_mvp") else {
                gl.delete_program(program);
                return Err("Simulacion GL: uniform u_mvp ausente".into());
            };
            let Some(u_trail_half_ndc) = gl.get_uniform_location(program, "u_trail_half_ndc") else {
                gl.delete_program(program);
                return Err("Simulacion GL: uniform u_trail_half_ndc ausente".into());
            };
            let vao = gl
                .create_vertex_array()
                .inspect_err(|_| gl.delete_program(program))?;
            let vbo = gl.create_buffer().inspect_err(|_| {
                gl.delete_vertex_array(vao);
                gl.delete_program(program);
            })?;
            gl.bind_vertex_array(Some(vao));
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo));
            gl.enable_vertex_attrib_array(0);
            gl.vertex_attrib_pointer_f32(0, 3, glow::FLOAT, false, 24, 0);
            gl.enable_vertex_attrib_array(1);
            gl.vertex_attrib_pointer_f32(1, 3, glow::FLOAT, false, 24, 12);
            gl.bind_vertex_array(None);
            gl.bind_buffer(glow::ARRAY_BUFFER, None);
            Ok(Self {
                program,
                vao,
                vbo,
                u_mvp,
                u_trail_half_ndc,
                sparse_gpu: None,
            })
        }
    }

    unsafe fn draw(&self, gl: &glow::Context, vertices: &[f32], mode: u32) {
        if vertices.is_empty() {
            return;
        }
        unsafe {
            gl.buffer_data_u8_slice(
                glow::ARRAY_BUFFER,
                bytemuck::cast_slice(vertices),
                glow::DYNAMIC_DRAW,
            );
            gl.draw_arrays(mode, 0, (vertices.len() / STRIDE) as i32);
        }
    }

    /// En el callback egui_glow, con FBO y viewport ya establecidos por eframe.
    /// Se limpia solo el viewport con scissor para evitar mezcla con STL previo.
    pub fn paint(
        &mut self,
        gl: &glow::Context,
        scene: &Scene,
        camera: crate::stock_render::Camera,
    ) {
        let mvp = crate::navigation::view_projection_mode(
            camera.yaw,
            camera.pitch,
            camera.zoom,
            camera.aspect,
            camera.pan,
            camera.projection,
        );
        unsafe {
            gl.enable(glow::DEPTH_TEST);
            gl.depth_func(glow::LEQUAL);
            gl.depth_mask(true);
            gl.disable(glow::BLEND);
            gl.disable(glow::CULL_FACE);
            gl.use_program(Some(self.program));
            gl.uniform_2_f32(Some(&self.u_trail_half_ndc), 0.0, 0.0);
            gl.uniform_matrix_4_f32_slice(Some(&self.u_mvp), false, &mvp.to_cols_array());
            gl.bind_vertex_array(Some(self.vao));
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(self.vbo));
            self.draw(gl, &scene.solid, glow::TRIANGLES);
            if let Some(surface) = &scene.sparse_surface {
                if self.sparse_gpu.is_none() {
                    let created = GpuSurface::new(gl);
                    if let Err(error) = &created {
                        eprintln!("LaguCAM material GPU: {error}");
                    }
                    self.sparse_gpu = Some(created);
                }
                if let Some(Ok(gpu)) = self.sparse_gpu.as_mut() {
                    if !gpu.paint(gl, surface, &mvp, scene.deviation.as_deref(), scene.relief_mode) {
                        if let Some(overlay) = &scene.deviation {
                            overlay.mark_failed();
                        }
                    }
                } else if let Some(overlay) = &scene.deviation {
                    overlay.mark_failed();
                }
                gl.use_program(Some(self.program));
                gl.uniform_matrix_4_f32_slice(Some(&self.u_mvp), false, &mvp.to_cols_array());
                gl.bind_vertex_array(Some(self.vao));
                gl.bind_buffer(glow::ARRAY_BUFFER, Some(self.vbo));
            }
            gl.depth_mask(false);
            self.draw(gl, &scene.lines, glow::LINES);
            gl.depth_mask(true);
            self.draw(gl, &scene.tool, glow::TRIANGLES);
            if !scene.trail.is_empty() {
                let mut viewport = [0_i32; 4];
                gl.get_parameter_i32_slice(glow::VIEWPORT, &mut viewport);
                if viewport[2] > 0 && viewport[3] > 0 {
                    // Mismo buffer y datos que antes: un par XYZ/RGBA por instancia.
                    // La GPU genera cuatro vertices por tramo, con profundidad real.
                    gl.depth_mask(false);
                    gl.enable(glow::BLEND);
                    gl.blend_func_separate(
                        glow::SRC_ALPHA, glow::ONE_MINUS_SRC_ALPHA,
                        glow::ONE, glow::ONE_MINUS_SRC_ALPHA,
                    );
                    gl.uniform_2_f32(
                        Some(&self.u_trail_half_ndc),
                        TRAIL_WIDTH_PX / viewport[2] as f32,
                        TRAIL_WIDTH_PX / viewport[3] as f32,
                    );
                    gl.vertex_attrib_pointer_f32(0, 3, glow::FLOAT, false, 56, 0);
                    gl.vertex_attrib_pointer_f32(1, 4, glow::FLOAT, false, 56, 12);
                    gl.vertex_attrib_pointer_f32(2, 3, glow::FLOAT, false, 56, 28);
                    gl.vertex_attrib_pointer_f32(3, 4, glow::FLOAT, false, 56, 40);
                    gl.enable_vertex_attrib_array(2);
                    gl.enable_vertex_attrib_array(3);
                    for location in 0..4 {
                        gl.vertex_attrib_divisor(location, 1);
                    }
                    gl.buffer_data_u8_slice(
                        glow::ARRAY_BUFFER, bytemuck::cast_slice(&scene.trail), glow::DYNAMIC_DRAW,
                    );
                    gl.draw_arrays_instanced(
                        glow::TRIANGLE_STRIP, 0, 4,
                        (scene.trail.len() / (2 * TRAIL_STRIDE)) as i32,
                    );
                    // Restablecer el VAO y el modo de escena opaca.
                    for location in 0..4 {
                        gl.vertex_attrib_divisor(location, 0);
                    }
                    gl.disable_vertex_attrib_array(2);
                    gl.disable_vertex_attrib_array(3);
                    gl.vertex_attrib_pointer_f32(0, 3, glow::FLOAT, false, 24, 0);
                    gl.vertex_attrib_pointer_f32(1, 3, glow::FLOAT, false, 24, 12);
                    gl.uniform_2_f32(Some(&self.u_trail_half_ndc), 0.0, 0.0);
                    gl.depth_mask(true);
                }
            }
            gl.bind_vertex_array(None);
            gl.bind_buffer(glow::ARRAY_BUFFER, None);
            gl.use_program(None);
            gl.disable(glow::DEPTH_TEST);
            gl.enable(glow::BLEND);
            gl.blend_func_separate(
                glow::ONE,
                glow::ONE_MINUS_SRC_ALPHA,
                glow::ONE,
                glow::ONE_MINUS_SRC_ALPHA,
            );
        }
    }

    pub fn destroy(self, gl: &glow::Context) {
        if let Some(Ok(gpu)) = self.sparse_gpu {
            gpu.destroy(gl);
        }
        unsafe {
            gl.delete_buffer(self.vbo);
            gl.delete_vertex_array(self.vao);
            gl.delete_program(self.program);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn nodes_and_triangle_budget_are_bounded() {
        assert_eq!(MAX_RENDER_NODES, 256);
        // Hasta seis vertices y seis f32 por celda, sin limite de 192.
        const { assert!(MAX_RENDER_NODES * MAX_RENDER_NODES * 6 * STRIDE < 2_400_000) };
    }
    #[test]
    fn surface_brightness_is_finite_and_changes_with_slope() {
        let flat = surface_brightness(0.0, 0.0);
        let slope = surface_brightness(1.0, 0.0);
        assert!((0.0..=1.0).contains(&flat));
        assert!((0.0..=1.0).contains(&slope));
        assert_ne!(flat, slope);
        assert!((0.0..=1.0).contains(&surface_brightness(1.0e300, 1.0e300)));
    }

    #[test]
    fn flat_normal_has_finite_shading() {
        let c = shade([0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [1., 0.5, 0.]);
        assert!(c.iter().all(|v| v.is_finite() && *v >= 0.0 && *v <= 1.0));
    }
}
