//! Rejilla XY procedural en Z=0 del sistema fisico del modelo. Solo visual.
use crate::project::model::ModelReference;
use eframe::glow;
use glam::{Mat4, Vec3};
use glow::HasContext as _;

const VERTEX: &str = r#"#version 330 core
uniform mat4 u_inverse;
out vec4 near_h;
out vec4 far_h;
void main() {
    vec2 p = vec2(gl_VertexID == 1 ? 3.0 : -1.0, gl_VertexID == 2 ? 3.0 : -1.0);
    near_h = u_inverse * vec4(p, -1.0, 1.0);
    far_h = u_inverse * vec4(p, 1.0, 1.0);
    gl_Position = vec4(p, 0.0, 1.0);
}
"#;
const FRAGMENT: &str = r#"#version 330 core
in vec4 near_h;
in vec4 far_h;
uniform mat4 u_mvp;
uniform float u_z;
uniform vec2 u_origin;
uniform vec3 u_target;
uniform float u_extent;
uniform vec2 u_steps;
uniform vec4 u_phase0;
uniform vec4 u_phase1;
uniform float u_mix;
out vec4 out_color;

float stripes(vec2 xy, vec2 phase, float step, float width, vec2 deriv) {
    vec2 v = xy / step + phase;
    vec2 d = max(deriv / step, vec2(1e-7));
    vec2 dist = abs(fract(v + 0.5) - 0.5) / d;
    vec2 a = (1.0 - smoothstep(vec2(width * 0.45), vec2(width * 0.45 + 0.8), dist));
    // Evita aliasing y concentracion de lineas cerca del horizonte.
    a *= 1.0 - smoothstep(vec2(0.10), vec2(0.35), d);
    return max(a.x, a.y);
}
float level(vec2 xy, float step, vec4 phase, vec2 deriv) {
    float minor = stripes(xy, phase.xy, step, 0.65, deriv) * 0.22;
    float major = stripes(xy, phase.zw, step * 5.0, 1.0, deriv) * 0.42;
    return max(minor, major);
}
void main() {
    vec3 n = near_h.xyz / near_h.w;
    vec3 f = far_h.xyz / far_h.w;
    vec3 ray = f - n;
    float denom = ray.z;
    float safe_z = (denom < 0.0 ? -1.0 : 1.0) * max(abs(denom), 1e-8);
    float t = (u_z - n.z) / safe_z;
    vec3 p = n + ray * clamp(t, -1.0, 2.0);
    p.z = u_z;
    vec2 deriv = max(fwidth(p.xy), vec2(1e-9));
    if (abs(denom) < 1e-8 || t < 0.0 || t > 1.0) discard;
    vec4 clip = u_mvp * vec4(p, 1.0);
    if (clip.w <= 0.0) discard;
    float z = clip.z / clip.w;
    if (z < -1.0 || z > 1.0) discard;
    float fade = 1.0 - smoothstep(u_extent * 0.8, u_extent * 2.5, length(p - u_target));
    float grazing = smoothstep(0.015, 0.075, abs(denom) / max(length(ray), 1e-8));
    float a = mix(level(p.xy, u_steps.x, u_phase0, deriv),
                  level(p.xy, u_steps.y, u_phase1, deriv), u_mix);
    vec3 color = vec3(0.16, 0.26, 0.34);
    vec2 axes = 1.0 - smoothstep(vec2(0.4), vec2(1.5), abs(p.xy-u_origin) / deriv);
    // X rojo (y=0), Y verde (x=0).
    color = mix(color, vec3(0.76, 0.13, 0.13), axes.y);
    color = mix(color, vec3(0.06, 0.52, 0.23), axes.x);
    a = max(a, max(axes.x, axes.y) * 0.72) * fade * grazing;
    if (a < 0.003) discard;
    gl_FragDepth = z * 0.5 + 0.5;
    out_color = vec4(color, a);
}
"#;

/// Niveles adyacentes de la serie 1-2-5, con mezcla continua en escala logaritmica.
fn steps(desired: f64) -> Option<(f64, f64, f32)> {
    if !desired.is_finite() || desired <= 0.0 {
        return None;
    }
    let decade = 10.0_f64.powf(desired.log10().floor());
    let m = desired / decade;
    let (a, b): (f64, f64) = if m < 2.0 {
        (1.0, 2.0)
    } else if m < 5.0 {
        (2.0, 5.0)
    } else {
        (5.0, 10.0)
    };
    let mix = ((m / a).ln() / (b / a).ln()).clamp(0.0, 1.0) as f32;
    let lo = a * decade;
    let hi = b * decade;
    (lo > 0.0 && hi.is_finite() && mix.is_finite()).then_some((lo, hi, mix))
}

/// Fase calculada en f64, evitando sumar coordenadas fisicas grandes en GLSL.
fn phase(center: [f64; 3], step: f64) -> [f32; 4] {
    [
        (center[0].rem_euclid(step) / step) as f32,
        (center[1].rem_euclid(step) / step) as f32,
        (center[0].rem_euclid(step * 5.0) / (step * 5.0)) as f32,
        (center[1].rem_euclid(step * 5.0) / (step * 5.0)) as f32,
    ]
}

#[derive(Clone, Copy)]
pub(crate) struct GridFrame {
    z: f32,
    origin: [f32; 2],
    center: [f64; 3],
    scale: f64,
    units_mm: f64,
}
impl GridFrame {
    pub(crate) fn new(model: &ModelReference, units: crate::work_units::WorkUnits) -> Option<Self> {
        let span = model
            .bounds
            .dimensions()
            .into_iter()
            .fold(0.0_f64, f64::max);
        let origin = model.visual_point([0.0; 3])?;
        let scale = 2.0 / span;
        (scale.is_finite() && scale > 0.0).then_some(Self {
            z: origin.z,
            origin: [origin.x, origin.y],
            center: model.bounds.center(),
            scale,
            units_mm: units.mm_per_unit(),
        })
    }
}

pub(crate) struct GridRenderer {
    program: glow::Program,
    vao: glow::VertexArray,
    inverse: glow::UniformLocation,
    mvp: glow::UniformLocation,
    z: glow::UniformLocation,
    origin: glow::UniformLocation,
    target: glow::UniformLocation,
    extent: glow::UniformLocation,
    steps: glow::UniformLocation,
    phase0: glow::UniformLocation,
    phase1: glow::UniformLocation,
    blend: glow::UniformLocation,
}
impl GridRenderer {
    pub(crate) fn new(gl: &glow::Context) -> Result<Self, String> {
        unsafe {
            let program = gl.create_program()?;
            let vs = compile(gl, glow::VERTEX_SHADER, VERTEX)
                .inspect_err(|_| gl.delete_program(program))?;
            let fs = compile(gl, glow::FRAGMENT_SHADER, FRAGMENT).inspect_err(|_| {
                gl.delete_shader(vs);
                gl.delete_program(program);
            })?;
            gl.attach_shader(program, vs);
            gl.attach_shader(program, fs);
            gl.link_program(program);
            gl.detach_shader(program, vs);
            gl.detach_shader(program, fs);
            gl.delete_shader(vs);
            gl.delete_shader(fs);
            if !gl.get_program_link_status(program) {
                let error = gl.get_program_info_log(program);
                gl.delete_program(program);
                return Err(format!("Rejilla XY: {error}"));
            }
            let vao = gl
                .create_vertex_array()
                .inspect_err(|_| gl.delete_program(program))?;
            let uniform = |name| {
                gl.get_uniform_location(program, name)
                    .ok_or_else(|| format!("Rejilla XY: uniform {name}"))
            };
            let result = (|| {
                Ok(Self {
                    program,
                    vao,
                    inverse: uniform("u_inverse")?,
                    mvp: uniform("u_mvp")?,
                    z: uniform("u_z")?,
                    origin: uniform("u_origin")?,
                    target: uniform("u_target")?,
                    extent: uniform("u_extent")?,
                    steps: uniform("u_steps")?,
                    phase0: uniform("u_phase0")?,
                    phase1: uniform("u_phase1")?,
                    blend: uniform("u_mix")?,
                })
            })();
            if result.is_err() {
                gl.delete_vertex_array(vao);
                gl.delete_program(program);
            }
            result
        }
    }

    pub(crate) fn paint(
        &self,
        gl: &glow::Context,
        frame: GridFrame,
        mvp: Mat4,
        target: Vec3,
        height: f32,
    ) {
        // Escala en el plano perpendicular a la camara por el objetivo (persp/orto).
        let w = (mvp * target.extend(1.0)).w;
        let row = mvp.row(1).truncate().length();
        if !w.is_finite() || w <= 0.0 || row <= 0.0 || height <= 0.0 {
            return;
        }
        let extent = 2.0 * w / row;
        if !extent.is_finite() || extent <= 0.0 {
            return;
        }
        let desired = f64::from(extent / height * 22.0) / frame.scale / frame.units_mm;
        let Some((lo, hi, blend)) = steps(desired) else {
            return;
        };
        let lo = lo * frame.units_mm;
        let hi = hi * frame.units_mm;
        let s0 = (lo * frame.scale) as f32;
        let s1 = (hi * frame.scale) as f32;
        let p0 = phase(frame.center, lo);
        let p1 = phase(frame.center, hi);
        let inv = mvp.inverse();
        if !inv.is_finite()
            || !s0.is_finite()
            || !s1.is_finite()
            || s0 <= 0.0
            || s1 <= 0.0
            || !p0.iter().chain(p1.iter()).all(|v| v.is_finite())
        {
            return;
        }
        unsafe {
            gl.enable(glow::DEPTH_TEST);
            gl.depth_func(glow::LESS);
            gl.depth_mask(false);
            gl.disable(glow::CULL_FACE);
            gl.enable(glow::BLEND);
            gl.blend_equation(glow::FUNC_ADD);
            gl.blend_func(glow::SRC_ALPHA, glow::ONE_MINUS_SRC_ALPHA);
            gl.use_program(Some(self.program));
            gl.bind_vertex_array(Some(self.vao));
            gl.uniform_matrix_4_f32_slice(Some(&self.inverse), false, &inv.to_cols_array());
            gl.uniform_matrix_4_f32_slice(Some(&self.mvp), false, &mvp.to_cols_array());
            gl.uniform_1_f32(Some(&self.z), frame.z);
            gl.uniform_2_f32(Some(&self.origin), frame.origin[0], frame.origin[1]);
            gl.uniform_3_f32(Some(&self.target), target.x, target.y, target.z);
            gl.uniform_1_f32(Some(&self.extent), extent);
            gl.uniform_2_f32(Some(&self.steps), s0, s1);
            gl.uniform_4_f32(Some(&self.phase0), p0[0], p0[1], p0[2], p0[3]);
            gl.uniform_4_f32(Some(&self.phase1), p1[0], p1[1], p1[2], p1[3]);
            gl.uniform_1_f32(Some(&self.blend), blend);
            gl.draw_arrays(glow::TRIANGLES, 0, 3);
            gl.bind_vertex_array(None);
            gl.use_program(None);
            gl.depth_mask(true);
            gl.depth_func(glow::LEQUAL);
            gl.disable(glow::DEPTH_TEST);
            gl.blend_func_separate(
                glow::ONE,
                glow::ONE_MINUS_SRC_ALPHA,
                glow::ONE,
                glow::ONE_MINUS_SRC_ALPHA,
            );
        }
    }
    pub(crate) fn destroy(&self, gl: &glow::Context) {
        unsafe {
            gl.delete_vertex_array(self.vao);
            gl.delete_program(self.program);
        }
    }
}
fn compile(gl: &glow::Context, kind: u32, source: &str) -> Result<glow::Shader, String> {
    unsafe {
        let shader = gl.create_shader(kind)?;
        gl.shader_source(shader, source);
        gl.compile_shader(shader);
        if !gl.get_shader_compile_status(shader) {
            let error = gl.get_shader_info_log(shader);
            gl.delete_shader(shader);
            return Err(format!("Rejilla XY: {error}"));
        }
        Ok(shader)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn levels_follow_125_and_transition_continuously() {
        for (x, a, b) in [(0.15, 0.1, 0.2), (3.0, 2.0, 5.0), (70.0, 50.0, 100.0)] {
            let (lo, hi, t) = steps(x).unwrap();
            assert!((lo - a).abs() < 1e-12 && (hi - b).abs() < 1e-12 && t > 0.0 && t < 1.0);
        }
        assert!(steps(0.0).is_none());
        assert!(steps(f64::NAN).is_none());
        assert!(steps(2.0 - 1e-9).unwrap().2 > 0.999);
        assert!(steps(2.0 + 1e-9).unwrap().2 < 0.001);
    }
    #[test]
    fn phase_stays_anchored_to_physical_zero() {
        let p = phase([1_000_003.0, -7.0, 0.0], 10.0);
        assert!((p[0] - 0.3).abs() < 1e-6 && (p[1] - 0.3).abs() < 1e-6);
        assert!((p[2] - 0.06).abs() < 1e-6 && (p[3] - 0.86).abs() < 1e-6);
    }
}
