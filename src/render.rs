//! Renderizador OpenGL con VBO independientes. La malla anterior sigue visible
//! hasta confirmar la subida completa del reemplazo.
use crate::preview::PreviewMesh;
use eframe::glow;
use glam::{Mat4, Vec3};
use glow::HasContext as _;
use std::time::{Duration, Instant};

const LOD_STRIDE: usize = 8;
const LOD_CHUNK_TRIANGLES: usize = 65_536;
const LOD_MIN_TRIANGLES: usize = 1_000_000;
const LOD_SETTLE: Duration = Duration::from_millis(100);

fn lod_index_count(triangles: usize) -> i32 {
    (triangles.div_ceil(LOD_STRIDE) * 3) as i32
}

fn lod_indices() -> Vec<u32> {
    (0..LOD_CHUNK_TRIANGLES)
        .step_by(LOD_STRIDE)
        .flat_map(|t| {
            let i = (t * 3) as u32;
            [i, i + 1, i + 2]
        })
        .collect()
}

#[derive(Default)]
struct MotionLod {
    last_mvp: Option<[f32; 16]>,
    last_motion: Option<Instant>,
}

impl MotionLod {
    fn update(&mut self, mvp: [f32; 16], now: Instant) -> bool {
        if self.last_mvp.replace(mvp).is_some_and(|old| old != mvp) {
            self.last_motion = Some(now);
        }
        self.last_motion
            .is_some_and(|t| now.saturating_duration_since(t) < LOD_SETTLE)
    }
}

struct GpuChunk {
    buffer: glow::Buffer,
    elements: i32,
}

// Se conserva la imagen del STL, incluido el cielo que ya dibujo egui,
// y la profundidad que necesitan el picking y los renderizadores posteriores.
// La copia usa el mismo numero de muestras que el framebuffer de destino.
#[derive(Clone, Copy, PartialEq)]
struct SceneKey {
    mvp: [f32; 16],
    transform: [f32; 16],
    color: [f32; 3],
    viewport: [i32; 4],
    clip: [i32; 4],
    samples: i32,
}

#[derive(Clone, Copy)]
pub struct CacheTarget {
    pub framebuffer: Option<glow::Framebuffer>,
    pub viewport: [i32; 4],
    pub clip: [i32; 4],
}

struct SceneCache {
    fbo: glow::Framebuffer,
    color: glow::Renderbuffer,
    depth: glow::Renderbuffer,
    size: [i32; 2],
    samples: i32,
    key: Option<SceneKey>,
}

impl SceneCache {
    fn new(gl: &glow::Context, target: CacheTarget, samples: i32) -> Result<Self, String> {
        let [_, _, w, h] = target.clip;
        // Limitar memoria adicional de GPU (RGBA8 + profundidad de 24 bits).
        let bytes = i64::from(w) * i64::from(h) * i64::from(samples.max(1)) * 8;
        if w <= 0 || h <= 0 || bytes > 256 * 1024 * 1024 {
            return Err("Dimensiones de cache fuera de presupuesto".into());
        }
        unsafe {
            let fbo = gl.create_framebuffer()?;
            let color = match gl.create_renderbuffer() {
                Ok(v) => v,
                Err(e) => {
                    gl.delete_framebuffer(fbo);
                    return Err(e);
                }
            };
            let depth = match gl.create_renderbuffer() {
                Ok(v) => v,
                Err(e) => {
                    gl.delete_renderbuffer(color);
                    gl.delete_framebuffer(fbo);
                    return Err(e);
                }
            };
            let cache = Self {
                fbo,
                color,
                depth,
                size: [w, h],
                samples,
                key: None,
            };
            gl.bind_framebuffer(glow::FRAMEBUFFER, Some(fbo));
            for (buffer, format, attachment) in [
                (color, glow::RGBA8, glow::COLOR_ATTACHMENT0),
                (depth, glow::DEPTH_COMPONENT24, glow::DEPTH_ATTACHMENT),
            ] {
                gl.bind_renderbuffer(glow::RENDERBUFFER, Some(buffer));
                if samples > 0 {
                    gl.renderbuffer_storage_multisample(glow::RENDERBUFFER, samples, format, w, h);
                } else {
                    gl.renderbuffer_storage(glow::RENDERBUFFER, format, w, h);
                }
                gl.framebuffer_renderbuffer(
                    glow::FRAMEBUFFER,
                    attachment,
                    glow::RENDERBUFFER,
                    Some(buffer),
                );
            }
            gl.draw_buffer(glow::COLOR_ATTACHMENT0);
            gl.read_buffer(glow::COLOR_ATTACHMENT0);
            let status = gl.check_framebuffer_status(glow::FRAMEBUFFER);
            let error = gl.get_error();
            gl.bind_framebuffer(glow::FRAMEBUFFER, target.framebuffer);
            gl.bind_renderbuffer(glow::RENDERBUFFER, None);
            if status != glow::FRAMEBUFFER_COMPLETE || error != glow::NO_ERROR {
                cache.destroy(gl);
                return Err(format!(
                    "FBO no compatible (status=0x{status:x}, error=0x{error:x})"
                ));
            }
            Ok(cache)
        }
    }

    fn copy(&self, gl: &glow::Context, target: CacheTarget, restore: bool) -> Result<(), String> {
        let [x, y, w, h] = target.clip;
        unsafe {
            // La copia no debe verse recortada por el scissor ni convertir sRGB.
            let srgb = gl.is_enabled(glow::FRAMEBUFFER_SRGB);
            let scissor = gl.is_enabled(glow::SCISSOR_TEST);
            gl.disable(glow::SCISSOR_TEST);
            gl.disable(glow::FRAMEBUFFER_SRGB);
            let (src, dst, a, b) = if restore {
                (
                    Some(self.fbo),
                    target.framebuffer,
                    [0, 0, w, h],
                    [x, y, x + w, y + h],
                )
            } else {
                (
                    target.framebuffer,
                    Some(self.fbo),
                    [x, y, x + w, y + h],
                    [0, 0, w, h],
                )
            };
            gl.bind_framebuffer(glow::READ_FRAMEBUFFER, src);
            gl.bind_framebuffer(glow::DRAW_FRAMEBUFFER, dst);
            gl.blit_framebuffer(
                a[0],
                a[1],
                a[2],
                a[3],
                b[0],
                b[1],
                b[2],
                b[3],
                glow::COLOR_BUFFER_BIT | glow::DEPTH_BUFFER_BIT,
                glow::NEAREST,
            );
            let error = gl.get_error();
            gl.bind_framebuffer(glow::FRAMEBUFFER, target.framebuffer);
            if srgb {
                gl.enable(glow::FRAMEBUFFER_SRGB);
            }
            if scissor {
                gl.enable(glow::SCISSOR_TEST);
            }
            if error != glow::NO_ERROR {
                return Err(format!(
                    "Copia color/profundidad no compatible (0x{error:x})"
                ));
            }
            Ok(())
        }
    }

    fn destroy(self, gl: &glow::Context) {
        unsafe {
            gl.delete_framebuffer(self.fbo);
            gl.delete_renderbuffer(self.color);
            gl.delete_renderbuffer(self.depth);
        }
    }
}

pub struct Render3d {
    scene_cache: Option<SceneCache>,
    cache_disabled: bool,
    motion_lod: MotionLod,
    lod_buffer: Option<glow::Buffer>,
    lod_unavailable: bool,
    program: glow::Program,
    model_color: [f32; 3],
    visual_transform: Mat4,
    vao: glow::VertexArray,
    active: Vec<GpuChunk>,
    staging: Vec<GpuChunk>,
    pending: Option<PreviewMesh>,
    finishing: bool,
    aborting: bool,
    clear_requested: bool,
    completed: bool,
    error: Option<String>,
}

impl Render3d {
    pub fn new(gl: &glow::Context) -> Result<Self, String> {
        unsafe {
            let program = gl.create_program()?;
            let vs = gl
                .create_shader(glow::VERTEX_SHADER)
                .inspect_err(|_| gl.delete_program(program))?;
            gl.shader_source(
                vs,
                r#"#version 330 core
layout(location = 0) in vec3 a_pos;
layout(location = 1) in vec3 a_normal;
uniform mat4 u_mvp;
uniform mat4 u_model_transform;
out vec3 v_normal;
out float v_height;
void main() {
    vec4 model = u_model_transform * vec4(a_pos, 1.0);
    gl_Position = u_mvp * model;
    v_normal = mat3(transpose(inverse(u_model_transform))) * a_normal;
    v_height = model.z;
}"#,
            );
            gl.compile_shader(vs);
            if !gl.get_shader_compile_status(vs) {
                let error = gl.get_shader_info_log(vs);
                gl.delete_shader(vs);
                gl.delete_program(program);
                return Err(format!("Vertex shader: {error}"));
            }
            let fs = gl.create_shader(glow::FRAGMENT_SHADER).inspect_err(|_| {
                gl.delete_shader(vs);
                gl.delete_program(program);
            })?;
            gl.shader_source(
                fs,
                r#"#version 330 core
in vec3 v_normal;
in float v_height;
uniform vec3 u_model_color;
out vec4 out_color;
void main() {
    vec3 n = normalize(v_normal);
    vec3 light = normalize(vec3(0.35, -0.5, 0.8));
    float diffuse = max(dot(n, light), 0.0);
    float t = clamp(0.5 + v_height * 0.7, 0.0, 1.0);
    vec3 base = u_model_color * (0.75 + 0.25 * t);
    out_color = vec4(base * (0.35 + 0.65 * diffuse), 1.0);
}"#,
            );
            gl.compile_shader(fs);
            if !gl.get_shader_compile_status(fs) {
                let error = gl.get_shader_info_log(fs);
                gl.delete_shader(fs);
                gl.delete_shader(vs);
                gl.delete_program(program);
                return Err(format!("Fragment shader: {error}"));
            }
            gl.attach_shader(program, vs);
            gl.attach_shader(program, fs);
            gl.link_program(program);
            let linked = gl.get_program_link_status(program);
            let link_error = gl.get_program_info_log(program);
            gl.detach_shader(program, vs);
            gl.detach_shader(program, fs);
            gl.delete_shader(vs);
            gl.delete_shader(fs);
            if !linked {
                gl.delete_program(program);
                return Err(format!("Shader link: {link_error}"));
            }
            let vao = gl
                .create_vertex_array()
                .inspect_err(|_| gl.delete_program(program))?;
            Ok(Self {
                scene_cache: None,
                cache_disabled: false,
                motion_lod: MotionLod::default(),
                lod_buffer: None,
                lod_unavailable: false,
                model_color: [160.0 / 255.0, 180.0 / 255.0, 150.0 / 255.0],
                visual_transform: Mat4::IDENTITY,
                program,
                vao,
                active: vec![],
                staging: vec![],
                pending: None,
                finishing: false,
                aborting: false,
                clear_requested: false,
                completed: false,
                error: None,
            })
        }
    }

    /// Solo cambia un uniform; no se reenvían vertices del STL.
    pub fn set_model_color(&mut self, color: [u8; 3]) {
        self.model_color = color.map(|v| f32::from(v) / 255.0);
    }

    pub fn set_visual_transform(&mut self, transform: Mat4) {
        self.visual_transform = transform;
    }

    pub fn begin_upload(&mut self) {
        self.aborting = true;
        self.pending = None;
        self.finishing = false;
        self.completed = false;
        self.error = None;
    }
    pub fn can_accept_chunk(&self) -> bool {
        self.pending.is_none()
    }
    pub fn queue_chunk(&mut self, chunk: PreviewMesh) {
        self.pending = Some(chunk);
    }
    pub fn finish_upload(&mut self) {
        self.finishing = true;
    }
    /// Nuevo proyecto: se retiran los VBO solamente dentro del callback GL.
    pub fn clear_scene(&mut self) {
        self.abort_upload();
        self.clear_requested = true;
    }

    pub fn abort_upload(&mut self) {
        self.aborting = true;
        self.pending = None;
        self.finishing = false;
        self.completed = false;
    }
    pub fn take_completed(&mut self) -> bool {
        std::mem::take(&mut self.completed)
    }
    pub fn take_error(&mut self) -> Option<String> {
        self.error.take()
    }

    fn ensure_lod_buffer(&mut self, gl: &glow::Context) -> bool {
        if self.lod_buffer.is_some() {
            return true;
        }
        if self.lod_unavailable {
            return false;
        }
        // Un unico EBO reutilizado en todos los bloques, sin duplicar vertices.
        unsafe {
            let buffer = match gl.create_buffer() {
                Ok(buffer) => buffer,
                Err(error) => {
                    self.lod_unavailable = true;
                    eprintln!("[VIEW LOD] Render completo: {error}");
                    return false;
                }
            };
            gl.bind_vertex_array(Some(self.vao));
            gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, Some(buffer));
            gl.buffer_data_u8_slice(
                glow::ELEMENT_ARRAY_BUFFER,
                bytemuck::cast_slice(&lod_indices()),
                glow::STATIC_DRAW,
            );
            let error = gl.get_error();
            gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, None);
            gl.bind_vertex_array(None);
            if error != glow::NO_ERROR {
                gl.delete_buffer(buffer);
                self.lod_unavailable = true;
                eprintln!("[VIEW LOD] Render completo (OpenGL 0x{error:04x})");
                return false;
            }
            self.lod_buffer = Some(buffer);
            true
        }
    }

    fn disable_cache(&mut self, gl: &glow::Context, error: String) {
        if let Some(cache) = self.scene_cache.take() {
            cache.destroy(gl);
        }
        self.cache_disabled = true;
        eprintln!("[VIEW CACHE] Render directo: {error}");
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "Contrato de render existente: camara y contexto explicitos; no modificar la geometria"
    )]
    pub fn paint(
        &mut self,
        gl: &glow::Context,
        yaw: f32,
        pitch: f32,
        distance: f32,
        aspect: f32,
        pan: Vec3,
        projection: crate::navigation::Projection,
        target: CacheTarget,
        force_full: bool,
    ) -> bool {
        unsafe {
            if self.clear_requested || (self.finishing && self.pending.is_none()) {
                if let Some(cache) = self.scene_cache.as_mut() {
                    cache.key = None;
                }
            }
            if self.clear_requested {
                for chunk in self.active.drain(..) {
                    gl.delete_buffer(chunk.buffer);
                }
                self.clear_requested = false;
            }
            if self.aborting {
                for chunk in self.staging.drain(..) {
                    gl.delete_buffer(chunk.buffer);
                }
                self.aborting = false;
            }
            if let Some(chunk) = self.pending.take() {
                let upload = (|| -> Result<(), String> {
                    let buffer = gl.create_buffer()?;
                    gl.bind_buffer(glow::ARRAY_BUFFER, Some(buffer));
                    gl.buffer_data_u8_slice(
                        glow::ARRAY_BUFFER,
                        bytemuck::cast_slice(&chunk.vertices),
                        glow::STATIC_DRAW,
                    );
                    let error = gl.get_error();
                    if error != glow::NO_ERROR {
                        gl.delete_buffer(buffer);
                        return Err(format!(
                            "Error al transferir bloque a GPU (OpenGL 0x{error:04x})"
                        ));
                    }
                    self.staging.push(GpuChunk {
                        buffer,
                        elements: (chunk.vertices.len() / 6) as i32,
                    });
                    Ok(())
                })();
                if let Err(error) = upload {
                    self.error = Some(error);
                    self.abort_upload();
                    for chunk in self.staging.drain(..) {
                        gl.delete_buffer(chunk.buffer);
                    }
                    self.aborting = false;
                }
            }
            if self.finishing && self.pending.is_none() {
                if let Some(cache) = self.scene_cache.as_mut() {
                    cache.key = None;
                }
                for chunk in self.active.drain(..) {
                    gl.delete_buffer(chunk.buffer);
                }
                self.active = std::mem::take(&mut self.staging);
                self.finishing = false;
                self.completed = true;
            }

            let mvp = crate::navigation::view_projection_mode(
                yaw, pitch, distance, aspect, pan, projection,
            );
            let moving = self.motion_lod.update(mvp.to_cols_array(), Instant::now());
            let reduced = moving
                && !force_full
                && self
                    .active
                    .iter()
                    .all(|c| c.elements >= 0 && c.elements as usize / 3 <= LOD_CHUNK_TRIANGLES)
                && self
                    .active
                    .iter()
                    .map(|c| c.elements as usize / 3)
                    .sum::<usize>()
                    >= LOD_MIN_TRIANGLES
                && self.ensure_lod_buffer(gl);
            let mut capture_key = None;
            // Una imagen reducida nunca sustituye a la cache de calidad completa.
            if !reduced && !self.cache_disabled && !self.active.is_empty() {
                let [_, _, w, h] = target.clip;
                if w > 0 && h > 0 {
                    let samples = gl.get_parameter_i32(glow::SAMPLES);
                    let key = SceneKey {
                        mvp: mvp.to_cols_array(),
                        transform: self.visual_transform.to_cols_array(),
                        color: self.model_color,
                        viewport: target.viewport,
                        clip: target.clip,
                        samples,
                    };
                    if self
                        .scene_cache
                        .as_ref()
                        .is_some_and(|c| c.size != [w, h] || c.samples != samples)
                    {
                        if let Some(cache) = self.scene_cache.take() {
                            cache.destroy(gl);
                        }
                    }
                    if self.scene_cache.is_none() {
                        match SceneCache::new(gl, target, samples) {
                            Ok(cache) => {
                                eprintln!("[VIEW CACHE] FBO {}x{} samples={samples}", w, h);
                                self.scene_cache = Some(cache);
                            }
                            Err(error) => self.disable_cache(gl, error),
                        }
                    }
                    if let Some(cache) = self.scene_cache.as_ref() {
                        if cache.key == Some(key) {
                            match cache.copy(gl, target, true) {
                                Ok(()) => {
                                    // Mismo estado que el final del render directo.
                                    gl.enable(glow::SCISSOR_TEST);
                                    gl.depth_mask(true);
                                    gl.depth_func(glow::LEQUAL);
                                    gl.disable(glow::CULL_FACE);
                                    gl.disable(glow::DEPTH_TEST);
                                    return false;
                                }
                                Err(error) => self.disable_cache(gl, error),
                            }
                        } else {
                            capture_key = Some(key);
                        }
                    }
                }
            }
            gl.enable(glow::SCISSOR_TEST);
            gl.enable(glow::DEPTH_TEST);
            gl.depth_mask(true);
            gl.depth_func(glow::LEQUAL);
            gl.disable(glow::CULL_FACE);
            // El cielo lo dibuja egui. Se limpia solo la profundidad.
            // No modificar el streaming ni los bloques GPU del STL.
            gl.clear_depth_f32(1.0);
            gl.clear(glow::DEPTH_BUFFER_BIT);
            if !self.active.is_empty() {
                gl.use_program(Some(self.program));
                gl.uniform_3_f32(
                    gl.get_uniform_location(self.program, "u_model_color")
                        .as_ref(),
                    self.model_color[0],
                    self.model_color[1],
                    self.model_color[2],
                );
                gl.uniform_matrix_4_f32_slice(
                    gl.get_uniform_location(self.program, "u_mvp").as_ref(),
                    false,
                    &mvp.to_cols_array(),
                );
                gl.uniform_matrix_4_f32_slice(
                    gl.get_uniform_location(self.program, "u_model_transform")
                        .as_ref(),
                    false,
                    &self.visual_transform.to_cols_array(),
                );
                gl.bind_vertex_array(Some(self.vao));
                gl.enable_vertex_attrib_array(0);
                gl.enable_vertex_attrib_array(1);
                if reduced {
                    gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, self.lod_buffer);
                }
                for chunk in &self.active {
                    gl.bind_buffer(glow::ARRAY_BUFFER, Some(chunk.buffer));
                    gl.vertex_attrib_pointer_f32(0, 3, glow::FLOAT, false, 24, 0);
                    gl.vertex_attrib_pointer_f32(1, 3, glow::FLOAT, false, 24, 12);
                    if reduced {
                        gl.draw_elements(
                            glow::TRIANGLES,
                            lod_index_count(chunk.elements as usize / 3),
                            glow::UNSIGNED_INT,
                            0,
                        );
                    } else {
                        gl.draw_arrays(glow::TRIANGLES, 0, chunk.elements);
                    }
                }
                if reduced {
                    gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, None);
                }
                gl.bind_vertex_array(None);
            }
            gl.disable(glow::DEPTH_TEST);
            if let Some(key) = capture_key {
                if let Some(cache) = self.scene_cache.as_mut() {
                    match cache.copy(gl, target, false) {
                        Ok(()) => cache.key = Some(key),
                        Err(error) => self.disable_cache(gl, error),
                    }
                }
            }
            reduced
        }
    }

    pub fn destroy(&mut self, gl: &glow::Context) {
        if let Some(cache) = self.scene_cache.take() {
            cache.destroy(gl);
        }
        unsafe {
            if let Some(buffer) = self.lod_buffer.take() {
                gl.delete_buffer(buffer);
            }
            for chunk in self.active.drain(..).chain(self.staging.drain(..)) {
                gl.delete_buffer(chunk.buffer);
            }
            gl.delete_program(self.program);
            gl.delete_vertex_array(self.vao);
        }
    }
}

pub fn fit_distance(aspect: f32) -> f32 {
    crate::navigation::fit_distance(aspect)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn lod_indices_preserve_complete_triangles_and_partial_chunks() {
        let indices = lod_indices();
        assert_eq!(indices.len(), lod_index_count(LOD_CHUNK_TRIANGLES) as usize);
        for n in [0, 1, 7, 8, 9, 65_535, 65_536] {
            let count = lod_index_count(n) as usize;
            for (i, triangle) in indices[..count].chunks_exact(3).enumerate() {
                let a = (i * LOD_STRIDE * 3) as u32;
                assert_eq!(triangle, &[a, a + 1, a + 2]);
                assert!((triangle[2] as usize) < n * 3);
            }
        }
    }

    #[test]
    fn lod_settles_without_changing_camera() {
        let mut lod = MotionLod::default();
        let t = Instant::now();
        let a = Mat4::IDENTITY.to_cols_array();
        let mut b = a;
        b[12] = 1.0;
        assert!(!lod.update(a, t));
        assert!(lod.update(b, t));
        assert!(lod.update(b, t + Duration::from_millis(99)));
        assert!(!lod.update(b, t + LOD_SETTLE));
        assert!(lod.update(a, t + LOD_SETTLE));
    }

    #[test]
    fn scene_cache_key_tracks_visual_changes() {
        let key = SceneKey {
            mvp: Mat4::IDENTITY.to_cols_array(),
            transform: Mat4::IDENTITY.to_cols_array(),
            color: [0.5; 3],
            viewport: [0, 0, 800, 600],
            clip: [0, 0, 800, 600],
            samples: 4,
        };
        assert!(key == key);
        let mut changed = key;
        changed.mvp[0] = 2.0;
        assert!(key != changed);
        changed = key;
        changed.transform[12] = 1.0;
        assert!(key != changed);
        changed = key;
        changed.color[0] = 1.0;
        assert!(key != changed);
        changed = key;
        changed.viewport[2] += 1;
        assert!(key != changed);
        changed = key;
        changed.clip[0] += 1;
        assert!(key != changed);
        changed = key;
        changed.samples = 0;
        assert!(key != changed);
    }

    #[test]
    fn fit_contains_sphere_in_narrow_and_wide_windows() {
        for aspect in [0.1_f32, 0.5, 1.0, 2.0, 5.0] {
            let angle = 22.5_f32
                .to_radians()
                .min((22.5_f32.to_radians().tan() * aspect).atan());
            assert!(fit_distance(aspect) * angle.sin() > 3.0_f32.sqrt());
        }
    }
}
