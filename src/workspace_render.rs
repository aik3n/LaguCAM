//! Plano de trabajo: primitiva grafica independiente del render del bruto y material.
use crate::project::Project;
use eframe::glow;
use glow::HasContext as _;

const BLUE: [f32; 3] = [0.10, 0.35, 0.90];

#[derive(Clone, Debug, PartialEq)]
pub struct WorkspaceGeometry {
    faces: [f32; 18],
    edges: [f32; 24],
}

impl WorkspaceGeometry {
    pub fn from_project(project: &Project) -> Option<Self> {
        if !project.workspace.visible {
            return None;
        }
        let model = project.model.as_ref()?;
        let stock = project.stock.as_ref()?;
        let rect = project.workspace.rectangle(stock.min, stock.max()?).ok()?;
        let mut corners = [[0.0_f32; 3]; 4];
        for (dst, src) in corners.iter_mut().zip(rect.corners()) {
            *dst = model.visual_point(src)?.to_array();
        }
        let faces = [0, 1, 2, 0, 2, 3];
        let edges = [0, 1, 1, 2, 2, 3, 3, 0];
        Some(Self {
            faces: std::array::from_fn(|i| corners[faces[i / 3]][i % 3]),
            edges: std::array::from_fn(|i| corners[edges[i / 3]][i % 3]),
        })
    }
}

pub struct WorkspaceRenderer {
    program: glow::Program,
    vao: glow::VertexArray,
    vbo: glow::Buffer,
    u_mvp: glow::UniformLocation,
    u_color: glow::UniformLocation,
}

impl WorkspaceRenderer {
    pub fn new(gl: &glow::Context) -> Result<Self, String> {
        unsafe {
            let program = gl.create_program()?;
            let vertex = compile_shader(
                gl,
                glow::VERTEX_SHADER,
                "#version 330 core\nlayout(location = 0) in vec3 a_pos;\nuniform mat4 u_mvp;\nvoid main() { gl_Position = u_mvp * vec4(a_pos, 1.0); }\n",
            )
            .inspect_err(|_| gl.delete_program(program))?;
            let fragment = compile_shader(
                gl,
                glow::FRAGMENT_SHADER,
                "#version 330 core\nuniform vec4 u_color;\nout vec4 out_color;\nvoid main() { out_color = u_color; }\n",
            )
            .inspect_err(|_| {
                gl.delete_shader(vertex);
                gl.delete_program(program);
            })?;
            gl.attach_shader(program, vertex);
            gl.attach_shader(program, fragment);
            gl.link_program(program);
            let linked = gl.get_program_link_status(program);
            let link_error = gl.get_program_info_log(program);
            gl.detach_shader(program, vertex);
            gl.detach_shader(program, fragment);
            gl.delete_shader(vertex);
            gl.delete_shader(fragment);
            if !linked {
                gl.delete_program(program);
                return Err(format!("Area de trabajo, shader link: {link_error}"));
            }
            let (Some(u_mvp), Some(u_color)) = (
                gl.get_uniform_location(program, "u_mvp"),
                gl.get_uniform_location(program, "u_color"),
            ) else {
                gl.delete_program(program);
                return Err("Area de trabajo: uniforms no encontrados".into());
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
            gl.vertex_attrib_pointer_f32(0, 3, glow::FLOAT, false, 12, 0);
            gl.bind_vertex_array(None);
            gl.bind_buffer(glow::ARRAY_BUFFER, None);
            Ok(Self {
                program,
                vao,
                vbo,
                u_mvp,
                u_color,
            })
        }
    }

    /// Dibujo tras el STL opaco, antes del bruto. No escribe profundidad ni afecta picking.
    pub fn paint(&self, gl: &glow::Context, geometry: &WorkspaceGeometry, mvp: glam::Mat4) {
        unsafe {
            gl.enable(glow::DEPTH_TEST);
            gl.depth_func(glow::LEQUAL);
            gl.depth_mask(false);
            gl.disable(glow::CULL_FACE);
            gl.enable(glow::BLEND);
            gl.blend_equation(glow::FUNC_ADD);
            gl.blend_func(glow::SRC_ALPHA, glow::ONE_MINUS_SRC_ALPHA);
            gl.use_program(Some(self.program));
            gl.uniform_matrix_4_f32_slice(Some(&self.u_mvp), false, &mvp.to_cols_array());
            gl.bind_vertex_array(Some(self.vao));
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(self.vbo));
            self.draw(gl, &geometry.faces, glow::TRIANGLES, 0.25);
            self.draw(gl, &geometry.edges, glow::LINES, 1.0);
            gl.blend_func_separate(
                glow::ONE,
                glow::ONE_MINUS_SRC_ALPHA,
                glow::ONE,
                glow::ONE_MINUS_SRC_ALPHA,
            );
            gl.depth_mask(true);
            gl.bind_vertex_array(None);
            gl.bind_buffer(glow::ARRAY_BUFFER, None);
            gl.use_program(None);
            gl.disable(glow::DEPTH_TEST);
        }
    }

    fn draw(&self, gl: &glow::Context, points: &[f32], primitive: u32, alpha: f32) {
        unsafe {
            gl.buffer_data_u8_slice(
                glow::ARRAY_BUFFER,
                bytemuck::cast_slice(points),
                glow::DYNAMIC_DRAW,
            );
            gl.uniform_4_f32(Some(&self.u_color), BLUE[0], BLUE[1], BLUE[2], alpha);
            gl.draw_arrays(primitive, 0, (points.len() / 3) as i32);
        }
    }

    pub fn destroy(&self, gl: &glow::Context) {
        unsafe {
            gl.delete_buffer(self.vbo);
            gl.delete_vertex_array(self.vao);
            gl.delete_program(self.program);
        }
    }
}

fn compile_shader(gl: &glow::Context, kind: u32, source: &str) -> Result<glow::Shader, String> {
    unsafe {
        let shader = gl.create_shader(kind)?;
        gl.shader_source(shader, source);
        gl.compile_shader(shader);
        if !gl.get_shader_compile_status(shader) {
            let error = gl.get_shader_info_log(shader);
            gl.delete_shader(shader);
            return Err(format!("Area de trabajo, shader: {error}"));
        }
        Ok(shader)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        project::workspace::Workspace,
        stl::{Bounds, StlInfo},
    };

    #[test]
    fn independent_of_origin_and_stock_visibility() {
        let mut project = Project::default();
        project.loaded(
            "test.stl".into(),
            StlInfo {
                triangles: 1,
                size_bytes: 134,
                bounds: Bounds {
                    min: [0.0; 3],
                    max: [10.0, 20.0, 5.0],
                },
            },
        );
        project.workspace = Workspace {
            margins: [2.0, 3.0, 4.0, 5.0],
            visible: true,
        };
        let before = WorkspaceGeometry::from_project(&project).unwrap();
        assert_eq!(before.faces.len(), 18);
        assert_eq!(before.edges.len(), 24);
        assert!(before.faces.chunks_exact(3).all(|p| p[2] == -0.25));
        project.origin.offset = [123.0, 456.0, 789.0];
        project.origin.rotation_degrees = [0.0, 0.0, 90.0];
        project.stock.as_mut().unwrap().visible = false;
        assert_eq!(WorkspaceGeometry::from_project(&project), Some(before));
        project.workspace.visible = false;
        assert!(WorkspaceGeometry::from_project(&project).is_none());
        project.workspace.visible = true;
        project.stock = None;
        assert!(WorkspaceGeometry::from_project(&project).is_none());
    }
}
