//! Primitivas graficas del montaje: plano XY y cajas, independientes del bruto y material.
use crate::project::Project;
use eframe::glow;
use glow::HasContext as _;

const BLUE: [f32; 3] = [0.10, 0.35, 0.90];
const RED: [f32; 3] = [0.90, 0.15, 0.15];
const SELECTED_RED: [f32; 3] = [1.0, 0.38, 0.25];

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

#[derive(Clone, Debug, PartialEq)]
pub struct ObstacleGeometry {
    faces: [f32; 108],
    edges: [f32; 72],
    selected: bool,
    center: glam::Vec3,
}

impl ObstacleGeometry {
    pub fn sort_for_view(geometries: &mut [Self], mvp: glam::Mat4) {
        let depth = |g: &Self| {
            let clip = mvp * g.center.extend(1.0);
            clip.z / clip.w
        };
        geometries.sort_by(|a, b| depth(b).total_cmp(&depth(a)));
    }

    pub fn from_project(project: &Project) -> Vec<Self> {
        let (Some(model), Some(stock)) = (&project.model, &project.stock) else {
            return Vec::new();
        };
        project
            .obstacles
            .iter()
            .enumerate()
            .filter_map(|(i, obstacle)| {
                if !obstacle.visible {
                    return None;
                }
                let (min, max) = obstacle.bounds(stock.min).ok()?;
                let mut corners = [[0.0_f32; 3]; 8];
                for (bits, point) in corners.iter_mut().enumerate() {
                    let physical = std::array::from_fn(|axis| {
                        if bits & (1 << axis) == 0 {
                            min[axis]
                        } else {
                            max[axis]
                        }
                    });
                    *point = model.visual_point(physical)?.to_array();
                }
                let faces = [
                    0, 2, 1, 1, 2, 3, 4, 5, 6, 5, 7, 6, 0, 4, 2, 2, 4, 6, 1, 3, 5, 3, 7, 5, 0, 1,
                    4, 1, 5, 4, 2, 6, 3, 3, 6, 7,
                ];
                let edges = [
                    0, 1, 0, 2, 1, 3, 2, 3, 4, 5, 4, 6, 5, 7, 6, 7, 0, 4, 1, 5, 2, 6, 3, 7,
                ];
                let center = glam::Vec3::from_array(corners[0]) * 0.5
                    + glam::Vec3::from_array(corners[7]) * 0.5;
                Some(Self {
                    faces: std::array::from_fn(|j| corners[faces[j / 3]][j % 3]),
                    edges: std::array::from_fn(|j| corners[edges[j / 3]][j % 3]),
                    selected: project.selection
                        == crate::project::selection::Selection::Obstacle(i),
                    center,
                })
            })
            .collect()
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

    /// Plano tras el STL opaco, antes del bruto. No modifica profundidad.
    pub fn paint(&self, gl: &glow::Context, geometry: &WorkspaceGeometry, mvp: glam::Mat4) {
        self.begin(gl, mvp);
        self.draw(gl, &geometry.faces, glow::TRIANGLES, BLUE, 0.25);
        self.draw(gl, &geometry.edges, glow::LINES, BLUE, 1.0);
        self.end(gl);
    }

    /// Cajas tras el bruto; orden aproximado de transparencia por centro.
    pub fn paint_obstacles(
        &self,
        gl: &glow::Context,
        geometries: &[ObstacleGeometry],
        mvp: glam::Mat4,
    ) {
        if geometries.is_empty() {
            return;
        }
        self.begin(gl, mvp);
        for geometry in geometries {
            let rgb = if geometry.selected { SELECTED_RED } else { RED };
            unsafe {
                gl.enable(glow::CULL_FACE);
                gl.cull_face(glow::BACK);
                gl.front_face(glow::CCW);
            }
            self.draw(gl, &geometry.faces, glow::TRIANGLES, rgb, 0.35);
            unsafe {
                gl.disable(glow::CULL_FACE);
            }
            self.draw(gl, &geometry.edges, glow::LINES, rgb, 1.0);
        }
        self.end(gl);
    }

    fn begin(&self, gl: &glow::Context, mvp: glam::Mat4) {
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
        }
    }

    fn end(&self, gl: &glow::Context) {
        unsafe {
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

    fn draw(&self, gl: &glow::Context, points: &[f32], primitive: u32, rgb: [f32; 3], alpha: f32) {
        unsafe {
            gl.buffer_data_u8_slice(
                glow::ARRAY_BUFFER,
                bytemuck::cast_slice(points),
                glow::DYNAMIC_DRAW,
            );
            gl.uniform_4_f32(Some(&self.u_color), rgb[0], rgb[1], rgb[2], alpha);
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
    fn obstacles_independent_of_plane_origin_and_stock_visibility() {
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
        project
            .obstacles
            .push(crate::project::obstacle::Obstacle::new("Tope".into()));
        let before = ObstacleGeometry::from_project(&project);
        assert_eq!(before.len(), 1);
        assert_eq!(before[0].faces.len(), 108);
        assert_eq!(before[0].edges.len(), 72);
        project.workspace.visible = !project.workspace.visible;
        project.workspace.margins = [2.0; 4];
        project.origin.offset = [1.0, 2.0, 3.0];
        project.stock.as_mut().unwrap().visible = false;
        assert_eq!(ObstacleGeometry::from_project(&project), before);
        project.stock.as_mut().unwrap().min[0] += 5.0;
        assert_ne!(ObstacleGeometry::from_project(&project), before);
        project.obstacles[0].visible = false;
        assert!(ObstacleGeometry::from_project(&project).is_empty());
    }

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
