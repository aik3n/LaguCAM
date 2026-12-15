//! Adaptador de entradas fisicas Z. No ejecuta el nucleo ni publica resultados.
//! Las cotas son mm del modelo transformado, no coordenadas del cero CNC.
use super::{
    rough_z_geometry::{LevelInputs, MaterialInput},
    rough_z_params::{RoughZCalculationInputs, RoughZParameters},
};
use crate::{
    project::{Project, operations::OperationArea, persistence::sample_identity},
    tools::{
        cam_adapter::{ResolvedCutter, resolve_cutter},
        model::ToolLibrary,
    },
};
use cam_libre_visor::{
    cam_contract::CuttingConditions,
    cam_geometry::{stl::GeometryAffine, tool_profile::CutterGeometry},
    cam_inputs::{AreaXY, Bounds, validate_clearance_mm},
};
use std::path::{Path, PathBuf};

/// Datos poseidos por el futuro trabajo CAM. La herramienta real conserva su
/// firma y perfil; LevelInputs solo recibe el cilindro nominal de planificacion.
#[derive(Debug)]
pub(super) struct RoughZPhysicalInputs {
    pub source_path: PathBuf,
    pub affine: GeometryAffine,
    pub stock: Bounds,
    pub operation: Bounds,
    pub workspace: AreaXY,
    pub obstacles: Vec<Bounds>,
    pub tool: ResolvedCutter,
    pub calculation: RoughZCalculationInputs,
    pub floor_z: f64,
    pub clearance_z: f64,
    nominal_cutter: CutterGeometry,
}

fn bounds_valid(b: Bounds) -> bool {
    (0..3).all(|i| {
        b.min[i].is_finite()
            && b.max[i].is_finite()
            && b.min[i] < b.max[i]
            && (b.max[i] - b.min[i]).is_finite()
    })
}

impl RoughZPhysicalInputs {
    /// Resolver datos del proyecto sin depender de un OperationKind aun no registrado.
    /// Esta comprobacion de la fuente no sustituye la procedencia CAM ni la
    /// comprobacion de identidad durante y despues del futuro trabajo cancelable.
    pub(super) fn resolve(
        project: &Project,
        area: OperationArea,
        source: &Path,
        library: &ToolLibrary,
        tool_id: Option<&str>,
        parameters: RoughZParameters,
        conditions: CuttingConditions,
    ) -> Result<Self, String> {
        let calculation = RoughZCalculationInputs::capture(parameters, conditions)?;
        let model = project.model.as_ref().ok_or("Falta el STL del proyecto")?;
        let stock_ref = project.stock.as_ref().ok_or("Falta configurar el bruto")?;
        stock_ref.validate().map_err(str::to_owned)?;
        let stock = Bounds {
            min: stock_ref.min,
            max: stock_ref.max().ok_or("Bruto invalido")?,
        };
        if !bounds_valid(stock) {
            return Err("Bruto Z no representable".into());
        }
        let affine = project.model_transform.affine(&model.raw_bounds)?;
        let transformed = project
            .model_transform
            .transformed_bounds(&model.raw_bounds)?;
        if transformed.min != model.bounds.min || transformed.max != model.bounds.max {
            return Err("Limites STL transformados incoherentes con el proyecto".into());
        }
        let area = area.model_bounds(project)?;
        let operation = Bounds {
            min: area.min,
            max: area.max,
        };
        if !bounds_valid(operation)
            || (0..3)
                .any(|i| operation.min[i].max(stock.min[i]) >= operation.max[i].min(stock.max[i]))
        {
            return Err("Area Z sin interseccion volumetrica con el bruto".into());
        }
        // El bruto original es una caja llena. Un techo inferior no acredita
        // que se haya retirado el material situado encima de la operacion.
        if operation.max[2] < stock.max[2] {
            return Err(
                "El techo del area Z queda bajo el bruto original; material superior no retirado"
                    .into(),
            );
        }
        let floor_z = operation.min[2].max(stock.min[2]);
        let rect = project
            .workspace
            .rectangle(stock.min, stock.max)
            .map_err(str::to_owned)?;
        let workspace = AreaXY {
            x_min: rect.min[0],
            x_max: rect.max[0],
            y_min: rect.min[1],
            y_max: rect.max[1],
        };
        workspace.validate()?;
        // Mantener exactamente la cota comun de C1. No elevarla por montaje.
        validate_clearance_mm(project.clearance_mm)?;
        let top = model.bounds.max[2].max(stock.max[2]);
        let clearance_z = top + project.clearance_mm;
        if !clearance_z.is_finite() || clearance_z <= top {
            return Err("Despeje global Z no representable".into());
        }
        let mut obstacles = Vec::new();
        obstacles
            .try_reserve(project.obstacles.iter().filter(|o| o.active).count())
            .map_err(|_| "Memoria insuficiente para montaje Z")?;
        for obstacle in project.obstacles.iter().filter(|o| o.active) {
            let (min, max) = obstacle
                .bounds(stock.min)
                .map_err(|e| format!("{}: {e}", obstacle.name))?;
            let bounds = Bounds { min, max };
            if !bounds_valid(bounds) {
                return Err(format!("Obstaculo Z no representable: {}", obstacle.name));
            }
            if bounds.max[2] >= clearance_z {
                return Err(format!(
                    "Obstaculo activo alcanza el despeje global Z: {}",
                    obstacle.name
                ));
            }
            obstacles.push(bounds);
        }
        let tool = resolve_cutter(library, tool_id, 1.0)?;
        tool.ensure_supported()?;
        let nominal_cutter = match tool.cutter {
            CutterGeometry::Flat { diameter_model }
            | CutterGeometry::BullNose { diameter_model, .. } => {
                CutterGeometry::Flat { diameter_model }
            }
            _ => return Err("Desbaste Z: solo fresa plana o toroidal".into()),
        };
        let source_path = source
            .canonicalize()
            .map_err(|e| format!("No se puede resolver el STL para Z: {e}"))?;
        let (size, triangles, _, _) = sample_identity(&source_path)?;
        if size != model.size_bytes || triangles != model.triangles {
            return Err("El STL ha cambiado desde que se importo".into());
        }
        Ok(Self {
            source_path,
            affine,
            stock,
            operation,
            workspace,
            obstacles,
            tool,
            calculation,
            floor_z,
            clearance_z,
            nominal_cutter,
        })
    }

    /// Vista prestada de entradas al nucleo. plan_layered sustituye z_mm por
    /// el primer nivel calculado; aqui se usa el fondo efectivo, no un supuesto
    /// estado ya mecanizado. No se recorta ni amplia el area configurada.
    pub(super) fn level_inputs(&self) -> LevelInputs<'_> {
        LevelInputs {
            stock: self.stock,
            operation: self.operation,
            workspace: self.workspace,
            obstacles: &self.obstacles,
            cutter: self.nominal_cutter,
            allowance_mm: self.calculation.parameters.allowance_mm,
            radial_reserve_mm: self.calculation.parameters.radial_reserve_mm,
            z_mm: self.floor_z,
            material: MaterialInput::Original,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        project::{
            model::ModelReference, model_transform::ModelTransform, obstacle::Obstacle,
            operations::AreaBounds, stock::Stock,
        },
        stl::Bounds as StlBounds,
        tools::model::{Tool, ToolGeometry, ToolKind},
    };
    use std::fs;

    struct Fixture {
        project: Project,
        library: ToolLibrary,
        id: String,
        path: PathBuf,
    }
    impl Drop for Fixture {
        fn drop(&mut self) {
            let _ = fs::remove_file(&self.path);
        }
    }
    impl Fixture {
        fn new() -> Self {
            let path =
                std::env::temp_dir().join(format!("lagucam_z_inputs_{}.stl", uuid::Uuid::new_v4()));
            let mut data = vec![0_u8; 134];
            data[80..84].copy_from_slice(&1_u32.to_le_bytes());
            // Triangulo real, con los mismos limites que ModelReference.
            let vertices = [[0.0_f32; 3], [8.0, 0.0, 2.0], [0.0, 6.0, 0.0]];
            for (i, v) in vertices.into_iter().flatten().enumerate() {
                let offset = 96 + 4 * i;
                data[offset..offset + 4].copy_from_slice(&v.to_le_bytes());
            }
            fs::write(&path, data).unwrap();
            let raw = StlBounds {
                min: [0.0; 3],
                max: [8.0, 6.0, 2.0],
            };
            let mut project = Project {
                model: Some(ModelReference {
                    name: "patron.stl".into(),
                    bounds: raw,
                    raw_bounds: raw,
                    triangles: 1,
                    size_bytes: 134,
                }),
                stock: Some(Stock {
                    min: [-1.0, -2.0, -1.0],
                    size: [10.0, 10.0, 5.0],
                    visible: true,
                }),
                clearance_mm: 10.0,
                ..Default::default()
            };
            project.workspace.margins = [2.0, 3.0, 4.0, 5.0];
            let mut library = ToolLibrary::default();
            let mut tool = Tool::blank(ToolKind::BullNose);
            tool.name = "Toroidal de prueba".into();
            tool.geometry = ToolGeometry::BullNose {
                cutting_diameter_mm: 4.0,
                corner_radius_mm: 0.5,
            };
            tool.cutting_length_mm = 15.0;
            tool.shank_diameter_mm = 4.0;
            tool.total_length_mm = 30.0;
            let id = library.add(tool).unwrap();
            Self {
                project,
                library,
                id,
                path,
            }
        }
        fn resolve(
            &self,
            area: OperationArea,
            p: RoughZParameters,
        ) -> Result<RoughZPhysicalInputs, String> {
            RoughZPhysicalInputs::resolve(
                &self.project,
                area,
                &self.path,
                &self.library,
                Some(&self.id),
                p,
                CuttingConditions {
                    feed_mm_min: Some(1000.0),
                    spindle_rpm: Some(5000.0),
                },
            )
        }
    }

    #[test]
    fn rough_z_physical_original_stock_workspace_and_nominal_tool() {
        let f = Fixture::new();
        let p = RoughZParameters {
            allowance_mm: 0.2,
            radial_reserve_mm: 0.3,
            ..Default::default()
        };
        let resolved = f.resolve(OperationArea::Stock, p).unwrap();
        let input = resolved.level_inputs();
        assert_eq!(resolved.source_path, f.path.canonicalize().unwrap());
        assert_eq!(
            resolved.affine.transform_point([1.0, 2.0, 3.0]).unwrap(),
            [1.0, 2.0, 3.0]
        );
        assert_eq!(input.stock.min, [-1.0, -2.0, -1.0]);
        assert_eq!(input.stock.max, [9.0, 8.0, 4.0]);
        assert_eq!(input.operation.min, input.stock.min);
        assert_eq!(input.operation.max, input.stock.max);
        assert_eq!(
            input.workspace,
            AreaXY {
                x_min: -3.0,
                x_max: 12.0,
                y_min: -6.0,
                y_max: 13.0
            }
        );
        assert_eq!(resolved.floor_z, -1.0);
        assert_eq!(resolved.clearance_z, 14.0);
        assert_eq!(input.z_mm, resolved.floor_z);
        assert_eq!(
            input.cutter,
            CutterGeometry::Flat {
                diameter_model: 4.0
            }
        );
        assert_eq!(
            resolved.tool.cutter,
            CutterGeometry::BullNose {
                diameter_model: 4.0,
                corner_radius_model: 0.5
            }
        );
        assert_eq!(resolved.tool.signature.tool_id, f.id);
        assert_eq!(input.allowance_mm, 0.2);
        assert_eq!(input.radial_reserve_mm, 0.3);
        assert!(matches!(input.material, MaterialInput::Original));
    }

    #[test]
    fn rough_z_physical_active_mount_not_visibility() {
        let mut f = Fixture::new();
        let mut active = Obstacle::new("Activo oculto".into());
        active.offset = [1.0, 2.0, 0.0];
        active.size = [1.0, 1.0, 2.0];
        active.visible = false;
        let mut inactive = Obstacle::new("Inactivo visible".into());
        inactive.active = false;
        inactive.size[2] = 100.0;
        f.project.obstacles = vec![active, inactive];
        let resolved = f.resolve(OperationArea::Stock, Default::default()).unwrap();
        assert_eq!(resolved.obstacles.len(), 1);
        assert_eq!(resolved.obstacles[0].min, [0.0, 0.0, -1.0]);
        assert_eq!(resolved.obstacles[0].max, [1.0, 1.0, 1.0]);
        f.project.workspace.visible = !f.project.workspace.visible;
        f.project.obstacles[0].visible = true;
        let again = f.resolve(OperationArea::Stock, Default::default()).unwrap();
        assert_eq!(again.workspace, resolved.workspace);
        assert_eq!(again.obstacles[0].min, resolved.obstacles[0].min);
        f.project.obstacles[1].active = true;
        assert!(
            f.resolve(OperationArea::Stock, Default::default())
                .unwrap_err()
                .contains("despeje global")
        );
    }

    #[test]
    fn rough_z_physical_custom_area_resolved_in_model_coordinates() {
        let mut f = Fixture::new();
        // Origen default: esquina superior del bruto; Rz=90 grados.
        f.project.origin.rotation_degrees[2] = 90.0;
        let area = OperationArea::Custom {
            bounds: AreaBounds {
                min: [1.0, -4.0, -2.0],
                max: [3.0, -1.0, 0.0],
            },
        };
        let resolved = f.resolve(area, Default::default()).unwrap();
        assert_eq!(resolved.operation.min, [0.0, -1.0, 2.0]);
        assert_eq!(resolved.operation.max, [3.0, 1.0, 4.0]);
        assert_eq!(resolved.floor_z, 2.0);
        f.project.origin.rotation_degrees[2] = 45.0;
        assert!(f.resolve(area, Default::default()).is_err());
    }

    #[test]
    fn rough_z_physical_transformed_stl_and_clearance() {
        let mut f = Fixture::new();
        f.project
            .set_model_transform(ModelTransform {
                scale_xyz: [2.0; 3],
                translation_mm: [10.0, -3.0, 5.0],
                ..Default::default()
            })
            .unwrap();
        // Bruto deliberadamente mas bajo que el modelo, para comprobar C1.
        f.project.stock.as_mut().unwrap().size[2] = 3.0;
        let resolved = f.resolve(OperationArea::Stock, Default::default()).unwrap();
        assert_eq!(
            resolved.affine.transform_point([8.0, 6.0, 2.0]).unwrap(),
            [26.0, 9.0, 9.0]
        );
        assert_eq!(resolved.stock.max[2], 8.0);
        assert_eq!(resolved.clearance_z, 19.0);
        f.project.model.as_mut().unwrap().bounds.max[2] += 1.0;
        assert!(f.resolve(OperationArea::Stock, Default::default()).is_err());
    }

    #[test]
    fn rough_z_physical_rejects_missing_inputs_and_unremoved_upper_stock() {
        let mut f = Fixture::new();
        assert!(
            f.resolve(OperationArea::Model, Default::default())
                .unwrap_err()
                .contains("material superior")
        );
        let outside = OperationArea::Custom {
            bounds: AreaBounds {
                min: [100.0, 100.0, -1.0],
                max: [101.0, 101.0, 0.0],
            },
        };
        assert!(f.resolve(outside, Default::default()).is_err());
        f.project.clearance_mm = 0.0;
        assert!(f.resolve(OperationArea::Stock, Default::default()).is_err());
        f.project.clearance_mm = 10.0;
        f.project.stock = None;
        assert!(f.resolve(OperationArea::Stock, Default::default()).is_err());
    }

    #[test]
    fn rough_z_physical_rejects_wrong_tool_previous_material_and_changed_source() {
        use super::super::rough_z_params::MaterialSource;
        let mut f = Fixture::new();
        let p = RoughZParameters {
            material: MaterialSource::PreviousActiveOperations,
            ..Default::default()
        };
        assert!(f.resolve(OperationArea::Stock, p).is_err());
        // Crear una fresa esferica nueva para respetar el tipo de la biblioteca.
        let mut ball = Tool::blank(ToolKind::BallNose);
        ball.name = "Esferica de prueba".into();
        ball.geometry = ToolGeometry::BallNose {
            cutting_diameter_mm: 4.0,
        };
        ball.cutting_length_mm = 15.0;
        ball.shank_diameter_mm = 4.0;
        ball.total_length_mm = 30.0;
        let ball_id = f.library.add(ball).unwrap();
        let original_id = std::mem::replace(&mut f.id, ball_id);
        assert!(
            f.resolve(OperationArea::Stock, Default::default())
                .unwrap_err()
                .contains("plana o toroidal")
        );
        f.id = original_id;
        let mut bytes = fs::read(&f.path).unwrap();
        bytes.push(0);
        fs::write(&f.path, bytes).unwrap();
        assert!(f.resolve(OperationArea::Stock, Default::default()).is_err());
    }
}
