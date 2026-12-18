//! Adaptador de material CAM: captura el prefijo activo anterior y vigente.
//! No consulta el NC ni los detalles internos de ninguna estrategia.
use crate::{
    cam_results::{CamResult, CamResults},
    project::{Project, model_transform::ModelTransform},
    tools::{
        cam_adapter::{ToolSignature, resolve_cutter},
        model::ToolLibrary,
    },
};
use cam_libre_visor::{
    cam_material::{CamMaterial, MaterialLimits, MaterialPass},
    material_geometry::{CutterShape, CutterSpec, StockBox},
};
use std::sync::{Arc, atomic::AtomicBool};

#[derive(Clone, Debug, PartialEq, Eq)]
struct PassIdentity {
    geometry_id: u64,
    tool: ToolSignature,
}

struct CapturedPass {
    identity: PassIdentity,
    cutter: CutterSpec,
    outcome: Arc<CamResult>,
}

/// El orden de los identificadores, no los indices temporales, define el prefijo.
/// Las trayectorias se comparten por Arc; no se copian sus vectores de movimientos.
/// Una revision de F/S que no cambie la geometria no cambia su identidad CAM.
pub(crate) struct CamMaterialPrefix {
    model_session: u64,
    transform: ModelTransform,
    model_min: [f64; 3],
    model_max: [f64; 3],
    stock: StockBox,
    cells: [usize; 2],
    geometry_step_mm: Option<f64>,
    passes: Vec<CapturedPass>,
}

fn stock_box(project: &Project) -> Result<StockBox, String> {
    let stock = project.stock.as_ref().ok_or("Falta el bruto CAM")?;
    stock.validate().map_err(str::to_owned)?;
    let result = StockBox {
        min_mm: stock.min,
        size_mm: stock.size,
    };
    result.validate()?;
    Ok(result)
}

impl CamMaterialPrefix {
    /// Captura sin barrer material; el calculo pesado se realiza aparte.
    /// Rechaza un predecesor activo sin resultado completo o vigente.
    pub(crate) fn capture(
        project: &Project,
        target: usize,
        results: &CamResults,
        library: &ToolLibrary,
        geometry_step_mm: Option<f64>,
        cells: [usize; 2],
    ) -> Result<Self, String> {
        let predecessors = project
            .operations
            .items
            .get(..target)
            .filter(|_| target < project.operations.items.len())
            .ok_or("Operacion de destino CAM inexistente")?;
        let model = project.model.as_ref().ok_or("Falta el modelo CAM")?;
        let stock = stock_box(project)?;
        if cells.contains(&0) || cells[0].checked_mul(cells[1]).is_none() {
            return Err("Dimensiones de material CAM invalidas".into());
        }
        let mut passes = Vec::new();
        passes
            .try_reserve_exact(predecessors.len())
            .map_err(|_| "Memoria insuficiente para prefijo CAM")?;
        for (index, op) in predecessors.iter().enumerate().filter(|(_, op)| op.active) {
            let error = |detail: &str| format!("Material CAM previo: {}: {detail}", op.name);
            let (geometry_id, outcome, stamp) = results
                .material_input(index)
                .ok_or_else(|| error("resultado CAM completo no disponible"))?;
            if !stamp.is_current(project, index, library, geometry_step_mm)
                || !stamp.source_samples_current()
            {
                return Err(error("resultado CAM anterior no vigente"));
            }
            let resolved =
                resolve_cutter(library, op.tool_id.as_deref(), 1.0).map_err(|e| error(&e))?;
            if &resolved.signature != stamp.tool_signature() {
                return Err(error("herramienta CAM anterior cambiada"));
            }
            let tool = library
                .get(&resolved.signature.tool_id)
                .ok_or_else(|| error("herramienta CAM anterior no disponible"))?;
            let cutter = CutterSpec {
                shape: CutterShape::Profile(resolved.cutter),
                diameter_mm: resolved.diameter_model(),
                cutting_length_mm: tool.cutting_length_mm,
            };
            cutter.validate().map_err(|e| error(&e))?;
            passes.push(CapturedPass {
                identity: PassIdentity {
                    geometry_id,
                    tool: resolved.signature,
                },
                cutter,
                outcome,
            });
        }
        Ok(Self {
            model_session: project.model_session,
            transform: project.model_transform,
            model_min: model.bounds.min,
            model_max: model.bounds.max,
            stock,
            cells,
            geometry_step_mm,
            passes,
        })
    }

    /// Comprobacion sin barrido ni lectura del contenido STL. El consumidor
    /// debe conservar tambien su propia procedencia y comprobarla al publicar.
    pub(crate) fn is_current(
        &self,
        project: &Project,
        target: usize,
        results: &CamResults,
        library: &ToolLibrary,
        geometry_step_mm: Option<f64>,
        cells: [usize; 2],
    ) -> bool {
        let Some(model) = project.model.as_ref() else {
            return false;
        };
        if target >= project.operations.items.len()
            || self.model_session != project.model_session
            || self.transform != project.model_transform
            || self.model_min != model.bounds.min
            || self.model_max != model.bounds.max
            || stock_box(project).ok() != Some(self.stock)
            || self.cells != cells
            || self.geometry_step_mm != geometry_step_mm
        {
            return false;
        }
        let mut captured = self.passes.iter();
        for (index, _) in project.operations.items[..target]
            .iter()
            .enumerate()
            .filter(|(_, op)| op.active)
        {
            let Some(pass) = captured.next() else {
                return false;
            };
            let Some((id, _, stamp)) = results.material_input(index) else {
                return false;
            };
            if id != pass.identity.geometry_id
                || stamp.tool_signature() != &pass.identity.tool
                || !stamp.is_current(project, index, library, geometry_step_mm)
            {
                return false;
            }
        }
        captured.next().is_none()
    }

    /// Solo consume la instantanea inmutable. Un error o cancelacion no publica
    /// nada. Sin predecesores se obtiene el bruto original en la rejilla pedida.
    pub(crate) fn calculate(
        &self,
        limits: MaterialLimits,
        cancel: &AtomicBool,
    ) -> Result<CamMaterial, String> {
        let mut inputs = Vec::new();
        inputs
            .try_reserve_exact(self.passes.len())
            .map_err(|_| "Memoria insuficiente para entradas de material CAM")?;
        for pass in &self.passes {
            inputs.push(MaterialPass {
                cutter: pass.cutter,
                movements: &pass.outcome.linked.moves,
            });
        }
        CamMaterial::calculate(self.stock, self.cells, &inputs, limits, cancel)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        cam_results::NcExportPolicy,
        project::{cam_provenance::CamProvenance, model::ModelReference, stock::Stock},
        stl::Bounds,
        strategies::{StrategyResultDetails, parallel::result::ParallelResultDetails},
        tools::model::{Tool, ToolGeometry, ToolKind},
    };
    use cam_libre_visor::{
        toolpath_links::{PlannedMove, PlannedMoveKind, PlannedToolpath},
        toolpath_validation::ValidationReport,
    };
    use std::{fs, path::PathBuf};

    const CELLS: [usize; 2] = [8, 8];
    struct Fixture {
        project: Project,
        library: ToolLibrary,
        path: PathBuf,
        results: CamResults,
    }
    impl Drop for Fixture {
        fn drop(&mut self) {
            let _ = fs::remove_file(&self.path);
        }
    }
    impl Fixture {
        fn new() -> Self {
            let path = std::env::temp_dir().join(format!(
                "lagucam-material-prefix-{}.stl",
                uuid::Uuid::new_v4()
            ));
            let mut stl = vec![0u8; 134];
            stl[80..84].copy_from_slice(&1u32.to_le_bytes());
            fs::write(&path, stl).unwrap();
            let bounds = Bounds {
                min: [0.0; 3],
                max: [4.0, 4.0, 10.0],
            };
            let mut project = Project {
                model: Some(ModelReference {
                    name: "test.stl".into(),
                    bounds,
                    raw_bounds: bounds,
                    triangles: 1,
                    size_bytes: 134,
                }),
                stock: Some(Stock::from_bounds(&bounds)),
                ..Default::default()
            };
            let mut library = ToolLibrary::default();
            let mut tool = Tool::blank(ToolKind::Flat);
            tool.name = "Fresa plana".into();
            tool.geometry = ToolGeometry::Flat {
                cutting_diameter_mm: 2.0,
            };
            tool.cutting_length_mm = 20.0;
            tool.shank_diameter_mm = 2.0;
            tool.total_length_mm = 30.0;
            let id = library.add(tool).unwrap();
            for _ in 0..4 {
                let i = project.operations.add_parallel_test().unwrap();
                project.operations.items[i].tool_id = Some(id.clone());
            }
            Self {
                project,
                library,
                path,
                results: CamResults::default(),
            }
        }
        fn publish(&mut self, i: usize, z: f64, policy: NcExportPolicy) {
            let op = &self.project.operations.items[i];
            let signature = resolve_cutter(&self.library, op.tool_id.as_deref(), 1.0)
                .unwrap()
                .signature;
            let stamp =
                CamProvenance::capture(&self.project, i, &self.path, signature, None).unwrap();
            let movement = |kind, from, to| PlannedMove {
                kind,
                from,
                to,
                pass_index: 0,
                feed_mm_min: None,
                stop_after: false,
            };
            let linked = PlannedToolpath {
                moves: vec![
                    movement(PlannedMoveKind::Approach, [0.5, 0.5, 20.0], [0.5, 0.5, z]),
                    movement(PlannedMoveKind::Cutting, [0.5, 0.5, z], [3.5, 0.5, z]),
                    movement(PlannedMoveKind::Retract, [3.5, 0.5, z], [3.5, 0.5, 20.0]),
                ],
                reference_z: 10.0,
                approach_z: 12.0,
                clearance_z: 20.0,
            };
            // Doble de resultado ya validado: estas pruebas verifican la
            // procedencia y el adaptador, no el algoritmo de trayectorias.
            self.results.publish(
                i,
                CamResult {
                    linked,
                    validation: ValidationReport {
                        checked_moves: 3,
                        cutting_moves: 1,
                        ..Default::default()
                    },
                    conditions: op.conditions,
                    export_policy: policy,
                    details: StrategyResultDetails::Parallel(ParallelResultDetails {
                        calculation_report: None,
                        toolpath: Default::default(),
                        contacts: 2,
                        lines_count: 1,
                        samples_per_line: 2,
                    }),
                },
                stamp,
            );
        }
        fn capture(&self, target: usize) -> Result<CamMaterialPrefix, String> {
            CamMaterialPrefix::capture(
                &self.project,
                target,
                &self.results,
                &self.library,
                None,
                CELLS,
            )
        }
        fn current(&self, prefix: &CamMaterialPrefix, target: usize) -> bool {
            prefix.is_current(
                &self.project,
                target,
                &self.results,
                &self.library,
                None,
                CELLS,
            )
        }
    }
    fn limits() -> MaterialLimits {
        MaterialLimits {
            max_height_bytes: 4096,
            max_cell_visits: 4096,
        }
    }

    #[test]
    fn prefix_without_predecessors_is_original_stock() {
        let f = Fixture::new();
        let p = f.capture(0).unwrap();
        assert!(p.passes.is_empty());
        assert!(f.current(&p, 0));
        let material = p.calculate(limits(), &AtomicBool::new(false)).unwrap();
        assert!(material.upper_z().iter().all(|&h| h == 10.0));
        assert!(f.capture(4).is_err());
    }

    #[test]
    fn active_hidden_predecessor_required_but_inactive_is_ignored() {
        let mut f = Fixture::new();
        f.project.operations.items[0].visible = false;
        f.project.operations.items[1].active = false;
        assert!(f.capture(2).is_err());
        f.publish(0, 5.0, NcExportPolicy::SimulationOnly);
        let p = f.capture(2).unwrap();
        assert_eq!(p.passes.len(), 1);
        assert!(f.current(&p, 2));
        let m = p.calculate(limits(), &AtomicBool::new(false)).unwrap();
        assert!(m.upper_z().iter().any(|&h| h < 6.0));
        f.project.operations.items[0].visible = true;
        assert!(f.current(&p, 2));
        f.project.operations.items[1].active = true;
        assert!(!f.current(&p, 2));
        assert!(f.capture(2).is_err());
    }

    #[test]
    fn ordered_geometry_identity_tracks_reorder_replacement_and_removal() {
        let mut f = Fixture::new();
        f.publish(0, 7.0, NcExportPolicy::Allowed);
        f.publish(1, 4.0, NcExportPolicy::Allowed);
        let p = f.capture(2).unwrap();
        assert_eq!(p.passes.len(), 2);
        assert!(f.current(&p, 2));
        f.publish(3, 2.0, NcExportPolicy::Allowed);
        assert!(f.current(&p, 2));
        assert!(f.project.operations.move_item(0, 1));
        f.results.operation_moved(0, 1);
        assert!(!f.current(&p, 2));
        let reordered = f.capture(2).unwrap();
        assert_eq!(p.passes[0].identity, reordered.passes[1].identity);
        f.publish(0, 3.0, NcExportPolicy::Allowed);
        assert!(!f.current(&reordered, 2));
        let replaced = f.capture(2).unwrap();
        f.results.remove(&1);
        assert!(!f.current(&replaced, 2));
        assert!(f.capture(2).is_err());
    }

    #[test]
    fn source_geometry_changes_invalidate_but_nc_only_conditions_do_not() {
        let mut f = Fixture::new();
        f.publish(0, 5.0, NcExportPolicy::Allowed);
        let p = f.capture(1).unwrap();
        f.project.operations.items[0].conditions.spindle_rpm = Some(6500.0);
        f.results
            .update_conditions(0, f.project.operations.items[0].conditions);
        assert!(f.current(&p, 1));
        assert!(!p.is_current(&f.project, 1, &f.results, &f.library, None, [4, 4]));
        f.project.workspace.margins[0] += 1.0;
        assert!(!f.current(&p, 1));
        assert!(f.capture(1).is_err());
    }

    #[test]
    fn captured_state_is_immutable_and_cancelable() {
        let mut f = Fixture::new();
        f.publish(0, 5.0, NcExportPolicy::Allowed);
        let p = f.capture(1).unwrap();
        let before = p.calculate(limits(), &AtomicBool::new(false)).unwrap();
        f.results.clear();
        assert!(!f.current(&p, 1));
        let after = p.calculate(limits(), &AtomicBool::new(false)).unwrap();
        assert_eq!(before.upper_z(), after.upper_z());
        assert!(p.calculate(limits(), &AtomicBool::new(true)).is_err());
    }
}
