//! Operaciones CAM: definiciones persistentes, independientes del visor y de OpenGL.
pub use crate::strategies::parallel::params::ParallelTestParameters;
use crate::strategies::roughing::params::RoughingParameters;
use crate::tools::model::ToolId;
use cam_libre_visor::cam_contract::CuttingConditions;
#[cfg(test)]
use cam_libre_visor::toolpath::RasterPattern;
use serde::{Deserialize, Serialize};
/// Region XY en coordenadas del modelo transformado (mm), no del cero CNC.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AreaXY {
    pub x_min: f64,
    pub x_max: f64,
    pub y_min: f64,
    pub y_max: f64,
}

impl AreaXY {
    pub fn validate(self) -> Result<(), String> {
        if ![self.x_min, self.x_max, self.y_min, self.y_max]
            .iter()
            .all(|v| v.is_finite())
            || self.x_min >= self.x_max
            || self.y_min >= self.y_max
        {
            return Err("Zona XY invalida: minimo inferior al maximo y valores finitos".into());
        }
        Ok(())
    }
}

/// Profundidades positivas medidas desde la cara superior del bruto.
/// Definir una cota inicial inferior no acredita material ya eliminado.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AreaZ {
    pub top_depth_mm: f64,
    pub bottom_depth_mm: f64,
}

impl Default for AreaZ {
    fn default() -> Self {
        Self {
            top_depth_mm: 0.0,
            bottom_depth_mm: 5.0,
        }
    }
}

impl AreaZ {
    pub fn validate(self) -> Result<(), String> {
        if !self.top_depth_mm.is_finite()
            || !self.bottom_depth_mm.is_finite()
            || self.top_depth_mm < 0.0
            || self.bottom_depth_mm <= self.top_depth_mm
            || self.bottom_depth_mm > 1_000_000.0
        {
            return Err(
                "Limites Z invalidos: profundidad inicial >= 0 y final mayor que inicial".into(),
            );
        }
        Ok(())
    }
}

/// Seis cotas en mm. Custom las expresa en el sistema de trabajo.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AreaBounds {
    pub min: [f64; 3],
    pub max: [f64; 3],
}
impl AreaBounds {
    fn validate(self) -> Result<(), String> {
        if !(0..3).all(|i| {
            self.min[i].is_finite()
                && self.max[i].is_finite()
                && self.min[i] < self.max[i]
                && (self.max[i] - self.min[i]).is_finite()
        }) {
            return Err("Los limites XYZ deben ser finitos y min < max".into());
        }
        Ok(())
    }
    fn project(
        self,
        mut f: impl FnMut([f64; 3]) -> Result<[f64; 3], String>,
    ) -> Result<Self, String> {
        let mut out = Self {
            min: [f64::INFINITY; 3],
            max: [f64::NEG_INFINITY; 3],
        };
        for bits in 0..8 {
            let p = f(std::array::from_fn(|i| {
                if bits & (1 << i) == 0 {
                    self.min[i]
                } else {
                    self.max[i]
                }
            }))?;
            for i in 0..3 {
                out.min[i] = out.min[i].min(p[i]);
                out.max[i] = out.max[i].max(p[i]);
            }
        }
        Ok(out)
    }
}

/// Una configuracion comun, independiente de la estrategia.
/// Legacy conserva proyectos anteriores: XY del modelo y profundidades desde el bruto.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(tag = "mode", rename_all = "snake_case", deny_unknown_fields)]
pub enum OperationArea {
    #[default]
    Stock,
    Model,
    Custom {
        bounds: AreaBounds,
    },
    Legacy {
        xy: Option<AreaXY>,
        z: Option<AreaZ>,
    },
}
impl OperationArea {
    pub fn validate(self) -> Result<(), String> {
        match self {
            Self::Custom { bounds } => bounds.validate(),
            Self::Legacy { xy, z } => {
                if let Some(xy) = xy {
                    xy.validate()?;
                }
                if let Some(z) = z {
                    z.validate()?;
                }
                Ok(())
            }
            _ => Ok(()),
        }
    }
    fn references(
        project: &super::Project,
    ) -> Result<(&super::stock::Stock, &crate::stl::Bounds), String> {
        let stock = project.stock.as_ref().ok_or("Falta el bruto")?;
        stock.validate().map_err(str::to_owned)?;
        let bounds = &project.model.as_ref().ok_or("Falta el modelo")?.bounds;
        Ok((stock, bounds))
    }
    pub(crate) fn custom_frame_supported(project: &super::Project) -> bool {
        let r = project.origin.rotation_degrees;
        r.iter().all(|a| a.is_finite())
            && r[0].rem_euclid(360.0) == 0.0
            && r[1].rem_euclid(360.0) == 0.0
            && r[2].rem_euclid(90.0) == 0.0
    }
    /// Resolver al dominio fisico del motor. No ampliar un rectangulo girado a su AABB.
    pub(crate) fn model_bounds(self, project: &super::Project) -> Result<AreaBounds, String> {
        self.validate()?;
        let (stock, model) = Self::references(project)?;
        let stock_box = AreaBounds {
            min: stock.min,
            max: stock.max().ok_or("Bruto invalido")?,
        };
        let model_box = AreaBounds {
            min: model.min,
            max: model.max,
        };
        match self {
            Self::Stock => Ok(stock_box),
            Self::Model => Ok(model_box),
            Self::Custom { bounds } => {
                if !Self::custom_frame_supported(project) {
                    return Err(
                        "El area personalizada requiere ejes alineados (Rz multiplo de 90 grados)"
                            .into(),
                    );
                }
                // Permutacion exacta de ejes: evita errores de sin/cos a 90 grados.
                let origin = project
                    .origin
                    .model_position(stock, model)
                    .map_err(str::to_owned)?;
                let quadrant = (project.origin.rotation_degrees[2].rem_euclid(360.0) / 90.0) as u8;
                bounds.project(|p| {
                    let q = match quadrant {
                        0 => p,
                        1 => [-p[1], p[0], p[2]],
                        2 => [-p[0], -p[1], p[2]],
                        _ => [p[1], -p[0], p[2]],
                    };
                    let out = std::array::from_fn(|i| origin[i] + q[i]);
                    if out.iter().all(|v| v.is_finite()) {
                        Ok(out)
                    } else {
                        Err("Area fuera del rango numerico".into())
                    }
                })
            }
            Self::Legacy { xy, z } => {
                let mut b = if z.is_some() { stock_box } else { model_box };
                if let Some(xy) = xy {
                    b.min[0] = xy.x_min;
                    b.max[0] = xy.x_max;
                    b.min[1] = xy.y_min;
                    b.max[1] = xy.y_max;
                }
                if let Some(z) = z {
                    b.min[2] = stock_box.max[2] - z.bottom_depth_mm;
                    b.max[2] = stock_box.max[2] - z.top_depth_mm;
                }
                Ok(b)
            }
        }
    }
    /// Mostrar cotas respecto al cero de trabajo. En modos automaticos son envolventes.
    pub(crate) fn work_bounds(self, project: &super::Project) -> Result<AreaBounds, String> {
        if let Self::Custom { bounds } = self {
            return Ok(bounds);
        }
        let (stock, model) = Self::references(project)?;
        let frame = super::cam_coordinates::WorkFrame::new(&project.origin, stock, model)
            .map_err(|e| e.to_string())?;
        let b = self.model_bounds(project)?;
        if Self::custom_frame_supported(project) {
            let origin = project
                .origin
                .model_position(stock, model)
                .map_err(str::to_owned)?;
            let quadrant = (project.origin.rotation_degrees[2].rem_euclid(360.0) / 90.0) as u8;
            return b.project(|p| {
                let d = [p[0] - origin[0], p[1] - origin[1], p[2] - origin[2]];
                let q = match quadrant {
                    0 => d,
                    1 => [d[1], -d[0], d[2]],
                    2 => [-d[0], -d[1], d[2]],
                    _ => [-d[1], d[0], d[2]],
                };
                if q.iter().all(|v| v.is_finite()) {
                    Ok(q)
                } else {
                    Err("Area fuera del rango numerico".into())
                }
            });
        }
        b.project(|p| frame.model_to_work(p).map_err(|e| e.to_string()))
    }
    pub(crate) fn parallel_xy(self, project: &super::Project) -> Result<Option<AreaXY>, String> {
        if matches!(self, Self::Legacy { z: Some(_), .. }) {
            return Err("El acabado paralelo aun no admite limites Z legados".into());
        }
        let b = self.model_bounds(project)?;
        let (_, model) = Self::references(project)?;
        // El acabado solo muestrea la superficie objetivo: recortar XY a su dominio.
        // No ignorar un recorte Z que el algoritmo aun no puede aplicar.
        if b.min[2] > model.min[2] || b.max[2] < model.max[2] {
            return Err("El acabado paralelo aun no admite recortar el modelo en Z".into());
        }
        if matches!(self, Self::Legacy { xy: Some(_), .. })
            && (b.min[0] < model.min[0]
                || b.max[0] > model.max[0]
                || b.min[1] < model.min[1]
                || b.max[1] > model.max[1])
        {
            return Err("La zona XY legada debe quedar dentro de los limites del STL".into());
        }
        let xy = AreaXY {
            x_min: b.min[0].max(model.min[0]),
            x_max: b.max[0].min(model.max[0]),
            y_min: b.min[1].max(model.min[1]),
            y_max: b.max[1].min(model.max[1]),
        };
        xy.validate()?;
        Ok(Some(xy))
    }
    pub(crate) fn roughing_depth(self, project: &super::Project) -> Result<f64, String> {
        if matches!(self, Self::Legacy { z: None, .. }) {
            return Err("Define el area Z del desbaste".into());
        }
        let b = self.model_bounds(project)?;
        let (stock, _) = Self::references(project)?;
        let max = stock.max().ok_or("Bruto invalido")?;
        // Las entradas siguen usando el bruto real, no un bruto ficticio recortado.
        if b.min[..2] != stock.min[..2] || b.max[..2] != max[..2] {
            return Err("El desbaste actual requiere el bruto completo en XY".into());
        }
        if b.max[2] != max[2] || b.min[2] < stock.min[2] || b.min[2] >= max[2] {
            return Err("El desbaste actual debe comenzar en la cara superior del bruto y terminar dentro de el".into());
        }
        Ok(max[2] - b.min[2])
    }
}
#[derive(Clone, Debug, PartialEq)]
pub enum OperationKind {
    Placeholder,
    ParallelTest(ParallelTestParameters),
    Roughing(RoughingParameters),
}

impl OperationKind {
    pub(crate) fn validate(&self) -> Result<(), String> {
        match self {
            Self::Placeholder => Ok(()),
            Self::ParallelTest(params) => params.validate(),
            Self::Roughing(params) => params.validate(),
        }
    }

    pub(crate) fn validate_with_clearance(&self, clearance_mm: f64) -> Result<(), String> {
        match self {
            Self::Placeholder => Ok(()),
            Self::ParallelTest(params) => params.validate_with_clearance(clearance_mm),
            Self::Roughing(params) => params.validate_with_clearance(clearance_mm),
        }
    }
    /// Los limites no soportados pueden guardarse, pero no calcularse.
    pub(crate) fn validate_area_for_calculation(
        &self,
        area: OperationArea,
        project: &super::Project,
    ) -> Result<(), String> {
        area.validate()?;
        match self {
            Self::Placeholder => Ok(()),
            Self::ParallelTest(_) => area.parallel_xy(project).map(|_| ()),
            Self::Roughing(_) => area.roughing_depth(project).map(|_| ()),
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum OperationStatus {
    NotCalculated,
    Ready,
    Error,
}

#[derive(Clone, Debug)]
pub struct Operation {
    pub name: String,
    pub active: bool,
    pub visible: bool,
    pub kind: OperationKind,
    pub area: OperationArea,
    /// Condiciones de corte por operacion, independientes de la estrategia geometrica.
    pub conditions: CuttingConditions,
    pub status: OperationStatus,
    pub tool_id: Option<ToolId>,
    /// Numero de herramienta fisico del controlador; no sustituye el UUID de biblioteca.
    pub tool_number: Option<u32>,
    pub toolpath_id: Option<u64>,
}

/// Valores iniciales del editor al seleccionar una estrategia, no de lectura de disco.
pub(crate) fn default_cutting_conditions() -> CuttingConditions {
    CuttingConditions {
        feed_mm_min: Some(1000.0),
        spindle_rpm: Some(5000.0),
    }
}

pub const MAX_NC_TOOL_NUMBER: u32 = 9999;

pub fn nc_tool_number_valid(value: Option<u32>) -> bool {
    value.is_none_or(|number| (1..=MAX_NC_TOOL_NUMBER).contains(&number))
}

#[derive(Clone, Default)]
pub struct Operations {
    pub items: Vec<Operation>,
}

/// Traduce indices cuando un elemento se mueve de `from` a `to`.
/// El resto de operaciones conserva su identidad y sus resultados calculados.
pub fn remap_index_after_move(index: usize, from: usize, to: usize) -> usize {
    if index == from {
        to
    } else if from < to && (from + 1..=to).contains(&index) {
        index - 1
    } else if to < from && (to..from).contains(&index) {
        index + 1
    } else {
        index
    }
}

impl Operations {
    pub fn move_item(&mut self, from: usize, to: usize) -> bool {
        if from >= self.items.len() || to >= self.items.len() || from == to {
            return false;
        }
        let moved = self.items.remove(from);
        self.items.insert(to, moved);
        true
    }
    /// El usuario elige la estrategia despues, desde el editor de operacion.
    pub fn add_new(&mut self) -> Result<usize, String> {
        if self.items.len() >= 32 {
            return Err("Limite temporal de 32 operaciones alcanzado".into());
        }
        let mut serial = 1usize;
        while self
            .items
            .iter()
            .any(|op| op.name == format!("Nueva operación {serial:02}"))
        {
            serial += 1;
        }
        let index = self.items.len();
        self.items.push(Operation {
            name: format!("Nueva operación {serial:02}"),
            active: true,
            visible: true,
            kind: OperationKind::Placeholder,
            area: OperationArea::default(),
            conditions: CuttingConditions::default(),
            status: OperationStatus::NotCalculated,
            tool_id: None,
            tool_number: None,
            toolpath_id: None,
        });
        Ok(index)
    }

    #[cfg(test)]
    pub fn add_parallel_test(&mut self) -> Result<usize, String> {
        // Cuota temporal: la previsualizacion almacena hasta 12.000 puntos/operacion.
        const MAX_TEST_OPERATIONS: usize = 32;
        if self
            .items
            .iter()
            .filter(|op| matches!(&op.kind, OperationKind::ParallelTest(_)))
            .count()
            >= MAX_TEST_OPERATIONS
        {
            return Err("Limite temporal de 32 operaciones TEST alcanzado".into());
        }
        let serial = 1 + self
            .items
            .iter()
            .filter(|op| matches!(&op.kind, OperationKind::ParallelTest(_)))
            .count();
        let index = self.items.len();
        self.items.push(Operation {
            name: format!("Acabado paralelo TEST {serial:02}"),
            active: true,
            visible: true,
            kind: OperationKind::ParallelTest(ParallelTestParameters::default()),
            area: OperationArea::Model,
            conditions: default_cutting_conditions(),
            status: OperationStatus::NotCalculated,
            tool_id: None,
            tool_number: None,
            toolpath_id: None,
        });
        Ok(index)
    }
}

#[cfg(test)]
mod reorder_tests {
    use super::*;

    #[test]
    fn remapping_indices_preserves_identity_both_directions() {
        assert_eq!(
            (0..4)
                .map(|i| remap_index_after_move(i, 0, 3))
                .collect::<Vec<_>>(),
            vec![3, 0, 1, 2]
        );
        assert_eq!(
            (0..4)
                .map(|i| remap_index_after_move(i, 3, 0))
                .collect::<Vec<_>>(),
            vec![1, 2, 3, 0]
        );
        assert_eq!(remap_index_after_move(2, 2, 2), 2);
    }

    #[test]
    fn operation_order_changes_without_changing_its_data() {
        let mut ops = Operations::default();
        for _ in 0..3 {
            ops.add_new().unwrap();
        }
        ops.items[0].name = "Desbaste".into();
        ops.items[1].name = "Semiacabado".into();
        ops.items[2].name = "Acabado".into();
        ops.items[0].active = false;
        assert!(ops.move_item(0, 2));
        assert_eq!(
            ops.items
                .iter()
                .map(|op| op.name.as_str())
                .collect::<Vec<_>>(),
            vec!["Semiacabado", "Acabado", "Desbaste"]
        );
        assert!(!ops.items[2].active);
        assert!(!ops.move_item(1, 1));
        assert!(!ops.move_item(10, 1));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn parallel_parameters_default_and_invalid_values() {
        assert!(ParallelTestParameters::default().validate().is_ok());
        let mut p = ParallelTestParameters {
            stepover: f64::NAN,
            ..Default::default()
        };
        assert!(p.validate().is_err());
        p.stepover = 2.0;
        p.diameter = 0.0;
        assert!(p.validate().is_err());
    }
    #[test]
    fn creating_operations_gives_independent_parameters() {
        let mut operations = Operations::default();
        let a = operations.add_parallel_test().unwrap();
        let b = operations.add_parallel_test().unwrap();
        if let OperationKind::ParallelTest(ref mut p) = operations.items[a].kind {
            p.stepover = 1.0;
        }
        if let OperationKind::ParallelTest(p) = &operations.items[b].kind {
            assert_eq!(p.stepover, 10.0);
        } else {
            panic!("La segunda operacion no es paralelo TEST");
        }
    }
}

#[cfg(test)]
mod operation_area_tests {
    use super::*;
    use crate::{
        project::{Project, model::ModelReference, stock::Stock},
        stl::Bounds,
    };

    fn fixture() -> Project {
        let bounds = Bounds {
            min: [10., 20., 30.],
            max: [110., 70., 50.],
        };
        Project {
            model: Some(ModelReference {
                name: "test.stl".into(),
                bounds,
                raw_bounds: bounds,
                triangles: 1,
                size_bytes: 134,
            }),
            stock: Some(Stock::from_bounds(&bounds)),
            ..Default::default()
        }
    }

    #[test]
    fn common_area_roundtrips_and_strategy_has_no_area() {
        let area = OperationArea::Custom {
            bounds: AreaBounds {
                min: [-3., 0., -15.],
                max: [10., 20., 0.],
            },
        };
        assert_eq!(
            serde_json::from_value::<OperationArea>(serde_json::to_value(area).unwrap()).unwrap(),
            area
        );
        assert_eq!(OperationArea::default(), OperationArea::Stock);
        assert!(area.validate().is_ok());
        assert!(
            OperationArea::Custom {
                bounds: AreaBounds {
                    min: [0., 0., 0.],
                    max: [1., 1., 0.]
                }
            }
            .validate()
            .is_err()
        );
        assert!(
            OperationArea::Custom {
                bounds: AreaBounds {
                    min: [0., f64::NAN, 0.],
                    max: [1., 1., 1.]
                }
            }
            .validate()
            .is_err()
        );
        assert!(
            serde_json::to_value(ParallelTestParameters::default())
                .unwrap()
                .get("area_xy")
                .is_none()
        );
        assert!(
            serde_json::to_value(RoughingParameters::default())
                .unwrap()
                .get("depth_mm")
                .is_none()
        );
        let mut ops = Operations::default();
        let i = ops.add_new().unwrap();
        assert_eq!(ops.items[i].area, OperationArea::Stock);
        ops.items[i].area = area;
        ops.items[i].kind = OperationKind::ParallelTest(Default::default());
        ops.items[i].kind = OperationKind::Roughing(Default::default());
        assert_eq!(ops.items[i].area, area);
    }

    #[test]
    fn coordinates_follow_work_origin_and_orthogonal_rotation() {
        let mut project = fixture();
        let stock = OperationArea::Stock;
        let bounds = stock.work_bounds(&project).unwrap();
        assert_eq!(
            bounds,
            AreaBounds {
                min: [0., 0., -20.],
                max: [100., 50., 0.]
            }
        );
        let custom = OperationArea::Custom { bounds };
        assert_eq!(
            custom.model_bounds(&project).unwrap(),
            stock.model_bounds(&project).unwrap()
        );
        project.origin.offset = [5., 10., 2.];
        assert_eq!(
            stock.work_bounds(&project).unwrap(),
            AreaBounds {
                min: [-5., -10., -22.],
                max: [95., 40., -2.]
            }
        );
        assert_ne!(
            custom.model_bounds(&project).unwrap(),
            stock.model_bounds(&project).unwrap()
        );
        project.origin.offset = [0.; 3];
        project.origin.rotation_degrees[2] = 90.;
        let rotated = stock.work_bounds(&project).unwrap();
        assert_eq!(
            rotated,
            AreaBounds {
                min: [0., -100., -20.],
                max: [50., 0., 0.]
            }
        );
        assert_eq!(
            (OperationArea::Custom { bounds: rotated })
                .model_bounds(&project)
                .unwrap(),
            stock.model_bounds(&project).unwrap()
        );
        project.origin.rotation_degrees[2] = 30.;
        assert!(stock.work_bounds(&project).is_ok());
        assert!(custom.model_bounds(&project).is_err());
    }

    #[test]
    fn unsupported_limits_are_not_silently_ignored() {
        let project = fixture();
        let stock = OperationArea::Stock;
        let parallel = OperationKind::ParallelTest(Default::default());
        let roughing = OperationKind::Roughing(Default::default());
        assert!(
            parallel
                .validate_area_for_calculation(stock, &project)
                .is_ok()
        );
        assert!(
            roughing
                .validate_area_for_calculation(stock, &project)
                .is_ok()
        );
        assert_eq!(stock.roughing_depth(&project).unwrap(), 20.);
        let area = OperationArea::Custom {
            bounds: AreaBounds {
                min: [0., 0., -6.],
                max: [100., 50., 0.],
            },
        };
        assert_eq!(area.roughing_depth(&project).unwrap(), 6.);
        assert!(
            parallel
                .validate_area_for_calculation(area, &project)
                .is_err()
        );
        let partial = OperationArea::Custom {
            bounds: AreaBounds {
                min: [0., 0., -20.],
                max: [20., 50., 0.],
            },
        };
        assert!(
            parallel
                .validate_area_for_calculation(partial, &project)
                .is_ok()
        );
        assert!(
            roughing
                .validate_area_for_calculation(partial, &project)
                .is_err()
        );
        let lower_start = OperationArea::Custom {
            bounds: AreaBounds {
                min: [0., 0., -20.],
                max: [100., 50., -1.],
            },
        };
        assert!(
            roughing
                .validate_area_for_calculation(lower_start, &project)
                .is_err()
        );
        let legacy = OperationArea::Legacy {
            xy: None,
            z: Some(AreaZ {
                top_depth_mm: 0.,
                bottom_depth_mm: 7.,
            }),
        };
        assert_eq!(legacy.roughing_depth(&project).unwrap(), 7.);
    }
}

#[cfg(test)]
mod new_operation_workflow_tests {
    use super::*;

    #[test]
    fn new_operations_start_without_strategy_and_keep_independent_state() {
        let mut operations = Operations::default();
        let a = operations.add_new().unwrap();
        let b = operations.add_new().unwrap();
        assert_eq!(operations.items[a].name, "Nueva operación 01");
        assert_eq!(operations.items[b].name, "Nueva operación 02");
        assert!(matches!(
            operations.items[a].kind,
            OperationKind::Placeholder
        ));
        assert!(matches!(
            operations.items[b].kind,
            OperationKind::Placeholder
        ));
        operations.items[a].kind = OperationKind::ParallelTest(ParallelTestParameters::default());
        assert!(matches!(
            operations.items[b].kind,
            OperationKind::Placeholder
        ));
    }
}

#[cfg(test)]
mod allowance_tests {
    use super::*;

    #[test]
    fn legacy_json_defaults_to_zero_and_zero_keeps_old_shape() {
        let json = r#"{"diameter":4.0,"stepover":10.0,"longitudinal":2.0,"along_x":true}"#;
        let restored: ParallelTestParameters = serde_json::from_str(json).unwrap();
        assert_eq!(restored.allowance_mm, 0.0);
        assert_eq!(restored.validate(), Ok(()));
        let saved = serde_json::to_value(restored).unwrap();
        assert!(saved.get("allowance_mm").is_none());
    }

    #[test]
    fn allowance_is_independent_and_survives_serialization() {
        let mut roughing = ParallelTestParameters::default();
        let finishing = ParallelTestParameters::default();
        roughing.allowance_mm = 3.25;
        let json = serde_json::to_string(&roughing).unwrap();
        assert_eq!(
            serde_json::from_str::<ParallelTestParameters>(&json).unwrap(),
            roughing
        );
        assert_eq!(finishing.allowance_mm, 0.0);
        assert_eq!(roughing.validate(), Ok(()));
    }

    #[test]
    fn invalid_allowances_are_rejected() {
        for bad in [
            -1.0,
            f64::NAN,
            f64::INFINITY,
            f64::NEG_INFINITY,
            1_000_001.0,
        ] {
            let p = ParallelTestParameters {
                allowance_mm: bad,
                ..Default::default()
            };
            assert!(p.validate().is_err(), "Invalid allowance accepted: {bad:?}");
        }
        let p = ParallelTestParameters {
            allowance_mm: 1_000_000.0,
            ..Default::default()
        };
        assert!(p.validate().is_ok());
    }
}

#[cfg(test)]
mod pass_pattern_tests {
    use super::*;

    #[test]
    fn old_projects_default_to_unidirectional_without_schema_change() {
        let params = ParallelTestParameters::default();
        let old_json = serde_json::to_value(params).unwrap();
        assert!(old_json.get("pass_pattern").is_none());
        let restored: ParallelTestParameters = serde_json::from_value(old_json).unwrap();
        assert_eq!(restored.pass_pattern, RasterPattern::Unidirectional);
    }

    #[test]
    fn zigzag_serializes_roundtrips_and_changes_strategy_identity() {
        let baseline = ParallelTestParameters::default();
        let mut zigzag = baseline;
        zigzag.pass_pattern = RasterPattern::Zigzag;
        assert_ne!(zigzag, baseline);
        assert_ne!(
            OperationKind::ParallelTest(zigzag),
            OperationKind::ParallelTest(baseline)
        );
        assert_eq!(zigzag.validate(), Ok(()));
        let json = serde_json::to_value(zigzag).unwrap();
        assert_eq!(json["pass_pattern"].as_str(), Some("zigzag"));
        let restored: ParallelTestParameters = serde_json::from_value(json).unwrap();
        assert_eq!(restored.pass_pattern, RasterPattern::Zigzag);
    }

    #[test]
    fn rejects_unknown_pass_pattern_without_silent_fallback() {
        let mut json = serde_json::to_value(ParallelTestParameters::default()).unwrap();
        json["pass_pattern"] = serde_json::json!("unknown");
        assert!(serde_json::from_value::<ParallelTestParameters>(json).is_err());
    }
}

#[cfg(test)]
mod cutting_conditions_tests {
    use super::*;

    #[test]
    fn operations_have_independent_conditions_and_equal_geometry() {
        let mut operations = Operations::default();
        let a = operations.add_parallel_test().unwrap();
        let b = operations.add_parallel_test().unwrap();
        operations.items[a].conditions.feed_mm_min = Some(1200.25);
        operations.items[a].conditions.spindle_rpm = Some(14000.5);
        assert_eq!(operations.items[b].conditions, default_cutting_conditions());
        assert_eq!(operations.items[a].kind, operations.items[b].kind);
        assert_ne!(
            operations.items[a].conditions,
            operations.items[b].conditions
        );
        let placeholder = operations.add_new().unwrap();
        assert_eq!(
            operations.items[placeholder].conditions,
            CuttingConditions::default()
        );
    }

    #[test]
    fn configured_invalid_feed_and_spindle_are_rejected() {
        for value in [0.0, -10.0, f64::NAN, f64::INFINITY, 1_000_001.0] {
            assert!(
                CuttingConditions {
                    feed_mm_min: Some(value),
                    spindle_rpm: None
                }
                .validate_optional()
                .is_err()
            );
            assert!(
                CuttingConditions {
                    feed_mm_min: None,
                    spindle_rpm: Some(value)
                }
                .validate_optional()
                .is_err()
            );
        }
    }
}

#[cfg(test)]
mod motion_height_tests {
    use super::*;

    #[test]
    fn legacy_json_uses_defaults_without_changing_old_json_shape() {
        let defaults = ParallelTestParameters::default();
        assert_eq!(defaults.approach_mm, 2.0);
        let json = serde_json::to_value(defaults).unwrap();
        assert!(json.get("clearance_mm").is_none());
        assert!(json.get("approach_mm").is_none());
        let restored: ParallelTestParameters = serde_json::from_value(json).unwrap();
        assert_eq!(restored, defaults);
    }

    #[test]
    fn serializes_only_approach_and_validates_against_global_clearance() {
        let params = ParallelTestParameters {
            approach_mm: 3.5,
            ..Default::default()
        };
        let json = serde_json::to_value(params).unwrap();
        assert!(json.get("clearance_mm").is_none());
        assert!(params.validate_with_clearance(17.0).is_ok());
        assert_eq!(json["approach_mm"].as_f64(), Some(3.5));
        let restored: ParallelTestParameters = serde_json::from_value(json).unwrap();
        assert_eq!(restored, params);
        for (approach, clearance) in [
            (0.0, 10.0),
            (-1.0, 10.0),
            (5.0, 5.0),
            (10.0, 3.0),
            (f64::NAN, 10.0),
            (2.0, f64::INFINITY),
            (2.0, 1_000_001.0),
        ] {
            let candidate = ParallelTestParameters {
                approach_mm: approach,
                ..Default::default()
            };
            assert!(candidate.validate_with_clearance(clearance).is_err());
        }
    }
}

impl Operations {
    pub(crate) fn information(&self, clearance_mm: f64, length: &dyn Fn(f64) -> String) -> String {
        let active = self.items.iter().filter(|op| op.active).count();
        let ready = self
            .items
            .iter()
            .filter(|op| op.status == OperationStatus::Ready)
            .count();
        let errors = self
            .items
            .iter()
            .filter(|op| op.status == OperationStatus::Error)
            .count();
        format!(
            "Operaciones: {}\nActivas: {active}\nCalculadas: {ready}\nCon error: {errors}\nZ de seguridad global (despeje): {}",
            self.items.len(),
            length(clearance_mm)
        )
    }
}

impl Operation {
    pub(crate) fn information(
        &self,
        project: &super::Project,
        length: &dyn Fn(f64) -> String,
    ) -> String {
        use std::fmt::Write as _;
        let number = self
            .tool_number
            .map_or_else(|| "Sin asignar".to_owned(), |n| format!("T{n}"));
        let state = match self.status {
            OperationStatus::NotCalculated => "Pendiente de calcular",
            OperationStatus::Ready => "Calculada (vista previa)",
            OperationStatus::Error => "Error de cálculo",
        };
        let mut text = format!(
            "Nombre: {}\nActiva: {}\nVisible: {}\nEstado: {state}\nNúmero CNC: {number}\n",
            self.name,
            if self.active { "Sí" } else { "No" },
            if self.visible { "Sí" } else { "No" }
        );
        if let Some(feed) = self.conditions.feed_mm_min {
            let _ = writeln!(text, "Avance: {}/min", length(feed));
        }
        if let Some(rpm) = self.conditions.spindle_rpm {
            let _ = writeln!(text, "Husillo: {rpm} rpm");
        }
        text.push_str("\n");
        // Adaptador transitorio de los parámetros que ya presentaba Propiedades.
        // La estrategia podrá proporcionar su propio texto sin modificar la ventana.
        match &self.kind {
            OperationKind::Placeholder => {
                text.push_str("Sin estrategia. Doble clic para seleccionar una.\n")
            }
            OperationKind::ParallelTest(p) => {
                let _ = writeln!(
                    text,
                    "Estrategia: Acabado paralelo\nPaso lateral: {}\nResolución: {}\nDirección: {}",
                    length(p.stepover),
                    length(p.longitudinal),
                    if p.along_x { "X" } else { "Y" }
                );
            }
            OperationKind::Roughing(p) => {
                let _ = writeln!(
                    text,
                    "Estrategia: Desbaste por niveles Z\nPaso lateral: {}\nPaso longitudinal: {}\nProfundidad por capa: {}",
                    length(p.stepover),
                    length(p.longitudinal),
                    length(p.stepdown)
                );
                if let Ok(b) = self.area.work_bounds(project) {
                    let _ = writeln!(
                        text,
                        "Profundidad total del área: {}",
                        length(b.max[2] - b.min[2])
                    );
                }
                if p.algorithm.is_legacy() {
                    let _ = writeln!(text, "Dirección: {}", if p.along_x { "X" } else { "Y" });
                }
            }
        }
        text
    }
}
