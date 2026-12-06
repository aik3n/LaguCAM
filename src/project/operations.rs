//! Operaciones CAM: definiciones persistentes, independientes del visor y de OpenGL.
pub use crate::strategies::parallel::params::ParallelTestParameters;
use crate::strategies::roughing_params::RoughingParameters;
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

/// Dominio de mecanizado solicitado por la operacion, independiente del algoritmo.
/// None en XY significa extension completa segun la referencia de la estrategia.
/// None en Z significa sin limites Z explicitos, no una cota de mecanizado.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OperationArea {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub xy: Option<AreaXY>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub z: Option<AreaZ>,
}

impl OperationArea {
    pub fn validate(self) -> Result<(), String> {
        if let Some(xy) = self.xy {
            xy.validate()?;
        }
        if let Some(z) = self.z {
            z.validate()?;
        }
        Ok(())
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
    /// Las capacidades de cada motor no amplian ni ignoran silenciosamente el area.
    /// Los limites no soportados pueden guardarse, pero no calcularse.
    pub(crate) fn validate_area_for_calculation(&self, area: OperationArea) -> Result<(), String> {
        area.validate()?;
        match self {
            Self::Placeholder => Ok(()),
            Self::ParallelTest(_) => {
                if area.z.is_some() {
                    return Err("El acabado paralelo aun no admite limites Z explicitos".into());
                }
                Ok(())
            }
            Self::Roughing(_) => {
                if area.xy.is_some() {
                    return Err("El desbaste actual requiere el bruto completo en XY".into());
                }
                let z = area.z.ok_or("Define los limites Z del desbaste")?;
                if z.top_depth_mm != 0.0 {
                    return Err(
                        "El desbaste actual debe comenzar en la cara superior del bruto".into(),
                    );
                }
                Ok(())
            }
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
            area: OperationArea::default(),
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

    #[test]
    fn common_area_roundtrips_and_strategy_has_no_area() {
        let area = OperationArea {
            xy: Some(AreaXY {
                x_min: 0.,
                x_max: 10.,
                y_min: 0.,
                y_max: 20.,
            }),
            z: Some(AreaZ::default()),
        };
        let wire = serde_json::to_value(area).unwrap();
        assert_eq!(serde_json::from_value::<OperationArea>(wire).unwrap(), area);
        assert_eq!(
            serde_json::from_str::<OperationArea>("{}").unwrap(),
            OperationArea::default()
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
        ops.items[i].area = area;
        ops.items[i].kind = OperationKind::ParallelTest(Default::default());
        ops.items[i].kind = OperationKind::Roughing(Default::default());
        assert_eq!(ops.items[i].area, area);
    }

    #[test]
    fn rejects_non_finite_or_inverted_area() {
        let mut area = OperationArea {
            xy: Some(AreaXY {
                x_min: 1.,
                x_max: 0.,
                y_min: 0.,
                y_max: 1.,
            }),
            z: None,
        };
        assert!(area.validate().is_err());
        area.xy = Some(AreaXY {
            x_min: 0.,
            x_max: 1.,
            y_min: f64::NAN,
            y_max: 1.,
        });
        assert!(area.validate().is_err());
        area.xy = None;
        for z in [
            AreaZ {
                top_depth_mm: -1.,
                bottom_depth_mm: 5.,
            },
            AreaZ {
                top_depth_mm: 5.,
                bottom_depth_mm: 5.,
            },
            AreaZ {
                top_depth_mm: 0.,
                bottom_depth_mm: f64::INFINITY,
            },
        ] {
            area.z = Some(z);
            assert!(area.validate().is_err());
        }
    }

    #[test]
    fn unimplemented_area_is_not_silently_ignored() {
        let parallel = OperationKind::ParallelTest(Default::default());
        let roughing = OperationKind::Roughing(Default::default());
        let mut area = OperationArea::default();
        assert!(parallel.validate_area_for_calculation(area).is_ok());
        assert!(roughing.validate_area_for_calculation(area).is_err());
        area.z = Some(AreaZ::default());
        assert!(parallel.validate_area_for_calculation(area).is_err());
        assert!(roughing.validate_area_for_calculation(area).is_ok());
        area.z = Some(AreaZ {
            top_depth_mm: 1.,
            bottom_depth_mm: 5.,
        });
        assert!(roughing.validate_area_for_calculation(area).is_err());
        area.z = Some(AreaZ::default());
        area.xy = Some(AreaXY {
            x_min: 0.,
            x_max: 1.,
            y_min: 0.,
            y_max: 1.,
        });
        assert!(roughing.validate_area_for_calculation(area).is_err());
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
