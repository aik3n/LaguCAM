//! Persistencia de una operacion CAM: datos comunes y despacho tipado de estrategia.
//! El formato JSON v3 se mantiene; el proyecto no conoce los detalles de cada conversion.
use super::operations::{
    AreaXY, AreaZ, Operation, OperationArea, OperationKind, OperationStatus, nc_tool_number_valid,
};
use crate::strategies::{
    adaptive_params::AdaptiveParameters, parallel::params::SavedParallelParameters,
    rough_z_params::RoughZParameters,
    rough_3d_params::Rough3DParameters,
};
use crate::tools::model::{ToolId, validate_tool_id};
use cam_libre_visor::cam_contract::CuttingConditions;
use serde::{Deserialize, Serialize};

fn operation_active_default() -> bool {
    true
}

fn operation_active_is_default(value: &bool) -> bool {
    *value
}

/// Compatibilidad con el area comun de v0.1.192, sin un modo explicito.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LegacyArea {
    #[serde(default)]
    xy: Option<AreaXY>,
    #[serde(default)]
    z: Option<AreaZ>,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum SavedArea {
    Current(OperationArea),
    Legacy(LegacyArea),
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SavedOperation {
    pub name: String,
    #[serde(
        default = "operation_active_default",
        skip_serializing_if = "operation_active_is_default"
    )]
    pub active: bool,
    #[serde(
        default = "operation_active_default",
        skip_serializing_if = "operation_active_is_default"
    )]
    pub visible: bool,
    pub kind: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub area: Option<SavedArea>,
    pub status: String,
    pub tool_id: Option<ToolId>,
    /// Numero de herramienta CNC por operacion, sin asociacion automatica a biblioteca.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_number: Option<u32>,
    pub toolpath_id: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub parallel_test: Option<SavedParallelParameters>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub adaptive: Option<SavedAdaptiveParameters>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rough_3d: Option<SavedRough3DParameters>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rough_z_layered: Option<SavedRoughZParameters>,
}

/// Nuevo tipo de disco v3, distinto de las estrategias retiradas.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SavedRoughZParameters {
    pub parameters: RoughZParameters,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cutting_feed_mm_min: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spindle_rpm: Option<f64>,
}

impl SavedRoughZParameters {
    fn from_parts(parameters: RoughZParameters, conditions: CuttingConditions) -> Self {
        Self {
            parameters,
            cutting_feed_mm_min: conditions.feed_mm_min,
            spindle_rpm: conditions.spindle_rpm,
        }
    }
    fn conditions(self) -> CuttingConditions {
        CuttingConditions {
            feed_mm_min: self.cutting_feed_mm_min,
            spindle_rpm: self.spindle_rpm,
        }
    }
}

/// Nuevo tipo de disco v3, distinto de las estrategias retiradas.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SavedAdaptiveParameters {
    pub parameters: AdaptiveParameters,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cutting_feed_mm_min: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spindle_rpm: Option<f64>,
}

impl SavedAdaptiveParameters {
    fn from_parts(parameters: AdaptiveParameters, conditions: CuttingConditions) -> Self {
        Self {
            parameters,
            cutting_feed_mm_min: conditions.feed_mm_min,
            spindle_rpm: conditions.spindle_rpm,
        }
    }
    fn conditions(self) -> CuttingConditions {
        CuttingConditions {
            feed_mm_min: self.cutting_feed_mm_min,
            spindle_rpm: self.spindle_rpm,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SavedRough3DParameters {
    pub parameters: Rough3DParameters,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cutting_feed_mm_min: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spindle_rpm: Option<f64>,
}
impl SavedRough3DParameters {
    fn from_parts(parameters: Rough3DParameters, conditions: CuttingConditions) -> Self {
        Self { parameters, cutting_feed_mm_min: conditions.feed_mm_min, spindle_rpm: conditions.spindle_rpm }
    }
    fn conditions(self) -> CuttingConditions {
        CuttingConditions {feed_mm_min:self.cutting_feed_mm_min, spindle_rpm:self.spindle_rpm}
    }
}

impl SavedOperation {
    pub(super) fn capture(op: &Operation) -> Self {
        let (kind, parallel_test, rough_z_layered, adaptive, rough_3d) = match &op.kind {
            OperationKind::Placeholder => ("placeholder", None, None, None, None),
            OperationKind::ParallelTest(params) => (
                "parallel_test",
                Some(SavedParallelParameters::from_parts(*params, op.conditions)),
                None,
                None,
                None,
            ),
            OperationKind::RoughZ(params) => (
                "rough_z_layered",
                None,
                Some(SavedRoughZParameters::from_parts(*params, op.conditions)),
                None,
                None,
            ),
            OperationKind::Adaptive(params) => (
                "adaptive",
                None,
                None,
                Some(SavedAdaptiveParameters::from_parts(*params, op.conditions)),
                None,
            ),
            OperationKind::Rough3D(params) => (
                "rough_3d", None, None, None,
                Some(SavedRough3DParameters::from_parts(*params, op.conditions)),
            ),
        };
        let status = if matches!(&op.kind, OperationKind::Placeholder) {
            match op.status {
                OperationStatus::NotCalculated => "not_calculated",
                OperationStatus::Ready => "ready",
                OperationStatus::Error => "error",
            }
        } else {
            "not_calculated"
        };
        Self {
            name: op.name.clone(),
            active: op.active,
            visible: op.visible,
            kind: kind.into(),
            area: match (&op.kind, op.area) {
                (OperationKind::ParallelTest(_), OperationArea::Model) => None,
                (OperationKind::Placeholder, OperationArea::Stock) => None,
                (_, area) => Some(SavedArea::Current(area)),
            },
            status: status.into(),
            tool_id: op.tool_id.clone(),
            tool_number: op.tool_number,
            toolpath_id: op.toolpath_id,
            parallel_test,
            rough_z_layered,
            adaptive,
            rough_3d,
        }
    }

    // No deducir la estrategia por la mera presencia de un bloque de parametros.
    fn decoded_kind(&self) -> Result<OperationKind, String> {
        if let Some(a) = self.rough_3d {
            return if self.kind == "rough_3d" && self.parallel_test.is_none()
                && self.rough_z_layered.is_none() && self.adaptive.is_none() {
                Ok(OperationKind::Rough3D(a.parameters))
            } else { Err("Bloques de estrategia incompatibles".into()) };
        }
        if let Some(a) = self.adaptive {
            return if self.kind == "adaptive"
                && self.parallel_test.is_none()
                && self.rough_z_layered.is_none()
            {
                Ok(OperationKind::Adaptive(a.parameters))
            } else {
                Err("Bloques de estrategia incompatibles".into())
            };
        }
        match (self.kind.as_str(), self.parallel_test, self.rough_z_layered) {
            ("placeholder", None, None) => Ok(OperationKind::Placeholder),
            ("parallel_test", Some(params), None) => {
                Ok(OperationKind::ParallelTest(params.parameters()))
            }
            ("rough_z_layered", None, Some(saved)) => Ok(OperationKind::RoughZ(saved.parameters)),
            _ => Err("Tipo o parametros de operacion incompatibles".into()),
        }
    }

    /// Migracion de proyectos v3 y del area comun anterior. No pierde cotas ni mezcla formatos contradictorios.
    fn decoded_area(&self) -> Result<OperationArea, String> {
        let xy = self.parallel_test.and_then(|p| p.area_xy);
        let legacy = |xy: Option<AreaXY>, z: Option<AreaZ>| {
            if xy.is_some() || z.is_some() {
                OperationArea::Legacy { xy, z }
            } else if self.kind == "parallel_test" {
                OperationArea::Model
            } else {
                OperationArea::Stock
            }
        };
        let area = match self.area {
            None => legacy(xy, None),
            Some(SavedArea::Legacy(old)) => {
                if xy.is_some() && old.xy != xy {
                    return Err("Area comun y limites legados contradictorios".into());
                }
                legacy(old.xy, old.z)
            }
            Some(SavedArea::Current(area)) => {
                if xy.is_some() {
                    return Err("Area comun y limites legados simultaneos".into());
                }
                area
            }
        };
        area.validate()?;
        Ok(area)
    }

    fn decoded_conditions(&self) -> CuttingConditions {
        if let Some(a) = self.rough_3d { return a.conditions(); }
        if let Some(a) = self.adaptive {
            return a.conditions();
        }
        if let Some(saved) = self.rough_z_layered {
            return saved.conditions();
        }
        self.parallel_test.map_or_else(
            CuttingConditions::default,
            SavedParallelParameters::conditions,
        )
    }

    fn decoded_status(&self) -> Result<OperationStatus, String> {
        match self.status.as_str() {
            "not_calculated" => Ok(OperationStatus::NotCalculated),
            "ready" => Ok(OperationStatus::Ready),
            "error" => Ok(OperationStatus::Error),
            _ => Err("Tipo o estado de operación incompatible".into()),
        }
    }

    pub(super) fn validate(&self, clearance_mm: f64) -> Result<(), String> {
        if let Some(id) = &self.tool_id {
            validate_tool_id(id)?;
        }
        if !nc_tool_number_valid(self.tool_number) {
            return Err("Numero de herramienta CNC fuera del rango T1..T9999".into());
        }
        if self.name.is_empty() || self.name.len() > 4096 {
            return Err("Nombre de operación inválido".into());
        }
        self.decoded_status()?;
        let kind = self.decoded_kind()?;
        kind.validate_with_clearance(clearance_mm)?;
        self.decoded_area()?;
        self.decoded_conditions()
            .validate_optional()
            .map_err(|e| e.to_string())?;
        if !matches!(&kind, OperationKind::Placeholder) && self.toolpath_id.is_some() {
            return Err("La operación CAM no guarda trayectorias persistentes".into());
        }
        Ok(())
    }

    // ProjectState valida todas las entradas antes de restaurar. Se usa el
    // mismo despacho tipado que al validar, sin inferir un tipo alternativo.
    pub(super) fn restore(&self) -> Result<Operation, String> {
        let kind = self.decoded_kind()?;
        let saved_status = self.decoded_status()?;
        let status = if matches!(&kind, OperationKind::Placeholder) {
            saved_status
        } else {
            OperationStatus::NotCalculated
        };
        Ok(Operation {
            name: self.name.clone(),
            active: self.active,
            visible: self.visible,
            kind,
            area: self.decoded_area()?,
            conditions: self.decoded_conditions(),
            status,
            tool_id: self.tool_id.clone(),
            tool_number: self.tool_number,
            toolpath_id: self.toolpath_id,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn rough_3d_registration_roundtrip_and_reject_mixed_payload() {
        let mut ops = crate::project::operations::Operations::default();
        let i = ops.add_new().unwrap();
        let op = &mut ops.items[i];
        op.kind = OperationKind::Rough3D(Rough3DParameters::default());
        op.conditions = CuttingConditions {feed_mm_min:Some(1000.), spindle_rpm:Some(5000.)};
        op.status = OperationStatus::Ready;
        let wire = serde_json::to_value(SavedOperation::capture(op)).unwrap();
        assert_eq!(wire["kind"], "rough_3d");
        assert!(wire.get("adaptive").is_none());
        let decoded:SavedOperation = serde_json::from_value(wire).unwrap();
        decoded.validate(crate::project::DEFAULT_CLEARANCE_MM).unwrap();
        let restored = decoded.restore().unwrap();
        assert_eq!(restored.kind, op.kind);
        assert_eq!(restored.conditions, op.conditions);
        assert_eq!(restored.status, OperationStatus::NotCalculated);
        let mut bad = decoded.clone();
        bad.adaptive = Some(SavedAdaptiveParameters::from_parts(Default::default(),op.conditions));
        assert!(bad.validate(crate::project::DEFAULT_CLEARANCE_MM).is_err());
        let mut bad = decoded;
        bad.rough_3d = None;
        assert!(bad.validate(crate::project::DEFAULT_CLEARANCE_MM).is_err());
    }

    #[test]
    fn adaptive_registration_roundtrip_preserves_config_and_resets_status() {
        use crate::strategies::adaptive_params::AdaptiveEntry;
        let mut ops = crate::project::operations::Operations::default();
        let i = ops.add_new().unwrap();
        let op = &mut ops.items[i];
        op.kind = OperationKind::Adaptive(AdaptiveParameters {
            entry: AdaptiveEntry::Helix {
                radius_mm: 2.0,
                max_drop_per_turn_mm: 0.5,
            },
            ..Default::default()
        });
        op.conditions = CuttingConditions {
            feed_mm_min: Some(1700.0),
            spindle_rpm: None,
        };
        op.active = false;
        op.visible = false;
        op.status = OperationStatus::Ready;
        let saved = SavedOperation::capture(op);
        let wire = serde_json::to_value(&saved).unwrap();
        assert_eq!(wire["kind"], "adaptive");
        assert!(wire.get("parallel_test").is_none());
        assert_eq!(wire["status"], "not_calculated");
        let decoded: SavedOperation = serde_json::from_value(wire).unwrap();
        decoded
            .validate(crate::project::DEFAULT_CLEARANCE_MM)
            .unwrap();
        let restored = decoded.restore().unwrap();
        assert_eq!(restored.kind, op.kind);
        assert_eq!(restored.conditions, op.conditions);
        assert_eq!(restored.area, op.area);
        assert!(!restored.active && !restored.visible);
        assert_eq!(restored.status, OperationStatus::NotCalculated);
    }

    #[test]
    fn rough_z_registration_roundtrip_preserves_config_and_resets_status() {
        use crate::strategies::rough_z_params::{MaterialSource, RoughZEntry};
        let mut ops = crate::project::operations::Operations::default();
        let i = ops.add_new().unwrap();
        let op = &mut ops.items[i];
        op.kind = OperationKind::RoughZ(RoughZParameters {
            material: MaterialSource::PreviousActiveOperations,
            entry: RoughZEntry::Helix {
                radius_mm: 2.0,
                max_drop_per_turn_mm: 0.5,
            },
            ..Default::default()
        });
        op.conditions = CuttingConditions {
            feed_mm_min: Some(1700.0),
            spindle_rpm: None,
        };
        op.active = false;
        op.visible = false;
        op.status = OperationStatus::Ready;
        let saved = SavedOperation::capture(op);
        let wire = serde_json::to_value(&saved).unwrap();
        assert_eq!(wire["kind"], "rough_z_layered");
        assert!(wire.get("parallel_test").is_none());
        assert_eq!(wire["status"], "not_calculated");
        let decoded: SavedOperation = serde_json::from_value(wire).unwrap();
        decoded
            .validate(crate::project::DEFAULT_CLEARANCE_MM)
            .unwrap();
        let restored = decoded.restore().unwrap();
        assert_eq!(restored.kind, op.kind);
        assert_eq!(restored.conditions, op.conditions);
        assert_eq!(restored.area, op.area);
        assert!(!restored.active && !restored.visible);
        assert_eq!(restored.status, OperationStatus::NotCalculated);
    }

    #[test]
    fn rough_z_registration_rejects_mixed_missing_and_invalid_payloads() {
        let mut ops = crate::project::operations::Operations::default();
        let i = ops.add_new().unwrap();
        ops.items[i].kind = OperationKind::RoughZ(Default::default());
        let good = SavedOperation::capture(&ops.items[i]);
        let clearance = crate::project::DEFAULT_CLEARANCE_MM;
        good.validate(clearance).unwrap();
        let mut bad = good.clone();
        bad.parallel_test = Some(SavedParallelParameters::from_parts(
            Default::default(),
            Default::default(),
        ));
        assert!(bad.validate(clearance).is_err());
        bad = good.clone();
        bad.rough_z_layered = None;
        assert!(bad.restore().is_err());
        bad = good.clone();
        bad.rough_z_layered
            .as_mut()
            .unwrap()
            .parameters
            .max_axial_mm = 0.0;
        assert!(bad.validate(clearance).is_err());
        bad = good.clone();
        bad.toolpath_id = Some(1);
        assert!(bad.validate(clearance).is_err());
        let mut wire = serde_json::to_value(good).unwrap();
        wire["rough_z_layered"]["parameters"]["unknown"] = json!(1);
        assert!(serde_json::from_value::<SavedOperation>(wire).is_err());
    }

    #[test]
    fn migrates_legacy_parallel_xy_to_common_area() {
        let mut ops = crate::project::operations::Operations::default();
        let i = ops.add_new().unwrap();
        let op = &mut ops.items[i];
        op.kind = OperationKind::ParallelTest(Default::default());
        let mut wire = serde_json::to_value(SavedOperation::capture(op)).unwrap();
        wire.as_object_mut().unwrap().remove("area");
        wire["parallel_test"]["area_xy"] = json!({"x_min":1.,"x_max":9.,"y_min":2.,"y_max":8.});
        let saved: SavedOperation = serde_json::from_value(wire).unwrap();
        let restored = saved.restore().unwrap();
        assert!(matches!(
            restored.area,
            OperationArea::Legacy {
                xy: Some(_),
                z: None
            }
        ));
        let new_wire = serde_json::to_value(SavedOperation::capture(&restored)).unwrap();
        assert!(new_wire["parallel_test"].get("area_xy").is_none());
        assert_eq!(new_wire["area"]["xy"]["x_max"], json!(9.));
    }

    #[test]
    fn common_area_from_previous_version_keeps_both_z_limits() {
        let mut ops = crate::project::operations::Operations::default();
        let i = ops.add_new().unwrap();
        ops.items[i].kind = OperationKind::Placeholder;
        let mut wire = serde_json::to_value(SavedOperation::capture(&ops.items[i])).unwrap();
        wire["area"] = json!({"z":{"top_depth_mm":2.,"bottom_depth_mm":15.}});
        let saved: SavedOperation = serde_json::from_value(wire).unwrap();
        let restored = saved.restore().unwrap();
        assert_eq!(
            restored.area,
            OperationArea::Legacy {
                xy: None,
                z: Some(AreaZ {
                    top_depth_mm: 2.,
                    bottom_depth_mm: 15.
                })
            }
        );
        let resaved = SavedOperation::capture(&restored);
        assert_eq!(resaved.restore().unwrap().area, restored.area);
        let wire = serde_json::to_value(resaved).unwrap();
        assert_eq!(wire["area"]["mode"], json!("legacy"));
        ops.items[i].kind = OperationKind::ParallelTest(Default::default());
        let saved = SavedOperation::capture(&ops.items[i]);
        assert_eq!(saved.restore().unwrap().area, OperationArea::Stock);
    }

    #[test]
    fn removed_strategy_payload_is_rejected_without_migration() {
        let mut wire = json!({
            "name": "Operacion retirada", "kind": "roughing",
            "status": "not_calculated", "tool_id": null, "toolpath_id": null
        });
        let saved: SavedOperation = serde_json::from_value(wire.clone()).unwrap();
        assert!(saved.validate(10.0).is_err());
        assert!(saved.restore().is_err());

        // El bloque retirado es un campo desconocido; tampoco se acepta mezclado
        // con una estrategia soportada, ni siquiera cuando su valor es null.
        wire["roughing"] = json!({"parameters": {"stepdown": 2.0}});
        assert!(serde_json::from_value::<SavedOperation>(wire.clone()).is_err());
        wire["kind"] = json!("placeholder");
        wire["roughing"] = json!(null);
        assert!(serde_json::from_value::<SavedOperation>(wire).is_err());
    }

    #[test]
    fn operation_v3_roundtrip_preserves_wire_and_optional_conditions() {
        let original = json!({
            "name": "Acabado", "active": false, "visible": false,
            "kind": "parallel_test", "status": "ready", "tool_id": null,
            "tool_number": 7, "toolpath_id": null,
            "parallel_test": {
                "diameter": 4.0, "stepover": 3.75, "longitudinal": 2.0,
                "along_x": true, "cutting_feed_mm_min": 1234.25
            }
        });
        let saved: SavedOperation = serde_json::from_value(original.clone()).unwrap();
        saved
            .validate(crate::project::DEFAULT_CLEARANCE_MM)
            .unwrap();
        let op = saved.restore().unwrap();
        assert_eq!(op.status, OperationStatus::NotCalculated);
        assert!(!op.active && !op.visible);
        assert!(matches!(&op.kind, OperationKind::ParallelTest(_)));
        assert_eq!(op.conditions.feed_mm_min, Some(1234.25));
        assert_eq!(op.conditions.spindle_rpm, None);
        let mut expected = original;
        expected["status"] = json!("not_calculated");
        assert_eq!(
            serde_json::to_value(SavedOperation::capture(&op)).unwrap(),
            expected
        );
    }

    #[test]
    fn legacy_conditions_remain_missing_and_invalid_values_are_rejected() {
        let original = json!({
            "name": "Acabado", "kind": "parallel_test", "status": "not_calculated",
            "tool_id": null, "toolpath_id": null,
            "parallel_test": {"diameter": 4.0, "stepover": 10.0, "longitudinal": 2.0, "along_x": true}
        });
        let mut saved: SavedOperation = serde_json::from_value(original.clone()).unwrap();
        let clearance = crate::project::DEFAULT_CLEARANCE_MM;
        saved.validate(clearance).unwrap();
        let op = saved.restore().unwrap();
        assert_eq!(op.conditions, CuttingConditions::default());
        assert_eq!(
            serde_json::to_value(SavedOperation::capture(&op)).unwrap(),
            original
        );
        saved.parallel_test.as_mut().unwrap().spindle_rpm = Some(0.0);
        assert!(saved.validate(clearance).is_err());
        let mut unknown = original;
        unknown["parallel_test"]["extra"] = json!(1);
        assert!(serde_json::from_value::<SavedOperation>(unknown).is_err());
    }

    #[test]
    fn invalid_strategy_payload_and_status_are_not_silently_restored() {
        let mut saved: SavedOperation = serde_json::from_value(json!({
            "name": "Operacion", "kind": "placeholder", "status": "ready",
            "tool_id": null, "toolpath_id": 9
        }))
        .unwrap();
        let clearance = crate::project::DEFAULT_CLEARANCE_MM;
        saved.validate(clearance).unwrap();
        assert_eq!(saved.restore().unwrap().status, OperationStatus::Ready);
        saved.parallel_test = Some(SavedParallelParameters::from_parts(
            Default::default(),
            Default::default(),
        ));
        assert!(saved.validate(clearance).is_err());
        assert!(saved.restore().is_err());
        saved.kind = "parallel_test".into();
        assert!(saved.validate(clearance).is_err()); // trayectoria persistente
        saved.toolpath_id = None;
        saved.validate(clearance).unwrap();
        saved.parallel_test = None;
        assert!(saved.validate(clearance).is_err());
        assert!(saved.restore().is_err());
        saved.kind = "otra".into();
        assert!(saved.validate(clearance).is_err());
        saved.kind = "placeholder".into();
        saved.status = "desconocido".into();
        assert!(saved.validate(clearance).is_err());
        assert!(saved.restore().is_err());
    }
}
