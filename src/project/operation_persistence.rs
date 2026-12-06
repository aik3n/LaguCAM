//! Persistencia de una operacion CAM: datos comunes y despacho tipado de estrategia.
//! El formato JSON v3 se mantiene; el proyecto no conoce los detalles de cada conversion.
use super::operations::{Operation, OperationKind, OperationStatus, nc_tool_number_valid};
use crate::strategies::parallel::params::SavedParallelParameters;
use crate::strategies::roughing_params::RoughingParameters;

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SavedRoughing {
    parameters: RoughingParameters,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    cutting_feed_mm_min: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    spindle_rpm: Option<f64>,
}
use crate::tools::model::{ToolId, validate_tool_id};
use cam_libre_visor::cam_contract::CuttingConditions;
use serde::{Deserialize, Serialize};

fn operation_active_default() -> bool {
    true
}

fn operation_active_is_default(value: &bool) -> bool {
    *value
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
    pub status: String,
    pub tool_id: Option<ToolId>,
    /// Numero de herramienta CNC por operacion, sin asociacion automatica a biblioteca.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_number: Option<u32>,
    pub toolpath_id: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub parallel_test: Option<SavedParallelParameters>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub roughing: Option<SavedRoughing>,
}

impl SavedOperation {
    pub(super) fn capture(op: &Operation) -> Self {
        let (kind, parallel_test, roughing) = match &op.kind {
            OperationKind::Placeholder => ("placeholder", None, None),
            OperationKind::ParallelTest(params) => (
                "parallel_test",
                Some(SavedParallelParameters::from_parts(*params, op.conditions)),
                None,
            ),
            OperationKind::Roughing(params) => (
                "roughing",
                None,
                Some(SavedRoughing {
                    parameters: *params,
                    cutting_feed_mm_min: op.conditions.feed_mm_min,
                    spindle_rpm: op.conditions.spindle_rpm,
                }),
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
            status: status.into(),
            tool_id: op.tool_id.clone(),
            tool_number: op.tool_number,
            toolpath_id: op.toolpath_id,
            parallel_test,
            roughing,
        }
    }

    // No deducir la estrategia por la mera presencia de un bloque de parametros.
    fn decoded_kind(&self) -> Result<OperationKind, String> {
        match (self.kind.as_str(), self.parallel_test, self.roughing) {
            ("placeholder", None, None) => Ok(OperationKind::Placeholder),
            ("parallel_test", Some(params), None) => {
                Ok(OperationKind::ParallelTest(params.parameters()))
            }
            ("roughing", None, Some(params)) => Ok(OperationKind::Roughing(params.parameters)),
            _ => Err("Tipo o parametros de operacion incompatibles".into()),
        }
    }

    fn decoded_conditions(&self) -> CuttingConditions {
        if let Some(p) = self.roughing {
            return CuttingConditions {
                feed_mm_min: p.cutting_feed_mm_min,
                spindle_rpm: p.spindle_rpm,
            };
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
        self.decoded_conditions()
            .validate_optional()
            .map_err(|e| e.to_string())?;
        if !matches!(&kind, OperationKind::Placeholder) && self.toolpath_id.is_some() {
            return Err("La operación TEST no guarda trayectorias persistentes".into());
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
    fn roughing_roundtrip_and_reject_mixed_payload() {
        let mut ops = crate::project::operations::Operations::default();
        let i = ops.add_new().unwrap();
        let op = &mut ops.items[i];
        op.kind = OperationKind::Roughing(Default::default());
        op.conditions.feed_mm_min = Some(1234.0);
        op.status = OperationStatus::Ready;
        let mut saved = SavedOperation::capture(op);
        saved.validate(10.0).unwrap();
        assert!(saved.validate(2.0).is_err());
        let wire = serde_json::to_value(&saved).unwrap();
        assert!(wire.get("parallel_test").is_none());
        let decoded: SavedOperation = serde_json::from_value(wire).unwrap();
        let restored = decoded.restore().unwrap();
        assert_eq!(restored.kind, op.kind);
        assert_eq!(restored.conditions, op.conditions);
        assert_eq!(restored.status, OperationStatus::NotCalculated);
        saved.parallel_test = Some(SavedParallelParameters::from_parts(
            Default::default(),
            Default::default(),
        ));
        assert!(saved.validate(10.0).is_err());
        saved.parallel_test = None;
        saved.roughing = None;
        assert!(saved.restore().is_err());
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
