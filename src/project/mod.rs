pub mod cam_coordinates;
pub mod cam_provenance;
pub mod display;
pub mod model;
#[allow(dead_code)] // Se conecta a visor/CAM en P1-M2.
pub mod model_transform;
pub mod obstacle;
mod operation_persistence;
pub mod operations;
pub mod origin;
pub mod persistence;
pub mod selection;
pub mod stock;
pub mod workspace;

use crate::stl::StlInfo;
use std::sync::atomic::{AtomicU64, Ordering};

static NEXT_MODEL_SESSION: AtomicU64 = AtomicU64::new(1);

pub const DEFAULT_CLEARANCE_MM: f64 = 10.0;

pub fn validate_clearance_mm(value: f64) -> Result<(), String> {
    if !value.is_finite() || value <= 0.0 || value > 1_000_000.0 {
        return Err("Despeje global invalido: requiere un valor positivo y finito".into());
    }
    Ok(())
}
use display::StockDisplay;
use model::ModelReference;
use model_transform::ModelTransform;
use operations::Operations;
use origin::WorkOrigin;
use selection::Selection;
use stock::Stock;
use workspace::Workspace;

#[derive(Clone)]
pub struct Project {
    /// Identificador de carga en memoria. No forma parte del archivo .lagucam.
    pub model_session: u64,
    pub model: Option<ModelReference>,
    pub model_transform: ModelTransform,
    pub stock: Option<Stock>,
    pub stock_display: StockDisplay,
    pub workspace: Workspace,
    pub obstacles: Vec<obstacle::Obstacle>,
    pub model_color: [u8; 3],
    pub origin: WorkOrigin,
    /// Despeje comun sobre max(Z superior del STL, Z superior del bruto).
    pub clearance_mm: f64,
    pub operations: Operations,
    pub selection: Selection,
}

impl Default for Project {
    fn default() -> Self {
        Self {
            model_session: 0,
            model: None,
            model_transform: ModelTransform::default(),
            stock: None,
            stock_display: StockDisplay::default(),
            workspace: Workspace::default(),
            obstacles: Vec::new(),
            model_color: [160, 180, 150],
            origin: WorkOrigin::default(),
            clearance_mm: DEFAULT_CLEARANCE_MM,
            operations: Operations::default(),
            selection: Selection::default(),
        }
    }
}

impl Project {
    /// La edicion numerica y grafica comparten la misma validacion de despeje global.
    pub(crate) fn validate_clearance_for_operations(&self, value: f64) -> Result<(), String> {
        validate_clearance_mm(value)?;
        for op in &self.operations.items {
            op.kind
                .validate_with_clearance(value)
                .map_err(|e| format!("{}: {e}", op.name))?;
        }
        Ok(())
    }

    /// Aplica las unidades y transformaciones sin sobrescribir el STL original.
    /// El bruto vuelve a los limites fisicos del modelo; revisar ajustes manuales.
    pub fn set_model_transform(&mut self, value: ModelTransform) -> Result<(), String> {
        let model = self.model.as_ref().ok_or("No hay modelo STL abierto")?;
        let bounds = value.transformed_bounds(&model.raw_bounds)?;
        value.preview_matrix(&model.raw_bounds, &bounds)?;
        let stock = Stock::from_bounds(&bounds);
        stock.validate().map_err(str::to_owned)?;
        self.origin
            .model_position(&stock, &bounds)
            .map_err(str::to_owned)?;
        self.model_transform = value;
        self.model.as_mut().expect("Modelo verificado").bounds = bounds;
        self.stock = Some(stock);
        for operation in &mut self.operations.items {
            // Las cotas personalizadas siguen referidas al sistema de trabajo.
            // Una region XY legada del modelo ya no identifica la misma zona.
            if let operations::OperationArea::Legacy { xy, .. } = &mut operation.area {
                *xy = None;
            }
            if !matches!(&operation.kind, operations::OperationKind::Placeholder) {
                operation.status = operations::OperationStatus::NotCalculated;
            }
        }
        Ok(())
    }

    pub fn loaded(&mut self, name: String, info: StlInfo) {
        // La primera importacion conserva la configuracion de un proyecto vacio.
        // Abrir otro STL directamente inicia un nuevo montaje, como el bruto/origen.
        if self.model.is_some() {
            self.workspace = Workspace::default();
            self.obstacles.clear();
        }
        self.model_session = NEXT_MODEL_SESSION.fetch_add(1, Ordering::Relaxed);
        let model = ModelReference::from_stl(name, info);
        self.stock = Some(Stock::from_bounds(&model.bounds));
        self.stock_display = StockDisplay::default();
        self.model = Some(model);
        self.model_transform = ModelTransform::default();
        self.origin = WorkOrigin::default();
        self.clearance_mm = DEFAULT_CLEARANCE_MM;
        self.selection = Selection::Model;
        self.operations.items.clear();
    }
}

impl Project {
    /// Consulta bajo demanda; el texto no se guarda en el proyecto.
    pub(crate) fn information(
        &self,
        selection: selection::Selection,
        length: &dyn Fn(f64) -> String,
    ) -> (String, String) {
        use selection::Selection;
        let stock_limits = self
            .stock
            .as_ref()
            .and_then(|s| s.max().map(|max| (s.min, max)));
        match selection {
            Selection::Model => (
                "Modelo STL".into(),
                self.model
                    .as_ref()
                    .map_or_else(|| "Sin modelo STL.".into(), |m| m.information(length)),
            ),
            Selection::Stock => (
                "Bruto".into(),
                self.stock.as_ref().map_or_else(
                    || "Sin bruto.".into(),
                    |s| s.information(self.model.as_ref().map(|m| &m.bounds), length),
                ),
            ),
            Selection::Origin => (
                "Origen CNC".into(),
                self.origin.information(
                    self.stock
                        .as_ref()
                        .zip(self.model.as_ref().map(|m| &m.bounds)),
                    length,
                ),
            ),
            Selection::Workspace => (
                "Área de trabajo".into(),
                self.workspace.information(stock_limits, length),
            ),
            Selection::Obstacle(i) => self.obstacles.get(i).map_or_else(
                || ("Obstáculo".into(), "Obstáculo no disponible.".into()),
                |o| {
                    (
                        o.name.clone(),
                        o.information(self.stock.as_ref().map(|s| s.min), length),
                    )
                },
            ),
            Selection::Operations => (
                "Operaciones".into(),
                self.operations.information(self.clearance_mm, length),
            ),
            Selection::Operation(i) => self.operations.items.get(i).map_or_else(
                || ("Operación".into(), "Operación no disponible.".into()),
                |o| (o.name.clone(), o.information(self, length)),
            ),
        }
    }
}

#[cfg(test)]
mod information_tests {
    use super::*;

    #[test]
    fn information_is_read_only_and_targets_requested_operation() {
        let mut project = Project::default();
        let i = project.operations.add_new().unwrap();
        project.operations.items[i].name = "Prueba de información".into();
        let previous = project.selection;
        let length = |v: f64| format!("{v:.3} mm");
        let (title, body) = project.information(selection::Selection::Operation(i), &length);
        assert_eq!(title, "Prueba de información");
        assert!(body.contains("Pendiente de calcular"));
        assert_eq!(project.selection, previous);
        assert_eq!(project.operations.items.len(), 1);
        assert!(
            project
                .information(selection::Selection::Operation(999), &length)
                .1
                .contains("no disponible")
        );
        assert!(
            project
                .information(selection::Selection::Stock, &length)
                .1
                .contains("Sin bruto")
        );
    }
}
