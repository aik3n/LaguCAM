//! Resultados CAM en memoria. Independiente del editor y de los consumidores NC.
//!
//! E1 conserva los datos de diagnostico del raster y sus calculos existentes.
//! El algoritmo y la generalizacion de esos detalles se separan en la fase siguiente.
use crate::project::{
    cam_provenance::CamProvenance,
    operations::{ParallelTestParameters, remap_index_after_move},
};
use crate::tools::cam_adapter::ToolSignature;
use cam_libre_visor::{
    cam_contract::CuttingConditions, cam_geometry::contact_solver::CutterGeometry,
    toolpath::Toolpath, toolpath_links::PlannedToolpath, toolpath_validation::ValidationReport,
};
use std::{
    collections::HashMap,
    ops::Index,
    sync::{
        Arc,
        atomic::{AtomicU64, Ordering},
    },
};

#[derive(Clone, Debug)]
pub(crate) struct CamTimings {
    pub(crate) prepare: f64,
    pub(crate) contacts: f64,
    pub(crate) trajectory: f64,
    pub(crate) planning: f64,
    pub(crate) validation: f64,
    pub(crate) total: f64,
}

#[derive(Clone, Debug)]
pub(crate) struct CamCalculationReport {
    pub(crate) geometry_step_mm: Option<f64>,
    pub(crate) cutter: CutterGeometry,
    pub(crate) params: ParallelTestParameters,
    pub(crate) workers: usize,
    pub(crate) triangles: u32,
    pub(crate) passes: usize,
    pub(crate) samples: usize,
    pub(crate) queries: usize,
    pub(crate) hits: usize,
    pub(crate) timings: CamTimings,
    pub(crate) memory: String,
    pub(crate) diagnostics: String,
}

/// Resultado calculado; puede conservar diagnosticos aunque no sea exportable.
#[derive(Debug)]
pub(crate) struct CamResult {
    pub(crate) calculation_report: Option<CamCalculationReport>,
    pub(crate) toolpath: Toolpath,
    pub(crate) linked: PlannedToolpath,
    pub(crate) validation: ValidationReport,
    pub(crate) conditions: CuttingConditions,
    pub(crate) contacts: usize,
    pub(crate) lines_count: usize,
    pub(crate) samples_per_line: usize,
}

/// La identidad transitoria y la procedencia no pueden separarse del resultado.
struct StoredCamResult {
    id: u64,
    outcome: CamResult,
    provenance: CamProvenance,
}

#[derive(Default)]
pub(crate) struct CamResults {
    entries: HashMap<usize, Arc<StoredCamResult>>,
}

impl CamResults {
    pub(crate) fn publish(&mut self, index: usize, outcome: CamResult, provenance: CamProvenance) {
        static NEXT_PATH_ID: AtomicU64 = AtomicU64::new(1);
        let id = NEXT_PATH_ID.fetch_add(1, Ordering::Relaxed);
        self.entries.insert(
            index,
            Arc::new(StoredCamResult {
                id,
                outcome,
                provenance,
            }),
        );
    }

    /// Instantanea acotada: comparte resultado y procedencia inmutables,
    /// sin copiar vectores de movimientos. El llamante elige los indices.
    pub(crate) fn snapshot(&self, indices: impl IntoIterator<Item = usize>) -> Self {
        let entries = indices
            .into_iter()
            .filter_map(|index| {
                self.entries
                    .get(&index)
                    .map(|entry| (index, Arc::clone(entry)))
            })
            .collect();
        Self { entries }
    }

    pub(crate) fn get(&self, index: &usize) -> Option<&CamResult> {
        self.entries.get(index).map(|entry| &entry.outcome)
    }

    pub(crate) fn provenance(&self, index: &usize) -> Option<&CamProvenance> {
        self.entries.get(index).map(|entry| &entry.provenance)
    }

    pub(crate) fn keys(&self) -> impl Iterator<Item = &usize> {
        self.entries.keys()
    }

    pub(crate) fn len(&self) -> usize {
        self.entries.len()
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    #[cfg(test)]
    pub(crate) fn contains_key(&self, index: &usize) -> bool {
        self.entries.contains_key(index)
    }

    pub(crate) fn remove(&mut self, index: &usize) {
        self.entries.remove(index);
    }

    pub(crate) fn clear(&mut self) {
        self.entries.clear();
    }

    pub(crate) fn operation_moved(&mut self, from: usize, to: usize) {
        if from == to {
            return;
        }
        self.entries = std::mem::take(&mut self.entries)
            .into_iter()
            .map(|(index, entry)| (remap_index_after_move(index, from, to), entry))
            .collect();
    }

    pub(crate) fn operation_deleted(&mut self, deleted: usize) {
        self.entries = std::mem::take(&mut self.entries)
            .into_iter()
            .filter_map(|(index, entry)| index_after_delete(index, deleted).map(|i| (i, entry)))
            .collect();
    }

    /// Solo trayectorias con corte y validez estructural. La vigencia de sus
    /// entradas se sigue comprobando mediante la sincronizacion CAM existente.
    pub(crate) fn nc_result(&self, index: usize) -> Option<(&PlannedToolpath, CuttingConditions)> {
        let outcome = self.get(&index)?;
        if !outcome.validation.is_structurally_valid() || outcome.validation.cutting_moves == 0 {
            return None;
        }
        Some((&outcome.linked, outcome.conditions))
    }

    pub(crate) fn nc_result_id(&self, index: usize) -> Option<u64> {
        self.nc_result(index)?;
        let id = self.entries.get(&index)?.id;
        (id != 0).then_some(id)
    }

    pub(crate) fn nc_tool_signature(&self, index: usize) -> Option<ToolSignature> {
        self.nc_result(index)?;
        Some(self.provenance(&index)?.tool_signature().clone())
    }
}

impl Index<&usize> for CamResults {
    type Output = CamResult;

    fn index(&self, index: &usize) -> &Self::Output {
        &self.entries[index].outcome
    }
}

/// Tras eliminar un elemento, una referencia a su propio indice deja de existir.
pub(crate) fn index_after_delete(index: usize, deleted: usize) -> Option<usize> {
    if index == deleted {
        None
    } else {
        Some(index - usize::from(index > deleted))
    }
}
