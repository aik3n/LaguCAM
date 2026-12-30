//! Resultados CAM en memoria. Independiente del editor y de los consumidores NC.
use crate::project::{Project, cam_provenance::CamProvenance, operations::remap_index_after_move};
use crate::strategies::StrategyResultDetails;
use crate::tools::cam_adapter::ToolSignature;
use crate::tools::model::ToolLibrary;
use cam_libre_visor::{
    cam_contract::CuttingConditions, toolpath_links::PlannedToolpath,
    toolpath_validation::ValidationReport,
};
use std::{
    collections::HashMap,
    ops::Index,
    sync::{
        Arc,
        atomic::{AtomicU64, Ordering},
    },
};

/// Resultado neutral; puede conservar diagnosticos aunque no sea exportable.
#[derive(Debug)]
pub(crate) struct CamResult {
    pub(crate) linked: PlannedToolpath,
    pub(crate) validation: ValidationReport,
    /// F/S capturados por el productor. Tras publicar, consultar CamResults::conditions.
    pub(crate) conditions: CuttingConditions,
    /// Politica explicita del productor, independiente de sus diagnosticos.
    pub(crate) export_policy: NcExportPolicy,
    pub(crate) details: StrategyResultDetails,
}

/// Permiso CAM para exportar; no es una certificacion de seguridad CNC.
/// No hay valor por defecto: cada productor debe elegir explicitamente.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum NcExportPolicy {
    Allowed,
    SimulationOnly,
    /// Prefijo diagnostico valido solo para ver/simular; no es una operacion completa.
    SimulationPreview,
}

/// Finalidad explicita del consumidor NC. Simular no concede permiso de exportar.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum NcPurpose {
    Export,
    Simulation,
}

impl CamResult {
    pub(crate) fn is_simulation_eligible(&self) -> bool {
        self.validation.is_structurally_valid() && self.validation.cutting_moves != 0
    }

    pub(crate) fn is_experimental(&self) -> bool {
        self.export_policy != NcExportPolicy::Allowed
    }

    pub(crate) fn is_partial_preview(&self) -> bool {
        self.export_policy == NcExportPolicy::SimulationPreview
    }

    pub(crate) fn is_nc_eligible(&self) -> bool {
        self.is_simulation_eligible() && !self.is_experimental()
    }
}

/// La revision NC incorpora F/S sin copiar el resultado geometrico inmutable.
#[derive(Clone)]
struct StoredCamResult {
    metrics: Option<crate::cam_metrics::Metrics>,
    id: u64,
    // Identidad de la trayectoria, no de la revision tecnologica NC.
    geometry_id: u64,
    outcome: Arc<CamResult>,
    provenance: CamProvenance,
    conditions: CuttingConditions,
}

fn next_result_id() -> u64 {
    static NEXT_RESULT_ID: AtomicU64 = AtomicU64::new(1);
    NEXT_RESULT_ID.fetch_add(1, Ordering::Relaxed)
}

#[derive(Default)]
pub(crate) struct CamResults {
    entries: HashMap<usize, Arc<StoredCamResult>>,
}

impl CamResults {
    pub(crate) fn publish(&mut self, index: usize, outcome: CamResult, provenance: CamProvenance) {
        let conditions = outcome.conditions;
        let id = next_result_id();
        self.entries.insert(
            index,
            Arc::new(StoredCamResult {
                metrics: None,
                id,
                geometry_id: id,
                outcome: Arc::new(outcome),
                provenance,
                conditions,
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
        self.entries.get(index).map(|entry| entry.outcome.as_ref())
    }

    pub(crate) fn set_metrics(
        &mut self,
        index: usize,
        metrics: Option<crate::cam_metrics::Metrics>,
    ) {
        if let Some(entry) = self.entries.get_mut(&index) {
            Arc::make_mut(entry).metrics = metrics;
        }
    }
    pub(crate) fn report_metrics(&self, index: usize) -> Option<crate::cam_metrics::Metrics> {
        self.entries.get(&index)?.metrics
    }

    pub(crate) fn result_rows(&self, index: usize) -> Option<Vec<(&'static str, String)>> {
        let entry = self.entries.get(&index)?;
        let mut rows = entry.metrics?.rows(entry.conditions.feed_mm_min);
        match &entry.outcome.details {
            StrategyResultDetails::RoughZ(d) => {
                rows.push(("Capas", d.levels.to_string()));
                if let Some([_, _, z]) = d.blocked_slot {
                    rows.push(("Cálculo", format!("Parcial · ranurado en Z={z:.3} mm")));
                }
                if let Some(mm3) = d.removed_mm3 {
                    rows.push(("Retirado estimado", format!("{:.2} cm³", mm3 / 1000.)));
                }
                if let Some((count, _)) = &d.pending_access {
                    rows.push(("Accesos pendientes", count.to_string()));
                } else if d.incomplete {
                    rows.push(("Cobertura", "Incompleta".into()));
                }
            }
            StrategyResultDetails::Adaptive(d) => rows.push(("Capas", d.levels.to_string())),
            StrategyResultDetails::Rough3D(d) => rows.push(("Capas", d.levels.to_string())),
            _ => {}
        }
        Some(rows)
    }

    pub(crate) fn summary(&self, index: usize, grid: Option<f64>) -> String {
        let Some(entry) = self.entries.get(&index) else {
            return String::new();
        };
        entry.metrics.map_or_else(String::new, |m| {
            let mut text = m.summary(entry.conditions.feed_mm_min, grid);
            if let StrategyResultDetails::RoughZ(d) = &entry.outcome.details
                && let Some(mm3) = d.removed_mm3 {
                text.push_str(&format!("\nMaterial retirado estimado por Z-grid · {:.2} cm³", mm3 / 1000.));
            }
            text
        })
    }
    pub(crate) fn conditions(&self, index: usize) -> Option<CuttingConditions> {
        self.entries.get(&index).map(|entry| entry.conditions)
    }

    /// Una instantanea NC antigua conserva su revision y F/S originales.
    /// Solo se copia la envoltura pequena; el Arc de geometria permanece intacto.
    pub(crate) fn update_conditions(&mut self, index: usize, conditions: CuttingConditions) {
        if let Some(entry) = self.entries.get_mut(&index)
            && entry.conditions != conditions
        {
            let entry = Arc::make_mut(entry);
            entry.conditions = conditions;
            entry.id = next_result_id();
        }
    }

    /// Fuente neutral de material CAM; la vigencia la comprueba el adaptador.
    /// No exige permiso de exportacion ni utiliza las revisiones F/S del NC.
    #[allow(
        dead_code,
        reason = "Adaptador de prefijo antes de integrar el consumidor"
    )]
    pub(crate) fn material_input(
        &self,
        index: usize,
    ) -> Option<(u64, Arc<CamResult>, &CamProvenance)> {
        let entry = self.entries.get(&index)?;
        let valid = entry.outcome.is_simulation_eligible() && !entry.outcome.is_partial_preview();
        valid.then(|| {
            (
                entry.geometry_id,
                Arc::clone(&entry.outcome),
                &entry.provenance,
            )
        })
    }

    /// Vigencia propia y transitiva en orden de proyecto. El prefijo de cada
    /// operacion solo consulta flags anteriores: no hay ciclos ni recursion.
    /// No exigir corte a un resultado independiente para conservar diagnosticos;
    /// material_input si exige corte y validez estructural a cada predecesor activo.
    pub(crate) fn current_flags(
        &self,
        project: &Project,
        library: &ToolLibrary,
        geometry_step_mm: Option<f64>,
        end: usize,
    ) -> Vec<bool> {
        let end = end.min(project.operations.items.len());
        let mut current = Vec::with_capacity(end);
        for index in 0..end {
            let valid = self.provenance(&index).is_some_and(|stamp| {
                stamp.local_current(project, index, library, geometry_step_mm)
                    && stamp.material_identity().is_none_or(|identity| {
                        identity.matches_prefix(project, index, self, geometry_step_mm, &current)
                    })
            });
            current.push(valid);
        }
        current
    }

    /// Verifica tambien una procedencia de un trabajo aun no publicado.
    pub(crate) fn provenance_current(
        &self,
        project: &Project,
        index: usize,
        stamp: &CamProvenance,
        library: &ToolLibrary,
        geometry_step_mm: Option<f64>,
    ) -> bool {
        let Some(identity) = stamp.material_identity() else {
            return stamp.is_current(project, index, library, geometry_step_mm);
        };
        if !stamp.local_current(project, index, library, geometry_step_mm) {
            return false;
        }
        let current = self.current_flags(project, library, geometry_step_mm, index);
        identity.matches_prefix(project, index, self, geometry_step_mm, &current)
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

    /// Seleccion por finalidad, conservando la validez estructural y el corte.
    /// La vigencia de entradas se comprueba mediante la sincronizacion CAM.
    pub(crate) fn result_for(
        &self,
        index: usize,
        purpose: NcPurpose,
    ) -> Option<(&PlannedToolpath, CuttingConditions)> {
        let outcome = self.get(&index)?;
        let eligible = match purpose {
            NcPurpose::Export => outcome.is_nc_eligible(),
            NcPurpose::Simulation => outcome.is_simulation_eligible(),
        };
        eligible.then_some((&outcome.linked, self.conditions(index)?))
    }

    pub(crate) fn nc_result(&self, index: usize) -> Option<(&PlannedToolpath, CuttingConditions)> {
        self.result_for(index, NcPurpose::Export)
    }

    pub(crate) fn simulation_result(
        &self,
        index: usize,
    ) -> Option<(&PlannedToolpath, CuttingConditions)> {
        self.result_for(index, NcPurpose::Simulation)
    }

    #[cfg(test)]
    pub(crate) fn nc_result_id(&self, index: usize) -> Option<u64> {
        self.nc_result(index)?;
        let id = self.entries.get(&index)?.id;
        (id != 0).then_some(id)
    }

    /// Identidad del resultado para simulacion y revision de trabajos.
    /// No equivale a permiso de exportacion.
    pub(crate) fn simulation_result_id(&self, index: usize) -> Option<u64> {
        self.simulation_result(index)?;
        let id = self.entries.get(&index)?.id;
        (id != 0).then_some(id)
    }

    pub(crate) fn tool_signature_for(
        &self,
        index: usize,
        purpose: NcPurpose,
    ) -> Option<ToolSignature> {
        self.result_for(index, purpose)?;
        Some(self.provenance(&index)?.tool_signature().clone())
    }

    #[cfg(test)]
    pub(crate) fn nc_tool_signature(&self, index: usize) -> Option<ToolSignature> {
        self.tool_signature_for(index, NcPurpose::Export)
    }

    pub(crate) fn simulation_tool_signature(&self, index: usize) -> Option<ToolSignature> {
        self.tool_signature_for(index, NcPurpose::Simulation)
    }
}

impl Index<&usize> for CamResults {
    type Output = CamResult;

    fn index(&self, index: &usize) -> &Self::Output {
        self.entries[index].outcome.as_ref()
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
