//! Ciclo de vida comun de resultados y trabajos CAM, sin dependencia de egui.
//! El editor prepara el algoritmo especifico; esta sesion posee la publicacion y vigencia.
use crate::{
    cam_execution::CamJob,
    cam_geometry_cache::GeometryCache,
    cam_results::{CamResults, index_after_delete},
    options::MemorySettings,
    project::{
        Project,
        cam_provenance::CamProvenance,
        operations::{OperationStatus, remap_index_after_move},
    },
    task_progress::PhaseSnapshot,
    tools::model::ToolLibrary,
};
use cam_libre_visor::toolpath_validation::ValidationReport;

/// Ready indica un calculo estructuralmente valido con corte, NO seguridad CNC.
/// Una operacion sin corte conserva el diagnostico, pero no se anuncia lista.
pub(crate) fn validation_operation_status(report: &ValidationReport) -> OperationStatus {
    if !report.is_structurally_valid() {
        OperationStatus::Error
    } else if report.cutting_moves == 0 {
        OperationStatus::NotCalculated
    } else {
        OperationStatus::Ready
    }
}

#[derive(Default)]
pub(crate) struct CamSession {
    grid_cache: Option<GeometryCache>,
    geometry_step_mm: Option<f64>,
    memory: MemorySettings,
    active_job: Option<(usize, CamJob)>,
    // Un cambio de presupuesto invalida tambien la cache en manos del trabajo.
    active_cache_invalidated: bool,
    cancelling: bool,
    results: CamResults,
    message: String,
}

impl CamSession {
    /// Las preferencias de memoria no modifican la geometria de un resultado.
    pub(crate) fn set_memory(&mut self, memory: MemorySettings) {
        if self.memory != memory {
            self.grid_cache = None;
            if self.active_job.is_some() {
                self.active_cache_invalidated = true;
            }
        }
        self.memory = memory;
    }

    pub(crate) fn memory(&self) -> MemorySettings {
        self.memory
    }

    pub(crate) fn geometry_step_mm(&self) -> Option<f64> {
        self.geometry_step_mm
    }

    pub(crate) fn set_geometry(
        &mut self,
        step: Option<f64>,
        project: &mut Project,
        library: &ToolLibrary,
    ) -> bool {
        if self.geometry_step_mm == step {
            return false;
        }
        self.grid_cache = None;
        self.geometry_step_mm = step;
        self.sync_tools(project, library);
        true
    }

    pub(crate) fn results(&self) -> &CamResults {
        &self.results
    }

    #[cfg(test)]
    pub(crate) fn results_mut(&mut self) -> &mut CamResults {
        &mut self.results
    }

    pub(crate) fn prepare_geometry_cache(&mut self, provenance: &CamProvenance) {
        if self
            .grid_cache
            .as_ref()
            .is_some_and(|entry| !entry.provenance.same_target_geometry(provenance))
        {
            self.grid_cache = None;
        }
    }

    pub(crate) fn take_geometry_cache(&mut self) -> Option<GeometryCache> {
        self.grid_cache.take()
    }

    pub(crate) fn is_calculating(&self, index: usize) -> bool {
        self.active_job.as_ref().is_some_and(|(i, _)| *i == index)
    }

    pub(crate) fn calculation_running(&self) -> bool {
        self.active_job.is_some()
    }

    pub(crate) fn calculation_progress(&self) -> Option<(usize, usize, bool)> {
        self.active_job.as_ref().map(|(_, job)| {
            let (done, total) = job.progress();
            (done, total, self.cancelling)
        })
    }

    pub(crate) fn calculation_phases(&self) -> Option<PhaseSnapshot> {
        self.active_job.as_ref().map(|(_, job)| job.phases())
    }

    pub(crate) fn contact_phase_active(&self, snapshot: &PhaseSnapshot) -> bool {
        self.active_job
            .as_ref()
            .is_some_and(|(_, job)| job.measured_phase_active(snapshot))
    }

    pub(crate) fn calculation_eta_seconds(&self) -> Option<u64> {
        self.active_job.as_ref()?.1.eta_seconds(self.cancelling)
    }

    pub(crate) fn calculation_message(&self) -> &str {
        &self.message
    }

    pub(crate) fn set_message(&mut self, message: String) {
        self.message = message;
    }

    pub(crate) fn cancel_current_calculation(&mut self) {
        if let Some((_, job)) = &self.active_job {
            job.cancel();
            self.cancelling = true;
        }
    }

    /// El trabajo ya se ha creado; solo ahora retirar el resultado anterior.
    pub(crate) fn accept_job(
        &mut self,
        index: usize,
        job: CamJob,
        project: &mut Project,
    ) -> Result<(), String> {
        if self.active_job.is_some() {
            return Err("Ya hay un calculo CAM en curso".into());
        }
        if project.operations.items.get(index).is_none() {
            return Err("La operacion CAM ya no existe".into());
        }
        self.active_job = Some((index, job));
        self.active_cache_invalidated = false;
        self.cancelling = false;
        self.discard_result(project, index, OperationStatus::NotCalculated);
        self.message = "Preparando motor y calculando...".into();
        Ok(())
    }

    fn discard_result(&mut self, project: &mut Project, index: usize, status: OperationStatus) {
        self.results.remove(&index);
        if let Some(operation) = project.operations.items.get_mut(index) {
            operation.status = status;
        }
    }

    pub(crate) fn operation_moved(&mut self, from: usize, to: usize) {
        if from == to {
            return;
        }
        self.results.operation_moved(from, to);
        if let Some((index, _)) = self.active_job.as_mut() {
            *index = remap_index_after_move(*index, from, to);
        }
    }

    pub(crate) fn operation_deleted(&mut self, deleted: usize) {
        let next = self
            .active_job
            .as_ref()
            .and_then(|(index, _)| index_after_delete(*index, deleted));
        if let Some(index) = next {
            if let Some((active, _)) = self.active_job.as_mut() {
                *active = index;
            }
        } else {
            // Drop cancela solo el trabajo cuya operacion ha desaparecido.
            self.active_job = None;
            self.cancelling = false;
            self.active_cache_invalidated = false;
        }
        self.results.operation_deleted(deleted);
        if self.active_job.is_none() {
            self.message = "Operación eliminada del proyecto".into();
        }
    }

    pub(crate) fn clear_source(&mut self) {
        self.grid_cache = None;
        // Drop del Job solicita cancelacion; el receptor se descarta.
        self.active_job = None;
        self.cancelling = false;
        self.active_cache_invalidated = false;
        self.results.clear();
        self.message.clear();
    }

    /// Contrasta resultados y trabajo activo con la procedencia real.
    pub(crate) fn sync_tools(&mut self, project: &mut Project, library: &ToolLibrary) {
        let _span = crate::diagnostics::Span::slow("UI sincronizar resultados CAM");
        if self.grid_cache.as_ref().is_some_and(|entry| {
            !entry
                .provenance
                .target_geometry_current(project, self.geometry_step_mm)
        }) {
            self.grid_cache = None;
        }
        let current = self.results.current_flags(
            project,
            library,
            self.geometry_step_mm,
            project.operations.items.len(),
        );
        let stale: Vec<usize> = self
            .results
            .keys()
            .copied()
            .filter(|&i| !current.get(i).copied().unwrap_or(false))
            .collect();
        let cancel_running = self.active_job.as_ref().is_some_and(|(i, job)| {
            !self.results.provenance_current(
                project,
                *i,
                job.provenance(),
                library,
                self.geometry_step_mm,
            )
        });
        let had_stale = !stale.is_empty();
        for index in stale {
            self.discard_result(project, index, OperationStatus::NotCalculated);
        }
        if cancel_running {
            let (index, _) = self.active_job.take().expect("Trabajo activo invalidado");
            self.cancelling = false;
            self.active_cache_invalidated = false;
            self.discard_result(project, index, OperationStatus::NotCalculated);
        }
        // F/S no cambia la trayectoria del paralelo; sus revisiones NC si cambian.
        for (index, operation) in project.operations.items.iter().enumerate() {
            self.results.update_conditions(index, operation.conditions);
        }
        if had_stale || cancel_running {
            self.message =
                "Cambio de entradas o material CAM previo: resultados invalidados".into();
        }
    }

    /// La vigencia del trabajo se verifica en la propia frontera de publicacion.
    /// Devuelve solo el indice publicado; el resultado vive en CamResults.
    /// No se clona la trayectoria ni se genera un informe especifico de estrategia.
    pub(crate) fn poll(&mut self, project: &mut Project, library: &ToolLibrary) -> Option<usize> {
        let result = self.active_job.as_ref().and_then(|(_, job)| job.poll())?;
        let _span = crate::diagnostics::Span::event("UI recibir y publicar CAM");
        let (index, job) = self.active_job.take().expect("Existe trabajo terminado");
        let cache_invalidated = std::mem::take(&mut self.active_cache_invalidated);
        if std::mem::take(&mut self.cancelling) {
            self.discard_result(project, index, OperationStatus::NotCalculated);
            self.message = "Calculo cancelado.".into();
            return None;
        }
        if !self.results.provenance_current(
            project,
            index,
            job.provenance(),
            library,
            self.geometry_step_mm,
        ) {
            self.discard_result(project, index, OperationStatus::NotCalculated);
            self.message = "Entradas CAM cambiadas durante el calculo: resultado descartado".into();
            return None;
        }
        match result {
            Ok(mut outcome) => {
                let source_current = {
                    let _span = crate::diagnostics::Span::event("UI comprobar procedencia STL");
                    job.provenance().source_samples_current()
                };
                if !source_current {
                    self.discard_result(project, index, OperationStatus::NotCalculated);
                    self.message = "El STL cambio durante el calculo: resultado descartado".into();
                    return None;
                }
                if !cache_invalidated
                    && job
                        .provenance()
                        .target_geometry_current(project, self.geometry_step_mm)
                {
                    self.grid_cache = job
                        .take_cache()
                        .filter(|entry| entry.provenance.same_target_geometry(job.provenance()));
                }
                // La tecnologia vigente se captura al publicar, no al arrancar.
                let conditions = project.operations.items[index].conditions;
                if let Err(error) = conditions.validate_optional() {
                    self.discard_result(project, index, OperationStatus::Error);
                    self.message = format!("ERROR: Condiciones CAM invalidas: {error}");
                    return None;
                }
                outcome.conditions = conditions;
                let status = validation_operation_status(&outcome.validation);
                self.results
                    .publish(index, outcome, job.provenance().clone());
                self.results.set_metrics(index, job.metrics.get().copied());
                if let Some(op) = project.operations.items.get_mut(index) {
                    op.status = status;
                }
                Some(index)
            }
            Err(error) => {
                self.discard_result(project, index, OperationStatus::Error);
                self.message = format!("ERROR: {error}");
                crate::diagnostics::record(format!(
                    "[CAM] operación {} · {}",
                    index + 1,
                    self.message
                ));
                None
            }
        }
    }
}
