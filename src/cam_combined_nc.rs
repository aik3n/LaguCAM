//! NC conjunto de operaciones activas. La simulacion usa procedencia CAM;
//! las solicitudes T/M6 pertenecen exclusivamente al postprocesador.
use crate::{
    cam_results::{CamResults, NcPurpose},
    post_ui::PostUi,
    project::{Project, cam_coordinates::WorkFrame, operations::OperationStatus},
    tools::{
        cam_adapter::{ToolSignature, signature_current},
        model::ToolLibrary,
    },
};
use cam_libre_visor::{
    material_sim::CutterSpec,
    nc_contract::{NcDistanceMode, NcInitialState, NcSpindleMode, NcUnits},
    nc_interpreter::interpret_program,
    nc_post::{
        GeneratedBatchNc, GeneratedNc, PostBatchOperation, PostMove, PostProcessorProfile,
        generate_batch_program_with_provenance, generate_simulation_batch_with_provenance,
    },
    toolpath_links::PlannedMoveKind,
};
use eframe::egui;

#[derive(Clone, Debug, PartialEq)]
struct BatchOperationStamp {
    index: usize,
    kind: crate::project::operations::OperationKind,
    toolpath_id: Option<u64>,
    signature: ToolSignature,
    tool_number: Option<u32>,
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BatchSimulationStamp {
    profile: PostProcessorProfile,
    limit: Option<usize>,
    operations: Vec<BatchOperationStamp>,
}

impl BatchSimulationStamp {
    fn capture(
        project: &Project,
        results: &CamResults,
        library: &ToolLibrary,
        profile: &PostProcessorProfile,
        limit: Option<usize>,
    ) -> Result<Self, String> {
        let mut operations = Vec::new();
        for (index, operation) in project
            .operations
            .items
            .iter()
            .enumerate()
            .take(limit.map_or(usize::MAX, |index| index.saturating_add(1)))
        {
            if !operation.active {
                continue;
            }
            if operation.status != OperationStatus::Ready {
                return Err(format!("'{}': trayectoria CAM pendiente", operation.name));
            }
            let signature = results
                .simulation_tool_signature(index)
                .ok_or_else(|| format!("'{}': resultado CAM no vigente", operation.name))?;
            if !signature_current(library, operation.tool_id.as_deref(), &signature) {
                return Err(format!(
                    "'{}': geometria de herramienta modificada",
                    operation.name
                ));
            }
            operations.push(BatchOperationStamp {
                index,
                kind: operation.kind.clone(),
                toolpath_id: results.simulation_result_id(index),
                signature,
                tool_number: operation.tool_number,
            });
        }
        if operations.is_empty() {
            return Err("No hay operaciones activas".into());
        }
        Ok(Self {
            profile: profile.clone(),
            limit,
            operations,
        })
    }

    /// Compare only complete preceding operations. The selected operation and
    /// its incoming link have not been executed at this material boundary.
    pub(crate) fn covers_prefix(&self, other: &Self) -> bool {
        self.profile == other.profile && self.operations.starts_with(&other.operations)
    }
    /// Deriva un prefijo logico del lote existente sin recalcular el NC.
    /// Revision::covers_batch_prefix debe haber comprobado el alcance pedido.
    /// None conserva exactamente las operaciones del lote logico actual.
    pub(crate) fn for_prefix_selection(
        &self,
        limit: Option<usize>,
    ) -> Option<(Self, Option<usize>)> {
        self.operations.last()?;
        let operation = match limit {
            Some(index) => Some(self.operations.iter().position(|op| op.index == index)?),
            None => None,
        };
        let mut stamp = self.clone();
        if let Some(operation) = operation {
            stamp.operations.truncate(operation + 1);
        }
        stamp.limit = limit;
        Some((stamp, operation))
    }

    /// Solo metadatos: no se genera NC ni se recorre la trayectoria.
    pub(crate) fn input_boundary(
        &self,
        project: &Project,
        results: &CamResults,
        library: &ToolLibrary,
        post: &PostUi,
        index: usize,
    ) -> Option<usize> {
        let profiles = post.profiles_for_export();
        let profile = profiles.first()?;
        if profile != &self.profile {
            return None;
        }
        let previous = index.checked_sub(1)?;
        let current = Self::capture(project, results, library, profile, Some(previous)).ok()?;
        if current.operations.iter().any(|op| op.toolpath_id.is_none()) {
            return None;
        }
        self.covers_prefix(&current)
            .then_some(current.operations.len())
    }

    /// Seleccion representada por este NC, independiente de la vista.
    pub(crate) fn selection(&self) -> crate::project::selection::Selection {
        use crate::project::selection::Selection;
        self.limit
            .map_or(Selection::Operations, Selection::Operation)
    }

    /// Limite de salida del material para la seleccion actual, sin generar NC.
    pub(crate) fn output_boundary(
        &self,
        project: &Project,
        results: &CamResults,
        library: &ToolLibrary,
        post: &PostUi,
    ) -> Option<usize> {
        use crate::project::selection::Selection;
        let limit = match project.selection {
            Selection::Operations => None,
            Selection::Operation(index)
                if project
                    .operations
                    .items
                    .get(index)
                    .is_some_and(|op| op.active) =>
            {
                Some(index)
            }
            _ => return None,
        };
        let profiles = post.profiles_for_export();
        let current = Self::capture(project, results, library, profiles.first()?, limit).ok()?;
        if current.operations.iter().any(|op| op.toolpath_id.is_none()) {
            return None;
        }
        self.covers_prefix(&current)
            .then_some(current.operations.len())
    }

    pub(crate) fn is_current(
        &self,
        project: &Project,
        results: &CamResults,
        library: &ToolLibrary,
        post: &PostUi,
    ) -> bool {
        post.profiles_for_export().first().is_some_and(|profile| {
            profile == &self.profile
                && Self::capture(project, results, library, profile, self.limit)
                    .is_ok_and(|current| &current == self)
        })
    }
}

pub(crate) struct BatchSimulationInput {
    pub batch: GeneratedBatchNc,
    pub cutters: Vec<CutterSpec>,
    pub tools: Vec<crate::tools::model::Tool>,
    pub stamp: BatchSimulationStamp,
}

#[derive(Clone)]
struct CombinedPreview {
    generated: GeneratedNc,
    line_count: usize,
    tool_change_lines: Vec<(usize, String)>,
    profile_id: String,
    operations: Vec<(usize, ToolSignature, Option<u32>)>,
}
#[derive(Default)]
pub struct NcBatchExportUi {
    open: bool,
    selected_profile: String,
    job: Option<(bool, crate::nc_job::Job<CombinedPreview>)>,
    preview: Option<CombinedPreview>,
    message: String,
    refresh: bool,
}

impl NcBatchExportUi {
    pub fn open_for_batch(&mut self) {
        self.job = None;
        self.open = true;
        self.preview = None;
        self.message.clear();
        self.refresh = true;
    }

    pub fn invalidate(&mut self) {
        self.job = None;
        self.preview = None;
        self.message = "Vista previa invalidada: vuelve a generar el NC conjunto".into();
    }

    fn build_batch(
        project: &Project,
        results: &CamResults,
        profile: &PostProcessorProfile,
        limit: Option<usize>,
        purpose: NcPurpose,
    ) -> Result<(GeneratedBatchNc, Vec<(usize, ToolSignature, Option<u32>)>), String> {
        let _span = crate::diagnostics::Span::event("Worker generar NC conjunto");
        let model = project.model.as_ref().ok_or("No hay modelo STL")?;
        let stock = project.stock.as_ref().ok_or("Define primero el bruto")?;
        let frame = WorkFrame::new(&project.origin, stock, &model.bounds)
            .map_err(|error| format!("Origen CNC: {error}"))?;
        let mut paths: Vec<Vec<PostMove>> = Vec::new();
        let mut identities: Vec<(usize, ToolSignature, Option<u32>)> = Vec::new();
        let mut conditions = Vec::new();
        let mut clearances = Vec::new();
        let mut ended_at_preview = false;

        for (index, operation) in project
            .operations
            .items
            .iter()
            .enumerate()
            .take(limit.map_or(usize::MAX, |index| index.saturating_add(1)))
        {
            if !operation.active {
                continue;
            }
            if ended_at_preview {
                return Err(format!("'{}': la operación anterior solo tiene una vista parcial de diagnóstico", operation.name));
            }
            if operation.status != OperationStatus::Ready {
                return Err(format!(
                    "'{}': calcula primero esta operacion activa",
                    operation.name
                ));
            }
            if operation
                .tool_number
                .is_some_and(|number| !(1..=9999).contains(&number))
            {
                return Err(format!("'{}': numero T fuera de rango", operation.name));
            }
            // La identidad UUID/geometria se comprueba contra SU resultado CAM.
            // No se comparan las fresas de operaciones distintas: T es explicito.
            if purpose == NcPurpose::Export
                && results.get(&index).is_some_and(|r| r.is_experimental())
            {
                return Err(format!(
                    "'{}': trayectoria experimental; exportacion NC deshabilitada",
                    operation.name
                ));
            }
            let current = results
                .tool_signature_for(index, purpose)
                .ok_or_else(|| format!("'{}': procedencia CAM no vigente", operation.name))?;
            if operation.tool_id.as_deref() != Some(current.tool_id.as_str()) {
                return Err(format!(
                    "'{}': la fresa ya no coincide con la calculada",
                    operation.name
                ));
            }
            identities.push((index, current, operation.tool_number));
            let (linked, cutting) = results.result_for(index, purpose).ok_or_else(|| {
                format!("'{}': trayectoria CAM invalida o sin corte", operation.name)
            })?;
            ended_at_preview = results.get(&index).is_some_and(|r| r.is_partial_preview());
            let first = linked.moves.first().ok_or("Trayectoria sin inicio")?;
            let last = linked.moves.last().ok_or("Trayectoria sin fin")?;
            if first.kind != PlannedMoveKind::Approach
                || last.kind != PlannedMoveKind::Retract
                || first.from[2] != linked.clearance_z
                || last.to[2] != linked.clearance_z
            {
                return Err(format!(
                    "'{}': no empieza y termina en Z de despeje",
                    operation.name
                ));
            }
            let configured = cutting
                .require_configured()
                .map_err(|error| format!("'{}': configura F y S: {error}", operation.name))?;
            let work = frame.convert(linked).map_err(|error| {
                format!("'{}': conversion al origen CNC: {error}", operation.name)
            })?;
            let clearance = work
                .moves
                .first()
                .ok_or("Trayectoria transformada vacia")?
                .from_work_mm[2];
            let moves = work
                .moves
                .iter()
                .map(|movement| PostMove {
                    kind: movement.kind,
                    from_work_mm: movement.from_work_mm,
                    to_work_mm: movement.to_work_mm,
                    pass_index: movement.pass_index,
                    feed_mm_min: movement.feed_mm_min,
                    stop_after: movement.stop_after,
                })
                .collect();
            conditions.push(configured);
            clearances.push(clearance);
            paths.push(moves);
        }
        if paths.is_empty() {
            return Err("No hay operaciones activas".into());
        }
        let specs: Vec<PostBatchOperation<'_>> = paths
            .iter()
            .enumerate()
            .map(|(i, path)| PostBatchOperation {
                moves_work_mm: path,
                conditions: conditions[i],
                tool_number: identities[i].2,
                clearance_z_work_mm: clearances[i],
            })
            .collect();
        let generated = match purpose {
            NcPurpose::Export => generate_batch_program_with_provenance(profile, &specs),
            NcPurpose::Simulation => generate_simulation_batch_with_provenance(profile, &specs),
        }
        .map_err(|error| format!("Postprocesado conjunto: {error}"))?;
        Ok((generated, identities))
    }

    pub(crate) fn simulation_input(
        project: &Project,
        results: &CamResults,
        library: &ToolLibrary,
        post: &PostUi,
    ) -> Result<BatchSimulationInput, String> {
        Self::simulation_input_limited(project, results, library, post, None)
    }

    pub(crate) fn simulation_input_until(
        project: &Project,
        results: &CamResults,
        library: &ToolLibrary,
        post: &PostUi,
        index: usize,
    ) -> Result<BatchSimulationInput, String> {
        if !project
            .operations
            .items
            .get(index)
            .is_some_and(|op| op.active)
        {
            return Err("La operacion individual debe estar activa".into());
        }
        Self::simulation_input_limited(project, results, library, post, Some(index))
    }

    fn simulation_input_limited(
        project: &Project,
        results: &CamResults,
        library: &ToolLibrary,
        post: &PostUi,
        limit: Option<usize>,
    ) -> Result<BatchSimulationInput, String> {
        let profiles = post.profiles_for_export();
        let profile = profiles
            .first()
            .ok_or("No hay postprocesador global disponible")?;
        let stamp = BatchSimulationStamp::capture(project, results, library, profile, limit)?;
        let mut cutters = Vec::with_capacity(stamp.operations.len());
        let mut tools = Vec::with_capacity(stamp.operations.len());
        for op in &stamp.operations {
            let tool = library
                .get(&op.signature.tool_id)
                .ok_or("Fresa CAM no disponible")?;
            cutters.push(
                crate::material_ui::supported_spec(tool)
                    .ok_or("Geometria de fresa no valida para simulacion 2.5D")?,
            );
            tools.push(tool.clone());
        }
        let (batch, _) =
            Self::build_batch(project, results, profile, limit, NcPurpose::Simulation)?;
        Ok(BatchSimulationInput {
            batch,
            cutters,
            tools,
            stamp,
        })
    }

    fn generate_current(
        project: &Project,
        results: &CamResults,
        profile: &PostProcessorProfile,
    ) -> Result<CombinedPreview, String> {
        let (batch, identities) =
            Self::build_batch(project, results, profile, None, NcPurpose::Export)?;
        let generated = batch.into_nc();
        // Los eventos T y M6 solo representan solicitudes del programa;
        // interpretar el texto no equivale a simular el cambio fisico.
        let initial = NcInitialState {
            position_work_mm: generated.required_first_move_position_work_mm,
            units: NcUnits::Millimeters,
            distance_mode: NcDistanceMode::Absolute,
            feed_mm_min: None,
            spindle_rpm: None,
            spindle_mode: NcSpindleMode::Stopped,
            tool_number: None,
        };
        interpret_program(&generated.text, initial)
            .map_err(|error| format!("El NC definitivo no se puede interpretar: {error}"))?;
        let mut line_count = 0;
        let mut tool_change_lines = Vec::new();
        for (index, line) in generated.text.lines().enumerate() {
            line_count = index + 1;
            if line.trim_end().ends_with(" M6") {
                tool_change_lines.push((index + 1, line.to_owned()));
            }
        }
        Ok(CombinedPreview {
            generated,
            line_count,
            tool_change_lines,
            profile_id: profile.id.clone(),
            operations: identities,
        })
    }
    fn save_prepared(
        &mut self,
        ctx: &egui::Context,
        current: CombinedPreview,
        profile: &PostProcessorProfile,
    ) -> Result<(), String> {
        let original = self.preview.as_ref().ok_or("Genera la vista previa")?;
        if original.profile_id != profile.id {
            return Err("El postprocesador ha cambiado; regenera el NC".into());
        }
        if original.generated != current.generated || original.operations != current.operations {
            self.invalidate();
            return Err(
                "Las operaciones, sus herramientas o el NC han cambiado; regenera la vista previa"
                    .into(),
            );
        }
        let filename = format!("lagucam_conjunto.{}", profile.extension);
        let path = crate::local_nc_files::export_path(ctx, &filename, &profile.extension)?;
        let Some(path) = path else {
            return Ok(());
        };
        if !path
            .extension()
            .and_then(|value| value.to_str())
            .is_some_and(|ext| ext.eq_ignore_ascii_case(&profile.extension))
        {
            return Err(format!("Selecciona un archivo .{}", profile.extension));
        }
        crate::portable::atomic_write(&path, current.generated.text.as_bytes())?;
        self.message = format!("NC conjunto guardado: {}", path.display());
        Ok(())
    }

    fn start_job(
        &mut self,
        project: &Project,
        results: &CamResults,
        library: &ToolLibrary,
        post: &PostUi,
        profile: &PostProcessorProfile,
        save: bool,
    ) -> Result<(), String> {
        use crate::nc_job::{Job, Revision, Scope};
        if self.job.is_some() {
            return Err("Ya se esta preparando NC conjunto".into());
        }
        let scope = Scope::Prefix(None);
        let revision = Revision::capture(project, results, library, post, scope);
        let results = scope.snapshot(project, results);
        let project = project.clone();
        let profile = profile.clone();
        let labels: &'static [&'static str] = if save {
            &["Regenerando NC conjunto para exportar"]
        } else {
            &["Generando e interpretando NC conjunto"]
        };
        let job = Job::start(revision, labels, move |_| {
            Self::generate_current(&project, &results, &profile)
        })?;
        self.job = Some((save, job));
        self.message.clear();
        Ok(())
    }

    fn poll_job(
        &mut self,
        ui: &mut egui::Ui,
        project: &Project,
        results: &CamResults,
        library: &ToolLibrary,
        post: &PostUi,
    ) {
        let Some((_, job)) = self.job.as_ref() else {
            return;
        };
        let current = job.revision.current(project, results, library, post);
        if !current {
            job.cancel();
        }
        let Some(result) = job.poll(ui.ctx()) else {
            job.show(ui);
            return;
        };
        let (save, _) = self.job.take().expect("Trabajo NC conjunto pendiente");
        let result = if !current {
            Err("Entradas NC modificadas; resultado descartado".into())
        } else {
            result.and_then(|preview| {
                if preview.profile_id != self.selected_profile {
                    return Err("Post modificado durante la preparacion".into());
                }
                if save {
                    let profiles = post.profiles_for_export();
                    let profile = profiles
                        .iter()
                        .find(|p| p.id == self.selected_profile)
                        .ok_or("El perfil ha desaparecido")?;
                    self.save_prepared(ui.ctx(), preview, profile)
                } else {
                    self.preview = Some(preview);
                    self.message.clear();
                    Ok(())
                }
            })
        };
        if let Err(error) = result {
            self.message = format!("ERROR: {error}");
        }
        ui.ctx().request_repaint();
    }
    pub fn show(
        &mut self,
        ctx: &egui::Context,
        project: &Project,
        results: &CamResults,
        library: &ToolLibrary,
        post: &PostUi,
        machine_ui: &crate::machine_ui::MachineUi,
    ) {
        if !self.open {
            return;
        }
        let mut open = self.open;
        egui::Window::new("NC conjunto - Operaciones")
            .open(&mut open)
            .default_size([660.0, 500.0])
            .min_width(540.0)
            .resizable(true)
            .show(ctx, |ui| {
                let profiles = post.profiles_for_export();
                if !profiles.iter().any(|profile| profile.id == self.selected_profile) {
                    self.selected_profile = profiles.first().map_or_else(String::new, |p| p.id.clone());
                    self.invalidate();
                }
                ui.heading("Programa NC conjunto");
                if let Some(active) = profiles.first() {
                    ui.label(format!("Postprocesador global: {}", active.name));
                } else {
                    ui.colored_label(egui::Color32::LIGHT_RED, "\u{2716} Postprocesador global no disponible");
                }
                ui.small(format!("Maquina global: {}", machine_ui.display_name()));
                self.poll_job(ui, project, results, library, post);
                if ui.add_enabled(!profiles.is_empty() && self.job.is_none(), egui::Button::new("Regenerar NC conjunto")).clicked() {
                    self.refresh = true;
                }
                if self.refresh {
                    self.refresh = false;
                    self.preview = None;
                    if let Some(profile) = profiles.iter().find(|p| p.id == self.selected_profile) {
                        if let Err(error) = self.start_job(project, results, library, post, profile, false) {
                            self.message = format!("ERROR: {error}");
                        }
                    }
                }
                if self.message.starts_with("ERROR")
                    || self.message.starts_with("Vista previa invalidada")
                {
                    ui.colored_label(
                        egui::Color32::LIGHT_RED,
                        format!("\u{2716} {}", self.message),
                    );
                } else if !self.message.is_empty() {
                    ui.small(&self.message);
                }
                ui.separator();
                if let Some(preview) = &self.preview {
                    let result = &preview.generated;
                    let requested = preview.operations.iter().filter(|(_, _, t)| t.is_some()).count();
                    ui.label(format!(
                        "{} operaciones · {} solicitudes de cambio T/M6 · {} movimientos · {} lineas NC",
                        preview.operations.len(), requested, result.cam_move_count, preview.line_count
                    ))
                    .on_hover_text("NC definitivo interpretado; no verifica fijaciones, limites fisicos ni la ejecucion real de M6.");
                    ui.label(format!("Programa: {} bytes", result.text.len()));
                    let start = result.required_first_move_position_work_mm;
                    ui.label(format!(
                        "\u{24d8} Posicion inicial teorica para simular: X{:.3} Y{:.3} Z{:.3} mm (coordenadas de trabajo).",
                        start[0], start[1], start[2]
                    ));
                    ui.separator();
                    ui.strong("Operaciones incluidas en el NC generado:");
                    for (order, (index, _, requested_t)) in preview.operations.iter().enumerate() {
                        let name = project.operations.items.get(*index)
                            .map_or("(operacion eliminada)", |operation| operation.name.as_str());
                        let tool = requested_t.map_or_else(
                            || "sin solicitud de cambio".to_owned(),
                            |number| format!("T{number} M6"),
                        );
                        ui.label(format!("{}. {}  |  {}", order + 1, name, tool));
                    }
                    ui.collapsing("Solicitudes T/M6 realmente emitidas en el NC", |ui| {
                        if requested > 0 {
                            ui.small("Cada T solicita M6, incluso si se repite. El controlador debe devolver la posicion de trabajo esperada tras el cambio.");
                        }
                        for (line_number, line) in &preview.tool_change_lines {
                            ui.monospace(format!("Linea {}: {}", line_number, line));
                        }
                        if preview.tool_change_lines.is_empty() {
                            ui.small("No hay solicitudes M6 en el texto NC.");
                        }
                    });
                    ui.collapsing("Inicio del G-code (primeras 45 lineas)", |ui| {
                        let excerpt = result.text.lines().take(45).collect::<Vec<_>>().join("\n");
                        egui::ScrollArea::vertical().max_height(210.0).show(ui, |ui| {
                            ui.monospace(excerpt);
                        });
                    });
                    ui.collapsing("Final del G-code (ultimas 60 lineas)", |ui| {
                        let mut lines = result.text.lines().rev().take(60).collect::<Vec<_>>();
                        lines.reverse();
                        let excerpt = lines.join("\n");
                        egui::ScrollArea::vertical().max_height(210.0).show(ui, |ui| {
                            ui.monospace(excerpt);
                        });
                    });
                    ui.separator();
                    crate::local_nc_files::destination(ui, "combined");
                    let profile = profiles.iter().find(|p| p.id == self.selected_profile);
                    if ui.add_enabled(profile.is_some() && self.job.is_none(), egui::Button::new("Exportar NC conjunto")).clicked()
                        && let Some(profile) = profile
                        && let Err(error) = self.start_job(project, results, library, post, profile, true)
                    {
                        self.message = format!("ERROR: {error}");
                    }
                }
            });
        if !open {
            self.job = None;
        }
        self.open = open;
    }
}
