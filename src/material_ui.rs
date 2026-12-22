//! P2-D2: previsualizacion de material 2.5D a partir del G-code interpretado.
//! Resolucion del calculo independiente del tamano STL; dibujo desacoplado y
//! simplificado para no crear cientos de miles de triangulos egui por frame.

use crate::simulation_clock::{ClockState, CompactPlaybackClock};
use crate::sparse_runtime::SparseRuntime;
use crate::sparse_scene_gpu::Surface;
use crate::{
    project::{Project, cam_coordinates::WorkFrame},
    tools::model::{Tool, ToolGeometry, ToolLibrary},
};
use cam_libre_visor::cam_geometry::tool_profile::CutterGeometry;
use cam_libre_visor::sparse_material::MaterialRegion;
use cam_libre_visor::{
    material_sim::{
        CutSegment, CutterShape, CutterSpec, MaterialHeightfield, MaterialProgram, StockBox,
        segments_from_trace,
    },
    nc_contract::NcTrace,
    sparse_material::{
        MaterialCacheContext, MaterialOperationKey, MaterialPrefixCache, PlaybackCutWindow,
        SparseConfig, SparseMaterial,
    },
};
use eframe::egui;
use std::cell::RefCell;
use std::collections::BTreeMap;
use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicUsize, Ordering},
        mpsc::{self, Receiver, TryRecvError},
    },
    time::Duration,
};

/// La procedencia se publica bajo el mismo bloqueo que los prefijos NC.
pub(crate) struct NcPrefixState {
    pub cache: MaterialPrefixCache,
    pub stamp: Arc<crate::cam_combined_nc::BatchSimulationStamp>,
    pub context: MaterialCacheContext,
    pub spacing_mm: f64,
}

enum MaterialResult {
    Dense(MaterialHeightfield),
    Sparse(SparseMaterial, Vec<CutSegment>),
    BatchProgressive(SparseMaterial, Arc<MaterialProgram>),
    LocalProgressive(SparseMaterial, Arc<MaterialProgram>, usize),
}

struct MaterialJob {
    rx: Receiver<Result<MaterialResult, String>>,
    cancel: Arc<AtomicBool>,
    progress: Arc<AtomicUsize>,
    total: Arc<AtomicUsize>,
}

#[derive(Clone, Debug, PartialEq)]
struct Snapshot {
    tool: Tool,
    stock: StockBox,
}

pub struct MaterialUi {
    selected_tool_id: Option<String>,
    resolution: usize,
    use_sparse: bool,
    final_only: bool,
    spacing_mm: f64,
    visible: bool,
    isolated_view: bool,
    history_budget_mib: usize,
    field: Option<MaterialHeightfield>,
    sparse_field: Option<Arc<SparseMaterial>>,
    sparse_segments: Vec<CutSegment>,
    sparse_cache: RefCell<Option<(f64, Arc<Surface>)>>,
    sparse_runtime: Option<SparseRuntime>,
    sparse_display_cursor: f64,
    sparse_cut_window: PlaybackCutWindow,
    sparse_pending: RefCell<BTreeMap<(usize, usize), MaterialRegion>>,
    job: Option<MaterialJob>,
    snapshot: Option<Snapshot>,
    message: String,
}

impl Default for MaterialUi {
    fn default() -> Self {
        Self {
            selected_tool_id: None,
            resolution: 256,
            use_sparse: true,
            final_only: false,
            spacing_mm: 0.05,
            visible: true,
            isolated_view: true,
            history_budget_mib: 256,
            field: None,
            sparse_field: None,
            sparse_segments: Vec::new(),
            sparse_cache: RefCell::new(None),
            sparse_runtime: None,
            sparse_display_cursor: 0.0,
            sparse_cut_window: PlaybackCutWindow::default(),
            sparse_pending: RefCell::new(BTreeMap::new()),
            job: None,
            snapshot: None,
            message: String::new(),
        }
    }
}

pub(crate) fn supported_spec(tool: &Tool) -> Option<CutterSpec> {
    let shape = match &tool.geometry {
        ToolGeometry::Flat { .. } => CutterShape::Flat,
        ToolGeometry::BallNose { .. } => CutterShape::Ball,
        ToolGeometry::BullNose {
            cutting_diameter_mm,
            corner_radius_mm,
        } => CutterShape::Profile(CutterGeometry::BullNose {
            diameter_model: *cutting_diameter_mm,
            corner_radius_model: *corner_radius_mm,
        }),
        ToolGeometry::VBit {
            cutting_diameter_mm,
            included_angle_deg,
        } => CutterShape::Profile(CutterGeometry::VBit {
            diameter_model: *cutting_diameter_mm,
            included_angle_deg: *included_angle_deg,
        }),
        ToolGeometry::ConicalFlat {
            cutting_diameter_mm,
            tip_diameter_mm,
            included_angle_deg,
        } => CutterShape::Profile(CutterGeometry::ConicalFlat {
            diameter_model: *cutting_diameter_mm,
            tip_diameter_model: *tip_diameter_mm,
            included_angle_deg: *included_angle_deg,
        }),
        ToolGeometry::ConicalBall {
            cutting_diameter_mm,
            tip_sphere_radius_mm,
            included_angle_deg,
        } => CutterShape::Profile(CutterGeometry::ConicalBall {
            diameter_model: *cutting_diameter_mm,
            tip_sphere_radius_model: *tip_sphere_radius_mm,
            included_angle_deg: *included_angle_deg,
        }),
    };
    tool.validate().ok()?;
    Some(CutterSpec {
        shape,
        diameter_mm: tool.geometry.diameter_mm(),
        cutting_length_mm: tool.cutting_length_mm,
    })
}

impl MaterialUi {
    /// Preparar el material desde el mismo NC interpretado que se reproduce.
    /// Si la geometria de la fresa no es compatible, el reproductor continua
    /// mostrando la trayectoria sin inventar una fresa equivalente.
    pub fn prepare_compact(
        &mut self,
        project: &Project,
        library: &ToolLibrary,
        trace: &Arc<NcTrace>,
    ) -> Result<(), String> {
        self.use_sparse = true;
        self.visible = true;
        self.start_impl(project, library, trace, true)
    }

    /// Progressive playback of the full batch, from the original stock.
    pub(crate) fn prepare_batch_progressive(
        &mut self,
        project: &Project,
        program: Arc<MaterialProgram>,
    ) -> Result<(), String> {
        self.clear();
        let stock = project.stock.as_ref().ok_or("Define un bruto")?;
        let stock_spec = StockBox {
            min_mm: stock.min,
            size_mm: stock.size,
        };
        stock_spec.validate()?;
        let cutter = program
            .intervals()
            .first()
            .ok_or("NC conjunto sin herramientas")?
            .cutter;
        let total = program.segments().len();
        if total == 0 {
            return Err("NC conjunto sin movimientos".into());
        }
        self.selected_tool_id = None;
        self.use_sparse = true;
        self.visible = true;
        self.final_only = false;
        let spacing_mm = self.spacing_mm;
        let budget_mib = self.history_budget_mib;
        let cancel = Arc::new(AtomicBool::new(false));
        let progress = Arc::new(AtomicUsize::new(0));
        let worker_cancel = Arc::clone(&cancel);
        let (tx, rx) = mpsc::channel();
        std::thread::Builder::new().name("lagucam-heightfield-batch".into())
            .spawn(move || {
                let result = (|| -> Result<MaterialResult, String> {
                    let _span = crate::diagnostics::Span::event("Worker preparar y calcular material");
                    let field = SparseMaterial::new(SparseConfig {
                        stock: stock_spec, cutter, spacing_mm, checkpoint_every: 25,
                        max_checkpoints: 4, height_budget_mib: budget_mib,
                    })?;
                    let nodes = field.cells()[0].checked_mul(field.cells()[1])
                        .ok_or("Rejilla XY demasiado grande")?;
                    if nodes > 32_000_000 {
                        return Err(format!("El bruto requiere {nodes} alturas; el visor admite 32 millones. Aumenta el paso XY."));
                    }
                    if worker_cancel.load(Ordering::Relaxed) {
                        return Err("Calculo cancelado".into());
                    }
                    Ok(MaterialResult::BatchProgressive(field, program))
                })();
                crate::diagnostics::record(format!("Material trabajador: {}", if result.is_ok() { "resultado disponible" } else { "error o cancelación" }));
                let _ = tx.send(result);
            }).map_err(|error| format!("No se pudo iniciar simulacion: {error}"))?;
        self.job = Some(MaterialJob {
            rx,
            cancel,
            progress,
            total: Arc::new(AtomicUsize::new(total)),
        });
        self.message = "Preparando reproduccion multiherramienta".into();
        Ok(())
    }

    /// Resolve only the needed NC prefixes. Cache is owned by the playback UI,
    /// survives closing the session, and contains only completed operation states.
    /// The local playback starts at the selected operation's accumulated input.
    pub(crate) fn prepare_local(
        &mut self,
        project: &Project,
        program: Arc<MaterialProgram>,
        operation: usize,
        cache: Arc<std::sync::Mutex<Option<NcPrefixState>>>,
        stamp: crate::cam_combined_nc::BatchSimulationStamp,
        context: MaterialCacheContext,
        keys: Vec<MaterialOperationKey>,
        final_only: bool,
        cache_only: bool,
    ) -> Result<(), String> {
        let span = program
            .intervals()
            .get(operation)
            .ok_or("Operacion NC fuera de rango")?;
        if keys.len() != program.operation_count() {
            return Err("Procedencia NC incompleta".into());
        }
        let cutter = span.cutter;
        let range = program
            .operation_range(operation)
            .ok_or("Operacion NC fuera de rango")?;
        let total = if final_only { range.end } else { range.start };
        let stock = project.stock.as_ref().ok_or("Define un bruto")?;
        let stock_spec = StockBox {
            min_mm: stock.min,
            size_mm: stock.size,
        };
        stock_spec.validate()?;
        self.clear();
        self.use_sparse = true;
        self.visible = true;
        self.final_only = final_only;
        self.selected_tool_id = None;
        let config = SparseConfig {
            stock: stock_spec,
            cutter: program.intervals()[0].cutter,
            spacing_mm: self.spacing_mm,
            checkpoint_every: 25,
            max_checkpoints: 4,
            height_budget_mib: self.history_budget_mib,
        };
        // Grid allocation and preflight belong to the worker.
        let retention_mib = self.history_budget_mib;
        let cancel = Arc::new(AtomicBool::new(false));
        let progress = Arc::new(AtomicUsize::new(0));
        let worker_cancel = Arc::clone(&cancel);
        let worker_progress = Arc::clone(&progress);
        let (tx, rx) = mpsc::channel();
        std::thread::Builder::new()
            .name("lagucam-heightfield-prefix".into())
            .spawn(move || {
                let result = (|| -> Result<MaterialResult, String> {
                    let _span =
                        crate::diagnostics::Span::event("Worker preparar y calcular material");
                    if worker_cancel.load(Ordering::Relaxed) {
                        return Err("Calculo cancelado".into());
                    }
                    let probe = SparseMaterial::new(config)?;
                    let nodes = probe.cells()[0].checked_mul(probe.cells()[1])
                        .ok_or("Rejilla XY demasiado grande")?;
                    if nodes > 32_000_000 {
                        return Err(format!("El bruto requiere {nodes} alturas; el visor admite 32 millones. Aumenta el paso XY."));
                    }
                    if cache_only && operation == 0 {
                        if worker_cancel.load(Ordering::Relaxed) {
                            return Err("Calculo cancelado".into());
                        }
                        crate::diagnostics::record("[HF INPUT] bruto inicial");
                        return Ok(MaterialResult::LocalProgressive(
                            probe.into_playback_base(cutter)?,
                            program,
                            operation,
                        ));
                    }
                    drop(probe);
                    if worker_cancel.load(Ordering::Relaxed) {
                        return Err("Calculo cancelado".into());
                    }
                    let mut guard = cache.lock().map_err(|_| "Cache de material bloqueada")?;
                    if worker_cancel.load(Ordering::Relaxed) {
                        return Err("Calculo cancelado".into());
                    }
                    if cache_only {
                        // La seleccion no sincroniza ni reconstruye prefijos ausentes.
                        let state = guard.as_ref().filter(|state| {
                            state.stamp.covers_prefix(&stamp)
                                && state.cache.matches_nc_prefix(config, context, &keys)
                        }).ok_or("Material de entrada no retenido; pulsa Calcular material")?;
                        let field = state.cache.restore(operation)?
                            .ok_or("Material de entrada no retenido; pulsa Calcular material")?;
                        if worker_cancel.load(Ordering::Relaxed) {
                            return Err("Calculo cancelado".into());
                        }
                        worker_progress.store(total, Ordering::Relaxed);
                        crate::diagnostics::record("[HF INPUT] prefix=hit");
                        return Ok(MaterialResult::LocalProgressive(
                            field.into_playback_base(cutter)?,
                            program,
                            operation,
                        ));
                    }
                    if guard.is_none() {
                        let mut initial =
                            MaterialPrefixCache::new(config, context, retention_mib, 32)?;
                        initial.synchronize(config, context, &keys)?;
                        *guard = Some(NcPrefixState {
                            cache: initial,
                            stamp: Arc::new(stamp.clone()),
                            context,
                            spacing_mm: config.spacing_mm,
                        });
                    } else if let Some(state) = guard.as_mut() {
                        if !state.stamp.covers_prefix(&stamp)
                            || !state.cache.matches_nc_prefix(config, context, &keys)
                        {
                            state.cache.synchronize(config, context, &keys)?;
                            state.stamp = Arc::new(stamp);
                            state.context = context;
                            state.spacing_mm = config.spacing_mm;
                        }
                    }
                    let current = guard.as_mut().ok_or("Cache NC ausente")?;
                    let field = if final_only {
                        current.cache.resolve_nc_prefix(
                            &program,
                            operation + 1,
                            &worker_cancel,
                            &worker_progress,
                        )?
                    } else {
                        current.cache.resolve_nc_playback_input(
                            &program,
                            operation,
                            &worker_cancel,
                            &worker_progress,
                        )?
                    };
                    if worker_cancel.load(Ordering::Relaxed) {
                        return Err("Calculo cancelado".into());
                    }
                    if final_only {
                        Ok(MaterialResult::Sparse(field, Vec::new()))
                    } else {
                        Ok(MaterialResult::LocalProgressive(
                            field.into_playback_base(cutter)?,
                            program,
                            operation,
                        ))
                    }
                })();
                crate::diagnostics::record(format!(
                    "Material trabajador: {}",
                    if result.is_ok() {
                        "resultado disponible"
                    } else {
                        "error o cancelación"
                    }
                ));
                let _ = tx.send(result);
            })
            .map_err(|error| format!("No se pudo iniciar simulacion: {error}"))?;
        self.job = Some(MaterialJob {
            rx,
            cancel,
            progress,
            total: Arc::new(AtomicUsize::new(total)),
        });
        self.message = "Preparando material acumulado desde el NC definitivo".into();
        Ok(())
    }

    /// Cambia al motor G3 de reproduccion, partiendo de un bruto intacto.
    /// No altera el NC ni la operacion de origen.
    pub fn prepare_progressive_compact(
        &mut self,
        project: &Project,
        library: &ToolLibrary,
        trace: &Arc<NcTrace>,
    ) -> Result<(), String> {
        self.use_sparse = true;
        self.visible = true;
        self.start_impl(project, library, trace, false)
    }

    /// El boton Reproducir se habilita solo cuando el trabajador G3 esta listo.
    pub fn progressive_ready(&self) -> bool {
        self.sparse_runtime.is_some() && !self.message.starts_with("ERROR")
    }
    pub(crate) fn compact_clock_state(&self) -> Option<ClockState> {
        self.sparse_runtime.as_ref()?.clock_state()
    }

    pub(crate) fn install_compact_clock(&self, clock: CompactPlaybackClock) {
        if let Some(runtime) = &self.sparse_runtime {
            runtime.install_clock(clock);
        }
    }

    pub(crate) fn update_compact_clock(
        &self,
        playing: Option<bool>,
        speed: Option<f64>,
        seek: Option<f64>,
    ) {
        if let Some(runtime) = &self.sparse_runtime {
            runtime.update_clock(playing, speed, seek);
        }
    }

    fn queue_pending_regions(&self, regions: Vec<MaterialRegion>) {
        let mut pending = self.sparse_pending.borrow_mut();
        for region in regions {
            pending.insert((region.x, region.y), region);
        }
    }

    /// El visor compacto mantiene al dia el material incluso sin panel inferior.
    pub fn tick_compact(
        &mut self,
        ctx: &egui::Context,
        project: &Project,
        library: &ToolLibrary,
        playhead: f64,
    ) {
        self.refresh(project, library);
        self.poll(ctx);
        if let Some(field) = &mut self.field {
            field.seek(playhead);
        }
        self.tick_sparse_worker(ctx, playhead);
    }
    fn tick_sparse_worker(&mut self, ctx: &egui::Context, playhead: f64) {
        if self.message.starts_with("ERROR") {
            return;
        }
        let Some(runtime) = self.sparse_runtime.as_ref() else {
            return;
        };
        // The compact worker owns its clock once prepared. The technical NC
        // player and the initial preparation still use explicit requests.
        if runtime.clock_state().is_none() {
            runtime.request(playhead);
        }
        // Procesar lotes entregados, sin esperar al hilo de simulacion.
        for _ in 0..12 {
            match runtime.receive() {
                Ok(Some(frame)) => {
                    let changed_blocks = frame.regions.len();
                    self.sparse_display_cursor = frame.cursor;
                    self.sparse_cut_window = frame.cut_window;
                    if let Some((_, surface)) = self.sparse_cache.borrow().as_ref() {
                        surface.queue_regions(frame.regions);
                    } else {
                        self.queue_pending_regions(frame.regions);
                    }
                    self.message = format!(
                        "Material NC {:.2} / {:.2} | {} bloques modificados",
                        frame.cursor, playhead, changed_blocks
                    );
                    ctx.request_repaint();
                }
                Ok(None) => break,
                Err(error) => {
                    runtime.update_clock(Some(false), None, None);
                    self.message = format!("ERROR trabajador de material: {error}");
                    break;
                }
            }
        }
        ctx.request_repaint_after(Duration::from_millis(24));
    }
    /// Clasificacion geometrica del movimiento NC confirmado (local).
    pub(crate) fn playback_removed(&self, index: usize) -> Option<bool> {
        if self.sparse_runtime.is_none() {
            return None;
        }
        self.sparse_cut_window.removed(index)
    }

    /// Herramienta y altura deben mostrar el mismo estado NC confirmado.
    /// El reloj puede solicitar estados futuros, pero no adelantamos la fresa.
    pub fn visual_cursor(&self, requested: f64) -> f64 {
        if self.visible && self.sparse_runtime.is_some() {
            self.sparse_display_cursor
        } else {
            requested
        }
    }
    /// Estado visible incluso con reproductor NC compacto.
    /// Solo trabajos de preparacion/calculo, no reproduccion normal.
    pub fn processing_progress(&self) -> Option<(&'static str, Option<f32>)> {
        let job = self.job.as_ref()?;
        if self.use_sparse && !self.final_only {
            Some(("Preparando simulación…", None))
        } else {
            let total = job.total.load(Ordering::Relaxed);
            let fraction = (total > 0).then(|| {
                (job.progress.load(Ordering::Relaxed) as f32 / total as f32).clamp(0.0, 1.0)
            });
            Some(("Calculando simulación…", fraction))
        }
    }

    /// Diferencia entre el cursor solicitado y el ultimo material recibido.
    pub fn cursor_update_pending(&self, requested: f64) -> bool {
        self.visible
            && self.sparse_runtime.is_some()
            && !self.message.starts_with("ERROR")
            && self.sparse_display_cursor != requested
    }

    pub fn compact_status(&self) -> String {
        if let Some(job) = &self.job {
            return format!(
                "Material: calculando {} / {} movimientos NC",
                job.progress.load(Ordering::Relaxed),
                job.total.load(Ordering::Relaxed)
            );
        }
        if self.sparse_field.is_some() {
            return format!("Material disperso: {}", self.message);
        }
        if self.field.is_some() {
            return format!("Material clasico: {}", self.message);
        }
        if !self.message.is_empty() {
            return self.message.clone();
        }
        "Material: no calculado; bruto provisional".into()
    }
    /// Al cambiar de programa, no reutilizar una seleccion de su programa anterior.
    /// Para NC generado se propone la fresa de su operacion; se puede cambiar a mano.
    pub fn select_source_tool(&mut self, tool_id: Option<&str>) {
        self.clear();
        self.selected_tool_id = tool_id.map(str::to_owned);
    }

    pub fn selected_tool_id(&self) -> Option<&str> {
        self.selected_tool_id.as_deref()
    }

    /// Vista aislada solo si existe material calculado y visible.
    /// La herramienta tiene la misma identidad y geometria que la simulacion calculada.
    /// Si el resultado se invalida, no se muestra una fresa obsoleta.
    pub fn simulated_tool(&self) -> Option<&Tool> {
        if !self.visible {
            return None;
        }
        self.snapshot.as_ref().map(|snapshot| &snapshot.tool)
    }
    /// El material calculado ya sincronizado con el cursor NC; nunca devuelve un job parcial.
    pub fn render_field(&self) -> Option<&MaterialHeightfield> {
        if !self.visible || self.job.is_some() {
            return None;
        }
        self.field.as_ref()
    }
    pub fn isolated_view_active(&self) -> bool {
        self.isolated_view
            && self.visible
            && (self.field.is_some() || self.sparse_field.is_some())
            && self.job.is_none()
    }

    /// La superficie CPU solo se reconstruye si cambia el cursor NC.
    /// El renderer conserva los buffers GPU al mover la camara.
    /// Rejilla implicita y textura residentes: se construye SOLO al iniciar sesion.
    pub fn render_sparse_surface(&self, project: &Project) -> Result<Option<Arc<Surface>>, String> {
        let _span = crate::diagnostics::Span::slow("UI preparar superficie material");
        if !self.visible || self.job.is_some() {
            return Ok(None);
        }
        let Some(field) = self.sparse_field.as_ref() else {
            return Ok(None);
        };
        if let Some((_, existing)) = self.sparse_cache.borrow().as_ref() {
            return Ok(Some(Arc::clone(existing)));
        }
        let built = Arc::new(Surface::build(project, field)?);
        built.queue_regions(
            std::mem::take(&mut *self.sparse_pending.borrow_mut())
                .into_values()
                .collect(),
        );
        *self.sparse_cache.borrow_mut() = Some((0.0, Arc::clone(&built)));
        Ok(Some(built))
    }

    /// Solo estado final publicado, no la base provisional de reproduccion.
    /// Restituir un resultado final cuya procedencia ya comprobo el reproductor.
    /// Solo reconstruye el envio al visor; no interpreta ni barre el NC.
    pub(crate) fn restore_compact_final(
        &mut self,
        project: &Project,
        library: &ToolLibrary,
        field: Arc<SparseMaterial>,
    ) -> Result<(), String> {
        let stock = project.stock.as_ref().ok_or("Define un bruto")?;
        if field.stock()
            != (StockBox {
                min_mm: stock.min,
                size_mm: stock.size,
            })
        {
            return Err("Bruto del resultado final incompatible".into());
        }
        let snapshot = if self.selected_tool_id.is_some() {
            Some(
                self.current_snapshot(project, library)
                    .ok_or("Fresa del resultado final no disponible")?,
            )
        } else {
            None
        };
        self.clear(); // cancela exclusivamente el trabajo/estado temporal
        self.use_sparse = true;
        self.visible = true;
        self.final_only = true;
        self.snapshot = snapshot;
        self.sparse_pending.borrow_mut().clear();
        self.queue_pending_regions(field.all_regions());
        self.sparse_field = Some(field);
        self.message = "Resultado final recuperado de cache".into();
        Ok(())
    }

    /// Arc evita duplicar tiles al analizar en otro hilo.
    pub(crate) fn final_sparse_field(&self) -> Option<Arc<SparseMaterial>> {
        if !self.final_only || self.job.is_some() || self.sparse_runtime.is_some() {
            return None;
        }
        self.sparse_field.clone()
    }

    pub(crate) fn spacing_mm(&self) -> f64 {
        self.spacing_mm
    }

    /// Shared resolution control for both NC interfaces; callers rebuild material.
    pub fn spacing_selector(&mut self, ui: &mut egui::Ui) -> bool {
        let previous = self.spacing_mm;
        egui::ComboBox::from_id_salt("material_spacing_xy")
            .selected_text(format!("{} mm", self.spacing_mm))
            .show_ui(ui, |ui| {
                for step in [0.025, 0.05, 0.10, 0.20, 0.255, 0.50] {
                    ui.selectable_value(&mut self.spacing_mm, step, format!("{step} mm"));
                }
            })
            .response
            .on_hover_text("Resolucion XY del material simulado; no modifica el CAM");
        self.spacing_mm != previous
    }

    pub fn clear(&mut self) {
        self.final_only = false;
        if let Some(job) = self.job.take() {
            job.cancel.store(true, Ordering::Relaxed);
        }
        self.field = None;
        self.sparse_field = None;
        self.sparse_segments.clear();
        self.sparse_runtime = None;
        self.sparse_display_cursor = 0.0;
        self.sparse_cut_window = PlaybackCutWindow::default();
        self.sparse_pending.borrow_mut().clear();
        *self.sparse_cache.borrow_mut() = None;
        self.snapshot = None;
        self.message.clear();
    }

    fn current_snapshot(&self, project: &Project, library: &ToolLibrary) -> Option<Snapshot> {
        let tool = library.get(self.selected_tool_id.as_ref()?).cloned()?;
        let stock = project.stock.as_ref()?;
        Some(Snapshot {
            tool,
            stock: StockBox {
                min_mm: stock.min,
                size_mm: stock.size,
            },
        })
    }

    fn start(
        &mut self,
        project: &Project,
        library: &ToolLibrary,
        trace: &Arc<NcTrace>,
    ) -> Result<(), String> {
        self.start_impl(project, library, trace, false)
    }

    fn start_impl(
        &mut self,
        project: &Project,
        library: &ToolLibrary,
        trace: &Arc<NcTrace>,
        final_only: bool,
    ) -> Result<(), String> {
        self.clear();
        self.final_only = final_only;
        let snapshot = self
            .current_snapshot(project, library)
            .ok_or("Selecciona una fresa y define un bruto")?;
        let cutter = supported_spec(&snapshot.tool)
            .ok_or("Geometria de fresa no valida para simulacion 2.5D")?;
        snapshot.stock.validate()?;
        let model = project.model.as_ref().ok_or("Abre un modelo STL")?;
        let stock = project.stock.as_ref().ok_or("Define un bruto")?;
        // Debe coincidir con el limite de 3 ejes del postprocesador.
        WorkFrame::new(&project.origin, stock, &model.bounds)
            .map_err(|error| format!("Origen CNC incompatible con 3 ejes: {error}"))?;
        let diag =
            final_only && std::env::var_os("LAGUCAM_HEIGHTFIELD_DIAG").is_some_and(|v| v == "1");
        // Share the immutable trace; converting millions of moves on the UI was blocking.
        let trace = Arc::clone(trace);
        let origin = project.origin.clone();
        let bounds = model.bounds;
        let stock = stock.clone();
        let total = Arc::new(AtomicUsize::new(0));
        let worker_total = total.clone();
        let resolution = self.resolution;
        let budget_mib = self.history_budget_mib;
        let use_sparse = self.use_sparse;
        let spacing_mm = self.spacing_mm;
        let stock_spec = snapshot.stock;
        let cancel = Arc::new(AtomicBool::new(false));
        let progress = Arc::new(AtomicUsize::new(0));
        let worker_cancel = Arc::clone(&cancel);
        let worker_progress = Arc::clone(&progress);
        let (tx, rx) = mpsc::channel();
        std::thread::Builder::new()
            .name("lagucam-heightfield".into())
            .spawn(move || {
                let result = (|| -> Result<MaterialResult, String> {
                    let _span = crate::diagnostics::Span::event("Worker preparar y calcular material");
                    if worker_cancel.load(Ordering::Relaxed) { return Err("Calculo cancelado".into()); }
                    let prepare_start = std::time::Instant::now();
                    let segments = {
                        let _span = crate::diagnostics::Span::event("Worker convertir NC a segmentos de material");
                        segments_from_trace(&trace, |work_xyz| {
                            origin.work_to_model(&stock, &bounds, work_xyz)
                                .map_err(|error| format!("Transformacion NC -> modelo: {error}"))
                        })?
                    };
                    let count = segments.len();
                    worker_total.store(count, Ordering::Relaxed);
                    if diag { eprintln!("[HF PREP] trace_to_segments_s={:.6} moves={count}", prepare_start.elapsed().as_secs_f64()); }
                    if worker_cancel.load(Ordering::Relaxed) { return Err("Calculo cancelado".into()); }
                    if use_sparse {
                        let mut field = SparseMaterial::new(SparseConfig {
                            stock: stock_spec,
                            cutter,
                            spacing_mm,
                            checkpoint_every: 25,
                            max_checkpoints: 4,
                            height_budget_mib: budget_mib,
                        })?;
                        if worker_cancel.load(Ordering::Relaxed) {
                            return Err("Calculo cancelado".into());
                        }
                        if final_only {
                            // El visor GPU necesita una rejilla compatible con su textura.
                            // Rechazar antes del barrido evita trabajo costoso inutil.
                            let nodes = field.cells()[0]
                                .checked_mul(field.cells()[1])
                                .ok_or("Rejilla XY demasiado grande")?;
                            if nodes > 32_000_000 {
                                return Err(format!(
                                    "El bruto requiere {nodes} alturas; el visor admite 32 millones. Aumenta el paso XY."
                                ));
                            }
                            field.calculate_final(&segments, &worker_cancel, &worker_progress)?;
                            Ok(MaterialResult::Sparse(field, Vec::new()))
                        } else {
                            // Modo anterior de exploracion NC: material inicial intacto.
                            worker_progress.store(0, Ordering::Relaxed);
                            Ok(MaterialResult::Sparse(field, segments))
                        }
                    } else {
                        MaterialHeightfield::simulate_with_budget(
                            stock_spec,
                            cutter,
                            resolution,
                            budget_mib,
                            &segments,
                            &worker_cancel,
                            &worker_progress,
                        )
                        .map(MaterialResult::Dense)
                    }
                })();
                crate::diagnostics::record(format!("Material trabajador: {}", if result.is_ok() { "resultado disponible" } else { "error o cancelación" }));
                let _ = tx.send(result);
            })
            .map_err(|error| format!("No se pudo iniciar simulacion: {error}"))?;
        self.job = Some(MaterialJob {
            rx,
            cancel,
            progress,
            total,
        });
        self.snapshot = Some(snapshot);
        self.message = "Preparando barrido de material desde el NC interpretado...".into();
        Ok(())
    }

    fn poll(&mut self, ctx: &egui::Context) {
        let received = self.job.as_ref().map(|job| job.rx.try_recv());
        match received {
            Some(Ok(Ok(MaterialResult::Dense(field)))) => {
                self.field = Some(field);
                self.job = None;
                self.message = "Simulacion 2.5D preparada (motor anterior).".into();
                ctx.request_repaint();
            }
            Some(Ok(Ok(MaterialResult::LocalProgressive(field, program, operation)))) => {
                self.job = None;
                match field.fresh_playback_base().and_then(|initial| {
                    SparseRuntime::new_batch_operation(field, program, operation)
                        .map(|runtime| (initial, runtime))
                }) {
                    Ok((mut initial, runtime)) => {
                        // La GPU empieza con el bruto plano: publicar el estado de
                        // entrada antes del primer movimiento, incluso en pausa.
                        self.sparse_pending.borrow_mut().clear();
                        self.queue_pending_regions(initial.take_dirty_regions());
                        *self.sparse_cache.borrow_mut() = None;
                        self.sparse_field = Some(Arc::new(initial));
                        self.sparse_runtime = Some(runtime);
                        self.sparse_display_cursor = 0.0;
                        self.sparse_cut_window = PlaybackCutWindow::default();
                        self.message = "Reproduccion desde material acumulado preparada".into();
                    }
                    Err(error) => self.message = format!("ERROR iniciando material: {error}"),
                }
                ctx.request_repaint();
            }
            Some(Ok(Ok(MaterialResult::BatchProgressive(field, program)))) => {
                self.job = None;
                match field.fresh().and_then(|initial| {
                    SparseRuntime::new_batch(field, program).map(|runtime| (initial, runtime))
                }) {
                    Ok((initial, runtime)) => {
                        self.sparse_field = Some(Arc::new(initial));
                        self.sparse_runtime = Some(runtime);
                        self.sparse_display_cursor = 0.0;
                        self.sparse_cut_window = PlaybackCutWindow::default();
                        self.message = "Reproduccion multiherramienta preparada".into();
                    }
                    Err(error) => self.message = format!("ERROR iniciando material: {error}"),
                }
                ctx.request_repaint();
            }
            Some(Ok(Ok(MaterialResult::Sparse(mut field, segments)))) => {
                self.job = None;
                if self.final_only {
                    // Publicar UNA sola version final: sin frames ni historial temporal.
                    let region_start = std::time::Instant::now();
                    let _span = crate::diagnostics::Span::event("UI publicar regiones de material");
                    let regions = field.take_dirty_regions();
                    if std::env::var_os("LAGUCAM_HEIGHTFIELD_DIAG").is_some_and(|v| v == "1") {
                        eprintln!(
                            "[HF REGIONS] seconds={:.6} blocks={}",
                            region_start.elapsed().as_secs_f64(),
                            regions.len()
                        );
                    }
                    let changed = regions.len();
                    self.sparse_pending.borrow_mut().clear();
                    self.queue_pending_regions(regions);
                    *self.sparse_cache.borrow_mut() = None;
                    self.sparse_runtime = None;
                    self.sparse_cut_window = PlaybackCutWindow::default();
                    self.sparse_field = Some(Arc::new(field));
                    self.sparse_segments.clear();
                    self.message =
                        format!("Resultado final calculado. {} bloques modificados", changed);
                } else {
                    let fresh = field.fresh();
                    match fresh {
                        Ok(initial) => match SparseRuntime::new(field, segments) {
                            Ok(runtime) => {
                                self.sparse_field = Some(Arc::new(initial));
                                self.sparse_runtime = Some(runtime);
                                self.sparse_display_cursor = 0.0;
                                self.sparse_cut_window = PlaybackCutWindow::default();
                                self.sparse_segments.clear();
                                self.sparse_pending.borrow_mut().clear();
                                *self.sparse_cache.borrow_mut() = None;
                                self.message = "Material asincrono preparado; bruto intacto".into();
                            }
                            Err(error) => {
                                self.message = format!("ERROR iniciando material: {error}")
                            }
                        },
                        Err(error) => self.message = format!("ERROR creando bruto: {error}"),
                    }
                }
                ctx.request_repaint();
            }
            Some(Ok(Err(error))) => {
                self.field = None;
                self.job = None;
                self.message = format!("ERROR en simulacion 2.5D: {error}");
            }
            Some(Err(TryRecvError::Disconnected)) => {
                self.field = None;
                self.job = None;
                self.message = "ERROR: termino el calculo de material sin resultado".into();
            }
            Some(Err(TryRecvError::Empty)) => {
                ctx.request_repaint_after(Duration::from_millis(90));
            }
            None => {}
        }
    }

    /// Comprueba dependencias incluso cuando no se muestra la pestana Simulacion.
    pub fn refresh(&mut self, project: &Project, library: &ToolLibrary) {
        if self
            .snapshot
            .as_ref()
            .is_some_and(|before| self.current_snapshot(project, library).as_ref() != Some(before))
        {
            self.clear();
            self.message = "Fresa o bruto modificado: recalcula el material".into();
        }
    }

    pub fn show(
        &mut self,
        ui: &mut egui::Ui,
        project: &Project,
        library: &ToolLibrary,
        trace: &Arc<NcTrace>,
        playhead: f64,
    ) {
        self.refresh(project, library);
        self.poll(ui.ctx());
        if let Some(field) = &mut self.field {
            field.seek(playhead);
        }
        self.tick_sparse_worker(ui.ctx(), playhead);
        ui.collapsing("Simulacion de arranque de material · Heightfield 2.5D", |ui| {
            ui.colored_label(ui.visuals().warn_fg_color,
                "Vista aproximada para fresado 3 ejes vertical. No simula socavados, mango, fijaciones ni seguridad CNC.");
            let previous_tool = self.selected_tool_id.clone();
            let selected = self.selected_tool_id.as_ref().and_then(|id| library.get(id))
                .map_or("Seleccionar fresa...", |tool| tool.name.as_str());
            egui::ComboBox::from_label("Fresa de la biblioteca")
                .selected_text(selected).show_ui(ui, |ui| {
                    for tool in library.tools.iter().filter(|tool| supported_spec(tool).is_some()) {
                        ui.selectable_value(&mut self.selected_tool_id, Some(tool.id.clone()),
                            format!("{} · Ø{:.2} mm", tool.name, tool.geometry.diameter_mm()));
                    }
                });
            if previous_tool != self.selected_tool_id { self.clear(); }
            let previous_engine = self.use_sparse;
            ui.checkbox(&mut self.use_sparse, "Motor disperso (resolucion en mm)");
            if previous_engine != self.use_sparse { self.clear(); }
            if self.use_sparse {
                let changed = ui.horizontal(|ui| {
                    ui.label("Paso XY");
                    self.spacing_selector(ui)
                }).inner;
                if changed { self.clear(); }
            }
            let previous_budget = self.history_budget_mib;
            egui::ComboBox::from_label("Limite del historial de RAM")
                .selected_text(format!("{} MiB", self.history_budget_mib))
                .show_ui(ui, |ui| {
                    for mib in [128, 256, 512] {
                        ui.selectable_value(&mut self.history_budget_mib, mib,
                            format!("{} MiB", mib));
                    }
                });
            if previous_budget != self.history_budget_mib { self.clear(); }
            ui.small("El presupuesto afecta al historial de cambios, no a los STL ni a la RAM total del proceso.");
            if !self.use_sparse {
            let previous_resolution = self.resolution;
            egui::ComboBox::from_label("Resolucion de calculo XY")
                .selected_text(format!("{} muestras en el eje mayor", self.resolution))
                .show_ui(ui, |ui| {
                    for resolution in [128, 256, 512, 1024] {
                        ui.selectable_value(&mut self.resolution, resolution,
                            format!("{} · paso aprox. {:.3} mm", resolution,
                                project.stock.as_ref().map_or(0.0, |stock| {
                                    stock.size[0].max(stock.size[1]) / (resolution - 1) as f64
                                })));
                    }
                });
            if previous_resolution != self.resolution { self.clear(); }
            }
            if let Some(job) = &self.job {
                ui.label(format!("Procesando NC: {} / {} movimientos",
                    job.progress.load(Ordering::Relaxed), job.total.load(Ordering::Relaxed)));
                if ui.button("Cancelar calculo").clicked() {
                    self.clear();
                    self.message = "Simulacion cancelada".into();
                }
            } else if ui.button("Calcular eliminacion de material").clicked()
                && let Err(error) = self.start(project, library, trace)
            {
                self.message = format!("ERROR: {error}");
            }
            if self.field.is_some() || self.sparse_field.is_some() {
                ui.checkbox(&mut self.visible, "Mostrar material restante en visor 3D");
                ui.checkbox(&mut self.isolated_view,
                    "Vista aislada: ocultar STL y trayectorias (mantener punta NC)");
            }
            if let Some(field) = &self.sparse_field {
                let stats = field.stats();
                let [nx, ny] = field.cells();
                ui.monospace(format!("Motor disperso: {nx} x {ny} muestras | paso {:.3} x {:.3} mm",
                    field.spacing_mm()[0], field.spacing_mm()[1]));
                ui.small(format!("Bloques: {} | memoria alturas: {:.1} MiB | checkpoints: {}",
                    stats.tiles, stats.height_bytes as f64 / 1_048_576.0, stats.checkpoints));
                let vertices = nx.checked_mul(ny).unwrap_or(usize::MAX);
                if vertices > 4_500_000 {
                    ui.colored_label(ui.visuals().error_fg_color,
                        format!("Superficie demasiado grande para el renderer continuo: {vertices} vertices. No se decima."));
                }
                ui.small("Geometria completa indexada, sombreado por cara; las alturas no se suavizan.");
            }
            if let Some(field) = &self.field {
                ui.monospace(format!("{} x {} muestras · {:.1} mm3 retirados",
                    field.cells[0], field.cells[1], field.removed_mm3()));
                ui.small(format!("Historial RAM: {:.1} / {} MiB · {} cambios · rebobinado disponible",
                    field.history_memory_bytes() as f64 / 1_048_576.0,
                    field.history_budget_mib(), field.history_len()));
                if let Some(snapshot) = &self.snapshot {
                    let step = snapshot.stock.size_mm[0] / (field.cells[0]-1) as f64;
                    if snapshot.tool.geometry.diameter_mm() < step * 2.0 {
                        ui.colored_label(ui.visuals().warn_fg_color,
                            format!("Fresa estrecha respecto a la malla (paso X {:.3} mm). Aumenta resolucion para mejor detalle.", step));
                    }
                }
                if field.rapid_cut_moves > 0 {
                    ui.colored_label(ui.visuals().warn_fg_color,
                        format!("AVISO: {} movimientos G0 retiran material con husillo activo.", field.rapid_cut_moves));
                }
                ui.small("El calculo utiliza el texto NC final. El dibujo limita el numero de triangulos para mantener fluidez; la resolucion geometrica se conserva en memoria.");
                ui.small("Superficie intacta: cobre; material retirado: azul. No se calculan huecos internos ni colisiones.");
            }
            if !self.message.is_empty() { ui.label(&self.message); }
        });
    }
}
