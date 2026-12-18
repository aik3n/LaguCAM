//! Nucleo del acabado paralelo: muestreo, contactos, enlaces y validacion.
//! Solo recibe entradas fisicas y geometria preparada; no posee cache ni UI.
use super::{core_params::ParallelTestParameters as Parameters, links, validation};
use cam_libre_visor::{
    cam_contract::CuttingConditions,
    cam_geometry::{
        contact_solver::{ContactQuery, ContactSolver, CutterGeometry},
        service::{ContactEngineLimits, ContactEngineOpenReport},
        stl::BuildControl,
        zgrid::{Grid, GridContactStats, PhaseBank},
    },
    cam_inputs::{AreaXY, Bounds, validate_geometry_step},
    toolpath::{ContactRasterBuilder, Toolpath},
    toolpath_links::{PlannedMoveKind, PlannedToolpath},
    toolpath_validation::ValidationReport,
};
use std::{
    sync::atomic::{AtomicBool, AtomicUsize, Ordering},
    thread,
    time::{Duration, Instant},
};

// Estimacion conservadora por consulta: segmentos, puntos, movimientos y Vec.
// No es un limite de RSS; el presupuesto efectivo se obtiene de las preferencias.
const CAM_ESTIMATED_BYTES_PER_QUERY: usize = 384;
pub(super) const MIB: usize = 1024 * 1024;
pub(crate) const GIB: f64 = 1073741824.0;
pub(crate) const CAM_CONTACT_PHASE: usize = 2;

// Cache acotada para el BVH: politica de localidad, no limite de RAM del motor.
const CACHE_BYTES: usize = 32 * MIB;

#[derive(Clone, Debug)]
pub(crate) struct SamplingPlan {
    pub(super) params: Parameters,
    pub(super) conditions: CuttingConditions,
    clearance_mm: f64,
    pub(super) geometry_step_mm: Option<f64>,
    memory_budget: usize,
    model_bounds: Bounds,
    bounds: Bounds,
    z_limits: Option<[f64; 2]>,
    workspace_centres: Option<AreaXY>,
    obstacles: Vec<Bounds>,
    pub(crate) lines: usize,
    pub(crate) samples: usize,
    pub(super) reference_z: f64,
}

fn count_positions(span: f64, step: f64) -> Result<usize, String> {
    if !span.is_finite() || span <= 0.0 || !step.is_finite() || step <= 0.0 {
        return Err("La extension y los pasos deben ser positivos y finitos".into());
    }
    let segments = (span / step).ceil().max(1.0);
    if !segments.is_finite()
        || segments >= (isize::MAX as usize / CAM_ESTIMATED_BYTES_PER_QUERY) as f64
    {
        return Err("Una pasada supera el rango aritmetico del muestreo CAM".into());
    }
    Ok(segments as usize + 1)
}

impl SamplingPlan {
    #[cfg(test)]
    pub(super) fn new(bounds: Bounds, params: Parameters) -> Result<Self, String> {
        Self::for_domain(
            bounds,
            params,
            None,
            cam_libre_visor::cam_inputs::DEFAULT_CLEARANCE_MM,
        )
    }

    pub(crate) fn for_domain(
        bounds: Bounds,
        params: Parameters,
        area_xy: Option<AreaXY>,
        clearance_mm: f64,
    ) -> Result<Self, String> {
        if !bounds
            .min
            .iter()
            .chain(bounds.max.iter())
            .all(|x| x.is_finite())
            || !bounds.min.iter().zip(bounds.max).all(|(lo, hi)| hi >= *lo)
            || !params.diameter.is_finite()
            || params.diameter <= 0.0
        {
            return Err("Geometria o diametro invalidos".into());
        }
        params.validate_with_clearance(clearance_mm)?;
        let model_bounds = bounds;
        let mut bounds = bounds;
        if let Some(area) = area_xy {
            area.validate()?;
            if area.x_min < bounds.min[0]
                || area.x_max > bounds.max[0]
                || area.y_min < bounds.min[1]
                || area.y_max > bounds.max[1]
            {
                return Err("La zona XY debe quedar dentro de los limites del STL".into());
            }
            bounds.min[0] = area.x_min;
            bounds.max[0] = area.x_max;
            bounds.min[1] = area.y_min;
            bounds.max[1] = area.y_max;
        }
        let along = if params.along_x { 0 } else { 1 };
        let across = 1 - along;
        let along_span = bounds.max[along] - bounds.min[along];
        let across_span = bounds.max[across] - bounds.min[across];
        let lines = count_positions(across_span, params.stepover)?;
        let samples = count_positions(along_span, params.longitudinal)?;
        let total = lines
            .checked_mul(samples)
            .ok_or("Numero de consultas fuera del rango aritmetico")?;
        let estimated_bytes = total
            .checked_mul(CAM_ESTIMATED_BYTES_PER_QUERY)
            .ok_or("Presupuesto CAM fuera del rango aritmetico")?;
        if estimated_bytes > isize::MAX as usize {
            return Err("Trayectoria fuera del rango de asignacion".into());
        }
        let radius = params.diameter / 2.0;
        if !radius.is_finite() || radius <= 0.0 || !radius.powi(2).is_finite() {
            return Err("Diametro fuera del rango numerico del motor".into());
        }
        Ok(Self {
            params,
            conditions: CuttingConditions::default(),
            clearance_mm,
            geometry_step_mm: None,
            memory_budget: isize::MAX as usize,
            model_bounds,
            reference_z: bounds.max[2],
            bounds,
            z_limits: None,
            workspace_centres: None,
            obstacles: Vec::new(),
            lines,
            samples,
        })
    }

    /// Construir el mismo raster sobre centros permitidos por el montaje.
    /// Los motores de contacto conservan siempre la geometria STL completa.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn for_mounted_domain(
        bounds: Bounds,
        params: Parameters,
        area_xy: Option<AreaXY>,
        clearance_mm: f64,
        z_limits: Option<[f64; 2]>,
        workspace: AreaXY,
        mut obstacles: Vec<Bounds>,
        envelope_radius: f64,
    ) -> Result<Self, String> {
        workspace.validate()?;
        if !envelope_radius.is_finite() || envelope_radius <= 0.0 {
            return Err("Radio de montaje del acabado invalido".into());
        }
        if z_limits.is_some_and(|[lo, hi]| !lo.is_finite() || !hi.is_finite() || lo >= hi) {
            return Err("Limites Z del acabado invalidos".into());
        }
        let centres = AreaXY {
            x_min: workspace.x_min + envelope_radius,
            x_max: workspace.x_max - envelope_radius,
            y_min: workspace.y_min + envelope_radius,
            y_max: workspace.y_max - envelope_radius,
        };
        centres
            .validate()
            .map_err(|_| "Sin espacio XY para la herramienta en el area de trabajo")?;
        let area = area_xy.unwrap_or(AreaXY {
            x_min: bounds.min[0],
            x_max: bounds.max[0],
            y_min: bounds.min[1],
            y_max: bounds.max[1],
        });
        area.validate()?;
        let clipped = AreaXY {
            x_min: area.x_min.max(centres.x_min),
            x_max: area.x_max.min(centres.x_max),
            y_min: area.y_min.max(centres.y_min),
            y_max: area.y_max.min(centres.y_max),
        };
        clipped
            .validate()
            .map_err(|_| "Sin interseccion XY entre acabado y area de trabajo util")?;
        // Envolvente conservadora: caja XY expandida por radio nominal y 1 um.
        // Se protege toda la columna por debajo del techo, sin suponer huecos.
        let padding = envelope_radius + 0.001;
        for obstacle in &mut obstacles {
            if !(0..3).all(|i| {
                obstacle.min[i].is_finite()
                    && obstacle.max[i].is_finite()
                    && obstacle.min[i] < obstacle.max[i]
            }) {
                return Err("Obstaculo de acabado invalido".into());
            }
            for i in 0..2 {
                obstacle.min[i] -= padding;
                obstacle.max[i] += padding;
            }
            obstacle.max[2] += 0.001;
            if !obstacle
                .min
                .iter()
                .chain(obstacle.max.iter())
                .all(|v| v.is_finite())
            {
                return Err("Envolvente de obstaculo fuera de rango".into());
            }
        }
        let mut plan = Self::for_domain(bounds, params, Some(clipped), clearance_mm)?;
        plan.z_limits = z_limits;
        plan.workspace_centres = Some(centres);
        plan.obstacles = obstacles;
        Ok(plan)
    }

    fn z_allowed(&self, z: f64) -> bool {
        self.z_limits.is_none_or(|[lo, hi]| z >= lo && z <= hi)
    }

    // Intervalo del segmento dentro de la caja XY cerrada. Tangencias incluidas.
    fn xy_interval(a: [f64; 3], b: [f64; 3], obstacle: &Bounds) -> Option<(f64, f64)> {
        let mut lo: f64 = 0.0;
        let mut hi: f64 = 1.0;
        for axis in 0..2 {
            if a[axis].max(b[axis]) < obstacle.min[axis]
                || a[axis].min(b[axis]) > obstacle.max[axis]
            {
                return None;
            }
            let delta = b[axis] - a[axis];
            if delta == 0.0 {
                continue;
            }
            if !delta.is_finite() {
                return Some((0.0, 1.0));
            }
            let t0 = (obstacle.min[axis] - a[axis]) / delta;
            let t1 = (obstacle.max[axis] - a[axis]) / delta;
            if !t0.is_finite() || !t1.is_finite() {
                return Some((0.0, 1.0));
            }
            lo = lo.max(t0.min(t1));
            hi = hi.min(t0.max(t1));
            if lo > hi {
                return None;
            }
        }
        Some((lo, hi))
    }

    fn obstacle_hit(&self, a: [f64; 3], b: [f64; 3]) -> bool {
        self.obstacles.iter().any(|obstacle| {
            let top = obstacle.max[2];
            if a[2].min(b[2]) > top {
                return false;
            }
            let Some((lo, hi)) = Self::xy_interval(a, b, obstacle) else {
                return false;
            };
            let dz = b[2] - a[2];
            let z0 = a[2] + dz * lo;
            let z1 = a[2] + dz * hi;
            !z0.is_finite() || !z1.is_finite() || z0.min(z1) <= top
        })
    }

    // None conserva la semantica de hueco del ensamblador existente. Si dos
    // muestras validas cruzan una caja estrecha, omitir la segunda evita el puente.
    fn filter_contact(
        &self,
        point: Option<[f64; 3]>,
        previous: Option<[f64; 3]>,
    ) -> Option<[f64; 3]> {
        point.filter(|p| {
            // No ocultar errores numericos: el ensamblador los rechaza.
            if p.iter().any(|v| !v.is_finite()) {
                return true;
            }
            self.z_allowed(p[2])
                && !self.obstacle_hit(*p, *p)
                && previous.is_none_or(|a| !self.obstacle_hit(a, *p))
        })
    }

    // Mantener todos los enlaces internos a la misma aproximacion. Solo elevar
    // su referencia si una travesia cruza un obstaculo; el despeje global es fijo.
    fn required_link_top(
        &self,
        path: &Toolpath,
        cancelled: &AtomicBool,
    ) -> Result<Option<f64>, String> {
        let mut top: Option<f64> = None;
        if self.obstacles.is_empty() {
            return Ok(top);
        }
        for pair in path.segments.windows(2) {
            if cancelled.load(Ordering::Relaxed) {
                return Err("Calculo cancelado".into());
            }
            let a = *pair[0].points.last().ok_or("Tramo CAM vacio")?;
            let b = *pair[1].points.first().ok_or("Tramo CAM vacio")?;
            for obstacle in &self.obstacles {
                if Self::xy_interval(a, b, obstacle).is_some() {
                    top = Some(top.map_or(obstacle.max[2], |z| z.max(obstacle.max[2])));
                }
            }
        }
        Ok(top)
    }

    fn validate_mounting(
        &self,
        path: &PlannedToolpath,
        cancelled: &AtomicBool,
    ) -> Result<(), String> {
        let Some(workspace) = self.workspace_centres else {
            return Ok(());
        };
        for (i, movement) in path.moves.iter().enumerate() {
            if cancelled.load(Ordering::Relaxed) {
                return Err("Calculo cancelado".into());
            }
            for p in [movement.from, movement.to] {
                if p.iter().any(|v| !v.is_finite())
                    || p[0] < workspace.x_min
                    || p[0] > workspace.x_max
                    || p[1] < workspace.y_min
                    || p[1] > workspace.y_max
                {
                    return Err(format!(
                        "Movimiento {} fuera del area de trabajo util",
                        i + 1
                    ));
                }
                if movement.kind == PlannedMoveKind::Cutting && !self.z_allowed(p[2]) {
                    return Err(format!("Corte {} fuera de los limites Z", i + 1));
                }
            }
            if self.obstacle_hit(movement.from, movement.to) {
                return Err(format!("Movimiento {} invade un obstaculo activo", i + 1));
            }
        }
        Ok(())
    }

    /// Captura F/S de la operacion junto al trabajo, no de los parametros geometricos.
    pub(crate) fn with_conditions(mut self, conditions: CuttingConditions) -> Result<Self, String> {
        conditions.validate_optional().map_err(|e| e.to_string())?;
        self.conditions = conditions;
        Ok(self)
    }

    /// Captura las preferencias efectivas sin acoplarlas a la estrategia.
    pub(crate) fn with_geometry(mut self, step: Option<f64>) -> Result<Self, String> {
        validate_geometry_step(step)?;
        self.geometry_step_mm = step;
        Ok(self)
    }

    pub(super) fn path_bytes(&self) -> usize {
        // Comprobado en new().
        self.total() * CAM_ESTIMATED_BYTES_PER_QUERY
    }

    fn zgrid_workspace_bytes(&self) -> Result<usize, String> {
        let row_bytes = self
            .samples
            .checked_mul(std::mem::size_of::<Option<[f64; 3]>>())
            .ok_or("Memoria de pasada fuera de rango")?;
        // Source buffers, up to eight 2 MiB worker stacks, and bounded row payload.
        (18 * MIB)
            .checked_add((16 * MIB).max(row_bytes))
            .ok_or_else(|| "Memoria de trabajadores Z-grid fuera de rango".into())
    }

    pub(crate) fn memory_log(&self, triangles: u32) -> Result<String, String> {
        Ok(format!(
            "[CAM MEMORY] estimated_bytes={} engine_estimated_bytes={} path_estimated_bytes={} budget_bytes={}",
            self.estimated_bytes(triangles)?,
            self.engine_estimated_bytes(triangles)?,
            self.path_bytes(),
            self.memory_budget
        ))
    }

    pub(super) fn engine_estimated_bytes(&self, triangles: u32) -> Result<usize, String> {
        if let Some(step) = self.geometry_step_mm {
            let b = self.model_bounds;
            let grid =
                Grid::required_indexed_bytes([b.min[0], b.min[1]], [b.max[0], b.max[1]], step)?;
            let phases = PhaseBank::estimated_bytes(
                self.params.diameter + 2.0 * self.params.allowance_mm,
                step,
            )?;
            grid.checked_add(phases)
                .and_then(|n| n.checked_add(self.zgrid_workspace_bytes().ok()?))
                .ok_or_else(|| "Estimacion Z-grid fuera de rango".into())
        } else {
            let index = BuildControl::estimated_index_bytes(triangles as usize)
                .map_err(|e| format!("Estimacion BVH: {e:?}"))?;
            // Payload de cache y margen para tablas/temporales del motor.
            index
                .checked_add(CACHE_BYTES + 4 * MIB)
                .ok_or_else(|| "Estimacion BVH fuera de rango".into())
        }
    }

    pub(crate) fn estimated_bytes(&self, triangles: u32) -> Result<usize, String> {
        self.path_bytes()
            .checked_add(self.engine_estimated_bytes(triangles)?)
            .ok_or_else(|| "Estimacion CAM fuera de rango".into())
    }

    pub(crate) fn with_memory_budget(
        mut self,
        budget: usize,
        triangles: u32,
    ) -> Result<Self, String> {
        let required = self.estimated_bytes(triangles)?;
        if required > budget || required > isize::MAX as usize {
            return Err(format!(
                "Memoria CAM estimada: {:.2} GiB (geometria {:.2}, trayectoria {:.2}); presupuesto {:.2} GiB. Revisa la resolucion o la memoria CAM.",
                required as f64 / GIB,
                self.engine_estimated_bytes(triangles)? as f64 / GIB,
                self.path_bytes() as f64 / GIB,
                budget as f64 / GIB
            ));
        }
        self.memory_budget = budget;
        Ok(self)
    }

    fn engine_budget(&self) -> Result<usize, String> {
        self.memory_budget
            .checked_sub(self.path_bytes())
            .ok_or_else(|| "Presupuesto de memoria CAM insuficiente".into())
    }

    /// Recibe la cota superior fisica, ya resuelta por el adaptador.
    pub(super) fn with_stock_top(mut self, maximum_z: f64) -> Result<Self, String> {
        if !maximum_z.is_finite() {
            return Err("Cota superior del bruto no finita".into());
        }
        self.reference_z = self.reference_z.max(maximum_z);
        Ok(self)
    }

    pub(super) fn bvh_limits(&self) -> Result<ContactEngineLimits, String> {
        Ok(ContactEngineLimits {
            max_triangles: u32::MAX as usize,
            max_accounted_bytes: self.engine_budget()?,
            cache_bytes: CACHE_BYTES,
        })
    }

    /// Presupuesto compartido por la rejilla, el banco de fases y los workers.
    /// El adaptador puede liberar una rejilla incompatible antes de crear el banco.
    pub(super) fn grid_requirements(&self, step: f64) -> Result<(usize, usize, usize), String> {
        validate_geometry_step(Some(step))?;
        if self.geometry_step_mm != Some(step) {
            return Err("Configuracion Z-grid no soportada".into());
        }
        let engine_budget = self.engine_budget()?;
        let b = self.model_bounds;
        let grid_estimate =
            Grid::required_indexed_bytes([b.min[0], b.min[1]], [b.max[0], b.max[1]], step)?;
        let workspace = self.zgrid_workspace_bytes()?;
        Ok((engine_budget, grid_estimate, workspace))
    }

    pub(super) fn grid_bank(
        &self,
        cutter: CutterGeometry,
        step: f64,
        engine_budget: usize,
        grid_estimate: usize,
        workspace: usize,
    ) -> Result<(PhaseBank, usize), String> {
        let bank_budget = engine_budget
            .checked_sub(grid_estimate)
            .and_then(|b| b.checked_sub(workspace))
            .ok_or("Presupuesto Z-grid insuficiente para la rejilla")?;
        let bank = PhaseBank::with_allowance(cutter, step, bank_budget, self.params.allowance_mm)?;
        let grid_budget = engine_budget
            .checked_sub(bank.bytes())
            .and_then(|b| b.checked_sub(workspace))
            .ok_or("Presupuesto Z-grid excedido")?;
        Ok((bank, grid_budget))
    }

    pub(crate) fn total(&self) -> usize {
        self.lines * self.samples
    }

    /// El sobreespesor procede de la operacion, no de la biblioteca de herramientas.
    /// En TEST, el muestreo y las herramientas usan el modelo fisico en mm.
    pub(super) fn contact_query(
        &self,
        line: usize,
        sample: usize,
        cutter: CutterGeometry,
    ) -> ContactQuery {
        let [x, y] = self.xy(line, sample);
        ContactQuery {
            x_model: x,
            y_model: y,
            cutter,
            allowance_model: self.params.allowance_mm,
        }
    }

    pub(super) fn xy(&self, line: usize, sample: usize) -> [f64; 2] {
        // Los extremos se incluyen expresamente; el ultimo tramo puede ser
        // mas corto, nunca mayor que el paso que introdujo el usuario.
        let along = if self.params.along_x { 0 } else { 1 };
        let across = 1 - along;
        let mut xy = [0.0; 2];
        let advance = |axis: usize, i: usize, n: usize, step: f64| {
            if i + 1 == n {
                self.bounds.max[axis]
            } else {
                self.bounds.min[axis]
                    + (i as f64 * step).min(self.bounds.max[axis] - self.bounds.min[axis])
            }
        };
        xy[along] = advance(along, sample, self.samples, self.params.longitudinal);
        xy[across] = advance(across, line, self.lines, self.params.stepover);
        xy
    }
}

/// Datos propios del calculo, sin identidad de proyecto ni politica de exportacion.
pub(super) struct SampledPath {
    pub(super) toolpath: Toolpath,
    pub(super) workers: usize,
    pub(super) contacts: usize,
    pub(super) prepare_secs: f64,
    pub(super) contacts_secs: f64,
    pub(super) trajectory_secs: f64,
    pub(super) engine_diagnostics: String,
    pub(super) contact_diagnostics: String,
}

/// El solver preparado se consume sin copiar su indice; los workers se
/// devuelven al adaptador para que decida si conserva uno en su cache.
#[allow(clippy::too_many_arguments)]
pub(super) fn sample_bvh(
    engine: ContactSolver,
    report: &ContactEngineOpenReport,
    limits: ContactEngineLimits,
    plan: &SamplingPlan,
    cutter: CutterGeometry,
    cancelled: &AtomicBool,
    progress: &AtomicUsize,
    requested: usize,
    prepare_start: Instant,
    advance_phase: &dyn Fn(usize),
    check_source: impl FnOnce() -> Result<(), String>,
) -> Result<(SampledPath, Vec<ContactSolver>), String> {
    if cancelled.load(Ordering::Relaxed) {
        return Err("Calculo cancelado".into());
    }
    let engine_budget = limits.max_accounted_bytes;
    // Engine budget: retain the single index, divide the existing cache and
    // reserve up to 2 MiB of non-payload workspace per additional worker.
    let index_bytes = report.memory.index_capacity_bytes;
    let remaining = engine_budget.saturating_sub(index_bytes);
    let memory_workers = remaining.saturating_sub(CACHE_BYTES) / (2 * 1024 * 1024);
    let row_bytes = plan
        .samples
        .saturating_mul(std::mem::size_of::<Option<[f64; 3]>>());
    // At most 16 MiB of queued row payload (or one row if it alone exceeds it).
    // This is additional to the incremental path builder, not to the BVH.
    let buffered_rows = (16 * 1024 * 1024 / row_bytes.max(1)).max(1);
    let workers = requested
        .clamp(1, 8)
        .min(plan.lines)
        .min(memory_workers.max(1))
        .min(buffered_rows)
        .max(1);
    let group_rows = (buffered_rows / workers).clamp(1, 16);
    let (mut engines, worker_memory) = engine
        .split_workers(workers, limits)
        .map_err(|e| format!("Error preparando trabajadores CAM: {e}"))?;
    let engine_diagnostics = format!(
        "[CAM BVH] workers={} rows_per_worker={} index_bytes={} cache_requested_per_worker={} engine_budget={}",
        workers,
        group_rows,
        index_bytes,
        CACHE_BYTES / workers,
        engine_budget
    );
    eprintln!("{engine_diagnostics}");
    let prepare_secs = prepare_start.elapsed().as_secs_f64();
    let contacts_start = std::time::Instant::now();
    let mut builder = ContactRasterBuilder::new(
        plan.lines,
        plan.samples,
        plan.total(),
        plan.params.pass_pattern,
    )
    .map_err(|error| format!("Error preparando trayectoria CAM: {error}"))?;
    advance_phase(CAM_CONTACT_PHASE);
    let mut assembly_time = Duration::ZERO;
    let mut contacts = 0;
    let mut total_nodes = 0_u64;
    let mut total_candidates = 0_u64;
    let mut total_block_reads = 0_u64;
    let mut max_nodes = 0_usize;
    let mut max_candidates = 0_usize;
    let mut max_block_reads = 0_usize;
    let mut blocks_queries = 0_u64;
    let mut cached_queries = 0_u64;
    #[derive(Default)]
    struct RowStats {
        contacts: usize,
        nodes: u64,
        candidates: u64,
        block_reads: u64,
        max_nodes: usize,
        max_candidates: usize,
        max_block_reads: usize,
        blocks_queries: u64,
        cached_queries: u64,
    }
    type ContactRow = (Vec<Option<[f64; 3]>>, RowStats);
    let calculate = |engine: &mut ContactSolver, line: usize| -> Result<ContactRow, String> {
        let mut row = Vec::new();
        let mut stats = RowStats::default();
        row.try_reserve_exact(plan.samples)
            .map_err(|_| "Memoria insuficiente para una pasada CAM".to_string())?;
        for sample in 0..plan.samples {
            if cancelled.load(Ordering::Relaxed) {
                return Err("Calculo cancelado".into());
            }
            let request = plan.contact_query(line, sample, cutter);
            let [x, y] = [request.x_model, request.y_model];
            let hit = engine
                .solve(request, cancelled)
                .map_err(|e| format!("Error consultando contacto: {e}"))?;
            stats.nodes += hit.nodes_visited as u64;
            stats.candidates += hit.triangles_considered as u64;
            stats.block_reads += hit.physical_block_reads as u64;
            stats.max_nodes = stats.max_nodes.max(hit.nodes_visited);
            stats.max_candidates = stats.max_candidates.max(hit.triangles_considered);
            stats.max_block_reads = stats.max_block_reads.max(hit.physical_block_reads);
            match hit.mode {
                cam_libre_visor::cam_geometry::stl::G16AccessMode::Blocks => {
                    stats.blocks_queries += 1
                }
                cam_libre_visor::cam_geometry::stl::G16AccessMode::Cached => {
                    stats.cached_queries += 1
                }
            }
            let point = plan.filter_contact(
                hit.tip_z_model.map(|z| [x, y, z + plan.params.offset_z_mm]),
                row.last().copied().flatten(),
            );
            stats.contacts += usize::from(point.is_some());
            row.push(point);
            // Reduce atomic cache-line contention between workers.
            if (sample + 1) % 256 == 0 {
                progress.fetch_add(256, Ordering::Relaxed);
            }
        }
        progress.fetch_add(plan.samples % 256, Ordering::Relaxed);
        Ok((row, stats))
    };
    let mut append = |(row, stats): ContactRow| -> Result<(), String> {
        total_nodes += stats.nodes;
        total_candidates += stats.candidates;
        total_block_reads += stats.block_reads;
        max_nodes = max_nodes.max(stats.max_nodes);
        max_candidates = max_candidates.max(stats.max_candidates);
        max_block_reads = max_block_reads.max(stats.max_block_reads);
        blocks_queries += stats.blocks_queries;
        cached_queries += stats.cached_queries;
        contacts += stats.contacts;
        let assembly_start = std::time::Instant::now();
        builder
            .push_row(row)
            .map_err(|error| format!("Error construyendo trayectoria CAM: {error}"))?;
        assembly_time += assembly_start.elapsed();
        Ok(())
    };
    if workers == 1 {
        for line in 0..plan.lines {
            append(calculate(&mut engines[0], line)?)?;
        }
    } else {
        // Contiguous stripes retain locality inside each worker. The barrier
        // bounds buffered rows and commits stripes in original raster order.
        // Engines (and their caches) live for the complete operation.
        for base in (0..plan.lines).step_by(workers * group_rows) {
            let groups = thread::scope(|scope| -> Result<Vec<Vec<ContactRow>>, String> {
                let mut handles = Vec::with_capacity(workers);
                let mut error = None;
                for (i, engine) in engines.iter_mut().enumerate() {
                    let start = base + i * group_rows;
                    if start >= plan.lines {
                        break;
                    }
                    let end = (start + group_rows).min(plan.lines);
                    let calculate = &calculate;
                    match thread::Builder::new().spawn_scoped(
                        scope,
                        move || -> Result<Vec<ContactRow>, String> {
                            let mut rows = Vec::with_capacity(end - start);
                            for line in start..end {
                                rows.push(calculate(engine, line)?);
                            }
                            Ok(rows)
                        },
                    ) {
                        Ok(handle) => handles.push(handle),
                        Err(e) => {
                            error = Some(format!("No se pudo iniciar trabajador CAM: {e}"));
                            break;
                        }
                    }
                }
                // Join every worker, including after an error; no partial raster
                // is published. Joining in spawn order preserves pass numbering.
                let mut groups = Vec::with_capacity(handles.len());
                for handle in handles {
                    match handle.join() {
                        Ok(Ok(rows)) => groups.push(rows),
                        Ok(Err(e)) => {
                            if error.is_none() {
                                error = Some(e);
                            }
                        }
                        Err(_) => {
                            if error.is_none() {
                                error = Some("Trabajador CAM termino inesperadamente".into());
                            }
                        }
                    }
                }
                match error {
                    Some(e) => Err(e),
                    None => Ok(groups),
                }
            })?;
            if cancelled.load(Ordering::Relaxed) {
                return Err("Calculo cancelado".into());
            }
            for group in groups {
                for row in group {
                    append(row)?;
                }
            }
        }
    }
    if cancelled.load(Ordering::Relaxed) {
        return Err("Calculo cancelado".into());
    }
    check_source()?;
    let contacts_secs = contacts_start
        .elapsed()
        .saturating_sub(assembly_time)
        .as_secs_f64();
    advance_phase(3);
    let trajectory_start = std::time::Instant::now();
    let toolpath = builder
        .finish()
        .map_err(|error| format!("Error construyendo trayectoria CAM: {error}"))?;
    // El ensamblado incremental conserva los huecos y el orden de las pasadas.
    debug_assert_eq!(contacts, toolpath.contact_points);
    // Solo previsualizacion; ningun G0 real ni certificacion de colision.
    let trajectory_secs = (assembly_time + trajectory_start.elapsed()).as_secs_f64();
    let n = plan.total().max(1) as f64;
    let contact_diagnostics = format!(
        "[CAM CONTACT] cutter={cutter:?} nodes_index={} memory={:?}\n[CAM CONTACT] nodes_total={} nodes_mean={:.1} nodes_max={} candidates_total={} candidates_mean={:.1} candidates_max={}\n[CAM CONTACT] block_reads_total={} block_reads_mean={:.1} block_reads_max={} mode_blocks={} mode_cached={}",
        report.nodes,
        worker_memory,
        total_nodes,
        total_nodes as f64 / n,
        max_nodes,
        total_candidates,
        total_candidates as f64 / n,
        max_candidates,
        total_block_reads,
        total_block_reads as f64 / n,
        max_block_reads,
        blocks_queries,
        cached_queries,
    );
    Ok((
        SampledPath {
            toolpath,
            workers,
            contacts,
            prepare_secs,
            contacts_secs,
            trajectory_secs,
            engine_diagnostics,
            contact_diagnostics,
        },
        engines,
    ))
}

/// El indice y banco de fases se prestan durante el calculo; no se copian.
#[allow(clippy::too_many_arguments)]
pub(super) fn sample_grid(
    grid: &Grid,
    bank: &PhaseBank,
    plan: &SamplingPlan,
    step: f64,
    workspace: usize,
    cancelled: &AtomicBool,
    progress: &AtomicUsize,
    requested: usize,
    prepare_start: Instant,
    advance_phase: &dyn Fn(usize),
    check_source: impl FnOnce() -> Result<(), String>,
) -> Result<SampledPath, String> {
    if cancelled.load(Ordering::Relaxed) {
        return Err("Calculo cancelado".into());
    }
    let row_bytes = plan
        .samples
        .saturating_mul(std::mem::size_of::<Option<[f64; 3]>>());
    let buffered_rows = (16 * MIB / row_bytes.max(1)).max(1);
    let workers = requested
        .clamp(1, 8)
        .min(plan.lines)
        .min(buffered_rows)
        .max(1);
    let group_rows = (buffered_rows / workers).clamp(1, 16);
    let engine_diagnostics = format!(
        "[CAM ZGRID] step_mm={step} workers={workers} rows_per_worker={group_rows} grid_bytes={} hierarchy_bytes={} phase_bytes={} workspace_bytes={workspace} dimensions={:?}",
        grid.bytes(),
        grid.hierarchy_bytes(),
        bank.bytes(),
        grid.dimensions()
    );
    eprintln!("{engine_diagnostics}");
    let prepare_secs = prepare_start.elapsed().as_secs_f64();
    let contacts_start = std::time::Instant::now();
    let mut builder = ContactRasterBuilder::new(
        plan.lines,
        plan.samples,
        plan.total(),
        plan.params.pass_pattern,
    )
    .map_err(|e| format!("Error preparando trayectoria CAM: {e}"))?;
    advance_phase(CAM_CONTACT_PHASE);
    let mut assembly_time = Duration::ZERO;
    let mut contacts = 0usize;
    let mut grid_stats = GridContactStats::default();
    type ContactRow = (Vec<Option<[f64; 3]>>, GridContactStats, usize);
    // Only immutable references to the grid and bank are shared by workers.
    let calculate = |line: usize| -> Result<ContactRow, String> {
        let mut row = Vec::new();
        let mut row_stats = GridContactStats::default();
        let mut hits = 0usize;
        row.try_reserve_exact(plan.samples)
            .map_err(|_| "Memoria insuficiente para una pasada CAM".to_string())?;
        for sample in 0..plan.samples {
            if cancelled.load(Ordering::Relaxed) {
                return Err("Calculo cancelado".into());
            }
            let [x, y] = plan.xy(line, sample);
            let (height, stats) = grid.query_with_stats(bank, x, y)?;
            row_stats.accumulate(stats);
            let hit = plan.filter_contact(
                height.map(|z| [x, y, z + plan.params.offset_z_mm]),
                row.last().copied().flatten(),
            );
            hits += usize::from(hit.is_some());
            row.push(hit);
            if (sample + 1) % 256 == 0 {
                progress.fetch_add(256, Ordering::Relaxed);
            }
        }
        progress.fetch_add(plan.samples % 256, Ordering::Relaxed);
        Ok((row, row_stats, hits))
    };
    let mut append = |(row, stats, hits): ContactRow| -> Result<(), String> {
        grid_stats.accumulate(stats);
        contacts += hits;
        let t = std::time::Instant::now();
        builder
            .push_row(row)
            .map_err(|e| format!("Error construyendo trayectoria CAM: {e}"))?;
        assembly_time += t.elapsed();
        Ok(())
    };
    if workers == 1 {
        for line in 0..plan.lines {
            append(calculate(line)?)?;
        }
    } else {
        // Same bounded contiguous stripes and ordered join as the BVH path.
        for base in (0..plan.lines).step_by(workers * group_rows) {
            let groups = thread::scope(|scope| -> Result<Vec<Vec<ContactRow>>, String> {
                let mut handles = Vec::with_capacity(workers);
                let mut error = None;
                for i in 0..workers {
                    let start = base + i * group_rows;
                    if start >= plan.lines {
                        break;
                    }
                    let end = (start + group_rows).min(plan.lines);
                    let calculate = &calculate;
                    match thread::Builder::new().stack_size(2 * MIB).spawn_scoped(
                        scope,
                        move || -> Result<Vec<ContactRow>, String> {
                            let mut rows = Vec::with_capacity(end - start);
                            for line in start..end {
                                rows.push(calculate(line)?);
                            }
                            Ok(rows)
                        },
                    ) {
                        Ok(handle) => handles.push(handle),
                        Err(e) => {
                            error = Some(format!("No se pudo iniciar trabajador CAM: {e}"));
                            break;
                        }
                    }
                }
                let mut groups = Vec::with_capacity(handles.len());
                for handle in handles {
                    match handle.join() {
                        Ok(Ok(rows)) => groups.push(rows),
                        Ok(Err(e)) => {
                            if error.is_none() {
                                error = Some(e);
                            }
                        }
                        Err(_) => {
                            if error.is_none() {
                                error = Some("Trabajador CAM termino inesperadamente".into());
                            }
                        }
                    }
                }
                match error {
                    Some(e) => Err(e),
                    None => Ok(groups),
                }
            })?;
            if cancelled.load(Ordering::Relaxed) {
                return Err("Calculo cancelado".into());
            }
            for group in groups {
                for row in group {
                    append(row)?;
                }
            }
        }
    }
    if cancelled.load(Ordering::Relaxed) {
        return Err("Calculo cancelado".into());
    }
    check_source()?;
    let contacts_secs = contacts_start
        .elapsed()
        .saturating_sub(assembly_time)
        .as_secs_f64();
    advance_phase(3);
    let trajectory_start = std::time::Instant::now();
    let toolpath = builder
        .finish()
        .map_err(|e| format!("Error construyendo trayectoria CAM: {e}"))?;
    debug_assert_eq!(contacts, toolpath.contact_points);
    let trajectory_secs = (assembly_time + trajectory_start.elapsed()).as_secs_f64();
    let contact_diagnostics = format!(
        "[CAM ZGRID CONTACT] blocks_tested={} taps_tested={} exhaustive_taps={} taps_mean={:.1}",
        grid_stats.blocks_tested,
        grid_stats.taps_tested,
        grid_stats.exhaustive_taps,
        grid_stats.taps_tested as f64 / plan.total() as f64
    );
    Ok(SampledPath {
        toolpath,
        workers,
        contacts,
        prepare_secs,
        contacts_secs,
        trajectory_secs,
        engine_diagnostics,
        contact_diagnostics,
    })
}

/// Salida neutral del nucleo. No contiene CamResult ni autorizacion NC.
pub(super) struct CorePath {
    pub(super) linked: PlannedToolpath,
    pub(super) validation: ValidationReport,
    pub(super) planning_secs: f64,
    pub(super) validation_secs: f64,
}

/// Generar enlaces propios y validar la trayectoria final sin mutarla.
pub(super) fn finish_contact_path(
    toolpath: &Toolpath,
    plan: &SamplingPlan,
    advance_phase: &dyn Fn(usize),
    cancelled: &AtomicBool,
) -> Result<CorePath, String> {
    let planning_start = std::time::Instant::now();
    if plan.workspace_centres.is_some() && toolpath.segments.is_empty() {
        return Err("Sin contactos de acabado dentro del dominio y montaje configurados".into());
    }
    let top = plan.required_link_top(toolpath, cancelled)?;
    let linked = if let Some(top) = top {
        links::build_with_reference(
            toolpath,
            plan.reference_z,
            plan.params.approach_mm,
            plan.clearance_mm,
            Some(top),
        )
    } else {
        links::build(
            toolpath,
            plan.reference_z,
            plan.params.approach_mm,
            plan.clearance_mm,
        )
    }
    .map_err(|e| format!("Error planificando movimientos propuestos: {e}"))?;
    // La validacion es inmutable y trabaja con la secuencia final de movimientos.
    let planning_secs = planning_start.elapsed().as_secs_f64();
    if cancelled.load(Ordering::Relaxed) {
        return Err("Calculo cancelado".into());
    }
    advance_phase(4);
    let validation_start = std::time::Instant::now();
    plan.validate_mounting(&linked, cancelled)?;
    let validation = validation::validate_cancelable(&linked, || {
        if cancelled.load(Ordering::Relaxed) {
            Err("Calculo cancelado".to_owned())
        } else {
            Ok(())
        }
    })?;
    let validation_secs = validation_start.elapsed().as_secs_f64();
    Ok(CorePath {
        linked,
        validation,
        planning_secs,
        validation_secs,
    })
}

#[cfg(test)]
mod isolated_tests {
    use super::*;
    use cam_libre_visor::{cam_geometry::zgrid::GridSource, toolpath::RasterPattern};

    fn write_plane() -> std::path::PathBuf {
        let mut bytes = vec![0u8; 80];
        bytes.extend_from_slice(&2u32.to_le_bytes());
        for tri in [
            [[0.0f32, 0., 5.], [2., 0., 5.], [0., 2., 5.]],
            [[2., 2., 5.], [0., 2., 5.], [2., 0., 5.]],
        ] {
            bytes.extend_from_slice(&[0u8; 12]);
            for point in tri {
                for v in point {
                    bytes.extend_from_slice(&v.to_le_bytes());
                }
            }
            bytes.extend_from_slice(&[0u8; 2]);
        }
        let path =
            std::env::temp_dir().join(format!("lagucam-kernel-{}.stl", uuid::Uuid::new_v4()));
        std::fs::write(&path, bytes).unwrap();
        path
    }

    struct Cleanup(std::path::PathBuf);
    impl Drop for Cleanup {
        fn drop(&mut self) {
            let _ = std::fs::remove_file(&self.0);
        }
    }

    fn fixture_plan(step: Option<f64>) -> SamplingPlan {
        SamplingPlan::new(
            Bounds {
                min: [0., 0., 5.],
                max: [2., 2., 5.],
            },
            Parameters {
                diameter: 0.1,
                stepover: 0.4,
                longitudinal: 0.3,
                pass_pattern: RasterPattern::Zigzag,
                ..Default::default()
            },
        )
        .unwrap()
        .with_conditions(CuttingConditions::default())
        .unwrap()
        .with_geometry(step)
        .unwrap()
        .with_stock_top(6.0)
        .unwrap()
        .with_memory_budget(128 * MIB, 2)
        .unwrap()
    }

    fn verify_sample(sample: SampledPath, plan: &SamplingPlan, cancel: &AtomicBool) {
        assert_eq!(sample.contacts, sample.toolpath.contact_points);
        assert!(sample.contacts > 0);
        assert!(sample.workers >= 1);
        assert!(
            sample.prepare_secs >= 0.0
                && sample.contacts_secs >= 0.0
                && sample.trajectory_secs >= 0.0
        );
        assert!(!sample.engine_diagnostics.is_empty());
        assert!(!sample.contact_diagnostics.is_empty());
        let result = finish_contact_path(&sample.toolpath, plan, &|_| {}, cancel).unwrap();
        assert!(
            result.validation.is_structurally_valid(),
            "{:?}",
            result.validation.issues
        );
        assert!(result.validation.cutting_moves > 0);
        assert_eq!(result.linked.clearance_z, 16.0);
        assert!(result.planning_secs >= 0.0 && result.validation_secs >= 0.0);
    }

    fn mounted_fixture(step: Option<f64>, z_limits: [f64; 2]) -> SamplingPlan {
        let baseline = fixture_plan(step);
        SamplingPlan::for_mounted_domain(
            baseline.model_bounds,
            baseline.params,
            None,
            baseline.clearance_mm,
            Some(z_limits),
            AreaXY {
                x_min: -1.,
                x_max: 3.,
                y_min: -1.,
                y_max: 3.,
            },
            vec![Bounds {
                min: [0.85, 0.65, 0.],
                max: [1.15, 1.35, 7.],
            }],
            0.05,
        )
        .unwrap()
        .with_geometry(step)
        .unwrap()
        .with_stock_top(6.)
        .unwrap()
        .with_memory_budget(128 * MIB, 2)
        .unwrap()
    }

    #[test]
    fn mounted_domain_clips_centres_and_blocks_crossings() {
        let plan = SamplingPlan::for_mounted_domain(
            Bounds {
                min: [0.; 3],
                max: [10., 10., 5.],
            },
            Parameters {
                diameter: 2.,
                stepover: 1.,
                longitudinal: 1.,
                ..Default::default()
            },
            None,
            10.,
            Some([2., 5.]),
            AreaXY {
                x_min: 0.,
                x_max: 10.,
                y_min: 0.,
                y_max: 10.,
            },
            vec![Bounds {
                min: [4., 4., 0.],
                max: [5., 6., 8.],
            }],
            1.,
        )
        .unwrap()
        .with_stock_top(6.)
        .unwrap();
        assert_eq!(plan.xy(0, 0), [1., 1.]);
        assert_eq!(plan.xy(plan.lines - 1, plan.samples - 1), [9., 9.]);
        assert_eq!(plan.filter_contact(Some([2., 5., 1.]), None), None);
        assert_eq!(plan.filter_contact(Some([2., 5., 6.]), None), None);
        let a = [2., 5., 4.];
        let b = [7., 5., 4.];
        assert_eq!(plan.filter_contact(Some(a), None), Some(a));
        assert_eq!(plan.filter_contact(Some(b), None), Some(b));
        assert_eq!(plan.filter_contact(Some([4., 5., 4.]), None), None);
        assert_eq!(plan.filter_contact(Some(b), Some(a)), None);
        let path = Toolpath::from_contact_grid_with_pattern(
            vec![vec![
                Some([1., 5., 4.]),
                Some(a),
                None,
                Some(b),
                Some([8., 5., 4.]),
            ]],
            5,
            RasterPattern::Unidirectional,
        )
        .unwrap();
        let cancel = AtomicBool::new(false);
        let result = finish_contact_path(&path, &plan, &|_| {}, &cancel).unwrap();
        assert!(result.validation.is_structurally_valid());
        assert!(result.linked.approach_z > 8.);
        assert_eq!(result.linked.clearance_z, 16.);
        let bad = Toolpath::from_contact_grid_with_pattern(
            vec![vec![Some(a), Some(b)]],
            2,
            RasterPattern::Unidirectional,
        )
        .unwrap();
        assert!(finish_contact_path(&bad, &plan, &|_| {}, &cancel).is_err());
        let mut low = plan.clone();
        low.clearance_mm = 3.;
        assert!(finish_contact_path(&path, &low, &|_| {}, &cancel).is_err());
    }

    #[test]
    fn mounted_bvh_and_zgrid_filter_the_same_domain() {
        let path = write_plane();
        let _cleanup = Cleanup(path.clone());
        let cancel = AtomicBool::new(false);
        let cutter = CutterGeometry::BallNose {
            diameter_model: 0.1,
        };
        for range in [[4., 6.], [6.5, 7.5]] {
            let bvh = mounted_fixture(None, range);
            let limits = bvh.bvh_limits().unwrap();
            let (engine, report) = ContactSolver::open_stl(&path, limits, &cancel).unwrap();
            let (sample_b, engines) = sample_bvh(
                engine,
                &report,
                limits,
                &bvh,
                cutter,
                &cancel,
                &AtomicUsize::new(0),
                1,
                Instant::now(),
                &|_| {},
                || Ok(()),
            )
            .unwrap();
            drop(engines);
            let step = 0.025;
            let grid = mounted_fixture(Some(step), range);
            let (budget, estimate, workspace) = grid.grid_requirements(step).unwrap();
            let (bank, grid_budget) = grid
                .grid_bank(cutter, step, budget, estimate, workspace)
                .unwrap();
            let source = GridSource::open(&path, step, grid_budget, None, &cancel).unwrap();
            let sample_g = sample_grid(
                source.grid(),
                &bank,
                &grid,
                step,
                workspace,
                &cancel,
                &AtomicUsize::new(0),
                1,
                Instant::now(),
                &|_| {},
                || source.check_source(),
            )
            .unwrap();
            for (sample, plan) in [(sample_b, &bvh), (sample_g, &grid)] {
                if range[0] > 6. {
                    assert_eq!(sample.contacts, 0);
                    assert!(finish_contact_path(&sample.toolpath, plan, &|_| {}, &cancel).is_err());
                } else {
                    assert!(sample.contacts > 0 && sample.contacts < plan.total());
                    for segment in &sample.toolpath.segments {
                        for p in &segment.points {
                            assert!(plan.z_allowed(p[2]));
                            assert!(!plan.obstacle_hit(*p, *p));
                        }
                    }
                    verify_sample(sample, plan, &cancel);
                }
            }
        }
    }

    #[test]
    fn prepared_bvh_runs_without_application() {
        let path = write_plane();
        let _cleanup = Cleanup(path.clone());
        let plan = fixture_plan(None);
        let cancel = AtomicBool::new(false);
        let progress = AtomicUsize::new(0);
        let cutter = CutterGeometry::BallNose {
            diameter_model: 0.1,
        };
        let limits = plan.bvh_limits().unwrap();
        let started = Instant::now();
        let (engine, report) = ContactSolver::open_stl(&path, limits, &cancel).unwrap();
        let (sample, engines) = sample_bvh(
            engine,
            &report,
            limits,
            &plan,
            cutter,
            &cancel,
            &progress,
            1,
            started,
            &|_| {},
            || Ok(()),
        )
        .unwrap();
        assert_eq!(engines.len(), 1);
        drop(engines);
        assert_eq!(progress.load(Ordering::Relaxed), plan.total());
        assert!(plan.memory_log(2).unwrap().contains("budget_bytes="));
        assert_eq!(plan.conditions, CuttingConditions::default());
        verify_sample(sample, &plan, &cancel);
    }

    #[test]
    fn prepared_zgrid_runs_without_application() {
        let path = write_plane();
        let _cleanup = Cleanup(path.clone());
        let step = 0.025;
        let plan = fixture_plan(Some(step));
        let cutter = CutterGeometry::BallNose {
            diameter_model: 0.1,
        };
        let cancel = AtomicBool::new(false);
        let progress = AtomicUsize::new(0);
        let started = Instant::now();
        let (budget, estimate, workspace) = plan.grid_requirements(step).unwrap();
        let (bank, grid_budget) = plan
            .grid_bank(cutter, step, budget, estimate, workspace)
            .unwrap();
        let source = GridSource::open(&path, step, grid_budget, None, &cancel).unwrap();
        let sample = sample_grid(
            source.grid(),
            &bank,
            &plan,
            step,
            workspace,
            &cancel,
            &progress,
            1,
            started,
            &|_| {},
            || source.check_source(),
        )
        .unwrap();
        assert_eq!(progress.load(Ordering::Relaxed), plan.total());
        verify_sample(sample, &plan, &cancel);
    }

    #[test]
    fn explicit_inputs_and_source_failure_do_not_publish_a_path() {
        let path = write_plane();
        let _cleanup = Cleanup(path.clone());
        let plan = fixture_plan(None);
        assert!(plan.clone().with_stock_top(f64::NAN).is_err());
        let cutter = CutterGeometry::BallNose {
            diameter_model: 0.1,
        };
        let cancel = AtomicBool::new(false);
        let limits = plan.bvh_limits().unwrap();
        let (engine, report) = ContactSolver::open_stl(&path, limits, &cancel).unwrap();
        let result = sample_bvh(
            engine,
            &report,
            limits,
            &plan,
            cutter,
            &cancel,
            &AtomicUsize::new(0),
            1,
            Instant::now(),
            &|_| {},
            || Err("origen cambiado".into()),
        );
        assert!(matches!(result, Err(error) if error == "origen cambiado"));
        let (engine, report) = ContactSolver::open_stl(&path, limits, &cancel).unwrap();
        cancel.store(true, Ordering::Relaxed);
        let result = sample_bvh(
            engine,
            &report,
            limits,
            &plan,
            cutter,
            &cancel,
            &AtomicUsize::new(0),
            1,
            Instant::now(),
            &|_| {},
            || Ok(()),
        );
        assert!(matches!(result, Err(error) if error.contains("cancelado")));
    }
}
