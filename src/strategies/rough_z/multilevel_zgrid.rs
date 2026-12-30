//! Adaptador de dominio geometrico Z-grid para el planificador multinivel Z.
//! El material nominal, las pasadas y el ejecutor XYZ siguen siendo propios de Z.
use super::*;
use super::super::contours::{SlotMask, SlotPreview};
use cam_libre_visor::cam_geometry::zgrid::{
    GridSource,
    protection::{Limits as QueryLimits, Protection},
};
use std::{cell::Cell, sync::Arc, time::Instant};

type SegmentSlot = Cell<Option<([f64; 5], bool)>>;
const CACHE_SIZE: usize = 32768;
pub(super) struct GridDomain {
    source: Arc<GridSource>,
    cutoff_z: f64,
    limits: QueryLimits,
    row_calls: Cell<usize>,
    segment_calls: Cell<usize>,
    visits: Cell<usize>,
    high: Vec<XY>,
    protected: Vec<bool>,
    layout: Option<(XY, XY, [usize; 2])>,
    cache: Vec<SegmentSlot>,
    hits: Cell<usize>,
}

impl GridDomain {
    pub(super) fn free_transfer(
        &self,
        a: XY,
        b: XY,
        r: f64,
        allowance: f64,
        z: f64,
        cancel: &AtomicBool,
    ) -> Result<bool, String> {
        let protection = Protection::new(self.source.grid(), z - allowance)?;
        let (blocked, _) = protection.segment_blocked(a, b, r + allowance, self.limits, cancel)?;
        Ok(!blocked)
    }
    pub(super) fn new(
        source: Arc<GridSource>,
        cutoff_z: f64,
        max_visits: usize,
        max_intervals: usize,
    ) -> Result<Self, String> {
        Protection::new(source.grid(), cutoff_z)?;
        if max_visits == 0 || max_intervals == 0 {
            return Err("Presupuesto de consultas Z-grid vacio".into());
        }
        // Cache por cota solo para la geometria inmutable del modelo.
        let mut cache = Vec::new();
        cache
            .try_reserve_exact(CACHE_SIZE)
            .map_err(|_| "Sin memoria para consultas Z-grid")?;
        cache.resize_with(CACHE_SIZE, || Cell::new(None));
        Ok(Self {
            cache,
            hits: Cell::new(0),
            source,
            cutoff_z,
            limits: QueryLimits {
                max_visits,
                max_intervals,
            },
            row_calls: Cell::new(0),
            segment_calls: Cell::new(0),
            visits: Cell::new(0),
            high: Vec::new(),
            protected: Vec::new(),
            layout: None,
        })
    }

    // Comprobar la cobertura de cada fila fisica Z-grid. Un raster de
    // pasadas vacio no demuestra que tampoco haya contornos mecanizables.
    pub(super) fn covered(&self, stock: Bounds, cancel: &AtomicBool) -> Result<bool, String> {
        let grid = self.source.grid();
        let origin = grid.origin();
        let dims = grid.dimensions();
        let step = grid.step();
        // Si la guarda numerica pudiera unir dos filas distintas, no descartar.
        let scale = self
            .source
            .upper_xy()
            .into_iter()
            .chain(origin)
            .map(f64::abs)
            .fold(1., f64::max);
        if step <= 128. * f64::EPSILON * scale {
            return Ok(false);
        }
        if (0..2)
            .any(|i| stock.min[i] < origin[i] || stock.max[i] > origin[i] + step * dims[i] as f64)
        {
            return Ok(false);
        }
        let protection = Protection::new(grid, self.cutoff_z)?;
        let mut row = Vec::new();
        for j in 0..dims[1] {
            check_cancel(cancel)?;
            let lo = origin[1] + step * j as f64;
            let hi = origin[1] + step * (j + 1) as f64;
            if hi <= stock.min[1] || lo >= stock.max[1] {
                continue;
            }
            let y = lo + (hi - lo) * 0.5;
            if y <= lo || y >= hi {
                return Ok(false);
            }
            protection.row_intervals(
                0,
                y,
                stock.min[0],
                stock.max[0],
                0.,
                &mut row,
                self.limits,
                cancel,
            )?;
            if row.as_slice() != [[stock.min[0], stock.max[0]]] {
                return Ok(false);
            }
        }
        Ok(true)
    }
    // Solo indexar centros altos fuera de la proteccion inmutable. El orden
    // por Y permite acotar las consultas de enlaces y de contornos.
    pub(super) fn index_high(
        &mut self,
        stock: &Heights,
        top: f64,
        cancel: &AtomicBool,
    ) -> Result<(), String> {
        let cut = stock.cut.as_ref().ok_or("Falta estado entre capas")?;
        self.high.clear();
        self.protected.clear();
        self.layout = Some((xy(stock.stock.min), stock.step, stock.dims));
        self.protected
            .try_reserve_exact(cut.centers.len())
            .map_err(|_| "Sin memoria para mascara de material")?;
        let protect = Protection::new(self.source.grid(), self.cutoff_z)?;
        let mut row = Vec::new();
        for (j, values) in cut.centers.chunks_exact(stock.dims[0]).enumerate() {
            check_cancel(cancel)?;
            let y = stock.stock.min[1] + (j as f64 + 0.5) * stock.step[1];
            protect.row_intervals(
                0,
                y,
                stock.stock.min[0],
                stock.stock.max[0],
                0.,
                &mut row,
                self.limits,
                cancel,
            )?;
            let mut k = 0;
            for (i, &height) in values.iter().enumerate() {
                if i % 4096 == 0 {
                    check_cancel(cancel)?
                }

                let x = stock.stock.min[0] + (i as f64 + 0.5) * stock.step[0];
                while k < row.len() && row[k][1] < x {
                    k += 1
                }
                let inside = k < row.len() && x >= row[k][0];
                self.protected.push(inside);
                if !inside && height > top + 1e-8 {
                    push(&mut self.high, [x, y])?
                }
            }
        }
        Ok(())
    }
    // Solo respuestas positivas. Si el centro de material difiere de la
    // muestra mas que la guarda, conservar la consulta geometrica completa.
    pub(super) fn protected_sample(&self, index: usize, nx: usize, p: XY, guard: f64) -> bool {
        let Some((origin, step, dims)) = self.layout else {
            return false;
        };
        if dims[0] != nx || !self.protected.get(index).copied().unwrap_or(false) {
            return false;
        }
        let ij = [index % nx, index / nx];
        (0..2).all(|i| (origin[i] + (ij[i] as f64 + 0.5) * step[i] - p[i]).abs() < guard * 0.25)
    }
    fn band(&self, lo: f64, hi: f64) -> &[XY] {
        &self.high
            [self.high.partition_point(|p| p[1] < lo)..self.high.partition_point(|p| p[1] <= hi)]
    }
    pub(super) fn high_stock(
        &self,
        a: XY,
        b: XY,
        r: f64,
        cancel: &AtomicBool,
    ) -> Result<bool, String> {
        let radius = r + PLANAR_EPS;
        for (i, &q) in self
            .band(a[1].min(b[1]) - radius, a[1].max(b[1]) + radius)
            .iter()
            .enumerate()
        {
            if i % 1024 == 0 {
                check_cancel(cancel)?
            }
            if planar_point_distance2(q, a, b) <= radius * radius {
                return Ok(true);
            }
        }
        Ok(false)
    }

    pub(super) fn blocked(
        &self,
        a: XY,
        b: XY,
        radius: f64,
        cancel: &AtomicBool,
    ) -> Result<bool, String> {
        check_cancel(cancel)?;
        let key = [a[0], a[1], b[0], b[1], radius];
        let slot = if a != b {
            let hash = key.iter().fold(0u64, |h, v| {
                (h ^ v.to_bits())
                    .wrapping_mul(0x9E3779B97F4A7C15)
                    .rotate_left(21)
            });
            let slot = &self.cache[hash as usize & (self.cache.len() - 1)];
            if let Some((saved, value)) = slot.get()
                && saved == key
            {
                self.hits.set(self.hits.get().saturating_add(1));
                return Ok(value);
            }
            Some(slot)
        } else {
            None
        };
        // Se comprueba el disco cerrado, no solo el centro de la herramienta.
        let protection = Protection::new(self.source.grid(), self.cutoff_z)?;
        let (blocked, stats) = protection.segment_blocked(a, b, radius, self.limits, cancel)?;
        if let Some(slot) = slot {
            slot.set(Some((key, blocked)));
        }
        self.segment_calls
            .set(self.segment_calls.get().saturating_add(1));
        self.visits
            .set(self.visits.get().saturating_add(stats.visits));
        Ok(blocked)
    }

    pub(super) fn append_intervals(
        &self,
        axis: usize,
        across: f64,
        lo: f64,
        hi: f64,
        radius: f64,
        out: &mut Vec<XY>,
        scratch: &mut Vec<XY>,
        queries: &mut usize,
        cap: usize,
        cancel: &AtomicBool,
    ) -> Result<(), String> {
        if hi < lo {
            return Ok(());
        }
        let protection = Protection::new(self.source.grid(), self.cutoff_z)?;
        // Separar numericamente los extremos de pasadas del contacto cerrado.
        // No reducir el radio que se utiliza en las comprobaciones posteriores.
        let scale = self
            .source
            .grid()
            .origin()
            .into_iter()
            .chain(self.source.upper_xy())
            .chain([across, lo, hi, radius])
            .map(f64::abs)
            .fold(1.0, f64::max);
        let pad = (4.0 * PLANAR_EPS).max(64.0 * f64::EPSILON * scale);
        let stats = protection.row_intervals(
            axis,
            across,
            lo,
            hi,
            radius + pad,
            scratch,
            QueryLimits {
                max_visits: cap.saturating_sub(*queries).min(self.limits.max_visits),
                max_intervals: self.limits.max_intervals,
            },
            cancel,
        )?;
        *queries = queries
            .checked_add(stats.visits)
            .ok_or("Contador Z-grid fuera de rango")?;
        out.try_reserve(scratch.len())
            .map_err(|_| "Memoria insuficiente para intervalos Z-grid")?;
        out.extend_from_slice(scratch);
        let r = radius + pad;
        let points = if axis == 0 {
            self.band(across - r, across + r)
        } else {
            self.band(lo - r, hi + r)
        };
        for (i, &q) in points.iter().enumerate() {
            if i % 1024 == 0 {
                check_cancel(cancel)?;
            }
            let dy = (q[1 - axis] - across).abs();
            if dy <= r {
                residual_visit(queries, cap)?;
                let dx = ((r - dy) * (r + dy)).sqrt();
                push(out, [q[axis] - dx, q[axis] + dx])?;
            }
        }
        self.row_calls.set(self.row_calls.get().saturating_add(1));
        self.visits
            .set(self.visits.get().saturating_add(stats.visits));
        Ok(())
    }
}

/// Ruta de produccion seleccionada solamente cuando la opcion CAM es Z-grid.
/// No carga secciones STL ni poligonos de proyeccion; construye un dominio
/// temporal por cota a partir del mismo campo conservador de alturas.
/// Se conserva la ruta vectorial por separado durante la comparacion.
pub(crate) fn plan_grid(
    source: &Arc<GridSource>,
    inputs: LevelInputs<'_>,
    p: LayerParameters,
    limits: LayerLimits,
    max_intervals: usize,
    progress: &dyn Fn(usize, usize, f64),
    slot_preview: &mut Option<SlotPreview>,
    cancel: &AtomicBool,
) -> Result<LayeredPlan, String> {
    *slot_preview = None;
    check_cancel(cancel)?;
    source.check_source()?;
    let started = Instant::now();
    let safe = p.entries.approach_z_mm;
    if !safe.is_finite()
        || safe <= inputs.stock.max[2]
        || inputs.obstacles.iter().any(|b| b.max[2] >= safe)
    {
        return Err("Despeje global insuficiente sobre bruto u obstaculos".into());
    }
    let tool = match inputs.cutter {
        CutterGeometry::Flat { diameter_model }
        | CutterGeometry::BullNose { diameter_model, .. } => diameter_model * 0.5,
        _ => return Err("Desbaste Z-grid: fresa no soportada".into()),
    };
    let finish = tool + inputs.allowance_mm;
    let rough = finish + inputs.radial_reserve_mm;
    let pitch = 2.0 * tool * p.passes.max_step_percent / 100.0;
    if !positive(tool)
        || !positive(finish)
        || !positive(rough)
        || !positive(pitch)
        || finish < tool
        || rough < finish
    {
        return Err("Parametros de offset 2D invalidos".into());
    }
    // El prefijo indica donde hay material en el espesor de cada capa.
    // Los cortes propios, siempre por encima de la capa siguiente, no
    // vacian ese espesor. Su altura real se conserva aparte en context.cut
    // para excluir los restos altos antes de elegir accesos y contornos.
    let mut local_heights = Vec::new();
    let mut entry_top = inputs.stock.max[2];
    let residual_cells = match inputs.material {
        MaterialInput::Original => None,
        MaterialInput::UpperHeightCells { cells, upper_z } => {
            let material = PlanarMaterial::new(inputs.stock, inputs.material, cancel)?;
            if upper_z.len() > limits.material.max_cells {
                return Err("Plan 2D: presupuesto de celdas de material previo agotado".into());
            }
            entry_top = material.max_upper_z;
            if upper_z.iter().all(|&h| h == inputs.stock.max[2]) {
                None
            } else {
                local_heights
                    .try_reserve_exact(upper_z.len())
                    .map_err(|_| "Memoria insuficiente para alturas Z")?;
                for block in upper_z.chunks(4096) {
                    check_cancel(cancel)?;
                    local_heights.extend_from_slice(block);
                }
                Some(cells)
            }
        }
    };
    let top = entry_top.min(inputs.operation.max[2]);
    let floor = inputs.stock.min[2].max(inputs.operation.min[2]);
    if residual_cells.is_some() && top <= floor {
        return Err("Desbaste Z: no queda material por encima de la cota final".into());
    }
    let targets = levels(
        top,
        floor,
        p.entries.max_axial_mm,
        limits.max_levels,
        cancel,
    )?;
    if residual_cells.is_some()
        && local_heights
            .len()
            .checked_mul(targets.len().saturating_mul(4).saturating_add(2))
            .is_none_or(|visits| visits > limits.max_height_cell_visits)
    {
        return Err("Plan 2D: presupuesto de visitas de alturas de material previo agotado".into());
    }
    if targets
        .first()
        .is_some_and(|&first| entry_top - first > p.entries.max_axial_mm)
    {
        return Err(
            "La primera capa supera el paso Z desde la cota superior del material de entrada"
                .into(),
        );
    }
    trace_line(format_args!(
        "ZGRID_PLAN_BEGIN triangles={} dims={:?} step_mm={} grid_bytes={} levels={} stock_top={} contour=implicit",
        source.triangles(),
        source.grid().dimensions(),
        source.grid().step(),
        source.grid().bytes(),
        targets.len(),
        entry_top,
    ));
    let empty = ProbeTopology {
        points: Vec::new(),
        adjacency: Vec::new(),
        edges: Vec::new(),
        chains: Vec::new(),
    };
    let mut previous = top;
    let mut context = Heights::new(
        inputs,
        p.material.cell_mm,
        limits.material.max_cells,
        cancel,
    )?;
    let mut centers = Vec::new();
    centers
        .try_reserve_exact(context.values.len())
        .map_err(|_| "Sin memoria para el material entre capas")?;
    for block in context.values.chunks(4096) {
        check_cancel(cancel)?;
        centers.extend_from_slice(block);
    }
    context.cut = Some(CutStock {
        removed_mm3: 0.,
        centers,
        max_depth: p.entries.max_axial_mm,
    });
    let mut covered = false;
    // Presupuesto por grafo. Cada fila visita las columnas de la banda
    // protegida del disco. La resolución del material no es la del modelo.
    let mut limits = limits;
    let dims = source.grid().dimensions();
    let band = (2.0 * rough / source.grid().step()).ceil() as usize;
    let per_row = dims[0]
        .max(dims[1])
        .checked_mul(band.saturating_add(6))
        .ok_or("Banda Z-grid fuera de rango")?;
    let visits = per_row
        .checked_mul(limits.passes.max_rows)
        .ok_or("Presupuesto de filas Z-grid fuera de rango")?;
    limits.passes.max_queries = limits
        .passes
        .max_queries
        .checked_add(visits)
        .ok_or("Presupuesto Z-grid fuera de rango")?;
    let mut budget = Budget {
        cells: 0,
        queries: 0,
        limits,
    };
    let mut out = Execution {
        level_links: Some(LevelLinks::default()),
        start: None,
        position: None,
        moves: Vec::new(),
        raised: 0,
        global: 0,
        cap: limits.max_moves,
    };
    let mut records = Vec::new();
    use entries::{DeferredReason, EntryFallback};
    let mut first_missing = None;
    let mut pending = 0;
    let mut status = LayerStatus::ReachedFloor;
    for (i, &z) in targets.iter().enumerate() {
        progress(i, targets.len(), z);
        check_cancel(cancel)?;
        let level_started = Instant::now();
        let mut stock = inputs.stock;
        stock.max[2] = previous;
        let mut operation = inputs.operation;
        operation.max[2] = previous;
        let material = if let Some(cells) = residual_cells {
            for block in local_heights.chunks_mut(4096) {
                check_cancel(cancel)?;
                for h in block {
                    *h = h.min(previous);
                }
            }
            MaterialInput::UpperHeightCells {
                cells,
                upper_z: &local_heights,
            }
        } else {
            MaterialInput::Original
        };
        let local = LevelInputs {
            stock,
            operation,
            z_mm: z,
            material,
            ..inputs
        };
        // Se conserva el montaje y el material residual de PlanarSection;
        // el modelo se consulta exclusivamente a traves del dominio Z-grid.
        let level = Level::new(local, cancel)?;
        let mut planar = PlanarSection::new(&empty, local, p.passes.axis, tool, cancel)?;
        let mut grid = GridDomain::new(
            Arc::clone(source),
            z - inputs.allowance_mm,
            limits.passes.max_queries,
            max_intervals,
        )?;
        if !covered {
            covered = grid.covered(inputs.stock, cancel)?;
        }
        if covered {
            // Al descender, el conjunto protegido solo puede crecer.
            let mut area = 0.;
            for block in context.values.chunks(4096) {
                check_cancel(cancel)?;
                area += block.iter().filter(|&&h| h > z).count() as f64;
            }
            area *= context.step[0] * context.step[1];
            trace_line(format_args!(
                "ZGRID_SKIP level={} z={z} fully_protected",
                i + 1
            ));
            push(
                &mut records,
                LayerRecord {
                    quality: LayerQuality { protected: true, ..Default::default() },
                    z_mm: z,
                    step_mm: previous - z,
                    moves: out.moves.len()..out.moves.len(),
                    main_passes: 0,
                    complements: 0,
                    deferred: 0,
                    pending_xy: None,
                    entry_not_found: 0,
                    remaining: MaterialAreas {
                        estimate_mm2: area,
                        possible_mm2: area,
                    },
                    residual: ResidualBreakdown {
                        protected_estimate_mm2: area,
                        ..Default::default()
                    },
                },
            )?;
            previous = z;
            continue;
        }
        // El techo efectivo es la cota anterior incluso en el ultimo paso corto.
        grid.index_high(&context, previous, cancel)?;
        trace_line(format_args!("ZGRID_STOCK z={z} high={}", grid.high.len()));
        planar.grid = Some(grid);
        let mut geometry = LevelGeometry {
            level,
            solver: None,
            planar: Some(planar),
        };
        let mut rejected = None;
        let planned = geometry.plan_with_cost(
            p.passes,
            limits.passes,
            p.material,
            limits.material,
            p.sense,
            limits.planning,
            p.turns,
            limits.turns,
            p.entries,
            limits.entries,
            p.complements,
            limits.complements,
            Some(&mut rejected),
            cancel,
            |g, plan| {
                // Ejecutar contra una copia independiente. Conservar posicion,
                // topes y alturas del comienzo del nivel para las dos rutas.
                let copy = |values: &[f64]| -> Result<Vec<f64>, String> {
                    let mut v = Vec::new();
                    v.try_reserve_exact(values.len())
                        .map_err(|_| "Sin memoria para comparar enlaces")?;
                    for block in values.chunks(4096) {
                        check_cancel(cancel)?;
                        v.extend_from_slice(block);
                    }
                    Ok(v)
                };
                let mut trial = Heights {
                    values: copy(&context.values)?,
                    cut: match &context.cut {
                        Some(c) => Some(CutStock {
                            removed_mm3: 0.,
                            centers: copy(&c.centers)?,
                            max_depth: c.max_depth,
                        }),
                        None => None,
                    },
                    stock: context.stock,
                    dims: context.dims,
                    step: context.step,
                    scale: context.scale,
                };
                let mut preview = Execution {
                    level_links: None,
                    start: out.start,
                    position: out.position,
                    moves: Vec::new(),
                    raised: 0,
                    global: 0,
                    cap: out.cap.saturating_sub(out.moves.len()),
                };
                let mut trial_budget = Budget {
                    cells: budget.cells,
                    queries: budget.queries,
                    limits,
                };
                execute(
                    plan,
                    g,
                    &mut trial,
                    z,
                    previous - z,
                    p,
                    &mut trial_budget,
                    &mut preview,
                    cancel,
                )?;
                let mut minutes = 0.;
                let mut links = 0.;
                for mv in &preview.moves {
                    check_cancel(cancel)?;
                    let a = mv.from_mm;
                    let b = mv.to_mm;
                    let t = (b[0] - a[0]).hypot(b[1] - a[1]).hypot(b[2] - a[2]) / mv.feed_mm_min;
                    minutes += t;
                    if mv.kind != MoveKind::Cut {
                        links += t;
                    }
                }
                trace_line(format_args!(
                    "XYZ_COST z={z} minutes={minutes} access_min={links}"
                ));
                Ok(minutes)
            },
        );
        let plan = match planned {
            Ok(plan) => plan,
            Err(error) => {
                // Solo la salida tipada de agotamiento por ranurado permite
                // conservar el prefijo. No capturar otros errores por su texto.
                let Some(mut rejection) = rejected else { return Err(error); };
                check_cancel(cancel)?;
                if let Some(domain) = geometry.planar.as_mut().and_then(|v| v.grid.as_mut())
                    && let Some((origin, step, dims)) = domain.layout
                {
                    rejection.mask = Some(SlotMask {
                        origin, step, dims,
                        protected: std::mem::take(&mut domain.protected),
                    });
                }
                let pt = rejection.hit.point;
                *slot_preview = Some(rejection);
                if out.moves.is_empty() { return Err(error); }
                status = LayerStatus::SlotBlocked { z_mm: z, pt, pending };
                trace_line(format_args!("ZGRID_PARTIAL_STOP z={z} pt={pt:?} completed={i}"));
                // No ejecutar este candidato, no barrer su material, no descender.
                // La retirada final del prefijo se realiza en la ruta comun.
                break;
            }
        };
        let planning_s = level_started.elapsed().as_secs_f64();
        if !plan.main.deferred.is_empty() || plan.counts.entry_not_found != 0 {
            if matches!(
                p.entries.fallback,
                EntryFallback::Ramp { .. } | EntryFallback::Helix { .. }
            ) && plan
                .main
                .deferred
                .iter()
                .all(|d| d.reason == DeferredReason::EntryNotFound)
            {
                first_missing.get_or_insert(z);
                pending += plan.main.deferred.len() + plan.counts.entry_not_found;
            } else {
                return Err(format!(
                    "Plan Z-grid bloqueado en Z={z}: pasadas pendientes={}, entradas fallidas={}",
                    plan.main.deferred.len(),
                    plan.counts.entry_not_found
                ));
            }
        }
        if plan.residual.unresolved_estimate_mm2 > 0.0
            || (p.complements.contour && plan.residual.reserve_band_estimate_mm2 > 0.0)
        {
            status = LayerStatus::Incomplete;
        }
        out.level_links = Some(LevelLinks::default());
        let initial_volume = context.cut.as_ref().map(|c| c.removed_mm3);
        let begin = out.moves.len();
        let step = previous - z;
        execute(
            &plan,
            &mut geometry,
            &mut context,
            z,
            step,
            p,
            &mut budget,
            &mut out,
            cancel,
        )?;
        let domain = geometry
            .planar
            .as_ref()
            .and_then(|v| v.grid.as_ref())
            .ok_or("Falta dominio Z-grid")?;
        trace_line(format_args!(
            "ZGRID_LEVEL level={}/{} z={z} passes={} complements={} moves={} residual_mm2={:.6} row_calls={} segment_calls={} cache_hits={} grid_visits={} contour_cells={} planning_s={planning_s:.6} total_s={:.6}",
            i + 1,
            targets.len(),
            plan.main.passes.len(),
            plan.complementary.len(),
            out.moves.len() - begin,
            plan.residual.unresolved_estimate_mm2,
            domain.row_calls.get(),
            domain.segment_calls.get(),
            domain.hits.get(),
            domain.visits.get(),
            plan.counts.grid_cells,
            level_started.elapsed().as_secs_f64(),
        ));
        push(
            &mut records,
            LayerRecord {
                quality: LayerQuality {
                    removed_mm3: context.cut.as_ref().zip(initial_volume)
                        .map(|(c, initial)| c.removed_mm3 - initial),
                    links: out.level_links.unwrap_or_default(),
                    ..LayerQuality::measure(&plan, p.passes.max_step_percent / 100., cancel)?
                },
                z_mm: z,
                step_mm: step,
                moves: begin..out.moves.len(),
                main_passes: plan.main.passes.len(),
                complements: plan.complementary.len(),
                deferred: plan.main.deferred.len(),
                pending_xy: plan.main.deferred.first().map(|d| d.start_mm).or_else(|| {
                    (plan.counts.entry_not_found > 0)
                        .then_some(plan.counts.last_failed_start)
                        .flatten()
                }),
                entry_not_found: plan.counts.entry_not_found,
                remaining: plan.remaining,
                residual: plan.residual,
            },
        )?;
        previous = z;
    }
    if let Some(pos) = out.position {
        out.stop();
        out.move_to(
            xyz(xy(pos), safe),
            MoveKind::Lift,
            p.complements.feed.void_mm_min,
            true,
            cancel,
        )?;
        if let Some(last) = records.last_mut() {
            last.moves.end = out.moves.len();
        }
    }
    if let Some(first_z) = first_missing
        && !matches!(status, LayerStatus::SlotBlocked { .. })
    {
        if out.moves.is_empty() {
            return Err(format!(
                "Sin acceso en Z={first_z:.3}. Revise las dimensiones de entrada"
            ));
        }
        status = LayerStatus::AccessResidual { first_z, pending };
    }
    check_cancel(cancel)?;
    source.check_source()?;
    trace_line(format_args!(
        "ZGRID_PLAN_END levels={} moves={} status={status:?} total_s={:.6} publication=pending_neutral",
        records.len(),
        out.moves.len(),
        started.elapsed().as_secs_f64(),
    ));
    Ok(LayeredPlan {
        start_mm: out.start,
        moves: out.moves,
        layers: records,
        status,
        #[cfg(test)]
        height_cells: context.dims,
        #[cfg(test)]
        upper_z_mm: context.values,
        raised_transfers: out.raised,
        global_transfers: out.global,
        height_cell_visits: budget.cells,
        transfer_queries: budget.queries,
    })
}
