//! Adaptador de dominio geometrico Z-grid para el planificador multinivel Z.
//! El material nominal, las pasadas y el ejecutor XYZ siguen siendo propios de Z.
use super::*;
use cam_libre_visor::cam_geometry::zgrid::{
    GridSource,
    protection::{Limits as QueryLimits, Protection},
};
use std::{cell::Cell, sync::Arc, time::Instant};

pub(super) struct GridDomain {
    source: Arc<GridSource>,
    cutoff_z: f64,
    limits: QueryLimits,
    row_calls: Cell<usize>,
    segment_calls: Cell<usize>,
    visits: Cell<usize>,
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
    fn new(
        source: Arc<GridSource>,
        cutoff_z: f64,
        max_visits: usize,
        max_intervals: usize,
    ) -> Result<Self, String> {
        Protection::new(source.grid(), cutoff_z)?;
        if max_visits == 0 || max_intervals == 0 {
            return Err("Presupuesto de consultas Z-grid vacio".into());
        }
        Ok(Self {
            source,
            cutoff_z,
            limits: QueryLimits {
                max_visits,
                max_intervals,
            },
            row_calls: Cell::new(0),
            segment_calls: Cell::new(0),
            visits: Cell::new(0),
        })
    }

    pub(super) fn blocked(
        &self,
        a: XY,
        b: XY,
        radius: f64,
        cancel: &AtomicBool,
    ) -> Result<bool, String> {
        // Se comprueba el disco cerrado, no solo el centro de la herramienta.
        let protection = Protection::new(self.source.grid(), self.cutoff_z)?;
        let (blocked, stats) = protection.segment_blocked(a, b, radius, self.limits, cancel)?;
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
    cancel: &AtomicBool,
) -> Result<LayeredPlan, String> {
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
    // Mismo contrato de material de entrada que la ruta planar vectorial:
    // copiar solo si hay prefijo no trivial; techo nominal, no certificacion axial.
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
        let mut planar = PlanarSection::new(&empty, local, p.passes.axis, tool, cancel)?;
        planar.grid = Some(GridDomain::new(
            Arc::clone(source),
            z - inputs.allowance_mm,
            limits.passes.max_queries,
            max_intervals,
        )?);
        let mut geometry = LevelGeometry {
            level: Level::new(local, cancel)?,
            solver: None,
            planar: Some(planar),
        };
        let plan = geometry.plan_complemented_level(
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
            cancel,
        )?;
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
            "ZGRID_LEVEL level={}/{} z={z} passes={} complements={} moves={} residual_mm2={:.6} row_calls={} segment_calls={} grid_visits={} contour_cells={} planning_s={planning_s:.6} total_s={:.6}",
            i + 1,
            targets.len(),
            plan.main.passes.len(),
            plan.complementary.len(),
            out.moves.len() - begin,
            plan.residual.unresolved_estimate_mm2,
            domain.row_calls.get(),
            domain.segment_calls.get(),
            domain.visits.get(),
            plan.counts.grid_cells,
            level_started.elapsed().as_secs_f64(),
        ));
        push(
            &mut records,
            LayerRecord {
                z_mm: z,
                step_mm: step,
                moves: begin..out.moves.len(),
                main_passes: plan.main.passes.len(),
                complements: plan.complementary.len(),
                deferred: plan.main.deferred.len(),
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
    if let Some(first_z) = first_missing {
        if out.moves.is_empty() {
            return Err(format!(
                "Sin acceso en Z={first_z:.3}. Revise las dimensiones de entrada"
            ));
        }
        drop(context);
        let mut sample = Heights::new(
            inputs,
            p.material.cell_mm,
            limits.material.max_cells,
            cancel,
        )?;
        check_residual(
            &mut sample,
            &records,
            &out.moves,
            tool,
            p.entries.max_axial_mm,
            first_z,
            &mut budget,
            cancel,
        )?;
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
        height_cells: [0, 0],
        #[cfg(test)]
        upper_z_mm: Vec::new(),
        raised_transfers: out.raised,
        global_transfers: out.global,
        height_cell_visits: budget.cells,
        transfer_queries: budget.queries,
    })
}

// Reproducir el barrido nominal en centros de celda, sin borrar huecos
// entre niveles. No sustituye a la comprobacion geometrica de traslados.
fn check_residual(
    stock: &mut Heights,
    layers: &[LayerRecord],
    moves: &[LayerMove],
    r: f64,
    max_depth: f64,
    first_z: f64,
    budget: &mut Budget,
    cancel: &AtomicBool,
) -> Result<(), String> {
    for layer in layers {
        for m in &moves[layer.moves.clone()] {
            check_cancel(cancel)?;
            if !matches!(m.kind, MoveKind::Cut | MoveKind::Entry) {
                continue;
            }
            let z = m.to_mm[2];
            let a = xy(m.from_mm);
            let b = xy(m.to_mm);
            let c = Capsule::new(a, b, r, stock.scale)?;
            let (lo, hi) = stock.range(a, b, r);
            for y in lo[1]..=hi[1] {
                for x in lo[0]..=hi[0] {
                    budget.cell(cancel)?;
                    let k = y * stock.dims[0] + x;
                    if stock.values[k] <= z {
                        continue;
                    }
                    let (l, h) = stock.bounds(x, y);
                    let q = [(l[0] + h[0]) * 0.5, (l[1] + h[1]) * 0.5];
                    if c.distance(q)? > r {
                        continue;
                    }
                    if layer.z_mm < first_z && stock.values[k] - z > max_depth + 1e-8 {
                        return Err(format!(
                            "Material pendiente tras Z={first_z:.3}: profundidad axial excesiva en Z={z:.3} en {q:?}"
                        ));
                    }
                    // En descenso solo se atribuye la cota final al disco de llegada.
                    if m.from_mm[2] == z || (q[0] - b[0]).hypot(q[1] - b[1]) <= r {
                        stock.values[k] = z;
                    }
                }
            }
        }
    }
    Ok(())
}
