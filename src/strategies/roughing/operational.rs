//! D6.16b: adaptador experimental de geometria, accesos y trayectoria neutral.
//! La geometria neutral conserva F especifico; seleccion experimental en contour_job.
//! Modelo nominal de fresa plana y bruto rectangular, con acceso desde arriba.
use super::{
    contact_field::{ContactField, FieldPlan, FieldSpec, outer_interval},
    interior_pocket::PocketSpec,
    layers::LevelPlan,
    level_integration::{Batch, IntegratedLevels, IntegrationLimits},
    material::MaterialLayer,
    polygons::{BooleanOp, MAX_VERTICES, PolygonFrame, PolygonSet},
    topology::ExteriorSpec,
};
use cam_libre_visor::{
    cam_geometry::{contact_solver::ContactSolver, zgrid::Grid},
    toolpath_links::{PlannedMove, PlannedMoveKind as K, PlannedToolpath},
    toolpath_validation::{ValidationReport, validate_planned_toolpath_cancelable},
};
use std::{
    cell::Cell,
    sync::atomic::{AtomicBool, Ordering},
};

#[derive(Clone, Copy, Debug)]
pub(super) struct OperationalSpec {
    pub(super) stock_min: [f64; 3],
    pub(super) stock_max: [f64; 3],
    pub(super) model_top: f64,
    pub(super) approach_mm: f64,
    pub(super) clearance_mm: f64,
    pub(super) exterior_gap_mm: f64,
    pub(super) field_step_mm: f64,
    // Sonda independiente de la fresa: sobreaproximacion de P por columna.
    pub(super) probe_diameter_mm: f64,
    pub(super) allowance_mm: f64,
    pub(super) pocket: PocketSpec,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct OperationalLimits {
    pub(super) field_bytes: usize, // presupuesto combinado de los dos campos
    pub(super) protection_cells: usize, // consultas de todas las secciones
    pub(super) clearance_checks: usize, // booleanas de huellas envolventes
    pub(super) neutral_moves: usize,
    pub(super) integration: IntegrationLimits,
}

#[derive(Debug, PartialEq)]
pub(super) struct OperationalPreview {
    pub(super) integrated: IntegratedLevels,
    pub(super) path: PlannedToolpath,
    pub(super) validation: ValidationReport,
}

fn check(cancelled: &AtomicBool) -> Result<(), String> {
    if cancelled.load(Ordering::Relaxed) {
        Err("Calculo cancelado".into())
    } else {
        Ok(())
    }
}

fn debit(left: &Cell<usize>, label: &str) -> Result<(), String> {
    left.set(
        left.get()
            .checked_sub(1)
            .ok_or_else(|| format!("Limite de {label} excedido"))?,
    );
    Ok(())
}

fn stock_xy(spec: OperationalSpec) -> [f64; 4] {
    [
        spec.stock_min[0],
        spec.stock_min[1],
        spec.stock_max[0],
        spec.stock_max[1],
    ]
}

// Expandir hacia fuera antes de formar rectangulos en el marco entero.
fn outer_rect(frame: PolygonFrame, b: [f64; 4]) -> Result<[i64; 4], String> {
    let x = outer_interval(frame, 0, b[0], b[2])?;
    let y = outer_interval(frame, 1, b[1], b[3])?;
    Ok([x[0], y[0], x[1], y[1]])
}

fn heights(spec: OperationalSpec, levels: LevelPlan) -> Result<(f64, f64, f64), String> {
    let r = spec.pocket.radius;
    if spec
        .stock_min
        .iter()
        .zip(spec.stock_max)
        .any(|(a, b)| !a.is_finite() || !b.is_finite() || *a >= b)
        || !spec.model_top.is_finite()
        || ![
            spec.approach_mm,
            spec.clearance_mm,
            spec.exterior_gap_mm,
            spec.field_step_mm,
            spec.probe_diameter_mm,
            r,
        ]
        .iter()
        .all(|v| v.is_finite() && *v > 0.0)
        || spec.probe_diameter_mm > r * 2.0
        || !spec.allowance_mm.is_finite()
        || spec.allowance_mm < 0.0
        || !spec.pocket.stepover.is_finite()
        || spec.pocket.stepover <= 0.0
        || spec.pocket.stepover > 2.0 * r
        || spec.clearance_mm > 1_000_000.0
        || levels.top_z() != spec.stock_max[2]
        || levels.bottom_z() < spec.stock_min[2]
    {
        return Err("Geometria de integracion operativa invalida".into());
    }
    let reference = spec.model_top.max(spec.stock_max[2]);
    let approach = reference + spec.approach_mm;
    let clearance = reference + spec.clearance_mm;
    if !clearance.is_finite() || !(reference < approach && approach < clearance) {
        return Err("Alturas operativas incompatibles".into());
    }
    Ok((reference, approach, clearance))
}

fn field_specs(spec: OperationalSpec) -> (FieldSpec, FieldSpec) {
    let b = stock_xy(spec);
    // Banda exterior suficiente incluso con una celda completa de separacion.
    let margin = (spec.pocket.radius + spec.exterior_gap_mm + 2.0 * spec.field_step_mm).next_up();
    let tool = FieldSpec {
        min: [(b[0] - margin).next_down(), (b[1] - margin).next_down()],
        max: [(b[2] + margin).next_up(), (b[3] + margin).next_up()],
        max_step: spec.field_step_mm,
        diameter: 2.0 * spec.pocket.radius,
        allowance: spec.allowance_mm,
    };
    let probe = FieldSpec {
        min: [b[0], b[1]],
        max: [b[2], b[3]],
        diameter: spec.probe_diameter_mm,
        ..tool
    };
    (tool, probe)
}

// P conserva las columnas con contacto superior a z de una SONDA pequena,
// no el complemento del espacio de centros de la fresa de mecanizado.
// Es una envolvente conservadora (incluye sobreespesor y celdas inciertas),
// no una seccion exacta del solido STL. Puede sobreproteger.
pub(super) fn protection_layers(
    probe: &ContactField,
    levels: LevelPlan,
    bounds: [f64; 4],
    limits: OperationalLimits,
    cancelled: &AtomicBool,
) -> Result<Vec<MaterialLayer>, String> {
    check(cancelled)?;
    let [nx, ny] = probe.dimensions();
    let lo = probe.cell_bounds(0, 0).ok_or("Sonda sin celdas")?;
    let hi = probe
        .cell_bounds(nx - 1, ny - 1)
        .ok_or("Sonda sin celdas")?;
    if [lo[0], lo[1], hi[2], hi[3]] != bounds
        || levels.len() > limits.integration.levels.min(MAX_VERTICES)
        || nx
            .checked_mul(ny)
            .and_then(|n| n.checked_mul(levels.len()))
            .is_none_or(|n| n > limits.protection_cells)
    {
        return Err("Dominio o presupuesto de proteccion invalido".into());
    }
    let frame = PolygonFrame::new([bounds[0], bounds[1]])?;
    let limit = limits.integration.pocket.vertices.min(MAX_VERTICES);
    let mut retained = limits.integration.retained_vertices;
    let mut out = Vec::new();
    out.try_reserve_exact(levels.len())
        .map_err(|e| e.to_string())?;
    for z in levels.iter() {
        let mut rects = Vec::new();
        for y in 0..ny {
            check(cancelled)?;
            let mut first = None;
            for x in 0..=nx {
                check(cancelled)?;
                let blocked = x < nx
                    && !probe
                        .is_admissible(x, y, z)
                        .ok_or("Celda de proteccion invalida")?;
                if blocked {
                    if first.is_none() {
                        first = Some(x);
                    }
                } else if let Some(i) = first.take() {
                    if rects.len() >= limit / 4 {
                        return Err("Limite de proteccion excedido".into());
                    }
                    let a = probe.cell_bounds(i, y).ok_or("Celda invalida")?;
                    let b = probe.cell_bounds(x - 1, y).ok_or("Celda invalida")?;
                    rects.try_reserve(1).map_err(|e| e.to_string())?;
                    rects.push(outer_rect(frame, [a[0], a[1], b[2], b[3]])?);
                }
            }
        }
        let p = PolygonSet::from_integer_rectangles(frame, &rects, limit, cancelled)?;
        let layer = MaterialLayer::initial(z, bounds, &p, limit, cancelled)?;
        for set in [
            layer.stock(),
            layer.protected(),
            layer.removed(),
            layer.pending(),
        ] {
            for path in set.paths() {
                retained = retained
                    .checked_sub(path.len())
                    .ok_or("Limite de protecciones retenidas excedido")?;
            }
        }
        out.push(layer);
    }
    check(cancelled)?;
    Ok(out)
}

// Prueba SUFICIENTE de huella libre en una seccion: envolver todo el disco
// barrido por la caja XY del segmento ampliada por radio. Exigir inclusion
// en V interior ortogonal o fuera del bruto (bruto redondeado hacia fuera).
// Puede rechazar incluso un corte previo identico por el margen conservador.
fn clear_in_section(
    layer: &MaterialLayer,
    a: [f64; 3],
    b: [f64; 3],
    spec: OperationalSpec,
    limits: OperationalLimits,
    left: &Cell<usize>,
    cancelled: &AtomicBool,
) -> Result<bool, String> {
    check(cancelled)?;
    debit(left, "comprobaciones de acceso")?;
    let frame = layer.stock().frame();
    let r = spec.pocket.radius;
    let limit = limits.integration.pocket.vertices;
    let footprint = PolygonSet::from_integer_rectangles(
        frame,
        &[outer_rect(
            frame,
            [
                a[0].min(b[0]) - r,
                a[1].min(b[1]) - r,
                a[0].max(b[0]) + r,
                a[1].max(b[1]) + r,
            ],
        )?],
        limit,
        cancelled,
    )?;
    let stock = PolygonSet::from_integer_rectangles(
        frame,
        &[outer_rect(frame, stock_xy(spec))?],
        limit,
        cancelled,
    )?;
    let inside = footprint.boolean(&stock, BooleanOp::Intersection, limit, cancelled)?;
    if inside.paths().is_empty() {
        return Ok(true);
    }
    Ok(inside
        .boolean(layer.removed(), BooleanOp::Difference, limit, cancelled)?
        .paths()
        .is_empty())
}

// Testigo exacto del espacio barrido por la MISMA fresa plana en la
// misma operacion. No comparar el disco nominal con una rasterizacion
// interior de su propio barrido. Sin tolerancias que ensanchen el testigo.
fn contains_trace(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> bool {
    if !a
        .iter()
        .chain(&b)
        .chain(&c)
        .chain(&d)
        .all(|v| v.is_finite())
    {
        return false;
    }
    let contains = |p: [f64; 2]| {
        p == c
            || p == d
            || (c[0] == d[0] && p[0] == c[0] && c[1].min(d[1]) <= p[1] && p[1] <= c[1].max(d[1]))
            || (c[1] == d[1] && p[1] == c[1] && c[0].min(d[0]) <= p[0] && p[0] <= c[0].max(d[0]))
    };
    // La convexidad de un segmento garantiza tambien todos los puntos
    // intermedios. Para diagonales solo se admiten sus extremos exactos.
    contains(a) && contains(b)
}

fn clear_in_upper(
    upper: &super::level_integration::IntegratedLevel,
    a: [f64; 3],
    b: [f64; 3],
    spec: OperationalSpec,
    limits: OperationalLimits,
    left: &Cell<usize>,
    cancelled: &AtomicBool,
) -> Result<bool, String> {
    check(cancelled)?;
    let z = upper.material.z();
    let xy = |p: [f64; 3]| [p[0], p[1]];
    // Solo grupos realmente aceptados de la cota anterior, nunca propuestas
    // ni segmentos de entrada que aun no hayan llegado a dicha cota.
    for batch in &upper.batches {
        for m in &batch.moves {
            check(cancelled)?;
            debit(left, "comprobaciones de acceso")?;
            if m.from[2] == z && m.to[2] == z && contains_trace(xy(a), xy(b), xy(m.from), xy(m.to))
            {
                return Ok(true);
            }
        }
    }
    // Si no hay testigo exacto, conservar el criterio conservador anterior.
    // No deducir espacio libre de la mera ausencia de P.
    clear_in_section(&upper.material, a, b, spec, limits, left, cancelled)
}

// Invariante NOMINAL de esta planificacion: cada cota solo corta dentro de
// una columna que quedo libre hasta la cota superior anterior. Por induccion,
// V de la cota anterior proviene de cortes aceptados que respetaron el mismo
// criterio desde la cima. No usar secciones importadas ni estados sinteticos
// de otros trabajos como prueba de volumen. No modela longitud de filo,
// mango, portaherramientas, engagement, amarre ni restricciones de montaje.
#[cfg(test)]
fn review_batch(
    previous: &[super::level_integration::IntegratedLevel],
    current: &MaterialLayer,
    batch: &Batch,
    spec: OperationalSpec,
    limits: OperationalLimits,
    left: &Cell<usize>,
    cancelled: &AtomicBool,
) -> Result<bool, String> {
    review_batch_with_current(
        previous, current, None, batch, spec, limits, left, cancelled,
    )
}

fn review_batch_with_current(
    previous: &[super::level_integration::IntegratedLevel],
    current: &MaterialLayer,
    accepted: Option<&super::level_integration::IntegratedLevel>,
    batch: &Batch,
    spec: OperationalSpec,
    limits: OperationalLimits,
    left: &Cell<usize>,
    cancelled: &AtomicBool,
) -> Result<bool, String> {
    check(cancelled)?;
    let z = current.z();
    let start_z = previous
        .last()
        .map_or(spec.stock_max[2], |l| l.material.z());
    if batch.moves.is_empty() || (batch.start[2] != z && batch.start[2] != start_z) {
        return Ok(false);
    }
    // Entrada al inicio sin cortar de forma inadvertida. Exterior a z solo
    // si ya esta despejado, incluida la parte fuera del bruto. Las entradas
    // de corte interiores empiezan a la cota anterior (o cima del bruto).
    if batch.start[2] == z {
        // Primero la prueba conservadora original (tambien reconoce exterior
        // al bruto). Si falla, una traza ya aceptada en esta misma cota puede
        // acreditar el punto exacto; nunca una propuesta ni una cota ajena.
        let clear = clear_in_section(
            current,
            batch.start,
            batch.start,
            spec,
            limits,
            left,
            cancelled,
        )?;
        if !clear {
            if batch.kind != super::level_integration::BatchKind::ExteriorContour {
                return Ok(false);
            }
            let Some(history) = accepted else {
                return Ok(false);
            };
            if history.material.z() != z
                || !clear_in_upper(
                    history,
                    batch.start,
                    batch.start,
                    spec,
                    limits,
                    left,
                    cancelled,
                )?
            {
                return Ok(false);
            }
        }
    }
    if let Some(upper) = previous.last() {
        if !clear_in_upper(
            upper,
            batch.start,
            batch.start,
            spec,
            limits,
            left,
            cancelled,
        )? {
            return Ok(false);
        }
    }
    let mut p = batch.start;
    for m in &batch.moves {
        check(cancelled)?;
        if m.from != p || m.to[2] < z || m.to[2] > start_z || m.to[2] > m.from[2] {
            return Err("Grupo operativo discontinuo o fuera de su capa".into());
        }
        if let Some(upper) = previous.last() {
            if !clear_in_upper(upper, m.from, m.to, spec, limits, left, cancelled)? {
                return Ok(false);
            }
        }
        p = m.to;
    }
    Ok(p[2] == z)
}

fn append(
    path: &mut PlannedToolpath,
    kind: K,
    from: [f64; 3],
    to: [f64; 3],
    pass: usize,
    feed: Option<f64>,
    limit: usize,
    cancelled: &AtomicBool,
) -> Result<(), String> {
    check(cancelled)?;
    if from == to {
        return Ok(());
    }
    if path.moves.last().is_some_and(|m| m.to != from) {
        return Err("Discontinuidad operativa".into());
    }
    if path.moves.len() >= limit {
        return Err("Limite de movimientos neutrales excedido".into());
    }
    path.moves.try_reserve(1).map_err(|e| e.to_string())?;
    path.moves.push(PlannedMove {
        kind,
        from,
        to,
        pass_index: pass,
        feed_mm_min: feed,
    });
    Ok(())
}

fn at(p: [f64; 3], z: f64) -> [f64; 3] {
    [p[0], p[1], z]
}

fn neutral(
    integrated: IntegratedLevels,
    spec: OperationalSpec,
    levels: LevelPlan,
    limits: OperationalLimits,
    cancelled: &AtomicBool,
) -> Result<OperationalPreview, String> {
    let (reference_z, approach_z, clearance_z) = heights(spec, levels)?;
    let mut path = PlannedToolpath {
        moves: Vec::new(),
        reference_z,
        approach_z,
        clearance_z,
    };
    let mut pass = 0usize;
    let f = Some(spec.pocket.direct.cutting_feed_mm_min);
    let mut last = None;
    let limit = limits.neutral_moves.min(MAX_VERTICES);
    for level in &integrated.levels {
        for batch in &level.batches {
            check(cancelled)?;
            let p = batch.start;
            let approach = at(p, approach_z);
            match last {
                None => append(
                    &mut path,
                    K::Approach,
                    at(p, clearance_z),
                    approach,
                    pass,
                    f,
                    limit,
                    cancelled,
                )?,
                Some(q) => append(
                    &mut path,
                    K::RapidTraverse,
                    q,
                    approach,
                    pass,
                    None,
                    limit,
                    cancelled,
                )?,
            }
            append(
                &mut path,
                K::Approach,
                approach,
                p,
                pass,
                f,
                limit,
                cancelled,
            )?;
            let mut end = p;
            for m in &batch.moves {
                append(
                    &mut path,
                    K::Cutting,
                    m.from,
                    m.to,
                    pass,
                    Some(m.feed_mm_min),
                    limit,
                    cancelled,
                )?;
                end = m.to;
            }
            let up = at(end, approach_z);
            append(&mut path, K::Retract, end, up, pass, f, limit, cancelled)?;
            last = Some(up);
            pass = pass
                .checked_add(1)
                .ok_or("Recuento de pasadas fuera de rango")?;
        }
    }
    if let Some(q) = last {
        append(
            &mut path,
            K::Retract,
            q,
            at(q, clearance_z),
            pass - 1,
            f,
            limit,
            cancelled,
        )?;
    }
    let validation = validate_planned_toolpath_cancelable(&path, || check(cancelled))?;
    if !validation.is_structurally_valid() {
        return Err(format!(
            "Trayectoria neutral invalida: {:?}",
            validation.issues
        ));
    }
    check(cancelled)?;
    Ok(OperationalPreview {
        integrated,
        path,
        validation,
    })
}

// El campo de centros conserva la consulta original y se restringe con P.
// Reservar espacio de ejes aparte dentro del presupuesto de ambos campos.
fn cohere(
    field: &mut ContactField,
    probe: &ContactField,
    spec: OperationalSpec,
    limits: OperationalLimits,
    cancelled: &AtomicBool,
) -> Result<(), String> {
    let frame = PolygonFrame::new([spec.stock_min[0], spec.stock_min[1]])?;
    let (raised, checks) = field.enforce_probe_coherence(
        probe,
        frame,
        spec.pocket.radius,
        limits.integration.pocket.row_checks,
        limits.field_bytes / 8,
        cancelled,
    )?;
    crate::diagnostics::record(format!(
        "[D6 COHERENCE] raised_cells={raised} checks={checks} nominal_radius_mm={}",
        spec.pocket.radius
    ));
    Ok(())
}

impl OperationalPreview {
    // Las dos consultas se construyen del mismo solver/geometria, allowance y
    // resolucion, con radios distintos. No son un presupuesto total de RSS.
    pub(super) fn compute_bvh(
        solver: &mut ContactSolver,
        levels: LevelPlan,
        spec: OperationalSpec,
        limits: OperationalLimits,
        cancelled: &AtomicBool,
    ) -> Result<Self, String> {
        heights(spec, levels)?;
        let (tool, probe) = field_specs(spec);
        let field_bytes = limits.field_bytes - limits.field_bytes / 8;
        let mut first =
            FieldPlan::new(tool, field_bytes / 2, cancelled)?.compute_bvh(solver, cancelled)?;
        let second = FieldPlan::new(probe, field_bytes - field_bytes / 2, cancelled)?
            .compute_bvh(solver, cancelled)?;
        cohere(&mut first, &second, spec, limits, cancelled)?;
        Self::plan(&first, &second, levels, spec, limits, cancelled)
    }
    pub(super) fn compute_zgrid(
        grid: &Grid,
        kernel_budget: usize,
        levels: LevelPlan,
        spec: OperationalSpec,
        limits: OperationalLimits,
        cancelled: &AtomicBool,
    ) -> Result<Self, String> {
        heights(spec, levels)?;
        let (tool, probe) = field_specs(spec);
        let field_bytes = limits.field_bytes - limits.field_bytes / 8;
        let mut first = FieldPlan::new(tool, field_bytes / 2, cancelled)?.compute_zgrid(
            grid,
            kernel_budget,
            cancelled,
        )?;
        let second = FieldPlan::new(probe, field_bytes - field_bytes / 2, cancelled)?
            .compute_zgrid(grid, kernel_budget, cancelled)?;
        cohere(&mut first, &second, spec, limits, cancelled)?;
        Self::plan(&first, &second, levels, spec, limits, cancelled)
    }
    /// Para pruebas de campos sinteticos, el llamante garantiza identidad
    /// de geometria, radio nominal, coordenadas y sobreespesor. No usar
    /// campos de otros proyectos ni secciones de material suministradas.
    pub(super) fn plan(
        field: &ContactField,
        probe: &ContactField,
        levels: LevelPlan,
        spec: OperationalSpec,
        limits: OperationalLimits,
        cancelled: &AtomicBool,
    ) -> Result<Self, String> {
        check(cancelled)?;
        heights(spec, levels)?;
        let initial = protection_layers(probe, levels, stock_xy(spec), limits, cancelled)?;
        let left = Cell::new(limits.clearance_checks);
        let exterior = ExteriorSpec {
            min: [spec.stock_min[0], spec.stock_min[1]],
            max: [spec.stock_max[0], spec.stock_max[1]],
            clearance: spec.pocket.radius + spec.exterior_gap_mm,
        };
        let integrated = IntegratedLevels::plan_with_current(
            field,
            levels,
            &initial,
            exterior,
            spec.pocket,
            limits.integration,
            |previous, current, region| {
                for c in &region.candidates {
                    let p = [c.xy[0], c.xy[1], current.z()];
                    if clear_in_section(current, p, p, spec, limits, &left, cancelled)? {
                        if let Some(upper) = previous.last() {
                            if !clear_in_upper(upper, p, p, spec, limits, &left, cancelled)? {
                                continue;
                            }
                        }
                        return Ok(Some(c.xy));
                    }
                }
                Ok(None)
            },
            |previous, current, batch| {
                review_batch_with_current(
                    previous,
                    &current.material,
                    Some(current),
                    batch,
                    spec,
                    limits,
                    &left,
                    cancelled,
                )
            },
            cancelled,
        )?;
        // Diagnostico por cota: completitud de calculo != completitud de corte.
        for layer in &integrated.levels {
            check(cancelled)?;
            use super::level_integration::{BatchKind, Issue};
            let contours = layer
                .batches
                .iter()
                .filter(|b| b.kind == BatchKind::ExteriorContour)
                .count();
            let residuals = layer
                .batches
                .iter()
                .filter(|b| b.kind == BatchKind::ExteriorResidual)
                .count();
            let interiors = layer
                .batches
                .iter()
                .filter(|b| matches!(b.kind, BatchKind::Interior(_)))
                .count();
            let rejected = layer
                .issues
                .iter()
                .filter(|i| matches!(i, Issue::RejectedBatch { .. }))
                .count();
            let skipped = layer
                .issues
                .iter()
                .filter(|i| matches!(i, Issue::SkippedInterior { .. }))
                .count();
            let unresolved: usize = layer
                .issues
                .iter()
                .map(|i| match i {
                    Issue::UnresolvedExterior { nodes, .. }
                    | Issue::UnresolvedInterior { nodes, .. } => *nodes,
                    _ => 0,
                })
                .sum();
            crate::diagnostics::record(format!(
                "[D6 LAYER] z={:.6} contours={contours} residuals={residuals} interiors={interiors} rejected={rejected} skipped={skipped} unresolved={unresolved} removed_mm2={:.3} pending_mm2={:.3}",
                layer.material.z(),
                layer.material.removed().area_mm2(),
                layer.material.pending().area_mm2()
            ));
        }
        neutral(integrated, spec, levels, limits, cancelled)
    }
}

#[cfg(test)]
pub(super) fn test_spec() -> OperationalSpec {
    use super::{
        contour_links::Direction,
        entry::{DirectPolicy, DirectSpec},
        interior_pocket::ProgressiveSpec,
    };
    OperationalSpec {
        stock_min: [3.0, 3.0, 0.0],
        stock_max: [13.0, 13.0, 5.0],
        model_top: 6.0,
        approach_mm: 2.0,
        clearance_mm: 5.0,
        exterior_gap_mm: 0.25,
        field_step_mm: 1.0,
        probe_diameter_mm: 0.1,
        allowance_mm: 0.0,
        pocket: PocketSpec {
            policy: DirectPolicy::Yes,
            progressive: ProgressiveSpec::Ramp {
                travel_mm: 2.0,
                pitch_mm: 1.0,
            },
            direct: DirectSpec {
                start_z: 5.0,
                max_stepdown_mm: 2.0,
                cutting_feed_mm_min: 1000.0,
                feed_percent: 25.0,
            },
            radius: 0.5,
            stepover: 1.0,
            max_strip: 0.25,
            max_link_mm: 10.0,
            direction: Direction::AsGenerated,
        },
    }
}

#[cfg(test)]
pub(super) fn test_limits() -> OperationalLimits {
    use super::{
        contour_graph::GraphLimits, contour_links::LinkLimits, contours::ContourLimits,
        interior_access::AccessLimits, interior_pocket::PocketLimits, residuals::ResidualLimits,
    };
    OperationalLimits {
        field_bytes: 1024 * 1024,
        protection_cells: 100_000,
        clearance_checks: 100_000,
        neutral_moves: 100_000,
        integration: IntegrationLimits {
            rows_bytes: 16384,
            topology_bytes: 16384,
            access: AccessLimits {
                candidates: 1000,
                row_checks: 100_000,
                vertices: 100_000,
            },
            pocket: PocketLimits {
                contours: ContourLimits {
                    levels: 100,
                    vertices: 100_000,
                    row_checks: 100_000,
                },
                graph: GraphLimits {
                    nodes: 1000,
                    edges: 1000,
                    vertices: 100_000,
                    pair_checks: 10000,
                },
                links: LinkLimits {
                    segments: 10000,
                    candidates: 10000,
                    row_checks: 100_000,
                },
                segments: 10000,
                candidates: 10000,
                row_checks: 100_000,
                vertices: 100_000,
            },
            residual: ResidualLimits {
                vertices: 100_000,
                candidates: 10000,
                strokes: 10000,
                row_checks: 100_000,
            },
            levels: 2,
            batches: 10000,
            moves: 10000,
            issues: 10000,
            replay: 100_000,
            retained_vertices: 200_000,
        },
    }
}

#[cfg(test)]
mod tests {
    use super::super::{
        interior_pocket::{EntryKind, MoveKind, PocketMove},
        level_integration::{BatchKind, IntegratedLevel},
    };
    use super::*;

    #[test]
    fn d6_same_layer_accepted_trace_allows_contour_start() {
        let cancel = AtomicBool::new(false);
        let spec = test_spec();
        let limits = test_limits();
        let frame = PolygonFrame::new([3.0; 2]).unwrap();
        let mut current = IntegratedLevel {
            material: MaterialLayer::initial(
                3.0,
                stock_xy(spec),
                &PolygonSet::empty(frame),
                100_000,
                &cancel,
            )
            .unwrap(),
            batches: Vec::new(),
            issues: Vec::new(),
        };
        let m = PocketMove {
            from: [2.0, 7.0, 3.0],
            to: [12.0, 7.0, 3.0],
            feed_mm_min: 1000.0,
            kind: MoveKind::Contour,
        };
        current
            .material
            .apply_verified_segment(
                m.from,
                m.to,
                spec.pocket.radius,
                spec.pocket.max_strip,
                100_000,
                &cancel,
            )
            .unwrap();
        let make = |y| Batch {
            component: 0,
            kind: BatchKind::ExteriorContour,
            start: [7.0, y, 3.0],
            moves: vec![PocketMove {
                from: [7.0, y, 3.0],
                to: [7.0, 8.0, 3.0],
                feed_mm_min: 1000.0,
                kind: MoveKind::Contour,
            }],
        };
        assert!(
            !review_batch_with_current(
                &[],
                &current.material,
                Some(&current),
                &make(7.0),
                spec,
                limits,
                &Cell::new(1000),
                &cancel
            )
            .unwrap()
        );
        current.batches.push(Batch {
            component: 0,
            kind: BatchKind::ExteriorContour,
            start: m.from,
            moves: vec![m],
        });
        assert!(
            review_batch_with_current(
                &[],
                &current.material,
                Some(&current),
                &make(7.0),
                spec,
                limits,
                &Cell::new(1000),
                &cancel
            )
            .unwrap()
        );
        assert!(
            !review_batch_with_current(
                &[],
                &current.material,
                Some(&current),
                &make(7.1),
                spec,
                limits,
                &Cell::new(1000),
                &cancel
            )
            .unwrap()
        );
    }

    #[test]
    fn d6_upper_exact_trace_allows_repeated_cut_not_shifted_cut() {
        let cancel = AtomicBool::new(false);
        let spec = test_spec();
        let limits = test_limits();
        let frame = PolygonFrame::new([3.0; 2]).unwrap();
        let layer = |z| {
            MaterialLayer::initial(
                z,
                stock_xy(spec),
                &PolygonSet::empty(frame),
                100_000,
                &cancel,
            )
            .unwrap()
        };
        let make = |z, y, x1| Batch {
            component: 0,
            kind: BatchKind::ExteriorResidual,
            start: [2.0, y, z],
            moves: vec![PocketMove {
                from: [2.0, y, z],
                to: [x1, y, z],
                feed_mm_min: 1000.0,
                kind: MoveKind::Residual,
            }],
        };
        let upper_batch = make(3.0, 7.0, 14.0);
        let mut upper = IntegratedLevel {
            material: layer(3.0),
            batches: Vec::new(),
            issues: Vec::new(),
        };
        let m = &upper_batch.moves[0];
        upper
            .material
            .apply_verified_segment(
                m.from,
                m.to,
                spec.pocket.radius,
                spec.pocket.max_strip,
                100_000,
                &cancel,
            )
            .unwrap();
        let lower = layer(1.0);
        let repeated = make(1.0, 7.0, 12.0);
        // El raster interior no contiene la caja del propio barrido.
        assert!(
            !clear_in_section(
                &upper.material,
                repeated.moves[0].from,
                repeated.moves[0].to,
                spec,
                limits,
                &Cell::new(1000),
                &cancel
            )
            .unwrap()
        );
        // Sin historial de un grupo aceptado no se puede usar el testigo.
        assert!(
            !review_batch(
                std::slice::from_ref(&upper),
                &lower,
                &repeated,
                spec,
                limits,
                &Cell::new(1000),
                &cancel
            )
            .unwrap()
        );
        upper.batches.push(upper_batch);
        assert!(
            review_batch(
                std::slice::from_ref(&upper),
                &lower,
                &repeated,
                spec,
                limits,
                &Cell::new(1000),
                &cancel
            )
            .unwrap()
        );
        assert!(
            !review_batch(
                std::slice::from_ref(&upper),
                &lower,
                &make(1.0, 7.1, 12.0),
                spec,
                limits,
                &Cell::new(1000),
                &cancel
            )
            .unwrap()
        );
        assert!(contains_trace(
            [4.0, 7.0],
            [3.0, 7.0],
            [2.0, 7.0],
            [14.0, 7.0]
        ));
        assert!(contains_trace(
            [3.0, 4.0],
            [2.0, 3.0],
            [2.0, 3.0],
            [3.0, 4.0]
        ));
        assert!(!contains_trace(
            [3.0, 7.000001],
            [4.0, 7.0],
            [2.0, 7.0],
            [14.0, 7.0]
        ));
        assert!(
            clear_in_upper(
                &upper,
                [2.0, 7.0, 1.0],
                [12.0, 7.0, 1.0],
                spec,
                limits,
                &Cell::new(0),
                &cancel
            )
            .is_err()
        );
        cancel.store(true, Ordering::Relaxed);
        assert!(
            clear_in_upper(
                &upper,
                [2.0, 7.0, 1.0],
                [12.0, 7.0, 1.0],
                spec,
                limits,
                &Cell::new(1000),
                &cancel
            )
            .is_err()
        );
    }

    #[test]
    fn d6_flat_two_levels_bvh_must_both_remove_material() {
        use super::super::fixtures::{Fixture, STOCK_MAX, STOCK_MIN};
        use cam_libre_visor::cam_geometry::service::ContactEngineLimits;
        let cancel = AtomicBool::new(false);
        let file = Fixture::Flat.write_stl().unwrap();
        let mut spec = test_spec();
        spec.stock_min = STOCK_MIN;
        spec.stock_max = STOCK_MAX;
        spec.model_top = 8.0;
        let levels = LevelPlan::new(12.0, 9.0, 1.5, 2, &cancel).unwrap();
        let limits = test_limits();
        let (mut solver, _) = ContactSolver::open_stl(
            file.path(),
            ContactEngineLimits {
                max_triangles: 10_000,
                max_accounted_bytes: 64 * 1024 * 1024,
                cache_bytes: 8 * 1024 * 1024,
            },
            &cancel,
        )
        .unwrap();
        let preview =
            OperationalPreview::compute_bvh(&mut solver, levels, spec, limits, &cancel).unwrap();
        assert!(preview.validation.is_structurally_valid());
        assert_eq!(preview.integrated.levels.len(), 2);
        for layer in &preview.integrated.levels {
            assert!(
                !layer.batches.is_empty(),
                "Sin grupos en Z {}",
                layer.material.z()
            );
            assert!(
                layer.material.removed().area_mm2() > 0.0,
                "Sin retirada en Z {}",
                layer.material.z()
            );
        }
    }

    #[test]
    fn d6_operational_requires_clear_upper_layer_and_preserves_feed() {
        let cancel = AtomicBool::new(false);
        let spec = test_spec();
        let limits = test_limits();
        let frame = PolygonFrame::new([3.0; 2]).unwrap();
        let layer = |z| {
            MaterialLayer::initial(
                z,
                stock_xy(spec),
                &PolygonSet::empty(frame),
                100_000,
                &cancel,
            )
            .unwrap()
        };
        let mut upper = IntegratedLevel {
            material: layer(3.0),
            batches: Vec::new(),
            issues: Vec::new(),
        };
        let lower = layer(1.0);
        let batch = Batch {
            component: 1,
            kind: BatchKind::Interior(EntryKind::Direct),
            start: [7.0, 7.0, 3.0],
            moves: vec![
                PocketMove {
                    from: [7.0, 7.0, 3.0],
                    to: [7.0, 7.0, 1.0],
                    feed_mm_min: 250.0,
                    kind: MoveKind::Entry,
                },
                PocketMove {
                    from: [7.0, 7.0, 1.0],
                    to: [8.0, 7.0, 1.0],
                    feed_mm_min: 1000.0,
                    kind: MoveKind::Contour,
                },
            ],
        };
        let left = Cell::new(1000);
        assert!(
            !review_batch(
                std::slice::from_ref(&upper),
                &lower,
                &batch,
                spec,
                limits,
                &left,
                &cancel
            )
            .unwrap()
        );
        // Estado sintetico: despejar una banda amplia a la cota anterior.
        for y in [6.0, 6.25, 6.5, 6.75, 7.0, 7.25, 7.5, 7.75, 8.0] {
            upper
                .material
                .apply_verified_segment([5.0, y, 3.0], [10.0, y, 3.0], 0.5, 0.1, 100_000, &cancel)
                .unwrap();
        }
        assert!(
            review_batch(
                std::slice::from_ref(&upper),
                &lower,
                &batch,
                spec,
                limits,
                &left,
                &cancel
            )
            .unwrap()
        );
        assert!(
            review_batch(
                std::slice::from_ref(&upper),
                &lower,
                &batch,
                spec,
                limits,
                &Cell::new(0),
                &cancel
            )
            .is_err()
        );
        let mut invalid = Batch {
            component: 1,
            kind: BatchKind::ExteriorResidual,
            start: [7.0, 7.0, 1.0],
            moves: vec![PocketMove {
                from: [7.0, 7.0, 1.0],
                to: [8.0, 7.0, 1.0],
                feed_mm_min: 1000.0,
                kind: MoveKind::Residual,
            }],
        };
        assert!(
            !review_batch(
                std::slice::from_ref(&upper),
                &lower,
                &invalid,
                spec,
                limits,
                &left,
                &cancel
            )
            .unwrap()
        );
        // No asumir entrada a una pasada interior horizontal por conocer solo la capa superior.
        invalid.start = [0.0, 0.0, 1.0];
        invalid.moves[0].from = invalid.start;
        invalid.moves[0].to = [1.0, 0.0, 1.0];
        assert!(
            review_batch(
                std::slice::from_ref(&upper),
                &lower,
                &invalid,
                spec,
                limits,
                &left,
                &cancel
            )
            .unwrap()
        );
        let levels = LevelPlan::new(5.0, 1.0, 2.0, 2, &cancel).unwrap();
        let preview = neutral(
            IntegratedLevels {
                levels: vec![
                    upper,
                    IntegratedLevel {
                        material: lower,
                        batches: vec![batch],
                        issues: Vec::new(),
                    },
                ],
            },
            spec,
            levels,
            limits,
            &cancel,
        )
        .unwrap();
        assert!(preview.validation.is_structurally_valid());
        assert_eq!(preview.path.moves.first().unwrap().from[2], 11.0);
        assert_eq!(preview.path.moves.last().unwrap().to[2], 11.0);
        let cutting: Vec<_> = preview
            .path
            .moves
            .iter()
            .filter(|m| m.kind == K::Cutting)
            .map(|m| m.feed_mm_min)
            .collect();
        assert_eq!(cutting, vec![Some(250.0), Some(1000.0)]);
    }
}
