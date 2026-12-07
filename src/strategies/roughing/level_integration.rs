//! D6.16a: coordinacion experimental de niveles; no es PlannedToolpath.
//! El revisor externo debe resolver acceso, retirada y condiciones de corte.
//! Una aprobacion sintetica solo permite comprobar el flujo de material.
use super::{
    contact_field::ContactField,
    contour_graph::ContourGraph,
    contour_links::{LinkedContours, Segment, SegmentKind},
    contours::{ContourFamily, ContourKind, segment_admissible},
    entry::{DirectPolicy, SkipReason},
    exterior_access::choose_lead,
    interior_access::{AccessLimits, AccessSpec, InteriorAccess, InteriorRegion},
    interior_pocket::{
        EntryKind, MoveKind, PocketLimits, PocketMove, PocketOutcome, PocketPlan, PocketSpec,
        ProgressiveSpec,
    },
    layers::LevelPlan,
    material::{MaterialLayer, area2},
    polygons::{MAX_COORD, MAX_VERTICES, PolygonSet, SCALE},
    regions::AdmissibleRows,
    residuals::{ExteriorResidualPlan, ResidualLimits},
    topology::{ExteriorSpec, RegionKind, Topology},
};
use std::sync::atomic::{AtomicBool, Ordering};

#[derive(Clone, Copy, Debug)]
pub(super) struct IntegrationLimits {
    pub(super) rows_bytes: usize,
    pub(super) topology_bytes: usize,
    pub(super) access: AccessLimits,
    pub(super) pocket: PocketLimits,
    pub(super) residual: ResidualLimits,
    pub(super) levels: usize,
    pub(super) batches: usize, // propuestas, incluso las rechazadas
    pub(super) moves: usize,   // movimientos de grupos aceptados, en toda la operacion
    pub(super) issues: usize,
    pub(super) replay: usize, // actualizaciones de secciones por movimientos aceptados
    pub(super) retained_vertices: usize,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum BatchKind {
    ExteriorContour,
    ExteriorResidual,
    Interior(EntryKind),
}

#[derive(Debug, PartialEq)]
pub(super) struct Batch {
    pub(super) component: usize,
    pub(super) kind: BatchKind,
    pub(super) start: [f64; 3],
    pub(super) moves: Vec<PocketMove>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Issue {
    RejectedBatch {
        component: usize,
        kind: BatchKind,
    },
    UnresolvedExterior {
        component: usize,
        nodes: usize,
    },
    UnresolvedInterior {
        component: usize,
        nodes: usize,
    },
    SkippedInterior {
        component: usize,
        reason: SkipReason,
    },
}

#[derive(Debug, PartialEq)]
pub(super) struct IntegratedLevel {
    pub(super) material: MaterialLayer,
    pub(super) batches: Vec<Batch>,
    pub(super) issues: Vec<Issue>,
}

#[derive(Debug, PartialEq)]
pub(super) struct IntegratedLevels {
    pub(super) levels: Vec<IntegratedLevel>,
}

fn check(cancelled: &AtomicBool) -> Result<(), String> {
    if cancelled.load(Ordering::Relaxed) {
        Err("Calculo cancelado".into())
    } else {
        Ok(())
    }
}

fn debit(left: &mut usize, count: usize, label: &str) -> Result<(), String> {
    *left = left
        .checked_sub(count)
        .ok_or_else(|| format!("Limite de {label} excedido"))?;
    Ok(())
}

fn at(p: [f64; 2], z: f64) -> [f64; 3] {
    [p[0], p[1], z]
}

// El bruto dirige la primera pasada, no el margen del campo de contacto.
// La media pasada es un criterio provisional de penetracion radial en el
// borde recto, no una garantia de engagement (esquinas/islas/enlaces).
fn exterior_contour_domain(
    exterior: ExteriorSpec,
    radius: f64,
    stepover: f64,
) -> Result<[f64; 4], String> {
    if !radius.is_finite() || radius <= 0.0 || !stepover.is_finite() || stepover <= 0.0 {
        return Err("Parametros del dominio de contornos invalidos".into());
    }
    let pad = (radius - stepover * 0.5).max(0.0);
    let bounds = [
        exterior.min[0] - pad,
        exterior.min[1] - pad,
        exterior.max[0] + pad,
        exterior.max[1] + pad,
    ];
    if !bounds.iter().all(|v| v.is_finite()) || bounds[0] >= bounds[2] || bounds[1] >= bounds[3] {
        return Err("Dominio de contornos invalido".into());
    }
    Ok(bounds)
}

// El coordinador aporta el historial aceptado, el modulo de acceso propone
// la entrada y el revisor externo tiene la ultima palabra. Los contornos
// permanecen independientes del bruto y del historial de material.
fn exterior_batch(
    component: usize,
    z: f64,
    segments: &[Segment],
    seam: usize,
    lead: Option<[f64; 2]>,
    spec: PocketSpec,
    limits: IntegrationLimits,
    cancelled: &AtomicBool,
) -> Result<Batch, String> {
    check(cancelled)?;
    let first = segments.get(seam).ok_or("Cadena exterior vacia")?.from;
    if seam != 0 && segments.first().unwrap().from != segments.last().unwrap().to {
        return Err("No se puede rotar una cadena abierta".into());
    }
    let start = lead.unwrap_or(first);
    let count = segments
        .len()
        .checked_add(usize::from(start != first))
        .ok_or("Cadena exterior fuera de rango")?;
    if count > limits.pocket.segments.min(MAX_VERTICES) {
        return Err("Limite de cadena exterior excedido".into());
    }
    let mut moves = Vec::new();
    moves.try_reserve_exact(count).map_err(|e| e.to_string())?;
    if start != first {
        moves.push(PocketMove {
            from: at(start, z),
            to: at(first, z),
            feed_mm_min: spec.direct.cutting_feed_mm_min,
            kind: MoveKind::Entry,
        });
    }
    for s in segments.iter().cycle().skip(seam).take(segments.len()) {
        check(cancelled)?;
        let kind = match s.kind {
            SegmentKind::Contour(_) => MoveKind::Contour,
            SegmentKind::Link { .. } => MoveKind::Link,
        };
        moves.push(PocketMove {
            from: at(s.from, z),
            to: at(s.to, z),
            feed_mm_min: spec.direct.cutting_feed_mm_min,
            kind,
        });
    }
    Ok(Batch {
        component,
        kind: BatchKind::ExteriorContour,
        start: at(start, z),
        moves,
    })
}

// true significa aceptado O sin incremento de V. false indica rechazo por
// el revisor. Solo en este ultimo caso interesa probar otra entrada.
fn attempt_exterior(
    topology: &Topology<'_, '_>,
    component: usize,
    segments: &[Segment],
    seam: usize,
    level: &mut IntegratedLevel,
    previous: &[IntegratedLevel],
    exterior: ExteriorSpec,
    spec: PocketSpec,
    limits: IntegrationLimits,
    budget: &mut Budget,
    candidates: &mut usize,
    checks: &mut usize,
    review: &mut impl FnMut(&[IntegratedLevel], &IntegratedLevel, &Batch) -> Result<bool, String>,
    cancelled: &AtomicBool,
) -> Result<bool, String> {
    let first = segments.get(seam).ok_or("Cadena exterior vacia")?.from;
    let z = level.material.z();
    let lead = choose_lead(
        topology,
        component,
        first,
        exterior,
        spec.stepover,
        spec.max_link_mm,
        level
            .batches
            .iter()
            .flat_map(|b| &b.moves)
            .filter(|m| m.from[2] == z && m.to[2] == z)
            .map(|m| ([m.from[0], m.from[1]], [m.to[0], m.to[1]])),
        candidates,
        checks,
        cancelled,
    )?;
    let batch = exterior_batch(component, z, segments, seam, lead, spec, limits, cancelled)?;
    let before = level.issues.len();
    let accepted = accept_batch(
        batch, level, previous, spec, limits, budget, review, cancelled,
    )?;
    Ok(accepted || level.issues.len() == before)
}

// Mantener la cadena enlazada cuando sea posible. Si el acceso falla,
// conservar sus lazos cerrados, sin invertir el sentido ni usar enlaces
// rechazados. El material solo se cambia en accept_batch.
fn plan_exterior_chain(
    topology: &Topology<'_, '_>,
    component: usize,
    segments: &[Segment],
    level: &mut IntegratedLevel,
    previous: &[IntegratedLevel],
    exterior: ExteriorSpec,
    spec: PocketSpec,
    limits: IntegrationLimits,
    budget: &mut Budget,
    candidates: &mut usize,
    checks: &mut usize,
    review: &mut impl FnMut(&[IntegratedLevel], &IntegratedLevel, &Batch) -> Result<bool, String>,
    cancelled: &AtomicBool,
) -> Result<(), String> {
    if attempt_exterior(
        topology, component, segments, 0, level, previous, exterior, spec, limits, budget,
        candidates, checks, review, cancelled,
    )? {
        return Ok(());
    }
    let mut unresolved = 0usize;
    // Cada nodo de una cadena ocupa un bloque contiguo de segmentos de
    // contorno, separado de los demas por un enlace. No construir lazos nuevos.
    for loop_segments in segments.chunk_by(|a, b| a.kind == b.kind) {
        check(cancelled)?;
        if !matches!(loop_segments[0].kind, SegmentKind::Contour(_)) {
            continue;
        }
        if loop_segments.first().unwrap().from != loop_segments.last().unwrap().to {
            return Err("Contorno exterior no cerrado".into());
        }
        if level.material.pending().paths().is_empty() {
            break;
        }
        let mut done = false;
        // Si la cadena ya era un unico lazo, el primer intento fue identico.
        let first_seam = usize::from(loop_segments.len() == segments.len());
        for seam in first_seam..loop_segments.len() {
            check(cancelled)?;
            // Una sola cuota compartida de alternativas por capa. No se
            // trunca un contorno aceptado; si se agota, se informa pendiente.
            let Some(left) = candidates.checked_sub(1) else {
                break;
            };
            *candidates = left;
            if attempt_exterior(
                topology,
                component,
                loop_segments,
                seam,
                level,
                previous,
                exterior,
                spec,
                limits,
                budget,
                candidates,
                checks,
                review,
                cancelled,
            )? {
                done = true;
                break;
            }
        }
        if !done {
            unresolved += 1;
        }
    }
    if unresolved != 0 {
        issue(
            level,
            Issue::UnresolvedExterior {
                component,
                nodes: unresolved,
            },
            budget,
        )?;
    }
    Ok(())
}

struct Budget {
    batches: usize,
    moves: usize,
    issues: usize,
    replay: usize,
}

// El revisor recibe estados de niveles superiores tras grupos anteriores
// aceptados y el estado actual. No puede modificar ninguno. No se interpreta
// un booleano de despeje de seccion como acceso libre completo.
// Esta interfaz es de ensayo: los accesos/retiradas no se guardan en Batch.
fn accept_batch(
    batch: Batch,
    level: &mut IntegratedLevel,
    previous: &[IntegratedLevel],
    spec: PocketSpec,
    limits: IntegrationLimits,
    budget: &mut Budget,
    review: &mut impl FnMut(&[IntegratedLevel], &IntegratedLevel, &Batch) -> Result<bool, String>,
    cancelled: &AtomicBool,
) -> Result<bool, String> {
    check(cancelled)?;
    debit(&mut budget.batches, 1, "grupos de integracion")?;
    let mut point = batch.start;
    if !point.iter().all(|v| v.is_finite()) {
        return Err("Inicio de grupo invalido".into());
    }
    for m in &batch.moves {
        check(cancelled)?;
        if m.from != point
            || !m.to.iter().all(|v| v.is_finite())
            || !m.feed_mm_min.is_finite()
            || m.feed_mm_min <= 0.0
        {
            return Err("Movimiento de integracion invalido o discontinuo".into());
        }
        point = m.to;
    }
    if !review(previous, level, &batch)? {
        issue(
            level,
            Issue::RejectedBatch {
                component: batch.component,
                kind: batch.kind,
            },
            budget,
        )?;
        return Ok(false);
    }
    check(cancelled)?;
    debit(
        &mut budget.replay,
        batch.moves.len(),
        "actualizaciones de material",
    )?;
    // Solo contabilizar movimientos del grupo aceptado, no copiar una
    // proyeccion condicional que pueda contener cortes no aceptados.
    // Para los contornos exteriores, no publicar una cadena que no aporta
    // material. Usar una copia local: omitirla no modifica V ni M.
    let mut trial = (batch.kind == BatchKind::ExteriorContour).then(|| level.material.clone());
    let material = trial.as_mut().unwrap_or(&mut level.material);
    for m in &batch.moves {
        material
            .apply_verified_segment(
                m.from,
                m.to,
                spec.radius,
                spec.max_strip,
                limits.pocket.vertices,
                cancelled,
            )
            .map_err(|error| {
                format!(
                    "phase=accepted_batch component={} batch={:?} move={:?}: {error}",
                    batch.component, batch.kind, m.kind
                )
            })?;
    }
    if let Some(trial) = trial {
        let before = area2(level.material.removed());
        let after = area2(trial.removed());
        if after < before {
            return Err("Area eliminada decreciente".into());
        }
        if after == before {
            return Ok(false);
        }
        level.material = trial;
    }
    debit(
        &mut budget.moves,
        batch.moves.len(),
        "movimientos de integracion",
    )?;
    level.batches.try_reserve(1).map_err(|e| e.to_string())?;
    level.batches.push(batch);
    Ok(true)
}

fn issue(level: &mut IntegratedLevel, value: Issue, budget: &mut Budget) -> Result<(), String> {
    debit(&mut budget.issues, 1, "diagnosticos de integracion")?;
    level.issues.try_reserve(1).map_err(|e| e.to_string())?;
    level.issues.push(value);
    Ok(())
}

fn count_vertices(
    levels: &[IntegratedLevel],
    limit: usize,
    cancelled: &AtomicBool,
) -> Result<(), String> {
    let mut left = limit;
    for level in levels {
        count_material(&level.material, &mut left, cancelled)?;
    }
    Ok(())
}

fn count_material(
    material: &MaterialLayer,
    left: &mut usize,
    cancelled: &AtomicBool,
) -> Result<(), String> {
    for set in [
        material.stock(),
        material.protected(),
        material.removed(),
        material.pending(),
    ] {
        for path in set.paths() {
            check(cancelled)?;
            debit(left, path.len(), "vertices retenidos por niveles")?;
        }
    }
    Ok(())
}

impl IntegratedLevels {
    /// Recibe campo y protecciones de material por nivel de la misma operacion.
    /// Las secciones iniciales deben tener V vacio, mismo bruto y marco XY.
    /// El radio nominal debe corresponder al campo. No usa P como espacio de
    /// centros, ni el bruto como dominio permitido para movimientos.
    /// Revisar cada grupo ANTES de actualizar material. Un rechazo conserva
    /// material y diagnostico; Err o cancelacion aborta toda la integracion.
    /// Los estados superiores se actualizan al terminar cada cota; durante
    /// una cota representan las anteriores, no los nuevos cortes de esta.
    /// Los estados superiores son proyecciones de los grupos aprobados, no
    /// acreditacion de despeje volumetrico ni material fisicamente ejecutado.
    /// No contiene aproximaciones/retiradas ni es exportable como NC.
    #[cfg(test)]
    pub(super) fn plan(
        field: &ContactField,
        levels: LevelPlan,
        initial: &[MaterialLayer],
        exterior: ExteriorSpec,
        spec: PocketSpec,
        limits: IntegrationLimits,
        free_entry: impl FnMut(
            &[IntegratedLevel],
            &MaterialLayer,
            &InteriorRegion,
        ) -> Result<Option<[f64; 2]>, String>,
        mut review: impl FnMut(&[IntegratedLevel], &MaterialLayer, &Batch) -> Result<bool, String>,
        cancelled: &AtomicBool,
    ) -> Result<Self, String> {
        Self::plan_with_current(
            field,
            levels,
            initial,
            exterior,
            spec,
            limits,
            free_entry,
            |previous, current, batch| review(previous, &current.material, batch),
            cancelled,
        )
    }

    pub(super) fn plan_with_current(
        field: &ContactField,
        levels: LevelPlan,
        initial: &[MaterialLayer],
        exterior: ExteriorSpec,
        mut spec: PocketSpec,
        limits: IntegrationLimits,
        mut free_entry: impl FnMut(
            &[IntegratedLevel],
            &MaterialLayer,
            &InteriorRegion,
        ) -> Result<Option<[f64; 2]>, String>,
        mut review: impl FnMut(&[IntegratedLevel], &IntegratedLevel, &Batch) -> Result<bool, String>,
        cancelled: &AtomicBool,
    ) -> Result<Self, String> {
        check(cancelled)?;
        if levels.len() != initial.len()
            || levels.len() > limits.levels.min(MAX_VERTICES)
            || !spec.radius.is_finite()
            || spec.radius * SCALE <= 5.0
            || spec.radius * SCALE > (MAX_COORD / 4) as f64
            || !spec.stepover.is_finite()
            || spec.stepover < 1.0 / SCALE
            || !spec.max_strip.is_finite()
            || spec.max_strip * SCALE < 1.0
            || (spec.max_strip * SCALE).floor() > MAX_COORD as f64
            || !spec.max_link_mm.is_finite()
            || spec.max_link_mm < 0.0
            || !spec.direct.cutting_feed_mm_min.is_finite()
            || spec.direct.cutting_feed_mm_min <= 0.0
            || !spec.direct.max_stepdown_mm.is_finite()
            || spec.direct.max_stepdown_mm <= 0.0
            || !spec.direct.feed_percent.is_finite()
            || spec.direct.feed_percent <= 0.0
            || spec.direct.feed_percent > 100.0
            || !exterior.clearance.is_finite()
            || exterior.clearance < spec.radius
        {
            return Err("Niveles o parametros de integracion invalidos".into());
        }
        let access_spec = if spec.policy == DirectPolicy::Yes {
            // No exigir parametros de un modo que no se va a utilizar.
            AccessSpec {
                tool_radius: spec.radius,
                ramp_travel: spec.radius,
                helix_radius: spec.radius,
            }
        } else {
            match spec.progressive {
                ProgressiveSpec::Ramp {
                    travel_mm,
                    pitch_mm,
                } => {
                    if !pitch_mm.is_finite() || pitch_mm <= 0.0 {
                        return Err("Paso Z de rampa invalido".into());
                    }
                    AccessSpec {
                        tool_radius: spec.radius,
                        ramp_travel: travel_mm,
                        helix_radius: spec.radius,
                    }
                }
                ProgressiveSpec::Helix {
                    radius_mm,
                    pitch_mm,
                    max_chord_error_mm,
                    ..
                } => {
                    if !pitch_mm.is_finite()
                        || pitch_mm <= 0.0
                        || !max_chord_error_mm.is_finite()
                        || max_chord_error_mm <= 0.0
                    {
                        return Err("Parametros de helice invalidos".into());
                    }
                    AccessSpec {
                        tool_radius: spec.radius,
                        ramp_travel: spec.radius,
                        helix_radius: radius_mm,
                    }
                }
            }
        };
        let bounds = [
            exterior.min[0],
            exterior.min[1],
            exterior.max[0],
            exterior.max[1],
        ];
        let contour_domain = exterior_contour_domain(exterior, spec.radius, spec.stepover)?;
        let mut start = levels.top_z();
        // Preflight de TODAS las secciones antes de invocar al revisor.
        let mut initial_vertices = limits.retained_vertices;
        for (z, layer) in levels.iter().zip(initial) {
            check(cancelled)?;
            count_material(layer, &mut initial_vertices, cancelled)?;
            let mut per_layer = limits.pocket.vertices.min(MAX_VERTICES);
            count_material(layer, &mut per_layer, cancelled)?;
            let depth = start - z;
            if layer.z() != z
                || !layer.removed().paths().is_empty()
                || layer.stock().frame() != initial[0].stock().frame()
                || *layer.stock() != PolygonSet::from_rectangle(layer.stock().frame(), bounds)?
                || depth <= 0.0
                || depth > spec.direct.max_stepdown_mm
            {
                return Err("Seccion inicial o paso Z incompatible".into());
            }
            start = z;
        }
        let mut result = Self { levels: Vec::new() };
        result
            .levels
            .try_reserve_exact(initial.len())
            .map_err(|e| e.to_string())?;
        let mut budget = Budget {
            batches: limits.batches,
            moves: limits.moves,
            issues: limits.issues,
            replay: limits.replay,
        };
        start = levels.top_z();
        for base in initial {
            check(cancelled)?;
            let z = base.z();
            spec.direct.start_z = start;
            let rows = AdmissibleRows::extract(field, z, limits.rows_bytes, cancelled)?;
            let topology = Topology::classify(&rows, exterior, limits.topology_bytes, cancelled)?;
            let mut level = IntegratedLevel {
                material: base.clone(),
                batches: Vec::new(),
                issues: Vec::new(),
            };
            // Fase 1: contornos exteriores desde el bruto, no desde el
            // margen de acceso. La topologia original sigue siendo el juez.
            let mut exterior_checks = limits.pocket.row_checks;
            let mut exterior_candidates = limits.pocket.links.candidates;
            for (id, component) in topology.components().iter().enumerate() {
                check(cancelled)?;
                if level.material.pending().paths().is_empty() {
                    break;
                }
                if component.kind != RegionKind::Exterior {
                    continue;
                }
                let family = ContourFamily::generate_in_domain(
                    &topology,
                    id,
                    spec.stepover,
                    Some(contour_domain),
                    limits.pocket.contours,
                    cancelled,
                )?;
                let graph = ContourGraph::build(&family, limits.pocket.graph, cancelled)?;
                let linked = LinkedContours::build(
                    &topology,
                    &family,
                    &graph,
                    spec.direction,
                    spec.max_link_mm,
                    limits.pocket.links,
                    cancelled,
                )?;
                if !linked.rejected.is_empty() {
                    issue(
                        &mut level,
                        Issue::UnresolvedExterior {
                            component: id,
                            nodes: linked.rejected.len(),
                        },
                        &mut budget,
                    )?;
                }
                let mut chains = linked.chains;
                if chains
                    .iter()
                    .any(|c| c.nodes.first().is_none_or(|&n| n >= graph.nodes.len()))
                {
                    return Err("Raiz de cadena exterior invalida".into());
                }
                // Prioridad al borde exterior; las ramas se conservan.
                chains.sort_unstable_by_key(|chain| {
                    let id = chain.nodes[0];
                    let root = &graph.nodes[id];
                    (root.kind != ContourKind::Outer, root.level, id)
                });
                for chain in chains {
                    check(cancelled)?;
                    if level.material.pending().paths().is_empty() {
                        break;
                    }
                    plan_exterior_chain(
                        &topology,
                        id,
                        &chain.segments,
                        &mut level,
                        &result.levels,
                        exterior,
                        spec,
                        limits,
                        &mut budget,
                        &mut exterior_candidates,
                        &mut exterior_checks,
                        &mut review,
                        cancelled,
                    )?;
                }
            }
            // Fase 2: residuos exteriores calculados DESPUES de aceptar o
            // rechazar las cadenas. Si se rechaza una pasada, las siguientes
            // siguen siendo geometricamente candidatas; no se copia projected.
            let residual = ExteriorResidualPlan::plan(
                &topology,
                &level.material,
                spec.radius,
                spec.stepover,
                spec.max_strip,
                limits.residual,
                cancelled,
            )?;
            for s in residual.strokes {
                check(cancelled)?;
                let from = at(s.from, z);
                let to = at(s.to, z);
                accept_batch(
                    Batch {
                        component: s.component,
                        kind: BatchKind::ExteriorResidual,
                        start: from,
                        moves: vec![PocketMove {
                            from,
                            to,
                            feed_mm_min: spec.direct.cutting_feed_mm_min,
                            kind: MoveKind::Residual,
                        }],
                    },
                    &mut level,
                    &result.levels,
                    spec,
                    limits,
                    &mut budget,
                    &mut review,
                    cancelled,
                )?;
            }
            // Fase 3: interiores. Los testigos geometricos son independientes
            // de V, y clear_at_section NO se usa para autorizar accesos libres.
            let access = InteriorAccess::evaluate(
                &topology,
                &level.material,
                access_spec,
                limits.access,
                cancelled,
            )?;
            let mut checks = limits.pocket.row_checks;
            for region in &access.regions {
                check(cancelled)?;
                let free = free_entry(&result.levels, &level.material, region)?;
                if let Some(p) = free {
                    if !segment_admissible(
                        &topology,
                        region.component,
                        p,
                        p,
                        &mut checks,
                        cancelled,
                    )? {
                        return Err("Acceso libre externo invalido".into());
                    }
                }
                match PocketPlan::plan(
                    &topology,
                    region,
                    &level.material,
                    spec,
                    free,
                    limits.pocket,
                    cancelled,
                )? {
                    PocketOutcome::Skipped(reason) => issue(
                        &mut level,
                        Issue::SkippedInterior {
                            component: region.component,
                            reason,
                        },
                        &mut budget,
                    )?,
                    PocketOutcome::Planned(p) => {
                        let unresolved = p.unresolved_nodes.len();
                        let accepted = accept_batch(
                            Batch {
                                component: p.component,
                                kind: BatchKind::Interior(p.entry),
                                start: p.start,
                                moves: p.moves,
                            },
                            &mut level,
                            &result.levels,
                            spec,
                            limits,
                            &mut budget,
                            &mut review,
                            cancelled,
                        )?;
                        if accepted && unresolved != 0 {
                            issue(
                                &mut level,
                                Issue::UnresolvedInterior {
                                    component: p.component,
                                    nodes: unresolved,
                                },
                                &mut budget,
                            )?;
                        }
                    }
                }
            }
            // Reproducir movimientos aceptados de esta cota en las secciones
            // superiores. No se deduce de ello una prueba volumetrica de paso.
            // No aplicar nada en niveles inferiores: la punta no los alcanza.
            for upper in &mut result.levels {
                for batch in &level.batches {
                    debit(
                        &mut budget.replay,
                        batch.moves.len(),
                        "actualizaciones de material",
                    )?;
                    for m in &batch.moves {
                        check(cancelled)?;
                        upper.material.apply_verified_segment(
                            m.from,
                            m.to,
                            spec.radius,
                            spec.max_strip,
                            limits.pocket.vertices,
                            cancelled,
                        ).map_err(|error| format!("phase=upper_layer_replay source_z_mm={:.9} component={} batch={:?} move={:?}: {error}", z, batch.component, batch.kind, m.kind))?;
                    }
                }
            }
            result.levels.push(level);
            count_vertices(&result.levels, limits.retained_vertices, cancelled)?;
            start = z;
        }
        check(cancelled)?;
        Ok(result)
    }
}

#[cfg(test)]
mod stock_domain_tests {
    use super::super::{
        contact_field::{FieldPlan, FieldSpec},
        fixtures::Fixture,
        operational::{test_limits, test_spec},
        polygons::PolygonFrame,
    };
    use super::*;
    use cam_libre_visor::cam_geometry::{
        contact_solver::ContactSolver, service::ContactEngineLimits,
    };

    #[test]
    fn d6_exterior_contours_depend_on_stock_not_access_margin() {
        let cancel = AtomicBool::new(false);
        let file = Fixture::Flat.write_stl().unwrap();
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
        let ext = ExteriorSpec {
            min: [0.0; 2],
            max: [24.0; 2],
            clearance: 1.25,
        };
        let domain = exterior_contour_domain(ext, 1.0, 1.0).unwrap();
        assert_eq!(domain, [-0.5, -0.5, 24.5, 24.5]);
        for margin in [6.0, 12.0] {
            let field = FieldPlan::new(
                FieldSpec {
                    min: [-margin; 2],
                    max: [24.0 + margin; 2],
                    max_step: 1.0,
                    diameter: 2.0,
                    allowance: 0.0,
                },
                1024 * 1024,
                &cancel,
            )
            .unwrap()
            .compute_bvh(&mut solver, &cancel)
            .unwrap();
            let rows = AdmissibleRows::extract(&field, 10.0, 1024 * 1024, &cancel).unwrap();
            let topo = Topology::classify(&rows, ext, 1024 * 1024, &cancel).unwrap();
            let id = topo
                .components()
                .iter()
                .position(|c| c.kind == RegionKind::Exterior)
                .unwrap();
            let family = ContourFamily::generate_in_domain(
                &topo,
                id,
                1.0,
                Some(domain),
                test_limits().integration.pocket.contours,
                &cancel,
            )
            .unwrap();
            assert!(!family.levels.is_empty());
            let first = &family.levels[0].contours[0];
            assert!(first.admissible);
            let min = first
                .points
                .iter()
                .map(|p| p[0])
                .fold(f64::INFINITY, f64::min);
            assert!((min + 0.499).abs() < 0.0002);
            assert!(
                family
                    .levels
                    .iter()
                    .flat_map(|l| &l.contours)
                    .flat_map(|c| &c.points)
                    .all(|p| p.iter().all(|v| *v >= -0.501 && *v <= 24.501))
            );
            let mut checks = 100_000;
            let p = super::super::exterior_access::exterior_lead(
                &topo,
                id,
                first.points[0],
                ext,
                1.0,
                &mut checks,
                &cancel,
            )
            .unwrap()
            .expect("entrada lateral corta");
            assert!(p.iter().any(|v| *v <= -1.25 || *v >= 25.25));
            assert!(
                segment_admissible(&topo, id, p, first.points[0], &mut checks, &cancel).unwrap()
            );
        }
    }

    #[test]
    fn d6_exterior_retries_a_different_seam_after_rejection() {
        let cancel = AtomicBool::new(false);
        let file = Fixture::Flat.write_stl().unwrap();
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
        let spec = test_spec().pocket;
        let limits = test_limits().integration;
        let exterior = ExteriorSpec {
            min: [3.0; 2],
            max: [13.0; 2],
            clearance: 0.75,
        };
        let field = FieldPlan::new(
            FieldSpec {
                min: [0.0; 2],
                max: [16.0; 2],
                max_step: 1.0,
                diameter: 2.0 * spec.radius,
                allowance: 0.0,
            },
            1024 * 1024,
            &cancel,
        )
        .unwrap()
        .compute_bvh(&mut solver, &cancel)
        .unwrap();
        let rows = AdmissibleRows::extract(&field, 10.0, limits.rows_bytes, &cancel).unwrap();
        let topology = Topology::classify(&rows, exterior, limits.topology_bytes, &cancel).unwrap();
        let component = topology
            .components()
            .iter()
            .position(|c| c.kind == RegionKind::Exterior)
            .unwrap();
        let frame = PolygonFrame::new([3.0; 2]).unwrap();
        let mut level = IntegratedLevel {
            material: MaterialLayer::initial(
                10.0,
                [3.0, 3.0, 13.0, 13.0],
                &PolygonSet::empty(frame),
                limits.pocket.vertices,
                &cancel,
            )
            .unwrap(),
            batches: Vec::new(),
            issues: Vec::new(),
        };
        let points = [[4.0, 4.0], [8.0, 4.0], [8.0, 8.0], [4.0, 8.0]];
        let segments: Vec<_> = (0..4)
            .map(|i| Segment {
                from: points[i],
                to: points[(i + 1) % 4],
                kind: SegmentKind::Contour(0),
            })
            .collect();
        let mut budget = Budget {
            batches: 100,
            moves: 100,
            issues: 100,
            replay: 100,
        };
        let mut candidates = 100;
        let mut checks = 100_000;
        // Revisor sintetico: fuerza rechazo de la primera costura, no simula
        // una maquina real. Comprueba el reintento sin alterar sentido o V.
        let mut review = |_: &[IntegratedLevel], current: &IntegratedLevel, b: &Batch| {
            assert!(current.material.removed().paths().is_empty());
            Ok(b.moves
                .iter()
                .find(|m| m.kind == MoveKind::Contour)
                .unwrap()
                .from
                == [8.0, 4.0, 10.0])
        };
        plan_exterior_chain(
            &topology,
            component,
            &segments,
            &mut level,
            &[],
            exterior,
            spec,
            limits,
            &mut budget,
            &mut candidates,
            &mut checks,
            &mut review,
            &cancel,
        )
        .unwrap();
        assert_eq!(level.batches.len(), 1);
        assert!(level.material.removed().area_mm2() > 0.0);
        assert!(
            level
                .issues
                .iter()
                .any(|i| matches!(i, Issue::RejectedBatch { .. }))
        );
        assert!(
            !level
                .issues
                .iter()
                .any(|i| matches!(i, Issue::UnresolvedExterior { .. }))
        );
        assert_eq!(level.batches[0].moves.last().unwrap().to, [8.0, 4.0, 10.0]);
    }

    #[test]
    fn d6_exterior_rotation_preserves_winding_and_continuity() {
        let cancel = AtomicBool::new(false);
        let points = [[3.0, 3.0], [8.0, 3.0], [8.0, 8.0], [3.0, 8.0]];
        let segments: Vec<_> = (0..4)
            .map(|i| Segment {
                from: points[i],
                to: points[(i + 1) % 4],
                kind: SegmentKind::Contour(0),
            })
            .collect();
        let batch = exterior_batch(
            0,
            3.0,
            &segments,
            2,
            Some([9.0, 8.0]),
            test_spec().pocket,
            test_limits().integration,
            &cancel,
        )
        .unwrap();
        assert_eq!(batch.start, [9.0, 8.0, 3.0]);
        assert_eq!(batch.moves[0].kind, MoveKind::Entry);
        assert_eq!(batch.moves[1].from, [8.0, 8.0, 3.0]);
        assert_eq!(batch.moves.last().unwrap().to, [8.0, 8.0, 3.0]);
        for (i, m) in batch.moves[1..].iter().enumerate() {
            let s = &segments[(2 + i) % 4];
            assert_eq!(m.from, at(s.from, 3.0));
            assert_eq!(m.to, at(s.to, 3.0));
        }
        assert!(
            batch
                .moves
                .windows(2)
                .all(|pair| pair[0].to == pair[1].from)
        );
    }

    #[test]
    fn d6_exterior_chain_without_material_gain_is_not_published() {
        let cancel = AtomicBool::new(false);
        let spec = test_spec().pocket;
        let limits = test_limits().integration;
        let frame = PolygonFrame::new([3.0; 2]).unwrap();
        let mut level = IntegratedLevel {
            material: MaterialLayer::initial(
                3.0,
                [3.0, 3.0, 13.0, 13.0],
                &PolygonSet::empty(frame),
                limits.pocket.vertices,
                &cancel,
            )
            .unwrap(),
            batches: Vec::new(),
            issues: Vec::new(),
        };
        let mut budget = Budget {
            batches: 10,
            moves: 10,
            issues: 10,
            replay: 10,
        };
        let make = |from, to| Batch {
            component: 0,
            kind: BatchKind::ExteriorContour,
            start: from,
            moves: vec![PocketMove {
                from,
                to,
                feed_mm_min: 1000.0,
                kind: MoveKind::Contour,
            }],
        };
        let mut review = |_: &[IntegratedLevel], _: &IntegratedLevel, _: &Batch| Ok(true);
        let initial = level.material.clone();
        assert!(
            !accept_batch(
                make([0.0, 0.0, 3.0], [0.0, 1.0, 3.0]),
                &mut level,
                &[],
                spec,
                limits,
                &mut budget,
                &mut review,
                &cancel
            )
            .unwrap()
        );
        assert_eq!(level.material, initial);
        assert!(level.batches.is_empty());
        assert!(
            accept_batch(
                make([3.25, 4.0, 3.0], [8.0, 4.0, 3.0]),
                &mut level,
                &[],
                spec,
                limits,
                &mut budget,
                &mut review,
                &cancel
            )
            .unwrap()
        );
        let after = level.material.clone();
        assert!(
            !accept_batch(
                make([3.25, 4.0, 3.0], [8.0, 4.0, 3.0]),
                &mut level,
                &[],
                spec,
                limits,
                &mut budget,
                &mut review,
                &cancel
            )
            .unwrap()
        );
        assert_eq!(level.material, after);
        assert_eq!(level.batches.len(), 1);
    }
}
