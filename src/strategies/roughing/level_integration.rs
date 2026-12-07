//! D6.16a: coordinacion experimental de niveles; no es PlannedToolpath.
//! El revisor externo debe resolver acceso, retirada y condiciones de corte.
//! Una aprobacion sintetica solo permite comprobar el flujo de material.
use super::{
    contact_field::ContactField,
    contour_graph::ContourGraph,
    contour_links::{LinkedContours, SegmentKind},
    contours::{ContourFamily, segment_admissible},
    entry::{DirectPolicy, SkipReason},
    interior_access::{AccessLimits, AccessSpec, InteriorAccess, InteriorRegion},
    interior_pocket::{
        EntryKind, MoveKind, PocketLimits, PocketMove, PocketOutcome, PocketPlan, PocketSpec,
        ProgressiveSpec,
    },
    layers::LevelPlan,
    material::MaterialLayer,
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
    review: &mut impl FnMut(&[IntegratedLevel], &MaterialLayer, &Batch) -> Result<bool, String>,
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
    if !review(previous, &level.material, &batch)? {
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
        &mut budget.moves,
        batch.moves.len(),
        "movimientos de integracion",
    )?;
    debit(
        &mut budget.replay,
        batch.moves.len(),
        "actualizaciones de material",
    )?;
    // Solo contabilizar movimientos del grupo aceptado, no copiar una
    // proyeccion condicional que pueda contener cortes no aceptados.
    for m in &batch.moves {
        level.material.apply_verified_segment(
            m.from,
            m.to,
            spec.radius,
            spec.max_strip,
            limits.pocket.vertices,
            cancelled,
        )?;
    }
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
    pub(super) fn plan(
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
        mut review: impl FnMut(&[IntegratedLevel], &MaterialLayer, &Batch) -> Result<bool, String>,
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
            // Fase 1: lazos y cadenas exteriores. Cada cadena necesita su
            // propia resolucion de accesos. No se enlazan entre componentes.
            for (id, component) in topology.components().iter().enumerate() {
                check(cancelled)?;
                if component.kind != RegionKind::Exterior {
                    continue;
                }
                let family = ContourFamily::generate(
                    &topology,
                    id,
                    spec.stepover,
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
                for chain in linked.chains {
                    check(cancelled)?;
                    let first = chain.segments.first().ok_or("Cadena exterior vacia")?.from;
                    let mut moves = Vec::new();
                    if chain.segments.len() > limits.pocket.segments.min(MAX_VERTICES) {
                        return Err("Limite de cadena exterior excedido".into());
                    }
                    moves
                        .try_reserve_exact(chain.segments.len())
                        .map_err(|e| e.to_string())?;
                    for s in chain.segments {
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
                    accept_batch(
                        Batch {
                            component: id,
                            kind: BatchKind::ExteriorContour,
                            start: at(first, z),
                            moves,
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
                        )?;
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
