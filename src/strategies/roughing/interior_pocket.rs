//! D6.15: vaciado candidato de una componente interior a un nivel Z.
//! No es una operacion CAM completa: el acceso a la cota inicial y la
//! retirada deben resolverse antes de aceptar la proyeccion de material.
use super::{
    contour_graph::{ContourGraph, GraphLimits},
    contour_links::{Direction, LinkLimits, LinkedContours},
    contours::{ContourFamily, ContourLimits, segment_admissible},
    entry::{
        DirectEntry, DirectPolicy, DirectSpec, EntryDecision, ProgressiveMode, ProgressiveStatus,
        SkipReason, select_entry,
    },
    helix_entry::{HelixDirection, HelixEntry, HelixSpec},
    interior_access::InteriorRegion,
    material::{MaterialLayer, area2},
    polygons::{BooleanOp, MAX_COORD, MAX_VERTICES, PolygonSet, SCALE},
    ramp_entry::{RampEntry, RampSpec},
    topology::{RegionKind, Topology},
};
use std::sync::atomic::{AtomicBool, Ordering};

#[derive(Clone, Copy, Debug)]
pub(super) enum ProgressiveSpec {
    Ramp {
        travel_mm: f64,
        pitch_mm: f64,
    },
    Helix {
        radius_mm: f64,
        pitch_mm: f64,
        max_chord_error_mm: f64,
        direction: HelixDirection,
    },
}

#[derive(Clone, Copy, Debug)]
pub(super) struct PocketSpec {
    pub(super) policy: DirectPolicy,
    pub(super) progressive: ProgressiveSpec,
    pub(super) direct: DirectSpec,
    pub(super) radius: f64,
    pub(super) stepover: f64,
    pub(super) max_strip: f64,
    pub(super) max_link_mm: f64,
    pub(super) direction: Direction,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct PocketLimits {
    pub(super) contours: ContourLimits,
    pub(super) graph: GraphLimits,
    pub(super) links: LinkLimits,
    pub(super) segments: usize,
    pub(super) candidates: usize,
    pub(super) row_checks: usize,
    pub(super) vertices: usize,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum EntryKind {
    Free,
    Direct,
    Ramp,
    Helix,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum MoveKind {
    Entry,
    Contour,
    Link,
    Residual,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct PocketMove {
    pub(super) from: [f64; 3],
    pub(super) to: [f64; 3],
    pub(super) feed_mm_min: f64,
    pub(super) kind: MoveKind,
}

#[derive(Debug, PartialEq)]
pub(super) struct PocketPlan {
    pub(super) component: usize,
    pub(super) z: f64,
    pub(super) entry: EntryKind,
    pub(super) start: [f64; 3],
    pub(super) moves: Vec<PocketMove>,
    // Identidades globales en el grafo de esta familia. No son pruebas de
    // material pendiente: un barrido posterior puede alcanzar sus zonas.
    pub(super) unresolved_nodes: Vec<usize>,
    pub(super) projected: MaterialLayer,
    // Pendiente en la envolvente aproximada (cajas de centros + radio).
    pub(super) pending_near_region: PolygonSet,
}

#[derive(Debug, PartialEq)]
pub(super) enum PocketOutcome {
    Planned(PocketPlan),
    Skipped(SkipReason),
}

fn check(cancelled: &AtomicBool) -> Result<(), String> {
    if cancelled.load(Ordering::Relaxed) {
        Err("Calculo cancelado".into())
    } else {
        Ok(())
    }
}

fn use_candidate(left: &mut usize) -> Result<(), String> {
    *left = left
        .checked_sub(1)
        .ok_or("Limite de candidatos de vaciado excedido")?;
    Ok(())
}

fn xy(p: [f64; 3]) -> [f64; 2] {
    [p[0], p[1]]
}
fn at(p: [f64; 2], z: f64) -> [f64; 3] {
    [p[0], p[1], z]
}

// Verificacion de enlaces rectos en esta fase. Son cortes, no rapidos ni
// movimientos certificados en material libre. La longitud no sustituye
// la futura evaluacion de engagement o restricciones tridimensionales.
fn link_allowed(
    topology: &Topology<'_, '_>,
    id: usize,
    a: [f64; 2],
    b: [f64; 2],
    max: f64,
    checks: &mut usize,
    cancelled: &AtomicBool,
) -> Result<bool, String> {
    let distance = (b[0] - a[0]).hypot(b[1] - a[1]);
    if !distance.is_finite() || distance > max {
        return Ok(false);
    }
    segment_admissible(topology, id, a, b, checks, cancelled)
}

struct Work<'a> {
    plan: PocketPlan,
    spec: PocketSpec,
    limits: PocketLimits,
    candidates: usize,
    checks: usize,
    cancelled: &'a AtomicBool,
}

impl Work<'_> {
    fn current(&self) -> [f64; 3] {
        self.plan.moves.last().map_or(self.plan.start, |m| m.to)
    }
    fn push(&mut self, to: [f64; 3], kind: MoveKind, feed: f64) -> Result<(), String> {
        check(self.cancelled)?;
        let from = self.current();
        if from == to {
            return Ok(());
        }
        if self.plan.moves.len() >= self.limits.segments.min(MAX_VERTICES) {
            return Err("Limite de movimientos de vaciado excedido".into());
        }
        self.plan.moves.try_reserve(1).map_err(|e| e.to_string())?;
        self.plan
            .projected
            .apply_verified_segment(
                from,
                to,
                self.spec.radius,
                self.spec.max_strip,
                self.limits.vertices,
                self.cancelled,
            )
            .map_err(|error| {
                format!(
                    "phase=interior_projection component={} entry={:?} move={:?}: {error}",
                    self.plan.component, self.plan.entry, kind
                )
            })?;
        self.plan.moves.push(PocketMove {
            from,
            to,
            feed_mm_min: feed,
            kind,
        });
        Ok(())
    }
    fn horizontal(&mut self, to: [f64; 2], kind: MoveKind) -> Result<(), String> {
        self.push(
            at(to, self.plan.z),
            kind,
            self.spec.direct.cutting_feed_mm_min,
        )
    }
    fn can_link(&mut self, topology: &Topology<'_, '_>, to: [f64; 2]) -> Result<bool, String> {
        let from = xy(self.current());
        link_allowed(
            topology,
            self.plan.component,
            from,
            to,
            self.spec.max_link_mm,
            &mut self.checks,
            self.cancelled,
        )
    }
}

// La entrada libre es un testigo EXTERNO de acceso completo hasta Z objetivo.
// clear_at_section nunca se convierte por si solo en ese testigo.
fn choose_entry(
    topology: &Topology<'_, '_>,
    region: &InteriorRegion,
    spec: PocketSpec,
    free_verified: Option<[f64; 2]>,
    limits: PocketLimits,
    candidates: &mut usize,
    checks: &mut usize,
    cancelled: &AtomicBool,
) -> Result<Result<(EntryKind, [f64; 3], Vec<PocketMove>), SkipReason>, String> {
    let id = region.component;
    let z = topology.rows().z();
    let mode = match spec.progressive {
        ProgressiveSpec::Ramp { .. } => ProgressiveMode::Ramp,
        ProgressiveSpec::Helix { .. } => ProgressiveMode::Helix,
    };
    if let Some(p) = free_verified {
        if !segment_admissible(topology, id, p, p, checks, cancelled)? {
            return Err("Testigo de acceso libre fuera de la componente".into());
        }
        return Ok(Ok((EntryKind::Free, at(p, z), Vec::new())));
    }
    let mut status = ProgressiveStatus::NotEvaluated;
    if matches!(
        select_entry(spec.policy, false, false, mode, status),
        EntryDecision::EvaluateProgressive(_)
    ) {
        for c in &region.candidates {
            check(cancelled)?;
            use_candidate(candidates)?;
            let limit = limits.segments.min(MAX_VERTICES);
            let (kind, feed, segments) = match spec.progressive {
                ProgressiveSpec::Ramp {
                    travel_mm,
                    pitch_mm,
                } => {
                    let Some(p) = RampEntry::plan(
                        topology,
                        id,
                        c.xy,
                        c.ramp_room,
                        RampSpec {
                            start_z: spec.direct.start_z,
                            max_stepdown_mm: spec.direct.max_stepdown_mm,
                            travel_mm,
                            pitch_mm,
                            cutting_feed_mm_min: spec.direct.cutting_feed_mm_min,
                        },
                        limit,
                        checks,
                        cancelled,
                    )?
                    else {
                        continue;
                    };
                    let mut segments = Vec::new();
                    segments
                        .try_reserve_exact(p.segments.len())
                        .map_err(|e| e.to_string())?;
                    for s in p.segments {
                        check(cancelled)?;
                        segments.push((s.from, s.to));
                    }
                    (EntryKind::Ramp, p.feed_mm_min, segments)
                }
                ProgressiveSpec::Helix {
                    radius_mm,
                    pitch_mm,
                    max_chord_error_mm,
                    direction,
                } => {
                    let Some(p) = HelixEntry::plan(
                        topology,
                        id,
                        c.xy,
                        HelixSpec {
                            start_z: spec.direct.start_z,
                            max_stepdown_mm: spec.direct.max_stepdown_mm,
                            radius_mm,
                            pitch_mm,
                            cutting_feed_mm_min: spec.direct.cutting_feed_mm_min,
                            max_chord_error_mm,
                            direction,
                        },
                        limit,
                        checks,
                        cancelled,
                    )?
                    else {
                        continue;
                    };
                    let mut segments = Vec::new();
                    segments
                        .try_reserve_exact(p.segments.len())
                        .map_err(|e| e.to_string())?;
                    for s in p.segments {
                        check(cancelled)?;
                        segments.push((s.from, s.to));
                    }
                    (EntryKind::Helix, p.feed_mm_min, segments)
                }
            };
            let start = segments.first().ok_or("Entrada progresiva vacia")?.0;
            let mut moves = Vec::new();
            moves
                .try_reserve_exact(segments.len())
                .map_err(|e| e.to_string())?;
            for (from, to) in segments {
                check(cancelled)?;
                moves.push(PocketMove {
                    from,
                    to,
                    feed_mm_min: feed,
                    kind: MoveKind::Entry,
                });
            }
            return Ok(Ok((kind, start, moves)));
        }
        status = ProgressiveStatus::Unavailable;
    }
    // No intentar directa si el usuario la ha prohibido. Solo probarla al
    // terminar todos los candidatos progresivos, o con politica Yes.
    if spec.policy != DirectPolicy::No {
        for c in &region.candidates {
            check(cancelled)?;
            use_candidate(candidates)?;
            if let Some(p) = DirectEntry::plan(topology, id, c.xy, spec.direct, checks, cancelled)?
            {
                if select_entry(spec.policy, false, true, mode, status) != EntryDecision::Direct {
                    return Err("Politica de entrada inconsistente".into());
                }
                return Ok(Ok((
                    EntryKind::Direct,
                    p.from,
                    vec![PocketMove {
                        from: p.from,
                        to: p.to,
                        feed_mm_min: p.feed_mm_min,
                        kind: MoveKind::Entry,
                    }],
                )));
            }
        }
    }
    match select_entry(spec.policy, false, false, mode, status) {
        EntryDecision::Skip(reason) => Ok(Err(reason)),
        _ => Err("Politica de entrada sin resolver".into()),
    }
}

impl PocketPlan {
    /// Vaciado de UNA componente interior. El llamante suministra material
    /// de cortes aceptados (no una proyeccion de entradas pendientes), los
    /// testigos de InteriorAccess con el recorrido solicitado y, si existe,
    /// un acceso libre completo. El resultado sigue siendo condicional al
    /// acceso al inicio, retirada y condiciones de corte de todos los tramos.
    /// No usa la frontera del bruto como limite general de movimientos;
    /// futuras restricciones de montaje requieren su propia validacion XYZ.
    pub(super) fn plan(
        topology: &Topology<'_, '_>,
        region: &InteriorRegion,
        material: &MaterialLayer,
        spec: PocketSpec,
        free_verified: Option<[f64; 2]>,
        limits: PocketLimits,
        cancelled: &AtomicBool,
    ) -> Result<PocketOutcome, String> {
        check(cancelled)?;
        let id = region.component;
        let z = topology.rows().z();
        let depth = spec.direct.start_z - z;
        let r = spec.radius * SCALE;
        let strip = (spec.max_strip * SCALE).floor();
        if topology
            .components()
            .get(id)
            .is_none_or(|c| c.kind != RegionKind::Interior || c.cells != region.cells)
            || material.z() != z
            || !z.is_finite()
            || !depth.is_finite()
            || depth <= 0.0
            || !spec.direct.max_stepdown_mm.is_finite()
            || depth > spec.direct.max_stepdown_mm
            || !spec.direct.cutting_feed_mm_min.is_finite()
            || spec.direct.cutting_feed_mm_min <= 0.0
            || !spec.direct.feed_percent.is_finite()
            || spec.direct.feed_percent <= 0.0
            || spec.direct.feed_percent > 100.0
            || !r.is_finite()
            || r <= 5.0
            || r > (MAX_COORD / 4) as f64
            || !strip.is_finite()
            || strip < 1.0
            || strip > MAX_COORD as f64
            || !spec.stepover.is_finite()
            || spec.stepover < 1.0 / SCALE
            || !spec.max_link_mm.is_finite()
            || spec.max_link_mm < 0.0
        {
            return Err("Region o parametros de vaciado invalidos".into());
        }
        if spec.policy != DirectPolicy::Yes && free_verified.is_none() {
            let valid = match spec.progressive {
                ProgressiveSpec::Ramp {
                    travel_mm,
                    pitch_mm,
                } => [travel_mm, pitch_mm]
                    .iter()
                    .all(|v| v.is_finite() && *v > 0.0),
                ProgressiveSpec::Helix {
                    radius_mm,
                    pitch_mm,
                    max_chord_error_mm,
                    ..
                } => [radius_mm, pitch_mm, max_chord_error_mm]
                    .iter()
                    .all(|v| v.is_finite() && *v > 0.0),
            };
            if !valid {
                return Err("Parametros progresivos invalidos".into());
            }
        }
        let limit = limits.vertices.min(MAX_VERTICES);
        let mut count = 0usize;
        for set in [
            material.stock(),
            material.protected(),
            material.removed(),
            material.pending(),
        ] {
            for p in set.paths() {
                check(cancelled)?;
                count = count
                    .checked_add(p.len())
                    .ok_or("Recuento fuera de rango")?;
                if count > limit {
                    return Err("Limite de vertices del material excedido".into());
                }
            }
        }
        let mut candidates = limits.candidates.min(MAX_VERTICES);
        let mut checks = limits.row_checks;
        let (entry, start, moves) = match choose_entry(
            topology,
            region,
            spec,
            free_verified,
            limits,
            &mut candidates,
            &mut checks,
            cancelled,
        )? {
            Ok(p) => p,
            Err(reason) => return Ok(PocketOutcome::Skipped(reason)),
        };
        let frame = material.stock().frame();
        let mut work = Work {
            plan: PocketPlan {
                component: id,
                z,
                entry,
                start,
                moves: Vec::new(),
                unresolved_nodes: Vec::new(),
                projected: material.clone(),
                pending_near_region: PolygonSet::empty(frame),
            },
            spec,
            limits,
            candidates,
            checks,
            cancelled,
        };
        for m in moves {
            if work.current() != m.from {
                return Err("Discontinuidad en entrada interior".into());
            }
            work.push(m.to, m.kind, m.feed_mm_min)?;
        }
        if work.current()[2] != z {
            return Err("Entrada interior incompleta".into());
        }
        // Construir los lazos en sentido contrario para invertir la cadena
        // completa despues (ordena offsets hacia fuera sin invertir el corte
        // solicitado). Las ramas no enlazadas siguen siendo identificables.
        let family =
            ContourFamily::generate(topology, id, spec.stepover, limits.contours, cancelled)?;
        let graph = ContourGraph::build(&family, limits.graph, cancelled)?;
        let reverse = match spec.direction {
            Direction::AsGenerated => Direction::Reversed,
            Direction::Reversed => Direction::AsGenerated,
        };
        let linked = LinkedContours::build(
            topology,
            &family,
            &graph,
            reverse,
            spec.max_link_mm,
            limits.links,
            cancelled,
        )?;
        let mut order = Vec::new();
        order
            .try_reserve_exact(linked.chains.len())
            .map_err(|e| e.to_string())?;
        order.extend(0..linked.chains.len());
        order.sort_unstable_by_key(|&i| {
            (
                std::cmp::Reverse(
                    linked.chains[i]
                        .nodes
                        .last()
                        .map_or(0, |&n| graph.nodes[n].level),
                ),
                i,
            )
        });
        work.plan.unresolved_nodes = linked.rejected.clone();
        for i in order {
            check(cancelled)?;
            let chain = &linked.chains[i];
            let start = chain.segments.last().ok_or("Cadena interior vacia")?.to;
            use_candidate(&mut work.candidates)?;
            if !work.can_link(topology, start)? {
                work.plan
                    .unresolved_nodes
                    .try_reserve(chain.nodes.len())
                    .map_err(|e| e.to_string())?;
                work.plan.unresolved_nodes.extend_from_slice(&chain.nodes);
                continue;
            }
            work.horizontal(start, MoveKind::Link)?;
            for s in chain.segments.iter().rev() {
                check(cancelled)?;
                if xy(work.current()) != s.to {
                    return Err("Discontinuidad en cadena interior invertida".into());
                }
                let kind = match s.kind {
                    super::contour_links::SegmentKind::Contour(_) => MoveKind::Contour,
                    super::contour_links::SegmentKind::Link { .. } => MoveKind::Link,
                };
                work.horizontal(s.from, kind)?;
            }
        }
        work.plan.unresolved_nodes.sort_unstable();
        // Residuos: intentar intervalos horizontales de esta componente, no
        // atravesar otras regiones ni inventar entradas a pasadas aisladas.
        // La envolvente de cajas ampliadas sobrestima el disco en esquinas.
        let pad = r.ceil() as i64 + 4;
        let mut rects = Vec::new();
        let rows = topology.rows();
        for y in 0..rows.dimensions()[1] {
            check(cancelled)?;
            for i in 0..rows.row(y).ok_or("Fila invalida")?.len() {
                check(cancelled)?;
                if topology.run_label(y, i) != Some(id) {
                    continue;
                }
                let [x0, y0, x1, y1] = rows.run_bounds(y, i).ok_or("Intervalo invalido")?;
                if rects.len() >= limit / 4 {
                    return Err("Limite de envolvente interior excedido".into());
                }
                let rect = [
                    frame.encode_axis(0, x0)? - pad,
                    frame.encode_axis(1, y0)? - pad,
                    frame.encode_axis(0, x1)? + pad,
                    frame.encode_axis(1, y1)? + pad,
                ];
                if rect.iter().any(|v| v.abs() > MAX_COORD) {
                    return Err("Envolvente interior fuera de rango".into());
                }
                rects.try_reserve(1).map_err(|e| e.to_string())?;
                rects.push(rect);
                if work.plan.projected.pending().paths().is_empty() {
                    continue;
                }
                let h = y1 - y0;
                let n = (h / spec.stepover).ceil().max(1.0);
                if !n.is_finite() || n > work.candidates as f64 {
                    return Err("Limite de candidatos de residuos interiores excedido".into());
                }
                let n = n as usize;
                let inset = 0.001_f64.min((x1 - x0) * 0.25);
                for j in 0..n {
                    check(cancelled)?;
                    if work.plan.projected.pending().paths().is_empty() {
                        break;
                    }
                    use_candidate(&mut work.candidates)?;
                    let yy = y0 + h * ((j as f64 + 0.5) / n as f64);
                    let mut a = [x0 + inset, yy];
                    let mut b = [x1 - inset, yy];
                    if !(y0 < yy && yy < y1 && x0 < a[0] && a[0] < b[0] && b[0] < x1) {
                        return Err("Pasada interior degenerada".into());
                    }
                    if !segment_admissible(topology, id, a, b, &mut work.checks, cancelled)? {
                        continue;
                    }
                    // Elegir extremo mas cercano, pero probar ambos si el
                    // primero no puede enlazarse sin cruzar proteccion.
                    let p = xy(work.current());
                    if (p[0] - b[0]).hypot(p[1] - b[1]) < (p[0] - a[0]).hypot(p[1] - a[1]) {
                        std::mem::swap(&mut a, &mut b);
                    }
                    if !work.can_link(topology, a)? {
                        std::mem::swap(&mut a, &mut b);
                        if !work.can_link(topology, a)? {
                            continue;
                        }
                    }
                    // Probar el barrido sobre una copia; no emitir una
                    // pasada sin ganancia de material (ni su enlace).
                    let before = area2(work.plan.projected.removed());
                    let mut trial = work.plan.projected.clone();
                    trial
                        .apply_verified_segment(
                            at(a, z),
                            at(b, z),
                            spec.radius,
                            spec.max_strip,
                            limit,
                            cancelled,
                        )
                        .map_err(|error| {
                            format!(
                                "phase=interior_residual_trial component={}: {error}",
                                region.component
                            )
                        })?;
                    let after = area2(trial.removed());
                    if after < before {
                        return Err("Area eliminada decreciente".into());
                    }
                    if after == before {
                        continue;
                    }
                    work.horizontal(a, MoveKind::Link)?;
                    work.horizontal(b, MoveKind::Residual)?;
                }
            }
        }
        let envelope = PolygonSet::from_integer_rectangles(frame, &rects, limit, cancelled)?;
        work.plan.pending_near_region = work.plan.projected.pending().boolean(
            &envelope,
            BooleanOp::Intersection,
            limit,
            cancelled,
        )?;
        check(cancelled)?;
        Ok(PocketOutcome::Planned(work.plan))
    }
}
