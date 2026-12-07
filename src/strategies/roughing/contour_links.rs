//! Recorridos horizontales candidatos: lazos completos unidos por enlaces.
//! No son aun trayectorias CAM ejecutables: faltan entradas, retirada,
//! control de material/engagement y condiciones de corte de los enlaces.
use super::{
    contour_graph::ContourGraph,
    contours::{ContourFamily, segment_admissible},
    polygons::MAX_VERTICES,
    topology::Topology,
};
use std::sync::atomic::{AtomicBool, Ordering};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Direction {
    AsGenerated,
    Reversed,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct LinkLimits {
    pub(super) segments: usize,
    pub(super) candidates: usize,
    pub(super) row_checks: usize,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum SegmentKind {
    Contour(usize),
    Link { from: usize, to: usize },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Segment {
    pub(super) from: [f64; 2],
    pub(super) to: [f64; 2],
    pub(super) kind: SegmentKind,
}

#[derive(Debug, PartialEq)]
pub(super) struct Chain {
    pub(super) nodes: Vec<usize>,
    pub(super) segments: Vec<Segment>,
}

#[derive(Debug, PartialEq)]
pub(super) struct LinkedContours {
    pub(super) component: usize,
    pub(super) z: f64,
    pub(super) chains: Vec<Chain>,
    // Nodos no certificados; no confundir con material imposible de cortar.
    pub(super) rejected: Vec<usize>,
}

fn check_cancelled(cancelled: &AtomicBool) -> Result<(), String> {
    if cancelled.load(Ordering::Relaxed) {
        Err("Calculo cancelado".into())
    } else {
        Ok(())
    }
}

fn append_segment(
    chain: &mut Chain,
    segment: Segment,
    remaining: &mut usize,
) -> Result<(), String> {
    *remaining = remaining
        .checked_sub(1)
        .ok_or("Limite de segmentos enlazados excedido")?;
    if chain.segments.last().is_some_and(|s| s.to != segment.from) {
        return Err("Discontinuidad en recorrido enlazado".into());
    }
    chain.segments.try_reserve(1).map_err(|e| e.to_string())?;
    chain.segments.push(segment);
    Ok(())
}

impl LinkedContours {
    /// Recorrido determinista desde el primer nodo no visitado. Al terminar
    /// un lazo, elegir el vertice de un sucesor directo admisible mas cercano
    /// dentro del limite de longitud. No saltar a traves de nodos rechazados.
    /// Una rama sin enlace se conserva como otra cadena (entrada pendiente).
    /// Direction conserva o invierte la orientacion geometrica de todos los
    /// lazos; no deduce concordancia/oposicion sin conocer el material/corte.
    /// Todos los segmentos se verifican contra la topologia recibida.
    pub(super) fn build(
        topology: &Topology<'_, '_>,
        family: &ContourFamily,
        graph: &ContourGraph,
        direction: Direction,
        max_link_mm: f64,
        limits: LinkLimits,
        cancelled: &AtomicBool,
    ) -> Result<Self, String> {
        check_cancelled(cancelled)?;
        if !max_link_mm.is_finite()
            || max_link_mm < 0.0
            || !family.z.is_finite()
            || family.z != topology.rows().z()
            || family.z != graph.z
            || family.component != graph.component
            || topology.components().get(family.component).is_none()
        {
            return Err("Familia, topologia, grafo o longitud de enlace invalidos".into());
        }
        if graph.nodes.len() > MAX_VERTICES || graph.edges.len() > MAX_VERTICES {
            return Err("Grafo fuera de limite".into());
        }
        let mut loops = Vec::new();
        loops
            .try_reserve_exact(graph.nodes.len())
            .map_err(|e| e.to_string())?;
        let mut vertices = 0usize;
        let mut checks_left = limits.row_checks;
        let mut ready = Vec::new();
        ready
            .try_reserve_exact(graph.nodes.len())
            .map_err(|e| e.to_string())?;
        for (level, band) in family.levels.iter().enumerate() {
            for (index, c) in band.contours.iter().enumerate() {
                check_cancelled(cancelled)?;
                let node = graph.nodes.get(loops.len()).ok_or("Grafo incompleto")?;
                if c.component != family.component
                    || c.level != level
                    || c.index != index
                    || node.level != level
                    || node.index != index
                    || node.kind != c.kind
                    || node.admissible != c.admissible
                    || c.points.len() < 3
                {
                    return Err("Identidad de contorno inconsistente".into());
                }
                vertices = vertices
                    .checked_add(c.points.len())
                    .ok_or("Recuento fuera de rango")?;
                if vertices > MAX_VERTICES || !c.points.iter().flatten().all(|v| v.is_finite()) {
                    return Err("Vertices de contorno invalidos o fuera de limite".into());
                }
                let mut valid = c.admissible;
                if valid {
                    for (&a, &b) in c.points.iter().zip(c.points.iter().cycle().skip(1)) {
                        if a == b
                            || !segment_admissible(
                                topology,
                                family.component,
                                a,
                                b,
                                &mut checks_left,
                                cancelled,
                            )?
                        {
                            valid = false;
                            break;
                        }
                    }
                }
                loops.push(c);
                ready.push(valid);
            }
        }
        if loops.len() != graph.nodes.len() {
            return Err("Grafo con nodos sobrantes".into());
        }
        let mut previous = None;
        for e in &graph.edges {
            check_cancelled(cancelled)?;
            let a = graph.nodes.get(e.from).ok_or("Origen de arista invalido")?;
            let b = graph.nodes.get(e.to).ok_or("Destino de arista invalido")?;
            if e.from >= e.to
                || a.level.checked_add(1) != Some(b.level)
                || a.kind != b.kind
                || previous.is_some_and(|p| p >= (e.from, e.to))
            {
                return Err("Arista de grafo invalida o desordenada".into());
            }
            previous = Some((e.from, e.to));
        }
        let mut result = Self {
            component: family.component,
            z: family.z,
            chains: Vec::new(),
            rejected: Vec::new(),
        };
        let mut remaining = limits.segments.min(MAX_VERTICES);
        let mut candidates_left = limits.candidates;
        for root in 0..loops.len() {
            check_cancelled(cancelled)?;
            if !ready[root] {
                // Los visitados ya aparecen en una cadena; los rechazados se
                // anotan al final con su estado original (ver vector aparte).
                continue;
            }
            let mut chain = Chain {
                nodes: Vec::new(),
                segments: Vec::new(),
            };
            let (mut current, mut start) = (root, 0usize);
            loop {
                check_cancelled(cancelled)?;
                ready[current] = false;
                chain.nodes.try_reserve(1).map_err(|e| e.to_string())?;
                chain.nodes.push(current);
                let points = &loops[current].points;
                let n = points.len();
                let mut at = start;
                for _ in 0..n {
                    check_cancelled(cancelled)?;
                    let next = match direction {
                        Direction::AsGenerated => (at + 1) % n,
                        Direction::Reversed => (at + n - 1) % n,
                    };
                    append_segment(
                        &mut chain,
                        Segment {
                            from: points[at],
                            to: points[next],
                            kind: SegmentKind::Contour(current),
                        },
                        &mut remaining,
                    )?;
                    at = next;
                }
                let end = points[start];
                let first = graph.edges.partition_point(|e| e.from < current);
                let mut best: Option<(f64, usize, usize)> = None;
                for edge in graph.edges[first..]
                    .iter()
                    .take_while(|e| e.from == current)
                {
                    check_cancelled(cancelled)?;
                    if !ready[edge.to] {
                        continue;
                    }
                    for (i, &p) in loops[edge.to].points.iter().enumerate() {
                        check_cancelled(cancelled)?;
                        candidates_left = candidates_left
                            .checked_sub(1)
                            .ok_or("Limite de candidatos de enlace excedido")?;
                        let d = (p[0] - end[0]).hypot(p[1] - end[1]);
                        if !d.is_finite() || d > max_link_mm || best.is_some_and(|b| d >= b.0) {
                            continue;
                        }
                        if segment_admissible(
                            topology,
                            family.component,
                            end,
                            p,
                            &mut checks_left,
                            cancelled,
                        )? {
                            best = Some((d, edge.to, i));
                        }
                    }
                }
                let Some((_, next, vertex)) = best else {
                    break;
                };
                let target = loops[next].points[vertex];
                // Un enlace nulo no crea un movimiento degenerado.
                if target != end {
                    append_segment(
                        &mut chain,
                        Segment {
                            from: end,
                            to: target,
                            kind: SegmentKind::Link {
                                from: current,
                                to: next,
                            },
                        },
                        &mut remaining,
                    )?;
                }
                current = next;
                start = vertex;
            }
            result.chains.try_reserve(1).map_err(|e| e.to_string())?;
            result.chains.push(chain);
        }
        // Marcar los visitados sin volver a comprobar la geometria. El
        // vector ready ya no es necesario para la seleccion de sucesores.
        for chain in &result.chains {
            for &id in &chain.nodes {
                check_cancelled(cancelled)?;
                ready[id] = true;
            }
        }
        for (id, visited) in ready.into_iter().enumerate() {
            check_cancelled(cancelled)?;
            if !visited {
                result.rejected.try_reserve(1).map_err(|e| e.to_string())?;
                result.rejected.push(id);
            }
        }
        check_cancelled(cancelled)?;
        Ok(result)
    }
}
