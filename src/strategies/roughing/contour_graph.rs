//! Grafo de correspondencias entre offsets consecutivos de una familia.
//! Las aristas son relaciones geometricas candidatas, no enlaces de corte.
use super::{
    contours::{ContourFamily, ContourKind},
    polygons::{BooleanOp, MAX_VERTICES, PolygonSet},
};
use std::sync::atomic::{AtomicBool, Ordering};

#[derive(Clone, Copy, Debug)]
pub(super) struct GraphLimits {
    pub(super) nodes: usize,
    pub(super) edges: usize,
    pub(super) vertices: usize,
    pub(super) pair_checks: usize,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct GraphNode {
    pub(super) level: usize,
    pub(super) index: usize,
    pub(super) kind: ContourKind,
    pub(super) admissible: bool,
    pub(super) parents: usize,
    pub(super) children: usize,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct GraphEdge {
    // Indices globales de nodes; siempre desde un offset al siguiente.
    pub(super) from: usize,
    pub(super) to: usize,
}

#[derive(Debug, PartialEq)]
pub(super) struct ContourGraph {
    pub(super) component: usize,
    pub(super) z: f64,
    pub(super) nodes: Vec<GraphNode>,
    pub(super) edges: Vec<GraphEdge>,
}

fn check_cancelled(cancelled: &AtomicBool) -> Result<(), String> {
    if cancelled.load(Ordering::Relaxed) {
        Err("Calculo cancelado".into())
    } else {
        Ok(())
    }
}

struct LoopRegion {
    polygon: PolygonSet,
    bounds: [i64; 4],
}

impl LoopRegion {
    fn new(polygon: PolygonSet) -> Result<Self, String> {
        let mut points = polygon.paths().iter().flatten();
        let p = points.next().ok_or("Contorno vacio")?;
        let mut bounds = [p.x, p.y, p.x, p.y];
        for p in points {
            bounds[0] = bounds[0].min(p.x);
            bounds[1] = bounds[1].min(p.y);
            bounds[2] = bounds[2].max(p.x);
            bounds[3] = bounds[3].max(p.y);
        }
        Ok(Self { polygon, bounds })
    }

    fn overlaps(&self, other: &Self, limit: usize, cancelled: &AtomicBool) -> Result<bool, String> {
        let a = self.bounds;
        let b = other.bounds;
        // El contacto solo por borde o esquina no aporta area positiva.
        if a[0].max(b[0]) >= a[2].min(b[2]) || a[1].max(b[1]) >= a[3].min(b[3]) {
            return Ok(false);
        }
        let overlap =
            self.polygon
                .boolean(&other.polygon, BooleanOp::Intersection, limit, cancelled)?;
        Ok(overlap.area_mm2() > 0.0)
    }
}

impl ContourGraph {
    /// Relaciones del mismo tipo: exteriores que se contraen, agujeros que
    /// se expanden. Un nodo puede tener cero, uno o varios padres/hijos.
    /// No se descarta ningun nodo por falta de aristas o admisibilidad.
    /// Una arista no acredita un enlace, ni siquiera si ambos lazos son validos.
    /// La relacion se calcula sobre la geometria cuantizada, no sobre material.
    pub(super) fn build(
        family: &ContourFamily,
        limits: GraphLimits,
        cancelled: &AtomicBool,
    ) -> Result<Self, String> {
        check_cancelled(cancelled)?;
        if !family.z.is_finite() || !family.step_mm.is_finite() || family.step_mm <= 0.0 {
            return Err("Familia de contornos invalida".into());
        }
        let vertex_limit = limits.vertices.min(MAX_VERTICES);
        let node_limit = limits.nodes.min(MAX_VERTICES);
        let edge_limit = limits.edges.min(MAX_VERTICES);
        let mut node_count = 0usize;
        let mut vertices = 0usize;
        let mut previous_distance = None;
        for (level, band) in family.levels.iter().enumerate() {
            check_cancelled(cancelled)?;
            if !band.distance_mm.is_finite()
                || band.distance_mm <= 0.0
                || previous_distance.is_some_and(|d| d >= band.distance_mm)
                || band.contours.is_empty()
            {
                return Err("Nivel de contornos invalido".into());
            }
            previous_distance = Some(band.distance_mm);
            node_count = node_count
                .checked_add(band.contours.len())
                .ok_or("Recuento fuera de rango")?;
            if node_count > node_limit {
                return Err("Limite de nodos del grafo excedido".into());
            }
            for (index, c) in band.contours.iter().enumerate() {
                check_cancelled(cancelled)?;
                if c.component != family.component
                    || c.level != level
                    || c.index != index
                    || c.points.len() < 3
                {
                    return Err("Identidad de contorno invalida".into());
                }
                vertices = vertices
                    .checked_add(c.points.len())
                    .ok_or("Recuento fuera de rango")?;
                if vertices > vertex_limit {
                    return Err("Limite de vertices del grafo excedido".into());
                }
            }
        }
        let mut nodes = Vec::new();
        nodes
            .try_reserve_exact(node_count)
            .map_err(|e| e.to_string())?;
        let mut edges = Vec::new();
        let mut previous: Vec<LoopRegion> = Vec::new();
        let mut previous_start = 0usize;
        let mut checks_left = limits.pair_checks;
        for (level, band) in family.levels.iter().enumerate() {
            check_cancelled(cancelled)?;
            let start = nodes.len();
            let mut current = Vec::new();
            current
                .try_reserve_exact(band.contours.len())
                .map_err(|e| e.to_string())?;
            for c in &band.contours {
                check_cancelled(cancelled)?;
                let polygon = PolygonSet::from_contour_loop(
                    family.frame,
                    &c.points,
                    vertex_limit,
                    cancelled,
                )?;
                current.push(LoopRegion::new(polygon)?);
                nodes.push(GraphNode {
                    level,
                    index: c.index,
                    kind: c.kind,
                    admissible: c.admissible,
                    parents: 0,
                    children: 0,
                });
            }
            // Solo se conservan los poligonos auxiliares de dos niveles.
            // Orden estable por nivel, indice de origen e indice de destino.
            for (i, a) in previous.iter().enumerate() {
                for (j, b) in current.iter().enumerate() {
                    check_cancelled(cancelled)?;
                    checks_left = checks_left
                        .checked_sub(1)
                        .ok_or("Limite de pares del grafo excedido")?;
                    let from = previous_start + i;
                    let to = start + j;
                    if nodes[from].kind != nodes[to].kind
                        || !a.overlaps(b, vertex_limit, cancelled)?
                    {
                        continue;
                    }
                    if edges.len() >= edge_limit {
                        return Err("Limite de aristas del grafo excedido".into());
                    }
                    edges.try_reserve(1).map_err(|e| e.to_string())?;
                    edges.push(GraphEdge { from, to });
                    nodes[from].children += 1;
                    nodes[to].parents += 1;
                }
            }
            previous = current;
            previous_start = start;
        }
        check_cancelled(cancelled)?;
        Ok(Self {
            component: family.component,
            z: family.z,
            nodes,
            edges,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::super::{
        contours::{Contour, ContourLevel},
        polygons::PolygonFrame,
    };
    use super::*;

    const LIMITS: GraphLimits = GraphLimits {
        nodes: 100,
        edges: 100,
        vertices: 10_000,
        pair_checks: 1000,
    };
    fn make(levels: &[&[(ContourKind, [f64; 4], bool)]]) -> ContourFamily {
        ContourFamily {
            component: 7,
            z: 3.0,
            step_mm: 1.0,
            frame: PolygonFrame::new([0.0; 2]).unwrap(),
            levels: levels
                .iter()
                .enumerate()
                .map(|(level, band)| ContourLevel {
                    distance_mm: level as f64 + 0.001,
                    contours: band
                        .iter()
                        .enumerate()
                        .map(|(index, &(kind, [x0, y0, x1, y1], admissible))| {
                            let mut points = vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
                            if kind == ContourKind::Hole {
                                points.reverse();
                            }
                            Contour {
                                component: 7,
                                level,
                                index,
                                kind,
                                points,
                                admissible,
                            }
                        })
                        .collect(),
                })
                .collect(),
        }
    }

    #[test]
    fn d6_graph_preserves_split_and_unconnected_nodes() {
        use ContourKind::Outer as O;
        let cancel = AtomicBool::new(false);
        let family = make(&[
            &[(O, [0., 0., 10., 10.], true)],
            &[
                (O, [1., 1., 4., 9.], true),
                (O, [6., 1., 9., 9.], false),
                (O, [10., 1., 12., 3.], true),
            ],
            &[(O, [2., 2., 3., 8.], true)],
        ]);
        let g = ContourGraph::build(&family, LIMITS, &cancel).unwrap();
        assert_eq!(g.nodes.len(), 5);
        assert_eq!(
            g.edges,
            vec![
                GraphEdge { from: 0, to: 1 },
                GraphEdge { from: 0, to: 2 },
                GraphEdge { from: 1, to: 4 }
            ]
        );
        assert_eq!(g.nodes[0].children, 2);
        assert_eq!(g.nodes[2].parents, 1);
        assert!(!g.nodes[2].admissible);
        assert_eq!(g.nodes[3].parents, 0); // contacto por borde, no area
        assert_eq!(g.nodes[3].children, 0);
        assert_eq!(g, ContourGraph::build(&family, LIMITS, &cancel).unwrap());
    }

    #[test]
    fn d6_graph_merges_holes_without_cross_kind_edges() {
        use ContourKind::{Hole as H, Outer as O};
        let cancel = AtomicBool::new(false);
        let family = make(&[
            &[
                (O, [0., 0., 20., 20.], true),
                (H, [4., 4., 6., 6.], true),
                (H, [8., 4., 10., 6.], true),
            ],
            &[(O, [1., 1., 19., 19.], true), (H, [3., 3., 11., 7.], true)],
        ]);
        let g = ContourGraph::build(&family, LIMITS, &cancel).unwrap();
        assert_eq!(
            g.edges,
            vec![
                GraphEdge { from: 0, to: 3 },
                GraphEdge { from: 1, to: 4 },
                GraphEdge { from: 2, to: 4 }
            ]
        );
        assert_eq!(g.nodes[4].parents, 2);
        assert_eq!(g.nodes[3].parents, 1);
    }

    #[test]
    fn d6_graph_requires_area_not_just_overlapping_boxes() {
        use ContourKind::Outer as O;
        let cancel = AtomicBool::new(false);
        let mut family = make(&[
            &[(O, [0., 0., 4., 4.], true)],
            &[(O, [0., 0., 4., 4.], true)],
        ]);
        family.levels[0].contours[0].points = vec![[0., 0.], [4., 0.], [0., 4.]];
        family.levels[1].contours[0].points = vec![[4., 4.], [1., 4.], [4., 1.]];
        assert!(
            ContourGraph::build(&family, LIMITS, &cancel)
                .unwrap()
                .edges
                .is_empty()
        );
    }

    #[test]
    fn d6_graph_limits_invalid_identity_and_cancellation() {
        use ContourKind::Outer as O;
        let cancel = AtomicBool::new(false);
        let mut family = make(&[
            &[(O, [0., 0., 10., 10.], true)],
            &[(O, [1., 1., 9., 9.], true)],
        ]);
        for limits in [
            GraphLimits { nodes: 1, ..LIMITS },
            GraphLimits { edges: 0, ..LIMITS },
            GraphLimits {
                vertices: 7,
                ..LIMITS
            },
            GraphLimits {
                pair_checks: 0,
                ..LIMITS
            },
        ] {
            assert!(ContourGraph::build(&family, limits, &cancel).is_err());
        }
        assert!(
            ContourGraph::build(&make(&[]), LIMITS, &cancel)
                .unwrap()
                .nodes
                .is_empty()
        );
        family.levels[1].contours[0].index = 2;
        assert!(ContourGraph::build(&family, LIMITS, &cancel).is_err());
        family.levels[1].contours[0].index = 0;
        cancel.store(true, Ordering::Relaxed);
        assert!(ContourGraph::build(&family, LIMITS, &cancel).is_err());
    }
}
