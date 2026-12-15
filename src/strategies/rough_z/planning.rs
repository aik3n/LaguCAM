//! Orden provisional de pasadas de un nivel. Cada pasada requiere una entrada
//! independiente aun no resuelta. No emite movimientos entre pasadas.

#[cfg(test)]
use super::LevelGeometry;
use super::check_cancel;
use super::material::SweepReport;
#[cfg(test)]
use super::material::{
    LevelMaterial, MaterialAreas, MaterialLimits, MaterialParameters, PathStart,
};
#[cfg(test)]
use super::passes::{PassGraph, PassLimits, PassParameters};
#[cfg(test)]
use std::cmp::Ordering;
use std::sync::atomic::AtomicBool;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PassSense {
    Unidirectional,
    Bidirectional,
}

#[derive(Clone, Copy, Debug)]
pub struct PlanningLimits {
    pub max_intervals: usize,
    /// Total de evaluaciones provisionales (una o dos pasadas).
    pub max_previews: usize,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DirectedPass {
    pub id: [usize; 2],
    pub reverse: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PassMetrics {
    pub removed_estimate_mm2: f64,
    pub entry_estimate_mm2: f64,
    pub peak_load_ratio: f64,
    pub above_target_mm: f64,
    pub length_mm: f64,
    // Histéresis del laboratorio, para los dos estados de avance iniciales.
    pub(super) slow_mm: [f64; 2],
    pub(super) reduced_after: [bool; 2],
    pub(super) high_mm: f64,
}

#[cfg(test)]
#[derive(Debug, PartialEq)]
pub struct PlannedPass {
    pub pass: DirectedPass,
    pub points: [[f64; 2]; 2],
    pub metrics: PassMetrics,
    /// Solo indica vecindad en el grafo; no autoriza un enlace.
    pub adjacent_to_previous: bool,
    /// Prediccion local, no obliga a ejecutar la siguiente pasada.
    pub anticipated: Option<DirectedPass>,
}

#[cfg(test)]
#[derive(Debug, PartialEq)]
pub struct ProvisionalPlan {
    /// Todas las pasadas requieren resolver el acceso. No concatenar puntos.
    pub passes: Vec<PlannedPass>,
    pub initial_material: MaterialAreas,
    pub hypothetical_remaining: MaterialAreas,
    pub initial_transit_intervals: usize,
    pub uncertified_intervals: usize,
    pub previews: usize,
}

#[cfg(test)]
fn push<T>(v: &mut Vec<T>, item: T) -> Result<(), String> {
    v.try_reserve(1)
        .map_err(|_| "Memoria insuficiente para plan de pasadas".to_string())?;
    v.push(item);
    Ok(())
}

#[cfg(test)]
struct Node {
    id: [usize; 2],
    points: [[f64; 2]; 2],
    pending: bool,
    neighbors: Vec<usize>,
}

#[cfg(test)]
impl Node {
    fn directed(&self, reverse: bool) -> DirectedPass {
        DirectedPass {
            id: self.id,
            reverse,
        }
    }

    fn points(&self, reverse: bool) -> [[f64; 2]; 2] {
        if reverse {
            [self.points[1], self.points[0]]
        } else {
            self.points
        }
    }
}

#[cfg(test)]
fn nodes(
    graph: &PassGraph,
    limits: PlanningLimits,
    cancel: &AtomicBool,
) -> Result<Vec<Node>, String> {
    let mut result = Vec::new();
    let mut offsets = Vec::new();
    for (row_index, row) in graph.rows.iter().enumerate() {
        check_cancel(cancel)?;
        push(&mut offsets, result.len())?;
        for (index, interval) in row.intervals.iter().enumerate() {
            check_cancel(cancel)?;
            if result.len() >= limits.max_intervals {
                return Err("Presupuesto de intervalos de planificacion agotado".into());
            }
            let [lo, hi] = interval.along_mm;
            if !(lo.is_finite()
                && hi.is_finite()
                && lo < hi
                && (hi - lo).is_finite()
                && row.across_mm.is_finite())
            {
                return Err("Intervalo de planificacion invalido".into());
            }
            push(
                &mut result,
                Node {
                    id: [row_index, index],
                    points: [
                        graph.axis.point(lo, row.across_mm),
                        graph.axis.point(hi, row.across_mm),
                    ],
                    pending: interval.possible_cut,
                    neighbors: Vec::new(),
                },
            )?;
        }
    }
    let index = |id: [usize; 2]| -> Result<usize, String> {
        let row = graph.rows.get(id[0]).ok_or("Fila de arista invalida")?;
        if id[1] >= row.intervals.len() {
            return Err("Intervalo de arista invalido".into());
        }
        Ok(offsets[id[0]] + id[1])
    };
    for edge in &graph.edges {
        check_cancel(cancel)?;
        let a = index(edge.from)?;
        let b = index(edge.to)?;
        if edge.from[0].checked_add(1) != Some(edge.to[0]) {
            return Err("Arista de planificacion invalida".into());
        }
        if result[a].pending && result[b].pending {
            push(&mut result[a].neighbors, b)?;
            push(&mut result[b].neighbors, a)?;
        }
    }
    Ok(result)
}

#[cfg(test)]
trait Material {
    fn areas(&self) -> MaterialAreas;
    fn preview(
        &mut self,
        first: [[f64; 2]; 2],
        second: Option<[[f64; 2]; 2]>,
        cancel: &AtomicBool,
    ) -> Result<SweepReport, String>;
    fn commit(&mut self, points: [[f64; 2]; 2], cancel: &AtomicBool)
    -> Result<SweepReport, String>;
}

#[cfg(test)]
impl Material for LevelMaterial<'_, '_> {
    fn areas(&self) -> MaterialAreas {
        LevelMaterial::areas(self)
    }

    fn preview(
        &mut self,
        first: [[f64; 2]; 2],
        second: Option<[[f64; 2]; 2]>,
        cancel: &AtomicBool,
    ) -> Result<SweepReport, String> {
        match second {
            Some(second) => self.preview_independent_pair(first, second, cancel),
            None => self.preview_path(&first, PathStart::AssumeEntry, cancel),
        }
    }

    fn commit(
        &mut self,
        points: [[f64; 2]; 2],
        cancel: &AtomicBool,
    ) -> Result<SweepReport, String> {
        self.commit_path(&points, PathStart::AssumeEntry, cancel)
    }
}

// Misma histeresis para seleccionar candidatos y emitir avances efectivos.
pub(super) fn reduced_state(previous: bool, target: f64, load: f64) -> bool {
    if load > target + 0.05 {
        true
    } else if load <= target {
        false
    } else {
        previous
    }
}

pub(super) fn metrics(
    report: &SweepReport,
    target: f64,
    cancel: &AtomicBool,
) -> Result<PassMetrics, String> {
    let mut m = PassMetrics {
        removed_estimate_mm2: report.removed_estimate_mm2,
        entry_estimate_mm2: report.entry_estimate_mm2,
        peak_load_ratio: 0.0,
        above_target_mm: 0.0,
        length_mm: 0.0,
        slow_mm: [0.0; 2],
        reduced_after: [false, true],
        high_mm: 0.0,
    };
    for s in &report.samples {
        check_cancel(cancel)?;
        if !s.length_mm.is_finite()
            || s.length_mm <= 0.0
            || !s.load_ratio.is_finite()
            || s.load_ratio < 0.0
        {
            return Err("Muestra de carga invalida".into());
        }
        m.length_mm += s.length_mm;
        m.peak_load_ratio = m.peak_load_ratio.max(s.load_ratio);
        if s.load_ratio > target {
            m.above_target_mm += s.length_mm;
        }
        if s.load_ratio > 0.95 {
            m.high_mm += s.length_mm;
        }
        for k in 0..2 {
            m.reduced_after[k] = reduced_state(m.reduced_after[k], target, s.load_ratio);
            if m.reduced_after[k] {
                m.slow_mm[k] += s.length_mm;
            }
        }
    }
    if ![
        m.removed_estimate_mm2,
        m.entry_estimate_mm2,
        m.length_mm,
        m.above_target_mm,
        m.slow_mm[0],
        m.slow_mm[1],
        m.high_mm,
    ]
    .into_iter()
    .all(|v| v.is_finite() && v >= 0.0)
    {
        return Err("Metricas de planificacion invalidas".into());
    }
    Ok(m)
}

#[cfg(test)]
fn distance(a: [f64; 2], b: [f64; 2]) -> Result<f64, String> {
    let d = (a[0] - b[0]).hypot(a[1] - b[1]);
    if d.is_finite() {
        Ok(d)
    } else {
        Err("Distancia de planificacion fuera de rango".into())
    }
}

#[cfg(test)]
struct Choice {
    node: usize,
    reverse: bool,
    next: Option<DirectedPass>,
    metrics: PassMetrics,
    gap: f64,
    adjacent: bool,
}

#[cfg(test)]
impl Choice {
    fn compare(&self, other: &Self) -> Ordering {
        // Primero retirada prevista en el horizonte local, despues carga,
        // vecindad y distancia hipotetica. No tratar distancia como enlace.
        other
            .metrics
            .removed_estimate_mm2
            .total_cmp(&self.metrics.removed_estimate_mm2)
            .then_with(|| {
                self.metrics
                    .above_target_mm
                    .total_cmp(&other.metrics.above_target_mm)
            })
            .then_with(|| {
                self.metrics
                    .peak_load_ratio
                    .total_cmp(&other.metrics.peak_load_ratio)
            })
            .then_with(|| other.adjacent.cmp(&self.adjacent))
            .then_with(|| self.gap.total_cmp(&other.gap))
            .then_with(|| self.node.cmp(&other.node))
            .then_with(|| self.reverse.cmp(&other.reverse))
    }
}

#[cfg(test)]
fn evaluate_choice(
    material: &mut impl Material,
    nodes: &[Node],
    current: usize,
    reverse: bool,
    next: Option<(usize, bool)>,
    previous: Option<(usize, [f64; 2])>,
    target: f64,
    limits: PlanningLimits,
    previews: &mut usize,
    cancel: &AtomicBool,
) -> Result<Choice, String> {
    check_cancel(cancel)?;
    if *previews >= limits.max_previews {
        return Err("Presupuesto de anticipaciones agotado".into());
    }
    *previews += 1;
    let first = nodes[current].points(reverse);
    let second = next.map(|(i, r)| nodes[i].points(r));
    let report = material.preview(first, second, cancel)?;
    let mut gap = if let Some((_, end)) = previous {
        distance(end, first[0])?
    } else {
        0.0
    };
    if let Some(second) = second {
        gap += distance(first[1], second[0])?;
    }
    if !gap.is_finite() {
        return Err("Distancia de anticipacion fuera de rango".into());
    }
    Ok(Choice {
        node: current,
        reverse,
        next: next.map(|(i, r)| nodes[i].directed(r)),
        metrics: metrics(&report, target, cancel)?,
        gap,
        adjacent: previous.is_some_and(|(i, _)| nodes[i].neighbors.contains(&current)),
    })
}

#[cfg(test)]
fn consider(best: &mut Option<Choice>, choice: Choice) {
    if best.as_ref().is_none_or(|b| choice.compare(b).is_lt()) {
        *best = Some(choice);
    }
}

#[cfg(test)]
fn plan_graph(
    graph: &PassGraph,
    sense: PassSense,
    target: f64,
    limits: PlanningLimits,
    material: &mut impl Material,
    cancel: &AtomicBool,
) -> Result<ProvisionalPlan, String> {
    check_cancel(cancel)?;
    if !target.is_finite()
        || target <= 0.0
        || target > 1.0
        || limits.max_intervals == 0
        || limits.max_previews == 0
    {
        return Err("Parametros o presupuesto de planificacion invalidos".into());
    }
    let mut nodes = nodes(graph, limits, cancel)?;
    let initial_transit_intervals = nodes.iter().filter(|n| !n.pending).count();
    let mut uncertified_intervals = 0_usize;
    for row in &graph.rows {
        check_cancel(cancel)?;
        uncertified_intervals = uncertified_intervals
            .checked_add(row.uncertified.len())
            .ok_or("Contador de intervalos fuera de rango")?;
    }
    let initial_material = material.areas();
    let mut plan = ProvisionalPlan {
        passes: Vec::new(),
        initial_material,
        hypothetical_remaining: initial_material,
        initial_transit_intervals,
        uncertified_intervals,
        previews: 0,
    };
    let directions: &[bool] = match sense {
        PassSense::Unidirectional => &[false],
        PassSense::Bidirectional => &[false, true],
    };
    let mut first_pending = 0;
    let mut previous: Option<(usize, [f64; 2])> = None;
    loop {
        check_cancel(cancel)?;
        while first_pending < nodes.len() && !nodes[first_pending].pending {
            check_cancel(cancel)?;
            first_pending += 1;
        }
        if first_pending == nodes.len() {
            break;
        }
        // Siempre queda una semilla global para no perder componentes. Las
        // otras alternativas son vecinos del ultimo intervalo confirmado.
        let mut candidates = Vec::new();
        push(&mut candidates, first_pending)?;
        if let Some((i, _)) = previous {
            for &j in &nodes[i].neighbors {
                check_cancel(cancel)?;
                if j != first_pending && nodes[j].pending {
                    push(&mut candidates, j)?;
                }
            }
        }
        let mut best = None;
        for i in candidates {
            for &reverse in directions {
                let mut has_next = false;
                for &j in &nodes[i].neighbors {
                    check_cancel(cancel)?;
                    if !nodes[j].pending {
                        continue;
                    }
                    has_next = true;
                    for &next_reverse in directions {
                        consider(
                            &mut best,
                            evaluate_choice(
                                material,
                                &nodes,
                                i,
                                reverse,
                                Some((j, next_reverse)),
                                previous,
                                target,
                                limits,
                                &mut plan.previews,
                                cancel,
                            )?,
                        );
                    }
                }
                if !has_next {
                    consider(
                        &mut best,
                        evaluate_choice(
                            material,
                            &nodes,
                            i,
                            reverse,
                            None,
                            previous,
                            target,
                            limits,
                            &mut plan.previews,
                            cancel,
                        )?,
                    );
                }
            }
        }
        let choice = best.ok_or("Sin alternativa de pasada")?;
        let points = nodes[choice.node].points(choice.reverse);
        // El estado es privado de este plan y se descarta entero en caso de
        // error. Solo se confirma la primera pasada, nunca la anticipacion.
        let report = material.commit(points, cancel)?;
        let step = PlannedPass {
            pass: nodes[choice.node].directed(choice.reverse),
            points,
            metrics: metrics(&report, target, cancel)?,
            adjacent_to_previous: choice.adjacent,
            anticipated: choice.next,
        };
        push(&mut plan.passes, step)?;
        nodes[choice.node].pending = false;
        previous = Some((choice.node, points[1]));
    }
    check_cancel(cancel)?;
    plan.hypothetical_remaining = material.areas();
    Ok(plan)
}

#[cfg(test)]
impl LevelGeometry<'_> {
    /// Construye grafo y material local del mismo nivel; no acepta un grafo
    /// ajeno. Las entradas independientes son hipotesis, no movimientos XYZ.
    pub fn plan_passes(
        &mut self,
        pass_params: PassParameters,
        pass_limits: PassLimits,
        material_params: MaterialParameters,
        material_limits: MaterialLimits,
        sense: PassSense,
        planning_limits: PlanningLimits,
        cancel: &AtomicBool,
    ) -> Result<ProvisionalPlan, String> {
        let graph = self.build_pass_graph(pass_params, pass_limits, cancel)?;
        let mut material = self.level_material(material_params, material_limits, cancel)?;
        plan_graph(
            &graph,
            sense,
            pass_params.max_step_percent / 100.0,
            planning_limits,
            &mut material,
            cancel,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::super::material::LoadSample;
    use super::super::passes::{PassAxis, PassEdge, PassInterval, PassRow};
    use super::*;
    use std::sync::atomic::Ordering as AtomicOrdering;

    fn graph(axis: PassAxis) -> PassGraph {
        let interval = |lo, hi, possible_cut| PassInterval {
            along_mm: [lo, hi],
            possible_cut,
        };
        PassGraph {
            axis,
            pitch_mm: Some(1.0),
            rows: vec![
                PassRow {
                    across_mm: 0.0,
                    intervals: vec![interval(0.0, 10.0, true)],
                    uncertified: vec![],
                },
                PassRow {
                    across_mm: 1.0,
                    intervals: vec![interval(0.0, 4.0, true), interval(6.0, 10.0, true)],
                    uncertified: vec![[4.0, 6.0]],
                },
                PassRow {
                    across_mm: 2.0,
                    intervals: vec![interval(0.0, 10.0, false)],
                    uncertified: vec![],
                },
                PassRow {
                    across_mm: 3.0,
                    intervals: vec![interval(0.0, 10.0, true)],
                    uncertified: vec![],
                },
            ],
            edges: vec![
                PassEdge {
                    from: [0, 0],
                    to: [1, 0],
                    overlap_mm: [0.0, 4.0],
                },
                PassEdge {
                    from: [0, 0],
                    to: [1, 1],
                    overlap_mm: [6.0, 10.0],
                },
            ],
            queries: 0,
        }
    }

    #[derive(Default)]
    struct Oracle {
        committed: Vec<[[f64; 2]; 2]>,
        paired: usize,
        cancel_preview: bool,
    }

    fn report(area: f64, load: f64) -> SweepReport {
        SweepReport {
            entry_estimate_mm2: 0.0,
            samples: vec![LoadSample {
                points_mm: [[0.0, 0.0], [1.0, 0.0]],
                length_mm: 1.0,
                removed_estimate_mm2: area,
                load_ratio: load,
            }],
            removed_estimate_mm2: area,
            remaining_estimate_mm2: 100.0 - area,
            remaining_possible_mm2: 100.0,
            geometry_queries: 1,
            cell_visits: 1,
        }
    }

    impl Material for Oracle {
        fn areas(&self) -> MaterialAreas {
            MaterialAreas {
                estimate_mm2: 100.0 - self.committed.len() as f64,
                possible_mm2: 100.0,
            }
        }
        fn preview(
            &mut self,
            first: [[f64; 2]; 2],
            second: Option<[[f64; 2]; 2]>,
            cancel: &AtomicBool,
        ) -> Result<SweepReport, String> {
            if self.cancel_preview {
                cancel.store(true, AtomicOrdering::Relaxed);
            }
            check_cancel(cancel)?;
            if let Some(s) = second {
                self.paired += 1;
                // Preferir rama derecha, y dentro de ella la direccion que
                // empieza cerca del final de la primera pasada.
                let area = if s[0][0] >= 6.0 { 20.0 } else { 10.0 };
                let load = if first[1][0] == 10.0 && s[0][0] == 10.0 {
                    0.2
                } else {
                    0.8
                };
                Ok(report(area, load))
            } else {
                Ok(report(0.0, 0.0))
            }
        }
        fn commit(&mut self, p: [[f64; 2]; 2], _: &AtomicBool) -> Result<SweepReport, String> {
            self.committed.push(p);
            Ok(report(1.0, 0.0))
        }
    }

    fn limits() -> PlanningLimits {
        PlanningLimits {
            max_intervals: 100,
            max_previews: 1000,
        }
    }

    #[test]
    fn rough_z_planning_lab_load_hysteresis() {
        let cancel = AtomicBool::new(false);
        let report = SweepReport {
            entry_estimate_mm2: 0.0,
            samples: [0.42, 0.46, 0.43, 0.40, 0.96]
                .into_iter()
                .map(|load_ratio| super::super::material::LoadSample {
                    points_mm: [[0.0, 0.0], [1.0, 0.0]],
                    length_mm: 1.0,
                    removed_estimate_mm2: load_ratio * 6.0,
                    load_ratio,
                })
                .collect(),
            removed_estimate_mm2: 16.02,
            remaining_estimate_mm2: 0.0,
            remaining_possible_mm2: 0.0,
            geometry_queries: 0,
            cell_visits: 0,
        };
        let m = metrics(&report, 0.4, &cancel).unwrap();
        assert_eq!(m.slow_mm, [3.0, 4.0]);
        assert_eq!(m.reduced_after, [true, true]);
        assert_eq!(m.high_mm, 1.0);
        assert_eq!(m.above_target_mm, 4.0);
    }

    #[test]
    fn rough_z_planning_anticipates_branch_and_reverse_without_committing_prediction() {
        let cancel = AtomicBool::new(false);
        let mut oracle = Oracle::default();
        let plan = plan_graph(
            &graph(PassAxis::X),
            PassSense::Bidirectional,
            0.5,
            limits(),
            &mut oracle,
            &cancel,
        )
        .unwrap();
        assert_eq!(
            plan.passes[0].pass,
            DirectedPass {
                id: [0, 0],
                reverse: false
            }
        );
        assert_eq!(
            plan.passes[0].anticipated,
            Some(DirectedPass {
                id: [1, 1],
                reverse: true
            })
        );
        assert!(oracle.paired > 0);
        assert_eq!(oracle.committed.len(), 4);
        assert_eq!(plan.passes.len(), 4);
        assert_eq!(plan.initial_transit_intervals, 1);
        assert_eq!(plan.uncertified_intervals, 1);
        assert_eq!(plan.hypothetical_remaining.estimate_mm2, 96.0);
        assert_eq!(plan.passes[0].metrics.removed_estimate_mm2, 1.0);
        let mut ids: Vec<_> = plan.passes.iter().map(|p| p.pass.id).collect();
        ids.sort_unstable();
        assert_eq!(ids, vec![[0, 0], [1, 0], [1, 1], [3, 0]]);
        let mut again = Oracle::default();
        assert_eq!(
            plan,
            plan_graph(
                &graph(PassAxis::X),
                PassSense::Bidirectional,
                0.5,
                limits(),
                &mut again,
                &cancel
            )
            .unwrap()
        );
    }

    #[test]
    fn rough_z_planning_unidirectional_y_and_disconnected_components() {
        let cancel = AtomicBool::new(false);
        let mut oracle = Oracle::default();
        let plan = plan_graph(
            &graph(PassAxis::Y),
            PassSense::Unidirectional,
            0.5,
            limits(),
            &mut oracle,
            &cancel,
        )
        .unwrap();
        assert_eq!(plan.passes.len(), 4);
        for p in &plan.passes {
            assert!(!p.pass.reverse);
            assert_eq!(p.points[0][0], p.points[1][0]);
            assert!(p.points[0][1] < p.points[1][1]);
            if p.pass.id == [3, 0] {
                assert!(!p.adjacent_to_previous);
            }
        }
    }

    #[test]
    fn rough_z_planning_limits_cancel_and_empty() {
        let cancel = AtomicBool::new(false);
        let mut oracle = Oracle::default();
        let g = graph(PassAxis::X);
        for l in [
            PlanningLimits {
                max_intervals: 1,
                ..limits()
            },
            PlanningLimits {
                max_previews: 1,
                ..limits()
            },
        ] {
            assert!(
                plan_graph(&g, PassSense::Bidirectional, 0.5, l, &mut oracle, &cancel).is_err()
            );
            assert!(oracle.committed.is_empty());
        }
        oracle.cancel_preview = true;
        assert!(
            plan_graph(
                &g,
                PassSense::Bidirectional,
                0.5,
                limits(),
                &mut oracle,
                &cancel
            )
            .is_err()
        );
        assert!(oracle.committed.is_empty());
        cancel.store(false, AtomicOrdering::Relaxed);
        oracle.cancel_preview = false;
        let empty = PassGraph {
            rows: vec![],
            edges: vec![],
            ..g
        };
        let plan = plan_graph(
            &empty,
            PassSense::Bidirectional,
            0.5,
            limits(),
            &mut oracle,
            &cancel,
        )
        .unwrap();
        assert!(plan.passes.is_empty());
        assert_eq!(plan.previews, 0);
    }
}
