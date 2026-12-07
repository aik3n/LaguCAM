//! Metricas geometricas de trayectorias neutrales para pruebas y benchmarks.
//! No estiman tiempo de maquina, colisiones ni retirada efectiva de material.
use cam_libre_visor::toolpath_links::{PlannedMove, PlannedMoveKind as K, PlannedToolpath};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct MotionMetrics {
    pub(super) count: usize,
    pub(super) distance_mm: f64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct PathMetrics {
    pub(super) cutting: MotionMetrics,
    pub(super) rapid: MotionMetrics,
    pub(super) approach: MotionMetrics,
    pub(super) retract: MotionMetrics,
    // Solo cambios de pass_index entre segmentos de corte. No implica que
    // cada grupo sea una pasada fisica diferente o retire material.
    pub(super) cutting_groups: usize,
    // Inversion inmediata y exacta dentro del mismo pass_index, sin incluir
    // el primer recorrido. No mide todos los solapes ni el corte en vacio.
    pub(super) reverse_cut: MotionMetrics,
}

impl MotionMetrics {
    fn add(&mut self, distance: f64) {
        self.count += 1;
        self.distance_mm += distance;
    }
}

impl PathMetrics {
    pub(super) fn measure(path: &PlannedToolpath) -> Self {
        let mut result = Self::default();
        let mut previous: Option<&PlannedMove> = None;
        let mut last_cut_pass = None;
        for movement in &path.moves {
            let [dx, dy, dz]: [f64; 3] = std::array::from_fn(|i| movement.to[i] - movement.from[i]);
            let distance = dx.hypot(dy).hypot(dz);
            assert!(distance.is_finite(), "Movimiento no finito: {movement:?}");
            match movement.kind {
                K::Cutting => {
                    result.cutting.add(distance);
                    if last_cut_pass != Some(movement.pass_index) {
                        result.cutting_groups += 1;
                        last_cut_pass = Some(movement.pass_index);
                    }
                    if distance > 0.0
                        && previous.is_some_and(|p| {
                            p.kind == K::Cutting
                                && p.pass_index == movement.pass_index
                                && p.from == movement.to
                                && p.to == movement.from
                        })
                    {
                        result.reverse_cut.add(distance);
                    }
                }
                K::RapidTraverse => result.rapid.add(distance),
                K::Approach => result.approach.add(distance),
                K::Retract => result.retract.add(distance),
            }
            previous = Some(movement);
        }
        result
    }

    pub(super) fn segment_count(self) -> usize {
        self.cutting.count + self.rapid.count + self.approach.count + self.retract.count
    }

    pub(super) fn non_cutting_mm(self) -> f64 {
        self.rapid.distance_mm + self.approach.distance_mm + self.retract.distance_mm
    }

    pub(super) fn total_mm(self) -> f64 {
        self.cutting.distance_mm + self.non_cutting_mm()
    }

    pub(super) fn non_cutting_fraction(self) -> f64 {
        let total = self.total_mm();
        if total > 0.0 {
            self.non_cutting_mm() / total
        } else {
            0.0
        }
    }

    pub(super) fn full_text(self) -> String {
        format!(
            "segments={} total_mm={:.6} cutting_segments={} cutting_mm={:.6} rapid_segments={} rapid_mm={:.6} approach_segments={} approach_mm={:.6} retract_segments={} retract_mm={:.6} non_cutting_mm={:.6} non_cutting_fraction={:.6} cutting_groups={} reverse_cut_segments={} reverse_cut_mm={:.6}",
            self.segment_count(),
            self.total_mm(),
            self.cutting.count,
            self.cutting.distance_mm,
            self.rapid.count,
            self.rapid.distance_mm,
            self.approach.count,
            self.approach.distance_mm,
            self.retract.count,
            self.retract.distance_mm,
            self.non_cutting_mm(),
            self.non_cutting_fraction(),
            self.cutting_groups,
            self.reverse_cut.count,
            self.reverse_cut.distance_mm,
        )
    }
}

#[test]
fn metrics_count_lengths_and_immediate_reverse_without_double_counting_total() {
    let m = |kind, from, to, pass_index| PlannedMove {
        kind,
        from,
        to,
        pass_index,
        feed_mm_min: None,
    };
    let a = [0.0, 0.0, 12.0];
    let b = [0.0, 0.0, 8.0];
    let c = [3.0, 4.0, 8.0];
    let d = [0.0, 0.0, 14.0];
    let e = [6.0, 8.0, 14.0];
    let f = [6.0, 8.0, 2.0];
    let g = [9.0, 12.0, 14.0];
    let path = PlannedToolpath {
        moves: vec![
            m(K::Approach, a, b, 0),
            m(K::Cutting, b, c, 0),
            m(K::Cutting, c, b, 0),
            m(K::Retract, b, d, 0),
            m(K::RapidTraverse, d, e, 1),
            m(K::Approach, e, f, 1),
            m(K::Cutting, f, g, 1), // longitud 3D: sqrt(3^2+4^2+12^2)=13
        ],
        ..Default::default()
    };
    let metrics = PathMetrics::measure(&path);
    assert_eq!(metrics.segment_count(), 7);
    assert_eq!(
        metrics.cutting,
        MotionMetrics {
            count: 3,
            distance_mm: 23.0
        }
    );
    assert_eq!(
        metrics.rapid,
        MotionMetrics {
            count: 1,
            distance_mm: 10.0
        }
    );
    assert_eq!(
        metrics.approach,
        MotionMetrics {
            count: 2,
            distance_mm: 16.0
        }
    );
    assert_eq!(
        metrics.retract,
        MotionMetrics {
            count: 1,
            distance_mm: 6.0
        }
    );
    assert_eq!(metrics.cutting_groups, 2);
    assert_eq!(
        metrics.reverse_cut,
        MotionMetrics {
            count: 1,
            distance_mm: 5.0
        }
    );
    assert_eq!(metrics.non_cutting_mm(), 32.0);
    assert_eq!(metrics.total_mm(), 55.0);
    assert_eq!(metrics.non_cutting_fraction(), 32.0 / 55.0);
    assert!(metrics.full_text().contains("reverse_cut_mm=5.000000"));
}

#[test]
fn empty_metrics_are_zero_and_reverse_requires_same_pass_and_adjacent_cut() {
    let empty = PathMetrics::measure(&PlannedToolpath::default());
    assert_eq!(empty, PathMetrics::default());
    assert_eq!(empty.non_cutting_fraction(), 0.0);
    let a = [0.0, 0.0, 6.0];
    let b = [3.0, 0.0, 6.0];
    let m = |kind, from, to, pass_index| PlannedMove {
        kind,
        from,
        to,
        pass_index,
        feed_mm_min: None,
    };
    let path = PlannedToolpath {
        moves: vec![
            m(K::Cutting, a, b, 0),
            m(K::Cutting, b, a, 1),
            m(K::RapidTraverse, a, a, 1),
            m(K::Cutting, a, b, 1),
            m(K::Cutting, b, b, 1),
        ],
        ..Default::default()
    };
    let metrics = PathMetrics::measure(&path);
    assert_eq!(metrics.reverse_cut, MotionMetrics::default());
    assert_eq!(metrics.cutting_groups, 2);
    assert_eq!(metrics.total_mm(), 9.0);
    assert_eq!(metrics.segment_count(), 5);
}
