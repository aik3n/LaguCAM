//! Mediciones de la trayectoria neutral antes del postprocesado.
use cam_libre_visor::toolpath_links::{PlannedMoveKind as K, PlannedToolpath};
use std::sync::atomic::{AtomicBool, Ordering};
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Metrics {
    seconds: f64,
    lengths: [f64; 5],
    moves: usize,
    retracts: usize,
    stops: usize,
    fixed_minutes: f64,
    nominal_mm: f64,
}
impl Metrics {
    pub fn measure(path: &PlannedToolpath, seconds: f64, cancel: &AtomicBool) -> Option<Self> {
        let mut s = Self {
            seconds,
            ..Self::default()
        };
        for m in &path.moves {
            if s.moves % 4096 == 0 && cancel.load(Ordering::Relaxed) {
                return None;
            }
            let length = (0..3)
                .map(|i| (m.to[i] - m.from[i]).powi(2))
                .sum::<f64>()
                .sqrt();
            let bucket = match m.kind {
                K::Cutting => 0,
                K::Approach => 1,
                K::Retract => 2,
                K::ControlledTraverse => 3,
                K::RapidTraverse => 4,
            };
            s.moves += 1;
            s.retracts += usize::from(bucket == 2);
            s.stops += usize::from(m.stop_after);
            s.lengths[bucket] += length;
            if bucket != 4 {
                if let Some(f) = m.feed_mm_min {
                    s.fixed_minutes += length / f
                } else {
                    s.nominal_mm += length
                }
            }
        }
        Some(s)
    }
    fn minutes(&self, feed: Option<f64>) -> Option<f64> {
        let t = self.fixed_minutes
            + if self.nominal_mm == 0. {
                0.
            } else {
                self.nominal_mm / feed.filter(|v| *v > 0.)?
            };
        (t.is_finite() && t >= 0.).then_some(t)
    }
    pub fn summary(&self, feed: Option<f64>, grid: Option<f64>) -> String {
        let engine = grid.map_or_else(
            || "BVH / continuo".to_owned(),
            |h| format!("Z-grid · {h} mm"),
        );
        let [cut, approach, retract, transfer, rapid] = self.lengths;
        let length = self.lengths.iter().sum::<f64>();
        let duration = self.minutes(feed).map_or_else(
            || "Sin avance válido".to_owned(),
            |m| {
                let t = (60. * m).round() as u64;
                format!("{} h {:02} min {:02} s", t / 3600, t / 60 % 60, t % 60)
            },
        );
        let f = feed.map_or_else(|| "—".into(), |v| format!("{v} mm/min"));
        format!(
            "{engine}    ·    Cálculo {:.2} s    ·    F nominal {f}\nLongitud total   {length:.1} mm\nTiempo teórico a avance programado   {duration}\n\nCorte   {cut:.1} mm    ·    Aproximación   {approach:.1} mm\nRetirada   {retract:.1} mm    ·    Traslado controlado   {transfer:.1} mm\nRápidos   {rapid:.1} mm\n{} movimientos    ·    {} retiradas    ·    {} paradas solicitadas\n\nEstimación CAM sin rápidos, aceleraciones ni pausas.\nLas categorías describen movimientos, no el contacto real.",
            self.seconds, self.moves, self.retracts, self.stops
        )
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use cam_libre_visor::toolpath_links::PlannedMove;
    #[test]
    fn separates_rapid_and_recomputes_nominal_feed() {
        let moves = [
            K::Cutting,
            K::Approach,
            K::Retract,
            K::ControlledTraverse,
            K::RapidTraverse,
        ]
        .into_iter()
        .enumerate()
        .map(|(i, kind)| PlannedMove {
            from: [0.; 3],
            to: [3., 0., 4.],
            kind,
            pass_index: 0,
            feed_mm_min: (i == 1).then_some(5.),
            stop_after: i == 2,
        })
        .collect();
        let path = PlannedToolpath {
            moves,
            reference_z: 0.,
            approach_z: 5.,
            clearance_z: 10.,
        };
        let m = Metrics::measure(&path, 0.2, &AtomicBool::new(false)).unwrap();
        assert_eq!(m.lengths, [5.; 5]);
        assert_eq!((m.moves, m.stops, m.retracts), (5, 1, 1));
        assert_eq!(m.minutes(None), None);
        assert_eq!(m.minutes(Some(15.)), Some(2.));
        assert_eq!(m.minutes(Some(30.)), Some(1.5));
        assert!(Metrics::measure(&path, 0., &AtomicBool::new(true)).is_none());
    }
}
