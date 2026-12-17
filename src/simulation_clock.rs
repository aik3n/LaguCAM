//! NC playback clock and shared timeline, independent of graphical frames.
use std::{sync::Arc, time::Instant};

/// Vista de solo lectura de un vector compartido. Los rangos son absolutos
/// respecto al buffer, no respecto a la seleccion anterior.
#[derive(Clone, Debug)]
pub(crate) struct SharedSlice<T> {
    pub(crate) data: Arc<Vec<T>>,
    pub(crate) range: std::ops::Range<usize>,
}

impl<T> SharedSlice<T> {
    pub(crate) fn new(data: Vec<T>) -> Self {
        let range = 0..data.len();
        Self {
            data: Arc::new(data),
            range,
        }
    }

    pub(crate) fn view(&self, range: std::ops::Range<usize>) -> Result<Self, String> {
        if range.start > range.end || range.end > self.data.len() {
            return Err("Rango de reproduccion NC invalido".into());
        }
        Ok(Self {
            data: Arc::clone(&self.data),
            range,
        })
    }

    pub(crate) fn capacity(&self) -> usize {
        self.data.capacity()
    }
}

impl<T> std::ops::Deref for SharedSlice<T> {
    type Target = [T];
    fn deref(&self) -> &Self::Target {
        &self.data[self.range.clone()]
    }
}

/// Una tabla cronologica por programa NC compartido. Cada vista tiene su cero.
/// Se conserva f64; el tiempo es una estimacion, no una consigna de maquina.
#[derive(Clone, Debug)]
pub(crate) struct MotionTimeline {
    pub(crate) cumulative_secs: SharedSlice<f64>,
}

impl MotionTimeline {
    pub(crate) fn view(&self, range: std::ops::Range<usize>) -> Result<Self, String> {
        if range.start > range.end {
            return Err("Rango de tiempo NC invalido".into());
        }
        let end = range
            .end
            .checked_add(1)
            .ok_or("Rango de tiempo NC invalido")?;
        Ok(Self {
            cumulative_secs: self.cumulative_secs.view(range.start..end)?,
        })
    }

    pub(crate) fn total(&self) -> f64 {
        self.cumulative_secs.last().copied().unwrap_or(0.0) - self.cumulative_secs[0]
    }

    pub(crate) fn seconds_at(&self, playhead: f64) -> f64 {
        let n = self.cumulative_secs.len() - 1;
        if n == 0 || playhead <= 0.0 {
            return 0.0;
        }
        if playhead >= n as f64 {
            return self.total();
        }
        let i = playhead.floor() as usize;
        let fraction = playhead - i as f64;
        let start = self.cumulative_secs[i] - self.cumulative_secs[0];
        start + (self.cumulative_secs[i + 1] - self.cumulative_secs[i]) * fraction
    }

    pub(crate) fn playhead_at(&self, seconds: f64) -> f64 {
        let n = self.cumulative_secs.len() - 1;
        if n == 0 || seconds <= 0.0 {
            return 0.0;
        }
        if seconds >= self.total() {
            return n as f64;
        }
        let base = self.cumulative_secs[0];
        let i = self
            .cumulative_secs
            .partition_point(|value| *value - base <= seconds)
            .saturating_sub(1)
            .min(n - 1);
        let duration = self.cumulative_secs[i + 1] - self.cumulative_secs[i];
        if duration <= 0.0 {
            return i as f64;
        }
        i as f64 + ((seconds - (self.cumulative_secs[i] - base)) / duration).clamp(0.0, 1.0)
    }
}

pub(crate) fn next_tick(
    playhead: f64,
    elapsed_secs: f64,
    speed_factor: f64,
    timeline: &MotionTimeline,
) -> f64 {
    // Evitar saltos tras una pausa del proceso o del sistema operativo.
    let delta = elapsed_secs.clamp(0.0, 0.1) * speed_factor;
    let next_seconds = (timeline.seconds_at(playhead) + delta).min(timeline.total());
    timeline.playhead_at(next_seconds)
}

#[derive(Clone, Default)]
pub(crate) struct ProgramStops {
    pub(crate) next: usize,
    pub(crate) paused_line: Option<usize>,
}

impl ProgramStops {
    pub(crate) fn seek(&mut self, stops: &[(usize, usize)], target: f64) {
        self.next = stops.partition_point(|&(pos, _)| (pos as f64) < target);
        self.paused_line = None;
    }

    pub(crate) fn pending(&self, stops: &[(usize, usize)]) -> bool {
        self.next < stops.len()
    }

    pub(crate) fn limit(&mut self, stops: &[(usize, usize)], proposed: f64, confirmed: f64) -> f64 {
        if let Some(&(pos, line)) = stops.get(self.next) {
            let pos = pos as f64;
            if proposed >= pos {
                if confirmed == pos {
                    self.next += 1;
                    self.paused_line = Some(line);
                }
                return pos;
            }
        }
        proposed
    }
}

/// Acota la cola por tiempo NC, no por cantidad de segmentos.
/// La fresa visible sigue el material confirmado; el trabajador procesa todos
/// los movimientos intermedios. El reloj solicitado nunca retrocede.
pub(crate) fn material_limited_cursor(
    current: f64,
    proposed: f64,
    confirmed: f64,
    speed: f64,
    timeline: &MotionTimeline,
) -> f64 {
    if !current.is_finite()
        || !proposed.is_finite()
        || !confirmed.is_finite()
        || !speed.is_finite()
        || speed <= 0.0
    {
        return current;
    }
    // Hasta 250 ms de reproduccion solicitada por delante del material.
    let horizon = timeline.seconds_at(confirmed) + 0.25 * speed;
    let max_ahead = timeline.playhead_at(horizon).max(current);
    proposed.max(current).min(max_ahead)
}

/// Lightweight state shared with controls. No geometry or renderer ownership.
#[derive(Clone)]
pub(crate) struct ClockState {
    pub(crate) playhead: f64,
    pub(crate) program_stops: ProgramStops,
    pub(crate) playing: bool,
    pub(crate) speed: f64,
}

/// Executed only by the material worker, using its confirmed NC cursor.
/// The application may read state and issue explicit control changes.
pub(crate) struct CompactPlaybackClock {
    timeline: Arc<MotionTimeline>,
    stops: Arc<Vec<(usize, usize)>>,
    total: f64,
    state: ClockState,
    last_update: Option<Instant>,
}

impl CompactPlaybackClock {
    pub(crate) fn new(
        timeline: Arc<MotionTimeline>,
        stops: Arc<Vec<(usize, usize)>>,
        state: ClockState,
    ) -> Self {
        let total = timeline.cumulative_secs.len().saturating_sub(1) as f64;
        Self {
            timeline,
            stops,
            total,
            state,
            last_update: None,
        }
    }

    pub(crate) fn state(&self) -> ClockState {
        self.state.clone()
    }

    /// A frame without an explicit user command never overwrites worker state.
    pub(crate) fn apply_controls(
        &mut self,
        playing: Option<bool>,
        speed: Option<f64>,
        seek: Option<f64>,
    ) {
        if let Some(target) = seek.filter(|target| target.is_finite()) {
            self.state.playhead = target.clamp(0.0, self.total);
            self.state
                .program_stops
                .seek(&self.stops, self.state.playhead);
            self.state.playing = false;
            self.last_update = None;
        }
        if let Some(speed) = speed.filter(|speed| speed.is_finite() && *speed > 0.0) {
            if self.state.speed != speed {
                self.state.speed = speed;
                self.last_update = None;
            }
        }
        if let Some(playing) = playing {
            self.state.playing = playing;
            if playing {
                self.state.program_stops.paused_line = None;
            }
            self.last_update = None;
        }
    }

    pub(crate) fn tick(&mut self, now: Instant, confirmed: f64) -> f64 {
        if !self.state.playing {
            self.last_update = None;
            return self.state.playhead;
        }
        let elapsed = self.last_update.map_or(0.0, |last| {
            now.saturating_duration_since(last).as_secs_f64()
        });
        self.last_update = Some(now);
        let proposed = next_tick(
            self.state.playhead,
            elapsed,
            self.state.speed,
            &self.timeline,
        );
        let proposed = material_limited_cursor(
            self.state.playhead,
            proposed,
            confirmed,
            self.state.speed,
            &self.timeline,
        );
        self.state.playhead = self
            .state
            .program_stops
            .limit(&self.stops, proposed, confirmed);
        if self.state.program_stops.paused_line.is_some()
            || (self.state.playhead >= self.total
                && confirmed >= self.total
                && !self.state.program_stops.pending(&self.stops))
        {
            self.state.playing = false;
            self.last_update = None;
        }
        self.state.playhead
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    fn clock(stops: Vec<(usize, usize)>) -> CompactPlaybackClock {
        CompactPlaybackClock::new(
            Arc::new(MotionTimeline {
                cumulative_secs: SharedSlice::new(vec![0.0, 0.1, 0.2, 0.3]),
            }),
            Arc::new(stops),
            ClockState {
                playhead: 0.0,
                program_stops: ProgramStops::default(),
                playing: true,
                speed: 1.0,
            },
        )
    }

    #[test]
    fn clock_advances_from_worker_ticks_only() {
        let mut clock = clock(vec![]);
        let start = Instant::now();
        assert_eq!(clock.tick(start, 0.0), 0.0);
        let first = clock.tick(start + Duration::from_millis(50), 0.0);
        assert!((first - 0.5).abs() < 1e-10);
        let second = clock.tick(start + Duration::from_millis(100), first);
        assert!((second - 1.0).abs() < 1e-10);
        clock.apply_controls(Some(false), None, None);
        assert_eq!(clock.tick(start + Duration::from_secs(5), second), second);
        clock.apply_controls(Some(true), Some(2.0), None);
        assert!((clock.tick(start + Duration::from_secs(6), second) - second).abs() < 1e-10);
        let third = clock.tick(start + Duration::from_millis(6050), second);
        assert!((third - 2.0).abs() < 1e-10);
    }

    #[test]
    fn clock_waits_for_confirmed_stop_and_honors_rewind() {
        let mut clock = clock(vec![(1, 10), (1, 11)]);
        let start = Instant::now();
        clock.tick(start, 0.0);
        assert_eq!(clock.tick(start + Duration::from_millis(100), 0.0), 1.0);
        assert!(clock.state().playing);
        assert_eq!(clock.tick(start + Duration::from_millis(110), 1.0), 1.0);
        assert!(!clock.state().playing);
        assert_eq!(clock.state().program_stops.paused_line, Some(10));
        clock.apply_controls(Some(true), None, None);
        assert_eq!(clock.tick(start + Duration::from_millis(120), 1.0), 1.0);
        assert_eq!(clock.state().program_stops.paused_line, Some(11));
        clock.apply_controls(None, None, Some(0.0));
        assert_eq!(clock.tick(start + Duration::from_millis(130), 1.0), 0.0);
        assert_eq!(clock.state().program_stops.next, 0);
        assert_eq!(clock.state().program_stops.paused_line, None);
    }
}
