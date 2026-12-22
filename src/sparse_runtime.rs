//! Ejecucion asicrona del barrido NC; la interfaz nunca llama a SparseMaterial::seek.
use crate::simulation_clock::{ClockState, CompactPlaybackClock};
use cam_libre_visor::{
    material_sim::{CutSegment, MaterialProgram},
    sparse_material::{
        MaterialRegion, PlaybackCutWindow, SparseMaterial, ValidatedPlaybackProgram,
        ValidatedPlaybackSegments,
    },
};
use std::{
    collections::BTreeMap,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicU64, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

// A soft compute+copy budget, not a hard realtime deadline. Never split a
// completed NC segment just to hit the budget; retain exact requested endpoints.
const BATCH_BUDGET: Duration = Duration::from_millis(25);
const MAX_BATCH_MOVES: usize = 256;
// Maximo historial de movimientos confirmados publicado por frame.
pub(crate) const PLAYBACK_CUT_WINDOW_MOVES: usize = 16_384;

fn batch_target(previous: f64, target: f64, batch: usize) -> f64 {
    if target <= previous {
        return target;
    } // explicit rewind keeps existing semantics
    target.min(previous.floor() + batch.max(1) as f64)
}

fn next_batch(batch: usize, elapsed: Duration) -> usize {
    if elapsed > BATCH_BUDGET {
        (batch / 2).max(1)
    } else if elapsed < BATCH_BUDGET / 2 {
        (batch * 2).min(MAX_BATCH_MOVES)
    } else {
        batch
    }
}

pub struct MaterialFrame {
    pub cursor: f64,
    pub regions: Vec<MaterialRegion>,
    pub cut_window: PlaybackCutWindow,
}

pub struct SparseRuntime {
    desired: Arc<AtomicU64>,
    cancel: Arc<AtomicBool>,
    mailbox: Arc<Mutex<MaterialMailbox>>,
    playback_clock: Arc<Mutex<Option<CompactPlaybackClock>>>,
}

/// Latest absolute tile values, independent of graphical frame consumption.
#[derive(Default)]
struct MaterialMailbox {
    cursor: Option<f64>,
    regions: BTreeMap<(usize, usize), MaterialRegion>,
    cut_window: PlaybackCutWindow,
    error: Option<String>,
    finished: bool,
}

impl MaterialMailbox {
    fn publish(&mut self, frame: MaterialFrame) {
        for region in frame.regions {
            self.regions.insert((region.x, region.y), region);
        }
        self.cut_window = frame.cut_window;
        self.cursor = Some(frame.cursor);
    }

    fn receive(&mut self) -> Result<Option<MaterialFrame>, String> {
        self.receive_at(None)
    }

    // Keep absolute tile updates accumulated until the requested paused cursor
    // is reached. A newer target supersedes the older one without dropping tiles.
    fn receive_at(&mut self, target: Option<f64>) -> Result<Option<MaterialFrame>, String> {
        if let Some(error) = &self.error {
            return Err(error.clone());
        }
        if let Some(target) = target {
            if self.cursor != Some(target) {
                if self.finished {
                    return Err("Trabajador de material desconectado".into());
                }
                return Ok(None);
            }
        }
        if let Some(cursor) = self.cursor.take() {
            return Ok(Some(MaterialFrame {
                cursor,
                regions: std::mem::take(&mut self.regions).into_values().collect(),
                cut_window: std::mem::take(&mut self.cut_window),
            }));
        }
        if self.finished {
            return Err("Trabajador de material desconectado".into());
        }
        Ok(None)
    }
}

// Also marks unexpected worker exits, including unwinding.
struct WorkerExit(Arc<Mutex<MaterialMailbox>>);
impl Drop for WorkerExit {
    fn drop(&mut self) {
        if let Ok(mut mailbox) = self.0.lock() {
            mailbox.finished = true;
        }
    }
}

enum PlaybackInput {
    Single(Vec<CutSegment>),
    Batch(Arc<MaterialProgram>),
    BatchOperation(Arc<MaterialProgram>, usize),
}

enum ValidatedInput {
    Single(ValidatedPlaybackSegments),
    Batch(ValidatedPlaybackProgram),
    BatchOperation(ValidatedPlaybackProgram, usize),
}

impl ValidatedInput {
    fn new(input: PlaybackInput) -> Result<Self, String> {
        match input {
            PlaybackInput::Single(s) => ValidatedPlaybackSegments::new(s).map(Self::Single),
            PlaybackInput::Batch(p) => ValidatedPlaybackProgram::new(p).map(Self::Batch),
            PlaybackInput::BatchOperation(p, operation) => {
                let validated = ValidatedPlaybackProgram::new(p)?;
                if validated.operation_len(operation).is_none() {
                    return Err("Operacion NC fuera de rango".into());
                }
                Ok(Self::BatchOperation(validated, operation))
            }
        }
    }
    fn contains_cursor(&self, cursor: f64) -> bool {
        match self {
            Self::Single(s) => s.contains_cursor(cursor),
            Self::Batch(p) => p.contains_cursor(cursor),
            Self::BatchOperation(p, i) => p
                .operation_len(*i)
                .is_some_and(|len| cursor.is_finite() && (0.0..=len as f64).contains(&cursor)),
        }
    }
    fn seek(&self, field: &mut SparseMaterial, cursor: f64) -> Result<(), String> {
        match self {
            Self::Single(s) => field.seek_validated(s, cursor),
            Self::Batch(p) => field.seek_program(p, cursor),
            Self::BatchOperation(p, i) => field.seek_program_operation(p, *i, cursor),
        }
    }
}

impl SparseRuntime {
    pub fn new(field: SparseMaterial, segments: Vec<CutSegment>) -> Result<Self, String> {
        Self::spawn(field, PlaybackInput::Single(segments))
    }

    pub fn new_batch(field: SparseMaterial, program: Arc<MaterialProgram>) -> Result<Self, String> {
        Self::spawn(field, PlaybackInput::Batch(program))
    }

    pub(crate) fn new_batch_operation(
        field: SparseMaterial,
        program: Arc<MaterialProgram>,
        operation: usize,
    ) -> Result<Self, String> {
        Self::spawn(field, PlaybackInput::BatchOperation(program, operation))
    }

    fn spawn(mut field: SparseMaterial, input: PlaybackInput) -> Result<Self, String> {
        let desired = Arc::new(AtomicU64::new(0.0_f64.to_bits()));
        let cancel = Arc::new(AtomicBool::new(false));
        let mailbox = Arc::new(Mutex::new(MaterialMailbox::default()));
        let output = Arc::clone(&mailbox);
        let playback_clock = Arc::new(Mutex::new(None::<CompactPlaybackClock>));
        let worker_clock = Arc::clone(&playback_clock);
        let wanted = Arc::clone(&desired);
        let stop = Arc::clone(&cancel);
        thread::Builder::new()
            .name("lagucam-material-worker".to_string())
            .spawn(move || {
                let _exit = WorkerExit(Arc::clone(&output));
                let segments = match ValidatedInput::new(input) {
                    Ok(segments) => segments,
                    Err(error) => { output.lock().unwrap().error = Some(error); return; }
                };
                let diagnostics = std::env::var_os("LAGUCAM_HEIGHTFIELD_PLAYBACK_DIAG").is_some_and(|v| v == "1");
                let mut previous = 0.0;
                let mut batch = 8usize;
                let mut report = Instant::now();
                let mut frames = 0u64;
                let mut max_ms = 0.0_f64;
                let mut seek_ms = 0.0_f64;
                let mut copy_ms = 0.0_f64;
                let mut wait_ms = 0.0_f64;
                while !stop.load(Ordering::Relaxed) {
                    let requested = {
                        let mut clock = worker_clock.lock().unwrap();
                        if let Some(clock) = clock.as_mut() {
                            clock.tick(Instant::now(), previous)
                        } else {
                            f64::from_bits(wanted.load(Ordering::Relaxed))
                        }
                    };
                    if !segments.contains_cursor(requested) {
                        output.lock().unwrap().error = Some("Posicion de reproduccion NC invalida".into());
                        break;
                    }
                    let target = batch_target(previous, requested, batch);
                    if target != previous {
                        let tick = Instant::now();
                        match segments.seek(&mut field, target) {
                            Ok(()) => {
                                let after_seek = Instant::now();
                                let forward = target > previous;
                                let full_batch = forward && target == previous.floor() + batch as f64;
                                previous = target;
                                let regions = field.take_dirty_regions();
                                let elapsed = tick.elapsed();
                                // Do not inflate batch size on tiny requests or tune it on rewinds.
                                if full_batch || (forward && elapsed > BATCH_BUDGET) {
                                    batch = next_batch(batch, elapsed);
                                }
                                if diagnostics {
                                    frames += 1;
                                    max_ms = max_ms.max(elapsed.as_secs_f64()*1000.0);
                                    seek_ms += (after_seek-tick).as_secs_f64()*1000.0;
                                    copy_ms += elapsed.saturating_sub(after_seek-tick).as_secs_f64()*1000.0;
                                }
                                let cut_window = field.playback_cut_window(PLAYBACK_CUT_WINDOW_MOVES);
                                let send_start = Instant::now();
                                output.lock().unwrap().publish(MaterialFrame {
                                    cursor: target,
                                    regions,
                                    cut_window,
                                });
                                if diagnostics {
                                    wait_ms += send_start.elapsed().as_secs_f64()*1000.0;
                                    let seconds = report.elapsed().as_secs_f64();
                                    if seconds >= 1.0 {
                                        eprintln!("[HF PLAYBACK] frames={} fps={:.2} batch={} seek_ms={:.2} copy_ms={:.2} send_wait_ms={:.2} max_batch_ms={:.2} cursor={:.3} requested={:.3}",
                                            frames,frames as f64/seconds,batch,seek_ms,copy_ms,wait_ms,max_ms,previous,requested);
                                        report = Instant::now(); frames=0; max_ms=0.0; seek_ms=0.0; copy_ms=0.0; wait_ms=0.0;
                                    }
                                }
                            }
                            Err(error) => {
                                output.lock().unwrap().error = Some(error);
                                break;
                            }
                        }
                    } else {
                        thread::sleep(Duration::from_millis(8));
                    }
                }
            })
            .map_err(|error| format!("No se pudo iniciar trabajador de material: {error}"))?;
        Ok(Self {
            desired,
            cancel,
            mailbox,
            playback_clock,
        })
    }

    pub(crate) fn clock_state(&self) -> Option<ClockState> {
        self.playback_clock
            .lock()
            .ok()?
            .as_ref()
            .map(CompactPlaybackClock::state)
    }

    pub(crate) fn install_clock(&self, clock: CompactPlaybackClock) {
        if let Ok(mut slot) = self.playback_clock.lock() {
            if slot.is_none() {
                *slot = Some(clock);
            }
        }
    }

    pub(crate) fn update_clock(
        &self,
        playing: Option<bool>,
        speed: Option<f64>,
        seek: Option<f64>,
    ) {
        if playing.is_none() && speed.is_none() && seek.is_none() {
            return;
        }
        if let Ok(mut slot) = self.playback_clock.lock() {
            if let Some(clock) = slot.as_mut() {
                clock.apply_controls(playing, speed, seek);
            }
        }
    }

    pub fn request(&self, cursor: f64) {
        if cursor.is_finite() {
            self.desired.store(cursor.to_bits(), Ordering::Relaxed);
        }
    }

    pub fn receive(&self) -> Result<Option<MaterialFrame>, String> {
        // Serialize the decision with control changes; the worker never holds
        // the clock and mailbox locks together.
        let clock = self
            .playback_clock
            .lock()
            .map_err(|_| "Reloj de simulacion desconectado".to_string())?;
        let target = clock.as_ref().and_then(|clock| {
            let state = clock.state();
            (!state.playing).then_some(state.playhead)
        });
        let mut mailbox = self
            .mailbox
            .lock()
            .map_err(|_| "Trabajador de material desconectado".to_string())?;
        if target.is_some() {
            mailbox.receive_at(target)
        } else {
            mailbox.receive()
        }
    }
}

impl Drop for SparseRuntime {
    fn drop(&mut self) {
        self.cancel.store(true, Ordering::Relaxed);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn region(x: usize, value: f32) -> MaterialRegion {
        MaterialRegion {
            x,
            y: 0,
            width: 1,
            height: 1,
            values: vec![value],
        }
    }

    #[test]
    fn mailbox_merges_absolute_tiles_without_consumption() {
        let mut mailbox = MaterialMailbox::default();
        mailbox.publish(MaterialFrame {
            cut_window: PlaybackCutWindow::default(),
            cursor: 1.0,
            regions: vec![region(0, 5.0), region(1, 4.0)],
        });
        for i in 2..1000 {
            mailbox.publish(MaterialFrame {
                cut_window: PlaybackCutWindow::default(),
                cursor: i as f64,
                regions: vec![region(0, 3.0)],
            });
        }
        assert_eq!(mailbox.regions.len(), 2);
        let frame = mailbox.receive().unwrap().unwrap();
        assert_eq!(frame.cursor, 999.0);
        assert_eq!(frame.regions[0].values, vec![3.0]);
        assert_eq!(frame.regions[1].values, vec![4.0]);
        assert!(mailbox.receive().unwrap().is_none());
    }

    #[test]
    fn mailbox_preserves_rewind_empty_frames_and_disconnect() {
        let mut mailbox = MaterialMailbox::default();
        mailbox.publish(MaterialFrame {
            cut_window: PlaybackCutWindow::default(),
            cursor: 2.0,
            regions: vec![region(0, 3.0)],
        });
        mailbox.publish(MaterialFrame {
            cut_window: PlaybackCutWindow::default(),
            cursor: 0.0,
            regions: vec![region(0, 10.0)],
        });
        let frame = mailbox.receive().unwrap().unwrap();
        assert_eq!(frame.cursor, 0.0);
        assert_eq!(frame.regions[0].values, vec![10.0]);
        mailbox.publish(MaterialFrame {
            cut_window: PlaybackCutWindow::default(),
            cursor: 3.0,
            regions: vec![],
        });
        mailbox.finished = true;
        assert_eq!(mailbox.receive().unwrap().unwrap().cursor, 3.0);
        assert!(mailbox.receive().is_err());
    }

    #[test]
    fn worker_plays_and_stops_without_consuming_graphical_frames() {
        use crate::simulation_clock::{MotionTimeline, ProgramStops, SharedSlice};
        use cam_libre_visor::{
            material_sim::{CutterShape, CutterSpec, StockBox},
            sparse_material::SparseConfig,
        };
        let field = SparseMaterial::new(SparseConfig {
            stock: StockBox {
                min_mm: [0.0; 3],
                size_mm: [8.0, 8.0, 5.0],
            },
            cutter: CutterSpec {
                shape: CutterShape::Flat,
                diameter_mm: 2.0,
                cutting_length_mm: 4.0,
            },
            spacing_mm: 0.5,
            checkpoint_every: 2,
            max_checkpoints: 3,
            height_budget_mib: 16,
        })
        .unwrap();
        let segments = (0..4)
            .map(|i| CutSegment {
                from_model_mm: [1.0 + i as f64, 3.0, 2.0],
                to_model_mm: [2.0 + i as f64, 3.0, 2.0],
                spindle_on: true,
                rapid: false,
                nc_line: i + 1,
            })
            .collect();
        let runtime = SparseRuntime::new(field, segments).unwrap();
        runtime.install_clock(CompactPlaybackClock::new(
            Arc::new(MotionTimeline {
                cumulative_secs: SharedSlice::new(vec![0.0, 0.05, 0.1, 0.15, 0.2]),
            }),
            Arc::new(vec![(2, 42)]),
            ClockState {
                playhead: 0.0,
                program_stops: ProgramStops::default(),
                playing: true,
                speed: 1.0,
            },
        ));
        let wait_for_pause = |cursor: f64, line: Option<usize>| {
            let deadline = Instant::now() + Duration::from_secs(5);
            loop {
                let state = runtime.clock_state().unwrap();
                if !state.playing {
                    assert_eq!(state.playhead, cursor);
                    assert_eq!(state.program_stops.paused_line, line);
                    return;
                }
                assert!(
                    Instant::now() < deadline,
                    "worker did not advance without a renderer"
                );
                thread::sleep(Duration::from_millis(5));
            }
        };
        // No receive() or request() calls while advancing or at the stop.
        wait_for_pause(2.0, Some(42));
        runtime.update_clock(Some(true), None, None);
        wait_for_pause(4.0, None);
        let frame = runtime.receive().unwrap().unwrap();
        assert_eq!(frame.cursor, 4.0);
        assert!(!frame.regions.is_empty());
        // Sin consumir frames intermedios, la ventana sigue siendo completa.
        for i in 0..4 {
            assert_eq!(frame.cut_window.removed(i), Some(true));
        }
        assert_eq!(frame.cut_window.removed(4), None);
        assert!(runtime.receive().unwrap().is_none());
    }

    #[test]
    fn paused_seek_hides_intermediate_frames_and_keeps_latest_tiles() {
        let mut mailbox = MaterialMailbox::default();
        mailbox.publish(MaterialFrame {
            cut_window: PlaybackCutWindow::default(),
            cursor: 1.0,
            regions: vec![region(0, 5.0), region(1, 4.0)],
        });
        assert!(mailbox.receive_at(Some(4.0)).unwrap().is_none());
        mailbox.publish(MaterialFrame {
            cut_window: PlaybackCutWindow::default(),
            cursor: 2.0,
            regions: vec![region(0, 3.0)],
        });
        assert!(mailbox.receive_at(Some(3.0)).unwrap().is_none());
        mailbox.publish(MaterialFrame {
            cut_window: PlaybackCutWindow::default(),
            cursor: 3.0,
            regions: vec![region(1, 2.0)],
        });
        let frame = mailbox.receive_at(Some(3.0)).unwrap().unwrap();
        assert_eq!(frame.cursor, 3.0);
        assert_eq!(frame.regions.len(), 2);
        assert_eq!(frame.regions[0].values, vec![3.0]);
        assert_eq!(frame.regions[1].values, vec![2.0]);
        assert!(mailbox.receive_at(Some(3.0)).unwrap().is_none());
        mailbox.publish(MaterialFrame {
            cut_window: PlaybackCutWindow::default(),
            cursor: 0.0,
            regions: vec![region(0, 10.0), region(1, 10.0)],
        });
        assert_eq!(mailbox.receive_at(Some(0.0)).unwrap().unwrap().cursor, 0.0);
    }

    #[test]
    fn paused_seek_does_not_hide_worker_failure() {
        let mut mailbox = MaterialMailbox::default();
        mailbox.error = Some("error de prueba".into());
        assert!(mailbox.receive_at(Some(4.0)).is_err());
        mailbox.error = None;
        mailbox.finished = true;
        assert!(mailbox.receive_at(Some(4.0)).is_err());
    }

    #[test]
    fn batches_preserve_exact_targets_and_rewinds() {
        assert_eq!(batch_target(10.25, 100.0, 8), 18.0);
        assert_eq!(batch_target(18.0, 19.25, 8), 19.25);
        assert_eq!(batch_target(19.25, 2.5, 8), 2.5);
        assert_eq!(batch_target(2.5, 2.5, 8), 2.5);
        assert_eq!(next_batch(8, Duration::from_millis(50)), 4);
        assert_eq!(next_batch(1, Duration::from_millis(50)), 1);
        assert_eq!(next_batch(8, Duration::from_millis(5)), 16);
        assert_eq!(
            next_batch(MAX_BATCH_MOVES, Duration::from_millis(5)),
            MAX_BATCH_MOVES
        );
    }
}
