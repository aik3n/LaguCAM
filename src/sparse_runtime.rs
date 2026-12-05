//! Ejecucion asicrona del barrido NC; la interfaz nunca llama a SparseMaterial::seek.
use cam_libre_visor::{
    material_sim::{CutSegment, MaterialProgram},
    sparse_material::{
        MaterialRegion, SparseMaterial, ValidatedPlaybackProgram, ValidatedPlaybackSegments,
    },
};
use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicU64, Ordering},
        mpsc::{self, Receiver, TryRecvError},
    },
    thread,
    time::{Duration, Instant},
};

// A soft compute+copy budget, not a hard realtime deadline. Never split a
// completed NC segment just to hit the budget; retain exact requested endpoints.
const BATCH_BUDGET: Duration = Duration::from_millis(25);
const MAX_BATCH_MOVES: usize = 256;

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
}

pub(crate) type CompletedPlayback = Box<dyn FnOnce(&SparseMaterial) + Send + 'static>;

pub struct SparseRuntime {
    desired: Arc<AtomicU64>,
    cancel: Arc<AtomicBool>,
    rx: Receiver<Result<MaterialFrame, String>>,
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
    fn local_complete(&self, cursor: f64) -> bool {
        match self {
            Self::BatchOperation(p, i) => {
                p.operation_len(*i).is_some_and(|len| cursor == len as f64)
            }
            _ => false,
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
        Self::spawn(field, PlaybackInput::Single(segments), None)
    }

    pub fn new_batch(field: SparseMaterial, program: Arc<MaterialProgram>) -> Result<Self, String> {
        Self::spawn(field, PlaybackInput::Batch(program), None)
    }

    pub(crate) fn new_batch_operation(
        field: SparseMaterial,
        program: Arc<MaterialProgram>,
        operation: usize,
        completion: CompletedPlayback,
    ) -> Result<Self, String> {
        Self::spawn(
            field,
            PlaybackInput::BatchOperation(program, operation),
            Some(completion),
        )
    }

    fn spawn(
        mut field: SparseMaterial,
        input: PlaybackInput,
        mut completion: Option<CompletedPlayback>,
    ) -> Result<Self, String> {
        let desired = Arc::new(AtomicU64::new(0.0_f64.to_bits()));
        let cancel = Arc::new(AtomicBool::new(false));
        let (tx, rx) = mpsc::sync_channel(2);
        let wanted = Arc::clone(&desired);
        let stop = Arc::clone(&cancel);
        thread::Builder::new()
            .name("lagucam-material-worker".to_string())
            .spawn(move || {
                let segments = match ValidatedInput::new(input) {
                    Ok(segments) => segments,
                    Err(error) => { let _ = tx.send(Err(error)); return; }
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
                    let requested = f64::from_bits(wanted.load(Ordering::Relaxed));
                    if !segments.contains_cursor(requested) {
                        let _ = tx.send(Err("Posicion de reproduccion NC invalida".into()));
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
                                if segments.local_complete(target) && !stop.load(Ordering::Relaxed) {
                                    if let Some(publish) = completion.take() { publish(&field); }
                                }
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
                                let send_start = Instant::now();
                                if tx
                                    .send(Ok(MaterialFrame {
                                        cursor: target,
                                        regions,
                                    }))
                                    .is_err()
                                {
                                    break;
                                }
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
                                let _ = tx.send(Err(error));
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
            rx,
        })
    }

    pub fn request(&self, cursor: f64) {
        if cursor.is_finite() {
            self.desired.store(cursor.to_bits(), Ordering::Relaxed);
        }
    }

    pub fn receive(&self) -> Result<Option<MaterialFrame>, String> {
        match self.rx.try_recv() {
            Ok(Ok(frame)) => Ok(Some(frame)),
            Ok(Err(error)) => Err(error),
            Err(TryRecvError::Empty) => Ok(None),
            Err(TryRecvError::Disconnected) => Err("Trabajador de material desconectado".into()),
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
