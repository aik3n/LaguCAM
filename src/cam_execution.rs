//! Ejecucion asincrona CAM: trabajo, progreso real, ETA y cancelacion cooperativa.
//! El llamante acepta o descarta el resultado segun su procedencia vigente.
use crate::{
    cam_geometry_cache::GeometryCache,
    cam_results::CamResult,
    project::cam_provenance::CamProvenance,
    task_progress::{PhaseProgress, PhaseSnapshot},
};
use std::{
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicUsize, Ordering},
        mpsc::{self, Receiver, TryRecvError},
    },
    thread,
    time::Instant,
};

pub(crate) struct CamJob {
    pub(crate) metrics: Arc<std::sync::OnceLock<crate::cam_metrics::Metrics>>,
    returned_cache: Arc<Mutex<Option<GeometryCache>>>,
    cancel: Arc<AtomicBool>,
    progress: Arc<AtomicUsize>,
    phases: Arc<PhaseProgress>,
    measured_phase: usize,
    eta_sample: Mutex<Option<(Instant, usize, f64)>>,
    total: usize,
    receiver: Receiver<Result<CamResult, String>>,
    provenance: CamProvenance,
}

impl Drop for CamJob {
    fn drop(&mut self) {
        self.cancel();
    }
}

impl CamJob {
    #[expect(
        clippy::too_many_arguments,
        reason = "Entradas explicitas de la ejecucion CAM"
    )]
    pub(crate) fn start(
        name: &'static str,
        labels: &'static [&'static str],
        measured_phase: usize,
        total: usize,
        provenance: CamProvenance,
        cache: Option<GeometryCache>,
        work: impl FnOnce(
            &CamProvenance,
            &mut Option<GeometryCache>,
            &AtomicBool,
            &AtomicUsize,
            &PhaseProgress,
        ) -> Result<CamResult, String>
        + Send
        + 'static,
        notify: impl FnOnce() + Send + 'static,
    ) -> Result<Self, String> {
        let cancel = Arc::new(AtomicBool::new(false));
        let token = Arc::clone(&cancel);
        let progress = Arc::new(AtomicUsize::new(0));
        let worker_progress = Arc::clone(&progress);
        let phases = Arc::new(PhaseProgress::new(labels));
        let worker_phases = Arc::clone(&phases);
        let (sender, receiver) = mpsc::sync_channel(1);
        let returned_cache = Arc::new(Mutex::new(None));
        let metrics = Arc::new(std::sync::OnceLock::new());
        let measured = metrics.clone();
        let cache_out = Arc::clone(&returned_cache);
        let cache_provenance = provenance.clone();
        thread::Builder::new()
            .name(name.into())
            .spawn(move || {
                let mut cache = cache;
                let started = Instant::now();
                let result = work(
                    &cache_provenance,
                    &mut cache,
                    &token,
                    &worker_progress,
                    &worker_phases,
                );
                let elapsed = started.elapsed().as_secs_f64();
                if let Ok(ref outcome) = result
                    && let Some(summary) =
                        crate::cam_metrics::Metrics::measure(&outcome.linked, elapsed, &token)
                {
                    let _ = measured.set(summary);
                }
                if result.is_ok() && !token.load(Ordering::Relaxed) {
                    *cache_out.lock().expect("Cache CAM") = cache;
                }
                let status = if token.load(Ordering::Relaxed) {
                    "cancelled"
                } else if result.is_ok() {
                    worker_phases.advance(labels.len());
                    "complete"
                } else {
                    "error"
                };
                worker_phases.stop();
                worker_phases.snapshot().log("CAM", status);
                let _ = sender.try_send(result);
                notify();
            })
            .map_err(|e| format!("No se pudo iniciar el hilo de calculo: {e}"))?;
        Ok(Self {
            metrics,
            returned_cache,
            cancel,
            progress,
            phases,
            measured_phase,
            eta_sample: Mutex::new(None),
            total,
            receiver,
            provenance,
        })
    }

    pub(crate) fn poll(&self) -> Option<Result<CamResult, String>> {
        match self.receiver.try_recv() {
            Ok(result) => Some(result),
            Err(TryRecvError::Empty) => None,
            Err(TryRecvError::Disconnected) => {
                Some(Err("El proceso termino sin entregar un resultado".into()))
            }
        }
    }

    pub(crate) fn cancel(&self) {
        self.cancel.store(true, Ordering::Relaxed);
    }

    pub(crate) fn provenance(&self) -> &CamProvenance {
        &self.provenance
    }

    pub(crate) fn take_cache(&self) -> Option<GeometryCache> {
        self.returned_cache.lock().expect("Cache CAM").take()
    }

    pub(crate) fn progress(&self) -> (usize, usize) {
        (self.progress.load(Ordering::Relaxed), self.total)
    }

    pub(crate) fn phases(&self) -> PhaseSnapshot {
        let (done, total) = self.progress();
        self.phases.begin_measurement(self.measured_phase, total);
        self.phases.measure_done(self.measured_phase, done);
        self.phases.snapshot()
    }

    pub(crate) fn measured_phase_active(&self, snapshot: &PhaseSnapshot) -> bool {
        snapshot.active_index() == Some(self.measured_phase)
    }

    /// Estimate from observed work progress, never from total job elapsed time.
    pub(crate) fn eta_seconds(&self, cancelling: bool) -> Option<u64> {
        let done = self.progress.load(Ordering::Relaxed);
        if done == 0 || done >= self.total || cancelling {
            return None;
        }
        let now = Instant::now();
        let mut sample = self.eta_sample.lock().ok()?;
        let Some((previous, count, rate)) = *sample else {
            *sample = Some((now, done, 0.0));
            return None;
        };
        let dt = now.duration_since(previous).as_secs_f64();
        let mut speed = rate;
        if dt >= 1.0 {
            let measured = done.saturating_sub(count) as f64 / dt;
            speed = if rate > 0.0 {
                0.65 * rate + 0.35 * measured
            } else {
                measured
            };
            *sample = Some((now, done, speed));
        }
        if speed <= 0.0 || !speed.is_finite() {
            return None;
        }
        Some(((self.total - done) as f64 / speed).ceil() as u64)
    }
}
