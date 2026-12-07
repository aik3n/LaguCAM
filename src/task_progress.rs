//! Seguimiento de fases reales de trabajos asincronos y vista comun egui.
use eframe::egui;
use std::{
    sync::Mutex,
    time::{Duration, Instant},
};

pub(crate) struct PhaseProgress {
    labels: &'static [&'static str],
    state: Mutex<PhaseState>,
}

struct PhaseState {
    started: Instant,
    completed: Vec<Duration>,
    stopped: Option<Instant>,
    measured: Option<(usize, usize)>,
}

pub(crate) struct PhaseSnapshot {
    labels: &'static [&'static str],
    completed: Vec<Duration>,
    active_elapsed: Duration,
    elapsed: Duration,
    measured: Option<(usize, usize)>,
}

impl PhaseProgress {
    pub(crate) fn new(labels: &'static [&'static str]) -> Self {
        assert!(!labels.is_empty());
        crate::diagnostics::record(format!("Inicio fase: {}", labels[0]));
        Self {
            labels,
            state: Mutex::new(PhaseState {
                started: Instant::now(),
                completed: Vec::with_capacity(labels.len()),
                stopped: None,
                measured: None,
            }),
        }
    }

    /// Advance exactly one phase after its work succeeded. No invented percentages.
    pub(crate) fn advance(&self, next: usize) {
        let mut state = self.state.lock().expect("Fases de trabajo");
        if state.stopped.is_some() || next != state.completed.len() + 1 || next > self.labels.len()
        {
            return;
        }
        let previous: Duration = state.completed.iter().copied().sum();
        let now = Instant::now();
        let duration = now.duration_since(state.started).saturating_sub(previous);
        state.completed.push(duration);
        state.measured = None;
        crate::diagnostics::record(format!(
            "Fase completada: {} {:.3} s",
            self.labels[next - 1],
            duration.as_secs_f64()
        ));
        if let Some(label) = self.labels.get(next) {
            crate::diagnostics::record(format!("Inicio fase: {label}"));
        }
        if next == self.labels.len() {
            state.stopped = Some(now);
        }
    }

    /// Medicion opcional de la fase activa, con total conocido en el worker.
    pub(crate) fn begin_measurement(&self, phase: usize, total: usize) {
        let mut state = self.state.lock().expect("Fases de trabajo");
        if state.stopped.is_none()
            && phase < self.labels.len()
            && phase == state.completed.len()
            && state.measured.is_none()
            && total > 0
        {
            state.measured = Some((0, total));
        }
    }

    /// Publicar exclusivamente unidades terminadas; ignorar fases antiguas.
    pub(crate) fn measure_done(&self, phase: usize, done: usize) {
        let mut state = self.state.lock().expect("Fases de trabajo");
        if state.stopped.is_none()
            && phase == state.completed.len()
            && let Some((previous, total)) = state.measured
            && done >= previous
            && done <= total
        {
            state.measured = Some((done, total));
        }
    }

    /// Failure or cancellation leaves the current phase unchecked.
    pub(crate) fn stop(&self) {
        let mut state = self.state.lock().expect("Fases de trabajo");
        if state.stopped.is_none() {
            state.stopped = Some(Instant::now());
        }
    }

    pub(crate) fn snapshot(&self) -> PhaseSnapshot {
        let state = self.state.lock().expect("Fases de trabajo");
        let elapsed = state
            .stopped
            .unwrap_or_else(Instant::now)
            .duration_since(state.started);
        let completed: Duration = state.completed.iter().copied().sum();
        PhaseSnapshot {
            labels: self.labels,
            completed: state.completed.clone(),
            active_elapsed: elapsed.saturating_sub(completed),
            elapsed,
            measured: state.measured,
        }
    }
}

/// Ventana no modal compartida. El cuerpo sigue perteneciendo a cada tarea.
pub(crate) fn show_window(
    ctx: &egui::Context,
    title: &str,
    id: &'static str,
    elapsed: u64,
    detail: &str,
    cancelling: bool,
    anchor: egui::Align2,
    offset: egui::Vec2,
    content: impl FnOnce(&mut egui::Ui),
) -> bool {
    let mut cancel = false;
    egui::Window::new(title)
        .id(egui::Id::unique(id))
        .anchor(anchor, offset)
        .resizable(false)
        .collapsible(false)
        .show(ctx, |ui| {
            ui.label(format!(
                "Tiempo transcurrido: {:02}:{:02}:{:02}",
                elapsed / 3600,
                (elapsed / 60) % 60,
                elapsed % 60
            ));
            if !detail.is_empty() {
                ui.label(detail);
            }
            ui.separator();
            ui.set_min_width(300.0);
            content(ui);
            ui.separator();
            cancel = ui
                .add_enabled(
                    !cancelling,
                    egui::Button::new(if cancelling {
                        "Cancelando…"
                    } else {
                        "Cancelar"
                    }),
                )
                .clicked();
        });
    ctx.request_repaint_after(Duration::from_millis(80));
    cancel
}

impl PhaseSnapshot {
    pub(crate) fn elapsed_seconds(&self) -> u64 {
        self.elapsed.as_secs()
    }
    pub(crate) fn completed_seconds(&self, index: usize) -> Option<f64> {
        self.completed.get(index).map(Duration::as_secs_f64)
    }

    pub(crate) fn active_index(&self) -> Option<usize> {
        (self.completed.len() < self.labels.len()).then_some(self.completed.len())
    }

    pub(crate) fn log(&self, task: &str, status: &str) {
        crate::diagnostics::record(format!(
            "[{task}] total={:.3} s estado={status}",
            self.elapsed.as_secs_f64()
        ));
        for (i, label) in self.labels.iter().enumerate() {
            if let Some(duration) = self.completed.get(i) {
                eprintln!(
                    "[PHASE {task}] phase={} seconds={:.6} status=complete",
                    label,
                    duration.as_secs_f64()
                );
            } else if self.active_index() == Some(i) {
                eprintln!(
                    "[PHASE {task}] phase={} seconds={:.6} status={status}",
                    label,
                    self.active_elapsed.as_secs_f64()
                );
            }
        }
        eprintln!(
            "[PHASE {task}] total_s={:.6} status={status}",
            self.elapsed.as_secs_f64()
        );
    }

    /// Only the active, measurable phase gets a progress bar. No second progress source.
    pub(crate) fn show(&self, ui: &mut egui::Ui, fraction: Option<f32>, cancelling: bool) {
        let fraction = self
            .measured
            .map(|(done, total)| (done as f64 / total as f64) as f32)
            .or(fraction);
        let green = egui::Color32::from_rgb(49, 183, 106);
        let gray = ui.visuals().weak_text_color();
        for (i, label) in self.labels.iter().enumerate() {
            let done = self.completed.get(i);
            let active = self.active_index() == Some(i);
            ui.horizontal(|ui| {
                if active {
                    ui.add(egui::Spinner::new().size(16.0));
                } else {
                    let (rect, _) =
                        ui.allocate_exact_size(egui::vec2(16.0, 16.0), egui::Sense::hover());
                    crate::icons::paint(
                        ui,
                        rect.center(),
                        if done.is_some() {
                            crate::icons::CHECK_CIRCLE
                        } else {
                            crate::icons::CIRCLE
                        },
                        if done.is_some() { green } else { gray },
                        16.0,
                    );
                }
                if done.is_some() || active {
                    ui.label(*label);
                } else {
                    ui.weak(*label);
                }
                if let Some(time) = done {
                    ui.weak(format!("{:.2} s", time.as_secs_f64()));
                } else if active {
                    ui.weak(format!("{:.1} s", self.active_elapsed.as_secs_f64()));
                }
            });
            if active
                && !cancelling
                && let Some(value) = fraction
            {
                ui.add(
                    egui::ProgressBar::new(value.clamp(0.0, 1.0))
                        .desired_width(ui.available_width())
                        .show_percentage(),
                );
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn phases_only_advance_after_sequential_completion() {
        let progress = PhaseProgress::new(&["a", "b", "c"]);
        assert_eq!(progress.snapshot().active_index(), Some(0));
        progress.advance(2);
        assert_eq!(progress.snapshot().active_index(), Some(0));
        progress.advance(1);
        progress.advance(1);
        assert_eq!(progress.snapshot().active_index(), Some(1));
        progress.advance(2);
        progress.advance(3);
        let final_state = progress.snapshot();
        assert_eq!(final_state.active_index(), None);
        assert_eq!(
            final_state.completed.iter().copied().sum::<Duration>(),
            final_state.elapsed
        );
        assert_eq!(progress.snapshot().elapsed, final_state.elapsed);
    }

    #[test]
    fn shared_timeline_can_continue_after_nc_preparation() {
        let progress = PhaseProgress::new(&["NC", "Interpretación", "Reproducción", "Material"]);
        progress.advance(1);
        progress.advance(2);
        progress.advance(3);
        let snapshot = progress.snapshot();
        assert_eq!(snapshot.active_index(), Some(3));
        assert_eq!(snapshot.completed.len(), 3);
        assert!(snapshot.elapsed >= snapshot.completed.iter().copied().sum());
        progress.advance(4);
        assert_eq!(progress.snapshot().active_index(), None);
    }

    #[test]
    fn cancelled_phase_does_not_get_a_check() {
        let progress = PhaseProgress::new(&["a", "b", "c"]);
        progress.advance(1);
        progress.stop();
        progress.advance(2);
        let state = progress.snapshot();
        assert_eq!(state.completed.len(), 1);
        assert_eq!(state.active_index(), Some(1));
        assert_eq!(progress.snapshot().elapsed, state.elapsed);
    }
    #[test]
    fn measured_progress_is_phase_local_and_monotonic() {
        let p = PhaseProgress::new(&["a", "b", "c"]);
        p.begin_measurement(1, 100);
        assert_eq!(p.snapshot().measured, None);
        p.begin_measurement(0, 100);
        p.measure_done(0, 40);
        p.measure_done(0, 20);
        p.measure_done(0, 101);
        assert_eq!(p.snapshot().measured, Some((40, 100)));
        p.measure_done(0, 100);
        assert_eq!(p.snapshot().measured, Some((100, 100)));
        p.advance(1);
        assert_eq!(p.snapshot().measured, None);
        assert!(p.snapshot().completed_seconds(0).is_some());
        assert!(p.snapshot().completed_seconds(1).is_none());
        p.begin_measurement(1, 0);
        assert_eq!(p.snapshot().measured, None);
        p.begin_measurement(1, 12);
        p.measure_done(0, 12);
        assert_eq!(p.snapshot().measured, Some((0, 12)));
        p.measure_done(1, 5);
        p.stop();
        p.measure_done(1, 12);
        assert_eq!(p.snapshot().measured, Some((5, 12)));
        assert_eq!(p.snapshot().active_index(), Some(1));
    }
}
