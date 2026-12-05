//! Diagnostico transitorio, acotado y compartido por los trabajadores y la UI.
use eframe::egui;
use std::{
    collections::VecDeque,
    sync::{LazyLock, Mutex},
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};
const LIMIT: usize = 1024;
const LINE_LIMIT: usize = 512;
static LOG: LazyLock<Mutex<VecDeque<String>>> =
    LazyLock::new(|| Mutex::new(VecDeque::with_capacity(LIMIT)));

fn push(log: &mut VecDeque<String>, line: String) {
    if log.len() >= LIMIT {
        log.pop_front();
    }
    log.push_back(line.chars().take(LINE_LIMIT).collect());
}

pub(crate) fn record(message: impl AsRef<str>) {
    let now = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default();
    let seconds = now.as_secs() % 86_400;
    let thread = std::thread::current();
    let name = thread.name().unwrap_or("worker");
    let line = format!(
        "{:02}:{:02}:{:02}.{:03} UTC [{name}] {}",
        seconds / 3600,
        (seconds / 60) % 60,
        seconds % 60,
        now.subsec_millis(),
        message.as_ref().replace('\n', " ").replace('\r', " ")
    );
    if let Ok(mut log) = LOG.lock() {
        push(&mut log, line);
    }
}

/// No locks are held while the measured work runs. A scope ending is not a success claim.
pub(crate) struct Span {
    label: &'static str,
    start: Instant,
    slow_only: bool,
}
impl Span {
    pub(crate) fn event(label: &'static str) -> Self {
        record(format!("Inicio: {label}"));
        Self {
            label,
            start: Instant::now(),
            slow_only: false,
        }
    }
    pub(crate) fn slow(label: &'static str) -> Self {
        Self {
            label,
            start: Instant::now(),
            slow_only: true,
        }
    }
}
impl Drop for Span {
    fn drop(&mut self) {
        let elapsed = self.start.elapsed();
        if !self.slow_only || elapsed >= Duration::from_millis(100) {
            record(format!(
                "{}: {} {:.3} s",
                if self.slow_only {
                    "Tramo lento"
                } else {
                    "Fin tramo"
                },
                self.label,
                elapsed.as_secs_f64()
            ));
        }
    }
}

fn window_id() -> egui::Id {
    egui::Id::unique("lagucam_diagnostics_open")
}
pub(crate) fn open(ctx: &egui::Context) {
    ctx.data_mut(|d| d.insert_temp(window_id(), true));
}
pub(crate) fn show(ctx: &egui::Context) {
    let mut opened = ctx.data(|d| d.get_temp::<bool>(window_id()).unwrap_or(false));
    if !opened {
        return;
    }
    let lines: Vec<String> = LOG
        .lock()
        .map(|log| log.iter().cloned().collect())
        .unwrap_or_default();
    egui::Window::new("Diagnóstico")
        .id(egui::Id::unique("lagucam_diagnostics_window"))
        .open(&mut opened)
        .default_width(700.0)
        .default_height(420.0)
        .show(ctx, |ui| {
            ui.horizontal(|ui| {
                if ui.button("Copiar registro").clicked() {
                    ctx.copy_text(lines.join("\n"));
                }
                if ui.button("Limpiar").clicked() {
                    if let Ok(mut log) = LOG.lock() {
                        log.clear();
                    }
                }
            });
            ui.weak("Registro de esta sesión · últimas 1024 entradas · horas UTC");
            let row_height = ui.text_style_height(&egui::TextStyle::Monospace);
            egui::ScrollArea::both().stick_to_bottom(true).show_rows(
                ui,
                row_height,
                lines.len(),
                |ui, rows| {
                    for i in rows {
                        ui.monospace(&lines[i]);
                    }
                },
            );
        });
    ctx.data_mut(|d| d.insert_temp(window_id(), opened));
    if opened {
        ctx.request_repaint_after(Duration::from_millis(500));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn bounded_log_keeps_latest() {
        let mut log = VecDeque::new();
        for i in 0..LIMIT + 2 {
            push(&mut log, i.to_string());
        }
        assert_eq!(log.len(), LIMIT);
        assert_eq!(log.front().map(String::as_str), Some("2"));
        push(&mut log, "á".repeat(LINE_LIMIT + 1));
        assert_eq!(log.back().unwrap().chars().count(), LINE_LIMIT);
    }
}
