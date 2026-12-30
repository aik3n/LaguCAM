//! Informes y previsualizacion comunes de operaciones CAM.
//! El despacho, la preparacion y el calculo pertenecen a strategies.
#[cfg(test)]
use crate::cam_execution::CamJob;
#[cfg(test)]
use crate::cam_results::CamResult;
use crate::cam_results::CamResults;
use crate::cam_session::CamSession;
#[cfg(test)]
use crate::cam_session::validation_operation_status;
#[cfg(test)]
use crate::operation_editor::OperationEditor;
use crate::operation_editor::validation_label;
use crate::strategies::StrategyResultDetails;
#[cfg(test)]
use crate::strategies::parallel::params::ParallelTestParameters as Parameters;
use crate::strategies::parallel::result::ParallelCalculationReport;
#[cfg(test)]
use crate::strategies::parallel::result::ParallelResultDetails;
#[cfg(test)]
use crate::{project::cam_provenance::CamProvenance, tools::cam_adapter::resolve_cutter};

use crate::project::{
    Project, cam_coordinates::WorkFrame, model::ModelReference, operations::OperationStatus,
};
#[cfg(test)]
use crate::stl::Bounds;
#[cfg(test)]
use crate::strategies::parallel::validation::validate as validate_parallel_toolpath;
#[cfg(test)]
use crate::{project::operations::OperationKind, tools::model::ToolLibrary};
#[cfg(test)]
use cam_libre_visor::cam_contract::CuttingConditions;
#[cfg(test)]
use cam_libre_visor::toolpath::RasterPattern;
#[cfg(test)]
use cam_libre_visor::toolpath::Toolpath;
use cam_libre_visor::toolpath_links::{PlannedMoveKind, PlannedToolpath};
#[cfg(test)]
use cam_libre_visor::toolpath_validation::ValidationReport;
use eframe::egui;
use glam::Vec3;
#[cfg(test)]
use std::time::Duration;
#[cfg(test)]
use std::{
    fs,
    path::PathBuf,
    sync::atomic::{AtomicUsize, Ordering},
};

// Solo visualizacion: nunca modifica los contactos ni los movimientos NC.
const CAM_PREVIEW_MOVE_BUDGET: usize = 50_000;

enum CamReportDetails {
    Rough(String),
    Parallel(ParallelCalculationReport),
}

impl CamReportDetails {
    fn full_text(&self) -> String {
        match self {
            Self::Parallel(report) => report.full_text(),
            Self::Rough(text) => text.clone(),
        }
    }
}

struct ReportFacts {
    metrics: Option<crate::cam_metrics::Metrics>,
    feed: Option<f64>,
    grid: Option<f64>,
    strategy: &'static str,
    trajectory: Vec<(&'static str, String)>,
    volume: Option<f64>,
    warnings: Vec<String>,
    valid: bool,
    experimental: bool,
    incomplete: bool,
}

impl ReportFacts {
    fn capture(cam: &CamSession, index: usize, outcome: &crate::cam_results::CamResult) -> Self {
        let mut f = Self {
            metrics: cam.results().report_metrics(index),
            feed: cam.results().conditions(index).and_then(|c| c.feed_mm_min),
            grid: cam.geometry_step_mm(),
            strategy: "",
            trajectory: vec![],
            volume: None,
            warnings: vec![],
            valid: outcome.is_simulation_eligible(),
            experimental: outcome.is_experimental(),
            incomplete: false,
        };
        let rows = &mut f.trajectory;
        match &outcome.details {
            StrategyResultDetails::RoughZ(d) => {
                f.strategy = "Desbaste Z";
                f.volume = d.removed_mm3;
                f.incomplete = d.incomplete || d.pending_access.is_some();
                rows.extend([
                    ("Capas", d.levels.to_string()),
                    ("Pasadas", d.main_passes.to_string()),
                    ("Complementos", d.complements.to_string()),
                ]);
                if let Some((n, _)) = &d.pending_access {
                    f.warnings.push(format!("{n} accesos pendientes"));
                } else if d.incomplete {
                    f.warnings.push("Cobertura incompleta".into());
                }
                if let Some([x, y, z]) = d.blocked_slot {
                    f.warnings.push(format!("Cálculo parcial: ranurado sostenido en X{x:.3} Y{y:.3} Z{z:.3} mm (modelo)"));
                    f.warnings.push(match &d.slot_report {
                        Some(path) => format!("Vista de la capa rechazada: {}", path.display()),
                        None => "No se pudo guardar la vista de ranurado; ver Diagnóstico".into(),
                    });
                }
                if d.unresolved_mm2 > 0. {
                    f.warnings.push(format!(
                        "Área residual estimada acumulada · {:.2} mm²",
                        d.unresolved_mm2
                    ));
                }
            }
            StrategyResultDetails::Rough3D(d) => {
                f.strategy = "Desbaste 3D";
                rows.extend([
                    ("Capas", d.levels.to_string()),
                    ("Anillos", d.loops.to_string()),
                    ("Entradas en rampa", d.ramp_entries.to_string()),
                    ("Entradas laterales", d.lateral_entries.to_string()),
                    ("Enlaces locales", d.local_links.to_string()),
                ]);
                if d.uncovered_free > 0 {
                    f.warnings
                        .push(format!("{} centros libres sin cubrir", d.uncovered_free));
                }
            }
            StrategyResultDetails::Adaptive(d) => {
                f.strategy = "Desbaste adaptativo";
                rows.extend([
                    ("Capas", d.levels.to_string()),
                    ("Frentes", d.fronts.to_string()),
                    ("Limpiezas", d.cleanup.to_string()),
                    ("Entradas", d.entries.to_string()),
                ]);
                if d.rest > 0. {
                    f.warnings.push(format!(
                        "Área residual accesible acumulada · {:.2} mm²",
                        d.rest
                    ));
                }
            }
            StrategyResultDetails::Parallel(d) => {
                f.strategy = "Paralelo";
                rows.extend([
                    ("Pasadas", d.lines_count.to_string()),
                    ("Muestras por línea", d.samples_per_line.to_string()),
                    ("Contactos", d.contacts.to_string()),
                ]);
            }
        }
        if let Some(m) = f.metrics {
            rows.extend([
                ("Movimientos", m.moves.to_string()),
                ("Retiradas", m.retracts.to_string()),
                ("Paradas solicitadas", m.stops.to_string()),
            ]);
        }
        if let Some(issue) = outcome.validation.issues.first() {
            f.warnings.push(issue.detail.clone());
        }
        f
    }
    fn section(ui: &mut egui::Ui, title: &str) {
        ui.add_space(6.);
        ui.label(
            egui::RichText::new(title)
                .strong()
                .color(ui.visuals().hyperlink_color),
        );
        ui.separator();
    }
    fn pairs(ui: &mut egui::Ui, rows: &[(&str, String)]) {
        for row in rows.chunks(2) {
            ui.columns(2, |cols| {
                for (col, (key, value)) in cols.iter_mut().zip(row) {
                    col.horizontal(|ui| {
                        ui.label(*key);
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            ui.monospace(value);
                        });
                    });
                }
            });
        }
    }
    fn status(&self) -> &'static str {
        if !self.valid {
            "Revisar"
        } else if self.incomplete {
            "Incompleto"
        } else if !self.warnings.is_empty() {
            "Con avisos"
        } else {
            "Calculado"
        }
    }
    fn show(&self, ui: &mut egui::Ui, operation: &str, validation: &str) {
        use egui::{Color32, RichText};
        let amber = if ui.visuals().dark_mode {
            Color32::from_rgb(255, 195, 95)
        } else {
            Color32::from_rgb(150, 80, 0)
        };
        let status = self.status();
        let color = if !self.valid {
            ui.visuals().error_fg_color
        } else if self.incomplete || !self.warnings.is_empty() {
            amber
        } else {
            ui.visuals().strong_text_color()
        };
        ui.horizontal_wrapped(|ui| {
            ui.strong(operation);
            ui.weak(self.strategy);
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.colored_label(color, status);
            });
        });
        if let Some(m) = self.metrics {
            let total = m.lengths.iter().sum::<f64>();
            let clock = m.minutes(self.feed).map_or_else(
                || "—".into(),
                |v| {
                    let s = (60. * v).round() as u64;
                    format!("{:02}:{:02}:{:02}", s / 3600, s / 60 % 60, s % 60)
                },
            );
            let third = self.volume.map_or_else(
                || ("Movimientos", m.moves.to_string()),
                |v| ("Retirado estimado", format!("{:.2} cm³", v / 1000.)),
            );
            let cards = [
                ("Tiempo estimado", clock),
                (
                    "Recorrido total",
                    if total >= 1000. {
                        format!("{:.2} m", total / 1000.)
                    } else {
                        format!("{total:.2} mm")
                    },
                ),
                third,
            ];
            ui.add_space(5.);
            ui.columns(3, |cols| {
                for (col, (key, v)) in cols.iter_mut().zip(cards) {
                    egui::Frame::default()
                        .fill(col.visuals().faint_bg_color)
                        .corner_radius(6)
                        .inner_margin(8)
                        .show(col, |ui| {
                            ui.set_width(ui.available_width());
                            ui.small(key);
                            ui.label(RichText::new(v).size(18.).strong());
                        });
                }
            });
            Self::section(ui, "Recorridos");
            let colors = [
                Color32::from_rgb(49, 182, 156),
                Color32::from_rgb(95, 154, 236),
                Color32::from_rgb(234, 159, 61),
                Color32::from_rgb(166, 127, 226),
                Color32::from_rgb(154, 165, 181),
            ];
            let (bar, _) =
                ui.allocate_exact_size(egui::vec2(ui.available_width(), 8.), egui::Sense::hover());
            let mut left = bar.left();
            egui::Grid::new("distances")
                .num_columns(3)
                .spacing([20., 2.])
                .show(ui, |ui| {
                    for (i, key) in [
                        "Corte",
                        "Aproximación",
                        "Retirada",
                        "Traslado controlado",
                        "Rápidos",
                    ]
                    .iter()
                    .enumerate()
                    {
                        let mm = m.lengths[i];
                        let ratio = if total > 0. { mm / total } else { 0. };
                        let right = left + bar.width() * ratio as f32;
                        if right > left {
                            ui.painter().rect_filled(
                                egui::Rect::from_min_max(
                                    egui::pos2(left, bar.top()),
                                    egui::pos2(right, bar.bottom()),
                                ),
                                0.,
                                colors[i],
                            );
                        }
                        left = right;
                        ui.horizontal(|ui| {
                            let (dot, _) =
                                ui.allocate_exact_size(egui::vec2(9., 9.), egui::Sense::hover());
                            ui.painter().circle_filled(dot.center(), 4., colors[i]);
                            ui.label(*key);
                        });
                        ui.monospace(format!("{mm:>10.1} mm"));
                        ui.monospace(format!("{:>5.1} %", 100. * ratio));
                        ui.end_row();
                    }
                });
        }
        Self::section(ui, "Trayectoria");
        Self::pairs(ui, &self.trajectory);
        Self::section(ui, "Cálculo");
        let mut rows = vec![(
            "Motor",
            if self.grid.is_some() {
                "Z-grid".into()
            } else {
                "Continuo".into()
            },
        )];
        if let Some(h) = self.grid {
            rows.push(("Resolución", format!("{h} mm")));
        }
        if let Some(v) = self.feed {
            rows.push(("Avance nominal", format!("{v} mm/min")));
        }
        if let Some(m) = self.metrics {
            rows.push(("Tiempo de cálculo", format!("{:.2} s", m.seconds)));
        }
        Self::pairs(ui, &rows);
        Self::section(ui, "Validación");
        ui.label(validation.split(" Detalle:").next().unwrap_or(validation));
        for w in &self.warnings {
            ui.colored_label(amber, w);
        }
        if self.experimental {
            ui.label("Solo simulación · Exportación NC deshabilitada");
        }
        ui.small("Tiempo CAM sin rápidos, aceleraciones ni pausas.");
    }
}

#[test]
fn report_renders_incomplete_coverage_separately() {
    let ctx = egui::Context::default();
    let mut facts = ReportFacts {
        metrics: Some(crate::cam_metrics::Metrics::default()),
        feed: Some(1000.),
        grid: Some(0.025),
        strategy: "Desbaste Z",
        trajectory: vec![("Capas", "20".into())],
        volume: Some(195640.),
        warnings: vec!["19 accesos pendientes".into()],
        valid: true,
        experimental: true,
        incomplete: true,
    };
    assert_eq!(facts.status(), "Incompleto");
    facts.valid = false;
    assert_eq!(facts.status(), "Revisar");
    facts.valid = true;
    for _ in 0..3 {
        let out = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(600., 750.),
                )),
                ..Default::default()
            },
            |ui| {
                facts.show(ui, "desbaste", "CORRECTA estructuralmente");
                assert!(ui.min_rect().width() < 610., "{:?}", ui.min_rect());
            },
        );
        assert!(!out.shapes.is_empty()); out.drop_without_applying_deltas();
    }
}


struct NamedCamReport {
    facts: ReportFacts,
    summary: String,
    operation: String,
    validation: String,
    report: CamReportDetails,
}

impl NamedCamReport {
    fn full_text(&self) -> String {
        format!(
            "[CAM OPERATION] name={:?} validation={:?}\n{}\n{}",
            self.operation,
            self.validation,
            self.summary,
            self.report.full_text()
        )
    }
}

#[derive(Default)]
pub struct CamPanel {
    last_reports: Vec<NamedCamReport>,
    report_group_pending: bool,
    operation_report: Option<NamedCamReport>,
    report_open: bool,
    report_copied: bool,
}

fn rough_summary(outcome: &crate::cam_results::CamResult, first_issue: &str) -> Option<String> {
    if let StrategyResultDetails::Rough3D(d) = &outcome.details {
        return Some(format!("Desbaste 3D · {} niveles ({} vacíos), {} anillos, {} movimientos · {} entradas de rampa, {} laterales, {} enlaces locales · corte {:.2} m, entrada {:.2} m, traslado {:.2} m, retirada {:.2} m · celdas-nivel bloqueadas por montaje {}, por axial {} · dominio libre {}, sin cobertura completa {} (centros sin cubrir {}) · celdas de bruto no acreditadas a Z final {} (incluye objetivo protegido) · {} · solo simulación.{}",
            d.levels,d.empty_levels,d.loops,outcome.linked.moves.len(),d.ramp_entries,d.lateral_entries,d.local_links,
            d.length_cut_mm/1000.,d.length_entry_mm/1000.,d.length_transfer_mm/1000.,d.length_retract_mm/1000.,
            d.blocked_mount,d.blocked_axial,d.free_cells,d.whole_uncovered_free,d.uncovered_free,d.final_stock_not_swept,
            validation_label(&outcome.validation),first_issue));
    }
    if let StrategyResultDetails::Adaptive(d) = &outcome.details {
        let message = format!(
            "Desbaste adaptativo · {} niveles · {} frentes · {} limpiezas · {} entradas superiores · pico estimado {:.1}% · residuo accesible estimado acumulado {:.2} mm² · solo simulación.{}",
            d.levels, d.fronts, d.cleanup, d.entries, d.peak, d.rest, first_issue
        );
        return Some(message);
    }
    if let StrategyResultDetails::RoughZ(details) = &outcome.details {
        let message = format!(
            "Desbaste Z · {} · residuo estimado acumulado {:.2} mm² · {} niveles, {} pasadas, {} complementos, {} movimientos; traslados locales {}, globales {}. Z final={:.3}, despeje Z={:.3}. Validacion: {}. Solo simulacion.{}",
            match (details.blocked_slot, &details.pending_access) {
                (Some([x, y, z]), _) => format!("parcial · ranurado sostenido en X{x:.3} Y{y:.3} Z{z:.3} mm (modelo)"),
                (None, Some((count, samples))) => format!(
                    "incompleto · material sin acceso con la entrada elegida · {count} intentos pendientes · ejemplos en mm ({samples})"
                ),
                (None, None) if details.incomplete => "incompleto".into(),
                (None, None) => "cota final alcanzada".into(),
            },
            details.unresolved_mm2,
            details.levels,
            details.main_passes,
            details.complements,
            outcome.linked.moves.len(),
            details.raised_transfers,
            details.global_transfers,
            outcome.linked.reference_z,
            outcome.linked.clearance_z,
            validation_label(&outcome.validation),
            first_issue,
        );
        return Some(message);
    }
    None
}
impl CamPanel {
    pub fn clear_source(&mut self) {
        self.last_reports.clear();
        self.report_group_pending = false;
        self.operation_report = None;
        self.report_open = false;
        self.report_copied = false;
    }

    /// Una nueva peticion CAM inicia un grupo, pero conserva el ultimo informe
    /// hasta que haya un resultado nuevo. No depende de la ventana modal.
    pub fn begin_report_group(&mut self) {
        self.report_group_pending = true;
        self.operation_report = None;
        self.report_open = false;
    }

    pub(crate) fn result_published(
        &mut self,
        cam: &mut CamSession,
        index: usize,
        project: &Project,
        show_report: bool,
    ) {
        // La publicacion y el estado ya pertenecen a la sesion comun.
        // La presentacion conserva los detalles propios de cada estrategia.
        let outcome = cam.results().get(&index).expect("Resultado CAM publicado");
        let first_issue = outcome
            .validation
            .issues
            .first()
            .map(|issue| format!(" Detalle: {}", issue.detail))
            .unwrap_or_default();
        if let Some(message) = rough_summary(outcome, &first_issue) {
            if self.report_group_pending {
                self.last_reports.clear();
                self.report_group_pending = false;
            }
            self.last_reports.push(NamedCamReport {
                operation: project.operations.items[index].name.clone(),
                summary: cam.results().summary(index, cam.geometry_step_mm()),
                facts: ReportFacts::capture(cam, index, outcome),
                validation: validation_label(&outcome.validation).to_string(),
                report: CamReportDetails::Rough(message.clone()),
            });
            self.operation_report = None;
            self.report_open = show_report;
            self.report_copied = false;
            cam.set_message(message);
            return;
        }
        let details = outcome.details.parallel().expect("Resultado paralelo");
        let message = format!(
            "{} pasadas, {} puntos por pasada, {} contactos. {}. Aproximacion Z={:.3}, despeje Z={:.3}. Validacion: {}.{}",
            details.lines_count,
            details.samples_per_line,
            details.contacts,
            details.toolpath.pattern.label(),
            outcome.linked.approach_z,
            outcome.linked.clearance_z,
            validation_label(&outcome.validation),
            first_issue,
        );
        if let Some(report) = details.calculation_report.as_ref().cloned() {
            if self.report_group_pending {
                self.last_reports.clear();
                self.report_group_pending = false;
            }
            let operation = project
                .operations
                .items
                .get(index)
                .map_or_else(|| format!("Operación {}", index + 1), |op| op.name.clone());
            self.last_reports.push(NamedCamReport {
                operation,
                summary: cam.results().summary(index, cam.geometry_step_mm()),
                facts: ReportFacts::capture(cam, index, outcome),
                validation: format!("{}{}", validation_label(&outcome.validation), first_issue),
                report: CamReportDetails::Parallel(report),
            });
            self.operation_report = None;
            self.report_open = show_report;
            self.report_copied = false;
        }
        cam.set_message(message);
    }

    pub(crate) fn has_calculation_report(&self, cam: &CamSession) -> bool {
        !self.last_reports.is_empty() && !cam.calculation_running()
    }

    pub(crate) fn open_calculation_report(&mut self, cam: &CamSession) {
        if self.has_calculation_report(cam) {
            self.operation_report = None;
            self.report_open = true;
            self.report_copied = false;
        }
    }

    pub(crate) fn open_operation_report(
        &mut self,
        cam: &CamSession,
        index: usize,
        project: &Project,
    ) -> Result<(), String> {
        if cam.calculation_running() {
            return Err("Espera a que termine el calculo CAM".into());
        }
        let operation = project
            .operations
            .items
            .get(index)
            .ok_or("Operacion inexistente")?;
        let outcome = cam
            .results()
            .get(&index)
            .ok_or("No hay resumen vigente para esta operacion")?;
        let report = match &outcome.details {
            StrategyResultDetails::Parallel(details) => CamReportDetails::Parallel(
                details
                    .calculation_report
                    .as_ref()
                    .cloned()
                    .ok_or("No hay resumen para esta operacion")?,
            ),
            StrategyResultDetails::Adaptive(_) | StrategyResultDetails::RoughZ(_) | StrategyResultDetails::Rough3D(_) => {
                CamReportDetails::Rough(rough_summary(outcome, "").unwrap_or_default())
            }
        };
        let first_issue = outcome
            .validation
            .issues
            .first()
            .map(|issue| format!(" Detalle: {}", issue.detail))
            .unwrap_or_default();
        self.operation_report = Some(NamedCamReport {
            operation: operation.name.clone(),
            summary: cam.results().summary(index, cam.geometry_step_mm()),
                facts: ReportFacts::capture(cam, index, outcome),
            validation: format!("{}{}", validation_label(&outcome.validation), first_issue),
            report,
        });
        self.report_open = true;
        self.report_copied = false;
        Ok(())
    }

    pub(crate) fn show_calculation_report(&mut self, cam: &CamSession, ctx: &egui::Context) {
        if !self.report_open || cam.calculation_running() {
            return;
        }
        let entries = self
            .operation_report
            .as_ref()
            .map(std::slice::from_ref)
            .unwrap_or(self.last_reports.as_slice());
        if entries.is_empty() {
            return;
        }
        let mut copied = self.report_copied;
        let modal =
            egui::Modal::new(egui::Id::unique("lagucam_cam_calculation_report")).show(ctx, |ui| {
                ui.set_width((ctx.content_rect().width() - 52.).clamp(300., 570.));
                let mut close = false;
                ui.horizontal(|ui| {
                    ui.heading("Resultados de mecanizado");
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        close =
                            crate::icons::button(ui, crate::icons::CLOSE, true, "Cerrar").clicked();
                    });
                });
                ui.separator();
                egui::ScrollArea::vertical()
                    .max_height((ctx.content_rect().height() - 152.).clamp(140., 670.))
                    .show(ui, |ui| {
                        for (i, entry) in entries.iter().enumerate() {
                            ui.push_id(i, |ui| {
                                entry.facts.show(ui,&entry.operation,&entry.validation);
                                ui.collapsing("Detalles técnicos", |ui| {
                                let CamReportDetails::Parallel(r) = &entry.report else {
                                    ui.label(entry.report.full_text());
                                    return;
                                };
                                let t = &r.timings;
                                let resolution = r.geometry_step_mm.map_or_else(
                                    || "Continua (STL)".to_owned(),
                                    |v| format!("{v} mm"),
                                );
                                egui::Grid::new("cam_report_summary")
                                    .num_columns(2)
                                    .striped(true)
                                    .show(ui, |ui| {
                                        for (label, value) in [
                                            ("Motor", r.engine().to_owned()),
                                            ("Trabajadores", r.workers.to_string()),
                                            ("Resolución geométrica", resolution),
                                            ("Herramienta", r.tool_label()),
                                            (
                                                "Sobrematerial",
                                                format!("{} mm", r.params.allowance_mm),
                                            ),
                                            (
                                                "Paso transversal / longitudinal",
                                                format!(
                                                    "{} / {} mm",
                                                    r.params.stepover, r.params.longitudinal
                                                ),
                                            ),
                                            ("Pasadas", r.passes.to_string()),
                                            (
                                                "Contactos / consultas",
                                                format!("{} / {}", r.hits, r.queries),
                                            ),
                                            ("Preparación", format!("{:.2} s", t.prepare)),
                                            ("Contactos", format!("{:.2} s", t.contacts)),
                                            ("Trayectoria", format!("{:.2} s", t.trajectory)),
                                            ("Planificación", format!("{:.2} s", t.planning)),
                                            ("Validación", format!("{:.2} s", t.validation)),
                                            ("Consultas/s", format!("{:.0}", r.queries_per_sec())),
                                        ] {
                                            ui.label(label);
                                            ui.label(value);
                                            ui.end_row();
                                        }
                                    });
                                    ui.monospace(r.full_text());
                                });
                            });
                            if i + 1 < entries.len() {
                                ui.separator();
                            }
                        }
                    });
                ui.separator();
                ui.horizontal(|ui| {
                    if ui.button("Copiar al portapapeles").clicked() {
                        ctx.copy_text(
                            entries
                                .iter()
                                .map(NamedCamReport::full_text)
                                .collect::<Vec<_>>()
                                .join("\n\n"),
                        );
                        copied = true;
                    }
                    if copied {
                        ui.small("Copiado");
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        close |= ui.button("Cerrar").clicked();
                    });
                });
                close
            });
        self.report_copied = copied;
        if modal.inner || modal.should_close() {
            self.report_open = false;
            self.operation_report = None;
        }
    }

    /// Una pareja de SOLIDOS 3D por operacion visible, usando los extremos reales
    /// de la secuencia. El visor normaliza las coordenadas solo para el render.
    pub(crate) fn marker_instances_3d(
        results: &CamResults,
        model: &ModelReference,
        project: &Project,
    ) -> Vec<crate::cam_markers_3d::Marker3d> {
        use crate::cam_markers_3d::{Marker3d, MarkerKind};
        let mut markers = Vec::with_capacity(results.len().saturating_mul(2));
        let mut indices: Vec<usize> = results.keys().copied().collect();
        indices.sort_unstable();
        for index in indices {
            if !project
                .operations
                .items
                .get(index)
                .is_some_and(|op| op.visible)
            {
                continue;
            }
            let path = &results[&index].linked;
            let Some((first, last)) = operation_marker_positions(path) else {
                continue;
            };
            if let (Some(start), Some(finish)) =
                (model.visual_point(first), model.visual_point(last))
            {
                markers.push(Marker3d {
                    position: start,
                    kind: MarkerKind::StartCone,
                    direction: first_marker_motion_direction(path, model),
                });
                markers.push(Marker3d {
                    position: finish,
                    kind: MarkerKind::FinishSphere,
                    direction: Vec3::Z,
                });
            }
        }
        markers
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "Contrato de render existente: camara y contexto explicitos; no modificar la geometria"
    )]
    pub(crate) fn paint(
        results: &CamResults,
        ui: &egui::Ui,
        rect: egui::Rect,
        model: &ModelReference,
        project: &Project,
        show_planner_links: bool,
        yaw: f32,
        pitch: f32,
        zoom: f32,
        pan: Vec3,
        projection: crate::navigation::Projection,
    ) {
        if results.is_empty() {
            return;
        }
        let mvp = crate::navigation::view_projection_mode(
            yaw,
            pitch,
            zoom,
            rect.width() / rect.height().max(1.0),
            pan,
            projection,
        );
        let painter = ui.painter().with_clip_rect(rect);
        let project_point = |xyz: [f64; 3]| -> Option<egui::Pos2> {
            let pos = model.visual_point(xyz)?;
            let clip = mvp * pos.extend(1.0);
            if !clip.is_finite() || clip.w <= 0.0 {
                return None;
            }
            let ndc = clip.truncate() / clip.w;
            if !ndc.is_finite()
                || ndc.x.abs() > 1.0
                || ndc.y.abs() > 1.0
                || !(-1.0..=1.0).contains(&ndc.z)
            {
                return None;
            }
            Some(
                rect.center()
                    + egui::vec2(ndc.x * rect.width() * 0.5, -ndc.y * rect.height() * 0.5),
            )
        };
        let mut indices: Vec<_> = results.keys().copied().collect();
        indices.sort_unstable();
        for index in indices {
            if !project
                .operations
                .items
                .get(index)
                .is_some_and(|op| op.visible)
            {
                continue;
            }
            let result = &results[&index];
            let blue = egui::Color32::from_rgb(45, 150, 250);
            let red = egui::Color32::from_rgb(244, 66, 76);
            // Pintar primero enlaces propuestos azules y despues movimientos
            // controlados rojos. No implican que un G0 sea seguro en maquina.
            let stride = result
                .linked
                .moves
                .len()
                .div_ceil(CAM_PREVIEW_MOVE_BUDGET)
                .max(1);
            for rapid_pass in [true, false] {
                for movement in result.linked.moves.iter().step_by(stride) {
                    let rapid = movement.kind == PlannedMoveKind::RapidTraverse;
                    if rapid != rapid_pass {
                        continue;
                    }
                    if let (Some(a), Some(b)) =
                        (project_point(movement.from), project_point(movement.to))
                    {
                        let color = if rapid { blue } else { red };
                        painter.line_segment([a, b], egui::Stroke::new(1.8, color));
                    }
                }
            }
        }
        if show_planner_links {
            let links = planner_preview_links(project, |index| {
                let (path, _) = results.nc_result(index)?;
                let (first, last) = operation_marker_positions(path)?;
                if first[2] != path.clearance_z || last[2] != path.clearance_z {
                    return None;
                }
                Some((first, last))
            });
            let green = egui::Color32::from_rgb(40, 220, 95);
            for (from, to) in links {
                if let (Some(a), Some(b)) = (project_point(from), project_point(to)) {
                    painter.line_segment([a, b], egui::Stroke::new(2.2, green));
                }
            }
        }
        painter.text(
            rect.left_top() + egui::vec2(12.0, 64.0),
            egui::Align2::LEFT_TOP,
            format!(
                "CAM · {} operaciones · G0 AZUL · movimientos controlados ROJO{} · NO ejecutar",
                results.len(),
                if show_planner_links {
                    " · enlaces VERDES"
                } else {
                    ""
                }
            ),
            egui::FontId::monospace(12.0),
            egui::Color32::WHITE,
        );
    }
}

/// Proyecta los enlaces neutrales del planificador sin copiar trayectorias CAM.
/// Solo consume extremos de operaciones activas y listas, en orden de proyecto.
/// Una activa pendiente interrumpe la cadena: no se inventan saltos sobre ella.
/// Solo se dibuja el enlace de entrada si su operacion de destino es visible.
/// Una operacion oculta sigue participando en la cadena de extremos activos.
fn planner_preview_links(
    project: &Project,
    mut endpoints: impl FnMut(usize) -> Option<([f64; 3], [f64; 3])>,
) -> Vec<([f64; 3], [f64; 3])> {
    let (Some(model), Some(stock)) = (&project.model, &project.stock) else {
        return Vec::new();
    };
    let Ok(frame) = WorkFrame::new(&project.origin, stock, &model.bounds) else {
        return Vec::new();
    };
    let mut links = Vec::new();
    let mut previous: Option<[f64; 3]> = None;
    for (index, operation) in project.operations.items.iter().enumerate() {
        if !operation.active {
            continue;
        }
        if operation.status != OperationStatus::Ready {
            previous = None;
            continue;
        }
        let current = endpoints(index).and_then(|(first, last)| {
            // Mismo contrato que el NC conjunto: inicio y fin en despeje.
            if first[2] != last[2] {
                return None;
            }
            Some((
                frame.model_to_work(first).ok()?,
                frame.model_to_work(last).ok()?,
            ))
        });
        let Some((first, last)) = current else {
            previous = None;
            continue;
        };
        if operation.visible
            && let Some(from) = previous
        {
            let planned = cam_libre_visor::cam_plan::transition(from, first, from[2], first[2]);
            for movement in planned.into_iter().flatten() {
                let Ok(a) =
                    project
                        .origin
                        .work_to_model(stock, &model.bounds, movement.from_work_mm)
                else {
                    continue;
                };
                let Ok(b) = project
                    .origin
                    .work_to_model(stock, &model.bounds, movement.to_work_mm)
                else {
                    continue;
                };
                links.push((a, b));
            }
        }
        previous = Some(last);
    }
    links
}

#[cfg(test)]
mod planner_preview_tests {
    use super::*;

    fn fixture() -> (Project, [([f64; 3], [f64; 3]); 3]) {
        let mut project = Project::default();
        let bounds = Bounds {
            min: [0.0; 3],
            max: [10.0; 3],
        };
        project.model = Some(ModelReference {
            name: "links.stl".into(),
            bounds,
            raw_bounds: bounds,
            triangles: 1,
            size_bytes: 134,
        });
        project.stock = Some(crate::project::stock::Stock::from_bounds(&bounds));
        for _ in 0..3 {
            let i = project.operations.add_new().unwrap();
            project.operations.items[i].status = OperationStatus::Ready;
            project.operations.items[i].active = true;
        }
        (
            project,
            [
                ([0.0, 1.0, 20.0], [1.0, 1.0, 20.0]),
                ([3.0, 3.0, 20.0], [4.0, 3.0, 20.0]),
                ([6.0, 6.0, 20.0], [7.0, 6.0, 20.0]),
            ],
        )
    }

    #[test]
    fn links_follow_destination_visibility_without_changing_active_order() {
        let (mut project, mut ends) = fixture();
        let expected = vec![(ends[0].1, ends[1].0), (ends[1].1, ends[2].0)];
        for mask in 0..8 {
            for (i, op) in project.operations.items.iter_mut().enumerate() {
                op.visible = mask & (1 << i) != 0;
            }
            let visible: Vec<_> = expected
                .iter()
                .copied()
                .enumerate()
                .filter_map(|(i, link)| (mask & (1 << (i + 1)) != 0).then_some(link))
                .collect();
            assert_eq!(planner_preview_links(&project, |i| Some(ends[i])), visible);
        }
        // Desactivar no equivale a ocultar: el plan enlaza la anterior activa.
        project.operations.items[1].visible = false;
        project.operations.items[1].active = false;
        assert_eq!(
            planner_preview_links(&project, |i| Some(ends[i])),
            vec![(ends[0].1, ends[2].0)]
        );
        project.operations.items[1].active = true;
        project.operations.items[1].visible = true;
        assert!(project.operations.move_item(1, 2));
        ends.swap(1, 2);
        assert_eq!(
            planner_preview_links(&project, |i| Some(ends[i])),
            vec![(ends[0].1, ends[1].0), (ends[1].1, ends[2].0)]
        );
    }

    #[test]
    fn pending_missing_and_coincident_endpoints_do_not_invent_links() {
        let (mut project, mut ends) = fixture();
        project.operations.items[1].status = OperationStatus::NotCalculated;
        assert!(planner_preview_links(&project, |i| Some(ends[i])).is_empty());
        // Ocultar una activa pendiente no permite inventar un enlace sobre ella.
        project.operations.items[1].visible = false;
        assert!(planner_preview_links(&project, |i| Some(ends[i])).is_empty());
        project.operations.items[1].visible = true;
        project.operations.items[1].status = OperationStatus::Ready;
        assert!(planner_preview_links(&project, |i| (i != 1).then_some(ends[i])).is_empty());
        ends[1].0 = ends[0].1;
        ends[2].0 = ends[1].1;
        assert!(planner_preview_links(&project, |i| Some(ends[i])).is_empty());
    }

    #[test]
    fn preview_links_survive_yaw_but_not_unsupported_tilt() {
        let (mut project, ends) = fixture();
        project.origin.rotation_degrees[2] = 37.0;
        let links = planner_preview_links(&project, |i| Some(ends[i]));
        let expected = [(ends[0].1, ends[1].0), (ends[1].1, ends[2].0)];
        assert_eq!(links.len(), expected.len());
        for ((a, b), (x, y)) in links.into_iter().zip(expected) {
            for i in 0..3 {
                assert!((a[i] - x[i]).abs() < 1e-10);
                assert!((b[i] - y[i]).abs() < 1e-10);
            }
        }
        project.origin.rotation_degrees[0] = 15.0;
        assert!(planner_preview_links(&project, |i| Some(ends[i])).is_empty());
    }
}

/// Los extremos pertenecen a la secuencia TOTAL de movimientos de la operacion,
/// no al inicio/final de cada pasada ni al primer/ultimo punto de corte.
/// Direccion 3D del primer movimiento efectivo, no la orientacion de camara.
/// La malla del cono tiene base en el inicio y punta en el sentido de avance.
fn first_marker_motion_direction(path: &PlannedToolpath, model: &ModelReference) -> Vec3 {
    for movement in &path.moves {
        let (Some(from), Some(to)) = (
            model.visual_point(movement.from),
            model.visual_point(movement.to),
        ) else {
            continue;
        };
        let delta = to - from;
        if delta.is_finite() && delta.length_squared() > 1.0e-12 {
            return delta.normalize();
        }
    }
    // Si no hay ningun desplazamiento representable, usar la vertical de entrada.
    Vec3::NEG_Z
}

fn operation_marker_positions(path: &PlannedToolpath) -> Option<([f64; 3], [f64; 3])> {
    Some((path.moves.first()?.from, path.moves.last()?.to))
}

#[cfg(test)]
mod cone_direction_tests {
    use super::*;
    use cam_libre_visor::toolpath_links::PlannedMove;

    fn reference() -> ModelReference {
        ModelReference {
            name: "marker_test".into(),
            bounds: Bounds {
                min: [0.0, 0.0, 0.0],
                max: [10.0, 10.0, 10.0],
            },
            raw_bounds: Bounds {
                min: [0.0, 0.0, 0.0],
                max: [10.0, 10.0, 10.0],
            },
            triangles: 1,
            size_bytes: 0,
        }
    }

    #[test]
    fn cone_points_along_first_nonzero_motion_not_upwards() {
        let path = PlannedToolpath {
            moves: vec![
                PlannedMove {
                    kind: PlannedMoveKind::Approach,
                    from: [2.0, 3.0, 8.0],
                    to: [2.0, 3.0, 8.0],
                    pass_index: 0,
                    feed_mm_min: None,
                    stop_after: false,
                },
                PlannedMove {
                    kind: PlannedMoveKind::Approach,
                    from: [2.0, 3.0, 8.0],
                    to: [2.0, 3.0, 6.0],
                    pass_index: 0,
                    feed_mm_min: None,
                    stop_after: false,
                },
            ],
            ..Default::default()
        };
        assert_eq!(
            first_marker_motion_direction(&path, &reference()),
            Vec3::NEG_Z
        );
        let horizontal = PlannedToolpath {
            moves: vec![PlannedMove {
                kind: PlannedMoveKind::Cutting,
                from: [2.0, 3.0, 6.0],
                to: [4.0, 3.0, 6.0],
                pass_index: 0,
                feed_mm_min: None,
                stop_after: false,
            }],
            ..Default::default()
        };
        assert_eq!(
            first_marker_motion_direction(&horizontal, &reference()),
            Vec3::X
        );
        assert_eq!(
            first_marker_motion_direction(&PlannedToolpath::default(), &reference()),
            Vec3::NEG_Z
        );
    }
}

#[cfg(test)]
mod operation_editor_tabs_tests {
    use super::*;

    #[test]
    fn calculate_without_strategy_refuses_to_start() {
        let mut project = Project::default();
        let index = project.operations.add_new().unwrap();
        let mut cam = CamSession::default();
        let error = crate::strategies::calculate_operation(
            &mut cam,
            index,
            &mut project,
            None,
            &ToolLibrary::default(),
            &egui::Context::default(),
        )
        .unwrap_err();
        assert!(error.contains("estrategia"));
        assert!(!cam.calculation_running());
    }
}

#[cfg(test)]
mod library_sync_tests {
    use super::*;
    use crate::tools::model::{Tool, ToolGeometry, ToolKind};

    pub(super) fn fixture() -> (Project, ToolLibrary, String, usize, PathBuf, CamProvenance) {
        let mut lib = ToolLibrary::default();
        let mut tool = Tool::blank(ToolKind::BallNose);
        tool.name = "Esferica".into();
        tool.geometry = ToolGeometry::BallNose {
            cutting_diameter_mm: 4.0,
        };
        tool.cutting_length_mm = 15.0;
        tool.shank_diameter_mm = 4.0;
        tool.total_length_mm = 30.0;
        let id = lib.add(tool).unwrap();
        let signature = resolve_cutter(&lib, Some(&id), 1.0).unwrap().signature;
        let mut project = Project::default();
        let bounds = Bounds {
            min: [0.0; 3],
            max: [3.0; 3],
        };
        project.model = Some(crate::project::model::ModelReference {
            name: "patron.stl".into(),
            bounds,
            raw_bounds: bounds,
            triangles: 1,
            size_bytes: 134,
        });
        project.stock = Some(crate::project::stock::Stock::from_bounds(&bounds));
        let index = project.operations.add_new().unwrap();
        project.operations.items[index].kind = OperationKind::ParallelTest(Parameters::default());
        project.operations.items[index].conditions =
            crate::project::operations::default_cutting_conditions();
        project.operations.items[index].tool_id = Some(id.clone());
        project.operations.items[index].status = OperationStatus::Ready;
        static NEXT_FIXTURE: AtomicUsize = AtomicUsize::new(0);
        let stl_path = std::env::temp_dir().join(format!(
            "lagucam_p1a_sync_{}_{}.stl",
            std::process::id(),
            NEXT_FIXTURE.fetch_add(1, Ordering::Relaxed)
        ));
        let mut bytes = vec![0u8; 134];
        bytes[80..84].copy_from_slice(&1u32.to_le_bytes());
        fs::write(&stl_path, bytes).unwrap();
        let provenance =
            CamProvenance::capture(&project, index, &stl_path, signature, None).unwrap();
        (project, lib, id, index, stl_path, provenance)
    }

    #[test]
    fn changing_geometry_or_deleting_tool_invalidates_cached_preview() {
        let (mut project, mut lib, id, index, stl_path, provenance) = fixture();
        let mut cam = CamSession::default();
        cam.results_mut().publish(
            index,
            CamResult {
                linked: PlannedToolpath::default(),
                validation: ValidationReport::default(),
                conditions: CuttingConditions::default(),
                export_policy: crate::cam_results::NcExportPolicy::Allowed,
                details: StrategyResultDetails::Parallel(ParallelResultDetails {
                    calculation_report: None,
                    toolpath: Toolpath::default(),
                    contacts: 0,
                    lines_count: 0,
                    samples_per_line: 0,
                }),
            },
            provenance,
        );
        cam.sync_tools(&mut project, &lib);
        assert!(cam.results().contains_key(&index));

        let mut updated = lib.get(&id).unwrap().clone();
        updated.name = "Nuevo nombre".into();
        lib.replace(updated).unwrap();
        cam.sync_tools(&mut project, &lib);
        assert!(cam.results().contains_key(&index));

        let mut updated = lib.get(&id).unwrap().clone();
        updated.geometry = ToolGeometry::BallNose {
            cutting_diameter_mm: 6.0,
        };
        lib.replace(updated).unwrap();
        cam.sync_tools(&mut project, &lib);
        assert!(!cam.results().contains_key(&index));
        assert!(matches!(
            project.operations.items[index].status,
            OperationStatus::NotCalculated
        ));
        fs::remove_file(stl_path).unwrap();
    }
}

#[cfg(test)]
mod global_marker_tests {
    use super::*;

    #[test]
    fn markers_follow_first_and_last_move_even_with_two_zigzag_passes() {
        let rows = vec![
            vec![Some([0.0, 0.0, 1.0]), Some([1.0, 0.0, 1.0])],
            vec![Some([0.0, 1.0, 2.0]), Some([1.0, 1.0, 2.0])],
        ];
        let path =
            Toolpath::from_contact_grid_with_pattern(rows, 4, RasterPattern::Zigzag).unwrap();
        let movements = crate::strategies::parallel::links::build(&path, 3.0, 2.0, 10.0).unwrap();
        assert_eq!(
            operation_marker_positions(&movements),
            Some(([0.0, 0.0, 13.0], [0.0, 1.0, 13.0]))
        );
        assert!(movements.moves.len() > 2);
    }

    #[test]
    fn empty_operation_has_no_start_or_finish_marker() {
        assert!(operation_marker_positions(&PlannedToolpath::default()).is_none());
    }
}

#[cfg(test)]
mod validation_integration_tests {
    use super::*;

    fn make_raster(with_cuts: bool) -> Toolpath {
        let points = if with_cuts {
            vec![vec![Some([0.0, 0.0, 1.0]), Some([1.0, 0.0, 1.5])]]
        } else {
            vec![vec![None, None]]
        };
        Toolpath::from_contact_grid_with_pattern(points, 2, RasterPattern::Unidirectional).unwrap()
    }

    fn test_outcome(with_cuts: bool) -> CamResult {
        let toolpath = make_raster(with_cuts);
        let linked = crate::strategies::parallel::links::build(&toolpath, 4.0, 2.0, 10.0).unwrap();
        let validation = validate_parallel_toolpath(&linked);
        CamResult {
            linked,
            validation,
            conditions: CuttingConditions::default(),
            export_policy: crate::cam_results::NcExportPolicy::Allowed,
            details: StrategyResultDetails::Parallel(ParallelResultDetails {
                calculation_report: None,
                toolpath,
                contacts: if with_cuts { 2 } else { 0 },
                lines_count: 1,
                samples_per_line: 2,
            }),
        }
    }

    #[test]
    fn generated_cutting_path_has_a_report_and_ready_status() {
        let result = test_outcome(true);
        assert!(result.validation.is_structurally_valid());
        assert_eq!(result.validation.checked_moves, result.linked.moves.len());
        assert!(result.validation.cutting_moves > 0);
        assert_eq!(
            validation_operation_status(&result.validation),
            OperationStatus::Ready
        );
        assert_eq!(
            validation_label(&result.validation),
            "CORRECTA estructuralmente"
        );
    }

    #[test]
    fn invalid_toolpath_is_reported_without_changing_geometry() {
        let mut result = test_outcome(true);
        let untouched = result.linked.clone();
        result.linked.moves[0].to[0] += 1.0; // aproximacion oblicua, invalida
        result.validation = validate_parallel_toolpath(&result.linked);
        assert_eq!(
            validation_operation_status(&result.validation),
            OperationStatus::Error
        );
        assert!(
            result
                .validation
                .issues
                .iter()
                .any(|x| x.move_index == Some(0))
        );
        assert_eq!(
            result.details.parallel().unwrap().toolpath.contact_points,
            2
        );
        assert_ne!(result.linked, untouched); // la alteracion proviene solo del test
    }

    #[test]
    fn no_cut_is_a_warning_and_never_marked_ready() {
        let result = test_outcome(false);
        assert!(result.validation.is_structurally_valid());
        assert_eq!(result.validation.cutting_moves, 0);
        assert_eq!(
            validation_operation_status(&result.validation),
            OperationStatus::NotCalculated
        );
        assert_eq!(
            validation_label(&result.validation),
            "SIN MECANIZADO (aviso)"
        );
    }

    #[test]
    fn cam_executor_reports_real_progress_and_delivers_result() {
        let (_project, _library, _tool_id, _index, stl_path, provenance) =
            super::library_sync_tests::fixture();
        let (tx, rx) = std::sync::mpsc::channel();
        let job = CamJob::start(
            "lagucam-cam-executor-test",
            &["Preparar", "Calcular"],
            1,
            2,
            provenance,
            None,
            |_, _, _, progress, phases| {
                phases.advance(1);
                progress.store(2, Ordering::Relaxed);
                Ok(test_outcome(true))
            },
            move || {
                let _ = tx.send(());
            },
        )
        .unwrap();
        rx.recv_timeout(Duration::from_secs(5)).unwrap();
        assert_eq!(job.progress(), (2, 2));
        assert_eq!(job.phases().active_index(), None);
        assert!(job.eta_seconds(false).is_none());
        assert!(job.poll().unwrap().unwrap().validation.cutting_moves > 0);
        assert!(job.take_cache().is_none());
        fs::remove_file(stl_path).unwrap();
    }

    #[test]
    fn cancelled_cam_executor_is_discarded_by_session() {
        let (mut project, library, _tool_id, index, stl_path, provenance) =
            super::library_sync_tests::fixture();
        let (gate_tx, gate_rx) = std::sync::mpsc::channel();
        let (done_tx, done_rx) = std::sync::mpsc::channel();
        let job = CamJob::start(
            "lagucam-cam-cancel-test",
            &["Calcular"],
            0,
            1,
            provenance,
            None,
            move |_, _, token, _, _| {
                gate_rx
                    .recv_timeout(Duration::from_secs(5))
                    .map_err(|e| e.to_string())?;
                assert!(token.load(Ordering::Relaxed));
                // Incluso si el trabajo entrega exito tardio, no se publica.
                Ok(test_outcome(true))
            },
            move || {
                let _ = done_tx.send(());
            },
        )
        .unwrap();
        let mut cam = CamSession::default();
        cam.accept_job(index, job, &mut project).unwrap();
        cam.cancel_current_calculation();
        gate_tx.send(()).unwrap();
        done_rx.recv_timeout(Duration::from_secs(5)).unwrap();
        assert_eq!(cam.poll(&mut project, &library), None);
        assert!(!cam.calculation_running());
        assert!(cam.results().is_empty());
        assert_eq!(
            project.operations.items[index].status,
            OperationStatus::NotCalculated
        );
        fs::remove_file(stl_path).unwrap();
    }

    #[test]
    fn common_session_publishes_to_remapped_index_and_invalidates_changed_operation() {
        let (mut project, library, _, index, stl_path, provenance) =
            super::library_sync_tests::fixture();
        let second = project.operations.items[index].clone();
        project.operations.items.push(second);
        let (done_tx, done_rx) = std::sync::mpsc::channel();
        let job = CamJob::start(
            "lagucam-cam-session-test",
            &["Calcular"],
            0,
            1,
            provenance,
            None,
            |_, _, _, _, _| Ok(test_outcome(true)),
            move || {
                let _ = done_tx.send(());
            },
        )
        .unwrap();
        let mut cam = CamSession::default();
        cam.accept_job(index, job, &mut project).unwrap();
        assert_eq!(
            project.operations.items[index].status,
            OperationStatus::NotCalculated
        );
        cam.operation_moved(0, 1);
        project.operations.move_item(0, 1);
        assert!(cam.is_calculating(1));
        done_rx.recv_timeout(Duration::from_secs(5)).unwrap();
        cam.sync_tools(&mut project, &library);
        assert_eq!(cam.poll(&mut project, &library), Some(1));
        assert_eq!(project.operations.items[1].status, OperationStatus::Ready);
        assert!(cam.results().nc_result_id(1).is_some());
        assert!(cam.results().get(&0).is_none());
        if let OperationKind::ParallelTest(p) = &mut project.operations.items[1].kind {
            p.stepover += 0.1;
        }
        cam.sync_tools(&mut project, &library);
        assert!(cam.results().is_empty());
        assert_eq!(
            project.operations.items[1].status,
            OperationStatus::NotCalculated
        );
        fs::remove_file(stl_path).unwrap();
    }

    #[test]
    fn publication_rejects_stale_geometry_without_ui_sync() {
        let (mut project, library, _, index, stl_path, provenance) =
            super::library_sync_tests::fixture();
        let (done_tx, done_rx) = std::sync::mpsc::channel();
        let job = CamJob::start(
            "lagucam-publish-stale",
            &["Calcular"],
            0,
            1,
            provenance,
            None,
            |_, _, _, _, _| Ok(test_outcome(true)),
            move || {
                let _ = done_tx.send(());
            },
        )
        .unwrap();
        let mut cam = CamSession::default();
        cam.accept_job(index, job, &mut project).unwrap();
        done_rx.recv_timeout(Duration::from_secs(5)).unwrap();
        project.clearance_mm += 1.0;
        assert_eq!(cam.poll(&mut project, &library), None);
        assert!(cam.results().is_empty());
        assert_eq!(
            project.operations.items[index].status,
            OperationStatus::NotCalculated
        );
        fs::remove_file(stl_path).unwrap();
    }

    #[test]
    fn deleting_other_operation_remaps_active_job_without_cancelling() {
        let (mut project, library, _, index, stl_path, provenance) =
            super::library_sync_tests::fixture();
        let other = project.operations.items[index].clone();
        project.operations.items.insert(index, other);
        let (gate_tx, gate_rx) = std::sync::mpsc::channel();
        let (done_tx, done_rx) = std::sync::mpsc::channel();
        let job = CamJob::start(
            "lagucam-delete-other",
            &["Calcular"],
            0,
            1,
            provenance,
            None,
            move |_, _, token, _, _| {
                gate_rx
                    .recv_timeout(Duration::from_secs(5))
                    .map_err(|e| e.to_string())?;
                assert!(!token.load(Ordering::Relaxed));
                Ok(test_outcome(true))
            },
            move || {
                let _ = done_tx.send(());
            },
        )
        .unwrap();
        let mut cam = CamSession::default();
        cam.accept_job(index + 1, job, &mut project).unwrap();
        cam.operation_deleted(index);
        project.operations.items.remove(index);
        assert!(cam.is_calculating(index));
        gate_tx.send(()).unwrap();
        done_rx.recv_timeout(Duration::from_secs(5)).unwrap();
        assert_eq!(cam.poll(&mut project, &library), Some(index));
        assert!(cam.results().nc_result_id(index).is_some());
        fs::remove_file(stl_path).unwrap();
    }

    #[test]
    fn conditions_change_preserves_geometry_and_freezes_nc_snapshots() {
        let (mut project, library, _, index, stl_path, provenance) =
            super::library_sync_tests::fixture();
        let mut cam = CamSession::default();
        let original = project.operations.items[index].conditions;
        let mut outcome = test_outcome(true);
        outcome.conditions = original;
        cam.results_mut().publish(index, outcome, provenance);
        let frozen = cam.results().snapshot([index]);
        let old_id = frozen.nc_result_id(index).unwrap();
        let old_path = frozen.nc_result(index).unwrap().0;
        project.operations.items[index].name = "Renombrada".into();
        cam.sync_tools(&mut project, &library);
        assert_eq!(cam.results().nc_result_id(index), Some(old_id));
        let changed = CuttingConditions {
            feed_mm_min: Some(1234.0),
            spindle_rpm: Some(8765.0),
        };
        project.operations.items[index].conditions = changed;
        cam.sync_tools(&mut project, &library);
        let (current_path, conditions) = cam.results().nc_result(index).unwrap();
        assert!(std::ptr::eq(old_path, current_path));
        assert_eq!(conditions, changed);
        assert_eq!(frozen.nc_result(index).unwrap().1, original);
        assert_eq!(frozen.nc_result_id(index), Some(old_id));
        let new_id = cam.results().nc_result_id(index).unwrap();
        assert_ne!(new_id, old_id);
        cam.sync_tools(&mut project, &library);
        assert_eq!(cam.results().nc_result_id(index), Some(new_id));
        assert_eq!(
            project.operations.items[index].status,
            OperationStatus::Ready
        );
        fs::remove_file(stl_path).unwrap();
    }

    #[test]
    fn publication_uses_current_conditions_not_worker_snapshot() {
        let (mut project, library, _, index, stl_path, provenance) =
            super::library_sync_tests::fixture();
        let (done_tx, done_rx) = std::sync::mpsc::channel();
        let job = CamJob::start(
            "lagucam-publish-fs",
            &["Calcular"],
            0,
            1,
            provenance,
            None,
            |_, _, _, _, _| Ok(test_outcome(true)),
            move || {
                let _ = done_tx.send(());
            },
        )
        .unwrap();
        let mut cam = CamSession::default();
        cam.accept_job(index, job, &mut project).unwrap();
        done_rx.recv_timeout(Duration::from_secs(5)).unwrap();
        let conditions = CuttingConditions {
            feed_mm_min: Some(1100.0),
            spindle_rpm: Some(9000.0),
        };
        project.operations.items[index].conditions = conditions;
        assert_eq!(cam.poll(&mut project, &library), Some(index));
        assert_eq!(cam.results().nc_result(index).unwrap().1, conditions);
        fs::remove_file(stl_path).unwrap();
    }

    #[test]
    fn memory_change_discards_cache_returned_by_successful_job() {
        use crate::cam_geometry_cache::{CachedSource, GeometryCache};
        use cam_libre_visor::cam_geometry::{
            contact_solver::ContactSolver, service::ContactEngineLimits,
        };
        // Una cache BVH real, no un sustituto de la geometria.
        for change_memory in [false, true] {
            let (mut project, library, _, index, stl_path, original) =
                super::library_sync_tests::fixture();
            let mut bytes = fs::read(&stl_path).unwrap();
            let triangle = [[0.0f32, 0.0, 0.0], [3.0, 0.0, 0.0], [0.0, 3.0, 3.0]];
            for (i, value) in triangle.into_iter().flatten().enumerate() {
                bytes[96 + i * 4..100 + i * 4].copy_from_slice(&value.to_le_bytes());
            }
            fs::write(&stl_path, bytes).unwrap();
            let stamp = CamProvenance::capture(
                &project,
                index,
                &stl_path,
                original.tool_signature().clone(),
                None,
            )
            .unwrap();
            let path = stl_path.clone();
            let (done_tx, done_rx) = std::sync::mpsc::channel();
            let job = CamJob::start(
                "lagucam-memory-cache",
                &["Calcular"],
                0,
                1,
                stamp,
                None,
                move |provenance, cache, token, _, _| {
                    let limits = ContactEngineLimits {
                        max_triangles: 10,
                        max_accounted_bytes: 64 * 1024 * 1024,
                        cache_bytes: 1024 * 1024,
                    };
                    let (mut engine, report) =
                        ContactSolver::open_stl(&path, limits, token).map_err(|e| e.to_string())?;
                    engine.release_read_cache();
                    *cache = Some(GeometryCache {
                        provenance: provenance.clone(),
                        source: CachedSource::Bvh(engine, report),
                    });
                    Ok(test_outcome(true))
                },
                move || {
                    let _ = done_tx.send(());
                },
            )
            .unwrap();
            let mut cam = CamSession::default();
            cam.accept_job(index, job, &mut project).unwrap();
            done_rx.recv_timeout(Duration::from_secs(5)).unwrap();
            if change_memory {
                let old = cam.memory();
                let mut value = serde_json::to_value(old).unwrap();
                value["manual_gib"] = serde_json::json!(16.0);
                cam.set_memory(serde_json::from_value(value).unwrap());
                // Incluso si se restaura la preferencia, la cache ya fue invalidada.
                cam.set_memory(old);
            }
            assert_eq!(
                cam.poll(&mut project, &library),
                Some(index),
                "{}",
                cam.calculation_message()
            );
            assert_eq!(cam.take_geometry_cache().is_some(), !change_memory);
            fs::remove_file(stl_path).unwrap();
        }
    }

    #[test]
    fn common_session_discards_result_if_source_changed_after_work() {
        let (mut project, library, _, index, stl_path, provenance) =
            super::library_sync_tests::fixture();
        let (done_tx, done_rx) = std::sync::mpsc::channel();
        let job = CamJob::start(
            "lagucam-cam-stale-source-test",
            &["Calcular"],
            0,
            1,
            provenance,
            None,
            |_, _, _, _, _| Ok(test_outcome(true)),
            move || {
                let _ = done_tx.send(());
            },
        )
        .unwrap();
        let mut cam = CamSession::default();
        cam.accept_job(index, job, &mut project).unwrap();
        done_rx.recv_timeout(Duration::from_secs(5)).unwrap();
        fs::remove_file(&stl_path).unwrap();
        assert_eq!(cam.poll(&mut project, &library), None);
        assert!(!cam.calculation_running());
        assert!(cam.results().is_empty());
        assert_eq!(
            project.operations.items[index].status,
            OperationStatus::NotCalculated
        );
        assert!(cam.calculation_message().contains("descartado"));
    }

    #[test]
    fn experimental_result_can_simulate_but_cannot_export() {
        use crate::cam_results::NcExportPolicy;
        use crate::cam_results::NcPurpose;
        let (_project, _library, _tool_id, index, stl_path, provenance) =
            super::library_sync_tests::fixture();
        let experimental = |with_cuts| {
            let mut result = test_outcome(with_cuts);
            result.export_policy = NcExportPolicy::SimulationOnly;
            result
        };
        let mut results = CamResults::default();
        results.publish(index, experimental(true), provenance.clone());
        assert!(results.simulation_result(index).is_some());
        assert!(results.result_for(index, NcPurpose::Simulation).is_some());
        assert!(results.simulation_tool_signature(index).is_some());
        let id = results.simulation_result_id(index).unwrap();
        assert!(results.nc_result(index).is_none());
        assert!(results.result_for(index, NcPurpose::Export).is_none());
        assert!(results.nc_result_id(index).is_none());
        assert!(results.nc_tool_signature(index).is_none());
        let snapshot = results.snapshot([index]);
        assert_eq!(snapshot.simulation_result_id(index), Some(id));
        assert!(snapshot.nc_result(index).is_none());
        results.publish(index, experimental(true), provenance.clone());
        assert_ne!(results.simulation_result_id(index), Some(id));
        results.publish(index, experimental(false), provenance.clone());
        assert!(results.simulation_result(index).is_none());
        assert!(results.nc_result(index).is_none());
        let mut invalid = experimental(true);
        invalid.linked.moves[0].to[0] += 1.0;
        invalid.validation = validate_parallel_toolpath(&invalid.linked);
        results.publish(index, invalid, provenance.clone());
        assert!(results.simulation_result(index).is_none());
        assert!(results.nc_result(index).is_none());
        results.publish(index, test_outcome(true), provenance);
        assert!(results.nc_result(index).is_some());
        assert_eq!(
            results.simulation_result_id(index),
            results.nc_result_id(index)
        );
        fs::remove_file(stl_path).unwrap();
    }

    #[test]
    fn nc_snapshot_shares_cam_outcome_without_copying_moves() {
        let (mut project, _library, _tool_id, index, stl_path, provenance) =
            super::library_sync_tests::fixture();
        let second = project.operations.items[0].clone();
        project.operations.items.push(second);
        let third = project.operations.items[0].clone();
        project.operations.items.push(third);
        project.operations.items[1].active = false;
        let mut results = CamResults::default();
        results.publish(index, test_outcome(true), provenance.clone());
        results.publish(1, test_outcome(true), provenance.clone());
        results.publish(2, test_outcome(true), provenance.clone());
        let snapshot = crate::nc_job::Scope::Prefix(Some(1)).snapshot(&project, &results);
        assert_eq!(snapshot.len(), 2);
        assert!(snapshot.get(&2).is_none());
        let active = crate::nc_job::Scope::Prefix(None).snapshot(&project, &results);
        assert!(active.get(&1).is_none());
        let one = crate::nc_job::Scope::One(1).snapshot(&project, &results);
        assert_eq!(one.len(), 1);
        let id = results.nc_result_id(index).unwrap();
        let signature = results.nc_tool_signature(index).unwrap();
        assert!(std::ptr::eq(&results[&index], &snapshot[&index]));
        assert!(std::ptr::eq(
            results.provenance(&index).unwrap(),
            snapshot.provenance(&index).unwrap()
        ));
        results.publish(index, test_outcome(true), provenance);
        assert_ne!(results.nc_result_id(index), Some(id));
        results.clear();
        assert!(!snapshot[&index].linked.moves.is_empty());
        assert_eq!(snapshot.nc_result_id(index), Some(id));
        assert_eq!(snapshot.nc_tool_signature(index), Some(signature));
        fs::remove_file(stl_path).unwrap();
    }

    #[test]
    fn report_is_kept_per_operation_and_reindexed_on_deletion() {
        let (mut project, _library, _tool_id, index, stl_path, provenance) =
            super::library_sync_tests::fixture();
        assert_eq!(index, 0);
        let second = project.operations.items[0].clone();
        project.operations.items.push(second);
        let signature = provenance.tool_signature().clone();
        let second_provenance =
            CamProvenance::capture(&project, 1, &stl_path, signature.clone(), None).unwrap();
        let mut cam = CamSession::default();
        cam.results_mut()
            .publish(0, test_outcome(false), provenance);
        cam.results_mut()
            .publish(1, test_outcome(true), second_provenance.clone());
        assert_eq!(cam.results()[&0].validation.cutting_moves, 0);
        assert_eq!(cam.results()[&1].validation.cutting_moves, 1);
        assert!(cam.results().nc_result(0).is_none());
        assert!(cam.results().nc_result_id(0).is_none());
        assert!(cam.results().nc_tool_signature(0).is_none());
        let id = cam.results().nc_result_id(1).unwrap();
        // Reiniciar el editor no retira resultados de la sesion comun.
        let mut editor = OperationEditor::default();
        editor.open_editor(1, &project);
        editor.clear_source();
        assert_eq!(cam.results().nc_result_id(1), Some(id));
        assert_eq!(cam.results().nc_tool_signature(1), Some(signature.clone()));
        let (path, _) = cam.results().nc_result(1).unwrap();
        assert!(std::ptr::eq(path, &cam.results()[&1].linked));
        cam.operation_moved(1, 0);
        assert_eq!(cam.results().nc_result_id(0), Some(id));
        assert_eq!(cam.results().nc_tool_signature(0), Some(signature.clone()));
        assert!(cam.results().nc_result(1).is_none());
        cam.operation_moved(0, 1);
        cam.operation_deleted(0);
        assert_eq!(cam.results().len(), 1);
        assert_eq!(cam.results()[&0].validation.cutting_moves, 1);
        assert_eq!(cam.results().nc_result_id(0), Some(id));
        assert_eq!(cam.results().nc_tool_signature(0), Some(signature));
        // Recalcular publica una identidad nueva. Un error conserva el informe,
        // pero no se ofrece como trayectoria NC utilizable.
        cam.results_mut()
            .publish(0, test_outcome(true), second_provenance.clone());
        assert_ne!(cam.results().nc_result_id(0).unwrap(), id);
        let mut invalid = test_outcome(true);
        invalid.linked.moves[0].to[0] += 1.0;
        invalid.validation = validate_parallel_toolpath(&invalid.linked);
        cam.results_mut().publish(0, invalid, second_provenance);
        assert!(cam.results().get(&0).is_some());
        assert!(cam.results().nc_result(0).is_none());
        assert!(cam.results().nc_result_id(0).is_none());
        assert!(cam.results().nc_tool_signature(0).is_none());
        cam.clear_source();
        assert!(cam.results().is_empty());
        fs::remove_file(stl_path).unwrap();
    }
}
