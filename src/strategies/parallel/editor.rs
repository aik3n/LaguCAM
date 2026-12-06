//! Editor del acabado paralelo: parametros propios y estimacion de calculo.
//! No posee el borrador general, los resultados ni el ciclo de vida CAM.
use super::{
    GIB, SamplingPlan, ensure_geometry_supported,
    params::{ParallelTestParameters as Parameters, TestAreaXY},
};
use crate::{
    cam_session::CamSession,
    operation_editor::{operation_editor_grid, operation_editor_label},
    project::Project,
    stl::Bounds,
    tools::{cam_adapter::resolve_cutter, model::ToolLibrary},
    work_units::WorkUnits,
};
use cam_libre_visor::toolpath::RasterPattern;
use eframe::egui;

pub(crate) fn show_strategy_fields(
    ui: &mut egui::Ui,
    p: &mut Parameters,
    units: WorkUnits,
    running: bool,
    geometry_step_mm: Option<f64>,
) {
    ui.separator();
    ui.add_enabled_ui(!running, |ui| {
        ui.small(match geometry_step_mm {
            Some(_) => "Motor CAM: Z-grid (Opciones generales)",
            None => "Motor CAM: BVH (Opciones generales)",
        });
        operation_editor_grid(ui, "editor_strategy_fields", |ui| {
            operation_editor_label(ui, "Paso entre pasadas:");
            units.drag_mm_sized(ui, &mut p.stepover, 0.5, Some((0.01, 1000.0)), 112.0);
            ui.label(units.symbol());
            ui.end_row();
            operation_editor_label(ui, "Paso longitudinal:");
            units.drag_mm_sized(ui, &mut p.longitudinal, 0.1, Some((0.01, 1000.0)), 112.0);
            ui.label(units.symbol());
            ui.end_row();
            operation_editor_label(ui, "Sobrematerial:");
            units.drag_mm_sized(ui, &mut p.allowance_mm, 0.1, Some((0.0, 1_000_000.0)), 112.0);
            ui.horizontal(|ui| {
                ui.label(units.symbol());
                crate::icons::help_button(ui,"allowance_help","Sobrematerial",
                    "Material reservado para la siguiente operación. Pulsa para más información.",
                    "El sobrematerial se aplica radialmente (XY) y axialmente (Z), con el mismo valor en ambas direcciones.\n\nEn superficies planas horizontales o verticales, la separación geométrica ideal es el valor indicado. En superficies inclinadas puede quedar más material: por ejemplo, 0,2 mm producen aproximadamente 0,283 mm de separación normal en un plano a 45°.\n\nEsta definición es común a BVH y Z-grid. La trayectoria, la resolución de la rejilla y la máquina pueden introducir diferencias; no es una certificación de colisiones ni de material restante real.");
            });
            ui.end_row();
            operation_editor_label(ui, "Offset Z:");
            units.drag_mm_sized(ui, &mut p.offset_z_mm, 0.1, Some((-1_000_000.0, 1_000_000.0)), 112.0);
            ui.horizontal(|ui| {
                ui.label(units.symbol());
                crate::icons::help_button(ui,"offset_z_help","Offset Z",
                    "Desplazamiento vertical de los contactos.",
                    "Independiente del sobrematerial radial y axial. Un valor negativo puede provocar sobremecanizado.");
            });
            ui.end_row();
            operation_editor_label(ui, "Direccion:");
            ui.horizontal(|ui| {
                ui.radio_value(&mut p.along_x, true, "Eje X");
                ui.radio_value(&mut p.along_x, false, "Eje Y");
            });
            ui.label("");
            ui.end_row();
            operation_editor_label(ui, "Recorrido de pasadas:");
            egui::ComboBox::from_id_salt("operation_editor_pass_pattern")
                .width(240.0)
                .selected_text(p.pass_pattern.label())
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut p.pass_pattern,
                        RasterPattern::Unidirectional,
                        RasterPattern::Unidirectional.label());
                    ui.selectable_value(&mut p.pass_pattern,
                        RasterPattern::Zigzag,
                        RasterPattern::Zigzag.label());
                });
            ui.label("");
            ui.end_row();
        });
        if !p.stepover.is_finite() || p.stepover <= 0.0 || p.stepover > 1_000_000.0 {
            ui.colored_label(egui::Color32::YELLOW, "Paso lateral invalido");
        }
        if !p.longitudinal.is_finite() || p.longitudinal <= 0.0 || p.longitudinal > 1_000_000.0 {
            ui.colored_label(egui::Color32::YELLOW, "Paso longitudinal invalido");
        }
        if p.offset_z_mm < 0.0 {
            ui.colored_label(egui::Color32::YELLOW, "Offset Z negativo: riesgo de sobremecanizado");
        }
        if !p.allowance_mm.is_finite() || !(0.0..=1_000_000.0).contains(&p.allowance_mm) {
            ui.colored_label(egui::Color32::YELLOW, "Sobrematerial inválido");
        }
    });
}

pub(crate) fn show_area_fields(
    ui: &mut egui::Ui,
    p: &mut Parameters,
    units: WorkUnits,
    running: bool,
    model_bounds: Option<Bounds>,
) {
    ui.add_enabled_ui(!running, |ui| {
        let mut limited = p.area_xy.is_some();
        ui.checkbox(&mut limited, "Limitar zona XY");
        if limited != p.area_xy.is_some() {
            p.area_xy = if limited {
                model_bounds.map(|bounds| TestAreaXY {
                    x_min: bounds.min[0],
                    x_max: bounds.max[0],
                    y_min: bounds.min[1],
                    y_max: bounds.max[1],
                })
            } else {
                None
            };
        }
        if let Some(area) = p.area_xy.as_mut() {
            ui.small(format!(
                "Limites del modelo transformado, en {}.",
                units.symbol()
            ));
            operation_editor_grid(ui, "editor_area_xy", |ui| {
                operation_editor_label(ui, "X min:");
                units.drag_mm_sized(ui, &mut area.x_min, 0.1, None, 112.0);
                ui.label(units.symbol());
                ui.end_row();
                operation_editor_label(ui, "X max:");
                units.drag_mm_sized(ui, &mut area.x_max, 0.1, None, 112.0);
                ui.label(units.symbol());
                ui.end_row();
                operation_editor_label(ui, "Y min:");
                units.drag_mm_sized(ui, &mut area.y_min, 0.1, None, 112.0);
                ui.label(units.symbol());
                ui.end_row();
                operation_editor_label(ui, "Y max:");
                units.drag_mm_sized(ui, &mut area.y_max, 0.1, None, 112.0);
                ui.label(units.symbol());
                ui.end_row();
            });
            if let Err(error) = area.validate() {
                ui.colored_label(egui::Color32::YELLOW, error);
            }
        } else {
            ui.small("Se utilizara el rectangulo completo del modelo STL.");
        }
    });
}

pub(crate) fn show_motion_fields(
    ui: &mut egui::Ui,
    p: &mut Parameters,
    units: WorkUnits,
    running: bool,
    clearance_mm: f64,
) {
    ui.add_enabled_ui(!running, |ui| {
        operation_editor_grid(ui, "editor_motion_heights", |ui| {
            operation_editor_label(ui, "Aproximacion sobre bruto (+):");
            units.drag_mm_sized(
                ui,
                &mut p.approach_mm,
                0.1,
                Some((0.01, 1_000_000.0)),
                112.0,
            );
            ui.label(units.symbol());
            ui.end_row();
        });
        if let Err(error) = p.validate_with_clearance(clearance_mm) {
            ui.colored_label(egui::Color32::YELLOW, error);
        }
    });
}

pub(crate) fn show_estimate(
    ui: &mut egui::Ui,
    p: &Parameters,
    project: &Project,
    tool_id: Option<&str>,
    tool_library: &ToolLibrary,
    cam: &CamSession,
    validation_ok: bool,
) {
    let plan = if let Some(bounds) = project.model.as_ref().map(|m| m.bounds) {
        Some(
            resolve_cutter(tool_library, tool_id, 1.0).and_then(|resolved| {
                ensure_geometry_supported(*p, cam.geometry_step_mm(), &resolved)?;
                let mut effective = *p;
                // El diametro serializado es legado: no es fuente CAM.
                effective.diameter = resolved.diameter_model();
                SamplingPlan::for_project(bounds, effective, project.clearance_mm)
                    .and_then(|plan| plan.with_geometry(cam.geometry_step_mm()))
                    .and_then(|plan| plan.with_stock(project.stock.as_ref()))
                    .and_then(|plan| {
                        plan.with_memory_budget(
                            cam.memory().budget_bytes()?,
                            project.model.as_ref().ok_or("Falta STL")?.triangles,
                        )
                    })
            }),
        )
    } else {
        None
    };
    if validation_ok {
        match &plan {
            Some(Ok(p)) => {
                ui.small(format!(
                    "{} pasadas x {} puntos = {} consultas",
                    p.lines,
                    p.samples,
                    p.total()
                ));
                if let Some(model) = &project.model {
                    if let Ok(bytes) = p.estimated_bytes(model.triangles) {
                        ui.small(format!("Memoria estimada: {:.2} GiB", bytes as f64 / GIB));
                    }
                }
            }
            Some(Err(error)) => {
                ui.colored_label(egui::Color32::YELLOW, error.as_str());
            }
            None => {
                ui.small("Una operacion sin estrategia no puede generar.");
            }
        }
    }
}
