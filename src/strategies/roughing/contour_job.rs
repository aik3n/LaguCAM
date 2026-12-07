//! D6.17: seleccion explicita del motor experimental dentro del worker CAM.
//! Solo publica previsualizacion; la puerta de NC permanece cerrada.
use super::{
    contour_graph::GraphLimits,
    contour_links::{Direction, LinkLimits},
    contours::ContourLimits,
    entry::{DirectPolicy, DirectSpec},
    geometry::RoughingBvhParams,
    helix_entry::HelixDirection,
    interior_access::AccessLimits,
    interior_pocket::{PocketLimits, PocketSpec, ProgressiveSpec},
    layers::LevelPlan,
    level_integration::{IntegrationLimits, Issue},
    operational::{OperationalLimits, OperationalPreview, OperationalSpec},
    params::{
        CutDirection, DirectEntryPolicy, ProgressiveEntry, RoughingAlgorithm, RoughingParameters,
    },
    polygons::MAX_VERTICES,
    residuals::ResidualLimits,
    result::{ContourPreviewReport, RoughingResultDetails},
};
use crate::{
    cam_geometry_cache::{
        CachedSource, GeometryCache, prepare_bvh, prepare_zgrid, take_matching_source,
    },
    cam_results::CamResult,
    project::cam_provenance::CamProvenance,
    strategies::StrategyResultDetails,
    task_progress::PhaseProgress,
};
use cam_libre_visor::{
    cam_contract::CuttingConditions,
    cam_geometry::{service::ContactEngineLimits, stl::GeometryAffine},
};
use std::{
    path::Path,
    sync::atomic::{AtomicBool, Ordering},
};

const MIB: usize = 1024 * 1024;
pub(super) const PHASES: &[&str] = &[
    "Planificar recursos",
    "Preparar geometria",
    "Campos de contacto y desbaste por niveles",
    "Diagnosticar material pendiente",
    "Validar y finalizar",
];

// Limites iniciales de trabajo experimental. No equivalen a una garantia RSS
// de Clipper ni a un limite de tiempo; se respetan los presupuestos individuales.
fn resource_limits(total: usize) -> Result<(usize, OperationalLimits), String> {
    let work = (total / 2).min(512 * MIB);
    let geometry = total.checked_sub(work).ok_or("Memoria CAM insuficiente")?;
    if work < 32 * MIB || geometry < 32 * MIB {
        return Err("Presupuesto insuficiente para desbaste experimental (minimo 64 MiB)".into());
    }
    let vertices = (work / 256).min(MAX_VERTICES);
    let moves = (work / 1024).min(250_000);
    let candidates = (work / 512).min(200_000);
    let checks = (work / 8).min(20_000_000);
    let levels = (work / (64 * 1024)).min(1024);
    let links = LinkLimits {
        segments: moves,
        candidates,
        row_checks: checks,
    };
    let pocket = PocketLimits {
        contours: ContourLimits {
            levels: 4096,
            vertices,
            row_checks: checks,
        },
        graph: GraphLimits {
            nodes: candidates,
            edges: candidates,
            vertices,
            pair_checks: checks,
        },
        links,
        segments: moves,
        candidates,
        row_checks: checks,
        vertices,
    };
    Ok((
        geometry,
        OperationalLimits {
            field_bytes: work / 4,
            protection_cells: checks,
            clearance_checks: (work / 256).min(1_000_000),
            neutral_moves: (work / 256).min(MAX_VERTICES),
            integration: IntegrationLimits {
                rows_bytes: work / 16,
                topology_bytes: work / 16,
                access: AccessLimits {
                    candidates,
                    row_checks: checks,
                    vertices,
                },
                pocket,
                residual: ResidualLimits {
                    vertices,
                    candidates,
                    strokes: moves,
                    row_checks: checks,
                },
                levels,
                batches: moves,
                moves,
                issues: moves,
                replay: checks,
                retained_vertices: vertices,
            },
        },
    ))
}

fn specification(
    p: RoughingBvhParams,
    params: RoughingParameters,
    conditions: CuttingConditions,
) -> Result<OperationalSpec, String> {
    params.validate()?;
    conditions.validate_optional().map_err(|e| e.to_string())?;
    if params.algorithm != RoughingAlgorithm::Contours {
        return Err("Motor de contornos no seleccionado".into());
    }
    let feed = conditions
        .feed_mm_min
        .ok_or("Configura el avance F antes de calcular contornos")?;
    let c = params.contours;
    let policy = match c.direct {
        DirectEntryPolicy::Yes => DirectPolicy::Yes,
        DirectEntryPolicy::No => DirectPolicy::No,
        DirectEntryPolicy::OnlyIfNecessary => DirectPolicy::OnlyIfNecessary,
    };
    // CCW sobre los exteriores positivos, CW sobre huecos: material a la
    // derecha del avance, concordancia para husillo horario visto desde +Z.
    // Solo convencion geometrica M3, no deducir giro del post seleccionado.
    let (direction, helix_direction) = match c.direction {
        CutDirection::Climb => (Direction::AsGenerated, HelixDirection::Counterclockwise),
        CutDirection::Conventional => (Direction::Reversed, HelixDirection::Clockwise),
    };
    let radius = p.diameter / 2.0;
    // Los valores de ramas deshabilitadas son testigos internos NO utilizados
    // para penetrar. No se guardan ni se presentan como parametros configurados.
    let progressive = if policy == DirectPolicy::Yes {
        ProgressiveSpec::Ramp {
            travel_mm: radius,
            pitch_mm: p.stepdown,
        }
    } else {
        match c.progressive {
            ProgressiveEntry::Ramp => ProgressiveSpec::Ramp {
                travel_mm: c.ramp_travel_mm.ok_or("Configura el recorrido de rampa")?,
                pitch_mm: c.ramp_pitch_mm.ok_or("Configura el paso Z de rampa")?,
            },
            ProgressiveEntry::Helix => ProgressiveSpec::Helix {
                radius_mm: c.helix_radius_mm.ok_or("Configura el radio de helice")?,
                pitch_mm: c.helix_pitch_mm.ok_or("Configura el paso Z de helice")?,
                max_chord_error_mm: (p.longitudinal_step / 10.0).min(0.01),
                direction: helix_direction,
            },
        }
    };
    let feed_percent = if policy == DirectPolicy::No {
        100.0
    } else {
        c.direct_feed_percent
            .ok_or("Configura el avance de penetracion")?
    };
    Ok(OperationalSpec {
        stock_min: p.stock_min,
        stock_max: p.stock_max,
        model_top: p.model_top,
        approach_mm: p.approach_mm,
        clearance_mm: p.clearance_mm,
        exterior_gap_mm: p.gap,
        field_step_mm: p.longitudinal_step,
        probe_diameter_mm: (p.longitudinal_step / 4.0).min(p.diameter / 4.0),
        allowance_mm: p.allowance,
        pocket: PocketSpec {
            policy,
            progressive,
            direct: DirectSpec {
                start_z: p.stock_max[2],
                max_stepdown_mm: p.stepdown,
                cutting_feed_mm_min: feed,
                feed_percent,
            },
            radius,
            stepover: p.lateral_step,
            max_strip: (p.longitudinal_step / 2.0).min(radius / 4.0).max(0.0001),
            max_link_mm: 2.0 * p.lateral_step,
            direction,
        },
    })
}

#[allow(clippy::too_many_arguments)]
pub(super) fn calculate(
    path: &Path,
    size: u64,
    triangles: usize,
    p: RoughingBvhParams,
    params: RoughingParameters,
    conditions: CuttingConditions,
    step: Option<f64>,
    affine: Option<GeometryAffine>,
    total: usize,
    stamp: &CamProvenance,
    cache: &mut Option<GeometryCache>,
    cancel: &AtomicBool,
    phases: &PhaseProgress,
) -> Result<CamResult, String> {
    let (budget, limits) = resource_limits(total)?;
    let spec = specification(p, params, conditions)?;
    let levels = LevelPlan::new(
        p.stock_max[2],
        p.bottom_z,
        p.stepdown,
        limits.integration.levels,
        cancel,
    )
    .map_err(|e| format!("Niveles Z de contornos: {e:?}"))?;
    if cancel.load(Ordering::Relaxed) || !stamp.source_samples_current() {
        return Err("Calculo cancelado o STL cambiado".into());
    }
    phases.advance(1);
    let cached = take_matching_source(cache, stamp);
    let diagnostic = format!(
        "[D6 INPUT] engine={} grid_step_mm={step:?} stock_min={:?} stock_max={:?} bottom_z_mm={} diameter_mm={} allowance_mm={} field_step_mm={} probe_diameter_mm={} stepover_mm={} stepdown_mm={} entry_policy={:?} progressive={:?}",
        if step.is_some() { "Z-grid" } else { "BVH" },
        spec.stock_min,
        spec.stock_max,
        p.bottom_z,
        p.diameter,
        spec.allowance_mm,
        spec.field_step_mm,
        spec.probe_diameter_mm,
        spec.pocket.stepover,
        p.stepdown,
        spec.pocket.policy,
        spec.pocket.progressive
    );
    crate::diagnostics::record(&diagnostic);
    let record_error = |error: String| {
        crate::diagnostics::record(format!(
            "[D6 ERROR] engine={} {error}",
            if step.is_some() { "Z-grid" } else { "BVH" }
        ));
        error
    };
    let (preview, source) = if let Some(step) = step {
        let available = budget
            .checked_sub(16 * MIB)
            .ok_or("Presupuesto Z-grid insuficiente")?;
        let (source, _, _) = prepare_zgrid(path, step, available / 2, affine, cancel, 1, cached)?;
        if source.source_len() != size || source.triangles() != triangles {
            return Err("El STL no coincide con el modelo abierto".into());
        }
        let kernel_budget = available
            .checked_sub(source.grid().bytes())
            .ok_or("Presupuesto de kernel insuficiente")?;
        phases.advance(2);
        let preview = OperationalPreview::compute_zgrid(
            source.grid(),
            kernel_budget,
            levels,
            spec,
            limits,
            cancel,
        )
        .map_err(&record_error)?;
        source.check_source()?;
        (preview, CachedSource::Grid(source))
    } else {
        let engine_limits = ContactEngineLimits {
            max_triangles: u32::MAX as usize,
            max_accounted_bytes: budget,
            cache_bytes: 8 * MIB,
        };
        let (mut solver, report, _) =
            prepare_bvh(path, engine_limits, affine, cancel, cached).map_err(|e| e.to_string())?;
        if report.triangles != triangles {
            return Err("El STL no coincide con el modelo abierto".into());
        }
        phases.advance(2);
        let preview = OperationalPreview::compute_bvh(&mut solver, levels, spec, limits, cancel)
            .map_err(&record_error)?;
        solver.release_read_cache();
        (preview, CachedSource::Bvh(solver, report))
    };
    phases.advance(3);
    let result = preview_result(preview, conditions, step, cancel)?;
    phases.advance(4);
    if cancel.load(Ordering::Relaxed) || !stamp.source_samples_current() {
        return Err("Calculo cancelado o STL cambiado".into());
    }
    *cache = Some(GeometryCache {
        provenance: stamp.clone(),
        source,
    });
    Ok(result)
}

fn preview_result(
    preview: OperationalPreview,
    conditions: CuttingConditions,
    step: Option<f64>,
    cancel: &AtomicBool,
) -> Result<CamResult, String> {
    let mut report = ContourPreviewReport::default();
    let mut skipped_interior = 0usize;
    report
        .pending_by_z
        .try_reserve_exact(preview.integrated.levels.len())
        .map_err(|e| e.to_string())?;
    for layer in &preview.integrated.levels {
        if cancel.load(Ordering::Relaxed) {
            return Err("Calculo cancelado".into());
        }
        report.accepted_batches += layer.batches.len();
        for issue in &layer.issues {
            match issue {
                Issue::RejectedBatch { .. } => report.rejected_batches += 1,
                Issue::UnresolvedExterior { nodes, .. }
                | Issue::UnresolvedInterior { nodes, .. } => report.unresolved_nodes += nodes,
                Issue::SkippedInterior { .. } => skipped_interior += 1,
            }
        }
        report
            .pending_by_z
            .push((layer.material.z(), layer.material.pending().area_mm2()));
    }
    Ok(CamResult {
        linked: preview.path,
        validation: preview.validation,
        conditions,
        details: StrategyResultDetails::Roughing(RoughingResultDetails {
            geometry_step_mm: step,
            skipped_interior,
            elapsed_seconds: 0.0,
            phase_seconds: [0.0; 5],
            // Los contadores legacy no se miden en este motor; no se muestran.
            queries: 0,
            row_levels: 0,
            contour_preview: Some(report),
        }),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn contour_spec_requires_explicit_active_values_and_feed() {
        let mut p = RoughingParameters {
            algorithm: RoughingAlgorithm::Contours,
            ..Default::default()
        };
        assert!(p.validate().is_err());
        p.contours.direct = DirectEntryPolicy::Yes;
        p.contours.direct_feed_percent = Some(25.0);
        p.validate().unwrap();
        let g = p
            .to_geometry(2.0, [0.0; 3], [24.0, 24.0, 12.0], 8.0, 2.0, 5.0)
            .unwrap();
        assert!(specification(g, p, CuttingConditions::default()).is_err());
        let conditions = CuttingConditions {
            feed_mm_min: Some(1000.0),
            spindle_rpm: None,
        };
        let s = specification(g, p, conditions).unwrap();
        assert_eq!(s.pocket.policy, DirectPolicy::Yes);
        assert_eq!(s.pocket.direct.feed_percent, 25.0);
        p.contours.direct = DirectEntryPolicy::No;
        p.contours.progressive = ProgressiveEntry::Helix;
        p.contours.direct_feed_percent = None;
        assert!(specification(g, p, conditions).is_err());
        p.contours.helix_radius_mm = Some(2.0);
        p.contours.helix_pitch_mm = Some(0.5);
        p.contours.direction = CutDirection::Conventional;
        let s = specification(g, p, conditions).unwrap();
        assert_eq!(s.pocket.policy, DirectPolicy::No);
        assert_eq!(s.pocket.direction, Direction::Reversed);
        assert!(matches!(
            s.pocket.progressive,
            ProgressiveSpec::Helix {
                radius_mm: 2.0,
                pitch_mm: 0.5,
                direction: HelixDirection::Clockwise,
                ..
            }
        ));
        assert!(resource_limits(32 * MIB).is_err());
        let (geometry, limits) = resource_limits(128 * MIB).unwrap();
        assert_eq!(geometry, 64 * MIB);
        assert!(limits.field_bytes <= 64 * MIB);
    }

    #[test]
    fn flat_stl_produces_preview_with_both_geometry_sources() {
        use super::super::fixtures::{Fixture, STOCK_MAX, STOCK_MIN};
        use cam_libre_visor::cam_geometry::{contact_solver::ContactSolver, zgrid::GridSource};
        let cancel = AtomicBool::new(false);
        let file = Fixture::Flat.write_stl().unwrap();
        let mut p = RoughingParameters {
            algorithm: RoughingAlgorithm::Contours,
            ..Default::default()
        };
        p.contours.direct = DirectEntryPolicy::Yes;
        p.contours.direct_feed_percent = Some(25.0);
        let conditions = CuttingConditions {
            feed_mm_min: Some(1000.0),
            spindle_rpm: Some(5000.0),
        };
        let g = p
            .to_geometry(2.0, STOCK_MIN, STOCK_MAX, 8.0, 2.0, 5.0)
            .unwrap();
        let spec = specification(g, p, conditions).unwrap();
        let (geometry, limits) = resource_limits(128 * MIB).unwrap();
        let levels = LevelPlan::new(12.0, 10.0, 2.0, limits.integration.levels, &cancel).unwrap();
        let (mut solver, _) = ContactSolver::open_stl(
            file.path(),
            ContactEngineLimits {
                max_triangles: 10_000,
                max_accounted_bytes: geometry,
                cache_bytes: 8 * MIB,
            },
            &cancel,
        )
        .unwrap();
        let source = GridSource::open(file.path(), 0.125, 32 * MIB, None, &cancel).unwrap();
        for (step, preview) in [
            (
                None,
                OperationalPreview::compute_bvh(&mut solver, levels, spec, limits, &cancel)
                    .unwrap(),
            ),
            (
                Some(0.125),
                OperationalPreview::compute_zgrid(
                    source.grid(),
                    32 * MIB,
                    levels,
                    spec,
                    limits,
                    &cancel,
                )
                .unwrap(),
            ),
        ] {
            let result = preview_result(preview, conditions, step, &cancel).unwrap();
            assert!(result.validation.is_structurally_valid());
            assert!(result.validation.cutting_moves > 0);
            assert!(result.linked.moves.windows(2).all(|m| m[0].to == m[1].from));
            assert!(!result.is_nc_eligible());
            let StrategyResultDetails::Roughing(details) = result.details else {
                panic!("Resultado no es desbaste")
            };
            let report = details.contour_preview.unwrap();
            assert!(report.accepted_batches > 0);
            assert_eq!(report.pending_by_z.len(), 1);
            assert_eq!(report.pending_by_z[0].0, 10.0);
            assert!(report.pending_by_z[0].1 < 576.0);
        }
    }

    #[test]
    fn contour_result_is_not_exportable_even_with_valid_cutting() {
        use super::super::level_integration::IntegratedLevels;
        use cam_libre_visor::{
            toolpath_links::PlannedToolpath, toolpath_validation::ValidationReport,
        };
        let preview = OperationalPreview {
            integrated: IntegratedLevels { levels: Vec::new() },
            path: PlannedToolpath::default(),
            validation: ValidationReport {
                cutting_moves: 1,
                ..Default::default()
            },
        };
        let result = preview_result(
            preview,
            CuttingConditions::default(),
            None,
            &AtomicBool::new(false),
        )
        .unwrap();
        assert!(!result.is_nc_eligible());
        assert!(result.validation.is_structurally_valid());
    }
}
