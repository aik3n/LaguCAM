//! Adaptador de salida del desbaste Z al contrato neutral de la aplicacion.
//! No recalcula geometria, no genera NC y no publica resultados.
use super::rough_z_geometry::multilevel::{LayerStatus, LayeredPlan, MoveKind};
use cam_libre_visor::{
    toolpath_links::{PlannedMove, PlannedMoveKind, PlannedToolpath},
    toolpath_validation::{ValidationReport, validate_planned_toolpath_cancelable},
};
use std::sync::atomic::{AtomicBool, Ordering};

fn check_cancel(cancel: &AtomicBool) -> Result<(), String> {
    if cancel.load(Ordering::Relaxed) {
        return Err("Conversion neutral Z cancelada".into());
    }
    Ok(())
}

/// Convierte la ruta 2D experimental, incluido el prefijo de diagnostico por ranurado.
/// Rechaza otros bloqueos, discontinuidades y resultados sin corte.
/// El adaptador CAM impone SimulationOnly; no certifica seguridad de maquina.
/// floor_z y clearance_z proceden de las entradas fisicas ya resueltas.
/// pass_index identifica el nivel (no una pasada individual del raster).
pub(super) fn convert_layered_plan(
    plan: &LayeredPlan,
    floor_z: f64,
    clearance_z: f64,
    cancel: &AtomicBool,
) -> Result<(PlannedToolpath, ValidationReport), String> {
    check_cancel(cancel)?;
    match plan.status {
        LayerStatus::ReachedFloor | LayerStatus::Incomplete => {}
        LayerStatus::AccessResidual { first_z, pending } => {
            let mut missing = plan
                .layers
                .iter()
                .filter(|l| l.deferred != 0 || l.entry_not_found != 0)
                .peekable();
            if missing.peek().map(|l| l.z_mm) != Some(first_z)
                || missing.try_fold(0usize, |sum, l| {
                    sum.checked_add(l.deferred)?.checked_add(l.entry_not_found)
                }) != Some(pending)
            {
                return Err("Registro de accesos pendientes incoherente".into());
            }
        }
        LayerStatus::SlotBlocked { z_mm, pt, pending } => {
            if !z_mm.is_finite() || z_mm < floor_z || !pt.into_iter().all(f64::is_finite)
                || plan.layers.last().is_none_or(|layer| layer.z_mm <= z_mm)
                || plan.layers.iter().try_fold(0usize, |sum, layer| {
                    sum.checked_add(layer.deferred)?.checked_add(layer.entry_not_found)
                }) != Some(pending)
            {
                return Err("Registro de prefijo por ranurado incoherente".into());
            }
        }
        LayerStatus::Blocked { z_mm } => {
            if let Some(layer) = plan.layers.iter().find(|layer| layer.z_mm == z_mm) {
                return Err(format!(
                    "Desbaste Z bloqueado en Z={z_mm:.6}: {} pasadas aplazadas, {} entradas complementarias fallidas, residual sin resolver {:.3} mm2, reserva {:.3} mm2. Ver Diagnostico [CAM Z TRACE].",
                    layer.deferred,
                    layer.entry_not_found,
                    layer.residual.unresolved_estimate_mm2,
                    layer.residual.reserve_band_estimate_mm2
                ));
            }
            return Err(format!(
                "Desbaste Z bloqueado en Z={z_mm}. Ver Diagnostico [CAM Z TRACE]."
            ));
        }
    }
    if !floor_z.is_finite() || !clearance_z.is_finite() || floor_z >= clearance_z {
        return Err("Cotas de conversion Z invalidas".into());
    }
    let first = plan.moves.first().ok_or("Desbaste Z sin movimientos")?;
    if plan.start_mm != Some(first.from_mm) || first.from_mm[2] != clearance_z {
        return Err("Inicio multinivel incompatible con despeje global".into());
    }
    let partial = matches!(plan.status, LayerStatus::SlotBlocked { .. });
    let last_z = plan.layers.last().ok_or("Desbaste Z sin niveles")?.z_mm;
    if !partial && last_z != floor_z {
        return Err("El desbaste Z no alcanza la cota final solicitada".into());
    }
    if partial && plan.moves.last().is_none_or(|m| m.kind != MoveKind::Lift || m.to_mm[2] != clearance_z) {
        return Err("Prefijo Z sin retirada final al despeje".into());
    }
    let mut moves = Vec::new();
    moves
        .try_reserve_exact(plan.moves.len())
        .map_err(|_| "Memoria insuficiente para trayectoria neutral Z")?;
    let mut cursor = 0;
    let mut previous_z = clearance_z;
    for (level_index, layer) in plan.layers.iter().enumerate() {
        check_cancel(cancel)?;
        if !layer.z_mm.is_finite()
            || layer.z_mm >= previous_z
            || layer.z_mm < floor_z
            || !layer.step_mm.is_finite()
            || layer.step_mm <= 0.0
            || ((layer.deferred != 0 || layer.entry_not_found != 0)
                && !matches!(plan.status, LayerStatus::AccessResidual { .. } | LayerStatus::SlotBlocked { .. }))
            || layer.moves.start != cursor
            || layer.moves.end < cursor
            || layer.moves.end > plan.moves.len()
        {
            return Err(format!(
                "Registro multinivel Z invalido: nivel {level_index}"
            ));
        }
        for (i, movement) in plan.moves[layer.moves.clone()].iter().enumerate() {
            check_cancel(cancel)?;
            if movement.from_mm[2] > clearance_z || movement.to_mm[2] > clearance_z {
                return Err(format!(
                    "Movimiento Z por encima del despeje: {}",
                    cursor + i
                ));
            }
            let kind = match movement.kind {
                MoveKind::Lift => PlannedMoveKind::Retract,
                MoveKind::Traverse => PlannedMoveKind::ControlledTraverse,
                MoveKind::Entry => PlannedMoveKind::Approach,
                MoveKind::Cut => {
                    if movement.from_mm[2] != layer.z_mm || movement.to_mm[2] != layer.z_mm {
                        return Err(format!("Corte fuera de su nivel Z: {}", cursor + i));
                    }
                    PlannedMoveKind::Cutting
                }
            };
            moves.push(PlannedMove {
                kind,
                from: movement.from_mm,
                to: movement.to_mm,
                pass_index: level_index,
                feed_mm_min: Some(movement.feed_mm_min),
                stop_after: movement.stop_after,
            });
        }
        cursor = layer.moves.end;
        previous_z = layer.z_mm;
    }
    if cursor != plan.moves.len() {
        return Err("Movimientos multinivel sin nivel asociado".into());
    }
    let path = PlannedToolpath {
        moves,
        reference_z: if partial { last_z } else { floor_z },
        approach_z: clearance_z,
        clearance_z,
    };
    let report = validate_planned_toolpath_cancelable(&path, || check_cancel(cancel))?;
    if !report.is_structurally_valid() {
        let detail = report
            .issues
            .first()
            .map_or("sin detalle", |issue| issue.detail.as_str());
        return Err(format!("Trayectoria neutral Z invalida: {detail}"));
    }
    if report.cutting_moves == 0 {
        return Err("Trayectoria neutral Z sin corte".into());
    }
    check_cancel(cancel)?;
    Ok((path, report))
}

#[cfg(test)]
mod tests {
    use super::super::rough_z_geometry::{
        material::{MaterialAreas, ResidualBreakdown},
        multilevel::{LayerMove, LayerRecord},
    };
    use super::*;

    fn movement(
        from_mm: [f64; 3],
        to_mm: [f64; 3],
        kind: MoveKind,
        feed_mm_min: f64,
        stop_after: bool,
    ) -> LayerMove {
        LayerMove {
            from_mm,
            to_mm,
            kind,
            feed_mm_min,
            stop_after,
        }
    }

    fn fixture() -> LayeredPlan {
        let start = [0.0, 0.0, 10.0];
        let points = [
            start,
            [0.0, 0.0, 3.0],
            [1.0, 0.0, 2.0],
            [4.0, 0.0, 2.0],
            [4.0, 0.0, 4.0],
            [0.0, 0.0, 4.0],
            [0.0, 0.0, 1.0],
            [3.0, 0.0, 1.0],
            [3.0, 0.0, 10.0],
        ];
        let kinds = [
            MoveKind::Entry,
            MoveKind::Entry,
            MoveKind::Cut,
            MoveKind::Lift,
            MoveKind::Traverse,
            MoveKind::Entry,
            MoveKind::Cut,
            MoveKind::Lift,
        ];
        let feeds = [200.0, 200.0, 500.0, 2500.0, 2500.0, 200.0, 1000.0, 2500.0];
        let moves = (0..kinds.len())
            .map(|i| {
                movement(
                    points[i],
                    points[i + 1],
                    kinds[i],
                    feeds[i],
                    i % 2 == 0 || i == 7,
                )
            })
            .collect();
        let level = |z_mm, moves| LayerRecord {
            quality: Default::default(),
            z_mm,
            step_mm: 1.0,
            moves,
            main_passes: 1,
            complements: 0,
            deferred: 0,
            pending_xy: None,
            entry_not_found: 0,
            remaining: MaterialAreas {
                estimate_mm2: 0.0,
                possible_mm2: 0.0,
            },
            residual: ResidualBreakdown::default(),
        };
        LayeredPlan {
            start_mm: Some(start),
            moves,
            layers: vec![level(2.0, 0..3), level(1.0, 3..8)],
            status: LayerStatus::ReachedFloor,
            height_cells: [1, 1],
            upper_z_mm: vec![1.0],
            raised_transfers: 1,
            global_transfers: 0,
            height_cell_visits: 0,
            transfer_queries: 0,
        }
    }

    fn convert(plan: &LayeredPlan) -> Result<(PlannedToolpath, ValidationReport), String> {
        convert_layered_plan(plan, 1.0, 10.0, &AtomicBool::new(false))
    }

    #[test]
    fn rough_z_neutral_adapter_preserves_every_movement() {
        let source = fixture();
        let (path, report) = convert(&source).unwrap();
        assert_eq!(path.moves.len(), source.moves.len());
        assert_eq!(path.reference_z, 1.0);
        assert_eq!(path.approach_z, 10.0);
        assert_eq!(path.clearance_z, 10.0);
        let expected = [
            PlannedMoveKind::Approach,
            PlannedMoveKind::Approach,
            PlannedMoveKind::Cutting,
            PlannedMoveKind::Retract,
            PlannedMoveKind::ControlledTraverse,
            PlannedMoveKind::Approach,
            PlannedMoveKind::Cutting,
            PlannedMoveKind::Retract,
        ];
        for (i, (original, neutral)) in source.moves.iter().zip(&path.moves).enumerate() {
            assert_eq!(neutral.kind, expected[i]);
            assert_eq!(neutral.from, original.from_mm);
            assert_eq!(neutral.to, original.to_mm);
            assert_eq!(neutral.feed_mm_min, Some(original.feed_mm_min));
            assert_eq!(neutral.stop_after, original.stop_after);
            assert_eq!(neutral.pass_index, if i >= 3 { 1 } else { 0 });
        }
        assert!(report.is_structurally_valid());
        assert_eq!(report.checked_moves, 8);
        assert_eq!(report.cutting_moves, 2);
    }

    #[test]
    fn rough_z_neutral_adapter_rejects_blocked_status_and_wrong_floor() {
        let mut source = fixture();
        source.status = LayerStatus::Blocked { z_mm: 2.0 };
        source.layers[0].deferred = 3;
        source.layers[0].entry_not_found = 2;
        source.layers[0].residual.unresolved_estimate_mm2 = 4.25;
        let error = convert(&source).unwrap_err();
        assert!(error.contains("bloqueado"));
        assert!(error.contains("3 pasadas aplazadas"));
        assert!(error.contains("2 entradas complementarias fallidas"));
        assert!(error.contains("4.250 mm2"));
        source.layers[0].deferred = 0;
        source.layers[0].entry_not_found = 0;
        source.layers[0].residual.unresolved_estimate_mm2 = 0.0;
        source.status = LayerStatus::ReachedFloor;
        assert!(convert_layered_plan(&source, 0.0, 10.0, &AtomicBool::new(false)).is_err());
    }

    #[test]
    fn rough_z_access_residual_requires_consistent_records() {
        let c = AtomicBool::new(false);
        let mut source = fixture();
        source.layers[0].deferred = 1;
        source.layers[1].entry_not_found = 2;
        source.status = LayerStatus::AccessResidual {
            first_z: source.layers[0].z_mm,
            pending: 3,
        };
        assert!(convert_layered_plan(&source, 1., 10., &c).is_ok());
        source.layers[1].entry_not_found = 1;
        assert!(convert_layered_plan(&source, 1., 10., &c).is_err());
        source.status = LayerStatus::AccessResidual {
            first_z: source.layers[1].z_mm,
            pending: 2,
        };
        assert!(convert_layered_plan(&source, 1., 10., &c).is_err());
    }
    #[test]
    fn rough_z_neutral_planar_preview_accepts_residual_not_blocked() {
        let c = AtomicBool::new(false);
        let mut source = fixture();
        source.status = LayerStatus::Incomplete;
        source.layers[1].residual.unresolved_estimate_mm2 = 2.5;
        let (path, report) = convert_layered_plan(&source, 1.0, 10.0, &c).unwrap();
        assert_eq!(path.moves.len(), source.moves.len());
        assert!(report.is_structurally_valid());
        assert!(convert_layered_plan(&source, 0.0, 10.0, &c).is_err());
        source.layers[0].deferred = 1;
        assert!(convert_layered_plan(&source, 1.0, 10.0, &c).is_err());
        source.layers[0].deferred = 0;
        source.status = LayerStatus::Blocked { z_mm: 2.0 };
        assert!(convert_layered_plan(&source, 1.0, 10.0, &c).is_err());
    }

    #[test]
    fn rough_z_neutral_accepts_only_the_retracted_slot_prefix() {
        let mut source = fixture();
        source.layers.truncate(1);
        source.moves.truncate(3);
        let end = source.moves[2].to_mm;
        source.moves.push(movement(end, [end[0], end[1], 10.], MoveKind::Lift, 2500., true));
        source.layers[0].moves.end = 4;
        source.status = LayerStatus::SlotBlocked { z_mm: 1., pt: [2., 0.], pending: 0 };
        let (path, report) = convert(&source).unwrap();
        assert_eq!(path.moves.len(), 4);
        assert_eq!(path.reference_z, 2.);
        assert!(report.is_structurally_valid());
        source.status = LayerStatus::SlotBlocked { z_mm: 2., pt: [2., 0.], pending: 0 };
        assert!(convert(&source).is_err());
        source.status = LayerStatus::SlotBlocked { z_mm: 1., pt: [2., 0.], pending: 1 };
        assert!(convert(&source).is_err());
        source.status = LayerStatus::SlotBlocked { z_mm: 1., pt: [2., 0.], pending: 0 };
        source.moves[3].to_mm[2] = 9.;
        assert!(convert(&source).is_err());
    }

    #[test]
    fn rough_z_neutral_adapter_rejects_invalid_level_records() {
        let mut source = fixture();
        source.layers[0].moves.end = 4;
        assert!(convert(&source).is_err());
        source.layers[0].moves.end = 3;
        source.layers[1].moves.end = 7;
        assert!(convert(&source).is_err());
        source.layers[1].moves.end = 8;
        source.layers[0].deferred = 1;
        assert!(convert(&source).is_err());
        source.layers[0].deferred = 0;
        source.layers[0].entry_not_found = 1;
        assert!(convert(&source).is_err());
    }

    #[test]
    fn rough_z_neutral_adapter_rejects_invalid_motion_and_missing_cut() {
        let mut source = fixture();
        source.moves[2].feed_mm_min = f64::NAN;
        assert!(convert(&source).is_err());
        source.moves[2].feed_mm_min = 500.0;
        source.moves[2].from_mm[0] += 0.25;
        assert!(convert(&source).is_err());
        source = fixture();
        source.moves[7].to_mm[2] = 9.0;
        assert!(convert(&source).is_err());
        source = fixture();
        source.moves[2].kind = MoveKind::Entry;
        source.moves[6].kind = MoveKind::Entry;
        assert!(convert(&source).unwrap_err().contains("sin corte"));
    }

    #[test]
    fn rough_z_neutral_adapter_rejects_empty_or_cancelled_plan() {
        let source = fixture();
        assert!(
            convert_layered_plan(&source, 1.0, 10.0, &AtomicBool::new(true))
                .unwrap_err()
                .contains("cancelada")
        );
        let mut source = fixture();
        source.moves.clear();
        assert!(convert(&source).is_err());
    }
}
