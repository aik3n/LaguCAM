//! Diagnostico pasivo del recorrido elegido. Fallar al guardar no invalida el CAM.
use super::super::rough_z_geometry::multilevel::{LayerMove, LayerStatus, MoveKind};
use super::{AtomicBool, LayeredPlan, Ordering, RoughZPhysicalInputs};
use serde_json::{Value, json};
use sha2::{Digest, Sha256};
use std::{io::Write, path::PathBuf};

#[derive(Default)]
struct Travel {
    mm: [f64; 4],
    seconds: [f64; 4],
    stops: usize,
    lifts: usize,
}
impl Travel {
    fn add(&mut self, m: &LayerMove, hash: &mut Sha256) {
        let i = match m.kind {
            MoveKind::Lift => 0,
            MoveKind::Traverse => 1,
            MoveKind::Entry => 2,
            MoveKind::Cut => 3,
        };
        let [a, b] = [m.from_mm, m.to_mm];
        let length = (a[0] - b[0]).hypot(a[1] - b[1]).hypot(a[2] - b[2]);
        self.mm[i] += length;
        self.seconds[i] += 60. * length / m.feed_mm_min;
        self.stops += usize::from(m.stop_after);
        self.lifts += usize::from(i == 0);
        hash.update([i as u8, m.stop_after as u8]);
        for v in a.into_iter().chain(b).chain([m.feed_mm_min]) {
            hash.update(v.to_le_bytes());
        }
    }
}
pub(super) fn measure(
    plan: &LayeredPlan,
    physical: &RoughZPhysicalInputs,
    grid: Option<f64>,
    previous: Option<&[f64]>,
    elapsed: f64,
    cancel: &AtomicBool,
) -> Result<Value, String> {
    let check = || {
        if cancel.load(Ordering::Relaxed) {
            Err("Cancelado")
        } else {
            Ok(())
        }
    };
    check()?;
    let (size, triangles, sample, _) =
        crate::project::persistence::sample_identity(&physical.source_path)?;
    let mut key = Sha256::new();
    let calc = physical.calculation;
    key.update(format!(
        "{size}|{triangles}|{sample}|{:?}|{:?}|{:?}|{:?}|{:?}|{:?}|{:?}|{:?}|{:?}|{:?}|{:?}",
        physical.affine,
        physical.stock,
        physical.operation,
        physical.workspace,
        physical.obstacles,
        physical.tool.signature.geometry_hash,
        calc.parameters,
        calc.nominal_feed_mm_min,
        physical.floor_z,
        physical.clearance_z,
        grid
    ));
    if let Some(heights) = previous {
        for part in heights.chunks(4096) {
            check()?;
            for v in part {
                key.update(v.to_le_bytes());
            }
        }
    }
    let mut rows = Vec::new();
    rows.try_reserve_exact(plan.layers.len())
        .map_err(|_| "Sin memoria para el informe")?;
    let mut hash = Sha256::new();
    let mut cursor = 0;
    for (i, l) in plan.layers.iter().enumerate() {
        check()?;
        if l.moves.start != cursor {
            return Err("Intervalo discontinuo".into());
        }
        let moves = plan
            .moves
            .get(l.moves.clone())
            .ok_or("Intervalo de movimientos desconocido")?;
        cursor = l.moves.end;
        let mut t = Travel::default();
        for part in moves.chunks(4096) {
            check()?;
            for m in part {
                t.add(m, &mut hash);
            }
        }
        let q = l.quality;
        let mut row=json!({
            "level":i+1,"z":l.z_mm,"protected":q.protected,"xy":l.pending_xy,
            "x":q.x,"y":q.y,"contour":l.complements.saturating_sub(q.recovery),
            "recovery":q.recovery,"recoveryMm":q.recovery_mm,
            "air":q.air.saturating_sub(q.links.air),"lateral":q.lateral,"vertical":q.vertical,"ramp":q.ramp,"helix":q.helix,
            "penetrations":q.vertical+q.ramp+q.helix,
            "pending":l.deferred+l.entry_not_found,"access":l.deferred.saturating_sub(q.uncertified),
            "uncertified":q.uncertified,"failed":l.entry_not_found,
            "residual":l.residual.unresolved_estimate_mm2,"reserve":l.residual.reserve_band_estimate_mm2,
            "moves":moves.len(),"stops":t.stops,"lifts":t.lifts,
            "mm":t.mm.iter().sum::<f64>(),"liftMm":t.mm[0],"transferMm":t.mm[1],"entryMm":t.mm[2],"cutMm":t.mm[3],
            "seconds":t.seconds.iter().sum::<f64>(),"liftSeconds":t.seconds[0],"transferS":t.seconds[1],"entryS":t.seconds[2],"cutS":t.seconds[3],
            "unloaded":q.unloaded_mm,"heavy":q.heavy_mm,"reduced":q.reduced_mm
        });
        let links = json!({
            "overNominal":q.over_nominal_mm, "overTrigger":q.over_trigger_mm,
            "overAtFeed":q.over_at_feed_mm, "overParallel":q.over_parallel_mm,
            "indirect":q.links.indirect,"stationary":q.links.stationary,"levelLinks":q.links.air+q.links.lateral,"linkAir":q.links.air,"linkLateral":q.links.lateral,
            "keptStock":q.links.stock,"keptModel":q.links.model,"keptOther":q.links.excluded,"layerChange":q.links.changes,
            });
        if let (Value::Object(target),Value::Object(extra)) = (&mut row,links) {
            target.extend(extra);
        }
        rows.push(row);
    }
    if cursor != plan.moves.len() {
        return Err("Movimientos sin nivel".into());
    }
    let status = match plan.status {
        LayerStatus::AccessResidual { .. } => "Accesos pendientes",
        LayerStatus::Incomplete => "Material pendiente",
        LayerStatus::ReachedFloor => "Fondo alcanzado",
        LayerStatus::Blocked { .. } => "Bloqueado",
    };
    Ok(
        json!({"schema":"LaguCAM-Z-1","version":env!("CARGO_PKG_VERSION"),"status":status,
        "source":physical.source_path.file_name().unwrap_or_default().to_string_lossy(),
        "signature":format!("{:x}",key.finalize()),"motion":format!("{:x}",hash.finalize()),
        "diameter":physical.tool.diameter_model(),"params":calc.parameters,"grid":grid,
        "feed":calc.nominal_feed_mm_min,"elapsed":elapsed,"global":plan.global_transfers,
        "raised":plan.raised_transfers,"rows":rows}),
    )
}
pub(super) fn save(data: Value) -> Result<PathBuf, String> {
    let home = std::env::var_os("USERPROFILE")
        .or_else(|| std::env::var_os("HOME"))
        .ok_or("Sin directorio personal")?;
    let dir = PathBuf::from(home)
        .join("Desktop")
        .join("LaguCAM_informes_Z");
    let stamp = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_err(|e| e.to_string())?
        .as_millis();
    let name = format!(
        "Desbaste_Z_{}_{}_{}.html",
        env!("CARGO_PKG_VERSION"),
        stamp,
        uuid::Uuid::new_v4().simple()
    );
    let path = dir.join(name);
    let (head, tail) = include_str!("quality.html")
        .split_once("<!--DATA-->")
        .ok_or("Plantilla de calidad incompleta")?;
    let body = data.to_string().replace('<', "\\u003c");
    std::fs::create_dir_all(&dir).map_err(|e| e.to_string())?;
    let mut file = std::fs::File::create_new(&path).map_err(|e| e.to_string())?;
    if let Err(e) = write!(file, "{head}{body}{tail}").and_then(|_| file.flush()) {
        drop(file);
        let _ = std::fs::remove_file(&path);
        return Err(e.to_string());
    }
    Ok(path)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn rough_z_quality_uses_xyz_and_each_feed() {
        let mut t = Travel::default();
        let mut h = Sha256::new();
        for (kind, feed) in [
            (MoveKind::Lift, 60.),
            (MoveKind::Traverse, 120.),
            (MoveKind::Entry, 30.),
            (MoveKind::Cut, 15.),
        ] {
            t.add(
                &LayerMove {
                    kind,
                    feed_mm_min: feed,
                    stop_after: true,
                    from_mm: [0.; 3],
                    to_mm: [3., 4., 12.],
                },
                &mut h,
            );
        }
        assert_eq!(t.mm, [13.; 4]);
        assert_eq!(t.seconds, [13., 6.5, 26., 52.]);
        assert_eq!((t.lifts, t.stops), (1, 4));
    }
}
