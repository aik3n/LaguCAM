//! Diagnostico pasivo del recorrido elegido. Fallar al guardar no invalida el CAM.
use super::super::rough_z_geometry::multilevel::{LayerMove, LayerStatus, MoveKind};
use super::super::rough_z_geometry::contours::SlotPreview;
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
        LayerStatus::SlotBlocked { .. } => "Vista parcial por ranurado sostenido",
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

/// Informe independiente del NC y de la simulacion. Guarda el ultimo candidato
/// rechazado y la ventana real del detector, no una trayectoria reconstruida.
pub(super) fn save_slot_preview(preview: &SlotPreview, cancel: &AtomicBool) -> Result<PathBuf, String> {
    let check = || -> std::io::Result<()> {
        if cancel.load(Ordering::Relaxed) { Err(std::io::Error::other("Cancelado")) } else { Ok(()) }
    };
    let window = preview.window_segments(cancel)?;
    let [x, y] = preview.hit.point;
    let mut lo = [x, y];
    let mut hi = lo;
    if let Some(mask) = &preview.mask {
        lo = mask.origin;
        hi = std::array::from_fn(|i| lo[i] + mask.dims[i] as f64 * mask.step[i]);
    }
    for block in &preview.schedule.blocks {
        for sample in &block.samples {
            check().map_err(|e| e.to_string())?;
            for point in sample.points_mm {
                for i in 0..2 { lo[i] = lo[i].min(point[i]); hi[i] = hi[i].max(point[i]); }
            }
        }
    }
    let margin = preview.diameter_mm.max(1.);
    let view = format!("{} {} {} {}", lo[0]-margin, -hi[1]-margin, hi[0]-lo[0]+2.*margin, hi[1]-lo[1]+2.*margin);
    let mut near_lo = [x, y];
    let mut near_hi = near_lo;
    for segment in &window {
        for point in segment {
            for i in 0..2 { near_lo[i] = near_lo[i].min(point[i]); near_hi[i] = near_hi[i].max(point[i]); }
        }
    }
    let m = 2. * margin;
    let zoom = format!("{} {} {} {}", near_lo[0]-m, -near_hi[1]-m, near_hi[0]-near_lo[0]+2.*m, near_hi[1]-near_lo[1]+2.*m);
    let home = std::env::var_os("USERPROFILE").or_else(|| std::env::var_os("HOME"))
        .ok_or("Sin directorio personal")?;
    let dir = PathBuf::from(home).join("Desktop").join("LaguCAM_informes_Z");
    let path = dir.join(format!("Ranurado_Z_{}_{}.html", env!("CARGO_PKG_VERSION"), uuid::Uuid::new_v4().simple()));
    std::fs::create_dir_all(&dir).map_err(|e| e.to_string())?;
    let mut file = std::io::BufWriter::new(std::fs::File::create_new(&path).map_err(|e| e.to_string())?);
    let written = (|| -> std::io::Result<()> {
        file.write_all(r#"<!doctype html><html lang="es"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>LaguCAM · Ranurado sostenido</title>
<style>body{font:15px system-ui,sans-serif;background:#f8fafc;color:#182230;margin:16px}h1{font-size:23px;margin:0 0 8px}p{margin:8px 0}button{font:inherit;padding:6px 12px;margin:4px 8px 6px 0}svg{display:block;width:100%;height:min(75vh,800px);background:#fff;border:1px solid #cbd5e1}.legend span{display:inline-block;margin:4px 20px 4px 0}.swatch{display:inline-block;width:14px;height:5px;margin-right:5px;vertical-align:middle}</style>
<h1>Desbaste Z · Candidato rechazado</h1>"#.as_bytes())?;
        write!(file, "<p><b>Z={:.3} mm · candidato {} · fresa Ø{:.3} mm</b></p><p>Punto de detección: X{:.3} Y{:.3} (coordenadas modelo). Ventana {:.3} mm · carga estimada {:.2}%.</p>",
            preview.z_mm, preview.candidate, preview.diameter_mm, x, y, preview.hit.window_mm, 100.*preview.hit.mean_ratio)?;
        file.write_all(r#"<p>Vista diagnóstica del último candidato rechazado. La capa no se ejecuta ni se incorpora al material CAM. La máscara gris es una representación nominal muestreada del modelo protegido, sin expansión por el radio; no certifica espacio libre ni seguridad. X crece a la derecha e Y hacia arriba.</p>
<div class="legend"><span><i class="swatch" style="background:#94a3b8"></i>Modelo protegido</span><span><i class="swatch" style="background:#d97706"></i>Recorrido XY rechazado</span><span><i class="swatch" style="background:#dc2626"></i>Ventana de ranurado</span></div>"#.as_bytes())?;
        write!(file, r#"<button data-view="{view}">Vista general</button><button data-view="{zoom}">Ampliar ranurado</button><svg id="plot" xmlns="http://www.w3.org/2000/svg" viewBox="{view}"><g transform="scale(1,-1)">"#)?;
        if let Some(mask) = &preview.mask {
            let [nx, ny] = mask.dims;
            if nx.checked_mul(ny) != Some(mask.protected.len()) || nx == 0 || ny == 0 {
                return Err(std::io::Error::other("Mascara diagnostica incoherente"));
            }
            // Submuestreo exclusivamente grafico para limitar el HTML.
            let stride = ((mask.protected.len() as f64 / 350_000.).sqrt().ceil() as usize).max(1);
            file.write_all(b"<g fill='#94a3b8' fill-opacity='.55'>")?;
            for j in (0..ny).step_by(stride) {
                check()?;
                let mut i = 0;
                while i < nx {
                    if !mask.protected[j * nx + i] { i = i.saturating_add(stride); continue; }
                    let start = i;
                    while i < nx && mask.protected[j * nx + i] { i = i.saturating_add(stride); }
                    write!(file, "<rect x='{}' y='{}' width='{}' height='{}'/>",
                        mask.origin[0]+start as f64*mask.step[0], mask.origin[1]+j as f64*mask.step[1],
                        (i.min(nx)-start) as f64*mask.step[0], (j.saturating_add(stride).min(ny)-j) as f64*mask.step[1])?;
                }
            }
            file.write_all(b"</g>")?;
        }
        file.write_all(b"<g fill='none' stroke='#d97706' stroke-width='1' stroke-opacity='.8'>")?;
        for block in &preview.schedule.blocks {
            check()?;
            // Cada muestra conserva sus dos extremos; nunca unir cadenas por aire.
            file.write_all(b"<path vector-effect='non-scaling-stroke' d='")?;
            for sample in &block.samples {
                check()?;
                let [a,b] = sample.points_mm;
                write!(file, "M{:.6},{:.6}L{:.6},{:.6}", a[0], a[1], b[0], b[1])?;
            }
            file.write_all(b"'/>")?;
        }
        file.write_all(b"</g><path fill='none' stroke='#dc2626' stroke-width='3' stroke-linecap='round' vector-effect='non-scaling-stroke' d='")?;
        for [a,b] in window {
            check()?;
            write!(file,"M{:.6},{:.6}L{:.6},{:.6}",a[0],a[1],b[0],b[1])?;
        }
        write!(file,"'/><circle cx='{x}' cy='{y}' r='{}' fill='none' stroke='#dc2626' stroke-width='2' vector-effect='non-scaling-stroke'/>",preview.diameter_mm/2.)?;
        file.write_all(br#"</g></svg><script>const plot=document.getElementById('plot');document.querySelectorAll('button[data-view]').forEach(b=>b.onclick=()=>plot.setAttribute('viewBox',b.dataset.view));</script></html>"#)?;
        check()?;
        file.flush()
    })();
    if let Err(e) = written {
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
