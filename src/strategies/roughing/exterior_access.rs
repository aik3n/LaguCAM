//! Propuestas de acceso lateral en una cota. No autoriza rapidos ni decide
//! el orden de corte. El llamante suministra solo barridos ya aceptados.
use super::{
    contours::segment_admissible,
    topology::{ExteriorSpec, Topology},
};
use std::sync::atomic::{AtomicBool, Ordering};

fn check(cancelled: &AtomicBool) -> Result<(), String> {
    if cancelled.load(Ordering::Relaxed) {
        Err("Calculo cancelado".into())
    } else {
        Ok(())
    }
}

/// El punto proyectado pertenece exactamente a una traza horizontal/vertical;
/// en diagonales solo se utilizan extremos, sin ampliar el testigo.
fn trace_points(first: [f64; 2], a: [f64; 2], b: [f64; 2]) -> [[f64; 2]; 3] {
    let p = if a[0] == b[0] {
        [a[0], first[1].clamp(a[1].min(b[1]), a[1].max(b[1]))]
    } else if a[1] == b[1] {
        [first[0].clamp(a[0].min(b[0]), a[0].max(b[0])), a[1]]
    } else {
        a
    };
    [p, a, b]
}

/// Busca un tramo corto admisible desde el exterior o desde una traza ya
/// aceptada EN ESTA COTA, no desde material proyectado ni desde otra tarea.
/// Una propuesta no acredita acceso vertical: el revisor externo comprueba
/// el inicio y todos los movimientos del grupo antes de actualizar V.
/// El presupuesto de candidatos es compartido por cota; agotarlo solo
/// impide probar mas alternativas, no convierte una omision en cobertura.
pub(super) fn choose_lead(
    topology: &Topology<'_, '_>,
    component: usize,
    first: [f64; 2],
    exterior: ExteriorSpec,
    stepover: f64,
    max_link: f64,
    traces: impl IntoIterator<Item = ([f64; 2], [f64; 2])>,
    candidates: &mut usize,
    checks: &mut usize,
    cancelled: &AtomicBool,
) -> Result<Option<[f64; 2]>, String> {
    check(cancelled)?;
    if !first.iter().all(|v| v.is_finite()) || !max_link.is_finite() || max_link < 0.0 {
        return Err("Parametros de acceso exterior invalidos".into());
    }
    // Si la punta ya esta fuera de la banda del bruto, no inventar un enlace.
    let lo = exterior.min.map(|v| (v - exterior.clearance).next_down());
    let hi = exterior.max.map(|v| (v + exterior.clearance).next_up());
    if (first[0] <= lo[0] || first[0] >= hi[0] || first[1] <= lo[1] || first[1] >= hi[1])
        && segment_admissible(topology, component, first, first, checks, cancelled)?
    {
        return Ok(Some(first));
    }
    let mut best = exterior_lead(
        topology, component, first, exterior, stepover, checks, cancelled,
    )?
    .map(|p| ((p[0] - first[0]).hypot(p[1] - first[1]), p));
    for (a, b) in traces {
        check(cancelled)?;
        let Some(left) = candidates.checked_sub(1) else {
            break;
        };
        *candidates = left;
        if !a.iter().chain(&b).all(|v| v.is_finite()) {
            return Err("Traza aceptada no finita".into());
        }
        for p in trace_points(first, a, b) {
            let distance = (p[0] - first[0]).hypot(p[1] - first[1]);
            if !distance.is_finite()
                || distance > max_link
                || best.is_some_and(|(d, _)| distance >= d)
            {
                continue;
            }
            if segment_admissible(topology, component, p, first, checks, cancelled)? {
                best = Some((distance, p));
                if distance == 0.0 {
                    return Ok(Some(p));
                }
            }
        }
    }
    Ok(best.map(|(_, p)| p))
}

// Proponer un acceso horizontal corto desde un punto con separacion lateral
// del bruto. No confundir la prueba geometrica con acceso vertical o fisico.
// Un futuro contrato de restricciones podra rechazar el grupo completo.
pub(super) fn exterior_lead(
    topology: &Topology<'_, '_>,
    component: usize,
    first: [f64; 2],
    exterior: ExteriorSpec,
    stepover: f64,
    checks: &mut usize,
    cancelled: &AtomicBool,
) -> Result<Option<[f64; 2]>, String> {
    check(cancelled)?;
    let lo = exterior.min.map(|v| (v - exterior.clearance).next_down());
    let hi = exterior.max.map(|v| (v + exterior.clearance).next_up());
    if first[0] <= lo[0] || first[0] >= hi[0] || first[1] <= lo[1] || first[1] >= hi[1] {
        return Ok(None);
    }
    let max = exterior.clearance + stepover;
    let mut best: Option<(f64, [f64; 2])> = None;
    for p in [
        [lo[0], first[1]],
        [hi[0], first[1]],
        [first[0], lo[1]],
        [first[0], hi[1]],
    ] {
        let d = (p[0] - first[0]).hypot(p[1] - first[1]);
        if !d.is_finite() || d == 0.0 || d > max || best.is_some_and(|(b, _)| d >= b) {
            continue;
        }
        if segment_admissible(topology, component, p, first, checks, cancelled)? {
            best = Some((d, p));
        }
    }
    Ok(best.map(|(_, p)| p))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn trace_projection_stays_on_accepted_segment() {
        assert_eq!(
            trace_points([6.0, 7.0], [1.0, 2.0], [9.0, 2.0])[0],
            [6.0, 2.0]
        );
        assert_eq!(
            trace_points([10.0, 7.0], [9.0, 2.0], [1.0, 2.0])[0],
            [9.0, 2.0]
        );
        assert_eq!(
            trace_points([6.0, 7.0], [1.0, 2.0], [1.0, 5.0])[0],
            [1.0, 5.0]
        );
        assert_eq!(
            trace_points([6.0, 7.0], [1.0, 2.0], [9.0, 3.0]),
            [[1.0, 2.0], [1.0, 2.0], [9.0, 3.0]]
        );
    }
}
