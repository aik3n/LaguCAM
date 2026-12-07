//! D6.10: pasadas complementarias exteriores sobre material pendiente.
//! El resultado es una proyeccion condicional, no un estado ejecutado ni NC.
use super::{
    contours::segment_admissible,
    material::MaterialLayer,
    polygons::{BooleanOp, MAX_COORD, MAX_VERTICES, PolygonSet, SCALE},
    topology::{RegionKind, Topology},
};
use std::sync::atomic::{AtomicBool, Ordering};

#[derive(Clone, Copy, Debug)]
pub(super) struct ResidualLimits {
    pub(super) vertices: usize,
    pub(super) candidates: usize,
    pub(super) strokes: usize,
    pub(super) row_checks: usize,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct ResidualStroke {
    pub(super) component: usize,
    pub(super) from: [f64; 2],
    pub(super) to: [f64; 2],
}

#[derive(Debug, PartialEq)]
pub(super) struct ExteriorResidualPlan {
    pub(super) z: f64,
    pub(super) strokes: Vec<ResidualStroke>,
    // Solo si se ejecutan TODAS las pasadas con entradas y condiciones validas.
    pub(super) projected: MaterialLayer,
    // Clasificacion aproximada del pendiente tras las pasadas propuestas.
    pub(super) within_exterior_envelope: PolygonSet,
    pub(super) outside_exterior_envelope: PolygonSet,
}

fn check(cancelled: &AtomicBool) -> Result<(), String> {
    if cancelled.load(Ordering::Relaxed) {
        Err("Calculo cancelado".into())
    } else {
        Ok(())
    }
}

// El eliminado es ortogonal entero. Comparar area exacta para no perder
// incrementos pequenos por conversion del area total a f64.
fn area2(set: &PolygonSet) -> i128 {
    set.paths()
        .iter()
        .map(|p| {
            p.iter()
                .zip(p.iter().cycle().skip(1))
                .map(|(a, b)| i128::from(a.x) * i128::from(b.y) - i128::from(a.y) * i128::from(b.x))
                .sum::<i128>()
        })
        .sum()
}

impl ExteriorResidualPlan {
    /// Recibe el material tras los cortes anteriores realmente aceptados por
    /// el planificador CAM. No aplica automaticamente cadenas sin entrada.
    /// El radio nominal debe corresponder al campo de contacto de la topologia.
    /// Muestreo horizontal por filas, no algoritmo exhaustivo de accesibilidad.
    /// Cada pasada es independiente; su entrada/retirada y engagement pendientes.
    /// Los limites acotan vertices por operacion/estado, no RSS de Clipper.
    pub(super) fn plan(
        topology: &Topology<'_, '_>,
        material: &MaterialLayer,
        radius: f64,
        stepover: f64,
        max_strip: f64,
        limits: ResidualLimits,
        cancelled: &AtomicBool,
    ) -> Result<Self, String> {
        check(cancelled)?;
        let r = radius * SCALE;
        let strip = (max_strip * SCALE).floor();
        if material.z() != topology.rows().z()
            || !r.is_finite()
            || r <= 5.0
            || r > (MAX_COORD / 4) as f64
            || !stepover.is_finite()
            || stepover < 1.0 / SCALE
            || !strip.is_finite()
            || strip < 1.0
            || strip > MAX_COORD as f64
        {
            return Err("Nivel o parametros de residuos invalidos".into());
        }
        let limit = limits.vertices.min(MAX_VERTICES);
        let mut vertices = 0usize;
        for set in [
            material.stock(),
            material.protected(),
            material.removed(),
            material.pending(),
        ] {
            for path in set.paths() {
                check(cancelled)?;
                vertices = vertices
                    .checked_add(path.len())
                    .ok_or("Recuento fuera de rango")?;
                if vertices > limit {
                    return Err("Limite de vertices del material excedido".into());
                }
            }
        }
        let frame = material.stock().frame();
        let mut result = Self {
            z: material.z(),
            strokes: Vec::new(),
            projected: material.clone(),
            within_exterior_envelope: PolygonSet::empty(frame),
            outside_exterior_envelope: PolygonSet::empty(frame),
        };
        if material.pending().paths().is_empty() {
            check(cancelled)?;
            return Ok(result);
        }
        // Envolvente exterior: union de cajas de intervalos dilatadas por r
        // en X/Y. Sobrestima el disco en las esquinas, deliberadamente. Es
        // una clasificacion cuantizada del campo, no prueba de imposibilidad
        // fisica ni de acceso a una region (la rejilla puede excluir centros).
        let pad = r.ceil() as i64 + 4;
        let mut rects = Vec::new();
        let rows = topology.rows();
        let [_, ny] = rows.dimensions();
        let mut candidates_left = limits.candidates.min(MAX_VERTICES);
        let mut row_checks = limits.row_checks;
        let mut previous_area = area2(result.projected.removed());
        for y in 0..ny {
            check(cancelled)?;
            for i in 0..rows.row(y).ok_or("Fila invalida")?.len() {
                check(cancelled)?;
                let id = topology.run_label(y, i).ok_or("Intervalo sin componente")?;
                if topology
                    .components()
                    .get(id)
                    .ok_or("Componente invalida")?
                    .kind
                    != RegionKind::Exterior
                {
                    continue;
                }
                let [x0, y0, x1, y1] = rows.run_bounds(y, i).ok_or("Intervalo invalido")?;
                if rects.len() >= limit / 4 {
                    return Err("Limite de envolvente exterior excedido".into());
                }
                let rect = [
                    frame.encode_axis(0, x0)? - pad,
                    frame.encode_axis(1, y0)? - pad,
                    frame.encode_axis(0, x1)? + pad,
                    frame.encode_axis(1, y1)? + pad,
                ];
                if rect.iter().any(|v| v.abs() > MAX_COORD) {
                    return Err("Envolvente exterior fuera de rango".into());
                }
                rects.try_reserve(1).map_err(|e| e.to_string())?;
                rects.push(rect);
                if result.projected.pending().paths().is_empty() {
                    continue;
                }
                let h = y1 - y0;
                let n = (h / stepover).ceil().max(1.0);
                // Comprobar antes de convertir y antes de iterar. El limite
                // duro tambien evita conversiones saturadas en plataformas.
                if !n.is_finite() || n > candidates_left.min(MAX_VERTICES) as f64 {
                    return Err("Limite de candidatos de residuos excedido".into());
                }
                let n = n as usize;
                let inset = 0.001_f64.min((x1 - x0) * 0.25);
                for j in 0..n {
                    check(cancelled)?;
                    if result.projected.pending().paths().is_empty() {
                        break;
                    }
                    candidates_left = candidates_left
                        .checked_sub(1)
                        .ok_or("Limite de candidatos de residuos excedido")?;
                    let yy = y0 + h * ((j as f64 + 0.5) / n as f64);
                    let a = [x0 + inset, yy];
                    let b = [x1 - inset, yy];
                    if !(y0 < yy && yy < y1 && x0 < a[0] && a[0] < b[0] && b[0] < x1) {
                        return Err("Pasada de residuos degenerada por precision".into());
                    }
                    if !segment_admissible(topology, id, a, b, &mut row_checks, cancelled)? {
                        continue;
                    }
                    // El barrido debe aumentar V, no solo atravesar un lugar
                    // que parece pendiente. El modelo previo rechaza P.
                    result.projected.apply_verified_segment(
                        [a[0], a[1], result.z],
                        [b[0], b[1], result.z],
                        radius,
                        max_strip,
                        limit,
                        cancelled,
                    )?;
                    let area = area2(result.projected.removed());
                    if area < previous_area {
                        return Err("Area eliminada decreciente".into());
                    }
                    if area == previous_area {
                        continue;
                    }
                    if result.strokes.len() >= limits.strokes.min(MAX_VERTICES) {
                        return Err("Limite de pasadas de residuos excedido".into());
                    }
                    result.strokes.try_reserve(1).map_err(|e| e.to_string())?;
                    result.strokes.push(ResidualStroke {
                        component: id,
                        from: a,
                        to: b,
                    });
                    previous_area = area;
                }
            }
        }
        let envelope = PolygonSet::from_integer_rectangles(frame, &rects, limit, cancelled)?;
        let pending = result.projected.pending();
        if !pending.paths().is_empty() {
            if envelope.paths().is_empty() {
                result.outside_exterior_envelope = pending.clone();
            } else {
                result.within_exterior_envelope =
                    pending.boolean(&envelope, BooleanOp::Intersection, limit, cancelled)?;
                result.outside_exterior_envelope =
                    pending.boolean(&envelope, BooleanOp::Difference, limit, cancelled)?;
            }
        }
        check(cancelled)?;
        Ok(result)
    }
}
