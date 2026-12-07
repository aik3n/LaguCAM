//! D6.11: testigos de accesibilidad interior a una cota fija.
//! No decide el modo de entrada ni emite movimientos de penetracion.
use super::{
    contours::segment_admissible,
    material::MaterialLayer,
    polygons::{BooleanOp, MAX_COORD, MAX_VERTICES, PolygonSet, SCALE},
    topology::{RegionKind, Topology},
};
use std::sync::atomic::{AtomicBool, Ordering};

#[derive(Clone, Copy, Debug)]
pub(super) struct AccessSpec {
    // Radio nominal correspondiente al campo (no sumar sobreespesor).
    pub(super) tool_radius: f64,
    pub(super) ramp_travel: f64,
    // Radio del centro de la fresa, no radio exterior de la helice.
    pub(super) helix_radius: f64,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct AccessLimits {
    pub(super) candidates: usize,
    pub(super) row_checks: usize,
    pub(super) vertices: usize,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct RampRoom {
    pub(super) end: [f64; 2],
    pub(super) travel_mm: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct EntryCandidate {
    pub(super) xy: [f64; 2],
    // Posicion certificada en el campo a la cota objetivo. No autoriza
    // penetracion axial; la politica de entrada corresponde a D6.12.
    pub(super) ramp_room: Option<RampRoom>,
    // Un cuadrado circunscrito a la orbita cabe en la misma componente.
    pub(super) helix_room: bool,
    // Solo evidencia en la seccion material suministrada, NO en todo Z.
    pub(super) clear_at_section: bool,
}

#[derive(Debug, PartialEq)]
pub(super) struct InteriorRegion {
    pub(super) component: usize,
    pub(super) cells: usize,
    pub(super) bounds: [f64; 4],
    pub(super) candidates: Vec<EntryCandidate>,
}

#[derive(Debug, PartialEq)]
pub(super) struct InteriorAccess {
    pub(super) z: f64,
    pub(super) regions: Vec<InteriorRegion>,
}

fn check(cancelled: &AtomicBool) -> Result<(), String> {
    if cancelled.load(Ordering::Relaxed) {
        Err("Calculo cancelado".into())
    } else {
        Ok(())
    }
}

// Cotas hacia fuera del cuadrado. No se aplica otro radio de herramienta
// cuando este cuadrado representa espacio de centros de fresa.
pub(super) fn square(xy: [f64; 2], radius: f64) -> [f64; 4] {
    [
        (xy[0] - radius).next_down(),
        (xy[1] - radius).next_down(),
        (xy[0] + radius).next_up(),
        (xy[1] + radius).next_up(),
    ]
}

// Verificar un rectangulo cerrado completo, no solo esquinas o ejes.
// La regla de bandas Y es la misma que en segment_admissible.
pub(super) fn rectangle_admissible(
    topology: &Topology<'_, '_>,
    component: usize,
    rect: [f64; 4],
    checks_left: &mut usize,
    cancelled: &AtomicBool,
) -> Result<bool, String> {
    check(cancelled)?;
    if !rect.iter().all(|v| v.is_finite()) || rect[0] >= rect[2] || rect[1] >= rect[3] {
        return Ok(false);
    }
    let rows = topology.rows();
    let [nx, ny] = rows.dimensions();
    let low = rows.cell_bounds(0, 0).ok_or("Dominio sin celdas")?;
    let high = rows
        .cell_bounds(nx - 1, ny - 1)
        .ok_or("Dominio sin celdas")?;
    if rect[0] < low[0] || rect[1] < low[1] || rect[2] > high[2] || rect[3] > high[3] {
        return Ok(false);
    }
    let (mut l, mut h) = (0, ny);
    while l < h {
        let m = l + (h - l) / 2;
        if rows.cell_bounds(0, m).ok_or("Fila invalida")?[3] < rect[1] {
            l = m + 1;
        } else {
            h = m;
        }
    }
    let mut visited = false;
    for y in l..ny {
        check(cancelled)?;
        if rows.cell_bounds(0, y).ok_or("Fila invalida")?[1] > rect[3] {
            break;
        }
        *checks_left = checks_left
            .checked_sub(1)
            .ok_or("Limite de comprobaciones de accesibilidad excedido")?;
        visited = true;
        let row = rows.row(y).ok_or("Fila invalida")?;
        let (mut left, mut right) = (0, row.len());
        while left < right {
            let mid = left + (right - left) / 2;
            if rows.run_bounds(y, mid).ok_or("Intervalo invalido")?[2] < rect[0] {
                left = mid + 1;
            } else {
                right = mid;
            }
        }
        let Some(bounds) = rows.run_bounds(y, left) else {
            return Ok(false);
        };
        if bounds[0] > rect[0]
            || bounds[2] < rect[2]
            || topology.run_label(y, left) != Some(component)
        {
            return Ok(false);
        }
    }
    Ok(visited)
}

// Buscar un recorrido en cuatro direcciones cardinales. Si el recorrido
// solicitado no cabe, conservar el mayor testigo verificado por biseccion
// acotada. No es el maximo geometrico ni se aumenta la pendiente de rampa.
fn ramp_room(
    topology: &Topology<'_, '_>,
    component: usize,
    xy: [f64; 2],
    requested: f64,
    checks_left: &mut usize,
    cancelled: &AtomicBool,
) -> Result<Option<RampRoom>, String> {
    let mut best: Option<RampRoom> = None;
    for (axis, sign) in [(0usize, 1.0), (0, -1.0), (1, 1.0), (1, -1.0)] {
        let mut low = 0.0_f64;
        let mut high = requested;
        for trial in 0..=12 {
            check(cancelled)?;
            let d = if trial == 0 { high } else { low.midpoint(high) };
            if d <= low || d <= 0.0 {
                break;
            }
            let mut end = xy;
            end[axis] += sign * d;
            let actual = (end[axis] - xy[axis]).abs();
            if actual.is_finite()
                && actual > 0.0
                && actual <= requested
                && segment_admissible(topology, component, xy, end, checks_left, cancelled)?
            {
                low = d;
                if best.is_none_or(|b| actual > b.travel_mm) {
                    best = Some(RampRoom {
                        end,
                        travel_mm: actual,
                    });
                }
                if trial == 0 {
                    break;
                }
            } else {
                high = d;
            }
        }
        if best.is_some_and(|b| b.travel_mm == requested) {
            break;
        }
    }
    Ok(best)
}

// Solo testigo de despeje de ESTA seccion. Exigir cuadrado circunscrito
// al disco nominal dentro de V, no usar M vacio ni ausencia de contacto.
// El redondeo hacia fuera y margen entero protegen la aproximacion XY.
fn clear_at_section(
    material: &MaterialLayer,
    xy: [f64; 2],
    radius: f64,
    limit: usize,
    cancelled: &AtomicBool,
) -> Result<bool, String> {
    check(cancelled)?;
    if material.removed().paths().is_empty() {
        return Ok(false);
    }
    let frame = material.removed().frame();
    let [x0, y0, x1, y1] = square(xy, radius);
    let rect = [
        frame.encode_axis(0, x0)? - 4,
        frame.encode_axis(1, y0)? - 4,
        frame.encode_axis(0, x1)? + 4,
        frame.encode_axis(1, y1)? + 4,
    ];
    let footprint = PolygonSet::from_integer_rectangles(frame, &[rect], limit, cancelled)?;
    let missing = footprint.boolean(material.removed(), BooleanOp::Difference, limit, cancelled)?;
    Ok(missing.paths().is_empty())
}

impl InteriorAccess {
    /// Evalua centros de celdas admitidas de cada componente interior.
    /// Todas las regiones quedan registradas, aunque no haya testigos de
    /// rampa/helice. La falta de testigo NO demuestra imposibilidad fisica.
    /// El material es solo el estado de cortes aceptados a esta cota;
    /// no usar como ejecutadas proyecciones con entradas sin resolver.
    /// No modifica material, ni crea trayectorias, ni autoriza rapidos.
    pub(super) fn evaluate(
        topology: &Topology<'_, '_>,
        material: &MaterialLayer,
        spec: AccessSpec,
        limits: AccessLimits,
        cancelled: &AtomicBool,
    ) -> Result<Self, String> {
        check(cancelled)?;
        let z = topology.rows().z();
        let max_mm = (MAX_COORD / 4) as f64 / SCALE;
        if z != material.z()
            || !z.is_finite()
            || ![spec.tool_radius, spec.ramp_travel, spec.helix_radius]
                .iter()
                .all(|v| v.is_finite() && *v > 0.0 && *v <= max_mm)
            || spec.tool_radius * SCALE <= 5.0
        {
            return Err("Nivel o parametros de accesibilidad invalidos".into());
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
        if !material.removed().is_orthogonal() {
            return Err("Eliminado no ortogonal para comprobar despeje".into());
        }
        let components = topology.components();
        if components.len() > MAX_VERTICES {
            return Err("Limite de componentes excedido".into());
        }
        let mut regions = Vec::new();
        let mut mapping = Vec::new();
        mapping
            .try_reserve_exact(components.len())
            .map_err(|e| e.to_string())?;
        let mut candidates_left = limits.candidates.min(MAX_VERTICES);
        let mut checks_left = limits.row_checks;
        // Preflight de numero de centros. No truncar silenciosamente ni
        // descartar una componente cuando se agota el presupuesto.
        for (id, c) in components.iter().enumerate() {
            check(cancelled)?;
            if c.kind != RegionKind::Interior {
                mapping.push(None);
                continue;
            }
            candidates_left = candidates_left
                .checked_sub(c.cells)
                .ok_or("Limite de candidatos de accesibilidad excedido")?;
            let mut candidates = Vec::new();
            candidates
                .try_reserve_exact(c.cells)
                .map_err(|e| e.to_string())?;
            mapping.push(Some(regions.len()));
            regions.try_reserve(1).map_err(|e| e.to_string())?;
            regions.push(InteriorRegion {
                component: id,
                cells: c.cells,
                bounds: [
                    f64::INFINITY,
                    f64::INFINITY,
                    f64::NEG_INFINITY,
                    f64::NEG_INFINITY,
                ],
                candidates,
            });
        }
        let rows = topology.rows();
        for y in 0..rows.dimensions()[1] {
            check(cancelled)?;
            for (i, run) in rows.row(y).ok_or("Fila invalida")?.iter().enumerate() {
                check(cancelled)?;
                let id = topology.run_label(y, i).ok_or("Intervalo sin componente")?;
                let Some(index) = mapping.get(id).copied().ok_or("Componente invalida")? else {
                    continue;
                };
                let region = &mut regions[index];
                let b = rows.run_bounds(y, i).ok_or("Intervalo invalido")?;
                region.bounds[0] = region.bounds[0].min(b[0]);
                region.bounds[1] = region.bounds[1].min(b[1]);
                region.bounds[2] = region.bounds[2].max(b[2]);
                region.bounds[3] = region.bounds[3].max(b[3]);
                for x in run.start..run.end {
                    check(cancelled)?;
                    let b = rows.cell_bounds(x, y).ok_or("Celda invalida")?;
                    let xy = [b[0].midpoint(b[2]), b[1].midpoint(b[3])];
                    if !(b[0] < xy[0] && xy[0] < b[2] && b[1] < xy[1] && xy[1] < b[3])
                        || !segment_admissible(topology, id, xy, xy, &mut checks_left, cancelled)?
                    {
                        continue;
                    }
                    let ramp_room = ramp_room(
                        topology,
                        id,
                        xy,
                        spec.ramp_travel,
                        &mut checks_left,
                        cancelled,
                    )?;
                    let helix_room = rectangle_admissible(
                        topology,
                        id,
                        square(xy, spec.helix_radius),
                        &mut checks_left,
                        cancelled,
                    )?;
                    let clear_at_section =
                        clear_at_section(material, xy, spec.tool_radius, limit, cancelled)?;
                    if region.candidates.len() >= region.cells {
                        return Err("Recuento de candidatos inconsistente".into());
                    }
                    region.candidates.push(EntryCandidate {
                        xy,
                        ramp_room,
                        helix_room,
                        clear_at_section,
                    });
                }
            }
        }
        check(cancelled)?;
        Ok(Self { z, regions })
    }
}
