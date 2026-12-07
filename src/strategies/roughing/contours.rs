//! Familias de contornos candidatos de un nivel horizontal D6.
//! No genera movimientos NC, enlaces, entradas ni declara cobertura.
use super::{
    polygons::{BooleanOp, MAX_VERTICES, PolygonFrame, PolygonSet, SCALE},
    topology::Topology,
};
use std::sync::atomic::{AtomicBool, Ordering};

// Pequeña separacion inicial del borde cuantizado. No es el radio de fresa:
// el campo de centros ya incorpora ese radio y el sobreespesor.
const INITIAL_UNITS: u64 = 10;
const MAX_LEVELS: usize = 100_000;

#[derive(Clone, Copy, Debug)]
pub(super) struct ContourLimits {
    pub(super) levels: usize,
    pub(super) vertices: usize,
    pub(super) row_checks: usize,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum ContourKind {
    Outer,
    Hole,
}

#[derive(Debug, PartialEq)]
pub(super) struct Contour {
    pub(super) component: usize,
    pub(super) level: usize,
    pub(super) index: usize,
    pub(super) kind: ContourKind,
    // Cierre implicito, sin repetir el primer punto.
    pub(super) points: Vec<[f64; 2]>,
    pub(super) admissible: bool,
}

#[derive(Debug, PartialEq)]
pub(super) struct ContourFamily {
    pub(super) component: usize,
    pub(super) z: f64,
    pub(super) step_mm: f64,
    pub(super) frame: PolygonFrame,
    pub(super) levels: Vec<ContourLevel>,
}

#[derive(Debug, PartialEq)]
pub(super) struct ContourLevel {
    pub(super) distance_mm: f64,
    pub(super) contours: Vec<Contour>,
}

fn check_cancelled(cancelled: &AtomicBool) -> Result<(), String> {
    if cancelled.load(Ordering::Relaxed) {
        Err("Calculo cancelado".into())
    } else {
        Ok(())
    }
}

// Cotas hacia fuera de X del segmento dentro de una banda Y cerrada.
// a.y <= b.y y la banda intersecta el segmento. Se verifican tambien los
// bordes compartidos: si hay duda numerica, se rechaza conservadoramente.
fn strip_x(a: [f64; 2], b: [f64; 2], low: f64, high: f64) -> Option<[f64; 2]> {
    let x_min = a[0].min(b[0]);
    let x_max = a[0].max(b[0]);
    if a[1] == b[1] || a[0] == b[0] {
        return Some([x_min, x_max]);
    }
    let dy = b[1] - a[1];
    let dx = b[0] - a[0];
    if !dy.next_up().is_finite() || dy.next_down() <= 0.0 || !dx.is_finite() {
        return None;
    }
    let t0 = if low <= a[1] {
        0.0
    } else {
        (((low - a[1]).next_down().max(0.0) / dy.next_up()).next_down()).max(0.0)
    };
    let t1 = if high >= b[1] {
        1.0
    } else {
        (((high - a[1]).next_up() / dy.next_down()).next_up()).min(1.0)
    };
    if !t0.is_finite() || !t1.is_finite() || t0 > t1 {
        return None;
    }
    let (lo_t, hi_t) = if dx > 0.0 { (t0, t1) } else { (t1, t0) };
    let lo = (a[0] + (dx.next_down() * lo_t).next_down())
        .next_down()
        .max(x_min);
    let hi = (a[0] + (dx.next_up() * hi_t).next_up())
        .next_up()
        .min(x_max);
    (lo.is_finite() && hi.is_finite() && lo <= hi).then_some([lo, hi])
}

/// Verifica todo el segmento XY en el nivel de la topologia, no solo sus
/// vertices. Cada banda Y intersectada debe contener su intervalo X completo
/// en un unico intervalo de la componente. Contactos por esquina no bastan.
/// Puede rechazar un segmento valido que solo roce el borde de una celda.
/// El presupuesto de comprobaciones se comparte entre todos los segmentos.
pub(super) fn segment_admissible(
    topology: &Topology<'_, '_>,
    component: usize,
    mut a: [f64; 2],
    mut b: [f64; 2],
    checks_left: &mut usize,
    cancelled: &AtomicBool,
) -> Result<bool, String> {
    check_cancelled(cancelled)?;
    if topology.components().get(component).is_none() {
        return Err("Componente de contorno invalida".into());
    }
    if !a.iter().chain(&b).all(|v| v.is_finite()) {
        return Err("Segmento no finito".into());
    }
    if a[1] > b[1] {
        std::mem::swap(&mut a, &mut b);
    }
    let rows = topology.rows();
    let [nx, ny] = rows.dimensions();
    let lower = rows.cell_bounds(0, 0).ok_or("Dominio sin celdas")?;
    let upper = rows
        .cell_bounds(nx - 1, ny - 1)
        .ok_or("Dominio sin celdas")?;
    if a[0].min(b[0]) < lower[0] || a[0].max(b[0]) > upper[2] || a[1] < lower[1] || b[1] > upper[3]
    {
        return Ok(false);
    }
    // Primera fila cuyo borde superior alcanza a.y. Busqueda logaritmica;
    // las filas de borde se incluyen deliberadamente por ambos lados.
    let (mut l, mut h) = (0, ny);
    while l < h {
        let m = l + (h - l) / 2;
        if rows.cell_bounds(0, m).ok_or("Fila invalida")?[3] < a[1] {
            l = m + 1;
        } else {
            h = m;
        }
    }
    let mut visited = false;
    for y in l..ny {
        check_cancelled(cancelled)?;
        let bounds = rows.cell_bounds(0, y).ok_or("Fila invalida")?;
        if bounds[1] > b[1] {
            break;
        }
        *checks_left = checks_left
            .checked_sub(1)
            .ok_or("Limite de comprobaciones de contornos excedido")?;
        visited = true;
        let Some([x0, x1]) = strip_x(a, b, bounds[1], bounds[3]) else {
            return Ok(false);
        };
        let row = rows.row(y).ok_or("Fila invalida")?;
        let (mut left, mut right) = (0, row.len());
        while left < right {
            let mid = left + (right - left) / 2;
            if rows.run_bounds(y, mid).ok_or("Intervalo invalido")?[2] < x0 {
                left = mid + 1;
            } else {
                right = mid;
            }
        }
        let Some(rect) = rows.run_bounds(y, left) else {
            return Ok(false);
        };
        if rect[0] > x0 || rect[2] < x1 || topology.run_label(y, left) != Some(component) {
            return Ok(false);
        }
    }
    Ok(visited)
}

impl ContourFamily {
    /// Genera offsets absolutos desde la componente original. El paso se
    /// cuantiza hacia abajo para no aumentar el paso lateral solicitado.
    /// No aplica otro radio de herramienta. El primer inset es de 0,001 mm.
    /// El agotamiento de offsets no significa que se haya retirado el material.
    /// Cada familia tiene presupuesto propio, incluida la vectorizacion.
    pub(super) fn generate(
        topology: &Topology<'_, '_>,
        component: usize,
        stepover: f64,
        limits: ContourLimits,
        cancelled: &AtomicBool,
    ) -> Result<Self, String> {
        Self::generate_in_domain(topology, component, stepover, None, limits, cancelled)
    }

    /// Limita solo la generacion de candidatos; la topologia y la validacion
    /// de todos los segmentos siguen usando el dominio de acceso original.
    /// El rectangulo opcional es una decision de estrategia, no de geometria
    /// ni un limite fisico de movimiento.
    pub(super) fn generate_in_domain(
        topology: &Topology<'_, '_>,
        component: usize,
        stepover: f64,
        domain: Option<[f64; 4]>,
        limits: ContourLimits,
        cancelled: &AtomicBool,
    ) -> Result<Self, String> {
        check_cancelled(cancelled)?;
        let units = (stepover * SCALE).floor();
        if !units.is_finite() || units < 1.0 || units > (super::polygons::MAX_COORD / 4) as f64 {
            return Err("Paso lateral de contornos invalido o inferior a la cuantizacion".into());
        }
        let units = units as u64;
        let vertex_limit = limits.vertices.min(MAX_VERTICES);
        let level_limit = limits.levels.min(MAX_LEVELS);
        let base = PolygonSet::from_component(topology, component, vertex_limit, cancelled)?;
        let base = if let Some(bounds) = domain {
            let window = PolygonSet::from_rectangle(base.frame(), bounds)?;
            base.boolean(&window, BooleanOp::Intersection, vertex_limit, cancelled)?
        } else {
            base
        };
        let mut result = Self {
            component,
            z: topology.rows().z(),
            step_mm: units as f64 / SCALE,
            frame: base.frame(),
            levels: Vec::new(),
        };
        let mut total_vertices = 0usize;
        let mut checks_left = limits.row_checks;
        // Una ultima llamada vacia permite distinguir terminacion natural de
        // truncamiento por limite. Los niveles no vacios nunca lo superan.
        for level in 0..=level_limit {
            check_cancelled(cancelled)?;
            let distance = (level as u64)
                .checked_mul(units)
                .and_then(|n| n.checked_add(INITIAL_UNITS))
                .ok_or("Distancia de contorno fuera de rango")?;
            let distance_mm = distance as f64 / SCALE;
            let offset = base.offset(-distance_mm, vertex_limit, cancelled)?;
            if offset.paths().is_empty() {
                check_cancelled(cancelled)?;
                return Ok(result);
            }
            if level == level_limit {
                return Err("Limite de niveles de contornos excedido".into());
            }
            let mut contours = Vec::new();
            contours
                .try_reserve_exact(offset.paths().len())
                .map_err(|e| e.to_string())?;
            for (index, path) in offset.paths().iter().enumerate() {
                check_cancelled(cancelled)?;
                total_vertices = total_vertices
                    .checked_add(path.len())
                    .ok_or("Recuento fuera de rango")?;
                if total_vertices > vertex_limit {
                    return Err("Limite acumulado de vertices de contornos excedido".into());
                }
                let signed_area: i128 = path
                    .iter()
                    .zip(path.iter().cycle().skip(1))
                    .map(|(a, b)| {
                        i128::from(a.x) * i128::from(b.y) - i128::from(a.y) * i128::from(b.x)
                    })
                    .sum();
                let kind = if signed_area > 0 {
                    ContourKind::Outer
                } else {
                    ContourKind::Hole
                };
                let mut points = Vec::new();
                points
                    .try_reserve_exact(path.len())
                    .map_err(|e| e.to_string())?;
                for &p in path {
                    check_cancelled(cancelled)?;
                    let xy = offset.frame().decode(p);
                    if !xy.iter().all(|v| v.is_finite()) {
                        return Err("Contorno no finito".into());
                    }
                    points.push(xy);
                }
                let mut admissible = true;
                for (&a, &b) in points.iter().zip(points.iter().cycle().skip(1)) {
                    // Un punto duplicado tras decodificar es degenerado.
                    if a == b
                        || !segment_admissible(
                            topology,
                            component,
                            a,
                            b,
                            &mut checks_left,
                            cancelled,
                        )?
                    {
                        admissible = false;
                        break;
                    }
                }
                contours.push(Contour {
                    component,
                    level,
                    index,
                    kind,
                    points,
                    admissible,
                });
            }
            result.levels.try_reserve(1).map_err(|e| e.to_string())?;
            result.levels.push(ContourLevel {
                distance_mm,
                contours,
            });
        }
        Err("Generacion de contornos incompleta".into())
    }
}
