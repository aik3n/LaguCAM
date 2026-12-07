//! D6.13: entrada progresiva rectilinea con zigzag a pendiente constante.
//! No incluye acceso al inicio, retirada, engagement ni actualizacion de material.
use super::{
    contours::segment_admissible, interior_access::RampRoom, polygons::MAX_VERTICES,
    topology::Topology,
};
use std::sync::atomic::{AtomicBool, Ordering};

#[derive(Clone, Copy, Debug)]
pub(super) struct RampSpec {
    pub(super) start_z: f64,
    pub(super) max_stepdown_mm: f64,
    pub(super) travel_mm: f64,
    pub(super) pitch_mm: f64,
    pub(super) cutting_feed_mm_min: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct RampSegment {
    pub(super) from: [f64; 3],
    pub(super) to: [f64; 3],
}

#[derive(Debug, PartialEq)]
pub(super) struct RampEntry {
    pub(super) component: usize,
    pub(super) travel_mm: f64,
    pub(super) slope: f64,
    pub(super) feed_mm_min: f64,
    pub(super) segments: Vec<RampSegment>,
}

fn check(cancelled: &AtomicBool) -> Result<(), String> {
    if cancelled.load(Ordering::Relaxed) {
        Err("Calculo cancelado".into())
    } else {
        Ok(())
    }
}

impl RampEntry {
    /// Evalua un testigo de recorrido, sin cambiar el modo de entrada.
    /// None: no existe testigo o no se certifica su recorrido; el llamante
    /// debe probar otros candidatos antes de declarar la rampa no disponible.
    /// Err: parametros, precision, presupuesto o cancelacion (no alternativa).
    /// Toda la proyeccion se verifica a Z objetivo; por monotonia del campo
    /// plano esto tambien protege respecto al objetivo en cotas superiores.
    /// La cota inicial debe ser alcanzable y la herramienta apta para rampa.
    pub(super) fn plan(
        topology: &Topology<'_, '_>,
        component: usize,
        xy: [f64; 2],
        room: Option<RampRoom>,
        spec: RampSpec,
        max_segments: usize,
        checks_left: &mut usize,
        cancelled: &AtomicBool,
    ) -> Result<Option<Self>, String> {
        check(cancelled)?;
        let z = topology.rows().z();
        let depth = spec.start_z - z;
        if !z.is_finite()
            || !xy.iter().all(|v| v.is_finite())
            || topology.components().get(component).is_none()
            || !depth.is_finite()
            || depth <= 0.0
            || ![
                spec.max_stepdown_mm,
                spec.travel_mm,
                spec.pitch_mm,
                spec.cutting_feed_mm_min,
            ]
            .iter()
            .all(|v| v.is_finite() && *v > 0.0)
            || depth > spec.max_stepdown_mm
        {
            return Err("Cotas o parametros de rampa invalidos".into());
        }
        let slope = spec.pitch_mm / spec.travel_mm;
        if !slope.is_finite() || slope <= 0.0 {
            return Err("Pendiente de rampa fuera de rango".into());
        }
        let Some(room) = room else {
            return Ok(None);
        };
        let end = room.end;
        let length = (end[0] - xy[0]).hypot(end[1] - xy[1]);
        if !length.is_finite()
            || length <= 0.0
            || length > spec.travel_mm
            || !room.travel_mm.is_finite()
            || (room.travel_mm - length).abs() > length * 1e-12
        {
            return Err("Testigo de recorrido de rampa invalido".into());
        }
        if !segment_admissible(topology, component, xy, end, checks_left, cancelled)? {
            return Ok(None);
        }
        // El descenso de un recorrido completo depende del espacio real,
        // nunca del recorrido solicitado si este no cabe.
        let drop = slope * length;
        if !drop.is_finite() || drop <= 0.0 {
            return Err("Descenso de rampa fuera de rango".into());
        }
        let limit = max_segments.min(MAX_VERTICES);
        let ratio = depth / drop;
        let nearest = ratio.round();
        // Evitar un ultimo tramo casi nulo por redondeo de un cociente entero.
        let estimate = if nearest >= 1.0 && (ratio - nearest).abs() <= 1e-12 {
            nearest
        } else {
            ratio.ceil().max(1.0)
        };
        if !estimate.is_finite() || estimate > limit as f64 {
            return Err("Limite de segmentos de rampa excedido".into());
        }
        let mut segments = Vec::new();
        segments
            .try_reserve_exact(estimate as usize)
            .map_err(|e| e.to_string())?;
        let mut from = [xy[0], xy[1], spec.start_z];
        let mut forward = true;
        for _ in 0..estimate as usize {
            check(cancelled)?;
            if segments.len() >= limit {
                return Err("Limite de segmentos de rampa excedido".into());
            }
            let remaining = from[2] - z;
            let target = if forward { end } else { xy };
            let last = segments.len() + 1 == estimate as usize;
            let t = if last {
                (remaining / drop).min(1.0)
            } else {
                1.0
            };
            let to = [
                if t == 1.0 {
                    target[0]
                } else {
                    from[0] + (target[0] - from[0]) * t
                },
                if t == 1.0 {
                    target[1]
                } else {
                    from[1] + (target[1] - from[1]) * t
                },
                if last {
                    z
                } else {
                    spec.start_z - drop * (segments.len() + 1) as f64
                },
            ];
            let actual_xy = (to[0] - from[0]).hypot(to[1] - from[1]);
            let actual_drop = from[2] - to[2];
            let actual_slope = actual_drop / actual_xy;
            // Si la precision de coordenadas no permite representar el tramo
            // (incluido el ultimo), no introducir un salto Z ni subir pendiente.
            // Tolerancia relativa solo para aritmetica f64, no para mecanizado.
            if !to.iter().all(|v| v.is_finite())
                || actual_xy <= 0.0
                || actual_drop <= 0.0
                || to[2] < z
                || !actual_slope.is_finite()
                || (actual_slope / slope - 1.0).abs() > 1e-10
            {
                return Err("Precision insuficiente para conservar la pendiente de rampa".into());
            }
            if !segment_admissible(
                topology,
                component,
                [from[0], from[1]],
                [to[0], to[1]],
                checks_left,
                cancelled,
            )? {
                return Ok(None);
            }
            segments.try_reserve(1).map_err(|e| e.to_string())?;
            segments.push(RampSegment { from, to });
            from = to;
            forward = !forward;
        }
        if from[2] != z {
            return Err("Rampa incompleta".into());
        }
        check(cancelled)?;
        Ok(Some(Self {
            component,
            travel_mm: length,
            slope,
            feed_mm_min: spec.cutting_feed_mm_min,
            segments,
        }))
    }
}
