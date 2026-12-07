//! D6.14: entrada helicoidal candidata, discretizada en segmentos XYZ.
//! Sin aproximacion, retirada, engagement ni actualizacion de material.
use super::{
    contours::segment_admissible,
    interior_access::{InteriorRegion, rectangle_admissible, square},
    polygons::MAX_VERTICES,
    topology::Topology,
};
use std::{
    f64::consts::{PI, TAU},
    sync::atomic::{AtomicBool, Ordering},
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum HelixDirection {
    Clockwise,
    Counterclockwise,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct HelixSpec {
    pub(super) start_z: f64,
    pub(super) max_stepdown_mm: f64,
    pub(super) radius_mm: f64,
    pub(super) pitch_mm: f64,
    pub(super) cutting_feed_mm_min: f64,
    pub(super) max_chord_error_mm: f64,
    pub(super) direction: HelixDirection,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct HelixSegment {
    pub(super) from: [f64; 3],
    pub(super) to: [f64; 3],
}

#[derive(Debug, PartialEq)]
pub(super) struct HelixEntry {
    pub(super) component: usize,
    pub(super) center: [f64; 2],
    pub(super) radius_mm: f64,
    pub(super) turns: f64,
    pub(super) slope: f64,
    pub(super) feed_mm_min: f64,
    pub(super) segments: Vec<HelixSegment>,
}

fn check(cancelled: &AtomicBool) -> Result<(), String> {
    if cancelled.load(Ordering::Relaxed) {
        Err("Calculo cancelado".into())
    } else {
        Ok(())
    }
}

// La pendiente es la de la helice ideal. Las cuerdas son algo mas cortas;
// limitar el angulo a 5 grados acota el incremento ideal a < 0,032 %.
// Reservar la mitad de la tolerancia de cuerda para redondeos numericos.
fn parameters(z: f64, spec: HelixSpec) -> Result<(f64, f64, f64), String> {
    let depth = spec.start_z - z;
    if !z.is_finite()
        || !depth.is_finite()
        || depth <= 0.0
        || ![
            spec.max_stepdown_mm,
            spec.radius_mm,
            spec.pitch_mm,
            spec.cutting_feed_mm_min,
            spec.max_chord_error_mm,
        ]
        .iter()
        .all(|v| v.is_finite() && *v > 0.0)
        || depth > spec.max_stepdown_mm
    {
        return Err("Cotas o parametros de helice invalidos".into());
    }
    let turns = depth / spec.pitch_mm;
    let slope = (spec.pitch_mm / TAU) / spec.radius_mm;
    let max_angle = (4.0
        * (spec.max_chord_error_mm / spec.radius_mm / 4.0)
            .sqrt()
            .min(1.0)
            .asin())
    .min(PI / 36.0);
    if ![turns, slope, max_angle, turns * TAU]
        .iter()
        .all(|v| v.is_finite() && *v > 0.0)
    {
        return Err("Geometria de helice fuera de rango".into());
    }
    Ok((turns, slope, max_angle))
}

fn point(center: [f64; 2], spec: HelixSpec, turns: f64, z: f64) -> Result<[f64; 3], String> {
    // Reducir el argumento trigonometrico incluso tras muchas revoluciones.
    let sign = match spec.direction {
        HelixDirection::Clockwise => -1.0,
        HelixDirection::Counterclockwise => 1.0,
    };
    let (s, c) = (sign * TAU * turns.fract()).sin_cos();
    let dx = spec.radius_mm * c;
    let dy = spec.radius_mm * s;
    let p = [center[0] + dx, center[1] + dy, z];
    let actual = [p[0] - center[0], p[1] - center[1]];
    // Limitar perdida de precision al sumar coordenadas modelo. No cambiar
    // el radio para acomodar una posicion numericamente inrepresentable.
    let error = (actual[0] - dx).hypot(actual[1] - dy);
    let tolerance = (spec.max_chord_error_mm * 0.25).min(spec.radius_mm * 1e-10);
    if !p.iter().all(|v| v.is_finite())
        || !error.is_finite()
        || error > tolerance
        || ((actual[0].hypot(actual[1]) / spec.radius_mm) - 1.0).abs() > 1e-10
    {
        return Err("Precision insuficiente para conservar el radio de helice".into());
    }
    Ok(p)
}

impl HelixEntry {
    /// Evalua una posicion con el radio solicitado. None significa que el
    /// cuadrado circunscrito o una cuerda no se certifica en esta componente.
    /// Err significa parametros, precision, presupuesto o cancelacion: no
    /// convertirlo en fallo geometrico que habilite una entrada alternativa.
    /// El campo a Z objetivo protege frente al mismo objetivo en cotas
    /// superiores, por monotonia. El llamante debe resolver acceso al inicio.
    pub(super) fn plan(
        topology: &Topology<'_, '_>,
        component: usize,
        center: [f64; 2],
        spec: HelixSpec,
        max_segments: usize,
        checks_left: &mut usize,
        cancelled: &AtomicBool,
    ) -> Result<Option<Self>, String> {
        check(cancelled)?;
        let z = topology.rows().z();
        let (turns, slope, max_angle) = parameters(z, spec)?;
        if !center.iter().all(|v| v.is_finite()) || topology.components().get(component).is_none() {
            return Err("Posicion o componente de helice invalida".into());
        }
        // Revalidar para el radio REAL solicitado; no confiar en un booleano
        // de accesibilidad obtenido con otro radio o con otra topologia.
        if !rectangle_admissible(
            topology,
            component,
            square(center, spec.radius_mm),
            checks_left,
            cancelled,
        )? {
            return Ok(None);
        }
        let estimate = (turns * TAU / max_angle).ceil().max(1.0);
        if !estimate.is_finite() || estimate > max_segments.min(MAX_VERTICES) as f64 {
            return Err("Limite de segmentos de helice excedido".into());
        }
        let n = estimate as usize;
        let mut segments = Vec::new();
        segments.try_reserve_exact(n).map_err(|e| e.to_string())?;
        let mut from = point(center, spec, 0.0, spec.start_z)?;
        let depth = spec.start_z - z;
        // Repartir el angulo total en cuerdas iguales: evita un ultimo tramo
        // casi nulo. La ultima revolucion puede ser parcial; no variar pitch.
        for i in 1..=n {
            check(cancelled)?;
            let t = i as f64 / n as f64;
            let zz = if i == n { z } else { spec.start_z - depth * t };
            let to = point(center, spec, turns * t, zz)?;
            let chord = (to[0] - from[0]).hypot(to[1] - from[1]);
            let drop = from[2] - to[2];
            let relative_slope = (drop / chord) / slope;
            // La discretizacion lineal aumenta ligeramente la pendiente.
            // Rechazar degeneracion o incremento superior al 0,1 % (incluye
            // margen numerico); no compensar cambiando pitch ni radio.
            if chord <= 0.0
                || drop <= 0.0
                || zz < z
                || !relative_slope.is_finite()
                || !(1.0 - 1e-8..=1.001).contains(&relative_slope)
            {
                return Err("Precision insuficiente para discretizar la helice".into());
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
            segments.push(HelixSegment { from, to });
            from = to;
        }
        check(cancelled)?;
        Ok(Some(Self {
            component,
            center,
            radius_mm: spec.radius_mm,
            turns,
            slope,
            feed_mm_min: spec.cutting_feed_mm_min,
            segments,
        }))
    }

    /// Probar otras posiciones de la misma region, en orden determinista.
    /// Compartir comprobaciones de filas; agotar candidatos no equivale a
    /// demostrar que la helice no cabe. No modificar radio ni modo.
    pub(super) fn plan_region(
        topology: &Topology<'_, '_>,
        region: &InteriorRegion,
        spec: HelixSpec,
        max_segments: usize,
        max_candidates: usize,
        checks_left: &mut usize,
        cancelled: &AtomicBool,
    ) -> Result<Option<Self>, String> {
        check(cancelled)?;
        parameters(topology.rows().z(), spec)?;
        if topology.components().get(region.component).is_none_or(|c| {
            c.kind != super::topology::RegionKind::Interior || c.cells != region.cells
        }) {
            return Err("Region interior de helice invalida".into());
        }
        for (i, candidate) in region.candidates.iter().enumerate() {
            check(cancelled)?;
            if i >= max_candidates.min(MAX_VERTICES) {
                return Err("Limite de candidatos de helice excedido".into());
            }
            if let Some(plan) = Self::plan(
                topology,
                region.component,
                candidate.xy,
                spec,
                max_segments,
                checks_left,
                cancelled,
            )? {
                return Ok(Some(plan));
            }
        }
        check(cancelled)?;
        Ok(None)
    }
}
