//! D6.12: politica de entrada y penetracion vertical candidata.
//! No es una trayectoria CAM completa: faltan acceso al punto inicial,
//! retirada, comprobacion fisica de herramienta y planificacion de operacion.
use super::{contours::segment_admissible, topology::Topology};
use std::sync::atomic::{AtomicBool, Ordering};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum DirectPolicy {
    Yes,
    No,
    OnlyIfNecessary,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum ProgressiveMode {
    Ramp,
    Helix,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum ProgressiveStatus {
    NotEvaluated,
    // Solo tras validar una entrada progresiva completa del modo solicitado.
    Viable,
    Unavailable,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum SkipReason {
    DirectUnavailable,
    ProgressiveUnavailable,
    BothUnavailable,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum EntryDecision {
    FreeAccess,
    Direct,
    EvaluateProgressive(ProgressiveMode),
    Progressive(ProgressiveMode),
    Skip(SkipReason),
}

/// Seleccion pura, sin generar ni autorizar movimientos. free_verified
/// requiere un acceso COMPLETO ya verificado por el llamante; clear_at_section
/// no basta. direct_available requiere un testigo de penetracion valido.
/// Los estados progresivos describen SOLO el modo configurado, no se
/// intercambia rampa por helice automaticamente. Un error de calculo o
/// cancelacion no se debe convertir en Unavailable.
pub(super) fn select_entry(
    policy: DirectPolicy,
    free_verified: bool,
    direct_available: bool,
    mode: ProgressiveMode,
    progressive: ProgressiveStatus,
) -> EntryDecision {
    if free_verified {
        return EntryDecision::FreeAccess;
    }
    if policy == DirectPolicy::Yes {
        return if direct_available {
            EntryDecision::Direct
        } else {
            EntryDecision::Skip(SkipReason::DirectUnavailable)
        };
    }
    match progressive {
        ProgressiveStatus::NotEvaluated => EntryDecision::EvaluateProgressive(mode),
        ProgressiveStatus::Viable => EntryDecision::Progressive(mode),
        ProgressiveStatus::Unavailable => match policy {
            DirectPolicy::No => EntryDecision::Skip(SkipReason::ProgressiveUnavailable),
            DirectPolicy::OnlyIfNecessary if direct_available => EntryDecision::Direct,
            DirectPolicy::OnlyIfNecessary => EntryDecision::Skip(SkipReason::BothUnavailable),
            DirectPolicy::Yes => unreachable!("Politica directa resuelta anteriormente"),
        },
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) struct DirectSpec {
    // Cota inicial de penetracion, NO altura de seguridad ni aproximacion.
    pub(super) start_z: f64,
    pub(super) max_stepdown_mm: f64,
    pub(super) cutting_feed_mm_min: f64,
    pub(super) feed_percent: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct DirectEntry {
    pub(super) component: usize,
    pub(super) from: [f64; 3],
    pub(super) to: [f64; 3],
    pub(super) feed_mm_min: f64,
}

fn check(cancelled: &AtomicBool) -> Result<(), String> {
    if cancelled.load(Ordering::Relaxed) {
        Err("Calculo cancelado".into())
    } else {
        Ok(())
    }
}

impl DirectEntry {
    /// Construir un testigo vertical a la cota objetivo de la topologia.
    /// En el campo plano, si el centro es admisible a Z inferior, toda la
    /// vertical superior es admisible respecto al mismo campo/objetivo.
    /// No prueba espacio libre de bruto: se considera penetracion de corte.
    /// El llamante suministra la cota inicial alcanzable, herramienta apta
    /// para penetracion axial y condiciones de corte. No altera material.
    /// None: posicion no certificada. Err: entrada invalida, limite o error;
    /// no usar Err como motivo para activar una alternativa de entrada.
    pub(super) fn plan(
        topology: &Topology<'_, '_>,
        component: usize,
        xy: [f64; 2],
        spec: DirectSpec,
        checks_left: &mut usize,
        cancelled: &AtomicBool,
    ) -> Result<Option<Self>, String> {
        check(cancelled)?;
        let z = topology.rows().z();
        let depth = spec.start_z - z;
        if !z.is_finite()
            || !spec.start_z.is_finite()
            || !depth.is_finite()
            || depth <= 0.0
            || !spec.max_stepdown_mm.is_finite()
            || spec.max_stepdown_mm <= 0.0
            || depth > spec.max_stepdown_mm
            || !spec.cutting_feed_mm_min.is_finite()
            || spec.cutting_feed_mm_min <= 0.0
            || !spec.feed_percent.is_finite()
            || spec.feed_percent <= 0.0
            || spec.feed_percent > 100.0
        {
            return Err("Cotas, paso Z o avance de penetracion invalidos".into());
        }
        // Multiplicar por la fraccion primero evita desbordamiento de F*p.
        let feed = spec.cutting_feed_mm_min * (spec.feed_percent / 100.0);
        if !feed.is_finite() || feed <= 0.0 {
            return Err("Avance de penetracion fuera de rango".into());
        }
        if !segment_admissible(topology, component, xy, xy, checks_left, cancelled)? {
            check(cancelled)?;
            return Ok(None);
        }
        check(cancelled)?;
        Ok(Some(Self {
            component,
            from: [xy[0], xy[1], spec.start_z],
            to: [xy[0], xy[1], z],
            feed_mm_min: feed,
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn d6_entry_policy_all_combinations() {
        use DirectPolicy::{No, OnlyIfNecessary, Yes};
        use EntryDecision::{Direct, EvaluateProgressive, FreeAccess, Progressive, Skip};
        use ProgressiveStatus::{NotEvaluated, Unavailable, Viable};
        for mode in [ProgressiveMode::Ramp, ProgressiveMode::Helix] {
            for policy in [Yes, No, OnlyIfNecessary] {
                for direct in [false, true] {
                    for status in [NotEvaluated, Viable, Unavailable] {
                        assert_eq!(select_entry(policy, true, direct, mode, status), FreeAccess);
                    }
                }
            }
            for status in [NotEvaluated, Viable, Unavailable] {
                assert_eq!(select_entry(Yes, false, true, mode, status), Direct);
                assert_eq!(
                    select_entry(Yes, false, false, mode, status),
                    Skip(SkipReason::DirectUnavailable)
                );
            }
            for direct in [false, true] {
                for policy in [No, OnlyIfNecessary] {
                    assert_eq!(
                        select_entry(policy, false, direct, mode, NotEvaluated),
                        EvaluateProgressive(mode)
                    );
                    assert_eq!(
                        select_entry(policy, false, direct, mode, Viable),
                        Progressive(mode)
                    );
                }
                assert_eq!(
                    select_entry(No, false, direct, mode, Unavailable),
                    Skip(SkipReason::ProgressiveUnavailable)
                );
            }
            assert_eq!(
                select_entry(OnlyIfNecessary, false, true, mode, Unavailable),
                Direct
            );
            assert_eq!(
                select_entry(OnlyIfNecessary, false, false, mode, Unavailable),
                Skip(SkipReason::BothUnavailable)
            );
        }
    }
}
