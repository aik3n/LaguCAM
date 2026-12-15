//! Representacion compartida de movimientos CAM, sin algoritmo de enlaces.
//! Las decisiones de mecanizado pertenecen a cada estrategia.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlannedMoveKind {
    /// Desplazamiento rapido sin avance programado.
    RapidTraverse,
    /// Traslado controlado en vacio (G1), no contabilizado como corte.
    /// No constituye por si solo un certificado de espacio libre.
    ControlledTraverse,
    /// Entrada controlada hacia la zona de mecanizado.
    Approach,
    /// Movimiento de mecanizado controlado.
    Cutting,
    /// Retirada controlada de la zona de mecanizado.
    Retract,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlannedMove {
    pub kind: PlannedMoveKind,
    pub from: [f64; 3],
    pub to: [f64; 3],
    pub pass_index: usize,
    /// None: avance general de la operacion en G1; G0 exige None.
    /// Some: avance especifico en mm/min, independiente de unidades NC.
    pub feed_mm_min: Option<f64>,
    /// Solicitud de parada exacta al final del movimiento; no implica que el
    /// controlador la soporte. El post debe rechazar exportacion si no la realiza.
    pub stop_after: bool,
}

/// Contrato compartido por validacion CAM y postprocesado.
pub(crate) fn valid_move_feed(kind: PlannedMoveKind, feed: Option<f64>) -> bool {
    match feed {
        None => true,
        Some(value) => {
            kind != PlannedMoveKind::RapidTraverse
                && value.is_finite()
                && value > 0.0
                && value <= 1_000_000.0
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct PlannedToolpath {
    pub moves: Vec<PlannedMove>,
    pub reference_z: f64,
    pub approach_z: f64,
    pub clearance_z: f64,
}
