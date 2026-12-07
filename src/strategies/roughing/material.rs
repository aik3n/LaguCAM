//! Estado geometrico del material de una operacion, por nivel horizontal.
//! No es espacio de centros de herramienta, ni Heightfield de simulacion.
//! Actualizacion por barridos interiores de segmentos previamente verificados.
use super::polygons::{BooleanOp, PolygonSet};
use std::sync::atomic::{AtomicBool, Ordering};

#[derive(Clone, Debug, PartialEq)]
pub(super) struct MaterialLayer {
    z: f64,
    stock: PolygonSet,
    protected: PolygonSet,
    removed: PolygonSet,
    pending: PolygonSet,
}

fn check_cancelled(cancelled: &AtomicBool) -> Result<(), String> {
    if cancelled.load(Ordering::Relaxed) {
        Err("Calculo cancelado".into())
    } else {
        Ok(())
    }
}

// Limite de vertices del estado persistente; no es un presupuesto de RSS
// ni del workspace de Clipper. Cada booleana tambien limita sus entradas y
// salidas. Se contabilizan por separado las cuatro colecciones almacenadas.
fn check_state_limit(sets: [&PolygonSet; 4], limit: usize) -> Result<(), String> {
    let mut count = 0usize;
    for set in sets {
        for path in set.paths() {
            count = count
                .checked_add(path.len())
                .ok_or("Recuento fuera de rango")?;
            if count > limit {
                return Err("Limite de vertices del material excedido".into());
            }
        }
    }
    Ok(())
}

impl MaterialLayer {
    /// B: seccion XY rectangular del bruto a la cota z.
    /// P: region material que se debe conservar, suministrada por el llamante;
    /// no usar como P el complemento del campo de centros de fresa.
    /// El estado inicial tiene V vacio y M = B \\ P (P recortado a B).
    /// La geometria es cuantizada; no certifica material despejado ni colisiones.
    /// El llamante debe suministrar la proteccion de material apropiada a z.
    pub(super) fn initial(
        z: f64,
        stock_bounds: [f64; 4],
        protection: &PolygonSet,
        limit: usize,
        cancelled: &AtomicBool,
    ) -> Result<Self, String> {
        check_cancelled(cancelled)?;
        if !z.is_finite() {
            return Err("Nivel de material no finito".into());
        }
        if limit < 4 {
            return Err("Limite insuficiente para el bruto".into());
        }
        let frame = protection.frame();
        let stock = PolygonSet::from_rectangle(frame, stock_bounds)?;
        let protected = if protection.paths().is_empty() {
            PolygonSet::empty(frame)
        } else {
            stock.boolean(protection, BooleanOp::Intersection, limit, cancelled)?
        };
        let pending = if protected.paths().is_empty() {
            stock.clone()
        } else {
            stock.boolean(&protected, BooleanOp::Difference, limit, cancelled)?
        };
        let removed = PolygonSet::empty(frame);
        check_state_limit([&stock, &protected, &removed, &pending], limit)?;
        check_cancelled(cancelled)?;
        Ok(Self {
            z,
            stock,
            protected,
            removed,
            pending,
        })
    }

    /// Actualizar por un segmento previamente verificado contra el objetivo.
    /// Solo horizontal o vertical; las rampas XYZ requieren recorte por nivel
    /// en una etapa posterior. El radio es nominal, sin sobreespesor.
    /// V es una union interior ortogonal, recortada al bruto cuantizado.
    /// M sigue siendo aproximacion poligonal; no autoriza enlaces o rapidos.
    /// Si una operacion falla, no se modifica el estado publicado.
    pub(super) fn apply_verified_segment(
        &mut self,
        from: [f64; 3],
        to: [f64; 3],
        radius: f64,
        max_strip: f64,
        limit: usize,
        cancelled: &AtomicBool,
    ) -> Result<(), String> {
        check_cancelled(cancelled)?;
        if from.iter().chain(&to).any(|v| !v.is_finite())
            || !radius.is_finite()
            || radius <= 0.0
            || !max_strip.is_finite()
            || max_strip <= 0.0
        {
            return Err("Segmento o herramienta de barrido invalido".into());
        }
        let a = [from[0], from[1]];
        let b = [to[0], to[1]];
        if a != b && from[2] != to[2] {
            return Err("Barrido XYZ inclinado aun no soportado".into());
        }
        if from[2].min(to[2]) > self.z {
            return Ok(());
        }
        let swept = super::sweep::flat_segment(
            self.stock.frame(),
            a,
            b,
            radius,
            max_strip,
            limit,
            cancelled,
        )?;
        if swept.paths().is_empty() {
            return Ok(());
        }
        let clipped = swept.boolean(&self.stock, BooleanOp::Intersection, limit, cancelled)?;
        if clipped.paths().is_empty() {
            return Ok(());
        }
        if !clipped.is_orthogonal() || !self.removed.is_orthogonal() {
            return Err("Material eliminado no ortogonal".into());
        }
        // Control adicional: no ocultar una invasion recortando contra P.
        // No sustituye la verificacion previa del disco nominal completo.
        if !self.protected.paths().is_empty()
            && !clipped
                .boolean(&self.protected, BooleanOp::Intersection, limit, cancelled)?
                .paths()
                .is_empty()
        {
            return Err("Barrido intersecta material protegido".into());
        }
        let removed = self
            .removed
            .boolean(&clipped, BooleanOp::Union, limit, cancelled)?;
        if !removed.is_orthogonal() {
            return Err("Union de material eliminado no ortogonal".into());
        }
        // Recalcular desde B y P, no acumular redondeo sobre M de cada paso.
        let available =
            self.stock
                .boolean(&self.protected, BooleanOp::Difference, limit, cancelled)?;
        let pending = available.boolean(&removed, BooleanOp::Difference, limit, cancelled)?;
        check_state_limit([&self.stock, &self.protected, &removed, &pending], limit)?;
        check_cancelled(cancelled)?;
        self.removed = removed;
        self.pending = pending;
        Ok(())
    }

    pub(super) fn z(&self) -> f64 {
        self.z
    }
    pub(super) fn stock(&self) -> &PolygonSet {
        &self.stock
    }
    pub(super) fn protected(&self) -> &PolygonSet {
        &self.protected
    }
    pub(super) fn removed(&self) -> &PolygonSet {
        &self.removed
    }
    pub(super) fn pending(&self) -> &PolygonSet {
        &self.pending
    }
}

#[cfg(test)]
mod tests {
    use super::super::polygons::PolygonFrame;
    use super::*;

    const LIMIT: usize = 100_000;
    const STOCK: [f64; 4] = [0.0, 0.0, 10.0, 10.0];

    fn rect(frame: PolygonFrame, bounds: [f64; 4]) -> PolygonSet {
        PolygonSet::from_rectangle(frame, bounds).unwrap()
    }

    fn assert_partition(layer: &MaterialLayer, pending: f64, cancel: &AtomicBool) {
        assert_eq!(layer.stock().area_mm2(), 100.0);
        assert_eq!(layer.pending().area_mm2(), pending);
        assert_eq!(layer.protected().area_mm2(), 100.0 - pending);
        assert!(layer.removed().paths().is_empty());
        assert_eq!(layer.removed().area_mm2(), 0.0);
        for set in [layer.protected(), layer.removed(), layer.pending()] {
            assert_eq!(layer.stock().frame(), set.frame());
        }
        if !layer.protected().paths().is_empty() && !layer.pending().paths().is_empty() {
            assert!(
                layer
                    .pending()
                    .boolean(layer.protected(), BooleanOp::Intersection, LIMIT, cancel)
                    .unwrap()
                    .paths()
                    .is_empty()
            );
            let reunited = layer
                .pending()
                .boolean(layer.protected(), BooleanOp::Union, LIMIT, cancel)
                .unwrap();
            assert_eq!(reunited.area_mm2(), 100.0);
            assert!(
                reunited
                    .boolean(layer.stock(), BooleanOp::Xor, LIMIT, cancel)
                    .unwrap()
                    .paths()
                    .is_empty()
            );
        }
    }

    #[test]
    fn d6_material_initial_empty_full_and_partial_protection() {
        let cancel = AtomicBool::new(false);
        let frame = PolygonFrame::new([-20.0, 30.0]).unwrap();
        for (protection, expected) in [
            (PolygonSet::empty(frame), 100.0),
            (rect(frame, [-2.0, -2.0, 12.0, 12.0]), 0.0),
            (rect(frame, [12.0, 0.0, 15.0, 10.0]), 100.0),
            (rect(frame, [-5.0, 2.0, 5.0, 8.0]), 70.0),
            (rect(frame, [10.0, 0.0, 12.0, 10.0]), 100.0),
        ] {
            let layer = MaterialLayer::initial(4.0, STOCK, &protection, LIMIT, &cancel).unwrap();
            assert_eq!(layer.z(), 4.0);
            assert_partition(&layer, expected, &cancel);
            assert_eq!(
                layer,
                MaterialLayer::initial(4.0, STOCK, &protection, LIMIT, &cancel).unwrap()
            );
        }
    }

    #[test]
    fn d6_material_island_pocket_and_disconnected_pending() {
        let cancel = AtomicBool::new(false);
        let frame = PolygonFrame::new([0.0; 2]).unwrap();
        let stock = rect(frame, STOCK);
        let island = rect(frame, [3.0, 3.0, 7.0, 7.0]);
        let outside_island = MaterialLayer::initial(6.0, STOCK, &island, LIMIT, &cancel).unwrap();
        assert_partition(&outside_island, 84.0, &cancel);
        assert_eq!(outside_island.pending().paths().len(), 2);
        assert!(outside_island.pending().contains_sample(1.0, 1.0));
        assert!(!outside_island.pending().contains_sample(5.0, 5.0));
        let walls = stock
            .boolean(&island, BooleanOp::Difference, LIMIT, &cancel)
            .unwrap();
        let pocket = MaterialLayer::initial(3.0, STOCK, &walls, LIMIT, &cancel).unwrap();
        assert_partition(&pocket, 16.0, &cancel);
        assert!(pocket.pending().contains_sample(5.0, 5.0));
        assert!(!pocket.pending().contains_sample(1.0, 1.0));
        let divider = rect(frame, [4.0, 0.0, 6.0, 10.0]);
        let split = MaterialLayer::initial(3.0, STOCK, &divider, LIMIT, &cancel).unwrap();
        assert_partition(&split, 80.0, &cancel);
        assert_eq!(split.pending().paths().len(), 2);
        assert!(split.pending().contains_sample(1.0, 5.0));
        assert!(split.pending().contains_sample(9.0, 5.0));
        assert!(!split.pending().contains_sample(5.0, 5.0));
        // Ningun radio de herramienta se aplica al material: son conjuntos
        // distintos, y dos niveles pueden tener distinta proteccion suministrada.
        assert_eq!(outside_island.stock(), pocket.stock());
        assert_ne!(outside_island.pending(), pocket.pending());
    }

    #[test]
    fn d6_material_sweep_accumulation_overlap_and_levels() {
        let cancel = AtomicBool::new(false);
        let frame = PolygonFrame::new([0.0; 2]).unwrap();
        let empty = PolygonSet::empty(frame);
        let mut layer = MaterialLayer::initial(4.0, STOCK, &empty, LIMIT, &cancel).unwrap();
        let mut below = MaterialLayer::initial(3.0, STOCK, &empty, LIMIT, &cancel).unwrap();
        let a = [-2.0, 3.0, 4.0];
        let b = [12.0, 3.0, 4.0];
        let step = 0.02;
        layer
            .apply_verified_segment(a, b, 1.0, step, LIMIT, &cancel)
            .unwrap();
        below
            .apply_verified_segment(a, b, 1.0, step, LIMIT, &cancel)
            .unwrap();
        assert_eq!(below.removed().area_mm2(), 0.0);
        let first = layer.removed().clone();
        assert!(first.area_mm2() > 19.0 && first.area_mm2() <= 20.0);
        assert!(first.contains_sample(5.0, 3.0));
        assert!(!first.contains_sample(5.0, 4.1));
        layer
            .apply_verified_segment(b, a, 1.0, step, LIMIT, &cancel)
            .unwrap();
        assert!(
            first
                .boolean(layer.removed(), BooleanOp::Xor, LIMIT, &cancel)
                .unwrap()
                .paths()
                .is_empty()
        );
        layer
            .apply_verified_segment(
                [5.0, -2.0, 4.0],
                [5.0, 12.0, 4.0],
                1.0,
                step,
                LIMIT,
                &cancel,
            )
            .unwrap();
        assert!(layer.removed().area_mm2() > 34.0 && layer.removed().area_mm2() <= 36.0);
        assert!((layer.removed().area_mm2() + layer.pending().area_mm2() - 100.0).abs() < 1e-8);
        assert!(
            layer
                .removed()
                .boolean(layer.pending(), BooleanOp::Intersection, LIMIT, &cancel)
                .unwrap()
                .paths()
                .is_empty()
        );
        assert!(
            first
                .boolean(layer.removed(), BooleanOp::Difference, LIMIT, &cancel)
                .unwrap()
                .paths()
                .is_empty()
        );
        assert!(
            layer
                .removed()
                .boolean(layer.stock(), BooleanOp::Difference, LIMIT, &cancel)
                .unwrap()
                .paths()
                .is_empty()
        );
        let area = layer.removed().area_mm2();
        layer
            .apply_verified_segment([8.0, 8.0, 8.0], [8.0, 8.0, 4.0], 1.0, step, LIMIT, &cancel)
            .unwrap();
        assert!(layer.removed().contains_sample(8.0, 8.0));
        assert!(
            layer.removed().area_mm2() > area + 2.9
                && layer.removed().area_mm2() <= area + std::f64::consts::PI
        );
        assert!((layer.removed().area_mm2() + layer.pending().area_mm2() - 100.0).abs() < 1e-8);
        below
            .apply_verified_segment([8.0, 8.0, 8.0], [8.0, 8.0, 4.0], 1.0, step, LIMIT, &cancel)
            .unwrap();
        assert!(below.removed().paths().is_empty());
    }

    #[test]
    fn d6_material_sweep_protection_and_transactional_errors() {
        let cancel = AtomicBool::new(false);
        let frame = PolygonFrame::new([0.0; 2]).unwrap();
        let island = rect(frame, [4.0, 4.0, 6.0, 6.0]);
        let mut layer = MaterialLayer::initial(4.0, STOCK, &island, LIMIT, &cancel).unwrap();
        let initial = layer.pending().clone();
        assert!(
            layer
                .apply_verified_segment(
                    [0.0, 5.0, 4.0],
                    [10.0, 5.0, 4.0],
                    1.0,
                    0.02,
                    LIMIT,
                    &cancel
                )
                .is_err()
        );
        assert_eq!(layer.pending(), &initial);
        assert!(layer.removed().paths().is_empty());
        assert!(
            layer
                .apply_verified_segment(
                    [0.0, 1.0, 4.0],
                    [10.0, 1.0, 3.0],
                    1.0,
                    0.02,
                    LIMIT,
                    &cancel
                )
                .is_err()
        );
        assert!(
            layer
                .apply_verified_segment([0.0, 1.0, 4.0], [10.0, 1.0, 4.0], 1.0, 0.02, 8, &cancel)
                .is_err()
        );
        assert_eq!(layer.pending(), &initial);
        layer
            .apply_verified_segment(
                [-5.0, -5.0, 4.0],
                [-4.0, -5.0, 4.0],
                1.0,
                0.02,
                LIMIT,
                &cancel,
            )
            .unwrap();
        assert_eq!(layer.pending(), &initial);
        layer
            .apply_verified_segment([0.0, 1.5, 4.0], [10.0, 1.5, 4.0], 1.0, 0.02, LIMIT, &cancel)
            .unwrap();
        assert!(layer.removed().area_mm2() > 19.0);
        assert_eq!(layer.protected().area_mm2(), 4.0);
        assert!(
            (layer.removed().area_mm2() + layer.pending().area_mm2() + 4.0 - 100.0).abs() < 1e-8
        );
        let removed = layer.removed().clone();
        let pending = layer.pending().clone();
        cancel.store(true, Ordering::Relaxed);
        assert!(
            layer
                .apply_verified_segment(
                    [0.0, 8.0, 4.0],
                    [10.0, 8.0, 4.0],
                    1.0,
                    0.02,
                    LIMIT,
                    &cancel
                )
                .is_err()
        );
        assert_eq!(layer.removed(), &removed);
        assert_eq!(layer.pending(), &pending);
    }

    #[test]
    fn d6_material_invalid_input_budget_and_cancellation() {
        let cancel = AtomicBool::new(false);
        let frame = PolygonFrame::new([0.0; 2]).unwrap();
        let empty = PolygonSet::empty(frame);
        assert!(MaterialLayer::initial(f64::NAN, STOCK, &empty, LIMIT, &cancel).is_err());
        for bounds in [
            [0.0, 0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0, 1.0],
            [0.0, 0.0, 0.00001, 1.0],
            [0.0, 0.0, f64::INFINITY, 1.0],
        ] {
            assert!(MaterialLayer::initial(0.0, bounds, &empty, LIMIT, &cancel).is_err());
        }
        for limit in 0..8 {
            assert!(MaterialLayer::initial(0.0, STOCK, &empty, limit, &cancel).is_err());
        }
        assert!(MaterialLayer::initial(0.0, STOCK, &empty, 8, &cancel).is_ok());
        let island = rect(frame, [3.0, 3.0, 7.0, 7.0]);
        // 4 bruto + 4 protegido + 8 pendiente; ninguna coleccion eliminada.
        assert!(MaterialLayer::initial(0.0, STOCK, &island, 15, &cancel).is_err());
        assert!(MaterialLayer::initial(0.0, STOCK, &island, 16, &cancel).is_ok());
        cancel.store(true, Ordering::Relaxed);
        assert!(MaterialLayer::initial(0.0, STOCK, &empty, LIMIT, &cancel).is_err());
    }
}
