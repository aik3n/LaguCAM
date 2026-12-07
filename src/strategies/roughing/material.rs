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

// El eliminado es ortogonal entero. Comparar area exacta para no perder
// incrementos pequenos por conversion del area total a f64.
pub(super) fn area2(set: &PolygonSet) -> i128 {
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

// Proyeccion XY del subsegmento cuyo extremo inferior de fresa llega a z.
// Si cruza z, calcular desde el extremo bajo un parametro redondeado hacia
// dentro. Acotar el error de coordenadas con intervalos y reducir el radio
// por esa cota, para no atribuir material eliminado fuera del barrido real.
// Como antes, no modela la longitud axial util de la fresa.
fn clipped_xy(
    mut low: [f64; 3],
    mut high: [f64; 3],
    z: f64,
    radius: f64,
) -> Result<Option<([f64; 2], [f64; 2], f64)>, String> {
    if low[2] > high[2] {
        std::mem::swap(&mut low, &mut high);
    }
    let a = [low[0], low[1]];
    let b = [high[0], high[1]];
    if low[2] > z {
        return Ok(None);
    }
    if high[2] <= z || a == b {
        return Ok(Some((a, b, radius)));
    }
    if low[2] == z {
        return Ok(Some((a, a, radius)));
    }
    let numerator = (z - low[2]).next_down().max(0.0);
    let denominator = (high[2] - low[2]).next_up();
    if !numerator.is_finite() || !denominator.is_finite() || denominator <= 0.0 {
        return Err("Precision insuficiente para recortar barrido XYZ".into());
    }
    let t = (numerator / denominator).next_down().clamp(0.0, 1.0);
    if t == 0.0 {
        return Ok(Some((a, a, radius)));
    }
    let mut end = a;
    let mut error = 0.0_f64;
    for i in 0..2 {
        if a[i] == b[i] {
            continue;
        }
        let d = b[i] - a[i];
        let lo = (a[i] + (d.next_down() * t).next_down()).next_down();
        let hi = (a[i] + (d.next_up() * t).next_up()).next_up();
        end[i] = a[i] + d * t;
        if ![lo, hi, end[i]].iter().all(|v| v.is_finite()) || end[i] < lo || end[i] > hi {
            return Err("Precision insuficiente para recortar barrido XYZ".into());
        }
        let e = (end[i] - lo).max(hi - end[i]).next_up();
        error = (error + e).next_up();
    }
    let inner_radius = (radius - error).next_down();
    if !inner_radius.is_finite() || inner_radius <= 0.0 {
        return Err("Radio insuficiente tras recortar barrido XYZ".into());
    }
    Ok(Some((a, end, inner_radius)))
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
    /// Recortar el segmento XYZ a la porcion cuya punta llega al nivel.
    /// El radio es nominal, sin sobreespesor; se reduce solo para acotar
    /// error numerico al interpolar el extremo recortado.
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
        let Some((a, b, radius)) = clipped_xy(from, to, self.z, radius)? else {
            return Ok(());
        };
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
        if !self.protected.paths().is_empty() {
            let overlap =
                clipped.boolean(&self.protected, BooleanOp::Intersection, limit, cancelled)?;
            if !overlap.paths().is_empty() {
                return Err(format!(
                    "Barrido intersecta material protegido: layer_z_mm={:.9} from_xyz={:?} to_xyz={:?} clipped_from_xy={:?} clipped_to_xy={:?} sweep_radius_mm={:.9} strip_mm={:.9} overlap_mm2={:.9} swept_in_stock_mm2={:.9}",
                    self.z,
                    from,
                    to,
                    a,
                    b,
                    radius,
                    max_strip,
                    overlap.area_mm2(),
                    clipped.area_mm2()
                ));
            }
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
    fn d6_material_clips_xyz_at_each_level() {
        let cancel = AtomicBool::new(false);
        let frame = PolygonFrame::new([0.0; 2]).unwrap();
        let empty = PolygonSet::empty(frame);
        let from = [1.0, 5.0, 6.0];
        let to = [9.0, 5.0, 2.0];
        for z in [1.0, 2.0, 4.0, 6.0] {
            let mut layer = MaterialLayer::initial(z, STOCK, &empty, LIMIT, &cancel).unwrap();
            layer
                .apply_verified_segment(from, to, 0.5, 0.02, LIMIT, &cancel)
                .unwrap();
            let mut reversed = MaterialLayer::initial(z, STOCK, &empty, LIMIT, &cancel).unwrap();
            reversed
                .apply_verified_segment(to, from, 0.5, 0.02, LIMIT, &cancel)
                .unwrap();
            assert!(
                layer
                    .removed()
                    .boolean(reversed.removed(), BooleanOp::Xor, LIMIT, &cancel)
                    .unwrap()
                    .paths()
                    .is_empty()
            );
            match z {
                1.0 => assert!(layer.removed().paths().is_empty()),
                2.0 => {
                    assert!(layer.removed().contains_sample(9.0, 5.0));
                    assert!(!layer.removed().contains_sample(8.0, 5.0));
                    assert!(layer.removed().area_mm2() > 0.7 && layer.removed().area_mm2() < 0.8);
                }
                4.0 => {
                    assert!(layer.removed().contains_sample(6.0, 5.0));
                    assert!(!layer.removed().contains_sample(4.0, 5.0));
                    assert!(layer.removed().area_mm2() > 4.6 && layer.removed().area_mm2() < 4.8);
                }
                6.0 => {
                    assert!(layer.removed().contains_sample(2.0, 5.0));
                    assert!(layer.removed().area_mm2() > 8.6 && layer.removed().area_mm2() < 8.8);
                }
                _ => unreachable!(),
            }
            assert!((layer.removed().area_mm2() + layer.pending().area_mm2() - 100.0).abs() < 1e-8);
        }
        // La proteccion fuera del subsegmento no se debe invadir ni siquiera
        // si la proyeccion completa de la rampa pasa por ella a mayor Z.
        let island = rect(frame, [1.0, 4.0, 3.0, 6.0]);
        let mut layer = MaterialLayer::initial(4.0, STOCK, &island, LIMIT, &cancel).unwrap();
        layer
            .apply_verified_segment(from, to, 0.5, 0.02, LIMIT, &cancel)
            .unwrap();
        let before = layer.clone();
        assert!(
            layer
                .apply_verified_segment([2.0, 5.0, 6.0], [2.0, 5.0, 4.0], 0.5, 0.02, LIMIT, &cancel)
                .is_err()
        );
        assert_eq!(layer, before);
    }

    #[test]
    fn d6_material_sweep_protection_and_transactional_errors() {
        let cancel = AtomicBool::new(false);
        let frame = PolygonFrame::new([0.0; 2]).unwrap();
        let island = rect(frame, [4.0, 4.0, 6.0, 6.0]);
        let mut layer = MaterialLayer::initial(4.0, STOCK, &island, LIMIT, &cancel).unwrap();
        let initial = layer.pending().clone();
        let error = layer
            .apply_verified_segment([0.0, 5.0, 4.0], [10.0, 5.0, 4.0], 1.0, 0.02, LIMIT, &cancel)
            .unwrap_err();
        assert!(error.contains("Barrido intersecta material protegido"));
        assert!(error.contains("layer_z_mm=4.000000000"));
        assert!(error.contains("from_xyz=[0.0, 5.0, 4.0]"));
        assert!(error.contains("to_xyz=[10.0, 5.0, 4.0]"));
        let overlap: f64 = error
            .split_once("overlap_mm2=")
            .unwrap()
            .1
            .split_whitespace()
            .next()
            .unwrap()
            .parse()
            .unwrap();
        assert!(overlap > 3.8 && overlap <= 4.0);
        assert_eq!(layer.pending(), &initial);
        assert!(layer.removed().paths().is_empty());
        assert!(
            layer
                .apply_verified_segment(
                    [0.0, 1.0, 4.0],
                    [10.0, 1.0, f64::NAN],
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
