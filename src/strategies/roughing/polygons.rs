//! Adaptador vectorial experimental D6: booleanas y offsets en unidades enteras.
//! No certifica trayectorias: cuantizacion y arcos aproximados deben verificarse
//! contra el campo conservador original antes de emitir movimientos.
use super::topology::Topology;
use clipper2_rust::{
    ClipType, Clipper64, ClipperOffset, EndType, FillRule, JoinType, Paths64, Point64,
};
use std::sync::atomic::{AtomicBool, Ordering};

// 0,0001 mm por unidad; origen local comun para todas las operaciones.
pub(super) const SCALE: f64 = 10_000.0;
pub(super) const MAX_COORD: i64 = 10_000_000_000;
pub(super) const MAX_VERTICES: usize = 1_000_000;
const ARC_TOLERANCE: f64 = 10.0; // 0,001 mm, aproximacion, no margen de seguridad.

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct PolygonFrame {
    origin: [f64; 2],
}

#[derive(Clone, Debug, PartialEq)]
pub(super) struct PolygonSet {
    frame: PolygonFrame,
    paths: Paths64,
}

#[derive(Clone, Copy, Debug)]
pub(super) enum BooleanOp {
    Union,
    Intersection,
    Difference,
    Xor,
}

fn check_cancelled(cancelled: &AtomicBool) -> Result<(), String> {
    if cancelled.load(Ordering::Relaxed) {
        Err("Calculo cancelado".into())
    } else {
        Ok(())
    }
}

impl PolygonFrame {
    pub(super) fn new(origin: [f64; 2]) -> Result<Self, String> {
        if !origin.iter().all(|v| v.is_finite()) {
            return Err("Origen vectorial invalido".into());
        }
        Ok(Self { origin })
    }

    pub(super) fn encode_axis(self, axis: usize, value: f64) -> Result<i64, String> {
        let scaled = ((value - self.origin[axis]) * SCALE).round();
        if !scaled.is_finite() || scaled.abs() > MAX_COORD as f64 {
            return Err("Coordenada vectorial fuera de rango".into());
        }
        Ok(scaled as i64)
    }

    fn rectangle(self, bounds: [f64; 4]) -> Result<Vec<Point64>, String> {
        let x0 = self.encode_axis(0, bounds[0])?;
        let y0 = self.encode_axis(1, bounds[1])?;
        let x1 = self.encode_axis(0, bounds[2])?;
        let y1 = self.encode_axis(1, bounds[3])?;
        if x0 >= x1 || y0 >= y1 {
            return Err("Rectangulo degenerado por cuantizacion".into());
        }
        Ok(vec![
            Point64::new(x0, y0),
            Point64::new(x1, y0),
            Point64::new(x1, y1),
            Point64::new(x0, y1),
        ])
    }

    pub(super) fn decode(self, point: Point64) -> [f64; 2] {
        [
            self.origin[0] + point.x as f64 / SCALE,
            self.origin[1] + point.y as f64 / SCALE,
        ]
    }
}

fn area2(path: &[Point64]) -> i128 {
    path.iter()
        .zip(path.iter().cycle().skip(1))
        .map(|(a, b)| i128::from(a.x) * i128::from(b.y) - i128::from(a.y) * i128::from(b.x))
        .sum()
}

// Limite de vertices de entrada/salida, no presupuesto RSS del motor externo.
// La llamada al motor es sincrona: comprobar cancelacion antes y despues.
fn validate(paths: &Paths64, limit: usize, cancelled: &AtomicBool) -> Result<usize, String> {
    let limit = limit.min(MAX_VERTICES);
    let mut count = 0usize;
    for path in paths {
        check_cancelled(cancelled)?;
        count = count
            .checked_add(path.len())
            .ok_or("Recuento fuera de rango")?;
        if count > limit {
            return Err("Limite de vertices vectoriales excedido".into());
        }
        if path.len() < 3
            || path
                .iter()
                .any(|p| p.x < -MAX_COORD || p.x > MAX_COORD || p.y < -MAX_COORD || p.y > MAX_COORD)
            || area2(path) == 0
        {
            return Err("Poligono vectorial invalido".into());
        }
    }
    check_cancelled(cancelled)?;
    Ok(count)
}

fn boolean_paths(
    op: ClipType,
    a: &Paths64,
    b: &Paths64,
    limit: usize,
    cancelled: &AtomicBool,
) -> Result<Paths64, String> {
    check_cancelled(cancelled)?;
    let limit = limit.min(MAX_VERTICES);
    let n = validate(a, limit, cancelled)?;
    validate(b, limit - n, cancelled)?;
    if a.is_empty() && b.is_empty() {
        return Ok(Vec::new());
    }
    let mut engine = Clipper64::new();
    engine.set_preserve_collinear(false);
    engine.add_subject(a);
    engine.add_clip(b);
    let mut result = Vec::new();
    check_cancelled(cancelled)?;
    if !engine.execute(op, FillRule::NonZero, &mut result, None) || engine.error_code() != 0 {
        return Err(format!("Error booleano Clipper2: {}", engine.error_code()));
    }
    validate(&result, limit, cancelled)?;
    Ok(result)
}

impl PolygonSet {
    /// Interior encerrado por un lazo, sin interpretar agujeros. Solo para
    /// correspondencias del grafo: normalizar orientacion a positiva y usar
    /// el mismo marco de cuantizacion que la familia original.
    pub(super) fn from_contour_loop(
        frame: PolygonFrame,
        points: &[[f64; 2]],
        limit: usize,
        cancelled: &AtomicBool,
    ) -> Result<Self, String> {
        check_cancelled(cancelled)?;
        if points.len() < 3 || points.len() > limit.min(MAX_VERTICES) {
            return Err("Limite o longitud de lazo invalida".into());
        }
        let mut path = Vec::new();
        path.try_reserve_exact(points.len())
            .map_err(|e| e.to_string())?;
        for &[x, y] in points {
            check_cancelled(cancelled)?;
            path.push(Point64::new(
                frame.encode_axis(0, x)?,
                frame.encode_axis(1, y)?,
            ));
        }
        if area2(&path) < 0 {
            path.reverse();
        }
        let paths = vec![path];
        validate(&paths, limit, cancelled)?;
        Ok(Self { frame, paths })
    }
    /// Union de rectangulos en coordenadas ENTERAS del marco. Reservado a
    /// barridos interiores; sus intersecciones ortogonales son enteras.
    pub(super) fn from_integer_rectangles(
        frame: PolygonFrame,
        rectangles: &[[i64; 4]],
        limit: usize,
        cancelled: &AtomicBool,
    ) -> Result<Self, String> {
        check_cancelled(cancelled)?;
        let limit = limit.min(MAX_VERTICES);
        if rectangles.len().checked_mul(4).is_none_or(|n| n > limit) {
            return Err("Limite de rectangulos de barrido excedido".into());
        }
        let mut paths = Vec::new();
        paths
            .try_reserve_exact(rectangles.len())
            .map_err(|e| e.to_string())?;
        for &[x0, y0, x1, y1] in rectangles {
            check_cancelled(cancelled)?;
            if x0 >= x1
                || y0 >= y1
                || [x0, y0, x1, y1]
                    .iter()
                    .any(|&v| !(-MAX_COORD..=MAX_COORD).contains(&v))
            {
                return Err("Rectangulo entero invalido".into());
            }
            paths.push(vec![
                Point64::new(x0, y0),
                Point64::new(x1, y0),
                Point64::new(x1, y1),
                Point64::new(x0, y1),
            ]);
        }
        let paths = boolean_paths(ClipType::Union, &paths, &Vec::new(), limit, cancelled)?;
        let result = Self { frame, paths };
        if !result.is_orthogonal() {
            return Err("Union de barrido no ortogonal".into());
        }
        Ok(result)
    }

    pub(super) fn is_orthogonal(&self) -> bool {
        self.paths.iter().all(|p| {
            p.iter()
                .zip(p.iter().cycle().skip(1))
                .all(|(a, b)| a.x == b.x || a.y == b.y)
        })
    }

    pub(super) fn empty(frame: PolygonFrame) -> Self {
        Self {
            frame,
            paths: Vec::new(),
        }
    }

    /// Rectangulo en coordenadas modelo, cuantizado en el marco compartido.
    pub(super) fn from_rectangle(frame: PolygonFrame, bounds: [f64; 4]) -> Result<Self, String> {
        if !bounds.iter().all(|v| v.is_finite()) || bounds[0] >= bounds[2] || bounds[1] >= bounds[3]
        {
            return Err("Limites de rectangulo invalidos".into());
        }
        Ok(Self {
            frame,
            paths: vec![frame.rectangle(bounds)?],
        })
    }
    /// Vectorizar una sola componente: no conectar por esquina componentes
    /// distintas. Union de rectangulos de intervalos, con bordes compartidos
    /// cuantizados de forma identica. La rejilla y etiquetas siguen siendo
    /// la referencia de admisibilidad y topologia.
    pub(super) fn from_component(
        topology: &Topology<'_, '_>,
        component: usize,
        limit: usize,
        cancelled: &AtomicBool,
    ) -> Result<Self, String> {
        check_cancelled(cancelled)?;
        let limit = limit.min(MAX_VERTICES);
        let rows = topology.rows();
        let [nx, ny] = rows.dimensions();
        let lower = rows.cell_bounds(0, 0).ok_or("Dominio sin celdas")?;
        let frame = PolygonFrame::new([lower[0], lower[1]])?;
        let expected = topology
            .components()
            .get(component)
            .ok_or("Componente invalida")?
            .runs;
        if expected.checked_mul(4).is_none_or(|n| n > limit) {
            return Err("Limite de vertices de intervalos excedido".into());
        }
        // Rechazar una resolucion que colapse incluso una sola celda.
        for x in 0..nx {
            check_cancelled(cancelled)?;
            let b = rows.cell_bounds(x, 0).ok_or("Celda invalida")?;
            if frame.encode_axis(0, b[0])? >= frame.encode_axis(0, b[2])? {
                return Err("Resolucion X vectorial insuficiente".into());
            }
        }
        for y in 0..ny {
            check_cancelled(cancelled)?;
            let b = rows.cell_bounds(0, y).ok_or("Celda invalida")?;
            if frame.encode_axis(1, b[1])? >= frame.encode_axis(1, b[3])? {
                return Err("Resolucion Y vectorial insuficiente".into());
            }
        }
        let mut rectangles = Vec::new();
        rectangles
            .try_reserve_exact(expected)
            .map_err(|e| e.to_string())?;
        for y in 0..ny {
            check_cancelled(cancelled)?;
            for i in 0..rows.row(y).ok_or("Fila invalida")?.len() {
                check_cancelled(cancelled)?;
                if topology.run_label(y, i) == Some(component) {
                    if rectangles.len() == expected {
                        return Err("Recuento de componente inconsistente".into());
                    }
                    rectangles
                        .push(frame.rectangle(rows.run_bounds(y, i).ok_or("Intervalo invalido")?)?);
                }
            }
        }
        if rectangles.len() != expected {
            return Err("Recuento de componente inconsistente".into());
        }
        let paths = boolean_paths(ClipType::Union, &rectangles, &Vec::new(), limit, cancelled)?;
        // Todos los rectangulos son disjuntos en interior. La union debe
        // preservar su area entera exacta, incluidos los agujeros.
        if paths.iter().map(|p| area2(p)).sum::<i128>()
            != rectangles.iter().map(|p| area2(p)).sum::<i128>()
        {
            return Err("La union vectorial no conserva el area de intervalos".into());
        }
        Ok(Self { frame, paths })
    }

    pub(super) fn boolean(
        &self,
        other: &Self,
        op: BooleanOp,
        limit: usize,
        cancelled: &AtomicBool,
    ) -> Result<Self, String> {
        if self.frame != other.frame {
            return Err("Marcos vectoriales incompatibles".into());
        }
        let op = match op {
            BooleanOp::Union => ClipType::Union,
            BooleanOp::Intersection => ClipType::Intersection,
            BooleanOp::Difference => ClipType::Difference,
            BooleanOp::Xor => ClipType::Xor,
        };
        let paths = boolean_paths(op, &self.paths, &other.paths, limit, cancelled)?;
        Ok(Self {
            frame: self.frame,
            paths,
        })
    }

    /// Delta en mm: positivo dilata, negativo erosiona. Los arcos son
    /// aproximados y el resultado nunca es una prueba de seguridad CAM.
    pub(super) fn offset(
        &self,
        delta: f64,
        limit: usize,
        cancelled: &AtomicBool,
    ) -> Result<Self, String> {
        let limit = limit.min(MAX_VERTICES);
        validate(&self.paths, limit, cancelled)?;
        let units = (delta * SCALE).round();
        if !units.is_finite()
            || units.abs() > (MAX_COORD / 4) as f64
            || (delta != 0.0 && units == 0.0)
        {
            return Err("Offset fuera de rango o inferior a la cuantizacion".into());
        }
        let margin = 2 * units.abs() as i64 + 2;
        if self
            .paths
            .iter()
            .flatten()
            .any(|p| p.x.abs() > MAX_COORD - margin || p.y.abs() > MAX_COORD - margin)
        {
            return Err("Offset fuera del dominio vectorial".into());
        }
        if units == 0.0 || self.paths.is_empty() {
            return Ok(self.clone());
        }
        let mut engine = ClipperOffset::new(2.0, ARC_TOLERANCE, false, false);
        engine.add_paths(&self.paths, JoinType::Round, EndType::Polygon);
        let mut paths = Vec::new();
        check_cancelled(cancelled)?;
        engine.execute(units, &mut paths);
        if engine.error_code() != 0 {
            return Err(format!("Error offset Clipper2: {}", engine.error_code()));
        }
        validate(&paths, limit, cancelled)?;
        Ok(Self {
            frame: self.frame,
            paths,
        })
    }

    pub(super) fn area_mm2(&self) -> f64 {
        self.paths.iter().map(|p| area2(p)).sum::<i128>() as f64 / (2.0 * SCALE * SCALE)
    }

    pub(super) fn paths(&self) -> &Paths64 {
        &self.paths
    }

    pub(super) fn frame(&self) -> PolygonFrame {
        self.frame
    }

    // Oraculo de pruebas independiente de Clipper, para puntos no situados
    // sobre el contorno (centros de celdas del banco analitico).
    #[cfg(test)]
    pub(super) fn contains_sample(&self, x: f64, y: f64) -> bool {
        let x = i128::from(self.frame.encode_axis(0, x).unwrap());
        let y = i128::from(self.frame.encode_axis(1, y).unwrap());
        let mut winding = 0i64;
        for path in &self.paths {
            for (a, b) in path.iter().zip(path.iter().cycle().skip(1)) {
                let (ax, ay) = (i128::from(a.x), i128::from(a.y));
                let (bx, by) = (i128::from(b.x), i128::from(b.y));
                let side = (bx - ax) * (y - ay) - (by - ay) * (x - ax);
                if ay <= y && y < by && side > 0 {
                    winding += 1;
                } else if by <= y && y < ay && side < 0 {
                    winding -= 1;
                }
            }
        }
        winding != 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LIMIT: usize = 100_000;

    fn rect(bounds: [f64; 4]) -> PolygonSet {
        let frame = PolygonFrame::new([0.0; 2]).unwrap();
        PolygonSet {
            frame,
            paths: vec![frame.rectangle(bounds).unwrap()],
        }
    }

    #[test]
    fn d6_polygon_boolean_areas_and_holes() {
        let cancel = AtomicBool::new(false);
        let a = rect([0.0, 0.0, 10.0, 10.0]);
        let b = rect([5.0, 0.0, 15.0, 10.0]);
        for (op, expected) in [
            (BooleanOp::Union, 150.0),
            (BooleanOp::Intersection, 50.0),
            (BooleanOp::Difference, 50.0),
            (BooleanOp::Xor, 100.0),
        ] {
            let result = a.boolean(&b, op, LIMIT, &cancel).unwrap();
            assert_eq!(result.area_mm2(), expected);
            assert_eq!(result, a.boolean(&b, op, LIMIT, &cancel).unwrap());
        }
        let hole = rect([2.0, 2.0, 8.0, 8.0]);
        let ring = a
            .boolean(&hole, BooleanOp::Difference, LIMIT, &cancel)
            .unwrap();
        assert_eq!(ring.area_mm2(), 64.0);
        assert_eq!(ring.paths().len(), 2);
        assert_eq!(ring.paths().iter().filter(|p| area2(p) < 0).count(), 1);
        assert!(ring.contains_sample(1.0, 1.0));
        assert!(!ring.contains_sample(5.0, 5.0));
        let expanded_ring = ring.offset(0.5, LIMIT, &cancel).unwrap();
        assert_eq!(
            expanded_ring
                .paths()
                .iter()
                .filter(|p| area2(p) < 0)
                .count(),
            1
        );
        assert!(!expanded_ring.contains_sample(5.0, 5.0));
        let empty = a
            .boolean(&a, BooleanOp::Difference, LIMIT, &cancel)
            .unwrap();
        assert!(empty.paths().is_empty());
        assert_eq!(empty.offset(1.0, LIMIT, &cancel).unwrap(), empty);
    }

    #[test]
    fn d6_polygon_offsets_split_and_disappear() {
        let cancel = AtomicBool::new(false);
        let a = rect([0.0, 0.0, 10.0, 10.0]);
        let inset = a.offset(-1.0, LIMIT, &cancel).unwrap();
        assert_eq!(inset.area_mm2(), 64.0);
        assert_eq!(inset, a.offset(-1.0, LIMIT, &cancel).unwrap());
        let inflated = a.offset(1.0, LIMIT, &cancel).unwrap();
        assert!((inflated.area_mm2() - (140.0 + std::f64::consts::PI)).abs() < 0.05);
        assert!(a.offset(-6.0, LIMIT, &cancel).unwrap().paths().is_empty());
        let left = rect([0.0, 0.0, 4.0, 4.0]);
        let right = rect([6.0, 0.0, 10.0, 4.0]);
        let bridge = rect([4.0, 1.5, 6.0, 2.5]);
        let joined = left
            .boolean(&bridge, BooleanOp::Union, LIMIT, &cancel)
            .unwrap()
            .boolean(&right, BooleanOp::Union, LIMIT, &cancel)
            .unwrap();
        assert_eq!(joined.paths().len(), 1);
        let split = joined.offset(-0.75, LIMIT, &cancel).unwrap();
        assert_eq!(split.paths().iter().filter(|p| area2(p) > 0).count(), 2);
        assert!(split.area_mm2() > 0.0);
    }

    #[test]
    fn d6_polygon_range_budget_and_cancellation() {
        let cancel = AtomicBool::new(false);
        let a = rect([0.0, 0.0, 10.0, 10.0]);
        assert!(a.boolean(&a, BooleanOp::Union, 7, &cancel).is_err());
        assert!(a.offset(1.0, 3, &cancel).is_err());
        assert!(a.offset(f64::NAN, LIMIT, &cancel).is_err());
        assert!(a.offset(0.00001, LIMIT, &cancel).is_err());
        assert_eq!(a.offset(0.0, LIMIT, &cancel).unwrap(), a);
        let frame = PolygonFrame::new([10.0, -20.0]).unwrap();
        let p = frame.rectangle([10.0, -20.0, 11.0, -19.0]).unwrap();
        assert_eq!(frame.decode(p[2]), [11.0, -19.0]);
        assert!(frame.rectangle([10.0, -20.0, 10.00001, -19.0]).is_err());
        assert!(frame.rectangle([10.0, -20.0, 1e10, -19.0]).is_err());
        let different = PolygonSet {
            frame,
            paths: vec![p],
        };
        assert!(
            a.boolean(&different, BooleanOp::Union, LIMIT, &cancel)
                .is_err()
        );
        cancel.store(true, Ordering::Relaxed);
        assert!(a.boolean(&a, BooleanOp::Union, LIMIT, &cancel).is_err());
        assert!(a.offset(1.0, LIMIT, &cancel).is_err());
    }
}
