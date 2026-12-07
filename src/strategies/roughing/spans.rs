//! Clasificacion conservadora de intervalos de una pasada de desbaste plano.
//! No genera movimientos ni afirma que exista material o una entrada viable.

use cam_libre_visor::cam_geometry::contact_solver::{ContactQuery, CutterGeometry};

#[derive(Debug, PartialEq)]
pub(crate) struct RowBounds<'a> {
    positions: &'a [f64],
    upper: Vec<Option<f64>>,
    diameter: f64,
    transverse: f64,
    along_x: bool,
}

/// Consulta una envolvente circular que contiene el disco barrido por cada
/// intervalo. Para fresa plana, ampliar el radio no cambia su perfil axial.
/// `query` debe devolver una cota superior conservadora del contacto, o None
/// exclusivamente si no hay geometria bajo el disco. Los errores se propagan.
/// La envolvente se calcula una sola vez, independientemente de los niveles.
#[allow(dead_code, reason = "Pendiente de integrar en el desbaste")]
pub(crate) fn build_flat_row<'a>(
    positions: &'a [f64],
    transverse: f64,
    along_x: bool,
    diameter: f64,
    allowance: f64,
    mut query: impl FnMut(ContactQuery) -> Result<Option<f64>, String>,
) -> Result<RowBounds<'a>, String> {
    if positions.len() < 2
        || !transverse.is_finite()
        || !diameter.is_finite()
        || diameter <= 0.0
        || !allowance.is_finite()
        || allowance < 0.0
        || positions.iter().any(|x| !x.is_finite())
        || positions.windows(2).any(|p| p[0] >= p[1])
    {
        return Err("Entradas de pasada invalidas".into());
    }
    let mut upper = Vec::new();
    upper
        .try_reserve_exact(positions.len() - 1)
        .map_err(|e| e.to_string())?;
    for p in positions.windows(2) {
        let mid = p[0].midpoint(p[1]);
        let half = (mid - p[0]).max(p[1] - mid).next_up();
        // Redondear hacia fuera la ampliacion del diametro nominal.
        let expanded = (diameter + (2.0 * half).next_up()).next_up();
        if !expanded.is_finite() || !(expanded * 0.5 + allowance).powi(2).is_finite() {
            return Err("Envolvente fuera de rango".into());
        }
        let (x, y) = if along_x {
            (mid, transverse)
        } else {
            (transverse, mid)
        };
        let bound = query(ContactQuery {
            x_model: x,
            y_model: y,
            cutter: CutterGeometry::Flat {
                diameter_model: expanded,
            },
            allowance_model: allowance,
        })?;
        if bound.is_some_and(|z| !z.is_finite()) {
            return Err("Cota de contacto no finita".into());
        }
        upper.push(bound);
    }
    Ok(RowBounds {
        positions,
        upper,
        diameter,
        transverse,
        along_x,
    })
}

impl RowBounds<'_> {
    /// Une intervalos consecutivos admitidos, sin interpolar ni cruzar huecos.
    /// None significa ausencia de geometria objetivo, no ausencia de bruto.
    #[allow(dead_code, reason = "Pendiente de integrar en el desbaste")]
    pub(crate) fn spans_at(
        &self,
        z: f64,
        check_cancelled: &impl Fn() -> Result<(), String>,
    ) -> Result<Vec<[f64; 2]>, String> {
        check_cancelled()?;
        if !z.is_finite() {
            return Err("Nivel Z invalido".into());
        }
        let mut spans = Vec::new();
        let max_spans = self.upper.len().div_ceil(2);
        // Crecimiento acotado y falible; la estimacion incluye ambos buffers
        // durante una reasignacion. No reservar el maximo en cada fila/nivel.
        let mut push = |span| -> Result<(), String> {
            if spans.len() == spans.capacity() {
                let next = spans
                    .capacity()
                    .checked_mul(2)
                    .unwrap_or(max_spans)
                    .max(1)
                    .min(max_spans);
                let additional = next
                    .checked_sub(spans.len())
                    .filter(|n| *n > 0)
                    .ok_or("Limite de tramos incoherente")?;
                spans
                    .try_reserve_exact(additional)
                    .map_err(|e| e.to_string())?;
            }
            spans.push(span);
            Ok(())
        };
        let mut start = None;
        for (i, bound) in self.upper.iter().enumerate() {
            check_cancelled()?;
            if bound.is_none_or(|h| h <= z) {
                start.get_or_insert(i);
            } else if let Some(first) = start.take() {
                push([self.positions[first], self.positions[i]])?;
            }
        }
        if let Some(first) = start {
            push([self.positions[first], self.positions[self.upper.len()]])?;
        }
        check_cancelled()?;
        Ok(spans)
    }
}

#[cfg(test)]
mod tests {
    use super::super::layers::LevelPlan;
    use super::*;

    #[test]
    fn rows_share_longitudinal_coordinates_and_keep_independent_contacts() {
        let positions = vec![0., 1., 2., 3., 4.];
        let a = build_flat_row(&positions, 0., true, 2., 0., |_| Ok(None)).unwrap();
        let b = build_flat_row(&positions, 1., true, 2., 0., |_| Ok(Some(1.))).unwrap();
        assert_eq!(a.positions.as_ptr(), positions.as_ptr());
        assert_eq!(b.positions.as_ptr(), positions.as_ptr());
        assert_eq!(a.spans_at(0., &|| Ok(())).unwrap(), vec![[0., 4.]]);
        assert!(b.spans_at(0., &|| Ok(())).unwrap().is_empty());
        let mut heights = [None, Some(1.), None, Some(1.)].into_iter();
        let c = build_flat_row(&positions, 2., true, 2., 0., |_| {
            Ok(heights.next().unwrap())
        })
        .unwrap();
        assert_eq!(
            c.spans_at(0., &|| Ok(())).unwrap(),
            vec![[0., 1.], [2., 3.]]
        );
    }

    #[test]
    fn reuses_bounds_for_descending_levels_and_preserves_gaps() {
        let mut values = [None, Some(-5.0), Some(-15.0), Some(-5.0), None].into_iter();
        let row = build_flat_row(&[0., 1., 2., 3., 4., 5.], 0., true, 6., 0., |_| {
            Ok(values.next().unwrap())
        })
        .unwrap();
        assert_eq!(values.next(), None);
        let levels: Vec<_> = LevelPlan::new(
            0.,
            -15.,
            5.,
            100,
            &std::sync::atomic::AtomicBool::new(false),
        )
        .unwrap()
        .iter()
        .collect();
        assert_eq!(row.spans_at(levels[0], &|| Ok(())).unwrap(), vec![[0., 5.]]);
        assert_eq!(
            row.spans_at(levels[1], &|| Ok(())).unwrap(),
            vec![[0., 1.], [2., 3.], [4., 5.]]
        );
        assert_eq!(
            row.spans_at(levels[2], &|| Ok(())).unwrap(),
            row.spans_at(levels[1], &|| Ok(())).unwrap()
        );
    }

    #[test]
    fn expanded_disk_covers_between_endpoints_and_preserves_allowance() {
        let row = build_flat_row(&[2., 4.], 7., false, 6., 0.2, |q| {
            assert_eq!((q.x_model, q.y_model), (7., 3.));
            assert_eq!(q.allowance_model, 0.2);
            let CutterGeometry::Flat { diameter_model } = q.cutter else {
                panic!()
            };
            assert!(diameter_model >= 8.0 && diameter_model < 8.000001);
            // Obstaculo detectado en la envolvente, aunque los extremos
            // puntuales por si solos no lo detectasen.
            Ok(Some(1.0))
        })
        .unwrap();
        assert!(row.spans_at(0., &|| Ok(())).unwrap().is_empty());
        assert_eq!(row.spans_at(1., &|| Ok(())).unwrap(), vec![[2., 4.]]);
    }

    #[test]
    fn rejects_invalid_inputs_and_propagates_query_failure() {
        for p in [&[0.][..], &[0., 0.], &[1., 0.], &[0., f64::NAN]] {
            assert!(build_flat_row(p, 0., true, 6., 0., |_| panic!()).is_err());
        }
        assert!(build_flat_row(&[0., 1.], 0., true, 6., 0., |_| Err("cancelado".into())).is_err());
        assert!(build_flat_row(&[0., 1.], 0., true, 6., 0., |_| Ok(Some(f64::NAN))).is_err());
        let row = build_flat_row(&[0., 1.], 0., true, 6., 0., |_| Ok(None)).unwrap();
        assert!(row.spans_at(f64::INFINITY, &|| Ok(())).is_err());
    }
}

/// Tramos orientados desde fuera del bruto; no son movimientos NC.
#[derive(Debug, PartialEq)]
pub(crate) struct LateralSpans {
    pub(crate) accessible: Vec<[f64; 2]>,
    pub(crate) skipped_interior: usize,
}

impl RowBounds<'_> {
    /// Exige una fila extendida a ambos lados del bruto por radio + holgura.
    /// Solo admite un tramo si su extremo de entrada esta completamente fuera
    /// del bruto inicial y el recorrido completo fue admitido por spans_at.
    /// No usa material previamente retirado ni presupone acceso por otra fila.
    /// La holgura es geometrica; no certifica fijaciones, mango ni redondeo NC.
    #[allow(
        dead_code,
        reason = "Pendiente de integrar en los movimientos de desbaste"
    )]
    pub(crate) fn lateral_spans(
        &self,
        stock_min: [f64; 3],
        stock_max: [f64; 3],
        z: f64,
        gap: f64,
        prefer_forward: bool,
        check_cancelled: &impl Fn() -> Result<(), String>,
    ) -> Result<LateralSpans, String> {
        check_cancelled()?;
        if stock_min
            .iter()
            .zip(stock_max)
            .any(|(a, b)| !a.is_finite() || !b.is_finite() || *a >= b)
            || !z.is_finite()
            || z < stock_min[2]
            || z >= stock_max[2]
            || !gap.is_finite()
            || gap <= 0.0
        {
            return Err("Bruto, nivel o holgura lateral invalidos".into());
        }
        let axis = if self.along_x { 0 } else { 1 };
        let across = 1 - axis;
        if self.transverse < stock_min[across] || self.transverse > stock_max[across] {
            return Err("Fila fuera del dominio transversal del bruto".into());
        }
        let r = self.diameter * 0.5;
        let margin = (r + gap).next_up();
        let left = (stock_min[axis] - margin).next_down();
        let right = (stock_max[axis] + margin).next_up();
        let overlap_left = (stock_min[axis] - r).next_down();
        let overlap_right = (stock_max[axis] + r).next_up();
        if !left.is_finite()
            || !right.is_finite()
            || r <= 0.0
            || left >= overlap_left
            || right <= overlap_right
            || self.positions[0] > left
            || self.positions[self.positions.len() - 1] < right
        {
            return Err("Fila sin extension lateral suficiente o fuera de rango".into());
        }
        let spans = self.spans_at(z, check_cancelled)?;
        let mut accessible = Vec::new();
        accessible
            .try_reserve_exact(spans.len().min(2))
            .map_err(|e| e.to_string())?;
        let mut skipped_interior = 0;
        // Consumir en el orden original sin invertir todo el vector de golpe.
        let mut spans = spans.into_iter();
        while let Some([a, b]) = if prefer_forward {
            spans.next()
        } else {
            spans.next_back()
        } {
            check_cancelled()?;
            // No emitir tramos cuyo centro y radio quedan fuera del bruto.
            if b <= overlap_left || a >= overlap_right {
                continue;
            }
            let from_left = a <= left;
            let from_right = b >= right;
            match (from_left, from_right) {
                (true, true) if !prefer_forward => accessible.push([right, left]),
                (true, true) => accessible.push([left, right]),
                (true, false) => accessible.push([left, b]),
                (false, true) => accessible.push([right, a]),
                (false, false) => skipped_interior += 1,
            }
        }
        check_cancelled()?;
        Ok(LateralSpans {
            accessible,
            skipped_interior,
        })
    }
}

#[cfg(test)]
mod lateral_tests {
    use super::*;

    const MIN: [f64; 3] = [0., 0., -10.];
    const MAX: [f64; 3] = [10., 10., 0.];

    #[test]
    fn full_row_enters_from_either_side() {
        let row = build_flat_row(&[-3., 0., 10., 13.], 5., true, 2., 0., |_| Ok(None)).unwrap();
        let a = row
            .lateral_spans(MIN, MAX, -5., 1., true, &|| Ok(()))
            .unwrap();
        let b = row
            .lateral_spans(MIN, MAX, -5., 1., false, &|| Ok(()))
            .unwrap();
        assert_eq!(a.accessible.len(), 1);
        assert!(a.accessible[0][0] < -2. && a.accessible[0][1] > 12.);
        assert_eq!(b.accessible[0], [a.accessible[0][1], a.accessible[0][0]]);
        assert_eq!(a.skipped_interior, 0);
    }

    #[test]
    fn island_splits_row_and_interior_is_not_entered() {
        let mut heights = [None, Some(0.), None, Some(0.), None].into_iter();
        let row = build_flat_row(&[-3., 2., 4., 6., 8., 13.], 5., true, 2., 0., |_| {
            Ok(heights.next().unwrap())
        })
        .unwrap();
        let result = row
            .lateral_spans(MIN, MAX, -5., 1., true, &|| Ok(()))
            .unwrap();
        assert_eq!(result.accessible.len(), 2);
        assert_eq!(result.accessible[0][1], 2.);
        assert_eq!(result.accessible[1][1], 8.);
        assert!(result.accessible[0][0] < -2.);
        assert!(result.accessible[1][0] > 12.);
        assert_eq!(result.skipped_interior, 1);
        let reverse = row
            .lateral_spans(MIN, MAX, -5., 1., false, &|| Ok(()))
            .unwrap();
        assert_eq!(
            reverse.accessible,
            vec![result.accessible[1], result.accessible[0]]
        );
    }

    #[test]
    fn y_direction_and_invalid_domain() {
        let min = [0., 20., -10.];
        let max = [10., 30., 0.];
        let row = build_flat_row(&[17., 33.], 5., false, 2., 0., |_| Ok(None)).unwrap();
        assert_eq!(
            row.lateral_spans(min, max, -5., 1., true, &|| Ok(()))
                .unwrap()
                .accessible
                .len(),
            1
        );
        assert!(
            row.lateral_spans(min, max, 0., 1., true, &|| Ok(()))
                .is_err()
        );
        assert!(
            row.lateral_spans(min, max, -5., 0., true, &|| Ok(()))
                .is_err()
        );
        let short = build_flat_row(&[19., 31.], 5., false, 2., 0., |_| Ok(None)).unwrap();
        assert!(
            short
                .lateral_spans(min, max, -5., 1., true, &|| Ok(()))
                .is_err()
        );
    }

    #[test]
    fn blocked_row_never_invents_an_entry() {
        let row = build_flat_row(&[-3., 13.], 5., true, 2., 0., |_| Ok(Some(0.))).unwrap();
        assert_eq!(
            row.lateral_spans(MIN, MAX, -5., 1., true, &|| Ok(()))
                .unwrap(),
            LateralSpans {
                accessible: vec![],
                skipped_interior: 0,
            }
        );
    }
}

// Dos tramos accesibles por fila y nivel, hasta seis plazas por tramo.
pub(crate) const MOVES_PER_ROW_LEVEL: usize = 12;

pub(crate) fn movement_capacity(rows: usize, levels: usize) -> Result<usize, String> {
    rows.checked_mul(levels)
        .and_then(|n| n.checked_mul(MOVES_PER_ROW_LEVEL))
        .and_then(|n| n.checked_add(1))
        .filter(|n| {
            *n <= isize::MAX as usize
                / std::mem::size_of::<cam_libre_visor::toolpath_links::PlannedMove>()
        })
        .ok_or_else(|| "Capacidad de movimientos de desbaste fuera de rango".into())
}

/// Reserva geometrica y falible; nunca solicita una capacidad superior al
/// maximo presupuestado. El presupuesto incluye el buffer viejo y el nuevo.
fn reserve_moves(
    moves: &mut Vec<cam_libre_visor::toolpath_links::PlannedMove>,
    additional: usize,
    limit: usize,
) -> Result<(), String> {
    let required = moves
        .len()
        .checked_add(additional)
        .filter(|n| *n <= limit)
        .ok_or("Capacidad presupuestada de movimientos excedida")?;
    if moves.capacity() > limit {
        return Err("Capacidad presupuestada de movimientos excedida".into());
    }
    if required > moves.capacity() {
        let next = moves
            .capacity()
            .checked_mul(2)
            .unwrap_or(limit)
            .max(required)
            .min(limit);
        moves
            .try_reserve_exact(next - moves.len())
            .map_err(|e| e.to_string())?;
        if moves.capacity() > limit {
            return Err("Capacidad asignada de movimientos excede el presupuesto".into());
        }
    }
    Ok(())
}

/// Resultado provisional: movimientos neutrales y numero de tramos sin acceso.
#[derive(Debug)]
pub(crate) struct LateralPlan {
    pub(crate) path: cam_libre_visor::toolpath_links::PlannedToolpath,
    pub(crate) validation: cam_libre_visor::toolpath_validation::ValidationReport,
    pub(crate) skipped_interior: usize,
}

/// Desbaste desde el bruto inicial. El plan de niveles validado garantiza que no
/// se pueda omitir una capa superior. Las filas deben compartir herramienta,
/// direccion y dominio. Las consultas de RowBounds deben ser conservadoras.
/// No acredita longitud de filo, fijaciones, mango ni redondeo del NC.
#[allow(
    dead_code,
    reason = "Pendiente de integrar en la estrategia de desbaste"
)]
pub(crate) fn plan_lateral(
    rows: &[RowBounds<'_>],
    stock_min: [f64; 3],
    stock_max: [f64; 3],
    model_top: f64,
    levels: super::layers::LevelPlan,
    gap: f64,
    approach_mm: f64,
    clearance_mm: f64,
    zigzag: bool,
    phases: Option<&crate::task_progress::PhaseProgress>,
    check_cancelled: &impl Fn() -> Result<(), String>,
) -> Result<LateralPlan, String> {
    use cam_libre_visor::toolpath_links::{PlannedMove, PlannedMoveKind as K, PlannedToolpath};
    check_cancelled()?;
    if stock_min
        .iter()
        .zip(stock_max)
        .any(|(a, b)| !a.is_finite() || !b.is_finite() || *a >= b)
        || !model_top.is_finite()
        || levels.top_z().to_bits() != stock_max[2].to_bits()
        || levels.bottom_z() < stock_min[2]
        || !gap.is_finite()
        || gap <= 0.0
        || !approach_mm.is_finite()
        || approach_mm <= 0.0
        || !clearance_mm.is_finite()
        || clearance_mm <= approach_mm
        || clearance_mm > 1_000_000.0
        || rows.is_empty()
    {
        return Err("Entradas del plan lateral invalidas".into());
    }
    // Validar todas las filas sin un recorrido largo no cancelable.
    for (i, row) in rows.iter().enumerate() {
        check_cancelled()?;
        if row.diameter != rows[0].diameter
            || row.along_x != rows[0].along_x
            || (i > 0 && rows[i - 1].transverse >= row.transverse)
        {
            return Err("Entradas del plan lateral invalidas".into());
        }
    }
    let reference_z = model_top.max(stock_max[2]);
    let approach_z = reference_z + approach_mm;
    let clearance_z = reference_z + clearance_mm;
    if !clearance_z.is_finite() || !(reference_z < approach_z && approach_z < clearance_z) {
        return Err("Alturas del plan lateral fuera de rango".into());
    }
    let move_limit = movement_capacity(rows.len(), levels.len())?;
    let mut moves = Vec::<PlannedMove>::new();
    let mut skipped_interior = 0usize;
    let mut pass_index = 0usize;
    let axis = if rows[0].along_x { 0 } else { 1 };
    let across = 1 - axis;
    let r = rows[0].diameter * 0.5;
    let margin = (r + gap).next_up();
    let left = (stock_min[axis] - margin).next_down();
    let right = (stock_max[axis] + margin).next_up();
    let row_total = rows
        .len()
        .checked_mul(levels.len())
        .ok_or("Filas por nivel fuera de rango")?;
    let mut row_done = 0usize;
    if let Some(phases) = phases {
        phases.begin_measurement(3, row_total);
    }
    for z in levels.iter() {
        check_cancelled()?;
        for (i, row) in rows.iter().enumerate() {
            check_cancelled()?;
            let spans = row.lateral_spans(
                stock_min,
                stock_max,
                z,
                gap,
                !zigzag || i % 2 == 0,
                check_cancelled,
            )?;
            skipped_interior = skipped_interior
                .checked_add(spans.skipped_interior)
                .ok_or("Contador de tramos fuera de rango")?;
            for [a, b] in spans.accessible {
                check_cancelled()?;
                let point = |x, height| {
                    let mut p = [0.0, 0.0, height];
                    p[axis] = x;
                    p[across] = row.transverse;
                    p
                };
                let start = point(a, z);
                let end = point(b, z);
                let above = point(a, approach_z);
                // Solo retirar verticalmente en un extremo exterior certificado.
                let exit = if b <= left || b >= right { end } else { start };
                let exit_above = [exit[0], exit[1], approach_z];
                reserve_moves(&mut moves, 6, move_limit)?;
                let previous = moves.last().map(|m| m.to);
                let mut push = |kind, from, to| {
                    if from != to {
                        moves.push(PlannedMove {
                            kind,
                            from,
                            to,
                            pass_index,
                            feed_mm_min: None,
                        });
                    }
                };
                match previous {
                    None => push(K::Approach, point(a, clearance_z), above),
                    Some(p) => push(K::RapidTraverse, p, above),
                }
                push(K::Approach, above, start);
                push(K::Cutting, start, end);
                push(K::Cutting, end, exit);
                push(K::Retract, exit, exit_above);
                pass_index = pass_index
                    .checked_add(1)
                    .ok_or("Contador de pasadas fuera de rango")?;
            }
            row_done += 1;
            if (row_done % 64 == 0 || row_done == row_total)
                && let Some(phases) = phases
            {
                phases.measure_done(3, row_done);
            }
        }
    }
    check_cancelled()?;
    if let Some(last) = moves.last().copied() {
        reserve_moves(&mut moves, 1, move_limit)?;
        moves.push(PlannedMove {
            kind: K::Retract,
            from: last.to,
            to: [last.to[0], last.to[1], clearance_z],
            pass_index: last.pass_index,
            feed_mm_min: None,
        });
    }
    let path = PlannedToolpath {
        moves,
        reference_z,
        approach_z,
        clearance_z,
    };
    check_cancelled()?;
    if let Some(phases) = phases {
        phases.advance(4);
    }
    let report = cam_libre_visor::toolpath_validation::validate_planned_toolpath_cancelable(
        &path,
        check_cancelled,
    )?;
    check_cancelled()?;
    if !report.is_structurally_valid() {
        return Err(format!("Plan lateral invalido: {:?}", report.issues));
    }
    Ok(LateralPlan {
        path,
        validation: report,
        skipped_interior,
    })
}

#[cfg(test)]
mod lateral_plan_tests {
    use super::*;
    use cam_libre_visor::toolpath_links::PlannedMoveKind as K;
    const MIN: [f64; 3] = [0., 0., -10.];
    const MAX: [f64; 3] = [10., 10., 0.];
    fn plan(rows: &[RowBounds<'_>], bottom: f64, zigzag: bool) -> LateralPlan {
        let levels = super::super::layers::LevelPlan::new(
            MAX[2],
            bottom,
            5.,
            100,
            &std::sync::atomic::AtomicBool::new(false),
        )
        .unwrap();
        plan_lateral(
            rows,
            MIN,
            MAX,
            0.,
            levels,
            1.,
            2.,
            5.,
            zigzag,
            None,
            &|| Ok(()),
        )
        .unwrap()
    }
    #[test]
    fn full_rows_descend_outside_and_alternate() {
        let rows = [2., 5.]
            .map(|y| build_flat_row(&[-3., 0., 10., 13.], y, true, 2., 0., |_| Ok(None)).unwrap());
        let p = plan(&rows, -10., true);
        assert_eq!(
            p.validation,
            cam_libre_visor::toolpath_validation::validate_planned_toolpath(&p.path)
        );
        assert!(p.validation.is_structurally_valid());
        assert_eq!(p.validation.checked_moves, p.path.moves.len());
        assert_eq!(p.validation.cutting_moves, 4);
        let cuts: Vec<_> = p
            .path
            .moves
            .iter()
            .filter(|m| m.kind == K::Cutting)
            .collect();
        assert_eq!(cuts.len(), 4);
        assert_eq!(
            cuts.iter().map(|m| m.from[2]).collect::<Vec<_>>(),
            vec![-5., -5., -10., -10.]
        );
        assert!(cuts[0].from[0] < -2. && cuts[1].from[0] > 12.);
        assert_eq!(p.path.moves.first().unwrap().from[2], 5.);
        assert_eq!(p.path.moves.last().unwrap().to[2], 5.);
        for m in &p.path.moves {
            if matches!(m.kind, K::Approach | K::Retract) {
                assert!(m.from[0] < -2. || m.from[0] > 12.);
            }
            if m.kind == K::RapidTraverse {
                assert_eq!(m.from[2], 2.);
                assert_eq!(m.to[2], 2.);
            }
        }
        assert_eq!(p.path, plan(&rows, -10., true).path);
    }
    #[test]
    fn blocked_spans_return_before_retracting() {
        let mut h = [None, Some(0.), None, Some(0.), None].into_iter();
        let row = build_flat_row(&[-3., 2., 4., 6., 8., 13.], 5., true, 2., 0., |_| {
            Ok(h.next().unwrap())
        })
        .unwrap();
        let p = plan(&[row], -5., false);
        assert_eq!(
            p.validation,
            cam_libre_visor::toolpath_validation::validate_planned_toolpath(&p.path)
        );
        assert_eq!(p.validation.cutting_moves, 4);
        assert_eq!(p.skipped_interior, 1);
        let cuts: Vec<_> = p
            .path
            .moves
            .iter()
            .filter(|m| m.kind == K::Cutting)
            .collect();
        assert_eq!(cuts.len(), 4);
        assert_eq!(cuts[0].to, cuts[1].from);
        assert_eq!(cuts[0].from, cuts[1].to);
        assert_eq!(cuts[2].from, cuts[3].to);
        for m in &p.path.moves {
            if m.kind == K::Retract {
                assert!(m.from[0] < -2. || m.from[0] > 12.);
            }
        }
    }
    #[test]
    fn empty_and_invalid_plans() {
        let row = build_flat_row(&[-3., 13.], 5., true, 2., 0., |_| Ok(Some(0.))).unwrap();
        let p = plan(&[row], -5., false);
        assert!(p.path.moves.is_empty());
        assert_eq!(
            p.validation,
            cam_libre_visor::toolpath_validation::validate_planned_toolpath(&p.path)
        );
        assert!(p.validation.is_structurally_valid());
        assert_eq!(p.validation.cutting_moves, 0);
        assert!(p.validation.issues.iter().any(|issue| issue.code
            == cam_libre_visor::toolpath_validation::IssueCode::EmptyOperation
            && issue.severity == cam_libre_visor::toolpath_validation::Severity::Warning));
        let levels = super::super::layers::LevelPlan::new(
            MAX[2],
            -5.,
            5.,
            100,
            &std::sync::atomic::AtomicBool::new(false),
        )
        .unwrap();
        assert!(
            plan_lateral(&[], MIN, MAX, 0., levels, 1., 2., 5., false, None, &|| Ok(
                ()
            ))
            .is_err()
        );
        let mismatched = super::super::layers::LevelPlan::new(
            1.,
            -5.,
            5.,
            100,
            &std::sync::atomic::AtomicBool::new(false),
        )
        .unwrap();
        let row = build_flat_row(&[-3., 13.], 5., true, 2., 0., |_| Ok(None)).unwrap();
        assert!(
            plan_lateral(
                &[row],
                MIN,
                MAX,
                0.,
                mismatched,
                1.,
                2.,
                5.,
                false,
                None,
                &|| Ok(())
            )
            .is_err()
        );
    }
    #[test]
    fn movement_growth_stays_within_budget() {
        use cam_libre_visor::toolpath_links::PlannedMove;
        let mut moves = Vec::new();
        let limit = movement_capacity(1, 1).unwrap();
        assert_eq!(limit, 13);
        let m = PlannedMove {
            kind: K::Cutting,
            from: [0.; 3],
            to: [1., 0., 0.],
            pass_index: 0,
            feed_mm_min: None,
        };
        for _ in 0..limit {
            reserve_moves(&mut moves, 1, limit).unwrap();
            moves.push(m);
            assert!(moves.capacity() <= limit);
        }
        assert!(reserve_moves(&mut moves, 1, limit).is_err());
        assert_eq!(moves.len(), limit);
        assert!(movement_capacity(usize::MAX, 2).is_err());
    }
    #[test]
    fn cancel_during_interval_scan_does_not_return_partial_spans() {
        use std::cell::Cell;
        let positions = [-3., 0., 2., 4., 6., 8., 10., 13.];
        let row = build_flat_row(&positions, 5., true, 2., 0., |_| Ok(None)).unwrap();
        let calls = Cell::new(0);
        let check = || {
            calls.set(calls.get() + 1);
            if calls.get() == 4 {
                Err("Calculo cancelado".into())
            } else {
                Ok(())
            }
        };
        assert_eq!(row.spans_at(-5., &check).unwrap_err(), "Calculo cancelado");
        assert_eq!(calls.get(), 4);
        assert_eq!(row.spans_at(-5., &|| Ok(())).unwrap(), vec![[-3., 13.]]);
    }

    #[test]
    fn every_planner_checkpoint_aborts_without_partial_result() {
        use std::cell::Cell;
        use std::sync::atomic::{AtomicBool, Ordering};
        let positions = [-3., 0., 10., 13.];
        let rows =
            [2., 5.].map(|y| build_flat_row(&positions, y, true, 2., 0., |_| Ok(None)).unwrap());
        let cancel = AtomicBool::new(false);
        let levels = super::super::layers::LevelPlan::new(MAX[2], -10., 5., 100, &cancel).unwrap();
        let calls = Cell::new(0);
        let baseline = plan_lateral(&rows, MIN, MAX, 0., levels, 1., 2., 5., true, None, &|| {
            calls.set(calls.get() + 1);
            Ok(())
        })
        .unwrap();
        assert_eq!(baseline.validation.cutting_moves, 4);
        let checkpoints = calls.get();
        assert!(checkpoints > 20);
        // Determinista, sin carreras ni sleeps: activar la cancelacion en cada
        // punto alcanzable, incluso tras emitir pasadas y tras validar.
        for fail_at in 1..=checkpoints {
            cancel.store(false, Ordering::Relaxed);
            calls.set(0);
            let check = || {
                calls.set(calls.get() + 1);
                if calls.get() == fail_at {
                    cancel.store(true, Ordering::Relaxed);
                }
                if cancel.load(Ordering::Relaxed) {
                    Err("Calculo cancelado".into())
                } else {
                    Ok(())
                }
            };
            let error = plan_lateral(&rows, MIN, MAX, 0., levels, 1., 2., 5., true, None, &check)
                .unwrap_err();
            assert_eq!(error, "Calculo cancelado");
            assert_eq!(calls.get(), fail_at);
        }
        assert_eq!(baseline.path, plan(&rows, -10., true).path);
    }
}
