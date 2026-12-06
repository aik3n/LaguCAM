//! Clasificacion conservadora de intervalos de una pasada de desbaste plano.
//! No genera movimientos ni afirma que exista material o una entrada viable.

use cam_libre_visor::cam_geometry::contact_solver::{ContactQuery, CutterGeometry};

#[derive(Debug, PartialEq)]
pub(crate) struct RowBounds {
    positions: Vec<f64>,
    upper: Vec<Option<f64>>,
}

/// Consulta una envolvente circular que contiene el disco barrido por cada
/// intervalo. Para fresa plana, ampliar el radio no cambia su perfil axial.
/// `query` debe devolver una cota superior conservadora del contacto, o None
/// exclusivamente si no hay geometria bajo el disco. Los errores se propagan.
/// La envolvente se calcula una sola vez, independientemente de los niveles.
#[allow(dead_code, reason = "Pendiente de integrar en el desbaste")]
pub(crate) fn build_flat_row(
    positions: &[f64],
    transverse: f64,
    along_x: bool,
    diameter: f64,
    allowance: f64,
    mut query: impl FnMut(ContactQuery) -> Result<Option<f64>, String>,
) -> Result<RowBounds, String> {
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
    let mut owned = Vec::new();
    owned
        .try_reserve_exact(positions.len())
        .map_err(|e| e.to_string())?;
    owned.extend_from_slice(positions);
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
        positions: owned,
        upper,
    })
}

impl RowBounds {
    /// Une intervalos consecutivos admitidos, sin interpolar ni cruzar huecos.
    /// None significa ausencia de geometria objetivo, no ausencia de bruto.
    #[allow(dead_code, reason = "Pendiente de integrar en el desbaste")]
    pub(crate) fn spans_at(&self, z: f64) -> Result<Vec<[f64; 2]>, String> {
        if !z.is_finite() {
            return Err("Nivel Z invalido".into());
        }
        let mut spans = Vec::new();
        let mut start = None;
        for (i, bound) in self.upper.iter().enumerate() {
            if bound.is_none_or(|h| h <= z) {
                start.get_or_insert(i);
            } else if let Some(first) = start.take() {
                spans.try_reserve(1).map_err(|e| e.to_string())?;
                spans.push([self.positions[first], self.positions[i]]);
            }
        }
        if let Some(first) = start {
            spans.try_reserve(1).map_err(|e| e.to_string())?;
            spans.push([self.positions[first], self.positions[self.upper.len()]]);
        }
        Ok(spans)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::strategies::layers::descending_levels;

    #[test]
    fn reuses_bounds_for_descending_levels_and_preserves_gaps() {
        let mut values = [None, Some(-5.0), Some(-15.0), Some(-5.0), None].into_iter();
        let row = build_flat_row(&[0., 1., 2., 3., 4., 5.], 0., true, 6., 0., |_| {
            Ok(values.next().unwrap())
        })
        .unwrap();
        assert_eq!(values.next(), None);
        let levels = descending_levels(0., -15., 5.).unwrap();
        assert_eq!(row.spans_at(levels[0]).unwrap(), vec![[0., 5.]]);
        assert_eq!(
            row.spans_at(levels[1]).unwrap(),
            vec![[0., 1.], [2., 3.], [4., 5.]]
        );
        assert_eq!(
            row.spans_at(levels[2]).unwrap(),
            row.spans_at(levels[1]).unwrap()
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
        assert!(row.spans_at(0.).unwrap().is_empty());
        assert_eq!(row.spans_at(1.).unwrap(), vec![[2., 4.]]);
    }

    #[test]
    fn rejects_invalid_inputs_and_propagates_query_failure() {
        for p in [&[0.][..], &[0., 0.], &[1., 0.], &[0., f64::NAN]] {
            assert!(build_flat_row(p, 0., true, 6., 0., |_| panic!()).is_err());
        }
        assert!(build_flat_row(&[0., 1.], 0., true, 6., 0., |_| Err("cancelado".into())).is_err());
        assert!(build_flat_row(&[0., 1.], 0., true, 6., 0., |_| Ok(Some(f64::NAN))).is_err());
        let row = build_flat_row(&[0., 1.], 0., true, 6., 0., |_| Ok(None)).unwrap();
        assert!(row.spans_at(f64::INFINITY).is_err());
    }
}
