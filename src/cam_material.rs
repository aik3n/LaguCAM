//! Estimacion de material para planificacion CAM en coordenadas modelo (mm).
//! Una altura superior por celda completa, no una muestra puntual del visor.
//! No acredita accesibilidad 3D ni certifica seguridad de maquina.

use crate::{
    cam_geometry::tool_profile::CutterProfile,
    material_geometry::{CutterSpec, StockBox},
    toolpath_links::{PlannedMove, PlannedMoveKind},
};
use std::sync::atomic::{AtomicBool, Ordering};

/// El adaptador debe proporcionar solo resultados CAM completos y vigentes,
/// en orden, con la geometria nominal de la herramienta de cada operacion.
#[derive(Clone, Copy, Debug)]
pub struct MaterialPass<'a> {
    pub cutter: CutterSpec,
    pub movements: &'a [PlannedMove],
}

/// Presupuestos explicitos, independientes de la configuracion del simulador.
#[derive(Clone, Copy, Debug)]
pub struct MaterialLimits {
    pub max_height_bytes: usize,
    pub max_cell_visits: usize,
}

#[derive(Debug)]
pub struct CamMaterial {
    stock: StockBox,
    cells: [usize; 2],
    upper_z: Vec<f64>,
}

fn check_cancel(cancel: &AtomicBool) -> Result<(), String> {
    if cancel.load(Ordering::Relaxed) {
        return Err("Calculo de material CAM cancelado".into());
    }
    Ok(())
}

impl CamMaterial {
    pub fn stock(&self) -> StockBox {
        self.stock
    }

    pub fn cells(&self) -> [usize; 2] {
        self.cells
    }

    /// Orden X rapido; cotas Z absolutas. No se expone acceso mutable.
    pub fn upper_z(&self) -> &[f64] {
        &self.upper_z
    }

    /// Construye un estado completo o devuelve error sin publicar material parcial.
    /// Los pasos se expresan mediante el numero de celdas que dividen el bruto.
    /// Solo se acredita retirada nominal cuando una pose de corte cubre toda
    /// la celda y su longitud cortante alcanza la altura superior anterior.
    /// La estimacion puede dejar material adicional, especialmente en bordes.
    pub fn calculate(
        stock: StockBox,
        cells: [usize; 2],
        passes: &[MaterialPass<'_>],
        limits: MaterialLimits,
        cancel: &AtomicBool,
    ) -> Result<Self, String> {
        check_cancel(cancel)?;
        stock.validate()?;
        let max: [f64; 3] = std::array::from_fn(|i| stock.min_mm[i] + stock.size_mm[i]);
        if !(0..3).all(|i| max[i] > stock.min_mm[i]) || cells.contains(&0) {
            return Err("Bruto o dimensiones de material CAM no representables".into());
        }
        let step: [f64; 2] = std::array::from_fn(|i| (max[i] - stock.min_mm[i]) / cells[i] as f64);
        if !(0..2).all(|i| {
            let scale = stock.min_mm[i].abs().max(max[i].abs()).max(1.0);
            step[i].is_finite() && step[i] > 16.0 * f64::EPSILON * scale
        }) {
            return Err("Resolucion de material CAM no representable".into());
        }
        let n = cells[0]
            .checked_mul(cells[1])
            .ok_or("Dimensiones de material CAM fuera de rango")?;
        if n.checked_mul(std::mem::size_of::<f64>())
            .is_none_or(|bytes| bytes > limits.max_height_bytes)
        {
            return Err("Presupuesto de memoria de material CAM excedido".into());
        }
        let mut upper_z = Vec::new();
        upper_z
            .try_reserve_exact(n)
            .map_err(|_| "Memoria insuficiente para material CAM")?;
        // Inicializar cooperativamente, incluso cuando no hay operaciones.
        while upper_z.len() < n {
            check_cancel(cancel)?;
            upper_z.resize(n.min(upper_z.len() + 4096), max[2]);
        }
        let mut state = Self {
            stock,
            cells,
            upper_z,
        };
        let mut remaining = limits.max_cell_visits;
        for pass in passes {
            check_cancel(cancel)?;
            pass.cutter.validate()?;
            let profile = pass.cutter.nominal_profile()?;
            if pass.movements.is_empty() {
                return Err("Operacion anterior sin movimientos CAM".into());
            }
            let mut last = None;
            let mut has_cut = false;
            for m in pass.movements {
                check_cancel(cancel)?;
                if !m.from.iter().chain(m.to.iter()).all(|v| v.is_finite())
                    || !(0..3).all(|i| (m.to[i] - m.from[i]).is_finite())
                    || last.is_some_and(|p| p != m.from)
                {
                    return Err("Trayectoria de material CAM invalida o discontinua".into());
                }
                last = Some(m.to);
                has_cut |= m.kind == PlannedMoveKind::Cutting;
                // No atribuir retirada a rapidos, traslados en vacio ni retiradas.
                if matches!(m.kind, PlannedMoveKind::Approach | PlannedMoveKind::Cutting) {
                    state.apply_move(
                        m,
                        &profile,
                        pass.cutter.cutting_length_mm,
                        step,
                        max,
                        &mut remaining,
                        cancel,
                    )?;
                }
            }
            if !has_cut {
                return Err("Operacion anterior sin movimientos de corte".into());
            }
        }
        check_cancel(cancel)?;
        Ok(state)
    }

    #[allow(clippy::too_many_arguments)]
    fn apply_move(
        &mut self,
        m: &PlannedMove,
        profile: &CutterProfile,
        cutting_length: f64,
        step: [f64; 2],
        max: [f64; 3],
        remaining: &mut usize,
        cancel: &AtomicBool,
    ) -> Result<(), String> {
        let min = self.stock.min_mm;
        let r = profile.radius();
        if m.from[2].min(m.to[2]) >= max[2] {
            return Ok(());
        }
        let lo: [f64; 2] = std::array::from_fn(|i| m.from[i].min(m.to[i]) - r);
        let hi: [f64; 2] = std::array::from_fn(|i| m.from[i].max(m.to[i]) + r);
        if !lo.iter().chain(hi.iter()).all(|v| v.is_finite()) {
            return Err("Barrido de material CAM fuera de rango".into());
        }
        if (0..2).any(|i| hi[i] < min[i] || lo[i] > max[i]) {
            return Ok(());
        }
        let first: [usize; 2] = std::array::from_fn(|i| {
            (((lo[i].max(min[i]) - min[i]) / step[i]).floor() as usize)
                .saturating_sub(1)
                .min(self.cells[i] - 1)
        });
        let last: [usize; 2] = std::array::from_fn(|i| {
            (((hi[i].min(max[i]) - min[i]) / step[i]).floor() as usize)
                .saturating_add(1)
                .min(self.cells[i] - 1)
        });
        let visits = (last[0] - first[0] + 1)
            .checked_mul(last[1] - first[1] + 1)
            .ok_or("Barrido de material CAM fuera de rango")?;
        *remaining = remaining
            .checked_sub(visits)
            .ok_or("Presupuesto de visitas de material CAM excedido")?;
        let d: [f64; 3] = std::array::from_fn(|i| m.to[i] - m.from[i]);
        let length = d[0].hypot(d[1]);
        if !length.is_finite() {
            return Err("Longitud de barrido CAM fuera de rango".into());
        }
        // La misma particion de celdas que usa el consumidor de desbaste.
        let cells = self.cells;
        let edge = |i: usize, k: usize| {
            if k == cells[i] {
                max[i]
            } else {
                min[i] + step[i] * k as f64
            }
        };
        for iy in first[1]..=last[1] {
            check_cancel(cancel)?;
            for ix in first[0]..=last[0] {
                if ix % 256 == 0 {
                    check_cancel(cancel)?;
                }
                let a = [edge(0, ix), edge(1, iy)];
                let b = [edge(0, ix + 1), edge(1, iy + 1)];
                let center = [a[0] + (b[0] - a[0]) * 0.5, a[1] + (b[1] - a[1]) * 0.5];
                // Poses ordenadas: extremos, punto medio y proyeccion del centro.
                // No se infiere que la union de muestras cubra la celda completa.
                let projection = if length > 0.0 {
                    (((center[0] - m.from[0]) * (d[0] / length)
                        + (center[1] - m.from[1]) * (d[1] / length))
                        / length)
                        .clamp(0.0, 1.0)
                } else {
                    0.5
                };
                if !projection.is_finite() {
                    return Err("Proyeccion de material CAM fuera de rango".into());
                }
                let mut poses = [0.0_f64, 0.5, projection, 1.0];
                poses.sort_by(f64::total_cmp);
                let idx = iy * cells[0] + ix;
                for t in poses {
                    let p: [f64; 3] = if t == 0.0 {
                        m.from
                    } else if t == 1.0 {
                        m.to
                    } else {
                        std::array::from_fn(|i| m.from[i] + d[i] * t)
                    };
                    if let Some(h) =
                        covered_height(profile, cutting_length, p, a, b, self.upper_z[idx])?
                    {
                        self.upper_z[idx] = self.upper_z[idx].min(h.max(min[2]));
                    }
                }
            }
        }
        Ok(())
    }
}

/// Una pose solo baja una celda si las cuatro esquinas quedan dentro del
/// disco y la envolvente radial nominal permite retirar la columna superior.
fn covered_height(
    profile: &CutterProfile,
    cutting_length: f64,
    p: [f64; 3],
    a: [f64; 2],
    b: [f64; 2],
    previous: f64,
) -> Result<Option<f64>, String> {
    let scale = p.iter().chain(a.iter()).chain(b.iter()).fold(
        profile
            .radius()
            .max(cutting_length)
            .max(previous.abs())
            .max(1.0),
        |s, x| s.max(x.abs()),
    );
    let guard = 64.0 * f64::EPSILON * scale;
    let dx = (p[0] - a[0]).abs().max((p[0] - b[0]).abs());
    let dy = (p[1] - a[1]).abs().max((p[1] - b[1]).abs());
    let radius = dx.hypot(dy) + guard;
    let top = p[2] + cutting_length;
    if !radius.is_finite() || !top.is_finite() {
        return Err("Envolvente de material CAM fuera de rango".into());
    }
    if radius >= profile.radius() || top - guard < previous {
        return Ok(None);
    }
    let h = p[2]
        + profile
            .height_at(radius)
            .ok_or("Perfil de material CAM invalido")?
        + guard;
    if !h.is_finite() {
        return Err("Altura de material CAM fuera de rango".into());
    }
    Ok((h < previous).then_some(h))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::material_geometry::CutterShape;

    fn stock() -> StockBox {
        StockBox {
            min_mm: [0.0; 3],
            size_mm: [4.0, 4.0, 10.0],
        }
    }
    fn cutter(shape: CutterShape) -> CutterSpec {
        CutterSpec {
            shape,
            diameter_mm: 2.0,
            cutting_length_mm: 20.0,
        }
    }
    fn limits() -> MaterialLimits {
        MaterialLimits {
            max_height_bytes: 4096,
            max_cell_visits: 4096,
        }
    }
    fn movement(kind: PlannedMoveKind, from: [f64; 3], to: [f64; 3]) -> PlannedMove {
        PlannedMove {
            kind,
            from,
            to,
            pass_index: 0,
            feed_mm_min: None,
            stop_after: false,
        }
    }
    fn cut(z: f64) -> [PlannedMove; 1] {
        [movement(
            PlannedMoveKind::Cutting,
            [0.5, 0.5, z],
            [3.5, 0.5, z],
        )]
    }

    #[test]
    fn empty_prefix_is_original_stock() {
        let state = CamMaterial::calculate(stock(), [4, 4], &[], limits(), &AtomicBool::new(false))
            .unwrap();
        assert_eq!(state.stock(), stock());
        assert_eq!(state.cells(), [4, 4]);
        assert_eq!(state.upper_z(), &[10.0; 16]);
    }

    #[test]
    fn flat_passes_accumulate_without_touching_other_cells() {
        let a = cut(7.0);
        let b = cut(4.0);
        let passes = [
            MaterialPass {
                cutter: cutter(CutterShape::Flat),
                movements: &a,
            },
            MaterialPass {
                cutter: cutter(CutterShape::Flat),
                movements: &b,
            },
        ];
        let state =
            CamMaterial::calculate(stock(), [4, 4], &passes, limits(), &AtomicBool::new(false))
                .unwrap();
        assert!(
            state.upper_z()[0..4]
                .iter()
                .all(|h| *h >= 4.0 && *h < 4.0 + 1e-9)
        );
        assert_eq!(&state.upper_z()[4..], &[10.0; 12]);
    }

    #[test]
    fn ball_uses_farthest_corner_not_cell_center() {
        let a = cut(4.0);
        let pass = MaterialPass {
            cutter: cutter(CutterShape::Ball),
            movements: &a,
        };
        let state =
            CamMaterial::calculate(stock(), [4, 4], &[pass], limits(), &AtomicBool::new(false))
                .unwrap();
        let expected = 5.0 - 0.5_f64.sqrt();
        assert!(state.upper_z()[0] >= expected - 1e-12 && state.upper_z()[0] < expected + 1e-9);
        assert_eq!(state.upper_z()[4], 10.0);
    }

    #[test]
    fn rapid_does_not_remove_and_short_cutter_does_not_clear_column() {
        let moves = [
            movement(
                PlannedMoveKind::RapidTraverse,
                [0.5, 0.5, 2.0],
                [3.5, 0.5, 2.0],
            ),
            movement(PlannedMoveKind::Cutting, [3.5, 0.5, 2.0], [3.5, 1.5, 2.0]),
        ];
        let short = CutterSpec {
            cutting_length_mm: 1.0,
            ..cutter(CutterShape::Flat)
        };
        let state = CamMaterial::calculate(
            stock(),
            [4, 4],
            &[MaterialPass {
                cutter: short,
                movements: &moves,
            }],
            limits(),
            &AtomicBool::new(false),
        )
        .unwrap();
        assert_eq!(state.upper_z(), &[10.0; 16]);
        let state = CamMaterial::calculate(
            stock(),
            [4, 4],
            &[MaterialPass {
                cutter: cutter(CutterShape::Flat),
                movements: &moves,
            }],
            limits(),
            &AtomicBool::new(false),
        )
        .unwrap();
        assert_eq!(state.upper_z()[0], 10.0);
        assert!(state.upper_z()[3] < 3.0);
    }

    #[test]
    fn cancellation_budgets_and_discontinuous_input_fail() {
        let a = cut(4.0);
        let pass = MaterialPass {
            cutter: cutter(CutterShape::Flat),
            movements: &a,
        };
        assert!(
            CamMaterial::calculate(stock(), [4, 4], &[pass], limits(), &AtomicBool::new(true))
                .is_err()
        );
        let cancel = AtomicBool::new(false);
        assert!(
            CamMaterial::calculate(
                stock(),
                [4, 4],
                &[pass],
                MaterialLimits {
                    max_height_bytes: 8,
                    ..limits()
                },
                &cancel
            )
            .is_err()
        );
        assert!(
            CamMaterial::calculate(
                stock(),
                [4, 4],
                &[pass],
                MaterialLimits {
                    max_cell_visits: 0,
                    ..limits()
                },
                &cancel
            )
            .is_err()
        );
        let discontinuous = [a[0], a[0]];
        assert!(
            CamMaterial::calculate(
                stock(),
                [4, 4],
                &[MaterialPass {
                    cutter: pass.cutter,
                    movements: &discontinuous
                }],
                limits(),
                &cancel
            )
            .is_err()
        );
        assert!(CamMaterial::calculate(stock(), [0, 4], &[], limits(), &cancel).is_err());
    }
}
