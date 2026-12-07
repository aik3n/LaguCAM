//! Campo 2D de cotas superiores de contacto para desbaste con fresa plana.
//! Cada valor cubre una celda cerrada completa, no solo su centro.
//! Independiente de los niveles Z, paso lateral, direccion y material retirado.
use cam_libre_visor::cam_geometry::{
    contact_solver::{ContactQuery, ContactSolver, CutterGeometry},
    zgrid::{Grid, PhaseBank},
};
use std::sync::atomic::{AtomicBool, Ordering};

#[derive(Clone, Copy, Debug)]
pub(super) struct FieldSpec {
    pub(super) min: [f64; 2],
    pub(super) max: [f64; 2],
    pub(super) max_step: f64,
    pub(super) diameter: f64,
    pub(super) allowance: f64,
}

#[derive(Debug)]
pub(super) struct FieldPlan {
    x: Vec<f64>,
    y: Vec<f64>,
    cells: usize,
    diameter: f64,
    allowance: f64,
    budget: usize,
}

#[derive(Debug, PartialEq)]
pub(super) struct ContactField {
    x: Vec<f64>,
    y: Vec<f64>,
    // None significa ausencia de contacto en la envolvente consultada.
    // Nunca se usa para representar errores ni posiciones fuera del dominio.
    heights: Vec<Option<f64>>,
}

fn check_cancelled(cancelled: &AtomicBool) -> Result<(), String> {
    if cancelled.load(Ordering::Relaxed) {
        Err("Calculo cancelado".into())
    } else {
        Ok(())
    }
}

fn axis_count(lo: f64, hi: f64, step: f64) -> Result<usize, String> {
    let span = hi - lo;
    let n = (span / step).ceil().max(1.0);
    if !lo.is_finite()
        || !hi.is_finite()
        || !span.is_finite()
        || span <= 0.0
        || !step.is_finite()
        || step <= 0.0
        || !n.is_finite()
        || n > u32::MAX as f64
    {
        return Err("Dominio o resolucion de campo invalido".into());
    }
    let n = n as usize;
    n.checked_add(1).ok_or("Eje fuera de rango")?;
    Ok(n)
}

fn axis(lo: f64, hi: f64, n: usize, cancelled: &AtomicBool) -> Result<(Vec<f64>, f64), String> {
    let mut edges: Vec<f64> = Vec::new();
    edges.try_reserve_exact(n + 1).map_err(|e| e.to_string())?;
    let mut half = 0.0_f64;
    for i in 0..=n {
        check_cancelled(cancelled)?;
        let p = if i == n {
            hi
        } else {
            lo + (hi - lo) * (i as f64 / n as f64)
        };
        if !p.is_finite() {
            return Err("Coordenada de campo invalida".into());
        }
        if let Some(&prev) = edges.last() {
            if p <= prev {
                return Err("Resolucion de coordenadas insuficiente".into());
            }
            let mid = p.midpoint(prev);
            let reach = (mid - prev).max(p - mid).next_up();
            half = half.max(reach);
        }
        edges.push(p);
    }
    Ok((edges, half))
}

fn payload_bytes(nx: usize, ny: usize, cells: usize) -> Option<usize> {
    nx.checked_add(ny)?
        .checked_mul(std::mem::size_of::<f64>())?
        .checked_add(cells.checked_mul(std::mem::size_of::<Option<f64>>())?)
}

impl FieldPlan {
    /// El presupuesto cubre ejes y valores, no el indice geometrico ni kernels.
    /// El dominio explicito debe incluir el margen exterior que necesite el CAM.
    pub(super) fn new(
        spec: FieldSpec,
        budget: usize,
        cancelled: &AtomicBool,
    ) -> Result<Self, String> {
        check_cancelled(cancelled)?;
        if !spec.diameter.is_finite()
            || spec.diameter * 0.5 <= 0.0
            || !spec.allowance.is_finite()
            || spec.allowance < 0.0
        {
            return Err("Herramienta o sobreespesor invalido".into());
        }
        let nx = axis_count(spec.min[0], spec.max[0], spec.max_step)?;
        let ny = axis_count(spec.min[1], spec.max[1], spec.max_step)?;
        let cells = nx
            .checked_mul(ny)
            .ok_or("Numero de celdas fuera de rango")?;
        let bytes =
            payload_bytes(nx + 1, ny + 1, cells).ok_or("Memoria de campo fuera de rango")?;
        let budget = budget.min(isize::MAX as usize);
        if bytes > budget {
            return Err("Presupuesto insuficiente para el campo de contacto".into());
        }
        let (x, hx) = axis(spec.min[0], spec.max[0], nx, cancelled)?;
        let (y, hy) = axis(spec.min[1], spec.max[1], ny, cancelled)?;
        // Para todo p en la celda: D_r(p) contenido en D_(r+rho)(centro).
        // Usar el mayor semiancho REAL de cada eje, con redondeo hacia fuera.
        // Un unico diametro virtual permite reutilizar un perfil/kernel.
        let rho = hx.hypot(hy).next_up();
        let diameter = (spec.diameter + (2.0 * rho).next_up()).next_up();
        let radius = (diameter * 0.5 + spec.allowance).next_up();
        if !diameter.is_finite() || !(radius * radius).is_finite() || radius * radius == 0.0 {
            return Err("Envolvente de contacto fuera de rango".into());
        }
        if payload_bytes(x.capacity(), y.capacity(), cells).is_none_or(|b| b > budget) {
            return Err("Presupuesto de ejes excedido".into());
        }
        check_cancelled(cancelled)?;
        Ok(Self {
            x,
            y,
            cells,
            diameter,
            allowance: spec.allowance,
            budget,
        })
    }

    fn cutter(&self) -> CutterGeometry {
        CutterGeometry::Flat {
            diameter_model: self.diameter,
        }
    }

    // La consulta debe devolver una cota superior para la envolvente plana
    // solicitada, o None cuando no exista contacto. Propagar cualquier error.
    fn sample(
        self,
        cancelled: &AtomicBool,
        mut query: impl FnMut(ContactQuery) -> Result<Option<f64>, String>,
    ) -> Result<ContactField, String> {
        check_cancelled(cancelled)?;
        let mut heights = Vec::new();
        heights
            .try_reserve_exact(self.cells)
            .map_err(|e| e.to_string())?;
        if payload_bytes(self.x.capacity(), self.y.capacity(), heights.capacity())
            .is_none_or(|b| b > self.budget)
        {
            return Err("Presupuesto del campo excedido".into());
        }
        let cutter = self.cutter();
        for yy in self.y.windows(2) {
            for xx in self.x.windows(2) {
                check_cancelled(cancelled)?;
                let height = query(ContactQuery {
                    x_model: xx[0].midpoint(xx[1]),
                    y_model: yy[0].midpoint(yy[1]),
                    cutter,
                    allowance_model: self.allowance,
                })?;
                if height.is_some_and(|z| !z.is_finite()) {
                    return Err("Cota de contacto no finita".into());
                }
                heights.push(height);
            }
        }
        check_cancelled(cancelled)?;
        Ok(ContactField {
            x: self.x,
            y: self.y,
            heights,
        })
    }

    pub(super) fn compute_bvh(
        self,
        solver: &mut ContactSolver,
        cancelled: &AtomicBool,
    ) -> Result<ContactField, String> {
        self.sample(cancelled, |q| {
            solver
                .solve(q, cancelled)
                .map(|solution| solution.tip_z_model)
                .map_err(|e| e.to_string())
        })
    }

    pub(super) fn compute_zgrid(
        self,
        grid: &Grid,
        kernel_budget: usize,
        cancelled: &AtomicBool,
    ) -> Result<ContactField, String> {
        check_cancelled(cancelled)?;
        let bank =
            PhaseBank::with_allowance(self.cutter(), grid.step(), kernel_budget, self.allowance)?;
        self.sample(cancelled, |q| grid.query(&bank, q.x_model, q.y_model))
    }
}

// Mismos intervalos enteros que outer_rect de la proteccion, incluso
// redondeo hacia fuera. Los cuatro limites se mantienen monotones.
pub(super) fn outer_interval(
    frame: super::polygons::PolygonFrame,
    axis: usize,
    lo: f64,
    hi: f64,
) -> Result<[i64; 2], String> {
    Ok([
        frame.encode_axis(axis, lo.next_down())? - 4,
        frame.encode_axis(axis, hi.next_up())? + 4,
    ])
}

fn quantized_intervals(
    frame: super::polygons::PolygonFrame,
    axis: usize,
    edges: &[f64],
    cancelled: &AtomicBool,
) -> Result<Vec<[i64; 2]>, String> {
    let mut result = Vec::new();
    result
        .try_reserve_exact(edges.len() - 1)
        .map_err(|e| e.to_string())?;
    for w in edges.windows(2) {
        check_cancelled(cancelled)?;
        result.push(outer_interval(frame, axis, w[0], w[1])?);
    }
    Ok(result)
}

fn interval_gap(a: [i64; 2], b: [i64; 2]) -> i64 {
    (a[0] - b[1]).max(b[0] - a[1]).max(0)
}

impl ContactField {
    /// Complementa el campo STL con la envolvente P de la sonda. No reduce
    /// ninguna cota, ni modifica P, ni certifica colisiones de maquina.
    /// Una celda de centros se eleva hasta la maxima cota de sonda de las
    /// celdas cuya caja cuantizada puede tocar el disco nominal. La misma
    /// cuantizacion exterior se usa al construir P. Independiente de Z.
    /// Solo usar sobre campos locales, descartar ambos si falla/cancela.
    pub(super) fn enforce_probe_coherence(
        &mut self,
        probe: &Self,
        frame: super::polygons::PolygonFrame,
        radius: f64,
        max_checks: usize,
        scratch_bytes: usize,
        cancelled: &AtomicBool,
    ) -> Result<(usize, usize), String> {
        use super::polygons::{MAX_COORD, SCALE};
        check_cancelled(cancelled)?;
        let scaled = (radius * SCALE).next_up().ceil();
        if !scaled.is_finite() || scaled <= 0.0 || scaled > (MAX_COORD / 4) as f64 {
            return Err("Radio de coherencia fuera de rango".into());
        }
        // Cuatro unidades adicionales conservadoras; el barrido se construye
        // dentro del disco cuantizado, nunca con el radio ampliado de consulta.
        let r = scaled as i64 + 4;
        let r2 = i128::from(r) * i128::from(r);
        let count = [
            self.x.len() - 1,
            self.y.len() - 1,
            probe.x.len() - 1,
            probe.y.len() - 1,
        ]
        .into_iter()
        .try_fold(0usize, |a, b| a.checked_add(b))
        .ok_or("Ejes de coherencia fuera de rango")?;
        if count
            .checked_mul(std::mem::size_of::<[i64; 2]>())
            .is_none_or(|b| b > scratch_bytes)
        {
            return Err("Presupuesto de ejes de coherencia excedido".into());
        }
        let tx = quantized_intervals(frame, 0, &self.x, cancelled)?;
        let ty = quantized_intervals(frame, 1, &self.y, cancelled)?;
        let px = quantized_intervals(frame, 0, &probe.x, cancelled)?;
        let py = quantized_intervals(frame, 1, &probe.y, cancelled)?;
        let capacity = [tx.capacity(), ty.capacity(), px.capacity(), py.capacity()]
            .into_iter()
            .try_fold(0usize, |a, b| a.checked_add(b))
            .and_then(|n| n.checked_mul(std::mem::size_of::<[i64; 2]>()))
            .ok_or("Memoria de ejes de coherencia fuera de rango")?;
        if capacity > scratch_bytes {
            return Err("Presupuesto de ejes de coherencia excedido".into());
        }
        let mut left = max_checks;
        let mut raised = 0usize;
        for (iy, &y) in ty.iter().enumerate() {
            check_cancelled(cancelled)?;
            let y0 = py.partition_point(|p| p[1] < y[0] - r);
            let y1 = py.partition_point(|p| p[0] <= y[1] + r);
            for (ix, &x) in tx.iter().enumerate() {
                check_cancelled(cancelled)?;
                left = left
                    .checked_sub(1)
                    .ok_or("Limite de comprobaciones de coherencia excedido")?;
                let x0 = px.partition_point(|p| p[1] < x[0] - r);
                let x1 = px.partition_point(|p| p[0] <= x[1] + r);
                let slot = &mut self.heights[iy * tx.len() + ix];
                let original = *slot;
                for (j, &p_y) in py.iter().enumerate().take(y1).skip(y0) {
                    check_cancelled(cancelled)?;
                    let dy = i128::from(interval_gap(y, p_y));
                    for (i, &p_x) in px.iter().enumerate().take(x1).skip(x0) {
                        check_cancelled(cancelled)?;
                        left = left
                            .checked_sub(1)
                            .ok_or("Limite de comprobaciones de coherencia excedido")?;
                        let dx = i128::from(interval_gap(x, p_x));
                        if dx * dx + dy * dy <= r2 {
                            if let Some(h) = probe.heights[j * px.len() + i] {
                                if slot.is_none_or(|current| h > current) {
                                    *slot = Some(h);
                                }
                            }
                        }
                    }
                }
                if *slot != original {
                    raised += 1;
                }
            }
        }
        check_cancelled(cancelled)?;
        Ok((raised, max_checks - left))
    }

    pub(super) fn dimensions(&self) -> [usize; 2] {
        [self.x.len() - 1, self.y.len() - 1]
    }

    pub(super) fn cell_bounds(&self, x: usize, y: usize) -> Option<[f64; 4]> {
        let [nx, ny] = self.dimensions();
        if x >= nx || y >= ny {
            return None;
        }
        Some([self.x[x], self.y[y], self.x[x + 1], self.y[y + 1]])
    }

    pub(super) fn height(&self, x: usize, y: usize) -> Option<Option<f64>> {
        let [nx, ny] = self.dimensions();
        if x >= nx || y >= ny {
            return None;
        }
        Some(self.heights[y * nx + x])
    }

    /// Some(true): toda la celda es admisible segun la envolvente y la
    /// tolerancia del motor. Some(false): no se ha certificado admisibilidad;
    /// no implica que todos sus puntos sean prohibidos. None: consulta invalida.
    pub(super) fn is_admissible(&self, x: usize, y: usize, z: f64) -> Option<bool> {
        if !z.is_finite() {
            return None;
        }
        self.height(x, y)
            .map(|height| height.is_none_or(|h| h <= z))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn spec() -> FieldSpec {
        FieldSpec {
            min: [-1.0, -2.0],
            max: [2.0, 3.0],
            max_step: 2.0,
            diameter: 2.0,
            allowance: 0.25,
        }
    }

    #[test]
    fn d6_probe_coherence_raises_only_nearby_centres_and_preserves_original() {
        use super::super::material::MaterialLayer;
        use super::super::polygons::PolygonFrame;
        use super::super::polygons::PolygonSet;
        let cancel = AtomicBool::new(false);
        let frame = PolygonFrame::new([0.0; 2]).unwrap();
        let make_tool = || {
            let mut field = ContactField {
                x: vec![-1.5, -0.5, 0.5, 1.5, 2.5, 3.5],
                y: vec![-1.5, -0.5, 0.5, 1.5, 2.5, 3.5],
                heights: vec![None; 25],
            };
            field.heights[0] = Some(8.0);
            field
        };
        let mut probe = ContactField {
            x: vec![0.0, 1.0, 2.0, 3.0],
            y: vec![0.0, 1.0, 2.0, 3.0],
            heights: vec![None; 9],
        };
        probe.heights[4] = Some(4.0);
        let mut tool = make_tool();
        let (raised, checks) = tool
            .enforce_probe_coherence(&probe, frame, 0.6, 10_000, 4096, &cancel)
            .unwrap();
        assert!(raised > 0 && checks > 25);
        assert_eq!(tool.height(0, 0), Some(Some(8.0)));
        assert_eq!(tool.height(1, 1), Some(None)); // diagonal: sqrt(0.5^2 + 0.5^2) > R
        assert_eq!(tool.height(1, 2), Some(Some(4.0)));
        assert_eq!(tool.height(2, 2), Some(Some(4.0)));
        assert_eq!(tool.is_admissible(2, 2, 3.0), Some(false));
        assert_eq!(tool.is_admissible(2, 2, 4.0), Some(true));
        assert_eq!(
            tool.enforce_probe_coherence(&probe, frame, 0.6, 10_000, 4096, &cancel)
                .unwrap()
                .0,
            0
        );
        // La proteccion usa los mismos rectangulos expandidos que la sonda.
        let p = PolygonSet::from_integer_rectangles(
            frame,
            &[[9996, 9996, 20004, 20004]],
            10_000,
            &cancel,
        )
        .unwrap();
        let mut layer =
            MaterialLayer::initial(3.0, [0.0, 0.0, 3.0, 3.0], &p, 10_000, &cancel).unwrap();
        // En el campo anterior la celda es admisible pese al conflicto.
        assert_eq!(make_tool().is_admissible(1, 2, 3.0), Some(true));
        assert!(
            layer
                .apply_verified_segment(
                    [0.5, 1.0, 3.0],
                    [0.5, 1.4, 3.0],
                    0.6,
                    0.02,
                    10_000,
                    &cancel
                )
                .is_err()
        );
        // Verificar discos en centros, y segmentos completos dentro de cada
        // celda admitida: el filtro no permite solape con P.
        for y in 0..5 {
            for x in 0..5 {
                if tool.is_admissible(x, y, 3.0) == Some(true) {
                    let [x0, y0, x1, y1] = tool.cell_bounds(x, y).unwrap();
                    layer
                        .apply_verified_segment(
                            [x0, y0, 3.0],
                            [x1, y1, 3.0],
                            0.6,
                            0.02,
                            10_000,
                            &cancel,
                        )
                        .unwrap();
                }
            }
        }
        assert!(layer.removed().area_mm2() > 0.0);
        assert!(
            make_tool()
                .enforce_probe_coherence(&probe, frame, 0.6, 0, 4096, &cancel)
                .is_err()
        );
        assert!(
            make_tool()
                .enforce_probe_coherence(&probe, frame, 0.6, 10_000, 0, &cancel)
                .is_err()
        );
        assert!(
            make_tool()
                .enforce_probe_coherence(&probe, frame, 0.6, 10_000, 4096, &AtomicBool::new(true))
                .is_err()
        );
    }

    #[test]
    fn covers_complete_cells_and_preserves_no_contact() {
        let cancel = AtomicBool::new(false);
        let plan = FieldPlan::new(spec(), 4096, &cancel).unwrap();
        let mut queries = Vec::new();
        let field = plan
            .sample(&cancel, |q| {
                queries.push(q);
                Ok((queries.len() != 1).then_some(4.0))
            })
            .unwrap();
        assert_eq!(field.dimensions(), [2, 3]);
        assert_eq!(queries.len(), 6);
        assert_eq!(field.height(0, 0), Some(None));
        assert_eq!(field.height(2, 0), None);
        assert_eq!(field.is_admissible(0, 0, f64::NAN), None);
        assert_eq!(field.is_admissible(0, 0, -5.0), Some(true));
        assert_eq!(field.is_admissible(1, 0, 4.0), Some(true));
        assert_eq!(field.is_admissible(1, 0, 3.99), Some(false));
        for (i, q) in queries.into_iter().enumerate() {
            let [x0, y0, x1, y1] = field.cell_bounds(i % 2, i / 2).unwrap();
            let CutterGeometry::Flat { diameter_model } = q.cutter else {
                panic!("Envolvente no plana");
            };
            assert_eq!(q.allowance_model, spec().allowance);
            for x in [x0, x1] {
                for y in [y0, y1] {
                    let d = (x - q.x_model).hypot(y - q.y_model);
                    assert!(diameter_model * 0.5 >= spec().diameter * 0.5 + d);
                }
            }
        }
        assert_eq!(field.cell_bounds(1, 2).unwrap()[2..], spec().max);
    }

    #[test]
    fn point_obstacle_near_corner_is_not_lost_between_centers() {
        let cancel = AtomicBool::new(false);
        let spec = FieldSpec {
            min: [0.0; 2],
            max: [2.0; 2],
            max_step: 2.0,
            diameter: 0.2,
            allowance: 0.0,
        };
        let field = FieldPlan::new(spec, 4096, &cancel)
            .unwrap()
            .sample(&cancel, |q| {
                let CutterGeometry::Flat { diameter_model } = q.cutter else {
                    panic!("Envolvente no plana");
                };
                let distance = (q.x_model - 1.95).hypot(q.y_model - 1.95);
                assert!(distance > spec.diameter * 0.5);
                Ok((distance <= diameter_model * 0.5).then_some(10.0))
            })
            .unwrap();
        assert_eq!(field.is_admissible(0, 0, 9.0), Some(false));
    }

    #[test]
    fn invalid_budget_inputs_and_query_errors() {
        let cancel = AtomicBool::new(false);
        assert!(FieldPlan::new(spec(), 1, &cancel).is_err());
        for step in [0.0, -1.0, f64::NAN, f64::INFINITY, 1e-30] {
            assert!(
                FieldPlan::new(
                    FieldSpec {
                        max_step: step,
                        ..spec()
                    },
                    4096,
                    &cancel
                )
                .is_err()
            );
        }
        assert!(
            FieldPlan::new(
                FieldSpec {
                    min: [2.0, 0.0],
                    ..spec()
                },
                4096,
                &cancel
            )
            .is_err()
        );
        assert!(
            FieldPlan::new(
                FieldSpec {
                    diameter: 0.0,
                    ..spec()
                },
                4096,
                &cancel
            )
            .is_err()
        );
        assert!(
            FieldPlan::new(
                FieldSpec {
                    allowance: -0.1,
                    ..spec()
                },
                4096,
                &cancel
            )
            .is_err()
        );
        for z in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(
                FieldPlan::new(spec(), 4096, &cancel)
                    .unwrap()
                    .sample(&cancel, |_| Ok(Some(z)))
                    .is_err()
            );
        }
        assert_eq!(
            FieldPlan::new(spec(), 4096, &cancel)
                .unwrap()
                .sample(&cancel, |_| Err("fallo".into()))
                .unwrap_err(),
            "fallo"
        );
    }

    #[test]
    fn d6_pocket_integrates_entry_contours_residuals_and_material() {
        use super::super::{
            contour_graph::GraphLimits,
            contour_links::{Direction, LinkLimits},
            contours::{ContourLimits, segment_admissible},
            entry::{DirectPolicy, DirectSpec, SkipReason},
            helix_entry::HelixDirection,
            interior_access::{AccessLimits, AccessSpec, InteriorAccess},
            interior_pocket::{
                EntryKind, MoveKind, PocketLimits, PocketOutcome, PocketPlan, PocketSpec,
                ProgressiveSpec,
            },
            material::MaterialLayer,
            polygons::{BooleanOp, PolygonFrame, PolygonSet},
            regions::AdmissibleRows,
            topology::{ExteriorSpec, Topology},
        };
        let cancel = AtomicBool::new(false);
        let field = FieldPlan::new(
            FieldSpec {
                min: [0.0; 2],
                max: [16.0; 2],
                max_step: 1.0,
                diameter: 1.0,
                allowance: 0.0,
            },
            16384,
            &cancel,
        )
        .unwrap()
        .sample(&cancel, |q| {
            let (x, y) = (q.x_model, q.y_model);
            let admitted = (x < 1.0 && y < 1.0)
                || ((5.0..9.0).contains(&x) && (5.0..9.0).contains(&y))
                || ((11.0..12.0).contains(&x) && (11.0..12.0).contains(&y));
            Ok((!admitted).then_some(4.0))
        })
        .unwrap();
        let rows = AdmissibleRows::extract(&field, 3.0, 16384, &cancel).unwrap();
        let topo = Topology::classify(
            &rows,
            ExteriorSpec {
                min: [3.0; 2],
                max: [13.0; 2],
                clearance: 0.5,
            },
            16384,
            &cancel,
        )
        .unwrap();
        let layer = MaterialLayer::initial(
            3.0,
            [3.0, 3.0, 13.0, 13.0],
            &PolygonSet::empty(PolygonFrame::new([0.0; 2]).unwrap()),
            100_000,
            &cancel,
        )
        .unwrap();
        let original = layer.clone();
        let access = InteriorAccess::evaluate(
            &topo,
            &layer,
            AccessSpec {
                tool_radius: 0.5,
                ramp_travel: 2.0,
                helix_radius: 1.0,
            },
            AccessLimits {
                candidates: 100,
                row_checks: 100_000,
                vertices: 100_000,
            },
            &cancel,
        )
        .unwrap();
        let big = &access.regions[0];
        let small = &access.regions[1];
        let limits = PocketLimits {
            contours: ContourLimits {
                levels: 100,
                vertices: 100_000,
                row_checks: 100_000,
            },
            graph: GraphLimits {
                nodes: 1000,
                edges: 1000,
                vertices: 100_000,
                pair_checks: 100_000,
            },
            links: LinkLimits {
                segments: 1000,
                candidates: 100_000,
                row_checks: 100_000,
            },
            segments: 1000,
            candidates: 10_000,
            row_checks: 100_000,
            vertices: 100_000,
        };
        let spec = PocketSpec {
            policy: DirectPolicy::Yes,
            progressive: ProgressiveSpec::Helix {
                radius_mm: 1.0,
                pitch_mm: 1.0,
                max_chord_error_mm: 0.001,
                direction: HelixDirection::Counterclockwise,
            },
            direct: DirectSpec {
                start_z: 3.5,
                max_stepdown_mm: 1.0,
                cutting_feed_mm_min: 1000.0,
                feed_percent: 25.0,
            },
            radius: 0.5,
            stepover: 0.8,
            max_strip: 0.2,
            max_link_mm: 10.0,
            direction: Direction::AsGenerated,
        };
        for (region, config, expected) in [
            (big, spec, EntryKind::Direct),
            (
                big,
                PocketSpec {
                    policy: DirectPolicy::No,
                    ..spec
                },
                EntryKind::Helix,
            ),
            (
                big,
                PocketSpec {
                    policy: DirectPolicy::No,
                    progressive: ProgressiveSpec::Ramp {
                        travel_mm: 2.0,
                        pitch_mm: 0.25,
                    },
                    ..spec
                },
                EntryKind::Ramp,
            ),
            (
                small,
                PocketSpec {
                    policy: DirectPolicy::OnlyIfNecessary,
                    ..spec
                },
                EntryKind::Direct,
            ),
        ] {
            let result =
                PocketPlan::plan(&topo, region, &layer, config, None, limits, &cancel).unwrap();
            let PocketOutcome::Planned(plan) = result else {
                panic!("Region con entrada disponible omitida")
            };
            assert_eq!(plan.entry, expected);
            assert_eq!(plan.component, region.component);
            assert_eq!(plan.z, 3.0);
            assert!(!plan.moves.is_empty());
            assert!(plan.moves.iter().any(|m| m.kind == MoveKind::Contour));
            assert!(plan.projected.removed().area_mm2() > 0.0);
            assert!(plan.projected.pending().area_mm2() < layer.pending().area_mm2());
            assert_eq!(layer, original);
            let mut current = plan.start;
            let mut replay = layer.clone();
            let mut checks = 100_000;
            for m in &plan.moves {
                assert_eq!(m.from, current);
                assert_ne!(m.from, m.to);
                assert!(
                    segment_admissible(
                        &topo,
                        region.component,
                        [m.from[0], m.from[1]],
                        [m.to[0], m.to[1]],
                        &mut checks,
                        &cancel
                    )
                    .unwrap()
                );
                if m.kind == MoveKind::Entry {
                    assert!(m.to[2] < m.from[2]);
                    assert_eq!(
                        m.feed_mm_min,
                        if expected == EntryKind::Direct {
                            250.0
                        } else {
                            1000.0
                        }
                    );
                } else {
                    assert_eq!(m.from[2], 3.0);
                    assert_eq!(m.to[2], 3.0);
                    assert_eq!(m.feed_mm_min, 1000.0);
                }
                replay
                    .apply_verified_segment(
                        m.from,
                        m.to,
                        config.radius,
                        config.max_strip,
                        limits.vertices,
                        &cancel,
                    )
                    .unwrap();
                current = m.to;
            }
            assert_eq!(current[2], 3.0);
            assert_eq!(replay, plan.projected);
            let other = if region.component == big.component {
                [11.5, 11.5]
            } else {
                [6.5, 6.5]
            };
            assert!(!plan.projected.removed().contains_sample(other[0], other[1]));
            assert!(!plan.pending_near_region.contains_sample(other[0], other[1]));
            assert!(
                plan.pending_near_region
                    .boolean(
                        plan.projected.removed(),
                        BooleanOp::Intersection,
                        limits.vertices,
                        &cancel
                    )
                    .unwrap()
                    .paths()
                    .is_empty()
            );
        }
        assert_eq!(
            PocketPlan::plan(
                &topo,
                small,
                &layer,
                PocketSpec {
                    policy: DirectPolicy::No,
                    ..spec
                },
                None,
                limits,
                &cancel
            )
            .unwrap(),
            PocketOutcome::Skipped(SkipReason::ProgressiveUnavailable)
        );
        let free = PocketPlan::plan(
            &topo,
            small,
            &layer,
            PocketSpec {
                policy: DirectPolicy::No,
                ..spec
            },
            Some([11.5, 11.5]),
            limits,
            &cancel,
        )
        .unwrap();
        let PocketOutcome::Planned(free) = free else {
            panic!("Acceso libre verificado omitido")
        };
        assert_eq!(free.entry, EntryKind::Free);
        assert_eq!(free.start, [11.5, 11.5, 3.0]);
        assert!(free.moves.iter().all(|m| m.kind != MoveKind::Entry));
        let blocked = PocketPlan::plan(
            &topo,
            big,
            &layer,
            PocketSpec {
                max_link_mm: 0.0,
                ..spec
            },
            None,
            limits,
            &cancel,
        )
        .unwrap();
        let PocketOutcome::Planned(blocked) = blocked else {
            panic!("Entrada directa omitida")
        };
        assert!(!blocked.unresolved_nodes.is_empty());
        assert!(!blocked.pending_near_region.paths().is_empty());
        for bad in [
            PocketLimits {
                segments: 0,
                ..limits
            },
            PocketLimits {
                candidates: 0,
                ..limits
            },
            PocketLimits {
                row_checks: 0,
                ..limits
            },
        ] {
            assert!(PocketPlan::plan(&topo, big, &layer, spec, None, bad, &cancel).is_err());
        }
        let stopped = AtomicBool::new(true);
        assert!(PocketPlan::plan(&topo, big, &layer, spec, None, limits, &stopped).is_err());
        assert_eq!(layer, original);
    }

    #[test]
    fn d6_helix_partial_turn_geometry_and_candidate_search() {
        use super::super::{
            contours::segment_admissible,
            entry::{
                DirectPolicy, EntryDecision, ProgressiveMode, ProgressiveStatus, select_entry,
            },
            helix_entry::{HelixDirection, HelixEntry, HelixSpec},
            interior_access::{AccessLimits, AccessSpec, InteriorAccess},
            material::MaterialLayer,
            polygons::{PolygonFrame, PolygonSet},
            regions::AdmissibleRows,
            topology::{ExteriorSpec, Topology},
        };
        let cancel = AtomicBool::new(false);
        let field = FieldPlan::new(
            FieldSpec {
                min: [0.0; 2],
                max: [16.0; 2],
                max_step: 1.0,
                diameter: 1.0,
                allowance: 0.0,
            },
            16384,
            &cancel,
        )
        .unwrap()
        .sample(&cancel, |q| {
            let (x, y) = (q.x_model, q.y_model);
            let admitted = (x < 1.0 && y < 1.0)
                || ((5.0..9.0).contains(&x) && (5.0..9.0).contains(&y))
                || ((11.0..12.0).contains(&x) && (11.0..12.0).contains(&y));
            Ok((!admitted).then_some(4.0))
        })
        .unwrap();
        let rows = AdmissibleRows::extract(&field, 3.0, 16384, &cancel).unwrap();
        let topo = Topology::classify(
            &rows,
            ExteriorSpec {
                min: [3.0; 2],
                max: [13.0; 2],
                clearance: 0.5,
            },
            16384,
            &cancel,
        )
        .unwrap();
        assert_eq!(topo.components().len(), 3);
        let material = MaterialLayer::initial(
            3.0,
            [3.0, 3.0, 13.0, 13.0],
            &PolygonSet::empty(PolygonFrame::new([0.0; 2]).unwrap()),
            100_000,
            &cancel,
        )
        .unwrap();
        let access = InteriorAccess::evaluate(
            &topo,
            &material,
            AccessSpec {
                tool_radius: 0.5,
                ramp_travel: 2.0,
                helix_radius: 1.0,
            },
            AccessLimits {
                candidates: 100,
                row_checks: 100_000,
                vertices: 100_000,
            },
            &cancel,
        )
        .unwrap();
        let spec = HelixSpec {
            start_z: 6.0,
            max_stepdown_mm: 3.0,
            radius_mm: 1.0,
            pitch_mm: 1.2,
            cutting_feed_mm_min: 1200.0,
            max_chord_error_mm: 0.001,
            direction: HelixDirection::Counterclockwise,
        };
        let mut checks = 100_000;
        let center = [6.5, 6.5];
        for direction in [HelixDirection::Clockwise, HelixDirection::Counterclockwise] {
            let spec = HelixSpec { direction, ..spec };
            let p = HelixEntry::plan(&topo, 1, center, spec, 1000, &mut checks, &cancel)
                .unwrap()
                .unwrap();
            assert_eq!(p.component, 1);
            assert_eq!(p.center, center);
            assert_eq!(p.radius_mm, 1.0);
            assert_eq!(p.turns, 2.5);
            assert_eq!(p.feed_mm_min, 1200.0);
            assert!((p.slope - 1.2 / std::f64::consts::TAU).abs() < 1e-12);
            assert_eq!(p.segments[0].from, [7.5, 6.5, 6.0]);
            assert_eq!(
                p.segments[0].to[1] > center[1],
                direction == HelixDirection::Counterclockwise
            );
            let end = p.segments.last().unwrap().to;
            assert!((end[0] - 5.5).abs() < 1e-12 && (end[1] - 6.5).abs() < 1e-12);
            assert_eq!(end[2], 3.0);
            assert!(p.segments.windows(2).all(|s| s[0].to == s[1].from));
            for s in &p.segments {
                for q in [s.from, s.to] {
                    assert!(((q[0] - center[0]).hypot(q[1] - center[1]) - 1.0).abs() < 1e-10);
                }
                let a = [s.from[0], s.from[1]];
                let b = [s.to[0], s.to[1]];
                let chord = (b[0] - a[0]).hypot(b[1] - a[1]);
                let mid_radius =
                    (a[0].midpoint(b[0]) - center[0]).hypot(a[1].midpoint(b[1]) - center[1]);
                assert!(1.0 - mid_radius <= spec.max_chord_error_mm);
                let drop = s.from[2] - s.to[2];
                assert!(drop > 0.0 && chord > 0.0);
                assert!((1.0 - 1e-8..=1.001).contains(&(drop / chord / p.slope)));
                assert!(segment_admissible(&topo, 1, a, b, &mut checks, &cancel).unwrap());
            }
            assert_eq!(
                p,
                HelixEntry::plan(&topo, 1, center, spec, 1000, &mut checks, &cancel)
                    .unwrap()
                    .unwrap()
            );
        }
        // Una revolucion completa y una fraccion muy inferior a una vuelta.
        for (start_z, pitch) in [(4.0, 1.0), (3.125, 1.0)] {
            let p = HelixEntry::plan(
                &topo,
                1,
                center,
                HelixSpec {
                    start_z,
                    pitch_mm: pitch,
                    ..spec
                },
                1000,
                &mut checks,
                &cancel,
            )
            .unwrap()
            .unwrap();
            assert_eq!(p.segments.last().unwrap().to[2], 3.0);
            assert_eq!(p.turns, (start_z - 3.0) / pitch);
            if p.turns == 1.0 {
                assert_eq!(p.segments.last().unwrap().to[..2], p.segments[0].from[..2]);
            }
        }
        // El primer candidato no cabe; se debe encontrar otro sin cambiar radio.
        let wide = &access.regions[0];
        assert!(!wide.candidates[0].helix_room);
        assert!(
            HelixEntry::plan(
                &topo,
                1,
                wide.candidates[0].xy,
                spec,
                1000,
                &mut checks,
                &cancel
            )
            .unwrap()
            .is_none()
        );
        let p = HelixEntry::plan_region(&topo, wide, spec, 1000, 100, &mut checks, &cancel)
            .unwrap()
            .unwrap();
        assert_ne!(p.center, wide.candidates[0].xy);
        assert_eq!(p.radius_mm, spec.radius_mm);
        assert!(HelixEntry::plan_region(&topo, wide, spec, 1000, 1, &mut checks, &cancel).is_err());
        let tiny = &access.regions[1];
        assert!(
            HelixEntry::plan_region(&topo, tiny, spec, 1000, 100, &mut checks, &cancel)
                .unwrap()
                .is_none()
        );
        assert_eq!(
            select_entry(
                DirectPolicy::OnlyIfNecessary,
                false,
                true,
                ProgressiveMode::Helix,
                ProgressiveStatus::Unavailable
            ),
            EntryDecision::Direct
        );
        assert!(matches!(
            select_entry(
                DirectPolicy::No,
                false,
                true,
                ProgressiveMode::Helix,
                ProgressiveStatus::Unavailable
            ),
            EntryDecision::Skip(_)
        ));
        assert!(
            HelixEntry::plan(&topo, 2, center, spec, 1000, &mut checks, &cancel)
                .unwrap()
                .is_none()
        );
        for invalid in [
            HelixSpec {
                radius_mm: 0.0,
                ..spec
            },
            HelixSpec {
                pitch_mm: f64::NAN,
                ..spec
            },
            HelixSpec {
                max_chord_error_mm: 0.0,
                ..spec
            },
            HelixSpec {
                start_z: 7.0,
                ..spec
            },
        ] {
            assert!(
                HelixEntry::plan(&topo, 1, center, invalid, 1000, &mut checks, &cancel).is_err()
            );
        }
        assert!(HelixEntry::plan(&topo, 1, center, spec, 1, &mut checks, &cancel).is_err());
        let mut exhausted = 0;
        assert!(HelixEntry::plan(&topo, 1, center, spec, 1000, &mut exhausted, &cancel).is_err());
        cancel.store(true, Ordering::Relaxed);
        assert!(HelixEntry::plan(&topo, 1, center, spec, 1000, &mut checks, &cancel).is_err());
    }

    #[test]
    fn d6_ramp_zigzag_preserves_slope_and_exact_target() {
        use super::super::{
            contours::segment_admissible,
            interior_access::RampRoom,
            ramp_entry::{RampEntry, RampSpec},
            regions::AdmissibleRows,
            topology::{ExteriorSpec, Topology},
        };
        let cancel = AtomicBool::new(false);
        let field = FieldPlan::new(
            FieldSpec {
                min: [0.0; 2],
                max: [16.0; 2],
                max_step: 1.0,
                diameter: 1.0,
                allowance: 0.0,
            },
            16384,
            &cancel,
        )
        .unwrap()
        .sample(&cancel, |q| {
            let (x, y) = (q.x_model, q.y_model);
            let admitted = (x < 1.0 && y < 1.0)
                || ((5.0..11.0).contains(&x)
                    && (5.0..9.0).contains(&y)
                    && !((7.0..8.0).contains(&x) && (7.0..8.0).contains(&y)))
                || ((12.0..13.0).contains(&x) && (12.0..13.0).contains(&y));
            Ok((!admitted).then_some(4.0))
        })
        .unwrap();
        let rows = AdmissibleRows::extract(&field, 3.0, 16384, &cancel).unwrap();
        let topo = Topology::classify(
            &rows,
            ExteriorSpec {
                min: [3.0; 2],
                max: [13.0; 2],
                clearance: 0.5,
            },
            16384,
            &cancel,
        )
        .unwrap();
        assert_eq!(topo.components().len(), 3);
        let spec = RampSpec {
            start_z: 6.0,
            max_stepdown_mm: 3.0,
            travel_mm: 4.0,
            pitch_mm: 1.0,
            cutting_feed_mm_min: 1200.0,
        };
        let xy = [5.5, 5.5];
        let full = RampRoom {
            end: [9.5, 5.5],
            travel_mm: 4.0,
        };
        let short = RampRoom {
            end: [7.0, 5.5],
            travel_mm: 1.5,
        };
        let partial = RampRoom {
            end: [8.0, 5.5],
            travel_mm: 2.5,
        };
        let mut checks = 100_000;
        for (room, count) in [(full, 3), (short, 8), (partial, 5)] {
            let plan = RampEntry::plan(&topo, 1, xy, Some(room), spec, count, &mut checks, &cancel)
                .unwrap()
                .unwrap();
            assert_eq!(plan.segments.len(), count);
            assert_eq!(plan.travel_mm, room.travel_mm);
            assert_eq!(plan.slope, 0.25);
            assert_eq!(plan.feed_mm_min, 1200.0);
            assert_eq!(plan.segments[0].from, [5.5, 5.5, 6.0]);
            assert_eq!(plan.segments.last().unwrap().to[2], 3.0);
            assert!(plan.segments.windows(2).all(|p| p[0].to == p[1].from));
            for (i, s) in plan.segments.iter().enumerate() {
                let a = [s.from[0], s.from[1]];
                let b = [s.to[0], s.to[1]];
                let d = (b[0] - a[0]).hypot(b[1] - a[1]);
                assert!(d > 0.0 && d <= room.travel_mm);
                assert!(((s.from[2] - s.to[2]) / d - 0.25).abs() < 1e-10);
                assert_eq!(b[0] > a[0], i % 2 == 0);
                assert!(segment_admissible(&topo, 1, a, b, &mut checks, &cancel).unwrap());
            }
            assert_eq!(
                plan,
                RampEntry::plan(&topo, 1, xy, Some(room), spec, count, &mut checks, &cancel)
                    .unwrap()
                    .unwrap()
            );
        }
        // Paso final parcial: 4*0.625 + 0.5 = 3 mm; ultimo recorrido 2 mm.
        let p = RampEntry::plan(&topo, 1, xy, Some(partial), spec, 5, &mut checks, &cancel)
            .unwrap()
            .unwrap();
        assert_eq!(p.segments.last().unwrap().to, [7.5, 5.5, 3.0]);
        let blocked = RampRoom {
            end: [9.5, 7.5],
            travel_mm: 4.0,
        };
        assert!(
            RampEntry::plan(
                &topo,
                1,
                [5.5, 7.5],
                Some(blocked),
                spec,
                100,
                &mut checks,
                &cancel
            )
            .unwrap()
            .is_none()
        );
        assert!(
            RampEntry::plan(&topo, 1, xy, None, spec, 100, &mut checks, &cancel)
                .unwrap()
                .is_none()
        );
        assert!(
            RampEntry::plan(&topo, 2, xy, Some(full), spec, 100, &mut checks, &cancel)
                .unwrap()
                .is_none()
        );
        let tiny = RampRoom {
            end: [12.75, 12.5],
            travel_mm: 0.25,
        };
        let tiny_plan = RampEntry::plan(
            &topo,
            2,
            [12.5, 12.5],
            Some(tiny),
            spec,
            48,
            &mut checks,
            &cancel,
        )
        .unwrap()
        .unwrap();
        assert_eq!(tiny_plan.segments.len(), 48);
        assert_eq!(tiny_plan.segments.last().unwrap().to[2], 3.0);
        for invalid in [
            RampSpec {
                pitch_mm: 0.0,
                ..spec
            },
            RampSpec {
                travel_mm: f64::NAN,
                ..spec
            },
            RampSpec {
                max_stepdown_mm: 2.0,
                ..spec
            },
            RampSpec {
                start_z: 3.0,
                ..spec
            },
            RampSpec {
                cutting_feed_mm_min: -1.0,
                ..spec
            },
        ] {
            assert!(
                RampEntry::plan(&topo, 1, xy, Some(full), invalid, 100, &mut checks, &cancel)
                    .is_err()
            );
        }
        assert!(RampEntry::plan(&topo, 1, xy, Some(full), spec, 2, &mut checks, &cancel).is_err());
        let mut no_checks = 0;
        assert!(
            RampEntry::plan(&topo, 1, xy, Some(full), spec, 100, &mut no_checks, &cancel).is_err()
        );
        let stopped = AtomicBool::new(true);
        assert!(
            RampEntry::plan(&topo, 1, xy, Some(full), spec, 100, &mut checks, &stopped).is_err()
        );
    }

    #[test]
    fn d6_direct_entry_geometry_feed_stepdown_and_cancellation() {
        use super::super::{
            entry::{
                DirectEntry, DirectPolicy, DirectSpec, EntryDecision, ProgressiveMode,
                ProgressiveStatus, select_entry,
            },
            regions::AdmissibleRows,
            topology::{ExteriorSpec, RegionKind, Topology},
        };
        let cancel = AtomicBool::new(false);
        let field = FieldPlan::new(
            FieldSpec {
                min: [0.0; 2],
                max: [10.0; 2],
                max_step: 1.0,
                diameter: 1.0,
                allowance: 0.0,
            },
            16384,
            &cancel,
        )
        .unwrap()
        .sample(&cancel, |q| {
            let admitted = (q.x_model < 1.0 && q.y_model < 1.0)
                || ((4.0..5.0).contains(&q.x_model) && (4.0..5.0).contains(&q.y_model));
            Ok((!admitted).then_some(4.0))
        })
        .unwrap();
        let rows = AdmissibleRows::extract(&field, 3.0, 16384, &cancel).unwrap();
        let topo = Topology::classify(
            &rows,
            ExteriorSpec {
                min: [2.0; 2],
                max: [8.0; 2],
                clearance: 0.5,
            },
            16384,
            &cancel,
        )
        .unwrap();
        assert_eq!(topo.components().len(), 2);
        assert_eq!(topo.components()[1].kind, RegionKind::Interior);
        let spec = DirectSpec {
            start_z: 6.0,
            max_stepdown_mm: 3.0,
            cutting_feed_mm_min: 1200.0,
            feed_percent: 25.0,
        };
        let mut checks = 100;
        let xy = [4.5, 4.5];
        let direct = DirectEntry::plan(&topo, 1, xy, spec, &mut checks, &cancel)
            .unwrap()
            .unwrap();
        assert_eq!(direct.component, 1);
        assert_eq!(direct.from, [4.5, 4.5, 6.0]);
        assert_eq!(direct.to, [4.5, 4.5, 3.0]);
        assert_eq!(direct.feed_mm_min, 300.0);
        assert_eq!(
            select_entry(
                DirectPolicy::OnlyIfNecessary,
                false,
                true,
                ProgressiveMode::Helix,
                ProgressiveStatus::Unavailable
            ),
            EntryDecision::Direct
        );
        for position in [[5.5, 4.5], [0.5, 0.5], [-1.0, 4.5]] {
            assert!(
                DirectEntry::plan(&topo, 1, position, spec, &mut checks, &cancel)
                    .unwrap()
                    .is_none()
            );
        }
        assert!(DirectEntry::plan(&topo, 99, xy, spec, &mut checks, &cancel).is_err());
        assert!(DirectEntry::plan(&topo, 1, [f64::NAN, 4.5], spec, &mut checks, &cancel).is_err());
        let partial = DirectEntry::plan(
            &topo,
            1,
            xy,
            DirectSpec {
                start_z: 4.0,
                feed_percent: 100.0,
                ..spec
            },
            &mut checks,
            &cancel,
        )
        .unwrap()
        .unwrap();
        assert_eq!(partial.from[2] - partial.to[2], 1.0);
        assert_eq!(partial.feed_mm_min, 1200.0);
        for bad in [
            DirectSpec {
                start_z: 3.0,
                ..spec
            },
            DirectSpec {
                start_z: 2.0,
                ..spec
            },
            DirectSpec {
                start_z: 6.01,
                ..spec
            },
            DirectSpec {
                start_z: f64::INFINITY,
                ..spec
            },
            DirectSpec {
                max_stepdown_mm: f64::NAN,
                ..spec
            },
            DirectSpec {
                cutting_feed_mm_min: 0.0,
                ..spec
            },
            DirectSpec {
                feed_percent: 0.0,
                ..spec
            },
            DirectSpec {
                feed_percent: 100.1,
                ..spec
            },
            DirectSpec {
                feed_percent: f64::NAN,
                ..spec
            },
        ] {
            assert!(DirectEntry::plan(&topo, 1, xy, bad, &mut checks, &cancel).is_err());
        }
        let mut exhausted = 0;
        assert!(DirectEntry::plan(&topo, 1, xy, spec, &mut exhausted, &cancel).is_err());
        cancel.store(true, Ordering::Relaxed);
        assert!(DirectEntry::plan(&topo, 1, xy, spec, &mut checks, &cancel).is_err());
    }

    #[test]
    fn d6_operational_preview_preserves_protection_and_penetration_feed() {
        use super::super::{
            interior_pocket::EntryKind,
            layers::LevelPlan,
            level_integration::BatchKind,
            operational::{
                OperationalLimits, OperationalPreview, protection_layers, test_limits, test_spec,
            },
        };
        use cam_libre_visor::toolpath_links::PlannedMoveKind as K;
        let cancel = AtomicBool::new(false);
        let spec = test_spec();
        let limits = test_limits();
        let field = FieldPlan::new(
            FieldSpec {
                min: [0.0; 2],
                max: [16.0; 2],
                max_step: 1.0,
                diameter: 1.0,
                allowance: 0.0,
            },
            16384,
            &cancel,
        )
        .unwrap()
        .sample(&cancel, |q| {
            let (x, y) = (q.x_model, q.y_model);
            let admitted =
                (x < 1.0 && y < 1.0) || ((5.0..9.0).contains(&x) && (5.0..9.0).contains(&y));
            Ok((!admitted).then_some(6.0))
        })
        .unwrap();
        // Campos sinteticos independientes. La proteccion material no se
        // deduce del complemento de centros; una sola columna protegida,
        // alejada de los cortes de la cavidad.
        let probe = FieldPlan::new(
            FieldSpec {
                min: [3.0; 2],
                max: [13.0; 2],
                max_step: 1.0,
                diameter: 0.1,
                allowance: 0.0,
            },
            16384,
            &cancel,
        )
        .unwrap()
        .sample(&cancel, |q| {
            Ok(
                ((10.0..11.0).contains(&q.x_model) && (10.0..11.0).contains(&q.y_model))
                    .then_some(4.0),
            )
        })
        .unwrap();
        let levels = LevelPlan::new(5.0, 3.0, 2.0, 1, &cancel).unwrap();
        let sections =
            protection_layers(&probe, levels, [3.0, 3.0, 13.0, 13.0], limits, &cancel).unwrap();
        assert!(sections[0].protected().contains_sample(10.5, 10.5));
        assert!(!sections[0].protected().contains_sample(7.5, 7.5));
        let preview =
            OperationalPreview::plan(&field, &probe, levels, spec, limits, &cancel).unwrap();
        assert!(preview.validation.is_structurally_valid());
        assert!(
            preview.integrated.levels[0]
                .batches
                .iter()
                .any(|b| b.kind == BatchKind::Interior(EntryKind::Direct))
        );
        assert!(preview.integrated.levels[0].material.removed().area_mm2() > 0.0);
        assert_eq!(
            preview.integrated.levels[0].material.protected(),
            sections[0].protected()
        );
        assert!(preview.path.moves.windows(2).all(|m| m[0].to == m[1].from));
        assert!(
            preview
                .path
                .moves
                .iter()
                .any(|m| m.kind == K::Cutting && m.feed_mm_min == Some(250.0))
        );
        assert!(
            preview
                .path
                .moves
                .iter()
                .all(|m| (m.kind == K::RapidTraverse) == m.feed_mm_min.is_none())
        );
        // La salida integrada atraviesa el contrato comun hasta NC definitivo.
        // Usar precision alta para no confundir este ensayo de F con el ensayo
        // posterior de redondeo geometrico del postprocesador.
        use crate::{
            project::{cam_coordinates::WorkFrame, origin::WorkOrigin, stock::Stock},
            stl::Bounds,
        };
        use cam_libre_visor::{
            cam_contract::ConfiguredCuttingConditions,
            nc_contract::{
                NcDistanceMode, NcEventKind, NcInitialState, NcMotionKind, NcSpindleMode, NcUnits,
            },
            nc_interpreter::interpret_program,
            nc_post::{
                PostBatchOperation, PostInput, PostMove, PostProcessorProfile,
                generate_batch_program, generate_program,
            },
        };
        let stock = Stock {
            min: spec.stock_min,
            size: [10.0, 10.0, 5.0],
            visible: true,
        };
        let bounds = Bounds {
            min: spec.stock_min,
            max: [13.0, 13.0, 6.0],
        };
        let frame = WorkFrame::new(&WorkOrigin::default(), &stock, &bounds).unwrap();
        let converted = frame.convert(&preview.path).unwrap();
        let post: Vec<_> = converted
            .moves
            .iter()
            .map(|m| PostMove {
                kind: m.kind,
                from_work_mm: m.from_work_mm,
                to_work_mm: m.to_work_mm,
                pass_index: m.pass_index,
                feed_mm_min: m.feed_mm_min,
            })
            .collect();
        let conditions = ConfiguredCuttingConditions {
            feed_mm_min: 1000.0,
            spindle_rpm: 12000.0,
        };
        let expected: Vec<_> = preview
            .path
            .moves
            .iter()
            .filter(|m| m.kind != K::RapidTraverse)
            .map(|m| m.feed_mm_min.unwrap_or(conditions.feed_mm_min))
            .collect();
        assert!(expected.contains(&250.0));
        let mut profile = PostProcessorProfile::grbl_3axis_mm();
        profile.xyz_decimals = 8;
        let clearance = post.first().unwrap().from_work_mm[2];
        for nc in [
            generate_program(
                &profile,
                PostInput {
                    moves_work_mm: &post,
                    conditions,
                },
            )
            .unwrap(),
            generate_batch_program(
                &profile,
                &[PostBatchOperation {
                    moves_work_mm: &post,
                    conditions,
                    tool_number: None,
                    clearance_z_work_mm: clearance,
                }],
            )
            .unwrap(),
        ] {
            let trace = interpret_program(
                &nc.text,
                NcInitialState {
                    position_work_mm: nc.required_first_move_position_work_mm,
                    units: NcUnits::Millimeters,
                    distance_mode: NcDistanceMode::Absolute,
                    feed_mm_min: None,
                    spindle_rpm: None,
                    spindle_mode: NcSpindleMode::Stopped,
                    tool_number: None,
                },
            )
            .unwrap();
            let actual: Vec<_> = trace
                .events
                .iter()
                .filter_map(|e| match e.kind {
                    NcEventKind::Motion(m) if m.kind == NcMotionKind::LinearFeed => {
                        m.effective_feed_mm_min
                    }
                    _ => None,
                })
                .collect();
            assert_eq!(actual, expected);
        }
        for short in [
            OperationalLimits {
                protection_cells: 0,
                ..limits
            },
            OperationalLimits {
                clearance_checks: 0,
                ..limits
            },
            OperationalLimits {
                neutral_moves: 0,
                ..limits
            },
        ] {
            assert!(
                OperationalPreview::plan(&field, &probe, levels, spec, short, &cancel).is_err()
            );
        }
        assert!(
            OperationalPreview::plan(&field, &probe, levels, spec, limits, &AtomicBool::new(true))
                .is_err()
        );
    }

    #[test]
    fn d6_integrated_levels_order_rejection_and_material_replay() {
        use super::super::{
            contour_graph::GraphLimits,
            contour_links::{Direction, LinkLimits},
            contours::ContourLimits,
            entry::{DirectPolicy, DirectSpec, SkipReason},
            helix_entry::HelixDirection,
            interior_access::AccessLimits,
            interior_pocket::{EntryKind, PocketLimits, PocketSpec, ProgressiveSpec},
            layers::LevelPlan,
            level_integration::{BatchKind, IntegratedLevels, IntegrationLimits, Issue},
            material::MaterialLayer,
            polygons::{PolygonFrame, PolygonSet},
            residuals::ResidualLimits,
            topology::ExteriorSpec,
        };
        let cancel = AtomicBool::new(false);
        let field = FieldPlan::new(
            FieldSpec {
                min: [0.0; 2],
                max: [16.0; 2],
                max_step: 1.0,
                diameter: 1.0,
                allowance: 0.0,
            },
            16384,
            &cancel,
        )
        .unwrap()
        .sample(&cancel, |q| {
            let (x, y) = (q.x_model, q.y_model);
            let ring = (4.0..10.0).contains(&x)
                && (4.0..10.0).contains(&y)
                && !((5.0..9.0).contains(&x) && (5.0..9.0).contains(&y));
            Ok(ring.then_some(6.0))
        })
        .unwrap();
        let levels = LevelPlan::new(5.0, 1.0, 2.0, 2, &cancel).unwrap();
        let frame = PolygonFrame::new([0.0; 2]).unwrap();
        let initial: Vec<_> = levels
            .iter()
            .map(|z| {
                MaterialLayer::initial(
                    z,
                    [3.0, 3.0, 13.0, 13.0],
                    &PolygonSet::empty(frame),
                    100_000,
                    &cancel,
                )
                .unwrap()
            })
            .collect();
        let exterior = ExteriorSpec {
            min: [3.0; 2],
            max: [13.0; 2],
            clearance: 0.5,
        };
        let spec = PocketSpec {
            policy: DirectPolicy::Yes,
            progressive: ProgressiveSpec::Helix {
                radius_mm: 5.0,
                pitch_mm: 1.0,
                max_chord_error_mm: 0.01,
                direction: HelixDirection::Counterclockwise,
            },
            direct: DirectSpec {
                start_z: 999.0,
                max_stepdown_mm: 2.0,
                cutting_feed_mm_min: 1000.0,
                feed_percent: 25.0,
            },
            radius: 0.5,
            stepover: 2.0,
            max_strip: 0.25,
            max_link_mm: 10.0,
            direction: Direction::AsGenerated,
        };
        let limits = IntegrationLimits {
            rows_bytes: 16384,
            topology_bytes: 16384,
            access: AccessLimits {
                candidates: 1000,
                row_checks: 100_000,
                vertices: 100_000,
            },
            pocket: PocketLimits {
                contours: ContourLimits {
                    levels: 100,
                    vertices: 100_000,
                    row_checks: 100_000,
                },
                graph: GraphLimits {
                    nodes: 1000,
                    edges: 1000,
                    vertices: 100_000,
                    pair_checks: 10000,
                },
                links: LinkLimits {
                    segments: 10000,
                    candidates: 10000,
                    row_checks: 100_000,
                },
                segments: 10000,
                candidates: 10000,
                row_checks: 100_000,
                vertices: 100_000,
            },
            residual: ResidualLimits {
                vertices: 100_000,
                candidates: 10000,
                strokes: 10000,
                row_checks: 100_000,
            },
            levels: 2,
            batches: 10000,
            moves: 10000,
            issues: 10000,
            replay: 100_000,
            retained_vertices: 200_000,
        };
        let mut order = Vec::new();
        // Aprobacion SINTETICA: no simula accesos de una maquina real.
        let result = IntegratedLevels::plan(
            &field,
            levels,
            &initial,
            exterior,
            spec,
            limits,
            |_, _, _| Ok(None),
            |previous, layer, batch| {
                let phase = match batch.kind {
                    BatchKind::ExteriorContour => 0,
                    BatchKind::ExteriorResidual => 1,
                    BatchKind::Interior(_) => 2,
                };
                order.push((previous.len(), phase));
                if previous.len() == 1 {
                    assert!(!previous[0].material.removed().paths().is_empty());
                }
                if phase == 2 {
                    assert!(layer.removed().paths().is_empty());
                    assert_eq!(batch.start[2], if previous.is_empty() { 5.0 } else { 3.0 });
                }
                Ok(phase == 2)
            },
            &cancel,
        )
        .unwrap();
        assert_eq!(result.levels.len(), 2);
        assert!(order.windows(2).all(|w| w[0] <= w[1]));
        assert!(order.iter().any(|&(_, p)| p == 0));
        assert!(order.iter().any(|&(_, p)| p == 1));
        for (i, level) in result.levels.iter().enumerate() {
            assert_eq!(level.batches.len(), 1);
            assert_eq!(
                level.batches[0].kind,
                BatchKind::Interior(EntryKind::Direct)
            );
            assert!(level.issues.iter().any(|x| matches!(
                x,
                Issue::RejectedBatch {
                    kind: BatchKind::ExteriorContour,
                    ..
                }
            )));
            assert!(level.material.removed().area_mm2() > 0.0);
            assert!(!level.material.removed().contains_sample(3.5, 3.5));
            let mut replay = initial[i].clone();
            for source in &result.levels[i..] {
                for batch in &source.batches {
                    for m in &batch.moves {
                        replay
                            .apply_verified_segment(
                                m.from,
                                m.to,
                                spec.radius,
                                spec.max_strip,
                                limits.pocket.vertices,
                                &cancel,
                            )
                            .unwrap();
                    }
                }
            }
            assert_eq!(replay, level.material);
            assert!(initial[i].removed().paths().is_empty());
        }
        // Un rechazo de todos los grupos conserva el material completo.
        let rejected = IntegratedLevels::plan(
            &field,
            levels,
            &initial,
            exterior,
            spec,
            limits,
            |_, _, _| Ok(None),
            |_, _, _| Ok(false),
            &cancel,
        )
        .unwrap();
        for (i, level) in rejected.levels.iter().enumerate() {
            assert_eq!(level.material, initial[i]);
            assert!(level.batches.is_empty());
        }
        let skipped = IntegratedLevels::plan(
            &field,
            levels,
            &initial,
            exterior,
            PocketSpec {
                policy: DirectPolicy::No,
                ..spec
            },
            limits,
            |_, _, _| Ok(None),
            |_, _, _| Ok(false),
            &cancel,
        )
        .unwrap();
        for (i, level) in skipped.levels.iter().enumerate() {
            assert_eq!(level.material, initial[i]);
            assert!(level.issues.iter().any(|x| matches!(
                x,
                Issue::SkippedInterior {
                    reason: SkipReason::ProgressiveUnavailable,
                    ..
                }
            )));
        }
        // Un testigo externo de acceso libre tiene prioridad sobre la politica.
        // Este testigo es sintetico; no se deduce de clear_at_section.
        let free = IntegratedLevels::plan(
            &field,
            levels,
            &initial,
            exterior,
            PocketSpec {
                policy: DirectPolicy::No,
                ..spec
            },
            limits,
            |_, _, region| Ok(region.candidates.first().map(|c| c.xy)),
            |_, _, b| Ok(matches!(b.kind, BatchKind::Interior(_))),
            &cancel,
        )
        .unwrap();
        for level in &free.levels {
            assert_eq!(level.batches.len(), 1);
            assert_eq!(level.batches[0].kind, BatchKind::Interior(EntryKind::Free));
            assert_eq!(level.batches[0].start[2], level.material.z());
        }
        // Los limites/errores no se convierten en omision ni publicacion parcial.
        for short in [
            IntegrationLimits {
                levels: 1,
                ..limits
            },
            IntegrationLimits {
                batches: 0,
                ..limits
            },
            IntegrationLimits { moves: 0, ..limits },
            IntegrationLimits {
                issues: 0,
                ..limits
            },
            IntegrationLimits {
                replay: 0,
                ..limits
            },
            IntegrationLimits {
                retained_vertices: 0,
                ..limits
            },
        ] {
            assert!(
                IntegratedLevels::plan(
                    &field,
                    levels,
                    &initial,
                    exterior,
                    spec,
                    short,
                    |_, _, _| Ok(None),
                    |_, _, b| Ok(matches!(b.kind, BatchKind::Interior(_))),
                    &cancel
                )
                .is_err()
            );
        }
        assert!(
            IntegratedLevels::plan(
                &field,
                levels,
                &initial,
                exterior,
                spec,
                limits,
                |_, _, _| Ok(None),
                |_, _, _| Err("Error sintetico de acceso".into()),
                &cancel
            )
            .is_err()
        );
        let stopped = AtomicBool::new(true);
        assert!(
            IntegratedLevels::plan(
                &field,
                levels,
                &initial,
                exterior,
                spec,
                limits,
                |_, _, _| Ok(None),
                |_, _, _| Ok(true),
                &stopped
            )
            .is_err()
        );
        assert!(initial.iter().all(|l| l.removed().paths().is_empty()));
    }

    #[test]
    fn d6_interior_access_distinguishes_room_and_section_clearance() {
        use super::super::{
            contours::segment_admissible,
            interior_access::{AccessLimits, AccessSpec, InteriorAccess},
            material::MaterialLayer,
            polygons::{PolygonFrame, PolygonSet},
            regions::AdmissibleRows,
            topology::{ExteriorSpec, RegionKind, Topology},
        };
        let cancel = AtomicBool::new(false);
        let field = FieldPlan::new(
            FieldSpec {
                min: [0.0; 2],
                max: [16.0; 2],
                max_step: 1.0,
                diameter: 1.0,
                allowance: 0.0,
            },
            16384,
            &cancel,
        )
        .unwrap()
        .sample(&cancel, |q| {
            let (x, y) = (q.x_model, q.y_model);
            let admitted = (x < 1.0 && y < 1.0)
                || ((5.0..9.0).contains(&x) && (5.0..9.0).contains(&y))
                || ((11.0..12.0).contains(&x) && (11.0..12.0).contains(&y));
            Ok((!admitted).then_some(4.0))
        })
        .unwrap();
        let rows = AdmissibleRows::extract(&field, 3.0, 16384, &cancel).unwrap();
        let topo = Topology::classify(
            &rows,
            ExteriorSpec {
                min: [3.0; 2],
                max: [13.0; 2],
                clearance: 0.5,
            },
            16384,
            &cancel,
        )
        .unwrap();
        assert_eq!(topo.components().len(), 3);
        assert_eq!(topo.components()[0].kind, RegionKind::Exterior);
        assert_eq!(topo.components()[1].kind, RegionKind::Interior);
        assert_eq!(topo.components()[2].kind, RegionKind::Interior);
        let limits = AccessLimits {
            candidates: 100,
            row_checks: 100_000,
            vertices: 100_000,
        };
        let spec = AccessSpec {
            tool_radius: 0.5,
            ramp_travel: 2.0,
            helix_radius: 1.0,
        };
        let frame = PolygonFrame::new([0.0; 2]).unwrap();
        let stock = [3.0, 3.0, 13.0, 13.0];
        let mut layer = MaterialLayer::initial(
            3.0,
            stock,
            &PolygonSet::empty(frame),
            limits.vertices,
            &cancel,
        )
        .unwrap();
        let original = layer.clone();
        let a = InteriorAccess::evaluate(&topo, &layer, spec, limits, &cancel).unwrap();
        assert_eq!(layer, original);
        assert_eq!(
            a,
            InteriorAccess::evaluate(&topo, &layer, spec, limits, &cancel).unwrap()
        );
        assert_eq!(a.z, 3.0);
        assert_eq!(a.regions.len(), 2);
        assert_eq!(a.regions[0].component, 1);
        assert_eq!(a.regions[0].bounds, [5.0, 5.0, 9.0, 9.0]);
        assert_eq!(a.regions[0].cells, 16);
        assert_eq!(a.regions[0].candidates.len(), 16);
        let large = a.regions[0]
            .candidates
            .iter()
            .find(|c| c.xy == [6.5, 6.5])
            .unwrap();
        assert!(large.helix_room);
        assert_eq!(large.ramp_room.unwrap().travel_mm, 2.0);
        assert!(!large.clear_at_section);
        let tiny = &a.regions[1];
        assert_eq!(tiny.component, 2);
        assert_eq!(tiny.bounds, [11.0, 11.0, 12.0, 12.0]);
        assert_eq!(tiny.candidates.len(), 1);
        assert!(!tiny.candidates[0].helix_room);
        assert!(!tiny.candidates[0].clear_at_section);
        let shorter = tiny.candidates[0].ramp_room.unwrap();
        assert!(shorter.travel_mm > 0.49 && shorter.travel_mm <= 0.5);
        for r in &a.regions {
            for c in &r.candidates {
                assert!(!c.clear_at_section);
                let mut checks = 100;
                assert!(
                    segment_admissible(&topo, r.component, c.xy, c.xy, &mut checks, &cancel)
                        .unwrap()
                );
                if let Some(ramp) = c.ramp_room {
                    assert!(ramp.travel_mm > 0.0 && ramp.travel_mm <= spec.ramp_travel);
                    assert!(
                        segment_admissible(
                            &topo,
                            r.component,
                            c.xy,
                            ramp.end,
                            &mut checks,
                            &cancel
                        )
                        .unwrap()
                    );
                }
            }
        }
        // Tres barridos aceptados crean una zona despejada en esta seccion.
        // No se autoriza el descenso desde una cota superior por este dato.
        for yy in [6.0, 6.5, 7.0] {
            let mut checks = 100;
            assert!(
                segment_admissible(&topo, 1, [5.5, yy], [8.5, yy], &mut checks, &cancel).unwrap()
            );
            layer
                .apply_verified_segment(
                    [5.5, yy, 3.0],
                    [8.5, yy, 3.0],
                    0.5,
                    0.05,
                    limits.vertices,
                    &cancel,
                )
                .unwrap();
        }
        let snapshot = layer.clone();
        let cleared = InteriorAccess::evaluate(&topo, &layer, spec, limits, &cancel).unwrap();
        assert_eq!(layer, snapshot);
        assert!(
            cleared.regions[0]
                .candidates
                .iter()
                .find(|c| c.xy == [6.5, 6.5])
                .unwrap()
                .clear_at_section
        );
        assert!(!cleared.regions[1].candidates[0].clear_at_section);
        for short in [
            AccessLimits {
                candidates: 16,
                ..limits
            },
            AccessLimits {
                row_checks: 0,
                ..limits
            },
            AccessLimits {
                vertices: 0,
                ..limits
            },
        ] {
            assert!(InteriorAccess::evaluate(&topo, &layer, spec, short, &cancel).is_err());
            assert_eq!(layer, snapshot);
        }
        assert!(
            InteriorAccess::evaluate(
                &topo,
                &layer,
                AccessSpec {
                    ramp_travel: f64::NAN,
                    ..spec
                },
                limits,
                &cancel
            )
            .is_err()
        );
        let other_z = MaterialLayer::initial(
            4.0,
            stock,
            &PolygonSet::empty(frame),
            limits.vertices,
            &cancel,
        )
        .unwrap();
        assert!(InteriorAccess::evaluate(&topo, &other_z, spec, limits, &cancel).is_err());
        cancel.store(true, Ordering::Relaxed);
        assert!(InteriorAccess::evaluate(&topo, &layer, spec, limits, &cancel).is_err());
    }

    #[test]
    fn d6_interior_access_helix_checks_area_not_only_axes() {
        use super::super::{
            interior_access::{AccessLimits, AccessSpec, InteriorAccess},
            material::MaterialLayer,
            polygons::{PolygonFrame, PolygonSet},
            regions::AdmissibleRows,
            topology::{ExteriorSpec, Topology},
        };
        let cancel = AtomicBool::new(false);
        let field = FieldPlan::new(
            FieldSpec {
                min: [0.0; 2],
                max: [12.0; 2],
                max_step: 1.0,
                diameter: 0.4,
                allowance: 0.0,
            },
            16384,
            &cancel,
        )
        .unwrap()
        .sample(&cancel, |q| {
            let (x, y) = (q.x_model, q.y_model);
            let pocket = (4.0..9.0).contains(&x) && (4.0..9.0).contains(&y);
            let hole = (7.0..8.0).contains(&x) && (7.0..8.0).contains(&y);
            Ok((!(pocket && !hole)).then_some(4.0))
        })
        .unwrap();
        let rows = AdmissibleRows::extract(&field, 3.0, 16384, &cancel).unwrap();
        let topo = Topology::classify(
            &rows,
            ExteriorSpec {
                min: [2.0; 2],
                max: [10.0; 2],
                clearance: 0.2,
            },
            16384,
            &cancel,
        )
        .unwrap();
        let frame = PolygonFrame::new([0.0; 2]).unwrap();
        let layer = MaterialLayer::initial(
            3.0,
            [2.0, 2.0, 10.0, 10.0],
            &PolygonSet::empty(frame),
            100_000,
            &cancel,
        )
        .unwrap();
        let a = InteriorAccess::evaluate(
            &topo,
            &layer,
            AccessSpec {
                tool_radius: 0.2,
                ramp_travel: 1.0,
                helix_radius: 1.0,
            },
            AccessLimits {
                candidates: 100,
                row_checks: 100_000,
                vertices: 100_000,
            },
            &cancel,
        )
        .unwrap();
        assert_eq!(a.regions.len(), 1);
        let near_hole = a.regions[0]
            .candidates
            .iter()
            .find(|c| c.xy == [6.5, 6.5])
            .unwrap();
        assert_eq!(near_hole.ramp_room.unwrap().travel_mm, 1.0);
        assert!(!near_hole.helix_room);
        let away = a.regions[0]
            .candidates
            .iter()
            .find(|c| c.xy == [5.5, 5.5])
            .unwrap();
        assert!(away.helix_room);
    }

    #[test]
    fn d6_residual_exterior_complements_linked_contours_without_committing() {
        use super::super::{
            contour_graph::{ContourGraph, GraphLimits},
            contour_links::{Direction, LinkLimits, LinkedContours},
            contours::{ContourFamily, ContourLimits, segment_admissible},
            material::MaterialLayer,
            polygons::{PolygonFrame, PolygonSet},
            regions::AdmissibleRows,
            residuals::{ExteriorResidualPlan, ResidualLimits},
            topology::{ExteriorSpec, RegionKind, Topology},
        };
        let cancel = AtomicBool::new(false);
        let spec = FieldSpec {
            min: [0.0; 2],
            max: [12.0; 2],
            max_step: 1.0,
            diameter: 1.5,
            allowance: 0.0,
        };
        let exterior = ExteriorSpec {
            min: [3.0; 2],
            max: [9.0; 2],
            clearance: 0.75,
        };
        let stock = [3.0, 3.0, 9.0, 9.0];
        let frame = PolygonFrame::new([0.0; 2]).unwrap();
        let limits = ResidualLimits {
            vertices: 100_000,
            candidates: 1000,
            strokes: 1000,
            row_checks: 100_000,
        };
        let field = FieldPlan::new(spec, 16384, &cancel)
            .unwrap()
            .sample(&cancel, |_| Ok(None))
            .unwrap();
        let rows = AdmissibleRows::extract(&field, 3.0, 16384, &cancel).unwrap();
        let topo = Topology::classify(&rows, exterior, 16384, &cancel).unwrap();
        assert_eq!(topo.components().len(), 1);
        assert_eq!(topo.components()[0].kind, RegionKind::Exterior);
        let family = ContourFamily::generate(
            &topo,
            0,
            3.0,
            ContourLimits {
                levels: 100,
                vertices: 100_000,
                row_checks: 100_000,
            },
            &cancel,
        )
        .unwrap();
        let graph = ContourGraph::build(
            &family,
            GraphLimits {
                nodes: 1000,
                edges: 1000,
                vertices: 100_000,
                pair_checks: 1000,
            },
            &cancel,
        )
        .unwrap();
        let linked = LinkedContours::build(
            &topo,
            &family,
            &graph,
            Direction::AsGenerated,
            5.0,
            LinkLimits {
                segments: 1000,
                candidates: 1000,
                row_checks: 100_000,
            },
            &cancel,
        )
        .unwrap();
        let mut layer = MaterialLayer::initial(
            3.0,
            stock,
            &PolygonSet::empty(frame),
            limits.vertices,
            &cancel,
        )
        .unwrap();
        // Banco sintetico sin objetivo: asumir aceptadas todas las entradas
        // SOLO para comparar la cobertura de las dos fases de corte.
        for chain in &linked.chains {
            for s in &chain.segments {
                layer
                    .apply_verified_segment(
                        [s.from[0], s.from[1], 3.0],
                        [s.to[0], s.to[1], 3.0],
                        0.75,
                        0.2,
                        limits.vertices,
                        &cancel,
                    )
                    .unwrap();
            }
        }
        assert!(layer.removed().area_mm2() > 0.0);
        assert!(layer.pending().area_mm2() > 0.0);
        let original = layer.clone();
        let plan =
            ExteriorResidualPlan::plan(&topo, &layer, 0.75, 1.0, 0.2, limits, &cancel).unwrap();
        assert_eq!(layer, original);
        assert!(!plan.strokes.is_empty());
        assert_eq!(plan.projected.removed().area_mm2(), 36.0);
        assert!(plan.projected.pending().paths().is_empty());
        assert!(plan.outside_exterior_envelope.paths().is_empty());
        assert!(plan.within_exterior_envelope.paths().is_empty());
        assert_eq!(
            plan,
            ExteriorResidualPlan::plan(&topo, &layer, 0.75, 1.0, 0.2, limits, &cancel).unwrap()
        );
        let mut replay = original.clone();
        let mut checks = 100_000;
        for s in &plan.strokes {
            assert_eq!(s.component, 0);
            assert!(
                segment_admissible(&topo, s.component, s.from, s.to, &mut checks, &cancel).unwrap()
            );
            let before = replay.removed().area_mm2();
            replay
                .apply_verified_segment(
                    [s.from[0], s.from[1], 3.0],
                    [s.to[0], s.to[1], 3.0],
                    0.75,
                    0.2,
                    limits.vertices,
                    &cancel,
                )
                .unwrap();
            assert!(replay.removed().area_mm2() > before);
        }
        assert_eq!(
            replay.removed().area_mm2(),
            plan.projected.removed().area_mm2()
        );
        assert_eq!(
            replay.pending().area_mm2(),
            plan.projected.pending().area_mm2()
        );
        assert!(
            ExteriorResidualPlan::plan(&topo, &plan.projected, 0.75, 1.0, 0.2, limits, &cancel)
                .unwrap()
                .strokes
                .is_empty()
        );
        for short in [
            ResidualLimits {
                vertices: 0,
                ..limits
            },
            ResidualLimits {
                candidates: 0,
                ..limits
            },
            ResidualLimits {
                strokes: 0,
                ..limits
            },
            ResidualLimits {
                row_checks: 0,
                ..limits
            },
        ] {
            assert!(
                ExteriorResidualPlan::plan(&topo, &layer, 0.75, 1.0, 0.2, short, &cancel).is_err()
            );
            assert_eq!(layer, original);
        }
        assert!(
            ExteriorResidualPlan::plan(&topo, &layer, 0.75, f64::NAN, 0.2, limits, &cancel)
                .is_err()
        );
        let stopped = AtomicBool::new(true);
        assert!(
            ExteriorResidualPlan::plan(&topo, &layer, 0.75, 1.0, 0.2, limits, &stopped).is_err()
        );
        // Una proteccion material contradictoria con el campo sintetico
        // debe provocar error, no contabilizar una invasion.
        let island = PolygonSet::from_rectangle(frame, [5.0, 5.0, 7.0, 7.0]).unwrap();
        let protected =
            MaterialLayer::initial(3.0, stock, &island, limits.vertices, &cancel).unwrap();
        assert!(
            ExteriorResidualPlan::plan(&topo, &protected, 0.75, 1.0, 0.2, limits, &cancel).is_err()
        );
        assert!(protected.removed().paths().is_empty());
    }

    #[test]
    fn d6_residual_excludes_interior_and_keeps_unresolved_material() {
        use super::super::{
            material::MaterialLayer,
            polygons::{PolygonFrame, PolygonSet},
            regions::AdmissibleRows,
            residuals::{ExteriorResidualPlan, ResidualLimits},
            topology::{ExteriorSpec, RegionKind, Topology},
        };
        let cancel = AtomicBool::new(false);
        let spec = FieldSpec {
            min: [0.0; 2],
            max: [12.0; 2],
            max_step: 1.0,
            diameter: 1.5,
            allowance: 0.0,
        };
        let field = FieldPlan::new(spec, 16384, &cancel)
            .unwrap()
            .sample(&cancel, |q| {
                let (x, y) = (q.x_model, q.y_model);
                let outer = !(3.0..9.0).contains(&x) || !(3.0..9.0).contains(&y);
                let inner = (5.0..7.0).contains(&x) && (5.0..7.0).contains(&y);
                Ok((!outer && !inner).then_some(4.0))
            })
            .unwrap();
        let rows = AdmissibleRows::extract(&field, 3.0, 16384, &cancel).unwrap();
        let topo = Topology::classify(
            &rows,
            ExteriorSpec {
                min: [3.0; 2],
                max: [9.0; 2],
                clearance: 0.75,
            },
            16384,
            &cancel,
        )
        .unwrap();
        assert_eq!(topo.components().len(), 2);
        assert_eq!(topo.cell_kind(5, 5), Some(Some(RegionKind::Interior)));
        let frame = PolygonFrame::new([0.0; 2]).unwrap();
        // No se pretende construir P desde esta mascara artificial de centros.
        let layer = MaterialLayer::initial(
            3.0,
            [3.0, 3.0, 9.0, 9.0],
            &PolygonSet::empty(frame),
            100_000,
            &cancel,
        )
        .unwrap();
        let limits = ResidualLimits {
            vertices: 100_000,
            candidates: 1000,
            strokes: 1000,
            row_checks: 100_000,
        };
        let plan =
            ExteriorResidualPlan::plan(&topo, &layer, 0.75, 1.0, 0.2, limits, &cancel).unwrap();
        assert!(!plan.strokes.is_empty());
        assert!(
            plan.strokes
                .iter()
                .all(|s| topo.components()[s.component].kind == RegionKind::Exterior)
        );
        assert!(plan.projected.pending().contains_sample(6.0, 6.0));
        assert!(!plan.projected.removed().contains_sample(6.0, 6.0));
        assert!(plan.outside_exterior_envelope.contains_sample(6.0, 6.0));
        assert!(!plan.within_exterior_envelope.contains_sample(6.0, 6.0));
        assert!(
            (plan.outside_exterior_envelope.area_mm2() + plan.within_exterior_envelope.area_mm2()
                - plan.projected.pending().area_mm2())
            .abs()
                < 1e-8
        );
        assert!(plan.projected.pending().area_mm2() < layer.pending().area_mm2());
        assert!(layer.removed().paths().is_empty());
        let other_level = MaterialLayer::initial(
            4.0,
            [3.0, 3.0, 9.0, 9.0],
            &PolygonSet::empty(frame),
            100_000,
            &cancel,
        )
        .unwrap();
        assert!(
            ExteriorResidualPlan::plan(&topo, &other_level, 0.75, 1.0, 0.2, limits, &cancel)
                .is_err()
        );
    }

    #[test]
    fn d6_contours_square_hole_and_segment_protection() {
        use super::super::{
            contours::{ContourFamily, ContourKind, ContourLimits, segment_admissible},
            regions::AdmissibleRows,
            topology::{ExteriorSpec, Topology},
        };
        let cancel = AtomicBool::new(false);
        let spec = FieldSpec {
            min: [0.0; 2],
            max: [10.0; 2],
            max_step: 1.0,
            diameter: 0.2,
            allowance: 0.0,
        };
        let exterior = ExteriorSpec {
            min: [2.0; 2],
            max: [8.0; 2],
            clearance: 0.1,
        };
        let limits = ContourLimits {
            levels: 100,
            vertices: 100_000,
            row_checks: 100_000,
        };
        for hole in [false, true] {
            let field =
                FieldPlan::new(spec, 4096, &cancel)
                    .unwrap()
                    .sample(&cancel, |q| {
                        Ok((hole
                            && (4.0..6.0).contains(&q.x_model)
                            && (4.0..6.0).contains(&q.y_model))
                        .then_some(4.0))
                    })
                    .unwrap();
            let rows = AdmissibleRows::extract(&field, 3.0, 4096, &cancel).unwrap();
            let topo = Topology::classify(&rows, exterior, 4096, &cancel).unwrap();
            assert_eq!(topo.components().len(), 1);
            let mut work = 100;
            assert_eq!(
                segment_admissible(&topo, 0, [1.5, 5.0], [8.5, 5.0], &mut work, &cancel).unwrap(),
                !hole
            );
            assert_eq!(
                segment_admissible(&topo, 0, [1.5, 1.5], [8.5, 8.5], &mut work, &cancel).unwrap(),
                !hole
            );
            assert!(
                segment_admissible(&topo, 0, [1.5, 1.5], [1.5, 8.5], &mut work, &cancel).unwrap()
            );
            assert!(
                segment_admissible(&topo, 0, [1.5, 8.5], [1.5, 1.5], &mut work, &cancel).unwrap()
            );
            assert!(
                !segment_admissible(&topo, 0, [-0.1, 1.5], [1.5, 1.5], &mut work, &cancel).unwrap()
            );
            let mut exhausted = 0;
            assert!(
                segment_admissible(&topo, 0, [1.5, 1.5], [1.5, 8.5], &mut exhausted, &cancel)
                    .is_err()
            );
            let family = ContourFamily::generate(&topo, 0, 1.00009, limits, &cancel).unwrap();
            assert_eq!(family.step_mm, 1.0);
            use super::super::contour_graph::{ContourGraph, GraphLimits};
            let graph_limits = GraphLimits {
                nodes: 1000,
                edges: 1000,
                vertices: 100_000,
                pair_checks: 100_000,
            };
            let graph = ContourGraph::build(&family, graph_limits, &cancel).unwrap();
            use super::super::contour_links::{Direction, LinkLimits, LinkedContours, SegmentKind};
            let link_limits = LinkLimits {
                segments: 100_000,
                candidates: 100_000,
                row_checks: 100_000,
            };
            for direction in [Direction::AsGenerated, Direction::Reversed] {
                let plan = LinkedContours::build(
                    &topo,
                    &family,
                    &graph,
                    direction,
                    2.0,
                    link_limits,
                    &cancel,
                )
                .unwrap();
                assert_eq!(
                    plan,
                    LinkedContours::build(
                        &topo,
                        &family,
                        &graph,
                        direction,
                        2.0,
                        link_limits,
                        &cancel
                    )
                    .unwrap()
                );
                let mut seen = vec![0usize; graph.nodes.len()];
                for chain in &plan.chains {
                    assert!(!chain.nodes.is_empty());
                    assert!(!chain.segments.is_empty());
                    assert!(chain.segments.windows(2).all(|s| s[0].to == s[1].from));
                    for &id in &chain.nodes {
                        seen[id] += 1;
                        let node = graph.nodes[id];
                        assert!(node.admissible);
                        let c = &family.levels[node.level].contours[node.index];
                        let cut: Vec<_> = chain
                            .segments
                            .iter()
                            .filter(|s| s.kind == SegmentKind::Contour(id))
                            .collect();
                        assert_eq!(cut.len(), c.points.len());
                        assert_eq!(cut.first().unwrap().from, cut.last().unwrap().to);
                        for s in cut {
                            let i = c.points.iter().position(|&p| p == s.from).unwrap();
                            let n = c.points.len();
                            let next = match direction {
                                Direction::AsGenerated => (i + 1) % n,
                                Direction::Reversed => (i + n - 1) % n,
                            };
                            assert_eq!(s.to, c.points[next]);
                        }
                    }
                    let mut row_checks = 100_000;
                    for s in &chain.segments {
                        assert!(
                            segment_admissible(&topo, 0, s.from, s.to, &mut row_checks, &cancel)
                                .unwrap()
                        );
                        if let SegmentKind::Link { from, to } = s.kind {
                            assert!(graph.edges.iter().any(|e| e.from == from && e.to == to));
                            assert!((s.from[0] - s.to[0]).hypot(s.from[1] - s.to[1]) <= 2.0);
                        }
                    }
                }
                for &id in &plan.rejected {
                    seen[id] += 1;
                }
                assert!(seen.iter().all(|&n| n == 1));
                if !hole {
                    assert!(plan.rejected.is_empty());
                    assert_eq!(plan.chains.len(), 1);
                    assert_eq!(plan.chains[0].nodes.len(), 5);
                    assert_eq!(plan.chains[0].segments.len(), 24);
                    let separate = LinkedContours::build(
                        &topo,
                        &family,
                        &graph,
                        direction,
                        0.0,
                        link_limits,
                        &cancel,
                    )
                    .unwrap();
                    assert_eq!(separate.chains.len(), 5);
                    assert!(
                        separate
                            .chains
                            .iter()
                            .all(|c| c.nodes.len() == 1 && c.segments.len() == 4)
                    );
                    for short in [
                        LinkLimits {
                            segments: 0,
                            ..link_limits
                        },
                        LinkLimits {
                            candidates: 0,
                            ..link_limits
                        },
                        LinkLimits {
                            row_checks: 0,
                            ..link_limits
                        },
                    ] {
                        assert!(
                            LinkedContours::build(
                                &topo, &family, &graph, direction, 2.0, short, &cancel
                            )
                            .is_err()
                        );
                    }
                }
            }
            assert!(
                LinkedContours::build(
                    &topo,
                    &family,
                    &graph,
                    Direction::AsGenerated,
                    f64::NAN,
                    link_limits,
                    &cancel
                )
                .is_err()
            );
            if hole {
                // Una arista candidata no autoriza cruzar el agujero. Se
                // inyecta deliberadamente una correspondencia no geometrica
                // entre dos lazos a ambos lados para probar el verificador.
                use super::super::{
                    contour_graph::GraphEdge,
                    contours::{Contour, ContourLevel},
                };
                let mut artificial = ContourFamily {
                    component: 0,
                    z: 3.0,
                    step_mm: 1.0,
                    frame: family.frame,
                    levels: Vec::new(),
                };
                for (level, points) in [
                    vec![[2.0, 5.0], [3.0, 5.0], [3.0, 5.5], [2.0, 5.5]],
                    vec![[7.0, 5.0], [8.0, 5.0], [8.0, 5.5], [7.0, 5.5]],
                ]
                .into_iter()
                .enumerate()
                {
                    artificial.levels.push(ContourLevel {
                        distance_mm: level as f64 + 0.001,
                        contours: vec![Contour {
                            component: 0,
                            level,
                            index: 0,
                            kind: ContourKind::Outer,
                            points,
                            admissible: true,
                        }],
                    });
                }
                let mut candidate =
                    ContourGraph::build(&artificial, graph_limits, &cancel).unwrap();
                assert!(candidate.edges.is_empty());
                candidate.edges.push(GraphEdge { from: 0, to: 1 });
                candidate.nodes[0].children = 1;
                candidate.nodes[1].parents = 1;
                let blocked = LinkedContours::build(
                    &topo,
                    &artificial,
                    &candidate,
                    Direction::AsGenerated,
                    10.0,
                    link_limits,
                    &cancel,
                )
                .unwrap();
                assert_eq!(blocked.chains.len(), 2);
                assert!(blocked.rejected.is_empty());
                // Un lazo marcado admisible pero degenerado se rechaza al revalidar.
                artificial.levels[1].contours[0].points[1] =
                    artificial.levels[1].contours[0].points[0];
                let rejected = LinkedContours::build(
                    &topo,
                    &artificial,
                    &candidate,
                    Direction::AsGenerated,
                    10.0,
                    link_limits,
                    &cancel,
                )
                .unwrap();
                assert_eq!(rejected.rejected, vec![1]);
                assert_eq!(rejected.chains.len(), 1);
            }
            let stopped = AtomicBool::new(true);
            assert!(
                LinkedContours::build(
                    &topo,
                    &family,
                    &graph,
                    Direction::AsGenerated,
                    2.0,
                    link_limits,
                    &stopped
                )
                .is_err()
            );
            assert_eq!(
                graph,
                ContourGraph::build(&family, graph_limits, &cancel).unwrap()
            );
            assert_eq!(
                graph.nodes.len(),
                family
                    .levels
                    .iter()
                    .map(|l| l.contours.len())
                    .sum::<usize>()
            );
            for node in &graph.nodes {
                let c = &family.levels[node.level].contours[node.index];
                assert_eq!(node.kind, c.kind);
                assert_eq!(node.admissible, c.admissible);
            }
            if !hole {
                assert_eq!(graph.nodes.len(), 5);
                assert_eq!(graph.edges.len(), 4);
                for (i, edge) in graph.edges.iter().enumerate() {
                    assert_eq!((edge.from, edge.to), (i, i + 1));
                }
            } else {
                assert!(
                    graph
                        .edges
                        .iter()
                        .any(|e| graph.nodes[e.from].kind == ContourKind::Hole)
                );
            }
            assert_eq!(family.z, 3.0);
            assert_eq!(
                family,
                ContourFamily::generate(&topo, 0, 1.00009, limits, &cancel).unwrap()
            );
            assert_eq!(family.levels[0].contours.len(), if hole { 2 } else { 1 });
            assert_eq!(
                family.levels[0]
                    .contours
                    .iter()
                    .filter(|c| c.kind == ContourKind::Hole)
                    .count(),
                if hole { 1 } else { 0 }
            );
            assert!(
                family.levels[0]
                    .contours
                    .iter()
                    .any(|c| c.kind == ContourKind::Outer && c.admissible)
            );
            if !hole {
                assert_eq!(family.levels.len(), 5);
                assert!(
                    family
                        .levels
                        .iter()
                        .all(|l| l.contours.len() == 1 && l.contours[0].admissible)
                );
                for (i, l) in family.levels.iter().enumerate() {
                    assert!((l.distance_mm - (0.001 + i as f64)).abs() < 1e-12);
                    let c = &l.contours[0];
                    assert_eq!((c.component, c.level, c.index), (0, i, 0));
                    assert_eq!(c.points.len(), 4);
                    let min = c.points.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
                    let max = c
                        .points
                        .iter()
                        .map(|p| p[0])
                        .fold(f64::NEG_INFINITY, f64::max);
                    assert!((min - l.distance_mm).abs() < 1e-9);
                    assert!((max - (10.0 - l.distance_mm)).abs() < 1e-9);
                }
            }
            assert!(ContourFamily::generate(&topo, 0, 0.0, limits, &cancel).is_err());
            assert!(ContourFamily::generate(&topo, 0, f64::NAN, limits, &cancel).is_err());
            assert!(ContourFamily::generate(&topo, 0, 0.00001, limits, &cancel).is_err());
            assert!(
                ContourFamily::generate(
                    &topo,
                    0,
                    1.0,
                    ContourLimits {
                        levels: 0,
                        ..limits
                    },
                    &cancel
                )
                .is_err()
            );
            assert!(
                ContourFamily::generate(
                    &topo,
                    0,
                    1.0,
                    ContourLimits {
                        vertices: 3,
                        ..limits
                    },
                    &cancel
                )
                .is_err()
            );
            assert!(
                ContourFamily::generate(
                    &topo,
                    0,
                    1.0,
                    ContourLimits {
                        row_checks: 0,
                        ..limits
                    },
                    &cancel
                )
                .is_err()
            );
            assert!(ContourFamily::generate(&topo, 1, 1.0, limits, &cancel).is_err());
        }
        cancel.store(true, Ordering::Relaxed);
        assert!(FieldPlan::new(spec, 4096, &cancel).is_err());
    }

    #[test]
    fn d6_contours_split_and_preserve_component_identity() {
        use super::super::{
            contours::{ContourFamily, ContourKind, ContourLimits},
            regions::AdmissibleRows,
            topology::{ExteriorSpec, Topology},
        };
        let cancel = AtomicBool::new(false);
        let spec = FieldSpec {
            min: [0.0; 2],
            max: [14.0, 10.0],
            max_step: 1.0,
            diameter: 0.2,
            allowance: 0.0,
        };
        let field = FieldPlan::new(spec, 4096, &cancel)
            .unwrap()
            .sample(&cancel, |q| {
                let x = q.x_model;
                let y = q.y_model;
                let admitted = ((2.0..6.0).contains(&x) || (8.0..12.0).contains(&x))
                    && (2.0..8.0).contains(&y)
                    || (6.0..8.0).contains(&x) && (4.0..5.0).contains(&y)
                    || x < 1.0 && y < 1.0;
                Ok((!admitted).then_some(4.0))
            })
            .unwrap();
        let rows = AdmissibleRows::extract(&field, 3.0, 4096, &cancel).unwrap();
        let topo = Topology::classify(
            &rows,
            ExteriorSpec {
                min: [2.0; 2],
                max: [12.0, 8.0],
                clearance: 0.1,
            },
            4096,
            &cancel,
        )
        .unwrap();
        assert_eq!(topo.components().len(), 2);
        let limits = ContourLimits {
            levels: 100,
            vertices: 100_000,
            row_checks: 100_000,
        };
        let family = ContourFamily::generate(&topo, 1, 0.75, limits, &cancel).unwrap();
        use super::super::{
            contour_graph::{ContourGraph, GraphLimits},
            contour_links::{Direction, LinkLimits, LinkedContours},
        };
        let graph = ContourGraph::build(
            &family,
            GraphLimits {
                nodes: 1000,
                edges: 1000,
                vertices: 100_000,
                pair_checks: 100_000,
            },
            &cancel,
        )
        .unwrap();
        assert_eq!(graph.nodes[0].children, 2);
        let plan = LinkedContours::build(
            &topo,
            &family,
            &graph,
            Direction::AsGenerated,
            3.0,
            LinkLimits {
                segments: 100_000,
                candidates: 100_000,
                row_checks: 100_000,
            },
            &cancel,
        )
        .unwrap();
        assert!(plan.chains.len() >= 2);
        let mut ids: Vec<_> = plan
            .chains
            .iter()
            .flat_map(|c| c.nodes.iter().copied())
            .chain(plan.rejected.iter().copied())
            .collect();
        ids.sort_unstable();
        assert_eq!(ids, (0..graph.nodes.len()).collect::<Vec<_>>());
        assert_eq!(
            family.levels[0]
                .contours
                .iter()
                .filter(|c| c.kind == ContourKind::Outer)
                .count(),
            1
        );
        assert_eq!(
            family.levels[1]
                .contours
                .iter()
                .filter(|c| c.kind == ContourKind::Outer)
                .count(),
            2
        );
        assert!(
            family.levels[1]
                .contours
                .iter()
                .all(|c| c.component == 1 && c.level == 1 && c.admissible)
        );
        cancel.store(true, Ordering::Relaxed);
        assert!(ContourFamily::generate(&topo, 1, 0.75, limits, &cancel).is_err());
    }

    #[test]
    fn d6_regions_preserve_every_mask_and_maximal_intervals() {
        use super::super::regions::{AdmissibleRows, Run};

        let cancel = AtomicBool::new(false);
        let spec = FieldSpec {
            min: [-1.0, 2.0],
            max: [2.0, 5.0],
            max_step: 1.0,
            diameter: 2.0,
            allowance: 0.0,
        };
        // Todas las 512 mascaras de 3x3, incluidas esquinas que se tocan,
        // huecos, filas vacias y llenas. No se decide conectividad aqui.
        for mask in 0u16..512 {
            let mut i = 0;
            let field = FieldPlan::new(spec, 4096, &cancel)
                .unwrap()
                .sample(&cancel, |_| {
                    let height = if mask & (1 << i) != 0 {
                        None
                    } else {
                        Some(4.0)
                    };
                    i += 1;
                    Ok(height)
                })
                .unwrap();
            let regions = AdmissibleRows::extract(&field, 3.0, 4096, &cancel).unwrap();
            let repeated = AdmissibleRows::extract(&field, 3.0, 4096, &cancel).unwrap();
            assert_eq!(regions.z(), 3.0);
            assert_eq!(regions.dimensions(), [3, 3]);
            assert_eq!(regions.row(3), None);
            assert_eq!(regions.contains(3, 0), None);
            assert_eq!(regions.contains(0, 3), None);
            assert_eq!(regions.run_bounds(3, 0), None);
            let mut count = 0;
            let mut covered = 0;
            for y in 0..3 {
                let row = regions.row(y).unwrap();
                assert_eq!(Some(row), repeated.row(y));
                assert!(row.windows(2).all(|p| p[0].end < p[1].start));
                assert_eq!(regions.run_bounds(y, row.len()), None);
                count += row.len();
                for (j, &Run { start, end }) in row.iter().enumerate() {
                    assert!(start < end && end <= 3);
                    covered += end - start;
                    assert_eq!(
                        regions.run_bounds(y, j),
                        Some([
                            spec.min[0] + start as f64,
                            spec.min[1] + y as f64,
                            spec.min[0] + end as f64,
                            spec.min[1] + (y + 1) as f64,
                        ])
                    );
                    if start > 0 {
                        assert_eq!(regions.contains(start - 1, y), Some(false));
                    }
                    if end < 3 {
                        assert_eq!(regions.contains(end, y), Some(false));
                    }
                }
                for x in 0..3 {
                    let expected = mask & (1 << (y * 3 + x)) != 0;
                    assert_eq!(regions.contains(x, y), Some(expected));
                    assert_eq!(regions.contains(x, y), field.is_admissible(x, y, 3.0));
                }
            }
            assert_eq!(count, regions.run_count());
            assert_eq!(covered, mask.count_ones() as usize);
            // En igualdad de cota, las celdas con contacto tambien se admiten.
            let upper = AdmissibleRows::extract(&field, 4.0, 4096, &cancel).unwrap();
            assert_eq!(upper.run_count(), 3);
            for y in 0..3 {
                assert_eq!(upper.row(y), Some(&[Run { start: 0, end: 3 }][..]));
            }
        }
    }

    #[test]
    fn d6_regions_budget_invalid_level_and_cancellation() {
        use super::super::regions::{AdmissibleRows, Run};

        let cancel = AtomicBool::new(false);
        let field = FieldPlan::new(spec(), 4096, &cancel)
            .unwrap()
            .sample(&cancel, |_| Ok(Some(4.0)))
            .unwrap();
        let base = (field.dimensions()[1] + 1) * std::mem::size_of::<usize>();
        let full = base + field.dimensions()[1] * std::mem::size_of::<Run>();
        let empty = AdmissibleRows::extract(&field, 3.0, base, &cancel).unwrap();
        assert_eq!(empty.run_count(), 0);
        assert_eq!(empty.row(0), Some(&[][..]));
        assert!(AdmissibleRows::extract(&field, 3.0, base - 1, &cancel).is_err());
        assert!(AdmissibleRows::extract(&field, 4.0, full - 1, &cancel).is_err());
        assert!(AdmissibleRows::extract(&field, 4.0, full, &cancel).is_ok());
        for z in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(AdmissibleRows::extract(&field, z, 4096, &cancel).is_err());
        }
        cancel.store(true, Ordering::Relaxed);
        assert!(AdmissibleRows::extract(&field, 4.0, 4096, &cancel).is_err());
    }

    #[test]
    fn d6_topology_matches_four_neighbour_oracle_for_every_mask() {
        use super::super::{
            regions::AdmissibleRows,
            topology::{ExteriorSpec, RegionKind, Topology},
        };
        use std::collections::VecDeque;

        let cancel = AtomicBool::new(false);
        let spec = FieldSpec {
            min: [0.0; 2],
            max: [3.0; 2],
            max_step: 1.0,
            diameter: 0.2,
            allowance: 0.0,
        };
        // Todas las celdas del perimetro estan completamente fuera del bruto
        // con holgura; solo la central no es semilla exterior.
        let exterior = ExteriorSpec {
            min: [1.25; 2],
            max: [1.75; 2],
            clearance: 0.1,
        };
        for mask in 0u16..512 {
            let mut i = 0;
            let field = FieldPlan::new(spec, 4096, &cancel)
                .unwrap()
                .sample(&cancel, |_| {
                    let height = (mask & (1 << i) == 0).then_some(4.0);
                    i += 1;
                    Ok(height)
                })
                .unwrap();
            let rows = AdmissibleRows::extract(&field, 3.0, 4096, &cancel).unwrap();
            let topo = Topology::classify(&rows, exterior, 4096, &cancel).unwrap();
            let again = Topology::classify(&rows, exterior, 4096, &cancel).unwrap();
            assert_eq!(topo.components(), again.components());
            let mut expected = [None; 9];
            let mut sizes = Vec::new();
            // Oraculo BFS por celda independiente de intervalos y union-find.
            for i in 0..9 {
                if mask & (1 << i) == 0 || expected[i].is_some() {
                    continue;
                }
                let id = sizes.len();
                let mut queue = VecDeque::from([i]);
                expected[i] = Some(id);
                let mut count = 0;
                let mut outside = false;
                while let Some(p) = queue.pop_front() {
                    count += 1;
                    outside |= p != 4;
                    let x = p % 3;
                    let y = p / 3;
                    for (dx, dy) in [(-1isize, 0isize), (1, 0), (0, -1), (0, 1)] {
                        let (a, b) = (x as isize + dx, y as isize + dy);
                        if !(0..3).contains(&a) || !(0..3).contains(&b) {
                            continue;
                        }
                        let q = b as usize * 3 + a as usize;
                        if mask & (1 << q) != 0 && expected[q].is_none() {
                            expected[q] = Some(id);
                            queue.push_back(q);
                        }
                    }
                }
                sizes.push((count, outside));
            }
            assert_eq!(topo.components().len(), sizes.len());
            for (p, label) in expected.into_iter().enumerate() {
                assert_eq!(topo.cell_label(p % 3, p / 3), Some(label), "mask={mask}");
                assert_eq!(
                    topo.cell_label(p % 3, p / 3),
                    again.cell_label(p % 3, p / 3)
                );
            }
            for (c, (count, outside)) in topo.components().iter().zip(sizes) {
                assert_eq!(c.cells, count);
                assert_eq!(
                    c.kind,
                    if outside {
                        RegionKind::Exterior
                    } else {
                        RegionKind::Interior
                    }
                );
            }
            assert_eq!(
                topo.components().iter().map(|c| c.runs).sum::<usize>(),
                rows.run_count()
            );
            assert_eq!(topo.cell_label(3, 0), None);
            assert_eq!(topo.cell_label(0, 3), None);
            assert_eq!(topo.run_label(3, 0), None);
            assert_eq!(topo.run_label(0, rows.row(0).unwrap().len()), None);
        }
    }

    #[test]
    fn d6_topology_winding_channel_and_isolated_corner() {
        use super::super::{
            regions::AdmissibleRows,
            topology::{ExteriorSpec, RegionKind, Topology},
        };

        let cancel = AtomicBool::new(false);
        let spec = FieldSpec {
            min: [0.0; 2],
            max: [7.0; 2],
            max_step: 1.0,
            diameter: 0.2,
            allowance: 0.0,
        };
        let open = [
            "0001000", "0001000", "0111000", "0100000", "0111000", "0000100", "0000000",
        ];
        let mut i = 0;
        let field = FieldPlan::new(spec, 4096, &cancel)
            .unwrap()
            .sample(&cancel, |_| {
                let height = (open[i / 7].as_bytes()[i % 7] == b'0').then_some(4.0);
                i += 1;
                Ok(height)
            })
            .unwrap();
        let rows = AdmissibleRows::extract(&field, 3.0, 4096, &cancel).unwrap();
        let outside = ExteriorSpec {
            min: [1.25; 2],
            max: [5.75; 2],
            clearance: 0.1,
        };
        let topology = Topology::classify(&rows, outside, 4096, &cancel).unwrap();
        assert_eq!(topology.components().len(), 2);
        assert_eq!(topology.cell_kind(3, 4), Some(Some(RegionKind::Exterior)));
        assert_eq!(topology.cell_kind(4, 5), Some(Some(RegionKind::Interior)));
        assert_eq!(topology.cell_kind(4, 4), Some(None));
        assert_eq!(topology.components()[0].cells, 9);
        assert_eq!(topology.components()[1].cells, 1);
        assert!(Topology::classify(&rows, outside, 0, &cancel).is_err());
        assert!(
            Topology::classify(
                &rows,
                ExteriorSpec {
                    clearance: 0.0,
                    ..outside
                },
                4096,
                &cancel
            )
            .is_err()
        );
        assert!(
            Topology::classify(
                &rows,
                ExteriorSpec {
                    min: [0.0; 2],
                    ..outside
                },
                4096,
                &cancel
            )
            .is_err()
        );
        cancel.store(true, Ordering::Relaxed);
        assert!(Topology::classify(&rows, outside, 4096, &cancel).is_err());
    }

    #[test]
    fn cancellation_does_not_publish_partial_field() {
        let cancel = AtomicBool::new(false);
        let plan = FieldPlan::new(spec(), 4096, &cancel).unwrap();
        let mut calls = 0;
        let result = plan.sample(&cancel, |_| {
            calls += 1;
            cancel.store(true, Ordering::Relaxed);
            Ok(None)
        });
        assert!(result.is_err());
        assert_eq!(calls, 1);
        assert!(FieldPlan::new(spec(), 4096, &cancel).is_err());
    }
}
