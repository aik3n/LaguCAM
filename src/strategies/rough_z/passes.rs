//! Fase 2: intervalos certificados de pasada y topologia candidata XY.
//! No es una trayectoria ni acredita entradas, carga o cobertura.

use super::{CenterClass, Level, LevelGeometry, Rect, check_cancel};
use std::sync::atomic::AtomicBool;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PassAxis {
    X,
    Y,
}

impl PassAxis {
    fn index(self) -> usize {
        match self {
            Self::X => 0,
            Self::Y => 1,
        }
    }

    pub fn point(self, along: f64, across: f64) -> [f64; 2] {
        match self {
            Self::X => [along, across],
            Self::Y => [across, along],
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct PassParameters {
    pub axis: PassAxis,
    pub max_step_percent: f64,
    /// Longitud maxima de una hoja rechazada por la envolvente.
    /// No es una tolerancia de colision ni una resolucion de material.
    pub boundary_resolution_mm: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct PassLimits {
    pub max_rows: usize,
    pub max_queries: usize,
    pub max_edges: usize,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PassInterval {
    pub along_mm: [f64; 2],
    /// Si es falso, toda la pasada esta libre de material inicial.
    /// Si es verdadero, solo existe presencia potencial en alguna envolvente.
    pub possible_cut: bool,
}

#[derive(Debug, PartialEq)]
pub struct PassRow {
    pub across_mm: f64,
    pub intervals: Vec<PassInterval>,
    /// Tramos no certificados; no se clasifican como inaccesibles fisicos.
    /// Se conservan las hojas individuales, sin fusionar sus rechazos.
    pub uncertified: Vec<[f64; 2]>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PassEdge {
    /// Identificadores [fila, intervalo] en filas adyacentes.
    pub from: [usize; 2],
    pub to: [usize; 2],
    pub overlap_mm: [f64; 2],
}

#[derive(Debug, PartialEq)]
pub struct PassGraph {
    pub axis: PassAxis,
    pub pitch_mm: Option<f64>,
    pub rows: Vec<PassRow>,
    /// Solo candidatos topologicos. No autorizan un desplazamiento.
    pub edges: Vec<PassEdge>,
    pub queries: usize,
}

pub(super) fn segment_envelope(a: [f64; 2], b: [f64; 2]) -> Result<([f64; 2], f64), String> {
    if !a.into_iter().chain(b).all(f64::is_finite) {
        return Err("Extremo de segmento no finito".into());
    }
    let p: [f64; 2] = std::array::from_fn(|i| a[i] + (b[i] - a[i]) * 0.5);
    let distance = |q: [f64; 2]| (q[0] - p[0]).hypot(q[1] - p[1]);
    let extra = distance(a).max(distance(b)).next_up();
    if !p.into_iter().all(f64::is_finite) || !extra.is_finite() {
        return Err("Envolvente de segmento fuera de rango".into());
    }
    Ok((p, extra))
}

pub(super) fn scan_bounds(level: &Level<'_>) -> Result<Option<Rect>, String> {
    let Some(material) =
        Rect::of(level.inputs.stock).intersection(Rect::of(level.inputs.operation))
    else {
        return Ok(None);
    };
    let w = Rect::area(level.inputs.workspace);
    let r = level.radius;
    // Caja candidata: centros que podrian alcanzar material del area.
    // El margen numerico y la geometria se comprueban en cada consulta.
    let bounds = Rect {
        min: std::array::from_fn(|i| (material.min[i] - r).max(w.min[i] + r)),
        max: std::array::from_fn(|i| (material.max[i] + r).min(w.max[i] - r)),
    };
    if !(0..2).all(|i| {
        bounds.min[i].is_finite()
            && bounds.max[i].is_finite()
            && (bounds.max[i] - bounds.min[i]).is_finite()
    }) {
        return Err("Caja de pasadas fuera de rango".into());
    }
    Ok((0..2)
        .all(|i| bounds.max[i] > bounds.min[i])
        .then_some(bounds))
}

impl LevelGeometry<'_> {
    /// Una sola prueba conservadora para el segmento completo. Un rechazo
    /// no prueba una colision real: una subdivision puede certificarlo.
    pub fn classify_segment_envelope(
        &mut self,
        a: [f64; 2],
        b: [f64; 2],
        cancel: &AtomicBool,
    ) -> Result<CenterClass, String> {
        if let Some(section) = &self.planar {
            return section.classify(a, b, 0.0, self.level.inputs.radial_reserve_mm, cancel);
        }
        let (p, extra) = segment_envelope(a, b)?;
        self.classify_region(p, extra, cancel)
    }

    pub fn build_pass_graph(
        &mut self,
        params: PassParameters,
        limits: PassLimits,
        cancel: &AtomicBool,
    ) -> Result<PassGraph, String> {
        let bounds = scan_bounds(&self.level)?;
        if let Some(section) = &self.planar {
            return section.oriented_graph(self.level.inputs, bounds, params, limits, cancel);
        }
        build_graph(bounds, self.level.radius, params, limits, cancel, |a, b| {
            self.classify_segment_envelope(a, b, cancel)
        })
    }

    /// Grafo del nivel ejecutable: subdividir tambien las envolventes que
    /// intersecten columnas iniciales por encima de cut_top. Mantener el
    /// grafo puramente geometrico disponible para sus pruebas aisladas.
    pub(super) fn build_axial_pass_graph(
        &mut self,
        params: PassParameters,
        limits: PassLimits,
        cut_top: f64,
        cancel: &AtomicBool,
    ) -> Result<PassGraph, String> {
        let (z, top, radius) = self.access_context(cancel)?;
        if !cut_top.is_finite() || cut_top < z {
            return Err("Cota axial de pasadas invalida".into());
        }
        // Si todo el material inicial cumple el limite, conservar exactamente
        // el grafo y la secuencia de consultas anteriores.
        if cut_top >= top {
            return self.build_pass_graph(params, limits, cancel);
        }
        if self.planar.is_some() {
            return Err("Plan 2D: altura inicial excede paso axial".into());
        }
        let bounds = scan_bounds(&self.level)?;
        build_graph_filtered(bounds, radius, params, limits, cancel, |a, b| {
            let (p, extra) = segment_envelope(a, b)?;
            let class = self.classify_region(p, extra, cancel)?;
            axial_class(&self.level, p, extra, class, cut_top, cancel)
        })
    }
}

// None rechaza la envolvente por limite axial, sin cambiar la clasificacion
// geometrica ni afirmar que toda la hoja sea fisicamente inaccesible.
fn axial_class(
    level: &Level<'_>,
    p: [f64; 2],
    extra: f64,
    class: CenterClass,
    cut_top: f64,
    cancel: &AtomicBool,
) -> Result<Option<CenterClass>, String> {
    if matches!(class, CenterClass::PossibleCut | CenterClass::Transit)
        && !level.axial_clear_region(p, extra, cut_top, cancel)?
    {
        Ok(None)
    } else {
        Ok(Some(class))
    }
}

fn push<T>(v: &mut Vec<T>, value: T) -> Result<(), String> {
    v.try_reserve(1)
        .map_err(|_| "Memoria insuficiente para grafo de pasadas".to_string())?;
    v.push(value);
    Ok(())
}

fn accept(row: &mut PassRow, along_mm: [f64; 2], possible_cut: bool) -> Result<(), String> {
    if let Some(last) = row.intervals.last_mut() {
        // Los extremos compartidos proceden de la misma subdivision.
        // No cerrar huecos mediante epsilon ni extrapolacion.
        if last.along_mm[1] == along_mm[0] {
            last.along_mm[1] = along_mm[1];
            last.possible_cut |= possible_cut;
            return Ok(());
        }
    }
    push(
        &mut row.intervals,
        PassInterval {
            along_mm,
            possible_cut,
        },
    )
}

// DFS iterativo en orden creciente; el numero de consultas acota las hojas.
fn scan_row(
    row: &mut PassRow,
    range: [f64; 2],
    params: PassParameters,
    limits: PassLimits,
    queries: &mut usize,
    cancel: &AtomicBool,
    classify: &mut impl FnMut([f64; 2], [f64; 2]) -> Result<Option<CenterClass>, String>,
) -> Result<(), String> {
    let mut pending = Vec::new();
    push(&mut pending, range)?;
    while let Some([lo, hi]) = pending.pop() {
        check_cancel(cancel)?;
        if *queries >= limits.max_queries {
            return Err("Presupuesto de consultas de pasadas agotado".into());
        }
        *queries += 1;
        let a = params.axis.point(lo, row.across_mm);
        let b = params.axis.point(hi, row.across_mm);
        match classify(a, b)? {
            Some(CenterClass::PossibleCut) => accept(row, [lo, hi], true)?,
            Some(CenterClass::Transit) => accept(row, [lo, hi], false)?,
            _ if hi - lo <= params.boundary_resolution_mm => {
                push(&mut row.uncertified, [lo, hi])?;
            }
            _ => {
                let mid = lo + (hi - lo) * 0.5;
                if !(lo < mid && mid < hi) {
                    return Err("Resolucion de pasada no representable".into());
                }
                push(&mut pending, [mid, hi])?;
                push(&mut pending, [lo, mid])?;
            }
        }
    }
    Ok(())
}

pub(super) fn build_edges(
    rows: &[PassRow],
    limits: PassLimits,
    cancel: &AtomicBool,
) -> Result<Vec<PassEdge>, String> {
    let mut edges = Vec::new();
    // Interseccion lineal de listas ordenadas y disjuntas, no producto cartesiano.
    for (row, pair) in rows.windows(2).enumerate() {
        check_cancel(cancel)?;
        let (a, b) = (&pair[0].intervals, &pair[1].intervals);
        let (mut i, mut j) = (0, 0);
        while i < a.len() && j < b.len() {
            check_cancel(cancel)?;
            let x = a[i].along_mm;
            let y = b[j].along_mm;
            let overlap = [x[0].max(y[0]), x[1].min(y[1])];
            if overlap[0] < overlap[1] {
                if edges.len() >= limits.max_edges {
                    return Err("Presupuesto de aristas de pasadas agotado".into());
                }
                push(
                    &mut edges,
                    PassEdge {
                        from: [row, i],
                        to: [row + 1, j],
                        overlap_mm: overlap,
                    },
                )?;
            }
            if x[1] <= y[1] {
                i += 1;
            } else {
                j += 1;
            }
        }
    }
    Ok(edges)
}

fn build_graph(
    bounds: Option<Rect>,
    radius: f64,
    params: PassParameters,
    limits: PassLimits,
    cancel: &AtomicBool,
    mut classify: impl FnMut([f64; 2], [f64; 2]) -> Result<CenterClass, String>,
) -> Result<PassGraph, String> {
    build_graph_filtered(bounds, radius, params, limits, cancel, |a, b| {
        classify(a, b).map(Some)
    })
}

fn build_graph_filtered(
    bounds: Option<Rect>,
    radius: f64,
    params: PassParameters,
    limits: PassLimits,
    cancel: &AtomicBool,
    mut classify: impl FnMut([f64; 2], [f64; 2]) -> Result<Option<CenterClass>, String>,
) -> Result<PassGraph, String> {
    check_cancel(cancel)?;
    if !params.max_step_percent.is_finite()
        || params.max_step_percent <= 0.0
        || params.max_step_percent > 100.0
        || !params.boundary_resolution_mm.is_finite()
        || params.boundary_resolution_mm <= 0.0
        || limits.max_rows == 0
        || limits.max_queries == 0
    {
        return Err("Parametros o presupuesto de pasadas invalidos".into());
    }
    let max_pitch = 2.0 * radius * (params.max_step_percent / 100.0);
    if !max_pitch.is_finite() || max_pitch <= 0.0 {
        return Err("Paso lateral fuera de rango".into());
    }
    let mut graph = PassGraph {
        axis: params.axis,
        pitch_mm: None,
        rows: Vec::new(),
        edges: Vec::new(),
        queries: 0,
    };
    let Some(bounds) = bounds else {
        return Ok(graph);
    };
    let along = params.axis.index();
    let across = 1 - along;
    let lo = bounds.min[across];
    let hi = bounds.max[across];
    let width = hi - lo;
    let count = (width / max_pitch).ceil().max(1.0);
    if !count.is_finite() || count >= usize::MAX as f64 || count > limits.max_rows as f64 {
        return Err("Presupuesto de filas de pasadas agotado".into());
    }
    let count = count as usize;
    let pitch = width / count as f64;
    if !pitch.is_finite() || pitch <= 0.0 || pitch > max_pitch.next_up() {
        return Err("Paso efectivo de pasadas no representable".into());
    }
    // La cota de filas es previa a cualquier reserva; tampoco se puede
    // construir mas filas que consultas disponibles (al menos una por fila).
    if count > limits.max_queries {
        return Err("Presupuesto de consultas insuficiente para las filas".into());
    }
    graph.pitch_mm = Some(pitch);
    graph
        .rows
        .try_reserve_exact(count)
        .map_err(|_| "Memoria insuficiente para filas de pasadas".to_string())?;
    let mut previous = lo;
    for i in 0..count {
        check_cancel(cancel)?;
        let position = lo + pitch * (i as f64 + 0.5);
        // No aceptar separaciones mayores por perdida de precision en
        // coordenadas absolutas; tolerar solo redondeo a escala del paso.
        let rounding = 64.0 * f64::EPSILON * max_pitch;
        let allowed_gap = if i == 0 { max_pitch * 0.5 } else { max_pitch };
        if !(previous < position && position < hi)
            || position - previous > allowed_gap + rounding
            || (i == count - 1 && hi - position > max_pitch * 0.5 + rounding)
        {
            return Err("Coordenadas de filas no representables".into());
        }
        previous = position;
        let mut row = PassRow {
            across_mm: position,
            intervals: Vec::new(),
            uncertified: Vec::new(),
        };
        scan_row(
            &mut row,
            [bounds.min[along], bounds.max[along]],
            params,
            limits,
            &mut graph.queries,
            cancel,
            &mut classify,
        )?;
        graph.rows.push(row);
    }
    graph.edges = build_edges(&graph.rows, limits, cancel)?;
    check_cancel(cancel)?;
    Ok(graph)
}

#[cfg(test)]
mod tests {
    use super::super::{LevelInputs, MaterialInput};
    use super::*;
    use cam_libre_visor::cam_geometry::tool_profile::CutterGeometry;
    use cam_libre_visor::cam_inputs::{AreaXY, Bounds};
    use std::sync::atomic::Ordering;

    fn bounds(min: [f64; 3], max: [f64; 3]) -> Bounds {
        Bounds { min, max }
    }

    fn inputs() -> LevelInputs<'static> {
        let stock = bounds([0.0; 3], [20.0, 20.0, 10.0]);
        LevelInputs {
            stock,
            operation: stock,
            workspace: AreaXY {
                x_min: -5.0,
                x_max: 25.0,
                y_min: -5.0,
                y_max: 25.0,
            },
            obstacles: &[],
            cutter: CutterGeometry::Flat {
                diameter_model: 2.0,
            },
            allowance_mm: 0.0,
            radial_reserve_mm: 0.0,
            z_mm: 4.0,
            material: MaterialInput::Original,
        }
    }

    fn params(axis: PassAxis) -> PassParameters {
        PassParameters {
            axis,
            max_step_percent: 50.0,
            boundary_resolution_mm: 0.025,
        }
    }

    fn limits() -> PassLimits {
        PassLimits {
            max_rows: 100,
            max_queries: 100_000,
            max_edges: 10_000,
        }
    }

    // Oraculo analitico de caja superior, usando la misma politica de proteccion
    // y material de Level. No requiere abrir archivos ni un solver simulado.
    fn graph(input: LevelInputs<'_>, model: Option<Rect>, axis: PassAxis) -> PassGraph {
        let cancel = AtomicBool::new(false);
        let level = Level::new(input, &cancel).unwrap();
        build_graph(
            scan_bounds(&level).unwrap(),
            level.radius,
            params(axis),
            limits(),
            &cancel,
            |a, b| {
                let (p, extra) = segment_envelope(a, b)?;
                level.classify(p, extra, &cancel, |q| {
                    let CutterGeometry::Flat { diameter_model } = q.cutter else {
                        panic!("Planificacion no plana");
                    };
                    let radius = diameter_model * 0.5 + q.allowance_model;
                    Ok(model
                        .filter(|m| m.touches([q.x_model, q.y_model], radius))
                        .map(|_| 8.0 + q.allowance_model))
                })
            },
        )
        .unwrap()
    }

    #[test]
    fn rough_z_passes_simple_stock_and_transposed_axes() {
        let x = graph(inputs(), None, PassAxis::X);
        let y = graph(inputs(), None, PassAxis::Y);
        assert_eq!(x.pitch_mm, Some(1.0));
        assert_eq!(x.rows.len(), 22);
        assert_eq!(x.rows, y.rows);
        assert_eq!(x.edges, y.edges);
        assert_eq!(x.edges.len(), 21);
        for row in &x.rows {
            assert!(row.uncertified.is_empty());
            assert_eq!(row.intervals.len(), 1);
            assert_eq!(row.intervals[0].along_mm, [-1.0, 21.0]);
            assert!(row.intervals[0].possible_cut);
        }
        assert_eq!(PassAxis::Y.point(3.0, 7.0), [7.0, 3.0]);
    }

    #[test]
    fn rough_z_passes_lab_simple_stock_lattice() {
        // Caso 09 del HTML: bruto [0,100] x [0,66], D=6, paso 40 %,
        // espacio de trabajo con 18 mm exteriores y sin modelo/obstaculos.
        let stock = bounds([0.0; 3], [100.0, 66.0, 10.0]);
        let input = LevelInputs {
            stock,
            operation: stock,
            workspace: AreaXY {
                x_min: -18.0,
                x_max: 118.0,
                y_min: -18.0,
                y_max: 84.0,
            },
            cutter: CutterGeometry::Flat {
                diameter_model: 6.0,
            },
            ..inputs()
        };
        let cancel = AtomicBool::new(false);
        let level = Level::new(input, &cancel).unwrap();
        let g = build_graph(
            scan_bounds(&level).unwrap(),
            level.radius,
            PassParameters {
                max_step_percent: 40.0,
                ..params(PassAxis::X)
            },
            limits(),
            &cancel,
            |a, b| {
                let (p, extra) = segment_envelope(a, b)?;
                level.classify(p, extra, &cancel, |_| Ok(None))
            },
        )
        .unwrap();
        assert_eq!(g.rows.len(), 30);
        assert_eq!(g.pitch_mm, Some(2.4));
        assert_eq!(g.edges.len(), 29);
        assert!(g.rows.iter().all(|row| row.uncertified.is_empty()
            && row.intervals.len() == 1
            && row.intervals[0].possible_cut));
    }

    #[test]
    fn rough_z_passes_island_split_merge_and_no_unsafe_bridge() {
        let island = Rect {
            min: [7.0, 7.0],
            max: [13.0, 13.0],
        };
        let g = graph(inputs(), Some(island), PassAxis::X);
        assert_eq!(g, graph(inputs(), Some(island), PassAxis::X));
        let middle = g.rows.iter().find(|r| r.across_mm == 9.5).unwrap();
        assert_eq!(middle.intervals.len(), 2);
        assert!(middle.intervals[0].along_mm[1] < 6.0);
        assert!(middle.intervals[1].along_mm[0] > 14.0);
        assert!(!middle.uncertified.is_empty());
        for row in &g.rows {
            for i in &row.intervals {
                // Distancia exacta segmento-rectangulo para pasadas X.
                let dx = (island.min[0] - i.along_mm[1])
                    .max(i.along_mm[0] - island.max[0])
                    .max(0.0);
                let dy = (island.min[1] - row.across_mm)
                    .max(row.across_mm - island.max[1])
                    .max(0.0);
                assert!(dx.hypot(dy) > 1.0);
            }
            assert!(row.uncertified.iter().all(|s| s[1] - s[0] <= 0.025));
        }
        assert!(g.edges.iter().any(|e| {
            g.edges
                .iter()
                .any(|other| e.from == other.from && e.to != other.to)
        }));
        assert!(g.edges.iter().any(|e| {
            g.edges
                .iter()
                .any(|other| e.to == other.to && e.from != other.from)
        }));
        for edge in &g.edges {
            assert_eq!(edge.from[0] + 1, edge.to[0]);
            assert!(edge.overlap_mm[0] < edge.overlap_mm[1]);
        }
        let y = graph(inputs(), Some(island), PassAxis::Y);
        assert_eq!(g.rows, y.rows);
        assert_eq!(g.edges, y.edges);
    }

    #[test]
    fn rough_z_passes_suspended_obstacle_and_protected_operation_material() {
        let obstacles = [bounds([7.0, 7.0, 6.0], [13.0, 13.0, 8.0])];
        let g = graph(
            LevelInputs {
                obstacles: &obstacles,
                operation: bounds([0.0; 3], [16.0, 20.0, 10.0]),
                ..inputs()
            },
            None,
            PassAxis::X,
        );
        let middle = g.rows.iter().find(|r| r.across_mm == 9.5).unwrap();
        assert_eq!(middle.intervals.len(), 2);
        assert!(middle.intervals[0].along_mm[1] < 6.0);
        assert!(middle.intervals[1].along_mm[0] > 14.0);
        for row in &g.rows {
            for interval in &row.intervals {
                let dx = (16.0 - interval.along_mm[1]).max(0.0);
                let dy = (0.0 - row.across_mm).max(row.across_mm - 20.0).max(0.0);
                assert!(dx.hypot(dy) > 1.0);
            }
        }
    }

    #[test]
    fn rough_z_passes_irregular_material_and_transit() {
        let heights = [0.0, 8.0, 0.0, 0.0];
        let g = graph(
            LevelInputs {
                material: MaterialInput::UpperHeightCells {
                    cells: [2, 2],
                    upper_z: &heights,
                },
                ..inputs()
            },
            None,
            PassAxis::X,
        );
        let empty = g.rows.iter().find(|r| r.across_mm == 17.5).unwrap();
        assert_eq!(empty.intervals.len(), 1);
        assert!(!empty.intervals[0].possible_cut);
        let occupied = g.rows.iter().find(|r| r.across_mm == 5.5).unwrap();
        assert!(occupied.intervals.iter().any(|i| i.possible_cut));
    }

    // Bruto irregular: una celda alta y tres celdas admisibles. La
    // clasificacion usa Level real y su prueba axial, sin simular alturas.
    fn axial_graph(input: LevelInputs<'_>, axis: PassAxis, cut_top: f64) -> PassGraph {
        let cancel = AtomicBool::new(false);
        let level = Level::new(input, &cancel).unwrap();
        build_graph_filtered(
            scan_bounds(&level).unwrap(),
            level.radius,
            params(axis),
            limits(),
            &cancel,
            |a, b| {
                let (p, extra) = segment_envelope(a, b)?;
                let class = level.classify(p, extra, &cancel, |_| Ok(None))?;
                axial_class(&level, p, extra, class, cut_top, &cancel)
            },
        )
        .unwrap()
    }

    #[test]
    fn rough_z_passes_axial_clips_partial_rows_in_both_axes() {
        let heights = [6.0, 5.0, 5.0, 5.0];
        let input = LevelInputs {
            material: MaterialInput::UpperHeightCells {
                cells: [2, 2],
                upper_z: &heights,
            },
            ..inputs()
        };
        for axis in [PassAxis::X, PassAxis::Y] {
            let ordinary = graph(input, None, axis);
            let limited = axial_graph(input, axis, 5.0);
            let original_row = ordinary.rows.iter().find(|r| r.across_mm == 5.5).unwrap();
            assert_eq!(original_row.intervals.len(), 1);
            let row = limited.rows.iter().find(|r| r.across_mm == 5.5).unwrap();
            assert_eq!(row.intervals.len(), 1);
            assert!(row.intervals[0].possible_cut);
            assert!(row.intervals[0].along_mm[0] > 11.0);
            assert!(row.intervals[0].along_mm[0] < 11.1);
            assert_eq!(row.intervals[0].along_mm[1], 21.0);
            assert!(!row.uncertified.is_empty());
            let clear_row = limited.rows.iter().find(|r| r.across_mm == 17.5).unwrap();
            assert_eq!(clear_row.intervals.len(), 1);
            assert_eq!(clear_row.intervals[0].along_mm, [-1.0, 21.0]);
            // Comprobar todos los intervalos (incluidas las uniones de hojas)
            // contra la distancia analitica al rectangulo alto.
            let high = Rect {
                min: [0.0, 0.0],
                max: [10.0, 10.0],
            };
            for row in &limited.rows {
                for interval in &row.intervals {
                    let a = axis.point(interval.along_mm[0], row.across_mm);
                    let b = axis.point(interval.along_mm[1], row.across_mm);
                    let nearest =
                        std::array::from_fn(|i| 5.0_f64.clamp(a[i].min(b[i]), a[i].max(b[i])));
                    assert!(!high.touches(nearest, 1.0));
                }
            }
            assert_eq!(axial_graph(input, axis, 6.0), ordinary);
        }
    }

    #[test]
    fn rough_z_passes_axial_blocks_all_high_stock_but_preserves_air() {
        let limited = axial_graph(inputs(), PassAxis::X, 5.0);
        assert!(
            limited
                .rows
                .iter()
                .all(|r| r.intervals.iter().all(|i| !i.possible_cut))
        );
        assert!(limited.rows.iter().any(|r| !r.uncertified.is_empty()));
        assert_eq!(
            axial_graph(inputs(), PassAxis::X, 10.0),
            graph(inputs(), None, PassAxis::X)
        );
    }

    #[test]
    fn rough_z_passes_gap_not_bridged_by_free_endpoints() {
        let cancel = AtomicBool::new(false);
        let g = build_graph(
            Some(Rect {
                min: [0.0, 0.0],
                max: [10.0, 1.0],
            }),
            1.0,
            params(PassAxis::X),
            limits(),
            &cancel,
            |a, b| {
                if a[0] <= 5.05 && b[0] >= 4.95 {
                    Ok(CenterClass::ProtectedModel)
                } else {
                    Ok(CenterClass::PossibleCut)
                }
            },
        )
        .unwrap();
        let r = &g.rows[0];
        assert_eq!(r.intervals.len(), 2);
        assert!(r.intervals[0].along_mm[1] < 4.95);
        assert!(r.intervals[1].along_mm[0] > 5.05);
        let mut pieces: Vec<_> = r.intervals.iter().map(|i| i.along_mm).collect();
        pieces.extend_from_slice(&r.uncertified);
        pieces.sort_by(|a, b| a[0].total_cmp(&b[0]));
        assert_eq!(pieces.first().unwrap()[0], 0.0);
        assert_eq!(pieces.last().unwrap()[1], 10.0);
        assert!(pieces.windows(2).all(|p| p[0][1] == p[1][0]));
    }

    #[test]
    fn rough_z_passes_limits_cancel_and_invalid_inputs() {
        let cancel = AtomicBool::new(false);
        let b = Some(Rect {
            min: [0.0, 0.0],
            max: [10.0, 3.0],
        });
        let p = params(PassAxis::X);
        for l in [
            PassLimits {
                max_rows: 1,
                ..limits()
            },
            PassLimits {
                max_queries: 1,
                ..limits()
            },
            PassLimits {
                max_edges: 0,
                ..limits()
            },
        ] {
            assert!(build_graph(b, 1.0, p, l, &cancel, |_, _| Ok(CenterClass::Transit)).is_err());
        }
        assert!(
            build_graph(
                b,
                1.0,
                PassParameters {
                    max_step_percent: f64::NAN,
                    ..p
                },
                limits(),
                &cancel,
                |_, _| panic!("parametros invalidos")
            )
            .is_err()
        );
        assert!(
            build_graph(b, 1.0, p, limits(), &cancel, |_, _| {
                cancel.store(true, Ordering::Relaxed);
                Ok(CenterClass::Transit)
            })
            .is_err()
        );
        assert!(segment_envelope([f64::NAN, 0.0], [0.0; 2]).is_err());
    }
}
