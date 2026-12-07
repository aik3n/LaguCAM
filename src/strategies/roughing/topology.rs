//! Componentes conexas del espacio admisible de un nivel, no trayectorias.
//! Conexion por arista de longitud positiva; las esquinas no conectan.
use super::regions::AdmissibleRows;
use std::sync::atomic::{AtomicBool, Ordering};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum RegionKind {
    Exterior,
    Interior,
}

/// Bruto XY y distancia exigida entre el centro de la fresa y el bruto
/// para sembrar una entrada exterior (radio nominal + holgura).
#[derive(Clone, Copy, Debug)]
pub(super) struct ExteriorSpec {
    pub(super) min: [f64; 2],
    pub(super) max: [f64; 2],
    pub(super) clearance: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Component {
    pub(super) kind: RegionKind,
    pub(super) cells: usize,
    pub(super) runs: usize,
}

#[derive(Debug)]
pub(super) struct Topology<'r, 'f> {
    rows: &'r AdmissibleRows<'f>,
    labels: Vec<usize>,
    components: Vec<Component>,
}

#[derive(Clone, Copy)]
struct Node {
    parent: usize,
    size: usize,
    exterior: bool,
    label: Option<usize>,
}

fn check_cancelled(cancelled: &AtomicBool) -> Result<(), String> {
    if cancelled.load(Ordering::Relaxed) {
        Err("Calculo cancelado".into())
    } else {
        Ok(())
    }
}

fn root(nodes: &mut [Node], mut i: usize) -> usize {
    while nodes[i].parent != i {
        let parent = nodes[i].parent;
        let grandparent = nodes[parent].parent;
        nodes[i].parent = grandparent;
        i = grandparent;
    }
    i
}

fn union(nodes: &mut [Node], a: usize, b: usize) {
    let (mut a, mut b) = (root(nodes, a), root(nodes, b));
    if a == b {
        return;
    }
    if nodes[a].size < nodes[b].size || (nodes[a].size == nodes[b].size && a > b) {
        std::mem::swap(&mut a, &mut b);
    }
    nodes[b].parent = a;
    let size = nodes[b].size;
    let exterior = nodes[b].exterior;
    nodes[a].size += size;
    nodes[a].exterior |= exterior;
}

impl ExteriorSpec {
    fn validate(self) -> Result<(), String> {
        if self
            .min
            .iter()
            .zip(self.max)
            .any(|(&a, b)| !a.is_finite() || !b.is_finite() || a >= b || !(b - a).is_finite())
            || !self.clearance.is_finite()
            || self.clearance <= 0.0
        {
            return Err("Bruto o distancia de entrada exterior invalidos".into());
        }
        Ok(())
    }

    // Distancia minima de la celda cerrada al rectangulo del bruto.
    // Redondear conservadoramente: no sembrar por una tangencia numerica.
    fn seeds(self, cell: [f64; 4]) -> bool {
        let dx = (self.min[0] - cell[2]).max(cell[0] - self.max[0]);
        let dy = (self.min[1] - cell[3]).max(cell[1] - self.max[1]);
        let distance = dx.next_down().max(0.0).hypot(dy.next_down().max(0.0));
        distance.is_finite() && distance.next_down() >= self.clearance
    }
}

fn bytes(nodes: usize, labels: usize, components: usize) -> Option<usize> {
    nodes
        .checked_mul(std::mem::size_of::<Node>())?
        .checked_add(labels.checked_mul(std::mem::size_of::<usize>())?)?
        .checked_add(components.checked_mul(std::mem::size_of::<Component>())?)
}

impl<'r, 'f> Topology<'r, 'f> {
    /// Presupuesto adicional de payload; no incluye el campo ni sus intervalos.
    /// Interior significa sin semilla exterior en el dominio conservador dado,
    /// no inaccesibilidad fisica definitiva ni imposibilidad de entrada vertical.
    pub(super) fn classify(
        rows: &'r AdmissibleRows<'f>,
        exterior: ExteriorSpec,
        budget: usize,
        cancelled: &AtomicBool,
    ) -> Result<Self, String> {
        check_cancelled(cancelled)?;
        exterior.validate()?;
        let [nx, ny] = rows.dimensions();
        let lower = rows.cell_bounds(0, 0).ok_or("Dominio sin celdas")?;
        let upper = rows
            .cell_bounds(nx - 1, ny - 1)
            .ok_or("Dominio sin celdas")?;
        // Exigir una banda completa exterior en los cuatro lados del dominio.
        // No confundir una rejilla recortada con una cavidad cerrada.
        if (exterior.min[0] - lower[2]).next_down() < exterior.clearance
            || (exterior.min[1] - lower[3]).next_down() < exterior.clearance
            || (upper[0] - exterior.max[0]).next_down() < exterior.clearance
            || (upper[1] - exterior.max[1]).next_down() < exterior.clearance
        {
            return Err("Dominio sin banda exterior suficiente".into());
        }
        let n = rows.run_count();
        let budget = budget.min(isize::MAX as usize);
        if bytes(n, n, n).is_none_or(|b| b > budget) {
            return Err("Presupuesto insuficiente para topologia".into());
        }
        let mut nodes = Vec::new();
        let mut labels = Vec::new();
        let mut components: Vec<Component> = Vec::new();
        nodes.try_reserve_exact(n).map_err(|e| e.to_string())?;
        labels.try_reserve_exact(n).map_err(|e| e.to_string())?;
        components.try_reserve_exact(n).map_err(|e| e.to_string())?;
        if bytes(nodes.capacity(), labels.capacity(), components.capacity())
            .is_none_or(|b| b > budget)
        {
            return Err("Presupuesto de topologia excedido".into());
        }
        for y in 0..ny {
            check_cancelled(cancelled)?;
            for run in rows.row(y).ok_or("Fila invalida")? {
                check_cancelled(cancelled)?;
                let left = rows.cell_bounds(run.start, y).ok_or("Celda invalida")?;
                let right = rows.cell_bounds(run.end - 1, y).ok_or("Celda invalida")?;
                // A y fijo, la distancia minima al bruto es maxima en uno de
                // los extremos X del intervalo; basta probar esas dos celdas.
                nodes.push(Node {
                    parent: nodes.len(),
                    size: 1,
                    exterior: exterior.seeds(left) || exterior.seeds(right),
                    label: None,
                });
            }
        }
        // Barrido de dos listas ordenadas; un intervalo puede enlazar varios
        // de la fila siguiente. Solapamiento estricto de indices X.
        for y in 1..ny {
            check_cancelled(cancelled)?;
            let a = rows.row(y - 1).ok_or("Fila invalida")?;
            let b = rows.row(y).ok_or("Fila invalida")?;
            let ai = rows.row_start(y - 1).ok_or("Fila invalida")?;
            let bi = rows.row_start(y).ok_or("Fila invalida")?;
            let (mut i, mut j) = (0, 0);
            while i < a.len() && j < b.len() {
                check_cancelled(cancelled)?;
                if a[i].start < b[j].end && b[j].start < a[i].end {
                    union(&mut nodes, ai + i, bi + j);
                }
                match a[i].end.cmp(&b[j].end) {
                    std::cmp::Ordering::Less => i += 1,
                    std::cmp::Ordering::Greater => j += 1,
                    std::cmp::Ordering::Equal => {
                        i += 1;
                        j += 1;
                    }
                }
            }
        }
        // Etiquetas compactas y estables: orden de primera aparicion Y/X,
        // independiente de las raices elegidas por union-find.
        for y in 0..ny {
            check_cancelled(cancelled)?;
            let start = rows.row_start(y).ok_or("Fila invalida")?;
            for (i, run) in rows.row(y).ok_or("Fila invalida")?.iter().enumerate() {
                check_cancelled(cancelled)?;
                let r = root(&mut nodes, start + i);
                let label = match nodes[r].label {
                    Some(label) => label,
                    None => {
                        let label = components.len();
                        nodes[r].label = Some(label);
                        components.push(Component {
                            kind: if nodes[r].exterior {
                                RegionKind::Exterior
                            } else {
                                RegionKind::Interior
                            },
                            cells: 0,
                            runs: 0,
                        });
                        label
                    }
                };
                labels.push(label);
                let c = &mut components[label];
                c.cells = c
                    .cells
                    .checked_add(run.end - run.start)
                    .ok_or("Recuento fuera de rango")?;
                c.runs += 1;
            }
        }
        check_cancelled(cancelled)?;
        Ok(Self {
            rows,
            labels,
            components,
        })
    }

    pub(super) fn rows(&self) -> &AdmissibleRows<'f> {
        self.rows
    }

    pub(super) fn components(&self) -> &[Component] {
        &self.components
    }

    pub(super) fn run_label(&self, y: usize, index: usize) -> Option<usize> {
        self.rows.row(y)?.get(index)?;
        self.labels.get(self.rows.row_start(y)? + index).copied()
    }

    /// None fuera de dominio, Some(None) celda no admitida, Some(Some(id)) admitida.
    pub(super) fn cell_label(&self, x: usize, y: usize) -> Option<Option<usize>> {
        if x >= self.rows.dimensions()[0] {
            return None;
        }
        let row = self.rows.row(y)?;
        let i = row.partition_point(|run| run.end <= x);
        if row.get(i).is_some_and(|run| run.start <= x) {
            Some(Some(self.run_label(y, i)?))
        } else {
            Some(None)
        }
    }

    pub(super) fn cell_kind(&self, x: usize, y: usize) -> Option<Option<RegionKind>> {
        Some(self.cell_label(x, y)?.map(|id| self.components[id].kind))
    }
}
