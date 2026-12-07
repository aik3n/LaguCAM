//! Extraccion conservadora de regiones admisibles en un nivel horizontal.
//! Intervalos de celdas, no trayectorias ni componentes conexas.
//! Una celda excluida no equivale a una celda fisicamente prohibida.
use super::contact_field::ContactField;
use std::sync::atomic::{AtomicBool, Ordering};

/// Intervalo maximo de indices X admisibles de una fila; end es exclusivo.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Run {
    pub(super) start: usize,
    pub(super) end: usize,
}

/// Union exacta de las celdas admitidas por el campo a una cota fija.
/// Conserva la identidad del campo y no copia sus ejes ni sus alturas.
#[derive(Debug)]
pub(super) struct AdmissibleRows<'a> {
    field: &'a ContactField,
    z: f64,
    offsets: Vec<usize>,
    runs: Vec<Run>,
}

fn check_cancelled(cancelled: &AtomicBool) -> Result<(), String> {
    if cancelled.load(Ordering::Relaxed) {
        Err("Calculo cancelado".into())
    } else {
        Ok(())
    }
}

fn payload_bytes(offsets: usize, runs: usize) -> Option<usize> {
    offsets
        .checked_mul(std::mem::size_of::<usize>())?
        .checked_add(runs.checked_mul(std::mem::size_of::<Run>())?)
}

// El campo es inmutable. El mismo recorrido cuenta y luego materializa los
// intervalos, sin buffers temporales por celda ni crecimiento geometrico.
fn scan_row(
    field: &ContactField,
    y: usize,
    z: f64,
    cancelled: &AtomicBool,
    mut emit: impl FnMut(Run) -> Result<(), String>,
) -> Result<(), String> {
    let [nx, _] = field.dimensions();
    let mut start = None;
    for x in 0..nx {
        check_cancelled(cancelled)?;
        let admitted = field
            .is_admissible(x, y, z)
            .ok_or("Consulta de celda invalida")?;
        if admitted {
            if start.is_none() {
                start = Some(x);
            }
        } else if let Some(first) = start.take() {
            emit(Run {
                start: first,
                end: x,
            })?;
        }
    }
    if let Some(first) = start {
        emit(Run {
            start: first,
            end: nx,
        })?;
    }
    Ok(())
}

impl<'a> AdmissibleRows<'a> {
    /// Presupuesto adicional de payload (offsets e intervalos), sin el campo
    /// ni el indice geometrico. No devuelve resultados parciales.
    pub(super) fn extract(
        field: &'a ContactField,
        z: f64,
        budget: usize,
        cancelled: &AtomicBool,
    ) -> Result<Self, String> {
        check_cancelled(cancelled)?;
        if !z.is_finite() {
            return Err("Nivel de regiones no finito".into());
        }
        let [_, ny] = field.dimensions();
        let rows = ny.checked_add(1).ok_or("Numero de filas fuera de rango")?;
        let budget = budget.min(isize::MAX as usize);
        let base = payload_bytes(rows, 0).ok_or("Memoria de regiones fuera de rango")?;
        let remaining = budget
            .checked_sub(base)
            .ok_or("Presupuesto insuficiente para las filas")?;
        let max_runs = remaining / std::mem::size_of::<Run>();
        let mut count = 0usize;
        for y in 0..ny {
            check_cancelled(cancelled)?;
            scan_row(field, y, z, cancelled, |_| {
                if count >= max_runs {
                    return Err("Presupuesto insuficiente para los intervalos".into());
                }
                count += 1;
                Ok(())
            })?;
        }
        check_cancelled(cancelled)?;
        let mut offsets = Vec::new();
        let mut runs = Vec::new();
        offsets.try_reserve_exact(rows).map_err(|e| e.to_string())?;
        runs.try_reserve_exact(count).map_err(|e| e.to_string())?;
        if payload_bytes(offsets.capacity(), runs.capacity()).is_none_or(|b| b > budget) {
            return Err("Presupuesto de regiones excedido".into());
        }
        offsets.push(0);
        for y in 0..ny {
            check_cancelled(cancelled)?;
            scan_row(field, y, z, cancelled, |run| {
                if runs.len() >= count {
                    return Err("Recuento de intervalos inconsistente".into());
                }
                runs.push(run);
                Ok(())
            })?;
            offsets.push(runs.len());
        }
        if runs.len() != count {
            return Err("Recuento de intervalos inconsistente".into());
        }
        check_cancelled(cancelled)?;
        Ok(Self {
            field,
            z,
            offsets,
            runs,
        })
    }

    pub(super) fn z(&self) -> f64 {
        self.z
    }

    pub(super) fn dimensions(&self) -> [usize; 2] {
        self.field.dimensions()
    }

    /// Some(vacio) para una fila valida sin celdas admitidas; None fuera.
    pub(super) fn row(&self, y: usize) -> Option<&[Run]> {
        if y >= self.dimensions()[1] {
            return None;
        }
        Some(&self.runs[self.offsets[y]..self.offsets[y + 1]])
    }

    /// Indice global del primer intervalo de una fila valida.
    pub(super) fn row_start(&self, y: usize) -> Option<usize> {
        if y >= self.dimensions()[1] {
            return None;
        }
        Some(self.offsets[y])
    }

    pub(super) fn cell_bounds(&self, x: usize, y: usize) -> Option<[f64; 4]> {
        self.field.cell_bounds(x, y)
    }

    pub(super) fn run_count(&self) -> usize {
        self.runs.len()
    }

    /// Consulta por indice de celda, no por punto continuo del dominio.
    pub(super) fn contains(&self, x: usize, y: usize) -> Option<bool> {
        if x >= self.dimensions()[0] {
            return None;
        }
        let row = self.row(y)?;
        let index = row.partition_point(|run| run.end <= x);
        Some(row.get(index).is_some_and(|run| run.start <= x))
    }

    /// Rectangulo fisico cerrado de un intervalo, en coordenadas modelo.
    /// index identifica un intervalo de la fila, no un indice X.
    pub(super) fn run_bounds(&self, y: usize, index: usize) -> Option<[f64; 4]> {
        let run = self.row(y)?.get(index)?;
        let first = self.field.cell_bounds(run.start, y)?;
        let last = self.field.cell_bounds(run.end - 1, y)?;
        Some([first[0], first[1], last[2], last[3]])
    }
}
