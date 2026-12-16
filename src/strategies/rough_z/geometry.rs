//! Fase 1: dominio de centros y material de entrada para desbaste Z.
//! Todas las cotas son mm en el modelo transformado, no en el cero CNC.
//! No genera movimientos ni certifica accesos XYZ, profundidad axial o maquina.

use cam_libre_visor::cam_geometry::contact_solver::{ContactQuery, ContactSolver};
#[cfg(test)]
use cam_libre_visor::cam_geometry::service::ContactEngineLimits;
use cam_libre_visor::cam_geometry::stl::GeometryAffine;
use cam_libre_visor::cam_geometry::tool_profile::{CutterGeometry, CutterProfile};
use cam_libre_visor::cam_inputs::{AreaXY, Bounds};
#[cfg(test)]
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};

#[path = "passes.rs"]
pub mod passes;

#[path = "material.rs"]
pub mod material;

#[cfg(test)]
#[path = "axial_stock.rs"]
mod axial_stock;

#[path = "planning.rs"]
pub mod planning;

#[path = "turns.rs"]
pub mod turns;

#[path = "entries.rs"]
pub mod entries;

#[path = "contours.rs"]
pub mod contours;

#[path = "multilevel.rs"]
pub mod multilevel;

#[cfg(all(test, windows))]
#[path = "validation_lab.rs"]
mod validation_lab;

// Diagnostico de rendimiento Z. Solo en fronteras de fases: nunca
// dentro de consultas, celdas o segmentos. No altera decisiones ni presupuestos.
// El adaptador instala un receptor por hilo durante el trabajo; el nucleo no
// depende de la aplicacion ni de la UI. Los tests aislados conservan su traza.
type TraceSink = fn(&str);
std::thread_local! {
    static TRACE_SINK: std::cell::Cell<Option<TraceSink>> = const { std::cell::Cell::new(None) };
}

struct TraceSinkGuard(Option<TraceSink>);
impl Drop for TraceSinkGuard {
    fn drop(&mut self) {
        TRACE_SINK.with(|slot| slot.set(self.0));
    }
}

pub(super) fn with_trace_sink<T>(sink: TraceSink, work: impl FnOnce() -> T) -> T {
    let _guard = TraceSinkGuard(TRACE_SINK.with(|slot| slot.replace(Some(sink))));
    work()
}

fn trace_line(args: std::fmt::Arguments<'_>) {
    let sink = TRACE_SINK.with(|slot| slot.get());
    if let Some(sink) = sink {
        sink(&format!("[CAM Z TRACE] {args}"));
    } else {
        #[cfg(test)]
        eprintln!("[CAM Z TRACE] {args}");
    }
}

#[cfg(test)]
#[test]
fn rough_z_trace_sink_scoped_and_thread_local() {
    std::thread_local! {
        static EVENTS: std::cell::RefCell<Vec<String>> = const { std::cell::RefCell::new(Vec::new()) };
    }
    fn record(line: &str) {
        EVENTS.with(|events| events.borrow_mut().push(line.to_owned()));
    }
    fn discard(_: &str) {}
    with_trace_sink(record, || {
        trace_line(format_args!("one"));
        with_trace_sink(discard, || trace_line(format_args!("hidden")));
        assert!(
            std::thread::spawn(|| TRACE_SINK.with(|slot| slot.get().is_none()))
                .join()
                .unwrap()
        );
        trace_line(format_args!("two"));
        let interrupted = std::panic::catch_unwind(|| {
            with_trace_sink(discard, || panic!("scope interrupted"));
        });
        assert!(interrupted.is_err());
        trace_line(format_args!("three"));
    });
    assert!(TRACE_SINK.with(|slot| slot.get().is_none()));
    EVENTS.with(|events| {
        assert_eq!(
            events.borrow().as_slice(),
            &[
                String::from("[CAM Z TRACE] one"),
                String::from("[CAM Z TRACE] two"),
                String::from("[CAM Z TRACE] three")
            ]
        );
    });
}

struct TracePhase {
    name: &'static str,
    z: Option<f64>,
    candidate: Option<usize>,
    started: std::time::Instant,
    completed: bool,
}

impl TracePhase {
    fn start(name: &'static str, z: Option<f64>, candidate: Option<usize>) -> Self {
        trace_line(format_args!(
            "BEGIN phase={name} z={z:?} candidate={candidate:?}"
        ));
        Self {
            name,
            z,
            candidate,
            started: std::time::Instant::now(),
            completed: false,
        }
    }

    fn finish(mut self) {
        self.completed = true;
    }
}

impl Drop for TracePhase {
    fn drop(&mut self) {
        let status = if self.completed { "ok" } else { "interrupted" };
        trace_line(format_args!(
            "END phase={} z={:?} candidate={:?} elapsed_s={:.6} status={status}",
            self.name,
            self.z,
            self.candidate,
            self.started.elapsed().as_secs_f64()
        ));
    }
}

// Margen horizontal numerico adicional, no tolerancia de mecanizado.
const XY_GUARD_MM: f64 = 1e-6;

fn check_cancel(cancel: &AtomicBool) -> Result<(), String> {
    if cancel.load(Ordering::Relaxed) {
        return Err("Preparacion geometrica cancelada".into());
    }
    Ok(())
}

fn valid_bounds(b: Bounds) -> bool {
    (0..3).all(|i| {
        b.min[i].is_finite()
            && b.max[i].is_finite()
            && b.max[i] > b.min[i]
            && (b.max[i] - b.min[i]).is_finite()
    })
}

#[derive(Clone, Copy, Debug)]
struct Rect {
    min: [f64; 2],
    max: [f64; 2],
}

impl Rect {
    fn of(b: Bounds) -> Self {
        Self {
            min: [b.min[0], b.min[1]],
            max: [b.max[0], b.max[1]],
        }
    }

    fn area(a: AreaXY) -> Self {
        Self {
            min: [a.x_min, a.y_min],
            max: [a.x_max, a.y_max],
        }
    }

    fn intersection(self, other: Self) -> Option<Self> {
        let r = Self {
            min: std::array::from_fn(|i| self.min[i].max(other.min[i])),
            max: std::array::from_fn(|i| self.max[i].min(other.max[i])),
        };
        (0..2).all(|i| r.min[i] < r.max[i]).then_some(r)
    }

    fn touches(self, p: [f64; 2], radius: f64) -> bool {
        let d = [0, 1].map(|i| (self.min[i] - p[i]).max(p[i] - self.max[i]).max(0.0));
        d[0].hypot(d[1]) <= radius
    }

    fn contains_disk(self, p: [f64; 2], radius: f64) -> bool {
        (0..2).all(|i| p[i] - self.min[i] >= radius && self.max[i] - p[i] >= radius)
    }

    // Particion del rectangulo original en la parte mecanizable y hasta cuatro
    // franjas exteriores. No considerar el material fuera del area como vacio.
    fn material_flags(self, area: Self, p: [f64; 2], radius: f64) -> (bool, bool) {
        if !self.touches(p, radius) {
            return (false, false);
        }
        let Some(inner) = self.intersection(area) else {
            return (false, true);
        };
        let strips = [
            Self {
                min: self.min,
                max: [inner.min[0], self.max[1]],
            },
            Self {
                min: [inner.max[0], self.min[1]],
                max: self.max,
            },
            Self {
                min: [inner.min[0], self.min[1]],
                max: [inner.max[0], inner.min[1]],
            },
            Self {
                min: [inner.min[0], inner.max[1]],
                max: [inner.max[0], self.max[1]],
            },
        ];
        let outside = strips
            .iter()
            .any(|r| (0..2).all(|i| r.min[i] < r.max[i]) && r.touches(p, radius));
        (inner.touches(p, radius), outside)
    }
}

/// El bruto original es exacto y no requiere rejilla. La segunda variante
/// acepta exclusivamente alturas superiores por CELDA completa, no muestras
/// puntuales ni una imagen de simulacion. Orden X rapido, coordenadas absolutas.
/// Una altura igual a stock.min[2] indica ausencia de columna.
/// El adaptador CAM de procedencia del prefijo pertenece a la fase 5.
#[derive(Clone, Copy, Debug)]
pub enum MaterialInput<'a> {
    Original,
    UpperHeightCells {
        cells: [usize; 2],
        upper_z: &'a [f64],
    },
}

struct Material<'a> {
    stock: Bounds,
    input: MaterialInput<'a>,
    max_upper_z: f64,
}

impl<'a> Material<'a> {
    fn new(stock: Bounds, input: MaterialInput<'a>, cancel: &AtomicBool) -> Result<Self, String> {
        if !valid_bounds(stock) {
            return Err("Bruto invalido".into());
        }
        let mut max_upper_z = stock.max[2];
        if let MaterialInput::UpperHeightCells { cells, upper_z } = input {
            max_upper_z = stock.min[2];
            if cells.contains(&0) || cells[0].checked_mul(cells[1]) != Some(upper_z.len()) {
                return Err("Dimensiones de material incompatibles".into());
            }
            // No admitir celdas que colapsen numericamente en sus coordenadas.
            for i in 0..2 {
                let step = (stock.max[i] - stock.min[i]) / cells[i] as f64;
                let scale = stock.min[i].abs().max(stock.max[i].abs()).max(1.0);
                if !step.is_finite() || step <= 16.0 * f64::EPSILON * scale {
                    return Err("Resolucion de material no representable".into());
                }
            }
            for (i, &h) in upper_z.iter().enumerate() {
                if i % 4096 == 0 {
                    check_cancel(cancel)?;
                }
                if !h.is_finite() || h < stock.min[2] || h > stock.max[2] {
                    return Err("Altura de material fuera del bruto".into());
                }
                max_upper_z = max_upper_z.max(h);
            }
        }
        check_cancel(cancel)?;
        Ok(Self {
            stock,
            input,
            max_upper_z,
        })
    }

    fn flags(
        &self,
        p: [f64; 2],
        radius: f64,
        z: f64,
        operation: Bounds,
        cancel: &AtomicBool,
    ) -> Result<(bool, bool), String> {
        let area = Rect::of(operation);
        if z >= self.max_upper_z || !Rect::of(self.stock).touches(p, radius) {
            return Ok((false, false));
        }
        let MaterialInput::UpperHeightCells { cells, upper_z } = self.input else {
            let f = Rect::of(self.stock).material_flags(area, p, radius);
            // Una cota superior de operacion inferior al bruto no demuestra
            // que el material superior haya sido retirado.
            return Ok((
                f.0 && z < operation.max[2],
                f.1 || self.stock.max[2] > operation.max[2],
            ));
        };
        let step: [f64; 2] =
            std::array::from_fn(|i| (self.stock.max[i] - self.stock.min[i]) / cells[i] as f64);
        let edge = |axis: usize, k: usize| {
            if k == cells[axis] {
                self.stock.max[axis]
            } else {
                self.stock.min[axis] + step[axis] * k as f64
            }
        };
        // Ampliar el rango de indices una celda a cada lado. La prueba final
        // usa el rectangulo completo, no el centro ni la altura interpolada.
        let lo: [usize; 2] = std::array::from_fn(|i| {
            (((p[i] - radius - self.stock.min[i]) / step[i]).floor() as usize)
                .saturating_sub(1)
                .min(cells[i] - 1)
        });
        let hi: [usize; 2] = std::array::from_fn(|i| {
            (((p[i] + radius - self.stock.min[i]) / step[i]).floor() as usize)
                .saturating_add(1)
                .min(cells[i] - 1)
        });
        // Si el disco no toca el exterior del bruto mecanizable y ninguna
        // columna rebasa su techo, basta encontrar la primera celda interior.
        // Es una salida anticipada equivalente, no una prueba por muestras.
        let outside_possible = Rect::of(self.stock).material_flags(area, p, radius).1
            || self.max_upper_z > operation.max[2];
        let mut flags = (false, false);
        for iy in lo[1]..=hi[1] {
            check_cancel(cancel)?;
            for ix in lo[0]..=hi[0] {
                if ix % 4096 == 0 {
                    check_cancel(cancel)?;
                }
                if upper_z[iy * cells[0] + ix] <= z {
                    continue;
                }
                let r = Rect {
                    min: [edge(0, ix), edge(1, iy)],
                    max: [edge(0, ix + 1), edge(1, iy + 1)],
                };
                let f = r.material_flags(area, p, radius);
                let above = upper_z[iy * cells[0] + ix] > operation.max[2] && r.touches(p, radius);
                flags = (
                    flags.0 || (f.0 && z < operation.max[2]),
                    flags.1 || f.1 || above,
                );
                if flags.0 && (flags.1 || !outside_possible) {
                    return Ok(flags);
                }
            }
        }
        Ok(flags)
    }
}

/// Geometria efectiva resuelta por el futuro adaptador; obstaculos activos
/// exclusivamente. No se aplica el sobrematerial a las cajas del montaje.
/// El area XYZ delimita material a retirar, no obliga a mantener el centro
/// dentro del bruto: es posible cortar desde fuera, dentro del espacio XY.
#[derive(Clone, Copy, Debug)]
pub struct LevelInputs<'a> {
    pub stock: Bounds,
    pub operation: Bounds,
    pub workspace: AreaXY,
    pub obstacles: &'a [Bounds],
    pub cutter: CutterGeometry,
    pub allowance_mm: f64,
    /// Reserva adicional exclusivamente radial, cero para contorneado final.
    pub radial_reserve_mm: f64,
    pub z_mm: f64,
    pub material: MaterialInput<'a>,
}

/// Una clasificacion de centro, o una cota conservadora para todos los centros
/// de una celda. Las causas de rechazo de una celda NO demuestran que todos sus
/// puntos sean inaccesibles. PossibleCut no certifica carga ni corte efectivo.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CenterClass {
    OutsideWorkspace,
    OutsideOperationMaterial,
    Obstacle,
    ProtectedModel,
    PossibleCut,
    Transit,
}

/// Presencia potencial en el disco nominal, independiente del STL objetivo.
/// El material exterior incluye columnas por encima de la cota superior XYZ.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MaterialPresence {
    pub possible_inside: bool,
    pub possible_outside: bool,
}

struct Level<'a> {
    inputs: LevelInputs<'a>,
    radius: f64,
    material: Material<'a>,
}

impl<'a> Level<'a> {
    fn new(inputs: LevelInputs<'a>, cancel: &AtomicBool) -> Result<Self, String> {
        check_cancel(cancel)?;
        inputs.workspace.validate()?;
        if !(inputs.workspace.x_max - inputs.workspace.x_min).is_finite()
            || !(inputs.workspace.y_max - inputs.workspace.y_min).is_finite()
        {
            return Err("Area de trabajo fuera de rango".into());
        }
        if !valid_bounds(inputs.operation)
            || !valid_bounds(inputs.stock)
            || !inputs.z_mm.is_finite()
            || inputs.z_mm < inputs.stock.min[2]
            || inputs.z_mm > inputs.stock.max[2]
            || inputs.z_mm < inputs.operation.min[2]
            || inputs.z_mm > inputs.operation.max[2]
            || !inputs.allowance_mm.is_finite()
            || inputs.allowance_mm < 0.0
            || !inputs.radial_reserve_mm.is_finite()
            || inputs.radial_reserve_mm < 0.0
        {
            return Err("Nivel Z, area o sobrematerial invalidos".into());
        }
        if Rect::of(inputs.stock)
            .intersection(Rect::of(inputs.operation))
            .is_none()
        {
            return Err("El area no intersecta el bruto en XY".into());
        }
        for (i, &b) in inputs.obstacles.iter().enumerate() {
            if i % 4096 == 0 {
                check_cancel(cancel)?;
            }
            if !valid_bounds(b) {
                return Err("Obstaculo invalido".into());
            }
        }
        match inputs.cutter {
            CutterGeometry::Flat { .. } | CutterGeometry::BullNose { .. } => {}
            _ => return Err("Desbaste Z: solo fresa plana o toroidal".into()),
        }
        let radius = CutterProfile::new(inputs.cutter, 0.0)?.radius();
        let effective = radius + inputs.allowance_mm + inputs.radial_reserve_mm;
        if !(effective * effective).is_finite() || effective * effective == 0.0 {
            return Err("Radio efectivo fuera de rango".into());
        }
        let material = Material::new(inputs.stock, inputs.material, cancel)?;
        Ok(Self {
            inputs,
            radius,
            material,
        })
    }

    fn footprint(&self, p: [f64; 2], extra: f64) -> Result<f64, String> {
        if !p.iter().all(|v| v.is_finite()) || !extra.is_finite() || extra < 0.0 {
            return Err("Centro o radio de celda invalidos".into());
        }
        let scale = p[0]
            .abs()
            .max(p[1].abs())
            .max(self.radius)
            .max(extra)
            .max(1.0);
        let guard = XY_GUARD_MM.max(64.0 * f64::EPSILON * scale);
        let r = (self.radius + extra + guard).next_up();
        let model_r = (r + self.inputs.radial_reserve_mm).next_up();
        let effective = model_r + self.inputs.allowance_mm;
        if !r.is_finite()
            || !(effective * effective).is_finite()
            || !p
                .iter()
                .all(|&x| (x - r).is_finite() && (x + r).is_finite())
        {
            return Err("Consulta fuera de rango numerico".into());
        }
        Ok(r)
    }

    /// Evidencia de ausencia de columnas iniciales por encima del limite
    /// axial en toda la envolvente; no se descuentan barridos hipoteticos.
    fn axial_clear_region(
        &self,
        p: [f64; 2],
        extra: f64,
        cut_top: f64,
        cancel: &AtomicBool,
    ) -> Result<bool, String> {
        if !cut_top.is_finite() || cut_top < self.inputs.z_mm {
            return Err("Cota axial de acceso invalida".into());
        }
        let r = self.footprint(p, extra)?;
        let (inside, outside) =
            self.material
                .flags(p, r, cut_top, self.inputs.operation, cancel)?;
        check_cancel(cancel)?;
        Ok(!inside && !outside)
    }

    fn material_presence(
        &self,
        p: [f64; 2],
        r: f64,
        cancel: &AtomicBool,
    ) -> Result<MaterialPresence, String> {
        check_cancel(cancel)?;
        let (inside, outside) =
            self.material
                .flags(p, r, self.inputs.z_mm, self.inputs.operation, cancel)?;
        check_cancel(cancel)?;
        Ok(MaterialPresence {
            possible_inside: inside,
            possible_outside: outside,
        })
    }

    fn classify(
        &self,
        p: [f64; 2],
        extra: f64,
        cancel: &AtomicBool,
        mut contact: impl FnMut(ContactQuery) -> Result<Option<f64>, String>,
    ) -> Result<CenterClass, String> {
        check_cancel(cancel)?;
        let i = self.inputs;
        let r = self.footprint(p, extra)?;
        let model_r = (r + i.radial_reserve_mm).next_up();
        if !Rect::area(i.workspace).contains_disk(p, r) {
            return Ok(CenterClass::OutsideWorkspace);
        }
        for (index, &b) in i.obstacles.iter().enumerate() {
            if index % 4096 == 0 {
                check_cancel(cancel)?;
            }
            // Cilindro conservador hacia +Z: incluso cajas suspendidas.
            if b.max[2] >= i.z_mm && Rect::of(b).touches(p, r) {
                return Ok(CenterClass::Obstacle);
            }
        }
        let query = ContactQuery {
            x_model: p[0],
            y_model: p[1],
            cutter: CutterGeometry::Flat {
                diameter_model: 2.0 * model_r,
            },
            allowance_model: i.allowance_mm,
        };
        // El solver devuelve la cota superior del contacto, no una muestra.
        // Igualdad exacta de esa cota con Z es admisible; nunca restar una
        // tolerancia vertical para convertir una interferencia en espacio libre.
        if let Some(h) = contact(query)? {
            if !h.is_finite() {
                return Err("Contacto no finito".into());
            }
            if h > i.z_mm {
                return Ok(CenterClass::ProtectedModel);
            }
        }
        let material = self.material_presence(p, r, cancel)?;
        if material.possible_outside {
            Ok(CenterClass::OutsideOperationMaterial)
        } else if material.possible_inside {
            Ok(CenterClass::PossibleCut)
        } else {
            Ok(CenterClass::Transit)
        }
    }
}

/// Fuente de dominio continuo, bajo demanda, sin rejilla densa de centros.
/// La envolvente de una celda se valida consultando un disco ampliado por su
/// semidiagonal. No inferir seguridad del segmento por dos centros libres.
pub struct LevelGeometry<'a> {
    level: Level<'a>,
    solver: Option<ContactSolver>,
    planar: Option<multilevel::PlanarSection>,
}

impl<'a> LevelGeometry<'a> {
    #[cfg(test)]
    pub fn from_stl(
        path: &Path,
        affine: GeometryAffine,
        inputs: LevelInputs<'a>,
        limits: ContactEngineLimits,
        cancel: &AtomicBool,
    ) -> Result<Self, String> {
        let level = Level::new(inputs, cancel)?;
        // El contrato del proyecto solo admite transformaciones con escala
        // positiva. Rechazar matrices no finitas, singulares o reflejadas.
        if !affine.is_finite() {
            return Err("Transformacion STL no finita".into());
        }
        let [a, b, c] = affine.columns.map(glam::DVec3::from_array);
        let m = glam::DMat3::from_cols(a, b, c);
        let det = m.determinant();
        if !det.is_finite() || det <= 0.0 {
            return Err("Transformacion STL singular, reflejada o fuera de rango".into());
        }
        let (solver, _) = ContactSolver::open_stl_transformed(path, limits, cancel, affine)
            .map_err(|e| e.to_string())?;
        check_cancel(cancel)?;
        Ok(Self {
            level,
            solver: Some(solver),
            planar: None,
        })
    }

    /// Cotas de acceso derivadas del mismo material de entrada del nivel.
    fn access_context(&self, cancel: &AtomicBool) -> Result<(f64, f64, f64), String> {
        let i = self.level.inputs;
        check_cancel(cancel)?;
        Ok((
            i.z_mm,
            i.z_mm.max(self.level.material.max_upper_z),
            self.level.radius,
        ))
    }

    /// Consulta de material sin descontar el modelo, ni sobrematerial ni reserva.
    #[cfg(test)]
    pub fn material_at_center(
        &self,
        p: [f64; 2],
        cancel: &AtomicBool,
    ) -> Result<MaterialPresence, String> {
        let r = self.level.footprint(p, 0.0)?;
        self.level.material_presence(p, r, cancel)
    }

    #[cfg(test)]
    pub fn classify_center(
        &mut self,
        p: [f64; 2],
        cancel: &AtomicBool,
    ) -> Result<CenterClass, String> {
        self.classify_region(p, 0.0, cancel)
    }

    #[cfg(test)]
    pub fn classify_cell(
        &mut self,
        cell: AreaXY,
        cancel: &AtomicBool,
    ) -> Result<CenterClass, String> {
        let (p, r) = cell_envelope(cell)?;
        self.classify_region(p, r, cancel)
    }

    fn classify_region(
        &mut self,
        p: [f64; 2],
        extra: f64,
        cancel: &AtomicBool,
    ) -> Result<CenterClass, String> {
        if let Some(section) = &self.planar {
            return section.classify(p, p, extra, self.level.inputs.radial_reserve_mm, cancel);
        }
        let solver = self
            .solver
            .as_mut()
            .ok_or("Falta solver STL del dominio continuo")?;
        self.level.classify(p, extra, cancel, |q| {
            solver
                .solve(q, cancel)
                .map(|solution| solution.tip_z_model)
                .map_err(|e| e.to_string())
        })
    }
}

fn cell_envelope(cell: AreaXY) -> Result<([f64; 2], f64), String> {
    cell.validate()?;
    let r = Rect::area(cell);
    let half: [f64; 2] = std::array::from_fn(|i| (r.max[i] - r.min[i]) * 0.5);
    let p: [f64; 2] = std::array::from_fn(|i| r.min[i] + half[i]);
    // Distancias a ambos extremos reales, incluyendo redondeo del centro.
    let d: [f64; 2] = std::array::from_fn(|i| (p[i] - r.min[i]).max(r.max[i] - p[i]));
    let extra = d[0].hypot(d[1]).next_up();
    if !extra.is_finite() || !p.iter().all(|v| v.is_finite()) {
        return Err("Celda fuera de rango".into());
    }
    Ok((p, extra))
}

// El mismo escenario se ejecuta con el affine efectivo producido por el
// proyecto en la regresion del binario, sin acoplar el nucleo al proyecto.
#[cfg(all(test, windows))]
pub(super) fn check_transformed_stl(affine: GeometryAffine) {
    tests::check_transformed_stl(affine);
}

#[cfg(test)]
mod tests {
    use super::*;
    use cam_libre_visor::cam_geometry::{Vec3, flat_tip_height_mesh};

    fn b(min: [f64; 3], max: [f64; 3]) -> Bounds {
        Bounds { min, max }
    }

    fn area(min: [f64; 2], max: [f64; 2]) -> AreaXY {
        AreaXY {
            x_min: min[0],
            x_max: max[0],
            y_min: min[1],
            y_max: max[1],
        }
    }

    fn inputs() -> LevelInputs<'static> {
        let stock = b([0.0; 3], [20.0, 20.0, 10.0]);
        LevelInputs {
            stock,
            operation: stock,
            workspace: area([-5.0; 2], [25.0; 2]),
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

    fn triangle(a: [f64; 3], c: [f64; 3], d: [f64; 3]) -> [Vec3; 3] {
        [a, c, d].map(|p| Vec3 {
            x: p[0],
            y: p[1],
            z: p[2],
        })
    }

    fn box_mesh(bounds: Bounds) -> Vec<[Vec3; 3]> {
        let p: [[f64; 3]; 8] = std::array::from_fn(|bits| {
            std::array::from_fn(|i| {
                if bits & (1 << i) == 0 {
                    bounds.min[i]
                } else {
                    bounds.max[i]
                }
            })
        });
        let faces = [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ];
        faces
            .into_iter()
            .flat_map(|[a, c, d, e]| [triangle(p[a], p[c], p[d]), triangle(p[a], p[d], p[e])])
            .collect()
    }

    // Referencia exhaustiva sobre triangulos, sin BVH ni muestra de alturas.
    fn classify(level: &Level<'_>, mesh: &[[Vec3; 3]], p: [f64; 2], extra: f64) -> CenterClass {
        let cancel = AtomicBool::new(false);
        level
            .classify(p, extra, &cancel, |q| {
                let CutterGeometry::Flat { diameter_model } = q.cutter else {
                    panic!("Planificacion no plana");
                };
                flat_tip_height_mesh(
                    mesh,
                    q.x_model,
                    q.y_model,
                    diameter_model * 0.5 + q.allowance_model,
                )
                .map(|h| h.map(|z| z + q.allowance_model))
                .map_err(|e| format!("{e:?}"))
            })
            .unwrap()
    }

    #[test]
    fn caja_isla_y_material_independiente_del_objetivo() {
        let cancel = AtomicBool::new(false);
        let level = Level::new(inputs(), &cancel).unwrap();
        let mesh = box_mesh(b([7.0, 7.0, 0.0], [13.0, 13.0, 8.0]));
        assert_eq!(
            classify(&level, &mesh, [10.0; 2], 0.0),
            CenterClass::ProtectedModel
        );
        assert_eq!(
            classify(&level, &mesh, [6.5, 10.0], 0.0),
            CenterClass::ProtectedModel
        );
        assert_eq!(
            classify(&level, &mesh, [5.0, 10.0], 0.0),
            CenterClass::PossibleCut
        );
        assert_eq!(
            classify(&level, &mesh, [-0.5, 10.0], 0.0),
            CenterClass::PossibleCut
        );
        assert_eq!(
            classify(&level, &mesh, [-2.0, 10.0], 0.0),
            CenterClass::Transit
        );
        assert_eq!(
            classify(&level, &mesh, [-4.5, 10.0], 0.0),
            CenterClass::OutsideWorkspace
        );
        let top = Level::new(
            LevelInputs {
                z_mm: 10.0,
                ..inputs()
            },
            &cancel,
        )
        .unwrap();
        assert_eq!(classify(&top, &mesh, [10.0; 2], 0.0), CenterClass::Transit);
    }

    #[test]
    fn pendiente_usa_maximo_en_el_disco_y_no_altura_del_centro() {
        let cancel = AtomicBool::new(false);
        let level = Level::new(inputs(), &cancel).unwrap();
        // Superficie z=x/2 en [0,20]². A x=7.5: z_centro=3.75,
        // pero el disco alcanza x=8.5, z=4.25.
        let mesh = [
            triangle([0.0; 3], [20.0, 0.0, 10.0], [20.0, 20.0, 10.0]),
            triangle([0.0; 3], [20.0, 20.0, 10.0], [0.0, 20.0, 0.0]),
        ];
        assert_eq!(
            classify(&level, &mesh, [7.5, 10.0], 0.0),
            CenterClass::ProtectedModel
        );
        assert_eq!(
            classify(&level, &mesh, [6.0, 10.0], 0.0),
            CenterClass::PossibleCut
        );
    }

    #[test]
    fn terraza_y_geometria_suspendida_sobre_el_nivel() {
        let cancel = AtomicBool::new(false);
        let level = Level::new(inputs(), &cancel).unwrap();
        let mut mesh = box_mesh(b([0.0; 3], [20.0, 20.0, 2.0]));
        mesh.extend(box_mesh(b([6.0, 6.0, 2.0], [14.0, 14.0, 7.0])));
        // Pieza superior que no intersecta el plano Z=4.
        mesh.extend(box_mesh(b([1.0, 8.0, 6.0], [3.0, 12.0, 8.0])));
        assert_eq!(
            classify(&level, &mesh, [10.0; 2], 0.0),
            CenterClass::ProtectedModel
        );
        assert_eq!(
            classify(&level, &mesh, [2.0, 10.0], 0.0),
            CenterClass::ProtectedModel
        );
        assert_eq!(
            classify(&level, &mesh, [16.0, 10.0], 0.0),
            CenterClass::PossibleCut
        );
    }

    #[test]
    fn cavidad_y_celda_con_borde_no_certificado() {
        let cancel = AtomicBool::new(false);
        let level = Level::new(inputs(), &cancel).unwrap();
        let mut mesh = box_mesh(b([0.0; 3], [20.0, 20.0, 2.0]));
        for (min, max) in [
            ([4.0, 4.0, 2.0], [6.0, 16.0, 8.0]),
            ([14.0, 4.0, 2.0], [16.0, 16.0, 8.0]),
            ([6.0, 4.0, 2.0], [14.0, 6.0, 8.0]),
            ([6.0, 14.0, 2.0], [14.0, 16.0, 8.0]),
        ] {
            mesh.extend(box_mesh(b(min, max)));
        }
        assert_eq!(
            classify(&level, &mesh, [10.0; 2], 0.0),
            CenterClass::PossibleCut
        );
        let (p, r) = cell_envelope(area([6.0, 9.0], [10.0, 11.0])).unwrap();
        assert_eq!(classify(&level, &mesh, p, 0.0), CenterClass::PossibleCut);
        assert_eq!(classify(&level, &mesh, p, r), CenterClass::ProtectedModel);
        let (p, r) = cell_envelope(area([9.0; 2], [11.0; 2])).unwrap();
        assert_eq!(classify(&level, &mesh, p, r), CenterClass::PossibleCut);
    }

    #[test]
    fn sobrematerial_xyz_reserva_radial_y_toroidal() {
        let cancel = AtomicBool::new(false);
        let mesh = box_mesh(b([7.0, 7.0, 0.0], [13.0, 13.0, 3.5]));
        let plain = Level::new(inputs(), &cancel).unwrap();
        assert_eq!(
            classify(&plain, &mesh, [10.0; 2], 0.0),
            CenterClass::PossibleCut
        );
        let i = LevelInputs {
            allowance_mm: 0.75,
            ..inputs()
        };
        let with_a = Level::new(i, &cancel).unwrap();
        assert_eq!(
            classify(&with_a, &mesh, [10.0; 2], 0.0),
            CenterClass::ProtectedModel
        );
        assert_eq!(
            classify(&with_a, &mesh, [5.0, 10.0], 0.0),
            CenterClass::PossibleCut
        );
        let reserved = Level::new(
            LevelInputs {
                radial_reserve_mm: 0.5,
                ..i
            },
            &cancel,
        )
        .unwrap();
        assert_eq!(
            classify(&reserved, &mesh, [5.0, 10.0], 0.0),
            CenterClass::ProtectedModel
        );
        let torus = Level::new(
            LevelInputs {
                cutter: CutterGeometry::BullNose {
                    diameter_model: 2.0,
                    corner_radius_model: 0.5,
                },
                ..i
            },
            &cancel,
        )
        .unwrap();
        for p in [[10.0; 2], [5.0, 10.0], [6.0, 10.0]] {
            assert_eq!(
                classify(&torus, &mesh, p, 0.0),
                classify(&with_a, &mesh, p, 0.0)
            );
        }
    }

    #[test]
    fn obstaculos_y_area_de_operacion_protegen_material_exterior() {
        let cancel = AtomicBool::new(false);
        let obstacles = [
            b([2.0, 2.0, 6.0], [4.0, 4.0, 8.0]),
            b([9.0, 9.0, 0.0], [11.0, 11.0, 3.0]),
        ];
        let level = Level::new(
            LevelInputs {
                obstacles: &obstacles,
                operation: b([0.0; 3], [15.0, 20.0, 10.0]),
                ..inputs()
            },
            &cancel,
        )
        .unwrap();
        assert_eq!(classify(&level, &[], [3.0; 2], 0.0), CenterClass::Obstacle);
        assert_eq!(
            classify(&level, &[], [10.0; 2], 0.0),
            CenterClass::PossibleCut
        );
        assert_eq!(
            classify(&level, &[], [14.5, 10.0], 0.0),
            CenterClass::OutsideOperationMaterial
        );
        assert_eq!(
            classify(&level, &[], [13.0, 10.0], 0.0),
            CenterClass::PossibleCut
        );
        assert_eq!(
            classify(&level, &[], [22.0, 10.0], 0.0),
            CenterClass::Transit
        );
    }

    #[test]
    fn material_irregular_no_confunde_muestra_libre_con_celda_libre() {
        let cancel = AtomicBool::new(false);
        let heights = [0.0, 8.0, 0.0, 0.0];
        let level = Level::new(
            LevelInputs {
                material: MaterialInput::UpperHeightCells {
                    cells: [2, 2],
                    upper_z: &heights,
                },
                ..inputs()
            },
            &cancel,
        )
        .unwrap();
        assert_eq!(classify(&level, &[], [5.0; 2], 0.0), CenterClass::Transit);
        assert_eq!(
            classify(&level, &[], [15.0, 5.0], 0.0),
            CenterClass::PossibleCut
        );
        assert_eq!(
            classify(&level, &[], [9.5, 5.0], 0.0),
            CenterClass::PossibleCut
        );
        assert_eq!(
            classify(&level, &[], [15.0, 15.0], 0.0),
            CenterClass::Transit
        );
    }

    #[test]
    fn area_z_superior_no_presupone_material_ya_retirado() {
        let cancel = AtomicBool::new(false);
        let i = LevelInputs {
            operation: b([0.0; 3], [20.0, 20.0, 6.0]),
            ..inputs()
        };
        let level = Level::new(i, &cancel).unwrap();
        assert_eq!(
            classify(&level, &[], [10.0; 2], 0.0),
            CenterClass::OutsideOperationMaterial
        );
        let lower = Level::new(
            LevelInputs {
                material: MaterialInput::UpperHeightCells {
                    cells: [1, 1],
                    upper_z: &[6.0],
                },
                ..i
            },
            &cancel,
        )
        .unwrap();
        assert_eq!(
            classify(&lower, &[], [10.0; 2], 0.0),
            CenterClass::PossibleCut
        );
    }

    #[test]
    fn entradas_invalidas_y_cancelacion() {
        let cancel = AtomicBool::new(false);
        for i in [
            LevelInputs {
                z_mm: -1.0,
                ..inputs()
            },
            LevelInputs {
                z_mm: f64::NAN,
                ..inputs()
            },
            LevelInputs {
                allowance_mm: -1.0,
                ..inputs()
            },
            LevelInputs {
                radial_reserve_mm: f64::INFINITY,
                ..inputs()
            },
            LevelInputs {
                cutter: CutterGeometry::BallNose {
                    diameter_model: 2.0,
                },
                ..inputs()
            },
            LevelInputs {
                cutter: CutterGeometry::Flat {
                    diameter_model: 0.0,
                },
                ..inputs()
            },
            LevelInputs {
                operation: b([30.0; 3], [40.0; 3]),
                ..inputs()
            },
            LevelInputs {
                workspace: area([0.0; 2], [0.0; 2]),
                ..inputs()
            },
            LevelInputs {
                material: MaterialInput::UpperHeightCells {
                    cells: [2, 2],
                    upper_z: &[0.0],
                },
                ..inputs()
            },
            LevelInputs {
                material: MaterialInput::UpperHeightCells {
                    cells: [1, 1],
                    upper_z: &[11.0],
                },
                ..inputs()
            },
        ] {
            assert!(Level::new(i, &cancel).is_err());
        }
        let level = Level::new(inputs(), &cancel).unwrap();
        assert!(
            level
                .classify([f64::NAN, 1.0], 0.0, &cancel, |_| Ok(None))
                .is_err()
        );
        assert!(
            level
                .classify([10.0; 2], 0.0, &cancel, |_| Ok(Some(f64::NAN)))
                .is_err()
        );
        assert!(
            level
                .classify([10.0; 2], 0.0, &cancel, |_| Err("fallo".into()))
                .is_err()
        );
        cancel.store(true, Ordering::Relaxed);
        assert!(Level::new(inputs(), &cancel).is_err());
        assert!(
            level
                .classify([10.0; 2], 0.0, &cancel, |_| panic!("consulta cancelada"))
                .is_err()
        );
    }

    #[cfg(windows)]
    #[test]
    fn stl_binario_transformado_con_solver_real() {
        let affine = GeometryAffine {
            columns: [[0.0, 2.0, 0.0], [-2.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
            offset: [14.0, 6.0, 2.0],
        };
        super::check_transformed_stl(affine);
    }

    #[cfg(windows)]
    pub(super) fn check_transformed_stl(affine: GeometryAffine) {
        use std::io::Write;
        struct Temp(std::path::PathBuf);
        impl Drop for Temp {
            fn drop(&mut self) {
                let _ = std::fs::remove_file(&self.0);
            }
        }
        let mesh = box_mesh(b([0.0; 3], [4.0, 3.0, 3.0]));
        let temp = Temp(
            std::env::temp_dir().join(format!("lagucam-rough-z-{}.stl", uuid::Uuid::new_v4())),
        );
        {
            let mut f = std::fs::File::create(&temp.0).unwrap();
            f.write_all(&[0_u8; 80]).unwrap();
            f.write_all(&(mesh.len() as u32).to_le_bytes()).unwrap();
            for tri in mesh {
                f.write_all(&[0_u8; 12]).unwrap();
                for v in tri {
                    for n in [v.x, v.y, v.z] {
                        f.write_all(&(n as f32).to_le_bytes()).unwrap();
                    }
                }
                f.write_all(&[0_u8; 2]).unwrap();
            }
        }
        let cancel = AtomicBool::new(false);
        // Caja final XY=[8,14]x[6,14], Z=[2,5].
        let limits = ContactEngineLimits {
            max_triangles: 1024,
            max_accounted_bytes: 32 * 1024 * 1024,
            cache_bytes: 1024 * 1024,
        };
        let mut g = LevelGeometry::from_stl(&temp.0, affine, inputs(), limits, &cancel).unwrap();
        assert_eq!(
            g.classify_center([10.0; 2], &cancel).unwrap(),
            CenterClass::ProtectedModel
        );
        assert_eq!(
            g.material_at_center([10.0; 2], &cancel).unwrap(),
            MaterialPresence {
                possible_inside: true,
                possible_outside: false,
            }
        );
        assert_eq!(
            g.classify_center([5.0; 2], &cancel).unwrap(),
            CenterClass::PossibleCut
        );
        assert_eq!(
            g.classify_cell(area([5.0, 9.0], [9.0, 11.0]), &cancel)
                .unwrap(),
            CenterClass::ProtectedModel
        );
        assert_eq!(
            g.classify_cell(area([2.0; 2], [3.0; 2]), &cancel).unwrap(),
            CenterClass::PossibleCut
        );
        // Los dos extremos son admisibles, pero el segmento cruza la caja STL.
        for p in [[5.0, 10.0], [17.0, 10.0]] {
            assert_eq!(
                g.classify_center(p, &cancel).unwrap(),
                CenterClass::PossibleCut
            );
        }
        assert_eq!(
            g.classify_segment_envelope([5.0, 10.0], [17.0, 10.0], &cancel)
                .unwrap(),
            CenterClass::ProtectedModel
        );
        let graph = g
            .build_pass_graph(
                passes::PassParameters {
                    axis: passes::PassAxis::X,
                    max_step_percent: 50.0,
                    boundary_resolution_mm: 0.025,
                },
                passes::PassLimits {
                    max_rows: 100,
                    max_queries: 100_000,
                    max_edges: 10_000,
                },
                &cancel,
            )
            .unwrap();
        assert_eq!(graph.rows.len(), 22);
        let middle = graph.rows.iter().find(|r| r.across_mm == 9.5).unwrap();
        assert_eq!(middle.intervals.len(), 2);
        assert!(middle.intervals[0].along_mm[1] < 7.0);
        assert!(middle.intervals[1].along_mm[0] > 15.0);
        assert!(!middle.uncertified.is_empty());
        // Barrido valido y rechazo atomico al cruzar el STL protegido.
        {
            let mut material = g
                .level_material(
                    material::MaterialParameters {
                        cell_mm: 0.1,
                        load_sample_mm: 0.5,
                        boundary_resolution_mm: 0.025,
                    },
                    material::MaterialLimits {
                        max_cells: 100_000,
                        max_cell_visits: 1_000_000,
                        max_samples: 1_000,
                        max_geometry_queries: 10_000,
                        max_saved_segments: 1_000,
                    },
                    &cancel,
                )
                .unwrap();
            let path = [[-2.0, 3.0], [22.0, 3.0]];
            let report = material
                .commit_path(&path, material::PathStart::AssumeEntry, &cancel)
                .unwrap();
            assert!((report.removed_estimate_mm2 - 40.0).abs() < 1e-7);
            assert!(
                material
                    .nominal_material_clear(path[1], path[0], &cancel)
                    .unwrap()
            );
            let before = material.areas();
            assert!(
                material
                    .commit_path(
                        &[[5.0, 10.0], [17.0, 10.0]],
                        material::PathStart::AssumeEntry,
                        &cancel,
                    )
                    .is_err()
            );
            assert_eq!(material.areas(), before);
        }
        let plan = g
            .plan_passes(
                passes::PassParameters {
                    axis: passes::PassAxis::X,
                    max_step_percent: 50.0,
                    boundary_resolution_mm: 0.025,
                },
                passes::PassLimits {
                    max_rows: 100,
                    max_queries: 100_000,
                    max_edges: 10_000,
                },
                material::MaterialParameters {
                    cell_mm: 0.25,
                    load_sample_mm: 0.5,
                    boundary_resolution_mm: 0.001,
                },
                material::MaterialLimits {
                    max_cells: 100_000,
                    max_cell_visits: 1_000_000,
                    max_samples: 1_000,
                    max_geometry_queries: 100_000,
                    max_saved_segments: 1_000,
                },
                planning::PassSense::Bidirectional,
                planning::PlanningLimits {
                    max_intervals: 100,
                    max_previews: 2_000,
                },
                &cancel,
            )
            .unwrap();
        let expected = graph
            .rows
            .iter()
            .flat_map(|row| &row.intervals)
            .filter(|i| i.possible_cut)
            .count();
        assert_eq!(plan.passes.len(), expected);
        assert!(plan.previews >= expected);
        assert!(plan.hypothetical_remaining.estimate_mm2 < plan.initial_material.estimate_mm2);
        assert!(plan.passes.iter().any(|p| p.anticipated.is_some()));
        for p in &plan.passes {
            let row = &graph.rows[p.pass.id[0]];
            let interval = &row.intervals[p.pass.id[1]];
            let [lo, hi] = interval.along_mm;
            let points = if p.pass.reverse {
                [[hi, row.across_mm], [lo, row.across_mm]]
            } else {
                [[lo, row.across_mm], [hi, row.across_mm]]
            };
            assert_eq!(p.points, points);
        }
        turns::check_with_real_geometry(&mut g, &cancel);
        entries::check_with_real_geometry(&mut g, &cancel);
        contours::check_with_real_geometry(&mut g, &cancel);
        cancel.store(true, Ordering::Relaxed);
        assert!(g.classify_center([10.0; 2], &cancel).is_err());
    }
}
