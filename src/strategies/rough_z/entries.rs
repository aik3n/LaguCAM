//! Accesos locales XYZ para un nivel nominal. No genera transiciones entre
//! cadenas ni certifica maquina, portaherramientas o material fisico.
use super::CenterClass;
#[cfg(all(test, windows))]
use super::LevelGeometry;
use super::check_cancel;
use super::material::{LevelMaterial, MaterialAreas, PathStart, SweepReport};
#[cfg(all(test, windows))]
use super::material::{MaterialLimits, MaterialParameters};
#[cfg(all(test, windows))]
use super::passes::PassLimits;
use super::planning::{DirectedPass, PassMetrics, PassSense, PlanningLimits, metrics};
#[cfg(test)]
use super::turns::LinkedPlan;
use super::turns::{TangentLink, TurnLimits, TurnParameters};
use std::f64::consts::{PI, TAU};
use std::sync::atomic::AtomicBool;

type XY = [f64; 2];
type XYZ = [f64; 3];

#[derive(Clone, Copy, Debug)]
pub enum EntryFallback {
    None,
    Vertical,
    Ramp {
        length_mm: f64,
        max_drop_per_pass_mm: f64,
    },
    Helix {
        radius_mm: f64,
        max_drop_per_turn_mm: f64,
        chord_error_mm: f64,
    },
}
#[derive(Clone, Copy, Debug)]
pub struct EntryParameters {
    pub prefer_lateral: bool,
    pub max_lateral_mm: f64,
    pub fallback: EntryFallback,
    /// Cota de comienzo independiente; no es una altura de traslado global.
    pub approach_z_mm: f64,
    pub max_axial_mm: f64,
    pub boundary_resolution_mm: f64,
}
#[derive(Clone, Copy, Debug)]
pub struct EntryLimits {
    pub max_points_per_entry: usize,
    pub max_geometry_queries: usize,
    pub max_candidates: usize,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EntryKind {
    Air,
    Lateral,
    Vertical,
    Ramp,
    Helix,
}
#[derive(Clone, Debug, PartialEq)]
pub struct EntryPath {
    pub kind: EntryKind,
    pub points: Vec<XYZ>,
    /// Cambios de direccion que requieren parada; no son instrucciones NC.
    pub stop_at: Vec<usize>,
    /// Primer punto a la Z final. Solo desde aqui se barre material del nivel.
    pub level_start: usize,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DeferredReason {
    PassNotCertified,
    EntryNotFound,
}
#[derive(Clone, Debug, PartialEq)]
pub struct DeferredPass {
    pub start_mm: XY,
    pub pass: DirectedPass,
    pub reason: DeferredReason,
}
#[derive(Clone, Debug, PartialEq)]
pub struct AccessiblePass {
    pub pass: DirectedPass,
    pub points: [XY; 2],
    pub entry: Option<EntryPath>,
    pub link_from_previous: Option<TangentLink>,
    /// Solo material y carga a Z final, no carga del descenso XYZ.
    pub metrics: PassMetrics,
}
#[derive(Clone, Debug, PartialEq)]
pub struct AccessiblePlan {
    pub passes: Vec<AccessiblePass>,
    pub deferred: Vec<DeferredPass>,
    pub initial_material: MaterialAreas,
    pub remaining_at_level: MaterialAreas,
    pub uncertified_intervals: usize,
    pub initial_transit_intervals: usize,
    pub geometry_queries: usize,
    pub entry_candidates: usize,
}

#[derive(Clone, Copy)]
pub(super) struct Context {
    pub(super) z: f64,
    pub(super) top: f64,
    pub(super) radius: f64,
}
#[derive(Clone, Copy)]
pub(super) struct Settings {
    context: Context,
    params: EntryParameters,
    limits: EntryLimits,
    cut_top: f64,
}
#[derive(Default)]
pub(super) struct Budget {
    pub(super) queries: usize,
    pub(super) candidates: usize,
}
fn positive(x: f64) -> bool {
    x.is_finite() && x > 0.0
}
fn xy(p: XYZ) -> XY {
    [p[0], p[1]]
}
fn xyz(p: XY, z: f64) -> XYZ {
    [p[0], p[1], z]
}
fn add(a: XY, b: XY, s: f64) -> XY {
    [a[0] + b[0] * s, a[1] + b[1] * s]
}
fn distance(a: XY, b: XY) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}
fn heading(p: [XY; 2]) -> Result<XY, String> {
    let d = [p[1][0] - p[0][0], p[1][1] - p[0][1]];
    if !p.into_iter().flatten().chain(d).all(f64::is_finite) || (d[0] == 0.0) == (d[1] == 0.0) {
        return Err("Pasada de acceso invalida".into());
    }
    Ok(d.map(|x| if x == 0.0 { 0.0 } else { x.signum() }))
}
fn push<T>(v: &mut Vec<T>, x: T) -> Result<(), String> {
    v.try_reserve(1)
        .map_err(|_| "Memoria insuficiente para accesos Z".to_string())?;
    v.push(x);
    Ok(())
}
impl Settings {
    pub(super) fn boundary_resolution_mm(&self) -> f64 {
        self.params.boundary_resolution_mm
    }
    pub(super) fn cut_top_mm(&self) -> f64 {
        self.cut_top
    }
    pub(super) fn new(
        context: Context,
        params: EntryParameters,
        limits: EntryLimits,
    ) -> Result<Self, String> {
        let fallback_ok = match params.fallback {
            EntryFallback::None | EntryFallback::Vertical => true,
            EntryFallback::Ramp {
                length_mm,
                max_drop_per_pass_mm,
            } => positive(length_mm) && positive(max_drop_per_pass_mm),
            EntryFallback::Helix {
                radius_mm,
                max_drop_per_turn_mm,
                chord_error_mm,
            } => positive(radius_mm) && positive(max_drop_per_turn_mm) && positive(chord_error_mm),
        };
        if !context.z.is_finite()
            || !context.top.is_finite()
            || context.top < context.z
            || !positive(context.radius)
            || !params.approach_z_mm.is_finite()
            || params.approach_z_mm <= context.top
            || !positive(params.max_axial_mm)
            || !positive(params.boundary_resolution_mm)
            || (params.prefer_lateral && !positive(params.max_lateral_mm))
            || !fallback_ok
            || limits.max_points_per_entry < 2
            || limits.max_geometry_queries == 0
            || limits.max_candidates == 0
        {
            return Err("Parametros o presupuesto de acceso invalidos".into());
        }
        let mut cut_top = (context.z + params.max_axial_mm).min(context.top);
        if !cut_top.is_finite() {
            return Err("Cota axial fuera de rango".into());
        }
        if cut_top - context.z > params.max_axial_mm {
            cut_top = cut_top.next_down();
        }
        if cut_top < context.z
            || (context.top > context.z && cut_top == context.z)
            || cut_top - context.z > params.max_axial_mm
        {
            return Err("Paso axial no representable".into());
        }
        Ok(Self {
            context,
            params,
            limits,
            cut_top,
        })
    }
}
pub(super) trait Domain {
    #[cfg(test)]
    fn lateral_slot(&mut self, _a: XY, _b: XY, _cancel: &AtomicBool) -> Result<bool, String> {
        Ok(false)
    }
    #[cfg(not(test))]
    fn lateral_slot(&mut self, a: XY, b: XY, cancel: &AtomicBool) -> Result<bool, String>;
    fn nearby(&self, _end: XY, _limit: f64, _cancel: &AtomicBool) -> Result<Vec<XY>, String> {
        Ok(Vec::new())
    }
    /// Clasificacion a Z final y ausencia de material por encima de cut_top.
    fn classify(
        &mut self,
        a: XY,
        b: XY,
        cut_top: f64,
        cancel: &AtomicBool,
    ) -> Result<(CenterClass, bool), String>;
    /// Evidencia de disco nominal ya barrido. Nunca omite dominio o cota axial.
    fn nominal_clear(&self, _p: XY, _cancel: &AtomicBool) -> Result<bool, String> {
        Ok(false)
    }
    fn areas(&self) -> MaterialAreas;
    fn commit(
        &mut self,
        p: &[XY],
        start: PathStart,
        cancel: &AtomicBool,
    ) -> Result<SweepReport, String>;
}
impl Domain for LevelMaterial<'_, '_> {
    fn lateral_slot(&mut self, a: XY, b: XY, cancel: &AtomicBool) -> Result<bool, String> {
        let d = 2. * self.nominal_radius_mm();
        // Para ataques largos, buscar otra direccion antes de cruzar material intacto.
        if distance(a, b) < 1.5 * d {
            return Ok(false);
        }
        let report = self.preview_path(&[a, b], PathStart::AssumeEntry, cancel)?;
        Ok(slot_at(&report.samples, d).is_some())
    }
    fn nearby(&self, end: XY, limit: f64, cancel: &AtomicBool) -> Result<Vec<XY>, String> {
        self.nearby_sweeps(end, limit, cancel)
    }
    fn classify(
        &mut self,
        a: XY,
        b: XY,
        cut_top: f64,
        cancel: &AtomicBool,
    ) -> Result<(CenterClass, bool), String> {
        self.classify_access_segment(a, b, cut_top, cancel)
    }
    fn nominal_clear(&self, p: XY, cancel: &AtomicBool) -> Result<bool, String> {
        self.nominal_material_clear(p, p, cancel)
    }
    fn areas(&self) -> MaterialAreas {
        LevelMaterial::areas(self)
    }
    fn commit(
        &mut self,
        p: &[XY],
        start: PathStart,
        cancel: &AtomicBool,
    ) -> Result<SweepReport, String> {
        self.commit_path(p, start, cancel)
    }
}
pub(super) fn query(
    domain: &mut impl Domain,
    a: XY,
    b: XY,
    s: Settings,
    budget: &mut Budget,
    cancel: &AtomicBool,
) -> Result<(CenterClass, bool), String> {
    check_cancel(cancel)?;
    if budget.queries >= s.limits.max_geometry_queries {
        return Err("Presupuesto geometrico de accesos agotado".into());
    }
    budget.queries += 1;
    domain.classify(a, b, s.cut_top, cancel)
}
/// Misma cota axial y presupuesto que las consultas de acceso por segmento.
pub(super) fn query_cell(
    domain: &mut LevelMaterial<'_, '_>,
    lo: XY,
    hi: XY,
    s: Settings,
    budget: &mut Budget,
    cancel: &AtomicBool,
) -> Result<(CenterClass, bool), String> {
    check_cancel(cancel)?;
    if budget.queries >= s.limits.max_geometry_queries {
        return Err("Presupuesto geometrico de accesos agotado".into());
    }
    budget.queries += 1;
    domain.classify_access_cell(lo, hi, s.cut_top, cancel)
}

pub(super) fn certify(
    domain: &mut impl Domain,
    a: XY,
    b: XY,
    s: Settings,
    budget: &mut Budget,
    cancel: &AtomicBool,
) -> Result<bool, String> {
    let mut pending = Vec::new();
    push(&mut pending, (a, b))?;
    while let Some((a, b)) = pending.pop() {
        let (class, axial) = query(domain, a, b, s, budget, cancel)?;
        if axial && matches!(class, CenterClass::PossibleCut | CenterClass::Transit) {
            continue;
        }
        let len = distance(a, b);
        if !len.is_finite() {
            return Err("Segmento de acceso fuera de rango".into());
        }
        if len <= s.params.boundary_resolution_mm {
            return Ok(false);
        }
        let mid = std::array::from_fn(|i| a[i] + (b[i] - a[i]) * 0.5);
        if mid == a || mid == b {
            return Err("Subdivision de acceso no representable".into());
        }
        push(&mut pending, (mid, b))?;
        push(&mut pending, (a, mid))?;
    }
    Ok(true)
}
fn candidate(s: Settings, budget: &mut Budget, cancel: &AtomicBool) -> Result<(), String> {
    check_cancel(cancel)?;
    if budget.candidates >= s.limits.max_candidates {
        return Err("Presupuesto de candidatos de entrada agotado".into());
    }
    budget.candidates += 1;
    Ok(())
}
fn point(path: &mut EntryPath, p: XYZ, s: Settings) -> Result<(), String> {
    if !p.into_iter().all(f64::is_finite) {
        return Err("Punto XYZ no finito".into());
    }
    if path.points.last() == Some(&p) {
        return Ok(());
    }
    if path.points.len() >= s.limits.max_points_per_entry {
        return Err("Presupuesto de puntos de entrada agotado".into());
    }
    push(&mut path.points, p)
}
fn begin(kind: EntryKind, p: XY, s: Settings, top: f64) -> Result<EntryPath, String> {
    let mut path = EntryPath {
        kind,
        points: Vec::new(),
        stop_at: Vec::new(),
        level_start: 0,
    };
    point(&mut path, xyz(p, s.params.approach_z_mm), s)?;
    point(&mut path, xyz(p, top), s)?;
    Ok(path)
}
fn stop(path: &mut EntryPath) -> Result<(), String> {
    let i = path.points.len() - 1;
    if path.stop_at.last() != Some(&i) {
        push(&mut path.stop_at, i)?;
    }
    Ok(())
}
fn finish_entry(mut path: EntryPath, end: XY, s: Settings) -> Result<EntryPath, String> {
    if path.points.last() != Some(&xyz(end, s.context.z)) {
        return Err("Entrada no termina en la pasada".into());
    }
    path.level_start = path
        .points
        .iter()
        .position(|p| p[2] == s.context.z)
        .ok_or("Entrada sin nivel final")?;
    // La transicion de descenso a avance XY no se presupone tangente en XYZ.
    if path.kind != EntryKind::Lateral {
        stop(&mut path)?;
    }
    Ok(path)
}
fn bounded_count(value: f64, max: usize) -> Result<usize, String> {
    if !value.is_finite() || value < 1.0 || value >= usize::MAX as f64 || value > max as f64 {
        return Err("Presupuesto de discretizacion de entrada agotado".into());
    }
    Ok(value as usize)
}
fn vertical(end: XY, s: Settings, kind: EntryKind) -> Result<EntryPath, String> {
    let mut p = begin(
        kind,
        end,
        s,
        if kind == EntryKind::Vertical {
            s.cut_top
        } else {
            s.context.z
        },
    )?;
    point(&mut p, xyz(end, s.context.z), s)?;
    finish_entry(p, end, s)
}
fn ramp(
    end: XY,
    start: XY,
    length_drop: f64,
    s: Settings,
    cancel: &AtomicBool,
) -> Result<Option<EntryPath>, String> {
    let depth = s.cut_top - s.context.z;
    if depth == 0.0 {
        return Ok(Some(vertical(end, s, EntryKind::Air)?));
    }
    let mut n = bounded_count(
        (depth / length_drop).ceil().max(1.0),
        s.limits.max_points_per_entry,
    )?;
    if n % 2 == 0 {
        n = n.checked_add(1).ok_or("Numero de rampas fuera de rango")?;
    }
    if n > s.limits.max_points_per_entry.saturating_sub(2) {
        return Err("Presupuesto de rampas agotado".into());
    }
    let mut p = begin(EntryKind::Ramp, start, s, s.cut_top)?;
    stop(&mut p)?;
    for i in 1..=n {
        check_cancel(cancel)?;
        let z = if i == n {
            s.context.z
        } else {
            s.cut_top - depth * (i as f64 / n as f64)
        };
        let previous = p.points.last().unwrap()[2];
        if z >= previous || previous - z > length_drop {
            return Ok(None);
        }
        point(&mut p, xyz(if i % 2 == 1 { end } else { start }, z), s)?;
        stop(&mut p)?;
    }
    Ok(Some(finish_entry(p, end, s)?))
}
fn helix(
    end: XY,
    h: XY,
    sign: f64,
    r: f64,
    drop: f64,
    error: f64,
    s: Settings,
    cancel: &AtomicBool,
) -> Result<Option<EntryPath>, String> {
    let depth = s.cut_top - s.context.z;
    if depth == 0.0 {
        return Ok(Some(vertical(end, s, EntryKind::Air)?));
    }
    let n = bounded_count(
        (depth / drop).ceil().max(1.0),
        s.limits.max_points_per_entry,
    )?;
    let angle = (4.0 * (error / r * 0.5).min(1.0).sqrt().asin()).min(PI / 18.0);
    let steps = bounded_count((TAU / angle).ceil(), s.limits.max_points_per_entry)?;
    if n.checked_mul(steps)
        .is_none_or(|x| x > s.limits.max_points_per_entry.saturating_sub(2))
    {
        return Err("Presupuesto de puntos de helice agotado".into());
    }
    let center = add(end, [-h[1], h[0]], sign * r);
    let radial = [end[0] - center[0], end[1] - center[1]];
    let guard = 1e-6_f64.max(
        256.0
            * f64::EPSILON
            * center
                .into_iter()
                .chain(end)
                .map(f64::abs)
                .fold(r, f64::max),
    );
    if r <= 16.0 * guard || (distance(center, end) - r).abs() > guard {
        return Ok(None);
    }
    let a = radial[1].atan2(radial[0]);
    let mut p = begin(EntryKind::Helix, end, s, s.cut_top)?;
    stop(&mut p)?;
    for turn in 0..n {
        let z0 = p.points.last().unwrap()[2];
        let z1 = if turn + 1 == n {
            s.context.z
        } else {
            s.cut_top - depth * ((turn + 1) as f64 / n as f64)
        };
        if z1 >= z0 || z0 - z1 > drop {
            return Ok(None);
        }
        for j in 1..=steps {
            check_cancel(cancel)?;
            let t = j as f64 / steps as f64;
            let q = if j == steps {
                end
            } else {
                let theta = a + sign * TAU * t;
                add(center, [theta.cos(), theta.sin()], r)
            };
            let z = if j == steps { z1 } else { z0 + (z1 - z0) * t };
            let last = *p.points.last().unwrap();
            if z >= last[2] || distance(xy(last), q) <= guard {
                return Ok(None);
            }
            point(&mut p, xyz(q, z), s)?;
        }
    }
    Ok(Some(finish_entry(p, end, s)?))
}
pub(super) fn entry_certified(
    path: &EntryPath,
    domain: &mut impl Domain,
    s: Settings,
    budget: &mut Budget,
    cancel: &AtomicBool,
) -> Result<bool, String> {
    for pair in path.points.windows(2) {
        if !certify(domain, xy(pair[0]), xy(pair[1]), s, budget, cancel)? {
            return Ok(false);
        }
    }
    Ok(true)
}
/// Consultar primero la geometria y el limite axial inicial. Solo entonces
/// admitir la ausencia nominal certificada por material ya confirmado.
pub(super) fn empty_at(
    domain: &mut impl Domain,
    p: XY,
    s: Settings,
    budget: &mut Budget,
    cancel: &AtomicBool,
) -> Result<bool, String> {
    let (class, axial) = query(domain, p, p, s, budget, cancel)?;
    if !axial {
        return Ok(false);
    }
    match class {
        CenterClass::Transit => Ok(true),
        CenterClass::PossibleCut => domain.nominal_clear(p, cancel),
        _ => Ok(false),
    }
}
pub(super) fn choose_entry(
    p: [XY; 2],
    domain: &mut impl Domain,
    s: Settings,
    budget: &mut Budget,
    cancel: &AtomicBool,
) -> Result<Option<EntryPath>, String> {
    // Evitar que el muestreo radial repetido agote los candidatos de la capa.
    // Al llegar a la mitad del presupuesto se mantienen eje y barridos previos.
    let radial = budget.candidates < s.limits.max_candidates / 2;
    choose_entry_impl(p, heading(p)?, radial, domain, s, budget, cancel)
}
/// Usar la misma busqueda lateral para paralelas y complementos.
pub(super) fn choose_complement_entry(
    p: [XY; 2],
    domain: &mut impl Domain,
    s: Settings,
    budget: &mut Budget,
    cancel: &AtomicBool,
) -> Result<Option<EntryPath>, String> {
    let d = distance(p[0], p[1]);
    if !positive(d) {
        return Err("Direccion complementaria invalida".into());
    }
    let h = [(p[1][0] - p[0][0]) / d, (p[1][1] - p[0][1]) / d];
    choose_entry_impl(p, h, true, domain, s, budget, cancel)
}
fn choose_entry_impl(
    p: [XY; 2],
    h: XY,
    radial: bool,
    domain: &mut impl Domain,
    s: Settings,
    budget: &mut Budget,
    cancel: &AtomicBool,
) -> Result<Option<EntryPath>, String> {
    let end = p[0];
    candidate(s, budget, cancel)?;
    if empty_at(domain, end, s, budget, cancel)? {
        return Ok(Some(vertical(end, s, EntryKind::Air)?));
    }
    if s.params.prefer_lateral {
        // Muestreo de semillas exteriores; no confundir ausencia de candidato con imposibilidad.
        let step = s.context.radius * 0.5;
        let count = (s.params.max_lateral_mm / step).ceil().max(1.0);
        let n = bounded_count(count, s.limits.max_candidates)?;
        for i in 1..=n {
            candidate(s, budget, cancel)?;
            let d = if i == n {
                s.params.max_lateral_mm
            } else {
                step * i as f64
            };
            let start = add(end, h, -d);
            if start == end {
                continue;
            }
            if !empty_at(domain, start, s, budget, cancel)? {
                continue;
            }
            if !certify(domain, start, end, s, budget, cancel)? {
                continue;
            }
            if domain.lateral_slot(start, end, cancel)? {
                continue;
            }
            let mut path = begin(EntryKind::Lateral, start, s, s.context.z)?;
            stop(&mut path)?;
            point(&mut path, xyz(end, s.context.z), s)?;
            return Ok(Some(finish_entry(path, end, s)?));
        }
    }
    // La busqueda lateral no depende del permiso de penetracion.
    if s.params.prefer_lateral {
        for start in domain
            .nearby(end, s.params.max_lateral_mm, cancel)?
            .into_iter()
            .take(24)
        {
            candidate(s, budget, cancel)?;
            if !empty_at(domain, start, s, budget, cancel)?
                || !certify(domain, start, end, s, budget, cancel)?
            {
                continue;
            }
            if domain.lateral_slot(start, end, cancel)? {
                continue;
            }
            let mut path = begin(EntryKind::Lateral, start, s, s.context.z)?;
            stop(&mut path)?;
            point(&mut path, xyz(end, s.context.z), s)?;
            stop(&mut path)?;
            return Ok(Some(finish_entry(path, end, s)?));
        }
    }
    // Buscar un disco previamente libre en varias direcciones, como entryPlan
    // del laboratorio. El ataque sigue siendo corte, nunca un rapido.
    if radial && s.params.prefer_lateral {
        let step = s.context.radius * 0.25;
        let n = bounded_count(
            (s.params.max_lateral_mm / step).ceil().max(1.0),
            s.limits.max_candidates,
        )?;
        for i in 1..=n {
            let d = (step * i as f64).min(s.params.max_lateral_mm);
            for j in 0..16 {
                candidate(s, budget, cancel)?;
                let a = TAU * (j as f64 / 16.0);
                let start = add(end, [a.cos(), a.sin()], d);
                if start == end
                    || !empty_at(domain, start, s, budget, cancel)?
                    || !certify(domain, start, end, s, budget, cancel)?
                {
                    continue;
                }
                if domain.lateral_slot(start, end, cancel)? {
                    continue;
                }
                let mut path = begin(EntryKind::Lateral, start, s, s.context.z)?;
                stop(&mut path)?;
                point(&mut path, xyz(end, s.context.z), s)?;
                // El ataque radial no se presume tangente a la curva.
                stop(&mut path)?;
                return Ok(Some(finish_entry(path, end, s)?));
            }
        }
    }
    match s.params.fallback {
        EntryFallback::None => {}
        EntryFallback::Vertical => {
            candidate(s, budget, cancel)?;
            if certify(domain, end, end, s, budget, cancel)? {
                return Ok(Some(vertical(end, s, EntryKind::Vertical)?));
            }
        }
        EntryFallback::Ramp {
            length_mm,
            max_drop_per_pass_mm,
        } => {
            // Primero el eje de pasada, despues orientaciones cada diez grados.
            for j in 0..36 {
                candidate(s, budget, cancel)?;
                let (sin, cos) = (TAU * ((j / 2) as f64 / 36.0)).sin_cos();
                let dir = [h[0] * cos - h[1] * sin, h[0] * sin + h[1] * cos];
                let start = add(end, dir, if j % 2 == 0 { -length_mm } else { length_mm });
                if start == end || !certify(domain, start, end, s, budget, cancel)? {
                    continue;
                }
                if let Some(path) = ramp(end, start, max_drop_per_pass_mm, s, cancel)? {
                    return Ok(Some(path));
                }
            }
        }
        EntryFallback::Helix {
            radius_mm,
            max_drop_per_turn_mm,
            chord_error_mm,
        } => {
            for sign in [1.0, -1.0] {
                candidate(s, budget, cancel)?;
                if let Some(path) = helix(
                    end,
                    h,
                    sign,
                    radius_mm,
                    max_drop_per_turn_mm,
                    chord_error_mm,
                    s,
                    cancel,
                )? {
                    if entry_certified(&path, domain, s, budget, cancel)? {
                        return Ok(Some(path));
                    }
                }
            }
            // Como entryPlan del laboratorio: si ambos centros tangentes al
            // extremo fallan, probar puntos interiores del mismo intervalo.
            // No cambiar el radio ni el descenso configurados; no introducir
            // alternativas de penetracion que el usuario no haya seleccionado.
            let length = distance(end, p[1]);
            let max_shift = length.min(2.0 * radius_mm + 2.0);
            let step = 0.25;
            let n = bounded_count((max_shift / step).ceil().max(1.0), s.limits.max_candidates)?;
            for i in 1..=n {
                check_cancel(cancel)?;
                let d = (step * i as f64).min(max_shift);
                let q = if d == length { p[1] } else { add(end, h, d) };
                if q == end {
                    continue;
                }
                // El acceso de retorno es corte a nivel y debe estar
                // certificado en geometria y cota axial, igual que la helice.
                candidate(s, budget, cancel)?;
                if !certify(domain, q, end, s, budget, cancel)? {
                    continue;
                }
                for sign in [1.0, -1.0] {
                    candidate(s, budget, cancel)?;
                    if let Some(mut path) = helix(
                        q,
                        [-h[0], -h[1]],
                        sign,
                        radius_mm,
                        max_drop_per_turn_mm,
                        chord_error_mm,
                        s,
                        cancel,
                    )? {
                        // finish_entry de helix ya marca la transicion XYZ/XY
                        // en q. El tramo q -> end se incorpora a level_start;
                        // la inversion al iniciar la pasada exige otra parada.
                        point(&mut path, xyz(end, s.context.z), s)?;
                        let path = finish_entry(path, end, s)?;
                        if entry_certified(&path, domain, s, budget, cancel)? {
                            return Ok(Some(path));
                        }
                    }
                }
            }
        }
    }
    Ok(None)
}
#[cfg(test)]
pub(super) fn replay(
    plan: LinkedPlan,
    domain: &mut impl Domain,
    s: Settings,
    target: f64,
    cancel: &AtomicBool,
) -> Result<AccessiblePlan, String> {
    if !positive(target) || target > 1.0 {
        return Err("Carga objetivo invalida".into());
    }
    let initial = domain.areas();
    let mut out = AccessiblePlan {
        passes: Vec::new(),
        deferred: Vec::new(),
        initial_material: initial,
        remaining_at_level: initial,
        uncertified_intervals: plan.uncertified_intervals,
        initial_transit_intervals: plan.initial_transit_intervals,
        geometry_queries: 0,
        entry_candidates: 0,
    };
    let mut budget = Budget::default();
    let mut previous: Option<XY> = None;
    for p in plan.passes {
        check_cancel(cancel)?;
        heading(p.points)?;
        if !certify(domain, p.points[0], p.points[1], s, &mut budget, cancel)? {
            push(
                &mut out.deferred,
                DeferredPass {
                    start_mm: p.points[0],
                    pass: p.pass,
                    reason: DeferredReason::PassNotCertified,
                },
            )?;
            previous = None;
            continue;
        }
        let mut link = None;
        let mut entry = None;
        let mut points = Vec::new();
        if let (Some(prev), Some(l)) = (previous, p.link_from_previous) {
            if l.points.first() != Some(&prev) || l.points.last() != Some(&p.points[0]) {
                return Err("Enlace previo discontinuo".into());
            }
            let mut ok = true;
            for pair in l.points.windows(2) {
                if !certify(domain, pair[0], pair[1], s, &mut budget, cancel)? {
                    ok = false;
                    break;
                }
            }
            if ok {
                for &q in &l.points {
                    push(&mut points, q)?;
                }
                link = Some(l);
            }
        }
        let start = if link.is_some() {
            PathStart::Continue
        } else {
            let Some(path) = choose_entry(p.points, domain, s, &mut budget, cancel)? else {
                push(
                    &mut out.deferred,
                    DeferredPass {
                        start_mm: p.points[0],
                        pass: p.pass,
                        reason: DeferredReason::EntryNotFound,
                    },
                )?;
                previous = None;
                continue;
            };
            // Solo la parte a Z final: no proyectar la helice o la rampa completa
            // como retirada de material de este nivel.
            for &q in &path.points[path.level_start..] {
                push(&mut points, xy(q))?;
            }
            entry = Some(path);
            PathStart::AssumeEntry
        };
        push(&mut points, p.points[1])?;
        let report = domain.commit(&points, start, cancel)?;
        push(
            &mut out.passes,
            AccessiblePass {
                pass: p.pass,
                points: p.points,
                entry,
                link_from_previous: link,
                metrics: metrics(&report, target, cancel)?,
            },
        )?;
        previous = Some(p.points[1]);
    }
    check_cancel(cancel)?;
    out.geometry_queries = budget.queries;
    out.entry_candidates = budget.candidates;
    out.remaining_at_level = domain.areas();
    Ok(out)
}
// Migracion incremental de chooseStart/lookahead/runRoughing del laboratorio.
// Cada cadena comienza con una entrada certificada en el material vigente.
// Se escoge el giro antes de comprometer la recta; los extremos recortados
// quedan en material dinamico para la recuperacion. No concatenar cadenas XYZ.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct ChainPolicy {
    pub(super) distance_first: bool,
    pub(super) compact: bool,
}
struct ChainNode {
    id: [usize; 2],
    along: [f64; 2],
    across: f64,
    pending: bool,
    neighbors: Vec<usize>,
}
impl ChainNode {
    fn full(&self, axis: super::passes::PassAxis, reverse: bool) -> [XY; 2] {
        let [lo, hi] = self.along;
        let p = [axis.point(lo, self.across), axis.point(hi, self.across)];
        if reverse { [p[1], p[0]] } else { p }
    }
}
enum ChainArrival {
    Entry(EntryPath),
    Link(TangentLink),
}
impl ChainArrival {
    fn start(&self) -> PathStart {
        match self {
            Self::Entry(_) => PathStart::AssumeEntry,
            Self::Link(_) => PathStart::Continue,
        }
    }
    fn prefix(&self) -> Result<Vec<XY>, String> {
        let mut points = Vec::new();
        match self {
            Self::Entry(e) => {
                for &p in &e.points[e.level_start..] {
                    push(&mut points, xy(p))?;
                }
            }
            Self::Link(l) => {
                for &p in &l.points {
                    push(&mut points, p)?;
                }
            }
        }
        Ok(points)
    }
}
struct ChainStart {
    node: usize,
    reverse: bool,
    entry: EntryPath,
    rank: [f64; 6],
}
struct ChainTurn {
    node: usize,
    end: XY,
    link: TangentLink,
    dy: f64,
    loss: f64,
}
fn chain_rank(a: &[f64], b: &[f64]) -> bool {
    a.iter()
        .zip(b)
        .find_map(|(a, b)| {
            if (a - b).abs() <= 1e-7 {
                None
            } else {
                Some(a < b)
            }
        })
        .unwrap_or(false)
}

// Ancho equivalente sobre una ventana de un diametro. Integrar area evita
// confundir ruido de discretizacion o picos cortos con ranurado sostenido.
pub(super) fn slot_at(samples: &[super::material::LoadSample], diameter: f64) -> Option<XY> {
    let (mut head, mut span, mut area, mut offset) = (0, 0., 0., 0.);
    for s in samples {
        span += s.length_mm;
        area += s.removed_estimate_mm2;
        while span > diameter + 1e-9 {
            let a = &samples[head];
            let trim = (span - diameter).min(a.length_mm - offset);
            span -= trim;
            area -= trim * a.load_ratio * diameter;
            offset += trim;
            if offset >= a.length_mm - 1e-10 {
                head += 1;
                offset = 0.;
            }
        }
        if span >= diameter - 1e-9 && area >= 0.95 * diameter * diameter {
            return Some(s.points_mm[1]);
        }
    }
    None
}
struct ChainPreview {
    slot: bool,
    over: f64,
    excess: f64,
    high: f64,
    length: f64,
    removed: f64,
}
fn chain_preview(
    domain: &mut LevelMaterial<'_, '_>,
    points: &[XY],
    start: PathStart,
    target: f64,
    used: &mut usize,
    limit: usize,
    cancel: &AtomicBool,
) -> Result<ChainPreview, String> {
    if *used >= limit {
        return Err("Presupuesto de anticipaciones de cadena agotado".into());
    }
    *used += 1;
    let report = domain.preview_path(points, start, cancel)?;
    let mut m = ChainPreview {
        slot: slot_at(&report.samples, 2. * domain.nominal_radius_mm()).is_some(),
        over: 0.0,
        excess: 0.0,
        high: 0.0,
        length: 0.0,
        removed: report.removed_estimate_mm2,
    };
    for sample in report.samples {
        check_cancel(cancel)?;
        let dl = sample.length_mm;
        if sample.load_ratio > target + 0.05 {
            m.over += dl;
        }
        if sample.load_ratio > 0.95 {
            m.high += dl;
        }
        m.excess += (sample.load_ratio - target).max(0.0) * dl;
        m.length += dl;
    }
    if ![m.over, m.excess, m.high, m.length, m.removed]
        .into_iter()
        .all(f64::is_finite)
    {
        return Err("Prevision de cadena no finita".into());
    }
    Ok(m)
}
fn chain_choose_start(
    nodes: &[ChainNode],
    axis: super::passes::PassAxis,
    sense: PassSense,
    previous: Option<XY>,
    domain: &mut LevelMaterial<'_, '_>,
    s: Settings,
    target: f64,
    policy: ChainPolicy,
    budget: &mut Budget,
    used: &mut usize,
    limit: usize,
    cancel: &AtomicBool,
) -> Result<Option<ChainStart>, String> {
    let mut best: Option<ChainStart> = None;
    // Ordenar por cota inferior para no barrer repetidamente filas lejanas.
    let mut order = Vec::new();
    for (i, n) in nodes.iter().enumerate() {
        check_cancel(cancel)?;
        if n.pending {
            let [a, b] = n.full(axis, false);
            push(
                &mut order,
                (
                    i,
                    previous.map_or(0., |q| distance(q, a).min(distance(q, b))),
                ),
            )?;
        }
    }
    if previous.is_some() && policy.distance_first {
        order.sort_unstable_by(|a, b| a.1.total_cmp(&b.1).then(a.0.cmp(&b.0)));
    }
    for (i, lower) in order {
        check_cancel(cancel)?;
        if policy.distance_first
            && best
                .as_ref()
                .is_some_and(|b| b.rank[0] == 0. && lower > b.rank[1] + 1e-7)
        {
            break;
        }
        let n = &nodes[i];
        for &reverse in match sense {
            PassSense::Unidirectional => &[false][..],
            PassSense::Bidirectional => &[false, true][..],
        } {
            let p = n.full(axis, reverse);
            // El coste incluye el trayecto hasta el inicio y de allí al extremo.
            // La distancia directa es una cota inferior por desigualdad triangular.
            if policy.distance_first
                && let Some(prev) = previous
                && let Some(b) = &best
                && b.rank[0] == 0.
                && distance(prev, p[0]) > b.rank[1] + 1e-7
            {
                continue;
            }
            let Some(entry) = choose_entry(p, domain, s, budget, cancel)? else {
                continue;
            };
            let mut points = Vec::new();
            for &q in &entry.points[entry.level_start..] {
                push(&mut points, xy(q))?;
            }
            push(&mut points, p[1])?;
            let m = chain_preview(
                domain,
                &points,
                PathStart::AssumeEntry,
                target,
                used,
                limit,
                cancel,
            )?;
            let plunge = matches!(
                entry.kind,
                EntryKind::Vertical | EntryKind::Ramp | EntryKind::Helix
            );
            let degree = n.neighbors.iter().filter(|&&j| nodes[j].pending).count();
            let cost = distance(xy(entry.points[0]), p[0])
                + previous.map_or(0.0, |q| distance(q, xy(entry.points[0])));
            // Como chooseStart del laboratorio: evitar penetraciones, penalizar
            // sobrecarga, preferir continuidad topologica y coste de acceso.
            let mut rank = if previous.is_some() && policy.distance_first {
                // Variante distance del HTML. Las cadenas siguen requiriendo
                // entrada certificada: no inventar traslados al nivel final.
                [
                    if plunge { 1.0 } else { 0.0 },
                    cost,
                    m.over,
                    m.excess,
                    -(degree as f64),
                    -m.removed,
                ]
            } else if previous.is_some() {
                [
                    if plunge { 1.0 } else { 0.0 },
                    m.over,
                    m.excess,
                    cost,
                    -(degree as f64),
                    -m.removed,
                ]
            } else {
                [
                    if plunge { 1.0 } else { 0.0 },
                    m.over,
                    m.excess,
                    -(degree as f64),
                    cost,
                    -m.removed,
                ]
            };
            // Prioridad: frente abierto, entrada superior, y solo entonces
            // candidatos con ranura. En este ultimo grupo 1 mm de carga alta
            // pesa como 200 mm de traslado. El replay tiene la ultima palabra.
            if m.slot {
                rank[0] += 2.;
                rank[1] = m.high + 0.005 * cost;
            }
            if best.as_ref().is_none_or(|b| chain_rank(&rank, &b.rank)) {
                best = Some(ChainStart {
                    node: i,
                    reverse,
                    entry,
                    rank,
                });
            }
        }
    }
    Ok(best)
}
fn chain_lookahead(
    current: &ChainNode,
    next: &ChainNode,
    axis: super::passes::PassAxis,
    reverse: bool,
    start: XY,
    domain: &mut LevelMaterial<'_, '_>,
    s: Settings,
    turn: TurnParameters,
    limits: TurnLimits,
    compact: bool,
    budget: &mut Budget,
    turn_queries: &mut usize,
    cancel: &AtomicBool,
) -> Result<Option<(XY, TangentLink, f64)>, String> {
    let along = match axis {
        super::passes::PassAxis::X => 0,
        super::passes::PassAxis::Y => 1,
    };
    let mut lo = current.along[0].max(next.along[0]);
    let mut hi = current.along[1].min(next.along[1]);
    let eps = 1e-4;
    // Dejar una recta no degenerada a ambos lados del giro.
    if reverse {
        hi = hi.min(start[along] - eps).min(next.along[1] - eps);
    } else {
        lo = lo.max(start[along] + eps).max(next.along[0] + eps);
    }
    if hi < lo {
        return Ok(None);
    }
    let direction = heading(current.full(axis, reverse))?;
    let pitch = (current.across - next.across).abs();
    let n = ((hi - lo) / 0.15).ceil().max(1.0);
    if !n.is_finite() || n >= usize::MAX as f64 || n > limits.max_geometry_queries as f64 {
        return Err("Presupuesto de retroceso de giro agotado".into());
    }
    let n = n as usize;
    // Orden del laboratorio: semicirculo, compacto R=pitch/4, R=pitch/8.
    let ratios: &[f64] = if compact { &[0.5, 0.25, 0.125] } else { &[0.5] };
    for &ratio in ratios {
        let radius = pitch * ratio;
        if radius < turn.min_radius_mm {
            continue;
        }
        for j in 0..=n {
            check_cancel(cancel)?;
            if *turn_queries >= limits.max_geometry_queries {
                return Err("Presupuesto geometrico de giros de cadena agotado".into());
            }
            *turn_queries += 1;
            let x = if reverse {
                lo + (hi - lo) * j as f64 / n as f64
            } else {
                hi - (hi - lo) * j as f64 / n as f64
            };
            let a = axis.point(x, current.across);
            let b = axis.point(x, next.across);
            let Some(link) =
                super::turns::compact_aligned(a, b, direction, radius, turn, limits, cancel)?
            else {
                continue;
            };
            let before = budget.queries;
            let mut ok = true;
            for pair in link.points.windows(2) {
                if !certify(domain, pair[0], pair[1], s, budget, cancel)? {
                    ok = false;
                    break;
                }
            }
            let ok = ok
                && certify(domain, start, a, s, budget, cancel)?
                && certify(domain, b, next.full(axis, !reverse)[1], s, budget, cancel)?;
            *turn_queries = (*turn_queries)
                .checked_add(budget.queries - before)
                .ok_or("Contador geometrico fuera de rango")?;
            if *turn_queries > limits.max_geometry_queries {
                return Err("Presupuesto geometrico de giros de cadena agotado".into());
            }
            if ok {
                let a_full = current.full(axis, reverse)[1];
                let b_full = next.full(axis, !reverse)[0];
                let loss = distance(a_full, a) + distance(b_full, b);
                return Ok(Some((a, link, loss)));
            }
        }
    }
    Ok(None)
}

// candidateLinks y anticipated del HTML. La anticipacion usa un prefijo
// continuo sobre el material dinamico real, sin comprometerlo ni simular
// entradas ficticias. Cada giro y cada tramo se certifican antes del preview.
fn chain_candidates(
    nodes: &[ChainNode],
    node: usize,
    axis: super::passes::PassAxis,
    reverse: bool,
    start: XY,
    dy: f64,
    excluded: &[usize],
    domain: &mut LevelMaterial<'_, '_>,
    s: Settings,
    turn: TurnParameters,
    limits: TurnLimits,
    policy: ChainPolicy,
    budget: &mut Budget,
    turn_queries: &mut usize,
    cancel: &AtomicBool,
) -> Result<Vec<ChainTurn>, String> {
    let mut list = Vec::new();
    for &j in &nodes[node].neighbors {
        check_cancel(cancel)?;
        if !nodes[j].pending || excluded.contains(&j) || j == node {
            continue;
        }
        if let Some((end, link, loss)) = chain_lookahead(
            &nodes[node],
            &nodes[j],
            axis,
            reverse,
            start,
            domain,
            s,
            turn,
            limits,
            policy.compact,
            budget,
            turn_queries,
            cancel,
        )? {
            push(
                &mut list,
                ChainTurn {
                    node: j,
                    end,
                    link,
                    dy: (nodes[j].across - nodes[node].across).signum(),
                    loss,
                },
            )?;
        }
    }
    let degree = |c: &ChainTurn| {
        nodes[c.node]
            .neighbors
            .iter()
            .filter(|&&j| nodes[j].pending && j != node && !excluded.contains(&j))
            .count()
    };
    list.sort_by(|a, b| {
        (dy != 0.0 && a.dy != dy)
            .cmp(&(dy != 0.0 && b.dy != dy))
            .then_with(|| a.loss.total_cmp(&b.loss))
            .then_with(|| degree(b).cmp(&degree(a)))
    });
    Ok(list)
}
// Solo se consulta después de confirmar la pasada anterior. El cruce
// requiere espacio libre en toda la huella y dos paradas en los extremos.
fn stopped_row_cross(
    end: XY,
    next: [XY; 2],
    axis: super::passes::PassAxis,
    domain: &mut LevelMaterial<'_, '_>,
    settings: Settings,
    turn: TurnParameters,
    budget: &mut Budget,
    cancel: &AtomicBool,
) -> Result<Option<TangentLink>, String> {
    let along = if axis == super::passes::PassAxis::X { 0 } else { 1 };
    let [arrival, finish] = next;
    if end[along] != arrival[along] || (arrival[along] - finish[along]).abs() <= 2e-6 {
        return Ok(None);
    }
    let length_mm = distance(end, arrival);
    if length_mm == 0.0
        || length_mm > turn.max_link_length_mm
        || !certify(domain, end, arrival, settings, budget, cancel)?
        || !domain.transverse_clear(end, arrival, cancel)?
        || !certify(domain, arrival, next[1], settings, budget, cancel)?
    {
        return Ok(None);
    }
    Ok(Some(TangentLink {
        points: vec![end, arrival],
        radius_mm: None,
        arc_count: 0,
        length_mm,
        stop_at_ends: true,
    }))
}

fn directional_degree(nodes: &[ChainNode], n: usize, dy: f64) -> usize {
    nodes[n]
        .neighbors
        .iter()
        .filter(|&&j| (nodes[j].across - nodes[n].across).signum() == dy)
        .count()
}
fn chain_event(nodes: &[ChainNode], node: usize, c: &ChainTurn) -> bool {
    directional_degree(nodes, node, c.dy) > 1
        || directional_degree(nodes, c.node, -c.dy) > 1
        || directional_degree(nodes, c.node, c.dy) > 1
}
fn append_turn(points: &mut Vec<XY>, c: &ChainTurn) -> Result<(), String> {
    push(points, c.end)?;
    for &p in &c.link.points[1..] {
        push(points, p)?;
    }
    Ok(())
}
fn chain_anticipated(
    choices: Vec<ChainTurn>,
    nodes: &[ChainNode],
    node: usize,
    axis: super::passes::PassAxis,
    reverse: bool,
    dy: f64,
    arrival: &ChainArrival,
    pitch: f64,
    domain: &mut LevelMaterial<'_, '_>,
    s: Settings,
    target: f64,
    turn: TurnParameters,
    limits: TurnLimits,
    policy: ChainPolicy,
    budget: &mut Budget,
    turn_queries: &mut usize,
    previews: &mut usize,
    cancel: &AtomicBool,
) -> Result<Option<ChainTurn>, String> {
    let Some(baseline) = choices.first() else {
        return Ok(None);
    };
    let baseline_loss = baseline.loss;
    let preferred = dy != 0.0 && choices.iter().any(|c| c.dy == dy);
    if !choices
        .iter()
        .any(|c| (!preferred || c.dy == dy) && chain_event(nodes, node, c))
    {
        return Ok(choices.into_iter().next());
    }
    let mut best: Option<(ChainTurn, [f64; 5])> = None;
    for c in choices {
        check_cancel(cancel)?;
        if preferred && c.dy != dy {
            continue;
        }
        let next_start = *c.link.points.last().ok_or("Giro sin extremo")?;
        let follow = chain_candidates(
            nodes,
            c.node,
            axis,
            !reverse,
            next_start,
            c.dy,
            &[node, c.node],
            domain,
            s,
            turn,
            limits,
            policy,
            budget,
            turn_queries,
            cancel,
        )?;
        let mut rank: Option<[f64; 5]> = None;
        // Mismo horizonte de tres pasadas que anticipated(): segundo giro
        // cuando existe, de otro modo terminar la segunda pasada completa.
        for z in follow
            .iter()
            .filter(|z| z.dy == c.dy)
            .map(Some)
            .chain((!follow.iter().any(|z| z.dy == c.dy)).then_some(None))
        {
            check_cancel(cancel)?;
            let mut trial = arrival.prefix()?;
            append_turn(&mut trial, &c)?;
            let loss = if let Some(z) = z {
                append_turn(&mut trial, z)?;
                push(&mut trial, nodes[z.node].full(axis, reverse)[1])?;
                c.loss + z.loss
            } else {
                push(&mut trial, nodes[c.node].full(axis, !reverse)[1])?;
                c.loss
            };
            let m = chain_preview(
                domain,
                &trial,
                arrival.start(),
                target,
                previews,
                limits.max_previews,
                cancel,
            )?;
            let r = [
                if c.loss > baseline_loss + pitch + 1e-6 {
                    1.0
                } else {
                    0.0
                },
                if z.is_some() { 0.0 } else { 1.0 },
                m.high / m.length.max(1e-9),
                m.excess / m.length.max(1e-9),
                loss,
            ];
            if rank.as_ref().is_none_or(|old| chain_rank(&r, old)) {
                rank = Some(r);
            }
        }
        if let Some(r) = rank {
            if best.as_ref().is_none_or(|(_, old)| chain_rank(&r, old)) {
                best = Some((c, r));
            }
        }
    }
    Ok(best.map(|(c, _)| c))
}

/// Encadenamiento del laboratorio sobre los servicios geometricos de Rust.
pub(super) fn plan_chains(
    graph: &super::passes::PassGraph,
    sense: PassSense,
    domain: &mut LevelMaterial<'_, '_>,
    s: Settings,
    target: f64,
    planning: PlanningLimits,
    turn: TurnParameters,
    turn_limits: TurnLimits,
    policy: ChainPolicy,
    cancel: &AtomicBool,
) -> Result<AccessiblePlan, String> {
    if !positive(target)
        || target > 1.0
        || planning.max_intervals == 0
        || planning.max_previews == 0
    {
        return Err("Parametros de cadenas invalidos".into());
    }
    super::turns::validate(turn, turn_limits)?;
    let initial = domain.areas();
    let mut out = AccessiblePlan {
        passes: Vec::new(),
        deferred: Vec::new(),
        initial_material: initial,
        remaining_at_level: initial,
        uncertified_intervals: 0,
        initial_transit_intervals: 0,
        geometry_queries: 0,
        entry_candidates: 0,
    };
    let mut budget = Budget::default();
    let mut nodes = Vec::new();
    let mut rows = Vec::new();
    for (i, row) in graph.rows.iter().enumerate() {
        check_cancel(cancel)?;
        push(&mut rows, nodes.len())?;
        out.uncertified_intervals = out
            .uncertified_intervals
            .checked_add(row.uncertified.len())
            .ok_or("Contador fuera de rango")?;
        for (j, p) in row.intervals.iter().enumerate() {
            if nodes.len() >= planning.max_intervals {
                return Err("Presupuesto de intervalos de cadenas agotado".into());
            }
            let id = [i, j];
            let mut pending = p.possible_cut;
            if !pending {
                out.initial_transit_intervals += 1;
            }
            if pending
                && !certify(
                    domain,
                    graph.axis.point(p.along_mm[0], row.across_mm),
                    graph.axis.point(p.along_mm[1], row.across_mm),
                    s,
                    &mut budget,
                    cancel,
                )?
            {
                pending = false;
                push(
                    &mut out.deferred,
                    DeferredPass {
                        start_mm: graph.axis.point(p.along_mm[0], row.across_mm),
                        pass: DirectedPass { id, reverse: false },
                        reason: DeferredReason::PassNotCertified,
                    },
                )?;
            }
            push(
                &mut nodes,
                ChainNode {
                    id,
                    along: p.along_mm,
                    across: row.across_mm,
                    pending,
                    neighbors: Vec::new(),
                },
            )?;
        }
    }
    for edge in &graph.edges {
        check_cancel(cancel)?;
        let a = rows[edge.from[0]] + edge.from[1];
        let b = rows[edge.to[0]] + edge.to[1];
        push(&mut nodes[a].neighbors, b)?;
        push(&mut nodes[b].neighbors, a)?;
    }
    let mut previous = None;
    let mut start_previews = 0;
    let mut turn_previews = 0;
    let mut turn_queries = 0;
    while nodes.iter().any(|n| n.pending) {
        let Some(seed) = chain_choose_start(
            &nodes,
            graph.axis,
            sense,
            previous,
            domain,
            s,
            target,
            policy,
            &mut budget,
            &mut start_previews,
            planning.max_previews,
            cancel,
        )?
        else {
            break;
        };
        let seed_risk = seed.rank[0] >= 2.;
        let mut node = seed.node;
        let mut reverse = seed.reverse;
        let mut arrival = ChainArrival::Entry(seed.entry);
        let mut dy = 0.0;
        loop {
            check_cancel(cancel)?;
            let mut prefix = arrival.prefix()?;
            let start = *prefix.last().ok_or("Llegada sin puntos")?;
            let full = nodes[node].full(graph.axis, reverse);
            let mut selected = if sense == PassSense::Bidirectional {
                let choices = chain_candidates(
                    &nodes,
                    node,
                    graph.axis,
                    reverse,
                    start,
                    dy,
                    &[node],
                    domain,
                    s,
                    turn,
                    turn_limits,
                    policy,
                    &mut budget,
                    &mut turn_queries,
                    cancel,
                )?;
                chain_anticipated(
                    choices,
                    &nodes,
                    node,
                    graph.axis,
                    reverse,
                    dy,
                    &arrival,
                    graph.pitch_mm.unwrap_or(0.0),
                    domain,
                    s,
                    target,
                    turn,
                    turn_limits,
                    policy,
                    &mut budget,
                    &mut turn_queries,
                    &mut turn_previews,
                    cancel,
                )?
            } else {
                None
            };

            // Un giro puede desembocar en una fila que se prolonga mas alla
            // del lateral abierto. Conservar pendiente la cola de esa fila.

            let mut end = selected.as_ref().map_or(full[1], |c| c.end);
            let mut split = false;
            let along = if graph.axis == super::passes::PassAxis::X {
                0
            } else {
                1
            };
            let d = 2. * domain.nominal_radius_mm();
            let test = match &arrival {
                ChainArrival::Entry(_) => seed_risk,
                ChainArrival::Link(l) => {
                    let prev = out.passes.last().ok_or("Enlace sin pasada precedente")?;
                    let ext = (end[along] - prev.points[0][along]) * if reverse { -1. } else { 1. };
                    ext > 0. || distance(l.points[0], start) > d * 0.5
                }
            };
            if test {
                if turn_previews >= turn_limits.max_previews {
                    return Err("Presupuesto de anticipaciones de giro agotado".into());
                }
                turn_previews += 1;
                let mut check = prefix.clone();
                push(&mut check, end)?;
                let prediction = domain.preview_path(&check, arrival.start(), cancel)?;
                if let Some(hit) = slot_at(&prediction.samples, d) {
                    // Retroceder desde el final de la ventana y exigir avance util.
                    let span =
                        (hit[along] - start[along]) * if reverse { -1. } else { 1. } - 0.55 * d;
                    if span > 0.6 * d && span < distance(start, end) - 1e-4 {
                        end = add(start, heading([start, end])?, span);
                        selected = None;
                        split = true;
                    }
                }
            }
            if distance(start, end) <= 2e-6 {
                return Err("Pasada de cadena degenerada".into());
            }
            push(&mut prefix, end)?;
            let report = domain.commit_path(&prefix, arrival.start(), cancel)?;
            let (entry, link_from_previous) = match arrival {
                ChainArrival::Entry(e) => (Some(e), None),
                ChainArrival::Link(l) => (None, Some(l)),
            };
            push(
                &mut out.passes,
                AccessiblePass {
                    pass: DirectedPass {
                        id: nodes[node].id,
                        reverse,
                    },
                    points: [start, end],
                    entry,
                    link_from_previous,
                    metrics: metrics(&report, target, cancel)?,
                },
            )?;
            if split {
                nodes[node].along[reverse as usize] = end[along];
            } else {
                nodes[node].pending = false;
            }
            previous = Some(end);
            if selected.is_none() && !split && sense == PassSense::Bidirectional {
                let mut fallback = None;
                for &neighbor in &nodes[node].neighbors {
                    if !nodes[neighbor].pending {
                        continue;
                    }
                    let side = (nodes[neighbor].across - nodes[node].across).signum();
                    if fallback.is_some() && side != dy {
                        continue;
                    }
                    let pass = nodes[neighbor].full(graph.axis, !reverse);
                    if let Some(link) = stopped_row_cross(
                        end, pass, graph.axis, domain, s, turn, &mut budget, cancel,
                    )? {
                        fallback = Some(ChainTurn {
                            node: neighbor,
                            end,
                            link,
                            dy: side,
                            loss: 0.0,
                        });
                        if dy == 0.0 || side == dy {
                            break;
                        }
                    }
                }
                selected = fallback;
            }
            let Some(next) = selected else {
                break;
            };
            node = next.node;
            reverse = !reverse;
            dy = next.dy;
            arrival = ChainArrival::Link(next.link);
        }
    }
    for n in nodes.iter().filter(|n| n.pending) {
        push(
            &mut out.deferred,
            DeferredPass {
                start_mm: n.full(graph.axis, false)[0],
                pass: DirectedPass {
                    id: n.id,
                    reverse: false,
                },
                reason: DeferredReason::EntryNotFound,
            },
        )?;
    }
    out.remaining_at_level = domain.areas();
    out.geometry_queries = budget.queries;
    out.entry_candidates = budget.candidates;
    check_cancel(cancel)?;
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::super::material::LoadSample;
    use super::super::turns::LinkedPass;
    use super::*;
    use std::sync::atomic::Ordering;
    #[test]
    fn rough_z_slot_window_tracks_length_and_ignores_short_peaks() {
        let mut samples = Vec::new();
        for i in 0..24 {
            let x = i as f64 / 2.;
            let load = if i < 12 { 0.25 } else { 1. };
            samples.push(LoadSample {
                points_mm: [[x, 0.], [x + 0.5, 0.]],
                length_mm: 0.5,
                removed_estimate_mm2: 3. * load,
                load_ratio: load,
            });
        }
        assert_eq!(slot_at(&samples[..23], 6.), None);
        assert_eq!(slot_at(&samples, 6.), Some([12., 0.]));
    }
    fn settings(fallback: EntryFallback, lateral: bool) -> Settings {
        Settings::new(
            Context {
                z: 4.0,
                top: 10.0,
                radius: 1.0,
            },
            EntryParameters {
                prefer_lateral: lateral,
                max_lateral_mm: 5.0,
                fallback,
                approach_z_mm: 12.0,
                max_axial_mm: 6.0,
                boundary_resolution_mm: 0.025,
            },
            EntryLimits {
                max_points_per_entry: 2000,
                max_geometry_queries: 100_000,
                max_candidates: 1000,
            },
        )
        .unwrap()
    }
    struct Oracle {
        commits: Vec<(Vec<XY>, PathStart)>,
        obstruct: bool,
        high: bool,
        position: Option<XY>,
    }
    impl Oracle {
        fn new() -> Self {
            Self {
                commits: Vec::new(),
                obstruct: false,
                high: false,
                position: None,
            }
        }
    }
    impl Domain for Oracle {
        fn nearby(&self, _: XY, _: f64, _: &AtomicBool) -> Result<Vec<XY>, String> {
            Ok(self.position.into_iter().collect())
        }
        fn nominal_clear(&self, p: XY, _: &AtomicBool) -> Result<bool, String> {
            Ok(self.position == Some(p))
        }
        fn classify(
            &mut self,
            a: XY,
            b: XY,
            _: f64,
            cancel: &AtomicBool,
        ) -> Result<(CenterClass, bool), String> {
            check_cancel(cancel)?;
            let lo = a[0].min(b[0]);
            let hi = a[0].max(b[0]);
            let blocked = self.obstruct && lo <= 10.5 && hi >= 9.5;
            let high = self.high && lo <= 6.5 && hi >= 5.5;
            Ok((
                if blocked {
                    CenterClass::ProtectedModel
                } else if hi < -1.0 || lo > 21.0 {
                    CenterClass::Transit
                } else {
                    CenterClass::PossibleCut
                },
                !high,
            ))
        }
        fn areas(&self) -> MaterialAreas {
            MaterialAreas {
                estimate_mm2: 400.0 - self.commits.len() as f64,
                possible_mm2: 400.0,
            }
        }
        fn commit(
            &mut self,
            p: &[XY],
            start: PathStart,
            _: &AtomicBool,
        ) -> Result<SweepReport, String> {
            if start == PathStart::Continue {
                assert_eq!(self.position, p.first().copied());
            }
            self.commits.push((p.to_vec(), start));
            self.position = p.last().copied();
            Ok(SweepReport {
                entry_estimate_mm2: 0.0,
                samples: vec![LoadSample {
                    points_mm: [[0.0, 0.0], [1.0, 0.0]],
                    length_mm: 1.0,
                    removed_estimate_mm2: 1.0,
                    load_ratio: 0.5,
                }],
                removed_estimate_mm2: 1.0,
                remaining_estimate_mm2: 400.0 - self.commits.len() as f64,
                remaining_possible_mm2: 400.0,
                geometry_queries: 1,
                cell_visits: 1,
            })
        }
    }
    fn choose(p: [XY; 2], s: Settings, o: &mut Oracle) -> Option<EntryPath> {
        choose_entry(p, o, s, &mut Budget::default(), &AtomicBool::new(false)).unwrap()
    }
    fn zero() -> PassMetrics {
        PassMetrics {
            removed_estimate_mm2: 0.0,
            entry_estimate_mm2: 0.0,
            peak_load_ratio: 0.0,
            above_target_mm: 0.0,
            length_mm: 0.0,
            slow_mm: [0.0; 2],
            reduced_after: [false, true],
            high_mm: 0.0,
        }
    }
    fn linked(p: Vec<([XY; 2], Option<TangentLink>)>) -> LinkedPlan {
        let a = MaterialAreas {
            estimate_mm2: 400.0,
            possible_mm2: 400.0,
        };
        LinkedPlan {
            passes: p
                .into_iter()
                .enumerate()
                .map(|(i, (points, link_from_previous))| LinkedPass {
                    pass: DirectedPass {
                        id: [i, 0],
                        reverse: false,
                    },
                    points,
                    link_from_previous,
                    metrics: zero(),
                })
                .collect(),
            initial_material: a,
            hypothetical_remaining: a,
            entry_requirements: 0,
            uncertified_intervals: 0,
            initial_transit_intervals: 0,
            link_previews: 0,
            link_geometry_queries: 0,
        }
    }
    #[test]
    fn rough_z_entries_lab_detects_split_merge_and_next_split() {
        let nodes = [
            ChainNode {
                id: [0, 0],
                along: [0.0, 10.0],
                across: 0.0,
                pending: true,
                neighbors: vec![1],
            },
            ChainNode {
                id: [1, 0],
                along: [0.0, 10.0],
                across: 1.0,
                pending: true,
                neighbors: vec![0, 2, 3],
            },
            ChainNode {
                id: [2, 0],
                along: [0.0, 4.0],
                across: 2.0,
                pending: true,
                neighbors: vec![1],
            },
            ChainNode {
                id: [2, 1],
                along: [6.0, 10.0],
                across: 2.0,
                pending: true,
                neighbors: vec![1],
            },
        ];
        let make = |node, dy| ChainTurn {
            node,
            dy,
            end: [0.0, 0.0],
            loss: 0.0,
            link: TangentLink {
                points: vec![],
                radius_mm: None,
                arc_count: 0,
                stop_at_ends: false,
                length_mm: 0.0,
            },
        };
        assert!(chain_event(&nodes, 0, &make(1, 1.0)));
        assert!(chain_event(&nodes, 1, &make(2, 1.0)));
        assert!(chain_event(&nodes, 2, &make(1, -1.0)));
        assert_eq!(directional_degree(&nodes, 1, 1.0), 2);
    }

    #[test]
    fn rough_z_entries_swept_access_independent_of_fallback() {
        let p = [[8., 3.], [15., 3.]];
        for fallback in [EntryFallback::None, EntryFallback::Vertical] {
            let mut o = Oracle::new();
            o.position = Some([7.21, 4.93]);
            let path = choose(p, settings(fallback, true), &mut o).unwrap();
            assert_eq!(path.kind, EntryKind::Lateral);
            assert_eq!(xy(path.points[0]), o.position.unwrap());
            assert!(o.commits.is_empty());
            o.position = Some([11., 4.93]);
            o.obstruct = true;
            let blocked = choose(p, settings(fallback, true), &mut o);
            assert!(!blocked.is_some_and(|e| e.kind == EntryKind::Lateral));
        }
    }
    #[test]
    fn rough_z_entries_oblique_access_respects_preference() {
        let mut o = Oracle::new();
        let p = [[1., 3.], [1., 8.]];
        assert!(choose(p, settings(EntryFallback::None, false), &mut o).is_none());
        let path = choose(p, settings(EntryFallback::None, true), &mut o).unwrap();
        assert_eq!(path.kind, EntryKind::Lateral);
        assert!(path.points[0][0] < -1.);
        assert_eq!(path.points.last(), Some(&[1., 3., 4.]));
    }
    #[test]
    fn rough_z_entries_lateral_preferred_and_free_start() {
        let mut o = Oracle::new();
        let s = settings(EntryFallback::Vertical, true);
        let p = choose([[-1.0, 3.0], [15.0, 3.0]], s, &mut o).unwrap();
        assert_eq!(p.kind, EntryKind::Lateral);
        assert_eq!(
            p.points,
            vec![[-1.5, 3.0, 12.0], [-1.5, 3.0, 4.0], [-1.0, 3.0, 4.0]]
        );
        assert_eq!(p.level_start, 1);
        assert_eq!(p.stop_at, vec![1]);
        assert_eq!(
            choose([[-2.0, 3.0], [15.0, 3.0]], s, &mut o).unwrap().kind,
            EntryKind::Air
        );
        assert_eq!(
            choose([[8.0, 3.0], [15.0, 3.0]], s, &mut o).unwrap().kind,
            EntryKind::Vertical
        );
    }
    #[test]
    fn rough_z_entries_oblique_ramp_keeps_length_between_barriers() {
        let mut o = Oracle::new();
        o.high = true;
        o.obstruct = true;
        let s = settings(
            EntryFallback::Ramp {
                length_mm: 3.0,
                max_drop_per_pass_mm: 2.0,
            },
            true,
        );
        let path = choose([[8., 3.], [9., 3.]], s, &mut o).unwrap();
        assert_eq!(path.kind, EntryKind::Ramp);
        assert!(path.points[0][1] != 3.0);
        assert!((distance(xy(path.points[0]), [8., 3.]) - 3.).abs() < 1e-10);
        assert!(path.points.iter().all(|q| q[0] > 6.5 && q[0] < 9.5));
    }
    #[test]
    fn rough_z_entries_ramp_reversals_and_helix_both_axes() {
        let mut o = Oracle::new();
        let p = [[8.0, 3.0], [15.0, 3.0]];
        let s = settings(
            EntryFallback::Ramp {
                length_mm: 2.0,
                max_drop_per_pass_mm: 2.0,
            },
            false,
        );
        let r = choose(p, s, &mut o).unwrap();
        assert_eq!(r.kind, EntryKind::Ramp);
        assert_eq!(
            r.points,
            vec![
                [6.0, 3.0, 12.0],
                [6.0, 3.0, 10.0],
                [8.0, 3.0, 8.0],
                [6.0, 3.0, 6.0],
                [8.0, 3.0, 4.0]
            ]
        );
        assert_eq!(r.stop_at, vec![1, 2, 3, 4]);
        let s = settings(
            EntryFallback::Helix {
                radius_mm: 1.0,
                max_drop_per_turn_mm: 2.0,
                chord_error_mm: 0.005,
            },
            false,
        );
        for p in [p, [[3.0, 8.0], [3.0, 15.0]]] {
            let r = choose(p, s, &mut o).unwrap();
            assert_eq!(r.kind, EntryKind::Helix);
            assert_eq!(r.points.last(), Some(&xyz(p[0], 4.0)));
            assert_eq!(r.level_start, r.points.len() - 1);
            let n = (r.points.len() - 2) / 3;
            assert!(n >= 36);
            for i in 1..=3 {
                let p1 = r.points[1 + (i - 1) * n];
                let p2 = r.points[1 + i * n];
                assert_eq!(xy(p1), p[0]);
                assert_eq!(xy(p2), p[0]);
                assert!((p1[2] - p2[2] - 2.0).abs() < 1e-10);
            }
            assert!(r.points.windows(2).all(|p| p[0][2] > p[1][2]));
            let h = heading(p).unwrap();
            let center = add(p[0], [-h[1], h[0]], 1.0);
            for q in r.points[1..].windows(2) {
                let mid = [(q[0][0] + q[1][0]) * 0.5, (q[0][1] + q[1][1]) * 0.5];
                assert!(1.0 - distance(mid, center) <= 0.005 + 1e-10);
            }
        }
    }
    #[test]
    fn rough_z_entries_helix_searches_inside_pass_and_commits_only_level() {
        let s = settings(
            EntryFallback::Helix {
                radius_mm: 1.0,
                max_drop_per_turn_mm: 2.0,
                chord_error_mm: 0.005,
            },
            false,
        );
        let cancel = AtomicBool::new(false);
        // Ambos sentidos X: la banda protegida impide los dos centros
        // originales; hay espacio en el interior del intervalo.
        for p in [[[10.6, 3.0], [18.0, 3.0]], [[9.4, 3.0], [2.0, 3.0]]] {
            let mut o = Oracle::new();
            o.obstruct = true;
            let out = replay(linked(vec![(p, None)]), &mut o, s, 0.5, &cancel).unwrap();
            assert!(out.deferred.is_empty());
            assert_eq!(out.passes.len(), 1);
            let e = out.passes[0].entry.as_ref().unwrap();
            assert_eq!(e.kind, EntryKind::Helix);
            assert_eq!(e.points.last(), Some(&xyz(p[0], 4.0)));
            assert_eq!(e.level_start + 2, e.points.len());
            let q = xy(e.points[e.level_start]);
            assert_eq!(xy(e.points[0]), q);
            assert!(distance(q, p[0]) >= 0.75);
            assert!(distance(q, p[0]) < distance(p[1], p[0]));
            assert!(e.stop_at.contains(&e.level_start));
            assert!(e.stop_at.contains(&(e.points.len() - 1)));
            assert!(
                e.points[..=e.level_start]
                    .windows(2)
                    .all(|p| p[0][2] > p[1][2])
            );
            assert_eq!(
                o.commits,
                vec![(vec![q, p[0], p[1]], PathStart::AssumeEntry)]
            );
            assert!(entry_certified(e, &mut o, s, &mut Budget::default(), &cancel).unwrap());
        }
        // La misma busqueda respeta una banda que supera el limite axial.
        let mut o = Oracle::new();
        o.high = true;
        let p = [[6.6, 3.0], [14.0, 3.0]];
        let e = choose(p, s, &mut o).unwrap();
        assert_eq!(e.kind, EntryKind::Helix);
        assert_eq!(e.points.last(), Some(&xyz(p[0], 4.0)));
        assert!(xy(e.points[e.level_start])[0] > p[0][0]);
        assert!(entry_certified(&e, &mut o, s, &mut Budget::default(), &cancel).unwrap());
        assert!(o.commits.is_empty());
    }
    #[test]
    fn rough_z_entries_helix_interior_does_not_escape_interval_or_ignore_barrier() {
        let s = settings(
            EntryFallback::Helix {
                radius_mm: 1.0,
                max_drop_per_turn_mm: 2.0,
                chord_error_mm: 0.005,
            },
            false,
        );
        let mut o = Oracle::new();
        o.obstruct = true;
        // Intervalo demasiado corto para alejar el centro de la banda.
        assert!(choose([[10.6, 3.0], [10.8, 3.0]], s, &mut o).is_none());
        // No se autoriza el retorno a un extremo dentro de la banda.
        assert!(choose([[10.0, 3.0], [18.0, 3.0]], s, &mut o).is_none());
        assert!(
            choose(
                [[10.6, 3.0], [18.0, 3.0]],
                settings(EntryFallback::None, false),
                &mut o
            )
            .is_none()
        );
        assert!(o.commits.is_empty());
    }
    #[test]
    fn rough_z_entries_rejected_pass_does_not_seed_following_link() {
        let mut o = Oracle::new();
        o.high = true;
        let plan = linked(vec![
            ([[4.0, 3.0], [8.0, 3.0]], None),
            (
                [[8.0, 4.0], [15.0, 4.0]],
                Some(TangentLink {
                    points: vec![[8.0, 3.0], [8.0, 4.0]],
                    radius_mm: None,
                    arc_count: 0,
                    stop_at_ends: false,
                    length_mm: 1.0,
                }),
            ),
            ([[-2.0, 5.0], [4.0, 5.0]], None),
        ]);
        let out = replay(
            plan,
            &mut o,
            settings(EntryFallback::None, false),
            0.5,
            &AtomicBool::new(false),
        )
        .unwrap();
        assert_eq!(out.deferred.len(), 2);
        assert_eq!(out.deferred[0].reason, DeferredReason::PassNotCertified);
        assert_eq!(out.deferred[1].reason, DeferredReason::EntryNotFound);
        assert_eq!(out.passes.len(), 1);
        assert_eq!(
            o.commits,
            vec![(vec![[-2.0, 5.0], [4.0, 5.0]], PathStart::AssumeEntry)]
        );
    }
    #[test]
    fn rough_z_entries_descent_not_projected_and_link_continues() {
        let mut o = Oracle::new();
        let plan = linked(vec![
            ([[8.0, 3.0], [15.0, 3.0]], None),
            (
                [[15.0, 4.0], [18.0, 4.0]],
                Some(TangentLink {
                    points: vec![[15.0, 3.0], [15.0, 4.0]],
                    radius_mm: None,
                    arc_count: 0,
                    stop_at_ends: false,
                    length_mm: 1.0,
                }),
            ),
        ]);
        let out = replay(
            plan,
            &mut o,
            settings(
                EntryFallback::Helix {
                    radius_mm: 1.0,
                    max_drop_per_turn_mm: 2.0,
                    chord_error_mm: 0.005,
                },
                false,
            ),
            0.5,
            &AtomicBool::new(false),
        )
        .unwrap();
        assert!(out.deferred.is_empty());
        assert_eq!(out.passes[0].entry.as_ref().unwrap().kind, EntryKind::Helix);
        assert!(out.passes[1].entry.is_none());
        assert_eq!(
            o.commits,
            vec![
                (vec![[8.0, 3.0], [15.0, 3.0]], PathStart::AssumeEntry),
                (
                    vec![[15.0, 3.0], [15.0, 4.0], [18.0, 4.0]],
                    PathStart::Continue
                )
            ]
        );
    }
    #[test]
    fn rough_z_entries_axial_bound_uses_whole_irregular_cells() {
        use super::super::{Level, LevelInputs, MaterialInput};
        use cam_libre_visor::cam_geometry::tool_profile::CutterGeometry;
        use cam_libre_visor::cam_inputs::{AreaXY, Bounds};
        let stock = Bounds {
            min: [0.0; 3],
            max: [20.0, 20.0, 10.0],
        };
        let h = [6.0, 10.0];
        let cancel = AtomicBool::new(false);
        let level = Level::new(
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
                material: MaterialInput::UpperHeightCells {
                    cells: [2, 1],
                    upper_z: &h,
                },
            },
            &cancel,
        )
        .unwrap();
        assert!(
            level
                .axial_clear_region([5.0, 10.0], 0.0, 6.0, &cancel)
                .unwrap()
        );
        assert!(
            !level
                .axial_clear_region([15.0, 10.0], 0.0, 6.0, &cancel)
                .unwrap()
        );
        assert!(
            !level
                .axial_clear_region([9.5, 10.0], 0.0, 6.0, &cancel)
                .unwrap()
        );
        assert!(
            !level
                .axial_clear_region([5.0, 10.0], 5.0, 6.0, &cancel)
                .unwrap()
        );
        assert!(
            level
                .axial_clear_region([15.0, 10.0], 0.0, 10.0, &cancel)
                .unwrap()
        );
    }
    #[test]
    fn rough_z_entries_reject_crossing_and_budget_or_cancel() {
        let mut o = Oracle::new();
        o.obstruct = true;
        let s = settings(EntryFallback::None, false);
        let cancel = AtomicBool::new(false);
        assert!(
            !certify(
                &mut o,
                [8.0, 3.0],
                [12.0, 3.0],
                s,
                &mut Budget::default(),
                &cancel
            )
            .unwrap()
        );
        let limited = Settings {
            limits: EntryLimits {
                max_geometry_queries: 1,
                ..s.limits
            },
            ..s
        };
        assert!(
            certify(
                &mut o,
                [8.0, 3.0],
                [12.0, 3.0],
                limited,
                &mut Budget::default(),
                &cancel
            )
            .is_err()
        );
        cancel.store(true, Ordering::Relaxed);
        assert!(
            choose_entry(
                [[8.0, 3.0], [15.0, 3.0]],
                &mut o,
                s,
                &mut Budget::default(),
                &cancel
            )
            .is_err()
        );
        assert!(o.commits.is_empty());
    }
}

#[cfg(all(test, windows))]
pub(super) fn check_with_real_geometry(g: &mut LevelGeometry<'_>, cancel: &AtomicBool) {
    let (z, top, radius) = g.access_context(cancel).unwrap();
    let s = Settings::new(
        Context { z, top, radius },
        EntryParameters {
            prefer_lateral: true,
            max_lateral_mm: 5.0,
            fallback: EntryFallback::None,
            approach_z_mm: 12.0,
            max_axial_mm: 6.0,
            boundary_resolution_mm: 0.025,
        },
        EntryLimits {
            max_points_per_entry: 2000,
            max_geometry_queries: 100_000,
            max_candidates: 1000,
        },
    )
    .unwrap();
    let mut m = g
        .level_material(
            MaterialParameters {
                cell_mm: 0.1,
                load_sample_mm: 0.5,
                boundary_resolution_mm: 0.025,
            },
            MaterialLimits {
                max_cells: 100_000,
                max_cell_visits: 1_000_000,
                max_samples: 2000,
                max_geometry_queries: 100_000,
                max_saved_segments: 2000,
            },
            cancel,
        )
        .unwrap();
    let mut budget = Budget::default();
    assert!(certify(&mut m, [-2.0, 3.0], [22.0, 3.0], s, &mut budget, cancel).unwrap());
    assert!(!certify(&mut m, [5.0, 10.0], [17.0, 10.0], s, &mut budget, cancel).unwrap());
    let lower = Settings { cut_top: 8.0, ..s };
    assert!(!certify(&mut m, [-2.0, 3.0], [22.0, 3.0], lower, &mut budget, cancel).unwrap());
    let entry = choose_entry([[-1.0, 3.0], [22.0, 3.0]], &mut m, s, &mut budget, cancel)
        .unwrap()
        .unwrap();
    assert_eq!(entry.kind, EntryKind::Lateral);
    assert_eq!(entry.points.last(), Some(&[-1.0, 3.0, 4.0]));
    let before = m.areas();
    assert!(before.estimate_mm2 > 0.0);
    assert!(!certify(&mut m, [5.0, 10.0], [17.0, 10.0], s, &mut budget, cancel).unwrap());
    assert_eq!(m.areas(), before);
    // La entrada en espacio previamente mecanizado requiere tambien dominio
    // geometrico y axial vigente. Un barrido hipotetico no basta.
    let p = [5.0, 3.0];
    assert!(!empty_at(&mut m, p, s, &mut budget, cancel).unwrap());
    m.commit_path(&[[-2.0, 3.0], [22.0, 3.0]], PathStart::AssumeEntry, cancel)
        .unwrap();
    assert!(empty_at(&mut m, p, s, &mut budget, cancel).unwrap());
    assert!(!empty_at(&mut m, p, lower, &mut budget, cancel).unwrap());
    let e = choose_entry([p, [6.0, 3.0]], &mut m, s, &mut budget, cancel)
        .unwrap()
        .unwrap();
    assert_eq!(e.kind, EntryKind::Air);
    let cross_turn = TurnParameters {
        min_radius_mm: 0.5,
        chord_error_mm: 0.01,
        max_link_length_mm: 5.0,
    };
    let cross = |m: &mut LevelMaterial<'_, '_>, x, finish| {
        stopped_row_cross(
            [x, 3.0],
            [[x, 3.5], [finish, 3.5]],
            super::passes::PassAxis::X,
            m,
            s,
            cross_turn,
            &mut Budget::default(),
            cancel,
        )
        .unwrap()
    };
    // Las filas separadas 0,5 mm no admiten el radio tangente mínimo.
    // El cruce exterior mantiene ambas paradas. Detrás del disco previo,
    // a x=5, todavía hay material dentro de la cápsula transversal.
    let link = cross(&mut m, 23.0, -2.0).unwrap();
    assert_eq!(link.points, [[23.0, 3.0], [23.0, 3.5]]);
    assert!(link.stop_at_ends);
    assert!(cross(&mut m, 5.0, -2.0).is_none());
    drop(m);
    // Integracion real: el nuevo plan no presupone entradas ni enlaces.
    let graph = g
        .build_pass_graph(
            super::passes::PassParameters {
                axis: super::passes::PassAxis::X,
                max_step_percent: 50.0,
                boundary_resolution_mm: 0.025,
            },
            PassLimits {
                max_rows: 100,
                max_queries: 100_000,
                max_edges: 1000,
            },
            cancel,
        )
        .unwrap();
    let mut m = g
        .level_material(
            MaterialParameters {
                cell_mm: 0.25,
                load_sample_mm: 0.5,
                boundary_resolution_mm: 0.005,
            },
            MaterialLimits {
                max_cells: 100_000,
                max_cell_visits: 1_000_000,
                max_samples: 5000,
                max_geometry_queries: 100_000,
                max_saved_segments: 5000,
            },
            cancel,
        )
        .unwrap();
    let s = Settings {
        limits: EntryLimits {
            max_candidates: 20_000,
            max_geometry_queries: 500_000,
            ..s.limits
        },
        ..s
    };
    let plan = plan_chains(
        &graph,
        PassSense::Bidirectional,
        &mut m,
        s,
        0.5,
        PlanningLimits {
            max_intervals: 1000,
            max_previews: 10_000,
        },
        TurnParameters {
            min_radius_mm: 10.0,
            chord_error_mm: 0.005,
            max_link_length_mm: 50.0,
        },
        TurnLimits {
            max_points_per_link: 1000,
            max_geometry_queries: 400_000,
            max_previews: 10_000,
        },
        ChainPolicy {
            distance_first: false,
            compact: true,
        },
        cancel,
    )
    .unwrap();
    assert!(plan.passes.iter().any(|p| p.link_from_previous.as_ref().is_some_and(|link| link.stop_at_ends)));
    assert!(plan.remaining_at_level.estimate_mm2 < plan.initial_material.estimate_mm2);
    let mut prev = None;
    for p in &plan.passes {
        match (&p.entry, &p.link_from_previous) {
            (Some(e), None) => assert_eq!(e.points.last().copied(), Some(xyz(p.points[0], z))),
            (None, Some(l)) => {
                assert_eq!(l.points.first().copied(), prev);
                assert_eq!(l.points.last().copied(), Some(p.points[0]));
            }
            _ => panic!("Acceso de cadena ambiguo"),
        }
        prev = Some(p.points[1]);
    }
}
