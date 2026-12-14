//! Accesos locales XYZ para un nivel nominal. No genera transiciones entre
//! cadenas ni certifica maquina, portaherramientas o material fisico.
use super::check_cancel;
use super::material::{
    LevelMaterial, MaterialAreas, MaterialLimits, MaterialParameters, PathStart, SweepReport,
};
use super::passes::{PassLimits, PassParameters};
use super::planning::{DirectedPass, PassMetrics, PassSense, PlanningLimits, metrics};
use super::turns::{LinkedPlan, TangentLink, TurnLimits, TurnParameters};
use super::{CenterClass, LevelGeometry};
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
#[derive(Debug, PartialEq)]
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
#[derive(Debug, PartialEq)]
pub struct DeferredPass {
    pub pass: DirectedPass,
    pub reason: DeferredReason,
}
#[derive(Debug, PartialEq)]
pub struct AccessiblePass {
    pub pass: DirectedPass,
    pub points: [XY; 2],
    pub entry: Option<EntryPath>,
    pub link_from_previous: Option<TangentLink>,
    /// Solo material y carga a Z final, no carga del descenso XYZ.
    pub metrics: PassMetrics,
}
#[derive(Debug, PartialEq)]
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
    /// Clasificacion a Z final y ausencia de material por encima de cut_top.
    fn classify(
        &mut self,
        a: XY,
        b: XY,
        cut_top: f64,
        cancel: &AtomicBool,
    ) -> Result<(CenterClass, bool), String>;
    fn areas(&self) -> MaterialAreas;
    fn commit(
        &mut self,
        p: &[XY],
        start: PathStart,
        cancel: &AtomicBool,
    ) -> Result<SweepReport, String>;
}
impl Domain for LevelMaterial<'_, '_> {
    fn classify(
        &mut self,
        a: XY,
        b: XY,
        cut_top: f64,
        cancel: &AtomicBool,
    ) -> Result<(CenterClass, bool), String> {
        self.classify_access_segment(a, b, cut_top, cancel)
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
fn query(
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
fn entry_certified(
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
pub(super) fn choose_entry(
    p: [XY; 2],
    domain: &mut impl Domain,
    s: Settings,
    budget: &mut Budget,
    cancel: &AtomicBool,
) -> Result<Option<EntryPath>, String> {
    let end = p[0];
    let h = heading(p)?;
    candidate(s, budget, cancel)?;
    if query(domain, end, end, s, budget, cancel)? == (CenterClass::Transit, true) {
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
            if query(domain, start, start, s, budget, cancel)? != (CenterClass::Transit, true) {
                continue;
            }
            if !certify(domain, start, end, s, budget, cancel)? {
                continue;
            }
            let mut path = begin(EntryKind::Lateral, start, s, s.context.z)?;
            stop(&mut path)?;
            point(&mut path, xyz(end, s.context.z), s)?;
            return Ok(Some(finish_entry(path, end, s)?));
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
            for sign in [-1.0, 1.0] {
                candidate(s, budget, cancel)?;
                let start = add(end, h, sign * length_mm);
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
        }
    }
    Ok(None)
}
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
impl LevelGeometry<'_> {
    /// Repite el orden y enlaces candidatos desde material inicial fresco. Las
    /// entradas aceptadas son locales; falta planificar traslados entre cadenas.
    pub fn plan_accessible_passes(
        &mut self,
        pass_params: PassParameters,
        pass_limits: PassLimits,
        material_params: MaterialParameters,
        material_limits: MaterialLimits,
        sense: PassSense,
        planning_limits: PlanningLimits,
        turn_params: TurnParameters,
        turn_limits: TurnLimits,
        entry_params: EntryParameters,
        entry_limits: EntryLimits,
        cancel: &AtomicBool,
    ) -> Result<AccessiblePlan, String> {
        let (z, top, radius) = self.access_context(cancel)?;
        let s = Settings::new(Context { z, top, radius }, entry_params, entry_limits)?;
        let plan = self.plan_linked_passes(
            pass_params,
            pass_limits,
            material_params,
            material_limits,
            sense,
            planning_limits,
            turn_params,
            turn_limits,
            cancel,
        )?;
        let mut domain = self.level_material(material_params, material_limits, cancel)?;
        replay(
            plan,
            &mut domain,
            s,
            pass_params.max_step_percent / 100.0,
            cancel,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::super::material::LoadSample;
    use super::super::turns::LinkedPass;
    use super::*;
    use std::sync::atomic::Ordering;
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
}
