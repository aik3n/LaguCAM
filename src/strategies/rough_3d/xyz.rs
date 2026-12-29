//! Ejecutor experimental de bruto original completo en XY, fresa plana.
//! Cada capa se reconstruye con el montaje y la evidencia del barrido anterior.
//! No es una certificacion de colisiones, mango, portaherramientas ni maquina.
use super::{
    rough_3d_clearing as clearing, rough_3d_compensation as compensation,
    rough_3d_levels as levels, rough_3d_quality as quality, rough_3d_regions as regions,
};
use cam_libre_visor::{
    cam_geometry::zgrid::Grid,
    cam_inputs::{AreaXY, Bounds},
    toolpath_links::{PlannedMove, PlannedMoveKind as K, PlannedToolpath},
    toolpath_validation::validate_planned_toolpath_cancelable,
};
use compensation::Envelope;
use regions::Vertex;
use std::{mem::size_of, sync::atomic::{AtomicBool, Ordering}};

#[derive(Clone, Copy, Debug)]
pub(crate) struct Setup<'a> {
    pub stock: Bounds,
    pub workspace: AreaXY,
    pub obstacles: &'a [Bounds],
    pub floor_z: f64,
    pub clearance_z: f64,
    pub cutter_length_mm: f64,
    pub axial_mm: f64,
    pub pitch_mm: f64,
    pub ramp_angle_deg: f64,
    pub entry_feed_mm_min: f64,
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct Limits {
    /// Presupuesto por fase geometrica, no RSS ni suma de fases.
    pub stage_bytes: usize,
    /// Buffers persistentes del ejecutor, excluye mapa objetivo y trayectoria.
    pub state_bytes: usize,
    pub compensation_work: u64,
    pub quality_work: u64,
    pub max_levels: usize,
    pub max_edges: usize,
    pub max_bands: usize,
    pub max_moves: usize,
    pub max_ramp_turns: usize,
    /// Cota de visitas de celdas y cajas al preparar dominios.
    pub max_mount_work: u64,
}

#[derive(Debug, Default)]
pub(crate) struct Stats {
    pub levels: usize,
    pub empty_levels: usize,
    pub loops: usize,
    pub ramp_turns: usize,
    pub ramp_entries: usize,
    pub lateral_entries: usize,
    pub local_links: usize,
    pub retracts: usize,
    pub length_link_cut_mm: f64,
    pub blocked_mount: usize,
    pub blocked_axial: usize,
    pub free_cells: usize,
    pub uncovered_free: usize,
    pub whole_uncovered_free: usize,
    /// Celdas de bruto no acreditadas a la cota final, incluye modelo protegido.
    pub final_stock_not_swept: usize,
    pub length_cut_mm: f64,
    pub length_entry_mm: f64,
    pub length_transfer_mm: f64,
    pub length_retract_mm: f64,
}
#[derive(Debug)]
pub(crate) struct Execution {
    pub path: PlannedToolpath,
    pub stats: Stats,
}

fn check(c: &AtomicBool) -> Result<(), String> {
    if c.load(Ordering::Relaxed) { Err("Ejecutor 3D cancelado".into()) } else { Ok(()) }
}
fn finite_bounds(b: Bounds) -> bool {
    (0..3).all(|a| b.min[a].is_finite() && b.max[a].is_finite() && b.min[a] < b.max[a]
        && (b.max[a]-b.min[a]).is_finite())
}
fn positive(x: f64) -> bool { x.is_finite() && x>0. }
fn reserve<T>(n: usize, left: &mut usize) -> Result<Vec<T>,String> {
    if n.checked_mul(size_of::<T>()).is_none_or(|b| b>*left) {return Err("Presupuesto de estado 3D excedido".into());}
    let mut v=Vec::new();
    v.try_reserve_exact(n).map_err(|_| "Memoria insuficiente para ejecutor 3D")?;
    *left=left.checked_sub(v.capacity().checked_mul(size_of::<T>()).ok_or("Memoria 3D fuera de rango")?)
        .ok_or("Capacidad de estado 3D excedida")?;
    Ok(v)
}
fn bit(mask: &[u64], i: usize) -> bool { mask[i/64] & (1u64<<(i%64)) != 0 }
// Dilatacion binaria exacta de celdas cerradas. Para cada fila basta la
// semilla horizontal mas cercana: su intervalo vertical contiene los de
// todas las demas semillas de esa fila. Dos barridos verticales por filas
// propagan la union de intervalos sin recorrer un disco por cada celda.
fn axial_mask(stock: &[u8], swept: &[u64], [w,h]: [usize;2], step: f64,
    radius: f64, limits: Limits, c: &AtomicBool) -> Result<Option<Vec<u64>>,String> {
    check(c)?;
    let n=w.checked_mul(h).ok_or("Dimension de mascara axial fuera de rango")?;
    if w==0 || h==0 || w>1_000_000_000 || h>1_000_000_000 || n!=stock.len()
        || swept.len()!=n.div_ceil(64) || !positive(step) || !positive(radius) {
        return Err("Entradas de mascara axial invalidas".into());
    }
    let mut any=false;
    for i in 0..n {
        if i%4096==0 {check(c)?;}
        if stock[i]!=0 && !bit(swept,i) {any=true;break;}
    }
    if !any {return Ok(None);}
    // Mismo radio y redondeos hacia arriba que compensate(), sin allowance.
    let rc=(radius.next_up()/step).next_up().next_up();
    if !rc.is_finite() {return Err("Radio axial no representable".into());}
    let reach=(rc.floor() as usize).saturating_add(1).min(w-1);
    let work=(n as u64).checked_mul(7).and_then(|v|v.checked_add((reach as u64+1)*33))
        .ok_or("Trabajo axial fuera de rango")?;
    if work>limits.compensation_work {return Err(format!("Mascara axial requiere {work} unidades; presupuesto {}",limits.compensation_work));}
    let mut left=limits.stage_bytes;
    let mut spans=reserve::<u32>(reach+1,&mut left)?;
    for dx in 0..=reach {
        if dx%4096==0 {check(c)?;}
        let u=dx.saturating_sub(1) as f64;
        let mut a=0usize;
        let mut b=(rc.floor() as usize).saturating_add(1).min(h-1);
        while a<b {
            let mid=a+(b-a).div_ceil(2);
            if u.hypot(mid.saturating_sub(1) as f64)<=rc {a=mid;} else {b=mid-1;}
        }
        // 0 = sin semilla; 1 = solo la propia fila.
        spans.push((a+1) as u32);
    }
    let mut vertical=reserve::<u32>(n,&mut left)?;
    let mut remaining=reserve::<u32>(w,&mut left)?;
    let mut result=reserve::<u64>(n.div_ceil(64),&mut left)?;
    while vertical.len()<n {check(c)?;vertical.resize((vertical.len()+4096).min(n),0);}
    remaining.resize(w,0);
    while result.len()<n.div_ceil(64) {check(c)?;result.resize((result.len()+4096).min(n.div_ceil(64)),0);}
    for y in 0..h {
        check(c)?;
        let row=y*w;
        let mut nearest=None;
        for x in 0..w {
            if x%4096==0 {check(c)?;}
            let i=row+x;
            if stock[i]!=0 && !bit(swept,i) {nearest=Some(x);}
            if let Some(p)=nearest {let dx=x-p;if dx<=reach {vertical[i]=spans[dx];}}
        }
        nearest=None;
        for x in (0..w).rev() {
            if x%4096==0 {check(c)?;}
            let i=row+x;
            if stock[i]!=0 && !bit(swept,i) {nearest=Some(x);}
            if let Some(p)=nearest {let dx=p-x;if dx<=reach {vertical[i]=vertical[i].max(spans[dx]);}}
        }
    }
    // Cada semilla extiende su intervalo en ambos sentidos. El contador
    // por columna guarda el alcance maximo de las semillas ya visitadas.
    for y in 0..h {
        check(c)?;
        for x in 0..w {
            if x%4096==0 {check(c)?;}
            let i=y*w+x;
            remaining[x]=remaining[x].saturating_sub(1).max(vertical[i]);
            if remaining[x]!=0 {result[i/64]|=1u64<<(i%64);}
        }
    }
    remaining.fill(0);
    for y in (0..h).rev() {
        check(c)?;
        for x in 0..w {
            if x%4096==0 {check(c)?;}
            let i=y*w+x;
            remaining[x]=remaining[x].saturating_sub(1).max(vertical[i]);
            if remaining[x]!=0 {result[i/64]|=1u64<<(i%64);}
        }
    }
    Ok(Some(result))
}

fn add_count(n: &mut usize, a: usize) -> Result<(),String> {
    *n=n.checked_add(a).ok_or("Contador 3D fuera de rango")?; Ok(())
}
fn coord(m: &Envelope, v: Vertex) -> [f64;2] {
    [m.source_origin[0]+(f64::from(v.x)-m.padding[0] as f64)*m.step_mm,
     m.source_origin[1]+(f64::from(v.y)-m.padding[2] as f64)*m.step_mm]
}
fn point(xy: [f64;2], z: f64) -> [f64;3] { [xy[0],xy[1],z] }
fn length(a: [f64;3], b: [f64;3]) -> f64 { (a[0]-b[0]).hypot(a[1]-b[1]).hypot(a[2]-b[2]) }
fn xy_length(a: [f64;2], b: [f64;2]) -> f64 { (a[0]-b[0]).hypot(a[1]-b[1]) }
fn overlap(lo: [f64;2], hi: [f64;2], b: Bounds, r: f64) -> bool {
    (0..2).all(|a| hi[a]>=b.min[a]-r && lo[a]<=b.max[a]+r)
}
fn cell(m: &Envelope,i:usize)->([f64;2],[f64;2]) {
    let w=m.dimensions[0]; let (x,y)=((i%w) as u32,(i/w) as u32);
    (coord(m,Vertex{x,y}),coord(m,Vertex{x:x+1,y:y+1}))
}
fn guard(m: &Envelope, s: Setup<'_>) -> f64 {
    let hi=coord(m,Vertex{x:m.dimensions[0] as u32,y:m.dimensions[1] as u32});
    let lo=coord(m,Vertex{x:0,y:0});
    let mut scale=1f64;
    for v in lo.into_iter().chain(hi).chain(s.stock.min).chain(s.stock.max)
        .chain([s.workspace.x_min,s.workspace.x_max,s.workspace.y_min,s.workspace.y_max]) {
        scale=scale.max(v.abs());
    }
    for b in s.obstacles {for v in b.min.into_iter().chain(b.max) {scale=scale.max(v.abs());}}
    128.*f64::EPSILON*scale
}
fn emit(out: &mut Execution, kind: K, a: [f64;3], b: [f64;3], pass: usize,
    feed: Option<f64>, max: usize, c: &AtomicBool) -> Result<(),String> {
    check(c)?;
    if a==b {return Ok(());}
    let len=length(a,b);
    if !len.is_finite() || len<=0. || out.path.moves.last().is_some_and(|p| p.to!=a) {
        return Err("Movimiento XYZ discontinuo o no representable".into());
    }
    let v=&mut out.path.moves;
    if v.len()>=max {return Err("Presupuesto de movimientos 3D excedido".into());}
    if v.len()==v.capacity() {
        let want=v.capacity().saturating_mul(2).max(64).min(max);
        v.try_reserve_exact(want-v.len()).map_err(|_| "Memoria insuficiente para movimientos 3D")?;
        if v.capacity()>max {return Err("Capacidad de movimientos 3D excedida".into());}
    }
    v.push(PlannedMove{kind,from:a,to:b,pass_index:pass,feed_mm_min:feed,stop_after:false});
    let total=match kind {
        K::Cutting=>&mut out.stats.length_cut_mm,
        K::Approach=>&mut out.stats.length_entry_mm,
        K::Retract=>&mut out.stats.length_retract_mm,
        _=>&mut out.stats.length_transfer_mm,
    };
    *total+=len;
    if !total.is_finite() {return Err("Longitud XYZ fuera de rango".into());}
    Ok(())
}

// Solo se acepta un descenso vertical directo si el disco completo queda
// fuera del bruto. El dominio del nivel protege tambien modelo y montaje.
fn outside_stock(xy: [f64;2], s: Setup<'_>, radius: f64) -> bool {
    (0..2).any(|a| xy[a] < s.stock.min[a]-radius || xy[a] > s.stock.max[a]+radius)
}
fn retract(out: &mut Execution, s: Setup<'_>, limits: Limits, c: &AtomicBool) -> Result<(),String> {
    let p=out.path.moves.last().ok_or("Retirada sin posicion 3D")?.to;
    if p[2]!=s.clearance_z {
        emit(out,K::Retract,p,[p[0],p[1],s.clearance_z],out.stats.loops.saturating_sub(1),
            Some(s.entry_feed_mm_min),limits.max_moves,c)?;
        add_count(&mut out.stats.retracts,1)?;
    }
    Ok(())
}

// El modo de referencia solo se usa en las regresiones A/B. Ambos modos
// ejecutan los mismos anillos completos a Z final y comparten la evidencia.
fn execute_ring(out:&mut Execution, m:&Envelope, v:&[Vertex], top:f64, z:f64,
    s:Setup<'_>, limits:Limits,c:&AtomicBool, radius:f64, optimize:bool,
    last:&mut Option<Vertex>, link_work:&mut u64)->Result<(),String> {
    if v.len()<3 {return Err("Anillo XYZ degenerado".into());}
    let pass=out.stats.loops;
    let previous=out.path.moves.last().map(|p|p.to);
    let mut first=0;
    let mut nearest=f64::INFINITY;
    let mut exterior=None;
    let mut exterior_dist=f64::INFINITY;
    for (i,&a) in v.iter().enumerate() {
        if i%4096==0 {check(c)?;}
        let xy=coord(m,a);
        let d=previous.map_or(0.,|p|xy_length([p[0],p[1]],xy));
        if d<nearest {nearest=d;first=i;}
        if optimize && outside_stock(xy,s,radius) && d<exterior_dist {
            exterior=Some(i);exterior_dist=d;
        }
    }
    // Un enlace corto puede cortar material: nunca se etiqueta como vacio.
    // No se permiten atajos por contactos diagonales puramente puntuales.
    let mut linked=false;
    if optimize && let Some(a)=*last {
        let b=v[first];
        if a==b || (nearest<=s.pitch_mm && quality::link_allowed(m,z,a,b,link_work,c)?) {
            let p=previous.ok_or("Enlace sin posicion 3D")?;
            if p!=point(coord(m,a),z) {return Err("Identidad de enlace 3D incoherente".into());}
            let q=point(coord(m,b),z);
            emit(out,K::Cutting,p,q,pass,None,limits.max_moves,c)?;
            out.stats.length_link_cut_mm+=length(p,q);
            add_count(&mut out.stats.local_links,1)?;
            linked=true;
        }
    }
    let lateral=optimize && !linked && exterior.is_some();
    if lateral {first=exterior.unwrap();}
    let at=|i:usize|coord(m,v[(first+i%v.len())%v.len()]);
    let mut perimeter=0.;
    for i in 0..v.len() {
        if i%4096==0 {check(c)?;}
        let d=xy_length(at(i),at(i+1));
        if !positive(d) {return Err("Segmento XYZ XY nulo".into());}
        perimeter+=d;
    }
    let mut start_cut=0usize;
    let mut p=point(at(0),z);
    if !linked {
        if previous.is_some() {retract(out,s,limits,c)?;}
        let safe=point(at(0),s.clearance_z);
        if let Some(prev)=out.path.moves.last().map(|p|p.to) {
            emit(out,K::RapidTraverse,prev,safe,pass,None,limits.max_moves,c)?;
        }
        let feed=Some(s.entry_feed_mm_min);
        if lateral {
            emit(out,K::Approach,safe,p,pass,feed,limits.max_moves,c)?;
            add_count(&mut out.stats.lateral_entries,1)?;
        } else {
            let tan=s.ramp_angle_deg.to_radians().tan();
            let depth=top-z;
            let required=depth/tan*(1.+1e-12);
            let turns=(required/perimeter).ceil().max(1.);
            if !positive(perimeter) || !positive(depth) || !positive(required) || !turns.is_finite() || turns>limits.max_ramp_turns as f64 {
                return Err("Entrada en rampa 3D fuera del presupuesto".into());
            }
            let cap=(turns as usize).checked_mul(v.len()).ok_or("Rampa 3D fuera de rango")?;
            let mut steps=cap;
            let mut total=perimeter*turns;
            if optimize {
                total=0.;steps=0;
                while steps<cap && total<required {
                    if steps%4096==0 {check(c)?;}
                    total+=xy_length(at(steps),at(steps+1));steps+=1;
                }
            }
            if !positive(total) || steps.checked_add(v.len()).and_then(|n|n.checked_add(3)).is_none_or(|n| n>limits.max_moves.saturating_sub(out.path.moves.len())) {
                return Err("Presupuesto de movimientos de rampa 3D excedido".into());
            }
            p=point(at(0),top);
            emit(out,K::Approach,safe,p,pass,feed,limits.max_moves,c)?;
            let mut progress=0.;
            for i in 0..steps {
                let qxy=at(i+1);
                let d=xy_length([p[0],p[1]],qxy);
                progress+=d;
                let next=if i+1==steps {z} else {(top-depth*(progress/total)).clamp(z,p[2])};
                if p[2]-next>tan*d+1e-10*depth.max(1.) {return Err("Pendiente de rampa 3D no representable".into());}
                let q=point(qxy,next);
                emit(out,K::Approach,p,q,pass,feed,limits.max_moves,c)?;p=q;
            }
            start_cut=steps%v.len();
            add_count(&mut out.stats.ramp_turns,steps.div_ceil(v.len()))?;
            add_count(&mut out.stats.ramp_entries,1)?;
        }
    }
    // La rampa parcial cambia el inicio del anillo pero no omite ninguna arista.
    for i in 0..v.len() {
        let q=point(at(start_cut+i+1),z);
        emit(out,K::Cutting,p,q,pass,None,limits.max_moves,c)?;p=q;
    }
    add_count(&mut out.stats.loops,1)?;
    if optimize {*last=Some(v[(first+start_cut)%v.len()]);}
    else {retract(out,s,limits,c)?;*last=None;}
    Ok(())
}

/// El radio viene de la misma especificacion que construye la envolvente.
/// Solo bruto original, dominio XY completo, sin techo personalizado.
pub(crate) fn plan(grid:&Grid,spec:compensation::Spec,s:Setup<'_>,limits:Limits,c:&AtomicBool,
    progress:&dyn Fn(usize,usize,f64), report:&mut dyn FnMut(&str))->Result<Execution,String> {
    report("[ROUGH_3D PHASE] inicio compensacion modelo");
    let t=std::time::Instant::now();
    let model=compensation::from_grid(grid,spec,compensation::Limits{bytes:limits.stage_bytes,work:limits.compensation_work},c)?;
    report(&format!("[ROUGH_3D PHASE] fin compensacion modelo elapsed_s={:.3} work_bound={} bytes={}",t.elapsed().as_secs_f64(),model.work_bound,model.accounted_bytes));
    execute_report(&model,spec.diameter_mm*0.5,s,limits,c,true,progress,report)
}

// Nucleo tambien ensayable con envolventes sinteticas. No exportar esta
// entrada: radio y compensacion de produccion se atan en plan().
#[cfg(test)]
fn execute(model:&Envelope,radius:f64,s:Setup<'_>,limits:Limits,c:&AtomicBool)->Result<Execution,String> {
    execute_mode(model,radius,s,limits,c,true)
}

#[cfg(test)]
fn execute_mode(model:&Envelope,radius:f64,s:Setup<'_>,limits:Limits,c:&AtomicBool,optimize:bool)->Result<Execution,String> {
    execute_report(model,radius,s,limits,c,optimize,&|_,_,_| {},&mut |_| {})
}
fn execute_report(model:&Envelope,radius:f64,s:Setup<'_>,limits:Limits,c:&AtomicBool,optimize:bool,
    progress:&dyn Fn(usize,usize,f64), report:&mut dyn FnMut(&str))->Result<Execution,String> {
    check(c)?;
    s.workspace.validate()?;
    let [w,h]=model.dimensions;
    let n=w.checked_mul(h).ok_or("Dimension de ejecutor 3D fuera de rango")?;
    if w==0 || h==0 || w>1_000_000_000 || h>1_000_000_000 || n>u32::MAX as usize || n!=model.upper.len()
        || !positive(model.step_mm) || !positive(radius) || !finite_bounds(s.stock)
        || !positive(s.cutter_length_mm) || !positive(s.axial_mm) || s.axial_mm>s.cutter_length_mm
        || !s.floor_z.is_finite() || s.floor_z<s.stock.min[2] || s.floor_z>=s.stock.max[2]
        || !s.clearance_z.is_finite() || s.clearance_z<=s.stock.max[2] || s.clearance_z>=f32::MAX as f64
        || !positive(s.pitch_mm) || s.pitch_mm/model.step_mm<2. || s.pitch_mm>2.*radius
        || !positive(s.ramp_angle_deg) || s.ramp_angle_deg>=90.
        || !positive(s.entry_feed_mm_min) || s.entry_feed_mm_min>1_000_000.
        || limits.max_moves==0 || limits.max_ramp_turns==0 || limits.max_mount_work==0
        || s.obstacles.iter().any(|b| !finite_bounds(*b) || b.max[2]>=s.clearance_z)
        {
        return Err("Entradas fisicas de ejecutor 3D invalidas".into());
    }
    for block in model.upper.chunks(4096) {
        check(c)?;
        if block.iter().any(|&a| (a!=f32::NEG_INFINITY && !a.is_finite()) || f64::from(a)>=s.clearance_z) {
            return Err("Envolvente objetivo invalida o alcanza el despeje global".into());
        }
    }
    let zs=levels::generate(s.stock.max[2],s.floor_z,s.axial_mm,limits.max_levels,c)?;
    let g=guard(model,s);
    let r=radius+g;
    let lo=coord(model,Vertex{x:0,y:0});
    let hi=coord(model,Vertex{x:w as u32,y:h as u32});
    if !g.is_finite() || !positive(r) || radius<=g || model.step_mm<=8.*g || lo.iter().chain(hi.iter()).any(|x|!x.is_finite())
        || (0..2).any(|a|lo[a]>s.stock.min[a] || hi[a]<s.stock.max[a]) {
        return Err("Mapa 3D no cubre el bruto o coordenadas mal condicionadas".into());
    }
    let mount_work=(n as u64).checked_mul(zs.len() as u64).and_then(|v|v.checked_mul(4+(s.obstacles.len() as u64)))
        .ok_or("Trabajo de montaje 3D fuera de rango")?;
    if mount_work>limits.max_mount_work {
        return Err(format!("Montaje 3D requiere {mount_work} unidades de trabajo; presupuesto {} (celdas={n}, niveles={}, obstaculos={})",limits.max_mount_work,zs.len(),s.obstacles.len()));
    }
    let mut left=limits.state_bytes;
    let mut stock=reserve::<u8>(n,&mut left)?;
    let upper=reserve::<f32>(n,&mut left)?;
    // Dos mascaras de barrido pueden coexistir al pasar de capa.
    let mask_budget=n.div_ceil(64).checked_mul(size_of::<u64>()).and_then(|v|v.checked_mul(2)).ok_or("Memoria de barrido fuera de rango")?;
    if mask_budget>left {return Err("Presupuesto de estado de barrido excedido".into());}
    for i in 0..n {
        if i%4096==0 {check(c)?;}
        let (a,b)=cell(model,i);
        stock.push(u8::from(overlap(a,b,s.stock,g)));
    }
    let mut domain=Envelope{source_origin:model.source_origin,step_mm:model.step_mm,padding:model.padding,dimensions:[w,h],upper,accounted_bytes:0,work_bound:0};
    let mut previous:Option<Vec<u64>>=None;
    let mut top=s.stock.max[2];
    let mut out=Execution{path:PlannedToolpath{moves:Vec::new(),reference_z:top,approach_z:top,clearance_z:s.clearance_z},stats:Stats::default()};
    let total_levels=zs.len();
    for (level,z) in zs.into_iter().enumerate() {
        check(c)?;
        progress(level,total_levels,z);
        let level=level+1;
        let level_start=std::time::Instant::now();
        report(&format!("[ROUGH_3D LEVEL] {level}/{total_levels} z={z:.4} inicio axial"));
        let t=std::time::Instant::now();
        let axial=if let Some(mask)=previous.as_ref() {
            axial_mask(&stock,mask,[w,h],model.step_mm,r,limits,c)?
        } else {None};
        report(&format!("[ROUGH_3D LEVEL] {level}/{total_levels} axial_s={:.3} inicio dominio",t.elapsed().as_secs_f64()));
        let t=std::time::Instant::now();
        domain.upper.clear();
        for i in 0..n {
            if i%4096==0 {check(c)?;}
            let v=model.upper[i];
            if f64::from(v)>z {domain.upper.push(v);continue;}
            let (a,b)=cell(model,i);
            let mounted=a[0]>=s.workspace.x_min+r && a[1]>=s.workspace.y_min+r
                && b[0]<=s.workspace.x_max-r && b[1]<=s.workspace.y_max-r
                && overlap(a,b,s.stock,r)
                && !s.obstacles.iter().any(|o|o.max[2]+g>=z && overlap(a,b,*o,r));
            if !mounted {
                add_count(&mut out.stats.blocked_mount,1)?;domain.upper.push(f32::MAX);continue;
            }
            if axial.as_ref().is_some_and(|a|bit(a,i)) {
                add_count(&mut out.stats.blocked_axial,1)?;domain.upper.push(f32::MAX);continue;
            }
            domain.upper.push(v);
        }
        drop(axial);
        report(&format!("[ROUGH_3D LEVEL] {level}/{total_levels} dominio_s={:.3} inicio regiones",t.elapsed().as_secs_f64()));
        let t=std::time::Instant::now();
        let reg=regions::extract(&domain,z,regions::Limits{bytes:limits.stage_bytes,max_boundary_edges:limits.max_edges},c)?;
        report(&format!("[ROUGH_3D LEVEL] {level}/{total_levels} regiones_s={:.3} inicio offsets",t.elapsed().as_secs_f64()));
        let t=std::time::Instant::now();
        let paths=clearing::plan(&domain,&reg,s.pitch_mm,clearing::Limits{bytes:limits.stage_bytes,max_bands:limits.max_bands,max_edges:limits.max_edges},c)?;
        drop(reg);
        report(&format!("[ROUGH_3D LEVEL] {level}/{total_levels} offsets_s={:.3} inicio calidad",t.elapsed().as_secs_f64()));
        let t=std::time::Instant::now();
        let q=quality::analyze(&domain,z,&paths,radius,model.step_mm,quality::Limits{bytes:limits.stage_bytes,max_work:limits.quality_work},c)?;
        // Si simplificar pierde cobertura, conservar el original, sin asumir
        // que una ganancia compensa una perdida en otra zona.
        let q=if q.coverage.lost!=0 || q.coverage.whole_lost!=0 {
            drop(q);
            quality::analyze(&domain,z,&paths,radius,0.,quality::Limits{bytes:limits.stage_bytes,max_work:limits.quality_work},c)?
        } else {q};
        drop(paths);
        report(&format!("[ROUGH_3D LEVEL] {level}/{total_levels} calidad_s={:.3} inicio movimientos",t.elapsed().as_secs_f64()));
        let t=std::time::Instant::now();
        add_count(&mut out.stats.levels,1)?;
        add_count(&mut out.stats.free_cells,q.coverage.free_cells)?;
        add_count(&mut out.stats.uncovered_free,q.coverage.free_cells-q.coverage.after)?;
        add_count(&mut out.stats.whole_uncovered_free,q.coverage.free_cells-q.coverage.whole_after)?;
        if q.loops.is_empty() {add_count(&mut out.stats.empty_levels,1)?;}
        let mut last=None;
        let mut link_work=limits.quality_work;
        for range in &q.loops {
            execute_ring(&mut out,&domain,&q.vertices[range.clone()],top,z,s,limits,c,r,optimize,&mut last,&mut link_work)?;
        }
        if last.is_some() {retract(&mut out,s,limits,c)?;}
        // Solo consolidar evidencia tras ejecutar TODOS los anillos completos.
        // Radio reducido por la conversion de coordenadas, ademas de la
        // semidiagonal que aplica el barrido de celdas completas.
        report(&format!("[ROUGH_3D LEVEL] {level}/{total_levels} movimientos_s={:.3} inicio barrido",t.elapsed().as_secs_f64()));
        let t=std::time::Instant::now();
        previous=Some(quality::full_sweep_mask(&domain,&q,(radius-g).max(0.),
            quality::Limits{bytes:mask_budget/2,max_work:limits.quality_work},c)?);
        report(&format!("[ROUGH_3D LEVEL] {level}/{total_levels} barrido_s={:.3} total_s={:.3}",t.elapsed().as_secs_f64(),level_start.elapsed().as_secs_f64()));
        top=z;
    }
    if let Some(mask)=previous.as_ref() {
        for (i,&v) in stock.iter().enumerate() {
            if i%4096==0 {check(c)?;}
            if v!=0 && !bit(mask,i) {add_count(&mut out.stats.final_stock_not_swept,1)?;}
        }
    }
    let report=validate_planned_toolpath_cancelable(&out.path,||check(c))?;
    if !report.is_structurally_valid() || report.cutting_moves==0 {return Err("Ejecutor 3D sin trayectoria de corte estructuralmente valida".into());}
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    const L:Limits=Limits{stage_bytes:512*1024*1024,state_bytes:256*1024*1024,compensation_work:10_000_000_000,
        quality_work:2_000_000_000,max_levels:64,max_edges:16_000_000,max_bands:4096,max_moves:4_000_000,
        max_ramp_turns:1024,max_mount_work:2_000_000_000};
    fn bounds(min:[f64;3],max:[f64;3])->Bounds {Bounds{min,max}}
    fn setup<'a>(n:f64,obs:&'a [Bounds])->Setup<'a> {
        Setup{stock:bounds([0.,0.,0.],[n,n,6.]),workspace:AreaXY{x_min:-6.,x_max:n+6.,y_min:-6.,y_max:n+6.},
            obstacles:obs,floor_z:0.,clearance_z:12.,cutter_length_mm:8.,axial_mm:2.,pitch_mm:2.,ramp_angle_deg:5.,entry_feed_mm_min:200.}
    }
    fn fixture(n:usize,step:f64,diameter:f64,island:bool,c:&AtomicBool)->Envelope {
        let pad=(6./step).ceil() as usize;
        let raw:Vec<f32>=(0..n*n).map(|i|if island && (i%n).abs_diff(n/2)<n/8 && (i/n).abs_diff(n/2)<n/8 {4.}else{f32::NEG_INFINITY}).collect();
        compensation::compensate([0.,0.],step,[n,n],&raw,compensation::Spec{diameter_mm:diameter,allowance_mm:0.,padding:[pad;4]},
            compensation::Limits{bytes:L.stage_bytes,work:L.compensation_work},c).unwrap()
    }
    #[test]
    fn rough_3d_xyz_axial_mask_matches_old_compensation() {
        let c=AtomicBool::new(false);
        for pattern in 0u64..512 {
            let stock:Vec<u8>=(0..9).map(|i|u8::from(pattern&(1u64<<i)!=0)).collect();
            let swept=[0u64];
            let high:Vec<f32>=(0..9).map(|i|if stock[i]!=0 && !bit(&swept,i) {0.} else {f32::NEG_INFINITY}).collect();
            for radius in [0.01,0.5,1.0,1.4142135623730951,3.0] {
                let a=axial_mask(&stock,&swept,[3,3],1.,radius,L,&c).unwrap();
                let b=compensation::compensate([0.,0.],1.,[3,3],&high,
                    compensation::Spec{diameter_mm:radius*2.,allowance_mm:0.,padding:[0;4]},
                    compensation::Limits{bytes:L.stage_bytes,work:L.compensation_work},&c).unwrap();
                for i in 0..9 {
                    assert_eq!(a.as_ref().is_some_and(|m|bit(m,i)),b.upper[i]!=f32::NEG_INFINITY,
                        "pattern={pattern} radius={radius} cell={i}");
                }
            }
        }
        assert!(axial_mask(&[1],&[0],[1,1],1.,1.,Limits{stage_bytes:0,..L},&c).is_err());
        assert!(axial_mask(&[1],&[0],[1,1],1.,1.,Limits{compensation_work:0,..L},&c).is_err());
        c.store(true,Ordering::Relaxed);
        assert!(axial_mask(&[1],&[0],[1,1],1.,1.,L,&c).is_err());
    }

    #[test]
    fn rough_3d_xyz_flat_stock_multilevel() {
        let c=AtomicBool::new(false);
        let m=fixture(40,0.5,4.,false,&c);
        let s=setup(20.,&[]);
        let o=execute(&m,2.,s,L,&c).unwrap();
        assert_eq!(o.stats.levels,3);
        assert_eq!(o.stats.empty_levels,0);
        assert!(o.stats.loops>0);
        assert_eq!(o.path.moves.first().unwrap().from[2],s.clearance_z);
        assert_eq!(o.path.moves.last().unwrap().to[2],s.clearance_z);
        for (i,p) in o.path.moves.iter().enumerate() {
            if i>0 {assert_eq!(o.path.moves[i-1].to,p.from);}
            if p.kind==K::RapidTraverse {assert_eq!(p.from[2],s.clearance_z);assert_eq!(p.to[2],s.clearance_z);}
            if p.kind==K::Cutting {assert_eq!(p.from[2],p.to[2]);assert!([4.,2.,0.].contains(&p.to[2]));}
            if p.kind==K::Approach && p.from[..2]!=p.to[..2] {
                assert!(p.from[2]-p.to[2]<=xy_length([p.from[0],p.from[1]],[p.to[0],p.to[1]])*s.ramp_angle_deg.to_radians().tan()+1e-8);
            }
        }
        assert!(o.path.moves.iter().any(|p|p.kind==K::Cutting&&p.to[2]==0.));
    }
    #[test]
    fn rough_3d_xyz_obstacle_and_axial_material() {
        let c=AtomicBool::new(false);
        let m=fixture(60,0.5,4.,true,&c);
        let obs=[bounds([3.,3.,1.],[7.,7.,8.])];
        let s=setup(30.,&obs);
        let o=execute(&m,2.,s,L,&c).unwrap();
        assert!(o.stats.blocked_mount>0);
        assert!(o.stats.final_stock_not_swept>0);
        for p in &o.path.moves {
            if p.from[2].min(p.to[2])>8. {continue;}
            // La proteccion rectangular es mas conservadora que el disco.
            // Muestreo independiente de segmentos reales; no sustituye la
            // comprobacion exacta de celdas del dominio.
            for k in 0..=16 {
                let t=k as f64/16.;
                let a: [f64;3]=std::array::from_fn(|i|p.from[i]+t*(p.to[i]-p.from[i]));
                if a[2]<=8. {assert!(a[0]<=1.+1e-8 || a[0]>=9.-1e-8 || a[1]<=1.+1e-8 || a[1]>=9.-1e-8);}
            }
        }
        let bad=[bounds([3.,3.,1.],[7.,7.,12.])];
        assert!(execute(&m,2.,setup(30.,&bad),L,&c).is_err());
        assert!(execute(&m,2.,Setup{cutter_length_mm:1.,..s},L,&c).is_err());
        assert!(execute(&m,2.,s,Limits{state_bytes:1,..L},&c).is_err());
        assert!(execute(&m,2.,s,Limits{max_moves:1,..L},&c).is_err());
        c.store(true,Ordering::Relaxed);
        assert!(execute(&m,2.,s,L,&c).is_err());
    }
    #[test]
    fn rough_3d_xyz_no_assumed_material_clearance() {
        let c=AtomicBool::new(false);
        let m=fixture(20,0.5,1.,false,&c);
        let s=Setup{pitch_mm:1.,..setup(10.,&[])};
        let o=execute(&m,0.5,s,L,&c).unwrap();
        // Radio de evidencia de celda completa < media celda. Los anillos
        // rectangulares de la primera capa no acreditan el interior entero.
        assert!(o.stats.blocked_axial>0);
        assert!(o.stats.empty_levels>0);
        assert!(o.stats.final_stock_not_swept>0);
        assert!(o.path.moves.iter().all(|p|p.kind!=K::Cutting || p.to[2]>=4.));
    }
    #[test]
    fn rough_3d_xyz_from_stl() {
        use cam_libre_visor::cam_geometry::zgrid::GridSource;
        use std::{fs, path::PathBuf};
        struct Temp(PathBuf);
        impl Drop for Temp {fn drop(&mut self) {let _=fs::remove_file(&self.0);}}
        let temp=Temp(std::env::temp_dir().join(format!("lagucam-rough3d-xyz-{}.stl",uuid::Uuid::new_v4())));
        let tri=[[0f32,0.,0.],[20.,0.,0.],[0.,20.,0.]];
        let mut data=vec![0u8;80];
        data.extend_from_slice(&1u32.to_le_bytes());
        data.extend_from_slice(&[0;12]);
        for p in tri {for v in p {data.extend_from_slice(&v.to_le_bytes());}}
        data.extend_from_slice(&[0;2]);
        fs::write(&temp.0,data).unwrap();
        let c=AtomicBool::new(false);
        let grid=GridSource::open(&temp.0,0.5,1024*1024,None,&c).unwrap();
        let o=plan(grid.grid(),compensation::Spec{diameter_mm:4.,allowance_mm:0.,padding:[12;4]},setup(20.,&[]),L,&c,&|_,_,_| {},&mut |_| {}).unwrap();
        assert_eq!(o.stats.levels,3);
        assert!(o.stats.length_cut_mm>0. && o.stats.length_entry_mm>0.);
        assert!(o.stats.length_transfer_mm.is_finite() && o.stats.length_retract_mm>0.);
        grid.check_source().unwrap();
    }
    #[test]
    fn rough_3d_xyz_links_ab() {
        let c=AtomicBool::new(false);
        let m=fixture(60,0.5,4.,true,&c);
        let obs=[bounds([3.,3.,1.],[7.,7.,8.])];
        let s=setup(30.,&obs);
        let a=execute_mode(&m,2.,s,L,&c,false).unwrap();
        let b=execute(&m,2.,s,L,&c).unwrap();
        assert_eq!(a.stats.loops,b.stats.loops);
        assert_eq!(a.stats.free_cells,b.stats.free_cells);
        assert_eq!(a.stats.uncovered_free,b.stats.uncovered_free);
        assert_eq!(a.stats.whole_uncovered_free,b.stats.whole_uncovered_free);
        assert_eq!(a.stats.final_stock_not_swept,b.stats.final_stock_not_swept);
        assert_eq!(a.stats.blocked_mount,b.stats.blocked_mount);
        assert_eq!(a.stats.blocked_axial,b.stats.blocked_axial);
        assert!(b.stats.length_entry_mm<a.stats.length_entry_mm);
        assert!(b.stats.retracts<=a.stats.retracts);
        assert_eq!(b.stats.ramp_entries+b.stats.lateral_entries+b.stats.local_links,b.stats.loops);
        assert!((b.stats.length_cut_mm-b.stats.length_link_cut_mm-a.stats.length_cut_mm).abs()<1e-6);
        for p in &b.path.moves {
            if p.kind==K::RapidTraverse {assert_eq!(p.from[2],s.clearance_z);assert_eq!(p.to[2],s.clearance_z);}
            if p.kind==K::Approach && p.from[..2]!=p.to[..2] {
                assert!(p.from[2]-p.to[2]<=xy_length([p.from[0],p.from[1]],[p.to[0],p.to[1]])*s.ramp_angle_deg.to_radians().tan()+1e-8);
            }
        }
    }
    #[test]
    fn rough_3d_xyz_partial_ramp_and_direct_link() {
        let c=AtomicBool::new(false);
        let m=Envelope{source_origin:[0.,0.],step_mm:1.,padding:[0;4],dimensions:[20,20],
            upper:vec![f32::NEG_INFINITY;400],accounted_bytes:0,work_bound:0};
        let s=setup(20.,&[]);
        let mut out=Execution{path:PlannedToolpath{moves:Vec::new(),reference_z:6.,approach_z:6.,clearance_z:12.},stats:Stats::default()};
        let mut last=None;
        let mut work=L.quality_work;
        let v=[Vertex{x:2,y:2},Vertex{x:12,y:2},Vertex{x:12,y:12},Vertex{x:2,y:12}];
        let w=[Vertex{x:3,y:12},Vertex{x:3,y:3},Vertex{x:11,y:3},Vertex{x:11,y:12}];
        execute_ring(&mut out,&m,&v,6.,4.,s,L,&c,2.,true,&mut last,&mut work).unwrap();
        assert_eq!(last,Some(Vertex{x:2,y:12}));
        assert_eq!(out.stats.ramp_entries,1);
        assert!(out.stats.length_entry_mm<6.+40.);
        execute_ring(&mut out,&m,&w,6.,4.,s,L,&c,2.,true,&mut last,&mut work).unwrap();
        assert_eq!(out.stats.local_links,1);
        assert_eq!(out.stats.length_link_cut_mm,1.);
        assert_eq!(out.stats.ramp_entries,1);
        assert_eq!(out.stats.retracts,0);
        retract(&mut out,s,L,&c).unwrap();
        assert_eq!(out.stats.retracts,1);
        assert!(validate_planned_toolpath_cancelable(&out.path,||check(&c)).unwrap().is_structurally_valid());
    }
    #[test]
    fn rough_3d_xyz_lateral_requires_whole_disk_outside() {
        let s=setup(20.,&[]);
        assert!(!outside_stock([-1.9,10.],s,2.));
        assert!(!outside_stock([-2.,10.],s,2.));
        assert!(outside_stock([-2.1,10.],s,2.));
        assert!(outside_stock([10.,22.1],s,2.));
    }
    #[test]
    fn rough_3d_xyz_short_link_rejects_protected_cell() {
        let c=AtomicBool::new(false);
        let m=Envelope{source_origin:[0.,0.],step_mm:1.,padding:[0;4],dimensions:[3,3],
            upper:vec![0.,0.,0.,0.,5.,0.,0.,0.,0.],accounted_bytes:0,work_bound:0};
        let mut left=100;
        assert!(!quality::link_allowed(&m,0.,Vertex{x:0,y:0},Vertex{x:3,y:3},&mut left,&c).unwrap());
        assert!(quality::link_allowed(&m,0.,Vertex{x:0,y:0},Vertex{x:3,y:0},&mut left,&c).unwrap());
    }
    #[test]
    #[ignore="medicion manual release sin umbral dependiente del PC"]
    fn rough_3d_xyz_benchmark_200mm() {
        let c=AtomicBool::new(false);
        for step in [0.5f64,0.25,0.1,0.05] {
            let n=(200./step).round() as usize;
            let m=fixture(n,step,6.,true,&c);
            let obs=[bounds([10.,10.,0.],[20.,25.,8.])];
            let s=Setup{stock:bounds([0.,0.,0.],[200.,200.,24.]),clearance_z:35.,axial_mm:3.,pitch_mm:2.4,..setup(200.,&obs)};
            let start=std::time::Instant::now();
            let o=execute(&m,3.,s,L,&c).unwrap();
            let a=&o.stats;
            println!("[ROUGH_3D_XYZ] step={step} cells={} levels={} empty_levels={} loops={} ramp_turns={} ramp_entries={} lateral_entries={} local_links={} retracts={} link_cut_mm={:.3} moves={} blocked_mount={} blocked_axial={} free={} uncovered={} whole_uncovered={} final_stock_not_swept={} cut_mm={:.3} entry_mm={:.3} transfer_mm={:.3} retract_mm={:.3} elapsed_s={:.6}",m.upper.len(),a.levels,a.empty_levels,a.loops,a.ramp_turns,a.ramp_entries,a.lateral_entries,a.local_links,a.retracts,a.length_link_cut_mm,o.path.moves.len(),a.blocked_mount,a.blocked_axial,a.free_cells,a.uncovered_free,a.whole_uncovered_free,a.final_stock_not_swept,a.length_cut_mm,a.length_entry_mm,a.length_transfer_mm,a.length_retract_mm,start.elapsed().as_secs_f64());
        }
    }
}
