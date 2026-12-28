//! Simplificacion de candidatos XY y diagnostico de cobertura por nivel.
//! No es una validacion de entradas, montaje, material 3D ni exportacion NC.
use super::{
    rough_3d_clearing::Clearing,
    rough_3d_compensation::Envelope,
    rough_3d_regions::Vertex,
};
use std::{mem::size_of, ops::Range, sync::atomic::{AtomicBool, Ordering}};

#[derive(Clone, Copy, Debug)]
pub(crate) struct Limits {
    pub bytes: usize,
    pub max_work: u64,
}

#[derive(Debug, Default)]
pub(crate) struct Coverage {
    pub free_cells: usize,
    pub before: usize,
    pub after: usize,
    pub lost: usize,
    pub gained: usize,
    pub whole_before: usize,
    pub whole_after: usize,
    pub whole_lost: usize,
}

#[derive(Debug)]
pub(crate) struct Quality {
    pub vertices: Vec<Vertex>,
    pub loops: Vec<Range<usize>>,
    pub length_mm: f64,
    pub untouched_diagonal: usize,
    pub coverage: Coverage,
    pub accounted_bytes: usize,
    pub work: u64,
}

struct Work<'a> {
    used: u64,
    limit: u64,
    cancel: &'a AtomicBool,
}
impl Work<'_> {
    fn add(&mut self, n: u64) -> Result<(), String> {
        let old = self.used;
        self.used = old.checked_add(n).ok_or("Trabajo de calidad 3D fuera de rango")?;
        if self.used > self.limit { return Err("Presupuesto de trabajo de calidad 3D excedido".into()); }
        if (old >> 12 != self.used >> 12 || old == 0) && self.cancel.load(Ordering::Relaxed) {
            return Err("Calidad 3D cancelada".into());
        }
        Ok(())
    }
}

fn reserve<T>(v: &mut Vec<T>, n: usize, bytes: &mut usize, limit: usize) -> Result<(), String> {
    let want = n.checked_mul(size_of::<T>()).ok_or("Memoria de calidad 3D fuera de rango")?;
    if want > limit.saturating_sub(*bytes) { return Err("Presupuesto de memoria de calidad 3D excedido".into()); }
    v.try_reserve_exact(n).map_err(|_| "Memoria insuficiente para calidad 3D")?;
    *bytes = v.capacity().checked_mul(size_of::<T>()).and_then(|b| bytes.checked_add(b))
        .ok_or("Memoria de calidad 3D fuera de rango")?;
    if *bytes > limit { return Err("Capacidad real de calidad 3D excede el presupuesto".into()); }
    Ok(())
}

struct Domain<'a> { map: &'a Envelope, z: f64 }
impl Domain<'_> {
    fn free(&self, x: i64, y: i64) -> bool {
        let [w,h] = self.map.dimensions;
        x >= 0 && y >= 0 && x < w as i64 && y < h as i64
            && f64::from(self.map.upper[y as usize * w + x as usize]) <= self.z
    }
    // Exacto en indices enteros: cada intervalo abierto entre cruces de la
    // rejilla debe estar en una celda libre (o en su borde). No se muestrea.
    // strict rechaza atajos que atraviesan contactos puramente diagonales.
    fn allows(&self, a: Vertex, b: Vertex, strict: bool, work: &mut Work<'_>) -> Result<bool, String> {
        let (ax,ay,bx,by) = (i64::from(a.x),i64::from(a.y),i64::from(b.x),i64::from(b.y));
        let (dx,dy) = (bx-ax,by-ay);
        let (nx,ny) = (dx.abs(),dy.abs());
        if nx == 0 && ny == 0 { return Ok(false); }
        if nx == 0 || ny == 0 {
            let (n,start,along_x) = if ny == 0 {(nx,ax.min(bx),true)} else {(ny,ay.min(by),false)};
            let mut prev = 3u8;
            for i in start..start+n {
                work.add(1)?;
                let (p,q) = if along_x {(self.free(i,ay-1),self.free(i,ay))}
                    else {(self.free(ax-1,i),self.free(ax,i))};
                let mask = u8::from(p) | (u8::from(q)<<1);
                if mask == 0 || (strict && mask & prev == 0) { return Ok(false); }
                prev = mask;
            }
            return Ok(true);
        }
        let (sx,sy) = (dx.signum(),dy.signum());
        let (mut x,mut y) = (ax-(dx<0) as i64,ay-(dy<0) as i64);
        let (mut ix,mut iy) = (1i64,1i64);
        loop {
            work.add(1)?;
            if !self.free(x,y) { return Ok(false); }
            let (tx,ty) = (ix*ny,iy*nx); // dimensiones <= 1e9
            if ix == nx && iy == ny { return Ok(true); }
            if tx == ty {
                if strict && !self.free(x+sx,y) && !self.free(x,y+sy) { return Ok(false); }
                x+=sx; y+=sy; ix+=1; iy+=1;
            } else if tx < ty { x+=sx; ix+=1; }
            else { y+=sy; iy+=1; }
        }
    }
}

fn xy(v: Vertex) -> [f64;2] { [f64::from(v.x),f64::from(v.y)] }
fn dist2(p: [f64;2], a: [f64;2], b: [f64;2]) -> f64 {
    let d = [b[0]-a[0],b[1]-a[1]];
    let l = d[0]*d[0]+d[1]*d[1];
    let t = if l == 0. {0.} else {(((p[0]-a[0])*d[0]+(p[1]-a[1])*d[1])/l).clamp(0.,1.)};
    let (x,y) = (p[0]-a[0]-t*d[0],p[1]-a[1]-t*d[1]);
    x*x+y*y
}

// RDP acotado a bloques de 128 aristas, con validacion exacta del atajo.
// Cada bloque comparte extremos con el siguiente; el cierre no se duplica.
fn simplify_span(v: &[Vertex], lo: usize, hi: usize, tol2: f64, domain: &Domain<'_>, out: &mut Vec<Vertex>, work: &mut Work<'_>) -> Result<(), String> {
    if hi-lo == 1 { out.push(v[lo%v.len()]); return Ok(()); }
    let (a,b) = (v[lo%v.len()],v[hi%v.len()]);
    let mut far = 0.;
    let mut split = lo+(hi-lo)/2;
    for i in lo+1..hi {
        work.add(1)?;
        let d = dist2(xy(v[i%v.len()]),xy(a),xy(b));
        if d > far { far=d; split=i; }
    }
    if far <= tol2 && domain.allows(a,b,true,work)? {
        out.push(a);
    } else {
        simplify_span(v,lo,split,tol2,domain,out,work)?;
        simplify_span(v,split,hi,tol2,domain,out,work)?;
    }
    Ok(())
}

fn validate_ring(v: &[Vertex], domain: &Domain<'_>, work: &mut Work<'_>) -> Result<f64,String> {
    if v.len()<3 { return Err("Anillo de calidad 3D degenerado".into()); }
    let mut length = 0.;
    for (i,&a) in v.iter().enumerate() {
        let b=v[(i+1)%v.len()];
        if !domain.allows(a,b,false,work)? { return Err("Segmento XY fuera del dominio compensado".into()); }
        length+=(f64::from(a.x)-f64::from(b.x)).hypot(f64::from(a.y)-f64::from(b.y));
    }
    Ok(length)
}

// Corte horizontal de la capsula: union de dos discos y el rectangulo
// orientado del segmento. Por convexidad, su interseccion es un intervalo.
fn include(span: &mut [f64;2], x: f64) { span[0]=span[0].min(x); span[1]=span[1].max(x); }
fn capsule_slice(a: [f64;2], b: [f64;2], q: &[[f64;2];4], r: f64, y: f64) -> [f64;2] {
    let mut span=[f64::INFINITY,f64::NEG_INFINITY];
    for p in [a,b] {
        let dy=(y-p[1]).abs();
        if dy<=r {
            let dx=((r-dy)*(r+dy)).max(0.).sqrt();
            include(&mut span,p[0]-dx); include(&mut span,p[0]+dx);
        }
    }
    for i in 0..4 {
        let (p,s)=(q[i],q[(i+1)%4]);
        if y<p[1].min(s[1]) || y>p[1].max(s[1]) { continue; }
        if p[1]==s[1] { include(&mut span,p[0]); include(&mut span,s[0]); }
        else { include(&mut span,p[0]+(s[0]-p[0])*((y-p[1])/(s[1]-p[1]))); }
    }
    span
}

fn mask_range(bits: &mut [u64], start: usize, end: usize, work: &mut Work<'_>) -> Result<(),String> {
    let (a,b)=(start/64,end/64);
    work.add((b-a+1) as u64)?;
    let left=u64::MAX << (start%64);
    let right=u64::MAX >> (63-end%64);
    if a==b { bits[a]|=left&right; }
    else { bits[a]|=left; bits[a+1..b].fill(u64::MAX); bits[b]|=right; }
    Ok(())
}

fn sweep(bits: &mut [u64], a: Vertex, b: Vertex, r: f64, dims: [usize;2], work: &mut Work<'_>) -> Result<(),String> {
    if r<=0. { return Ok(()); }
    let (a,b)=(xy(a),xy(b));
    let (dx,dy)=(b[0]-a[0],b[1]-a[1]);
    let len=dx.hypot(dy);
    if len==0. { return Err("Barrido de segmento nulo".into()); }
    let [w,h]=dims;
    let (nx,ny)=(-dy/len*r,dx/len*r);
    let q=[[a[0]+nx,a[1]+ny],[b[0]+nx,b[1]+ny],[b[0]-nx,b[1]-ny],[a[0]-nx,a[1]-ny]];
    let (lo,hi)=((a[1].min(b[1])-r-0.5).ceil().max(0.),(a[1].max(b[1])+r-0.5).floor().min((h-1) as f64));
    if lo>hi { return Ok(()); }
    for row in lo as usize..=hi as usize {
        work.add(1)?;
        let y=row as f64+0.5;
        let span=capsule_slice(a,b,&q,r,y);
        let (lo,hi)=((span[0]-0.5).ceil().max(0.),(span[1]-0.5).floor().min((w-1) as f64));
        if lo>hi { continue; }
        let (mut l,mut u)=(lo as usize,hi as usize);
        // Revalidar los extremos; todos los puntos intermedios quedan dentro
        // por convexidad. El radio ya incluye una guarda numerica hacia dentro.
        while l<=u && dist2([l as f64+0.5,y],a,b)>r*r { work.add(1)?; l+=1; }
        while l<u && dist2([u as f64+0.5,y],a,b)>r*r { work.add(1)?; u-=1; }
        if l<=u { mask_range(bits,row*w+l,row*w+u,work)?; }
    }
    Ok(())
}

fn sweep_ring(center: &mut [u64], whole: &mut [u64], v: &[Vertex], radius: f64, dims: [usize;2], work: &mut Work<'_>) -> Result<(),String> {
    // Cota suficiente de celda completa: disco en torno al centro con
    // radio reducido por su semidiagonal. No equivale al volumen del bruto.
    let guard=128.*f64::EPSILON*(dims[0].max(dims[1]) as f64+radius+1.);
    let r=(radius-guard).max(0.);
    let full=(r-0.5f64.hypot(0.5)).max(0.);
    for (i,&a) in v.iter().enumerate() {
        let b=v[(i+1)%v.len()];
        sweep(center,a,b,r,dims,work)?;
        sweep(whole,a,b,full,dims,work)?;
    }
    Ok(())
}

/// El mapa debe ser el mismo que produjo los offsets, a la misma cota.
/// Se informa de perdidas y ganancias en centros libres; no se ocultan ni
/// se declara que el material accesible completo haya sido retirado.
pub(crate) fn analyze(map: &Envelope, z: f64, paths: &Clearing, radius_mm: f64, tolerance_mm: f64, limits: Limits, cancel: &AtomicBool) -> Result<Quality,String> {
    let [w,h]=map.dimensions;
    let n=w.checked_mul(h).ok_or("Dimension de calidad 3D fuera de rango")?;
    let radius=radius_mm/map.step_mm;
    let tol=tolerance_mm/map.step_mm;
    if cancel.load(Ordering::Relaxed) { return Err("Calidad 3D cancelada".into()); }
    if w==0 || h==0 || w>1_000_000_000 || h>1_000_000_000 || n!=map.upper.len()
        || !z.is_finite() || !map.step_mm.is_finite() || map.step_mm<=0.
        || !radius.is_finite() || radius<=0. || radius>1e9 || !tol.is_finite() || !(0. ..=2.).contains(&tol)
        || limits.max_work==0 {
        return Err("Entradas de calidad 3D invalidas (tolerancia maxima: dos celdas)".into());
    }
    let domain=Domain{map,z};
    let mut work=Work{used:0,limit:limits.max_work,cancel};
    let mut out=Quality{vertices:Vec::new(),loops:Vec::new(),length_mm:0.,untouched_diagonal:0,coverage:Coverage::default(),accounted_bytes:0,work:0};
    let words=n.div_ceil(64);
    let mut masks:[Vec<u64>;4]=std::array::from_fn(|_|Vec::new());
    for mask in &mut masks {
        reserve(mask,words,&mut out.accounted_bytes,limits.bytes)?;
        mask.resize(words,0);
    }
    reserve(&mut out.vertices,paths.vertices.len(),&mut out.accounted_bytes,limits.bytes)?;
    reserve(&mut out.loops,paths.loops.len(),&mut out.accounted_bytes,limits.bytes)?;
    let [before,before_full,after,after_full]=&mut masks;
    let mut expected=0;
    for path in &paths.loops {
        if path.vertices.start!=expected || path.vertices.end>paths.vertices.len() || path.vertices.end<=expected {
            return Err("Indices de anillos de calidad 3D invalidos".into());
        }
        expected=path.vertices.end;
        let v=&paths.vertices[path.vertices.clone()];
        if v.iter().any(|a| a.x as usize>w || a.y as usize>h) { return Err("Vertice fuera del mapa 3D".into()); }
        validate_ring(v,&domain,&mut work)?;
        let first=out.vertices.len();
        if path.touches_at_vertex || tol==0. {
            out.untouched_diagonal+=path.touches_at_vertex as usize;
            out.vertices.extend_from_slice(v);
        } else {
            let chunk=(v.len()/3).clamp(1,128);
            for lo in (0..v.len()).step_by(chunk) {
                simplify_span(v,lo,(lo+chunk).min(v.len()),tol*tol,&domain,&mut out.vertices,&mut work)?;
            }
        }
        let last=out.vertices.len();
        let new=&out.vertices[first..last];
        out.length_mm+=validate_ring(new,&domain,&mut work)?*map.step_mm;
        out.loops.push(first..last);
        sweep_ring(before,before_full,v,radius,[w,h],&mut work)?;
        sweep_ring(after,after_full,new,radius,[w,h],&mut work)?;
    }
    if expected!=paths.vertices.len() { return Err("Vertices de calidad 3D sin anillo".into()); }
    if !out.length_mm.is_finite() { return Err("Longitud de calidad 3D fuera de rango".into()); }
    for (i,&v) in map.upper.iter().enumerate() {
        work.add(1)?;
        if v!=f32::NEG_INFINITY && !v.is_finite() { return Err("Altura invalida en calidad 3D".into()); }
        if f64::from(v)>z {continue;}
        let bit=1u64<<(i%64);
        let (b,a)=(before[i/64]&bit!=0,after[i/64]&bit!=0);
        let (bf,af)=(before_full[i/64]&bit!=0,after_full[i/64]&bit!=0);
        let c=&mut out.coverage;
        c.free_cells+=1; c.before+=b as usize; c.after+=a as usize;
        c.lost+=(b&&!a) as usize; c.gained+=(!b&&a) as usize;
        c.whole_before+=bf as usize; c.whole_after+=af as usize; c.whole_lost+=(bf&&!af) as usize;
    }
    if cancel.load(Ordering::Relaxed) {return Err("Calidad 3D cancelada".into());}
    out.work=work.used;
    Ok(out)
}

/// Evidencia de celdas completas barridas por los segmentos XY ejecutados a
/// una misma Z. No actualiza material, ni supone cobertura de otras cotas.
pub(crate) fn full_sweep_mask(map:&Envelope, paths:&Quality, radius_mm:f64, limits:Limits, cancel:&AtomicBool)->Result<Vec<u64>,String> {
    let [w,h]=map.dimensions;
    let n=w.checked_mul(h).ok_or("Dimension de barrido 3D fuera de rango")?;
    let radius=radius_mm/map.step_mm;
    if w==0 || h==0 || w>1_000_000_000 || h>1_000_000_000 || n!=map.upper.len()
        || !map.step_mm.is_finite() || map.step_mm<=0. || !radius.is_finite() || radius<=0. || radius>1e9 {
        return Err("Entradas de barrido de celdas completas invalidas".into());
    }
    let mut work=Work{used:0,limit:limits.max_work,cancel};
    work.add(1)?;
    let mut bits=Vec::new();
    let mut bytes=0;
    reserve(&mut bits,n.div_ceil(64),&mut bytes,limits.bytes)?;
    bits.resize(n.div_ceil(64),0);
    let guard=128.*f64::EPSILON*(w.max(h) as f64+radius+1.);
    let r=(radius-guard-0.5f64.hypot(0.5)).max(0.);
    let mut end=0;
    for range in &paths.loops {
        work.add(1)?;
        if range.start!=end || range.end>paths.vertices.len() || range.end.saturating_sub(range.start)<3 {
            return Err("Indices de barrido 3D invalidos".into());
        }
        end=range.end;
        let v=&paths.vertices[range.clone()];
        for (i,&a) in v.iter().enumerate() {
            work.add(1)?;
            if a.x as usize>w || a.y as usize>h {return Err("Vertice de barrido fuera del mapa".into());}
            let b=v[(i+1)%v.len()];
            // Validar ambos extremos antes de convertirlos en indices.
            if b.x as usize>w || b.y as usize>h {return Err("Vertice de barrido fuera del mapa".into());}
            sweep(&mut bits,a,b,r,[w,h],&mut work)?;
        }
    }
    if end!=paths.vertices.len() {return Err("Vertices de barrido sin anillo".into());}
    if cancel.load(Ordering::Relaxed) {return Err("Barrido 3D cancelado".into());}
    Ok(bits)
}

/// Comprueba un enlace de corte dentro del dominio autorizado a Z.
/// No acredita ausencia de material. Presupuesto acumulado del nivel.
pub(crate) fn link_allowed(map: &Envelope, z: f64, a: Vertex, b: Vertex,
    left: &mut u64, cancel: &AtomicBool) -> Result<bool, String> {
    let mut work = Work { used: 0, limit: *left, cancel };
    work.add(1)?;
    let result = Domain { map, z }.allows(a, b, true, &mut work)?;
    *left -= work.used;
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;
    use super::super::{rough_3d_clearing as clearing, rough_3d_levels as levels, rough_3d_regions as regions};
    const LIMITS: Limits=Limits{bytes:256*1024*1024,max_work:2_000_000_000};
    const CLEAR: clearing::Limits=clearing::Limits{bytes:512*1024*1024,max_bands:4096,max_edges:12_000_000};
    const REGION: regions::Limits=regions::Limits{bytes:256*1024*1024,max_boundary_edges:64_000_000};
    fn v(x:u32,y:u32)->Vertex {Vertex{x,y}}
    fn map(w:usize,h:usize,upper:Vec<f32>)->Envelope {
        Envelope{source_origin:[-10.,20.],step_mm:1.,padding:[0;4],dimensions:[w,h],upper,accounted_bytes:0,work_bound:0}
    }
    fn paths(m:&Envelope,z:f64,pitch:f64,c:&AtomicBool)->Clearing {
        let r=regions::extract(m,z,REGION,c).unwrap();
        clearing::plan(m,&r,pitch,CLEAR,c).unwrap()
    }
    #[test]
    fn rough_3d_quality_exact_segments() {
        let c=AtomicBool::new(false);
        let mut work=Work{used:0,limit:LIMITS.max_work,cancel:&c};
        let m=map(3,3,vec![0.,0.,0.,0.,5.,0.,0.,0.,0.]);
        let d=Domain{map:&m,z:0.};
        assert!(!d.allows(v(0,0),v(3,3),true,&mut work).unwrap());
        assert!(!d.allows(v(3,3),v(0,0),false,&mut work).unwrap());
        assert!(d.allows(v(0,1),v(3,1),true,&mut work).unwrap());
        assert!(d.allows(v(0,0),v(3,1),true,&mut work).unwrap());
        assert!(d.allows(v(3,1),v(0,0),true,&mut work).unwrap());
        let m=map(2,2,vec![0.,5.,5.,0.]);
        let d=Domain{map:&m,z:0.};
        assert!(d.allows(v(0,0),v(2,2),false,&mut work).unwrap());
        assert!(!d.allows(v(0,0),v(2,2),true,&mut work).unwrap());
        assert!(!d.allows(v(0,1),v(2,1),true,&mut work).unwrap());
        let p=paths(&m,0.,2.,&c);
        let q=analyze(&m,0.,&p,3.,1.,LIMITS,&c).unwrap();
        assert_eq!(q.untouched_diagonal,2);
        assert_eq!(q.vertices,p.vertices);
    }
    #[test]
    fn rough_3d_quality_sweep_matches_exhaustive() {
        let c=AtomicBool::new(false);
        let mut work=Work{used:0,limit:LIMITS.max_work,cancel:&c};
        let [w,h]: [usize; 2]=[9,7];
        for ax in 0..=w as u32 {for ay in 0..=h as u32 {
            for bx in 0..=w as u32 {for by in 0..=h as u32 {
                let (a,b)=(v(ax,ay),v(bx,by));
                if a==b {continue;}
                for r in [0.37f64,1.23,2.51] {
                    let mut bits=vec![0u64;(w*h).div_ceil(64)];
                    sweep(&mut bits,a,b,r,[w,h],&mut work).unwrap();
                    for i in 0..w*h {
                        let expected=dist2([(i%w) as f64+0.5,(i/w) as f64+0.5],xy(a),xy(b))<=r*r;
                        assert_eq!(bits[i/64]&(1u64<<(i%64))!=0,expected,"{a:?} {b:?} r={r} i={i}");
                    }
                }
            }}
        }}
    }
    #[test]
    fn rough_3d_quality_staircase_and_coverage() {
        let c=AtomicBool::new(false);
        let m=map(40,40,(0..1600).map(|i|if i%40>=i/40 {0.}else{5.}).collect());
        let p=paths(&m,0.,3.,&c);
        let q=analyze(&m,0.,&p,3.,1.,LIMITS,&c).unwrap();
        assert!(q.vertices.len()<p.vertices.len());
        assert!(q.length_mm<=p.length_mm+1e-8);
        assert_eq!(q.loops.len(),p.loops.len());
        assert_eq!(q.coverage.free_cells,820);
        assert_eq!(q.coverage.after+q.coverage.lost,q.coverage.before+q.coverage.gained);
        assert!(q.coverage.whole_after<=q.coverage.after);
        assert!(q.coverage.whole_before<=q.coverage.before);
        // Contraste independiente de la mascara final: distancia a todos los segmentos.
        let mut sample=0;
        let mut whole=0;
        let r=3.-128.*f64::EPSILON*(40.+3.+1.);
        for i in 0..1600 {
            if m.upper[i]>0. {continue;}
            let center=[(i%40) as f64+0.5,(i/40) as f64+0.5];
            let mut best=f64::INFINITY;
            for range in &q.loops {
                let vs=&q.vertices[range.clone()];
                for (j,&a) in vs.iter().enumerate() {
                    best=best.min(dist2(center,xy(a),xy(vs[(j+1)%vs.len()])));
                }
            }
            sample+=(best<=r*r) as usize;
            whole+=(best<=(r-0.5f64.hypot(0.5)).powi(2)) as usize;
        }
        assert_eq!(sample,q.coverage.after);
        assert_eq!(whole,q.coverage.whole_after);
        let same=analyze(&m,0.,&p,3.,0.,LIMITS,&c).unwrap();
        assert_eq!(same.vertices,p.vertices);
        assert_eq!(same.coverage.lost,0);
        assert_eq!(same.coverage.gained,0);
        assert_eq!(same.coverage.whole_lost,0);
        assert!(analyze(&m,0.,&p,3.,1.,Limits{bytes:1,..LIMITS},&c).is_err());
        assert!(analyze(&m,0.,&p,3.,1.,Limits{max_work:1,..LIMITS},&c).is_err());
        assert!(analyze(&m,0.,&p,3.,3.,LIMITS,&c).is_err());
        c.store(true,Ordering::Relaxed);
        assert!(analyze(&m,0.,&p,3.,1.,LIMITS,&c).is_err());
    }
    #[test]
    #[ignore="medicion manual release sin umbral dependiente del PC"]
    fn rough_3d_quality_benchmark_200mm() {
        let c=AtomicBool::new(false);
        for step in [0.5f64,0.25,0.1,0.05] {
            let n=(200./step).round() as usize;
            let mut m=map(n,n,(0..n*n).map(|i|{
                let x=(i%n) as f64*step;
                let y=(i/n) as f64*step;
                (20.+8.*(x*0.04).sin()*(y*0.05).cos()) as f32
            }).collect());
            m.step_mm=step;
            let zs=levels::generate(32.,8.,3.,8,&c).unwrap();
            let (mut original,mut reduced,mut untouched,mut peak)=(0,0,0,0);
            let (mut before_len,mut after_len,mut elapsed)=(0.,0.,0.);
            let mut totals=Coverage::default();
            let mut work=0u64;
            for z in zs.iter().copied() {
                let p=paths(&m,z,2.4,&c);
                let start=std::time::Instant::now();
                let q=analyze(&m,z,&p,3.,step,LIMITS,&c).unwrap();
                elapsed+=start.elapsed().as_secs_f64();
                original+=p.vertices.len(); reduced+=q.vertices.len(); untouched+=q.untouched_diagonal;
                peak=peak.max(q.accounted_bytes); work+=q.work;
                before_len+=p.length_mm; after_len+=q.length_mm;
                assert_eq!(p.loops.len(),q.loops.len());
                let cov=q.coverage;
                totals.free_cells+=cov.free_cells; totals.before+=cov.before; totals.after+=cov.after;
                totals.lost+=cov.lost; totals.gained+=cov.gained;
                totals.whole_before+=cov.whole_before; totals.whole_after+=cov.whole_after; totals.whole_lost+=cov.whole_lost;
            }
            println!("[ROUGH_3D_QUALITY] step={step} cells={} levels={} tolerance_mm={step} vertices_before={original} vertices_after={reduced} diagonal_unchanged={untouched} length_before_mm={before_len:.3} length_after_mm={after_len:.3} free_samples={} covered_before={} covered_after={} lost={} gained={} whole_before={} whole_after={} whole_lost={} accounted_bytes={peak} work={work} elapsed_s={elapsed:.6}",n*n,zs.len(),totals.free_cells,totals.before,totals.after,totals.lost,totals.gained,totals.whole_before,totals.whole_after,totals.whole_lost);
        }
    }
}
