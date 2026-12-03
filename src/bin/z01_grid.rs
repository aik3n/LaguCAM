//! Z01 raster and Z03 experimental contact benchmark; no NC.
#[allow(dead_code)] // Z02 diagnostic uses the cell-centred kernel API.
#[path = "../cam_geometry/zgrid_tool.rs"]
mod zgrid_tool;
use cam_libre_visor::cam_geometry::contact_solver::{CutterGeometry, ContactQuery, ContactSolver};
use cam_libre_visor::cam_geometry::service::ContactEngineLimits;
use std::sync::atomic::AtomicBool;
use zgrid_tool::Kernel;
use std::{fs::OpenOptions, io::{BufReader, Read, Seek, SeekFrom}, path::Path, time::Instant};
#[derive(Clone, Copy, Debug)]
struct P { x:f64, y:f64, z:f64 }
// Clip a convex polygon against one axis-aligned half-plane. Fixed buffers:
// a triangle clipped by a rectangle has at most seven vertices.
fn clip(src:&[P], dst:&mut [P; 12], axis:usize, bound:f64, lower:bool)->usize {
    if src.is_empty() { return 0; }
    let coord=|p:P| if axis==0 {p.x} else {p.y};
    let inside=|p:P| if lower {coord(p)>=bound} else {coord(p)<=bound};
    let mut n=0; let mut a=src[src.len()-1];
    for &b in src {
        if inside(a)!=inside(b) {
            let t=((bound-coord(a))/(coord(b)-coord(a))).clamp(0.,1.);
            let mut p=P{x:a.x+(b.x-a.x)*t,y:a.y+(b.y-a.y)*t,z:a.z+(b.z-a.z)*t};
            if axis==0 {p.x=bound;} else {p.y=bound;}
            dst[n]=p; n+=1;
        }
        if inside(b) {dst[n]=b;n+=1;}
        a=b;
    } n
}
fn triangle(r:&[u8;50])->Result<[P;3],String>{
    let mut p=[P{x:0.,y:0.,z:0.};3];
    for (i,v) in p.iter_mut().enumerate(){
        let f=|j| f32::from_le_bytes(r[j..j+4].try_into().unwrap()) as f64;
        *v=P{x:f(12+i*12),y:f(16+i*12),z:f(20+i*12)};
        if !v.x.is_finite()||!v.y.is_finite()||!v.z.is_finite(){return Err("STL no finito".into());}
    } Ok(p)
}
struct Grid { origin:[f64;2], step:f64, nx:usize, ny:usize, z:Vec<f32> }
impl Grid {
    fn new(lo:[f64;2],hi:[f64;2],step:f64,budget:usize)->Result<Self,String>{
        if !step.is_finite()||step<=0.||lo.iter().chain(hi.iter()).any(|x|!x.is_finite()){return Err("Paso o limites invalidos".into());}
        let dim=|i:usize|->Result<usize,String>{let n=((hi[i]-lo[i])/step).ceil().max(1.); if hi[i]<lo[i]||!n.is_finite()||n>u32::MAX as f64{return Err("Dimension invalida".into());} Ok(n as usize)};
        let nx=dim(0)?;let ny=dim(1)?;
        let count=nx.checked_mul(ny).ok_or("Rejilla demasiado grande")?;
        if count.checked_mul(4).ok_or("Memoria fuera de rango")?>budget{return Err(format!("Rejilla requiere {} MiB; presupuesto {} MiB",count as f64*4./1048576.,budget/1048576));}
        let mut z=Vec::new();z.try_reserve_exact(count).map_err(|_|"Memoria insuficiente")?;z.resize(count,f32::NEG_INFINITY);
        Ok(Self{origin:lo,step,nx,ny,z})
    }
    fn raster(&mut self,mut p:[P;3])->Result<u64,String>{
        for v in &mut p {v.x=(v.x-self.origin[0])/self.step;v.y=(v.y-self.origin[1])/self.step; if !v.x.is_finite()||!v.y.is_finite(){return Err("Coordenadas fuera de rango".into());}}
        let lo=|axis:usize|p.iter().map(|v|if axis==0{v.x}else{v.y}).fold(f64::INFINITY,f64::min);
        let hi=|axis:usize|p.iter().map(|v|if axis==0{v.x}else{v.y}).fold(f64::NEG_INFINITY,f64::max);
        let range=|axis:usize,n:usize|{let a=(lo(axis).ceil()-1.).clamp(0.,(n-1) as f64) as usize;let b=hi(axis).floor().clamp(0.,(n-1) as f64) as usize;a..=b};
        let zero=P{x:0.,y:0.,z:0.};let mut a=[zero;12];let mut b=[zero;12];let mut c=[zero;12];let mut d=[zero;12];let mut visits=0u64;
        for y in range(1,self.ny){
            let n=clip(&p,&mut a,1,y as f64,true);let n=clip(&a[..n],&mut b,1,y as f64+1.,false);if n==0{continue;}
            let min=b[..n].iter().map(|v|v.x).fold(f64::INFINITY,f64::min);let max=b[..n].iter().map(|v|v.x).fold(f64::NEG_INFINITY,f64::max);
            let x0=(min.ceil()-1.).clamp(0.,(self.nx-1) as f64) as usize;let x1=max.floor().clamp(0.,(self.nx-1) as f64) as usize;
            for x in x0..=x1 {
                let m=clip(&b[..n],&mut c,0,x as f64,true);let m=clip(&c[..m],&mut d,0,x as f64+1.,false);if m==0{continue;}
                let h=d[..m].iter().map(|v|v.z).fold(f64::NEG_INFINITY,f64::max);let mut f=h as f32;
                if (f as f64)<h {f=f.next_up();} if !f.is_finite(){return Err("Altura fuera de rango".into());}
                let i=y*self.nx+x;self.z[i]=self.z[i].max(f);visits+=1;
            }
        } Ok(visits)
    }
}
// The axis remains at the requested XY. Only the tool's lower envelope
// is bounded over a narrow phase interval, never by snapping the toolpath.
const PHASES: usize = 16;
const KERNEL_BUDGET: usize = 64 * 1024 * 1024;
struct PhaseBank { kernels: Vec<Kernel> }
impl PhaseBank {
    fn new(cutter: CutterGeometry, step: f64) -> Result<Self,String> {
        let mut kernels=Vec::with_capacity(PHASES*PHASES);
        let mut remaining=KERNEL_BUDGET;
        for y in 0..PHASES { for x in 0..PHASES {
            let lo=[x as f64/PHASES as f64-0.5,y as f64/PHASES as f64-0.5];
            let hi=[(x+1) as f64/PHASES as f64-0.5,(y+1) as f64/PHASES as f64-0.5];
            // Enlarge intervals slightly to cover ordinary coordinate roundoff.
            let lo=lo.map(|v|(v-1e-8).max(-0.5));
            let hi=hi.map(|v|(v+1e-8).min(0.5));
            let k=Kernel::build_phase(cutter,step,remaining,lo,hi)?;
            remaining=remaining.checked_sub(k.taps.capacity()*std::mem::size_of::<zgrid_tool::Tap>()).ok_or("Memoria de kernels excedida")?;
            kernels.push(k);
        }}
        Ok(Self{kernels})
    }
    fn bytes(&self)->usize { self.kernels.iter().map(|k|k.taps.capacity()*std::mem::size_of::<zgrid_tool::Tap>()).sum() }
}
#[derive(Clone,Copy)]
struct Axis { cell:i64, phase:usize }
fn axis_position(value:f64,origin:f64,step:f64)->Result<Axis,String>{
    let u=(value-origin)/step;
    if !u.is_finite() || u.abs()>u32::MAX as f64 {return Err("Posicion fuera de rango".into());}
    let cell=u.floor();
    let phase=(((u-cell)*PHASES as f64).floor() as usize).min(PHASES-1);
    Ok(Axis{cell:cell as i64,phase})
}
fn contact(grid:&Grid, bank:&PhaseBank, x:Axis,y:Axis)->Option<f64>{
    let k=&bank.kernels[y.phase*PHASES+x.phase];
    let mut best=f64::NEG_INFINITY;
    for t in &k.taps {
        let ix=x.cell+i64::from(t.dx);let iy=y.cell+i64::from(t.dy);
        if ix<0 || iy<0 || ix>=grid.nx as i64 || iy>=grid.ny as i64 {continue;}
        let z=grid.z[iy as usize*grid.nx+ix as usize];
        if z.is_finite(){best=best.max(f64::from(z)-t.z);}
    }
    best.is_finite().then_some(best)
}
// Z04.1: lower bound from a witnessed maximum in a cell entirely inside
// the cutter disk. No additional grid storage. The next lower f32 bounds
// the original maximum from below (Z01 rounds upwards).
fn lower_bound(grid:&Grid,bank:&PhaseBank,x:Axis,y:Axis)->Option<f64>{
    let k=&bank.kernels[y.phase*PHASES+x.phase];
    let radius=k.radius;
    let lo=|a:Axis| (a.phase as f64/PHASES as f64-0.5-1e-8).max(-0.5);
    let hi=|a:Axis| ((a.phase+1) as f64/PHASES as f64-0.5+1e-8).min(0.5);
    let far=|d:i32,a:Axis| (f64::from(d)-0.5-hi(a)).abs().max((f64::from(d)+0.5-lo(a)).abs());
    let mut best=f64::NEG_INFINITY;
    for t in &k.taps {
        let ix=x.cell+i64::from(t.dx);let iy=y.cell+i64::from(t.dy);
        if ix<0||iy<0||ix>=grid.nx as i64||iy>=grid.ny as i64{continue;}
        let z=grid.z[iy as usize*grid.nx+ix as usize];
        if !z.is_finite(){continue;}
        // Inflate distance slightly; never use partially covered cells.
        let d=(far(t.dx,x).hypot(far(t.dy,y))+1e-8)*grid.step;
        if d>=radius {continue;}
        let u=d/radius;
        let h=radius*(u*u/(1.0+((1.0-u)*(1.0+u)).sqrt()));
        best=best.max(f64::from(z.next_down())-h-1e-9);
    }
    best.is_finite().then_some(best)
}
const HYBRID_TOLS:[f64;4]=[0.01,0.025,0.05,0.1];
fn accept_bound(upper:Option<f64>,lower:Option<f64>,tol:f64)->bool{
    matches!((upper,lower),(Some(u),Some(l)) if u>=l && u-l<=tol)
}
fn sample_coordinate(lo:f64,hi:f64,step:f64,i:usize,n:usize)->f64 {
    if i+1==n {hi} else {lo+(i as f64*step).min(hi-lo)}
}
fn samples(lo:f64,hi:f64,step:f64,grid_step:f64)->Result<Vec<Axis>,String>{
    if !step.is_finite() || step<=0.0 || hi<=lo {return Err("Paso o extension de mecanizado invalido".into());}
    let n=((hi-lo)/step).ceil().max(1.0);
    if !n.is_finite() || n>10_000_000.0 {return Err("Demasiadas posiciones".into());}
    let n=n as usize+1;
    let mut out=Vec::new();out.try_reserve_exact(n).map_err(|_|"Memoria insuficiente")?;
    for i in 0..n {let v=sample_coordinate(lo,hi,step,i,n);out.push(axis_position(v,lo,grid_step)?);}
    Ok(out)
}
fn benchmark(grid:&Grid,hi:[f64;2],longitudinal:f64,stepover:f64,diameter:f64,start:Instant)->Result<(),String>{
    let prep=Instant::now();
    let cutter=CutterGeometry::BallNose{diameter_model:diameter};
    let bank=PhaseBank::new(cutter,grid.step)?;
    let xs=samples(grid.origin[0],hi[0],longitudinal,grid.step)?;
    let ys=samples(grid.origin[1],hi[1],stepover,grid.step)?;
    let queries=xs.len().checked_mul(ys.len()).ok_or("Consultas fuera de rango")?;
    if queries>12_000_000{return Err("Presupuesto de consultas excedido".into());}
    let phase_bytes=bank.bytes();
    let phase_s=prep.elapsed().as_secs_f64();
    let geometry_s=start.elapsed().as_secs_f64()-phase_s;
    let t=Instant::now();let mut hits=0usize;let mut zmin=f64::INFINITY;let mut zmax=f64::NEG_INFINITY;let mut sum=0.0;let mut taps=0u64;
    for &y in &ys { for &x in &xs {
        taps+=bank.kernels[y.phase*PHASES+x.phase].taps.len() as u64;
        if let Some(z)=contact(grid,&bank,x,y){hits+=1;zmin=zmin.min(z);zmax=zmax.max(z);sum+=z;}
    }}
    let contacts_s=t.elapsed().as_secs_f64();
    eprintln!("[Z03] cutter={cutter:?} grid_step={} longitudinal={longitudinal} stepover={stepover} phases_per_axis={PHASES} phase_bytes={phase_bytes} workers=1",grid.step);
    eprintln!("[Z03 PERF] passes={} samples_per_pass={} queries={queries} hits={hits} taps={taps} zmin={zmin:.9} zmax={zmax:.9} zsum={sum:.9} geometry_s={geometry_s:.6} phase_s={phase_s:.6} contacts_s={contacts_s:.6} total_s={:.6} queries_per_s={:.1}",ys.len(),xs.len(),start.elapsed().as_secs_f64(),queries as f64/contacts_s.max(f64::MIN_POSITIVE));
    Ok(())
}


// Z04 compares the same XY points, with zero allowance, against the existing BVH.
// This diagnostic never creates a toolpath or NC.
const Z04_TOL: [f64;4]=[0.01,0.025,0.05,0.1];
const Z04_EPS: f64=1e-6;
#[derive(Default)]
struct Difference {
    both:u64, neither:u64, missing_grid:u64, extra_grid:u64,
    negative:u64, below_eps:u64, within:[u64;4],
    sum:f64, abs_sum:f64, squares:f64,
    min:Option<(f64,f64,f64,f64,f64)>, max:Option<(f64,f64,f64,f64,f64)>,
    first_missing:Option<(f64,f64,f64)>, first_extra:Option<(f64,f64,f64)>,
}
impl Difference {
    fn add(&mut self,x:f64,y:f64,grid:Option<f64>,reference:Option<f64>)->Result<(),String>{
        if grid.is_some_and(|v|!v.is_finite()) || reference.is_some_and(|v|!v.is_finite()) {return Err("Contacto no finito".into());}
        match (grid,reference) {
            (None,None)=>self.neither+=1,
            (None,Some(b))=>{self.missing_grid+=1;self.first_missing.get_or_insert((x,y,b));},
            (Some(a),None)=>{self.extra_grid+=1;self.first_extra.get_or_insert((x,y,a));},
            (Some(a),Some(b))=>{
                let d=a-b;
                if !d.is_finite() || !(d*d).is_finite(){return Err("Diferencia fuera de rango".into());}
                self.both+=1;self.sum+=d;self.abs_sum+=d.abs();self.squares+=d*d;
                self.negative+=u64::from(d<0.0);self.below_eps+=u64::from(d < -Z04_EPS);
                for (i,t) in Z04_TOL.iter().enumerate(){self.within[i]+=u64::from(d.abs()<=*t);}
                let entry=(d,x,y,a,b);
                if self.min.is_none_or(|v|d<v.0){self.min=Some(entry);}
                if self.max.is_none_or(|v|d>v.0){self.max=Some(entry);}
            }
        } Ok(())
    }
    fn report(&self){
        eprintln!("[Z04 MATCH] both={} neither={} missing_grid={} extra_grid={} negative_raw={} negative_gt_1e-6={}",self.both,self.neither,self.missing_grid,self.extra_grid,self.negative,self.below_eps);
        if self.both>0 {
            let n=self.both as f64;
            eprintln!("[Z04 ERROR] signed_mean={:.12} mae={:.12} rms={:.12} min={:.12} max={:.12}",self.sum/n,self.abs_sum/n,(self.squares/n).sqrt(),self.min.unwrap().0,self.max.unwrap().0);
            for (i,t) in Z04_TOL.iter().enumerate(){eprintln!("[Z04 TOL] abs_le={t} count={} pct={:.6}",self.within[i],100.0*self.within[i] as f64/n);}
            for (name,item) in [("min",self.min),("max",self.max)] {
                if let Some((d,x,y,a,b))=item{eprintln!("[Z04 EXTREME] kind={name} x={x:.12} y={y:.12} grid={a:.12} bvh={b:.12} delta={d:.12}");}
            }
        }
        if let Some((x,y,z))=self.first_missing{eprintln!("[Z04 MISSING] x={x:.12} y={y:.12} bvh={z:.12}");}
        if let Some((x,y,z))=self.first_extra{eprintln!("[Z04 EXTRA] x={x:.12} y={y:.12} grid={z:.12}");}
    }
}
fn compare(grid:&Grid,hi:[f64;2],longitudinal:f64,stepover:f64,diameter:f64,path:&Path,triangles:usize)->Result<(),String>{
    let cutter=CutterGeometry::BallNose{diameter_model:diameter};
    let bank=PhaseBank::new(cutter,grid.step)?;
    let xs=samples(grid.origin[0],hi[0],longitudinal,grid.step)?;
    let ys=samples(grid.origin[1],hi[1],stepover,grid.step)?;
    let queries=xs.len().checked_mul(ys.len()).ok_or("Consultas fuera de rango")?;
    if queries>12_000_000{return Err("Presupuesto de consultas excedido".into());}
    let cancel=AtomicBool::new(false);
    let limits=ContactEngineLimits{max_triangles:21_000_000,max_accounted_bytes:850*1024*1024,cache_bytes:32*1024*1024};
    let prep=Instant::now();
    let (mut solver,report)=ContactSolver::open_stl(path,limits,&cancel).map_err(|e|format!("BVH: {e:?}"))?;
    if report.triangles!=triangles{return Err("Numero de triangulos BVH distinto".into());}
    eprintln!("[Z04] grid_step={} queries={queries} allowance=0 workers=1 bvh_prepare_s={:.6} bvh_accounted_bytes={} grid_bytes={} phase_bytes={}",grid.step,prep.elapsed().as_secs_f64(),report.memory.accounted_bytes,grid.z.capacity()*4,bank.bytes());
    let t=Instant::now();let mut stats=Difference::default();
    let mut hybrid:[Difference;4]=std::array::from_fn(|_|Difference::default());
    let mut accepted=[0u64;4];let mut no_lower=0u64;let mut bad_lower=0u64;
    let mut worst_lower_excess=0.0_f64;
    for (j,&ay) in ys.iter().enumerate(){
        let y=sample_coordinate(grid.origin[1],hi[1],stepover,j,ys.len());
        for (i,&ax) in xs.iter().enumerate(){
            let x=sample_coordinate(grid.origin[0],hi[0],longitudinal,i,xs.len());
            let a=contact(grid,&bank,ax,ay);
            let b=solver.solve(ContactQuery{x_model:x,y_model:y,cutter,allowance_model:0.0},&cancel).map_err(|e|format!("BVH ({x},{y}): {e:?}"))?.tip_z_model;
            stats.add(x,y,a,b)?;
            let lower=lower_bound(grid,&bank,ax,ay);
            no_lower+=u64::from(lower.is_none());
            if let Some(l)=lower {
                if b.is_none_or(|z|l>z+1e-6){bad_lower+=1;}
                if let Some(z)=b{worst_lower_excess=worst_lower_excess.max(l-z);}
            }
            for (k,tol) in HYBRID_TOLS.iter().copied().enumerate(){
                let use_grid=accept_bound(a,lower,tol);
                accepted[k]+=u64::from(use_grid);
                hybrid[k].add(x,y,if use_grid{a}else{b},b)?;
            }
        }
        if (j+1)%500==0{eprintln!("[Z04 PROGRESS] rows={}/{}",j+1,ys.len());}
    }
    let elapsed=t.elapsed().as_secs_f64();
    stats.report();
    eprintln!("[Z041 BOUNDS] no_lower={no_lower} invalid_lower_gt_1e-6={bad_lower} worst_lower_excess={worst_lower_excess:.12}");
    for (i,tol) in HYBRID_TOLS.iter().enumerate(){
        let d=&hybrid[i];let n=d.both.max(1) as f64;
        eprintln!("[Z041 HYBRID] tol={tol} grid={} fallback={} grid_pct={:.6} negative={} missing={} extra={} mae={:.12} rms={:.12} max={:.12}",accepted[i],queries as u64-accepted[i],100.0*accepted[i] as f64/queries as f64,d.negative,d.missing_grid,d.extra_grid,d.abs_sum/n,(d.squares/n).sqrt(),d.max.map_or(0.0,|v|v.0));
    }
    eprintln!("[Z04 PERF] compared={} comparison_s={elapsed:.6}",queries);
    Ok(())
}

fn run()->Result<(),String>{
    let args:Vec<_>=std::env::args_os().collect();if args.len()!=3 && args.len()!=6 && !(args.len()==7 && args[6]=="--compare"){return Err("Uso: z01_grid <STL binario> <paso XY> [<paso longitudinal> <paso lateral> <diametro esferica> [--compare]]".into());}
    let step:f64=args[2].to_str().ok_or("Paso invalido")?.parse().map_err(|_|"Paso invalido")?;
    let config=if args.len()>=6 {
        let parse=|i:usize|->Result<f64,String>{let x:f64=args[i].to_str().ok_or("Parametro invalido")?.parse().map_err(|_|"Parametro invalido")?;if !x.is_finite()||x<=0.0{return Err("Parametro no positivo".into());}Ok(x)};
        Some((parse(3)?,parse(4)?,parse(5)?))
    }else{None};
    let start=Instant::now();let mut opts=OpenOptions::new();opts.read(true);
    #[cfg(windows)] {use std::os::windows::fs::OpenOptionsExt;opts.share_mode(1);}
    let file=opts.open(Path::new(&args[1])).map_err(|e|e.to_string())?;let meta=file.metadata().map_err(|e|e.to_string())?;
    let mut r=BufReader::with_capacity(1024*1024,file);let mut header=[0;84];r.read_exact(&mut header).map_err(|e|e.to_string())?;
    let count=u32::from_le_bytes(header[80..84].try_into().unwrap()) as usize;
    if count==0||meta.len()!=84+count as u64*50{return Err("STL binario invalido".into());}
    let mut lo=[f64::INFINITY;2];let mut hi=[f64::NEG_INFINITY;2];let mut rec=[0;50];
    for _ in 0..count{r.read_exact(&mut rec).map_err(|e|e.to_string())?;for p in triangle(&rec)?{lo[0]=lo[0].min(p.x);lo[1]=lo[1].min(p.y);hi[0]=hi[0].max(p.x);hi[1]=hi[1].max(p.y);}}
    let scan=start.elapsed().as_secs_f64();let mut grid=Grid::new(lo,hi,step,850*1024*1024)?;
    eprintln!("[Z01] triangles={count} step={step} bounds={lo:?}..{hi:?} nx={} ny={} bytes={} scan_s={scan:.6}",grid.nx,grid.ny,grid.z.capacity()*4);
    r.seek(SeekFrom::Start(84)).map_err(|e|e.to_string())?;let t=Instant::now();let mut visits=0u64;
    for i in 0..count{r.read_exact(&mut rec).map_err(|e|e.to_string())?;visits=visits.checked_add(grid.raster(triangle(&rec)?)?).ok_or("Contador fuera de rango")?;if (i+1)%5_000_000==0{eprintln!("[Z01] processed={}",i+1);}}
    let raster=t.elapsed().as_secs_f64();let after=r.get_ref().metadata().map_err(|e|e.to_string())?;if after.len()!=meta.len()||after.modified().ok()!=meta.modified().ok(){return Err("STL cambiado".into());}
    let mut filled=0;let mut zmin=f32::INFINITY;let mut zmax=f32::NEG_INFINITY;for &z in &grid.z{if z.is_finite(){filled+=1;zmin=zmin.min(z);zmax=zmax.max(z);}}
    eprintln!("[Z01 PERF] filled={filled} empty={} cell_visits={visits} zmin={zmin} zmax={zmax} raster_s={raster:.6} total_s={:.6}",grid.z.len()-filled,start.elapsed().as_secs_f64());
    if let Some((longitudinal,stepover,diameter))=config {
        benchmark(&grid,hi,longitudinal,stepover,diameter,start)?;
        if args.len()==7 {compare(&grid,hi,longitudinal,stepover,diameter,Path::new(&args[1]),count)?;}
    }
    let final_meta=r.get_ref().metadata().map_err(|e|e.to_string())?;
    if final_meta.len()!=meta.len() || final_meta.modified().ok()!=meta.modified().ok(){return Err("STL cambiado durante comparacion".into());}
    Ok(())
}
fn main(){if let Err(e)=run(){eprintln!("[Z01 ERROR] {e}");std::process::exit(1);}}
#[cfg(test)] mod tests {use super::*;
fn p(x:f64,y:f64,z:f64)->P{P{x,y,z}}
#[test]fn slope_and_empty(){let mut g=Grid::new([0.,0.],[3.,3.],1.,1024).unwrap();g.raster([p(0.,0.,0.),p(2.,0.,2.),p(0.,2.,0.)]).unwrap();assert_eq!(g.z[0],1.);assert_eq!(g.z[1],2.);assert_eq!(g.z[8],f32::NEG_INFINITY);}
#[test]fn vertical_and_tiny(){let mut g=Grid::new([0.,0.],[2.,2.],1.,1024).unwrap();g.raster([p(0.2,0.2,1.),p(0.2,0.2,9.),p(0.2,0.3,2.)]).unwrap();assert_eq!(g.z[0],9.);g.raster([p(1.1,1.1,5.),p(1.2,1.1,5.),p(1.1,1.2,5.)]).unwrap();assert_eq!(g.z[3],5.);}
#[test]fn contact_plane_and_edge(){
    let mut g=Grid::new([0.,0.],[2.,2.],0.25,4096).unwrap();g.z.fill(5.0);
    let bank=PhaseBank::new(CutterGeometry::BallNose{diameter_model:0.1},0.25).unwrap();
    for x in [0.,0.013,0.125,0.24999,1.,2.] {for y in [0.,0.2,1.123,2.] {
        let a=axis_position(x,0.,0.25).unwrap();let b=axis_position(y,0.,0.25).unwrap();
        assert_eq!(contact(&g,&bank,a,b),Some(5.0));
    }}
    let a=axis_position(-1.,0.,0.25).unwrap();assert_eq!(contact(&g,&bank,a,a),None);
    g.z.fill(f32::NEG_INFINITY);let a=axis_position(1.,0.,0.25).unwrap();assert_eq!(contact(&g,&bank,a,a),None);
}
#[test]fn contact_slope_bound(){
    let mut g=Grid::new([0.,0.],[2.,2.],0.1,4096).unwrap();
    g.raster([p(0.,0.,0.),p(2.,0.,2.),p(0.,2.,0.)]).unwrap();
    g.raster([p(2.,2.,2.),p(2.,0.,2.),p(0.,2.,0.)]).unwrap();
    let bank=PhaseBank::new(CutterGeometry::BallNose{diameter_model:0.1},0.1).unwrap();
    for x in [0.31,0.4,0.499,0.523,1.1] {
        let z=contact(&g,&bank,axis_position(x,0.,0.1).unwrap(),axis_position(0.9,0.,0.1).unwrap()).unwrap();
        let exact=x+0.05*(2.0_f64.sqrt()-1.0);assert!(z+1e-10>=exact);assert!(z-exact<0.2);
    }
}
#[test]fn independent_sampling(){let a=samples(0.,255.16000366210938,0.1,0.025).unwrap();let b=samples(0.,200.,0.1,0.025).unwrap();assert_eq!((a.len(),b.len()),(2553,2001));}
#[test]fn z04_statistics(){
    let mut d=Difference::default();
    d.add(1.,2.,Some(0.125),Some(0.)).unwrap();
    d.add(3.,4.,Some(-0.02),Some(0.)).unwrap();
    d.add(0.,0.,Some(0.),Some(0.)).unwrap();
    d.add(0.,0.,None,Some(1.)).unwrap();
    d.add(0.,0.,Some(1.),None).unwrap();
    d.add(0.,0.,None,None).unwrap();
    assert_eq!((d.both,d.neither,d.missing_grid,d.extra_grid,d.negative,d.below_eps),(3,1,1,1,1,1));
    assert_eq!(d.within,[1,2,2,2]);
    assert_eq!(d.min.unwrap().1,3.);assert_eq!(d.max.unwrap().1,1.);
    assert!(d.add(0.,0.,Some(f64::NAN),None).is_err());
}
#[test]fn z04_coordinates_match_phases(){
    let a=samples(0.,1.03,0.097,0.025).unwrap();
    for (i,p) in a.iter().enumerate(){let x=sample_coordinate(0.,1.03,0.097,i,a.len());let q=axis_position(x,0.,0.025).unwrap();assert_eq!((p.cell,p.phase),(q.cell,q.phase));}
    assert_eq!(sample_coordinate(0.,1.03,0.097,a.len()-1,a.len()),1.03);
}
#[test]fn z041_lower_bound_plane(){
    let mut g=Grid::new([0.,0.],[2.,2.],0.025,100000).unwrap();g.z.fill(5.0);
    let bank=PhaseBank::new(CutterGeometry::BallNose{diameter_model:0.1},0.025).unwrap();
    for x in [0.,0.013,0.51,1.123,2.] {for y in [0.,0.2,1.123,2.] {
        let a=axis_position(x,0.,0.025).unwrap();let b=axis_position(y,0.,0.025).unwrap();
        if let Some(l)=lower_bound(&g,&bank,a,b){assert!(l<=5.0);}
    }}
    let a=axis_position(1.0125,0.,0.025).unwrap();
    let l=lower_bound(&g,&bank,a,a).unwrap();assert!(l>4.99 && l<=5.0);
    assert!(accept_bound(Some(5.0),Some(l),0.01));
    assert!(!accept_bound(Some(5.0),None,0.01));
    assert!(!accept_bound(Some(5.0),Some(5.1),0.1));
    g.z.fill(f32::NEG_INFINITY);assert!(lower_bound(&g,&bank,a,a).is_none());
}
#[test]fn z041_partial_cell_not_witness(){
    let mut g=Grid::new([0.,0.],[2.,2.],0.1,4096).unwrap();g.z.fill(5.0);
    let bank=PhaseBank::new(CutterGeometry::BallNose{diameter_model:0.1},0.1).unwrap();
    let a=axis_position(1.05,0.,0.1).unwrap();
    assert!(lower_bound(&g,&bank,a,a).is_none());
}
#[test]fn budget(){assert!(Grid::new([0.,0.],[100.,100.],0.01,1024).is_err());}
}
