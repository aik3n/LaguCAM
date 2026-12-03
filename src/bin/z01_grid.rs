//! Z01 raster and Z03 experimental contact benchmark; no NC.
#[path = "../cam_geometry/zgrid_tool.rs"]
mod zgrid_tool;
use cam_libre_visor::cam_geometry::contact_solver::CutterGeometry;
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
fn samples(lo:f64,hi:f64,step:f64,grid_step:f64)->Result<Vec<Axis>,String>{
    if !step.is_finite() || step<=0.0 || hi<=lo {return Err("Paso o extension de mecanizado invalido".into());}
    let n=((hi-lo)/step).ceil().max(1.0);
    if !n.is_finite() || n>10_000_000.0 {return Err("Demasiadas posiciones".into());}
    let n=n as usize+1;
    let mut out=Vec::new();out.try_reserve_exact(n).map_err(|_|"Memoria insuficiente")?;
    for i in 0..n {let v=if i+1==n{hi}else{lo+(i as f64*step).min(hi-lo)};out.push(axis_position(v,lo,grid_step)?);}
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

fn run()->Result<(),String>{
    let args:Vec<_>=std::env::args_os().collect();if args.len()!=3 && args.len()!=6{return Err("Uso: z01_grid <STL binario> <paso XY> [<paso longitudinal> <paso lateral> <diametro esferica>]".into());}
    let step:f64=args[2].to_str().ok_or("Paso invalido")?.parse().map_err(|_|"Paso invalido")?;
    let config=if args.len()==6 {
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
    if let Some((longitudinal,stepover,diameter))=config {benchmark(&grid,hi,longitudinal,stepover,diameter,start)?;}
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
#[test]fn budget(){assert!(Grid::new([0.,0.],[100.,100.],0.01,1024).is_err());}
}
