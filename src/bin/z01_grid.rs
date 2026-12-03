//! Z-grid experimental contact benchmark and BVH comparison; no NC.
use cam_libre_visor::cam_geometry::contact_solver::{CutterGeometry, ContactQuery, ContactSolver};
use cam_libre_visor::cam_geometry::service::ContactEngineLimits;
use cam_libre_visor::cam_geometry::zgrid::{Grid,GridSource,PhaseBank,Axis,PHASES,axis_position,contact,lower_bound_ball,accept_bound};
use std::{path::Path,sync::atomic::AtomicBool,time::Instant};
const HYBRID_TOLS:[f64;4]=[0.01,0.025,0.05,0.1];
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
    let bank=PhaseBank::new(cutter,grid.step())?;
    let xs=samples(grid.origin()[0],hi[0],longitudinal,grid.step())?;
    let ys=samples(grid.origin()[1],hi[1],stepover,grid.step())?;
    let queries=xs.len().checked_mul(ys.len()).ok_or("Consultas fuera de rango")?;
    if queries>12_000_000{return Err("Presupuesto de consultas excedido".into());}
    let phase_bytes=bank.bytes();
    let phase_s=prep.elapsed().as_secs_f64();
    let geometry_s=start.elapsed().as_secs_f64()-phase_s;
    let t=Instant::now();let mut hits=0usize;let mut zmin=f64::INFINITY;let mut zmax=f64::NEG_INFINITY;let mut sum=0.0;let mut taps=0u64;
    for &y in &ys { for &x in &xs {
        taps+=bank.tap_count(x,y) as u64;
        if let Some(z)=contact(grid,&bank,x,y){hits+=1;zmin=zmin.min(z);zmax=zmax.max(z);sum+=z;}
    }}
    let contacts_s=t.elapsed().as_secs_f64();
    eprintln!("[ZGRID CONTACT] cutter={cutter:?} grid_step={} longitudinal={longitudinal} stepover={stepover} phases_per_axis={PHASES} phase_bytes={phase_bytes} workers=1",grid.step());
    eprintln!("[ZGRID CONTACT PERF] passes={} samples_per_pass={} queries={queries} hits={hits} taps={taps} zmin={zmin:.9} zmax={zmax:.9} zsum={sum:.9} geometry_s={geometry_s:.6} phase_s={phase_s:.6} contacts_s={contacts_s:.6} total_s={:.6} queries_per_s={:.1}",ys.len(),xs.len(),start.elapsed().as_secs_f64(),queries as f64/contacts_s.max(f64::MIN_POSITIVE));
    Ok(())
}


// Compare the same XY points, with zero allowance, against the existing BVH.
// This diagnostic never creates a toolpath or NC.
const COMPARE_TOL: [f64;4]=[0.01,0.025,0.05,0.1];
const COMPARE_EPS: f64=1e-6;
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
                self.negative+=u64::from(d<0.0);self.below_eps+=u64::from(d < -COMPARE_EPS);
                for (i,t) in COMPARE_TOL.iter().enumerate(){self.within[i]+=u64::from(d.abs()<=*t);}
                let entry=(d,x,y,a,b);
                if self.min.is_none_or(|v|d<v.0){self.min=Some(entry);}
                if self.max.is_none_or(|v|d>v.0){self.max=Some(entry);}
            }
        } Ok(())
    }
    fn report(&self){
        eprintln!("[GRID BVH MATCH] both={} neither={} missing_grid={} extra_grid={} negative_raw={} negative_gt_1e-6={}",self.both,self.neither,self.missing_grid,self.extra_grid,self.negative,self.below_eps);
        if self.both>0 {
            let n=self.both as f64;
            eprintln!("[GRID BVH ERROR] signed_mean={:.12} mae={:.12} rms={:.12} min={:.12} max={:.12}",self.sum/n,self.abs_sum/n,(self.squares/n).sqrt(),self.min.unwrap().0,self.max.unwrap().0);
            for (i,t) in COMPARE_TOL.iter().enumerate(){eprintln!("[GRID BVH TOL] abs_le={t} count={} pct={:.6}",self.within[i],100.0*self.within[i] as f64/n);}
            for (name,item) in [("min",self.min),("max",self.max)] {
                if let Some((d,x,y,a,b))=item{eprintln!("[GRID BVH EXTREME] kind={name} x={x:.12} y={y:.12} grid={a:.12} bvh={b:.12} delta={d:.12}");}
            }
        }
        if let Some((x,y,z))=self.first_missing{eprintln!("[GRID BVH MISSING] x={x:.12} y={y:.12} bvh={z:.12}");}
        if let Some((x,y,z))=self.first_extra{eprintln!("[GRID BVH EXTRA] x={x:.12} y={y:.12} grid={z:.12}");}
    }
}
fn compare(grid:&Grid,hi:[f64;2],longitudinal:f64,stepover:f64,diameter:f64,path:&Path,triangles:usize)->Result<(),String>{
    let cutter=CutterGeometry::BallNose{diameter_model:diameter};
    let bank=PhaseBank::new(cutter,grid.step())?;
    let xs=samples(grid.origin()[0],hi[0],longitudinal,grid.step())?;
    let ys=samples(grid.origin()[1],hi[1],stepover,grid.step())?;
    let queries=xs.len().checked_mul(ys.len()).ok_or("Consultas fuera de rango")?;
    if queries>12_000_000{return Err("Presupuesto de consultas excedido".into());}
    let cancel=AtomicBool::new(false);
    let limits=ContactEngineLimits{max_triangles:21_000_000,max_accounted_bytes:850*1024*1024,cache_bytes:32*1024*1024};
    let prep=Instant::now();
    let (mut solver,report)=ContactSolver::open_stl(path,limits,&cancel).map_err(|e|format!("BVH: {e:?}"))?;
    if report.triangles!=triangles{return Err("Numero de triangulos BVH distinto".into());}
    eprintln!("[GRID BVH] grid_step={} queries={queries} allowance=0 workers=1 bvh_prepare_s={:.6} bvh_accounted_bytes={} grid_bytes={} phase_bytes={}",grid.step(),prep.elapsed().as_secs_f64(),report.memory.accounted_bytes,grid.bytes(),bank.bytes());
    let t=Instant::now();let mut stats=Difference::default();
    let mut hybrid:[Difference;4]=std::array::from_fn(|_|Difference::default());
    let mut accepted=[0u64;4];let mut no_lower=0u64;let mut bad_lower=0u64;
    let mut worst_lower_excess=0.0_f64;
    for (j,&ay) in ys.iter().enumerate(){
        let y=sample_coordinate(grid.origin()[1],hi[1],stepover,j,ys.len());
        for (i,&ax) in xs.iter().enumerate(){
            let x=sample_coordinate(grid.origin()[0],hi[0],longitudinal,i,xs.len());
            let a=contact(grid,&bank,ax,ay);
            let b=solver.solve(ContactQuery{x_model:x,y_model:y,cutter,allowance_model:0.0},&cancel).map_err(|e|format!("BVH ({x},{y}): {e:?}"))?.tip_z_model;
            stats.add(x,y,a,b)?;
            let lower=lower_bound_ball(grid,&bank,ax,ay);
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
        if (j+1)%500==0{eprintln!("[GRID BVH PROGRESS] rows={}/{}",j+1,ys.len());}
    }
    let elapsed=t.elapsed().as_secs_f64();
    stats.report();
    eprintln!("[GRID HYBRID BOUNDS] no_lower={no_lower} invalid_lower_gt_1e-6={bad_lower} worst_lower_excess={worst_lower_excess:.12}");
    for (i,tol) in HYBRID_TOLS.iter().enumerate(){
        let d=&hybrid[i];let n=d.both.max(1) as f64;
        eprintln!("[GRID HYBRID] tol={tol} grid={} fallback={} grid_pct={:.6} negative={} missing={} extra={} mae={:.12} rms={:.12} max={:.12}",accepted[i],queries as u64-accepted[i],100.0*accepted[i] as f64/queries as f64,d.negative,d.missing_grid,d.extra_grid,d.abs_sum/n,(d.squares/n).sqrt(),d.max.map_or(0.0,|v|v.0));
    }
    eprintln!("[GRID BVH PERF] compared={} comparison_s={elapsed:.6}",queries);
    Ok(())
}

fn run()->Result<(),String>{
    let args:Vec<_>=std::env::args_os().collect();if args.len()!=3 && args.len()!=6 && !(args.len()==7 && args[6]=="--compare"){return Err("Uso: z01_grid <STL binario> <paso XY> [<paso longitudinal> <paso lateral> <diametro esferica> [--compare]]".into());}
    let step:f64=args[2].to_str().ok_or("Paso invalido")?.parse().map_err(|_|"Paso invalido")?;
    let config=if args.len()>=6 {
        let parse=|i:usize|->Result<f64,String>{let x:f64=args[i].to_str().ok_or("Parametro invalido")?.parse().map_err(|_|"Parametro invalido")?;if !x.is_finite()||x<=0.0{return Err("Parametro no positivo".into());}Ok(x)};
        Some((parse(3)?,parse(4)?,parse(5)?))
    }else{None};

    let start=Instant::now();
    let cancel=AtomicBool::new(false);
    let source=GridSource::open(Path::new(&args[1]),step,850*1024*1024,None,&cancel)?;
    let grid=source.grid();let hi=source.upper_xy();let count=source.triangles();
    if let Some((longitudinal,stepover,diameter))=config {
        benchmark(grid,hi,longitudinal,stepover,diameter,start)?;
        if args.len()==7 {compare(grid,hi,longitudinal,stepover,diameter,Path::new(&args[1]),count)?;}
    }
    source.check_source()?;
    Ok(())
}
fn main(){if let Err(e)=run(){eprintln!("[ZGRID ERROR] {e}");std::process::exit(1);}}
#[cfg(test)] mod tests {use super::*;
#[test]fn independent_sampling(){let a=samples(0.,255.16000366210938,0.1,0.025).unwrap();let b=samples(0.,200.,0.1,0.025).unwrap();assert_eq!((a.len(),b.len()),(2553,2001));}
#[test]fn comparison_statistics(){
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
#[test]fn comparison_coordinates_match_phases(){
    let a=samples(0.,1.03,0.097,0.025).unwrap();
    for (i,p) in a.iter().enumerate(){let x=sample_coordinate(0.,1.03,0.097,i,a.len());let q=axis_position(x,0.,0.025).unwrap();assert_eq!(*p,q);}
    assert_eq!(sample_coordinate(0.,1.03,0.097,a.len()-1,a.len()),1.03);
}
}
