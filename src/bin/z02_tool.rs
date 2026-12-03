//! Tool kernel diagnostic; does not generate toolpaths or NC.
use cam_libre_visor::cam_geometry::zgrid_tool;
use cam_libre_visor::cam_geometry::contact_solver::CutterGeometry;
use zgrid_tool::Kernel;
fn run() -> Result<(), String> {
    for step in [0.1,0.05,0.025,0.01] {
        for cutter in [CutterGeometry::Flat{diameter_model:0.1}, CutterGeometry::BallNose{diameter_model:0.1}, CutterGeometry::BullNose{diameter_model:0.1,corner_radius_model:0.025}, CutterGeometry::VBit{diameter_model:0.1,included_angle_deg:90.0}, CutterGeometry::ConicalFlat{diameter_model:0.1,tip_diameter_model:0.025,included_angle_deg:30.0}, CutterGeometry::ConicalBall{diameter_model:0.1,tip_sphere_radius_model:0.025,included_angle_deg:30.0}] {
            let start=std::time::Instant::now();
            let k=Kernel::build(cutter,step,64*1024*1024)?;
            let zmax=k.taps.iter().map(|t|t.z).fold(0.0_f64,f64::max);
            let extent=k.taps.iter().map(|t|t.dx.abs().max(t.dy.abs())).max().unwrap_or(0);
            println!("[ZGRID TOOL] cutter={cutter:?} step={} radius={} extent={} taps={} bytes={} zmax={:.12} build_s={:.9}", k.step,k.radius,extent,k.taps.len(),k.taps.capacity()*std::mem::size_of::<zgrid_tool::Tap>(),zmax,start.elapsed().as_secs_f64());
        }
    }
    Ok(())
}
fn main(){ if let Err(e)=run(){eprintln!("[ZGRID TOOL ERROR] {e}");std::process::exit(1);} }
