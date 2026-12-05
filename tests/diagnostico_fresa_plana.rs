use cam_libre_visor::{
    material_sim::{CutSegment, CutterShape, CutterSpec, StockBox},
    sparse_material::{SparseConfig, SparseMaterial},
};
use std::sync::atomic::{AtomicBool, AtomicUsize};

#[test]
fn flat_floor_full_grid_and_gpu_payload() {
    let cfg = SparseConfig {
        stock: StockBox {
            min_mm: [0.0, 0.0, -20.0],
            size_mm: [50.0, 50.0, 20.0],
        },
        cutter: CutterSpec {
            shape: CutterShape::Flat,
            diameter_mm: 10.0,
            cutting_length_mm: 15.0,
        },
        spacing_mm: 0.05,
        checkpoint_every: 2,
        max_checkpoints: 3,
        height_budget_mib: 64,
    };
    let moves = [CutSegment {
        from_model_mm: [10.0, 25.0, -5.0],
        to_model_mm: [40.0, 25.0, -5.0],
        spindle_on: true,
        rapid: false,
        nc_line: 1,
    }];
    for mode in ["final", "reproduccion"] {
        let mut field = SparseMaterial::new(cfg).unwrap();
        let [nx, ny] = field.cells();
        let [sx, sy] = field.spacing_mm();
        let mut upload = vec![20.0_f32; nx * ny];
        let targets: &[f64] = if mode == "final" {
            &[1.0]
        } else {
            &[0.1, 0.37, 0.65, 1.0, 0.0, 0.5, 1.0]
        };
        for &t in targets {
            if mode == "final" {
                field
                    .calculate_final(&moves, &AtomicBool::new(false), &AtomicUsize::new(0))
                    .unwrap();
            } else {
                field.seek(&moves, t).unwrap();
            }
            for region in field.take_dirty_regions() {
                assert!(region.x + region.width <= nx && region.y + region.height <= ny);
                assert_eq!(region.values.len(), region.width * region.height);
                for row in 0..region.height {
                    let dst = (region.y + row) * nx + region.x;
                    let src = row * region.width;
                    upload[dst..dst + region.width]
                        .copy_from_slice(&region.values[src..src + region.width]);
                }
            }
            let mut cut = 0usize;
            let mut intact = 0usize;
            let mut intermediate = 0usize;
            let end_x = 10.0 + 30.0 * t;
            for iy in 0..ny {
                for ix in 0..nx {
                    let x = ix as f64 * sx;
                    let y = iy as f64 * sy;
                    let z = field.height_at(ix, iy).unwrap();
                    let gpu_z = upload[iy * nx + ix] as f64 - 20.0;
                    assert_eq!(z, gpu_z, "Payload {mode} t={t} XY=({x},{y})");
                    if z == -5.0 {
                        cut += 1;
                    } else if z == 0.0 {
                        intact += 1;
                    } else {
                        intermediate += 1;
                    }
                    let d = (x - x.clamp(10.0, end_x)).hypot(y - 25.0);
                    // Exclude exact tangencies from the footprint test only.
                    if t == 0.0 || d > 5.0 + 1e-8 {
                        assert_eq!(z, 0.0, "Exterior {mode} t={t} XY=({x},{y})");
                    } else if d < 5.0 - 1e-8 {
                        assert_eq!(z, -5.0, "Fondo {mode} t={t} XY=({x},{y})");
                    }
                }
            }
            println!(
                "{mode} t={t:.2}: {nx}x{ny}, paso={sx:.5}/{sy:.5} mm; corte={cut}, intacto={intact}, alturas intermedias={intermediate}"
            );
            assert_eq!(
                intermediate, 0,
                "La fresa plana no debe generar alturas intermedias"
            );
        }
    }
}
