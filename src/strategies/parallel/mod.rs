//! Adaptador de integracion del acabado paralelo.
//! El calculo de muestreo, contactos, enlaces y validacion vive en kernel.rs.
mod core_params;
pub(crate) mod editor;
pub(crate) mod job;
mod kernel;
pub(crate) mod links;
pub mod params;
pub(crate) mod result;
pub(crate) mod validation;

use self::params::ParallelTestParameters as Parameters;
use self::result::{ParallelCalculationReport, ParallelResultDetails, ParallelTimings};
use crate::{
    cam_geometry_cache::{
        CachedSource, GeometryCache, grid_cache_fits, prepare_bvh, prepare_zgrid,
        take_matching_source,
    },
    cam_results::{CamResult, NcExportPolicy},
    project::cam_provenance::CamProvenance,
    strategies::StrategyResultDetails,
    task_progress::PhaseProgress,
    tools::cam_adapter::ResolvedCutter,
};
use cam_libre_visor::{
    cam_contract::CamOperationView,
    cam_geometry::{contact_solver::CutterGeometry, stl::GeometryAffine},
    toolpath::Toolpath,
};
#[cfg(test)]
use cam_libre_visor::{
    cam_contract::CuttingConditions,
    cam_inputs::{AreaXY, Bounds},
    toolpath::RasterPattern,
};
#[cfg(test)]
use kernel::MIB;
pub(crate) use kernel::{CAM_CONTACT_PHASE, GIB, SamplingPlan};
use kernel::{CorePath, SampledPath};
use std::{
    fs,
    path::Path,
    sync::atomic::{AtomicBool, AtomicUsize, Ordering},
    thread,
};

pub(crate) const CAM_PHASES: &[&str] = &[
    "Comprobando entradas",
    "Preparando geometría",
    "Contactos y ensamblado",
    "Finalizando trayectoria",
    "Validando trayectoria",
];
// El bruto de proyecto se resuelve aqui; el nucleo solo conoce su cota fisica.
impl SamplingPlan {
    pub(crate) fn with_stock(
        self,
        stock: Option<&crate::project::stock::Stock>,
    ) -> Result<Self, String> {
        if let Some(stock) = stock {
            stock
                .validate()
                .map_err(|reason| format!("Bruto invalido: {reason}"))?;
            let maximum = stock.max().ok_or("Limites del bruto fuera de rango")?;
            if maximum.iter().zip(stock.min).any(|(&hi, lo)| hi <= lo) {
                return Err("Dimensiones del bruto no representables en f64".into());
            }
            self.with_stock_top(maximum[2])
        } else {
            Ok(self)
        }
    }
}

#[expect(
    clippy::too_many_arguments,
    reason = "Contrato existente del nucleo CAM; no alterar calculo en una limpieza UI"
)]
#[cfg(test)]
fn compute(
    path: &Path,
    expected_size: u64,
    expected_triangles: u32,
    plan: &SamplingPlan,
    cutter: CutterGeometry,
    affine: Option<GeometryAffine>,
    cancelled: &AtomicBool,
    progress: &AtomicUsize,
) -> Result<CamResult, String> {
    compute_cached(
        path,
        expected_size,
        expected_triangles,
        plan,
        cutter,
        affine,
        cancelled,
        progress,
        None,
        None,
    )
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn compute_cached(
    path: &Path,
    expected_size: u64,
    expected_triangles: u32,
    plan: &SamplingPlan,
    cutter: CutterGeometry,
    affine: Option<GeometryAffine>,
    cancelled: &AtomicBool,
    progress: &AtomicUsize,
    cache: Option<(&CamProvenance, &mut Option<GeometryCache>)>,
    phases: Option<&PhaseProgress>,
) -> Result<CamResult, String> {
    // Opt-in override for repeatable A/B benchmarks; no UI/config change.
    let available = thread::available_parallelism().map_or(1, |n| n.get());
    let requested = match std::env::var("LAGUCAM_CAM_THREADS") {
        Ok(value) => value
            .parse::<usize>()
            .ok()
            .filter(|n| (1..=8).contains(n))
            .ok_or("LAGUCAM_CAM_THREADS debe ser un entero de 1 a 8")?,
        Err(std::env::VarError::NotPresent) => available.min(8),
        Err(_) => return Err("LAGUCAM_CAM_THREADS no valido".into()),
    };
    compute_with_workers_cached(
        path,
        expected_size,
        expected_triangles,
        plan,
        cutter,
        affine,
        cancelled,
        progress,
        requested,
        cache,
        phases,
    )
}

#[allow(clippy::too_many_arguments)]
#[cfg(test)]
fn compute_with_workers(
    path: &Path,
    expected_size: u64,
    expected_triangles: u32,
    plan: &SamplingPlan,
    cutter: CutterGeometry,
    affine: Option<GeometryAffine>,
    cancelled: &AtomicBool,
    progress: &AtomicUsize,
    requested: usize,
) -> Result<CamResult, String> {
    compute_with_workers_cached(
        path,
        expected_size,
        expected_triangles,
        plan,
        cutter,
        affine,
        cancelled,
        progress,
        requested,
        None,
        None,
    )
}

#[allow(clippy::too_many_arguments)]
fn compute_with_workers_cached(
    path: &Path,
    expected_size: u64,
    expected_triangles: u32,
    plan: &SamplingPlan,
    cutter: CutterGeometry,
    affine: Option<GeometryAffine>,
    cancelled: &AtomicBool,
    progress: &AtomicUsize,
    requested: usize,
    cache: Option<(&CamProvenance, &mut Option<GeometryCache>)>,
    phases: Option<&PhaseProgress>,
) -> Result<CamResult, String> {
    let total_start = std::time::Instant::now();
    if cancelled.load(Ordering::Relaxed) {
        return Err("Calculo cancelado".into());
    }
    if expected_triangles == 0 {
        return Err("El STL no contiene triangulos".into());
    }
    let size = fs::metadata(path)
        .map_err(|e| format!("No se puede abrir el STL: {e}"))?
        .len();
    if size != expected_size {
        return Err("El STL ha cambiado de tamano desde que se abrio".into());
    }
    if let Some(phases) = phases {
        phases.advance(1);
    }
    if let Some(step) = plan.geometry_step_mm {
        return compute_zgrid(
            path,
            expected_size,
            expected_triangles,
            plan,
            cutter,
            affine,
            cancelled,
            progress,
            step,
            total_start,
            requested,
            cache,
            phases,
        );
    }
    let limits = plan.bvh_limits()?;
    let prepare_start = std::time::Instant::now();
    let mut cache = cache;
    let cached = cache.as_mut().and_then(|(stamp, slot)| {
        let source = take_matching_source(slot, stamp)?;
        stamp.source_samples_current().then_some(source)
    });
    let (engine, report, hit) = prepare_bvh(path, limits, affine, cancelled, cached)
        .map_err(|e| format!("Error preparando el motor geometrico: {e}"))?;
    // El preparador comun ya emite el diagnostico; conservarlo tambien en el informe CAM.
    let cache_diagnostics = format!(
        "[BVH CACHE] cache={} index_bytes={}",
        if hit { "hit" } else { "miss" },
        report.memory.index_capacity_bytes
    );
    if report.triangles != expected_triangles as usize {
        return Err("El numero de triangulos del STL no coincide con el modelo abierto".into());
    }
    let advance_phase = |phase| {
        if let Some(phases) = phases {
            phases.advance(phase);
        }
    };
    let (
        SampledPath {
            toolpath,
            workers,
            contacts,
            prepare_secs,
            contacts_secs,
            trajectory_secs,
            engine_diagnostics,
            contact_diagnostics,
        },
        mut engines,
    ) = kernel::sample_bvh(
        engine,
        &report,
        limits,
        plan,
        cutter,
        cancelled,
        progress,
        requested,
        prepare_start,
        &advance_phase,
        || {
            if fs::metadata(path)
                .map_err(|e| format!("No se pudo verificar el STL: {e}"))?
                .len()
                != expected_size
            {
                return Err("El archivo STL cambio durante el calculo".into());
            }
            Ok(())
        },
    )?;
    if let Some((stamp, slot)) = cache {
        let mut engine = engines.pop().ok_or("Falta trabajador BVH")?;
        drop(engines);
        engine.release_read_cache();
        *slot = Some(GeometryCache {
            provenance: stamp.clone(),
            source: CachedSource::Bvh(engine, report),
        });
    } else {
        drop(engines);
    }
    if cancelled.load(Ordering::Relaxed) {
        return Err("Calculo cancelado".into());
    }
    let (mut outcome, planning_secs, validation_secs) =
        finish_contact_path(toolpath, plan, phases, cancelled)?;
    let total_secs = total_start.elapsed().as_secs_f64();
    eprintln!("{contact_diagnostics}");
    let calculation_report = ParallelCalculationReport::new(
        plan,
        expected_triangles,
        cutter,
        workers,
        contacts,
        ParallelTimings {
            prepare: prepare_secs,
            contacts: contacts_secs,
            trajectory: trajectory_secs,
            planning: planning_secs,
            validation: validation_secs,
            total: total_secs,
        },
        format!("{cache_diagnostics}\n{engine_diagnostics}\n{contact_diagnostics}"),
    )?;
    eprintln!("{}", calculation_report.perf_text());
    let StrategyResultDetails::Parallel(details) = &mut outcome.details else {
        return Err("Resultado inesperado: se esperaba acabado paralelo".into());
    };
    details.calculation_report = Some(calculation_report);
    Ok(outcome)
}

pub(crate) fn ensure_geometry_supported(
    params: Parameters,
    geometry_step_mm: Option<f64>,
    tool: &ResolvedCutter,
) -> Result<(), String> {
    params.validate()?;
    crate::options::validate_geometry_step(geometry_step_mm)?;
    tool.ensure_supported()?;
    cam_libre_visor::cam_geometry::tool_profile::CutterProfile::new(
        tool.cutter,
        params.allowance_mm,
    )
    .map(|_| ())
}

// El resultado neutro se integra en el contrato de aplicacion solo aqui.
fn finish_contact_path(
    toolpath: Toolpath,
    plan: &SamplingPlan,
    phases: Option<&PhaseProgress>,
    cancelled: &AtomicBool,
) -> Result<(CamResult, f64, f64), String> {
    let contacts = toolpath.contact_points;
    let advance_phase = |phase| {
        if let Some(phases) = phases {
            phases.advance(phase);
        }
    };
    let CorePath {
        linked,
        validation,
        planning_secs,
        validation_secs,
    } = kernel::finish_contact_path(&toolpath, plan, &advance_phase, cancelled)?;
    let conditions = plan.conditions;
    // La misma trayectoria validada y sus datos F/S forman la vista CAM comun.
    // La vista NO cambia ni recalcula movimientos; la salida sigue en mm/modelo.
    CamOperationView::new(&linked, &validation, conditions)
        .map_err(|e| format!("Condiciones CAM invalidas: {e}"))?;
    Ok((
        CamResult {
            linked,
            validation,
            conditions,
            export_policy: NcExportPolicy::Allowed,
            details: StrategyResultDetails::Parallel(ParallelResultDetails {
                calculation_report: None,
                toolpath,
                contacts,
                lines_count: plan.lines,
                samples_per_line: plan.samples,
            }),
        },
        planning_secs,
        validation_secs,
    ))
}

#[allow(clippy::too_many_arguments)]
fn compute_zgrid(
    path: &Path,
    expected_size: u64,
    expected_triangles: u32,
    plan: &SamplingPlan,
    cutter: CutterGeometry,
    affine: Option<GeometryAffine>,
    cancelled: &AtomicBool,
    progress: &AtomicUsize,
    step: f64,
    total_start: std::time::Instant,
    requested: usize,
    mut cache: Option<(&CamProvenance, &mut Option<GeometryCache>)>,
    phases: Option<&PhaseProgress>,
) -> Result<CamResult, String> {
    plan.params.validate()?;
    crate::options::validate_geometry_step(Some(step))?;
    if plan.geometry_step_mm != Some(step) {
        return Err("Configuracion Z-grid no soportada".into());
    }
    if cancelled.load(Ordering::Relaxed) {
        return Err("Calculo cancelado".into());
    }
    let prepare_start = std::time::Instant::now();
    let (engine_budget, grid_estimate, workspace) = plan.grid_requirements(step)?;
    if let Some((stamp, slot)) = cache.as_mut() {
        if slot.as_ref().is_some_and(|entry| {
            !entry.provenance.same_target_geometry(stamp)
                || !grid_cache_fits(&entry.source, grid_estimate)
        }) {
            **slot = None;
        }
    }
    let (bank, grid_budget) =
        plan.grid_bank(cutter, step, engine_budget, grid_estimate, workspace)?;
    let cached = cache.as_mut().and_then(|(stamp, slot)| {
        let source = take_matching_source(slot, stamp)?;
        stamp.source_samples_current().then_some(source)
    });
    let (source, hit, cache_diagnostics) = prepare_zgrid(
        path,
        step,
        grid_budget,
        affine,
        cancelled,
        requested,
        cached,
    )?;
    if source.source_len() != expected_size || source.triangles() != expected_triangles as usize {
        return Err("El STL no coincide con el modelo abierto".into());
    }
    let advance_phase = |phase| {
        if let Some(phases) = phases {
            phases.advance(phase);
        }
    };
    let SampledPath {
        toolpath,
        workers,
        contacts,
        prepare_secs,
        contacts_secs,
        trajectory_secs,
        engine_diagnostics,
        contact_diagnostics,
    } = kernel::sample_grid(
        source.grid(),
        &bank,
        plan,
        step,
        workspace,
        cancelled,
        progress,
        requested,
        prepare_start,
        &advance_phase,
        || source.check_source(),
    )?;
    eprintln!("{contact_diagnostics}");
    let preparation = if hit {
        cache_diagnostics
    } else {
        format!("{cache_diagnostics}\n{}", source.preparation_diagnostics())
    };
    let diagnostics = format!("{preparation}\n{engine_diagnostics}\n{contact_diagnostics}");
    drop(bank);
    if let Some((stamp, slot)) = cache {
        *slot = Some(GeometryCache {
            provenance: stamp.clone(),
            source: CachedSource::Grid(source),
        });
    } else {
        drop(source);
    }
    if cancelled.load(Ordering::Relaxed) {
        return Err("Calculo cancelado".into());
    }
    let (mut outcome, planning_secs, validation_secs) =
        finish_contact_path(toolpath, plan, phases, cancelled)?;
    if cancelled.load(Ordering::Relaxed) {
        return Err("Calculo cancelado".into());
    }
    let calculation_report = ParallelCalculationReport::new(
        plan,
        expected_triangles,
        cutter,
        workers,
        contacts,
        ParallelTimings {
            prepare: prepare_secs,
            contacts: contacts_secs,
            trajectory: trajectory_secs,
            planning: planning_secs,
            validation: validation_secs,
            total: total_start.elapsed().as_secs_f64(),
        },
        diagnostics,
    )?;
    eprintln!("{}", calculation_report.perf_text());
    let StrategyResultDetails::Parallel(details) = &mut outcome.details else {
        return Err("Resultado inesperado: se esperaba acabado paralelo".into());
    };
    details.calculation_report = Some(calculation_report);
    Ok(outcome)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bounds() -> Bounds {
        Bounds {
            min: [0.0, 10.0, -4.0],
            max: [10.0, 16.0, 9.0],
        }
    }

    #[test]
    fn sampling_above_legacy_test_cap_is_allowed() {
        let plan = SamplingPlan::new(
            bounds(),
            Parameters {
                stepover: 0.05,
                longitudinal: 0.05,
                ..Default::default()
            },
        )
        .unwrap();
        assert_eq!((plan.lines, plan.samples), (121, 201));
        assert_eq!(plan.total(), 24_321);
    }

    #[test]
    fn full_resolution_sampling_exceeds_one_million() {
        let plan = SamplingPlan::new(
            Bounds {
                min: [0.0, 0.0, 0.0],
                max: [300.0, 300.0, 10.0],
            },
            Parameters {
                diameter: 0.1,
                stepover: 0.1,
                longitudinal: 0.1,
                ..Default::default()
            },
        )
        .unwrap();
        assert_eq!(plan.total(), 9_006_001);
    }

    #[test]
    fn excessive_sampling_is_still_rejected_before_allocation() {
        let error = SamplingPlan::new(
            bounds(),
            Parameters {
                stepover: 0.001,
                longitudinal: 0.001,
                ..Default::default()
            },
        )
        .and_then(|plan| plan.with_memory_budget(4 * 1024 * MIB, 1))
        .unwrap_err();
        assert!(error.contains("presupuesto"));
    }

    #[test]
    fn memory_budget_scales_without_fixed_path_or_grid_quota() {
        let plan = SamplingPlan::new(
            Bounds {
                min: [0., 0., 0.],
                max: [255.16, 200., 10.],
            },
            Parameters {
                diameter: 0.1,
                stepover: 0.1,
                longitudinal: 0.1,
                ..Default::default()
            },
        )
        .unwrap()
        .with_geometry(Some(0.005))
        .unwrap();
        let required = plan.estimated_bytes(20_434_208).unwrap();
        assert!(required > 4 * 1024 * MIB);
        assert!(
            plan.clone()
                .with_memory_budget(4 * 1024 * MIB, 20_434_208)
                .is_err()
        );
        assert!(plan.with_memory_budget(16 * 1024 * MIB, 20_434_208).is_ok());
        let path = SamplingPlan::new(
            Bounds {
                min: [0., 0., 0.],
                max: [400., 400., 10.],
            },
            Parameters {
                stepover: 0.1,
                longitudinal: 0.1,
                ..Default::default()
            },
        )
        .unwrap();
        assert!(path.path_bytes() > 4 * 1024 * MIB);
        assert!(path.with_memory_budget(16 * 1024 * MIB, 1).is_ok());
    }

    #[test]
    fn plan_captures_operation_conditions_without_changing_samples() {
        let baseline = SamplingPlan::new(bounds(), Parameters::default()).unwrap();
        let conditions = CuttingConditions {
            feed_mm_min: Some(1234.25),
            spindle_rpm: Some(8765.5),
        };
        let plan = baseline.clone().with_conditions(conditions).unwrap();
        assert_eq!(plan.conditions, conditions);
        assert_eq!(plan.total(), baseline.total());
        assert_eq!(plan.xy(0, 0), baseline.xy(0, 0));
        assert!(
            baseline
                .with_conditions(CuttingConditions {
                    feed_mm_min: Some(0.0),
                    spindle_rpm: None
                })
                .is_err()
        );
    }

    #[test]
    fn endpoints_and_short_last_step_are_included() {
        let plan = SamplingPlan::new(
            bounds(),
            Parameters {
                diameter: 2.0,
                stepover: 4.0,
                longitudinal: 3.0,
                along_x: true,
                allowance_mm: 0.0,
                offset_z_mm: 0.0,
                pass_pattern: RasterPattern::Unidirectional,
                approach_mm: 2.0,
            },
        )
        .unwrap();
        assert_eq!((plan.lines, plan.samples), (3, 5));
        assert_eq!(plan.xy(0, 0), [0.0, 10.0]);
        assert_eq!(plan.xy(1, 3), [9.0, 14.0]);
        assert_eq!(plan.xy(2, 4), [10.0, 16.0]);
    }

    #[test]
    fn y_direction_interchanges_sample_and_pass_axes() {
        let plan = SamplingPlan::new(
            bounds(),
            Parameters {
                diameter: 2.0,
                stepover: 4.0,
                longitudinal: 3.0,
                along_x: false,
                allowance_mm: 0.0,
                offset_z_mm: 0.0,
                pass_pattern: RasterPattern::Unidirectional,
                approach_mm: 2.0,
            },
        )
        .unwrap();
        assert_eq!((plan.lines, plan.samples), (4, 3));
        assert_eq!(plan.xy(0, 0), [0.0, 10.0]);
        assert_eq!(plan.xy(3, 2), [10.0, 16.0]);
    }

    #[test]
    fn invalid_or_excessive_parameters_are_rejected() {
        let mut params = Parameters {
            longitudinal: 0.0000001,
            ..Default::default()
        };
        assert!(
            SamplingPlan::new(bounds(), params)
                .and_then(|plan| plan.with_memory_budget(4 * 1024 * MIB, 1))
                .is_err()
        );
        params.longitudinal = 2.0;
        params.stepover = f64::NAN;
        assert!(SamplingPlan::new(bounds(), params).is_err());
        params.stepover = 2.0;
        params.diameter = -1.0;
        assert!(SamplingPlan::new(bounds(), params).is_err());
        params.diameter = 4.0;
        assert!(SamplingPlan::new(bounds(), params).is_ok());
    }

    #[test]
    fn cancellation_stops_before_opening_source() {
        let cancel = AtomicBool::new(true);
        let plan = SamplingPlan::new(bounds(), Parameters::default()).unwrap();
        assert!(
            compute(
                Path::new("no_existe_parallel_test.stl"),
                134,
                1,
                &plan,
                CutterGeometry::BallNose {
                    diameter_model: 4.0
                },
                None,
                &cancel,
                &AtomicUsize::new(0)
            )
            .unwrap_err()
            .contains("cancelado")
        );
    }
}

#[cfg(test)]
mod test_area_xy_sampling {
    use super::*;

    #[test]
    fn limited_area_uses_exact_new_boundaries() {
        let p = Parameters {
            stepover: 4.0,
            longitudinal: 3.0,
            ..Default::default()
        };
        let xy = AreaXY {
            x_min: 2.,
            x_max: 7.,
            y_min: 12.,
            y_max: 15.,
        };
        let plan = SamplingPlan::for_domain(
            Bounds {
                min: [0., 10., -4.],
                max: [10., 16., 9.],
            },
            p,
            Some(xy),
            crate::project::DEFAULT_CLEARANCE_MM,
        )
        .unwrap();
        assert_eq!((plan.lines, plan.samples), (2, 3));
        assert_eq!(plan.xy(0, 0), [2.0, 12.0]);
        assert_eq!(plan.xy(1, 2), [7.0, 15.0]);
    }

    #[test]
    fn area_outside_stl_is_not_silently_clipped() {
        let xy = AreaXY {
            x_min: -1.,
            x_max: 7.,
            y_min: 12.,
            y_max: 15.,
        };
        assert!(
            SamplingPlan::for_domain(
                Bounds {
                    min: [0., 10., -4.],
                    max: [10., 16., 9.]
                },
                Parameters::default(),
                Some(xy),
                crate::project::DEFAULT_CLEARANCE_MM,
            )
            .unwrap_err()
            .contains("limites")
        );
    }
}

#[cfg(test)]
mod operation_to_solver_tests {
    use super::*;

    #[test]
    fn contact_request_preserves_allowance_and_real_cutter_geometry() {
        let bounds = Bounds {
            min: [5.0, 5.0, 0.0],
            max: [10.0, 10.0, 10.0],
        };
        let params = Parameters {
            allowance_mm: 2.5,
            ..Default::default()
        };
        let plan = SamplingPlan::new(bounds, params).unwrap();
        let cutter = CutterGeometry::Flat {
            diameter_model: 12.0,
        };
        let query = plan.contact_query(0, 0, cutter);
        assert_eq!((query.x_model, query.y_model), (5.0, 5.0));
        assert_eq!(query.cutter, cutter);
        assert_eq!(query.allowance_model, 2.5);
    }

    #[cfg(windows)]
    #[test]
    fn parallel_passes_positive_allowance_to_real_solver_for_all_cutters() {
        use std::sync::atomic::{AtomicBool, AtomicUsize};
        // Plano horizontal de una triangulacion STL sintética: z=5.
        let mut bytes = vec![0u8; 80];
        bytes.extend_from_slice(&1u32.to_le_bytes());
        bytes.extend_from_slice(&[0u8; 12]);
        for p in [[0.0f32, 0.0, 5.0], [100.0, 0.0, 5.0], [0.0, 100.0, 5.0]] {
            for coordinate in p {
                bytes.extend_from_slice(&coordinate.to_le_bytes());
            }
        }
        bytes.extend_from_slice(&[0u8; 2]);
        let file =
            std::env::temp_dir().join(format!("lagucam-contact-{}.stl", uuid::Uuid::new_v4()));
        std::fs::write(&file, &bytes).unwrap();
        struct Cleanup(std::path::PathBuf);
        impl Drop for Cleanup {
            fn drop(&mut self) {
                let _ = std::fs::remove_file(&self.0);
            }
        }
        let _cleanup = Cleanup(file.clone());
        let bounds = Bounds {
            min: [5.0, 5.0, 5.0],
            max: [10.0, 10.0, 5.0],
        };
        let cancel = AtomicBool::new(false);
        for cutter in [
            CutterGeometry::Flat {
                diameter_model: 4.0,
            },
            CutterGeometry::BallNose {
                diameter_model: 4.0,
            },
            CutterGeometry::BullNose {
                diameter_model: 4.0,
                corner_radius_model: 0.5,
            },
            CutterGeometry::VBit {
                diameter_model: 4.0,
                included_angle_deg: 60.0,
            },
            CutterGeometry::ConicalFlat {
                diameter_model: 4.0,
                tip_diameter_model: 0.2,
                included_angle_deg: 60.0,
            },
            CutterGeometry::ConicalBall {
                diameter_model: 4.0,
                tip_sphere_radius_model: 0.1,
                included_angle_deg: 60.0,
            },
        ] {
            let mut params = Parameters {
                diameter: 4.0,
                stepover: 5.0,
                longitudinal: 5.0,
                allowance_mm: 0.0,
                ..Default::default()
            };
            let nominal_plan = SamplingPlan::new(bounds, params).unwrap();
            let original = compute(
                &file,
                bytes.len() as u64,
                1,
                &nominal_plan,
                cutter,
                None,
                &cancel,
                &AtomicUsize::new(0),
            )
            .unwrap();
            params.allowance_mm = 2.0;
            let allowance_plan = SamplingPlan::new(bounds, params).unwrap();
            let with_allowance = compute(
                &file,
                bytes.len() as u64,
                1,
                &allowance_plan,
                cutter,
                None,
                &cancel,
                &AtomicUsize::new(0),
            )
            .unwrap();
            // El mismo contacto debe atravesar la conversión a trayectoria sin cambiar Z.
            let nominal_z = original
                .details
                .parallel()
                .expect("Resultado de acabado paralelo")
                .toolpath
                .segments[0]
                .points[0][2];
            let allowance_z = with_allowance
                .details
                .parallel()
                .expect("Resultado de acabado paralelo")
                .toolpath
                .segments[0]
                .points[0][2];
            assert_eq!(
                with_allowance
                    .details
                    .parallel()
                    .expect("Resultado de acabado paralelo")
                    .toolpath
                    .raster_passes,
                with_allowance
                    .details
                    .parallel()
                    .expect("Resultado de acabado paralelo")
                    .lines_count
            );
            assert_eq!(
                with_allowance
                    .details
                    .parallel()
                    .expect("Resultado de acabado paralelo")
                    .toolpath
                    .samples_per_pass,
                with_allowance
                    .details
                    .parallel()
                    .expect("Resultado de acabado paralelo")
                    .samples_per_line
            );
            assert!((nominal_z - 5.0).abs() <= 1.0e-6, "{cutter:?}: {nominal_z}");
            assert!(
                (allowance_z - 7.0).abs() <= 1.0e-6,
                "{cutter:?}: {allowance_z}"
            );
        }
    }
}

#[cfg(test)]
mod raster_pipeline_tests {
    use super::*;

    #[test]
    fn sampling_preserves_same_xy_and_contact_query_for_both_patterns() {
        let area = Bounds {
            min: [5.0, 5.0, 0.0],
            max: [15.0, 15.0, 10.0],
        };
        let mut params = Parameters {
            diameter: 4.0,
            longitudinal: 10.0,
            stepover: 10.0,
            ..Default::default()
        };
        let nominal = SamplingPlan::new(area, params).unwrap();
        params.pass_pattern = RasterPattern::Zigzag;
        let zigzag = SamplingPlan::new(area, params).unwrap();
        let cutter = CutterGeometry::Flat {
            diameter_model: 4.0,
        };
        for line in 0..2 {
            for sample in 0..2 {
                assert_eq!(nominal.xy(line, sample), zigzag.xy(line, sample));
                let a = nominal.contact_query(line, sample, cutter);
                let b = zigzag.contact_query(line, sample, cutter);
                assert_eq!(a.x_model.to_bits(), b.x_model.to_bits());
                assert_eq!(a.y_model.to_bits(), b.y_model.to_bits());
                assert_eq!(a.allowance_model.to_bits(), b.allowance_model.to_bits());
                assert_eq!(a.cutter, b.cutter);
            }
        }
    }

    #[test]
    fn geometry_settings_are_independent_of_strategy() {
        let bounds = Bounds {
            min: [0., 0., 5.],
            max: [2., 2., 5.],
        };
        let params = Parameters::default();
        let plan = SamplingPlan::new(bounds, params).unwrap();
        assert_eq!(plan.geometry_step_mm, None);
        let grid = plan.clone().with_geometry(Some(0.025)).unwrap();
        assert_eq!(grid.params, params);
        assert_eq!(grid.geometry_step_mm, Some(0.025));
        assert_eq!(grid.total(), plan.total());
        assert!(plan.with_geometry(Some(0.0)).is_err());
        let positive = Parameters {
            allowance_mm: 0.1,
            ..params
        };
        let positive_grid = SamplingPlan::new(bounds, positive)
            .unwrap()
            .with_geometry(Some(0.025))
            .unwrap();
        assert_eq!(positive_grid.params.allowance_mm, 0.1);
        assert!(
            positive_grid.engine_estimated_bytes(2).unwrap()
                > grid.engine_estimated_bytes(2).unwrap()
        );
    }

    #[test]
    fn grid_builds_real_raster_and_respects_cancellation() {
        let mut bytes = vec![0u8; 80];
        bytes.extend_from_slice(&2u32.to_le_bytes());
        for tri in [
            [[0.0f32, 0., 5.], [2., 0., 5.], [0., 2., 5.]],
            [[2., 2., 5.], [0., 2., 5.], [2., 0., 5.]],
        ] {
            bytes.extend_from_slice(&[0u8; 12]);
            for point in tri {
                for v in point {
                    bytes.extend_from_slice(&v.to_le_bytes());
                }
            }
            bytes.extend_from_slice(&[0u8; 2]);
        }
        let path = std::env::temp_dir().join(format!("lagucam-grid-{}.stl", uuid::Uuid::new_v4()));
        std::fs::write(&path, &bytes).unwrap();
        struct Cleanup(std::path::PathBuf);
        impl Drop for Cleanup {
            fn drop(&mut self) {
                let _ = std::fs::remove_file(&self.0);
            }
        }
        let _cleanup = Cleanup(path.clone());
        let bounds = Bounds {
            min: [0., 0., 5.],
            max: [2., 2., 5.],
        };
        let cutter = CutterGeometry::BallNose {
            diameter_model: 0.1,
        };
        let cancel = AtomicBool::new(false);
        for along_x in [true, false] {
            let plan = SamplingPlan::new(
                bounds,
                Parameters {
                    diameter: 0.1,
                    longitudinal: 0.3,
                    stepover: 0.4,
                    along_x,
                    pass_pattern: RasterPattern::Zigzag,
                    ..Default::default()
                },
            )
            .unwrap()
            .with_geometry(Some(0.025))
            .unwrap();
            let progress = AtomicUsize::new(0);
            let result = compute_with_workers(
                &path,
                bytes.len() as u64,
                2,
                &plan,
                cutter,
                None,
                &cancel,
                &progress,
                1,
            )
            .unwrap();
            assert_eq!(
                result
                    .details
                    .parallel()
                    .expect("Resultado de acabado paralelo")
                    .contacts,
                plan.total()
            );
            assert_eq!(progress.load(Ordering::Relaxed), plan.total());
            let report = result
                .details
                .parallel()
                .expect("Resultado de acabado paralelo")
                .calculation_report
                .as_ref()
                .unwrap();
            assert_eq!(report.engine(), "Z-grid");
            assert_eq!(report.workers, 1);
            assert_eq!(report.queries, plan.total());
            assert_eq!(
                report.hits,
                result
                    .details
                    .parallel()
                    .expect("Resultado de acabado paralelo")
                    .contacts
            );
            let text = report.full_text();
            for key in [
                "[CAM PARAMETERS]",
                "[CAM MEMORY]",
                "[ZGRID PERF]",
                "[ZGRID INDEX]",
                "[CAM ZGRID CONTACT]",
                "[CAM PERF]",
            ] {
                assert!(text.contains(key), "Falta {key} en el informe CAM");
            }
            assert!(
                result
                    .details
                    .parallel()
                    .expect("Resultado de acabado paralelo")
                    .toolpath
                    .segments
                    .iter()
                    .flat_map(|s| s.points.iter())
                    .all(|p| p[2] == 5.0)
            );
            assert!(result.validation.is_structurally_valid());
            let cutters = [
                cutter,
                CutterGeometry::Flat {
                    diameter_model: 0.1,
                },
                CutterGeometry::BullNose {
                    diameter_model: 0.1,
                    corner_radius_model: 0.025,
                },
                CutterGeometry::VBit {
                    diameter_model: 0.1,
                    included_angle_deg: 90.0,
                },
                CutterGeometry::ConicalFlat {
                    diameter_model: 0.1,
                    tip_diameter_model: 0.025,
                    included_angle_deg: 60.0,
                },
                CutterGeometry::ConicalBall {
                    diameter_model: 0.1,
                    tip_sphere_radius_model: 0.025,
                    included_angle_deg: 60.0,
                },
            ];
            for geometry in cutters {
                for allowance in [0.0, 0.1] {
                    let configured = SamplingPlan::new(
                        bounds,
                        Parameters {
                            allowance_mm: allowance,
                            ..plan.params
                        },
                    )
                    .unwrap()
                    .with_geometry(Some(0.025))
                    .unwrap();
                    let result = compute_with_workers(
                        &path,
                        bytes.len() as u64,
                        2,
                        &configured,
                        geometry,
                        None,
                        &cancel,
                        &AtomicUsize::new(0),
                        1,
                    )
                    .unwrap();
                    assert_eq!(
                        result
                            .details
                            .parallel()
                            .expect("Resultado de acabado paralelo")
                            .contacts,
                        configured.total()
                    );
                    assert!(
                        result
                            .details
                            .parallel()
                            .expect("Resultado de acabado paralelo")
                            .toolpath
                            .segments
                            .iter()
                            .flat_map(|s| s.points.iter())
                            .all(|p| (p[2] - (5.0 + allowance)).abs() < 1e-12)
                    );
                    assert!(result.validation.is_structurally_valid());
                }
            }
            let stopped = AtomicBool::new(true);
            assert!(
                compute_with_workers(
                    &path,
                    bytes.len() as u64,
                    2,
                    &plan,
                    cutter,
                    None,
                    &stopped,
                    &AtomicUsize::new(0),
                    1
                )
                .is_err()
            );
        }
    }

    #[test]
    fn zgrid_parallel_matches_single_worker_bitwise() {
        let mut bytes = vec![0u8; 80];
        bytes.extend_from_slice(&1u32.to_le_bytes());
        bytes.extend_from_slice(&[0u8; 12]);
        for p in [[0.0f32, 0.0, 5.0], [20.0, 0.0, 6.0], [0.0, 20.0, 7.0]] {
            for coordinate in p {
                bytes.extend_from_slice(&coordinate.to_le_bytes());
            }
        }
        bytes.extend_from_slice(&[0u8; 2]);
        let path =
            std::env::temp_dir().join(format!("lagucam-grid-workers-{}.stl", uuid::Uuid::new_v4()));
        std::fs::write(&path, &bytes).unwrap();
        struct Cleanup(std::path::PathBuf);
        impl Drop for Cleanup {
            fn drop(&mut self) {
                let _ = std::fs::remove_file(&self.0);
            }
        }
        let _cleanup = Cleanup(path.clone());
        let bounds = Bounds {
            min: [0., 0., 5.],
            max: [20., 20., 7.],
        };
        let cancel = AtomicBool::new(false);
        for pattern in [RasterPattern::Unidirectional, RasterPattern::Zigzag] {
            for allowance_mm in [0.0, 0.1] {
                let plan = SamplingPlan::new(
                    bounds,
                    Parameters {
                        diameter: 0.5,
                        longitudinal: 0.5,
                        stepover: 0.5,
                        allowance_mm,
                        pass_pattern: pattern,
                        ..Default::default()
                    },
                )
                .unwrap()
                .with_geometry(Some(0.025))
                .unwrap();
                for cutter in [
                    CutterGeometry::BallNose {
                        diameter_model: 0.5,
                    },
                    CutterGeometry::Flat {
                        diameter_model: 0.5,
                    },
                ] {
                    let p1 = AtomicUsize::new(0);
                    let p8 = AtomicUsize::new(0);
                    let a = compute_with_workers(
                        &path,
                        bytes.len() as u64,
                        1,
                        &plan,
                        cutter,
                        None,
                        &cancel,
                        &p1,
                        1,
                    )
                    .unwrap();
                    let b = compute_with_workers(
                        &path,
                        bytes.len() as u64,
                        1,
                        &plan,
                        cutter,
                        None,
                        &cancel,
                        &p8,
                        8,
                    )
                    .unwrap();
                    assert_eq!(
                        a.details
                            .parallel()
                            .expect("Resultado de acabado paralelo")
                            .toolpath,
                        b.details
                            .parallel()
                            .expect("Resultado de acabado paralelo")
                            .toolpath
                    );
                    assert_eq!(a.linked, b.linked);
                    assert_eq!(
                        a.details
                            .parallel()
                            .expect("Resultado de acabado paralelo")
                            .contacts,
                        b.details
                            .parallel()
                            .expect("Resultado de acabado paralelo")
                            .contacts
                    );
                    assert_eq!(p1.load(Ordering::Relaxed), plan.total());
                    assert_eq!(p8.load(Ordering::Relaxed), plan.total());
                    for (x, y) in a
                        .details
                        .parallel()
                        .expect("Resultado de acabado paralelo")
                        .toolpath
                        .segments
                        .iter()
                        .zip(
                            &b.details
                                .parallel()
                                .expect("Resultado de acabado paralelo")
                                .toolpath
                                .segments,
                        )
                    {
                        for (p, q) in x.points.iter().zip(&y.points) {
                            assert_eq!(p.map(f64::to_bits), q.map(f64::to_bits));
                        }
                    }
                    for (x, y) in a.linked.moves.iter().zip(&b.linked.moves) {
                        assert_eq!(x.from.map(f64::to_bits), y.from.map(f64::to_bits));
                        assert_eq!(x.to.map(f64::to_bits), y.to.map(f64::to_bits));
                    }
                }
            }
        }
    }

    #[cfg(windows)]
    #[test]
    fn parallel_matches_single_worker_raster_and_moves_bitwise() {
        let mut bytes = vec![0u8; 80];
        bytes.extend_from_slice(&1u32.to_le_bytes());
        bytes.extend_from_slice(&[0u8; 12]);
        for p in [[0.0f32, 0.0, 5.0], [20.0, 0.0, 6.0], [0.0, 20.0, 7.0]] {
            for coordinate in p {
                bytes.extend_from_slice(&coordinate.to_le_bytes());
            }
        }
        bytes.extend_from_slice(&[0u8; 2]);
        let path =
            std::env::temp_dir().join(format!("lagucam-workers-{}.stl", uuid::Uuid::new_v4()));
        std::fs::write(&path, &bytes).unwrap();
        struct Cleanup(std::path::PathBuf);
        impl Drop for Cleanup {
            fn drop(&mut self) {
                let _ = std::fs::remove_file(&self.0);
            }
        }
        let _cleanup = Cleanup(path.clone());
        let bounds = Bounds {
            min: [0., 0., 5.],
            max: [20., 20., 7.],
        };
        let cancel = AtomicBool::new(false);
        for pattern in [RasterPattern::Unidirectional, RasterPattern::Zigzag] {
            let plan = SamplingPlan::new(
                bounds,
                Parameters {
                    diameter: 0.5,
                    longitudinal: 0.5,
                    stepover: 0.5,
                    pass_pattern: pattern,
                    ..Default::default()
                },
            )
            .unwrap();
            for cutter in [
                CutterGeometry::BallNose {
                    diameter_model: 0.5,
                },
                CutterGeometry::Flat {
                    diameter_model: 0.5,
                },
            ] {
                let p1 = AtomicUsize::new(0);
                let p2 = AtomicUsize::new(0);
                let a = compute_with_workers(
                    &path,
                    bytes.len() as u64,
                    1,
                    &plan,
                    cutter,
                    None,
                    &cancel,
                    &p1,
                    1,
                )
                .unwrap();
                let b = compute_with_workers(
                    &path,
                    bytes.len() as u64,
                    1,
                    &plan,
                    cutter,
                    None,
                    &cancel,
                    &p2,
                    2,
                )
                .unwrap();
                assert_eq!(
                    a.details
                        .parallel()
                        .expect("Resultado de acabado paralelo")
                        .toolpath,
                    b.details
                        .parallel()
                        .expect("Resultado de acabado paralelo")
                        .toolpath
                );
                assert_eq!(a.linked, b.linked);
                assert_eq!(
                    a.details
                        .parallel()
                        .expect("Resultado de acabado paralelo")
                        .contacts,
                    b.details
                        .parallel()
                        .expect("Resultado de acabado paralelo")
                        .contacts
                );
                assert_eq!(p1.load(Ordering::Relaxed), plan.total());
                assert_eq!(p2.load(Ordering::Relaxed), plan.total());
                for (outcome, workers) in [(&a, 1usize), (&b, 2usize)] {
                    let report = outcome
                        .details
                        .parallel()
                        .expect("Resultado de acabado paralelo")
                        .calculation_report
                        .as_ref()
                        .unwrap();
                    assert_eq!(report.engine(), "BVH");
                    assert_eq!(report.workers, workers);
                    assert_eq!(report.queries, plan.total());
                    assert_eq!(
                        report.hits,
                        outcome
                            .details
                            .parallel()
                            .expect("Resultado de acabado paralelo")
                            .contacts
                    );
                    let text = report.full_text();
                    for key in [
                        "[CAM PARAMETERS]",
                        "[CAM MEMORY]",
                        "[CAM BVH]",
                        "[CAM CONTACT]",
                        "[CAM PERF]",
                    ] {
                        assert!(text.contains(key), "Falta {key} en el informe CAM");
                    }
                }
                for (x, y) in a
                    .details
                    .parallel()
                    .expect("Resultado de acabado paralelo")
                    .toolpath
                    .segments
                    .iter()
                    .zip(
                        &b.details
                            .parallel()
                            .expect("Resultado de acabado paralelo")
                            .toolpath
                            .segments,
                    )
                {
                    for (p, q) in x.points.iter().zip(&y.points) {
                        assert_eq!(p.map(f64::to_bits), q.map(f64::to_bits));
                    }
                }
                for (x, y) in a.linked.moves.iter().zip(&b.linked.moves) {
                    assert_eq!(x.from.map(f64::to_bits), y.from.map(f64::to_bits));
                    assert_eq!(x.to.map(f64::to_bits), y.to.map(f64::to_bits));
                }
            }
        }
    }

    #[cfg(windows)]
    #[test]
    fn real_solver_preserves_contact_heights_but_reverses_second_pass() {
        // Triangulo horizontal grande: las cuatro consultas tienen contacto.
        let mut bytes = vec![0u8; 80];
        bytes.extend_from_slice(&1u32.to_le_bytes());
        bytes.extend_from_slice(&[0u8; 12]);
        for p in [[0.0f32, 0.0, 5.0], [100.0, 0.0, 5.0], [0.0, 100.0, 5.0]] {
            for v in p {
                bytes.extend_from_slice(&v.to_le_bytes());
            }
        }
        bytes.extend_from_slice(&[0u8; 2]);
        let path =
            std::env::temp_dir().join(format!("lagucam-raster-{}.stl", uuid::Uuid::new_v4()));
        std::fs::write(&path, &bytes).unwrap();
        struct Cleanup(std::path::PathBuf);
        impl Drop for Cleanup {
            fn drop(&mut self) {
                let _ = std::fs::remove_file(&self.0);
            }
        }
        let _cleanup = Cleanup(path.clone());

        let bounds = Bounds {
            min: [5.0, 5.0, 5.0],
            max: [15.0, 15.0, 5.0],
        };
        let mut params = Parameters {
            diameter: 4.0,
            longitudinal: 10.0,
            stepover: 10.0,
            ..Default::default()
        };
        let cutter = CutterGeometry::Flat {
            diameter_model: 4.0,
        };
        let cancel = AtomicBool::new(false);
        let normal = compute(
            &path,
            bytes.len() as u64,
            1,
            &SamplingPlan::new(bounds, params).unwrap(),
            cutter,
            None,
            &cancel,
            &AtomicUsize::new(0),
        )
        .unwrap();
        params.pass_pattern = RasterPattern::Zigzag;
        let alternating = compute(
            &path,
            bytes.len() as u64,
            1,
            &SamplingPlan::new(bounds, params).unwrap(),
            cutter,
            None,
            &cancel,
            &AtomicUsize::new(0),
        )
        .unwrap();
        assert_eq!(
            normal
                .details
                .parallel()
                .expect("Resultado de acabado paralelo")
                .contacts,
            alternating
                .details
                .parallel()
                .expect("Resultado de acabado paralelo")
                .contacts
        );
        assert_eq!(
            normal
                .details
                .parallel()
                .expect("Resultado de acabado paralelo")
                .contacts,
            4
        );
        assert_eq!(
            normal
                .details
                .parallel()
                .expect("Resultado de acabado paralelo")
                .toolpath
                .segments
                .len(),
            2
        );
        assert_eq!(
            alternating
                .details
                .parallel()
                .expect("Resultado de acabado paralelo")
                .toolpath
                .segments
                .len(),
            2
        );
        assert_eq!(
            normal
                .details
                .parallel()
                .expect("Resultado de acabado paralelo")
                .toolpath
                .segments[0]
                .points,
            alternating
                .details
                .parallel()
                .expect("Resultado de acabado paralelo")
                .toolpath
                .segments[0]
                .points
        );
        let forward = &normal
            .details
            .parallel()
            .expect("Resultado de acabado paralelo")
            .toolpath
            .segments[1]
            .points;
        let backwards = &alternating
            .details
            .parallel()
            .expect("Resultado de acabado paralelo")
            .toolpath
            .segments[1]
            .points;
        assert_eq!(
            backwards,
            &forward.iter().copied().rev().collect::<Vec<_>>()
        );
        assert_eq!(
            alternating
                .details
                .parallel()
                .expect("Resultado de acabado paralelo")
                .toolpath
                .segments[1]
                .first_sample,
            1
        );
        assert!(
            backwards
                .iter()
                .all(|p| p[2].to_bits() == 5.0_f64.to_bits())
        );
    }
}

#[cfg(test)]
mod stock_and_plan_tests {
    use super::*;

    #[test]
    fn stock_top_is_not_ignored_and_invalid_stock_is_an_error() {
        let bounds = Bounds {
            min: [0.0, 0.0, 0.0],
            max: [10.0, 10.0, 4.0],
        };
        let plan = SamplingPlan::new(bounds, Parameters::default()).unwrap();
        assert_eq!(plan.reference_z, 4.0);
        let mut stock = crate::project::stock::Stock::from_bounds(&bounds);
        stock.size[2] = 12.0;
        let raised = plan.clone().with_stock(Some(&stock)).unwrap();
        assert_eq!(raised.reference_z, 12.0);
        stock.min[2] = f64::MAX;
        assert!(plan.with_stock(Some(&stock)).is_err());
    }
}
