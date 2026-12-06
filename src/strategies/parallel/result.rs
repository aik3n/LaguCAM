//! Resultado e informe especificos del acabado paralelo.
use super::{SamplingPlan, params::ParallelTestParameters};
use cam_libre_visor::{cam_geometry::contact_solver::CutterGeometry, toolpath::Toolpath};

#[derive(Clone, Debug)]
pub(crate) struct ParallelTimings {
    pub(crate) prepare: f64,
    pub(crate) contacts: f64,
    pub(crate) trajectory: f64,
    pub(crate) planning: f64,
    pub(crate) validation: f64,
    pub(crate) total: f64,
}

#[derive(Clone, Debug)]
pub(crate) struct ParallelCalculationReport {
    pub(crate) geometry_step_mm: Option<f64>,
    pub(crate) cutter: CutterGeometry,
    pub(crate) params: ParallelTestParameters,
    pub(crate) workers: usize,
    pub(crate) triangles: u32,
    pub(crate) passes: usize,
    pub(crate) samples: usize,
    pub(crate) queries: usize,
    pub(crate) hits: usize,
    pub(crate) timings: ParallelTimings,
    pub(crate) memory: String,
    pub(crate) diagnostics: String,
}

/// Datos propios de la estrategia: no son necesarios para consultar NC.
#[derive(Debug)]
pub(crate) struct ParallelResultDetails {
    pub(crate) calculation_report: Option<ParallelCalculationReport>,
    pub(crate) toolpath: Toolpath,
    pub(crate) contacts: usize,
    pub(crate) lines_count: usize,
    pub(crate) samples_per_line: usize,
}

impl ParallelCalculationReport {
    pub(super) fn new(
        plan: &SamplingPlan,
        triangles: u32,
        cutter: CutterGeometry,
        workers: usize,
        hits: usize,
        timings: ParallelTimings,
        diagnostics: String,
    ) -> Result<Self, String> {
        Ok(Self {
            geometry_step_mm: plan.geometry_step_mm,
            cutter,
            params: plan.params,
            workers,
            triangles,
            passes: plan.lines,
            samples: plan.samples,
            queries: plan.total(),
            hits,
            timings,
            memory: plan.memory_log(triangles)?,
            diagnostics,
        })
    }

    pub(crate) fn engine(&self) -> &'static str {
        if self.geometry_step_mm.is_some() {
            "Z-grid"
        } else {
            "BVH"
        }
    }

    pub(crate) fn tool_label(&self) -> String {
        let kind = match self.cutter {
            CutterGeometry::Flat { .. } => "Plana",
            CutterGeometry::BallNose { .. } => "Esférica",
            CutterGeometry::BullNose { .. } => "Toroidal",
            CutterGeometry::VBit { .. } => "V-bit",
            CutterGeometry::ConicalFlat { .. } => "Cónica plana",
            CutterGeometry::ConicalBall { .. } => "Cónica esférica",
        };
        format!("{kind} Ø{} mm", self.params.diameter)
    }

    pub(crate) fn queries_per_sec(&self) -> f64 {
        self.queries as f64 / self.timings.contacts.max(f64::MIN_POSITIVE)
    }

    pub(super) fn perf_text(&self) -> String {
        let t = &self.timings;
        format!(
            "[CAM PERF] triangles={} passes={} samples_per_pass={} queries={} hits={}\n[CAM PERF] prepare_s={:.6} contacts_s={:.6} trajectory_s={:.6} planning_s={:.6} validation_s={:.6} total_s={:.6} queries_per_s={:.1}",
            self.triangles,
            self.passes,
            self.samples,
            self.queries,
            self.hits,
            t.prepare,
            t.contacts,
            t.trajectory,
            t.planning,
            t.validation,
            t.total,
            self.queries_per_sec()
        )
    }

    pub(crate) fn full_text(&self) -> String {
        format!(
            "[CAM PARAMETERS] engine={} workers={} geometry_step_mm={:?} cutter={:?} allowance_mm={} offset_z_mm={} stepover_mm={} longitudinal_mm={} direction={} pattern={:?}\n{}\n{}\n{}",
            self.engine(),
            self.workers,
            self.geometry_step_mm,
            self.cutter,
            self.params.allowance_mm,
            self.params.offset_z_mm,
            self.params.stepover,
            self.params.longitudinal,
            if self.params.along_x { "X" } else { "Y" },
            self.params.pass_pattern.label(),
            self.memory,
            self.diagnostics,
            self.perf_text()
        )
    }
}
