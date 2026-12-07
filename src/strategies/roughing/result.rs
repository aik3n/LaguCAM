//! Detalles e informe del resultado de desbaste por niveles Z.

#[derive(Clone, Debug)]
pub(crate) struct RoughingResultDetails {
    pub(crate) geometry_step_mm: Option<f64>,
    pub(crate) skipped_interior: usize,
    pub(crate) elapsed_seconds: f64,
    pub(crate) phase_seconds: [f64; 5],
    pub(crate) queries: usize,
    pub(crate) row_levels: usize,
}

impl RoughingResultDetails {
    pub(crate) fn full_text(&self) -> String {
        format!(
            "[CAM ROUGHING] engine={} geometry_step_mm={:?} skipped_interior={} total_s={:.6} queries={} row_levels={} resources_s={:.6} geometry_s={:.6} contacts_s={:.6} planning_s={:.6} validation_finalize_s={:.6}",
            if self.geometry_step_mm.is_some() {
                "Z-grid"
            } else {
                "BVH"
            },
            self.geometry_step_mm,
            self.skipped_interior,
            self.elapsed_seconds,
            self.queries,
            self.row_levels,
            self.phase_seconds[0],
            self.phase_seconds[1],
            self.phase_seconds[2],
            self.phase_seconds[3],
            self.phase_seconds[4]
        )
    }
}
