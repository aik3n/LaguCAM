//! Detalles e informe del resultado de desbaste por niveles Z.

#[derive(Clone, Debug, Default)]
pub(crate) struct ContourPreviewReport {
    pub(crate) accepted_batches: usize,
    pub(crate) rejected_batches: usize,
    pub(crate) unresolved_nodes: usize,
    // Secciones finales estimadas; no sumar como volumen ni como area unica.
    pub(crate) pending_by_z: Vec<(f64, f64)>,
}

#[derive(Clone, Debug)]
pub(crate) struct RoughingResultDetails {
    pub(crate) geometry_step_mm: Option<f64>,
    pub(crate) skipped_interior: usize,
    pub(crate) elapsed_seconds: f64,
    pub(crate) phase_seconds: [f64; 5],
    pub(crate) queries: usize,
    pub(crate) row_levels: usize,
    pub(crate) contour_preview: Option<ContourPreviewReport>,
}

impl RoughingResultDetails {
    pub(crate) fn full_text(&self) -> String {
        if let Some(r) = &self.contour_preview {
            use std::fmt::Write as _;
            let mut text = format!(
                "[CAM ROUGHING] algorithm=contours experimental=true nc_allowed=false engine={} geometry_step_mm={:?} accepted_batches={} rejected_batches={} unresolved_nodes={} skipped_interior={} total_s={:.6} resources_s={:.6} geometry_s={:.6} fields_and_planning_s={:.6} diagnostics_s={:.6} finalize_s={:.6}",
                if self.geometry_step_mm.is_some() {
                    "Z-grid"
                } else {
                    "BVH"
                },
                self.geometry_step_mm,
                r.accepted_batches,
                r.rejected_batches,
                r.unresolved_nodes,
                self.skipped_interior,
                self.elapsed_seconds,
                self.phase_seconds[0],
                self.phase_seconds[1],
                self.phase_seconds[2],
                self.phase_seconds[3],
                self.phase_seconds[4]
            );
            for (z, area) in &r.pending_by_z {
                let _ = write!(
                    text,
                    "\n[CAM ROUGHING LAYER] z_mm={z:.6} estimated_pending_mm2={area:.6}"
                );
            }
            return text;
        }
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
