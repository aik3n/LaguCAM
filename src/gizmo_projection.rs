//! Proyeccion exacta de desplazamientos sobre una recta para gizmos de UI.
use eframe::egui;
use glam::DVec4;

#[derive(Clone, Copy)]
pub(crate) struct Axis {
    pub(crate) direction: egui::Vec2,
    pub(crate) pixels_per_mm: f64,
    pub(crate) w_rate: f64,
}

impl Axis {
    /// p es el punto homogeneo; q, la direccion por mm, ya transformados por MVP.
    pub(crate) fn from_clip(rect: egui::Rect, p: DVec4, q: DVec4) -> Option<Self> {
        if !p.is_finite() || p.w <= 0.0 || !q.is_finite() {
            return None;
        }
        let ndc = p.truncate() / p.w;
        let x = (q.x - ndc.x * q.w) / p.w * f64::from(rect.width()) * 0.5;
        let y = -(q.y - ndc.y * q.w) / p.w * f64::from(rect.height()) * 0.5;
        let k = x.hypot(y);
        let rate = q.w / p.w;
        if !k.is_finite() || k <= 0.0 || !rate.is_finite() {
            return None;
        }
        Some(Self {
            direction: egui::vec2((x / k) as f32, (y / k) as f32),
            pixels_per_mm: k,
            w_rate: rate,
        })
    }

    /// d(t) = k*t/(1 + w_rate*t). Evitar la singularidad cerca del ojo.
    pub(crate) fn displacement(self, pixels: f64) -> Option<f64> {
        let denom = self.pixels_per_mm - pixels * self.w_rate;
        if !denom.is_finite() || denom <= self.pixels_per_mm * 0.02 {
            return None;
        }
        let mm = pixels / denom;
        (mm.is_finite() && 1.0 + self.w_rate * mm > 0.02).then_some(mm)
    }
}
