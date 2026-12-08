//! Captura del arrastre primario sobre el cubo. Solo estado efimero de UI.
use eframe::egui;

const DRAG_THRESHOLD: f32 = 4.0; // puntos logicos de egui

#[derive(Default)]
pub struct CubeGesture {
    press: Option<Press>,
}

struct Press {
    start: egui::Pos2,
    last: egui::Pos2,
    dragging: bool,
    cancelled: bool,
}

#[derive(Default)]
pub struct Frame {
    pub consumed: bool,
    pub started: bool,
    pub dragging: bool,
    pub delta: egui::Vec2,
    pub click: Option<egui::Pos2>,
}

impl CubeGesture {
    pub fn active(&self) -> bool {
        self.press.is_some()
    }

    // No devolver un gesto cancelado al viewport hasta soltar el boton.
    pub fn abort(&mut self) {
        if let Some(press) = &mut self.press {
            press.cancelled = true;
        }
    }

    pub fn update(
        &mut self,
        start: Option<egui::Pos2>,
        position: Option<egui::Pos2>,
        down: bool,
        released: bool,
        enabled: bool,
    ) -> Frame {
        let mut frame = Frame::default();
        if self.press.is_none()
            && enabled
            && let Some(start) = start
        {
            self.press = Some(Press {
                start,
                last: start,
                dragging: false,
                cancelled: false,
            });
            frame.started = true;
        }
        let Some(press) = &mut self.press else {
            return frame;
        };
        frame.consumed = true;
        if !enabled || position.is_none() {
            press.cancelled = true;
        }
        if (down || released)
            && !press.cancelled
            && let Some(pos) = position
        {
            if press.dragging {
                frame.delta = pos - press.last;
            } else if pos.distance(press.start) >= DRAG_THRESHOLD {
                press.dragging = true;
                frame.delta = pos - press.start;
            }
            press.last = pos;
            frame.dragging = press.dragging;
            if released && !press.dragging {
                frame.click = Some(pos);
            }
        }
        if released || !down {
            self.press = None;
        }
        frame
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn p(x: f32, y: f32) -> egui::Pos2 {
        egui::pos2(x, y)
    }

    #[test]
    fn short_click_does_not_rotate() {
        let mut g = CubeGesture::default();
        assert!(
            g.update(Some(p(10., 10.)), Some(p(10., 10.)), true, false, true)
                .started
        );
        let frame = g.update(None, Some(p(12., 11.)), false, true, true);
        assert!(frame.consumed);
        assert_eq!(frame.delta, egui::Vec2::ZERO);
        assert_eq!(frame.click, Some(p(12., 11.)));
        assert!(!g.active());
    }

    #[test]
    fn drag_keeps_initial_motion_and_never_snaps_even_after_returning() {
        let mut g = CubeGesture::default();
        g.update(Some(p(10., 10.)), Some(p(10., 10.)), true, false, true);
        assert_eq!(
            g.update(None, Some(p(12., 10.)), true, false, true).delta,
            egui::Vec2::ZERO
        );
        let frame = g.update(None, Some(p(15., 10.)), true, false, true);
        assert!(frame.dragging);
        assert_eq!(frame.delta, egui::vec2(5., 0.));
        let frame = g.update(None, Some(p(200., 20.)), true, false, true);
        assert!(frame.consumed);
        assert_eq!(frame.delta, egui::vec2(185., 10.));
        let frame = g.update(None, Some(p(10., 10.)), false, true, true);
        assert!(frame.dragging && frame.consumed);
        assert_eq!(frame.delta, egui::vec2(-190., -10.));
        assert!(frame.click.is_none() && !g.active());
    }

    #[test]
    fn movement_on_release_can_cross_threshold() {
        let mut g = CubeGesture::default();
        g.update(Some(p(0., 0.)), Some(p(0., 0.)), true, false, true);
        let f = g.update(None, Some(p(4., 0.)), false, true, true);
        assert!(f.dragging && f.click.is_none());
        assert_eq!(f.delta, egui::vec2(4., 0.));
    }

    #[test]
    fn cancelled_gesture_stays_consumed_until_release() {
        let mut g = CubeGesture::default();
        g.update(Some(p(0., 0.)), Some(p(0., 0.)), true, false, true);
        g.abort();
        let f = g.update(None, Some(p(100., 100.)), true, false, true);
        assert!(f.consumed && g.active());
        assert_eq!(f.delta, egui::Vec2::ZERO);
        let f = g.update(None, Some(p(0., 0.)), false, true, true);
        assert!(f.consumed && f.click.is_none() && !g.active());
        assert!(!g.update(None, Some(p(0., 0.)), false, false, true).consumed);
    }

    #[test]
    fn press_outside_does_not_acquire_on_entering() {
        let mut g = CubeGesture::default();
        assert!(!g.update(None, Some(p(0., 0.)), true, false, true).consumed);
        assert!(
            !g.update(None, Some(p(10., 10.)), true, false, true)
                .consumed
        );
        assert!(
            !g.update(None, Some(p(10., 10.)), false, true, true)
                .consumed
        );
    }
}
