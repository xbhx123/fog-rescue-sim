//! Crisp geometric vector icons painted directly with egui::Painter.

use eframe::egui::{self, Color32, CornerRadius, Pos2, Rect, Sense, Stroke, Vec2};

use crate::ui::theme::{ACCENT, BG_ACTIVE, BG_ELEVATED, BG_HOVER, BORDER_SUBTLE, TEXT_PRIMARY, TEXT_SECONDARY};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Icon {
    Reset,
    Step,
    Camera,
    Sliders,
    Console,
    Search,
    Help,
    Activity,
    Waveform,
    Nodes,
    Compass,
    QrCode,
}

pub fn paint_icon(painter: &egui::Painter, rect: Rect, icon: Icon, color: Color32) {
    let c = rect.center();
    let s = rect.width().min(rect.height()) * 0.31;
    let stroke = Stroke::new(1.35_f32, color);
    match icon {
        Icon::Reset => {
            let n = 16;
            let pts: Vec<Pos2> = (0..=n)
                .map(|i| {
                    let a = -0.35 + (i as f32 / n as f32) * std::f32::consts::PI * 1.62;
                    Pos2::new(c.x + a.cos() * s, c.y - a.sin() * s)
                })
                .collect();
            painter.add(egui::Shape::line(pts, stroke));
            let tip = Pos2::new(c.x + (-0.35_f32).cos() * s, c.y - (-0.35_f32).sin() * s);
            painter.line_segment([tip, tip + Vec2::new(-3.2, -2.5)], stroke);
            painter.line_segment([tip, tip + Vec2::new(1.5, -3.5)], stroke);
        }
        Icon::Step => {
            let pts = vec![
                Pos2::new(c.x - s * 0.85, c.y - s * 0.8),
                Pos2::new(c.x + s * 0.25, c.y),
                Pos2::new(c.x - s * 0.85, c.y + s * 0.8),
            ];
            painter.add(egui::Shape::convex_polygon(pts, color, Stroke::NONE));
            painter.rect_filled(Rect::from_center_size(Pos2::new(c.x + s * 0.65, c.y), Vec2::new(2.0, s * 1.55)), 0.5, color);
        }
        Icon::Camera => {
            let body = Rect::from_center_size(Pos2::new(c.x, c.y + 1.0), Vec2::new(s * 2.1, s * 1.45));
            painter.rect_stroke(body, 2.0, stroke, egui::StrokeKind::Inside);
            painter.circle_stroke(body.center(), s * 0.42, stroke);
            let hump = Rect::from_center_size(Pos2::new(c.x, body.top() - 1.5), Vec2::new(s * 0.8, 3.0));
            painter.rect_filled(hump, 1.0, color);
        }
        Icon::Sliders => {
            for (i, knob) in [-0.4_f32, 0.45, -0.1].iter().enumerate() {
                let y = c.y + (i as f32 - 1.0) * s * 0.72;
                painter.line_segment([Pos2::new(c.x - s, y), Pos2::new(c.x + s, y)], stroke);
                painter.circle_filled(Pos2::new(c.x + knob * s, y), 2.1, color);
            }
        }
        Icon::Console => {
            let outer = Rect::from_center_size(c, Vec2::new(s * 2.05, s * 1.65));
            painter.rect_stroke(outer, 2.0, stroke, egui::StrokeKind::Inside);
            let y = outer.bottom() - outer.height() * 0.36;
            painter.line_segment([Pos2::new(outer.left(), y), Pos2::new(outer.right(), y)], stroke);
        }
        Icon::Search => {
            let center = c - Vec2::new(s * 0.2, s * 0.2);
            painter.circle_stroke(center, s * 0.62, stroke);
            painter.line_segment([center + Vec2::new(s * 0.44, s * 0.44), c + Vec2::new(s * 0.9, s * 0.9)], stroke);
        }
        Icon::Help => {
            painter.circle_stroke(c, s * 0.92, stroke);
            painter.text(c, egui::Align2::CENTER_CENTER, "?", egui::FontId::monospace(10.5), color);
        }
        Icon::Activity => {
            let pts = vec![
                Pos2::new(c.x - s * 1.05, c.y + s * 0.1),
                Pos2::new(c.x - s * 0.55, c.y + s * 0.1),
                Pos2::new(c.x - s * 0.28, c.y - s * 0.72),
                Pos2::new(c.x + s * 0.18, c.y + s * 0.72),
                Pos2::new(c.x + s * 0.52, c.y - s * 0.15),
                Pos2::new(c.x + s * 1.05, c.y - s * 0.15),
            ];
            painter.add(egui::Shape::line(pts, stroke));
        }
        Icon::Waveform => {
            let pts: Vec<Pos2> = (0..=16)
                .map(|i| {
                    let t = i as f32 / 16.0;
                    let x = c.x - s + t * 2.0 * s;
                    let y = c.y - (t * std::f32::consts::TAU).sin() * s * 0.62;
                    Pos2::new(x, y)
                })
                .collect();
            painter.add(egui::Shape::line(pts, stroke));
        }
        Icon::Nodes => {
            let a = Pos2::new(c.x - s * 0.55, c.y - s * 0.42);
            let b = Pos2::new(c.x + s * 0.55, c.y - s * 0.42);
            let d = Pos2::new(c.x, c.y + s * 0.58);
            painter.line_segment([a, d], stroke);
            painter.line_segment([b, d], stroke);
            painter.circle_stroke(a, s * 0.30, stroke);
            painter.circle_stroke(b, s * 0.30, stroke);
            painter.circle_stroke(d, s * 0.30, stroke);
        }
        Icon::Compass => {
            painter.circle_stroke(c, s * 0.90, stroke);
            let needle = vec![
                Pos2::new(c.x + s * 0.42, c.y - s * 0.42),
                Pos2::new(c.x + s * 0.12, c.y + s * 0.14),
                Pos2::new(c.x - s * 0.42, c.y + s * 0.42),
                Pos2::new(c.x - s * 0.12, c.y - s * 0.14),
            ];
            painter.add(egui::Shape::convex_polygon(needle, Color32::TRANSPARENT, stroke));
        }
        Icon::QrCode => {
            let box_s = s * 0.72;
            let tl = Rect::from_min_size(Pos2::new(c.x - s * 0.88, c.y - s * 0.88), Vec2::splat(box_s));
            let tr = Rect::from_min_size(Pos2::new(c.x + s * 0.16, c.y - s * 0.88), Vec2::splat(box_s));
            let bl = Rect::from_min_size(Pos2::new(c.x - s * 0.88, c.y + s * 0.16), Vec2::splat(box_s));
            for r in [tl, tr, bl] {
                painter.rect_stroke(r, 1.0, stroke, egui::StrokeKind::Inside);
            }
            painter.rect_filled(Rect::from_min_size(Pos2::new(c.x + s * 0.18, c.y + s * 0.18), Vec2::splat(s * 0.32)), 0.5, color);
            painter.rect_filled(Rect::from_min_size(Pos2::new(c.x + s * 0.56, c.y + s * 0.56), Vec2::splat(s * 0.32)), 0.5, color);
        }
    }
}

pub fn icon_button(ui: &mut egui::Ui, icon: Icon, active: bool, tooltip: &str) -> egui::Response {
    let size = Vec2::new(26.0, 24.0);
    let (rect, resp) = ui.allocate_exact_size(size, Sense::click());
    let bg = if active {
        BG_ACTIVE
    } else if resp.hovered() {
        BG_HOVER
    } else {
        Color32::TRANSPARENT
    };
    let fg = if active {
        ACCENT
    } else if resp.hovered() {
        TEXT_PRIMARY
    } else {
        TEXT_SECONDARY
    };
    if bg != Color32::TRANSPARENT {
        ui.painter().rect_filled(rect, CornerRadius::same(4), bg);
    }
    if active {
        ui.painter().rect_stroke(rect, CornerRadius::same(4), Stroke::new(1.0_f32, BORDER_SUBTLE), egui::StrokeKind::Inside);
    }
    paint_icon(ui.painter(), rect, icon, fg);
    resp.on_hover_text(tooltip)
}

pub fn rail_icon_button(
    ui: &mut egui::Ui,
    icon: Icon,
    active: bool,
    badge: Option<Color32>,
    tooltip: &str,
) -> egui::Response {
    let size = Vec2::new(36.0, 34.0);
    let (rect, resp) = ui.allocate_exact_size(size, Sense::click());
    if active {
        ui.painter().rect_filled(rect, CornerRadius::same(5), BG_ELEVATED);
        let bar = Rect::from_center_size(Pos2::new(rect.left() - 2.0, rect.center().y), Vec2::new(2.0, 18.0));
        ui.painter().rect_filled(bar, 1.0, ACCENT);
    } else if resp.hovered() {
        ui.painter().rect_filled(rect, CornerRadius::same(5), BG_HOVER);
    }
    let fg = if active || resp.hovered() {
        TEXT_PRIMARY
    } else {
        TEXT_SECONDARY
    };
    paint_icon(ui.painter(), rect, icon, fg);
    if let Some(col) = badge {
        ui.painter().circle_filled(Pos2::new(rect.right() - 6.0, rect.top() + 6.5), 2.8, col);
    }
    resp.on_hover_text(tooltip)
}
