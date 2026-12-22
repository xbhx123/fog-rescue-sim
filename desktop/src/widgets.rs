//! Lightweight custom egui painter widgets: FRS-1 hint matrix, ToF radar and sparklines.

use eframe::egui::{self, Align2, Color32, FontFamily, FontId, Pos2, Rect, RichText, Sense, Stroke, Vec2};

use crate::ui::theme::{BG_VOID, BORDER_STRONG, BORDER_SUBTLE, OK, TEXT_MUTED, TEXT_SECONDARY};

/// Draws a 21x21 FRS-1 hint-board preview framed inside a charcoal recess.
pub fn draw_hint_matrix(ui: &mut egui::Ui, matrix: &[Vec<u8>], side: f32) {
    let outer_h = side * 1.12;
    let (outer, _) = ui.allocate_exact_size(Vec2::new(side, outer_h), Sense::hover());
    let p = ui.painter_at(outer);
    p.rect_filled(outer, 4.0, BG_VOID);
    p.rect_stroke(outer, 4.0, Stroke::new(1.0_f32, BORDER_STRONG), egui::StrokeKind::Inside);

    let rect = outer.shrink(3.0);
    p.rect_filled(rect, 3.0, Color32::WHITE);

    let pad = rect.width() * 0.08;
    let grid = rect.width() - pad * 2.0;
    let cell = grid / 21.0;
    let ox = rect.left() + pad;
    let oy = rect.top() + pad;
    let dark = Color32::from_rgb(15, 23, 42);

    for (r, row) in matrix.iter().take(21).enumerate() {
        for (c, &bit) in row.iter().take(21).enumerate() {
            if bit != 0 {
                let x = ox + c as f32 * cell;
                let y = oy + r as f32 * cell;
                p.rect_filled(
                    Rect::from_min_size(Pos2::new(x, y), Vec2::new(cell + 0.35, cell + 0.35)),
                    0.0,
                    dark,
                );
            }
        }
    }
    let bar_h = (rect.height() * 0.055).max(3.5);
    let bar_rect = Rect::from_min_max(
        Pos2::new(rect.left() + rect.width() * 0.12, rect.bottom() - bar_h - rect.width() * 0.045),
        Pos2::new(rect.right() - rect.width() * 0.12, rect.bottom() - rect.width() * 0.045),
    );
    p.rect_filled(bar_rect, bar_h * 0.5, Color32::from_rgb(220, 38, 38));
}

/// Draws a 15-beam +/-28 deg polar ToF radar fan with reference arcs and angle ticks.
pub fn draw_tof_radar(ui: &mut egui::Ui, ranges: &[f64], width: f32) {
    let height = width * 0.62;
    let (rect, _) = ui.allocate_exact_size(Vec2::new(width, height), Sense::hover());
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 4.0, BG_VOID);
    p.rect_stroke(rect, 4.0, Stroke::new(1.0_f32, BORDER_SUBTLE), egui::StrokeKind::Inside);

    let origin = Pos2::new(rect.center().x, rect.bottom() - 16.0);
    let max_px = (height - 30.0).min(width * 0.85);
    let max_m = 1.20_f32;
    let half_fov = 28.0_f32.to_radians();

    for (dist, color) in [
        (0.35_f32, Color32::from_rgba_unmultiplied(248, 113, 113, 60)),
        (0.80_f32, Color32::from_rgba_unmultiplied(229, 169, 60, 48)),
        (1.20_f32, Color32::from_rgba_unmultiplied(152, 152, 164, 42)),
    ] {
        let r = max_px * (dist / max_m);
        let pts: Vec<Pos2> = (0..=24)
            .map(|i| {
                let frac = i as f32 / 24.0;
                let a = -half_fov + frac * 2.0 * half_fov;
                Pos2::new(origin.x + a.sin() * r, origin.y - a.cos() * r)
            })
            .collect();
        p.add(egui::Shape::line(pts, Stroke::new(1.0_f32, color)));
        p.text(
            Pos2::new(origin.x + 2.0, origin.y - r + 2.0),
            Align2::LEFT_TOP,
            format!("{dist:.2}"),
            FontId::new(9.0, FontFamily::Monospace),
            TEXT_MUTED,
        );
    }

    // Angle guide rays: -28, 0, +28 deg
    for (ang, lbl) in [(-half_fov, "-28°"), (0.0_f32, "0°"), (half_fov, "+28°")] {
        let edge = Pos2::new(origin.x + ang.sin() * max_px, origin.y - ang.cos() * max_px);
        p.line_segment([origin, edge], Stroke::new(0.8_f32, Color32::from_rgba_unmultiplied(152, 152, 164, 30)));
        p.text(
            Pos2::new(origin.x + ang.sin() * (max_px + 9.0), origin.y - ang.cos() * (max_px + 9.0)),
            Align2::CENTER_CENTER,
            lbl,
            FontId::new(8.5, FontFamily::Monospace),
            TEXT_MUTED,
        );
    }

    if ranges.len() == 15 {
        for (i, &range) in ranges.iter().enumerate() {
            let frac = i as f32 / 14.0;
            let ang = half_fov - frac * 2.0 * half_fov;
            let d = (range as f32).clamp(0.0, max_m);
            let r = max_px * (d / max_m);
            let end = Pos2::new(origin.x + ang.sin() * r, origin.y - ang.cos() * r);
            let col = if d < 0.35 {
                Color32::from_rgb(248, 113, 113)
            } else if d < 1.15 {
                Color32::from_rgb(229, 169, 60)
            } else {
                Color32::from_rgb(96, 165, 250)
            };
            p.line_segment([origin, end], Stroke::new(1.4_f32, col));
            p.circle_filled(end, 3.6, Color32::from_rgba_unmultiplied(col.r(), col.g(), col.b(), 45));
            p.circle_filled(end, 2.0, col);
        }
    }
    p.circle_filled(origin, 3.2, OK);
    p.text(
        rect.left_top() + Vec2::new(7.0, 5.0),
        Align2::LEFT_TOP,
        "TOF 15×56°",
        FontId::new(9.5, FontFamily::Monospace),
        TEXT_SECONDARY,
    );
}

/// Draws a compact real-time telemetry sparkline with subtle gridlines and translucent area fill.
pub fn draw_sparkline(
    ui: &mut egui::Ui,
    title: &str,
    current_text: &str,
    samples: &[f32],
    color: Color32,
    fixed_range: Option<(f32, f32)>,
) {
    ui.horizontal(|ui| {
        ui.label(RichText::new(title).size(11.0).color(TEXT_SECONDARY));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.label(
                RichText::new(current_text)
                    .font(FontId::new(11.5, FontFamily::Monospace))
                    .strong()
                    .color(color),
            );
        });
    });
    let width = ui.available_width().max(80.0);
    let height = 46.0;
    let (rect, _) = ui.allocate_exact_size(Vec2::new(width, height), Sense::hover());
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 4.0, BG_VOID);
    p.rect_stroke(rect, 4.0, Stroke::new(1.0_f32, BORDER_SUBTLE), egui::StrokeKind::Inside);

    // 3 subtle horizontal reference lines
    for frac in [0.25_f32, 0.5, 0.75] {
        let y = rect.top() + frac * height;
        p.line_segment(
            [Pos2::new(rect.left() + 2.0, y), Pos2::new(rect.right() - 2.0, y)],
            Stroke::new(0.6_f32, Color32::from_rgba_unmultiplied(152, 152, 164, 22)),
        );
    }

    if samples.len() < 2 {
        return;
    }
    let (lo, hi) = fixed_range.unwrap_or_else(|| {
        let mut mn = f32::INFINITY;
        let mut mx = f32::NEG_INFINITY;
        for &v in samples {
            if v.is_finite() {
                mn = mn.min(v);
                mx = mx.max(v);
            }
        }
        if !mn.is_finite() || !mx.is_finite() || (mx - mn).abs() < 1e-4 {
            (mn.min(0.0), mx.max(1.0))
        } else {
            (mn, mx)
        }
    });
    let span = (hi - lo).max(1e-4);
    let base_y = if lo < 0.0 && hi > 0.0 {
        let zy = rect.bottom() - 4.0 - ((0.0 - lo) / span) * (height - 8.0);
        p.line_segment(
            [Pos2::new(rect.left() + 2.0, zy), Pos2::new(rect.right() - 2.0, zy)],
            Stroke::new(0.8_f32, Color32::from_rgba_unmultiplied(152, 152, 164, 65)),
        );
        zy
    } else {
        rect.bottom() - 3.0
    };

    let n = (samples.len() - 1) as f32;
    let pts: Vec<Pos2> = samples
        .iter()
        .enumerate()
        .map(|(i, &v)| {
            let x = rect.left() + 3.0 + (i as f32 / n) * (width - 6.0);
            let t = ((v - lo) / span).clamp(0.0, 1.0);
            let y = rect.bottom() - 4.0 - t * (height - 8.0);
            Pos2::new(x, y)
        })
        .collect();

    // Smooth translucent area fill using a triangle-strip mesh (safe for concave curves).
    let fill_top = Color32::from_rgba_unmultiplied(color.r(), color.g(), color.b(), 44);
    let fill_bot = Color32::from_rgba_unmultiplied(color.r(), color.g(), color.b(), 4);
    let mut mesh = egui::epaint::Mesh::default();
    for &pt in &pts {
        mesh.colored_vertex(pt, fill_top);
        mesh.colored_vertex(Pos2::new(pt.x, base_y), fill_bot);
    }
    for i in 0..(pts.len() - 1) {
        let b = (i * 2) as u32;
        mesh.add_triangle(b, b + 1, b + 2);
        mesh.add_triangle(b + 1, b + 3, b + 2);
    }
    p.add(egui::Shape::mesh(mesh));
    p.add(egui::Shape::line(pts, Stroke::new(1.5_f32, color)));
}
