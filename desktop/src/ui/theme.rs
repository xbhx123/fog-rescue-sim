//! Minimalist dark engineering design system inspired by Rerun, Foxglove, Linear, Zed and OpenCode.

use eframe::egui::{
    self, Align, Align2, Color32, CornerRadius, FontFamily, FontId, Layout, Margin, Pos2, Rect,
    RichText, Sense, Stroke, TextStyle, Vec2,
};

pub const BG_VOID: Color32 = Color32::from_rgb(9, 9, 11); // #09090B
pub const BG_BASE: Color32 = Color32::from_rgb(15, 16, 19); // #0F1013
pub const BG_SURFACE: Color32 = Color32::from_rgb(21, 22, 27); // #15161B
pub const BG_ELEVATED: Color32 = Color32::from_rgb(29, 31, 38); // #1D1F26
pub const BG_HOVER: Color32 = Color32::from_rgb(37, 39, 49); // #252731
pub const BG_ACTIVE: Color32 = Color32::from_rgb(46, 49, 61); // #2E313D

// Delicate "moonlight" hairlines instead of heavy opaque box borders.
pub const BORDER_SUBTLE: Color32 = Color32::from_rgba_premultiplied(16, 16, 16, 16);
pub const BORDER_STRONG: Color32 = Color32::from_rgba_premultiplied(34, 34, 34, 34);

pub const TEXT_PRIMARY: Color32 = Color32::from_rgb(237, 237, 239); // #EDEDEF
pub const TEXT_SECONDARY: Color32 = Color32::from_rgb(148, 150, 161); // #9496A1
pub const TEXT_MUTED: Color32 = Color32::from_rgb(94, 96, 110); // #5E606E

pub const ACCENT: Color32 = Color32::from_rgb(229, 169, 60); // #E5A93C
pub const OK: Color32 = Color32::from_rgb(52, 211, 153);
pub const INFO: Color32 = Color32::from_rgb(96, 165, 250);
pub const WARN: Color32 = Color32::from_rgb(251, 191, 36);
pub const DANGER: Color32 = Color32::from_rgb(248, 113, 113);

pub fn apply_opencode_theme(ctx: &egui::Context) {
    let mut visuals = egui::Visuals::dark();
    visuals.dark_mode = true;
    visuals.override_text_color = Some(TEXT_PRIMARY);
    visuals.panel_fill = BG_BASE;
    visuals.window_fill = BG_SURFACE;
    visuals.extreme_bg_color = BG_VOID;
    visuals.faint_bg_color = BG_SURFACE;
    visuals.code_bg_color = BG_VOID;
    visuals.hyperlink_color = ACCENT;
    visuals.warn_fg_color = WARN;
    visuals.error_fg_color = DANGER;

    visuals.window_corner_radius = CornerRadius::same(8);
    visuals.window_stroke = Stroke::new(1.0_f32, BORDER_STRONG);
    visuals.window_shadow = egui::Shadow {
        offset: [0, 10],
        blur: 28,
        spread: 0,
        color: Color32::from_black_alpha(140),
    };
    visuals.popup_shadow = egui::Shadow {
        offset: [0, 6],
        blur: 18,
        spread: 0,
        color: Color32::from_black_alpha(128),
    };

    visuals.widgets.noninteractive.bg_fill = BG_BASE;
    visuals.widgets.noninteractive.bg_stroke = Stroke::new(1.0_f32, BORDER_SUBTLE);
    visuals.widgets.noninteractive.fg_stroke = Stroke::new(1.0_f32, TEXT_SECONDARY);
    visuals.widgets.noninteractive.corner_radius = CornerRadius::same(4);

    // Calm inactive controls: whisper-quiet fills and hairline strokes.
    visuals.widgets.inactive.bg_fill = BG_SURFACE;
    visuals.widgets.inactive.weak_bg_fill = Color32::TRANSPARENT;
    visuals.widgets.inactive.bg_stroke = Stroke::new(1.0_f32, BORDER_SUBTLE);
    visuals.widgets.inactive.fg_stroke = Stroke::new(1.0_f32, TEXT_PRIMARY);
    visuals.widgets.inactive.corner_radius = CornerRadius::same(4);

    visuals.widgets.hovered.bg_fill = BG_HOVER;
    visuals.widgets.hovered.weak_bg_fill = BG_HOVER;
    visuals.widgets.hovered.bg_stroke = Stroke::new(1.0_f32, BORDER_STRONG);
    visuals.widgets.hovered.fg_stroke = Stroke::new(1.0_f32, TEXT_PRIMARY);
    visuals.widgets.hovered.corner_radius = CornerRadius::same(4);

    visuals.widgets.active.bg_fill = BG_ACTIVE;
    visuals.widgets.active.weak_bg_fill = BG_ACTIVE;
    visuals.widgets.active.bg_stroke = Stroke::new(1.0_f32, ACCENT);
    visuals.widgets.active.fg_stroke = Stroke::new(1.0_f32, TEXT_PRIMARY);
    visuals.widgets.active.corner_radius = CornerRadius::same(4);

    visuals.widgets.open.bg_fill = BG_ELEVATED;
    visuals.widgets.open.bg_stroke = Stroke::new(1.0_f32, BORDER_STRONG);
    visuals.widgets.open.fg_stroke = Stroke::new(1.0_f32, TEXT_PRIMARY);
    visuals.widgets.open.corner_radius = CornerRadius::same(4);

    visuals.selection.bg_fill = Color32::from_rgba_unmultiplied(229, 169, 60, 40);
    visuals.selection.stroke = Stroke::new(1.0_f32, ACCENT);

    ctx.set_visuals(visuals);

    let mut style = (*ctx.style()).clone();
    style.spacing.item_spacing = egui::vec2(6.0, 6.0);
    style.spacing.button_padding = egui::vec2(9.0, 4.5);
    style.spacing.window_margin = Margin::same(16);
    style.spacing.scroll = egui::style::ScrollStyle::thin();
    style.text_styles.insert(TextStyle::Heading, FontId::new(14.0, FontFamily::Proportional));
    style.text_styles.insert(TextStyle::Body, FontId::new(12.5, FontFamily::Proportional));
    style.text_styles.insert(TextStyle::Button, FontId::new(12.0, FontFamily::Proportional));
    style.text_styles.insert(TextStyle::Small, FontId::new(11.0, FontFamily::Proportional));
    style.text_styles.insert(TextStyle::Monospace, FontId::new(11.5, FontFamily::Monospace));
    ctx.set_style(style);
}

pub fn panel_frame() -> egui::Frame {
    egui::Frame::NONE
        .fill(BG_BASE)
        .inner_margin(Margin::symmetric(14, 10))
}

pub fn hairline(ui: &mut egui::Ui) {
    ui.add_space(8.0);
    let w = ui.available_width().max(24.0);
    let (rect, _) = ui.allocate_exact_size(Vec2::new(w, 1.0), Sense::hover());
    ui.painter().rect_filled(rect, 0.0, BORDER_SUBTLE);
    ui.add_space(8.0);
}

pub fn flat_section(ui: &mut egui::Ui, title: &str) {
    ui.label(RichText::new(title).size(11.5).strong().color(TEXT_SECONDARY));
    ui.add_space(4.0);
}

pub fn metric_col(ui: &mut egui::Ui, label: &str, value: &str, unit: &str, color: Color32) {
    ui.vertical(|ui| {
        ui.spacing_mut().item_spacing.y = 1.0;
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 2.0;
            ui.add(
                egui::Label::new(
                    RichText::new(value)
                        .font(FontId::new(17.0, FontFamily::Monospace))
                        .strong()
                        .color(color),
                )
                .truncate(),
            );
            if !unit.is_empty() {
                ui.label(
                    RichText::new(unit)
                        .font(FontId::new(10.0, FontFamily::Monospace))
                        .color(TEXT_MUTED),
                );
            }
        });
        ui.add(egui::Label::new(RichText::new(label).size(10.0).color(TEXT_MUTED)).truncate());
    });
}

pub fn status_dot(ui: &mut egui::Ui, color: Color32, text: &str, text_color: Color32) {
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 6.0;
        let (r, _) = ui.allocate_exact_size(Vec2::new(6.0, 12.0), Sense::hover());
        ui.painter().circle_filled(r.center(), 3.0, color);
        ui.add(egui::Label::new(RichText::new(text).size(11.5).color(text_color)).truncate());
    });
}

pub fn underline_tab(ui: &mut egui::Ui, active: bool, label: &str) -> egui::Response {
    let font = FontId::new(12.0, FontFamily::Proportional);
    let color = if active { TEXT_PRIMARY } else { TEXT_SECONDARY };
    let galley = ui.painter().layout_no_wrap(label.to_string(), font.clone(), color);
    let size = Vec2::new(galley.size().x + 14.0, 26.0);
    let (rect, resp) = ui.allocate_exact_size(size, Sense::click());
    let fg = if active {
        TEXT_PRIMARY
    } else if resp.hovered() {
        Color32::from_rgb(205, 205, 214)
    } else {
        TEXT_SECONDARY
    };
    if resp.hovered() && !active {
        ui.painter().rect_filled(
            rect.shrink2(Vec2::new(0.0, 2.0)),
            3.0,
            Color32::from_rgba_unmultiplied(255, 255, 255, 8),
        );
    }
    ui.painter().text(rect.center() - Vec2::new(0.0, 1.0), Align2::CENTER_CENTER, label, font, fg);
    if active {
        let line = Rect::from_min_max(
            Pos2::new(rect.left() + 4.0, rect.bottom() - 2.0),
            Pos2::new(rect.right() - 4.0, rect.bottom()),
        );
        ui.painter().rect_filled(line, 1.0, ACCENT);
    }
    resp
}

/// Reserved strictly for high-signal fault or completion alerts.
pub fn status_pill(ui: &mut egui::Ui, text: &str, color: Color32) {
    let bg = Color32::from_rgba_unmultiplied(color.r(), color.g(), color.b(), 24);
    let stroke = Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(color.r(), color.g(), color.b(), 88));
    egui::Frame::NONE
        .fill(bg)
        .stroke(stroke)
        .corner_radius(CornerRadius::same(10))
        .inner_margin(Margin::symmetric(7, 2))
        .show(ui, |ui| {
            ui.label(RichText::new(text).font(FontId::new(10.0, FontFamily::Monospace)).color(color));
        });
}

pub fn kv_row(ui: &mut egui::Ui, key: &str, value: &str) {
    let row_w = ui.available_width().max(40.0);
    ui.allocate_ui_with_layout(
        Vec2::new(row_w, 16.0),
        Layout::left_to_right(Align::Center),
        |ui| {
            ui.set_max_width(row_w);
            ui.add(egui::Label::new(RichText::new(key).size(11.5).color(TEXT_SECONDARY)).truncate());
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                ui.add(
                    egui::Label::new(
                        RichText::new(value)
                            .font(FontId::new(11.5, FontFamily::Monospace))
                            .color(TEXT_PRIMARY),
                    )
                    .truncate(),
                )
                .on_hover_text(value);
            });
        },
    );
}

pub fn slim_progress_bar(ui: &mut egui::Ui, frac: f32, color: Color32, text: Option<&str>) {
    let f = frac.clamp(0.0, 1.0);
    if let Some(lbl) = text {
        ui.add(
            egui::Label::new(
                RichText::new(lbl)
                    .font(FontId::new(10.5, FontFamily::Monospace))
                    .color(TEXT_SECONDARY),
            )
            .truncate(),
        )
        .on_hover_text(lbl);
    }
    let w = ui.available_width().max(40.0);
    let (rect, _) = ui.allocate_exact_size(Vec2::new(w, 3.0), Sense::hover());
    ui.painter().rect_filled(rect, 1.5, BG_ELEVATED);
    if f > 0.002 {
        let fill = Rect::from_min_max(rect.min, Pos2::new(rect.left() + rect.width() * f, rect.bottom()));
        ui.painter().rect_filled(fill, 1.5, color);
    }
}

pub fn primary_button(label: &str) -> egui::Button<'static> {
    egui::Button::new(RichText::new(label.to_string()).size(12.0).strong().color(BG_VOID))
        .fill(TEXT_PRIMARY)
        .stroke(Stroke::new(1.0_f32, TEXT_PRIMARY))
        .corner_radius(CornerRadius::same(4))
}

pub fn danger_button(label: &str) -> egui::Button<'static> {
    egui::Button::new(
        RichText::new(label.to_string())
            .size(12.0)
            .color(Color32::from_rgb(252, 165, 165)),
    )
    .fill(Color32::from_rgb(42, 20, 24))
    .stroke(Stroke::new(1.0_f32, Color32::from_rgb(127, 29, 29)))
    .corner_radius(CornerRadius::same(4))
}

pub fn ghost_button(label: &str) -> egui::Button<'static> {
    egui::Button::new(RichText::new(label.to_string()).size(11.5).color(TEXT_SECONDARY))
        .fill(Color32::TRANSPARENT)
        .stroke(Stroke::NONE)
        .corner_radius(CornerRadius::same(4))
}

pub fn toggle_switch(ui: &mut egui::Ui, on: &mut bool) -> egui::Response {
    let desired = Vec2::new(28.0, 15.0);
    let (rect, mut resp) = ui.allocate_exact_size(desired, Sense::click());
    if resp.clicked() {
        *on = !*on;
        resp.mark_changed();
    }
    let t = ui.ctx().animate_bool_responsive(resp.id, *on);
    let bg = if *on {
        Color32::from_rgba_unmultiplied(ACCENT.r(), ACCENT.g(), ACCENT.b(), 195)
    } else {
        BG_ELEVATED
    };
    let border = if resp.hovered() {
        BORDER_STRONG
    } else if *on {
        ACCENT
    } else {
        BORDER_STRONG
    };
    ui.painter().rect_filled(rect, 7.5, bg);
    ui.painter().rect_stroke(rect, 7.5, Stroke::new(1.0_f32, border), egui::StrokeKind::Inside);
    let knob_x = egui::lerp((rect.left() + 7.5)..=(rect.right() - 7.5), t);
    let knob_col = if *on { BG_VOID } else { TEXT_SECONDARY };
    ui.painter().circle_filled(Pos2::new(knob_x, rect.center().y), 4.8, knob_col);
    resp
}
