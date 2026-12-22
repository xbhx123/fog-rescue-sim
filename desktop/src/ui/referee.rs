//! Authoritative competition referee report dialog (dual-clock events & OBB bay diagram).

use eframe::egui::{
    self, Align, Align2, Color32, FontFamily, FontId, Layout, Pos2, Rect, RichText, Sense, Stroke,
    Vec2,
};

use crate::types::{RefereeParkingMetrics, RefereeReport};
use crate::ui::theme::{
    flat_section, ghost_button, hairline, primary_button, status_dot, status_pill, toggle_switch,
    underline_tab, ACCENT, BG_VOID, BORDER_STRONG, BORDER_SUBTLE, DANGER, INFO, OK, TEXT_MUTED,
    TEXT_PRIMARY, TEXT_SECONDARY, WARN,
};

#[derive(Clone, Copy, PartialEq, Eq, Default)]
enum RefereeTab {
    #[default]
    Overview,
    Events,
}

#[derive(Clone, Copy, PartialEq, Eq, Default)]
enum SeverityFilter {
    #[default]
    All,
    Violations,
    Warnings,
    Info,
}

#[derive(Default)]
pub struct RefereeDialog {
    pub open: bool,
    tab: RefereeTab,
    filter: SeverityFilter,
}

pub enum RefereeAction {
    None,
    SetProfile(String),
    SetAutoPause(bool),
    ExportJson,
    CopyMarkdown(String),
}

pub fn verdict_display(verdict: &str) -> (&'static str, Color32) {
    match verdict {
        "passed" => ("通过", OK),
        "passed_with_warnings" => ("通过 (警告)", WARN),
        "failed" => ("违规 / 失败", DANGER),
        _ => ("进行中", INFO),
    }
}

fn format_report_markdown(r: &RefereeReport) -> String {
    let (v_lbl, _) = verdict_display(&r.verdict);
    let mut out = format!(
        "# 裁判与精度报告 ({})\n- 判定: **{}** (违规 {} / 警告 {})\n- 模式: `{}` | 代理: `{}` | 目标车位: `{}`\n- 仿真时间: {:.2}s | 墙钟时间: {:.2}s | 扇区: {}/{}\n\n## 检查清单\n| 项目 | 状态 | 详情 |\n|---|---|---|\n",
        if r.partial_run { "传送部分赛道" } else { "完整赛道" },
        v_lbl,
        r.violation_count,
        r.warning_count,
        r.profile,
        r.agent_id,
        r.target_bay,
        r.sim_time_s,
        r.wall_time_s,
        r.sectors_visited,
        r.sectors_total,
    );
    for item in &r.checklist {
        out.push_str(&format!("| {} | {} | {} |\n", item.label, item.status, item.detail));
    }
    out.push_str("\n## 双时钟事件流\n| # | sim(s) | wall(s) | 级别 | 代码 | 消息 |\n|---:|---:|---:|---|---|---|\n");
    for ev in &r.events {
        out.push_str(&format!(
            "| {} | {:.3} | {:.3} | {} | `{}` | {} |\n",
            ev.seq, ev.sim_time_s, ev.wall_time_s, ev.severity, ev.code, ev.message
        ));
    }
    out
}

pub fn show_referee_dialog(
    ctx: &egui::Context,
    dlg: &mut RefereeDialog,
    report: Option<&RefereeReport>,
) -> RefereeAction {
    if !dlg.open {
        return RefereeAction::None;
    }

    let mut open = dlg.open;
    let mut close_clicked = false;
    let mut action = RefereeAction::None;

    egui::Window::new("裁判与精度报告")
        .open(&mut open)
        .collapsible(false)
        .resizable(true)
        .default_size([760.0, 560.0])
        .min_width(640.0)
        .show(ctx, |ui| {
            let Some(rep) = report else {
                ui.label(RichText::new("正在等待后端裁判引擎返回报告…").color(TEXT_MUTED));
                return;
            };

            // Header bar
            ui.horizontal(|ui| {
                let (v_lbl, v_col) = verdict_display(&rep.verdict);
                status_pill(ui, v_lbl, v_col);
                if rep.partial_run {
                    ui.label(RichText::new("部分赛道(传送)").size(11.0).color(WARN));
                }
                ui.label(
                    RichText::new(format!("违规 {} · 警告 {} · 扇区 {}/{}", rep.violation_count, rep.warning_count, rep.sectors_visited, rep.sectors_total))
                        .font(FontId::new(11.0, FontFamily::Monospace))
                        .color(TEXT_SECONDARY),
                );
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    for (prof, lbl) in [("strict", "严格"), ("standard", "标准")] {
                        let active = rep.profile == prof;
                        if ui.selectable_label(active, lbl).clicked() && !active {
                            action = RefereeAction::SetProfile(prof.to_string());
                        }
                    }
                    ui.label(RichText::new("口径").size(11.0).color(TEXT_MUTED));
                    ui.add_space(10.0);
                    let mut ap = rep.auto_pause_on_violation;
                    if toggle_switch(ui, &mut ap).changed() {
                        action = RefereeAction::SetAutoPause(ap);
                    }
                    ui.label(RichText::new("违规暂停").size(11.0).color(TEXT_MUTED));
                });
            });

            ui.add_space(6.0);
            ui.horizontal(|ui| {
                if underline_tab(ui, dlg.tab == RefereeTab::Overview, "裁判总览").clicked() {
                    dlg.tab = RefereeTab::Overview;
                }
                if underline_tab(ui, dlg.tab == RefereeTab::Events, &format!("双时钟事件流 ({})", rep.events.len())).clicked() {
                    dlg.tab = RefereeTab::Events;
                }
            });
            let (line, _) = ui.allocate_exact_size(Vec2::new(ui.available_width(), 1.0), Sense::hover());
            ui.painter().rect_filled(line, 0.0, BORDER_SUBTLE);
            ui.add_space(8.0);

            let body_h = (ui.available_height() - 48.0).max(300.0);
            egui::ScrollArea::vertical().id_salt("referee-scroll").max_height(body_h).show(ui, |ui| {
                match dlg.tab {
                    RefereeTab::Overview => show_overview(ui, rep),
                    RefereeTab::Events => show_events(ui, dlg, rep),
                }
            });

            hairline(ui);
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(format!("sim {:.2}s · wall {:.2}s · 无臆造加秒（仅记录事实事件）", rep.sim_time_s, rep.wall_time_s))
                        .font(FontId::new(10.5, FontFamily::Monospace))
                        .color(TEXT_MUTED),
                );
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if ui.add(primary_button("导出 JSON")).clicked() {
                        action = RefereeAction::ExportJson;
                    }
                    if ui.add(ghost_button("复制 Markdown")).clicked() {
                        action = RefereeAction::CopyMarkdown(format_report_markdown(rep));
                    }
                    if ui.add(ghost_button("关闭")).clicked() {
                        close_clicked = true;
                    }
                });
            });
        });

    dlg.open = open && !close_clicked;
    action
}

fn show_overview(ui: &mut egui::Ui, rep: &RefereeReport) {
    ui.columns(2, |cols| {
        // Left: 8-item authoritative checklist
        let ui = &mut cols[0];
        flat_section(ui, "赛项检查清单");
        for item in &rep.checklist {
            let (mark, col) = match item.status.as_str() {
                "pass" => ("✓", OK),
                "warn" => ("!", WARN),
                "fail" => ("×", DANGER),
                _ => ("·", TEXT_MUTED),
            };
            ui.horizontal(|ui| {
                ui.label(RichText::new(mark).font(FontId::new(11.5, FontFamily::Monospace)).strong().color(col));
                ui.label(RichText::new(&item.label).size(11.5).color(TEXT_PRIMARY));
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    ui.label(RichText::new(&item.detail).font(FontId::new(10.5, FontFamily::Monospace)).color(if item.status == "fail" { DANGER } else { TEXT_SECONDARY }));
                });
            });
        }

        hairline(ui);
        flat_section(ui, "碰撞与道内保持");
        let fog_clr = if rep.collisions.min_fog_clearance_m < 5.0 {
            format!("{:.1}mm", rep.collisions.min_fog_clearance_m * 1000.0)
        } else {
            "--".into()
        };
        let post_clr = if rep.collisions.min_post_clearance_m < 5.0 {
            format!("{:.1}mm", rep.collisions.min_post_clearance_m * 1000.0)
        } else {
            "--".into()
        };
        stat_row(ui, "雾障碰撞 / 擦边", &format!("{} / {} · 最小 {}", rep.collisions.fog_hits, rep.collisions.fog_near_misses, fog_clr));
        stat_row(ui, "立柱/牌碰撞", &format!("{} 次 · 最小 {}", rep.collisions.post_hits, post_clr));
        stat_row(ui, "越出场地边界", &format!("{} 次 / {:.2}s", rep.track.arena_oob_events, rep.track.arena_oob_time_s));
        stat_row(ui, "中心离道 / 压边", &format!("{} 次 ({:.2}s) / {:.2}s", rep.track.off_road_events, rep.track.off_road_time_s, rep.track.wheel_off_road_time_s));
        stat_row(ui, "最大偏出量", &format!("{:.1} mm", rep.track.max_excursion_m * 1000.0));

        // Right: OBB parking precision diagram + 8-sector split table
        let ui = &mut cols[1];
        flat_section(ui, "入库精度与车位 OBB 示意");
        draw_parking_diagram(ui, &rep.parking);
        ui.add_space(6.0);
        let bay_str = rep.parking.bay_label.as_deref().unwrap_or("--");
        let mode_str = rep.parking.actual_park_mode.as_deref().unwrap_or("--");
        let exp_mode = rep.parking.expected_park_mode.as_deref().unwrap_or("--");
        stat_row(ui, "目标 / 实际车位", &format!("{} / {}", rep.parking.expected_bay, bay_str));
        stat_row(ui, "入库方向 (期望/实测)", &format!("{exp_mode} / {mode_str}"));
        stat_row(ui, "OBB 覆盖率 / 探出", &format!("{:.1}% / {:.1} mm", rep.parking.obb_inside_pct, rep.parking.max_protrusion_mm));
        stat_row(ui, "偏心 (dx, dy) / 偏角", &format!("({:+.0}, {:+.0}) mm · {:.1}°", rep.parking.center_offset_x_mm, rep.parking.center_offset_y_mm, rep.parking.heading_error_deg));

        hairline(ui);
        flat_section(ui, "8 扇区计时分段");
        egui::Grid::new("referee-sectors-grid").num_columns(4).spacing([10.0, 3.0]).show(ui, |ui| {
            ui.label(RichText::new("扇区").font(FontId::new(10.0, FontFamily::Monospace)).color(TEXT_MUTED));
            ui.label(RichText::new("状态").font(FontId::new(10.0, FontFamily::Monospace)).color(TEXT_MUTED));
            ui.label(RichText::new("到达(s)").font(FontId::new(10.0, FontFamily::Monospace)).color(TEXT_MUTED));
            ui.label(RichText::new("分段(s)").font(FontId::new(10.0, FontFamily::Monospace)).color(TEXT_MUTED));
            ui.end_row();
            for s in &rep.sectors {
                ui.label(RichText::new(&s.label).size(11.0).color(if s.visited { TEXT_PRIMARY } else { TEXT_MUTED }));
                let (st, scol) = if s.skipped {
                    ("跳过", WARN)
                } else if s.visited {
                    ("✓", OK)
                } else {
                    ("—", TEXT_MUTED)
                };
                ui.label(RichText::new(st).size(10.5).color(scol));
                ui.label(
                    RichText::new(s.entered_at_s.map(|v| format!("{v:.2}")).unwrap_or_else(|| "--".into()))
                        .font(FontId::new(10.5, FontFamily::Monospace))
                        .color(TEXT_SECONDARY),
                );
                ui.label(
                    RichText::new(s.split_s.map(|v| format!("{v:.2}")).unwrap_or_else(|| "--".into()))
                        .font(FontId::new(10.5, FontFamily::Monospace))
                        .color(TEXT_MUTED),
                );
                ui.end_row();
            }
        });
    });
}

fn show_events(ui: &mut egui::Ui, dlg: &mut RefereeDialog, rep: &RefereeReport) {
    ui.horizontal(|ui| {
        for (f, lbl) in [
            (SeverityFilter::All, "全部"),
            (SeverityFilter::Violations, "违规 / 严重"),
            (SeverityFilter::Warnings, "警告"),
            (SeverityFilter::Info, "信息"),
        ] {
            if ui.selectable_value(&mut dlg.filter, f, lbl).clicked() {}
        }
    });
    ui.add_space(4.0);
    let filtered: Vec<_> = rep
        .events
        .iter()
        .rev()
        .filter(|e| match dlg.filter {
            SeverityFilter::All => true,
            SeverityFilter::Violations => matches!(e.severity.as_str(), "violation" | "critical"),
            SeverityFilter::Warnings => e.severity == "warning",
            SeverityFilter::Info => e.severity == "info",
        })
        .collect();
    if filtered.is_empty() {
        ui.label(RichText::new("当前筛选条件下无事件记录").color(TEXT_MUTED));
        return;
    }
    for ev in filtered {
        let scol = match ev.severity.as_str() {
            "critical" | "violation" => DANGER,
            "warning" => WARN,
            _ => OK,
        };
        ui.horizontal(|ui| {
            ui.label(
                RichText::new(format!("{:>6.2}s / {:>5.1}s", ev.sim_time_s, ev.wall_time_s))
                    .font(FontId::new(10.0, FontFamily::Monospace))
                    .color(TEXT_MUTED),
            );
            status_dot(ui, scol, &ev.code, TEXT_SECONDARY);
            ui.label(RichText::new(&ev.message).size(11.5).color(TEXT_PRIMARY));
        });
    }
}

fn stat_row(ui: &mut egui::Ui, key: &str, val: &str) {
    ui.horizontal(|ui| {
        ui.label(RichText::new(key).size(11.0).color(TEXT_SECONDARY));
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            ui.label(RichText::new(val).font(FontId::new(11.0, FontFamily::Monospace)).color(TEXT_PRIMARY));
        });
    });
}

fn draw_parking_diagram(ui: &mut egui::Ui, pk: &RefereeParkingMetrics) {
    let w = ui.available_width().clamp(200.0, 320.0);
    let h = 136.0;
    let (rect, _) = ui.allocate_exact_size(Vec2::new(w, h), Sense::hover());
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 4.0, BG_VOID);
    p.rect_stroke(rect, 4.0, Stroke::new(1.0_f32, BORDER_STRONG), egui::StrokeKind::Inside);

    let Some(brect) = pk.bay_rect else {
        p.text(
            rect.center(),
            Align2::CENTER_CENTER,
            "尚未进入车位区域",
            FontId::new(11.5, FontFamily::Proportional),
            TEXT_MUTED,
        );
        return;
    };

    let [bx0, by0, bx1, by1] = brect;
    let bw = (bx1 - bx0).max(0.05) as f32;
    let bh = (by1 - by0).max(0.05) as f32;
    let bcx = 0.5 * (bx0 + bx1) as f32;
    let bcy = 0.5 * (by0 + by1) as f32;
    let scale = (rect.height() * 0.62 / bh).min(rect.width() * 0.52 / bw);
    let to_px = |x: f32, y: f32| Pos2::new(rect.center().x + (x - bcx) * scale, rect.center().y - (y - bcy) * scale);

    let r_min = to_px(bx0 as f32, by1 as f32);
    let r_max = to_px(bx1 as f32, by0 as f32);
    let bay_px = Rect::from_min_max(r_min, r_max);
    p.rect_filled(bay_px, 2.0, Color32::from_rgba_unmultiplied(255, 255, 255, 14));
    // 3-sided bay outline (north mouth open)
    let stroke_b = Stroke::new(1.5_f32, TEXT_SECONDARY);
    p.line_segment([bay_px.left_top(), bay_px.left_bottom()], stroke_b);
    p.line_segment([bay_px.left_bottom(), bay_px.right_bottom()], stroke_b);
    p.line_segment([bay_px.right_bottom(), bay_px.right_top()], stroke_b);

    if pk.obb_2d.len() >= 4 {
        let pts: Vec<Pos2> = pk.obb_2d.iter().map(|pt| to_px(pt[0] as f32, pt[1] as f32)).collect();
        let col = if pk.all_corners_in_bay && pk.bay_correct.unwrap_or(false) && pk.park_mode_ok.unwrap_or(true) {
            OK
        } else if pk.obb_inside_pct >= 85.0 {
            WARN
        } else {
            DANGER
        };
        let fill = Color32::from_rgba_unmultiplied(col.r(), col.g(), col.b(), 44);
        p.add(egui::Shape::convex_polygon(pts.clone(), fill, Stroke::new(1.5_f32, col)));
        // Front edge marker (obb[0] and obb[3] are front corners in AckermannVehicle::obb_corners)
        let fmid = Pos2::new(0.5 * (pts[0].x + pts[3].x), 0.5 * (pts[0].y + pts[3].y));
        let cmid = Pos2::new(
            0.25 * (pts[0].x + pts[1].x + pts[2].x + pts[3].x),
            0.25 * (pts[0].y + pts[1].y + pts[2].y + pts[3].y),
        );
        p.line_segment([cmid, fmid], Stroke::new(1.5_f32, ACCENT));
        p.circle_filled(fmid, 2.5, ACCENT);
    }
}
