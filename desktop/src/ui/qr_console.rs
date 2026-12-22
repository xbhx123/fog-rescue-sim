//! Decluttered 2-pane Master-Detail Multi-Board QR Timing Console.

use eframe::egui::{
    self, Align, Align2, Color32, CornerRadius, FontFamily, FontId, Layout, Pos2, Rect,
    RichText, Sense, Stroke, Vec2,
};

use crate::frs1::{
    describe_steps, format_hex, payload_bytes, plan_to_matrix, validate_steps, BAY_LABELS,
    SIDE_STOP_DURATION, WAIT_DURATIONS,
};
use crate::types::{
    QrBoardInput, QrBoardsState, QrBoardsUpdateRequest, QrPlanInput, QrScheduleEntryInput,
    TaskStepDef, TaskStepInput,
};
use crate::ui::theme::{
    danger_button, flat_section, ghost_button, hairline, primary_button, status_dot, toggle_switch,
    underline_tab, ACCENT, BG_ELEVATED, BG_HOVER, BG_VOID, BORDER_STRONG, BORDER_SUBTLE, DANGER,
    OK, TEXT_MUTED, TEXT_PRIMARY, TEXT_SECONDARY, WARN,
};
use crate::widgets::draw_hint_matrix;

const MAX_BOARDS: usize = 4;
const MAX_ENTRIES: usize = 8;

const PRESET_SLOTS: [(&str, &str, f64, f64, f64); 4] = [
    ("qr_bottom", "底直道提示牌", 0.88, 0.04, 0.7854),
    ("qr_start", "出发区后提示牌", 0.44, 1.56, 0.0),
    ("qr_east", "右直道提示牌", 2.76, 1.48, -1.5708),
    ("qr_inner", "内支路提示牌", 1.58, 0.44, 0.0),
];

#[derive(Clone, Copy, PartialEq, Eq, Default)]
enum QrRightTab {
    #[default]
    Schedule,
    Placement,
    LiveWall,
}

#[derive(Clone, Debug)]
struct DraftEntry {
    label: String,
    duration_s: f64,
    board_id_text: String,
    park_mode: String,
    steps: Vec<TaskStepDef>,
}

impl DraftEntry {
    fn from_plan(label: &str, duration_s: f64, board_id: u32, park_mode: &str, steps: Vec<TaskStepDef>) -> Self {
        Self {
            label: label.to_string(),
            duration_s: duration_s.max(1.0),
            board_id_text: format!("0x{:02X}", board_id & 0xFF),
            park_mode: if park_mode == "reverse" { "reverse".into() } else { "forward".into() },
            steps: if steps.is_empty() {
                vec![
                    TaskStepDef { action: "wait".into(), target: String::new(), duration_s: 1.0 },
                    TaskStepDef { action: "final_bay".into(), target: "4".into(), duration_s: 0.0 },
                ]
            } else {
                steps
            },
        }
    }

    fn parse_board_id(&self) -> Result<u32, String> {
        let s = self.board_id_text.trim();
        let val = if let Some(hex) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
            u32::from_str_radix(hex, 16).map_err(|_| "ID 十六进制格式错误".to_string())?
        } else {
            s.parse::<u32>().map_err(|_| "ID 须为 0~255 或 0x00~0xFF".to_string())?
        };
        if val > 255 {
            return Err("ID 超出 0~255 范围".into());
        }
        Ok(val)
    }

    fn to_input(&self) -> Result<QrScheduleEntryInput, String> {
        let board_id = self.parse_board_id()?;
        let report = validate_steps(board_id, &self.park_mode, &self.steps);
        if !report.is_ok() {
            return Err(report.errors.join("；"));
        }
        let steps = self
            .steps
            .iter()
            .map(|s| match s.action.as_str() {
                "wait" => TaskStepInput { action: "wait".into(), target: String::new(), duration_s: s.duration_s },
                "side_stop" => TaskStepInput {
                    action: "side_stop".into(),
                    target: s.target.to_uppercase(),
                    duration_s: SIDE_STOP_DURATION,
                },
                _ => TaskStepInput { action: "final_bay".into(), target: s.target.clone(), duration_s: 0.0 },
            })
            .collect();
        let label = if self.label.trim().is_empty() {
            describe_steps(&self.park_mode, &self.steps)
        } else {
            self.label.trim().to_string()
        };
        Ok(QrScheduleEntryInput {
            label,
            duration_s: self.duration_s.max(1.0),
            plan: QrPlanInput {
                board_id,
                park_mode: self.park_mode.clone(),
                steps,
            },
        })
    }
}

#[derive(Clone, Debug)]
struct DraftBoard {
    id: String,
    name: String,
    enabled: bool,
    primary: bool,
    x_m: f64,
    y_m: f64,
    yaw_rad: f64,
    schedule_mode: String,
    loop_timeline: bool,
    entries: Vec<DraftEntry>,
    active_index: usize,
}

pub struct QrConsole {
    pub open: bool,
    boards: Vec<DraftBoard>,
    sel_board: usize,
    sel_entry: usize,
    tab: QrRightTab,
    pub dirty: bool,
    pub error: Option<String>,
    synced_revision: u64,
}

impl Default for QrConsole {
    fn default() -> Self {
        Self {
            open: false,
            boards: Vec::new(),
            sel_board: 0,
            sel_entry: 0,
            tab: QrRightTab::Schedule,
            dirty: false,
            error: None,
            synced_revision: 0,
        }
    }
}

impl QrConsole {
    pub fn open_from(&mut self, state: Option<&QrBoardsState>) {
        self.open = true;
        if let Some(st) = state {
            self.sync_from_state(st, true);
        }
    }

    pub fn sync_from_state(&mut self, state: &QrBoardsState, force: bool) {
        if !force && (self.dirty || self.synced_revision == state.revision) {
            return;
        }
        self.boards = state
            .boards
            .iter()
            .map(|b| DraftBoard {
                id: b.id.clone(),
                name: b.name.clone(),
                enabled: b.enabled,
                primary: b.primary,
                x_m: b.x_m,
                y_m: b.y_m,
                yaw_rad: b.yaw_rad,
                schedule_mode: if b.schedule_mode.is_empty() { "fixed".into() } else { b.schedule_mode.clone() },
                loop_timeline: b.loop_timeline,
                entries: b
                    .entries
                    .iter()
                    .map(|e| DraftEntry::from_plan(&e.label, e.duration_s, e.plan.board_id, &e.plan.park_mode, e.plan.steps.clone()))
                    .collect(),
                active_index: b.active_index,
            })
            .collect();
        if self.sel_board >= self.boards.len() {
            self.sel_board = 0;
        }
        if let Some(b) = self.boards.get(self.sel_board) {
            if self.sel_entry >= b.entries.len() {
                self.sel_entry = 0;
            }
        }
        self.synced_revision = state.revision;
        self.dirty = false;
        self.error = None;
    }

    fn add_board(&mut self) {
        if self.boards.len() >= MAX_BOARDS {
            return;
        }
        let slot_def = PRESET_SLOTS
            .iter()
            .find(|(id, _, _, _, _)| !self.boards.iter().any(|b| b.id == *id))
            .copied()
            .unwrap_or(("qr_extra", "自定义提示牌", 1.58, 0.44, 0.0));
        let mut id = slot_def.0.to_string();
        let mut k = 1;
        while self.boards.iter().any(|b| b.id == id) {
            k += 1;
            id = format!("{}_{k}", slot_def.0);
        }
        let rand_id = uuid::Uuid::new_v4().as_bytes()[0] as u32;
        self.boards.push(DraftBoard {
            id,
            name: slot_def.1.to_string(),
            enabled: true,
            primary: false,
            x_m: slot_def.2,
            y_m: slot_def.3,
            yaw_rad: slot_def.4,
            schedule_mode: "fixed".into(),
            loop_timeline: true,
            entries: vec![DraftEntry::from_plan(
                "等待 1.0s → 正向入 4 号位",
                8.0,
                rand_id,
                "forward",
                vec![
                    TaskStepDef { action: "wait".into(), target: String::new(), duration_s: 1.0 },
                    TaskStepDef { action: "final_bay".into(), target: "4".into(), duration_s: 0.0 },
                ],
            )],
            active_index: 0,
        });
        self.sel_board = self.boards.len() - 1;
        self.sel_entry = 0;
        self.dirty = true;
    }

    fn build_request(&self) -> Result<QrBoardsUpdateRequest, String> {
        if self.boards.is_empty() {
            return Err("至少需要保留 1 块二维码牌".into());
        }
        let mut out = Vec::with_capacity(self.boards.len());
        for b in &self.boards {
            if b.entries.is_empty() {
                return Err(format!("「{}」至少需要 1 条排程", b.name));
            }
            let mut entries = Vec::with_capacity(b.entries.len());
            for (ei, e) in b.entries.iter().enumerate() {
                match e.to_input() {
                    Ok(inp) => entries.push(inp),
                    Err(err) => return Err(format!("「{}」条目 #{} 错误：{err}", b.name, ei + 1)),
                }
            }
            out.push(QrBoardInput {
                id: b.id.clone(),
                name: b.name.trim().to_string(),
                enabled: b.enabled,
                primary: b.primary,
                x_m: b.x_m,
                y_m: b.y_m,
                yaw_rad: b.yaw_rad,
                schedule_mode: b.schedule_mode.clone(),
                loop_timeline: b.loop_timeline,
                entries,
                active_index: b.active_index.min(b.entries.len() - 1),
            });
        }
        Ok(QrBoardsUpdateRequest { boards: out })
    }
}

pub enum QrConsoleAction {
    None,
    Save(QrBoardsUpdateRequest),
    Activate { board_id: String, entry_index: usize },
    ResetDefaults,
}

pub fn show_qr_console(
    ctx: &egui::Context,
    console: &mut QrConsole,
    live: Option<&QrBoardsState>,
) -> QrConsoleAction {
    if !console.open {
        return QrConsoleAction::None;
    }
    if console.boards.is_empty() {
        if let Some(st) = live {
            console.sync_from_state(st, true);
        }
    }

    let mut open = console.open;
    let mut close_clicked = false;
    let mut action = QrConsoleAction::None;

    egui::Window::new("二维码时序控制台")
        .open(&mut open)
        .collapsible(false)
        .resizable(true)
        .default_size([920.0, 580.0])
        .min_width(780.0)
        .show(ctx, |ui| {
            if console.boards.is_empty() {
                ui.label(RichText::new("正在加载二维码牌配置…").color(TEXT_MUTED));
                return;
            }
            let sim_time = live.map(|s| s.sim_time_s).unwrap_or(0.0);
            let round_idx = live.map(|s| s.round_index).unwrap_or(0);
            let avail_h = (ui.available_height() - 48.0).max(360.0);

            ui.horizontal_top(|ui| {
                ui.spacing_mut().item_spacing.x = 0.0;

                // LEFT RAIL: board list (220px)
                ui.allocate_ui_with_layout(Vec2::new(220.0, avail_h), Layout::top_down(Align::LEFT), |ui| {
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new(format!("赛道二维码牌 ({}/{MAX_BOARDS})", console.boards.len()))
                                .size(11.5)
                                .strong()
                                .color(TEXT_SECONDARY),
                        );
                        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                            let can_add = console.boards.len() < MAX_BOARDS;
                            if ui.add_enabled(can_add, ghost_button("+ 新增")).clicked() {
                                console.add_board();
                            }
                        });
                    });
                    hairline(ui);

                    let list_h = (avail_h - 68.0).max(160.0);
                    egui::ScrollArea::vertical().id_salt("qr-left-scroll").max_height(list_h).show(ui, |ui| {
                        let mut select_idx = None;
                        for (bi, b) in console.boards.iter_mut().enumerate() {
                            let is_sel = bi == console.sel_board;
                            let live_b = live.and_then(|s| s.boards.iter().find(|lb| lb.id == b.id));
                            let row_h = 54.0;
                            let row_w = ui.available_width();
                            let (row_rect, _) = ui.allocate_exact_size(Vec2::new(row_w, row_h), Sense::hover());

                            if is_sel {
                                ui.painter().rect_filled(row_rect, CornerRadius::same(4), BG_ELEVATED);
                                let bar = Rect::from_min_size(
                                    Pos2::new(row_rect.left(), row_rect.top() + 8.0),
                                    Vec2::new(2.0, row_h - 16.0),
                                );
                                ui.painter().rect_filled(bar, 1.0, ACCENT);
                            } else if ui.rect_contains_pointer(row_rect) {
                                ui.painter().rect_filled(row_rect, CornerRadius::same(4), Color32::from_rgba_unmultiplied(255, 255, 255, 6));
                            }

                            let click_rect = Rect::from_min_max(row_rect.min, Pos2::new(row_rect.right() - 40.0, row_rect.max.y));
                            if ui.interact(click_rect, egui::Id::new(("qr-board-sel", bi)), Sense::click()).clicked() {
                                select_idx = Some(bi);
                            }

                            let mut row_ui = ui.new_child(
                                egui::UiBuilder::new()
                                    .max_rect(row_rect.shrink2(Vec2::new(8.0, 6.0)))
                                    .layout(Layout::left_to_right(Align::Center)),
                            );
                            if let Some(lb) = live_b {
                                if lb.active_matrix.len() >= 21 {
                                    draw_hint_matrix(&mut row_ui, &lb.active_matrix, 32.0);
                                }
                            } else {
                                let preview = b.entries.first().map(|e| {
                                    plan_to_matrix(e.parse_board_id().unwrap_or(0), &e.park_mode, &e.steps)
                                });
                                if let Some(m) = preview {
                                    draw_hint_matrix(&mut row_ui, &m, 32.0);
                                }
                            }
                            row_ui.add_space(2.0);
                            row_ui.vertical(|ui| {
                                ui.spacing_mut().item_spacing.y = 2.0;
                                ui.horizontal(|ui| {
                                    ui.spacing_mut().item_spacing.x = 4.0;
                                    ui.add(
                                        egui::Label::new(
                                            RichText::new(&b.name)
                                                .size(12.0)
                                                .color(if b.enabled { TEXT_PRIMARY } else { TEXT_MUTED }),
                                        )
                                        .truncate(),
                                    );
                                    if b.primary {
                                        ui.label(RichText::new("主").size(10.0).color(TEXT_MUTED));
                                    }
                                });
                                let mode_txt = match b.schedule_mode.as_str() {
                                    "timeline" => "时间轴",
                                    "round_robin" => "轮播",
                                    _ => "固定",
                                };
                                let id_hex = live_b
                                    .map(|lb| format!("0x{:02X}", lb.active_plan.board_id & 0xFF))
                                    .or_else(|| b.entries.first().map(|e| e.board_id_text.clone()))
                                    .unwrap_or_else(|| "--".into());
                                ui.label(
                                    RichText::new(format!("{mode_txt} · {} 条 · {id_hex}", b.entries.len()))
                                        .font(FontId::new(10.0, FontFamily::Monospace))
                                        .color(TEXT_MUTED),
                                );
                            });

                            let toggle_rect = Rect::from_center_size(
                                Pos2::new(row_rect.right() - 20.0, row_rect.center().y),
                                Vec2::new(30.0, 18.0),
                            );
                            let mut t_ui = ui.new_child(
                                egui::UiBuilder::new()
                                    .max_rect(toggle_rect)
                                    .layout(Layout::centered_and_justified(egui::Direction::LeftToRight)),
                            );
                            if toggle_switch(&mut t_ui, &mut b.enabled).changed() {
                                console.dirty = true;
                            }

                            ui.add_space(2.0);
                        }
                        if let Some(bi) = select_idx {
                            console.sel_board = bi;
                            console.sel_entry = 0;
                        }
                    });

                    ui.with_layout(Layout::bottom_up(Align::LEFT), |ui| {
                        if ui.add(ghost_button("恢复默认单主牌")).clicked() {
                            action = QrConsoleAction::ResetDefaults;
                        }
                    });
                });

                // Vertical hairline divider
                let (vsep, _) = ui.allocate_exact_size(Vec2::new(17.0, avail_h), Sense::hover());
                ui.painter().line_segment(
                    [Pos2::new(vsep.center().x, vsep.top()), Pos2::new(vsep.center().x, vsep.bottom())],
                    Stroke::new(1.0_f32, BORDER_SUBTLE),
                );

                // RIGHT PANE: clean tabbed detail view
                let right_w = ui.available_width().max(480.0);
                ui.allocate_ui_with_layout(Vec2::new(right_w, avail_h), Layout::top_down(Align::LEFT), |ui| {
                    let b_count = console.boards.len();
                    let sel_b = console.sel_board.min(b_count - 1);
                    let mut remove_board = false;
                    let mut make_primary = false;

                    // Top inline board header
                    ui.horizontal(|ui| {
                        let b = &mut console.boards[sel_b];
                        if ui.add(egui::TextEdit::singleline(&mut b.name).desired_width(180.0)).changed() {
                            console.dirty = true;
                        }
                        if !b.primary && ui.add(ghost_button("设为主牌")).clicked() {
                            make_primary = true;
                        }
                        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                            if b_count > 1 && ui.add(danger_button("删除此牌")).clicked() {
                                remove_board = true;
                            }
                        });
                    });

                    if make_primary {
                        for (i, b) in console.boards.iter_mut().enumerate() {
                            b.primary = i == sel_b;
                            if i == sel_b {
                                b.enabled = true;
                            }
                        }
                        console.dirty = true;
                    }
                    if remove_board && console.boards.len() > 1 {
                        console.boards.remove(sel_b);
                        if !console.boards.iter().any(|b| b.primary) {
                            console.boards[0].primary = true;
                        }
                        console.sel_board = sel_b.min(console.boards.len() - 1);
                        console.sel_entry = 0;
                        console.dirty = true;
                        return;
                    }

                    ui.add_space(6.0);
                    ui.horizontal(|ui| {
                        if underline_tab(ui, console.tab == QrRightTab::Schedule, "排程与步骤").clicked() {
                            console.tab = QrRightTab::Schedule;
                        }
                        if underline_tab(ui, console.tab == QrRightTab::Placement, "牌位坐标").clicked() {
                            console.tab = QrRightTab::Placement;
                        }
                        if underline_tab(ui, console.tab == QrRightTab::LiveWall, "实时总览").clicked() {
                            console.tab = QrRightTab::LiveWall;
                        }
                    });
                    let (tab_line, _) = ui.allocate_exact_size(Vec2::new(ui.available_width(), 1.0), Sense::hover());
                    ui.painter().rect_filled(tab_line, 0.0, BORDER_SUBTLE);
                    ui.add_space(10.0);

                    let body_h = (ui.available_height()).max(260.0);
                    egui::ScrollArea::vertical().id_salt("qr-right-scroll").max_height(body_h).show(ui, |ui| {
                        match console.tab {
                            QrRightTab::Schedule => {
                                show_schedule_tab(ui, console, live, sel_b, sim_time, round_idx, &mut action);
                            }
                            QrRightTab::Placement => {
                                show_placement_tab(ui, console, sel_b);
                            }
                            QrRightTab::LiveWall => {
                                show_live_wall_tab(ui, console, live);
                            }
                        }
                    });
                });
            });

            if let Some(err) = &console.error {
                ui.add_space(4.0);
                ui.label(RichText::new(err).small().color(DANGER));
            }
            hairline(ui);
            ui.horizontal(|ui| {
                if console.dirty {
                    status_dot(ui, WARN, "未保存更改", WARN);
                } else {
                    status_dot(ui, OK, "已同步", TEXT_MUTED);
                }
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if ui.add(primary_button("应用并同步 3D")).clicked() {
                        match console.build_request() {
                            Ok(req) => action = QrConsoleAction::Save(req),
                            Err(e) => console.error = Some(e),
                        }
                    }
                    if ui.button("关闭").clicked() {
                        close_clicked = true;
                    }
                    if ui.add_enabled(console.dirty, ghost_button("放弃修改")).clicked() {
                        if let Some(st) = live {
                            console.sync_from_state(st, true);
                        }
                    }
                });
            });
        });

    console.open = open && !close_clicked;
    action
}

fn show_schedule_tab(
    ui: &mut egui::Ui,
    console: &mut QrConsole,
    live: Option<&QrBoardsState>,
    sel_b: usize,
    sim_time: f64,
    round_idx: u32,
    action: &mut QrConsoleAction,
) {
    let b = &mut console.boards[sel_b];

    // Single-row scheduling strip
    ui.horizontal(|ui| {
        ui.label(RichText::new("调度").size(11.5).color(TEXT_SECONDARY));
        for (mode, label) in [
            ("fixed", "固定单码"),
            ("timeline", "时间轴切换"),
            ("round_robin", "按轮次轮播"),
        ] {
            if ui.selectable_value(&mut b.schedule_mode, mode.into(), label).changed() {
                console.dirty = true;
            }
        }
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            if b.schedule_mode == "timeline" {
                if toggle_switch(ui, &mut b.loop_timeline).changed() {
                    console.dirty = true;
                }
                ui.label(RichText::new("循环").size(11.0).color(TEXT_SECONDARY));
            } else if b.schedule_mode == "round_robin" {
                ui.label(
                    RichText::new(format!("第 {round_idx} 轮"))
                        .font(FontId::new(11.0, FontFamily::Monospace))
                        .color(TEXT_MUTED),
                );
            }
        });
    });

    if b.schedule_mode == "timeline" && b.entries.len() > 1 {
        ui.add_space(6.0);
        draw_timeline_bar(ui, &b.entries, b.loop_timeline, sim_time);
    }

    ui.add_space(10.0);
    ui.horizontal(|ui| {
        ui.label(
            RichText::new(format!("排程条目 ({}/{MAX_ENTRIES})", b.entries.len()))
                .size(11.5)
                .strong()
                .color(TEXT_SECONDARY),
        );
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            if b.entries.len() < MAX_ENTRIES && ui.add(ghost_button("+ 新增条目")).clicked() {
                let rid = uuid::Uuid::new_v4().as_bytes()[0] as u32;
                b.entries.push(DraftEntry::from_plan(
                    "新时序条目",
                    8.0,
                    rid,
                    "forward",
                    vec![
                        TaskStepDef { action: "wait".into(), target: String::new(), duration_s: 1.0 },
                        TaskStepDef { action: "final_bay".into(), target: "4".into(), duration_s: 0.0 },
                    ],
                ));
                console.sel_entry = b.entries.len() - 1;
                console.dirty = true;
            }
        });
    });
    ui.add_space(2.0);

    let live_active_idx = live
        .and_then(|s| s.boards.iter().find(|lb| lb.id == b.id))
        .map(|lb| lb.active_index);
    let mut move_op: Option<(usize, isize)> = None;
    let mut del_entry: Option<usize> = None;
    let mut dup_entry: Option<usize> = None;
    let elen = b.entries.len();

    for (ei, entry) in b.entries.iter_mut().enumerate() {
        let is_edit = ei == console.sel_entry;
        let is_live = live_active_idx == Some(ei);
        let row_h = 30.0;
        let (row_rect, _) = ui.allocate_exact_size(Vec2::new(ui.available_width(), row_h), Sense::hover());

        if is_edit {
            ui.painter().rect_filled(row_rect, CornerRadius::same(3), BG_ELEVATED);
            let bar = Rect::from_min_size(
                Pos2::new(row_rect.left(), row_rect.top() + 5.0),
                Vec2::new(2.0, row_h - 10.0),
            );
            ui.painter().rect_filled(bar, 1.0, ACCENT);
        } else if ui.rect_contains_pointer(row_rect) {
            ui.painter().rect_filled(row_rect, CornerRadius::same(3), BG_HOVER);
        }

        let mut r_ui = ui.new_child(
            egui::UiBuilder::new()
                .max_rect(row_rect.shrink2(Vec2::new(8.0, 2.0)))
                .layout(Layout::left_to_right(Align::Center)),
        );
        r_ui.spacing_mut().item_spacing.x = 6.0;
        if r_ui
            .add(
                egui::Label::new(
                    RichText::new(format!("#{}", ei + 1))
                        .font(FontId::new(11.0, FontFamily::Monospace))
                        .color(if is_edit { ACCENT } else { TEXT_MUTED }),
                )
                .sense(Sense::click()),
            )
            .clicked()
        {
            console.sel_entry = ei;
        }
        if is_live {
            let (dr, _) = r_ui.allocate_exact_size(Vec2::new(8.0, 12.0), Sense::hover());
            r_ui.painter().circle_filled(dr.center(), 3.0, OK);
        }
        let mode_tag = if entry.park_mode == "reverse" { "REV" } else { "FWD" };
        if r_ui
            .add(
                egui::Label::new(
                    RichText::new(format!("{} · {mode_tag}", entry.board_id_text))
                        .font(FontId::new(10.5, FontFamily::Monospace))
                        .color(TEXT_SECONDARY),
                )
                .sense(Sense::click()),
            )
            .clicked()
        {
            console.sel_entry = ei;
        }
        if r_ui
            .add(
                egui::Label::new(RichText::new(&entry.label).size(11.5).color(TEXT_PRIMARY))
                    .truncate()
                    .sense(Sense::click()),
            )
            .clicked()
        {
            console.sel_entry = ei;
        }

        r_ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            ui.spacing_mut().item_spacing.x = 2.0;
            if elen > 1 && ui.add(ghost_button("×")).clicked() {
                del_entry = Some(ei);
            }
            if elen < MAX_ENTRIES && ui.add(ghost_button("复制")).clicked() {
                dup_entry = Some(ei);
            }
            if ei + 1 < elen && ui.add(ghost_button("↓")).clicked() {
                move_op = Some((ei, 1));
            }
            if ei > 0 && ui.add(ghost_button("↑")).clicked() {
                move_op = Some((ei, -1));
            }
            if !console.dirty && ui.add(ghost_button("下发")).on_hover_text("立即切换到此二维码").clicked() {
                *action = QrConsoleAction::Activate {
                    board_id: b.id.clone(),
                    entry_index: ei,
                };
            }
            if b.schedule_mode == "timeline" {
                if ui
                    .add(egui::DragValue::new(&mut entry.duration_s).range(1.0..=120.0).speed(0.5).suffix("s"))
                    .changed()
                {
                    console.dirty = true;
                }
            }
        });

        // Subtle row separator
        let sep = Rect::from_min_max(
            Pos2::new(row_rect.left(), row_rect.bottom()),
            Pos2::new(row_rect.right(), row_rect.bottom() + 1.0),
        );
        ui.painter().rect_filled(sep, 0.0, BORDER_SUBTLE);
    }

    if let Some((i, d)) = move_op {
        let t = (i as isize + d) as usize;
        b.entries.swap(i, t);
        console.sel_entry = t;
        console.dirty = true;
    }
    if let Some(i) = dup_entry {
        let mut cloned = b.entries[i].clone();
        cloned.board_id_text = format!("0x{:02X}", uuid::Uuid::new_v4().as_bytes()[0]);
        b.entries.insert(i + 1, cloned);
        console.sel_entry = i + 1;
        console.dirty = true;
    }
    if let Some(i) = del_entry {
        b.entries.remove(i);
        console.sel_entry = console.sel_entry.min(b.entries.len() - 1);
        b.active_index = b.active_index.min(b.entries.len() - 1);
        console.dirty = true;
    }

    hairline(ui);

    // Bottom 2-column area: Left entry editor | Right 184px live QR preview
    let ei = console.sel_entry.min(b.entries.len() - 1);
    let total_w = ui.available_width();
    let preview_w = 184.0_f32;
    let gap = 16.0_f32;
    let editor_w = (total_w - preview_w - gap).max(260.0);

    ui.horizontal_top(|ui| {
        ui.spacing_mut().item_spacing.x = 0.0;

        // Left: Selected entry step builder
        ui.allocate_ui_with_layout(Vec2::new(editor_w, 240.0), Layout::top_down(Align::LEFT), |ui| {
            let entry = &mut b.entries[ei];
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(format!("编辑条目 #{}", ei + 1))
                        .size(11.5)
                        .strong()
                        .color(TEXT_SECONDARY),
                );
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    ui.menu_button(RichText::new("模板 ▾").size(11.5).color(TEXT_SECONDARY), |ui| {
                        if ui.button("等待 1s + 正向 4 号位").clicked() {
                            entry.park_mode = "forward".into();
                            entry.steps = vec![
                                TaskStepDef { action: "wait".into(), target: String::new(), duration_s: 1.0 },
                                TaskStepDef { action: "final_bay".into(), target: "4".into(), duration_s: 0.0 },
                            ];
                            console.dirty = true;
                            ui.close_menu();
                        }
                        if ui.button("等待 1s + B 侧停 + 2 号位").clicked() {
                            entry.park_mode = "forward".into();
                            entry.steps = vec![
                                TaskStepDef { action: "wait".into(), target: String::new(), duration_s: 1.0 },
                                TaskStepDef { action: "side_stop".into(), target: "B".into(), duration_s: SIDE_STOP_DURATION },
                                TaskStepDef { action: "final_bay".into(), target: "2".into(), duration_s: 0.0 },
                            ];
                            console.dirty = true;
                            ui.close_menu();
                        }
                        if ui.button("等待 0.5s + A 侧停 + 倒车 1 号位").clicked() {
                            entry.park_mode = "reverse".into();
                            entry.steps = vec![
                                TaskStepDef { action: "wait".into(), target: String::new(), duration_s: 0.5 },
                                TaskStepDef { action: "side_stop".into(), target: "A".into(), duration_s: SIDE_STOP_DURATION },
                                TaskStepDef { action: "final_bay".into(), target: "1".into(), duration_s: 0.0 },
                            ];
                            console.dirty = true;
                            ui.close_menu();
                        }
                        if ui.button("直入 3 号位").clicked() {
                            entry.park_mode = "forward".into();
                            entry.steps = vec![TaskStepDef { action: "final_bay".into(), target: "3".into(), duration_s: 0.0 }];
                            console.dirty = true;
                            ui.close_menu();
                        }
                    });
                });
            });
            ui.add_space(4.0);
            ui.horizontal(|ui| {
                ui.label(RichText::new("标签").size(11.5).color(TEXT_SECONDARY));
                if ui.add(egui::TextEdit::singleline(&mut entry.label).desired_width(148.0)).changed() {
                    console.dirty = true;
                }
                ui.label(RichText::new("ID").size(11.5).color(TEXT_SECONDARY));
                if ui.add(egui::TextEdit::singleline(&mut entry.board_id_text).desired_width(58.0)).changed() {
                    console.dirty = true;
                }
                if ui.add(ghost_button("随机")).clicked() {
                    entry.board_id_text = format!("0x{:02X}", uuid::Uuid::new_v4().as_bytes()[0]);
                    console.dirty = true;
                }
            });
            ui.horizontal(|ui| {
                ui.label(RichText::new("入库").size(11.5).color(TEXT_SECONDARY));
                if ui.selectable_value(&mut entry.park_mode, "forward".into(), "正向").changed() {
                    console.dirty = true;
                }
                if ui.selectable_value(&mut entry.park_mode, "reverse".into(), "倒车").changed() {
                    console.dirty = true;
                }
            });
            ui.add_space(4.0);

            let mut smove: Option<(usize, isize)> = None;
            let mut sdel: Option<usize> = None;
            let slen = entry.steps.len();
            for (si, step) in entry.steps.iter_mut().enumerate() {
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new(format!("{:02}", si + 1))
                            .font(FontId::new(10.5, FontFamily::Monospace))
                            .color(TEXT_MUTED),
                    );
                    let prev_act = step.action.clone();
                    egui::ComboBox::from_id_salt(format!("qr-sact-{sel_b}-{ei}-{si}"))
                        .width(92.0)
                        .selected_text(match step.action.as_str() {
                            "wait" => "停止框等待",
                            "side_stop" => "侧车位驻停",
                            _ => "最终入库",
                        })
                        .show_ui(ui, |ui| {
                            ui.selectable_value(&mut step.action, "wait".into(), "停止框等待");
                            ui.selectable_value(&mut step.action, "side_stop".into(), "侧车位驻停");
                            ui.selectable_value(&mut step.action, "final_bay".into(), "最终入库");
                        });
                    if step.action != prev_act {
                        match step.action.as_str() {
                            "wait" => { step.target.clear(); step.duration_s = 1.0; }
                            "side_stop" => { step.target = "B".into(); step.duration_s = SIDE_STOP_DURATION; }
                            _ => { step.target = "4".into(); step.duration_s = 0.0; }
                        }
                        console.dirty = true;
                    }
                    match step.action.as_str() {
                        "wait" => {
                            egui::ComboBox::from_id_salt(format!("qr-sdur-{sel_b}-{ei}-{si}"))
                                .width(58.0)
                                .selected_text(format!("{:.1}s", step.duration_s))
                                .show_ui(ui, |ui| {
                                    for d in WAIT_DURATIONS {
                                        if ui.selectable_value(&mut step.duration_s, d, format!("{d:.1}s")).changed() {
                                            console.dirty = true;
                                        }
                                    }
                                });
                        }
                        "side_stop" => {
                            egui::ComboBox::from_id_salt(format!("qr-sside-{sel_b}-{ei}-{si}"))
                                .width(58.0)
                                .selected_text(format!("{} 位", step.target.to_uppercase()))
                                .show_ui(ui, |ui| {
                                    if ui.selectable_value(&mut step.target, "A".into(), "A 位").changed() {
                                        console.dirty = true;
                                    }
                                    if ui.selectable_value(&mut step.target, "B".into(), "B 位").changed() {
                                        console.dirty = true;
                                    }
                                });
                        }
                        _ => {
                            egui::ComboBox::from_id_salt(format!("qr-sbay-{sel_b}-{ei}-{si}"))
                                .width(58.0)
                                .selected_text(format!("{} 号", step.target))
                                .show_ui(ui, |ui| {
                                    for bay in BAY_LABELS {
                                        if ui.selectable_value(&mut step.target, bay.into(), format!("{bay} 号")).changed() {
                                            console.dirty = true;
                                        }
                                    }
                                });
                        }
                    }
                    if si > 0 && ui.add(ghost_button("↑")).clicked() { smove = Some((si, -1)); }
                    if si + 1 < slen && ui.add(ghost_button("↓")).clicked() { smove = Some((si, 1)); }
                    if slen > 1 && ui.add(ghost_button("×")).clicked() { sdel = Some(si); }
                });
            }
            if let Some((i, d)) = smove {
                entry.steps.swap(i, (i as isize + d) as usize);
                console.dirty = true;
            }
            if let Some(i) = sdel {
                entry.steps.remove(i);
                console.dirty = true;
            }
            ui.add_space(4.0);
            let can_add_step = entry.steps.len() < 6;
            ui.horizontal(|ui| {
                if ui.add_enabled(can_add_step, ghost_button("+ 等待")).clicked() {
                    entry.steps.push(TaskStepDef { action: "wait".into(), target: String::new(), duration_s: 1.0 });
                    console.dirty = true;
                }
                if ui.add_enabled(can_add_step, ghost_button("+ 侧停")).clicked() {
                    entry.steps.push(TaskStepDef { action: "side_stop".into(), target: "B".into(), duration_s: SIDE_STOP_DURATION });
                    console.dirty = true;
                }
                if ui.add_enabled(can_add_step, ghost_button("+ 入库")).clicked() {
                    entry.steps.push(TaskStepDef { action: "final_bay".into(), target: "4".into(), duration_s: 0.0 });
                    console.dirty = true;
                }
            });
            let pid = entry.parse_board_id();
            let rep = validate_steps(pid.as_ref().copied().unwrap_or(0), &entry.park_mode, &entry.steps);
            if let Err(e) = pid {
                ui.label(RichText::new(e).small().color(DANGER));
            }
            for e in &rep.errors {
                ui.label(RichText::new(format!("错误：{e}")).small().color(DANGER));
            }
            for w in &rep.warnings {
                ui.label(RichText::new(format!("提示：{w}")).small().color(WARN));
            }
        });

        ui.add_space(gap);

        // Right: Live QR preview (184px)
        ui.allocate_ui_with_layout(Vec2::new(preview_w, 240.0), Layout::top_down(Align::LEFT), |ui| {
            let entry = &b.entries[ei];
            let bid = entry.parse_board_id().unwrap_or(0);
            let matrix = plan_to_matrix(bid, &entry.park_mode, &entry.steps);
            let raw = payload_bytes(bid, &entry.park_mode, &entry.steps);
            let hex = format_hex(&raw);

            ui.vertical_centered(|ui| {
                draw_hint_matrix(ui, &matrix, 132.0);
                ui.add_space(6.0);
                ui.label(RichText::new(describe_steps(&entry.park_mode, &entry.steps)).size(11.0).color(TEXT_PRIMARY));
            });
            ui.add_space(6.0);
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(format!("{}B · CRC 0x{:02X}", raw.len(), raw.last().copied().unwrap_or(0)))
                        .font(FontId::new(10.0, FontFamily::Monospace))
                        .color(TEXT_MUTED),
                );
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if ui.add(ghost_button("复制帧")).clicked() {
                        ui.ctx().copy_text(hex.clone());
                    }
                });
            });
            ui.label(RichText::new(&hex).font(FontId::new(10.0, FontFamily::Monospace)).color(TEXT_MUTED));
        });
    });
}

fn show_placement_tab(ui: &mut egui::Ui, console: &mut QrConsole, sel_b: usize) {
    let mut snapshot_positions: Vec<(usize, String, f64, f64, f64, bool)> = console
        .boards
        .iter()
        .enumerate()
        .map(|(i, bd)| (i, bd.name.clone(), bd.x_m, bd.y_m, bd.yaw_rad, bd.enabled))
        .collect();

    let b = &mut console.boards[sel_b];
    flat_section(ui, "坐标与朝向");
    egui::Grid::new("qr-placement-grid").num_columns(2).spacing([14.0, 8.0]).show(ui, |ui| {
        ui.label(RichText::new("X (m)").font(FontId::new(11.5, FontFamily::Monospace)).color(TEXT_SECONDARY));
        if ui.add(egui::Slider::new(&mut b.x_m, 0.0..=3.20).step_by(0.01)).changed() {
            console.dirty = true;
        }
        ui.end_row();

        ui.label(RichText::new("Y (m)").font(FontId::new(11.5, FontFamily::Monospace)).color(TEXT_SECONDARY));
        if ui.add(egui::Slider::new(&mut b.y_m, 0.0..=2.40).step_by(0.01)).changed() {
            console.dirty = true;
        }
        ui.end_row();

        ui.label(RichText::new("Yaw (°)").font(FontId::new(11.5, FontFamily::Monospace)).color(TEXT_SECONDARY));
        let mut yaw_deg = b.yaw_rad.to_degrees();
        if ui.add(egui::Slider::new(&mut yaw_deg, -180.0..=180.0).step_by(1.0)).changed() {
            b.yaw_rad = yaw_deg.to_radians();
            console.dirty = true;
        }
        ui.end_row();
    });

    ui.add_space(6.0);
    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new("快捷位置").size(11.0).color(TEXT_MUTED));
        for (_, label, x, y, yaw) in PRESET_SLOTS {
            if ui.button(label).clicked() {
                b.x_m = x;
                b.y_m = y;
                b.yaw_rad = yaw;
                console.dirty = true;
            }
        }
    });

    // Keep minimap synced with any slider/button edits this frame.
    if let Some(entry) = snapshot_positions.iter_mut().find(|(i, ..)| *i == sel_b) {
        entry.2 = b.x_m;
        entry.3 = b.y_m;
        entry.4 = b.yaw_rad;
    }

    hairline(ui);
    flat_section(ui, "赛道俯视分布 (3.2m × 2.4m)");
    draw_arena_minimap(ui, &snapshot_positions, sel_b);
}

fn show_live_wall_tab(ui: &mut egui::Ui, console: &QrConsole, live: Option<&QrBoardsState>) {
    let Some(st) = live else {
        ui.label(RichText::new("等待后端返回实时二维码状态…").color(TEXT_MUTED));
        return;
    };
    for pair in st.boards.chunks(2) {
        ui.columns(2, |cols| {
            for (ci, lb) in pair.iter().enumerate() {
                let ui = &mut cols[ci];
                ui.vertical_centered(|ui| {
                    if lb.active_matrix.len() >= 21 {
                        draw_hint_matrix(ui, &lb.active_matrix, 104.0);
                    }
                    ui.add_space(6.0);
                    let display_name = console
                        .boards
                        .iter()
                        .find(|b| b.id == lb.id)
                        .map(|b| b.name.as_str())
                        .unwrap_or(&lb.name);
                    ui.label(RichText::new(display_name).size(12.0).color(if lb.enabled { TEXT_PRIMARY } else { TEXT_MUTED }));
                    ui.label(
                        RichText::new(format!("0x{:02X}", lb.active_plan.board_id & 0xFF))
                            .font(FontId::new(10.5, FontFamily::Monospace))
                            .color(TEXT_SECONDARY),
                    );
                    if let Some(left) = lb.next_switch_in_s {
                        ui.label(
                            RichText::new(format!("下次切换 {left:.1}s"))
                                .font(FontId::new(10.0, FontFamily::Monospace))
                                .color(ACCENT),
                        );
                    } else {
                        ui.label(
                            RichText::new(if lb.enabled { "已启用" } else { "已禁用" })
                                .font(FontId::new(10.0, FontFamily::Monospace))
                                .color(if lb.enabled { OK } else { TEXT_MUTED }),
                        );
                    }
                });
            }
        });
        ui.add_space(16.0);
    }
}

fn draw_arena_minimap(ui: &mut egui::Ui, boards: &[(usize, String, f64, f64, f64, bool)], sel_idx: usize) {
    let arena_w = 3.2_f32;
    let arena_h = 2.4_f32;
    let map_w = ui.available_width().clamp(260.0, 440.0);
    let map_h = map_w * (arena_h / arena_w);
    let (rect, _) = ui.allocate_exact_size(Vec2::new(map_w, map_h), Sense::hover());
    let p = ui.painter_at(rect);

    p.rect_filled(rect, 4.0, BG_VOID);
    p.rect_stroke(rect, 4.0, Stroke::new(1.0_f32, BORDER_STRONG), egui::StrokeKind::Inside);

    // Subtle meter gridlines
    for gx in [0.8_f32, 1.6, 2.4] {
        let x = rect.left() + (gx / arena_w) * rect.width();
        p.line_segment([Pos2::new(x, rect.top()), Pos2::new(x, rect.bottom())], Stroke::new(1.0_f32, BORDER_SUBTLE));
    }
    for gy in [0.8_f32, 1.6] {
        let y = rect.bottom() - (gy / arena_h) * rect.height();
        p.line_segment([Pos2::new(rect.left(), y), Pos2::new(rect.right(), y)], Stroke::new(1.0_f32, BORDER_SUBTLE));
    }

    // Track perimeter guide
    let inset = rect.shrink2(Vec2::new(rect.width() * 0.08, rect.height() * 0.09));
    p.rect_stroke(inset, 4.0, Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(148, 150, 161, 45)), egui::StrokeKind::Inside);

    for (idx, name, x_m, y_m, yaw_rad, enabled) in boards {
        let px = rect.left() + ((*x_m as f32).clamp(0.0, arena_w) / arena_w) * rect.width();
        let py = rect.bottom() - ((*y_m as f32).clamp(0.0, arena_h) / arena_h) * rect.height();
        let center = Pos2::new(px, py);
        let is_sel = *idx == sel_idx;
        let col = if is_sel {
            ACCENT
        } else if *enabled {
            TEXT_SECONDARY
        } else {
            TEXT_MUTED
        };
        let yaw = *yaw_rad as f32;
        let dir = Vec2::new(yaw.cos(), -yaw.sin());
        let tip = center + dir * if is_sel { 18.0 } else { 13.0 };
        p.line_segment([center, tip], Stroke::new(if is_sel { 2.0_f32 } else { 1.4_f32 }, col));
        p.circle_filled(center, if is_sel { 5.5 } else { 4.2 }, col);
        p.text(
            center + Vec2::new(8.0, -10.0),
            Align2::LEFT_BOTTOM,
            name,
            FontId::new(10.0, FontFamily::Proportional),
            col,
        );
    }
}

fn draw_timeline_bar(ui: &mut egui::Ui, entries: &[DraftEntry], loop_tl: bool, sim_time_s: f64) {
    let total: f64 = entries.iter().map(|e| e.duration_s.max(1.0)).sum();
    if total <= 0.1 {
        return;
    }
    let w = ui.available_width().max(120.0);
    let (rect, _) = ui.allocate_exact_size(Vec2::new(w, 22.0), Sense::hover());
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 3.0, BG_VOID);
    let tones = [
        Color32::from_rgb(38, 42, 52),
        Color32::from_rgb(48, 52, 64),
        Color32::from_rgb(34, 46, 54),
        Color32::from_rgb(54, 49, 44),
    ];
    let mut x = rect.left();
    for (i, e) in entries.iter().enumerate() {
        let seg_w = ((e.duration_s.max(1.0) / total) as f32) * rect.width();
        let seg = Rect::from_min_max(Pos2::new(x, rect.top()), Pos2::new((x + seg_w).min(rect.right()), rect.bottom()));
        p.rect_filled(seg.shrink(1.0), 2.0, tones[i % tones.len()]);
        p.text(
            seg.center(),
            Align2::CENTER_CENTER,
            format!("#{} {:.0}s", i + 1, e.duration_s),
            FontId::new(9.5, FontFamily::Monospace),
            TEXT_PRIMARY,
        );
        x += seg_w;
    }
    let t = if loop_tl { sim_time_s.max(0.0) % total } else { sim_time_s.clamp(0.0, total) };
    let px = rect.left() + ((t / total) as f32) * rect.width();
    p.line_segment([Pos2::new(px, rect.top() - 1.0), Pos2::new(px, rect.bottom() + 1.0)], Stroke::new(2.0_f32, ACCENT));
}
