//! Custom FRS-1 timing task editor dialog styled with the OpenCode design system.

use eframe::egui::{self, CornerRadius, FontFamily, FontId, Margin, RichText, Stroke};

use crate::frs1::{
    describe_steps, format_hex, payload_bytes, plan_to_matrix, validate_steps, BAY_LABELS,
    SIDE_STOP_DURATION, WAIT_DURATIONS,
};
use crate::types::{TaskCurrent, TaskCustomRequest, TaskStepDef, TaskStepInput};
use crate::ui::theme::{
    flat_section, ghost_button, hairline, primary_button, BG_VOID, BORDER_SUBTLE, DANGER,
    TEXT_MUTED, TEXT_PRIMARY, TEXT_SECONDARY, WARN,
};
use crate::widgets::draw_hint_matrix;

pub struct TaskEditor {
    pub save_name: String,
    pub board_id_text: String,
    pub park_mode: String,
    pub steps: Vec<TaskStepDef>,
    pub error: Option<String>,
}

impl TaskEditor {
    pub fn from_current(current: Option<&TaskCurrent>) -> Self {
        if let Some(t) = current {
            let steps = if t.plan.steps.is_empty() {
                vec![
                    TaskStepDef { action: "wait".into(), target: String::new(), duration_s: 1.0 },
                    TaskStepDef { action: "final_bay".into(), target: "4".into(), duration_s: 0.0 },
                ]
            } else {
                t.plan.steps.clone()
            };
            Self {
                save_name: if !t.builtin && t.preset != "custom" { t.preset.clone() } else { String::new() },
                board_id_text: format!("0x{:02X}", t.plan.board_id & 0xFF),
                park_mode: if t.plan.park_mode == "reverse" { "reverse".into() } else { "forward".into() },
                steps,
                error: None,
            }
        } else {
            Self {
                save_name: String::new(),
                board_id_text: "0x70".into(),
                park_mode: "forward".into(),
                steps: vec![
                    TaskStepDef { action: "wait".into(), target: String::new(), duration_s: 1.0 },
                    TaskStepDef { action: "final_bay".into(), target: "4".into(), duration_s: 0.0 },
                ],
                error: None,
            }
        }
    }

    fn apply_template(&mut self, mode: &str, steps: Vec<TaskStepDef>) {
        self.park_mode = mode.into();
        self.steps = steps;
        self.error = None;
    }

    fn parse_board_id(&self) -> Result<u32, String> {
        let s = self.board_id_text.trim();
        let val = if let Some(hex) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
            u32::from_str_radix(hex, 16).map_err(|_| "十六进制 ID 格式错误（示例：0x7A）".to_string())?
        } else {
            s.parse::<u32>().map_err(|_| "ID 须为 0~255 或 0x00~0xFF".to_string())?
        };
        if val > 255 {
            return Err("ID 超出 0~255 范围".into());
        }
        Ok(val)
    }

    fn build_request(&self, save: bool) -> Result<TaskCustomRequest, String> {
        let board_id = self.parse_board_id()?;
        let report = validate_steps(board_id, &self.park_mode, &self.steps);
        if !report.is_ok() {
            return Err(report.errors.join("；"));
        }
        let save_name = if save {
            let trimmed = self.save_name.trim().to_string();
            if trimmed.is_empty() {
                return Err("保存预设时请填写预设名称".into());
            }
            if trimmed == "custom" || trimmed.contains('/') || trimmed.contains('\\') {
                return Err("预设名称不能为 custom 或包含 / \\".into());
            }
            Some(trimmed)
        } else {
            None
        };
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
        Ok(TaskCustomRequest {
            board_id,
            park_mode: self.park_mode.clone(),
            steps,
            save_name,
        })
    }
}

pub enum TaskEditorAction {
    None,
    Close,
    Apply(TaskCustomRequest),
}

pub fn show_task_editor(
    ctx: &egui::Context,
    editor: &mut TaskEditor,
    current: Option<&TaskCurrent>,
) -> TaskEditorAction {
    let mut open = true;
    let mut action = TaskEditorAction::None;

    egui::Window::new("FRS-1 自定义时序任务")
        .open(&mut open)
        .collapsible(false)
        .resizable(true)
        .default_width(720.0)
        .show(ctx, |ui| {
            let parsed_id = editor.parse_board_id();
            let preview_id = parsed_id.as_ref().copied().unwrap_or(0);
            let report = validate_steps(preview_id, &editor.park_mode, &editor.steps);

            // Quick template strip
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new("TEMPLATES").font(FontId::new(10.0, FontFamily::Monospace)).color(TEXT_MUTED));
                if ui.small_button("等待+正向4号").clicked() {
                    editor.apply_template(
                        "forward",
                        vec![
                            TaskStepDef { action: "wait".into(), target: String::new(), duration_s: 1.0 },
                            TaskStepDef { action: "final_bay".into(), target: "4".into(), duration_s: 0.0 },
                        ],
                    );
                }
                if ui.small_button("等待+B侧+2号").clicked() {
                    editor.apply_template(
                        "forward",
                        vec![
                            TaskStepDef { action: "wait".into(), target: String::new(), duration_s: 1.0 },
                            TaskStepDef { action: "side_stop".into(), target: "B".into(), duration_s: SIDE_STOP_DURATION },
                            TaskStepDef { action: "final_bay".into(), target: "2".into(), duration_s: 0.0 },
                        ],
                    );
                }
                if ui.small_button("等待+A侧+倒车1号").clicked() {
                    editor.apply_template(
                        "reverse",
                        vec![
                            TaskStepDef { action: "wait".into(), target: String::new(), duration_s: 0.5 },
                            TaskStepDef { action: "side_stop".into(), target: "A".into(), duration_s: SIDE_STOP_DURATION },
                            TaskStepDef { action: "final_bay".into(), target: "1".into(), duration_s: 0.0 },
                        ],
                    );
                }
                if ui.small_button("直入终库").clicked() {
                    editor.apply_template(
                        "forward",
                        vec![TaskStepDef { action: "final_bay".into(), target: "3".into(), duration_s: 0.0 }],
                    );
                }
            });
            ui.add_space(4.0);

            ui.columns(2, |cols| {
                // Left column: sequence builder
                let ui = &mut cols[0];
                flat_section(ui, "基础配置与步骤序列");
                egui::Grid::new("task-editor-head").num_columns(2).spacing([10.0, 6.0]).show(ui, |ui| {
                    ui.label(RichText::new("预设名称").color(TEXT_SECONDARY));
                    ui.add(egui::TextEdit::singleline(&mut editor.save_name).desired_width(185.0).hint_text("选填，用于保存复用"));
                    ui.end_row();

                    ui.label(RichText::new("提示板 ID").color(TEXT_SECONDARY));
                    ui.horizontal(|ui| {
                        ui.add(egui::TextEdit::singleline(&mut editor.board_id_text).desired_width(92.0).hint_text("0x7A / 122"));
                        if ui.small_button("随机").clicked() {
                            let id = uuid::Uuid::new_v4().as_bytes()[0];
                            editor.board_id_text = format!("0x{id:02X}");
                        }
                    });
                    ui.end_row();

                    ui.label(RichText::new("入库方向").color(TEXT_SECONDARY));
                    ui.horizontal(|ui| {
                        ui.selectable_value(&mut editor.park_mode, "forward".into(), "正向入库");
                        ui.selectable_value(&mut editor.park_mode, "reverse".into(), "倒车入库");
                    });
                    ui.end_row();
                });

                ui.add_space(8.0);
                ui.horizontal(|ui| {
                    ui.label(RichText::new("STEPS").font(FontId::new(10.0, FontFamily::Monospace)).color(TEXT_MUTED));
                    ui.label(RichText::new(format!("有序步骤（{}/6）", editor.steps.len())).size(12.0).strong());
                });
                ui.add_space(3.0);

                let mut move_op: Option<(usize, isize)> = None;
                let mut remove_idx: Option<usize> = None;
                let len = editor.steps.len();

                egui::ScrollArea::vertical().id_salt("task-steps-scroll").max_height(235.0).show(ui, |ui| {
                    for (i, step) in editor.steps.iter_mut().enumerate() {
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new(format!("{:02}", i + 1))
                                    .font(FontId::new(10.5, FontFamily::Monospace))
                                    .color(TEXT_MUTED),
                            );
                            let prev_action = step.action.clone();
                            egui::ComboBox::from_id_salt(format!("step-act-{i}"))
                                .width(96.0)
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
                            if step.action != prev_action {
                                match step.action.as_str() {
                                    "wait" => {
                                        step.target.clear();
                                        step.duration_s = 1.0;
                                    }
                                    "side_stop" => {
                                        step.target = "B".into();
                                        step.duration_s = SIDE_STOP_DURATION;
                                    }
                                    _ => {
                                        step.target = "4".into();
                                        step.duration_s = 0.0;
                                    }
                                }
                            }

                            match step.action.as_str() {
                                "wait" => {
                                    egui::ComboBox::from_id_salt(format!("step-dur-{i}"))
                                        .width(62.0)
                                        .selected_text(format!("{:.1}s", step.duration_s))
                                        .show_ui(ui, |ui| {
                                            for d in WAIT_DURATIONS {
                                                ui.selectable_value(&mut step.duration_s, d, format!("{d:.1}s"));
                                            }
                                        });
                                }
                                "side_stop" => {
                                    egui::ComboBox::from_id_salt(format!("step-side-{i}"))
                                        .width(62.0)
                                        .selected_text(format!("{} 位", step.target.to_uppercase()))
                                        .show_ui(ui, |ui| {
                                            ui.selectable_value(&mut step.target, "A".into(), "A 位");
                                            ui.selectable_value(&mut step.target, "B".into(), "B 位");
                                        });
                                }
                                _ => {
                                    egui::ComboBox::from_id_salt(format!("step-bay-{i}"))
                                        .width(62.0)
                                        .selected_text(format!("{} 号", step.target))
                                        .show_ui(ui, |ui| {
                                            for b in BAY_LABELS {
                                                ui.selectable_value(&mut step.target, b.into(), format!("{b} 号"));
                                            }
                                        });
                                }
                            }

                            if ui.add_enabled(i > 0, ghost_button("↑")).clicked() {
                                move_op = Some((i, -1));
                            }
                            if ui.add_enabled(i + 1 < len, ghost_button("↓")).clicked() {
                                move_op = Some((i, 1));
                            }
                            if ui.add_enabled(len > 1, ghost_button("×")).clicked() {
                                remove_idx = Some(i);
                            }
                        });
                    }
                });

                if let Some((i, delta)) = move_op {
                    let target = (i as isize + delta) as usize;
                    editor.steps.swap(i, target);
                }
                if let Some(i) = remove_idx {
                    editor.steps.remove(i);
                }

                ui.add_space(4.0);
                let can_add = editor.steps.len() < 6;
                ui.horizontal_wrapped(|ui| {
                    if ui.add_enabled(can_add, egui::Button::new("+ 等待").small()).clicked() {
                        editor.steps.push(TaskStepDef { action: "wait".into(), target: String::new(), duration_s: 1.0 });
                    }
                    if ui.add_enabled(can_add, egui::Button::new("+ 侧车位停").small()).clicked() {
                        editor.steps.push(TaskStepDef { action: "side_stop".into(), target: "B".into(), duration_s: SIDE_STOP_DURATION });
                    }
                    if ui.add_enabled(can_add, egui::Button::new("+ 最终入库").small()).clicked() {
                        editor.steps.push(TaskStepDef { action: "final_bay".into(), target: "4".into(), duration_s: 0.0 });
                    }
                });
                if !can_add {
                    ui.label(RichText::new("已达 FRS-1 上限（6 步）").small().color(WARN));
                }

                if let Err(e) = &parsed_id {
                    ui.label(RichText::new(e).small().color(DANGER));
                }
                for e in &report.errors {
                    ui.label(RichText::new(format!("错误：{e}")).small().color(DANGER));
                }
                for w in &report.warnings {
                    ui.label(RichText::new(format!("提示：{w}")).small().color(WARN));
                }
                if let Some(err) = &editor.error {
                    ui.label(RichText::new(err).small().color(DANGER));
                }

                // Right column: live matrix preview & hex frame
                let ui = &mut cols[1];
                flat_section(ui, "提示板与协议帧");
                ui.vertical_centered(|ui| {
                    let matrix = plan_to_matrix(preview_id, &editor.park_mode, &editor.steps);
                    draw_hint_matrix(ui, &matrix, 184.0);
                    ui.add_space(6.0);
                    ui.label(
                        RichText::new(describe_steps(&editor.park_mode, &editor.steps))
                            .size(12.5)
                            .strong()
                            .color(TEXT_PRIMARY),
                    );
                });
                ui.add_space(8.0);
                let raw = payload_bytes(preview_id, &editor.park_mode, &editor.steps);
                let crc = raw.last().copied().unwrap_or(0);
                let hex = format_hex(&raw);
                egui::Frame::NONE
                    .fill(BG_VOID)
                    .stroke(Stroke::new(1.0_f32, BORDER_SUBTLE))
                    .corner_radius(CornerRadius::same(4))
                    .inner_margin(Margin::same(8))
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new(format!("FRS-1 · {}B · CRC8 0x{crc:02X}", raw.len()))
                                    .font(FontId::new(10.0, FontFamily::Monospace))
                                    .color(TEXT_MUTED),
                            );
                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                if ui.small_button("复制帧").clicked() {
                                    ui.ctx().copy_text(hex.clone());
                                }
                            });
                        });
                        ui.label(RichText::new(&hex).font(FontId::new(11.0, FontFamily::Monospace)).color(TEXT_PRIMARY));
                    });
                ui.add_space(4.0);
                ui.label(RichText::new("应用后立即刷新 3D 提示板纹理并重置账本。").small().color(TEXT_MUTED));
            });

            hairline(ui);
            ui.horizontal(|ui| {
                let valid = parsed_id.is_ok() && report.is_ok();
                if ui.add_enabled(valid, primary_button("直接应用")).clicked() {
                    match editor.build_request(false) {
                        Ok(req) => action = TaskEditorAction::Apply(req),
                        Err(e) => editor.error = Some(e),
                    }
                }
                if ui.add_enabled(valid, egui::Button::new("保存为预设并应用")).clicked() {
                    match editor.build_request(true) {
                        Ok(req) => action = TaskEditorAction::Apply(req),
                        Err(e) => editor.error = Some(e),
                    }
                }
                if ui.button("重置为当前").clicked() {
                    *editor = TaskEditor::from_current(current);
                }
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.button("取消").clicked() {
                        action = TaskEditorAction::Close;
                    }
                });
            });
        });

    if !open && matches!(action, TaskEditorAction::None) {
        return TaskEditorAction::Close;
    }
    action
}
