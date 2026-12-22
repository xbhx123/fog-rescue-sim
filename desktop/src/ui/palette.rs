//! OpenCode-style Ctrl+K command palette with fuzzy filtering and keyboard navigation.

use eframe::egui::{self, Align, Align2, Color32, CornerRadius, FontFamily, FontId, Layout, Margin, RichText, Sense, Stroke, Vec2};

use crate::prefs::DrawerTab;
use crate::render::{CameraMode, CameraPreset};
use crate::ui::theme::{
    ACCENT, BG_ELEVATED, BG_SURFACE, BG_VOID, BORDER_STRONG, BORDER_SUBTLE, TEXT_MUTED,
    TEXT_PRIMARY, TEXT_SECONDARY,
};

#[derive(Clone, Debug, PartialEq)]
pub enum PaletteCommand {
    TogglePlay,
    Reset,
    StepOnce(u32),
    SetSpeed(f32),
    SelectAgent(String),
    Teleport(String),
    SetTaskPreset(String),
    OpenTaskEditor,
    OpenQrConsole,
    OpenRefereeReport,
    SetCameraMode(CameraMode),
    ApplyCameraPreset(CameraPreset),
    ResetCamera,
    ToggleFog,
    ClearTrail,
    Snapshot,
    StartProject,
    StopProject,
    OpenNewNode(String),
    OpenSettings,
    ToggleDrawer,
    OpenDrawer(DrawerTab),
    ToggleLogs,
}

#[derive(Clone, Debug)]
pub struct PaletteItem {
    pub cmd: PaletteCommand,
    pub category: &'static str,
    pub title: String,
    pub subtitle: String,
    pub shortcut: &'static str,
}

pub struct CommandPalette {
    pub open: bool,
    pub query: String,
    pub selected: usize,
    pub focus_input: bool,
}

impl Default for CommandPalette {
    fn default() -> Self {
        Self {
            open: false,
            query: String::new(),
            selected: 0,
            focus_input: false,
        }
    }
}

impl CommandPalette {
    pub fn toggle(&mut self) {
        self.open = !self.open;
        if self.open {
            self.query.clear();
            self.selected = 0;
            self.focus_input = true;
        }
    }
}

pub fn filter_items<'a>(items: &'a [PaletteItem], query: &str) -> Vec<&'a PaletteItem> {
    let q = query.trim().to_ascii_lowercase();
    if q.is_empty() {
        return items.iter().collect();
    }
    let tokens: Vec<&str> = q.split_whitespace().collect();
    items
        .iter()
        .filter(|it| {
            let hay = format!("{} {} {}", it.category, it.title, it.subtitle).to_ascii_lowercase();
            tokens.iter().all(|tok| hay.contains(tok))
        })
        .collect()
}

pub fn show_palette(
    ctx: &egui::Context,
    palette: &mut CommandPalette,
    items: &[PaletteItem],
) -> Option<PaletteCommand> {
    if !palette.open {
        return None;
    }

    let mut chosen: Option<PaletteCommand> = None;
    let filtered = filter_items(items, &palette.query);
    if filtered.is_empty() {
        palette.selected = 0;
    } else if palette.selected >= filtered.len() {
        palette.selected = filtered.len() - 1;
    }

    let (esc, up, down, enter) = ctx.input(|i| {
        (
            i.key_pressed(egui::Key::Escape),
            i.key_pressed(egui::Key::ArrowUp),
            i.key_pressed(egui::Key::ArrowDown),
            i.key_pressed(egui::Key::Enter),
        )
    });
    if esc {
        palette.open = false;
        return None;
    }
    if down && !filtered.is_empty() {
        palette.selected = (palette.selected + 1) % filtered.len();
    }
    if up && !filtered.is_empty() {
        palette.selected = if palette.selected == 0 { filtered.len() - 1 } else { palette.selected - 1 };
    }
    if enter && !filtered.is_empty() {
        chosen = Some(filtered[palette.selected].cmd.clone());
        palette.open = false;
        return chosen;
    }

    // Subtle dark scrim behind palette
    let screen = ctx.screen_rect();
    let scrim = ctx.layer_painter(egui::LayerId::new(egui::Order::Middle, egui::Id::new("palette-scrim")));
    scrim.rect_filled(screen, 0.0, Color32::from_black_alpha(135));

    egui::Area::new(egui::Id::new("command-palette"))
        .order(egui::Order::Foreground)
        .anchor(Align2::CENTER_TOP, Vec2::new(0.0, 96.0))
        .show(ctx, |ui| {
            egui::Frame::NONE
                .fill(BG_SURFACE)
                .stroke(Stroke::new(1.0_f32, BORDER_STRONG))
                .corner_radius(CornerRadius::same(6))
                .inner_margin(Margin::same(8))
                .shadow(egui::Shadow {
                    offset: [0, 12],
                    blur: 32,
                    spread: 0,
                    color: Color32::from_black_alpha(160),
                })
                .show(ui, |ui| {
                    ui.set_width(540.0);
                    egui::Frame::NONE
                        .fill(BG_VOID)
                        .stroke(Stroke::new(1.0_f32, BORDER_SUBTLE))
                        .corner_radius(CornerRadius::same(4))
                        .inner_margin(Margin::symmetric(10, 6))
                        .show(ui, |ui| {
                            ui.horizontal(|ui| {
                                ui.label(RichText::new(">").font(FontId::new(13.0, FontFamily::Monospace)).color(ACCENT));
                                let resp = ui.add(
                                    egui::TextEdit::singleline(&mut palette.query)
                                        .desired_width(470.0)
                                        .frame(false)
                                        .hint_text("输入命令、检查点、时序预设或模式…"),
                                );
                                if palette.focus_input {
                                    resp.request_focus();
                                    palette.focus_input = false;
                                }
                                if resp.changed() {
                                    palette.selected = 0;
                                }
                            });
                        });
                    ui.add_space(6.0);
                    egui::ScrollArea::vertical()
                        .id_salt("palette-list")
                        .max_height(340.0)
                        .show(ui, |ui| {
                            if filtered.is_empty() {
                                ui.vertical_centered(|ui| {
                                    ui.add_space(16.0);
                                    ui.label(RichText::new("无匹配命令").color(TEXT_MUTED));
                                    ui.add_space(16.0);
                                });
                                return;
                            }
                            for (idx, item) in filtered.iter().enumerate() {
                                let active = idx == palette.selected;
                                let bg = if active { BG_ELEVATED } else { Color32::TRANSPARENT };
                                let frame_resp = egui::Frame::NONE
                                    .fill(bg)
                                    .stroke(if active { Stroke::new(1.0_f32, BORDER_STRONG) } else { Stroke::NONE })
                                    .corner_radius(CornerRadius::same(4))
                                    .inner_margin(Margin::symmetric(8, 5))
                                    .show(ui, |ui| {
                                        ui.set_min_width(ui.available_width());
                                        ui.horizontal(|ui| {
                                            ui.label(
                                                RichText::new(item.category)
                                                    .font(FontId::new(10.0, FontFamily::Monospace))
                                                    .color(if active { ACCENT } else { TEXT_MUTED }),
                                            );
                                            ui.label(RichText::new(&item.title).size(12.5).color(TEXT_PRIMARY));
                                            if !item.subtitle.is_empty() {
                                                ui.label(RichText::new(&item.subtitle).size(11.0).color(TEXT_SECONDARY));
                                            }
                                            if !item.shortcut.is_empty() {
                                                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                                    ui.label(
                                                        RichText::new(item.shortcut)
                                                            .font(FontId::new(10.0, FontFamily::Monospace))
                                                            .color(TEXT_MUTED),
                                                    );
                                                });
                                            }
                                        });
                                    });
                                let resp = ui.interact(frame_resp.response.rect, egui::Id::new(("pal-it", idx)), Sense::click());
                                if resp.hovered() {
                                    palette.selected = idx;
                                }
                                if resp.clicked() {
                                    chosen = Some(item.cmd.clone());
                                    palette.open = false;
                                }
                            }
                        });
                    ui.add_space(4.0);
                    ui.horizontal(|ui| {
                        ui.label(RichText::new("↑↓ 选择 · Enter 执行 · Esc 关闭").font(FontId::new(10.0, FontFamily::Monospace)).color(TEXT_MUTED));
                        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                            if ui.small_button("关闭").clicked() {
                                palette.open = false;
                            }
                        });
                    });
                });
        });

    chosen
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn palette_filters_commands_by_query() {
        let items = vec![
            PaletteItem {
                cmd: PaletteCommand::TogglePlay,
                category: "SIM",
                title: "开始/暂停".into(),
                subtitle: "play pause".into(),
                shortcut: "Space",
            },
            PaletteItem {
                cmd: PaletteCommand::Teleport("fog_gate".into()),
                category: "JUMP",
                title: "雾门前".into(),
                subtitle: "fog gate".into(),
                shortcut: "",
            },
            PaletteItem {
                cmd: PaletteCommand::OpenTaskEditor,
                category: "TASK",
                title: "自定义时序任务".into(),
                subtitle: "FRS-1".into(),
                shortcut: "",
            },
        ];
        assert_eq!(filter_items(&items, "").len(), 3);
        let f = filter_items(&items, "fog");
        assert_eq!(f.len(), 1);
        assert_eq!(f[0].category, "JUMP");
        let f2 = filter_items(&items, "task frs");
        assert_eq!(f2.len(), 1);
        assert_eq!(f2[0].cmd, PaletteCommand::OpenTaskEditor);
    }
}
