//! Modular UI dialogs, command palette, icons and OpenCode-style design system.

pub mod icons;
pub mod palette;
pub mod qr_console;
pub mod referee;
pub mod settings;
pub mod task_editor;
pub mod theme;
pub mod wizard;

use eframe::egui;

pub fn apply_workbench_theme(ctx: &egui::Context) {
    theme::apply_opencode_theme(ctx);
}
