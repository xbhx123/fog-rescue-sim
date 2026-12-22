//! Project node registration and editing wizard styled with the OpenCode design system.

use std::collections::BTreeMap;
use std::path::Path;

use eframe::egui::{self, CornerRadius, FontFamily, FontId, Margin, RichText, Stroke};

use crate::probe::{preview_command, probe_folder};
use crate::types::{BuildSpec, NodeRegistrationInput, NodeSummary, RunSpec};
use crate::ui::theme::{
    flat_section, hairline, primary_button, BG_VOID, BORDER_SUBTLE, DANGER, INFO, TEXT_MUTED,
    TEXT_PRIMARY, TEXT_SECONDARY,
};

pub struct Wizard {
    pub edit_id: Option<String>,
    pub role: String,
    pub name: String,
    pub folder: String,
    pub build_kind: String,
    pub source_dir: String,
    pub target: String,
    pub artifact: String,
    pub build_type: String,
    pub cmake_args: String,
    pub program: String,
    pub args: String,
    pub cwd: String,
    pub env: Vec<(String, String)>,
    pub env_dirty_key: String,
    pub env_dirty_val: String,
    pub probe_note: Option<String>,
    pub error: Option<String>,
    role_dirty: bool,
}

impl Wizard {
    pub fn new(role: &str) -> Self {
        let mut w = Self {
            edit_id: None,
            role: if role == "control" { "control".into() } else { "algorithm".into() },
            name: if role == "control" { "我的控制节点".into() } else { "我的算法节点".into() },
            folder: String::new(),
            build_kind: String::new(),
            source_dir: ".".into(),
            target: String::new(),
            artifact: String::new(),
            build_type: "Release".into(),
            cmake_args: String::new(),
            program: String::new(),
            args: String::new(),
            cwd: ".".into(),
            env: Vec::new(),
            env_dirty_key: String::new(),
            env_dirty_val: String::new(),
            probe_note: None,
            error: None,
            role_dirty: false,
        };
        w.apply_role_template(role);
        w
    }

    pub fn from_node(node: &NodeSummary) -> Self {
        let mut env: Vec<(String, String)> = node.run.env.iter().map(|(k, v)| (k.clone(), v.clone())).collect();
        env.sort_by(|a, b| a.0.cmp(&b.0));
        Self {
            edit_id: Some(node.id.clone()),
            role: node.role.clone(),
            name: node.name.clone(),
            folder: node.folder.clone(),
            build_kind: node.build.kind.clone(),
            source_dir: if node.build.source_dir.is_empty() { ".".into() } else { node.build.source_dir.clone() },
            target: node.build.target.clone().unwrap_or_default(),
            artifact: node.build.artifact.clone().unwrap_or_default(),
            build_type: if node.build.build_type.is_empty() { "Release".into() } else { node.build.build_type.clone() },
            cmake_args: node.build.args.join(" "),
            program: node.run.program.clone(),
            args: node.run.args.join(" "),
            cwd: if node.run.cwd.is_empty() { ".".into() } else { node.run.cwd.clone() },
            env,
            env_dirty_key: String::new(),
            env_dirty_val: String::new(),
            probe_note: None,
            error: None,
            role_dirty: true,
        }
    }

    pub fn apply_role_template(&mut self, role: &str) {
        self.role = role.to_string();
        if role == "control" {
            if self.name.is_empty() || self.name == "我的算法节点" {
                self.name = "我的控制节点".into();
            }
            self.build_kind = "cmake".into();
            self.source_dir = ".".into();
            self.target.clear();
            self.artifact.clear();
            self.cmake_args = "-DTARGET_PORT=SIM".into();
            self.program = "{artifact}".into();
            self.args = "--sim-host {sim_host} --sim-port {sim_udp_port} --link {link_listen_url}".into();
            self.cwd = ".".into();
            self.env.clear();
        } else {
            if self.name.is_empty() || self.name == "我的控制节点" {
                self.name = "我的算法节点".into();
            }
            self.build_kind = "none".into();
            self.source_dir = ".".into();
            self.target.clear();
            self.artifact.clear();
            self.cmake_args.clear();
            self.program = "{python}".into();
            self.args = "-m my_algo --link {link_url} --camera {camera_url}".into();
            self.cwd = ".".into();
            self.env = vec![("PYTHONPATH".into(), "{folder}".into())];
        }
        self.probe_note = None;
        self.role_dirty = false;
    }

    pub fn apply_picked_folder(&mut self, path: &Path) {
        self.folder = path.display().to_string();
        if self.edit_id.is_none() && (self.name.starts_with("我的") || self.name.trim().is_empty()) {
            if let Some(name) = path.file_name() {
                self.name = name.to_string_lossy().to_string();
            }
        }
        self.run_probe();
    }

    pub fn run_probe(&mut self) {
        let p = Path::new(self.folder.trim());
        if !p.is_dir() {
            self.probe_note = None;
            return;
        }
        let s = probe_folder(p, &self.role);
        self.build_kind = s.build_kind;
        self.source_dir = s.source_dir;
        self.target = s.target;
        self.artifact = s.artifact;
        self.cmake_args = s.cmake_args;
        self.program = s.program;
        self.args = s.args;
        self.cwd = s.cwd;
        self.env = s.env;
        self.probe_note = Some(s.summary);
        self.error = None;
    }
}

pub enum WizardAction {
    None,
    Close,
    PickFolder,
    Submit { edit_id: Option<String>, input: NodeRegistrationInput },
}

pub fn show_wizard(ctx: &egui::Context, wizard: &mut Wizard) -> WizardAction {
    let mut open = true;
    let mut action = WizardAction::None;
    let title = if wizard.edit_id.is_some() { "编辑项目节点" } else { "登记文件夹节点" };

    egui::Window::new(title)
        .open(&mut open)
        .collapsible(false)
        .resizable(true)
        .default_width(610.0)
        .show(ctx, |ui| {
            egui::ScrollArea::vertical().id_salt("wizard-scroll").max_height(520.0).show(ui, |ui| {
                flat_section(ui, "基本配置与构建规则");
                egui::Grid::new("wizard-grid").num_columns(2).spacing([10.0, 7.0]).show(ui, |ui| {
                    ui.label(RichText::new("角色").color(TEXT_SECONDARY));
                    ui.horizontal(|ui| {
                        let prev = wizard.role.clone();
                        ui.selectable_value(&mut wizard.role, "control".into(), "控制端");
                        ui.selectable_value(&mut wizard.role, "algorithm".into(), "算法端");
                        if wizard.role != prev && !wizard.role_dirty && wizard.edit_id.is_none() {
                            let new_role = wizard.role.clone();
                            wizard.apply_role_template(&new_role);
                        }
                        if ui.small_button("套用推荐模板").clicked() {
                            let r = wizard.role.clone();
                            wizard.apply_role_template(&r);
                        }
                    });
                    ui.end_row();

                    ui.label(RichText::new("名称").color(TEXT_SECONDARY));
                    if ui.add(egui::TextEdit::singleline(&mut wizard.name).desired_width(400.0)).changed() {
                        wizard.role_dirty = true;
                    }
                    ui.end_row();

                    ui.label(RichText::new("源码文件夹").color(TEXT_SECONDARY));
                    ui.horizontal(|ui| {
                        ui.add(egui::TextEdit::singleline(&mut wizard.folder).desired_width(275.0).hint_text("/path/to/project"));
                        if ui.button("浏览…").clicked() {
                            action = WizardAction::PickFolder;
                        }
                        if ui.button("探测").on_hover_text("扫描 CMakeLists.txt / Python 入口").clicked() {
                            wizard.run_probe();
                        }
                    });
                    ui.end_row();

                    ui.label(RichText::new("构建方式").color(TEXT_SECONDARY));
                    egui::ComboBox::from_id_salt("wizard-build-kind")
                        .selected_text(if wizard.build_kind == "cmake" { "CMake" } else { "不构建 / 已有脚本" })
                        .show_ui(ui, |ui| {
                            ui.selectable_value(&mut wizard.build_kind, "cmake".into(), "CMake");
                            ui.selectable_value(&mut wizard.build_kind, "none".into(), "不构建 / 已有脚本");
                        });
                    ui.end_row();

                    if wizard.build_kind == "cmake" {
                        ui.label(RichText::new("CMake 子目录").color(TEXT_SECONDARY));
                        if ui.add(egui::TextEdit::singleline(&mut wizard.source_dir).desired_width(400.0).hint_text("相对所选文件夹")).changed() {
                            wizard.role_dirty = true;
                        }
                        ui.end_row();

                        ui.label(RichText::new("构建类型").color(TEXT_SECONDARY));
                        egui::ComboBox::from_id_salt("wizard-build-type")
                            .selected_text(&wizard.build_type)
                            .show_ui(ui, |ui| {
                                for bt in ["Release", "Debug", "RelWithDebInfo"] {
                                    ui.selectable_value(&mut wizard.build_type, bt.into(), bt);
                                }
                            });
                        ui.end_row();

                        ui.label(RichText::new("目标 / 产物").color(TEXT_SECONDARY));
                        ui.horizontal(|ui| {
                            ui.add(egui::TextEdit::singleline(&mut wizard.target).desired_width(190.0).hint_text("目标名"));
                            ui.add(egui::TextEdit::singleline(&mut wizard.artifact).desired_width(204.0).hint_text("产物相对构建目录路径"));
                        });
                        ui.end_row();

                        ui.label(RichText::new("CMake 参数").color(TEXT_SECONDARY));
                        ui.add(egui::TextEdit::singleline(&mut wizard.cmake_args).desired_width(400.0).hint_text("空格分隔"));
                        ui.end_row();
                    }

                    ui.label(RichText::new("启动程序").color(TEXT_SECONDARY));
                    if ui.add(egui::TextEdit::singleline(&mut wizard.program).desired_width(400.0).hint_text("{artifact} / {python} / 可执行路径")).changed() {
                        wizard.role_dirty = true;
                    }
                    ui.end_row();

                    ui.label(RichText::new("启动参数").color(TEXT_SECONDARY));
                    if ui.add(egui::TextEdit::singleline(&mut wizard.args).desired_width(400.0)).changed() {
                        wizard.role_dirty = true;
                    }
                    ui.end_row();

                    ui.label(RichText::new("工作目录").color(TEXT_SECONDARY));
                    ui.add(egui::TextEdit::singleline(&mut wizard.cwd).desired_width(400.0).hint_text("相对所选文件夹"));
                    ui.end_row();
                });

                if let Some(note) = &wizard.probe_note {
                    ui.add_space(4.0);
                    ui.label(RichText::new(format!("自动探测：{note}")).small().color(INFO));
                }

                ui.add_space(6.0);
                ui.collapsing("环境变量（可选）", |ui| {
                    let mut remove_idx = None;
                    for (i, (k, v)) in wizard.env.iter_mut().enumerate() {
                        ui.horizontal(|ui| {
                            ui.add(egui::TextEdit::singleline(k).desired_width(150.0).hint_text("KEY"));
                            ui.label("=");
                            ui.add(egui::TextEdit::singleline(v).desired_width(250.0).hint_text("VALUE"));
                            if ui.small_button("×").clicked() {
                                remove_idx = Some(i);
                            }
                        });
                    }
                    if let Some(i) = remove_idx {
                        wizard.env.remove(i);
                    }
                    ui.horizontal(|ui| {
                        ui.add(egui::TextEdit::singleline(&mut wizard.env_dirty_key).desired_width(150.0).hint_text("新增键名"));
                        ui.label("=");
                        ui.add(egui::TextEdit::singleline(&mut wizard.env_dirty_val).desired_width(250.0).hint_text("取值（支持占位符）"));
                        if ui.small_button("添加").clicked() {
                            let k = wizard.env_dirty_key.trim().to_string();
                            if !k.is_empty() {
                                wizard.env.push((k, wizard.env_dirty_val.trim().to_string()));
                                wizard.env_dirty_key.clear();
                                wizard.env_dirty_val.clear();
                            }
                        }
                    });
                });

                ui.add_space(6.0);
                let preview = preview_command(&wizard.folder, &wizard.program, &wizard.args, &wizard.artifact);
                egui::Frame::NONE
                    .fill(BG_VOID)
                    .stroke(Stroke::new(1.0_f32, BORDER_SUBTLE))
                    .corner_radius(CornerRadius::same(4))
                    .inner_margin(Margin::same(8))
                    .show(ui, |ui| {
                        ui.label(
                            RichText::new("CMD PREVIEW · 示例端口 9001/9100/9200")
                                .font(FontId::new(10.0, FontFamily::Monospace))
                                .color(TEXT_MUTED),
                        );
                        ui.label(RichText::new(format!("$ {preview}")).font(FontId::new(11.0, FontFamily::Monospace)).color(TEXT_PRIMARY));
                    });

                ui.add_space(4.0);
                ui.label(
                    RichText::new("占位符：{sim_host} {sim_udp_port} {link_port} {link_url} {link_listen_url} {camera_port} {camera_url} {folder} {artifact} {python}")
                        .font(FontId::new(10.0, FontFamily::Monospace))
                        .color(TEXT_MUTED),
                );
                if let Some(err) = &wizard.error {
                    ui.add_space(4.0);
                    ui.label(RichText::new(err).color(DANGER));
                }
            });

            hairline(ui);
            ui.horizontal(|ui| {
                let save_label = if wizard.edit_id.is_some() { "保存修改" } else { "保存登记" };
                if ui.add(primary_button(save_label)).clicked() {
                    let mut env = BTreeMap::new();
                    for (k, v) in &wizard.env {
                        let key = k.trim();
                        if !key.is_empty() {
                            env.insert(key.to_string(), v.clone());
                        }
                    }
                    let input = NodeRegistrationInput {
                        name: wizard.name.trim().to_string(),
                        role: wizard.role.clone(),
                        folder: wizard.folder.trim().to_string(),
                        build: BuildSpec {
                            kind: wizard.build_kind.clone(),
                            source_dir: if wizard.source_dir.trim().is_empty() { ".".into() } else { wizard.source_dir.trim().to_string() },
                            target: nonempty(&wizard.target),
                            build_type: wizard.build_type.clone(),
                            args: wizard.cmake_args.split_whitespace().map(str::to_string).collect(),
                            artifact: nonempty(&wizard.artifact),
                        },
                        run: RunSpec {
                            program: wizard.program.trim().to_string(),
                            args: wizard.args.split_whitespace().map(str::to_string).collect(),
                            cwd: if wizard.cwd.trim().is_empty() { ".".into() } else { wizard.cwd.trim().to_string() },
                            env,
                        },
                    };
                    if input.name.is_empty() || input.folder.is_empty() || input.run.program.is_empty() {
                        wizard.error = Some("名称、源码文件夹和启动程序不能为空".into());
                    } else {
                        action = WizardAction::Submit {
                            edit_id: wizard.edit_id.clone(),
                            input,
                        };
                    }
                }
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.button("取消").clicked() {
                        action = WizardAction::Close;
                    }
                });
            });
        });

    if !open && matches!(action, WizardAction::None) {
        return WizardAction::Close;
    }
    action
}

fn nonempty(value: &str) -> Option<String> {
    let v = value.trim();
    if v.is_empty() { None } else { Some(v.to_string()) }
}
