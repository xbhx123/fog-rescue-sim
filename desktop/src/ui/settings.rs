//! Physics tuning & HIL / virtual A-board camera settings dialog (decluttered flat layout).

use std::time::{Duration, Instant};

use eframe::egui::{self, RichText};

use crate::api::Api;
use crate::types::{HilStatusResponse, PhysicsConfigResponse, PhysicsParams, PhysicsUpdateRequest};
use crate::ui::theme::{
    flat_section, ghost_button, hairline, kv_row, primary_button, status_dot, underline_tab,
    DANGER, OK, TEXT_SECONDARY,
};

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum SettingsTab {
    Physics,
    Hil,
}

pub struct SettingsDialog {
    pub open: bool,
    pub tab: SettingsTab,
    pub draft: PhysicsParams,
    pub draft_initialized: bool,
    pub delay_ms: f64,
    pub delay_initialized: bool,
    pub last_hil_poll: Instant,
}

impl Default for SettingsDialog {
    fn default() -> Self {
        Self {
            open: false,
            tab: SettingsTab::Physics,
            draft: PhysicsParams::default(),
            draft_initialized: false,
            delay_ms: 0.0,
            delay_initialized: false,
            last_hil_poll: Instant::now() - Duration::from_secs(5),
        }
    }
}

pub fn show_settings(
    ctx: &egui::Context,
    dlg: &mut SettingsDialog,
    physics: Option<&PhysicsConfigResponse>,
    hil: Option<&HilStatusResponse>,
    api: &Api,
) {
    if !dlg.open {
        return;
    }
    if dlg.tab == SettingsTab::Hil && dlg.last_hil_poll.elapsed() >= Duration::from_millis(800) {
        dlg.last_hil_poll = Instant::now();
        api.fetch_hil_status();
    }
    if !dlg.draft_initialized {
        if let Some(cfg) = physics {
            dlg.draft = cfg.params.clone();
            dlg.draft_initialized = true;
        }
    }
    if !dlg.delay_initialized {
        if let Some(h) = hil {
            dlg.delay_ms = h.fpv.delay_ms;
            dlg.delay_initialized = true;
        }
    }

    let mut open = dlg.open;
    egui::Window::new("车辆物理与 HIL 设置")
        .open(&mut open)
        .collapsible(false)
        .resizable(true)
        .default_width(600.0)
        .show(ctx, |ui| {
            ui.horizontal(|ui| {
                if underline_tab(ui, dlg.tab == SettingsTab::Physics, "车辆物理参数").clicked() {
                    dlg.tab = SettingsTab::Physics;
                }
                if underline_tab(ui, dlg.tab == SettingsTab::Hil, "HIL 与虚拟相机").clicked() {
                    dlg.tab = SettingsTab::Hil;
                    dlg.last_hil_poll = Instant::now() - Duration::from_secs(5);
                }
            });
            hairline(ui);

            match dlg.tab {
                SettingsTab::Physics => {
                    if !dlg.draft_initialized {
                        ui.label("正在加载物理参数…");
                        if ui.button("重新加载").clicked() {
                            api.fetch_physics();
                        }
                        return;
                    }
                    egui::ScrollArea::vertical().id_salt("phys-scroll").max_height(430.0).show(ui, |ui| {
                        ui.label(RichText::new("车型基线：博思威龙 C1（282.7×182×78.5 mm · 双 RS-380 · 64:14）").size(11.5).color(TEXT_SECONDARY));
                        ui.add_space(4.0);
                        ui.columns(2, |cols| {
                            let ui = &mut cols[0];
                            flat_section(ui, "几何与质量");
                            slider_f64(ui, "车长 (m)", &mut dlg.draft.length_m, 0.15..=0.40, 0.005);
                            slider_f64(ui, "车宽 (m)", &mut dlg.draft.width_m, 0.12..=0.40, 0.005);
                            slider_f64(ui, "轴距 (m)", &mut dlg.draft.wheelbase_m, 0.10..=0.30, 0.005);
                            slider_f64(ui, "轮距 (m)", &mut dlg.draft.track_width_m, 0.10..=0.30, 0.005);
                            slider_f64(ui, "质量 (kg)", &mut dlg.draft.mass_kg, 0.4..=5.0, 0.02);
                            slider_f64(ui, "最大转角 (°)", &mut dlg.draft.max_steer_deg, 15.0..=45.0, 0.5);

                            hairline(ui);
                            flat_section(ui, "电驱系统");
                            slider_f64(ui, "电池电压 (V)", &mut dlg.draft.battery_v, 5.0..=24.0, 0.1);
                            slider_f64(ui, "减速比", &mut dlg.draft.gear_ratio, 2.0..=15.0, 0.05);
                            slider_f64(ui, "限流 (A)", &mut dlg.draft.max_motor_current_a, 2.0..=25.0, 0.5);
                            ui.horizontal(|ui| {
                                ui.label(RichText::new("差速模式").size(11.5).color(TEXT_SECONDARY));
                                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                    egui::ComboBox::from_id_salt("phys-diff")
                                        .selected_text(match dlg.draft.diff_mode.as_str() {
                                            "locked" => "锁止差速",
                                            "open" => "开放差速",
                                            _ => "电子差速",
                                        })
                                        .show_ui(ui, |ui| {
                                            ui.selectable_value(&mut dlg.draft.diff_mode, "ackermann_ediff".into(), "电子差速");
                                            ui.selectable_value(&mut dlg.draft.diff_mode, "locked".into(), "锁止差速");
                                            ui.selectable_value(&mut dlg.draft.diff_mode, "open".into(), "开放差速");
                                        });
                                });
                            });

                            let ui = &mut cols[1];
                            flat_section(ui, "路面摩擦系数 μ");
                            slider_f64(ui, "白赛道 μ_track", &mut dlg.draft.mu_track, 0.2..=1.3, 0.02);
                            slider_f64(ui, "蓝场地 μ_offroad", &mut dlg.draft.mu_offroad, 0.2..=1.2, 0.02);
                            slider_f64(ui, "颠簸垫 μ_bumpy", &mut dlg.draft.mu_bumpy, 0.15..=1.1, 0.02);
                            slider_f64(ui, "矮丘 μ_mound", &mut dlg.draft.mu_mound, 0.2..=1.2, 0.02);

                            if let Some(cfg) = physics {
                                hairline(ui);
                                flat_section(ui, "推导工程指标");
                                let ok = cfg.derived.footprint_compliant_30x30;
                                status_dot(
                                    ui,
                                    if ok { OK } else { DANGER },
                                    if ok { "符合 30×30×15 cm 尺寸限制" } else { "超出尺寸限制" },
                                    if ok { OK } else { DANGER },
                                );
                                ui.add_space(4.0);
                                kv_row(ui, "最小转弯半径", &format!("{:.3} m", cfg.derived.min_turn_radius_m));
                                kv_row(ui, "单轮最大扭矩", &format!("{:.3} N·m", cfg.derived.max_wheel_torque_nm));
                                kv_row(ui, "最大驱动力", &format!("{:.2} N", cfg.derived.max_drive_force_n));
                                kv_row(ui, "空载极速", &format!("{:.2} m/s", cfg.derived.no_load_top_speed_mps));
                                kv_row(
                                    ui,
                                    "静载荷 前/后",
                                    &format!("{:.1} / {:.1} N", cfg.derived.static_front_load_n, cfg.derived.static_rear_load_n),
                                );
                            }
                        });
                    });
                    hairline(ui);
                    ui.horizontal(|ui| {
                        if ui.add(primary_button("应用参数")).clicked() {
                            api.update_physics(PhysicsUpdateRequest::from(&dlg.draft));
                        }
                        if ui.add(ghost_button("恢复默认")).clicked() {
                            dlg.draft_initialized = false;
                            api.reset_physics();
                        }
                        if ui.add(ghost_button("重新读取")).clicked() {
                            dlg.draft_initialized = false;
                            api.fetch_physics();
                        }
                    });
                }
                SettingsTab::Hil => {
                    let Some(h) = hil else {
                        ui.label("正在加载 HIL 状态…");
                        return;
                    };
                    flat_section(ui, "双节点与虚拟相机状态");
                    kv_row(ui, "当前代理", &h.agent_id);
                    kv_row(ui, "内置视觉", if h.algo_v1_active { "RUNNING" } else { "IDLE" });
                    kv_row(ui, "UDP 端口", &h.udp_port.map(|p| p.to_string()).unwrap_or_else(|| "NONE".into()));
                    kv_row(
                        ui,
                        "控制端对端",
                        &format!(
                            "{} · rx {} / tx {} / crc {}",
                            if h.ctrl.peer_connected { "ONLINE" } else { "OFFLINE" },
                            h.ctrl.rx_packets,
                            h.ctrl.tx_packets,
                            h.ctrl.crc_errors
                        ),
                    );
                    kv_row(
                        ui,
                        "A 板虚拟相机",
                        &format!(
                            "{} · :{} · {} cli · {} f",
                            if h.a_camera.enabled { "ON" } else { "OFF" },
                            h.a_camera.port.map(|p| p.to_string()).unwrap_or_else(|| "-".into()),
                            h.a_camera.clients,
                            h.a_camera.tx_frames
                        ),
                    );
                    kv_row(ui, "FPV 帧缓冲", &format!("{} / 累计 {}", h.fpv.buffered_frames, h.fpv.rx_frames));
                    kv_row(ui, "视频回放源", if h.fpv_replay.enabled { &h.fpv_replay.path } else { "OFF" });
                    kv_row(ui, "A 板录制", if h.a_input_log.enabled { &h.a_input_log.root } else { "OFF" });

                    hairline(ui);
                    flat_section(ui, "虚拟相机传输延迟");
                    ui.horizontal(|ui| {
                        ui.label(RichText::new("FPV 延迟 (ms)").size(11.5).color(TEXT_SECONDARY));
                        let resp = ui.add(egui::Slider::new(&mut dlg.delay_ms, 0.0..=300.0).step_by(5.0));
                        if resp.drag_stopped() || (resp.lost_focus() && !resp.dragged()) {
                            api.update_hil_config(dlg.delay_ms);
                        }
                        if ui.add(primary_button("应用")).clicked() {
                            api.update_hil_config(dlg.delay_ms);
                        }
                    });
                    hairline(ui);
                    if ui.add(ghost_button("刷新状态")).clicked() {
                        api.fetch_hil_status();
                    }
                }
            }
        });
    dlg.open = open;
}

fn slider_f64(ui: &mut egui::Ui, label: &str, val: &mut f64, range: std::ops::RangeInclusive<f64>, step: f64) {
    ui.horizontal(|ui| {
        ui.label(RichText::new(label).size(11.5).color(TEXT_SECONDARY));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.add(egui::Slider::new(val, range).step_by(step).max_decimals(3));
        });
    });
}
