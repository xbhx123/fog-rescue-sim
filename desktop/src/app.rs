use std::collections::VecDeque;
use std::sync::mpsc::{self, Receiver};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use eframe::egui::{
    self, Align, Align2, Color32, CornerRadius, FontFamily, FontId, Layout, Margin, RichText,
    Sense, Stroke, Vec2,
};

use crate::api::{backend_log_path, repo_root_dir, start_local_backend, Api, AppEvent, BackendProcess};
use crate::prefs::{DrawerTab, UiPrefs, ViewportLayout};
use crate::render::atlas::Atlas;
use crate::render::scene;
use crate::render::{
    CameraMode, CameraPreset, OrbitCamera, RenderOverlays, Renderer, TopViewState, FPV_H, FPV_W,
};
use crate::types::*;
use crate::ui::icons::{icon_button, paint_icon, rail_icon_button, Icon};
use crate::ui::palette::{show_palette, CommandPalette, PaletteCommand, PaletteItem};
use crate::ui::qr_console::{show_qr_console, QrConsole, QrConsoleAction};
use crate::ui::referee::{show_referee_dialog, verdict_display, RefereeAction, RefereeDialog};
use crate::ui::settings::SettingsDialog;
use crate::ui::task_editor::{show_task_editor, TaskEditor, TaskEditorAction};
use crate::ui::theme::{
    danger_button, flat_section, ghost_button, hairline, kv_row, metric_col, primary_button,
    slim_progress_bar, status_dot, status_pill, toggle_switch, underline_tab, ACCENT, BG_BASE,
    BG_ELEVATED, BG_HOVER, BG_SURFACE, BG_VOID, BORDER_STRONG, BORDER_SUBTLE, DANGER, INFO, OK,
    TEXT_MUTED, TEXT_PRIMARY, TEXT_SECONDARY, WARN,
};
use crate::ui::wizard::{show_wizard, Wizard, WizardAction};
use crate::widgets::{draw_hint_matrix, draw_sparkline, draw_tof_radar};

const BUILTIN_CONTROL: &str = "builtin:control";
const BUILTIN_ALGORITHM: &str = "builtin:algorithm";
const TELEM_HISTORY_CAP: usize = 200;
const RUN_HISTORY_CAP: usize = 12;

#[derive(Clone, Copy, PartialEq, Eq)]
enum LogTab {
    Run,
    Build,
    Backend,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum LogSourceFilter {
    All,
    Control,
    Algorithm,
    System,
}

#[derive(Clone, Debug)]
struct RunRecord {
    round: u32,
    agent: String,
    task: String,
    time_s: f64,
    max_v_mps: f64,
    min_clearance_m: f64,
    obstacle_hits: u32,
    ped_hits: u32,
    oob_frames: u32,
    verdict: String,
}

fn format_history_markdown(records: &VecDeque<RunRecord>) -> String {
    let mut out = String::from("| # | 模式 | 任务 | 用时(s) | 极速(m/s) | 最小障隙(m) | 撞障/撞人/越界 | 结论 |\n");
    out.push_str("|---:|---|---|---:|---:|---:|---|---|\n");
    for r in records {
        let clr = if r.min_clearance_m < 5.0 {
            format!("{:.3}", r.min_clearance_m)
        } else {
            "--".into()
        };
        out.push_str(&format!(
            "| {} | {} | {} | {:.2} | {:.2} | {} | {}/{}/{} | {} |\n",
            r.round, r.agent, r.task, r.time_s, r.max_v_mps, clr, r.obstacle_hits, r.ped_hits, r.oob_frames, r.verdict
        ));
    }
    out
}

#[derive(Clone, Debug)]
struct RunStats {
    last_step: u64,
    last_time_s: f64,
    last_agent: String,
    max_v_mps: f64,
    min_clearance_m: f64,
    obstacle_hits: u32,
    ped_hits: u32,
    oob_frames: u32,
    slip_frames: u32,
    ped_yielded: bool,
    prev_obs_hit: bool,
    prev_ped_hit: bool,
    archived: bool,
}

impl Default for RunStats {
    fn default() -> Self {
        Self {
            last_step: u64::MAX,
            last_time_s: 0.0,
            last_agent: String::new(),
            max_v_mps: 0.0,
            min_clearance_m: 9.99,
            obstacle_hits: 0,
            ped_hits: 0,
            oob_frames: 0,
            slip_frames: 0,
            ped_yielded: false,
            prev_obs_hit: false,
            prev_ped_hit: false,
            archived: false,
        }
    }
}

impl RunStats {
    fn snapshot_record(&self, round: u32, task_name: &str, verdict: &str) -> RunRecord {
        RunRecord {
            round,
            agent: self.last_agent.clone(),
            task: task_name.to_string(),
            time_s: self.last_time_s,
            max_v_mps: self.max_v_mps,
            min_clearance_m: self.min_clearance_m,
            obstacle_hits: self.obstacle_hits,
            ped_hits: self.ped_hits,
            oob_frames: self.oob_frames,
            verdict: verdict.to_string(),
        }
    }
}

#[derive(Default)]
struct TelemetryHistory {
    speed: VecDeque<f32>,
    steer: VecDeque<f32>,
    current: VecDeque<f32>,
    grip: VecDeque<f32>,
    last_step: Option<u64>,
}

impl TelemetryHistory {
    fn push(&mut self, f: &Frame) {
        if self.last_step == Some(f.step) {
            return;
        }
        if f.step == 0 || self.last_step.map(|s| f.step < s).unwrap_or(false) {
            self.clear();
        }
        self.last_step = Some(f.step);
        push_cap(&mut self.speed, f.v_mps as f32);
        push_cap(&mut self.steer, f.steer_deg as f32);
        let cur = 0.5 * (f.motor_current_l_a.abs() + f.motor_current_r_a.abs());
        push_cap(&mut self.current, cur as f32);
        push_cap(&mut self.grip, f.friction_usage_pct as f32);
    }

    fn clear(&mut self) {
        self.speed.clear();
        self.steer.clear();
        self.current.clear();
        self.grip.clear();
    }
}

fn push_cap(q: &mut VecDeque<f32>, val: f32) {
    if q.len() >= TELEM_HISTORY_CAP {
        q.pop_front();
    }
    q.push_back(val);
}

struct BuildUi {
    job: Option<BuildJobView>,
    node_id: Option<String>,
    logs: Vec<String>,
    since: usize,
    pending: bool,
    last_poll: Instant,
}

struct RunUi {
    status: RunStatus,
    logs: Vec<String>,
    since: usize,
    busy: bool,
    last_poll: Instant,
    refresh_logs: bool,
}

pub struct FogApp {
    _rt: tokio::runtime::Runtime,
    _backend: BackendProcess,
    events_rx: Receiver<AppEvent>,
    api: Api,
    render_state: egui_wgpu::RenderState,
    renderer: Option<Renderer>,
    font_bytes: Option<Vec<u8>>,
    renderer_hint: Option<Vec<Vec<u8>>>,
    renderer_bays: Option<Vec<String>>,
    renderer_stop_box: Option<[f32; 4]>,
    renderer_qr_rev: u64,
    bay_numbers: Vec<String>,
    task: Option<TaskCurrent>,
    task_presets: Vec<TaskPresetItem>,
    qr_state: Option<QrBoardsState>,
    referee_report: Option<RefereeReport>,
    vision_debug: Option<VisionDebug>,
    last_auto_pause_reason: Option<String>,
    last_referee_poll: Instant,
    last_vision_poll: Instant,
    last_qr_poll: Instant,
    last_task_poll: Instant,
    physics: Option<PhysicsConfigResponse>,
    hil_status: Option<HilStatusResponse>,
    scenario: ScenarioConfig,
    fog_seed_input: String,
    bay_seed_input: String,
    time_scale: f32,
    connected: bool,
    ws_connected: bool,
    track: Option<TrackPayload>,
    catalog: Option<Catalog>,
    frame: Option<Frame>,
    stats: RunStats,
    round_seq: u32,
    run_history: VecDeque<RunRecord>,
    history: TelemetryHistory,
    camera: OrbitCamera,
    camera_mode: CameraMode,
    top_state: TopViewState,
    prefs: UiPrefs,
    selected_control: String,
    selected_algorithm: String,
    confirm_delete_node: Option<String>,
    confirm_delete_preset: Option<String>,
    build_then_start: Option<(String, String)>,
    wizard: Option<Wizard>,
    task_editor: Option<TaskEditor>,
    qr_console: QrConsole,
    referee_dialog: RefereeDialog,
    settings: SettingsDialog,
    palette: CommandPalette,
    show_shortcuts: bool,
    build: BuildUi,
    run: RunUi,
    backend_logs: Vec<String>,
    last_backend_log_poll: Instant,
    log_tab: LogTab,
    log_filter: String,
    log_source: LogSourceFilter,
    log_auto_scroll: bool,
    log_scroll_to_bottom: bool,
    manual_last: (f32, f32),
    last_fpv: Instant,
    toast: Option<(String, Instant)>,
    fps_smooth: f32,
    last_update: Instant,
}

impl FogApp {
    pub fn new(cc: &eframe::CreationContext<'_>) -> anyhow::Result<Self> {
        let mono_bytes = crate::fonts::load_mono_font();
        let font_bytes = crate::fonts::load_cjk_font();
        setup_fonts(&cc.egui_ctx, mono_bytes.as_deref(), font_bytes.clone());
        crate::ui::apply_workbench_theme(&cc.egui_ctx);
        let render_state = cc
            .wgpu_render_state
            .clone()
            .ok_or_else(|| anyhow::anyhow!("eframe must run with the wgpu backend"))?;
        let (backend, base_url, token) = start_local_backend()?;
        let rt = tokio::runtime::Builder::new_multi_thread()
            .enable_all()
            .build()?;
        let (tx, rx) = mpsc::channel();
        let api = Api::new(base_url, token, tx.clone(), rt.handle().clone());
        api.wait_ready();
        let prefs = UiPrefs::load();
        let selected_control = if prefs.selected_control.is_empty() {
            BUILTIN_CONTROL.into()
        } else {
            prefs.selected_control.clone()
        };
        let selected_algorithm = if prefs.selected_algorithm.is_empty() {
            BUILTIN_ALGORITHM.into()
        } else {
            prefs.selected_algorithm.clone()
        };
        let now = Instant::now();
        Ok(Self {
            _rt: rt,
            _backend: backend,
            events_rx: rx,
            api,
            render_state,
            renderer: None,
            font_bytes,
            renderer_hint: None,
            renderer_bays: None,
            renderer_stop_box: None,
            renderer_qr_rev: 0,
            bay_numbers: Vec::new(),
            task: None,
            task_presets: Vec::new(),
            qr_state: None,
            referee_report: None,
            vision_debug: None,
            last_auto_pause_reason: None,
            last_referee_poll: now,
            last_vision_poll: now,
            last_qr_poll: now,
            last_task_poll: now,
            physics: None,
            hil_status: None,
            scenario: ScenarioConfig::default(),
            fog_seed_input: String::new(),
            bay_seed_input: String::new(),
            time_scale: 1.0,
            connected: false,
            ws_connected: false,
            track: None,
            catalog: None,
            frame: None,
            stats: RunStats::default(),
            round_seq: 0,
            run_history: VecDeque::new(),
            history: TelemetryHistory::default(),
            camera: OrbitCamera::initial(3.2, 2.4),
            camera_mode: CameraMode::FreeOrbit,
            top_state: TopViewState::initial(3.2, 2.4),
            prefs,
            selected_control,
            selected_algorithm,
            confirm_delete_node: None,
            confirm_delete_preset: None,
            build_then_start: None,
            wizard: None,
            task_editor: None,
            qr_console: QrConsole::default(),
            referee_dialog: RefereeDialog::default(),
            settings: SettingsDialog::default(),
            palette: CommandPalette::default(),
            show_shortcuts: false,
            build: BuildUi {
                job: None,
                node_id: None,
                logs: Vec::new(),
                since: 0,
                pending: false,
                last_poll: now,
            },
            run: RunUi {
                status: RunStatus { status: "idle".into(), ..Default::default() },
                logs: Vec::new(),
                since: 0,
                busy: false,
                last_poll: now,
                refresh_logs: false,
            },
            backend_logs: Vec::new(),
            last_backend_log_poll: now - Duration::from_secs(5),
            log_tab: LogTab::Run,
            log_filter: String::new(),
            log_source: LogSourceFilter::All,
            log_auto_scroll: true,
            log_scroll_to_bottom: false,
            manual_last: (0.0, 0.0),
            last_fpv: now - Duration::from_secs(1),
            toast: None,
            fps_smooth: 60.0,
            last_update: now,
        })
    }

    fn save_prefs(&mut self) {
        self.prefs.selected_control = self.selected_control.clone();
        self.prefs.selected_algorithm = self.selected_algorithm.clone();
        self.prefs.save();
    }

    fn toast(&mut self, text: impl Into<String>) {
        self.toast = Some((text.into(), Instant::now() + Duration::from_secs(4)));
    }

    fn arena_dims(&self) -> (f32, f32) {
        if let Some(t) = &self.track {
            let w = if t.track.arena.inner_width_m > 0.1 { t.track.arena.inner_width_m as f32 } else { 3.2 };
            let h = if t.track.arena.inner_height_m > 0.1 { t.track.arena.inner_height_m as f32 } else { 2.4 };
            (w, h)
        } else {
            (3.2, 2.4)
        }
    }

    fn current_stop_box(&self) -> Option<[f32; 4]> {
        self.task
            .as_ref()
            .and_then(|t| {
                if t.stop_box.len() == 4 {
                    Some([
                        t.stop_box[0] as f32,
                        t.stop_box[1] as f32,
                        t.stop_box[2] as f32,
                        t.stop_box[3] as f32,
                    ])
                } else {
                    None
                }
            })
            .or(Some([0.62, 0.05, 0.96, 0.36]))
    }

    fn current_verdict(&self, f: &Frame) -> (&'static str, Color32) {
        if !f.referee_verdict.is_empty() && f.referee_verdict != "running" {
            return verdict_display(&f.referee_verdict);
        }
        let has_violation = self.task.as_ref().map(|t| !t.ledger.violations.is_empty()).unwrap_or(false);
        let task_done = self.task.as_ref().map(|t| t.ledger.done).unwrap_or(false);
        if self.stats.ped_hits > 0 || self.stats.obstacle_hits > 0 || f.post_hit || has_violation {
            ("碰撞/违规", DANGER)
        } else if task_done || f.dwell_status == "completed" {
            ("本轮达成", OK)
        } else {
            ("进行中", TEXT_MUTED)
        }
    }

    fn archive_current_round(&mut self, verdict: &str) {
        if self.stats.archived {
            return;
        }
        self.round_seq += 1;
        let task_name = self
            .task
            .as_ref()
            .map(|t| t.preset.clone())
            .unwrap_or_else(|| "-".into());
        let rec = self.stats.snapshot_record(self.round_seq, &task_name, verdict);
        self.run_history.push_front(rec);
        while self.run_history.len() > RUN_HISTORY_CAP {
            self.run_history.pop_back();
        }
        self.stats.archived = true;
    }

    fn update_run_stats(&mut self, f: &Frame) {
        let reset_detected = f.step == 0 || (self.stats.last_step != u64::MAX && f.step < self.stats.last_step);
        if reset_detected {
            if self.stats.last_time_s >= 1.5 && !self.stats.archived {
                let has_violation = self.task.as_ref().map(|t| !t.ledger.violations.is_empty()).unwrap_or(false);
                let verdict = if self.stats.ped_hits > 0 || self.stats.obstacle_hits > 0 || has_violation {
                    "碰撞/违规"
                } else {
                    "中止/复位"
                };
                self.archive_current_round(verdict);
            }
            self.stats = RunStats::default();
        }
        self.stats.last_step = f.step;
        self.stats.last_time_s = f.time_s;
        self.stats.last_agent = f.agent_id.clone();
        self.stats.max_v_mps = self.stats.max_v_mps.max(f.v_mps.abs());
        if f.min_obstacle_clearance_m > 0.0 && f.min_obstacle_clearance_m < self.stats.min_clearance_m {
            self.stats.min_clearance_m = f.min_obstacle_clearance_m;
        }
        if f.obstacle_hit && !self.stats.prev_obs_hit {
            self.stats.obstacle_hits += 1;
        }
        if f.pedestrian_hit && !self.stats.prev_ped_hit {
            self.stats.ped_hits += 1;
        }
        if !f.in_bounds {
            self.stats.oob_frames += 1;
        }
        if f.traction_limited {
            self.stats.slip_frames += 1;
        }
        if f.pedestrian_yielded {
            self.stats.ped_yielded = true;
        }
        self.stats.prev_obs_hit = f.obstacle_hit;
        self.stats.prev_ped_hit = f.pedestrian_hit;

        let task_done = self.task.as_ref().map(|t| t.ledger.done).unwrap_or(false);
        if !self.stats.archived && (f.dwell_status == "completed" || task_done) {
            let (verdict, _) = self.current_verdict(f);
            self.archive_current_round(verdict);
        }
    }

    fn active_qr_render_specs(&self) -> Option<Vec<scene::QrBoardRenderSpec>> {
        let st = self.qr_state.as_ref()?;
        let specs = st
            .boards
            .iter()
            .filter(|b| b.enabled)
            .take(4)
            .map(|b| scene::QrBoardRenderSpec {
                slot: b.slot.min(3),
                x_m: b.x_m as f32,
                y_m: b.y_m as f32,
                yaw_rad: b.yaw_rad as f32,
            })
            .collect();
        Some(specs)
    }

    fn build_multi_atlas(&self, bays: Option<&[String]>) -> Atlas {
        if let Some(st) = self.qr_state.as_ref() {
            let mut slot_refs: [Option<&[Vec<u8>]>; 4] = [None, None, None, None];
            for b in st.boards.iter().take(4) {
                let s = b.slot.min(3);
                if b.active_matrix.len() >= 21 {
                    slot_refs[s] = Some(b.active_matrix.as_slice());
                }
            }
            return Atlas::build_scene_multi(self.font_bytes.as_deref(), &slot_refs, bays);
        }
        let hint = self.task.as_ref().map(|t| t.matrix.as_slice()).filter(|m| m.len() >= 21);
        Atlas::build_scene(self.font_bytes.as_deref(), hint, bays)
    }

    fn ensure_renderer(&mut self, reset_camera: bool) {
        let Some(track) = self.track.as_ref() else { return };
        let hint = self.task.as_ref().map(|t| t.matrix.clone()).filter(|m| m.len() >= 21);
        let bays = if self.bay_numbers.len() == 4 { Some(self.bay_numbers.clone()) } else { None };
        let qr_rev = self.qr_state.as_ref().map(|s| s.revision).unwrap_or(0);
        let stop_box = self.current_stop_box();
        let (w, h) = self.arena_dims();

        if self.renderer.is_some() {
            let need_atlas = self.renderer_hint != hint || self.renderer_bays != bays || self.renderer_qr_rev != qr_rev;
            let need_signs = self.renderer_qr_rev != qr_rev;
            let need_zones = self.renderer_stop_box != stop_box;
            if need_atlas || need_signs || need_zones {
                let atlas = self.build_multi_atlas(bays.as_deref());
                let qr_specs = self.active_qr_render_specs();
                let (signs, billboards) = if need_signs {
                    scene::build_sign_layer_with_qr(&track.track, &atlas, qr_specs.as_deref())
                } else {
                    (scene::Mesh::default(), Vec::new())
                };
                let posts = if need_signs {
                    scene::build_qr_posts(&track.track, qr_specs.as_deref())
                } else {
                    scene::Mesh::default()
                };
                let zones = if need_zones {
                    scene::build_zone_overlays(&track.track, stop_box, h)
                } else {
                    scene::Mesh::default()
                };
                if let Some(renderer) = self.renderer.as_mut() {
                    if need_atlas {
                        renderer.update_atlas(&atlas);
                        self.renderer_hint = hint;
                        self.renderer_bays = bays;
                    }
                    if need_signs {
                        renderer.update_signs(&signs, &posts, &billboards);
                        self.renderer_qr_rev = qr_rev;
                    }
                    if need_zones {
                        renderer.update_zones(&zones);
                        self.renderer_stop_box = stop_box;
                    }
                }
            }
            if reset_camera {
                self.camera = OrbitCamera::initial(w, h);
                self.top_state = TopViewState::initial(w, h);
            }
            return;
        }

        let atlas = self.build_multi_atlas(bays.as_deref());
        let mesh = scene::build_static_with_qr_posts(track, &atlas, false);
        let qr_specs = self.active_qr_render_specs();
        let (signs, billboards) = scene::build_sign_layer_with_qr(&track.track, &atlas, qr_specs.as_deref());
        let posts = scene::build_qr_posts(&track.track, qr_specs.as_deref());
        let fog = scene::build_fog_clouds(&track.track, &atlas);
        let route = scene::build_demo_route(track, h);
        let zones = scene::build_zone_overlays(&track.track, stop_box, h);
        let mut renderer = Renderer::new(
            &self.render_state,
            &mesh,
            (FPV_W, FPV_H),
            &atlas,
            &signs,
            &billboards,
            &fog,
            &route,
        );
        renderer.update_signs(&signs, &posts, &billboards);
        renderer.update_zones(&zones);
        self.renderer = Some(renderer);
        self.renderer_hint = hint;
        self.renderer_bays = bays;
        self.renderer_stop_box = stop_box;
        self.renderer_qr_rev = qr_rev;
        if reset_camera {
            self.camera = OrbitCamera::initial(w, h);
            self.top_state = TopViewState::initial(w, h);
        }
    }

    fn reset_view_camera(&mut self) {
        let (w, h) = self.arena_dims();
        self.camera = OrbitCamera::initial(w, h);
        self.top_state = TopViewState::initial(w, h);
    }

    fn apply_camera_preset(&mut self, preset: CameraPreset) {
        let (w, h) = self.arena_dims();
        if preset == CameraPreset::Top {
            self.camera_mode = CameraMode::TopOrtho;
            self.top_state = TopViewState::initial(w, h);
        } else {
            self.camera_mode = CameraMode::FreeOrbit;
            self.camera = OrbitCamera::from_preset(preset, w, h);
        }
    }

    fn project_active(&self) -> bool {
        matches!(self.run.status.status.as_str(), "starting" | "running")
    }

    fn upload_enabled(&self) -> bool {
        if self.project_active() {
            return true;
        }
        matches!(
            self.frame.as_ref().map(|f| f.agent_id.as_str()),
            Some("algo_v1_vision") | Some("algo_v2_vision") | Some("algo_v3_vision") | Some("external_hil")
        )
    }

    fn node_name(&self, role: &str, id: &str) -> String {
        self.catalog
            .as_ref()
            .map(|c| {
                let list = if role == "control" { &c.control } else { &c.algorithm };
                list.iter().find(|n| n.id == id).map(|n| n.name.clone()).unwrap_or_else(|| id.to_string())
            })
            .unwrap_or_else(|| id.to_string())
    }

    fn overlay_flags(&self) -> RenderOverlays {
        RenderOverlays {
            show_route: self.prefs.overlays.route,
            show_trail: self.prefs.overlays.trail,
            show_tof: self.prefs.overlays.tof,
            show_zones: self.prefs.overlays.zones,
            show_obb: self.prefs.overlays.obb,
        }
    }

    fn take_snapshots(&mut self) {
        let Some(renderer) = self.renderer.as_ref() else {
            self.toast("渲染器未就绪");
            return;
        };
        let ts = SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_secs()).unwrap_or(0);
        let dir = repo_root_dir().join("recordings").join("snapshots");
        let mut saved = 0usize;
        if let Some(g) = renderer.capture_global_jpeg() {
            self.api.save_snapshot_async(dir.join(format!("global_{ts}.jpg")), g);
            saved += 1;
        }
        if let Some(f) = renderer.capture_fpv_jpeg() {
            self.api.save_snapshot_async(dir.join(format!("fpv_{ts}.jpg")), f);
            saved += 1;
        }
        if saved == 0 {
            self.toast("截图失败");
        }
    }

    fn refresh_backend_logs(&mut self) {
        let path = backend_log_path();
        let Ok(raw) = std::fs::read_to_string(path) else {
            self.backend_logs = vec!["（未找到 backend.log）".into()];
            return;
        };
        let lines: Vec<String> = raw.lines().map(str::to_string).collect();
        let start = lines.len().saturating_sub(300);
        self.backend_logs = lines[start..].to_vec();
    }

    fn build_palette_items(&self) -> Vec<PaletteItem> {
        let mut items = vec![
            PaletteItem { cmd: PaletteCommand::TogglePlay, category: "SIM", title: "开始 / 暂停 / 重播".into(), subtitle: "play pause".into(), shortcut: "Space" },
            PaletteItem { cmd: PaletteCommand::Reset, category: "SIM", title: "复位仿真".into(), subtitle: "reset".into(), shortcut: "R" },
            PaletteItem { cmd: PaletteCommand::StepOnce(1), category: "SIM", title: "单步 +1 帧".into(), subtitle: "step".into(), shortcut: "." },
            PaletteItem { cmd: PaletteCommand::StepOnce(5), category: "SIM", title: "单步 +5 帧".into(), subtitle: "step 5".into(), shortcut: "" },
            PaletteItem { cmd: PaletteCommand::SetSpeed(0.25), category: "SIM", title: "倍速 0.25×".into(), subtitle: "slow".into(), shortcut: "" },
            PaletteItem { cmd: PaletteCommand::SetSpeed(0.5), category: "SIM", title: "倍速 0.50×".into(), subtitle: "half".into(), shortcut: "" },
            PaletteItem { cmd: PaletteCommand::SetSpeed(1.0), category: "SIM", title: "倍速 1.00×".into(), subtitle: "normal".into(), shortcut: "" },
            PaletteItem { cmd: PaletteCommand::SetSpeed(2.0), category: "SIM", title: "倍速 2.00×".into(), subtitle: "fast".into(), shortcut: "" },
            PaletteItem { cmd: PaletteCommand::ToggleFog, category: "SIM", title: "切换大雾开关".into(), subtitle: "fog".into(), shortcut: "F" },
            PaletteItem { cmd: PaletteCommand::SelectAgent("demo_autopilot".into()), category: "MODE", title: "自动驾驶演示".into(), subtitle: "demo_autopilot".into(), shortcut: "" },
            PaletteItem { cmd: PaletteCommand::SelectAgent("manual_keyboard".into()), category: "MODE", title: "手动键盘驾驶".into(), subtitle: "manual_keyboard".into(), shortcut: "" },
            PaletteItem { cmd: PaletteCommand::SelectAgent("algo_v1_vision".into()), category: "MODE", title: "内置视觉 v1".into(), subtitle: "algo_v1_vision".into(), shortcut: "" },
            PaletteItem { cmd: PaletteCommand::SelectAgent("algo_v2_vision".into()), category: "MODE", title: "内置视觉 v2".into(), subtitle: "algo_v2_vision".into(), shortcut: "" },
            PaletteItem { cmd: PaletteCommand::SelectAgent("algo_v3_vision".into()), category: "MODE", title: "内置视觉 v3 (C1)".into(), subtitle: "algo_v3_vision".into(), shortcut: "" },
            PaletteItem { cmd: PaletteCommand::OpenTaskEditor, category: "TASK", title: "自定义时序任务…".into(), subtitle: "FRS-1 custom editor".into(), shortcut: "" },
            PaletteItem { cmd: PaletteCommand::OpenQrConsole, category: "QR", title: "二维码时序控制台…".into(), subtitle: "multi-board timeline round-robin".into(), shortcut: "" },
            PaletteItem { cmd: PaletteCommand::OpenRefereeReport, category: "REF", title: "打开裁判与精度报告…".into(), subtitle: "referee verdict events obb".into(), shortcut: "" },
            PaletteItem { cmd: PaletteCommand::SetCameraMode(CameraMode::FreeOrbit), category: "VIEW", title: "3D 轨道视角".into(), subtitle: "orbit".into(), shortcut: "" },
            PaletteItem { cmd: PaletteCommand::SetCameraMode(CameraMode::TopOrtho), category: "VIEW", title: "正交俯视".into(), subtitle: "top ortho".into(), shortcut: "V" },
            PaletteItem { cmd: PaletteCommand::SetCameraMode(CameraMode::FollowChase), category: "VIEW", title: "追车视角".into(), subtitle: "chase follow".into(), shortcut: "T" },
            PaletteItem { cmd: PaletteCommand::SetCameraMode(CameraMode::FollowTop), category: "VIEW", title: "俯视跟随".into(), subtitle: "follow top".into(), shortcut: "" },
            PaletteItem { cmd: PaletteCommand::ApplyCameraPreset(CameraPreset::FogZone), category: "CAM", title: "机位：大雾直道".into(), subtitle: "fog".into(), shortcut: "" },
            PaletteItem { cmd: PaletteCommand::ApplyCameraPreset(CameraPreset::Crosswalk), category: "CAM", title: "机位：斑马线".into(), subtitle: "crosswalk".into(), shortcut: "" },
            PaletteItem { cmd: PaletteCommand::ApplyCameraPreset(CameraPreset::HintBoard), category: "CAM", title: "机位：提示板".into(), subtitle: "hint qr".into(), shortcut: "" },
            PaletteItem { cmd: PaletteCommand::ApplyCameraPreset(CameraPreset::ParkingCorridor), category: "CAM", title: "机位：车位走廊".into(), subtitle: "parking".into(), shortcut: "" },
            PaletteItem { cmd: PaletteCommand::ResetCamera, category: "CAM", title: "复位全局相机".into(), subtitle: "reset camera".into(), shortcut: "" },
            PaletteItem { cmd: PaletteCommand::ClearTrail, category: "VIEW", title: "清空历史轨迹".into(), subtitle: "clear trail".into(), shortcut: "" },
            PaletteItem { cmd: PaletteCommand::Snapshot, category: "VIEW", title: "保存双视口截图".into(), subtitle: "snapshot jpg".into(), shortcut: "" },
            PaletteItem { cmd: PaletteCommand::StartProject, category: "NODE", title: "启动项目双端会话".into(), subtitle: "start project".into(), shortcut: "" },
            PaletteItem { cmd: PaletteCommand::StopProject, category: "NODE", title: "停止项目双端会话".into(), subtitle: "stop project".into(), shortcut: "" },
            PaletteItem { cmd: PaletteCommand::OpenNewNode("control".into()), category: "NODE", title: "登记控制端文件夹…".into(), subtitle: "new control".into(), shortcut: "" },
            PaletteItem { cmd: PaletteCommand::OpenNewNode("algorithm".into()), category: "NODE", title: "登记算法端文件夹…".into(), subtitle: "new algorithm".into(), shortcut: "" },
            PaletteItem { cmd: PaletteCommand::OpenSettings, category: "SYS", title: "车辆物理与 HIL 设置".into(), subtitle: "physics hil".into(), shortcut: "" },
            PaletteItem { cmd: PaletteCommand::ToggleDrawer, category: "UI", title: "折叠 / 展开侧边抽屉".into(), subtitle: "drawer panel".into(), shortcut: "[" },
            PaletteItem { cmd: PaletteCommand::OpenDrawer(DrawerTab::Monitor), category: "UI", title: "切换抽屉：运行监控与任务".into(), subtitle: "monitor task".into(), shortcut: "1" },
            PaletteItem { cmd: PaletteCommand::OpenDrawer(DrawerTab::Dynamics), category: "UI", title: "切换抽屉：动力学波形与雷达".into(), subtitle: "dynamics tof".into(), shortcut: "2" },
            PaletteItem { cmd: PaletteCommand::OpenDrawer(DrawerTab::Nodes), category: "UI", title: "切换抽屉：双端项目节点".into(), subtitle: "nodes control algo".into(), shortcut: "3" },
            PaletteItem { cmd: PaletteCommand::OpenDrawer(DrawerTab::Scenario), category: "UI", title: "切换抽屉：场景种子与传送".into(), subtitle: "scenario seed jump".into(), shortcut: "4" },
            PaletteItem { cmd: PaletteCommand::ToggleLogs, category: "UI", title: "折叠 / 展开日志控制台".into(), subtitle: "console logs".into(), shortcut: "L" },
        ];
        if let Some(track) = &self.track {
            for sp in &track.track.spawn_points {
                items.push(PaletteItem {
                    cmd: PaletteCommand::Teleport(sp.id.clone()),
                    category: "JUMP",
                    title: sp.label.clone(),
                    subtitle: sp.id.clone(),
                    shortcut: "",
                });
            }
        }
        for preset in &self.task_presets {
            items.push(PaletteItem {
                cmd: PaletteCommand::SetTaskPreset(preset.name.clone()),
                category: "TASK",
                title: preset.name.clone(),
                subtitle: preset.label.clone(),
                shortcut: "",
            });
        }
        items
    }

    fn execute_palette(&mut self, cmd: PaletteCommand) {
        let running = self.frame.as_ref().map(|f| f.running).unwrap_or(false);
        let fog_on = self.frame.as_ref().map(|f| f.fog_enabled).unwrap_or(true);
        match cmd {
            PaletteCommand::TogglePlay => {
                if self.ws_connected {
                    self.api.send_ws(serde_json::json!({"cmd": if running { "pause" } else { "play" }}));
                }
            }
            PaletteCommand::Reset => {
                if self.ws_connected {
                    self.api.send_ws(serde_json::json!({"cmd": "reset"}));
                }
            }
            PaletteCommand::StepOnce(n) => {
                if self.ws_connected {
                    self.api.send_ws(serde_json::json!({"cmd": "step_once", "count": n}));
                }
            }
            PaletteCommand::SetSpeed(s) => {
                self.time_scale = s;
                self.api.send_ws(serde_json::json!({"cmd": "set_time_scale", "time_scale": s}));
            }
            PaletteCommand::SelectAgent(id) => {
                self.api.send_ws(serde_json::json!({"cmd": "select_agent", "agent_id": id}));
            }
            PaletteCommand::Teleport(sid) => {
                self.api.send_ws(serde_json::json!({"cmd": "teleport", "spawn_id": sid}));
            }
            PaletteCommand::SetTaskPreset(name) => self.api.set_task_preset(&name),
            PaletteCommand::OpenTaskEditor => {
                self.task_editor = Some(TaskEditor::from_current(self.task.as_ref()));
            }
            PaletteCommand::OpenQrConsole => {
                self.qr_console.open_from(self.qr_state.as_ref());
                self.api.fetch_qr_boards();
            }
            PaletteCommand::OpenRefereeReport => {
                self.referee_dialog.open = true;
                self.api.fetch_referee_report();
            }
            PaletteCommand::SetCameraMode(m) => self.camera_mode = m,
            PaletteCommand::ApplyCameraPreset(p) => self.apply_camera_preset(p),
            PaletteCommand::ResetCamera => self.reset_view_camera(),
            PaletteCommand::ToggleFog => {
                self.api.send_ws(serde_json::json!({"cmd": "set_fog_enabled", "fog_enabled": !fog_on}));
            }
            PaletteCommand::ClearTrail => {
                if let Some(r) = self.renderer.as_mut() {
                    r.clear_trail();
                }
            }
            PaletteCommand::Snapshot => self.take_snapshots(),
            PaletteCommand::StartProject => {
                if !self.project_active() && !self.run.busy && self.ws_connected && self.connected {
                    self.run.busy = true;
                    self.run.logs.clear();
                    self.run.since = 0;
                    self.api.start_run(&self.selected_control, &self.selected_algorithm);
                }
            }
            PaletteCommand::StopProject => {
                if self.project_active() && !self.run.busy {
                    self.run.busy = true;
                    self.api.stop_run();
                }
            }
            PaletteCommand::OpenNewNode(role) => {
                self.wizard = Some(Wizard::new(&role));
            }
            PaletteCommand::OpenSettings => {
                self.settings.open = true;
                self.api.fetch_physics();
                self.api.fetch_hil_status();
            }
            PaletteCommand::ToggleDrawer => {
                self.prefs.drawer_open = !self.prefs.drawer_open;
                self.save_prefs();
            }
            PaletteCommand::OpenDrawer(tab) => {
                self.prefs.active_drawer = tab;
                self.prefs.drawer_open = true;
                self.save_prefs();
            }
            PaletteCommand::ToggleLogs => {
                self.prefs.show_logs = !self.prefs.show_logs;
                self.save_prefs();
            }
        }
    }

    fn handle_event(&mut self, ev: AppEvent) {
        match ev {
            AppEvent::BackendReady => self.connected = true,
            AppEvent::BackendFailed(msg) => {
                self.connected = false;
                self.toast(msg);
            }
            AppEvent::Ws(ok) => self.ws_connected = ok,
            AppEvent::Frame(frame) => {
                if frame.bay_numbers != self.bay_numbers {
                    self.bay_numbers = frame.bay_numbers.clone();
                    self.ensure_renderer(false);
                }
                self.update_run_stats(&frame);
                self.history.push(&frame);
                self.frame = Some(frame);
            }
            AppEvent::Track(track) => {
                let had_renderer = self.renderer.is_some();
                let h = if track.track.arena.inner_height_m > 0.1 {
                    track.track.arena.inner_height_m as f32
                } else {
                    2.4
                };
                if had_renderer {
                    let route = scene::build_demo_route(&track, h);
                    let zones = scene::build_zone_overlays(&track.track, self.current_stop_box(), h);
                    if let Some(renderer) = self.renderer.as_mut() {
                        renderer.update_route(&route);
                        renderer.update_zones(&zones);
                    }
                    self.track = Some(*track);
                } else {
                    self.track = Some(*track);
                    self.ensure_renderer(true);
                }
            }
            AppEvent::Catalog(catalog) => {
                if !catalog.control.iter().any(|n| n.id == self.selected_control) {
                    self.selected_control = catalog.control.first().map(|n| n.id.clone()).unwrap_or_default();
                }
                if !catalog.algorithm.iter().any(|n| n.id == self.selected_algorithm) {
                    self.selected_algorithm = catalog.algorithm.first().map(|n| n.id.clone()).unwrap_or_default();
                }
                self.catalog = Some(catalog);
            }
            AppEvent::Registered(result) => match result {
                Ok(node) => {
                    self.toast(format!("已登记节点：{}", node.name));
                    if node.role == "control" {
                        self.selected_control = node.id.clone();
                    } else {
                        self.selected_algorithm = node.id.clone();
                    }
                    self.save_prefs();
                    self.wizard = None;
                    self.api.fetch_catalog();
                }
                Err(err) => {
                    if let Some(w) = self.wizard.as_mut() {
                        w.error = Some(err);
                    } else {
                        self.toast(err);
                    }
                }
            },
            AppEvent::Updated(result) => match result {
                Ok(node) => {
                    self.toast(format!("已更新节点：{}", node.name));
                    self.wizard = None;
                    self.api.fetch_catalog();
                }
                Err(err) => {
                    if let Some(w) = self.wizard.as_mut() {
                        w.error = Some(err);
                    } else {
                        self.toast(err);
                    }
                }
            },
            AppEvent::Deleted(result) => {
                self.confirm_delete_node = None;
                match result {
                    Ok(()) => self.toast("已移除节点登记（源码未改动）"),
                    Err(err) => self.toast(err),
                }
                self.api.fetch_catalog();
            }
            AppEvent::BuildStarted(result) => {
                self.build.pending = false;
                match result {
                    Ok(job) => {
                        self.build.node_id = Some(job.node_id.clone());
                        self.build.job = Some(job);
                        self.build.logs.clear();
                        self.build.since = 0;
                        self.build.last_poll = Instant::now() - Duration::from_secs(1);
                        self.prefs.show_logs = true;
                        self.log_tab = LogTab::Build;
                    }
                    Err(err) => {
                        self.build_then_start = None;
                        self.toast(format!("无法开始构建：{err}"));
                    }
                }
            }
            AppEvent::BuildCancelDone(result) => match result {
                Ok(job) => {
                    self.build_then_start = None;
                    let id = job.id.clone();
                    self.build.job = Some(job);
                    self.toast("正在取消构建…");
                    self.build.last_poll = Instant::now() - Duration::from_secs(1);
                    self.api.poll_build(id, self.build.since);
                }
                Err(err) => self.toast(format!("取消失败：{err}")),
            },
            AppEvent::BuildLog(resp) => {
                self.build.logs.extend(resp.lines);
                if self.build.logs.len() > 2500 {
                    let drop = self.build.logs.len() - 2500;
                    self.build.logs.drain(0..drop);
                }
                self.build.since = resp.next;
                let was_running = self.build.job.as_ref().map(|j| j.status == "running").unwrap_or(false);
                let now_status = resp.job.status.clone();
                self.build.job = Some(resp.job);
                if was_running && now_status != "running" {
                    self.api.fetch_catalog();
                    if now_status == "succeeded" {
                        self.toast("构建成功");
                        if let Some((ctrl, algo)) = self.build_then_start.take() {
                            self.run.busy = true;
                            self.run.logs.clear();
                            self.run.since = 0;
                            self.api.start_run(&ctrl, &algo);
                        }
                    } else {
                        self.build_then_start = None;
                        if let Some(err) = self.build.job.as_ref().and_then(|j| j.error.clone()) {
                            self.toast(format!("构建未成功：{err}"));
                        }
                    }
                }
            }
            AppEvent::RunStarted(result) => {
                self.run.busy = false;
                match result {
                    Ok(status) => {
                        self.run.status = status;
                        self.run.logs.clear();
                        self.run.since = 0;
                        self.run.refresh_logs = true;
                        self.run.last_poll = Instant::now() - Duration::from_secs(1);
                        self.prefs.show_logs = true;
                        self.log_tab = LogTab::Run;
                        self.toast("项目节点会话已启动");
                    }
                    Err(err) => self.toast(format!("启动项目失败：{err}")),
                }
            }
            AppEvent::RunStopped(result) => {
                self.run.busy = false;
                match result {
                    Ok(status) => {
                        self.run.status = status;
                        self.run.last_poll = Instant::now() - Duration::from_secs(1);
                        self.toast("项目节点会话已停止");
                    }
                    Err(err) => self.toast(format!("停止失败：{err}")),
                }
            }
            AppEvent::RunLog(resp) => {
                let changed_run = resp.status.run_id != self.run.status.run_id;
                let prev_status = self.run.status.status.clone();
                self.run.status = resp.status;
                if changed_run {
                    self.run.logs.clear();
                    self.run.since = 0;
                    self.run.refresh_logs = true;
                    return;
                }
                self.run.logs.extend(resp.lines);
                if self.run.logs.len() > 2500 {
                    let drop = self.run.logs.len() - 2500;
                    self.run.logs.drain(0..drop);
                }
                self.run.since = resp.next;
                if prev_status == "running" && self.run.status.status == "failed" {
                    let msg = self.run.status.error.clone().unwrap_or_else(|| "外部节点异常退出".into());
                    self.toast(msg);
                }
            }
            AppEvent::Task(task) => {
                self.task = Some(*task);
                self.ensure_renderer(false);
            }
            AppEvent::TaskPresets(presets) => self.task_presets = presets,
            AppEvent::TaskSaved(result) => match result {
                Ok(task) => {
                    let name = if task.preset == "custom" {
                        "临时自定义时序".to_string()
                    } else {
                        task.preset.clone()
                    };
                    self.task = Some(*task);
                    self.task_editor = None;
                    self.confirm_delete_preset = None;
                    self.ensure_renderer(false);
                    self.api.fetch_task_presets();
                    self.api.fetch_qr_boards();
                    self.toast(format!("时序任务已更新：{name}"));
                }
                Err(err) => {
                    if let Some(ed) = self.task_editor.as_mut() {
                        ed.error = Some(err);
                    } else {
                        self.toast(format!("保存时序任务失败：{err}"));
                    }
                }
            },
            AppEvent::QrBoards(state) => {
                let rev = state.revision;
                let changed = self.qr_state.as_ref().map(|s| s.revision != rev).unwrap_or(true);
                self.qr_console.sync_from_state(&state, false);
                self.qr_state = Some(*state);
                if changed {
                    self.ensure_renderer(false);
                }
            }
            AppEvent::QrBoardsSaved(result) => match result {
                Ok(state) => {
                    let count = state.boards.iter().filter(|b| b.enabled).count();
                    self.qr_console.sync_from_state(&state, true);
                    self.qr_state = Some(*state);
                    self.ensure_renderer(false);
                    self.api.fetch_task();
                    self.toast(format!("二维码控制台已同步（启用 {count} 块）"));
                }
                Err(err) => {
                    self.qr_console.error = Some(err.clone());
                    self.toast(format!("二维码同步失败：{err}"));
                }
            },
            AppEvent::Physics(cfg) => {
                if !self.settings.draft_initialized {
                    self.settings.draft = cfg.params.clone();
                    self.settings.draft_initialized = true;
                }
                self.physics = Some(*cfg);
            }
            AppEvent::PhysicsSaved(result) => match result {
                Ok(cfg) => {
                    self.settings.draft = cfg.params.clone();
                    self.settings.draft_initialized = true;
                    self.physics = Some(*cfg);
                    self.toast("物理参数已应用");
                }
                Err(err) => self.toast(format!("更新物理参数失败：{err}")),
            },
            AppEvent::HilStatus(status) => {
                if !self.settings.delay_initialized {
                    self.settings.delay_ms = status.fpv.delay_ms;
                    self.settings.delay_initialized = true;
                }
                self.hil_status = Some(*status);
            }
            AppEvent::HilSaved(result) => match result {
                Ok(status) => {
                    self.settings.delay_ms = status.fpv.delay_ms;
                    self.settings.delay_initialized = true;
                    self.toast(format!("FPV 延迟已设为 {:.0} ms", status.fpv.delay_ms));
                    self.hil_status = Some(*status);
                }
                Err(err) => self.toast(format!("更新 FPV 延迟失败：{err}")),
            },
            AppEvent::Scenario(cfg) => {
                self.time_scale = cfg.time_scale.clamp(0.25, 4.0) as f32;
                self.scenario = cfg;
            }
            AppEvent::RefereeReport(rep) => {
                if rep.last_auto_pause_reason != self.last_auto_pause_reason {
                    if let Some(reason) = rep.last_auto_pause_reason.clone() {
                        self.toast(format!("已自动暂停：{reason}"));
                    }
                    self.last_auto_pause_reason = rep.last_auto_pause_reason.clone();
                }
                self.referee_report = Some(*rep);
            }
            AppEvent::RefereeExported(result) => match result {
                Ok(path) => self.toast(format!("已导出裁判报告：{path}")),
                Err(err) => self.toast(format!("导出裁判报告失败：{err}")),
            },
            AppEvent::VisionDebug(dbg) => {
                self.vision_debug = Some(*dbg);
            }
            AppEvent::FolderPicked(Some(path)) => {
                if let Some(w) = self.wizard.as_mut() {
                    w.apply_picked_folder(&path);
                }
            }
            AppEvent::FolderPicked(None) => {}
            AppEvent::SnapshotSaved(result) => match result {
                Ok(path) => self.toast(format!("已保存：{}", path.display())),
                Err(err) => self.toast(format!("保存失败：{err}")),
            },
            AppEvent::Notice(msg) => self.toast(msg),
        }
    }

    fn poll_timers(&mut self) {
        let now = Instant::now();
        if self.connected && now.duration_since(self.run.last_poll) >= Duration::from_millis(450) {
            self.run.last_poll = now;
            let since = if self.run.refresh_logs {
                self.run.refresh_logs = false;
                0
            } else {
                self.run.since
            };
            self.api.poll_run(since);
        }
        if self.connected && now.duration_since(self.last_task_poll) >= Duration::from_millis(700) {
            self.last_task_poll = now;
            self.api.fetch_task();
        }
        let qr_interval = if self.frame.as_ref().map(|f| f.running).unwrap_or(false) || self.qr_console.open {
            Duration::from_millis(450)
        } else {
            Duration::from_millis(1200)
        };
        if self.connected && now.duration_since(self.last_qr_poll) >= qr_interval {
            self.last_qr_poll = now;
            self.api.fetch_qr_boards();
        }
        let ref_interval = if self.frame.as_ref().map(|f| f.running).unwrap_or(false) || self.referee_dialog.open {
            Duration::from_millis(500)
        } else {
            Duration::from_millis(1500)
        };
        if self.connected && now.duration_since(self.last_referee_poll) >= ref_interval {
            self.last_referee_poll = now;
            self.api.fetch_referee_report();
        }
        let vision_agent = matches!(
            self.frame.as_ref().map(|f| f.agent_id.as_str()),
            Some("algo_v1_vision") | Some("algo_v2_vision") | Some("algo_v3_vision")
        );
        if self.connected && vision_agent && now.duration_since(self.last_vision_poll) >= Duration::from_millis(125) {
            self.last_vision_poll = now;
            self.api.fetch_vision_debug();
        } else if !vision_agent {
            self.vision_debug = None;
        }
        if let Some(job) = &self.build.job {
            if job.status == "running" && now.duration_since(self.build.last_poll) >= Duration::from_millis(280) {
                self.build.last_poll = now;
                self.api.poll_build(job.id.clone(), self.build.since);
            }
        }
        if self.prefs.show_logs
            && self.log_tab == LogTab::Backend
            && now.duration_since(self.last_backend_log_poll) >= Duration::from_secs(2)
        {
            self.last_backend_log_poll = now;
            self.refresh_backend_logs();
        }
    }

    fn send_manual_if_changed(&mut self, ctx: &egui::Context) {
        let manual = self.frame.as_ref().map(|f| f.agent_id == "manual_keyboard").unwrap_or(false);
        if !manual || ctx.wants_keyboard_input() || self.palette.open {
            if self.manual_last != (0.0, 0.0) {
                self.manual_last = (0.0, 0.0);
                self.api.send_ws(serde_json::json!({"cmd": "manual_input", "throttle": 0.0, "steer": 0.0}));
            }
            return;
        }
        let (throttle, steer) = ctx.input(|i| {
            let mut throttle = 0.0;
            let mut steer = 0.0;
            if i.key_down(egui::Key::W) || i.key_down(egui::Key::ArrowUp) {
                throttle += 1.0;
            }
            if i.key_down(egui::Key::S) || i.key_down(egui::Key::ArrowDown) {
                throttle -= 0.7;
            }
            if i.key_down(egui::Key::A) || i.key_down(egui::Key::ArrowLeft) {
                steer += 1.0;
            }
            if i.key_down(egui::Key::D) || i.key_down(egui::Key::ArrowRight) {
                steer -= 1.0;
            }
            (throttle as f32, steer as f32)
        });
        if (throttle - self.manual_last.0).abs() > 0.01 || (steer - self.manual_last.1).abs() > 0.01 {
            self.manual_last = (throttle, steer);
            self.api.send_ws(serde_json::json!({"cmd": "manual_input", "throttle": throttle, "steer": steer}));
        }
    }

    fn handle_shortcuts(&mut self, ctx: &egui::Context) {
        // Ctrl+K works anywhere to toggle the command palette.
        if ctx.input(|i| i.modifiers.command && i.key_pressed(egui::Key::K)) {
            self.palette.toggle();
            return;
        }

        let modal_open = self.palette.open
            || self.wizard.is_some()
            || self.task_editor.is_some()
            || self.qr_console.open
            || self.referee_dialog.open
            || self.settings.open
            || self.show_shortcuts;
        if ctx.wants_keyboard_input() || modal_open {
            return;
        }
        let running = self.frame.as_ref().map(|f| f.running).unwrap_or(false);
        let fog_on = self.frame.as_ref().map(|f| f.fog_enabled).unwrap_or(true);
        let (space, r_key, dot_key, v_key, t_key, f_key, l_key, lb, k1, k2, k3, k4) = ctx.input(|i| {
            (
                i.key_pressed(egui::Key::Space),
                i.key_pressed(egui::Key::R),
                i.key_pressed(egui::Key::Period),
                i.key_pressed(egui::Key::V),
                i.key_pressed(egui::Key::T),
                i.key_pressed(egui::Key::F),
                i.key_pressed(egui::Key::L),
                i.key_pressed(egui::Key::OpenBracket),
                i.key_pressed(egui::Key::Num1),
                i.key_pressed(egui::Key::Num2),
                i.key_pressed(egui::Key::Num3),
                i.key_pressed(egui::Key::Num4),
            )
        });
        if space && self.ws_connected {
            self.api.send_ws(serde_json::json!({"cmd": if running { "pause" } else { "play" }}));
        }
        if r_key && self.ws_connected {
            self.api.send_ws(serde_json::json!({"cmd": "reset"}));
        }
        if dot_key && self.ws_connected && !running {
            self.api.send_ws(serde_json::json!({"cmd": "step_once", "count": 1}));
        }
        if v_key {
            self.camera_mode = if self.camera_mode == CameraMode::TopOrtho {
                CameraMode::FreeOrbit
            } else {
                CameraMode::TopOrtho
            };
        }
        if t_key {
            self.camera_mode = if self.camera_mode == CameraMode::FollowChase {
                CameraMode::FreeOrbit
            } else {
                CameraMode::FollowChase
            };
        }
        if f_key && self.ws_connected {
            self.api.send_ws(serde_json::json!({"cmd": "set_fog_enabled", "fog_enabled": !fog_on}));
        }
        if l_key {
            self.prefs.show_logs = !self.prefs.show_logs;
            self.save_prefs();
        }
        if lb {
            self.prefs.drawer_open = !self.prefs.drawer_open;
            self.save_prefs();
        }
        for (pressed, tab) in [
            (k1, DrawerTab::Monitor),
            (k2, DrawerTab::Dynamics),
            (k3, DrawerTab::Nodes),
            (k4, DrawerTab::Scenario),
        ] {
            if pressed {
                self.prefs.active_drawer = tab;
                self.prefs.drawer_open = true;
                self.save_prefs();
            }
        }
    }

    fn ui_top(&mut self, ctx: &egui::Context) {
        egui::TopBottomPanel::top("topbar")
            .exact_height(40.0)
            .frame(
                egui::Frame::NONE
                    .fill(BG_BASE)
                    .stroke(Stroke::new(1.0_f32, BORDER_SUBTLE))
                    .inner_margin(Margin::symmetric(12, 0)),
            )
            .show(ctx, |ui| {
                ui.horizontal_centered(|ui| {
                    ui.spacing_mut().item_spacing.x = 7.0;

                    // Zone 1: Minimal brand + live connection dot
                    ui.label(
                        RichText::new("FOG·SIM")
                            .font(FontId::new(12.5, FontFamily::Monospace))
                            .strong()
                            .color(TEXT_PRIMARY),
                    );
                    let (dot, tip) = if self.ws_connected && self.connected {
                        (OK, "后端与 WebSocket 已连接")
                    } else if self.connected {
                        (WARN, "后端在线，WebSocket 重连中…")
                    } else {
                        (DANGER, "等待后端启动…")
                    };
                    let (dr, dresp) = ui.allocate_exact_size(Vec2::new(10.0, 10.0), Sense::hover());
                    ui.painter().circle_filled(dr.center(), 3.4, dot);
                    dresp.on_hover_text(tip);
                    thin_vsep(ui);

                    // Zone 2: Transport controls
                    let frame = self.frame.clone();
                    let running = frame.as_ref().map(|f| f.running).unwrap_or(false);
                    let completed = frame.as_ref().map(|f| f.dwell_status == "completed").unwrap_or(false);
                    let play_label = if running { "暂停" } else if completed { "重播" } else { "开始" };
                    if ui.add_enabled(self.ws_connected, primary_button(play_label)).on_hover_text("开始/暂停 (Space)").clicked() {
                        self.api.send_ws(serde_json::json!({"cmd": if running { "pause" } else { "play" }}));
                    }
                    if ui.add_enabled(self.ws_connected, |ui: &mut egui::Ui| icon_button(ui, Icon::Reset, false, "复位 (R)")).clicked() {
                        self.api.send_ws(serde_json::json!({"cmd": "reset"}));
                    }
                    if ui.add_enabled(self.ws_connected && !running, |ui: &mut egui::Ui| icon_button(ui, Icon::Step, false, "单步 +1 帧 (.)")).clicked() {
                        self.api.send_ws(serde_json::json!({"cmd": "step_once", "count": 1}));
                    }
                    egui::ComboBox::from_id_salt("speed-scale")
                        .selected_text(RichText::new(format!("{:.2}×", self.time_scale)).font(FontId::new(11.0, FontFamily::Monospace)))
                        .width(56.0)
                        .show_ui(ui, |ui| {
                            for scale in [0.25_f32, 0.5, 1.0, 2.0] {
                                if ui.selectable_label((self.time_scale - scale).abs() < 0.05, format!("{scale:.2}×")).clicked() {
                                    self.time_scale = scale;
                                    self.api.send_ws(serde_json::json!({"cmd": "set_time_scale", "time_scale": scale}));
                                }
                            }
                        });
                    thin_vsep(ui);

                    // Zone 3: Mode, Bay, and unified Environment popover
                    let active = if self.project_active() {
                        "project"
                    } else if self.run.status.status == "failed" {
                        "project_failed"
                    } else {
                        frame.as_ref().map(|f| f.agent_id.as_str()).unwrap_or("demo_autopilot")
                    };
                    let mode_text = match active {
                        "project" => "项目节点",
                        "project_failed" => "节点异常",
                        "manual_keyboard" => "手动键盘",
                        "algo_v1_vision" => "视觉 v1",
                        "algo_v2_vision" => "视觉 v2",
                        "algo_v3_vision" => "视觉 v3",
                        "external_hil" => "外部联调",
                        _ => "演示自动",
                    };
                    egui::ComboBox::from_id_salt("agent-mode")
                        .selected_text(mode_text)
                        .width(92.0)
                        .show_ui(ui, |ui| {
                            for (id, label) in [
                                ("demo_autopilot", "自动驾驶演示"),
                                ("manual_keyboard", "手动键盘"),
                                ("algo_v1_vision", "内置视觉 v1"),
                                ("algo_v2_vision", "内置视觉 v2"),
                                ("algo_v3_vision", "内置视觉 v3"),
                            ] {
                                if ui.selectable_label(active == id, label).clicked() && active != id {
                                    self.api.send_ws(serde_json::json!({"cmd": "select_agent", "agent_id": id}));
                                    self.run.logs.clear();
                                    self.run.since = 0;
                                }
                            }
                        });

                    let target_bay = frame.as_ref().map(|f| f.target_bay.clone()).unwrap_or_else(|| "4".into());
                    egui::ComboBox::from_id_salt("bay")
                        .selected_text(format!("{target_bay} 号位"))
                        .width(66.0)
                        .show_ui(ui, |ui| {
                            for bay in ["1", "4", "2", "3"] {
                                if ui.selectable_label(target_bay == bay, format!("{bay} 号位")).clicked() && target_bay != bay {
                                    self.api.send_ws(serde_json::json!({"cmd": "set_target_bay", "target_bay": bay}));
                                    self.api.fetch_track();
                                }
                            }
                        });

                    let fog_on = frame.as_ref().map(|f| f.fog_enabled).unwrap_or(true);
                    ui.menu_button(RichText::new("环境 ▾").size(12.0).color(TEXT_SECONDARY), |ui| {
                        ui.set_min_width(180.0);
                        let mut fog = fog_on;
                        ui.horizontal(|ui| {
                            ui.label(RichText::new("大雾开关 (F)").size(12.0).color(TEXT_PRIMARY));
                            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                if toggle_switch(ui, &mut fog).changed() {
                                    self.api.send_ws(serde_json::json!({"cmd": "set_fog_enabled", "fog_enabled": fog}));
                                }
                            });
                        });
                        if let Some(track) = &self.track {
                            if !track.track.spawn_points.is_empty() {
                                hairline(ui);
                                ui.label(RichText::new("检查点传送").size(10.5).color(TEXT_MUTED));
                                let cur_spawn = frame.as_ref().map(|f| f.spawn_id.as_str()).unwrap_or("");
                                for sp in &track.track.spawn_points {
                                    let short = sp.label.split('（').next().unwrap_or(&sp.label);
                                    if ui.selectable_label(cur_spawn == sp.id, short).clicked() {
                                        self.api.send_ws(serde_json::json!({"cmd": "teleport", "spawn_id": sp.id}));
                                        ui.close_menu();
                                    }
                                }
                            }
                        }
                        hairline(ui);
                        if ui.button("场景与种子设置…").clicked() {
                            self.prefs.active_drawer = DrawerTab::Scenario;
                            self.prefs.drawer_open = true;
                            self.save_prefs();
                            ui.close_menu();
                        }
                    });

                    // Right zone: QR Console trigger + OpenCode command search pill
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        ui.spacing_mut().item_spacing.x = 8.0;

                        let qr_count = self.qr_state.as_ref().map(|s| s.boards.iter().filter(|b| b.enabled).count()).unwrap_or(1);
                        let qr_btn = egui::Button::new(
                            RichText::new(format!("QR · {qr_count}"))
                                .font(FontId::new(11.0, FontFamily::Monospace))
                                .color(if self.qr_console.open { ACCENT } else { TEXT_SECONDARY }),
                        )
                        .fill(if self.qr_console.open { BG_ELEVATED } else { Color32::TRANSPARENT })
                        .stroke(Stroke::new(1.0_f32, if self.qr_console.open { ACCENT } else { BORDER_SUBTLE }))
                        .corner_radius(CornerRadius::same(4));
                        if ui.add(qr_btn).on_hover_text("打开二维码时序控制台").clicked() {
                            if self.qr_console.open {
                                self.qr_console.open = false;
                            } else {
                                self.qr_console.open_from(self.qr_state.as_ref());
                                self.api.fetch_qr_boards();
                            }
                        }

                        let (pal_rect, pal_resp) = ui.allocate_exact_size(Vec2::new(176.0, 24.0), Sense::click());
                        let pal_bg = if pal_resp.hovered() { BG_HOVER } else { BG_VOID };
                        let pal_stroke = if pal_resp.hovered() { BORDER_STRONG } else { BORDER_SUBTLE };
                        ui.painter().rect_filled(pal_rect, CornerRadius::same(4), pal_bg);
                        ui.painter().rect_stroke(pal_rect, CornerRadius::same(4), Stroke::new(1.0_f32, pal_stroke), egui::StrokeKind::Inside);
                        let icon_rect = egui::Rect::from_center_size(
                            egui::pos2(pal_rect.left() + 14.0, pal_rect.center().y),
                            Vec2::new(14.0, 14.0),
                        );
                        paint_icon(ui.painter(), icon_rect, Icon::Search, TEXT_MUTED);
                        ui.painter().text(
                            egui::pos2(pal_rect.left() + 26.0, pal_rect.center().y),
                            Align2::LEFT_CENTER,
                            "命令与跳转…",
                            FontId::new(11.0, FontFamily::Proportional),
                            TEXT_MUTED,
                        );
                        ui.painter().text(
                            egui::pos2(pal_rect.right() - 8.0, pal_rect.center().y),
                            Align2::RIGHT_CENTER,
                            "Ctrl+K",
                            FontId::new(10.0, FontFamily::Monospace),
                            TEXT_MUTED,
                        );
                        if pal_resp.on_hover_text("命令面板 (Ctrl+K)").clicked() {
                            self.palette.toggle();
                        }
                    });
                });
            });
    }

    fn ui_activity_rail(&mut self, ctx: &egui::Context) {
        egui::SidePanel::left("activity-rail")
            .resizable(false)
            .exact_width(44.0)
            .frame(
                egui::Frame::NONE
                    .fill(BG_BASE)
                    .stroke(Stroke::new(1.0_f32, BORDER_SUBTLE))
                    .inner_margin(Margin::symmetric(4, 8)),
            )
            .show(ctx, |ui| {
                ui.vertical_centered(|ui| {
                    ui.spacing_mut().item_spacing.y = 6.0;
                    let nodes_badge = if self.project_active() {
                        Some(OK)
                    } else if self.run.status.status == "failed" {
                        Some(DANGER)
                    } else {
                        None
                    };
                    for (tab, icon, badge, tip) in [
                        (DrawerTab::Monitor, Icon::Activity, None, "运行监控与任务 (1)"),
                        (DrawerTab::Dynamics, Icon::Waveform, None, "动力学波形与雷达 (2)"),
                        (DrawerTab::Nodes, Icon::Nodes, nodes_badge, "双端项目节点 (3)"),
                        (DrawerTab::Scenario, Icon::Compass, None, "场景种子与传送 (4)"),
                    ] {
                        let active = self.prefs.drawer_open && self.prefs.active_drawer == tab;
                        if rail_icon_button(ui, icon, active, badge, tip).clicked() {
                            if active {
                                self.prefs.drawer_open = false;
                            } else {
                                self.prefs.active_drawer = tab;
                                self.prefs.drawer_open = true;
                            }
                            self.save_prefs();
                        }
                    }

                    ui.with_layout(Layout::bottom_up(Align::Center), |ui| {
                        ui.spacing_mut().item_spacing.y = 6.0;
                        if rail_icon_button(ui, Icon::Help, self.show_shortcuts, None, "快捷键说明 (?)").clicked() {
                            self.show_shortcuts = !self.show_shortcuts;
                        }
                        if rail_icon_button(ui, Icon::Sliders, self.settings.open, None, "车辆物理与 HIL 设置").clicked() {
                            self.settings.open = true;
                            self.api.fetch_physics();
                            self.api.fetch_hil_status();
                        }
                        let build_running = self.build.job.as_ref().map(|j| j.status == "running").unwrap_or(false);
                        let console_badge = if build_running {
                            Some(ACCENT)
                        } else if self.project_active() {
                            Some(OK)
                        } else {
                            None
                        };
                        if rail_icon_button(ui, Icon::Console, self.prefs.show_logs, console_badge, "日志控制台 (L)").clicked() {
                            self.prefs.show_logs = !self.prefs.show_logs;
                            self.save_prefs();
                        }
                        let qr_count = self.qr_state.as_ref().map(|s| s.boards.iter().filter(|b| b.enabled).count()).unwrap_or(1);
                        let qr_badge = if self.qr_console.dirty || qr_count > 1 {
                            Some(ACCENT)
                        } else {
                            None
                        };
                        if rail_icon_button(ui, Icon::QrCode, self.qr_console.open, qr_badge, "二维码时序控制台").clicked() {
                            if self.qr_console.open {
                                self.qr_console.open = false;
                            } else {
                                self.qr_console.open_from(self.qr_state.as_ref());
                                self.api.fetch_qr_boards();
                            }
                        }
                    });
                });
            });
    }

    fn ui_drawer(&mut self, ctx: &egui::Context) {
        if !self.prefs.drawer_open {
            return;
        }
        let title = match self.prefs.active_drawer {
            DrawerTab::Monitor => "运行监控",
            DrawerTab::Dynamics => "动力学波形",
            DrawerTab::Nodes => "项目节点",
            DrawerTab::Scenario => "场景与复现",
        };
        egui::SidePanel::left("drawer")
            .resizable(true)
            .default_width(292.0)
            .width_range(248.0..=360.0)
            .frame(
                egui::Frame::NONE
                    .fill(BG_BASE)
                    .stroke(Stroke::new(1.0_f32, BORDER_SUBTLE))
                    .inner_margin(Margin::symmetric(14, 10)),
            )
            .show(ctx, |ui| {
                let inner_w = ui.available_width().max(200.0);
                ui.set_min_width(inner_w);
                ui.set_max_width(inner_w);
                ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Truncate);

                ui.allocate_ui_with_layout(
                    Vec2::new(inner_w, 22.0),
                    Layout::left_to_right(Align::Center),
                    |ui| {
                        ui.set_max_width(inner_w);
                        ui.add(egui::Label::new(RichText::new(title).size(12.5).strong().color(TEXT_PRIMARY)).truncate());
                        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                            if ui.add(ghost_button("×")).on_hover_text("折叠侧边抽屉 ([)").clicked() {
                                self.prefs.drawer_open = false;
                                self.save_prefs();
                            }
                        });
                    },
                );
                ui.add_space(4.0);
                let (line, _) = ui.allocate_exact_size(Vec2::new(inner_w, 1.0), Sense::hover());
                ui.painter().rect_filled(line, 0.0, BORDER_SUBTLE);
                ui.add_space(10.0);

                let scroll_h = ui.available_height().max(40.0);
                ui.allocate_ui_with_layout(
                    Vec2::new(inner_w, scroll_h),
                    Layout::top_down(Align::LEFT),
                    |ui| {
                        ui.set_max_width(inner_w);
                        ui.set_clip_rect(ui.max_rect().intersect(ui.clip_rect()));
                        egui::ScrollArea::vertical()
                            .id_salt("drawer-scroll")
                            .max_width(inner_w)
                            .auto_shrink([false, false])
                            .show(ui, |ui| {
                                ui.set_max_width(inner_w);
                                match self.prefs.active_drawer {
                                    DrawerTab::Monitor => self.ui_drawer_monitor(ui),
                                    DrawerTab::Dynamics => self.ui_drawer_dynamics(ui),
                                    DrawerTab::Nodes => self.ui_drawer_nodes(ui),
                                    DrawerTab::Scenario => self.ui_drawer_scenario(ui),
                                }
                                ui.add_space(12.0);
                            });
                    },
                );
            });
    }

    fn ui_drawer_nodes(&mut self, ui: &mut egui::Ui) {
        let catalog = self.catalog.clone();
        let active = self.project_active();
        let busy = self.run.busy;
        let mut prefs_dirty = false;

        for (idx, role) in ["control", "algorithm"].iter().enumerate() {
            if idx > 0 {
                hairline(ui);
            }
            let title = if *role == "control" {
                "控制端 · UDP+TCP"
            } else {
                "算法端 · TCP+CAM"
            };
            flat_section(ui, title);

            let list = catalog
                .as_ref()
                .map(|c| if *role == "control" { c.control.clone() } else { c.algorithm.clone() })
                .unwrap_or_default();
            let selected = if *role == "control" {
                &mut self.selected_control
            } else {
                &mut self.selected_algorithm
            };
            let prev_sel = selected.clone();
            egui::ComboBox::from_id_salt(format!("node-{role}"))
                .selected_text(
                    list.iter()
                        .find(|n| &n.id == selected)
                        .map(|n| n.name.clone())
                        .unwrap_or_else(|| "（无可用节点）".into()),
                )
                .truncate()
                .width(ui.available_width())
                .show_ui(ui, |ui| {
                    for node in &list {
                        let label = if node.builtin { format!("{} · 内置", node.name) } else { node.name.clone() };
                        ui.selectable_value(selected, node.id.clone(), label);
                    }
                });
            if *selected != prev_sel {
                prefs_dirty = true;
            }
            let selected_id = selected.clone();
            if let Some(node) = list.iter().find(|n| n.id == selected_id) {
                ui.add_space(2.0);
                ui.add(
                    egui::Label::new(
                        RichText::new(&node.folder)
                            .font(FontId::new(10.0, FontFamily::Monospace))
                            .color(TEXT_MUTED),
                    )
                    .truncate(),
                )
                .on_hover_text(&node.folder);

                let (build_text, bcol) = match node.build.kind.as_str() {
                    "cmake" => {
                        let ok = node.has_artifact;
                        (
                            format!("CMake · {}", if ok { "已构建" } else { "未构建" }),
                            if ok { OK } else { WARN },
                        )
                    }
                    _ => ("免构建".into(), OK),
                };
                ui.horizontal(|ui| {
                    status_dot(ui, bcol, &build_text, TEXT_SECONDARY);
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        if !node.builtin {
                            if self.confirm_delete_node.as_deref() == Some(&node.id) {
                                if ui.add(danger_button("确认")).clicked() {
                                    self.api.delete_node(&node.id);
                                }
                                if ui.add(ghost_button("取消")).clicked() {
                                    self.confirm_delete_node = None;
                                }
                            } else if ui.add(ghost_button("移除")).clicked() {
                                self.confirm_delete_node = Some(node.id.clone());
                            }
                            if ui.add(ghost_button("编辑")).clicked() {
                                self.wizard = Some(Wizard::from_node(node));
                            }
                        }
                        let can_build = node.build.kind != "none" && !self.build.pending;
                        if can_build && ui.add(ghost_button("构建")).clicked() {
                            self.build.pending = true;
                            self.api.start_build(&node.id);
                        }
                    });
                });
            }
            if ui.add(ghost_button("+ 登记文件夹节点…")).clicked() {
                self.wizard = Some(Wizard::new(role));
            }
        }
        if prefs_dirty {
            self.save_prefs();
        }

        hairline(ui);
        flat_section(ui, "双端运行会话");
        let (run_text, run_color) = match self.run.status.status.as_str() {
            "running" => ("运行中", OK),
            "starting" => ("启动中", WARN),
            "failed" => ("异常退出", DANGER),
            "stopped" => ("已停止", TEXT_SECONDARY),
            _ => ("空闲", TEXT_MUTED),
        };
        ui.horizontal(|ui| {
            ui.label(RichText::new("会话状态").size(11.5).color(TEXT_SECONDARY));
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                status_dot(ui, run_color, run_text, if self.run.status.status == "failed" { DANGER } else { TEXT_PRIMARY });
            });
        });
        if let Some(err) = &self.run.status.error {
            ui.add_space(2.0);
            ui.add(egui::Label::new(RichText::new(err).small().color(DANGER)).wrap());
        }
        if !self.run.status.ports.is_empty() {
            let p = &self.run.status.ports;
            ui.add_space(4.0);
            ui.horizontal_wrapped(|ui| {
                port_badge(ui, "UDP", p.get("sim_udp").copied().unwrap_or(0));
                port_badge(ui, "TCP", p.get("link").copied().unwrap_or(0));
                port_badge(ui, "CAM", p.get("camera").copied().unwrap_or(0));
            });
        }
        ui.add_space(6.0);
        ui.horizontal_wrapped(|ui| {
            let can_start = !active && !busy && self.ws_connected && self.connected;
            if ui.add_enabled(can_start, primary_button("启动项目")).clicked() {
                self.run.busy = true;
                self.run.logs.clear();
                self.run.since = 0;
                self.api.start_run(&self.selected_control, &self.selected_algorithm);
            }
            if ui.add_enabled(can_start && !self.build.pending, egui::Button::new("构建并启动")).clicked() {
                let need_build = catalog
                    .as_ref()
                    .and_then(|c| c.control.iter().find(|n| n.id == self.selected_control))
                    .map(|n| n.build.kind == "cmake" && !n.has_artifact)
                    .unwrap_or(false);
                if need_build {
                    self.build.pending = true;
                    self.build_then_start = Some((self.selected_control.clone(), self.selected_algorithm.clone()));
                    self.api.start_build(&self.selected_control);
                } else {
                    self.run.busy = true;
                    self.run.logs.clear();
                    self.run.since = 0;
                    self.api.start_run(&self.selected_control, &self.selected_algorithm);
                }
            }
            if active && ui.add_enabled(!busy, danger_button("停止")).clicked() {
                self.run.busy = true;
                self.api.stop_run();
            }
            if ui.add_enabled(!busy, ghost_button("刷新")).clicked() {
                self.api.fetch_catalog();
            }
        });
        if active {
            ui.add_space(6.0);
            let control = self.run.status.control.clone().unwrap_or_default();
            let algorithm = self.run.status.algorithm.clone().unwrap_or_default();
            kv_row(ui, "控制", &self.node_name("control", &control));
            kv_row(ui, "算法", &self.node_name("algorithm", &algorithm));
        }
    }

    fn ui_drawer_monitor(&mut self, ui: &mut egui::Ui) {
        if let Some(f) = self.frame.clone() {
            let (status_txt, status_col, is_fault) = if f.pedestrian_hit {
                ("撞人!", DANGER, true)
            } else if f.obstacle_hit {
                ("撞障!", DANGER, true)
            } else if !f.in_bounds {
                ("越界!", DANGER, true)
            } else if f.demo_stage.contains("礼让行人") {
                ("礼让行人", INFO, false)
            } else if f.traction_limited {
                ("打滑", WARN, false)
            } else if f.on_low_mound {
                ("矮丘", WARN, false)
            } else if f.on_bumpy_road {
                ("颠簸", WARN, false)
            } else {
                ("界内", OK, false)
            };

            ui.horizontal(|ui| {
                if is_fault {
                    status_pill(ui, status_txt, status_col);
                } else {
                    status_dot(ui, status_col, status_txt, TEXT_PRIMARY);
                }
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    ui.label(
                        RichText::new(format!("t={:.1}s", f.time_s))
                            .font(FontId::new(11.0, FontFamily::Monospace))
                            .color(TEXT_MUTED),
                    );
                });
            });
            ui.add_space(8.0);

            // Borderless 3-column KPI strip
            ui.columns(3, |cols| {
                metric_col(&mut cols[0], "车速", &format!("{:.2}", f.v_mps), "m/s", TEXT_PRIMARY);
                metric_col(&mut cols[1], "转角", &format!("{:+.1}", f.steer_deg), "°", TEXT_PRIMARY);
                let tof_col = if f.tof_min_range_m < 0.35 {
                    DANGER
                } else if f.tof_min_range_m < 1.15 {
                    WARN
                } else {
                    TEXT_PRIMARY
                };
                metric_col(&mut cols[2], "ToF", &format!("{:.2}", f.tof_min_range_m), "m", tof_col);
            });
            ui.add_space(8.0);
            slim_progress_bar(
                ui,
                (f.demo_progress_pct / 100.0) as f32,
                ACCENT,
                Some(&format!("{} · {:.0}%", f.demo_stage, f.demo_progress_pct)),
            );

            hairline(ui);

            let clr = if f.min_obstacle_clearance_m < 5.0 {
                format!("{:.2}m", f.min_obstacle_clearance_m)
            } else {
                "--".into()
            };
            let ped = match f.pedestrian_state.as_str() {
                "crossing" => "横穿中",
                "crossed" => "已通过",
                _ => "等待",
            };
            let bay_info = if f.bay_numbers.is_empty() {
                format!("{} 号位", f.target_bay)
            } else {
                format!("{} 号 · [{}]", f.target_bay, f.bay_numbers.join(" "))
            };
            kv_row(ui, "位置 / 航向", &format!("({:.2}, {:.2}) {:.0}°", f.x_m, f.y_m, f.yaw_rad.to_degrees()));
            kv_row(ui, "雾浓度 / 障隙", &format!("{:.2} · {clr}", f.fog_alpha));
            kv_row(ui, "行人状态", &format!("{ped}{}", if f.pedestrian_yielded { " · 已礼让" } else { "" }));
            kv_row(ui, "车位 / 牌阵", &bay_info);

            if f.dwell_status == "counting" {
                ui.add_space(6.0);
                slim_progress_bar(
                    ui,
                    1.0 - (f.dwell_remaining_s / 2.0) as f32,
                    INFO,
                    Some(&format!("停靠倒计时 {:.1}s", f.dwell_remaining_s)),
                );
            } else if f.dwell_status == "completed" {
                ui.add_space(6.0);
                status_pill(ui, "DWELL COMPLETED", OK);
            }
        } else {
            ui.label(RichText::new("等待状态帧…").color(TEXT_MUTED));
        }

        hairline(ui);

        // Flat FRS-1 timing task block (single console link)
        let cur = self.task.clone();
        ui.horizontal(|ui| {
            ui.label(RichText::new("时序任务").size(11.5).strong().color(TEXT_SECONDARY));
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                if ui.add(ghost_button("控制台 ↗")).on_hover_text("打开多牌与时间轴/轮播控制台").clicked() {
                    self.qr_console.open_from(self.qr_state.as_ref());
                    self.api.fetch_qr_boards();
                }
            });
        });
        ui.add_space(4.0);

        let cur_preset = cur.as_ref().map(|t| t.preset.as_str()).unwrap_or("wait_final_forward");
        let selected_label = cur
            .as_ref()
            .map(|t| if t.label.is_empty() { t.preset.clone() } else { format!("{} · {}", t.preset, t.label) })
            .unwrap_or_else(|| "加载中…".into());
        egui::ComboBox::from_id_salt("task-preset")
            .selected_text(selected_label)
            .truncate()
            .width(ui.available_width())
            .show_ui(ui, |ui| {
                if self.task_presets.is_empty() {
                    for name in ["wait_final_forward", "wait_final_reverse", "wait_sideB_forward", "wait_sideA_reverse"] {
                        if ui.selectable_label(cur_preset == name, name).clicked() && cur_preset != name {
                            self.api.set_task_preset(name);
                        }
                    }
                } else {
                    for item in &self.task_presets {
                        let tag = if item.builtin { "" } else { " [自]" };
                        let text = format!("{}{tag} · {}", item.name, item.label);
                        if ui.selectable_label(cur_preset == item.name, text).clicked() && cur_preset != item.name {
                            self.api.set_task_preset(&item.name);
                        }
                    }
                }
            });

        if let Some(t) = cur {
            if !t.builtin && t.preset != "custom" {
                ui.horizontal(|ui| {
                    if self.confirm_delete_preset.as_deref() == Some(&t.preset) {
                        if ui.add(danger_button("确认删除")).clicked() {
                            self.api.delete_task_preset(&t.preset);
                        }
                        if ui.add(ghost_button("取消")).clicked() {
                            self.confirm_delete_preset = None;
                        }
                    } else if ui.add(ghost_button("删除此预设")).clicked() {
                        self.confirm_delete_preset = Some(t.preset.clone());
                    }
                });
            }
            if t.matrix.len() >= 21 {
                ui.add_space(6.0);
                ui.horizontal(|ui| {
                    draw_hint_matrix(ui, &t.matrix, 68.0);
                    let steps_w = (ui.available_width() - 74.0).max(80.0);
                    ui.allocate_ui_with_layout(
                        Vec2::new(steps_w, 68.0),
                        Layout::top_down(Align::LEFT),
                        |ui| {
                            ui.set_max_width(steps_w);
                            ui.spacing_mut().item_spacing.y = 2.0;
                            let mode_txt = if t.plan.park_mode == "reverse" { "倒车" } else { "正向" };
                            ui.add(
                                egui::Label::new(
                                    RichText::new(format!("0x{:02X} · {mode_txt}", t.plan.board_id & 0xFF))
                                        .font(FontId::new(10.0, FontFamily::Monospace))
                                        .color(TEXT_MUTED),
                                )
                                .truncate(),
                            );
                            for (i, step) in t.ledger.steps.iter().enumerate() {
                                let (mark, col) = match step.state.as_str() {
                                    "done" => ("✓", OK),
                                    "active" => ("▸", ACCENT),
                                    _ => ("·", TEXT_MUTED),
                                };
                                let text = match step.action.as_str() {
                                    "wait" => format!("{mark} {}. 等待 {:.1}s", i + 1, step.duration_s),
                                    "side_stop" => format!("{mark} {}. {} 侧停 {:.1}s", i + 1, step.target, step.duration_s),
                                    _ => format!("{mark} {}. 入 {} 号位", i + 1, step.target),
                                };
                                ui.add(egui::Label::new(RichText::new(text).size(11.5).color(col)).truncate());
                            }
                        },
                    );
                });
            }
            if t.ledger.done {
                ui.add_space(6.0);
                status_pill(ui, "TASK DONE", OK);
            } else if let Some(a) = t.ledger.steps.get(t.ledger.step_index) {
                if a.duration_s > 0.0 {
                    ui.add_space(6.0);
                    slim_progress_bar(
                        ui,
                        (t.ledger.step_elapsed_s / a.duration_s) as f32,
                        INFO,
                        Some(&format!("计时 {:.1}/{:.1}s", t.ledger.step_elapsed_s, a.duration_s)),
                    );
                }
            }
            for v in &t.ledger.violations {
                ui.add(egui::Label::new(RichText::new(format!("违规：{v}")).small().color(DANGER)).wrap());
            }
        }

        // Authoritative backend referee summary & history ledger
        if let Some(f) = self.frame.clone() {
            hairline(ui);
            ui.horizontal(|ui| {
                ui.label(RichText::new("本轮评估").size(11.5).strong().color(TEXT_SECONDARY));
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if ui.add(ghost_button("裁判报告 ↗")).on_hover_text("查看 8 项检查清单、OBB 入库图与双时钟事件流").clicked() {
                        self.referee_dialog.open = true;
                        self.api.fetch_referee_report();
                    }
                });
            });
            ui.add_space(4.0);
            let (verdict, vcol) = self.current_verdict(&f);
            let active_profile = self.referee_report.as_ref().map(|r| r.profile.as_str()).unwrap_or("standard");
            ui.horizontal(|ui| {
                status_dot(ui, vcol, verdict, TEXT_PRIMARY);
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    for (prof, lbl) in [("strict", "严格"), ("standard", "标准")] {
                        if ui.selectable_label(active_profile == prof, lbl).clicked() && active_profile != prof {
                            self.api.set_referee_profile(prof);
                        }
                    }
                });
            });
            ui.add_space(4.0);
            let mut auto_pause = self.referee_report.as_ref().map(|r| r.auto_pause_on_violation).unwrap_or(false);
            ui.horizontal(|ui| {
                ui.add(egui::Label::new(RichText::new("违规自动暂停").size(11.0).color(TEXT_SECONDARY)).truncate());
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if toggle_switch(ui, &mut auto_pause).changed() {
                        self.api.set_referee_auto_pause(auto_pause);
                    }
                });
            });
            ui.add_space(4.0);
            if let Some(rep) = self.referee_report.as_ref() {
                kv_row(
                    ui,
                    "扇区 / 违规 / 警告",
                    &format!("{}/{} · {} / {}", rep.sectors_visited, rep.sectors_total, rep.violation_count, rep.warning_count),
                );
                let clr_txt = if rep.collisions.min_fog_clearance_m < 5.0 {
                    format!("{:.0}mm", rep.collisions.min_fog_clearance_m * 1000.0)
                } else {
                    "--".into()
                };
                kv_row(
                    ui,
                    "雾障/柱/人/离道",
                    &format!("{} / {} / {} / {} ({clr_txt})", rep.collisions.fog_hits, rep.collisions.post_hits, rep.pedestrian.hits, rep.track.off_road_events),
                );
                if rep.parking.bay_label.is_some() {
                    kv_row(
                        ui,
                        "OBB 覆盖 / 偏角",
                        &format!("{:.1}% · {:.1}°", rep.parking.obb_inside_pct, rep.parking.heading_error_deg),
                    );
                }
            } else {
                let min_clr = if self.stats.min_clearance_m < 5.0 {
                    format!("{:.3} m", self.stats.min_clearance_m)
                } else {
                    "--".into()
                };
                kv_row(ui, "极速 / 障隙", &format!("{:.2} m/s · {min_clr}", self.stats.max_v_mps));
                kv_row(
                    ui,
                    "撞障 / 撞人 / 越界",
                    &format!("{} / {} / {}", self.stats.obstacle_hits, self.stats.ped_hits, self.stats.oob_frames),
                );
            }
        }

        if let Some(vd) = self.vision_debug.clone() {
            if vd.active {
                ui.add_space(6.0);
                ui.collapsing("视觉感知诊断", |ui| {
                    kv_row(ui, "状态机", &vd.state);
                    kv_row(ui, "航向 / 里程", &format!("{:+.1}° · {:.2}m", vd.yaw_deg, vd.dist_m));
                    kv_row(
                        ui,
                        "车道误差 / 曲率",
                        &format!("{:+.3} / {:+.3} ({})", vd.lane_error, vd.curvature_preview, if vd.lane_valid { "OK" } else { "LOST" }),
                    );
                    kv_row(ui, "雾分 / 行人", &format!("{:.2} / {}", vd.fog_score, if vd.ped_detected { format!("{:.2}", vd.ped_cx) } else { "无".into() }));
                    let seen_str = if vd.seen_digits.is_empty() {
                        "--".into()
                    } else {
                        vd.seen_digits.iter().map(|d| d.to_string()).collect::<Vec<_>>().join("→")
                    };
                    kv_row(ui, "识别车位牌", &seen_str);
                    let qr_str = if vd.hint_applied {
                        vd.decoded_boards_log.last().cloned().unwrap_or_else(|| format!("0x{:02X}", vd.hint_board_id))
                    } else {
                        "--".into()
                    };
                    kv_row(ui, "解码二维码", &qr_str);
                    kv_row(ui, "指令 v / δ", &format!("{:+.2}m/s · {:+.1}°", vd.v_cmd, vd.steer_cmd_deg));
                });
            }
        }

        if !self.run_history.is_empty() {
            ui.add_space(6.0);
            ui.collapsing(format!("历史对比 ({})", self.run_history.len()), |ui| {
                ui.horizontal(|ui| {
                    if ui.add(ghost_button("复制 Markdown")).clicked() {
                        ui.ctx().copy_text(format_history_markdown(&self.run_history));
                        self.toast("已复制历史对比表");
                    }
                    if ui.add(ghost_button("清空")).clicked() {
                        self.run_history.clear();
                    }
                });
                let total = self.run_history.len();
                for (idx, r) in self.run_history.iter().enumerate() {
                    ui.horizontal(|ui| {
                        ui.label(RichText::new(format!("#{}", r.round)).font(FontId::new(10.0, FontFamily::Monospace)).color(TEXT_MUTED));
                        ui.add(egui::Label::new(RichText::new(&r.task).font(FontId::new(10.5, FontFamily::Monospace)).color(TEXT_PRIMARY)).truncate());
                        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                            let col = if r.verdict == "本轮达成" { OK } else { DANGER };
                            ui.add(egui::Label::new(RichText::new(&r.verdict).size(10.0).color(col)).truncate());
                        });
                    });
                    ui.add(
                        egui::Label::new(
                            RichText::new(format!("{:.1}s · {:.2}m/s · hit {}/{} oob {}", r.time_s, r.max_v_mps, r.obstacle_hits, r.ped_hits, r.oob_frames))
                                .font(FontId::new(9.5, FontFamily::Monospace))
                                .color(TEXT_SECONDARY),
                        )
                        .truncate(),
                    );
                    if idx + 1 < total {
                        ui.add_space(3.0);
                        let (sep, _) = ui.allocate_exact_size(Vec2::new(ui.available_width(), 1.0), Sense::hover());
                        ui.painter().rect_filled(sep, 0.0, BORDER_SUBTLE);
                        ui.add_space(3.0);
                    }
                }
            });
        }
    }

    fn ui_drawer_dynamics(&mut self, ui: &mut egui::Ui) {
        let Some(f) = self.frame.clone() else {
            ui.label(RichText::new("等待状态帧…").color(TEXT_MUTED));
            return;
        };
        let speed_slice: Vec<f32> = self.history.speed.iter().copied().collect();
        let steer_slice: Vec<f32> = self.history.steer.iter().copied().collect();
        let cur_slice: Vec<f32> = self.history.current.iter().copied().collect();
        let grip_slice: Vec<f32> = self.history.grip.iter().copied().collect();

        draw_sparkline(ui, "车速 (m/s)", &format!("{:.2}", f.v_mps), &speed_slice, INFO, Some((-0.8, 1.5)));
        ui.add_space(6.0);
        draw_sparkline(ui, "前轮转角 (°)", &format!("{:+.1}", f.steer_deg), &steer_slice, ACCENT, Some((-40.0, 40.0)));
        ui.add_space(6.0);
        let cur_avg = 0.5 * (f.motor_current_l_a.abs() + f.motor_current_r_a.abs());
        draw_sparkline(ui, "电机电流 (A)", &format!("{cur_avg:.2}"), &cur_slice, Color32::from_rgb(192, 132, 252), Some((0.0, 10.0)));
        ui.add_space(6.0);
        draw_sparkline(ui, "抓地利用率 (%)", &format!("{:.0}%", f.friction_usage_pct), &grip_slice, OK, Some((0.0, 100.0)));

        ui.add_space(10.0);
        draw_tof_radar(ui, &f.tof_ranges_m, ui.available_width().clamp(160.0, 280.0));
        hairline(ui);
        ui.collapsing("详细参数", |ui| {
            kv_row(ui, "摩擦系数 μ", &format!("{:.2}", f.surface_mu));
            kv_row(ui, "偏航角速度", &format!("{:+.2} rad/s", f.yaw_rate_rad_s));
            kv_row(ui, "vx / vy", &format!("{:.2} / {:+.2}", f.vx_mps, f.vy_mps));
            kv_row(ui, "侧偏角", &format!("{:+.1}°", f.slip_angle_deg));
            kv_row(ui, "ax / ay", &format!("{:+.2} / {:+.2}", f.ax_mps2, f.ay_mps2));
            kv_row(ui, "左/右前转角", &format!("{:+.1}° / {:+.1}°", f.steer_fl_deg, f.steer_fr_deg));
            kv_row(ui, "电机 RPM", &format!("{:.0} / {:.0}", f.motor_rpm_l, f.motor_rpm_r));
            kv_row(ui, "电流 L/R", &format!("{:.2} / {:.2} A", f.motor_current_l_a, f.motor_current_r_a));
            kv_row(ui, "扭矩 L/R", &format!("{:.3} / {:.3} Nm", f.motor_torque_l_nm, f.motor_torque_r_nm));
            kv_row(ui, "滑移率 L/R", &format!("{:.2} / {:.2}", f.wheel_slip_l, f.wheel_slip_r));
            kv_row(ui, "颠簸 P/R/H", &format!("{:+.1}° {:+.1}° {:.3}m", f.bump_pitch_deg, f.bump_roll_deg, f.bump_heave_m));
        });
    }

    fn ui_drawer_scenario(&mut self, ui: &mut egui::Ui) {
        let fog_seed = self.frame.as_ref().map(|f| f.fog_seed).unwrap_or(self.scenario.fog_seed);
        let bay_seed = self.frame.as_ref().map(|f| f.bay_seed).unwrap_or(self.scenario.bay_seed);

        flat_section(ui, "雾障种子");
        ui.horizontal(|ui| {
            ui.label(RichText::new(format!("{fog_seed}")).font(FontId::new(11.5, FontFamily::Monospace)).color(TEXT_PRIMARY));
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                if ui.add(ghost_button("锁当前")).clicked() {
                    self.fog_seed_input = fog_seed.to_string();
                    self.api.update_scenario(ScenarioUpdateRequest { fog_seed_lock: Some(Some(fog_seed)), ..Default::default() });
                }
                if ui.add(ghost_button("复制")).clicked() {
                    ui.ctx().copy_text(fog_seed.to_string());
                    self.toast("已复制雾障种子");
                }
            });
        });
        ui.horizontal(|ui| {
            let input_w = (ui.available_width() - 104.0).max(60.0);
            ui.add(egui::TextEdit::singleline(&mut self.fog_seed_input).desired_width(input_w).hint_text("输入种子"));
            if ui.add(ghost_button("锁定")).clicked() {
                if let Ok(v) = self.fog_seed_input.trim().parse::<u32>() {
                    self.api.update_scenario(ScenarioUpdateRequest { fog_seed_lock: Some(Some(v)), apply_reset: true, ..Default::default() });
                } else {
                    self.toast("种子须为非负整数");
                }
            }
            if ui.add(ghost_button("解锁")).clicked() {
                self.api.update_scenario(ScenarioUpdateRequest { fog_seed_lock: Some(None), ..Default::default() });
            }
        });
        ui.label(
            RichText::new(match self.scenario.fog_seed_lock {
                Some(s) => format!("LOCKED: {s}"),
                None => "RANDOM".into(),
            })
            .font(FontId::new(10.0, FontFamily::Monospace))
            .color(if self.scenario.fog_seed_lock.is_some() { ACCENT } else { TEXT_MUTED }),
        );

        ui.add_space(10.0);
        flat_section(ui, "牌阵种子");
        ui.horizontal(|ui| {
            ui.label(RichText::new(format!("{bay_seed}")).font(FontId::new(11.5, FontFamily::Monospace)).color(TEXT_PRIMARY));
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                if ui.add(ghost_button("锁当前")).clicked() {
                    self.bay_seed_input = bay_seed.to_string();
                    self.api.update_scenario(ScenarioUpdateRequest { bay_seed_lock: Some(Some(bay_seed)), ..Default::default() });
                }
                if ui.add(ghost_button("复制")).clicked() {
                    ui.ctx().copy_text(bay_seed.to_string());
                    self.toast("已复制牌阵种子");
                }
            });
        });
        ui.horizontal(|ui| {
            let input_w = (ui.available_width() - 104.0).max(60.0);
            ui.add(egui::TextEdit::singleline(&mut self.bay_seed_input).desired_width(input_w).hint_text("输入种子"));
            if ui.add(ghost_button("锁定")).clicked() {
                if let Ok(v) = self.bay_seed_input.trim().parse::<u32>() {
                    self.api.update_scenario(ScenarioUpdateRequest { bay_seed_lock: Some(Some(v)), apply_reset: true, ..Default::default() });
                } else {
                    self.toast("种子须为非负整数");
                }
            }
            if ui.add(ghost_button("解锁")).clicked() {
                self.api.update_scenario(ScenarioUpdateRequest { bay_seed_lock: Some(None), ..Default::default() });
            }
        });
        ui.label(
            RichText::new(match self.scenario.bay_seed_lock {
                Some(s) => format!("LOCKED: {s}"),
                None => "V2 RANDOM".into(),
            })
            .font(FontId::new(10.0, FontFamily::Monospace))
            .color(if self.scenario.bay_seed_lock.is_some() { ACCENT } else { TEXT_MUTED }),
        );

        ui.add_space(10.0);
        ui.horizontal(|ui| {
            ui.label(RichText::new("冻结雾障（静态）").size(12.0).color(TEXT_PRIMARY));
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                let mut is_static = self.scenario.fog_obs_static;
                if toggle_switch(ui, &mut is_static).changed() {
                    self.scenario.fog_obs_static = is_static;
                    self.api.update_scenario(ScenarioUpdateRequest {
                        fog_obs_static: Some(is_static),
                        apply_reset: false,
                        ..Default::default()
                    });
                }
            });
        });
        ui.add_space(6.0);
        if ui.add(primary_button("应用并复位")).clicked() {
            self.api.update_scenario(ScenarioUpdateRequest {
                fog_obs_static: Some(self.scenario.fog_obs_static),
                apply_reset: true,
                ..Default::default()
            });
        }

        if let Some(track) = &self.track {
            hairline(ui);
            flat_section(ui, "检查点传送");
            for pair in track.track.spawn_points.chunks(2) {
                ui.columns(2, |cols| {
                    for (col_idx, sp) in pair.iter().enumerate() {
                        let short = sp.label.split('（').next().unwrap_or(&sp.label);
                        let btn_w = cols[col_idx].available_width().max(40.0);
                        if cols[col_idx]
                            .add_sized(
                                [btn_w, 24.0],
                                egui::Button::new(RichText::new(short).size(11.0)).truncate(),
                            )
                            .on_hover_text(&sp.label)
                            .clicked()
                        {
                            self.api.send_ws(serde_json::json!({"cmd": "teleport", "spawn_id": sp.id}));
                        }
                    }
                });
            }
        }
    }

    fn ui_statusbar(&mut self, ctx: &egui::Context) {
        egui::TopBottomPanel::bottom("statusbar")
            .exact_height(24.0)
            .frame(
                egui::Frame::NONE
                    .fill(BG_BASE)
                    .stroke(Stroke::new(1.0_f32, BORDER_SUBTLE))
                    .inner_margin(Margin::symmetric(12, 0)),
            )
            .show(ctx, |ui| {
                ui.horizontal_centered(|ui| {
                    ui.spacing_mut().item_spacing.x = 10.0;
                    if let Some(f) = &self.frame {
                        let (status_txt, status_col) = if f.pedestrian_hit {
                            ("撞人!", DANGER)
                        } else if f.obstacle_hit {
                            ("撞障!", DANGER)
                        } else if !f.in_bounds {
                            ("越界!", DANGER)
                        } else if f.demo_stage.contains("礼让行人") {
                            ("礼让", INFO)
                        } else if f.traction_limited {
                            ("打滑", WARN)
                        } else {
                            ("界内", OK)
                        };
                        status_dot(ui, status_col, status_txt, TEXT_SECONDARY);
                        ui.label(
                            RichText::new(format!("t={:.1}s", f.time_s))
                                .font(FontId::new(10.5, FontFamily::Monospace))
                                .color(TEXT_MUTED),
                        );
                        ui.label(
                            RichText::new(format!("{:.2} m/s", f.v_mps))
                                .font(FontId::new(10.5, FontFamily::Monospace))
                                .color(TEXT_SECONDARY),
                        );
                        ui.label(
                            RichText::new(format!("ToF {:.2}m", f.tof_min_range_m))
                                .font(FontId::new(10.5, FontFamily::Monospace))
                                .color(TEXT_SECONDARY),
                        );
                        ui.add(
                            egui::Label::new(
                                RichText::new(&f.demo_stage)
                                    .size(10.5)
                                    .color(TEXT_MUTED),
                            )
                            .truncate(),
                        );
                    } else {
                        status_dot(ui, if self.connected { WARN } else { DANGER }, if self.connected { "连接中" } else { "启动中" }, TEXT_MUTED);
                    }

                    let qr_count = self.qr_state.as_ref().map(|s| s.boards.iter().filter(|b| b.enabled).count()).unwrap_or(1);
                    if qr_count > 1 {
                        ui.label(
                            RichText::new(format!("QR×{qr_count}"))
                                .font(FontId::new(10.0, FontFamily::Monospace))
                                .color(ACCENT),
                        );
                    }

                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        ui.spacing_mut().item_spacing.x = 10.0;
                        ui.label(
                            RichText::new(format!("{:>3.0} FPS", self.fps_smooth))
                                .font(FontId::new(10.0, FontFamily::Monospace))
                                .color(TEXT_MUTED),
                        );
                        let log_count = match self.log_tab {
                            LogTab::Run => self.run.logs.len(),
                            LogTab::Build => self.build.logs.len(),
                            LogTab::Backend => self.backend_logs.len(),
                        };
                        let active_dot = self.build.job.as_ref().map(|j| j.status == "running").unwrap_or(false)
                            || self.project_active();
                        let label = format!("日志 ({log_count})");
                        let resp = ui.add(
                            egui::Button::new(
                                RichText::new(label)
                                    .font(FontId::new(10.5, FontFamily::Monospace))
                                    .color(if self.prefs.show_logs { TEXT_PRIMARY } else { TEXT_SECONDARY }),
                            )
                            .fill(Color32::TRANSPARENT)
                            .stroke(Stroke::NONE)
                            .corner_radius(CornerRadius::same(3)),
                        );
                        if active_dot {
                            let c = egui::pos2(resp.rect.left() - 3.0, resp.rect.center().y);
                            ui.painter().circle_filled(c, 2.5, if self.project_active() { OK } else { ACCENT });
                        }
                        if resp.on_hover_text("折叠 / 展开日志控制台 (L)").clicked() {
                            self.prefs.show_logs = !self.prefs.show_logs;
                            self.save_prefs();
                        }
                    });
                });
            });
    }

    fn ui_bottom_logs(&mut self, ctx: &egui::Context) {
        if !self.prefs.show_logs {
            return;
        }
        egui::TopBottomPanel::bottom("logs")
            .resizable(true)
            .default_height(176.0)
            .height_range(108.0..=420.0)
            .frame(
                egui::Frame::NONE
                    .fill(BG_VOID)
                    .stroke(Stroke::new(1.0_f32, BORDER_SUBTLE))
                    .inner_margin(Margin::same(0)),
            )
            .show(ctx, |ui| {
                egui::Frame::NONE
                    .fill(BG_BASE)
                    .inner_margin(Margin::symmetric(10, 2))
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            if underline_tab(ui, self.log_tab == LogTab::Run, &format!("运行 ({})", self.run.logs.len())).clicked() {
                                self.log_tab = LogTab::Run;
                            }
                            if underline_tab(ui, self.log_tab == LogTab::Build, &format!("构建 ({})", self.build.logs.len())).clicked() {
                                self.log_tab = LogTab::Build;
                            }
                            if underline_tab(ui, self.log_tab == LogTab::Backend, "后端").clicked() {
                                self.log_tab = LogTab::Backend;
                                self.refresh_backend_logs();
                            }
                            thin_vsep(ui);
                            ui.add(egui::TextEdit::singleline(&mut self.log_filter).desired_width(140.0).hint_text("过滤…"));
                            if self.log_tab == LogTab::Run {
                                egui::ComboBox::from_id_salt("log-src")
                                    .selected_text(match self.log_source {
                                        LogSourceFilter::All => "全部",
                                        LogSourceFilter::Control => "控制端",
                                        LogSourceFilter::Algorithm => "算法端",
                                        LogSourceFilter::System => "系统",
                                    })
                                    .width(64.0)
                                    .show_ui(ui, |ui| {
                                        ui.selectable_value(&mut self.log_source, LogSourceFilter::All, "全部");
                                        ui.selectable_value(&mut self.log_source, LogSourceFilter::Control, "控制端");
                                        ui.selectable_value(&mut self.log_source, LogSourceFilter::Algorithm, "算法端");
                                        ui.selectable_value(&mut self.log_source, LogSourceFilter::System, "系统");
                                    });
                            }
                            if self.log_tab == LogTab::Build {
                                if let Some(job) = &self.build.job {
                                    status_pill(ui, &job.status.to_uppercase(), if job.status == "succeeded" { OK } else if job.status == "failed" { DANGER } else { WARN });
                                    if job.status == "running" && ui.add(danger_button("取消构建")).clicked() {
                                        let id = job.id.clone();
                                        self.api.cancel_build(&id);
                                    }
                                }
                            }
                            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                if ui.add(ghost_button("清空")).clicked() {
                                    match self.log_tab {
                                        LogTab::Build => self.build.logs.clear(),
                                        LogTab::Run => self.run.logs.clear(),
                                        LogTab::Backend => self.backend_logs.clear(),
                                    }
                                }
                                if ui.add(ghost_button("导出")).clicked() {
                                    let content = self.filtered_logs().join("\n");
                                    let ts = SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_secs()).unwrap_or(0);
                                    let path = repo_root_dir().join("recordings").join("logs").join(format!("fog_log_{ts}.txt"));
                                    self.api.save_snapshot_async(path, content.into_bytes());
                                }
                                if ui.add(ghost_button("复制")).clicked() {
                                    ui.ctx().copy_text(self.filtered_logs().join("\n"));
                                    self.toast("已复制筛选日志");
                                }
                                if ui.add(ghost_button("底")).on_hover_text("回到底部").clicked() {
                                    self.log_scroll_to_bottom = true;
                                }
                                toggle_switch(ui, &mut self.log_auto_scroll).on_hover_text("自动滚底");
                            });
                        });
                    });
                let (sep, _) = ui.allocate_exact_size(Vec2::new(ui.available_width(), 1.0), Sense::hover());
                ui.painter().rect_filled(sep, 0.0, BORDER_SUBTLE);
                egui::Frame::NONE.fill(BG_VOID).inner_margin(Margin::symmetric(10, 4)).show(ui, |ui| {
                    let filtered = self.filtered_logs();
                    let mut scroll = egui::ScrollArea::vertical()
                        .id_salt("log-scroll")
                        .auto_shrink([false, false])
                        .stick_to_bottom(self.log_auto_scroll);
                    if self.log_scroll_to_bottom {
                        scroll = scroll.vertical_scroll_offset(f32::MAX);
                        self.log_scroll_to_bottom = false;
                    }
                    scroll.show_rows(
                        ui,
                        ui.text_style_height(&egui::TextStyle::Monospace),
                        filtered.len(),
                        |ui, range| {
                            for line in &filtered[range] {
                                ui.label(RichText::new(line).font(FontId::new(11.0, FontFamily::Monospace)).color(log_color(line)));
                            }
                        },
                    );
                });
            });
    }

    fn filtered_logs(&self) -> Vec<String> {
        let source = match self.log_tab {
            LogTab::Run => &self.run.logs,
            LogTab::Build => &self.build.logs,
            LogTab::Backend => &self.backend_logs,
        };
        let q = self.log_filter.trim().to_ascii_lowercase();
        source
            .iter()
            .filter(|line| {
                if self.log_tab == LogTab::Run {
                    match self.log_source {
                        LogSourceFilter::All => {}
                        LogSourceFilter::Control if !line.starts_with("[control:") => return false,
                        LogSourceFilter::Algorithm if !line.starts_with("[algorithm:") => return false,
                        LogSourceFilter::System if !line.starts_with("[session]") => return false,
                        _ => {}
                    }
                }
                if !q.is_empty() && !line.to_ascii_lowercase().contains(&q) {
                    return false;
                }
                true
            })
            .cloned()
            .collect()
    }

    fn ui_central(&mut self, ctx: &egui::Context) {
        egui::CentralPanel::default()
            .frame(egui::Frame::NONE.fill(Color32::from_rgb(11, 12, 15)))
            .show(ctx, |ui| {
                if self.track.is_none() || self.renderer.is_none() {
                    ui.centered_and_justified(|ui| {
                        ui.label(
                            RichText::new(if self.connected { "LOADING TRACK…" } else { "STARTING BACKEND…" })
                                .font(FontId::new(12.0, FontFamily::Monospace))
                                .color(TEXT_MUTED),
                        );
                    });
                    return;
                }

                // Seamless 28px Rerun-style borderless viewport header
                let mut prefs_dirty = false;
                egui::Frame::NONE
                    .fill(Color32::from_rgb(11, 12, 15))
                    .stroke(Stroke::NONE)
                    .inner_margin(Margin::symmetric(12, 2))
                    .show(ui, |ui| {
                        ui.set_min_height(24.0);
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 10.0;
                            ui.label(
                                RichText::new("GLOBAL")
                                    .font(FontId::new(10.0, FontFamily::Monospace))
                                    .color(TEXT_MUTED),
                            );
                            let cam_label = match self.camera_mode {
                                CameraMode::FreeOrbit => "3D 轨道 ▾",
                                CameraMode::TopOrtho => "正交俯视 ▾",
                                CameraMode::FollowChase => "追车 ▾",
                                CameraMode::FollowTop => "俯视跟随 ▾",
                            };
                            ui.menu_button(RichText::new(cam_label).size(11.5).color(TEXT_SECONDARY), |ui| {
                                for (m, lbl) in [
                                    (CameraMode::FreeOrbit, "3D 轨道"),
                                    (CameraMode::TopOrtho, "正交俯视 (V)"),
                                    (CameraMode::FollowChase, "追车 (T)"),
                                    (CameraMode::FollowTop, "俯视跟随"),
                                ] {
                                    if ui.selectable_label(self.camera_mode == m, lbl).clicked() {
                                        self.camera_mode = m;
                                        ui.close_menu();
                                    }
                                }
                                hairline(ui);
                                for (p, label) in [
                                    (CameraPreset::Overview, "全景 3D"),
                                    (CameraPreset::Top, "正交俯视"),
                                    (CameraPreset::FogZone, "大雾直道"),
                                    (CameraPreset::Crosswalk, "斑马线"),
                                    (CameraPreset::HintBoard, "提示板"),
                                    (CameraPreset::ParkingCorridor, "车位走廊"),
                                ] {
                                    if ui.selectable_label(false, label).clicked() {
                                        self.apply_camera_preset(p);
                                        ui.close_menu();
                                    }
                                }
                                hairline(ui);
                                if ui.button("复位相机").clicked() {
                                    self.reset_view_camera();
                                    ui.close_menu();
                                }
                            });
                            ui.menu_button(RichText::new("图层 ▾").size(11.5).color(TEXT_SECONDARY), |ui| {
                                prefs_dirty |= ui.checkbox(&mut self.prefs.overlays.route, "规划路线").changed();
                                prefs_dirty |= ui.checkbox(&mut self.prefs.overlays.trail, "历史轨迹").changed();
                                prefs_dirty |= ui.checkbox(&mut self.prefs.overlays.tof, "ToF 15束扇面").changed();
                                prefs_dirty |= ui.checkbox(&mut self.prefs.overlays.zones, "功能区 / 停止框").changed();
                                prefs_dirty |= ui.checkbox(&mut self.prefs.overlays.obb, "车辆 OBB 轮廓").changed();
                                prefs_dirty |= ui.checkbox(&mut self.prefs.overlays.vision_hud, "视觉感知叠加").changed();
                                hairline(ui);
                                if ui.button("清空历史轨迹").clicked() {
                                    if let Some(r) = self.renderer.as_mut() {
                                        r.clear_trail();
                                    }
                                    ui.close_menu();
                                }
                            });

                            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                ui.spacing_mut().item_spacing.x = 6.0;
                                if icon_button(ui, Icon::Camera, false, "保存全局与 FPV 截图").clicked() {
                                    self.take_snapshots();
                                }
                                thin_vsep(ui);
                                for (layout, lbl) in [
                                    (ViewportLayout::FpvFocus, "FPV"),
                                    (ViewportLayout::GlobalFocus, "全局"),
                                    (ViewportLayout::Split, "并排"),
                                ] {
                                    let active = self.prefs.viewport_layout == layout;
                                    if ui
                                        .add(
                                            egui::Button::new(
                                                RichText::new(lbl)
                                                    .size(11.5)
                                                    .color(if active { TEXT_PRIMARY } else { TEXT_MUTED }),
                                            )
                                            .fill(Color32::TRANSPARENT)
                                            .stroke(Stroke::NONE)
                                            .corner_radius(CornerRadius::same(3)),
                                        )
                                        .clicked()
                                    {
                                        self.prefs.viewport_layout = layout;
                                        prefs_dirty = true;
                                    }
                                }
                            });
                        });
                    });
                if prefs_dirty {
                    self.save_prefs();
                }

                let avail = ui.available_size();
                let full_h = avail.y.max(180.0);
                let arena = self.track.as_ref().map(|t| t.track.arena.clone()).unwrap_or_default();
                let arena_h = if arena.inner_height_m > 0.1 { arena.inner_height_m as f32 } else { 2.4 };
                let overlays = self.overlay_flags();
                let ppp = ui.ctx().pixels_per_point();

                match self.prefs.viewport_layout {
                    ViewportLayout::GlobalFocus => {
                        let (global_rect, g_resp) = ui.allocate_exact_size(Vec2::new(avail.x.max(200.0), full_h), Sense::click_and_drag());
                        self.handle_global_camera_input(ui, &g_resp, global_rect.height());
                        let g_target = ((global_rect.width() * ppp).round() as u32, (global_rect.height() * ppp).round() as u32);
                        if let Some(renderer) = self.renderer.as_mut() {
                            renderer.render_with_options(g_target, self.camera_mode, &self.camera, &self.top_state, overlays, &arena, arena_h, self.frame.as_ref());
                        }
                        if let Some(renderer) = self.renderer.as_ref() {
                            let painter = ui.painter_at(global_rect);
                            painter.image(renderer.global_texture(), global_rect, egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)), Color32::WHITE);
                        }
                    }
                    ViewportLayout::FpvFocus => {
                        let fpv_w = (full_h * FPV_W as f32 / FPV_H as f32).min(avail.x.max(200.0));
                        let fpv_h = fpv_w * FPV_H as f32 / FPV_W as f32;
                        let origin = ui.cursor().min;
                        let fpv_rect = egui::Rect::from_min_size(
                            origin + Vec2::new(((avail.x - fpv_w) * 0.5).max(0.0), ((full_h - fpv_h) * 0.5).max(0.0)),
                            Vec2::new(fpv_w, fpv_h),
                        );
                        ui.allocate_exact_size(Vec2::new(avail.x, full_h), Sense::hover());
                        if let Some(renderer) = self.renderer.as_mut() {
                            renderer.render_with_options((320, 200), self.camera_mode, &self.camera, &self.top_state, overlays, &arena, arena_h, self.frame.as_ref());
                        }
                        if let Some(renderer) = self.renderer.as_ref() {
                            let painter = ui.painter_at(fpv_rect);
                            self.paint_fpv(&painter, fpv_rect, renderer.fpv_texture());
                        }
                    }
                    ViewportLayout::Split => {
                        let splitter_w = 5.0;
                        let usable_w = (avail.x - splitter_w).max(320.0);
                        let global_w = (usable_w * self.prefs.global_split).clamp(180.0, (usable_w - 180.0).max(180.0));
                        let mut split_changed = false;
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 0.0;
                            let (global_rect, g_resp) = ui.allocate_exact_size(Vec2::new(global_w, full_h), Sense::click_and_drag());
                            self.handle_global_camera_input(ui, &g_resp, global_rect.height());

                            let (split_rect, s_resp) = ui.allocate_exact_size(Vec2::new(splitter_w, full_h), Sense::drag());
                            let line_col = if s_resp.hovered() || s_resp.dragged() { ACCENT } else { BORDER_SUBTLE };
                            let line = egui::Rect::from_center_size(split_rect.center(), Vec2::new(1.0, full_h));
                            ui.painter().rect_filled(line, 0.0, line_col);
                            if s_resp.hovered() || s_resp.dragged() {
                                ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeHorizontal);
                            }
                            if s_resp.dragged() {
                                let new_w = (global_w + s_resp.drag_delta().x).clamp(180.0, (usable_w - 180.0).max(180.0));
                                self.prefs.global_split = (new_w / usable_w).clamp(0.25, 0.80);
                                split_changed = true;
                            }

                            let fpv_max_w = (usable_w - global_rect.width()).max(180.0);
                            let fpv_w = ((full_h - 12.0).max(120.0) * FPV_W as f32 / FPV_H as f32).min(fpv_max_w - 12.0).max(120.0);
                            let fpv_h = fpv_w * FPV_H as f32 / FPV_W as f32;
                            let (fpv_slot, _) = ui.allocate_exact_size(Vec2::new(fpv_max_w, full_h), Sense::hover());
                            let fpv_rect = egui::Rect::from_center_size(fpv_slot.center(), Vec2::new(fpv_w, fpv_h));

                            let g_target = ((global_rect.width() * ppp).round() as u32, (global_rect.height() * ppp).round() as u32);
                            if let Some(renderer) = self.renderer.as_mut() {
                                renderer.render_with_options(g_target, self.camera_mode, &self.camera, &self.top_state, overlays, &arena, arena_h, self.frame.as_ref());
                            }
                            if let Some(renderer) = self.renderer.as_ref() {
                                let painter = ui.painter_at(global_rect.union(fpv_slot));
                                painter.image(renderer.global_texture(), global_rect, egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)), Color32::WHITE);
                                self.paint_fpv(&painter, fpv_rect, renderer.fpv_texture());
                            }
                        });
                        if split_changed {
                            self.save_prefs();
                        }
                    }
                }

                // FPV staging readback -> blocking JPEG encode -> backend virtual A-board camera at ~20 Hz.
                if self.upload_enabled() && self.last_fpv.elapsed() >= Duration::from_millis(50) {
                    self.last_fpv = Instant::now();
                    let (fog_enabled, fog_alpha) = self
                        .frame
                        .as_ref()
                        .map(|f| (f.fog_enabled, f.fog_alpha as f32))
                        .unwrap_or((false, 0.0));
                    let overlay = if fog_enabled { (fog_alpha * 0.60).min(0.58) } else { 0.0 };
                    if let Some(renderer) = self.renderer.as_ref() {
                        if let Some((rgba, w, h)) = renderer.capture_fpv_raw() {
                            self.api.send_fpv_raw(rgba, w, h, overlay);
                        }
                    }
                }
            });
    }

    fn handle_global_camera_input(&mut self, ui: &egui::Ui, resp: &egui::Response, view_h_px: f32) {
        if resp.double_clicked() {
            self.reset_view_camera();
            return;
        }
        let shift = ui.input(|i| i.modifiers.shift);
        let d = resp.drag_delta();
        if resp.dragged_by(egui::PointerButton::Secondary)
            || resp.dragged_by(egui::PointerButton::Middle)
            || (resp.dragged_by(egui::PointerButton::Primary) && shift)
        {
            match self.camera_mode {
                CameraMode::TopOrtho => {
                    let half_h = 1.38 * self.top_state.zoom;
                    self.top_state.pan(d.x, d.y, view_h_px, half_h);
                }
                CameraMode::FreeOrbit => self.camera.pan(d.x, d.y),
                _ => {}
            }
        } else if resp.dragged_by(egui::PointerButton::Primary) {
            match self.camera_mode {
                CameraMode::FreeOrbit => self.camera.orbit(d.x, d.y),
                CameraMode::TopOrtho => {
                    let half_h = 1.38 * self.top_state.zoom;
                    self.top_state.pan(d.x, d.y, view_h_px, half_h);
                }
                _ => {}
            }
        }
        if resp.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll.abs() > 0.1 {
                let notches = (scroll / 60.0).clamp(-2.5, 2.5);
                match self.camera_mode {
                    CameraMode::TopOrtho | CameraMode::FollowTop => self.top_state.zoom_by(notches * 0.8),
                    _ => self.camera.zoom(notches * 0.8),
                }
            }
        }
    }

    fn paint_fpv(&self, painter: &egui::Painter, fpv_rect: egui::Rect, fpv_tex: egui::TextureId) {
        painter.image(fpv_tex, fpv_rect, egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)), Color32::WHITE);
        if let Some(f) = &self.frame {
            let alpha = if f.fog_enabled { (f.fog_alpha * 0.60).min(0.58) } else { 0.0 };
            if alpha > 0.005 {
                painter.rect_filled(fpv_rect, 0.0, Color32::from_rgba_unmultiplied(241, 246, 250, (alpha * 255.0) as u8));
            }
            if f.fog_enabled && f.fog_alpha > 0.05 {
                draw_viewport_tag_accent(
                    painter,
                    fpv_rect.left_top() + Vec2::new(112.0, 8.0),
                    &format!("FOG {:.2}", f.fog_alpha),
                    ACCENT,
                );
            }
            if f.dwell_status == "counting" || f.dwell_status == "completed" {
                let hud_w = (fpv_rect.width() * 0.40).clamp(124.0, 162.0);
                let hud = egui::Rect::from_min_size(fpv_rect.min + Vec2::new(fpv_rect.width() - hud_w - 10.0, 10.0), Vec2::new(hud_w, 50.0));
                painter.rect_filled(hud, 4.0, Color32::from_rgba_unmultiplied(14, 14, 17, 224));
                painter.rect_stroke(hud, 4.0, Stroke::new(1.0_f32, BORDER_STRONG), egui::StrokeKind::Inside);
                let done = f.dwell_status == "completed";
                let (text, fg) = if done {
                    ("DWELL DONE ✓".to_string(), OK)
                } else {
                    (format!("DWELL {:.1}s", f.dwell_remaining_s), ACCENT)
                };
                painter.text(hud.center_top() + Vec2::new(0.0, 18.0), Align2::CENTER_CENTER, text, FontId::new(13.0, FontFamily::Monospace), fg);
                let bar_bg = egui::Rect::from_min_max(hud.left_bottom() + Vec2::new(10.0, -12.0), hud.right_bottom() + Vec2::new(-10.0, -8.0));
                painter.rect_filled(bar_bg, 2.0, BG_ELEVATED);
                let frac = if done { 1.0 } else { (1.0 - f.dwell_remaining_s as f32 / 2.0).clamp(0.0, 1.0) };
                let bar_fg = egui::Rect::from_min_max(bar_bg.min, egui::pos2(bar_bg.left() + bar_bg.width() * frac, bar_bg.max.y));
                painter.rect_filled(bar_fg, 2.0, fg);
            }
        }
        if self.prefs.overlays.vision_hud {
            if let Some(vd) = &self.vision_debug {
                if vd.active {
                    self.paint_vision_hud(painter, fpv_rect, vd);
                }
            }
        }
        draw_viewport_tag(painter, fpv_rect.left_top() + Vec2::new(8.0, 8.0), "FPV · 720×540");
        painter.rect_stroke(fpv_rect, 0.0, Stroke::new(1.0_f32, BORDER_SUBTLE), egui::StrokeKind::Inside);
    }

    fn paint_vision_hud(&self, painter: &egui::Painter, rect: egui::Rect, vd: &VisionDebug) {
        let px = |u: f64, v: f64| {
            egui::pos2(
                rect.left() + (u.clamp(0.0, 1.0) as f32) * rect.width(),
                rect.top() + (v.clamp(0.0, 1.0) as f32) * rect.height(),
            )
        };
        // Center reference tick
        let mid_x = rect.center().x;
        painter.line_segment(
            [egui::pos2(mid_x, rect.top() + rect.height() * 0.52), egui::pos2(mid_x, rect.top() + rect.height() * 0.86)],
            Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(148, 163, 184, 72)),
        );
        // Far (0.58) & near (0.80) scanlines
        for (ok, l, r, y) in [
            (vd.far_valid, vd.far_left_edge, vd.far_right_edge, 0.58_f64),
            (vd.near_valid, vd.near_left_edge, vd.near_right_edge, 0.80_f64),
        ] {
            if ok {
                let p0 = px(l, y);
                let p1 = px(r, y);
                let c = egui::pos2(0.5 * (p0.x + p1.x), p0.y);
                painter.line_segment([p0, p1], Stroke::new(2.0_f32, Color32::from_rgba_unmultiplied(52, 211, 153, 210)));
                painter.circle_filled(p0, 2.5, OK);
                painter.circle_filled(p1, 2.5, OK);
                painter.line_segment([egui::pos2(mid_x, p0.y), c], Stroke::new(2.0_f32, Color32::from_rgba_unmultiplied(229, 169, 60, 210)));
                painter.circle_filled(c, 3.0, ACCENT);
            }
        }
        if vd.ped_detected {
            let x_ped = px(vd.ped_cx, 0.0).x;
            painter.line_segment(
                [egui::pos2(x_ped, rect.top() + rect.height() * 0.25), egui::pos2(x_ped, rect.top() + rect.height() * 0.72)],
                Stroke::new(1.5_f32, ACCENT),
            );
            draw_viewport_tag_accent(painter, egui::pos2((x_ped - 16.0).clamp(rect.left() + 4.0, rect.right() - 48.0), rect.top() + rect.height() * 0.22), "PED", ACCENT);
        }
        if vd.bay_digit > 0 {
            let bx = px(vd.bay_sign_rx, 0.28);
            let txt = format!("BAY #{} ({:.2})", vd.bay_digit, vd.bay_digit_score);
            draw_viewport_tag_accent(
                painter,
                egui::pos2((bx.x - 44.0).clamp(rect.left() + 4.0, rect.right() - 108.0), bx.y),
                &txt,
                INFO,
            );
        }
        // Slim bottom HUD status bar
        let bar_h = 20.0_f32;
        let bar = egui::Rect::from_min_max(egui::pos2(rect.left(), rect.bottom() - bar_h), rect.max);
        painter.rect_filled(bar, 0.0, Color32::from_rgba_unmultiplied(9, 10, 13, 196));
        let bays_txt = if vd.seen_digits.is_empty() {
            "-".into()
        } else {
            vd.seen_digits.iter().map(|d| d.to_string()).collect::<Vec<_>>().join(" ")
        };
        let hud_line = format!(
            "{} | le {:+.2} | fog {:.2} | bays [{}] | v {:+.2} δ {:+.0}°",
            vd.state, vd.lane_error, vd.fog_score, bays_txt, vd.v_cmd, vd.steer_cmd_deg
        );
        painter.text(
            bar.left_center() + Vec2::new(8.0, 0.0),
            Align2::LEFT_CENTER,
            hud_line,
            FontId::new(10.0, FontFamily::Monospace),
            TEXT_SECONDARY,
        );
    }

    fn ui_modals(&mut self, ctx: &egui::Context) {
        if self.palette.open {
            let items = self.build_palette_items();
            if let Some(cmd) = show_palette(ctx, &mut self.palette, &items) {
                self.execute_palette(cmd);
            }
        }

        if let Some(wizard) = self.wizard.as_mut() {
            match show_wizard(ctx, wizard) {
                WizardAction::None => {}
                WizardAction::Close => self.wizard = None,
                WizardAction::PickFolder => self.api.pick_folder_async(),
                WizardAction::Submit { edit_id, input } => match edit_id {
                    Some(id) => self.api.update_node(&id, input),
                    None => self.api.register_node(input),
                },
            }
        }

        if let Some(editor) = self.task_editor.as_mut() {
            match show_task_editor(ctx, editor, self.task.as_ref()) {
                TaskEditorAction::None => {}
                TaskEditorAction::Close => self.task_editor = None,
                TaskEditorAction::Apply(req) => self.api.apply_custom_task(req),
            }
        }

        match show_qr_console(ctx, &mut self.qr_console, self.qr_state.as_ref()) {
            QrConsoleAction::None => {}
            QrConsoleAction::Save(req) => self.api.save_qr_boards(req),
            QrConsoleAction::Activate { board_id, entry_index } => {
                self.api.activate_qr_entry(&board_id, entry_index);
            }
            QrConsoleAction::ResetDefaults => self.api.reset_qr_boards(),
        }

        match show_referee_dialog(ctx, &mut self.referee_dialog, self.referee_report.as_ref()) {
            RefereeAction::None => {}
            RefereeAction::SetProfile(prof) => self.api.set_referee_profile(&prof),
            RefereeAction::SetAutoPause(enabled) => self.api.set_referee_auto_pause(enabled),
            RefereeAction::ExportJson => self.api.export_referee_report(),
            RefereeAction::CopyMarkdown(md) => {
                ctx.copy_text(md);
                self.toast("已复制裁判报告 Markdown");
            }
        }

        crate::ui::settings::show_settings(
            ctx,
            &mut self.settings,
            self.physics.as_ref(),
            self.hil_status.as_ref(),
            &self.api,
        );

        if self.show_shortcuts {
            let mut open = self.show_shortcuts;
            egui::Window::new("快捷键说明")
                .open(&mut open)
                .collapsible(false)
                .resizable(false)
                .show(ctx, |ui| {
                    egui::Grid::new("shortcuts-grid").num_columns(2).spacing([20.0, 5.0]).show(ui, |ui| {
                        for (k, v) in [
                            ("Ctrl+K", "打开 / 关闭命令面板"),
                            ("Space", "开始 / 暂停 / 重播"),
                            ("R", "复位仿真"),
                            (".", "暂停态单步 +1 帧"),
                            ("V", "切换 3D / 正交俯视"),
                            ("T", "切换追车视角"),
                            ("F", "大雾开关"),
                            ("L", "折叠 / 展开日志控制台"),
                            ("[", "折叠 / 展开侧边抽屉"),
                            ("1 / 2 / 3 / 4", "切换监控 / 波形 / 节点 / 场景"),
                            ("右/中键拖动", "平移 3D / 正交视角"),
                            ("双击全局视口", "复位相机视角"),
                            ("WASD / 方向键", "手动键盘模式驾驶"),
                        ] {
                            ui.label(RichText::new(k).font(FontId::new(11.0, FontFamily::Monospace)).strong().color(ACCENT));
                            ui.label(RichText::new(v).size(12.0).color(TEXT_PRIMARY));
                            ui.end_row();
                        }
                    });
                });
            self.show_shortcuts = open;
        }
    }
}

impl eframe::App for FogApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        let dt = self.last_update.elapsed().as_secs_f32();
        if dt > 0.0 {
            let inst = 1.0 / dt;
            self.fps_smooth = self.fps_smooth * 0.9 + inst.min(240.0) * 0.1;
        }
        self.last_update = Instant::now();

        while let Ok(ev) = self.events_rx.try_recv() {
            self.handle_event(ev);
        }
        self.poll_timers();
        self.handle_shortcuts(ctx);
        self.send_manual_if_changed(ctx);

        self.ui_top(ctx);
        self.ui_statusbar(ctx);
        self.ui_activity_rail(ctx);
        self.ui_drawer(ctx);
        self.ui_bottom_logs(ctx);
        self.ui_central(ctx);
        self.ui_modals(ctx);

        if let Some((text, until)) = &self.toast {
            if Instant::now() < *until {
                egui::Area::new(egui::Id::new("toast"))
                    .order(egui::Order::Foreground)
                    .anchor(Align2::CENTER_BOTTOM, Vec2::new(0.0, -24.0))
                    .show(ctx, |ui| {
                        egui::Frame::NONE
                            .fill(BG_SURFACE)
                            .stroke(Stroke::new(1.0_f32, BORDER_STRONG))
                            .corner_radius(CornerRadius::same(4))
                            .inner_margin(Margin::symmetric(12, 6))
                            .show(ui, |ui| {
                                ui.label(RichText::new(text).size(12.0).color(TEXT_PRIMARY));
                            });
                    });
            } else {
                self.toast = None;
            }
        }
        ctx.request_repaint_after(Duration::from_millis(33));
    }
}

fn thin_vsep(ui: &mut egui::Ui) {
    let (rect, _) = ui.allocate_exact_size(Vec2::new(5.0, 14.0), Sense::hover());
    ui.painter().line_segment(
        [egui::pos2(rect.center().x, rect.top()), egui::pos2(rect.center().x, rect.bottom())],
        Stroke::new(1.0_f32, BORDER_SUBTLE),
    );
}

fn port_badge(ui: &mut egui::Ui, label: &str, port: i64) {
    egui::Frame::NONE
        .fill(BG_VOID)
        .stroke(Stroke::new(1.0_f32, BORDER_SUBTLE))
        .corner_radius(CornerRadius::same(3))
        .inner_margin(Margin::symmetric(5, 2))
        .show(ui, |ui| {
            ui.label(RichText::new(format!("{label}:{port}")).font(FontId::new(10.0, FontFamily::Monospace)).color(TEXT_SECONDARY));
        });
}

fn draw_viewport_tag(painter: &egui::Painter, pos: egui::Pos2, text: &str) {
    draw_viewport_tag_accent(painter, pos, text, TEXT_SECONDARY);
}

fn draw_viewport_tag_accent(painter: &egui::Painter, pos: egui::Pos2, text: &str, fg: Color32) {
    let font = FontId::new(10.0, FontFamily::Monospace);
    let galley = painter.layout_no_wrap(text.to_string(), font.clone(), fg);
    let rect = egui::Rect::from_min_size(pos, galley.size() + Vec2::new(12.0, 6.0));
    painter.rect_filled(rect, 3.0, Color32::from_rgba_unmultiplied(12, 12, 15, 210));
    painter.rect_stroke(rect, 3.0, Stroke::new(1.0_f32, BORDER_STRONG), egui::StrokeKind::Inside);
    painter.text(rect.center(), Align2::CENTER_CENTER, text, font, fg);
}

fn log_color(line: &str) -> Color32 {
    let lower = line.to_ascii_lowercase();
    if lower.contains("error") || lower.contains("failed") || line.contains("失败") || line.contains("异常") {
        DANGER
    } else if lower.contains("warn") || line.contains("警告") {
        WARN
    } else if line.starts_with("[control:") {
        INFO
    } else if line.starts_with("[algorithm:") {
        Color32::from_rgb(192, 132, 252)
    } else if line.starts_with("$ ") || line.starts_with("[session]") || line.starts_with("[build]") {
        ACCENT
    } else {
        Color32::from_rgb(203, 203, 214)
    }
}

fn setup_fonts(ctx: &egui::Context, mono_bytes: Option<&[u8]>, cjk_bytes: Option<Vec<u8>>) {
    let mut fonts = egui::FontDefinitions::default();
    if let Some(mono) = mono_bytes {
        fonts.font_data.insert("mono".into(), egui::FontData::from_owned(mono.to_vec()).into());
        fonts.families.entry(FontFamily::Monospace).or_default().insert(0, "mono".into());
    }
    if let Some(cjk) = cjk_bytes {
        fonts.font_data.insert("cjk".into(), egui::FontData::from_owned(cjk).into());
        for family in [FontFamily::Proportional, FontFamily::Monospace] {
            fonts.families.entry(family).or_default().push("cjk".into());
        }
    }
    ctx.set_fonts(fonts);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn run_history_markdown_formats_table() {
        let mut hist = VecDeque::new();
        hist.push_front(RunRecord {
            round: 1,
            agent: "algo_v2_vision".into(),
            task: "wait_final_reverse".into(),
            time_s: 23.45,
            max_v_mps: 0.72,
            min_clearance_m: 0.085,
            obstacle_hits: 0,
            ped_hits: 0,
            oob_frames: 0,
            verdict: "本轮达成".into(),
        });
        let md = format_history_markdown(&hist);
        assert!(md.contains("| # | 模式 | 任务 |"));
        assert!(md.contains("algo_v2_vision"));
        assert!(md.contains("0.085"));
        assert!(md.contains("本轮达成"));
    }
}
