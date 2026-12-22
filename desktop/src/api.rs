//! Local backend lifecycle and typed async API/WebSocket tasks.

use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::Sender;
use std::sync::Arc;
use std::time::Duration;

use futures_util::{SinkExt, StreamExt};
use image::codecs::jpeg::JpegEncoder;
use image::ExtendedColorType;
use serde::de::DeserializeOwned;
use serde_json::Value;
use tokio::sync::mpsc::{self, UnboundedSender};
use tokio_tungstenite::tungstenite::Message;

use crate::types::*;

#[derive(Debug)]
pub enum AppEvent {
    BackendReady,
    BackendFailed(String),
    Ws(bool),
    Frame(Frame),
    Track(Box<TrackPayload>),
    Catalog(Catalog),
    Registered(Result<NodeSummary, String>),
    Updated(Result<NodeSummary, String>),
    Deleted(Result<(), String>),
    BuildStarted(Result<BuildJobView, String>),
    BuildCancelDone(Result<BuildJobView, String>),
    BuildLog(BuildLogResponse),
    RunStarted(Result<RunStatus, String>),
    RunStopped(Result<RunStatus, String>),
    RunLog(RunLogResponse),
    Notice(String),
    Task(Box<TaskCurrent>),
    TaskPresets(Vec<TaskPresetItem>),
    TaskSaved(Result<Box<TaskCurrent>, String>),
    QrBoards(Box<QrBoardsState>),
    QrBoardsSaved(Result<Box<QrBoardsState>, String>),
    Physics(Box<PhysicsConfigResponse>),
    PhysicsSaved(Result<Box<PhysicsConfigResponse>, String>),
    HilStatus(Box<HilStatusResponse>),
    HilSaved(Result<Box<HilStatusResponse>, String>),
    Scenario(ScenarioConfig),
    RefereeReport(Box<RefereeReport>),
    RefereeExported(Result<String, String>),
    VisionDebug(Box<VisionDebug>),
    FolderPicked(Option<PathBuf>),
    SnapshotSaved(Result<PathBuf, String>),
}

pub struct BackendProcess {
    child: Option<Child>,
}

impl Drop for BackendProcess {
    fn drop(&mut self) {
        let Some(child) = self.child.as_mut() else {
            return;
        };
        #[cfg(unix)]
        {
            // Ask uvicorn to run its graceful shutdown, then hard-stop if it lingers.
            let pid = child.id() as i32;
            unsafe {
                libc::kill(pid, libc::SIGTERM);
            }
            let deadline = std::time::Instant::now() + Duration::from_secs(3);
            while std::time::Instant::now() < deadline {
                if let Ok(Some(_)) = child.try_wait() {
                    return;
                }
                std::thread::sleep(Duration::from_millis(50));
            }
        }
        let _ = child.kill();
        let _ = child.wait();
    }
}

fn free_port() -> u16 {
    std::net::TcpListener::bind(("127.0.0.1", 0))
        .and_then(|l| l.local_addr())
        .map(|a| a.port())
        .unwrap_or(8765)
}

/// Spawns the Python backend from the repository unless FOG_BACKEND_URL is set.
pub fn start_local_backend() -> anyhow::Result<(BackendProcess, String, Option<String>)> {
    let token = uuid::Uuid::new_v4().simple().to_string();
    if let Ok(base) = std::env::var("FOG_BACKEND_URL") {
        let base = base.trim_end_matches('/').to_string();
        let tok = std::env::var("FOG_API_TOKEN").ok();
        return Ok((BackendProcess { child: None }, base, tok));
    }

    let repo = repo_root_dir();
    #[cfg(windows)]
    let (venv_py, fallback_py) = (repo.join(".venv/Scripts/python.exe"), "python");
    #[cfg(not(windows))]
    let (venv_py, fallback_py) = (repo.join(".venv/bin/python"), "python3");
    let python = if venv_py.is_file() {
        venv_py.to_string_lossy().to_string()
    } else {
        fallback_py.to_string()
    };
    let port = free_port();
    let base_url = format!("http://127.0.0.1:{port}");
    let log_dir = dirs_data_dir();
    let _ = std::fs::create_dir_all(&log_dir);
    let log = std::fs::File::create(log_dir.join("backend.log")).ok();
    let (out, err) = match log {
        Some(file) => {
            let err = file.try_clone().map(Stdio::from).unwrap_or_else(|_| Stdio::null());
            (Stdio::from(file), err)
        }
        None => (Stdio::null(), Stdio::null()),
    };

    let mut cmd = Command::new(&python);
    cmd.current_dir(&repo)
        .args([
            "-m",
            "uvicorn",
            "backend.bridge.server:app",
            "--host",
            "127.0.0.1",
            "--port",
            &port.to_string(),
            "--log-level",
            "warning",
        ])
        .env("FOG_API_TOKEN", &token)
        .stdout(out)
        .stderr(err)
        .stdin(Stdio::null());
    if let Some(parent) = repo.parent() {
        let _ = parent;
    }
    #[cfg(target_os = "linux")]
    {
        use std::os::unix::process::CommandExt;
        // If the desktop process dies abruptly (SIGKILL, crash), the backend still exits.
        unsafe {
            cmd.pre_exec(|| {
                libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGTERM);
                Ok(())
            });
        }
    }
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        const CREATE_NO_WINDOW: u32 = 0x0800_0000;
        cmd.creation_flags(CREATE_NO_WINDOW);
    }
    let child = cmd.spawn()?;
    Ok((BackendProcess { child: Some(child) }, base_url, Some(token)))
}

pub fn backend_log_path() -> PathBuf {
    dirs_data_dir().join("backend.log")
}

fn find_repo_root_from(start: &Path, max_levels: usize) -> Option<PathBuf> {
    let mut dir = Some(start);
    for _ in 0..max_levels {
        let cur = dir?;
        if cur.join("backend/bridge/server.py").is_file() {
            return Some(cur.to_path_buf());
        }
        dir = cur.parent();
    }
    None
}

pub fn repo_root_dir() -> PathBuf {
    if let Ok(raw) = std::env::var("FOG_REPO_ROOT") {
        let p = PathBuf::from(raw);
        if p.is_dir() {
            return p;
        }
    }
    if let Ok(exe) = std::env::current_exe() {
        if let Some(parent) = exe.parent() {
            if let Some(found) = find_repo_root_from(parent, 5) {
                return found;
            }
        }
    }
    if let Ok(cwd) = std::env::current_dir() {
        if let Some(found) = find_repo_root_from(&cwd, 5) {
            return found;
        }
    }
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("."))
}

fn dirs_data_dir() -> PathBuf {
    #[cfg(windows)]
    {
        std::env::var_os("LOCALAPPDATA")
            .or_else(|| std::env::var_os("APPDATA"))
            .or_else(|| std::env::var_os("USERPROFILE"))
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from("."))
            .join("fog-rescue-desktop")
    }
    #[cfg(not(windows))]
    {
        std::env::var_os("XDG_DATA_HOME")
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from(std::env::var_os("HOME").unwrap_or_default()).join(".local/share"))
            .join("fog-rescue-desktop")
    }
}

#[derive(Clone)]
pub struct Api {
    pub base: String,
    token: Option<String>,
    http: reqwest::Client,
    events: Sender<AppEvent>,
    ws_cmd: UnboundedSender<String>,
    fpv_tx: mpsc::Sender<Vec<u8>>,
    fpv_encoding: Arc<AtomicBool>,
    handle: tokio::runtime::Handle,
}

impl Api {
    pub fn new(
        base: String,
        token: Option<String>,
        events: Sender<AppEvent>,
        handle: tokio::runtime::Handle,
    ) -> Self {
        let (ws_cmd, cmd_rx) = mpsc::unbounded_channel::<String>();
        let (fpv_tx, fpv_rx) = mpsc::channel::<Vec<u8>>(2);
        let api = Self {
            base: base.trim_end_matches('/').to_string(),
            token,
            http: reqwest::Client::new(),
            events,
            ws_cmd,
            fpv_tx,
            fpv_encoding: Arc::new(AtomicBool::new(false)),
            handle,
        };
        api.handle.spawn(sim_ws_loop(api.base.clone(), api.events.clone(), cmd_rx));
        api.handle.spawn(fpv_ws_loop(api.base.clone(), api.events.clone(), fpv_rx));
        api
    }

    pub fn wait_ready(&self) {
        let api = self.clone();
        self.handle.spawn(async move {
            for _ in 0..120 {
                if let Ok(resp) = api.http.get(format!("{}/api/health", api.base)).send().await {
                    if resp.status().is_success() {
                        let _ = api.events.send(AppEvent::BackendReady);
                        api.fetch_track();
                        api.fetch_catalog();
                        api.fetch_task();
                        api.fetch_task_presets();
                        api.fetch_qr_boards();
                        api.fetch_scenario();
                        api.fetch_physics();
                        api.fetch_referee_report();
                        return;
                    }
                }
                tokio::time::sleep(Duration::from_millis(150)).await;
            }
            let _ = api.events.send(AppEvent::BackendFailed(
                "后端在 18 秒内未就绪，请查看 backend.log".into(),
            ));
        });
    }

    fn request(&self, method: reqwest::Method, path: &str) -> reqwest::RequestBuilder {
        let mut req = self.http.request(method, format!("{}{}", self.base, path));
        if let Some(token) = &self.token {
            req = req.header("X-Fog-Token", token);
        }
        req
    }

    fn spawn_json<T, F>(&self, method: reqwest::Method, path: String, body: Option<Value>, map: F)
    where
        T: DeserializeOwned + Send + 'static,
        F: FnOnce(Result<T, String>) -> AppEvent + Send + 'static,
    {
        let api = self.clone();
        self.handle.spawn(async move {
            let mut req = api.request(method, &path);
            if let Some(body) = body {
                req = req.json(&body);
            }
            let result = match req.send().await {
                Ok(resp) => {
                    let status = resp.status();
                    let text = resp.text().await.unwrap_or_default();
                    if status.is_success() {
                        serde_json::from_str::<T>(&text)
                            .map_err(|e| format!("响应解析失败: {e} ({text:.160})"))
                    } else {
                        let detail = serde_json::from_str::<Value>(&text)
                            .ok()
                            .and_then(|v| v.get("detail").and_then(|d| d.as_str()).map(str::to_string))
                            .unwrap_or_else(|| format!("HTTP {status}: {text:.160}"));
                        Err(detail)
                    }
                }
                Err(e) => Err(format!("请求后端失败: {e}")),
            };
            let _ = api.events.send(map(result));
        });
    }

    pub fn fetch_track(&self) {
        self.spawn_json(reqwest::Method::GET, "/api/track".into(), None, |r| match r {
            Ok(v) => AppEvent::Track(Box::new(v)),
            Err(e) => AppEvent::Notice(format!("加载赛道失败: {e}")),
        });
    }

    pub fn fetch_catalog(&self) {
        self.spawn_json(reqwest::Method::GET, "/api/projects/catalog".into(), None, |r| match r {
            Ok(v) => AppEvent::Catalog(v),
            Err(e) => AppEvent::Notice(format!("加载节点目录失败: {e}")),
        });
    }

    pub fn register_node(&self, input: NodeRegistrationInput) {
        let body = serde_json::to_value(input).ok();
        self.spawn_json(reqwest::Method::POST, "/api/projects".into(), body, AppEvent::Registered);
    }

    pub fn update_node(&self, id: &str, input: NodeRegistrationInput) {
        let body = serde_json::to_value(input).ok();
        self.spawn_json(
            reqwest::Method::PUT,
            format!("/api/projects/{id}"),
            body,
            AppEvent::Updated,
        );
    }

    pub fn delete_node(&self, id: &str) {
        self.spawn_json(
            reqwest::Method::DELETE,
            format!("/api/projects/{id}"),
            None,
            |r: Result<Value, String>| AppEvent::Deleted(r.map(|_| ())),
        );
    }

    pub fn start_build(&self, node_id: &str) {
        self.spawn_json(
            reqwest::Method::POST,
            format!("/api/projects/{node_id}/build"),
            None,
            AppEvent::BuildStarted,
        );
    }

    pub fn cancel_build(&self, job_id: &str) {
        self.spawn_json(
            reqwest::Method::POST,
            format!("/api/builds/{job_id}/cancel"),
            None,
            AppEvent::BuildCancelDone,
        );
    }

    pub fn poll_build(&self, job_id: String, since: usize) {
        self.spawn_json(
            reqwest::Method::GET,
            format!("/api/builds/{job_id}?since={since}"),
            None,
            |r| match r {
                Ok(v) => AppEvent::BuildLog(v),
                Err(e) => AppEvent::Notice(e),
            },
        );
    }

    pub fn start_run(&self, control: &str, algorithm: &str) {
        let body = serde_json::to_value(RunRequest {
            control: control.to_string(),
            algorithm: algorithm.to_string(),
        })
        .ok();
        self.spawn_json(reqwest::Method::POST, "/api/session/run".into(), body, AppEvent::RunStarted);
    }

    pub fn stop_run(&self) {
        self.spawn_json(reqwest::Method::POST, "/api/session/stop".into(), None, AppEvent::RunStopped);
    }

    pub fn poll_run(&self, since: usize) {
        self.spawn_json(
            reqwest::Method::GET,
            format!("/api/session/run?since={since}"),
            None,
            |r| match r {
                Ok(v) => AppEvent::RunLog(v),
                Err(e) => AppEvent::Notice(e),
            },
        );
    }

    pub fn fetch_task(&self) {
        self.spawn_json(reqwest::Method::GET, "/api/task/current".into(), None, |r| match r {
            Ok(v) => AppEvent::Task(Box::new(v)),
            Err(e) => AppEvent::Notice(format!("加载时序任务失败: {e}")),
        });
    }

    pub fn set_task_preset(&self, name: &str) {
        let body = serde_json::json!({ "preset": name });
        self.spawn_json(
            reqwest::Method::POST,
            "/api/task/preset".into(),
            Some(body),
            |r: Result<TaskCurrent, String>| match r {
                Ok(v) => AppEvent::Task(Box::new(v)),
                Err(e) => AppEvent::Notice(format!("切换任务预设失败: {e}")),
            },
        );
    }

    pub fn fetch_task_presets(&self) {
        self.spawn_json(
            reqwest::Method::GET,
            "/api/task/presets".into(),
            None,
            |r: Result<TaskPresetsResponse, String>| match r {
                Ok(v) => AppEvent::TaskPresets(v.presets),
                Err(e) => AppEvent::Notice(format!("加载任务预设列表失败: {e}")),
            },
        );
    }

    pub fn apply_custom_task(&self, req: TaskCustomRequest) {
        let body = serde_json::to_value(req).ok();
        self.spawn_json(
            reqwest::Method::POST,
            "/api/task/custom".into(),
            body,
            |r: Result<TaskCurrent, String>| AppEvent::TaskSaved(r.map(Box::new)),
        );
    }

    pub fn delete_task_preset(&self, name: &str) {
        self.spawn_json(
            reqwest::Method::DELETE,
            format!("/api/task/presets/{name}"),
            None,
            |r: Result<TaskCurrent, String>| match r {
                Ok(v) => AppEvent::TaskSaved(Ok(Box::new(v))),
                Err(e) => AppEvent::Notice(format!("删除自定义预设失败: {e}")),
            },
        );
    }

    pub fn fetch_qr_boards(&self) {
        self.spawn_json(
            reqwest::Method::GET,
            "/api/qr/boards".into(),
            None,
            |r: Result<QrBoardsState, String>| match r {
                Ok(v) => AppEvent::QrBoards(Box::new(v)),
                Err(e) => AppEvent::Notice(format!("加载二维码控制台失败: {e}")),
            },
        );
    }

    pub fn save_qr_boards(&self, req: QrBoardsUpdateRequest) {
        let body = serde_json::to_value(req).ok();
        self.spawn_json(
            reqwest::Method::PUT,
            "/api/qr/boards".into(),
            body,
            |r: Result<QrBoardsState, String>| AppEvent::QrBoardsSaved(r.map(Box::new)),
        );
    }

    pub fn activate_qr_entry(&self, board_id: &str, entry_index: usize) {
        let body = serde_json::json!({ "entry_index": entry_index });
        self.spawn_json(
            reqwest::Method::POST,
            format!("/api/qr/boards/{board_id}/activate"),
            Some(body),
            |r: Result<QrBoardsState, String>| AppEvent::QrBoardsSaved(r.map(Box::new)),
        );
    }

    pub fn reset_qr_boards(&self) {
        self.spawn_json(
            reqwest::Method::POST,
            "/api/qr/boards/reset".into(),
            None,
            |r: Result<QrBoardsState, String>| AppEvent::QrBoardsSaved(r.map(Box::new)),
        );
    }

    pub fn fetch_physics(&self) {
        self.spawn_json(
            reqwest::Method::GET,
            "/api/physics".into(),
            None,
            |r: Result<PhysicsConfigResponse, String>| match r {
                Ok(v) => AppEvent::Physics(Box::new(v)),
                Err(e) => AppEvent::Notice(format!("加载物理参数失败: {e}")),
            },
        );
    }

    pub fn update_physics(&self, req: PhysicsUpdateRequest) {
        let body = serde_json::to_value(req).ok();
        self.spawn_json(
            reqwest::Method::POST,
            "/api/physics".into(),
            body,
            |r: Result<PhysicsConfigResponse, String>| AppEvent::PhysicsSaved(r.map(Box::new)),
        );
    }

    pub fn reset_physics(&self) {
        self.spawn_json(
            reqwest::Method::POST,
            "/api/physics/reset".into(),
            None,
            |r: Result<PhysicsConfigResponse, String>| AppEvent::PhysicsSaved(r.map(Box::new)),
        );
    }

    pub fn fetch_hil_status(&self) {
        self.spawn_json(
            reqwest::Method::GET,
            "/api/hil/status".into(),
            None,
            |r: Result<HilStatusResponse, String>| match r {
                Ok(v) => AppEvent::HilStatus(Box::new(v)),
                Err(e) => AppEvent::Notice(format!("加载 HIL 状态失败: {e}")),
            },
        );
    }

    pub fn update_hil_config(&self, fpv_delay_ms: f64) {
        let body = serde_json::json!({ "fpv_delay_ms": fpv_delay_ms });
        self.spawn_json(
            reqwest::Method::POST,
            "/api/hil/config".into(),
            Some(body),
            |r: Result<HilStatusResponse, String>| AppEvent::HilSaved(r.map(Box::new)),
        );
    }

    pub fn fetch_scenario(&self) {
        self.spawn_json(
            reqwest::Method::GET,
            "/api/scenario".into(),
            None,
            |r: Result<ScenarioConfig, String>| match r {
                Ok(v) => AppEvent::Scenario(v),
                Err(e) => AppEvent::Notice(format!("加载场景配置失败: {e}")),
            },
        );
    }

    pub fn update_scenario(&self, req: ScenarioUpdateRequest) {
        let body = serde_json::to_value(req).ok();
        self.spawn_json(
            reqwest::Method::POST,
            "/api/scenario".into(),
            body,
            |r: Result<ScenarioConfig, String>| match r {
                Ok(v) => AppEvent::Scenario(v),
                Err(e) => AppEvent::Notice(format!("更新场景配置失败: {e}")),
            },
        );
    }

    pub fn fetch_referee_report(&self) {
        self.spawn_json(
            reqwest::Method::GET,
            "/api/referee/report".into(),
            None,
            |r: Result<RefereeReport, String>| match r {
                Ok(v) => AppEvent::RefereeReport(Box::new(v)),
                Err(e) => AppEvent::Notice(format!("加载裁判报告失败: {e}")),
            },
        );
    }

    pub fn set_referee_profile(&self, profile: &str) {
        let body = serde_json::json!({ "profile": profile });
        self.spawn_json(
            reqwest::Method::POST,
            "/api/referee/config".into(),
            Some(body),
            |r: Result<RefereeReport, String>| match r {
                Ok(v) => AppEvent::RefereeReport(Box::new(v)),
                Err(e) => AppEvent::Notice(format!("切换裁判模式失败: {e}")),
            },
        );
    }

    pub fn set_referee_auto_pause(&self, enabled: bool) {
        let body = serde_json::json!({ "auto_pause_on_violation": enabled });
        self.spawn_json(
            reqwest::Method::POST,
            "/api/referee/config".into(),
            Some(body),
            |r: Result<RefereeReport, String>| match r {
                Ok(v) => AppEvent::RefereeReport(Box::new(v)),
                Err(e) => AppEvent::Notice(format!("切换违规自动暂停失败: {e}")),
            },
        );
    }

    pub fn fetch_vision_debug(&self) {
        self.spawn_json(
            reqwest::Method::GET,
            "/api/vision/debug".into(),
            None,
            |r: Result<VisionDebug, String>| match r {
                Ok(v) => AppEvent::VisionDebug(Box::new(v)),
                Err(_) => AppEvent::VisionDebug(Box::new(VisionDebug::default())),
            },
        );
    }

    pub fn export_referee_report(&self) {
        self.spawn_json(
            reqwest::Method::POST,
            "/api/referee/export".into(),
            None,
            |r: Result<RefereeExportResponse, String>| {
                AppEvent::RefereeExported(r.map(|resp| resp.path))
            },
        );
    }

    pub fn pick_folder_async(&self) {
        let events = self.events.clone();
        self.handle.spawn(async move {
            let picked = rfd::AsyncFileDialog::new()
                .pick_folder()
                .await
                .map(|h| h.path().to_path_buf());
            let _ = events.send(AppEvent::FolderPicked(picked));
        });
    }

    pub fn save_snapshot_async(&self, path: PathBuf, bytes: Vec<u8>) {
        let events = self.events.clone();
        self.handle.spawn(async move {
            let result = (async move {
                if let Some(parent) = path.parent() {
                    tokio::fs::create_dir_all(parent).await.map_err(|e| e.to_string())?;
                }
                tokio::fs::write(&path, bytes).await.map_err(|e| e.to_string())?;
                Ok(path)
            })
            .await;
            let _ = events.send(AppEvent::SnapshotSaved(result));
        });
    }

    pub fn send_ws(&self, cmd: Value) {
        let _ = self.ws_cmd.send(cmd.to_string());
    }

    pub fn send_fpv(&self, jpeg: Vec<u8>) {
        let _ = self.fpv_tx.try_send(jpeg);
    }

    /// Encodes raw RGBA8 FPV pixels (plus optional fog veil) on a blocking worker thread.
    pub fn send_fpv_raw(&self, rgba: Vec<u8>, width: u32, height: u32, overlay: f32) {
        if self.fpv_encoding.swap(true, Ordering::AcqRel) {
            return;
        }
        let flag = self.fpv_encoding.clone();
        let tx = self.fpv_tx.clone();
        self.handle.spawn_blocking(move || {
            let mut rgb = Vec::with_capacity((width * height * 3) as usize);
            for px in rgba.chunks_exact(4) {
                if overlay > 0.005 {
                    let a = overlay;
                    let blend = |src: u8, veil: f32| ((src as f32) * (1.0 - a) + veil * a).round() as u8;
                    rgb.push(blend(px[0], 241.0));
                    rgb.push(blend(px[1], 246.0));
                    rgb.push(blend(px[2], 250.0));
                } else {
                    rgb.extend_from_slice(&px[..3]);
                }
            }
            let mut jpeg = Vec::new();
            let mut enc = JpegEncoder::new_with_quality(&mut jpeg, 72);
            if enc.encode(&rgb, width, height, ExtendedColorType::Rgb8).is_ok() {
                let _ = tx.try_send(jpeg);
            }
            flag.store(false, Ordering::Release);
        });
    }
}

async fn sim_ws_loop(
    base: String,
    events: Sender<AppEvent>,
    mut cmds: mpsc::UnboundedReceiver<String>,
) {
    let url = format!("{}/ws/sim", base.replacen("http", "ws", 1));
    loop {
        match tokio_tungstenite::connect_async(&url).await {
            Ok((ws, _)) => {
                let _ = events.send(AppEvent::Ws(true));
                let (mut write, mut read) = ws.split();
                loop {
                    tokio::select! {
                        msg = read.next() => {
                            match msg {
                                Some(Ok(Message::Text(text))) => {
                                    if let Ok(frame) = serde_json::from_str::<Frame>(&text) {
                                        let _ = events.send(AppEvent::Frame(frame));
                                    }
                                }
                                Some(Ok(Message::Close(_))) | None => break,
                                Some(Err(_)) => break,
                                _ => {}
                            }
                        }
                        Some(cmd) = cmds.recv() => {
                            if write.send(Message::Text(cmd.into())).await.is_err() {
                                break;
                            }
                        }
                    }
                }
                let _ = events.send(AppEvent::Ws(false));
            }
            Err(_) => {
                let _ = events.send(AppEvent::Ws(false));
            }
        }
        tokio::time::sleep(Duration::from_millis(900)).await;
    }
}

async fn fpv_ws_loop(base: String, _events: Sender<AppEvent>, mut rx: mpsc::Receiver<Vec<u8>>) {
    let url = format!("{}/ws/fpv_in", base.replacen("http", "ws", 1));
    let mut conn: Option<_> = None;
    loop {
        let Some(jpeg) = rx.recv().await else { break };
        if conn.is_none() {
            if let Ok((ws, _)) = tokio_tungstenite::connect_async(&url).await {
                conn = Some(ws);
            }
        }
        if let Some(ws) = conn.as_mut() {
            if ws.send(Message::Binary(jpeg.into())).await.is_err() {
                conn = None;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn repo_root_dir_contains_backend_server() {
        let root = repo_root_dir();
        assert!(
            root.join("backend/bridge/server.py").is_file(),
            "expected backend/bridge/server.py under {}",
            root.display()
        );
    }
}
