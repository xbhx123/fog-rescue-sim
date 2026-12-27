//! Headless stdin/stdout pipe rendering real wgpu 720x540 FPV JPEGs (and optional 3D global view)
//! for closed-loop evaluation and demo video recording.
//!
//! Protocol:
//!   stdin:  newline-delimited JSON `{"frame": <Frame>, "hint_matrix": [[0/1]], "bay_numbers": [...], ...}`
//!   stdout: 4-byte little-endian length prefix followed by raw FPV JPEG bytes (quality 72 + fog veil).
//!           When `capture_global` is true, also writes a second 4-byte LE length prefix + global JPEG.
//! All diagnostics go to stderr so stdout stays strictly binary-clean.

use std::io::{self, BufRead, Write};
use std::path::PathBuf;
use std::sync::Arc;

use eframe::egui::mutex::RwLock;
use fog_rescue_desktop::fonts::load_cjk_font;
use fog_rescue_desktop::render::atlas::Atlas;
use fog_rescue_desktop::render::scene;
use fog_rescue_desktop::render::{
    CameraMode, OrbitCamera, RenderOverlays, Renderer, TopViewState, FPV_H, FPV_W,
};
use fog_rescue_desktop::types::{Frame, TrackPayload};
use glam::Vec3;
use serde::Deserialize;

#[derive(Deserialize, Default)]
struct OverlayRequest {
    #[serde(default)]
    show_route: bool,
    #[serde(default = "default_true")]
    show_trail: bool,
    #[serde(default = "default_true")]
    show_tof: bool,
    #[serde(default)]
    show_zones: bool,
    #[serde(default = "default_true")]
    show_obb: bool,
}

fn default_true() -> bool {
    true
}

impl From<OverlayRequest> for RenderOverlays {
    fn from(o: OverlayRequest) -> Self {
        Self {
            show_route: o.show_route,
            show_trail: o.show_trail,
            show_tof: o.show_tof,
            show_zones: o.show_zones,
            show_obb: o.show_obb,
        }
    }
}

#[derive(Deserialize)]
struct RenderRequest {
    frame: Frame,
    #[serde(default)]
    hint_matrix: Option<Vec<Vec<u8>>>,
    #[serde(default)]
    bay_numbers: Option<Vec<String>>,
    #[serde(default)]
    global_size: Option<[u32; 2]>,
    #[serde(default)]
    capture_global: bool,
    #[serde(default)]
    overlays: Option<OverlayRequest>,
    #[serde(default)]
    camera_mode: Option<String>,
    #[serde(default)]
    camera_yaw: Option<f32>,
    #[serde(default)]
    camera_pitch: Option<f32>,
    #[serde(default)]
    camera_distance: Option<f32>,
    #[serde(default)]
    camera_target: Option<[f32; 3]>,
}

fn parse_camera_mode(s: Option<&str>) -> CameraMode {
    match s.unwrap_or("orbit") {
        "top" => CameraMode::TopOrtho,
        "follow_chase" => CameraMode::FollowChase,
        "follow_top" => CameraMode::FollowTop,
        _ => CameraMode::FreeOrbit,
    }
}

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    let repo = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("."));
    let payload_path = std::env::args()
        .nth(1)
        .map(PathBuf::from)
        .unwrap_or_else(|| repo.join("desktop/tests/fixtures/track_v1_payload.json"));
    let payload: TrackPayload = serde_json::from_str(&std::fs::read_to_string(&payload_path)?)?;
    let font_bytes = load_cjk_font();
    let atlas = Atlas::build_scene(font_bytes.as_deref(), None, None);
    let mesh = scene::build_static_with_qr_posts(&payload, &atlas, false);
    let (signs, billboards) = scene::build_sign_layer_with_qr(&payload.track, &atlas, None);
    let posts = scene::build_qr_posts(&payload.track, None);
    let fog = scene::build_fog_clouds(&payload.track, &atlas);
    let route = scene::build_demo_route(&payload, payload.track.arena.inner_height_m as f32);

    let instance = wgpu::Instance::default();
    let adapter = instance
        .request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::LowPower,
            compatible_surface: None,
            force_fallback_adapter: false,
        })
        .await
        .ok_or_else(|| anyhow::anyhow!("no compatible wgpu adapter"))?;
    let (device, queue) = adapter.request_device(&wgpu::DeviceDescriptor::default(), None).await?;
    let egui_renderer =
        egui_wgpu::Renderer::new(&device, wgpu::TextureFormat::Rgba8UnormSrgb, None, 1, false);
    let render_state = egui_wgpu::RenderState {
        adapter,
        available_adapters: Vec::new(),
        device,
        queue,
        target_format: wgpu::TextureFormat::Rgba8UnormSrgb,
        renderer: Arc::new(RwLock::new(egui_renderer)),
    };
    let mut renderer = Renderer::new(
        &render_state,
        &mesh,
        (FPV_W, FPV_H),
        &atlas,
        &signs,
        &billboards,
        &fog,
        &route,
    );
    renderer.update_signs(&signs, &posts, &billboards);

    let arena = &payload.track.arena;
    let arena_w = if arena.inner_width_m > 0.1 {
        arena.inner_width_m as f32
    } else {
        3.2
    };
    let arena_h = if arena.inner_height_m > 0.1 {
        arena.inner_height_m as f32
    } else {
        2.4
    };
    let base_camera = OrbitCamera::initial(arena_w, arena_h);
    let top_state = TopViewState::initial(arena_w, arena_h);
    let mut cur_global_size: (u32, u32) = (160, 120);

    let mut last_hint: Option<Vec<Vec<u8>>> = None;
    let mut last_bays: Option<Vec<String>> = None;
    let stdin = io::stdin();
    let stdout = io::stdout();
    let mut out = io::BufWriter::new(stdout.lock());

    for line in stdin.lock().lines() {
        let line = line?;
        if line.trim().is_empty() {
            continue;
        }
        let req: RenderRequest = serde_json::from_str(&line)?;
        let hint = req.hint_matrix.filter(|m| m.len() >= 21);
        let bays = req
            .bay_numbers
            .or_else(|| {
                if req.frame.bay_numbers.len() == 4 {
                    Some(req.frame.bay_numbers.clone())
                } else {
                    None
                }
            })
            .filter(|b| b.len() == 4);

        if hint != last_hint || bays != last_bays {
            let slot_refs: [Option<&[Vec<u8>]>; 4] = [hint.as_deref(), None, None, None];
            let new_atlas = Atlas::build_scene_multi(
                font_bytes.as_deref(),
                &slot_refs,
                bays.as_deref(),
            );
            renderer.update_atlas(&new_atlas);
            last_hint = hint;
            last_bays = bays;
        }

        if let Some([gw, gh]) = req.global_size {
            cur_global_size = (gw.max(64), gh.max(64));
        }
        let mode = parse_camera_mode(req.camera_mode.as_deref());
        let mut camera = base_camera;
        if let Some(yaw) = req.camera_yaw {
            camera.yaw = yaw;
        }
        if let Some(pitch) = req.camera_pitch {
            camera.pitch = pitch;
        }
        if let Some(dist) = req.camera_distance {
            camera.distance = dist;
        }
        if let Some([tx, ty, tz]) = req.camera_target {
            camera.target = Vec3::new(tx, ty, tz);
        }
        let overlays = req
            .overlays
            .map(RenderOverlays::from)
            .unwrap_or_default();

        if req.capture_global {
            renderer.render_with_options(
                cur_global_size,
                mode,
                &camera,
                &top_state,
                overlays,
                arena,
                arena_h,
                Some(&req.frame),
            );
        } else {
            renderer.render_fpv_only(arena, arena_h, &req.frame);
        }
        let jpeg = renderer
            .capture_fpv_upload_jpeg(req.frame.fog_enabled, req.frame.fog_alpha as f32)
            .ok_or_else(|| anyhow::anyhow!("failed to read back FPV JPEG"))?;
        let len = (jpeg.len() as u32).to_le_bytes();
        out.write_all(&len)?;
        out.write_all(&jpeg)?;
        if req.capture_global {
            let gjpeg = renderer
                .capture_global_jpeg()
                .ok_or_else(|| anyhow::anyhow!("failed to read back global JPEG"))?;
            let glen = (gjpeg.len() as u32).to_le_bytes();
            out.write_all(&glen)?;
            out.write_all(&gjpeg)?;
        }
        out.flush()?;
    }
    Ok(())
}
