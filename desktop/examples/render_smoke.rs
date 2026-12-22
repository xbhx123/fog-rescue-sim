//! Headless renderer smoke test: renders the track with the real wgpu pipeline and
//! writes global/FPV JPEGs without opening a window.

use std::path::PathBuf;
use std::sync::Arc;

use eframe::egui::mutex::RwLock;

use fog_rescue_desktop::fonts::load_cjk_font;
use fog_rescue_desktop::render::atlas::Atlas;
use fog_rescue_desktop::render::scene;
use fog_rescue_desktop::render::{OrbitCamera, Renderer, FPV_H, FPV_W};
use fog_rescue_desktop::types::{Frame, TrackPayload};

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    let repo = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("."));
    let out_dir = std::env::args().nth(1).map(PathBuf::from).unwrap_or_else(|| PathBuf::from("/tmp/opencode"));
    std::fs::create_dir_all(&out_dir)?;

    let fixture = repo.join("desktop/tests/fixtures/track_v1_payload.json");
    let payload: TrackPayload = serde_json::from_str(&std::fs::read_to_string(&fixture)?)?;
    let font = load_cjk_font();
    let atlas = Atlas::build(font.as_deref());
    let mesh = scene::build_static(&payload, &atlas);
    let (signs, billboards) = scene::build_sign_layer(&payload.track, &atlas);
    let fog = scene::build_fog_clouds(&payload.track, &atlas);
    let route = scene::build_demo_route(&payload, payload.track.arena.inner_height_m as f32);
    if std::env::var("FOG_DUMP_ATLAS").is_ok() {
        let mut ppm = format!("P6\n{} {}\n255\n", atlas.width, atlas.height).into_bytes();
        for px in atlas.pixels.chunks_exact(4) {
            ppm.extend_from_slice(&px[..3]);
        }
        std::fs::write(out_dir.join("atlas.ppm"), ppm)?;
    }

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
    let egui_renderer = egui_wgpu::Renderer::new(&device, wgpu::TextureFormat::Rgba8UnormSrgb, None, 1, false);
    // egui_wgpu's RenderState borrows no surfaces; an offscreen target format is enough.
    let render_state = egui_wgpu::RenderState {
        adapter,
        available_adapters: Vec::new(),
        device,
        queue,
        target_format: wgpu::TextureFormat::Rgba8UnormSrgb,
        renderer: Arc::new(RwLock::new(egui_renderer)),
    };
    let mut renderer = Renderer::new(&render_state, &mesh, (FPV_W, FPV_H), &atlas, &signs, &billboards, &fog, &route);

    let scenario = std::env::args().nth(2).unwrap_or_else(|| "start".into());
    let (frame, top_view) = match scenario.as_str() {
        "fog" => (
            Frame {
                x_m: 0.20,
                y_m: 2.20,
                yaw_rad: -std::f64::consts::FRAC_PI_2,
                x_3d: 0.20,
                y_3d: 0.0,
                z_3d: 0.20,
                v_mps: 0.3,
                agent_id: "demo_autopilot".into(),
                demo_stage: "雾区".into(),
                fog_enabled: true,
                fog_alpha: 0.75,
                pedestrian_x_m: 0.39,
                pedestrian_y_m: 1.28,
                tof_min_range_m: 0.4,
                ..Default::default()
            },
            false,
        ),
        "signs" => (
            Frame {
                x_m: 0.20,
                y_m: 2.20,
                yaw_rad: -std::f64::consts::FRAC_PI_2,
                x_3d: 0.20,
                y_3d: 0.0,
                z_3d: 0.20,
                fog_enabled: false,
                pedestrian_x_m: 0.39,
                pedestrian_y_m: 1.28,
                ..Default::default()
            },
            false,
        ),
        "top" => (
            Frame {
                x_m: 0.5,
                y_m: 1.0,
                yaw_rad: 0.4,
                x_3d: 0.5,
                z_3d: 1.4,
                pedestrian_x_m: 0.39,
                pedestrian_y_m: 1.28,
                fog_enabled: true,
                ..Default::default()
            },
            true,
        ),
        _ => (
            Frame {
                x_m: 0.2,
                y_m: 0.84,
                yaw_rad: std::f64::consts::FRAC_PI_2,
                x_3d: 0.2,
                z_3d: 2.4 - 0.84,
                v_mps: 0.35,
                pedestrian_x_m: 0.39,
                pedestrian_y_m: 1.28,
                agent_id: "demo_autopilot".into(),
                demo_stage: "出发区".into(),
                fog_enabled: true,
                fog_alpha: 0.25,
                ..Default::default()
            },
            false,
        ),
    };
    let arena = &payload.track.arena;
    let camera = OrbitCamera::initial(arena.inner_width_m as f32, arena.inner_height_m as f32);
    for _ in 0..2 {
        renderer.render((1280, 760), top_view, &camera, arena, arena.inner_height_m as f32, Some(&frame));
    }
    if let Some(jpeg) = renderer.capture_global_jpeg() {
        std::fs::write(out_dir.join("render_global.jpg"), jpeg)?;
    }
    if let Some(jpeg) = renderer.capture_fpv_jpeg() {
        std::fs::write(out_dir.join("render_fpv.jpg"), jpeg)?;
    }
    println!("wrote renders to {}", out_dir.display());
    Ok(())
}
