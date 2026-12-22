//! Renders recorded VehicleStateFrames with the real wgpu pipeline for side-by-side
//! perception comparison against the legacy WebGL frontend (no window opens).

use std::io::BufRead;
use std::path::PathBuf;
use std::sync::Arc;

use eframe::egui::mutex::RwLock;
use fog_rescue_desktop::fonts::load_cjk_font;
use fog_rescue_desktop::render::atlas::Atlas;
use fog_rescue_desktop::render::scene;
use fog_rescue_desktop::render::{OrbitCamera, Renderer, FPV_H, FPV_W};
use fog_rescue_desktop::types::{Frame, TrackPayload};
use serde::Deserialize;

#[derive(Deserialize)]
struct Record {
    step: u64,
    frame: Frame,
}

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    let mut args = std::env::args().skip(1);
    let input = args.next().ok_or_else(|| anyhow::anyhow!("usage: render_frames <frames.jsonl> <out_dir>"))?;
    let out_dir = PathBuf::from(args.next().ok_or_else(|| anyhow::anyhow!("missing out_dir"))?);
    std::fs::create_dir_all(&out_dir)?;
    let repo = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("."));
    let payload: TrackPayload = serde_json::from_str(&std::fs::read_to_string(
        repo.join("desktop/tests/fixtures/track_v1_payload.json"),
    )?)?;
    let font = load_cjk_font();
    let atlas = Atlas::build(font.as_deref());
    let mesh = scene::build_static(&payload, &atlas);
    let (signs, billboards) = scene::build_sign_layer(&payload.track, &atlas);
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
    let egui_renderer = egui_wgpu::Renderer::new(&device, wgpu::TextureFormat::Rgba8UnormSrgb, None, 1, false);
    let render_state = egui_wgpu::RenderState {
        adapter,
        available_adapters: Vec::new(),
        device,
        queue,
        target_format: wgpu::TextureFormat::Rgba8UnormSrgb,
        renderer: Arc::new(RwLock::new(egui_renderer)),
    };
    let mut renderer = Renderer::new(&render_state, &mesh, (FPV_W, FPV_H), &atlas, &signs, &billboards, &fog, &route);
    let arena = &payload.track.arena;
    let camera = OrbitCamera::initial(arena.inner_width_m as f32, arena.inner_height_m as f32);

    for line in std::io::BufReader::new(std::fs::File::open(&input)?).lines() {
        let line = line?;
        if line.trim().is_empty() {
            continue;
        }
        let rec: Record = serde_json::from_str(&line)?;
        renderer.render((1280, 760), false, &camera, arena, arena.inner_height_m as f32, Some(&rec.frame));
        if let Some(jpeg) = renderer.capture_fpv_jpeg() {
            std::fs::write(out_dir.join(format!("rust_{}.jpg", rec.step)), jpeg)?;
        }
        if let Some(jpeg) = renderer.capture_global_jpeg() {
            std::fs::write(out_dir.join(format!("rust_global_{}.jpg", rec.step)), jpeg)?;
        }
    }
    println!("rendered frames from {input} to {}", out_dir.display());
    Ok(())
}
