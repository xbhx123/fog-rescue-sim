use eframe::egui;
use fog_rescue_desktop::app::FogApp;

fn main() -> eframe::Result<()> {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1440.0, 900.0])
            .with_min_inner_size([1120.0, 700.0])
            .with_title("雾境驰援 · 仿真工作台"),
        renderer: eframe::Renderer::Wgpu,
        ..Default::default()
    };
    eframe::run_native(
        "fog-rescue-desktop",
        options,
        Box::new(|cc| Ok(Box::new(FogApp::new(cc)?))),
    )
}
