//! Graphical desktop launcher for FastPnP.

use fastpnp_app::FastPnpDesktopApp;

fn main() -> eframe::Result<()> {
    let native_options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("FastPnP — SMT Pick & Place Controller")
            .with_inner_size([1440.0, 900.0])
            .with_min_inner_size([1024.0, 680.0]),
        ..eframe::NativeOptions::default()
    };

    eframe::run_native(
        "FastPnP",
        native_options,
        Box::new(|cc| Ok(Box::new(FastPnpDesktopApp::new(cc)))),
    )
}
