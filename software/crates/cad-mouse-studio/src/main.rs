mod app;
mod calibration_view;
mod cli;
mod hid_worker;
mod led_view;
mod pose_view;
mod profiles_view;
mod recorder;
mod serial_view;
mod serial_worker;
mod update_view;

use app::{CadMouseStudioApp, StartupOptions};
use eframe::egui;

fn main() -> eframe::Result {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.iter().any(|arg| arg == "--help" || arg == "-h") {
        println!("{}", cli::USAGE);
        return Ok(());
    }
    if let Some(exit_code) = cli::run(&args) {
        if exit_code != 0 {
            std::process::exit(exit_code);
        }
        return Ok(());
    }
    let simulate_all = args.iter().any(|arg| arg == "--simulate");
    let simulate_serial_only = args.iter().any(|arg| arg == "--simulate-serial");
    let options = StartupOptions {
        simulate_hid: simulate_all,
        simulate_serial: simulate_all || simulate_serial_only,
    };
    let native_options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1200.0, 900.0])
            .with_min_inner_size([820.0, 680.0]),
        ..Default::default()
    };

    eframe::run_native(
        "CAD Mouse Studio",
        native_options,
        Box::new(move |cc| Ok(Box::new(CadMouseStudioApp::new(&cc.egui_ctx, options)))),
    )
}
