//! Command-line launcher for FastPnP.

use fastpnp_app::FastPnpApp;
use fastpnp_engine::{Command, Placement};
use fastpnp_hal::MotionController;
use fastpnp_units::{Deg, Location, Mm};

fn main() {
    let mut app = FastPnpApp::default();

    if std::env::args().any(|arg| arg == "--mcp") {
        let stdin = std::io::stdin();
        let stdout = std::io::stdout();
        if let Err(err) = fastpnp_mcp::stdio::serve_stdio(
            stdin.lock(),
            stdout.lock(),
            &mut app.engine,
            &mut app.controller,
        ) {
            eprintln!("MCP stdio error: {err}");
            std::process::exit(1);
        }
        return;
    }

    if let Err(err) = app.controller.home() {
        eprintln!("Failed to home simulator: {err}");
        std::process::exit(1);
    }

    let placement = Placement {
        designator: "R1".to_string(),
        package: "0603".to_string(),
        location: Location {
            x: Mm(10.0),
            y: Mm(20.0),
            z: Mm(0.0),
            rotation: Deg(90.0),
        },
        enabled: true,
    };

    if let Err(err) = app.engine.execute(Command::AddPlacement(placement)) {
        eprintln!("Engine error: {err}");
        std::process::exit(1);
    }

    println!(
        "FastPnP initialized. Placements: {}, Simulator pos: {:?}",
        app.engine.project().board.placements.len(),
        app.controller.position()
    );
}
