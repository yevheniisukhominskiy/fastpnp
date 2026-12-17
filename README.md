# FastPnP

Fast, deterministic, cross-platform Pick-and-Place (SMT) controller written in Rust.

> **Status:** Early development (`0.1.0 MVP` in progress). See [ROADMAP.md](ROADMAP.md) for the iteration plan.

## Why FastPnP?

- **Native & Fast:** Built in Rust with no JVM overhead and predictable latency for motion and vision.
- **One Command Set:** GUI, CLI, and MCP (AI agent tools) all drive the same `fastpnp-engine` command pipeline.
- **Hardware-Free Testing:** Built-in `fastpnp-hal` simulator lets you develop and test jobs without a physical machine.
- **Git-Friendly Projects:** Deterministic JSON formatting and stable IDs.

## Workspace Architecture

| Crate | Responsibility |
| --- | --- |
| `crates/units` | Physical units (`Mm`, `Deg`, `Location`, `Point2D`) |
| `crates/engine` | Project model, validation, commands, undo/redo (no UI, no I/O) |
| `crates/hal` | Hardware traits (`MotionController`, cameras, actuators) + simulator |
| `crates/vision` | Pure-Rust fiducial & bottom-camera part alignment pipeline |
| `crates/storage` | Deterministic JSON project save/load and importers |
| `crates/mcp` | MCP adapter exposing engine/HAL tools for AI agents |
| `crates/app` | Top-level application composition and `egui` UI |
| `apps/fastpnp-desktop` | Graphical desktop application (`eframe` / `egui`) |
| `apps/fastpnp-cli` | CLI launcher and headless runner |

## Quick Start

See [docs/quickstart.md](docs/quickstart.md) for the full step-by-step guide (including KiCad `.pos` import, MCP `stdio` mode, and `nozzle_to_camera_offset` calibration).

```sh
cargo build --workspace
cargo test --workspace
cargo run -p fastpnp-desktop
```

## Contributing

Read [VISION.md](VISION.md), [AGENTS.md](AGENTS.md), and [CONTRIBUTING.md](CONTRIBUTING.md) before opening a PR.
Check [ROADMAP.md](ROADMAP.md) or GitHub Issues, comment `claimed` on an issue you want to take, and run `cargo fmt --check`, `cargo clippy --workspace --all-targets -- -D warnings`, and `cargo test --workspace` before submitting.

## License

Dual-licensed under `MIT OR Apache-2.0`.
