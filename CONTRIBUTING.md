# Contributing to FastPnP

Start with [VISION.md](VISION.md) and [AGENTS.md](AGENTS.md).

## Build and Run

```sh
cargo build --workspace
cargo test --workspace
cargo run -p fastpnp-desktop
cargo run -p fastpnp-cli
```

## Workspace Structure

| Crate | Responsibility |
| --- | --- |
| `crates/units` | Physical units (`Mm`, `Deg`, `Location`, `Point2D`) |
| `crates/engine` | Project model, validation, commands, undo/redo (no UI, no I/O) |
| `crates/hal` | Hardware traits (`MotionController`, cameras, actuators) + simulator |
| `crates/vision` | Pure-Rust fiducial & bottom-camera part alignment pipeline |
| `crates/storage` | Deterministic JSON project save/load and importers |
| `crates/app` | Top-level application composition and `egui` UI |
| `apps/fastpnp-desktop` | Graphical desktop launcher (`eframe` / `egui`) |
| `apps/fastpnp-cli` | CLI launcher and headless runner |

## How to Pick a Task

1. Open GitHub Issues and look for `good first issue` or an unclaimed milestone task.
2. Comment `claimed` on the issue so others know it is taken.
3. Create a branch, implement the change with unit tests, and run `cargo fmt`, `cargo clippy`, and `cargo test`.
4. Open a PR with `Fixes #<issue_number>`.
