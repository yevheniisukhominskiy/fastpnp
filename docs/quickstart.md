# FastPnP Quickstart & Hardware Setup Guide

This guide walks you from a fresh clone to running the FastPnP simulator, importing a KiCad `.pos` file, and calibrating `nozzle_to_camera_offset` for real G-code hardware.

## 1. Prerequisites & Build

Install the stable Rust toolchain (`rustup`), then clone and build the workspace:

```sh
git clone https://github.com/yevheniisukhominskiy/fastpnp.git
cd fastpnp
cargo build --workspace
cargo test --workspace
```

## 2. Run the Simulator

### Desktop UI (`fastpnp-desktop`)

```sh
cargo run -p fastpnp-desktop
```

In the desktop app you can:
- Use the **Jog** panel (bottom-left) to home (`Home`) and move `X`, `Y`, `Z`, `C` with step presets (`50`, `10`, `1.0`, `0.1`, `0.01`).
- Inspect **Top** and **Bottom** simulated camera feeds with the millimeter reticle and Vision overlay.
- Edit **Packages**, **Parts**, and **Feeders** (including **Capture from Camera** and **Test Pick**).
- Run or step through the **Job** on the 2D table view, and save/load projects as deterministic JSON via **File**.

### CLI & MCP Server (`fastpnp-cli`)

Run the headless CLI smoke runner:

```sh
cargo run -p fastpnp-cli
```

Or start the JSON-RPC 2.0 `stdio` MCP server for AI agents (see [MCP Documentation](mcp.md)):

```sh
cargo run -p fastpnp-cli -- --mcp
```

## 3. Importing a KiCad `.pos` File

1. Export your component placement file from KiCad (`File -> Fabrication Outputs -> Component Placement (.pos)` in CSV or ASCII format, `mm` units).
2. In `fastpnp-desktop`, open the **Job** tab and import the `.pos` file, or use the MCP `import_pos` tool.
3. Missing packages/parts are auto-stubbed so you can refine package dimensions, feeder assignments, and `Enabled` flags immediately.

## 4. Calibrating `nozzle_to_camera_offset`

When moving from the simulator to a physical G-code machine, the top-looking-down camera and the pick nozzle sit at different XY coordinates. FastPnP stores this vector in `HeadConfig::nozzle_to_camera_offset`:

$$\text{camera\_pos} = \text{nozzle\_pos} + \text{nozzle\_to\_camera\_offset}$$

To measure it on your machine:
1. Place a small piece of double-sided tape or clay on the bed and lower the nozzle to leave a clear mark. Record the nozzle's `X, Y` position (`nozzle_pos`).
2. Jog the machine until the **Top Camera** crosshair is centered directly over that mark. Record the reported `X, Y` position (`camera_pos`).
3. Compute `nozzle_to_camera_offset = camera_pos - nozzle_pos`.
4. Enter the resulting `X` and `Y` offset in the **Safety** tab (`HeadConfig`) of the Machine Control panel.
5. Verify by clicking **Capture from Camera** on a feeder and running **Test Pick** — the nozzle should move to the exact pocket center.
