//! Application shell and UI composition for FastPnP.
//!
//! Connects `fastpnp-engine` and `fastpnp-hal` to the graphical interface.

use fastpnp_engine::Engine;
use fastpnp_hal::SimulatedController;

/// Top-level application state.
#[derive(Debug, Default)]
pub struct FastPnpApp {
    pub engine: Engine,
    pub controller: SimulatedController,
}
