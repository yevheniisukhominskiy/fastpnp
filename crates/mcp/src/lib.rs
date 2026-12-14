//! MCP (Model Context Protocol) adapter for FastPnP.
//!
//! Exposes `fastpnp-engine` commands and `fastpnp-hal` status as structured tools
//! so AI agents can inspect and control the machine through the same command path
//! as the GUI and CLI.

use fastpnp_engine::Engine;
use serde::{Deserialize, Serialize};
use thiserror::Error;

/// Errors returned by MCP tool dispatch.
#[derive(Debug, Error)]
pub enum McpError {
    /// Requested MCP tool name is not registered.
    #[error("unknown tool: {0}")]
    UnknownTool(String),
    /// Underlying engine command failed.
    #[error("engine error: {0}")]
    Engine(#[from] fastpnp_engine::EngineError),
}

/// Summary of the current project state returned to an MCP client.
#[derive(Debug, Serialize, Deserialize)]
pub struct ProjectSummary {
    /// Project name.
    pub name: String,
    /// Number of registered packages.
    pub package_count: usize,
    /// Number of registered parts.
    pub part_count: usize,
    /// Number of configured strip feeders.
    pub feeder_count: usize,
    /// Number of component placements on the board.
    pub placement_count: usize,
}

/// Inspect the current project state.
pub fn get_project_summary(engine: &Engine) -> ProjectSummary {
    let project = engine.project();
    ProjectSummary {
        name: project.name.clone(),
        package_count: project.packages.len(),
        part_count: project.parts.len(),
        feeder_count: project.feeders.len(),
        placement_count: project.board.placements.len(),
    }
}
