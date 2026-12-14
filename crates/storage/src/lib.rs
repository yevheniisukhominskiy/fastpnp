//! Project persistence and file format adapters for FastPnP.

use fastpnp_engine::Project;
use std::path::Path;
use thiserror::Error;

/// Errors returned by storage operations.
#[derive(Debug, Error)]
pub enum StorageError {
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("JSON serialization error: {0}")]
    Json(#[from] serde_json::Error),
}

/// Save a project to a JSON file with deterministic formatting.
pub fn save_project(path: &Path, project: &Project) -> Result<(), StorageError> {
    let json = serde_json::to_string_pretty(project)?;
    std::fs::write(path, json)?;
    Ok(())
}

/// Load a project from a JSON file.
pub fn load_project(path: &Path) -> Result<Project, StorageError> {
    let data = std::fs::read_to_string(path)?;
    let project = serde_json::from_str(&data)?;
    Ok(project)
}
