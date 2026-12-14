//! Core domain model, commands, validation, and undo/redo for FastPnP.
//!
//! This crate has no UI and no direct hardware I/O.

use fastpnp_units::Location;
use serde::{Deserialize, Serialize};
use thiserror::Error;

/// Errors returned by engine commands.
#[derive(Debug, Error)]
pub enum EngineError {
    #[error("placement '{0}' already exists")]
    DuplicatePlacement(String),
    #[error("placement '{0}' not found")]
    PlacementNotFound(String),
}

/// A single component placement on a board.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Placement {
    pub designator: String,
    pub package: String,
    pub location: Location,
}

/// Root project state managed by the engine.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Project {
    pub name: String,
    pub placements: Vec<Placement>,
}

/// Commands that mutate the project state.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum Command {
    AddPlacement(Placement),
    RemovePlacement { designator: String },
}

/// Stateful engine owning the authoritative project document.
#[derive(Debug, Default)]
pub struct Engine {
    project: Project,
}

impl Engine {
    /// Create a new engine with an empty project.
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            project: Project {
                name: name.into(),
                placements: Vec::new(),
            },
        }
    }

    /// Read-only access to the current project.
    pub fn project(&self) -> &Project {
        &self.project
    }

    /// Execute a command against the project.
    pub fn execute(&mut self, cmd: Command) -> Result<(), EngineError> {
        match cmd {
            Command::AddPlacement(p) => {
                if self.project.placements.iter().any(|x| x.designator == p.designator) {
                    return Err(EngineError::DuplicatePlacement(p.designator));
                }
                self.project.placements.push(p);
                Ok(())
            }
            Command::RemovePlacement { designator } => {
                let before = self.project.placements.len();
                self.project.placements.retain(|x| x.designator != designator);
                if self.project.placements.len() == before {
                    return Err(EngineError::PlacementNotFound(designator));
                }
                Ok(())
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn add_and_remove_placement() -> Result<(), EngineError> {
        let mut engine = Engine::new("demo");
        engine.execute(Command::AddPlacement(Placement {
            designator: "R1".to_string(),
            package: "0603".to_string(),
            location: Location::default(),
        }))?;
        assert_eq!(engine.project().placements.len(), 1);

        engine.execute(Command::RemovePlacement {
            designator: "R1".to_string(),
        })?;
        assert!(engine.project().placements.is_empty());
        Ok(())
    }
}
