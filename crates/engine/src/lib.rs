//! Core domain model, commands, validation, and job state for FastPnP.
//!
//! This crate has no UI and no direct hardware I/O.

use fastpnp_units::{Deg, Location, Mm};
use serde::{Deserialize, Serialize};
use thiserror::Error;

/// Errors returned by engine commands.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum EngineError {
    /// Attempted to add a package with an ID that already exists.
    #[error("package '{0}' already exists")]
    DuplicatePackage(String),
    /// Referenced package ID does not exist.
    #[error("package '{0}' not found")]
    PackageNotFound(String),
    /// Cannot remove a package while parts still reference it.
    #[error("package '{0}' is referenced by part '{1}'")]
    PackageInUse(String, String),

    /// Attempted to add a part with an ID that already exists.
    #[error("part '{0}' already exists")]
    DuplicatePart(String),
    /// Referenced part ID does not exist.
    #[error("part '{0}' not found")]
    PartNotFound(String),
    /// Cannot remove a part while feeders still reference it.
    #[error("part '{0}' is referenced by feeder '{1}'")]
    PartInUse(String, String),

    /// Attempted to add a feeder with an ID that already exists.
    #[error("feeder '{0}' already exists")]
    DuplicateFeeder(String),
    /// Referenced feeder ID does not exist.
    #[error("feeder '{0}' not found")]
    FeederNotFound(String),

    /// Attempted to add a placement with a designator that already exists.
    #[error("placement '{0}' already exists")]
    DuplicatePlacement(String),
    /// Referenced placement designator does not exist.
    #[error("placement '{0}' not found")]
    PlacementNotFound(String),

    /// Attempted to add a fiducial with an ID that already exists.
    #[error("fiducial '{0}' already exists")]
    DuplicateFiducial(String),
    /// Referenced fiducial ID does not exist.
    #[error("fiducial '{0}' not found")]
    FiducialNotFound(String),
}

/// Physical component footprint / body geometry.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Package {
    /// Unique package identifier (e.g. `"R0603"`, `"SOIC-8"`).
    pub id: String,
    /// Body width in millimeters.
    pub width_mm: Mm,
    /// Body length/height in millimeters.
    pub height_mm: Mm,
    /// Component Z thickness in millimeters.
    pub thickness_mm: Mm,
    /// Target vacuum threshold for pick verification.
    pub pick_vacuum_level: f64,
}

/// Specific orderable / placeable electronic component linked to a [`Package`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Part {
    /// Unique part identifier (e.g. `"R_0603_10k"`).
    pub id: String,
    /// Electrical value or description (e.g. `"10k 1%"`).
    pub value: String,
    /// ID of the [`Package`] defining physical geometry.
    pub package_id: String,
    /// Nominal part height in millimeters.
    pub height_mm: Mm,
}

/// Tape strip feeder holding components spaced at a constant pitch.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StripFeeder {
    /// Unique feeder identifier (e.g. `"F1"`).
    pub id: String,
    /// ID of the [`Part`] loaded in this strip.
    pub part_id: String,
    /// Machine coordinates of the first pocket (`index == 0`).
    pub start_pos: Location,
    /// Center-to-center pocket spacing in millimeters.
    pub pitch_mm: Mm,
    /// Tape advance direction angle in degrees.
    pub direction_deg: Deg,
    /// Zero-based index of the next pocket to pick.
    pub current_index: usize,
}

/// Optical alignment marker on a PCB.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Fiducial {
    /// Unique fiducial identifier (e.g. `"FID1"`).
    pub id: String,
    /// Board-relative location of the fiducial center.
    pub location: Location,
}

/// A single component placement on a board.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Placement {
    /// Reference designator (e.g. `"R1"`, `"U3"`).
    pub designator: String,
    /// Package or part name associated with this placement.
    pub package: String,
    /// Board-relative placement coordinates and rotation.
    pub location: Location,
}

/// Target PCB assembly definition.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct Board {
    /// Human-readable board name.
    pub name: String,
    /// Machine coordinates and rotation of the board datum/origin.
    pub origin: Location,
    /// Component placements belonging to this board.
    pub placements: Vec<Placement>,
    /// Fiducial markers belonging to this board.
    pub fiducials: Vec<Fiducial>,
}

/// Execution state of the active Pick & Place job.
#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum JobState {
    /// No job is currently running.
    #[default]
    Idle,
    /// Job is actively executing placements.
    Running,
    /// Job is paused and can be resumed.
    Paused,
    /// All enabled placements have been completed.
    Completed,
    /// Job stopped due to an error message.
    Error(String),
}

/// Root project state managed by the engine.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct Project {
    /// Project name.
    pub name: String,
    /// Package definitions library.
    pub packages: Vec<Package>,
    /// Part definitions library.
    pub parts: Vec<Part>,
    /// Configured strip feeders.
    pub feeders: Vec<StripFeeder>,
    /// Active board assembly.
    pub board: Board,
    /// Current job execution state.
    pub job_state: JobState,
}

/// Commands that mutate the project state.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum Command {
    /// Register a new package definition.
    AddPackage(Package),
    /// Replace an existing package definition by `id`.
    UpdatePackage(Package),
    /// Remove a package definition if no part references it.
    RemovePackage { id: String },

    /// Register a new part definition (requires its `package_id` to exist).
    AddPart(Part),
    /// Replace an existing part definition by `id` (requires its `package_id` to exist).
    UpdatePart(Part),
    /// Remove a part definition if no feeder references it.
    RemovePart { id: String },

    /// Register a new strip feeder (requires its `part_id` to exist).
    AddFeeder(StripFeeder),
    /// Replace an existing strip feeder by `id` (requires its `part_id` to exist).
    UpdateFeeder(StripFeeder),
    /// Remove a strip feeder by `id`.
    RemoveFeeder { id: String },

    /// Update the board datum/origin in machine coordinates.
    SetBoardOrigin(Location),

    /// Add a component placement to the board.
    AddPlacement(Placement),
    /// Remove a component placement from the board by designator.
    RemovePlacement { designator: String },

    /// Add a fiducial marker to the board.
    AddFiducial(Fiducial),
    /// Remove a fiducial marker from the board by `id`.
    RemoveFiducial { id: String },

    /// Transition the current job execution state.
    SetJobState(JobState),
}

/// Stateful engine owning the authoritative project document.
#[derive(Debug, Default)]
pub struct Engine {
    project: Project,
}

impl Engine {
    /// Create a new engine with an empty project of the given name.
    pub fn new(name: impl Into<String>) -> Self {
        let name = name.into();
        Self {
            project: Project {
                board: Board {
                    name: name.clone(),
                    ..Board::default()
                },
                name,
                ..Project::default()
            },
        }
    }

    /// Read-only access to the current project.
    pub fn project(&self) -> &Project {
        &self.project
    }

    /// Execute a command against the project, validating all cross-entity references.
    pub fn execute(&mut self, cmd: Command) -> Result<(), EngineError> {
        match cmd {
            Command::AddPackage(pkg) => {
                if self.project.packages.iter().any(|x| x.id == pkg.id) {
                    return Err(EngineError::DuplicatePackage(pkg.id));
                }
                self.project.packages.push(pkg);
                Ok(())
            }
            Command::UpdatePackage(pkg) => {
                let slot = self
                    .project
                    .packages
                    .iter_mut()
                    .find(|x| x.id == pkg.id)
                    .ok_or_else(|| EngineError::PackageNotFound(pkg.id.clone()))?;
                *slot = pkg;
                Ok(())
            }
            Command::RemovePackage { id } => {
                if let Some(part) = self.project.parts.iter().find(|p| p.package_id == id) {
                    return Err(EngineError::PackageInUse(id, part.id.clone()));
                }
                let before = self.project.packages.len();
                self.project.packages.retain(|x| x.id != id);
                if self.project.packages.len() == before {
                    return Err(EngineError::PackageNotFound(id));
                }
                Ok(())
            }

            Command::AddPart(part) => {
                if self.project.parts.iter().any(|x| x.id == part.id) {
                    return Err(EngineError::DuplicatePart(part.id));
                }
                if !self
                    .project
                    .packages
                    .iter()
                    .any(|p| p.id == part.package_id)
                {
                    return Err(EngineError::PackageNotFound(part.package_id));
                }
                self.project.parts.push(part);
                Ok(())
            }
            Command::UpdatePart(part) => {
                if !self
                    .project
                    .packages
                    .iter()
                    .any(|p| p.id == part.package_id)
                {
                    return Err(EngineError::PackageNotFound(part.package_id));
                }
                let slot = self
                    .project
                    .parts
                    .iter_mut()
                    .find(|x| x.id == part.id)
                    .ok_or_else(|| EngineError::PartNotFound(part.id.clone()))?;
                *slot = part;
                Ok(())
            }
            Command::RemovePart { id } => {
                if let Some(feeder) = self.project.feeders.iter().find(|f| f.part_id == id) {
                    return Err(EngineError::PartInUse(id, feeder.id.clone()));
                }
                let before = self.project.parts.len();
                self.project.parts.retain(|x| x.id != id);
                if self.project.parts.len() == before {
                    return Err(EngineError::PartNotFound(id));
                }
                Ok(())
            }

            Command::AddFeeder(feeder) => {
                if self.project.feeders.iter().any(|x| x.id == feeder.id) {
                    return Err(EngineError::DuplicateFeeder(feeder.id));
                }
                if !self.project.parts.iter().any(|p| p.id == feeder.part_id) {
                    return Err(EngineError::PartNotFound(feeder.part_id));
                }
                self.project.feeders.push(feeder);
                Ok(())
            }
            Command::UpdateFeeder(feeder) => {
                if !self.project.parts.iter().any(|p| p.id == feeder.part_id) {
                    return Err(EngineError::PartNotFound(feeder.part_id));
                }
                let slot = self
                    .project
                    .feeders
                    .iter_mut()
                    .find(|x| x.id == feeder.id)
                    .ok_or_else(|| EngineError::FeederNotFound(feeder.id.clone()))?;
                *slot = feeder;
                Ok(())
            }
            Command::RemoveFeeder { id } => {
                let before = self.project.feeders.len();
                self.project.feeders.retain(|x| x.id != id);
                if self.project.feeders.len() == before {
                    return Err(EngineError::FeederNotFound(id));
                }
                Ok(())
            }

            Command::SetBoardOrigin(origin) => {
                self.project.board.origin = origin;
                Ok(())
            }

            Command::AddPlacement(p) => {
                if self
                    .project
                    .board
                    .placements
                    .iter()
                    .any(|x| x.designator == p.designator)
                {
                    return Err(EngineError::DuplicatePlacement(p.designator));
                }
                self.project.board.placements.push(p);
                Ok(())
            }
            Command::RemovePlacement { designator } => {
                let before = self.project.board.placements.len();
                self.project
                    .board
                    .placements
                    .retain(|x| x.designator != designator);
                if self.project.board.placements.len() == before {
                    return Err(EngineError::PlacementNotFound(designator));
                }
                Ok(())
            }

            Command::AddFiducial(fid) => {
                if self.project.board.fiducials.iter().any(|x| x.id == fid.id) {
                    return Err(EngineError::DuplicateFiducial(fid.id));
                }
                self.project.board.fiducials.push(fid);
                Ok(())
            }
            Command::RemoveFiducial { id } => {
                let before = self.project.board.fiducials.len();
                self.project.board.fiducials.retain(|x| x.id != id);
                if self.project.board.fiducials.len() == before {
                    return Err(EngineError::FiducialNotFound(id));
                }
                Ok(())
            }

            Command::SetJobState(state) => {
                self.project.job_state = state;
                Ok(())
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_package(id: &str) -> Package {
        Package {
            id: id.to_string(),
            width_mm: Mm(1.6),
            height_mm: Mm(0.8),
            thickness_mm: Mm(0.45),
            pick_vacuum_level: 0.7,
        }
    }

    fn sample_part(id: &str, package_id: &str) -> Part {
        Part {
            id: id.to_string(),
            value: "10k".to_string(),
            package_id: package_id.to_string(),
            height_mm: Mm(0.45),
        }
    }

    fn sample_feeder(id: &str, part_id: &str) -> StripFeeder {
        StripFeeder {
            id: id.to_string(),
            part_id: part_id.to_string(),
            start_pos: Location {
                x: Mm(10.0),
                y: Mm(50.0),
                z: Mm(-2.0),
                rotation: Deg(0.0),
            },
            pitch_mm: Mm(4.0),
            direction_deg: Deg(90.0),
            current_index: 0,
        }
    }

    #[test]
    fn package_part_feeder_crud_and_referential_integrity() -> Result<(), EngineError> {
        let mut engine = Engine::new("demo");

        // Add package
        engine.execute(Command::AddPackage(sample_package("R0603")))?;
        assert_eq!(
            engine.execute(Command::AddPackage(sample_package("R0603"))),
            Err(EngineError::DuplicatePackage("R0603".to_string()))
        );

        // Part with missing package fails
        assert_eq!(
            engine.execute(Command::AddPart(sample_part("R_10K", "MISSING"))),
            Err(EngineError::PackageNotFound("MISSING".to_string()))
        );

        // Add valid part
        engine.execute(Command::AddPart(sample_part("R_10K", "R0603")))?;
        assert_eq!(
            engine.execute(Command::AddPart(sample_part("R_10K", "R0603"))),
            Err(EngineError::DuplicatePart("R_10K".to_string()))
        );

        // Feeder with missing part fails
        assert_eq!(
            engine.execute(Command::AddFeeder(sample_feeder("F1", "MISSING"))),
            Err(EngineError::PartNotFound("MISSING".to_string()))
        );

        // Add valid feeder
        engine.execute(Command::AddFeeder(sample_feeder("F1", "R_10K")))?;
        assert_eq!(
            engine.execute(Command::AddFeeder(sample_feeder("F1", "R_10K"))),
            Err(EngineError::DuplicateFeeder("F1".to_string()))
        );

        // Update package, part, feeder
        let mut updated_pkg = sample_package("R0603");
        updated_pkg.thickness_mm = Mm(0.5);
        engine.execute(Command::UpdatePackage(updated_pkg.clone()))?;
        assert_eq!(engine.project().packages[0].thickness_mm, Mm(0.5));

        let mut updated_part = sample_part("R_10K", "R0603");
        updated_part.value = "4.7k".to_string();
        engine.execute(Command::UpdatePart(updated_part))?;
        assert_eq!(engine.project().parts[0].value, "4.7k");

        let mut updated_feeder = sample_feeder("F1", "R_10K");
        updated_feeder.current_index = 3;
        engine.execute(Command::UpdateFeeder(updated_feeder))?;
        assert_eq!(engine.project().feeders[0].current_index, 3);

        // Cannot remove package while part uses it, or part while feeder uses it
        assert_eq!(
            engine.execute(Command::RemovePackage {
                id: "R0603".to_string()
            }),
            Err(EngineError::PackageInUse(
                "R0603".to_string(),
                "R_10K".to_string()
            ))
        );
        assert_eq!(
            engine.execute(Command::RemovePart {
                id: "R_10K".to_string()
            }),
            Err(EngineError::PartInUse(
                "R_10K".to_string(),
                "F1".to_string()
            ))
        );

        // Ordered removal succeeds
        engine.execute(Command::RemoveFeeder {
            id: "F1".to_string(),
        })?;
        engine.execute(Command::RemovePart {
            id: "R_10K".to_string(),
        })?;
        engine.execute(Command::RemovePackage {
            id: "R0603".to_string(),
        })?;

        assert!(engine.project().feeders.is_empty());
        assert!(engine.project().parts.is_empty());
        assert!(engine.project().packages.is_empty());
        Ok(())
    }

    #[test]
    fn board_origin_placements_fiducials_and_job_state() -> Result<(), EngineError> {
        let mut engine = Engine::new("board-demo");

        let origin = Location {
            x: Mm(25.0),
            y: Mm(30.0),
            z: Mm(0.0),
            rotation: Deg(1.5),
        };
        engine.execute(Command::SetBoardOrigin(origin))?;
        assert_eq!(engine.project().board.origin, origin);

        engine.execute(Command::AddPlacement(Placement {
            designator: "R1".to_string(),
            package: "R0603".to_string(),
            location: Location::default(),
        }))?;
        assert_eq!(engine.project().board.placements.len(), 1);

        engine.execute(Command::AddFiducial(Fiducial {
            id: "FID1".to_string(),
            location: Location::default(),
        }))?;
        assert_eq!(engine.project().board.fiducials.len(), 1);

        engine.execute(Command::SetJobState(JobState::Running))?;
        assert_eq!(engine.project().job_state, JobState::Running);

        engine.execute(Command::RemoveFiducial {
            id: "FID1".to_string(),
        })?;
        engine.execute(Command::RemovePlacement {
            designator: "R1".to_string(),
        })?;
        assert!(engine.project().board.fiducials.is_empty());
        assert!(engine.project().board.placements.is_empty());
        Ok(())
    }
}
