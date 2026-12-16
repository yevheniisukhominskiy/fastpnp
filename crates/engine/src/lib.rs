//! Core domain model, commands, validation, undo/redo, and job state for FastPnP.
//!
//! This crate has no UI and no direct hardware I/O.

pub mod job;

pub use job::{JobDriver, JobRunConfig, JobRunError, JobStepOutcome};

use fastpnp_units::{Deg, Location, Mm, Point2D};
use serde::{Deserialize, Serialize};
use thiserror::Error;

/// Errors returned by engine commands and undo/redo operations.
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

    /// Enabled placement has no matching feeder configured for its package/part.
    #[error("missing feeder for placement '{designator}' (package '{package}')")]
    MissingFeederForPlacement {
        /// Placement designator missing a feeder.
        designator: String,
        /// Required package or part ID.
        package: String,
    },

    /// Undo requested when the undo stack is empty.
    #[error("nothing to undo")]
    NothingToUndo,
    /// Redo requested when the redo stack is empty.
    #[error("nothing to redo")]
    NothingToRedo,
}

/// Physical head and nozzle geometry configuration.
///
/// The machine controller's `(X, Y)` coordinates represent the nozzle tip position.
/// The downward-looking top camera is mounted at `nozzle_to_camera_offset` relative
/// to the nozzle (`camera_world_xy = head_xy + nozzle_to_camera_offset`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct HeadConfig {
    /// XY vector from the nozzle center to the top camera optical axis in millimeters.
    pub nozzle_to_camera_offset: Point2D,
    /// Safe Z clearance height for XY rapid travel.
    pub safe_z: Mm,
    /// Additional Z offset applied during feeder pick operations.
    pub pick_z_offset: Mm,
    /// Additional Z offset applied during board placement operations.
    pub place_z_offset: Mm,
}

impl Default for HeadConfig {
    fn default() -> Self {
        Self {
            nozzle_to_camera_offset: Point2D::default(),
            safe_z: Mm(5.0),
            pick_z_offset: Mm(0.0),
            place_z_offset: Mm(0.0),
        }
    }
}

impl HeadConfig {
    /// Convert a machine head [`Location`] recorded while the **top camera crosshair** was aligned
    /// over a feature into the [`Location`] where the **nozzle** will land on that same feature.
    pub fn camera_to_nozzle(&self, camera_aligned_head_pos: Location) -> Location {
        Location {
            x: Mm(camera_aligned_head_pos.x.0 + self.nozzle_to_camera_offset.x.0),
            y: Mm(camera_aligned_head_pos.y.0 + self.nozzle_to_camera_offset.y.0),
            ..camera_aligned_head_pos
        }
    }

    /// Convert a physical table/nozzle target [`Location`] into the machine head [`Location`]
    /// required to center the **top camera crosshair** directly over that target.
    pub fn nozzle_to_camera(&self, nozzle_target_pos: Location) -> Location {
        Location {
            x: Mm(nozzle_target_pos.x.0 - self.nozzle_to_camera_offset.x.0),
            y: Mm(nozzle_target_pos.y.0 - self.nozzle_to_camera_offset.y.0),
            ..nozzle_target_pos
        }
    }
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

impl StripFeeder {
    /// Compute the exact machine pick [`Location`] for an arbitrary pocket `index`.
    pub fn pocket_location(&self, index: usize) -> Location {
        let rad = self.direction_deg.0.to_radians();
        let dist = (index as f64) * self.pitch_mm.0;
        Location {
            x: Mm(self.start_pos.x.0 + dist * rad.cos()),
            y: Mm(self.start_pos.y.0 + dist * rad.sin()),
            z: self.start_pos.z,
            rotation: self.start_pos.rotation,
        }
    }

    /// Compute the machine pick [`Location`] for the current pocket (`self.current_index`).
    pub fn pick_location(&self) -> Location {
        self.pocket_location(self.current_index)
    }
}

/// Optical alignment marker on a PCB.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Fiducial {
    /// Unique fiducial identifier (e.g. `"FID1"`).
    pub id: String,
    /// Board-relative location of the fiducial center.
    pub location: Location,
}

fn default_enabled() -> bool {
    true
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
    /// Whether this placement is enabled during job execution.
    #[serde(default = "default_enabled")]
    pub enabled: bool,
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

impl Board {
    /// Transform a board-relative [`Location`] into machine coordinates using `self.origin`
    /// without mutating stored `.pos` placement coordinates.
    pub fn to_machine_location(&self, board_local: Location) -> Location {
        let rad = self.origin.rotation.0.to_radians();
        let cos_a = rad.cos();
        let sin_a = rad.sin();
        let lx = board_local.x.0;
        let ly = board_local.y.0;
        Location {
            x: Mm(self.origin.x.0 + lx * cos_a - ly * sin_a),
            y: Mm(self.origin.y.0 + lx * sin_a + ly * cos_a),
            z: Mm(self.origin.z.0 + board_local.z.0),
            rotation: Deg((self.origin.rotation.0 + board_local.rotation.0).rem_euclid(360.0)),
        }
    }

    /// Transform a machine-space [`Location`] back into board-relative coordinates.
    pub fn to_board_location(&self, machine_loc: Location) -> Location {
        let rad = self.origin.rotation.0.to_radians();
        let cos_a = rad.cos();
        let sin_a = rad.sin();
        let dx = machine_loc.x.0 - self.origin.x.0;
        let dy = machine_loc.y.0 - self.origin.y.0;
        Location {
            x: Mm(dx * cos_a + dy * sin_a),
            y: Mm(-dx * sin_a + dy * cos_a),
            z: Mm(machine_loc.z.0 - self.origin.z.0),
            rotation: Deg((machine_loc.rotation.0 - self.origin.rotation.0).rem_euclid(360.0)),
        }
    }

    /// Compute the machine-space [`Location`] of a placement by `designator`.
    pub fn placement_machine_location(&self, designator: &str) -> Result<Location, EngineError> {
        let placement = self
            .placements
            .iter()
            .find(|p| p.designator == designator)
            .ok_or_else(|| EngineError::PlacementNotFound(designator.to_string()))?;
        Ok(self.to_machine_location(placement.location))
    }

    /// Compute the machine-space [`Location`] of a fiducial marker by `id`.
    pub fn fiducial_machine_location(&self, id: &str) -> Result<Location, EngineError> {
        let fid = self
            .fiducials
            .iter()
            .find(|f| f.id == id)
            .ok_or_else(|| EngineError::FiducialNotFound(id.to_string()))?;
        Ok(self.to_machine_location(fid.location))
    }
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

/// Current native JSON project schema version written by `fastpnp-storage`.
pub const CURRENT_SCHEMA_VERSION: u32 = 1;

fn default_schema_version() -> u32 {
    CURRENT_SCHEMA_VERSION
}

/// Root project state managed by the engine.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Project {
    /// On-disk schema version (defaults to [`CURRENT_SCHEMA_VERSION`]).
    #[serde(default = "default_schema_version")]
    pub schema_version: u32,
    /// Project name.
    pub name: String,
    /// Head, nozzle, and camera offset configuration.
    #[serde(default)]
    pub head_config: HeadConfig,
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
    /// Zero-based index of the next placement to execute during [`Engine::step_job`] / [`Engine::run_job`].
    #[serde(default)]
    pub current_job_index: usize,
}

impl Default for Project {
    fn default() -> Self {
        Self {
            schema_version: CURRENT_SCHEMA_VERSION,
            name: String::new(),
            head_config: HeadConfig::default(),
            packages: Vec::new(),
            parts: Vec::new(),
            feeders: Vec::new(),
            board: Board::default(),
            job_state: JobState::default(),
            current_job_index: 0,
        }
    }
}

/// Commands that mutate the project state (or navigate undo/redo history).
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
    /// Advance a strip feeder's `current_index` by one pocket.
    AdvanceFeeder { id: String },
    /// Reset a strip feeder's `current_index` back to `0`.
    ResetFeeder { id: String },

    /// Update the physical head, safe Z, and nozzle-to-camera offset configuration.
    SetHeadConfig(HeadConfig),

    /// Update the board datum/origin in machine coordinates.
    SetBoardOrigin(Location),

    /// Add a component placement to the board.
    AddPlacement(Placement),
    /// Enable or disable a component placement on the board by designator.
    SetPlacementEnabled { designator: String, enabled: bool },
    /// Remove a component placement from the board by designator.
    RemovePlacement { designator: String },

    /// Add a fiducial marker to the board.
    AddFiducial(Fiducial),
    /// Replace an existing fiducial marker on the board by `id`.
    UpdateFiducial(Fiducial),
    /// Remove a fiducial marker from the board by `id`.
    RemoveFiducial { id: String },

    /// Transition the current job execution state.
    SetJobState(JobState),
    /// Update the active job cursor index (`0..=placements.len()`).
    SetJobIndex(usize),

    /// Revert the most recent mutating command.
    Undo,
    /// Reapply the most recently undone command.
    Redo,
}

/// Internal inverse operation preserving exact item order on undo.
#[derive(Debug, Clone)]
enum UndoAction {
    RemovePackageAt(usize),
    RestorePackage { index: usize, package: Package },
    InsertPackage { index: usize, package: Package },

    RemovePartAt(usize),
    RestorePart { index: usize, part: Part },
    InsertPart { index: usize, part: Part },

    RemoveFeederAt(usize),
    RestoreFeeder { index: usize, feeder: StripFeeder },
    RestoreFeederIndex { index: usize, current_index: usize },
    InsertFeeder { index: usize, feeder: StripFeeder },

    RestoreHeadConfig(HeadConfig),
    RestoreBoardOrigin(Location),

    RemovePlacementAt(usize),
    RestorePlacementEnabled { index: usize, enabled: bool },
    InsertPlacement { index: usize, placement: Placement },

    RemoveFiducialAt(usize),
    RestoreFiducial { index: usize, fiducial: Fiducial },
    InsertFiducial { index: usize, fiducial: Fiducial },

    RestoreJobState(JobState),
    RestoreJobIndex(usize),
}

impl UndoAction {
    /// Apply this inverse action to `project` to restore its exact prior state.
    fn apply(self, project: &mut Project) {
        match self {
            Self::RemovePackageAt(index) => {
                if index < project.packages.len() {
                    project.packages.remove(index);
                }
            }
            Self::RestorePackage { index, package } => {
                if let Some(slot) = project.packages.get_mut(index) {
                    *slot = package;
                }
            }
            Self::InsertPackage { index, package } => {
                let pos = index.min(project.packages.len());
                project.packages.insert(pos, package);
            }

            Self::RemovePartAt(index) => {
                if index < project.parts.len() {
                    project.parts.remove(index);
                }
            }
            Self::RestorePart { index, part } => {
                if let Some(slot) = project.parts.get_mut(index) {
                    *slot = part;
                }
            }
            Self::InsertPart { index, part } => {
                let pos = index.min(project.parts.len());
                project.parts.insert(pos, part);
            }

            Self::RemoveFeederAt(index) => {
                if index < project.feeders.len() {
                    project.feeders.remove(index);
                }
            }
            Self::RestoreFeeder { index, feeder } => {
                if let Some(slot) = project.feeders.get_mut(index) {
                    *slot = feeder;
                }
            }
            Self::RestoreFeederIndex {
                index,
                current_index,
            } => {
                if let Some(slot) = project.feeders.get_mut(index) {
                    slot.current_index = current_index;
                }
            }
            Self::InsertFeeder { index, feeder } => {
                let pos = index.min(project.feeders.len());
                project.feeders.insert(pos, feeder);
            }

            Self::RestoreHeadConfig(cfg) => {
                project.head_config = cfg;
            }
            Self::RestoreBoardOrigin(origin) => {
                project.board.origin = origin;
            }

            Self::RemovePlacementAt(index) => {
                if index < project.board.placements.len() {
                    project.board.placements.remove(index);
                }
            }
            Self::RestorePlacementEnabled { index, enabled } => {
                if let Some(slot) = project.board.placements.get_mut(index) {
                    slot.enabled = enabled;
                }
            }
            Self::InsertPlacement { index, placement } => {
                let pos = index.min(project.board.placements.len());
                project.board.placements.insert(pos, placement);
            }

            Self::RemoveFiducialAt(index) => {
                if index < project.board.fiducials.len() {
                    project.board.fiducials.remove(index);
                }
            }
            Self::RestoreFiducial { index, fiducial } => {
                if let Some(slot) = project.board.fiducials.get_mut(index) {
                    *slot = fiducial;
                }
            }
            Self::InsertFiducial { index, fiducial } => {
                let pos = index.min(project.board.fiducials.len());
                project.board.fiducials.insert(pos, fiducial);
            }

            Self::RestoreJobState(state) => {
                project.job_state = state;
            }
            Self::RestoreJobIndex(idx) => {
                project.current_job_index = idx;
            }
        }
    }
}

/// Recorded command paired with its exact inverse action.
#[derive(Debug, Clone)]
struct HistoryEntry {
    forward: Command,
    inverse: UndoAction,
}

/// Stateful engine owning the authoritative project document and undo/redo history.
#[derive(Debug, Default)]
pub struct Engine {
    project: Project,
    undo_stack: Vec<HistoryEntry>,
    redo_stack: Vec<HistoryEntry>,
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
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
        }
    }

    /// Construct an [`Engine`] taking ownership of an already-loaded [`Project`] with empty undo/redo stacks.
    pub fn from_project(project: Project) -> Self {
        Self {
            project,
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
        }
    }

    /// Read-only access to the current project. Does not modify undo/redo history.
    pub fn project(&self) -> &Project {
        &self.project
    }

    /// Returns `true` if there is at least one command that can be undone.
    pub fn can_undo(&self) -> bool {
        !self.undo_stack.is_empty()
    }

    /// Returns `true` if there is at least one command that can be redone.
    pub fn can_redo(&self) -> bool {
        !self.redo_stack.is_empty()
    }

    /// Number of commands currently in the undo history stack.
    pub fn undo_len(&self) -> usize {
        self.undo_stack.len()
    }

    /// Number of commands currently in the redo history stack.
    pub fn redo_len(&self) -> usize {
        self.redo_stack.len()
    }

    /// Clear both undo and redo history stacks without modifying the project.
    pub fn clear_history(&mut self) {
        self.undo_stack.clear();
        self.redo_stack.clear();
    }

    /// Revert the most recent mutating command.
    ///
    /// Returns [`EngineError::NothingToUndo`] if the undo stack is empty.
    pub fn undo(&mut self) -> Result<(), EngineError> {
        let entry = self.undo_stack.pop().ok_or(EngineError::NothingToUndo)?;
        let forward = entry.forward;
        entry.inverse.apply(&mut self.project);
        // `inverse` inside `redo_stack` will be recomputed upon `redo()`.
        self.redo_stack.push(HistoryEntry {
            forward,
            inverse: UndoAction::RestoreJobState(JobState::Idle),
        });
        Ok(())
    }

    /// Reapply the most recently undone command.
    ///
    /// Returns [`EngineError::NothingToRedo`] if the redo stack is empty.
    pub fn redo(&mut self) -> Result<(), EngineError> {
        let entry = self.redo_stack.pop().ok_or(EngineError::NothingToRedo)?;
        let inverse = self.apply_mutation(entry.forward.clone())?;
        self.undo_stack.push(HistoryEntry {
            forward: entry.forward,
            inverse,
        });
        Ok(())
    }

    /// Execute a command against the project, recording mutating operations in undo history.
    ///
    /// Failed commands leave both project state and undo/redo history untouched.
    pub fn execute(&mut self, cmd: Command) -> Result<(), EngineError> {
        match cmd {
            Command::Undo => self.undo(),
            Command::Redo => self.redo(),
            mutation => {
                let inverse = self.apply_mutation(mutation.clone())?;
                self.undo_stack.push(HistoryEntry {
                    forward: mutation,
                    inverse,
                });
                self.redo_stack.clear();
                Ok(())
            }
        }
    }

    /// Apply a non-history command and return its exact [`UndoAction`].
    fn apply_mutation(&mut self, cmd: Command) -> Result<UndoAction, EngineError> {
        match cmd {
            Command::AddPackage(pkg) => {
                if self.project.packages.iter().any(|x| x.id == pkg.id) {
                    return Err(EngineError::DuplicatePackage(pkg.id));
                }
                let index = self.project.packages.len();
                self.project.packages.push(pkg);
                Ok(UndoAction::RemovePackageAt(index))
            }
            Command::UpdatePackage(pkg) => {
                let (index, slot) = self
                    .project
                    .packages
                    .iter_mut()
                    .enumerate()
                    .find(|(_, x)| x.id == pkg.id)
                    .ok_or_else(|| EngineError::PackageNotFound(pkg.id.clone()))?;
                let previous = std::mem::replace(slot, pkg);
                Ok(UndoAction::RestorePackage {
                    index,
                    package: previous,
                })
            }
            Command::RemovePackage { id } => {
                if let Some(part) = self.project.parts.iter().find(|p| p.package_id == id) {
                    return Err(EngineError::PackageInUse(id, part.id.clone()));
                }
                let index = self
                    .project
                    .packages
                    .iter()
                    .position(|x| x.id == id)
                    .ok_or(EngineError::PackageNotFound(id))?;
                let removed = self.project.packages.remove(index);
                Ok(UndoAction::InsertPackage {
                    index,
                    package: removed,
                })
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
                let index = self.project.parts.len();
                self.project.parts.push(part);
                Ok(UndoAction::RemovePartAt(index))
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
                let (index, slot) = self
                    .project
                    .parts
                    .iter_mut()
                    .enumerate()
                    .find(|(_, x)| x.id == part.id)
                    .ok_or_else(|| EngineError::PartNotFound(part.id.clone()))?;
                let previous = std::mem::replace(slot, part);
                Ok(UndoAction::RestorePart {
                    index,
                    part: previous,
                })
            }
            Command::RemovePart { id } => {
                if let Some(feeder) = self.project.feeders.iter().find(|f| f.part_id == id) {
                    return Err(EngineError::PartInUse(id, feeder.id.clone()));
                }
                let index = self
                    .project
                    .parts
                    .iter()
                    .position(|x| x.id == id)
                    .ok_or(EngineError::PartNotFound(id))?;
                let removed = self.project.parts.remove(index);
                Ok(UndoAction::InsertPart {
                    index,
                    part: removed,
                })
            }

            Command::AddFeeder(feeder) => {
                if self.project.feeders.iter().any(|x| x.id == feeder.id) {
                    return Err(EngineError::DuplicateFeeder(feeder.id));
                }
                if !self.project.parts.iter().any(|p| p.id == feeder.part_id) {
                    return Err(EngineError::PartNotFound(feeder.part_id));
                }
                let index = self.project.feeders.len();
                self.project.feeders.push(feeder);
                Ok(UndoAction::RemoveFeederAt(index))
            }
            Command::UpdateFeeder(feeder) => {
                if !self.project.parts.iter().any(|p| p.id == feeder.part_id) {
                    return Err(EngineError::PartNotFound(feeder.part_id));
                }
                let (index, slot) = self
                    .project
                    .feeders
                    .iter_mut()
                    .enumerate()
                    .find(|(_, x)| x.id == feeder.id)
                    .ok_or_else(|| EngineError::FeederNotFound(feeder.id.clone()))?;
                let previous = std::mem::replace(slot, feeder);
                Ok(UndoAction::RestoreFeeder {
                    index,
                    feeder: previous,
                })
            }
            Command::RemoveFeeder { id } => {
                let index = self
                    .project
                    .feeders
                    .iter()
                    .position(|x| x.id == id)
                    .ok_or(EngineError::FeederNotFound(id))?;
                let removed = self.project.feeders.remove(index);
                Ok(UndoAction::InsertFeeder {
                    index,
                    feeder: removed,
                })
            }
            Command::AdvanceFeeder { id } => {
                let (index, slot) = self
                    .project
                    .feeders
                    .iter_mut()
                    .enumerate()
                    .find(|(_, x)| x.id == id)
                    .ok_or(EngineError::FeederNotFound(id))?;
                let prev = slot.current_index;
                slot.current_index = slot.current_index.saturating_add(1);
                Ok(UndoAction::RestoreFeederIndex {
                    index,
                    current_index: prev,
                })
            }
            Command::ResetFeeder { id } => {
                let (index, slot) = self
                    .project
                    .feeders
                    .iter_mut()
                    .enumerate()
                    .find(|(_, x)| x.id == id)
                    .ok_or(EngineError::FeederNotFound(id))?;
                let prev = slot.current_index;
                slot.current_index = 0;
                Ok(UndoAction::RestoreFeederIndex {
                    index,
                    current_index: prev,
                })
            }

            Command::SetHeadConfig(cfg) => {
                let previous = std::mem::replace(&mut self.project.head_config, cfg);
                Ok(UndoAction::RestoreHeadConfig(previous))
            }

            Command::SetBoardOrigin(origin) => {
                let previous = std::mem::replace(&mut self.project.board.origin, origin);
                Ok(UndoAction::RestoreBoardOrigin(previous))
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
                let index = self.project.board.placements.len();
                self.project.board.placements.push(p);
                Ok(UndoAction::RemovePlacementAt(index))
            }
            Command::SetPlacementEnabled {
                designator,
                enabled,
            } => {
                let (index, slot) = self
                    .project
                    .board
                    .placements
                    .iter_mut()
                    .enumerate()
                    .find(|(_, x)| x.designator == designator)
                    .ok_or(EngineError::PlacementNotFound(designator))?;
                let prev = slot.enabled;
                slot.enabled = enabled;
                Ok(UndoAction::RestorePlacementEnabled {
                    index,
                    enabled: prev,
                })
            }
            Command::RemovePlacement { designator } => {
                let index = self
                    .project
                    .board
                    .placements
                    .iter()
                    .position(|x| x.designator == designator)
                    .ok_or(EngineError::PlacementNotFound(designator))?;
                let removed = self.project.board.placements.remove(index);
                Ok(UndoAction::InsertPlacement {
                    index,
                    placement: removed,
                })
            }

            Command::AddFiducial(fid) => {
                if self.project.board.fiducials.iter().any(|x| x.id == fid.id) {
                    return Err(EngineError::DuplicateFiducial(fid.id));
                }
                let index = self.project.board.fiducials.len();
                self.project.board.fiducials.push(fid);
                Ok(UndoAction::RemoveFiducialAt(index))
            }
            Command::UpdateFiducial(fid) => {
                let (index, slot) = self
                    .project
                    .board
                    .fiducials
                    .iter_mut()
                    .enumerate()
                    .find(|(_, x)| x.id == fid.id)
                    .ok_or_else(|| EngineError::FiducialNotFound(fid.id.clone()))?;
                let previous = std::mem::replace(slot, fid);
                Ok(UndoAction::RestoreFiducial {
                    index,
                    fiducial: previous,
                })
            }
            Command::RemoveFiducial { id } => {
                let index = self
                    .project
                    .board
                    .fiducials
                    .iter()
                    .position(|x| x.id == id)
                    .ok_or(EngineError::FiducialNotFound(id))?;
                let removed = self.project.board.fiducials.remove(index);
                Ok(UndoAction::InsertFiducial {
                    index,
                    fiducial: removed,
                })
            }

            Command::SetJobState(state) => {
                let previous = std::mem::replace(&mut self.project.job_state, state);
                Ok(UndoAction::RestoreJobState(previous))
            }
            Command::SetJobIndex(idx) => {
                let previous = std::mem::replace(&mut self.project.current_job_index, idx);
                Ok(UndoAction::RestoreJobIndex(previous))
            }

            Command::Undo | Command::Redo => Err(EngineError::NothingToUndo),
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

        engine.execute(Command::AddPackage(sample_package("R0603")))?;
        assert_eq!(
            engine.execute(Command::AddPackage(sample_package("R0603"))),
            Err(EngineError::DuplicatePackage("R0603".to_string()))
        );

        assert_eq!(
            engine.execute(Command::AddPart(sample_part("R_10K", "MISSING"))),
            Err(EngineError::PackageNotFound("MISSING".to_string()))
        );

        engine.execute(Command::AddPart(sample_part("R_10K", "R0603")))?;
        assert_eq!(
            engine.execute(Command::AddPart(sample_part("R_10K", "R0603"))),
            Err(EngineError::DuplicatePart("R_10K".to_string()))
        );

        assert_eq!(
            engine.execute(Command::AddFeeder(sample_feeder("F1", "MISSING"))),
            Err(EngineError::PartNotFound("MISSING".to_string()))
        );

        engine.execute(Command::AddFeeder(sample_feeder("F1", "R_10K")))?;
        assert_eq!(
            engine.execute(Command::AddFeeder(sample_feeder("F1", "R_10K"))),
            Err(EngineError::DuplicateFeeder("F1".to_string()))
        );

        let mut updated_pkg = sample_package("R0603");
        updated_pkg.thickness_mm = Mm(0.5);
        engine.execute(Command::UpdatePackage(updated_pkg))?;
        assert_eq!(engine.project().packages[0].thickness_mm, Mm(0.5));

        let mut updated_part = sample_part("R_10K", "R0603");
        updated_part.value = "4.7k".to_string();
        engine.execute(Command::UpdatePart(updated_part))?;
        assert_eq!(engine.project().parts[0].value, "4.7k");

        let mut updated_feeder = sample_feeder("F1", "R_10K");
        updated_feeder.current_index = 3;
        engine.execute(Command::UpdateFeeder(updated_feeder))?;
        assert_eq!(engine.project().feeders[0].current_index, 3);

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
            enabled: true,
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

    #[test]
    fn undo_redo_restores_exact_state_and_ignores_queries_and_errors() -> Result<(), EngineError> {
        let mut engine = Engine::new("undo-demo");
        assert_eq!(engine.undo(), Err(EngineError::NothingToUndo));
        assert_eq!(engine.redo(), Err(EngineError::NothingToRedo));

        let initial = engine.project().clone();

        // Add three placements so we can also verify positional removal restoration.
        for des in ["R1", "R2", "R3"] {
            engine.execute(Command::AddPlacement(Placement {
                designator: des.to_string(),
                package: "R0603".to_string(),
                location: Location::default(),
                enabled: true,
            }))?;
        }
        let three_placements = engine.project().clone();
        assert_eq!(engine.undo_len(), 3);
        assert!(!engine.can_redo());

        // View-only queries do not pollute the undo stack.
        let _ = engine.project();
        let _ = engine.can_undo();
        assert_eq!(engine.undo_len(), 3);

        // Remove middle placement ("R2"), then undo: "R2" must return to index 1.
        engine.execute(Command::RemovePlacement {
            designator: "R2".to_string(),
        })?;
        assert_eq!(engine.project().board.placements.len(), 2);

        engine.undo()?;
        assert_eq!(engine.project(), &three_placements);
        assert_eq!(engine.redo_len(), 1);

        // Redo reapplies the removal of "R2".
        engine.execute(Command::Redo)?;
        assert_eq!(engine.project().board.placements.len(), 2);
        assert!(!engine.can_redo());

        // Undo back to three placements, then test failed command leaves redo stack intact.
        engine.execute(Command::Undo)?;
        assert_eq!(engine.redo_len(), 1);
        assert!(engine
            .execute(Command::AddPlacement(Placement {
                designator: "R1".to_string(),
                package: "R0603".to_string(),
                location: Location::default(),
                enabled: true,
            }))
            .is_err());
        assert_eq!(engine.redo_len(), 1);

        // A new valid mutation clears the redo stack.
        engine.execute(Command::SetBoardOrigin(Location {
            x: Mm(5.0),
            y: Mm(6.0),
            z: Mm(0.0),
            rotation: Deg(0.0),
        }))?;
        assert!(!engine.can_redo());

        // Undo all 4 operations back to the exact initial project state.
        while engine.can_undo() {
            engine.undo()?;
        }
        assert_eq!(engine.project(), &initial);
        assert_eq!(engine.redo_len(), 4);

        Ok(())
    }

    #[test]
    fn head_config_camera_nozzle_conversion_and_undo() -> Result<(), EngineError> {
        let mut engine = Engine::new("head-cfg-demo");
        let cfg = HeadConfig {
            nozzle_to_camera_offset: Point2D {
                x: Mm(32.5),
                y: Mm(-14.25),
            },
            safe_z: Mm(8.0),
            pick_z_offset: Mm(-0.1),
            place_z_offset: Mm(0.05),
        };

        engine.execute(Command::SetHeadConfig(cfg))?;
        assert_eq!(engine.project().head_config, cfg);

        let cam_head_pos = Location {
            x: Mm(10.0),
            y: Mm(50.0),
            z: Mm(-1.5),
            rotation: Deg(90.0),
        };
        let nozzle_pos = cfg.camera_to_nozzle(cam_head_pos);
        assert_eq!(nozzle_pos.x, Mm(42.5));
        assert_eq!(nozzle_pos.y, Mm(35.75));
        assert_eq!(nozzle_pos.z, Mm(-1.5));
        assert_eq!(nozzle_pos.rotation, Deg(90.0));

        // Exact inverse round-trip
        let back_to_cam = cfg.nozzle_to_camera(nozzle_pos);
        assert_eq!(back_to_cam, cam_head_pos);

        engine.undo()?;
        assert_eq!(engine.project().head_config, HeadConfig::default());
        Ok(())
    }

    #[test]
    fn board_origin_rotations_0_90_180_270_preserve_raw_placements() -> Result<(), EngineError> {
        let mut engine = Engine::new("board-rot-test");
        let raw_loc = Location {
            x: Mm(10.0),
            y: Mm(5.0),
            z: Mm(0.0),
            rotation: Deg(30.0),
        };
        engine.execute(Command::AddPlacement(Placement {
            designator: "U1".to_string(),
            package: "SOIC_8".to_string(),
            location: raw_loc,
            enabled: true,
        }))?;
        engine.execute(Command::AddFiducial(Fiducial {
            id: "FID1".to_string(),
            location: Location {
                x: Mm(2.0),
                y: Mm(0.0),
                z: Mm(0.0),
                rotation: Deg(0.0),
            },
        }))?;

        // Test 0, 90, 180, and 270 degree board rotations around origin (100, 200)
        let cases = [
            (0.0, 110.0, 205.0, 30.0),
            (90.0, 95.0, 210.0, 120.0),
            (180.0, 90.0, 195.0, 210.0),
            (270.0, 105.0, 190.0, 300.0),
        ];

        for (board_rot, exp_x, exp_y, exp_rot) in cases {
            engine.execute(Command::SetBoardOrigin(Location {
                x: Mm(100.0),
                y: Mm(200.0),
                z: Mm(-1.2),
                rotation: Deg(board_rot),
            }))?;

            let m_loc = engine.project().board.placement_machine_location("U1")?;
            assert!((m_loc.x.0 - exp_x).abs() < 1e-9);
            assert!((m_loc.y.0 - exp_y).abs() < 1e-9);
            assert!((m_loc.z.0 - (-1.2)).abs() < 1e-9);
            assert!((m_loc.rotation.0 - exp_rot).abs() < 1e-9);

            // Inverse round-trip back to board coordinates
            let back = engine.project().board.to_board_location(m_loc);
            assert!((back.x.0 - raw_loc.x.0).abs() < 1e-9);
            assert!((back.y.0 - raw_loc.y.0).abs() < 1e-9);
            assert!((back.rotation.0 - raw_loc.rotation.0).abs() < 1e-9);

            // Raw .pos placement stored on board is completely untouched
            assert_eq!(engine.project().board.placements[0].location, raw_loc);
        }

        // Also verify fiducial transform at 270 deg: (2, 0) -> (100 + 0, 200 - 2) = (100, 198)
        let fid_m = engine.project().board.fiducial_machine_location("FID1")?;
        assert!((fid_m.x.0 - 100.0).abs() < 1e-9);
        assert!((fid_m.y.0 - 198.0).abs() < 1e-9);

        Ok(())
    }

    #[test]
    fn strip_feeder_pick_location_orientations_and_advance_reset() -> Result<(), EngineError> {
        let mut engine = Engine::new("feeder-math");
        engine.execute(Command::AddPackage(sample_package("R0603")))?;
        engine.execute(Command::AddPart(sample_part("R_10K", "R0603")))?;

        // Verify 0, 90, 180, and 270 degree tape orientations at index = 3, pitch = 4.0 mm (+12 mm)
        let cases = [
            (0.0, 22.0, 50.0),
            (90.0, 10.0, 62.0),
            (180.0, -2.0, 50.0),
            (270.0, 10.0, 38.0),
        ];

        for (dir_deg, exp_x, exp_y) in cases {
            let feeder = StripFeeder {
                id: "F_TEST".to_string(),
                part_id: "R_10K".to_string(),
                start_pos: Location {
                    x: Mm(10.0),
                    y: Mm(50.0),
                    z: Mm(-2.0),
                    rotation: Deg(15.0),
                },
                pitch_mm: Mm(4.0),
                direction_deg: Deg(dir_deg),
                current_index: 3,
            };
            let pick = feeder.pick_location();
            assert!((pick.x.0 - exp_x).abs() < 1e-9);
            assert!((pick.y.0 - exp_y).abs() < 1e-9);
            assert_eq!(pick.z, Mm(-2.0));
            assert_eq!(pick.rotation, Deg(15.0));
        }

        // Verify AdvanceFeeder, ResetFeeder, and Undo/Redo
        engine.execute(Command::AddFeeder(sample_feeder("F1", "R_10K")))?;
        assert_eq!(engine.project().feeders[0].current_index, 0);

        engine.execute(Command::AdvanceFeeder {
            id: "F1".to_string(),
        })?;
        engine.execute(Command::AdvanceFeeder {
            id: "F1".to_string(),
        })?;
        assert_eq!(engine.project().feeders[0].current_index, 2);

        engine.execute(Command::ResetFeeder {
            id: "F1".to_string(),
        })?;
        assert_eq!(engine.project().feeders[0].current_index, 0);

        // Undo ResetFeeder restores current_index = 2
        engine.undo()?;
        assert_eq!(engine.project().feeders[0].current_index, 2);
        Ok(())
    }

    struct SimJobAdapter(fastpnp_hal::SimulatedController);

    impl JobDriver for SimJobAdapter {
        type Error = fastpnp_hal::HalError;

        fn current_position(&self) -> Location {
            fastpnp_hal::MotionController::position(&self.0)
        }

        fn move_to(&mut self, target: Location, speed_mm_s: f64) -> Result<(), Self::Error> {
            fastpnp_hal::MotionController::move_to(&mut self.0, target, speed_mm_s)?;
            // Advance simulated clock so move completes deterministically
            let rem = self.0.remaining_duration();
            self.0.tick(rem);
            Ok(())
        }

        fn set_vacuum(&mut self, active: bool) -> Result<(), Self::Error> {
            fastpnp_hal::Actuator::set_vacuum(&mut self.0, active)
        }

        fn dwell(&mut self, duration: std::time::Duration) -> Result<(), Self::Error> {
            fastpnp_hal::Actuator::dwell(&mut self.0, duration)?;
            self.0.tick(duration);
            Ok(())
        }
    }

    #[test]
    fn job_state_machine_step_pause_resume_skip_disabled_and_preflight() -> Result<(), EngineError>
    {
        let mut engine = Engine::new("job-fsm");
        let mut sim = SimJobAdapter(fastpnp_hal::SimulatedController::new());
        fastpnp_hal::MotionController::home(&mut sim.0).map_err(|_| EngineError::NothingToUndo)?;

        engine.execute(Command::AddPackage(sample_package("R0603")))?;
        engine.execute(Command::AddPart(sample_part("R_10K", "R0603")))?;

        // R1 (enabled), J1 (disabled, NO feeder!), R2 (enabled), R3 (enabled)
        for (des, pkg, x, en) in [
            ("R1", "R0603", 10.0, true),
            ("J1_DNP", "CONN_NO_FEEDER", 20.0, false),
            ("R2", "R0603", 30.0, true),
            ("R3", "R0603", 40.0, true),
        ] {
            engine.execute(Command::AddPlacement(Placement {
                designator: des.to_string(),
                package: pkg.to_string(),
                location: Location {
                    x: Mm(x),
                    y: Mm(15.0),
                    z: Mm(0.0),
                    rotation: Deg(0.0),
                },
                enabled: en,
            }))?;
        }

        // 1. Preflight fails before any feeder is added for enabled R1
        let cfg = JobRunConfig::default();
        assert!(matches!(
            engine.step_job(&mut sim, &cfg),
            Err(JobRunError::Engine(
                EngineError::MissingFeederForPlacement { .. }
            ))
        ));
        assert!(matches!(engine.project().job_state, JobState::Error(_)));

        // 2. Add feeder for R0603; disabled J1_DNP is skipped without needing a feeder!
        engine.execute(Command::AddFeeder(sample_feeder("F1", "R_10K")))?;

        let step1 = engine
            .step_job(&mut sim, &cfg)
            .map_err(|_| EngineError::NothingToUndo)?;
        assert_eq!(
            step1,
            JobStepOutcome::Placed {
                designator: "R1".to_string(),
                next_index: 1,
            }
        );
        assert_eq!(engine.project().job_state, JobState::Running);

        // 3. Pause preserves current_job_index == 1
        engine.pause_job()?;
        assert_eq!(engine.project().job_state, JobState::Paused);
        assert_eq!(engine.project().current_job_index, 1);

        // 4. Resume via run_job skips J1_DNP (index 1) and places R2 + R3 (2 placements)
        let placed_remaining = engine
            .run_job(&mut sim, &cfg)
            .map_err(|_| EngineError::NothingToUndo)?;
        assert_eq!(placed_remaining, 2);
        assert_eq!(engine.project().job_state, JobState::Completed);
        assert_eq!(engine.project().current_job_index, 4);
        assert_eq!(engine.project().feeders[0].current_index, 3);
        assert!(!fastpnp_hal::Actuator::is_vacuum_active(&sim.0));

        Ok(())
    }
}
