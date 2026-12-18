//! Deterministic Pick & Place job execution state machine (`step_job` / `run_job`).
//!
//! Keeps `fastpnp-engine` free of OS/hardware crates by driving an abstract [`JobDriver`].

use crate::{Command, Engine, EngineError, JobState, StripFeeder};
use fastpnp_units::{Location, Mm};
use serde::{Deserialize, Serialize};
use std::time::Duration;
use thiserror::Error;

/// Hardware motion and vacuum operations required by the job state machine.
pub trait JobDriver {
    /// Driver-specific error type.
    type Error: std::fmt::Display;

    /// Read current machine coordinates.
    fn current_position(&self) -> Location;
    /// Move linearly to `target` at `speed_mm_s`.
    fn move_to(&mut self, target: Location, speed_mm_s: f64) -> Result<(), Self::Error>;
    /// Enable or disable nozzle vacuum suction.
    fn set_vacuum(&mut self, active: bool) -> Result<(), Self::Error>;
    /// Hold / dwell for `duration`.
    fn dwell(&mut self, duration: Duration) -> Result<(), Self::Error>;
}

/// Motion and timing parameters for [`Engine::step_job`] and [`Engine::run_job`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct JobRunConfig {
    /// Linear travel feedrate in millimeters per second.
    pub speed_mm_s: f64,
    /// Vacuum stabilization dwell duration after pick.
    pub pick_dwell: Duration,
    /// Vacuum release dwell duration after place.
    pub place_dwell: Duration,
}

impl Default for JobRunConfig {
    fn default() -> Self {
        Self {
            speed_mm_s: 100.0,
            pick_dwell: Duration::from_millis(80),
            place_dwell: Duration::from_millis(60),
        }
    }
}

/// Outcome of a single [`Engine::step_job`] invocation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum JobStepOutcome {
    /// Placed a single enabled component designator; more placements may remain.
    Placed {
        /// Reference designator that was placed (e.g. `"R1"`).
        designator: String,
        /// Next placement index stored in the project.
        next_index: usize,
    },
    /// All remaining placements were disabled or already completed; job is now [`JobState::Completed`].
    Completed,
}

/// Errors returned during [`Engine::step_job`] or [`Engine::run_job`].
#[derive(Debug, Error)]
pub enum JobRunError<E: std::fmt::Display> {
    /// Preflight validation or state mutation failed in the engine.
    #[error("engine error: {0}")]
    Engine(#[from] EngineError),
    /// Underlying hardware / simulator driver returned an error.
    #[error("driver error: {0}")]
    Driver(E),
}

impl Engine {
    /// Preflight-check that every **enabled** placement from `current_job_index` onward
    /// has a matching configured [`StripFeeder`].
    pub fn validate_job_feeders(&self) -> Result<(), EngineError> {
        let project = self.project();
        for placement in project
            .board
            .placements
            .iter()
            .skip(project.current_job_index)
        {
            if !placement.enabled {
                continue;
            }
            if self.find_feeder_for_package(&placement.package).is_none() {
                return Err(EngineError::MissingFeederForPlacement {
                    designator: placement.designator.clone(),
                    package: placement.package.clone(),
                });
            }
        }
        Ok(())
    }

    /// Pause an active job while preserving `current_job_index` for later resume.
    pub fn pause_job(&mut self) -> Result<(), EngineError> {
        self.execute(Command::SetJobState(JobState::Paused))
    }

    /// Reset `current_job_index` back to `0` and set [`JobState::Idle`].
    pub fn reset_job(&mut self) -> Result<(), EngineError> {
        self.execute(Command::SetJobIndex(0))?;
        self.execute(Command::SetJobState(JobState::Idle))
    }

    /// Execute the Pick & Place sequence for the **next enabled** placement, skipping any
    /// disabled placements and preserving `current_job_index`.
    ///
    /// Preflight-validates remaining enabled placements before moving hardware.
    pub fn step_job<D: JobDriver>(
        &mut self,
        driver: &mut D,
        cfg: &JobRunConfig,
    ) -> Result<JobStepOutcome, JobRunError<D::Error>> {
        if let Err(err) = self.validate_job_feeders() {
            let _ = self.execute(Command::SetJobState(JobState::Error(err.to_string())));
            return Err(JobRunError::Engine(err));
        }

        let total = self.project().board.placements.len();
        let mut idx = self.project().current_job_index;

        // Skip disabled placements
        while let Some(p) = self.project().board.placements.get(idx) {
            if p.enabled {
                break;
            }
            idx += 1;
        }

        if idx >= total {
            self.execute(Command::SetJobIndex(total))?;
            self.execute(Command::SetJobState(JobState::Completed))?;
            return Ok(JobStepOutcome::Completed);
        }

        self.execute(Command::SetJobState(JobState::Running))?;
        self.execute(Command::SetJobIndex(idx))?;

        let placement = self.project().board.placements[idx].clone();
        let Some(feeder) = self.find_feeder_for_package(&placement.package) else {
            let err = EngineError::MissingFeederForPlacement {
                designator: placement.designator.clone(),
                package: placement.package.clone(),
            };
            let _ = self.execute(Command::SetJobState(JobState::Error(err.to_string())));
            return Err(JobRunError::Engine(err));
        };

        let head_cfg = self.project().head_config;
        let safe_z = head_cfg.safe_z;

        let mut pick_pos = feeder.pick_location();
        pick_pos.z = Mm(pick_pos.z.0 + head_cfg.pick_z_offset.0);

        let mut place_pos = self.project().board.to_machine_location(placement.location);
        place_pos.z = Mm(place_pos.z.0 + head_cfg.place_z_offset.0);

        // Execute Pick -> Move -> Place sequence, transitioning JobState::Error on driver failure.
        let motion_res: Result<(), D::Error> = (|| {
            let start = driver.current_position();
            // 1. Move to Safe Z, then Feeder XY
            driver.move_to(Location { z: safe_z, ..start }, cfg.speed_mm_s)?;
            driver.move_to(
                Location {
                    z: safe_z,
                    ..pick_pos
                },
                cfg.speed_mm_s,
            )?;
            // 2. Pick: Z down -> vacuum ON -> dwell -> Z up
            driver.move_to(pick_pos, cfg.speed_mm_s)?;
            driver.set_vacuum(true)?;
            driver.dwell(cfg.pick_dwell)?;
            driver.move_to(
                Location {
                    z: safe_z,
                    ..pick_pos
                },
                cfg.speed_mm_s,
            )?;
            Ok(())
        })();

        if let Err(drv_err) = motion_res {
            let _ = self.execute(Command::SetJobState(JobState::Error(drv_err.to_string())));
            return Err(JobRunError::Driver(drv_err));
        }

        // Advance feeder pocket index immediately after successful pick
        self.execute(Command::AdvanceFeeder { id: feeder.id })?;

        let place_res: Result<(), D::Error> = (|| {
            // 3. Move to Board Pad XY at Safe Z
            driver.move_to(
                Location {
                    z: safe_z,
                    ..place_pos
                },
                cfg.speed_mm_s,
            )?;
            // 4. Place: Z down -> vacuum OFF -> dwell -> Z up
            driver.move_to(place_pos, cfg.speed_mm_s)?;
            driver.set_vacuum(false)?;
            driver.dwell(cfg.place_dwell)?;
            driver.move_to(
                Location {
                    z: safe_z,
                    ..place_pos
                },
                cfg.speed_mm_s,
            )?;
            Ok(())
        })();

        if let Err(drv_err) = place_res {
            let _ = self.execute(Command::SetJobState(JobState::Error(drv_err.to_string())));
            return Err(JobRunError::Driver(drv_err));
        }

        let next_index = idx + 1;
        self.execute(Command::SetJobIndex(next_index))?;

        // Check if any enabled placements remain after `next_index`
        let more_enabled = self
            .project()
            .board
            .placements
            .iter()
            .skip(next_index)
            .any(|p| p.enabled);

        if !more_enabled {
            self.execute(Command::SetJobIndex(total))?;
            self.execute(Command::SetJobState(JobState::Completed))?;
        }

        Ok(JobStepOutcome::Placed {
            designator: placement.designator,
            next_index: self.project().current_job_index,
        })
    }

    /// Run (or resume from `current_job_index`) all remaining enabled placements to completion,
    /// returning the number of components placed during this run.
    pub fn run_job<D: JobDriver>(
        &mut self,
        driver: &mut D,
        cfg: &JobRunConfig,
    ) -> Result<usize, JobRunError<D::Error>> {
        self.validate_job_feeders().inspect_err(|err| {
            let _ = self.execute(Command::SetJobState(JobState::Error(err.to_string())));
        })?;

        let mut placed_in_run = 0_usize;
        while let JobStepOutcome::Placed { .. } = self.step_job(driver, cfg)? {
            placed_in_run += 1;
            if self.project().job_state == JobState::Completed {
                break;
            }
        }
        Ok(placed_in_run)
    }

    /// Resolve the first configured [`StripFeeder`] supplying `pkg_or_part` (matching either
    /// `feeder.part_id` directly or a registered `Part` whose `package_id` matches).
    pub fn find_feeder_for_package(&self, pkg_or_part: &str) -> Option<StripFeeder> {
        let project = self.project();
        project
            .feeders
            .iter()
            .find(|f| {
                f.part_id == pkg_or_part
                    || project
                        .parts
                        .iter()
                        .any(|p| p.id == f.part_id && p.package_id == pkg_or_part)
            })
            .cloned()
    }
}
