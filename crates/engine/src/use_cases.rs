//! Application use cases orchestrating [`Engine`] domain commands and hardware/storage ports.
//!
//! Presentation adapters (`fastpnp-app`, `fastpnp-cli`, `fastpnp-mcp`) invoke these functions
//! rather than duplicating motion, feeder capture, calibration, and job orchestration logic.
//! Every project mutation is applied exclusively via [`Engine::execute`] and [`Command`].

use crate::job::{JobDriver, JobRunConfig, JobRunError, JobStepOutcome};
use crate::ports::{ActuatorPort, CameraSlot, JogAxis, MotionPort, ProjectRepositoryPort};
use crate::{Command, Engine, EngineError};
use fastpnp_units::{Deg, Location, Mm, Point2D};
use serde::{Deserialize, Serialize};
use std::path::Path;
use std::time::Duration;
use thiserror::Error;

/// Unified error returned by application use cases.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum UseCaseError<E: std::fmt::Display> {
    /// Domain validation or command execution error.
    #[error("engine error: {0}")]
    Engine(#[from] EngineError),
    /// Hardware or persistence port error.
    #[error("port error: {0}")]
    Port(E),
    /// Invalid use-case input parameter.
    #[error("invalid input: {0}")]
    InvalidInput(String),
}

impl<E: std::fmt::Display> From<JobRunError<E>> for UseCaseError<E> {
    fn from(err: JobRunError<E>) -> Self {
        match err {
            JobRunError::Engine(e) => Self::Engine(e),
            JobRunError::Driver(d) => Self::Port(d),
        }
    }
}

/// Parameters for a manual relative axis jog ([`jog_axis`]).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct JogRequest {
    /// Axis to move (`X`, `Y`, `Z`, or `C`).
    pub axis: JogAxis,
    /// Signed displacement in millimeters (for `X`/`Y`/`Z`) or degrees (for `C`).
    pub delta: f64,
    /// Feedrate in millimeters per second.
    pub speed_mm_s: f64,
    /// Automatically home the controller first if not yet homed.
    pub auto_home: bool,
}

/// Parameters for [`set_light`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct SetLightRequest {
    /// Target ring-light slot (`Top` or `Bottom`).
    pub slot: CameraSlot,
    /// Optional new enabled state (`None` leaves current enabled state unchanged).
    pub enabled: Option<bool>,
    /// Optional new PWM brightness `0..=255` (`None` leaves current brightness unchanged).
    pub brightness: Option<u8>,
}

/// Resulting ring-light state returned by [`set_light`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct LightStatus {
    /// Ring-light slot (`Top` or `Bottom`).
    pub slot: CameraSlot,
    /// Whether illumination is currently turned on.
    pub enabled: bool,
    /// Current configured PWM brightness (`0..=255`).
    pub brightness: u8,
}

/// Home all machine axes via `motion` and return the resulting reference [`Location`].
pub fn home_machine<M: MotionPort>(motion: &mut M) -> Result<Location, UseCaseError<M::Error>> {
    motion.home().map_err(UseCaseError::Port)?;
    Ok(motion.position())
}

/// Move a single machine axis relatively from [`MotionPort::target_position`] and return
/// the commanded target [`Location`].
pub fn jog_axis<M: MotionPort>(
    motion: &mut M,
    req: JogRequest,
) -> Result<Location, UseCaseError<M::Error>> {
    if !req.delta.is_finite() {
        return Err(UseCaseError::InvalidInput(
            "jog delta must be finite".to_string(),
        ));
    }
    if !req.speed_mm_s.is_finite() || req.speed_mm_s <= 0.0 {
        return Err(UseCaseError::InvalidInput(format!(
            "jog speed must be finite and > 0 (got {})",
            req.speed_mm_s
        )));
    }
    if req.auto_home && !motion.is_homed() {
        motion.home().map_err(UseCaseError::Port)?;
    }

    let base = motion.target_position();
    let next = match req.axis {
        JogAxis::X => Location {
            x: Mm(base.x.0 + req.delta),
            ..base
        },
        JogAxis::Y => Location {
            y: Mm(base.y.0 + req.delta),
            ..base
        },
        JogAxis::Z => Location {
            z: Mm(base.z.0 + req.delta),
            ..base
        },
        JogAxis::C => Location {
            rotation: Deg(base.rotation.0 + req.delta),
            ..base
        },
    };

    motion
        .move_to(next, req.speed_mm_s)
        .map_err(UseCaseError::Port)?;
    Ok(next)
}

/// Move the machine head linearly to an absolute `target` [`Location`] at `speed_mm_s`.
pub fn move_to<M: MotionPort>(
    motion: &mut M,
    target: Location,
    speed_mm_s: f64,
    auto_home: bool,
) -> Result<Location, UseCaseError<M::Error>> {
    if !speed_mm_s.is_finite() || speed_mm_s <= 0.0 {
        return Err(UseCaseError::InvalidInput(format!(
            "move speed must be finite and > 0 (got {speed_mm_s})"
        )));
    }
    if auto_home && !motion.is_homed() {
        motion.home().map_err(UseCaseError::Port)?;
    }
    motion
        .move_to(target, speed_mm_s)
        .map_err(UseCaseError::Port)?;
    Ok(target)
}

/// Configure ring-light brightness and/or on-off state for `req.slot`.
pub fn set_light<A: ActuatorPort>(
    actuator: &mut A,
    req: SetLightRequest,
) -> Result<LightStatus, UseCaseError<A::Error>> {
    if let Some(brightness) = req.brightness {
        actuator
            .set_light_brightness(req.slot, brightness)
            .map_err(UseCaseError::Port)?;
    }
    if let Some(enabled) = req.enabled {
        actuator
            .set_light_enabled(req.slot, enabled)
            .map_err(UseCaseError::Port)?;
    }
    Ok(LightStatus {
        slot: req.slot,
        enabled: actuator.is_light_enabled(req.slot),
        brightness: actuator.light_brightness(req.slot),
    })
}

/// Enable or disable nozzle vacuum suction and return the resulting active state.
pub fn set_vacuum<A: ActuatorPort>(
    actuator: &mut A,
    active: bool,
) -> Result<bool, UseCaseError<A::Error>> {
    actuator.set_vacuum(active).map_err(UseCaseError::Port)?;
    Ok(actuator.is_vacuum_active())
}

/// Capture the first pocket XY of `feeder_id` from an explicit top-camera-aligned head
/// [`Location`], applying `HeadConfig::nozzle_to_camera_offset` and mutating state via
/// [`Command::UpdateFeeder`].
pub fn capture_feeder_position_at(
    engine: &mut Engine,
    feeder_id: &str,
    camera_aligned_head_pos: Location,
) -> Result<Location, EngineError> {
    let mut feeder = engine
        .project()
        .feeders
        .iter()
        .find(|f| f.id == feeder_id)
        .cloned()
        .ok_or_else(|| EngineError::FeederNotFound(feeder_id.to_string()))?;

    let nozzle_loc = engine
        .project()
        .head_config
        .camera_to_nozzle(camera_aligned_head_pos);
    feeder.start_pos.x = nozzle_loc.x;
    feeder.start_pos.y = nozzle_loc.y;
    let updated_start = feeder.start_pos;
    engine.execute(Command::UpdateFeeder(feeder))?;
    Ok(updated_start)
}

/// Capture the first pocket XY of `feeder_id` from the live [`MotionPort::position`] of the
/// top-camera-aligned head.
pub fn capture_feeder_position<M: MotionPort>(
    engine: &mut Engine,
    motion: &M,
    feeder_id: &str,
) -> Result<Location, EngineError> {
    capture_feeder_position_at(engine, feeder_id, motion.position())
}

/// Move the nozzle to the active pocket of `feeder_id` (applying `pick_z_offset`), perform a
/// vacuum pick-and-dwell test pulse, release vacuum, and return the commanded pick [`Location`].
pub fn test_pick_feeder<H, E>(
    engine: &Engine,
    hardware: &mut H,
    feeder_id: &str,
    speed_mm_s: f64,
) -> Result<Location, UseCaseError<E>>
where
    E: std::fmt::Display,
    H: MotionPort<Error = E> + ActuatorPort<Error = E>,
{
    let feeder = engine
        .project()
        .feeders
        .iter()
        .find(|f| f.id == feeder_id)
        .cloned()
        .ok_or_else(|| EngineError::FeederNotFound(feeder_id.to_string()))?;

    let mut pick_pos = feeder.pick_location();
    pick_pos.z = Mm(pick_pos.z.0 + engine.project().head_config.pick_z_offset.0);

    move_to(hardware, pick_pos, speed_mm_s, true)?;
    hardware.set_vacuum(true).map_err(UseCaseError::Port)?;
    let dwell = hardware.pick_dwell();
    if !dwell.is_zero() {
        hardware.dwell(dwell).map_err(UseCaseError::Port)?;
    }
    hardware.set_vacuum(false).map_err(UseCaseError::Port)?;
    Ok(pick_pos)
}

/// Compute and store `HeadConfig::nozzle_to_camera_offset` from two reference measurements
/// of the **same physical mark on the bed**:
///
/// 1. `nozzle_aligned_head_pos`: machine head coordinates when the **nozzle tip** is on the mark.
/// 2. `camera_aligned_head_pos`: machine head coordinates when the **top camera crosshair** is on
///    that same mark.
///
/// Applies [`Command::SetHeadConfig`] so the calibration participates in undo/redo, and guarantees
/// `head_config.camera_to_nozzle(camera_aligned_head_pos)` equals `nozzle_aligned_head_pos` in XY.
pub fn calibrate_nozzle_offset(
    engine: &mut Engine,
    nozzle_aligned_head_pos: Location,
    camera_aligned_head_pos: Location,
) -> Result<Point2D, EngineError> {
    let offset = Point2D {
        x: Mm(nozzle_aligned_head_pos.x.0 - camera_aligned_head_pos.x.0),
        y: Mm(nozzle_aligned_head_pos.y.0 - camera_aligned_head_pos.y.0),
    };
    let mut cfg = engine.project().head_config;
    cfg.nozzle_to_camera_offset = offset;
    engine.execute(Command::SetHeadConfig(cfg))?;
    Ok(offset)
}

struct PortJobDriver<'a, H>(&'a mut H);

impl<E, H> JobDriver for PortJobDriver<'_, H>
where
    E: std::fmt::Display,
    H: MotionPort<Error = E> + ActuatorPort<Error = E>,
{
    type Error = E;

    fn current_position(&self) -> Location {
        MotionPort::target_position(self.0)
    }

    fn move_to(&mut self, target: Location, speed_mm_s: f64) -> Result<(), Self::Error> {
        MotionPort::move_to(self.0, target, speed_mm_s)
    }

    fn set_vacuum(&mut self, active: bool) -> Result<(), Self::Error> {
        ActuatorPort::set_vacuum(self.0, active)
    }

    fn dwell(&mut self, duration: Duration) -> Result<(), Self::Error> {
        ActuatorPort::dwell(self.0, duration)
    }
}

/// Execute a single Pick & Place step via [`Engine::step_job`] over generic [`MotionPort`] +
/// [`ActuatorPort`] traits, auto-homing first if required.
pub fn step_job<H, E>(
    engine: &mut Engine,
    hardware: &mut H,
    cfg: &JobRunConfig,
) -> Result<JobStepOutcome, UseCaseError<E>>
where
    E: std::fmt::Display,
    H: MotionPort<Error = E> + ActuatorPort<Error = E>,
{
    if !hardware.is_homed() {
        hardware.home().map_err(UseCaseError::Port)?;
    }
    let mut driver = PortJobDriver(hardware);
    let outcome = engine.step_job(&mut driver, cfg)?;
    Ok(outcome)
}

/// Execute all remaining enabled placements via [`Engine::run_job`] over generic [`MotionPort`] +
/// [`ActuatorPort`] traits, auto-homing first if required.
pub fn run_job<H, E>(
    engine: &mut Engine,
    hardware: &mut H,
    cfg: &JobRunConfig,
) -> Result<usize, UseCaseError<E>>
where
    E: std::fmt::Display,
    H: MotionPort<Error = E> + ActuatorPort<Error = E>,
{
    if !hardware.is_homed() {
        hardware.home().map_err(UseCaseError::Port)?;
    }
    let mut driver = PortJobDriver(hardware);
    let count = engine.run_job(&mut driver, cfg)?;
    Ok(count)
}

/// Disable vacuum, rewind all strip feeders back to pocket `0`, and reset job state to `Idle`
/// through [`Engine`] commands.
pub fn reset_job_and_feeders<A: ActuatorPort>(
    engine: &mut Engine,
    actuator: &mut A,
) -> Result<(), UseCaseError<A::Error>> {
    actuator.set_vacuum(false).map_err(UseCaseError::Port)?;
    let feeder_ids: Vec<String> = engine
        .project()
        .feeders
        .iter()
        .map(|f| f.id.clone())
        .collect();
    for id in feeder_ids {
        engine.execute(Command::ResetFeeder { id })?;
    }
    engine.reset_job()?;
    Ok(())
}

/// Persist the authoritative [`Engine`] project via a [`ProjectRepositoryPort`].
pub fn save_project<R: ProjectRepositoryPort>(
    engine: &Engine,
    repo: &R,
    path: &Path,
) -> Result<(), UseCaseError<R::Error>> {
    repo.save_project(path, engine.project())
        .map_err(UseCaseError::Port)
}

/// Load a project from `repo` and replace `engine` with a clean history rooted at that project.
pub fn load_project<R: ProjectRepositoryPort>(
    engine: &mut Engine,
    repo: &R,
    path: &Path,
) -> Result<(), UseCaseError<R::Error>> {
    let loaded = repo.load_project(path).map_err(UseCaseError::Port)?;
    *engine = Engine::from_project(loaded);
    Ok(())
}

/// Import placements text into `engine` via a [`ProjectRepositoryPort`].
pub fn import_placements<R: ProjectRepositoryPort>(
    engine: &mut Engine,
    repo: &R,
    content: &str,
) -> Result<usize, UseCaseError<R::Error>> {
    repo.import_placements_text(engine, content)
        .map_err(UseCaseError::Port)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ports::{InMemoryHardwarePort, SimPortError};
    use crate::{JobState, Package, Part, Placement, StripFeeder};

    #[test]
    fn home_jog_move_light_and_vacuum_use_cases_work_against_simulated_ports(
    ) -> Result<(), UseCaseError<SimPortError>> {
        let mut hw = InMemoryHardwarePort::new();
        assert!(!hw.is_homed());

        // HomeMachine
        let origin = home_machine(&mut hw)?;
        assert!(hw.is_homed());
        assert_eq!(origin, Location::default());

        // JogAxis across X, Y, Z, C
        let after_x = jog_axis(
            &mut hw,
            JogRequest {
                axis: JogAxis::X,
                delta: 12.5,
                speed_mm_s: 80.0,
                auto_home: false,
            },
        )?;
        assert_eq!(after_x.x, Mm(12.5));

        let after_y = jog_axis(
            &mut hw,
            JogRequest {
                axis: JogAxis::Y,
                delta: -4.0,
                speed_mm_s: 80.0,
                auto_home: false,
            },
        )?;
        assert_eq!(after_y.y, Mm(-4.0));

        let after_c = jog_axis(
            &mut hw,
            JogRequest {
                axis: JogAxis::C,
                delta: 90.0,
                speed_mm_s: 80.0,
                auto_home: false,
            },
        )?;
        assert_eq!(after_c.rotation, Deg(90.0));

        // Invalid jog speed is rejected cleanly
        let bad_speed = jog_axis(
            &mut hw,
            JogRequest {
                axis: JogAxis::Z,
                delta: 1.0,
                speed_mm_s: 0.0,
                auto_home: false,
            },
        );
        assert!(matches!(bad_speed, Err(UseCaseError::InvalidInput(_))));

        // SetLight & SetVacuum
        let top_light = set_light(
            &mut hw,
            SetLightRequest {
                slot: CameraSlot::Top,
                enabled: Some(true),
                brightness: Some(210),
            },
        )?;
        assert_eq!(
            top_light,
            LightStatus {
                slot: CameraSlot::Top,
                enabled: true,
                brightness: 210,
            }
        );

        assert!(set_vacuum(&mut hw, true)?);
        assert!(!set_vacuum(&mut hw, false)?);

        Ok(())
    }

    #[test]
    fn calibrate_nozzle_offset_capture_feeder_and_run_job_via_use_cases(
    ) -> Result<(), UseCaseError<SimPortError>> {
        let mut engine = Engine::new("use-case-test");
        let mut hw = InMemoryHardwarePort::new();

        // 1. Calibrate nozzle-to-camera offset:
        // Mark touched by nozzle at head (50, 40), seen under top camera when head is at (35, 48).
        let nozzle_mark = Location {
            x: Mm(50.0),
            y: Mm(40.0),
            z: Mm(-1.2),
            rotation: Deg(0.0),
        };
        let camera_mark = Location {
            x: Mm(35.0),
            y: Mm(48.0),
            z: Mm(5.0),
            rotation: Deg(0.0),
        };
        let offset = calibrate_nozzle_offset(&mut engine, nozzle_mark, camera_mark)?;
        assert_eq!(
            offset,
            Point2D {
                x: Mm(15.0),
                y: Mm(-8.0),
            }
        );
        let mapped = engine.project().head_config.camera_to_nozzle(camera_mark);
        assert_eq!(mapped.x, nozzle_mark.x);
        assert_eq!(mapped.y, nozzle_mark.y);

        // Calibration goes through Engine::Command and supports Undo/Redo!
        engine.undo()?;
        assert_eq!(
            engine.project().head_config.nozzle_to_camera_offset,
            Point2D::default()
        );
        engine.redo()?;
        assert_eq!(engine.project().head_config.nozzle_to_camera_offset, offset);

        // 2. Seed package, part, feeder, and placement
        engine.execute(Command::AddPackage(Package {
            id: "R0603".to_string(),
            width_mm: Mm(1.6),
            height_mm: Mm(0.8),
            thickness_mm: Mm(0.45),
            pick_vacuum_level: 0.7,
        }))?;
        engine.execute(Command::AddPart(Part {
            id: "R_10K".to_string(),
            value: "10k".to_string(),
            package_id: "R0603".to_string(),
            height_mm: Mm(0.45),
        }))?;
        engine.execute(Command::AddFeeder(StripFeeder {
            id: "F1".to_string(),
            part_id: "R_10K".to_string(),
            start_pos: Location {
                x: Mm(0.0),
                y: Mm(0.0),
                z: Mm(-1.5),
                rotation: Deg(0.0),
            },
            pitch_mm: Mm(4.0),
            direction_deg: Deg(90.0),
            current_index: 0,
        }))?;
        engine.execute(Command::AddPlacement(Placement {
            designator: "R1".to_string(),
            package: "R0603".to_string(),
            location: Location {
                x: Mm(20.0),
                y: Mm(30.0),
                z: Mm(0.0),
                rotation: Deg(0.0),
            },
            enabled: true,
        }))?;

        // 3. Move camera over pocket (head at 5, 28) -> capture_feeder_position applies (15, -8) -> (20, 20)
        move_to(
            &mut hw,
            Location {
                x: Mm(5.0),
                y: Mm(28.0),
                z: Mm(5.0),
                rotation: Deg(0.0),
            },
            100.0,
            true,
        )?;
        let captured = capture_feeder_position(&mut engine, &hw, "F1")?;
        assert_eq!(captured.x, Mm(20.0));
        assert_eq!(captured.y, Mm(20.0));

        // 4. TestPickFeeder moves nozzle to (20, 20, -1.5) and pulses vacuum
        let picked_at = test_pick_feeder(&engine, &mut hw, "F1", 100.0)?;
        assert_eq!(picked_at.x, Mm(20.0));
        assert_eq!(picked_at.y, Mm(20.0));
        assert!(!hw.is_vacuum_active());

        // 5. RunJob places R1, advances feeder, and marks job Completed
        let placed = run_job(&mut engine, &mut hw, &JobRunConfig::default())?;
        assert_eq!(placed, 1);
        assert_eq!(engine.project().job_state, JobState::Completed);
        assert_eq!(engine.project().feeders[0].current_index, 1);

        // 6. ResetJobAndFeeders rewinds feeder and resets job state
        reset_job_and_feeders(&mut engine, &mut hw)?;
        assert_eq!(engine.project().job_state, JobState::Idle);
        assert_eq!(engine.project().feeders[0].current_index, 0);

        Ok(())
    }
}
