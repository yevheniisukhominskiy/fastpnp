//! Hardware Abstraction Layer (HAL) for FastPnP.
//!
//! Defines traits for motion controllers and vacuum/dwell actuators, plus a
//! built-in real-time interpolated simulator so contributors can test without
//! physical hardware.

pub mod camera;
pub mod gcode;
mod port_impls;

pub use camera::{clamp_brightness, Camera, CameraChannel, Frame, Light, SimulatedCamera};
pub use gcode::{
    discover_serial_ports, format_light_command, format_move_command, list_serial_ports,
    parse_gcode_response_line, parse_m114_position, GcodeConfig, GcodeController,
    GcodeLightChannelConfig, GcodeLightProtocol, GcodeResponseLine, GcodeTransport,
    SerialGcodeTransport, SerialPortSummary,
};

use fastpnp_units::{Deg, Location, Mm};
use std::time::{Duration, Instant};
use thiserror::Error;

/// Errors returned by hardware drivers.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum HalError {
    /// Attempted to move before homing the machine.
    #[error("machine is not homed")]
    NotHomed,
    /// Requested feedrate / speed must be finite and strictly positive.
    #[error("invalid motion speed {0} mm/s (must be finite and > 0)")]
    InvalidSpeed(f64),
    /// Serial, network, or protocol communication error.
    #[error("communication error: {0}")]
    Comm(String),
    /// Camera capture or frame validation error.
    #[error("camera error: {0}")]
    Camera(String),
}

/// Abstract motion controller (G-code, Smoothieware, Marlin, Klipper, or Simulator).
pub trait MotionController {
    /// Home all axes to machine zero.
    fn home(&mut self) -> Result<(), HalError>;
    /// Command a linear move to `target` at `speed_mm_s` millimeters per second.
    fn move_to(&mut self, target: Location, speed_mm_s: f64) -> Result<(), HalError>;
    /// Return the current machine coordinates (live interpolated if in motion).
    fn position(&self) -> Location;
}

/// Pick and place dwell timing configuration for a vacuum [`Actuator`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ActuatorTimingConfig {
    /// Dwell duration in milliseconds after activating suction to pick a part.
    pub pick_dwell_ms: u64,
    /// Dwell duration in milliseconds after releasing suction to place a part.
    pub place_dwell_ms: u64,
}

impl Default for ActuatorTimingConfig {
    fn default() -> Self {
        Self {
            pick_dwell_ms: 80,
            place_dwell_ms: 60,
        }
    }
}

impl ActuatorTimingConfig {
    /// Return the configured pick stabilization [`Duration`].
    pub fn pick_dwell(&self) -> Duration {
        Duration::from_millis(self.pick_dwell_ms)
    }

    /// Return the configured place release [`Duration`].
    pub fn place_dwell(&self) -> Duration {
        Duration::from_millis(self.place_dwell_ms)
    }
}

/// Vacuum valve / nozzle actuator and dwell controller.
pub trait Actuator {
    /// Enable or disable nozzle vacuum suction.
    fn set_vacuum(&mut self, active: bool) -> Result<(), HalError>;
    /// Return `true` if nozzle vacuum suction is currently enabled.
    fn is_vacuum_active(&self) -> bool;
    /// Hold / dwell for `duration` (e.g. pick or place vacuum stabilization).
    fn dwell(&mut self, duration: Duration) -> Result<(), HalError>;

    /// Alias for [`Actuator::set_vacuum`] matching generic actuator semantics.
    fn set_active(&mut self, active: bool) -> Result<(), HalError> {
        self.set_vacuum(active)
    }

    /// Alias for [`Actuator::is_vacuum_active`] matching generic actuator semantics.
    fn is_active(&self) -> bool {
        self.is_vacuum_active()
    }

    /// Read configured pick and place dwell timings.
    fn timing_config(&self) -> ActuatorTimingConfig;

    /// Update configured pick and place dwell timings.
    fn set_timing_config(&mut self, cfg: ActuatorTimingConfig);

    /// Enable vacuum suction and dwell for the configured `pick_dwell_ms`.
    fn pick_with_dwell(&mut self) -> Result<(), HalError> {
        self.set_active(true)?;
        let d = self.timing_config().pick_dwell();
        if !d.is_zero() {
            self.dwell(d)?;
        }
        Ok(())
    }

    /// Disable vacuum suction and dwell for the configured `place_dwell_ms`.
    fn place_with_dwell(&mut self) -> Result<(), HalError> {
        self.set_active(false)?;
        let d = self.timing_config().place_dwell();
        if !d.is_zero() {
            self.dwell(d)?;
        }
        Ok(())
    }
}

/// Active linear interpolation segment inside [`SimulatedController`].
#[derive(Debug, Clone, Copy)]
struct MotionSegment {
    start: Location,
    target: Location,
    speed_mm_s: f64,
    duration_s: f64,
    elapsed_s: f64,
}

impl MotionSegment {
    fn interpolate(&self) -> Location {
        if self.duration_s <= f64::EPSILON {
            return self.target;
        }
        let t = (self.elapsed_s / self.duration_s).clamp(0.0, 1.0);
        Location {
            x: Mm(self.start.x.0 + (self.target.x.0 - self.start.x.0) * t),
            y: Mm(self.start.y.0 + (self.target.y.0 - self.start.y.0) * t),
            z: Mm(self.start.z.0 + (self.target.z.0 - self.start.z.0) * t),
            rotation: Deg(
                self.start.rotation.0 + (self.target.rotation.0 - self.start.rotation.0) * t
            ),
        }
    }

    fn is_complete(&self) -> bool {
        self.elapsed_s >= self.duration_s
    }
}

/// In-memory simulated machine with smooth time-based motion interpolation and vacuum state.
#[derive(Debug)]
pub struct SimulatedController {
    homed: bool,
    pos: Location,
    active_motion: Option<MotionSegment>,
    dwell_remaining_s: f64,
    vacuum_active: bool,
    actuator_timing: ActuatorTimingConfig,
    top_light: (bool, u8),
    bottom_light: (bool, u8),
    top_light_max: u8,
    bottom_light_max: u8,
    last_wall_instant: Option<Instant>,
}

impl Default for SimulatedController {
    fn default() -> Self {
        Self {
            homed: false,
            pos: Location::default(),
            active_motion: None,
            dwell_remaining_s: 0.0,
            vacuum_active: false,
            actuator_timing: ActuatorTimingConfig::default(),
            top_light: (false, 0),
            bottom_light: (false, 0),
            top_light_max: 255,
            bottom_light_max: 255,
            last_wall_instant: None,
        }
    }
}

impl SimulatedController {
    /// Create a new unhomed simulated controller at `(0, 0, 0, 0)`.
    pub fn new() -> Self {
        Self::default()
    }

    /// Return `true` if the simulator has been homed.
    pub fn is_homed(&self) -> bool {
        self.homed
    }

    /// Return `true` if an interpolated move is still in progress.
    pub fn is_moving(&self) -> bool {
        self.active_motion.is_some()
    }

    /// Return `true` if simulated dwell time is still remaining.
    pub fn is_dwelling(&self) -> bool {
        self.dwell_remaining_s > 0.0
    }

    /// Return `true` if the simulator is currently moving or dwelling.
    pub fn is_busy(&self) -> bool {
        self.is_moving() || self.is_dwelling()
    }

    /// Return the active target [`Location`], or the current position if idle.
    pub fn target_position(&self) -> Location {
        self.active_motion
            .map_or(self.pos, |segment| segment.target)
    }

    /// Return the configured speed (mm/s) of the active motion, or `0.0` if idle.
    pub fn current_speed_mm_s(&self) -> f64 {
        self.active_motion.map_or(0.0, |segment| segment.speed_mm_s)
    }

    /// Remaining simulation time until active motion and dwell both finish.
    pub fn remaining_duration(&self) -> Duration {
        let motion_rem = self
            .active_motion
            .map_or(0.0, |seg| (seg.duration_s - seg.elapsed_s).max(0.0));
        Duration::from_secs_f64(motion_rem + self.dwell_remaining_s.max(0.0))
    }

    /// Configure a maximum PWM brightness limit for `channel` and clamp any current brightness.
    pub fn set_max_brightness(&mut self, channel: CameraChannel, max_brightness: u8) {
        match channel {
            CameraChannel::Top => {
                self.top_light_max = max_brightness;
                self.top_light.1 = clamp_brightness(self.top_light.1, max_brightness);
            }
            CameraChannel::Bottom => {
                self.bottom_light_max = max_brightness;
                self.bottom_light.1 = clamp_brightness(self.bottom_light.1, max_brightness);
            }
        }
    }

    /// Return the configured maximum PWM brightness limit for `channel`.
    pub fn max_brightness(&self, channel: CameraChannel) -> u8 {
        match channel {
            CameraChannel::Top => self.top_light_max,
            CameraChannel::Bottom => self.bottom_light_max,
        }
    }

    /// Advance simulation time deterministically by `dt`.
    ///
    /// Consumes active motion time first, then any queued dwell duration.
    pub fn tick(&mut self, dt: Duration) {
        let mut remaining_dt = dt.as_secs_f64().max(0.0);

        if let Some(mut seg) = self.active_motion {
            let needed = (seg.duration_s - seg.elapsed_s).max(0.0);
            if remaining_dt >= needed {
                remaining_dt -= needed;
                self.pos = seg.target;
                self.active_motion = None;
            } else {
                seg.elapsed_s += remaining_dt;
                remaining_dt = 0.0;
                self.pos = seg.interpolate();
                self.active_motion = Some(seg);
            }
        }

        if remaining_dt > 0.0 && self.dwell_remaining_s > 0.0 {
            self.dwell_remaining_s = (self.dwell_remaining_s - remaining_dt).max(0.0);
        }
    }

    /// Advance simulation using elapsed real wall-clock time since the last call or command.
    ///
    /// Useful in a live GUI render loop (`egui`) so motion animates at real-world speed.
    pub fn advance_wall_clock(&mut self) {
        let now = Instant::now();
        if let Some(prev) = self.last_wall_instant {
            let dt = now.saturating_duration_since(prev);
            self.tick(dt);
        }
        self.last_wall_instant = Some(now);
    }
}

impl MotionController for SimulatedController {
    fn home(&mut self) -> Result<(), HalError> {
        self.homed = true;
        self.pos = Location::default();
        self.active_motion = None;
        self.dwell_remaining_s = 0.0;
        self.last_wall_instant = Some(Instant::now());
        log::info!("Simulator homed");
        Ok(())
    }

    fn move_to(&mut self, target: Location, speed_mm_s: f64) -> Result<(), HalError> {
        if !self.homed {
            return Err(HalError::NotHomed);
        }
        if !speed_mm_s.is_finite() || speed_mm_s <= 0.0 {
            return Err(HalError::InvalidSpeed(speed_mm_s));
        }

        let start = self.pos;
        let dx = target.x.0 - start.x.0;
        let dy = target.y.0 - start.y.0;
        let dz = target.z.0 - start.z.0;
        let xyz_dist = (dx * dx + dy * dy + dz * dz).sqrt();
        let rot_dist = (target.rotation.0 - start.rotation.0).abs();

        // Use 3D Euclidean distance in mm; for pure C-axis rotation, treat speed as deg/s.
        let effective_dist = if xyz_dist > f64::EPSILON {
            xyz_dist
        } else {
            rot_dist
        };

        let duration_s = effective_dist / speed_mm_s;
        self.last_wall_instant = Some(Instant::now());

        if duration_s <= f64::EPSILON {
            self.pos = target;
            self.active_motion = None;
        } else {
            let seg = MotionSegment {
                start,
                target,
                speed_mm_s,
                duration_s,
                elapsed_s: 0.0,
            };
            if seg.is_complete() {
                self.pos = target;
                self.active_motion = None;
            } else {
                self.active_motion = Some(seg);
            }
        }

        Ok(())
    }

    fn position(&self) -> Location {
        self.pos
    }
}

impl Actuator for SimulatedController {
    fn set_vacuum(&mut self, active: bool) -> Result<(), HalError> {
        self.vacuum_active = active;
        Ok(())
    }

    fn is_vacuum_active(&self) -> bool {
        self.vacuum_active
    }

    fn dwell(&mut self, duration: Duration) -> Result<(), HalError> {
        self.dwell_remaining_s += duration.as_secs_f64().max(0.0);
        self.last_wall_instant = Some(Instant::now());
        Ok(())
    }

    fn timing_config(&self) -> ActuatorTimingConfig {
        self.actuator_timing
    }

    fn set_timing_config(&mut self, cfg: ActuatorTimingConfig) {
        self.actuator_timing = cfg;
    }
}

impl Light for SimulatedController {
    fn set_brightness(&mut self, channel: CameraChannel, brightness: u8) -> Result<(), HalError> {
        match channel {
            CameraChannel::Top => {
                self.top_light.1 = clamp_brightness(brightness, self.top_light_max);
            }
            CameraChannel::Bottom => {
                self.bottom_light.1 = clamp_brightness(brightness, self.bottom_light_max);
            }
        }
        Ok(())
    }

    fn brightness(&self, channel: CameraChannel) -> u8 {
        match channel {
            CameraChannel::Top => self.top_light.1,
            CameraChannel::Bottom => self.bottom_light.1,
        }
    }

    fn set_enabled(&mut self, channel: CameraChannel, enabled: bool) -> Result<(), HalError> {
        match channel {
            CameraChannel::Top => self.top_light.0 = enabled,
            CameraChannel::Bottom => self.bottom_light.0 = enabled,
        }
        Ok(())
    }

    fn is_enabled(&self, channel: CameraChannel) -> bool {
        match channel {
            CameraChannel::Top => self.top_light.0,
            CameraChannel::Bottom => self.bottom_light.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn move_before_home_returns_not_homed() {
        let mut sim = SimulatedController::new();
        let target = Location {
            x: Mm(10.0),
            y: Mm(0.0),
            z: Mm(0.0),
            rotation: Deg(0.0),
        };
        assert_eq!(sim.move_to(target, 50.0), Err(HalError::NotHomed));
    }

    #[test]
    fn invalid_speed_is_rejected() -> Result<(), HalError> {
        let mut sim = SimulatedController::new();
        sim.home()?;
        assert_eq!(
            sim.move_to(Location::default(), 0.0),
            Err(HalError::InvalidSpeed(0.0))
        );
        assert_eq!(
            sim.move_to(Location::default(), -10.0),
            Err(HalError::InvalidSpeed(-10.0))
        );
        Ok(())
    }

    #[test]
    fn interpolates_100mm_at_50mm_s_over_two_seconds() -> Result<(), HalError> {
        let mut sim = SimulatedController::new();
        sim.home()?;

        let target = Location {
            x: Mm(100.0),
            y: Mm(0.0),
            z: Mm(-4.0),
            rotation: Deg(90.0),
        };
        // Wait: let's test pure 100mm along X first so distance is exact 100.0 mm -> 2.0 s!
        let target_x = Location {
            x: Mm(100.0),
            y: Mm(0.0),
            z: Mm(0.0),
            rotation: Deg(90.0),
        };
        sim.move_to(target_x, 50.0)?;
        assert!(sim.is_moving());
        assert!((sim.remaining_duration().as_secs_f64() - 2.0).abs() < 1e-9);
        assert_eq!(sim.position().x, Mm(0.0));

        // After 0.5s -> 25% along path
        sim.tick(Duration::from_millis(500));
        assert!(sim.is_moving());
        assert!((sim.position().x.0 - 25.0).abs() < 1e-9);
        assert!((sim.position().rotation.0 - 22.5).abs() < 1e-9);

        // After another 1.0s (total 1.5s) -> 75% along path
        sim.tick(Duration::from_secs(1));
        assert!(sim.is_moving());
        assert!((sim.position().x.0 - 75.0).abs() < 1e-9);

        // Final 0.5s (total 2.0s) -> arrives at exact target
        sim.tick(Duration::from_millis(500));
        assert!(!sim.is_moving());
        assert_eq!(sim.position(), target_x);

        // Also test retargeting mid-flight
        sim.move_to(target, 20.0)?;
        assert!(sim.is_moving());
        sim.tick(Duration::from_secs(1));
        assert!(!sim.is_moving());
        assert_eq!(sim.position(), target);

        Ok(())
    }

    #[test]
    fn vacuum_actuator_and_dwell_timing() -> Result<(), HalError> {
        let mut sim = SimulatedController::new();
        sim.home()?;

        assert!(!sim.is_vacuum_active());
        sim.set_vacuum(true)?;
        assert!(sim.is_vacuum_active());

        sim.dwell(Duration::from_millis(300))?;
        assert!(sim.is_dwelling());
        assert!(sim.is_busy());

        sim.tick(Duration::from_millis(100));
        assert!(sim.is_dwelling());

        sim.tick(Duration::from_millis(200));
        assert!(!sim.is_dwelling());
        assert!(!sim.is_busy());

        sim.set_vacuum(false)?;
        assert!(!sim.is_vacuum_active());

        // Pick & Place with configured dwell timings via set_active / is_active helpers
        sim.set_timing_config(ActuatorTimingConfig {
            pick_dwell_ms: 120,
            place_dwell_ms: 75,
        });
        sim.pick_with_dwell()?;
        assert!(sim.is_active());
        assert!((sim.remaining_duration().as_secs_f64() - 0.12).abs() < 1e-9);
        sim.tick(Duration::from_millis(120));
        assert!(!sim.is_dwelling());

        sim.place_with_dwell()?;
        assert!(!sim.is_active());
        assert!((sim.remaining_duration().as_secs_f64() - 0.075).abs() < 1e-9);
        sim.tick(Duration::from_millis(75));
        assert!(!sim.is_dwelling());

        // Independent top and bottom ring-light state with brightness clamping
        sim.set_max_brightness(CameraChannel::Top, 180);
        sim.set_brightness(CameraChannel::Top, 250)?;
        sim.set_enabled(CameraChannel::Top, true)?;
        sim.set_brightness(CameraChannel::Bottom, 120)?;
        assert!(sim.is_enabled(CameraChannel::Top));
        assert!(!sim.is_enabled(CameraChannel::Bottom));
        assert_eq!(sim.brightness(CameraChannel::Top), 180);
        assert_eq!(sim.brightness(CameraChannel::Bottom), 120);
        Ok(())
    }
}
