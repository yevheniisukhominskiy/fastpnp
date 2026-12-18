//! Application-layer ports decoupling FastPnP use cases from UI, hardware drivers, and storage formats.
//!
//! Outer infrastructure crates (`fastpnp-hal`, `fastpnp-storage`) implement these traits so
//! presentation layers (`fastpnp-app`, `fastpnp-cli`, `fastpnp-mcp`) can share identical use cases.

use crate::job::JobDriver;
use crate::{Engine, Project};
use fastpnp_units::Location;
use serde::{Deserialize, Serialize};
use std::path::Path;
use std::time::Duration;
use thiserror::Error;

/// Logical camera and ring-light mounting slot on the machine.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum CameraSlot {
    /// Downward-looking camera mounted on the moving head (inspects PCB and feeders).
    Top,
    /// Upward-looking stationary camera inspecting components held on the nozzle.
    Bottom,
}

/// Machine axis targeted by a manual jog operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum JogAxis {
    /// Linear X axis in millimeters.
    X,
    /// Linear Y axis in millimeters.
    Y,
    /// Linear Z axis in millimeters.
    Z,
    /// Nozzle rotational C axis in degrees.
    C,
}

/// Raw RGBA8 image buffer returned by a [`CameraPort`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CapturedFrame {
    /// Image width in pixels.
    pub width: u32,
    /// Image height in pixels.
    pub height: u32,
    /// Unmultiplied row-major RGBA8 pixel bytes (`width * height * 4`).
    pub rgba: Vec<u8>,
}

/// Hardware-agnostic motion control port consumed by application use cases.
pub trait MotionPort {
    /// Driver-specific error type.
    type Error: std::fmt::Display;

    /// Return `true` if all machine axes have been homed.
    fn is_homed(&self) -> bool;

    /// Home all machine axes to machine zero.
    fn home(&mut self) -> Result<(), Self::Error>;

    /// Command a linear move to `target` at `speed_mm_s` millimeters per second.
    fn move_to(&mut self, target: Location, speed_mm_s: f64) -> Result<(), Self::Error>;

    /// Current live machine coordinates (interpolated if a move is in progress).
    fn position(&self) -> Location;

    /// Target coordinates of the active move, or [`MotionPort::position`] when idle.
    fn target_position(&self) -> Location {
        self.position()
    }
}

/// Hardware-agnostic nozzle vacuum, dwell, and ring-light illumination port.
pub trait ActuatorPort {
    /// Driver-specific error type.
    type Error: std::fmt::Display;

    /// Enable or disable nozzle vacuum suction.
    fn set_vacuum(&mut self, active: bool) -> Result<(), Self::Error>;

    /// Return `true` if nozzle vacuum suction is currently active.
    fn is_vacuum_active(&self) -> bool;

    /// Hold / dwell for `duration` (e.g. pick or place vacuum stabilization).
    fn dwell(&mut self, duration: Duration) -> Result<(), Self::Error>;

    /// Configured stabilization dwell duration after enabling vacuum to pick a part.
    fn pick_dwell(&self) -> Duration {
        Duration::from_millis(80)
    }

    /// Configured stabilization dwell duration after disabling vacuum to release a part.
    fn place_dwell(&self) -> Duration {
        Duration::from_millis(60)
    }

    /// Set ring-light PWM brightness (`0..=255`) for `slot`.
    fn set_light_brightness(&mut self, slot: CameraSlot, brightness: u8)
        -> Result<(), Self::Error>;

    /// Read configured ring-light PWM brightness (`0..=255`) for `slot`.
    fn light_brightness(&self, slot: CameraSlot) -> u8;

    /// Enable or disable ring-light illumination for `slot` without losing brightness.
    fn set_light_enabled(&mut self, slot: CameraSlot, enabled: bool) -> Result<(), Self::Error>;

    /// Return `true` if ring-light illumination for `slot` is currently enabled.
    fn is_light_enabled(&self, slot: CameraSlot) -> bool;
}

/// Hardware-agnostic image capture port for machine vision cameras.
pub trait CameraPort {
    /// Camera driver error type.
    type Error: std::fmt::Display;

    /// Mounting slot (`Top` or `Bottom`) for this camera.
    fn slot(&self) -> CameraSlot;

    /// Current capture resolution `(width, height)` in pixels.
    fn resolution(&self) -> (u32, u32);

    /// Capture a single RGBA8 [`CapturedFrame`].
    fn capture_frame(&mut self) -> Result<CapturedFrame, Self::Error>;
}

/// Persistence and placement-import port decoupling use cases from filesystem and file formats.
pub trait ProjectRepositoryPort {
    /// Storage or parser error type.
    type Error: std::fmt::Display;

    /// Persist `project` deterministically to `path`.
    fn save_project(&self, path: &Path, project: &Project) -> Result<(), Self::Error>;

    /// Load a [`Project`] from `path`.
    fn load_project(&self, path: &Path) -> Result<Project, Self::Error>;

    /// Import component placements (e.g. KiCad `.pos` or CSV text) into `engine` via commands,
    /// returning the number of imported placements.
    fn import_placements_text(
        &self,
        engine: &mut Engine,
        content: &str,
    ) -> Result<usize, Self::Error>;
}

/// Errors emitted by [`InMemoryHardwarePort`] during headless use-case testing.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum SimPortError {
    /// Attempted to move before homing.
    #[error("simulated machine is not homed")]
    NotHomed,
    /// Requested feedrate must be finite and strictly positive.
    #[error("invalid simulated speed {0} mm/s")]
    InvalidSpeed(f64),
}

/// Deterministic, zero-dependency in-memory hardware port implementing [`MotionPort`],
/// [`ActuatorPort`], [`CameraPort`], and [`JobDriver`] for unit testing without OS drivers.
#[derive(Debug, Clone)]
pub struct InMemoryHardwarePort {
    homed: bool,
    position: Location,
    vacuum_active: bool,
    top_light: (bool, u8),
    bottom_light: (bool, u8),
    camera_slot: CameraSlot,
    camera_resolution: (u32, u32),
    total_dwell: Duration,
}

impl Default for InMemoryHardwarePort {
    fn default() -> Self {
        Self {
            homed: false,
            position: Location::default(),
            vacuum_active: false,
            top_light: (false, 0),
            bottom_light: (false, 0),
            camera_slot: CameraSlot::Top,
            camera_resolution: (64, 48),
            total_dwell: Duration::ZERO,
        }
    }
}

impl InMemoryHardwarePort {
    /// Create a new unhomed in-memory hardware port at `(0, 0, 0, 0)`.
    pub fn new() -> Self {
        Self::default()
    }

    /// Cumulative dwell duration recorded across all [`ActuatorPort::dwell`] calls.
    pub fn total_dwell(&self) -> Duration {
        self.total_dwell
    }
}

impl MotionPort for InMemoryHardwarePort {
    type Error = SimPortError;

    fn is_homed(&self) -> bool {
        self.homed
    }

    fn home(&mut self) -> Result<(), Self::Error> {
        self.homed = true;
        self.position = Location::default();
        Ok(())
    }

    fn move_to(&mut self, target: Location, speed_mm_s: f64) -> Result<(), Self::Error> {
        if !self.homed {
            return Err(SimPortError::NotHomed);
        }
        if !speed_mm_s.is_finite() || speed_mm_s <= 0.0 {
            return Err(SimPortError::InvalidSpeed(speed_mm_s));
        }
        self.position = target;
        Ok(())
    }

    fn position(&self) -> Location {
        self.position
    }
}

impl ActuatorPort for InMemoryHardwarePort {
    type Error = SimPortError;

    fn set_vacuum(&mut self, active: bool) -> Result<(), Self::Error> {
        self.vacuum_active = active;
        Ok(())
    }

    fn is_vacuum_active(&self) -> bool {
        self.vacuum_active
    }

    fn dwell(&mut self, duration: Duration) -> Result<(), Self::Error> {
        self.total_dwell = self.total_dwell.saturating_add(duration);
        Ok(())
    }

    fn set_light_brightness(
        &mut self,
        slot: CameraSlot,
        brightness: u8,
    ) -> Result<(), Self::Error> {
        match slot {
            CameraSlot::Top => self.top_light.1 = brightness,
            CameraSlot::Bottom => self.bottom_light.1 = brightness,
        }
        Ok(())
    }

    fn light_brightness(&self, slot: CameraSlot) -> u8 {
        match slot {
            CameraSlot::Top => self.top_light.1,
            CameraSlot::Bottom => self.bottom_light.1,
        }
    }

    fn set_light_enabled(&mut self, slot: CameraSlot, enabled: bool) -> Result<(), Self::Error> {
        match slot {
            CameraSlot::Top => self.top_light.0 = enabled,
            CameraSlot::Bottom => self.bottom_light.0 = enabled,
        }
        Ok(())
    }

    fn is_light_enabled(&self, slot: CameraSlot) -> bool {
        match slot {
            CameraSlot::Top => self.top_light.0,
            CameraSlot::Bottom => self.bottom_light.0,
        }
    }
}

impl CameraPort for InMemoryHardwarePort {
    type Error = SimPortError;

    fn slot(&self) -> CameraSlot {
        self.camera_slot
    }

    fn resolution(&self) -> (u32, u32) {
        self.camera_resolution
    }

    fn capture_frame(&mut self) -> Result<CapturedFrame, Self::Error> {
        let (width, height) = self.camera_resolution;
        let len = (width as usize)
            .saturating_mul(height as usize)
            .saturating_mul(4);
        Ok(CapturedFrame {
            width,
            height,
            rgba: vec![255; len],
        })
    }
}

impl JobDriver for InMemoryHardwarePort {
    type Error = SimPortError;

    fn current_position(&self) -> Location {
        MotionPort::position(self)
    }

    fn move_to(&mut self, target: Location, speed_mm_s: f64) -> Result<(), Self::Error> {
        MotionPort::move_to(self, target, speed_mm_s)
    }

    fn set_vacuum(&mut self, active: bool) -> Result<(), Self::Error> {
        ActuatorPort::set_vacuum(self, active)
    }

    fn dwell(&mut self, duration: Duration) -> Result<(), Self::Error> {
        ActuatorPort::dwell(self, duration)
    }
}
