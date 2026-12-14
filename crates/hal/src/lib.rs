//! Hardware Abstraction Layer (HAL) for FastPnP.
//!
//! Defines traits for motion controllers, cameras, and actuators, plus a
//! built-in simulator so contributors can test without physical hardware.

use fastpnp_units::Location;
use thiserror::Error;

/// Errors returned by hardware drivers.
#[derive(Debug, Error)]
pub enum HalError {
    #[error("machine is not homed")]
    NotHomed,
    #[error("communication error: {0}")]
    Comm(String),
}

/// Abstract motion controller (G-code, Smoothieware, Klipper, or Simulator).
pub trait MotionController {
    fn home(&mut self) -> Result<(), HalError>;
    fn move_to(&mut self, target: Location, speed_mm_s: f64) -> Result<(), HalError>;
    fn position(&self) -> Location;
}

/// In-memory simulated machine for testing and offline development.
#[derive(Debug, Default)]
pub struct SimulatedController {
    homed: bool,
    pos: Location,
}

impl MotionController for SimulatedController {
    fn home(&mut self) -> Result<(), HalError> {
        self.homed = true;
        self.pos = Location::default();
        log::info!("Simulator homed");
        Ok(())
    }

    fn move_to(&mut self, target: Location, _speed_mm_s: f64) -> Result<(), HalError> {
        if !self.homed {
            return Err(HalError::NotHomed);
        }
        self.pos = target;
        Ok(())
    }

    fn position(&self) -> Location {
        self.pos
    }
}
