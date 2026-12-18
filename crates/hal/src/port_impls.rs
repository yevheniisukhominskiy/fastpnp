//! Implementations of [`fastpnp_engine::ports`] traits for HAL controllers and cameras.

use crate::gcode::GcodeTransport;
use crate::{
    Actuator, Camera, CameraChannel, GcodeController, HalError, Light, MotionController,
    SimulatedCamera, SimulatedController,
};
use fastpnp_engine::ports::{ActuatorPort, CameraPort, CameraSlot, CapturedFrame, MotionPort};
use fastpnp_units::Location;
use std::time::Duration;

impl From<CameraSlot> for CameraChannel {
    fn from(slot: CameraSlot) -> Self {
        match slot {
            CameraSlot::Top => Self::Top,
            CameraSlot::Bottom => Self::Bottom,
        }
    }
}

impl From<CameraChannel> for CameraSlot {
    fn from(channel: CameraChannel) -> Self {
        match channel {
            CameraChannel::Top => Self::Top,
            CameraChannel::Bottom => Self::Bottom,
        }
    }
}

impl CameraPort for SimulatedCamera {
    type Error = HalError;

    fn slot(&self) -> CameraSlot {
        CameraSlot::from(Camera::channel(self))
    }

    fn resolution(&self) -> (u32, u32) {
        Camera::resolution(self)
    }

    fn capture_frame(&mut self) -> Result<CapturedFrame, Self::Error> {
        let frame = Camera::capture_frame(self)?;
        Ok(CapturedFrame {
            width: frame.width,
            height: frame.height,
            rgba: frame.rgba,
        })
    }
}

impl MotionPort for SimulatedController {
    type Error = HalError;

    fn is_homed(&self) -> bool {
        SimulatedController::is_homed(self)
    }

    fn home(&mut self) -> Result<(), Self::Error> {
        MotionController::home(self)
    }

    fn move_to(&mut self, target: Location, speed_mm_s: f64) -> Result<(), Self::Error> {
        MotionController::move_to(self, target, speed_mm_s)
    }

    fn position(&self) -> Location {
        MotionController::position(self)
    }

    fn target_position(&self) -> Location {
        SimulatedController::target_position(self)
    }
}

impl ActuatorPort for SimulatedController {
    type Error = HalError;

    fn set_vacuum(&mut self, active: bool) -> Result<(), Self::Error> {
        Actuator::set_vacuum(self, active)
    }

    fn is_vacuum_active(&self) -> bool {
        Actuator::is_vacuum_active(self)
    }

    fn dwell(&mut self, duration: Duration) -> Result<(), Self::Error> {
        Actuator::dwell(self, duration)
    }

    fn pick_dwell(&self) -> Duration {
        Actuator::timing_config(self).pick_dwell()
    }

    fn place_dwell(&self) -> Duration {
        Actuator::timing_config(self).place_dwell()
    }

    fn set_light_brightness(
        &mut self,
        slot: CameraSlot,
        brightness: u8,
    ) -> Result<(), Self::Error> {
        Light::set_brightness(self, CameraChannel::from(slot), brightness)
    }

    fn light_brightness(&self, slot: CameraSlot) -> u8 {
        Light::brightness(self, CameraChannel::from(slot))
    }

    fn set_light_enabled(&mut self, slot: CameraSlot, enabled: bool) -> Result<(), Self::Error> {
        Light::set_enabled(self, CameraChannel::from(slot), enabled)
    }

    fn is_light_enabled(&self, slot: CameraSlot) -> bool {
        Light::is_enabled(self, CameraChannel::from(slot))
    }
}

impl<T: GcodeTransport> MotionPort for GcodeController<T> {
    type Error = HalError;

    fn is_homed(&self) -> bool {
        GcodeController::is_homed(self)
    }

    fn home(&mut self) -> Result<(), Self::Error> {
        MotionController::home(self)
    }

    fn move_to(&mut self, target: Location, speed_mm_s: f64) -> Result<(), Self::Error> {
        MotionController::move_to(self, target, speed_mm_s)
    }

    fn position(&self) -> Location {
        MotionController::position(self)
    }
}

impl<T: GcodeTransport> ActuatorPort for GcodeController<T> {
    type Error = HalError;

    fn set_vacuum(&mut self, active: bool) -> Result<(), Self::Error> {
        Actuator::set_vacuum(self, active)
    }

    fn is_vacuum_active(&self) -> bool {
        Actuator::is_vacuum_active(self)
    }

    fn dwell(&mut self, duration: Duration) -> Result<(), Self::Error> {
        Actuator::dwell(self, duration)
    }

    fn pick_dwell(&self) -> Duration {
        Actuator::timing_config(self).pick_dwell()
    }

    fn place_dwell(&self) -> Duration {
        Actuator::timing_config(self).place_dwell()
    }

    fn set_light_brightness(
        &mut self,
        slot: CameraSlot,
        brightness: u8,
    ) -> Result<(), Self::Error> {
        Light::set_brightness(self, CameraChannel::from(slot), brightness)
    }

    fn light_brightness(&self, slot: CameraSlot) -> u8 {
        Light::brightness(self, CameraChannel::from(slot))
    }

    fn set_light_enabled(&mut self, slot: CameraSlot, enabled: bool) -> Result<(), Self::Error> {
        Light::set_enabled(self, CameraChannel::from(slot), enabled)
    }

    fn is_light_enabled(&self, slot: CameraSlot) -> bool {
        Light::is_enabled(self, CameraChannel::from(slot))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use fastpnp_engine::ports::JogAxis;
    use fastpnp_engine::use_cases::{
        home_machine, jog_axis, set_light, set_vacuum, JogRequest, SetLightRequest, UseCaseError,
    };
    use fastpnp_units::Mm;

    #[test]
    fn simulated_controller_and_camera_implement_engine_ports() -> Result<(), UseCaseError<HalError>>
    {
        let mut sim = SimulatedController::new();
        let _ = home_machine(&mut sim)?;
        let target = jog_axis(
            &mut sim,
            JogRequest {
                axis: JogAxis::X,
                delta: 15.0,
                speed_mm_s: 100.0,
                auto_home: false,
            },
        )?;
        assert_eq!(target.x, Mm(15.0));

        let light = set_light(
            &mut sim,
            SetLightRequest {
                slot: CameraSlot::Top,
                enabled: Some(true),
                brightness: Some(180),
            },
        )?;
        assert!(light.enabled);
        assert_eq!(light.brightness, 180);
        assert!(set_vacuum(&mut sim, true)?);

        let mut cam =
            SimulatedCamera::new(CameraChannel::Bottom, 32, 24).map_err(UseCaseError::Port)?;
        assert_eq!(CameraPort::slot(&cam), CameraSlot::Bottom);
        let frame = CameraPort::capture_frame(&mut cam).map_err(UseCaseError::Port)?;
        assert_eq!(frame.rgba.len(), 32 * 24 * 4);
        Ok(())
    }
}
