//! Camera and ring-light abstractions plus a synthetic test camera for FastPnP.

use crate::HalError;

/// Logical camera and ring-light mounting location on the machine.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CameraChannel {
    /// Downward-looking camera mounted on the moving head (board & feeders).
    Top,
    /// Upward-looking stationary camera inspecting parts held on the nozzle.
    Bottom,
}

/// Captured RGBA8 image buffer (`width * height * 4` bytes, row-major).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Frame {
    /// Frame width in pixels.
    pub width: u32,
    /// Frame height in pixels.
    pub height: u32,
    /// Unmultiplied RGBA8 pixel data (`4` bytes per pixel).
    pub rgba: Vec<u8>,
}

impl Frame {
    /// Construct and validate an RGBA8 [`Frame`].
    pub fn new(width: u32, height: u32, rgba: Vec<u8>) -> Result<Self, HalError> {
        let expected = (width as usize)
            .checked_mul(height as usize)
            .and_then(|px| px.checked_mul(4))
            .ok_or_else(|| HalError::Camera("frame dimensions overflow".to_string()))?;
        if rgba.len() != expected {
            return Err(HalError::Camera(format!(
                "invalid RGBA buffer size: expected {expected} bytes for {width}x{height}, got {}",
                rgba.len()
            )));
        }
        Ok(Self {
            width,
            height,
            rgba,
        })
    }

    /// Read a single `[R, G, B, A]` pixel at `(x, y)`, returning `None` if out of bounds.
    pub fn pixel_rgba(&self, x: u32, y: u32) -> Option<[u8; 4]> {
        if x >= self.width || y >= self.height {
            return None;
        }
        let idx = ((y as usize) * (self.width as usize) + (x as usize)) * 4;
        let slice = self.rgba.get(idx..idx + 4)?;
        Some([slice[0], slice[1], slice[2], slice[3]])
    }
}

/// Image capture interface for top and bottom machine cameras.
pub trait Camera {
    /// Logical mounting channel (`Top` or `Bottom`).
    fn channel(&self) -> CameraChannel;
    /// Current capture resolution `(width, height)` in pixels.
    fn resolution(&self) -> (u32, u32);
    /// Capture a single RGBA8 [`Frame`].
    fn capture_frame(&mut self) -> Result<Frame, HalError>;
}

/// Clamp an illumination brightness value against a configured per-channel ceiling.
pub fn clamp_brightness(brightness: u8, max_brightness: u8) -> u8 {
    brightness.min(max_brightness)
}

/// Independent illumination control for top and bottom camera ring LEDs.
pub trait Light {
    /// Set brightness (`0..=255`) for `channel`.
    fn set_brightness(&mut self, channel: CameraChannel, brightness: u8) -> Result<(), HalError>;
    /// Read configured brightness (`0..=255`) for `channel`.
    fn brightness(&self, channel: CameraChannel) -> u8;
    /// Turn illumination on or off for `channel` without losing configured brightness.
    fn set_enabled(&mut self, channel: CameraChannel, enabled: bool) -> Result<(), HalError>;
    /// Return `true` if illumination for `channel` is currently enabled.
    fn is_enabled(&self, channel: CameraChannel) -> bool;
}

/// Synthetic test camera producing deterministic RGBA8 frames without USB hardware.
///
/// - [`CameraChannel::Top`] renders a PCB green backdrop with a copper circular fiducial.
/// - [`CameraChannel::Bottom`] renders a dark nozzle backdrop with a rectangular SMD body.
#[derive(Debug, Clone)]
pub struct SimulatedCamera {
    channel: CameraChannel,
    width: u32,
    height: u32,
    marker_offset_px: (i32, i32),
    frame_counter: u64,
}

impl SimulatedCamera {
    /// Create a new [`SimulatedCamera`] for `channel` with `width x height` pixels.
    pub fn new(channel: CameraChannel, width: u32, height: u32) -> Result<Self, HalError> {
        if width == 0 || height == 0 {
            return Err(HalError::Camera(
                "camera width and height must be > 0".to_string(),
            ));
        }
        Ok(Self {
            channel,
            width,
            height,
            marker_offset_px: (0, 0),
            frame_counter: 0,
        })
    }

    /// Shift the rendered synthetic fiducial / component center relative to the image center.
    pub fn set_marker_offset(&mut self, dx_px: i32, dy_px: i32) {
        self.marker_offset_px = (dx_px, dy_px);
    }

    /// Number of frames captured from this simulated camera so far.
    pub fn frame_counter(&self) -> u64 {
        self.frame_counter
    }
}

impl Camera for SimulatedCamera {
    fn channel(&self) -> CameraChannel {
        self.channel
    }

    fn resolution(&self) -> (u32, u32) {
        (self.width, self.height)
    }

    fn capture_frame(&mut self) -> Result<Frame, HalError> {
        let len = (self.width as usize)
            .checked_mul(self.height as usize)
            .and_then(|px| px.checked_mul(4))
            .ok_or_else(|| HalError::Camera("frame dimensions overflow".to_string()))?;
        let mut rgba = vec![0_u8; len];

        let cx = (self.width as i32) / 2 + self.marker_offset_px.0;
        let cy = (self.height as i32) / 2 + self.marker_offset_px.1;
        let radius = ((self.width.min(self.height) as i32) / 8).max(3);

        for y in 0..self.height {
            for x in 0..self.width {
                let idx = ((y as usize) * (self.width as usize) + (x as usize)) * 4;
                let dx = (x as i32) - cx;
                let dy = (y as i32) - cy;

                let color = match self.channel {
                    CameraChannel::Top => {
                        if dx * dx + dy * dy <= radius * radius {
                            // Copper/gold circular fiducial pad
                            [220, 185, 80, 255]
                        } else if x as i32 == (self.width as i32) / 2
                            || y as i32 == (self.height as i32) / 2
                        {
                            // Subtle optical center guide lines
                            [30, 85, 45, 255]
                        } else {
                            // Dark solder-mask green backdrop
                            [18, 52, 28, 255]
                        }
                    }
                    CameraChannel::Bottom => {
                        let half_w = radius * 2;
                        let half_h = radius;
                        if dx.abs() <= half_w && dy.abs() <= half_h {
                            // Bright ceramic/metallic SMD body silhouette
                            [230, 230, 235, 255]
                        } else {
                            // Dark bottom-vision pit backdrop
                            [16, 18, 22, 255]
                        }
                    }
                };

                if let Some(pixel) = rgba.get_mut(idx..idx + 4) {
                    pixel.copy_from_slice(&color);
                }
            }
        }

        self.frame_counter += 1;
        Frame::new(self.width, self.height, rgba)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn top_and_bottom_simulated_cameras_capture_valid_rgba_frames() -> Result<(), HalError> {
        let mut top = SimulatedCamera::new(CameraChannel::Top, 64, 48)?;
        let mut bottom = SimulatedCamera::new(CameraChannel::Bottom, 80, 60)?;

        assert_eq!(top.channel(), CameraChannel::Top);
        assert_eq!(top.resolution(), (64, 48));
        assert_eq!(bottom.channel(), CameraChannel::Bottom);
        assert_eq!(bottom.resolution(), (80, 60));

        let top_frame = top.capture_frame()?;
        assert_eq!(top_frame.rgba.len(), 64 * 48 * 4);
        // Center pixel on Top camera should be the bright copper fiducial
        assert_eq!(top_frame.pixel_rgba(32, 24), Some([220, 185, 80, 255]));
        assert_eq!(top.frame_counter(), 1);

        bottom.set_marker_offset(5, -3);
        let bottom_frame = bottom.capture_frame()?;
        assert_eq!(bottom_frame.rgba.len(), 80 * 60 * 4);
        // Shifted center pixel (40+5, 30-3) = (45, 27) should be the bright SMD body
        assert_eq!(bottom_frame.pixel_rgba(45, 27), Some([230, 230, 235, 255]));
        // Corner pixel is dark background
        assert_eq!(bottom_frame.pixel_rgba(0, 0), Some([16, 18, 22, 255]));
        Ok(())
    }

    #[test]
    fn zero_dimension_camera_and_mismatched_frame_buffer_fail() {
        assert!(matches!(
            SimulatedCamera::new(CameraChannel::Top, 0, 48),
            Err(HalError::Camera(_))
        ));
        assert!(matches!(
            Frame::new(10, 10, vec![0_u8; 10]),
            Err(HalError::Camera(_))
        ));
    }
}
