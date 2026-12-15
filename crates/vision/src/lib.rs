//! Pure-Rust computer vision pipeline for FastPnP.
//!
//! Provides circular fiducial center detection (top camera) and rectangular SMD
//! package centroid, bounding-box, and rotation alignment (bottom camera) using
//! connected-component labeling and central image moments. Decoupled from GUI
//! and hardware I/O.

use fastpnp_hal::Frame;
use fastpnp_units::{Deg, Mm, Point2D};
use serde::{Deserialize, Serialize};
use thiserror::Error;

/// Errors returned by vision detection pipelines.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum VisionError {
    /// Input frame dimensions or buffer length are invalid.
    #[error("invalid frame buffer: {0}")]
    InvalidFrame(String),
    /// Pixel-to-millimeter calibration scale must be finite and positive.
    #[error("invalid pixel scale {0} px/mm (must be finite and > 0)")]
    InvalidScale(f64),
    /// No foreground blob met the area and shape requirements.
    #[error("no matching visual feature found ({0})")]
    FeatureNotFound(String),
}

/// Parameters controlling circular fiducial detection on a top-camera [`Frame`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct FiducialParams {
    /// Minimum grayscale luminance (`0..=255`) classified as foreground copper/pad.
    pub luminance_threshold: u8,
    /// Minimum connected-component area in pixels.
    pub min_area_px: usize,
    /// Minimum bounding-box aspect ratio (`min_side / max_side`, `0.0..=1.0`) to reject lines.
    pub min_aspect_ratio: f64,
}

impl Default for FiducialParams {
    fn default() -> Self {
        Self {
            luminance_threshold: 130,
            min_area_px: 16,
            min_aspect_ratio: 0.65,
        }
    }
}

/// Detected circular fiducial center and offset relative to the optical frame center.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct FiducialDetection {
    /// Detected sub-pixel X centroid in image coordinates (`0..width`, left-to-right).
    pub center_x_px: f64,
    /// Detected sub-pixel Y centroid in image coordinates (`0..height`, top-to-bottom).
    pub center_y_px: f64,
    /// Horizontal pixel offset from optical center (`center_x_px - width / 2`).
    pub offset_x_px: f64,
    /// Vertical pixel offset from optical center (`center_y_px - height / 2`, positive downward).
    pub offset_y_px: f64,
    /// Equivalent circle radius in pixels (`sqrt(area / pi)`).
    pub radius_px: f64,
    /// Foreground pixel count of the matched fiducial blob.
    pub area_px: usize,
}

impl FiducialDetection {
    /// Convert pixel offset `(offset_x_px, offset_y_px)` into machine XY [`Point2D`] in millimeters.
    ///
    /// Image Y increases downward while machine Y increases upward (`dy_mm = -offset_y_px / px_per_mm`).
    pub fn offset_mm(&self, px_per_mm: f64) -> Result<Point2D, VisionError> {
        if !px_per_mm.is_finite() || px_per_mm <= 0.0 {
            return Err(VisionError::InvalidScale(px_per_mm));
        }
        Ok(Point2D {
            x: Mm(self.offset_x_px / px_per_mm),
            y: Mm(-self.offset_y_px / px_per_mm),
        })
    }
}

/// Parameters controlling bottom-camera rectangular SMD part alignment.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct PartAlignmentParams {
    /// Minimum grayscale luminance (`0..=255`) classified as foreground component body.
    pub luminance_threshold: u8,
    /// Minimum connected-component area in pixels.
    pub min_area_px: usize,
}

impl Default for PartAlignmentParams {
    fn default() -> Self {
        Self {
            luminance_threshold: 128,
            min_area_px: 20,
        }
    }
}

/// Detected bottom-camera SMD component center, oriented bounding box, and rotation angle.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct PartAlignment {
    /// Sub-pixel X centroid in image coordinates.
    pub center_x_px: f64,
    /// Sub-pixel Y centroid in image coordinates.
    pub center_y_px: f64,
    /// Horizontal pixel offset from optical center (`center_x_px - width / 2`).
    pub offset_x_px: f64,
    /// Vertical pixel offset from optical center (`center_y_px - height / 2`, positive downward).
    pub offset_y_px: f64,
    /// Principal major-axis rotation angle in machine degrees (`(-90, 90]`, CCW positive).
    pub rotation: Deg,
    /// Oriented bounding-box major length in pixels.
    pub major_length_px: f64,
    /// Oriented bounding-box minor width in pixels.
    pub minor_width_px: f64,
    /// Foreground pixel count of the matched part silhouette.
    pub area_px: usize,
}

impl PartAlignment {
    /// Convert nozzle-to-part center offset into machine XY [`Point2D`] in millimeters.
    pub fn offset_mm(&self, px_per_mm: f64) -> Result<Point2D, VisionError> {
        if !px_per_mm.is_finite() || px_per_mm <= 0.0 {
            return Err(VisionError::InvalidScale(px_per_mm));
        }
        Ok(Point2D {
            x: Mm(self.offset_x_px / px_per_mm),
            y: Mm(-self.offset_y_px / px_per_mm),
        })
    }
}

/// Detect the circular fiducial closest to the optical center in `frame`.
pub fn detect_circular_fiducial(
    frame: &Frame,
    params: &FiducialParams,
) -> Result<FiducialDetection, VisionError> {
    let blobs = extract_connected_blobs(frame, params.luminance_threshold, params.min_area_px)?;

    let opt_cx = f64::from(frame.width) * 0.5;
    let opt_cy = f64::from(frame.height) * 0.5;

    let mut best: Option<(f64, FiducialDetection)> = None;

    for blob in blobs {
        let bbox_w = f64::from(blob.max_x - blob.min_x + 1);
        let bbox_h = f64::from(blob.max_y - blob.min_y + 1);
        let min_side = bbox_w.min(bbox_h);
        let max_side = bbox_w.max(bbox_h).max(1.0);
        let aspect = min_side / max_side;
        if aspect < params.min_aspect_ratio {
            continue;
        }

        // Fill ratio of a circle inside its square bounding box is pi / 4 (~0.785).
        let fill_ratio = (blob.pixels.len() as f64) / (bbox_w * bbox_h);
        if !(0.45..=1.0).contains(&fill_ratio) {
            continue;
        }

        let (cx, cy) = blob.centroid();
        let dx = cx - opt_cx;
        let dy = cy - opt_cy;
        let dist_sq = dx * dx + dy * dy;
        let radius_px = ((blob.pixels.len() as f64) / std::f64::consts::PI).sqrt();

        let candidate = FiducialDetection {
            center_x_px: cx,
            center_y_px: cy,
            offset_x_px: dx,
            offset_y_px: dy,
            radius_px,
            area_px: blob.pixels.len(),
        };

        match best {
            Some((best_d2, _)) if dist_sq >= best_d2 => {}
            _ => best = Some((dist_sq, candidate)),
        }
    }

    best.map(|(_, det)| det).ok_or_else(|| {
        VisionError::FeatureNotFound(
            "no circular fiducial blob met threshold/shape criteria".into(),
        )
    })
}

/// Detect the largest SMD component silhouette on a bottom-camera [`Frame`] and compute its
/// sub-pixel center offset, oriented bounding box, and principal rotation angle.
pub fn detect_bottom_part_alignment(
    frame: &Frame,
    params: &PartAlignmentParams,
) -> Result<PartAlignment, VisionError> {
    let blobs = extract_connected_blobs(frame, params.luminance_threshold, params.min_area_px)?;
    let largest = blobs
        .into_iter()
        .max_by_key(|b| b.pixels.len())
        .ok_or_else(|| {
            VisionError::FeatureNotFound("no component silhouette met minimum area".into())
        })?;

    let area = largest.pixels.len();
    let n = area as f64;
    let (cx, cy) = largest.centroid();

    let mut mu20 = 0.0_f64;
    let mut mu02 = 0.0_f64;
    let mut mu11 = 0.0_f64;
    for &(px, py) in &largest.pixels {
        let dx = f64::from(px) - cx;
        let dy = f64::from(py) - cy;
        mu20 += dx * dx;
        mu02 += dy * dy;
        mu11 += dx * dy;
    }
    mu20 /= n;
    mu02 /= n;
    mu11 /= n;

    // Principal major axis in image space (Y pointing down).
    let theta_img_rad = 0.5 * (2.0 * mu11).atan2(mu20 - mu02);
    let ux = theta_img_rad.cos();
    let uy = theta_img_rad.sin();
    let vx = -uy;
    let vy = ux;

    let mut min_u = f64::INFINITY;
    let mut max_u = f64::NEG_INFINITY;
    let mut min_v = f64::INFINITY;
    let mut max_v = f64::NEG_INFINITY;

    for &(px, py) in &largest.pixels {
        let dx = f64::from(px) - cx;
        let dy = f64::from(py) - cy;
        let u = dx * ux + dy * uy;
        let v = dx * vx + dy * vy;
        min_u = min_u.min(u);
        max_u = max_u.max(u);
        min_v = min_v.min(v);
        max_v = max_v.max(v);
    }

    // Add 1.0 pixel for pixel-center extent.
    let major_length_px = (max_u - min_u + 1.0).max(1.0);
    let minor_width_px = (max_v - min_v + 1.0).max(1.0);

    // Convert image clockwise angle into machine CCW degrees normalized to (-90, 90].
    let mut machine_deg = -theta_img_rad.to_degrees();
    while machine_deg <= -90.0 {
        machine_deg += 180.0;
    }
    while machine_deg > 90.0 {
        machine_deg -= 180.0;
    }

    let opt_cx = f64::from(frame.width) * 0.5;
    let opt_cy = f64::from(frame.height) * 0.5;

    Ok(PartAlignment {
        center_x_px: cx,
        center_y_px: cy,
        offset_x_px: cx - opt_cx,
        offset_y_px: cy - opt_cy,
        rotation: Deg(machine_deg),
        major_length_px,
        minor_width_px,
        area_px: area,
    })
}

struct Blob {
    pixels: Vec<(u32, u32)>,
    min_x: u32,
    max_x: u32,
    min_y: u32,
    max_y: u32,
}

impl Blob {
    fn centroid(&self) -> (f64, f64) {
        if self.pixels.is_empty() {
            return (0.0, 0.0);
        }
        let mut sx = 0.0_f64;
        let mut sy = 0.0_f64;
        for &(x, y) in &self.pixels {
            sx += f64::from(x);
            sy += f64::from(y);
        }
        let n = self.pixels.len() as f64;
        (sx / n, sy / n)
    }
}

fn extract_connected_blobs(
    frame: &Frame,
    threshold: u8,
    min_area: usize,
) -> Result<Vec<Blob>, VisionError> {
    if frame.width == 0 || frame.height == 0 {
        return Err(VisionError::InvalidFrame(
            "width and height must be > 0".into(),
        ));
    }
    let total_px = (frame.width as usize)
        .checked_mul(frame.height as usize)
        .ok_or_else(|| VisionError::InvalidFrame("pixel count overflow".into()))?;
    let expected_bytes = total_px
        .checked_mul(4)
        .ok_or_else(|| VisionError::InvalidFrame("RGBA byte count overflow".into()))?;
    if frame.rgba.len() != expected_bytes {
        return Err(VisionError::InvalidFrame(format!(
            "expected {expected_bytes} RGBA bytes, found {}",
            frame.rgba.len()
        )));
    }

    let mut mask = vec![false; total_px];
    for (slot, px) in mask.iter_mut().zip(frame.rgba.as_chunks::<4>().0) {
        // ITU-R BT.601 integer luma
        let luma =
            ((77 * u32::from(px[0]) + 150 * u32::from(px[1]) + 29 * u32::from(px[2])) >> 8) as u8;
        *slot = luma >= threshold;
    }

    let w = frame.width as usize;
    let h = frame.height as usize;
    let mut visited = vec![false; total_px];
    let mut blobs = Vec::new();
    let mut stack = Vec::new();

    for sy in 0..h {
        for sx in 0..w {
            let start_idx = sy * w + sx;
            if !mask[start_idx] || visited[start_idx] {
                continue;
            }

            visited[start_idx] = true;
            stack.push((sx, sy));
            let mut pixels = Vec::new();
            let mut min_x = sx as u32;
            let mut max_x = sx as u32;
            let mut min_y = sy as u32;
            let mut max_y = sy as u32;

            while let Some((cx, cy)) = stack.pop() {
                let ux = cx as u32;
                let uy = cy as u32;
                pixels.push((ux, uy));
                min_x = min_x.min(ux);
                max_x = max_x.max(ux);
                min_y = min_y.min(uy);
                max_y = max_y.max(uy);

                let neighbors = [
                    (cx.wrapping_sub(1), cy, cx > 0),
                    (cx + 1, cy, cx + 1 < w),
                    (cx, cy.wrapping_sub(1), cy > 0),
                    (cx, cy + 1, cy + 1 < h),
                ];
                for (nx, ny, valid) in neighbors {
                    if !valid {
                        continue;
                    }
                    let n_idx = ny * w + nx;
                    if mask[n_idx] && !visited[n_idx] {
                        visited[n_idx] = true;
                        stack.push((nx, ny));
                    }
                }
            }

            if pixels.len() >= min_area {
                blobs.push(Blob {
                    pixels,
                    min_x,
                    max_x,
                    min_y,
                    max_y,
                });
            }
        }
    }

    Ok(blobs)
}

#[cfg(test)]
mod tests {
    use super::*;
    use fastpnp_hal::{Camera, CameraChannel, SimulatedCamera};

    #[test]
    fn detects_simulated_circular_fiducial_within_one_pixel() -> Result<(), VisionError> {
        let mut cam = SimulatedCamera::new(CameraChannel::Top, 160, 120)
            .map_err(|e| VisionError::InvalidFrame(e.to_string()))?;
        cam.set_marker_offset(14, -9);

        let frame = cam
            .capture_frame()
            .map_err(|e| VisionError::InvalidFrame(e.to_string()))?;
        let det = detect_circular_fiducial(&frame, &FiducialParams::default())?;

        assert!(
            (det.offset_x_px - 14.0).abs() < 1.0,
            "expected dx ~ 14.0 px, got {}",
            det.offset_x_px
        );
        assert!(
            (det.offset_y_px - (-9.0)).abs() < 1.0,
            "expected dy ~ -9.0 px, got {}",
            det.offset_y_px
        );

        let mm = det.offset_mm(14.0)?;
        assert!((mm.x.0 - 1.0).abs() < 0.08);
        // Image dy = -9 px (above center) -> machine Y+ (+0.643 mm)
        assert!((mm.y.0 - (9.0 / 14.0)).abs() < 0.08);
        Ok(())
    }

    #[test]
    fn detects_rotated_rectangular_part_center_and_angle() -> Result<(), VisionError> {
        let width = 200_u32;
        let height = 160_u32;
        let mut rgba = vec![0_u8; (width * height * 4) as usize];

        // Fill dark background
        for px in rgba.as_chunks_mut::<4>().0 {
            px.copy_from_slice(&[15, 15, 20, 255]);
        }

        // Render a bright 50x20 px SMD rectangle centered at (112, 74) rotated +25 deg CCW (machine)
        let target_cx = 112.0_f64;
        let target_cy = 74.0_f64;
        let target_deg = 25.0_f64;
        // Machine +25 deg CCW = image -25 deg
        let img_rad = (-target_deg).to_radians();
        let cos_a = img_rad.cos();
        let sin_a = img_rad.sin();

        for y in 0..height {
            for x in 0..width {
                let dx = f64::from(x) - target_cx;
                let dy = f64::from(y) - target_cy;
                let local_u = dx * cos_a + dy * sin_a;
                let local_v = -dx * sin_a + dy * cos_a;
                if local_u.abs() <= 25.0 && local_v.abs() <= 10.0 {
                    let idx = ((y * width + x) * 4) as usize;
                    if let Some(px) = rgba.get_mut(idx..idx + 4) {
                        px.copy_from_slice(&[235, 235, 240, 255]);
                    }
                }
            }
        }

        let frame = Frame::new(width, height, rgba)
            .map_err(|e| VisionError::InvalidFrame(e.to_string()))?;
        let align = detect_bottom_part_alignment(&frame, &PartAlignmentParams::default())?;

        assert!((align.center_x_px - target_cx).abs() < 0.5);
        assert!((align.center_y_px - target_cy).abs() < 0.5);
        assert!(
            (align.rotation.0 - target_deg).abs() < 1.0,
            "expected rotation ~ {target_deg} deg, got {}",
            align.rotation.0
        );
        assert!((align.major_length_px - 51.0).abs() < 2.5);
        assert!((align.minor_width_px - 21.0).abs() < 2.5);
        Ok(())
    }

    #[test]
    fn empty_frame_returns_feature_not_found() -> Result<(), VisionError> {
        let mut rgba = vec![0_u8; 40 * 40 * 4];
        for px in rgba.as_chunks_mut::<4>().0 {
            px.copy_from_slice(&[10, 10, 10, 255]);
        }
        let frame =
            Frame::new(40, 40, rgba).map_err(|e| VisionError::InvalidFrame(e.to_string()))?;
        assert!(matches!(
            detect_circular_fiducial(&frame, &FiducialParams::default()),
            Err(VisionError::FeatureNotFound(_))
        ));
        Ok(())
    }
}
