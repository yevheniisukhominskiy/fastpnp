//! Physical units and coordinate types for FastPnP.

use serde::{Deserialize, Serialize};

/// Length in millimeters.
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd, Default, Serialize, Deserialize)]
pub struct Mm(pub f64);

/// Angle in degrees.
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd, Default, Serialize, Deserialize)]
pub struct Deg(pub f64);

/// 2D position on the machine table in millimeters.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct Point2D {
    pub x: Mm,
    pub y: Mm,
}

/// 3D position with rotation (X, Y, Z in mm, C in degrees).
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct Location {
    pub x: Mm,
    pub y: Mm,
    pub z: Mm,
    pub rotation: Deg,
}
