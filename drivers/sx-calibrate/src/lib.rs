//! Calibrate a robot from views of a fixed ChArUco board (`sx-calibrate`).
//!
//! - [`board`]: the board sighted in an image, its inner corners to sub-pixel;
//! - [`pose`]: the board's pose in a camera;
//! - [`fit`]: joint zeros, camera mounts and the board's pose from those sightings;
//! - [`solve`]: the least-squares solver every fit here uses;
//! - [`views`]: a capture on disk.

pub mod board;
pub mod fit;
pub mod pose;
pub mod solve;
pub mod views;
