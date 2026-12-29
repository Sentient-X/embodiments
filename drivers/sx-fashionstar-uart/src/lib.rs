//! FashionStar UART servos, read only, and the StarArm102-LD leader built of them.
//!
//! [`protocol`] is `fashionstar-uart-sdk` 1.3.12's packet layout translated, each citing the SDK
//! line it was read from, with the synchronous monitor query as its one request; [`leader`] the
//! bench recorder's `StarArmLeader`: fresh, complete, calibrated seven-joint reads. [`sim`]
//! (feature `sim`) is a simulated leader on virtual time.
//!
//! Consumer: the sx station's leader-follower bench session, which turns each read into a
//! follower target. Nothing here can move, unlock, zero or recalibrate a servo.

pub mod leader;
pub mod protocol;
#[cfg(any(test, feature = "sim"))]
pub mod sim;

pub use leader::{EncoderTurns, LeaderError, LeaderSample, StarArmCalibration, StarArmLeader};
