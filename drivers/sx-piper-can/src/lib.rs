//! The AgileX PiPER arm over CAN, and the bench's guarded joint control of it.
//!
//! [`wire`] is AgileX's `piper_sdk` 0.6.1 frame layouts translated, each citing the SDK line it
//! was read from; [`limits`] the bench's measured envelope and recovery allowance; [`feedback`]
//! the controller's broadcast frames with conservative receipt times; [`guarded::GuardedPiper`]
//! the startup, hold, recovery, command and disable rules of the bench recorder's
//! `GuardedPiperArm`, ported refusal for refusal. [`sim`] (feature `sim`) is a simulated
//! controller on virtual time for every suite that drives a PiPER.
//!
//! Consumer: the sx station's leader-follower bench session. The arm is reached only through
//! this crate; nothing above it names a CAN id.

mod chain;
pub mod error;
pub mod feedback;
pub mod guarded;
pub mod limits;
#[cfg(any(test, feature = "sim"))]
pub mod sim;
pub mod wire;

pub use chain::{PiperChain, PiperChainError};
pub use error::PiperError;
pub use guarded::{DispatchPhase, GuardedPiper, MeasuredState, SetupDispatch, SetupKind};
pub use limits::{PiperLimits, PiperRecovery, Position};
