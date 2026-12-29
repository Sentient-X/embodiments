//! Every refusal of the guarded PiPER control, one variant or message per refusal of the bench
//! recorder's `guarded.py` it replaces.

use std::io;

use thiserror::Error;

#[derive(Debug, Error)]
pub enum PiperError {
    #[error("Piper control cancelled by operator")]
    Cancelled,
    /// A refused setup intent prevents the target. A refused receipt leaves the target sent.
    #[error("Piper setup evidence ({phase:?}): {reason}")]
    SetupEvidence {
        phase: crate::guarded::DispatchPhase,
        reason: String,
    },
    /// Bench limits that cannot be admitted.
    #[error("{0}")]
    Limits(&'static str),
    /// A recovery allowance or target that cannot be admitted.
    #[error("{0}")]
    Recovery(&'static str),
    #[error("Piper position is outside the bench envelope: {0}")]
    OutsideEnvelope(String),
    #[error("Piper CAN link failed: {0}")]
    Link(#[from] io::Error),
    #[error("missing Piper feedback {0:#x}")]
    MissingFeedback(u32),
    #[error("stale or future Piper feedback {0:#x}")]
    StaleFeedback(u32),
    #[error("Piper joint/gripper feedback skew exceeded")]
    FeedbackSkew,
    #[error("Piper controller reports a fault")]
    ControllerFault,
    #[error("Piper motor protection is active")]
    MotorProtection,
    #[error("Piper gripper reports a fault")]
    GripperFault,
    #[error(
        "calibrated Piper gripper aperture {aperture_mm:.3} mm is outside bench [{lower_mm:.3}, {upper_mm:.3}] mm; check feedback/model/zero calibration; no clipping or automatic zeroing"
    )]
    Aperture {
        aperture_mm: f64,
        lower_mm: f64,
        upper_mm: f64,
    },
    #[error("Piper is not active")]
    NotActive,
    #[error("Piper is already active")]
    AlreadyActive,
    #[error("Piper is not in CAN control mode")]
    NotCanMode,
    #[error("Piper lost motor enable feedback")]
    LostEnable,
    /// Fresh feedback reports enabled actuators before this startup sends anything.
    #[error(
        "Piper reports enabled actuators before startup (joints {joints:#04x?}, gripper {gripper:#04x}, mode {ctrl_mode:#04x}, teaching {teach_status:#04x}); disable it with the independent stop and retry"
    )]
    StartupEnabled {
        joints: [u8; 6],
        gripper: u8,
        ctrl_mode: u8,
        teach_status: u8,
    },
    #[error(
        "Piper startup mode={ctrl_mode:#04x}, teaching_status={teach_status:#04x}; requires standby/CAN, or explicit stopped-teaching recovery at the manufacturer zero pose"
    )]
    StartupMode { ctrl_mode: u8, teach_status: u8 },
    #[error("Piper teaching/playback is not stopped: {0:#04x}")]
    TeachingNotStopped(u8),
    /// A startup, standby or recovery rule broken while it ran.
    #[error("{0}")]
    Startup(&'static str),
    #[error("Piper measured-hold startup timed out during {0}")]
    StartupTimeout(String),
    #[error("Piper recovery left its corridor: {0}")]
    RecoveryCorridor(String),
    #[error("Piper target exceeds measured-position step limits")]
    StepExceeded,
    #[error("quantized Piper target exceeds measured-position step limits")]
    QuantizedStepExceeded,
    #[error("Piper command cadence exceeded")]
    Cadence,
    #[error("Piper target does not encode on the wire")]
    Unrepresentable,
    #[error("Piper disable requests failed: {0:?}")]
    DisableRequestsFailed(Vec<String>),
    #[error("Piper disable feedback not confirmed")]
    DisableUnconfirmed,
}
