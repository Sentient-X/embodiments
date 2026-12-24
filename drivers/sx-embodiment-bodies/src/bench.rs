//! Attended bench devices. The leader only reads. The follower sends nothing on open.
//! Its guarded startup checks the actual enable state. The caller owns exclusive access,
//! the independent stop and cadence.

use std::sync::Arc;
use std::sync::atomic::AtomicBool;
use std::time::{Duration, Instant};

use sx_embodiment_drivers::Clock;
use sx_fashionstar_uart::StarArmLeader;
pub use sx_fashionstar_uart::{EncoderTurns, StarArmCalibration, leader::JOINTS as LEADER_JOINTS};
pub use sx_piper_can::{DispatchPhase, PiperLimits, PiperRecovery, SetupDispatch, SetupKind};
use sx_piper_can::{GuardedPiper, PiperError};
use thiserror::Error;

use crate::{OpenError, Port, PortSource, SerialLink};

/// The registry's `embodiments["piper"].id`. This controller drives the whole
/// body, so it has no individually commissioned joint buses.
pub const PIPER_EMBODIMENT_ID: &str =
    "eb64118e45f9f3b9a9a310d2d976d7d19b6e0377260b35767e6e4e55691d4782";
/// `sx_actions.joint_position(embodiments["piper"], 10.0).id`.
pub const PIPER_INTERFACE_10HZ: &str =
    "aec8797806846985902fdb5df62e233faf9b0d979c74cc7db34cbce6cd24197c";
/// Registry state order. The last coordinate is the jaw drive in metres.
pub const PIPER_JOINTS: [&str; 7] = [
    "arm/joint1",
    "arm/joint2",
    "arm/joint3",
    "arm/joint4",
    "arm/joint5",
    "arm/joint6",
    "gripper/joint7",
];

/// Reserve a full wire unit from each admission step before rounding.
#[must_use]
pub fn piper_wire_margin() -> [f64; 7] {
    let joint = sx_piper_can::wire::millideg_to_rad(1);
    [joint, joint, joint, joint, joint, joint, 0.000_001]
}

/// A refusal does not confer authority to take over another operator's arm.
#[derive(Debug, Error)]
pub enum BenchError {
    #[error(transparent)]
    Open(#[from] OpenError),
    #[error("{0}")]
    Leader(String),
    #[error("{0}")]
    Follower(String),
    /// No startup frame was sent. Do not disable a pre-enabled arm.
    #[error("{0}")]
    AlreadyEnabled(String),
    /// Startup failed before any enable request. Leave the controller alone.
    #[error("{0}")]
    NotAcquired(String),
    /// A setup event could not be recorded or the evidence barrier outlasted
    /// the feedback. A failed receipt leaves the target already dispatched.
    #[error("setup evidence {phase:?}: {reason} (disable failure: {stop_failure:?})")]
    Evidence {
        phase: DispatchPhase,
        reason: String,
        stop_failure: Option<String>,
    },
}

impl From<PiperError> for BenchError {
    fn from(error: PiperError) -> Self {
        match error {
            PiperError::StartupEnabled { .. } => BenchError::AlreadyEnabled(error.to_string()),
            _ => BenchError::Follower(error.to_string()),
        }
    }
}

impl From<sx_fashionstar_uart::LeaderError> for BenchError {
    fn from(error: sx_fashionstar_uart::LeaderError) -> Self {
        BenchError::Leader(error.to_string())
    }
}

fn require_identity(serial: &str) -> Result<(), BenchError> {
    if serial.is_empty() || serial.chars().any(char::is_whitespace) {
        return Err(OpenError::Document("expected a commissioned bridge identity".into()).into());
    }
    Ok(())
}

/// Read-only seven-coordinate leader. No raw transport escapes the body.
pub struct StarArm<C: Clock>(StarArmLeader<SerialLink, C>);

impl<C: Clock> StarArm<C> {
    /// Open the commissioned bridge after checking all calibration inputs.
    ///
    /// # Errors
    /// Invalid calibration or read budget, or an unavailable port.
    pub fn open(
        ports: &mut dyn PortSource,
        serial: &str,
        clock: C,
        calibration: StarArmCalibration,
        maximum_read_s: f64,
    ) -> Result<Self, BenchError> {
        require_identity(serial)?;
        let calibration = calibration.checked()?;
        if !maximum_read_s.is_finite() || maximum_read_s <= 0.0 {
            return Err(sx_fashionstar_uart::LeaderError::Budget.into());
        }
        let link = ports.open_serial(serial, sx_fashionstar_uart::leader::BAUD)?;
        StarArmLeader::new(link, clock, calibration, maximum_read_s)
            .map(Self)
            .map_err(BenchError::from)
    }

    /// # Errors
    /// A missing, late or out-of-range reading refuses the entire sample.
    pub fn read(&mut self) -> Result<[f64; 7], BenchError> {
        self.0
            .read()
            .map(|sample| sample.joints)
            .map_err(BenchError::from)
    }
}

/// Guarded whole-body follower, with a mandatory setup evidence barrier.
pub struct Piper<C: Clock> {
    arm: GuardedPiper<Port, C>,
    clock: C,
}

impl<C: Clock + Clone> Piper<C> {
    /// Check the envelope and open the commissioned bridge without writing.
    /// The evidence callback must durably record each setup event before returning.
    ///
    /// # Errors
    /// Invalid limits, missing bridge or a failed initial drain.
    pub fn open(
        ports: &mut dyn PortSource,
        serial: &str,
        clock: C,
        limits: PiperLimits,
        evidence: impl FnMut(&SetupDispatch) -> Result<(), String> + Send + 'static,
    ) -> Result<Self, BenchError> {
        require_identity(serial)?;
        let limits = limits.checked()?;
        let mut arm = GuardedPiper::new(ports.open(serial)?, clock.clone(), limits)?;
        arm.try_observe_setup(evidence);
        Ok(Self { arm, clock })
    }

    /// Bind the operator's stop flag before startup. After any enable
    /// attempt the caller must still disable, including on cancellation.
    pub fn set_cancellation(&mut self, flag: Arc<AtomicBool>) {
        self.arm.set_cancellation(flag);
    }

    #[must_use]
    pub fn now(&self) -> Instant {
        self.clock.now()
    }

    /// # Errors
    /// Missing, stale, skewed, unhealthy or out-of-envelope feedback.
    pub fn measure(&mut self) -> Result<[f64; 7], BenchError> {
        self.arm
            .state()
            .map(|pose| pose.map(f64::from))
            .map_err(BenchError::from)
    }

    /// # Errors
    /// As for [`Self::measure`], also refusing lost enable or control mode.
    pub fn held(&mut self) -> Result<[f64; 7], BenchError> {
        self.arm
            .held_state()
            .map(|pose| pose.map(f64::from))
            .map_err(BenchError::from)
    }

    /// # Errors
    /// Refuses an already enabled arm, an unhealthy startup or failed evidence.
    pub fn enable(&mut self) -> Result<(), BenchError> {
        let result = self.arm.enable();
        self.finish_setup(result)
    }

    /// Only after the operator confirms the manufacturer's stopped-teaching zero pose.
    ///
    /// # Errors
    /// The controller is active, in the wrong mode, moving or unhealthy.
    pub fn prepare_standby(&mut self) -> Result<(), BenchError> {
        let result = self.arm.prepare_standby();
        self.finish_setup(result)
    }

    /// Apply an explicitly bounded correction and verify the recovered hold.
    ///
    /// # Errors
    /// Invalid recovery limits, unsafe startup or failed evidence or feedback.
    pub fn recover(
        &mut self,
        recovery: &PiperRecovery,
        teaching_zero_pose_confirmed: bool,
    ) -> Result<(), BenchError> {
        let result = recovery.clone().checked().and_then(|recovery| {
            recovery.require_limits(self.arm.limits())?;
            self.arm.recover(&recovery, teaching_zero_pose_confirmed)
        });
        self.finish_setup(result)
    }

    fn finish_setup(&mut self, result: Result<(), PiperError>) -> Result<(), BenchError> {
        match result {
            Err(error) if !self.arm.enable_attempted() => match error {
                PiperError::StartupEnabled { .. } => {
                    Err(BenchError::AlreadyEnabled(error.to_string()))
                }
                _ => Err(BenchError::NotAcquired(error.to_string())),
            },
            // The enable handshake precedes either target. Never leave the
            // controller enabled while the caller handles a failed journal.
            Err(PiperError::SetupEvidence { phase, reason }) => Err(BenchError::Evidence {
                phase,
                reason,
                stop_failure: self.arm.disable().err().map(|error| error.to_string()),
            }),
            other => other.map_err(|error| BenchError::Follower(error.to_string())),
        }
    }

    /// # Errors
    /// Refuses inactive, stale, unhealthy, too-fast or out-of-bounds commands.
    pub fn execute(&mut self, target: &[f64; 7]) -> Result<[f64; 7], BenchError> {
        self.arm
            .command(target)
            .map(|pose| pose.map(f64::from))
            .map_err(BenchError::from)
    }

    /// # Errors
    /// A failed link drain while waiting.
    pub fn wait(&mut self, duration: Duration) -> Result<(), BenchError> {
        self.arm.wait(duration).map_err(BenchError::from)
    }

    /// # Errors
    /// Failed requests or unconfirmed disable. The independent stop remains essential.
    pub fn disable(&mut self) -> Result<(), BenchError> {
        self.arm.disable().map_err(BenchError::from)
    }
}
