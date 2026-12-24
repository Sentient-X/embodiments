//! Guarded joint control of one PiPER: every state read and every target checked against the
//! same fresh frame set, ported rule for rule from the bench recorder's `GuardedPiperArm`
//! (`fleet/human-demonstrations/station_demonstrations/drivers/piper/guarded.py:428-923`).
//!
//! The control never homes, never zeroes, never sends a Cartesian or MIT target and never resets
//! a latched controller: those frames are not in [`crate::wire`]. Startup enables only from a
//! fresh, healthy, disabled controller and holds the measured pose; [`GuardedPiper::recover`] is
//! the one explicit alternative, a bounded correction of endpoint excursions.
//!
//! What it is not: a watchdog. Between calls nothing here watches the arm; the caller's loop (the
//! station's) owns cadence, a deadman and the independent stop. A dispatch proves the frames were
//! written, never that the arm arrived.

use std::fmt::Write as _;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use sx_embodiment_drivers::Clock;
use sx_embodiment_drivers::can::CanPort;

use crate::error::PiperError;
use crate::feedback::{Feedback, Snapshot};
use crate::limits::{
    PiperLimits, PiperRecovery, Position, aperture_from_drive, drive_from_aperture, narrow, widen,
};
use crate::wire::{
    self, CtrlMode, DRIVER_ENABLED, GRIPPER_FAULT, GRIPPER_FEEDBACK, GripperCode, JOINT_FEEDBACK,
    MICRON_PER_METER, MOTOR_FEEDBACK, MOTOR_PROTECTION, Status, joint_pair, meters_to_micron,
    millideg_to_rad,
};

/// How long a startup or disable loop waits between snapshots (`guarded.py:770`, `time.sleep(0.01)`).
pub const POLL: Duration = Duration::from_millis(10);
/// How often an unanswered enable request is repeated before any target (`guarded.py:707`).
pub const ENABLE_RETRY: Duration = Duration::from_millis(50);

/// Which setup command a [`SetupDispatch`] reports.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SetupKind {
    Hold,
    Recovery,
}

/// Whether a setup target was about to be written or had been.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum DispatchPhase {
    Requested,
    Dispatched,
}

/// A setup target and its dispatch evidence; neither proves physical arrival
/// (`guarded.py:419-425`). An episode records these beside, not among, its action rows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SetupDispatch {
    pub at: Instant,
    pub kind: SetupKind,
    pub phase: DispatchPhase,
    pub target: Position,
}

/// A measured position with the span of receipt times it was read from.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeasuredState {
    pub position: Position,
    pub oldest: Instant,
    pub newest: Instant,
}

type Observer = Box<dyn FnMut(&SetupDispatch) -> Result<(), String> + Send>;

/// A disabled broadcast cannot distinguish a superseded request from one
/// still awaiting execution. Only fresh enabled feedback from all seven
/// drivers acknowledges acquisition, before sending any position target.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum Acquisition {
    Released,
    Pending,
    Acknowledged,
}

/// One PiPER behind its CAN link, under the bench limits.
pub struct GuardedPiper<P: CanPort, C: Clock> {
    port: P,
    clock: C,
    feedback: Feedback,
    limits: PiperLimits,
    active: bool,
    acquisition: Acquisition,
    recovery_ready: bool,
    last_write: Option<Instant>,
    observer: Option<Observer>,
    cancellation: Option<Arc<AtomicBool>>,
}

impl<P: CanPort, C: Clock> GuardedPiper<P, C> {
    /// Take the link and discard every frame already queued on it (of unknown age); send
    /// nothing. The caller owns exclusive access to the bus (a `sx_socketcan::SocketCanPort`
    /// holds its interface's lock).
    ///
    /// # Errors
    ///
    /// Invalid limits or the link's error.
    pub fn new(port: P, clock: C, limits: PiperLimits) -> Result<Self, PiperError> {
        let mut piper = Self {
            port,
            clock,
            feedback: Feedback::new(),
            limits: limits.checked()?,
            active: false,
            acquisition: Acquisition::Released,
            recovery_ready: false,
            last_write: None,
            observer: None,
            cancellation: None,
        };
        piper.drain()?;
        Ok(piper)
    }

    /// Bind the operator's stop flag before startup. Cancellation inhibits
    /// dispatch but never disable or its feedback confirmation.
    pub fn set_cancellation(&mut self, flag: Arc<AtomicBool>) {
        self.cancellation = Some(flag);
    }

    fn check_cancellation(&self) -> Result<(), PiperError> {
        if self
            .cancellation
            .as_ref()
            .is_some_and(|flag| flag.load(Ordering::Acquire))
        {
            return Err(PiperError::Cancelled);
        }
        Ok(())
    }

    /// Report each setup target before and after it is written.
    pub fn observe_setup(&mut self, mut observer: impl FnMut(&SetupDispatch) + Send + 'static) {
        self.try_observe_setup(move |dispatch| {
            observer(dispatch);
            Ok(())
        });
    }

    /// The requested record must succeed before the first target frame. A failed
    /// dispatched record is a failure after the write. Either refusal ends setup;
    /// the owner must disable the arm even when the journal has failed.
    pub fn try_observe_setup(
        &mut self,
        observer: impl FnMut(&SetupDispatch) -> Result<(), String> + Send + 'static,
    ) {
        self.observer = Some(Box::new(observer));
    }

    #[must_use]
    pub const fn limits(&self) -> &PiperLimits {
        &self.limits
    }

    #[must_use]
    pub const fn is_active(&self) -> bool {
        self.active
    }

    /// The link, for its counters and health.
    #[must_use]
    pub const fn port(&self) -> &P {
        &self.port
    }

    /// Wait `duration`, draining the link every [`POLL`] so its frames stay fresh: what a caller
    /// does between commands. Sends nothing.
    ///
    /// # Errors
    ///
    /// Cancellation or the link's error.
    pub fn wait(&mut self, duration: Duration) -> Result<(), PiperError> {
        self.check_cancellation()?;
        let until = self.clock.now() + duration;
        while self.clock.now() < until {
            self.port
                .sleep(POLL.min(until.saturating_duration_since(self.clock.now())));
            self.drain()?;
            self.check_cancellation()?;
        }
        Ok(())
    }

    fn setup(
        &mut self,
        kind: SetupKind,
        phase: DispatchPhase,
        target: Position,
    ) -> Result<(), PiperError> {
        let at = self.clock.now();
        if let Some(observer) = self.observer.as_mut() {
            observer(&SetupDispatch {
                at,
                kind,
                phase,
                target,
            })
            .map_err(|reason| PiperError::SetupEvidence { phase, reason })?;
        }
        Ok(())
    }

    fn drain(&mut self) -> Result<(), PiperError> {
        let now = self.clock.now();
        self.feedback.drain(&mut self.port, now)
    }

    /// Drain the link, then snapshot.
    fn snapshot(&mut self) -> Result<Snapshot, PiperError> {
        self.drain()?;
        self.feedback.snapshot(&self.limits, self.clock.now())
    }

    /// Drain now and return the instant only later frames are stamped at or after.
    fn mark(&mut self) -> Result<Instant, PiperError> {
        self.drain()?;
        Ok(self.feedback.mark().unwrap_or_else(|| self.clock.now()))
    }

    fn elapsed_s(&self, since: Instant) -> f64 {
        self.clock
            .now()
            .saturating_duration_since(since)
            .as_secs_f64()
    }

    fn send(&mut self, frame: &sx_embodiment_drivers::can::CanFrame) -> Result<(), PiperError> {
        self.check_cancellation()?;
        self.port.send(frame)?;
        Ok(())
    }

    fn request_enable(&mut self) -> Result<(), PiperError> {
        self.check_cancellation()?;
        // An attempted send can have taken effect even on link failure.
        self.acquisition = Acquisition::Pending;
        self.port.send(&wire::enable_all())?;
        Ok(())
    }

    fn feedback_aperture(&self, frames: &Snapshot) -> f64 {
        f64::from(wire::gripper_travel_um(frames.data(GRIPPER_FEEDBACK))) * 1e-6
            + self.limits.gripper_aperture_feedback_offset_m
    }

    /// The position as fed back, excursions kept (`guarded.py:450-460`).
    fn raw_position(&self, frames: &Snapshot) -> Position {
        let mut position = [0.0f32; 7];
        for (pair, id) in JOINT_FEEDBACK.iter().enumerate() {
            let (a, b) = joint_pair(frames.data(*id));
            position[pair * 2] = narrow(millideg_to_rad(a));
            position[pair * 2 + 1] = narrow(millideg_to_rad(b));
        }
        let aperture = self.feedback_aperture(frames);
        let (lo, hi) = (self.limits.lower[6], self.limits.upper[6]);
        let (closed, opened) = (aperture_from_drive(lo), aperture_from_drive(hi));
        position[6] = narrow(lo + (aperture - closed) * (hi - lo) / (opened - closed));
        position
    }

    /// The position with only endpoint jitter normalised, refused outside the bench
    /// (`guarded.py:462-465`).
    fn position(&self, frames: &Snapshot) -> Result<Position, PiperError> {
        self.require_aperture(self.feedback_aperture(frames))?;
        self.limits
            .normalize_measured_position(&self.raw_position(frames))
    }

    fn require_aperture(&self, aperture: f64) -> Result<(), PiperError> {
        let lower = aperture_from_drive(self.limits.lower[6]);
        let upper = aperture_from_drive(self.limits.upper[6]);
        if !(aperture.is_finite() && lower <= aperture && aperture <= upper) {
            return Err(PiperError::Aperture {
                aperture_mm: aperture * 1000.0,
                lower_mm: lower * 1000.0,
                upper_mm: upper * 1000.0,
            });
        }
        Ok(())
    }

    /// `guarded.py:512-519`.
    fn healthy(frames: &Snapshot) -> Result<(), PiperError> {
        let status = frames.status();
        if status.arm_status != 0 || status.err_code != 0 {
            return Err(PiperError::ControllerFault);
        }
        if MOTOR_FEEDBACK
            .iter()
            .any(|id| wire::motor_status(frames.data(*id)) & MOTOR_PROTECTION != 0)
        {
            return Err(PiperError::MotorProtection);
        }
        if wire::gripper_status(frames.data(GRIPPER_FEEDBACK)) & GRIPPER_FAULT != 0 {
            return Err(PiperError::GripperFault);
        }
        Ok(())
    }

    fn motor_bytes(frames: &Snapshot) -> [u8; 6] {
        MOTOR_FEEDBACK.map(|id| wire::motor_status(frames.data(id)))
    }

    fn all_enabled(frames: &Snapshot) -> bool {
        Self::motor_bytes(frames)
            .iter()
            .all(|status| status & DRIVER_ENABLED != 0)
            && wire::gripper_status(frames.data(GRIPPER_FEEDBACK)) & DRIVER_ENABLED != 0
    }

    fn any_enabled(frames: &Snapshot) -> bool {
        Self::motor_bytes(frames)
            .iter()
            .any(|status| status & DRIVER_ENABLED != 0)
            || wire::gripper_status(frames.data(GRIPPER_FEEDBACK)) & DRIVER_ENABLED != 0
    }

    fn require_disabled(frames: &Snapshot) -> Result<(), PiperError> {
        if Self::any_enabled(frames) {
            let status = frames.status();
            return Err(PiperError::StartupEnabled {
                joints: Self::motor_bytes(frames),
                gripper: wire::gripper_status(frames.data(GRIPPER_FEEDBACK)),
                ctrl_mode: status.ctrl_mode,
                teach_status: status.teach_status,
            });
        }
        Ok(())
    }

    /// The fresh, healthy, enabled position every dispatch is checked against
    /// (`guarded.py:482-494`).
    ///
    /// # Errors
    ///
    /// Not active; feedback, health, mode, enable or envelope refusals.
    pub fn held_state(&mut self) -> Result<Position, PiperError> {
        if !self.active {
            return Err(PiperError::NotActive);
        }
        let frames = self.snapshot()?;
        self.held_position(&frames)
    }

    fn held_position(&self, frames: &Snapshot) -> Result<Position, PiperError> {
        Self::healthy(frames)?;
        if frames.status().ctrl_mode != CtrlMode::Can as u8 {
            return Err(PiperError::NotCanMode);
        }
        if !Self::all_enabled(frames) {
            return Err(PiperError::LostEnable);
        }
        self.position(frames)
    }

    /// One observation for the actuator chain. Frames queued between ticks and
    /// before a dispatch cannot stand in for a reply to this poll. While idle,
    /// even a single enabled motor means the controller is not ours to stop.
    pub(crate) fn poll(&mut self, budget: Duration) -> Result<MeasuredState, PiperError> {
        if !self.active && self.enable_attempted() {
            return Err(PiperError::DisableUnconfirmed);
        }
        self.feedback = Feedback::new();
        self.drain()?;
        let started = self.clock.now();
        let mut remaining = budget;
        let frames = loop {
            self.port.sleep(POLL.min(remaining));
            let snapshot = self.snapshot();
            let elapsed = self.clock.now().saturating_duration_since(started);
            remaining = budget.saturating_sub(elapsed);
            match snapshot {
                Err(PiperError::MissingFeedback(_)) if !remaining.is_zero() => {}
                Ok(_) if elapsed > budget => {
                    return Err(PiperError::Startup("feedback poll timed out"));
                }
                other => break other?,
            }
        };
        let position = if self.active {
            self.held_position(&frames)?
        } else {
            Self::require_disabled(&frames)?;
            Self::healthy(&frames)?;
            self.position(&frames)?
        };
        let (oldest, newest) = frames.state_span();
        Ok(MeasuredState {
            position,
            oldest,
            newest,
        })
    }

    /// The fresh position, active or not (`guarded.py:496-497`).
    ///
    /// # Errors
    ///
    /// Feedback or envelope refusals.
    pub fn state(&mut self) -> Result<Position, PiperError> {
        let frames = self.snapshot()?;
        self.position(&frames)
    }

    /// The fresh position with the span of the frames it came from (`guarded.py:499-510`).
    ///
    /// # Errors
    ///
    /// As [`Self::state`].
    pub fn measured_state(&mut self) -> Result<MeasuredState, PiperError> {
        let frames = self.snapshot()?;
        let (oldest, newest) = frames.state_span();
        Ok(MeasuredState {
            position: self.position(&frames)?,
            oldest,
            newest,
        })
    }

    /// The controller's health and mode, read without commanding anything.
    ///
    /// # Errors
    ///
    /// Feedback refusals.
    pub fn status(&mut self) -> Result<(Status, [u8; 6], u8), PiperError> {
        let frames = self.snapshot()?;
        Ok((
            frames.status(),
            Self::motor_bytes(&frames),
            wire::gripper_status(frames.data(GRIPPER_FEEDBACK)),
        ))
    }

    /// Whether an enable request may have reached the controller since the
    /// last confirmed disable. A send error alone cannot prove it did not.
    #[must_use]
    pub const fn enable_attempted(&self) -> bool {
        !matches!(self.acquisition, Acquisition::Released)
    }

    /// Enable and hold the measured pose; after [`Self::recover`], reissue the recovered pose
    /// at the session's speed instead (`guarded.py:521-536`).
    ///
    /// # Errors
    ///
    /// Every startup refusal of [`Self::recover`]'s ordinary path.
    pub fn enable(&mut self) -> Result<(), PiperError> {
        self.check_cancellation()?;
        if self.recovery_ready {
            let measured = self.held_state()?;
            self.dispatch_setup(measured, None)?;
            self.last_write = Some(self.clock.now());
            self.recovery_ready = false;
            return Ok(());
        }
        self.start(None, false)
    }

    /// Move a stopped-teaching controller to MOVE-J standby, never enabling or targeting
    /// (`guarded.py:538-556`). The caller confirms the manufacturer's zero-pose prerequisite.
    ///
    /// # Errors
    ///
    /// Active; an unexpected mode; enabled actuators; feedback, health or envelope refusals.
    pub fn prepare_standby(&mut self) -> Result<(), PiperError> {
        self.check_cancellation()?;
        if self.active {
            return Err(PiperError::Startup(
                "cannot prepare standby during active control",
            ));
        }
        if self.enable_attempted() {
            return Err(PiperError::DisableUnconfirmed);
        }
        let frames = self.snapshot()?;
        Self::healthy(&frames)?;
        let status = frames.status();
        if !matches!(status.ctrl_mode, 0..=2) || !matches!(status.teach_status, 0 | 2) {
            return Err(PiperError::Startup(
                "standby preparation requires stopped teaching or standby/CAN",
            ));
        }
        if status.ctrl_mode == 2 && status.teach_status != 2 {
            return Err(PiperError::Startup(
                "teaching must explicitly report stopped recording",
            ));
        }
        Self::require_disabled(&frames)?;
        let measured = self.position(&frames)?;
        if status.ctrl_mode == 2 {
            self.prepare_disabled_joint_mode(measured, None)?;
        }
        self.check_cancellation()
    }

    /// Request one legal endpoint and confirm it is held before normal control may start
    /// (`guarded.py:558-571`).
    ///
    /// # Errors
    ///
    /// Every startup and recovery refusal.
    pub fn recover(
        &mut self,
        recovery: &PiperRecovery,
        teaching_zero_pose_confirmed: bool,
    ) -> Result<(), PiperError> {
        self.start(Some(recovery), teaching_zero_pose_confirmed)?;
        self.recovery_ready = true;
        Ok(())
    }

    #[allow(clippy::too_many_lines)]
    fn start(
        &mut self,
        recovery: Option<&PiperRecovery>,
        teaching_zero_pose_confirmed: bool,
    ) -> Result<(), PiperError> {
        self.check_cancellation()?;
        if self.active {
            return Err(PiperError::AlreadyActive);
        }
        if self.enable_attempted() {
            return Err(PiperError::DisableUnconfirmed);
        }
        let mut frames = self.snapshot()?;
        Self::healthy(&frames)?;
        let status = frames.status();
        let stopped_teaching = status.ctrl_mode == 2 && status.teach_status == 2;
        let admitted = matches!(status.ctrl_mode, 0 | 1)
            || (stopped_teaching && teaching_zero_pose_confirmed && recovery.is_some());
        if !admitted {
            return Err(PiperError::StartupMode {
                ctrl_mode: status.ctrl_mode,
                teach_status: status.teach_status,
            });
        }
        if !matches!(status.teach_status, 0 | 2) {
            return Err(PiperError::TeachingNotStopped(status.teach_status));
        }
        Self::require_disabled(&frames)?;
        let measured = if recovery.is_some() {
            self.raw_position(&frames)
        } else {
            self.position(&frames)?
        };
        let mut target = measured;
        if let Some(recovery) = recovery {
            target = recovery.target(&measured, &self.limits)?;
            let current = self.prepare_disabled_joint_mode(measured, Some(recovery))?;
            if (0..7).any(|i| {
                (f64::from(current[i]) - f64::from(measured[i])).abs()
                    > recovery.position_tolerance[i]
            }) {
                return Err(PiperError::Startup(
                    "recovery reference moved during standby transition",
                ));
            }
        }
        let mut started = self.clock.now();
        let mut since = self.mark()?;
        // The mark drains again. No request may follow a contradictory
        // status that arrived during the preflight.
        let latest = self.feedback.snapshot(&self.limits, self.clock.now())?;
        Self::healthy(&latest)?;
        Self::require_disabled(&latest)?;
        // Native enable can enable the gripper too: no target and no mode change until fresh
        // feedback confirms all seven drivers enabled and healthy.
        self.request_enable()?;
        let mut last_enable_request = self.clock.now();
        let mut hold_requested = false;
        let mut target_dispatches = 0u32;
        let mut last_target_request: Option<Instant> = None;
        let mut previous = measured;
        let mut settled_since: Option<Instant> = None;
        loop {
            self.check_cancellation()?;
            let elapsed = self.elapsed_s(started);
            let timeout = match recovery {
                Some(recovery) if hold_requested => recovery.timeout_s,
                _ => self.limits.startup_timeout_s,
            };
            if elapsed >= timeout {
                return Err(PiperError::StartupTimeout(Self::timeout_detail(
                    &frames,
                    hold_requested,
                    target_dispatches,
                    elapsed,
                    &previous,
                    &target,
                )));
            }
            frames = self.snapshot()?;
            self.check_cancellation()?;
            Self::healthy(&frames)?;
            let status = frames.status();
            if !matches!(status.teach_status, 0 | 2) {
                return Err(PiperError::Startup(
                    "Piper teaching/playback resumed during startup",
                ));
            }
            let current = if recovery.is_some() {
                self.raw_position(&frames)
            } else {
                self.position(&frames)?
            };
            if let Some(recovery) = recovery {
                if hold_requested {
                    self.require_corridor(&measured, &target, &previous, &current, recovery)?;
                } else if (0..7).any(|i| {
                    (f64::from(current[i]) - f64::from(measured[i])).abs()
                        > recovery.position_tolerance[i]
                }) {
                    return Err(PiperError::Startup(
                        "Piper moved before recovery target dispatch",
                    ));
                }
            } else if (0..7).any(|i| {
                (f64::from(current[i]) - f64::from(measured[i])).abs() > self.limits.maximum_step[i]
            }) {
                return Err(PiperError::Startup(
                    "Piper moved beyond startup hold tolerance",
                ));
            }
            previous = current;
            if recovery.is_some()
                && hold_requested
                && (status.ctrl_mode != 1 || status.mode_feed != 1)
            {
                return Err(PiperError::Startup(
                    "Piper lost confirmed MOVE-J during recovery",
                ));
            }
            let enabled = Self::all_enabled(&frames);
            if hold_requested && !enabled {
                return Err(PiperError::Startup(
                    "Piper lost enable feedback during startup",
                ));
            }
            if !matches!(status.ctrl_mode, 0 | 1) {
                return Err(PiperError::Startup(
                    "unexpected Piper control mode during startup",
                ));
            }
            if recovery.is_some()
                && !hold_requested
                && (status.ctrl_mode != 0 || status.mode_feed != 1)
            {
                return Err(PiperError::Startup(
                    "recovery enable requires prepared MOVE-J standby",
                ));
            }
            if !hold_requested
                && !enabled
                && self
                    .clock
                    .now()
                    .saturating_duration_since(last_enable_request)
                    >= ENABLE_RETRY
            {
                // An enable is a request, not a handshake: repeat it only before any target,
                // after fresh healthy feedback, within the same deadline.
                self.request_enable()?;
                since = self.mark()?;
                last_enable_request = self.clock.now();
            }
            if frames.all_after(since) && enabled {
                if !hold_requested {
                    self.acquisition = Acquisition::Acknowledged;
                    // Refresh the bounded measured target; never a home pose.
                    let requested = if recovery.is_some() { target } else { current };
                    if recovery.is_none()
                        && (0..7).any(|i| {
                            (f64::from(requested[i]) - f64::from(current[i])).abs()
                                > self.limits.maximum_step[i]
                        })
                    {
                        return Err(PiperError::Startup(
                            "startup target exceeds fresh-position step limits",
                        ));
                    }
                    if let Some(recovery) = recovery {
                        self.dispatch_setup(requested, Some(recovery))?;
                        target_dispatches = 1;
                        last_target_request = Some(self.clock.now());
                        started = self.clock.now();
                    } else {
                        self.dispatch_setup(requested, None)?;
                    }
                    since = self.mark()?;
                    hold_requested = true;
                } else if status.ctrl_mode == 1 {
                    let Some(recovery) = recovery else {
                        self.active = true;
                        return Ok(());
                    };
                    if status.mode_feed != 1 {
                        return Err(PiperError::Startup(
                            "recovery requires confirmed MOVE-J mode",
                        ));
                    }
                    let now = self.clock.now();
                    if last_target_request.is_none_or(|at| {
                        now.saturating_duration_since(at).as_secs_f64() + 1e-9
                            >= self.limits.period_s()
                    }) {
                        self.dispatch_setup(target, Some(recovery))?;
                        target_dispatches += 1;
                        last_target_request = Some(now);
                    }
                    // A mode acknowledgement is no evidence of physical recovery: the
                    // endpoint must be held within tolerance for a whole period.
                    let settled = self
                        .limits
                        .normalize_measured_position(&current)
                        .ok()
                        .is_some_and(|normalized| {
                            (0..7).all(|i| {
                                (f64::from(normalized[i]) - f64::from(target[i])).abs()
                                    <= recovery.position_tolerance[i]
                            })
                        });
                    if settled {
                        let since_settled = *settled_since.get_or_insert(self.clock.now());
                        if self.elapsed_s(since_settled) + 1e-9 >= self.limits.period_s() {
                            self.active = true;
                            return Ok(());
                        }
                    } else {
                        settled_since = None;
                    }
                }
            }
            let mut delay = POLL;
            if let Some(at) = last_target_request.filter(|_| recovery.is_some() && hold_requested) {
                let until_refresh = self.limits.period_s()
                    - self.clock.now().saturating_duration_since(at).as_secs_f64();
                if until_refresh > 1e-9 {
                    delay = delay.min(Duration::from_secs_f64(until_refresh));
                }
            }
            self.port.sleep(delay);
        }
    }

    fn timeout_detail(
        frames: &Snapshot,
        hold_requested: bool,
        dispatches: u32,
        elapsed: f64,
        last: &Position,
        target: &Position,
    ) -> String {
        let status = frames.status();
        let mut detail = String::from(if hold_requested {
            "hold convergence"
        } else {
            "native enable confirmation"
        });
        let degrees = |p: &Position| -> Vec<f64> {
            p[..6].iter().map(|v| f64::from(*v).to_degrees()).collect()
        };
        let _ = write!(
            detail,
            "; target_dispatches={dispatches}, elapsed_s={elapsed:.3}, control_mode={:#04x}, movement_mode={:#04x}, arm_enabled={:?}, gripper_enabled={}; last_joint_deg={:?}, target_joint_deg={:?}, last_gripper_drive_m={:.6}, target_gripper_drive_m={:.6}",
            status.ctrl_mode,
            status.mode_feed,
            Self::motor_bytes(frames).map(|s| s & DRIVER_ENABLED != 0),
            wire::gripper_status(frames.data(GRIPPER_FEEDBACK)) & DRIVER_ENABLED != 0,
            degrees(last),
            degrees(target),
            last[6],
            target[6],
        );
        detail
    }

    /// The recovery corridor (`guarded.py:656-676`): a coordinate being corrected may stray its
    /// tolerance outside the segment from where it was to its target, any other its step; and
    /// no coordinate may move more than its step between two snapshots.
    fn require_corridor(
        &self,
        measured: &Position,
        target: &Position,
        previous: &Position,
        current: &Position,
        recovery: &PiperRecovery,
    ) -> Result<(), PiperError> {
        for i in 0..7 {
            let (m, t, p, c) = (
                f64::from(measured[i]),
                f64::from(target[i]),
                f64::from(previous[i]),
                f64::from(current[i]),
            );
            let correcting = m < self.limits.lower[i] || m > self.limits.upper[i];
            let margin = if correcting {
                recovery.position_tolerance[i]
            } else {
                self.limits.maximum_step[i]
            };
            let outside = c < m.min(t) - margin || c > m.max(t) + margin;
            let step = (c - p).abs() > self.limits.maximum_step[i];
            if outside || step {
                return Err(PiperError::RecoveryCorridor(format!(
                    "coordinate {} measured={m:.6} target={t:.6} previous={p:.6} current={c:.6} margin={margin:.6} step_limit={:.6}",
                    i + 1,
                    self.limits.maximum_step[i]
                )));
            }
        }
        Ok(())
    }

    /// MOVE-J in standby at the session's (or recovery's) speed, then await disabled, healthy,
    /// bounded-drift MOVE-J standby feedback (`guarded.py:781-823`).
    fn prepare_disabled_joint_mode(
        &mut self,
        measured: Position,
        recovery: Option<&PiperRecovery>,
    ) -> Result<Position, PiperError> {
        let started = self.clock.now();
        let since = self.mark()?;
        let speed = recovery.map_or(self.limits.speed_pct, |r| r.speed_pct);
        self.send(&wire::motion_ctrl_2(CtrlMode::Standby, speed))?;
        loop {
            self.check_cancellation()?;
            if self.elapsed_s(started) >= self.limits.startup_timeout_s {
                return Err(PiperError::Startup(
                    "Piper standby transition timed out before MOVE-J confirmation",
                ));
            }
            let frames = self.snapshot()?;
            Self::healthy(&frames)?;
            let status = frames.status();
            if !matches!(status.ctrl_mode, 0..=2) || !matches!(status.teach_status, 0 | 2) {
                return Err(PiperError::Startup(
                    "unexpected Piper standby transition mode or teaching status",
                ));
            }
            if Self::any_enabled(&frames) {
                return Err(PiperError::Startup(
                    "Piper motors enabled unexpectedly during standby transition",
                ));
            }
            let current = self.raw_position(&frames);
            match recovery {
                None => self.limits.require_position(&widen(&current))?,
                Some(recovery) => recovery.require_feedback(&current, &self.limits)?,
            }
            if (0..7).any(|i| {
                (f64::from(current[i]) - f64::from(measured[i])).abs() > self.limits.maximum_step[i]
            }) {
                return Err(PiperError::Startup("Piper moved during standby transition"));
            }
            if status.ctrl_mode == 0 && status.mode_feed == 1 && frames.all_after(since) {
                self.check_cancellation()?;
                return Ok(current);
            }
            self.port.sleep(POLL);
        }
    }

    /// Check that writing the intent did not outlast the authorising snapshot.
    /// Also drain anything received during that write. A new fault, lost enable,
    /// mode change or departure from the allowed corridor cancels the target.
    fn recheck_setup(
        &mut self,
        target: &Position,
        recovery: Option<&PiperRecovery>,
    ) -> Result<(), PiperError> {
        let before = self.feedback.snapshot(&self.limits, self.clock.now())?;
        let after = self.snapshot()?;
        Self::healthy(&after)?;
        if !Self::all_enabled(&after) {
            return Err(PiperError::LostEnable);
        }
        let prior = before.status();
        let status = after.status();
        if (prior.ctrl_mode, prior.mode_feed, prior.teach_status)
            != (status.ctrl_mode, status.mode_feed, status.teach_status)
        {
            return Err(PiperError::Startup(
                "Piper mode changed during setup evidence",
            ));
        }
        if let Some(recovery) = recovery {
            let previous = self.raw_position(&before);
            let current = self.raw_position(&after);
            recovery.require_feedback(&current, &self.limits)?;
            self.require_corridor(&previous, target, &previous, &current, recovery)?;
        } else {
            let current = self.position(&after)?;
            if (0..7).any(|i| {
                (f64::from(current[i]) - f64::from(target[i])).abs() > self.limits.maximum_step[i]
            }) {
                return Err(PiperError::StepExceeded);
            }
        }
        Ok(())
    }

    fn dispatch_setup(
        &mut self,
        target: Position,
        recovery: Option<&PiperRecovery>,
    ) -> Result<(), PiperError> {
        let (kind, speed) = match recovery {
            Some(recovery) => (SetupKind::Recovery, recovery.speed_pct),
            None => (SetupKind::Hold, self.limits.speed_pct),
        };
        let (millideg, aperture_um) = self.wire(&target)?;
        self.check_cancellation()?;
        self.setup(kind, DispatchPhase::Requested, target)?;
        self.check_cancellation()?;
        if self.observer.is_some() {
            self.recheck_setup(&target, recovery)
                .map_err(|error| PiperError::SetupEvidence {
                    phase: DispatchPhase::Requested,
                    reason: error.to_string(),
                })?;
        }
        self.dispatch_wire(millideg, aperture_um, speed)?;
        // A completed dispatch still needs its receipt if cancellation arrived
        // during the last write.
        self.setup(kind, DispatchPhase::Dispatched, target)?;
        self.check_cancellation()
    }

    /// The joints' 0.001-degree and the aperture's 0.001-mm integers for `target`.
    fn wire(&self, target: &Position) -> Result<([i32; 6], i32), PiperError> {
        let millideg = self.limits.wire_joints(&target[..6])?;
        let aperture_um = meters_to_micron(aperture_from_drive(f64::from(target[6])))
            .map_err(|_| PiperError::Unrepresentable)?;
        Ok((millideg, aperture_um))
    }

    fn dispatch_wire(
        &mut self,
        millideg: [i32; 6],
        aperture_um: i32,
        speed_pct: u8,
    ) -> Result<(), PiperError> {
        let mut frames = Vec::with_capacity(5);
        frames.push(wire::motion_ctrl_2(CtrlMode::Can, speed_pct));
        frames.extend(wire::joint_ctrl(millideg));
        frames.push(wire::gripper_ctrl(
            aperture_um,
            self.limits.gripper_effort,
            GripperCode::Enable,
        ));
        for frame in &frames {
            self.send(frame)?;
        }
        Ok(())
    }

    /// Dispatch one complete target (`guarded.py:836-872`): active control, inside the envelope,
    /// within one step of the fresh measured position before and after wire quantisation, and no
    /// sooner than one period after the last write unless it repeats the measured pose.
    ///
    /// # Errors
    ///
    /// Not active; [`Self::held_state`]'s refusals; the aperture, envelope, step and cadence
    /// refusals; the link's error.
    pub fn command(&mut self, target: &[f64; 7]) -> Result<Position, PiperError> {
        self.check_cancellation()?;
        if !self.active {
            return Err(PiperError::NotActive);
        }
        let measured = self.held_state()?;
        // Stricter than the recorder, which clamped an out-of-travel gripper drive into the
        // travel before checking it: a target outside the envelope is refused as given.
        self.limits.require_position(target)?;
        let aperture = aperture_from_drive(target[6]);
        self.require_aperture(aperture)?;
        let mut proposal = [0.0f32; 7];
        for i in 0..6 {
            proposal[i] = narrow(target[i]);
        }
        proposal[6] = narrow(drive_from_aperture(aperture));
        self.limits.require_position(&widen(&proposal))?;
        if (0..7).any(|i| {
            (f64::from(proposal[i]) - f64::from(measured[i])).abs() > self.limits.maximum_step[i]
        }) {
            return Err(PiperError::StepExceeded);
        }
        // Recheck what the wire will carry, not only the float proposal.
        let mut wire_target = [0.0f64; 7];
        let millideg = self.limits.wire_joints(&proposal[..6])?;
        for i in 0..6 {
            wire_target[i] = millideg_to_rad(millideg[i]);
        }
        let wire_aperture = meters_to_micron(aperture).map_err(|_| PiperError::Unrepresentable)?;
        wire_target[6] = drive_from_aperture(f64::from(wire_aperture) / MICRON_PER_METER);
        self.limits.require_position(&wire_target)?;
        if (0..7)
            .any(|i| (wire_target[i] - f64::from(measured[i])).abs() > self.limits.maximum_step[i])
        {
            return Err(PiperError::QuantizedStepExceeded);
        }
        let now = self.clock.now();
        // A repeat of the measured pose (bit for bit, as the recorder compared) is exempt.
        let repeats_measured = proposal
            .iter()
            .zip(&measured)
            .all(|(a, b)| a.to_bits() == b.to_bits());
        if self.last_write.is_some_and(|last| {
            now.saturating_duration_since(last).as_secs_f64() < self.limits.period_s()
        }) && !repeats_measured
        {
            return Err(PiperError::Cadence);
        }
        // Exactly the integers checked above go on the wire.
        self.dispatch_wire(millideg, wire_aperture, self.limits.speed_pct)?;
        self.last_write = Some(now);
        Ok(proposal)
    }

    /// Latch command rejection, request gripper and arm disable (both, whatever fails), then
    /// await fresh disabled feedback from all seven drivers (`guarded.py:874-904`).
    ///
    /// # Errors
    ///
    /// [`PiperError::DisableRequestsFailed`] when a request could not be written;
    /// [`PiperError::DisableUnconfirmed`] if the enable request was never acknowledged
    /// or the drivers did not report disabled in time. The arm's physical state is
    /// then unknown and the caller needs the independent stop.
    pub fn disable(&mut self) -> Result<(), PiperError> {
        self.active = false;
        self.recovery_ready = false;
        let mut failures = Vec::new();
        if let Err(error) = self.port.send(&wire::gripper_ctrl(
            0,
            self.limits.gripper_effort,
            GripperCode::Disable,
        )) {
            failures.push(error.to_string());
        }
        if let Err(error) = self.port.send(&wire::disable_all()) {
            failures.push(error.to_string());
        }
        if !failures.is_empty() {
            return Err(PiperError::DisableRequestsFailed(failures));
        }
        let started = self.clock.now();
        let since = self.mark()?;
        // The mark discarded the age of queued traffic, which can span an entire
        // command interval. Only post-request broadcasts can confirm a stop.
        loop {
            self.port.sleep(POLL);
            if self.elapsed_s(started) >= self.limits.startup_timeout_s {
                return Err(PiperError::DisableUnconfirmed);
            }
            // As the recorder: a missing or stale frame refuses; the joint drivers' and the
            // gripper's frames must have arrived after the requests and report disabled.
            let frames = self.snapshot()?;
            let fresh = MOTOR_FEEDBACK
                .iter()
                .chain(&[GRIPPER_FEEDBACK])
                .all(|id| frames.after(*id, since));
            if fresh && !Self::any_enabled(&frames) {
                // Without acknowledgement there is no proof these frames
                // follow the enable transition. Further stops still send both
                // disable requests but cannot erase that uncertainty.
                if self.acquisition == Acquisition::Pending {
                    return Err(PiperError::DisableUnconfirmed);
                }
                self.acquisition = Acquisition::Released;
                return Ok(());
            }
        }
    }
}
