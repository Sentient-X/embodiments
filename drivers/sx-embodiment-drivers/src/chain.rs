//! The bound actuator chain: command in joint coordinates, stop with proof.

use std::sync::Arc;
use std::sync::atomic::AtomicBool;
use std::time::{Duration, Instant};

use thiserror::Error;

use crate::axes::Axes;
use crate::binding::BoundAxis;

/// The strongest evidence a command's own bus traffic established; never physical effect.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Evidence {
    /// Frames were written; the bus answers nothing.
    DispatchAttempted,
    /// The bus answered this command: every actuator that answered reported itself enabled;
    /// one whose answer missed the command's deadline is `NaN` in [`Receipt::observed`] and
    /// missing in [`ActuatorChain::command_readings`].
    BusObservedComplete,
}

/// What one command established, held inline ([`Axes`]) so a tick allocates nothing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Receipt<F: Copy + Default> {
    pub evidence: Evidence,
    /// The joint coordinates the actuators reported in their answers, in native state order;
    /// empty when the bus answers nothing.
    pub observed: Axes<f64>,
    /// Each actuator's own answer, in its bus's terms, in native state order; empty when the
    /// bus answers nothing.
    pub feedback: Axes<F>,
}

/// The joint range a chain commands on one axis: the declared bounds intersected with what
/// the driver's configuration lets the actuator reach.
///
/// The range limits motion, not state. A joint may rest outside it (left there by hand, or
/// against a stop that reads past the limit); each step may then hold it or move it toward the
/// range, never further out: the step's interval is [`CommandRange::reaching`] where the joint
/// is now, and it shrinks as the joint comes in.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CommandRange {
    pub lower: f64,
    pub upper: f64,
}

impl CommandRange {
    #[must_use]
    pub fn admits(&self, joint: f64) -> bool {
        joint.is_finite() && (self.lower..=self.upper).contains(&joint)
    }

    /// This range widened by `by` at both ends.
    #[must_use]
    pub const fn slack(self, by: f64) -> Self {
        Self {
            lower: self.lower - by,
            upper: self.upper + by,
        }
    }

    /// The one admissible-target rule: where a command may put this axis, given `at`, where
    /// it was last observed. Inside the range, or no further out than the joint already is
    /// ([`CommandRange::reaching`]), plus [`READ_NOISE_RAD`] for the reading moving between the
    /// observation a command was planned on and the one it is checked against. With no finite
    /// observation, the range itself. Every chain checks each command against it
    /// ([`check_reach`]); the [`crate::Governor`] commands only inside it, holding each axis to
    /// the interval it had when it took the joint up so a joint pushed further out is not
    /// followed, and brings a target outside in to the edge rather than refusing it.
    #[must_use]
    pub fn admissible(self, at: Option<f64>) -> Self {
        match at {
            Some(at) if at.is_finite() => self.reaching(at).slack(READ_NOISE_RAD),
            _ => self,
        }
    }

    /// This range widened to include `at`, where the joint is now:
    /// `[min(lower, at), max(upper, at)]`. A position that is not finite widens nothing.
    #[must_use]
    pub const fn reaching(self, at: f64) -> Self {
        if !at.is_finite() {
            return self;
        }
        Self {
            lower: self.lower.min(at),
            upper: self.upper.max(at),
        }
    }
}

/// How far a fresh reading may move between the observation a command was planned on and the
/// one it is checked against: read noise alone (a Damiao position step is 0.38 mrad). Without it
/// a joint held where it rests outside its range is refused for a 10 µrad inward wobble.
pub const READ_NOISE_RAD: f64 = 2e-3;

/// Refuse a vector of the wrong width, or a value outside its axis's admissible interval
/// ([`CommandRange::admissible`]) from `at`, one observed position per axis, or the plain
/// ranges when the chain observes none.
///
/// # Errors
///
/// Returns the width mismatch or the first value outside its interval or not finite.
pub fn check_reach(
    axes: &[BoundAxis],
    ranges: &[CommandRange],
    at: Option<&[f64]>,
    joints: &[f64],
) -> Result<(), TargetError> {
    if axes.len() != joints.len() {
        return Err(TargetError::Width {
            expected: axes.len(),
            actual: joints.len(),
        });
    }
    let at = at.filter(|at| at.len() == joints.len());
    for (index, ((axis, range), joint)) in axes.iter().zip(ranges).zip(joints).enumerate() {
        if !range.admissible(at.map(|at| at[index])).admits(*joint) {
            return Err(TargetError::OutOfBounds {
                joint: axis.joint.clone(),
                value: *joint,
            });
        }
    }
    Ok(())
}

/// What a stop's answers proved, actuator by actuator, by bus address.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct StopReport {
    /// Actuators with no answer proving them stopped.
    pub unproven: Vec<u16>,
    /// (bus address, vendor fault code) reported while stopping.
    pub faults: Vec<(u16, u8)>,
    /// Actuators counted as stopped on a weaker proof: they answered the disable frame with no
    /// fault, but their firmware does not report whether it is enabled, so the disabled state
    /// itself was not observed. A caller that needs an observed disabled state (to release a
    /// brake, to let a person near) must not treat these as equal to it.
    pub unobserved: Vec<u16>,
    /// Actuators on a bus the body could not open: a disable was sent where its bridge is held,
    /// with no answer awaited, and none proves them stopped or in any state. They are outside
    /// what this stop drives and proves; a caller must treat them as unknown, never as stopped.
    pub unreached: Vec<u16>,
    /// Actuators left holding their joint under torque ([`crate::Rest::Hold`]), proven by an
    /// answer to the hold with no fault: stopped (no motion), not released. Every other
    /// actuator that is not unproven was released. An actuator sent its hold that did not
    /// answer in time is named here too: it keeps being sent its hold, and the caller releases
    /// it only once it stays silent past its bound (one missed answer never drops a joint).
    /// Keyed by port and bus address: an address is unique only on its own bus.
    pub held: Vec<Motor>,
}

/// One actuator by its bus's port and its address on that bus.
#[derive(Clone, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct Motor {
    pub port: String,
    pub bus_id: u16,
}

impl Motor {
    /// The actuator `axis` binds.
    #[must_use]
    pub fn of(axis: &BoundAxis) -> Self {
        Self {
            port: axis.port.clone(),
            bus_id: axis.binding.bus_id,
        }
    }
}

impl StopReport {
    /// This report with `other`'s, for a body stopped chain by chain.
    pub fn absorb(&mut self, other: Self) {
        self.unproven.extend(other.unproven);
        self.faults.extend(other.faults);
        self.unobserved.extend(other.unobserved);
        self.unreached.extend(other.unreached);
        self.held.extend(other.held);
    }

    /// Whether `axis`'s actuator is held.
    #[must_use]
    pub fn holds(&self, axis: &BoundAxis) -> bool {
        self.held
            .iter()
            .any(|motor| motor.port == axis.port && motor.bus_id == axis.binding.bus_id)
    }

    #[must_use]
    pub fn is_proven(&self) -> bool {
        self.unproven.is_empty()
    }

    /// The proven stop, or this report back when any actuator is unproven.
    ///
    /// # Errors
    ///
    /// Returns the report itself when the stop is unproven.
    pub fn prove(self) -> Result<ProvenStop, Self> {
        if self.is_proven() {
            Ok(ProvenStop {
                faults: self.faults,
                unobserved: self.unobserved,
                unreached: self.unreached,
                held: self.held,
            })
        } else {
            Err(self)
        }
    }
}

/// Every actuator of the chain answered that it stopped. Only [`StopReport::prove`] makes one.
#[derive(Debug, Eq, PartialEq)]
#[must_use]
pub struct ProvenStop {
    faults: Vec<(u16, u8)>,
    unobserved: Vec<u16>,
    unreached: Vec<u16>,
    held: Vec<Motor>,
}

impl ProvenStop {
    /// Fault codes reported while stopping; a stop can be proven and still carry faults.
    #[must_use]
    pub fn faults(&self) -> &[(u16, u8)] {
        &self.faults
    }

    /// Actuators proven only by answering the disable, their enable state unobservable
    /// ([`StopReport::unobserved`]).
    #[must_use]
    pub fn unobserved(&self) -> &[u16] {
        &self.unobserved
    }

    /// Actuators on a bus the body could not open, whose state nothing proves
    /// ([`StopReport::unreached`]).
    #[must_use]
    pub fn unreached(&self) -> &[u16] {
        &self.unreached
    }

    /// Actuators left holding their joint under torque ([`StopReport::held`]).
    #[must_use]
    pub fn held(&self) -> &[Motor] {
        &self.held
    }

    /// Whether every actuator was observed disabled, not merely answering the disable, none
    /// is held under torque, and no actuator of the body is out of reach.
    #[must_use]
    pub fn observed_disabled(&self) -> bool {
        self.unobserved.is_empty() && self.unreached.is_empty() && self.held.is_empty()
    }
}

/// Why one axis has no fresh reading in a poll.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum MissingReason {
    /// The actuator sent no answer within the poll.
    Timeout,
    /// An answer arrived incomplete or failing its checks.
    Corrupt,
    /// The actuator did not answer this poll; the newest answer the chain holds for it predates
    /// the poll, so it is never reported as fresh.
    Stale,
    /// The link could not carry the request or the answer.
    Unavailable,
    /// Commissioning put the actuator out of service: no frame ever addresses it.
    OutOfService,
}

/// One axis's part of a read: what the actuator answered to this poll, if anything.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum AxisReading {
    /// The joint coordinate from an answer the chain received after the poll began (older
    /// answers are drained or cleared first), and when it received it. On a bus that cannot
    /// pair an answer with its request (CAN), a late answer to the previous poll arriving after
    /// that drain also counts: it is at most one poll interval old.
    Fresh { position: f64, received: Instant },
    /// No usable answer to this poll.
    Missing(MissingReason),
    /// The actuator answered, reporting a vendor fault code (or a state contradicting what
    /// the chain holds it in); its position is not vouched for.
    Faulted(u8),
}

/// No reading: what an axis holds before its first answer.
impl Default for AxisReading {
    fn default() -> Self {
        Self::Missing(MissingReason::Unavailable)
    }
}

impl AxisReading {
    /// The position, when the reading is fresh.
    #[must_use]
    pub const fn position(&self) -> Option<f64> {
        match self {
            Self::Fresh { position, .. } => Some(*position),
            Self::Missing(_) | Self::Faulted(_) => None,
        }
    }

    #[must_use]
    pub const fn is_fresh(&self) -> bool {
        matches!(self, Self::Fresh { .. })
    }
}

/// Every position of a read, in native state order, only when every axis is fresh.
#[must_use]
pub fn fresh_positions(readings: &[AxisReading]) -> Option<Vec<f64>> {
    readings.iter().map(AxisReading::position).collect()
}

/// A command vector the chain refuses before any frame is built.
#[derive(Debug, Error, PartialEq)]
pub enum TargetError {
    #[error("expected {expected} values in native state order, got {actual}")]
    Width { expected: usize, actual: usize },
    #[error(
        "joint {joint} target {value} is outside where it may be commanded (its range, widened to where it is now) or not finite"
    )]
    OutOfBounds { joint: String, value: f64 },
}

/// Refuse a vector of the wrong width or with a value outside its axis's bounds.
///
/// # Errors
///
/// Returns the width mismatch or the first value out of bounds.
pub fn check_targets(axes: &[BoundAxis], joints: &[f64]) -> Result<(), TargetError> {
    if axes.len() != joints.len() {
        return Err(TargetError::Width {
            expected: axes.len(),
            actual: joints.len(),
        });
    }
    match axes
        .iter()
        .zip(joints)
        .find(|(axis, target)| !axis.admits(**target))
    {
        Some((refused, target)) => Err(TargetError::OutOfBounds {
            joint: refused.joint.clone(),
            value: *target,
        }),
        None => Ok(()),
    }
}

/// What a refused or failed chain operation means to the one driving it.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ChainFailure {
    /// Refused before any frame changed what an actuator holds.
    Refused,
    /// An actuator did not answer in time.
    Timeout,
    /// The link itself could not carry the exchange.
    Unavailable,
    /// The bus answered something that contradicts the command, or failed mid-command.
    Fault,
}

/// What a command adds to one axis' position target, at the joint: the planned velocity
/// (unit/s) and the model's feed-forward torque (N·m, N for a prismatic joint), both in joint
/// coordinates. An actuator that takes only a position target ignores it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Feedforward {
    pub velocity: f64,
    pub torque: f64,
    /// Of `torque`, the part that holds the joint against gravity at its pose (N·m): what a
    /// chain may still send where the rest of the feed-forward would push the joint past its
    /// range, and what a stop's brake keeps holding. 0 where the caller models none.
    pub gravity: f64,
}

/// One joint guided by hand instead of its position spring.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CompliantCommand {
    /// Gravity support (N·m) and viscous damping (N·m·s/rad), in joint coordinates.
    Torque {
        /// Support retained while braking; do not include motion feedforward.
        torque: f64,
        damping: f64,
    },
    /// Hand guidance with independently bounded support. Apply `Feedforward::torque`
    /// while guiding, but retain only `Feedforward::gravity` when braking.
    Guided { damping: f64 },
    /// Powered soft limit. Feedforward carries gravity plus only inward spring effort.
    /// The target must be the observed side's boundary of this joint-coordinate interval.
    SoftLimit { range: CommandRange, damping: f64 },
    /// Torque disabled, with fresh encoders still observed. Only supported grippers
    /// may use this; it must never silently release a gravity-supported arm.
    Released,
}

/// A compliant request is refused before writing, or a bus failed while applying it.
#[derive(Debug, Error)]
pub enum CompliantError<E> {
    #[error("compliant command needs {expected} entries per vector")]
    Width { expected: usize },
    #[error("axis {axis} does not support compliant control")]
    Unsupported { axis: usize },
    #[error("axis {axis} has invalid or unbounded compliant control")]
    Invalid { axis: usize },
    #[error(transparent)]
    Driver(E),
}

impl<E> CompliantError<E> {
    /// Preserve refusal details while adapting the underlying driver's error.
    pub fn map_driver<F>(self, map: impl FnOnce(E) -> F) -> CompliantError<F> {
        match self {
            Self::Width { expected } => CompliantError::Width { expected },
            Self::Unsupported { axis } => CompliantError::Unsupported { axis },
            Self::Invalid { axis } => CompliantError::Invalid { axis },
            Self::Driver(error) => CompliantError::Driver(map(error)),
        }
    }
}

/// Validate the widths and finite values common to every compliant implementation.
/// Unsupported axes and physical bounds remain the owning driver's responsibility.
///
/// # Errors
/// A wrong vector width, non-finite position/feedforward or nonpositive damping.
pub fn check_compliant<E>(
    width: usize,
    joints: &[f64],
    feedforward: &[Feedforward],
    compliant: &[Option<CompliantCommand>],
) -> Result<(), CompliantError<E>> {
    if joints.len() != width || feedforward.len() != width || compliant.len() != width {
        return Err(CompliantError::Width { expected: width });
    }
    for index in 0..width {
        let ff = feedforward[index];
        if !joints[index].is_finite()
            || !ff.velocity.is_finite()
            || !ff.torque.is_finite()
            || !ff.gravity.is_finite()
            || matches!(compliant[index], Some(CompliantCommand::Torque { torque, damping })
                if !torque.is_finite() || !damping.is_finite() || damping <= 0.0)
            || matches!(compliant[index], Some(CompliantCommand::Guided { damping })
                if !damping.is_finite() || damping <= 0.0 || ff.velocity != 0.0)
            || matches!(compliant[index], Some(CompliantCommand::SoftLimit { range, damping })
                if !range.lower.is_finite() || !range.upper.is_finite() || range.lower >= range.upper
                    || !damping.is_finite() || damping <= 0.0 || ff.velocity != 0.0)
        {
            return Err(CompliantError::Invalid { axis: index });
        }
    }
    Ok(())
}

/// How much [`Feedforward`] one axis accepts, at the joint. `None` switches that part off: the
/// actuator is sent zero, as before feed-forward existed. A vendor chain clamps a value to its
/// bound, then to what the actuator itself accepts.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FeedforwardLimit {
    /// The largest planned speed sent, unit/s; the governor's speed cap is the natural bound.
    pub velocity: Option<f64>,
    /// The largest feed-forward torque sent, N·m.
    pub torque: Option<f64>,
}

/// How fast, and how hard, an axis's own controller can be made to follow
/// ([`ActuatorChain::tracking_ceilings`]), in the joint's units per second and per second².
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrackingCeiling {
    pub speed: f64,
    /// `None` where the controller bounds no acceleration (no inertia is known).
    pub acceleration: Option<f64>,
    /// How long the controller takes to answer a change of acceleration, seconds: a PD's
    /// `sqrt(J / kp)`, the reciprocal of its natural frequency; `None` where it is not known.
    /// The jerk every motion is held to ([`crate::jerk`]).
    pub rise_s: Option<f64>,
}

impl TrackingCeiling {
    /// A servo's own limit at its shaft (`speed` rad/s, `acceleration` rad/s²: what its speed
    /// registers hold it to), in the joint's units through `joint_per_shaft_radian`
    /// ([`crate::lerobot::joint_per_shaft_radian`]). A position servo moves its joint no faster
    /// than this, whatever the governor plans, so the governor plans no faster either.
    #[must_use]
    pub fn of_shaft(speed: f64, acceleration: f64, joint_per_shaft_radian: f64) -> Self {
        Self {
            speed: speed * joint_per_shaft_radian,
            acceleration: Some(acceleration * joint_per_shaft_radian),
            rise_s: None,
        }
    }
}

/// A chain's error, classified once by the crate that knows its vendor's failure modes.
pub trait ChainError: std::error::Error + Send + Sync + 'static {
    fn failure(&self) -> ChainFailure;

    /// The (bus address, vendor fault code) each motor reported in this error, when it carries
    /// any: a fault the hardware itself reported, which a caller keeps across a restart, as
    /// against a link's silence or a software check. Empty by default.
    fn motor_faults(&self) -> Vec<(u16, u8)> {
        Vec::new()
    }
}

/// A motor's two temperatures, as its answer reports them, in degrees Celsius.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct MotorTemperature {
    pub mos_celsius: u8,
    pub rotor_celsius: u8,
}

impl MotorTemperature {
    /// The hotter of the two.
    #[must_use]
    pub fn hottest(self) -> u8 {
        self.mos_celsius.max(self.rotor_celsius)
    }
}

/// What one actuator's answer to a command reports beyond its position, read the same way
/// for every bus: the registry declares, per bus, which of these its answer carries
/// (`ActuatorBus::command_answer`), and each driver's [`ActuatorChain::Feedback`] reports
/// exactly that. A caller reads motion and temperature from here, never from a vendor type.
pub trait Reports {
    /// The motor's `(velocity, torque)` in its own coordinates (rad/s, N·m at the motor), when
    /// its answer measures them and it answered.
    fn motion(&self) -> Option<(f64, f64)>;
    /// The motor's bus id and temperatures, when its answer reports them and it answered.
    fn temperature(&self) -> Option<(u16, MotorTemperature)>;
    /// The signed share of its stall drive the motor gave (about -1 to 1, positive toward
    /// increasing ticks; a Feetech `Present_Load` reads up to 1.023), when its answer measures drive rather than torque: a serial servo's
    /// `Present_Load` duty or `Present Current`. A drive share is reported, never weighed: it
    /// is not a torque (a duty scales with supply and reads gravity less gear friction), so
    /// nothing releases, weighs or rests a joint on it until a bench measurement says how it
    /// maps to torque on that model.
    fn drive_share(&self) -> Option<f64> {
        None
    }
}

/// An answer that reports nothing beyond position: the serial servos', whose command
/// exchange returns no status.
impl Reports for () {
    fn motion(&self) -> Option<(f64, f64)> {
        None
    }

    fn temperature(&self) -> Option<(u16, MotorTemperature)> {
        None
    }
}

/// What one serial servo (Feetech, Dynamixel) measured beyond its position in a hold read
/// ([`ActuatorChain::keep_holding`]): one register read per servo. Its command answers report
/// nothing (the SYNC WRITE has no answer, as the registry declares), so a command's feedback
/// stays empty.
///
/// A servo reports its velocity, its [`Reports::drive_share`] and its temperature, and never a
/// torque ([`Reports::motion`] is `None`): its load register is a share of drive, which reads a
/// held joint's gravity less its gear's static friction and scales with supply, so a single
/// full-scale reading or a low one says nothing certain about what the joint carries. A caller
/// that would release a joint at peak torque, or count it as resting on a support, therefore
/// still sees it unweighed, as before this read existed.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ServoAnswer {
    pub bus_id: u16,
    /// Whether the chain's last proven stop left this servo holding under torque.
    pub held: bool,
    /// What the servo answered, or `None` when it was silent, answered corrupt or with error
    /// flags: an unanswered servo is never read as zero load.
    pub reading: Option<ServoReading>,
}

/// One servo's answered hold read, in its shaft's coordinates (the actuator's, positive toward
/// increasing encoder ticks).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ServoReading {
    /// rad/s at the shaft.
    pub velocity: f64,
    /// The signed share of its stall drive, about -1 to 1 ([`Reports::drive_share`]).
    pub drive_share: f64,
    /// The servo's one temperature sensor, °C.
    pub celsius: u8,
}

impl Reports for ServoAnswer {
    /// Never measured: a servo's load register is a drive share, not a torque.
    fn motion(&self) -> Option<(f64, f64)> {
        None
    }

    fn temperature(&self) -> Option<(u16, MotorTemperature)> {
        self.reading.map(|reading| {
            (
                self.bus_id,
                MotorTemperature {
                    mos_celsius: reading.celsius,
                    rotor_celsius: reading.celsius,
                },
            )
        })
    }

    fn drive_share(&self) -> Option<f64> {
        self.reading
            .map(|reading| reading.drive_share)
            .filter(|share| share.is_finite())
    }
}

/// A chain of bound actuators, in the embodiment's native state order.
pub trait ActuatorChain {
    type Error: ChainError;
    /// One actuator's answer as the bus reports it; what it measures beyond position is read
    /// through [`Reports`].
    type Feedback: Copy + Default + std::fmt::Debug + PartialEq + Reports;

    /// The bound axes, in native state order: index `i` of every vector is `axes()[i]`.
    fn axes(&self) -> &[BoundAxis];

    /// The joint range each axis is commanded within, in native state order; always inside
    /// the axis's declared bounds.
    fn commandable(&self) -> &[CommandRange];

    /// Drive every axis toward `joints`, in joint coordinates, enabling the chain first if a
    /// stop left it disabled.
    ///
    /// # Errors
    ///
    /// Refuses a vector outside the commandable ranges, each widened to where its axis is now
    /// ([`CommandRange::reaching`]), before any frame is sent; reports the
    /// link's failure or an actuator whose answer contradicts the command.
    fn command(&mut self, joints: &[f64]) -> Result<Receipt<Self::Feedback>, Self::Error>;

    /// [`ActuatorChain::command`] with each axis' planned velocity and feed-forward torque,
    /// one per axis in native state order, bounded by
    /// [`ActuatorChain::set_feedforward_limits`]. A chain whose actuators take only a position
    /// target sends the positions alone.
    ///
    /// # Errors
    ///
    /// As [`ActuatorChain::command`]; a vendor chain also refuses, before any frame, a list of
    /// another length or a non-finite entry.
    fn command_with(
        &mut self,
        joints: &[f64],
        feedforward: &[Feedforward],
    ) -> Result<Receipt<Self::Feedback>, Self::Error> {
        let _ = feedforward;
        self.command(joints)
    }

    /// Check a mixed position/compliant request without writing or enabling motors.
    /// `Some` selects torque/damping or a torque-released gripper; `None` retains
    /// ordinary position control and feedforward. Unsupported drivers refuse.
    ///
    /// # Errors
    /// Invalid widths/values or an unsupported compliant axis.
    fn validate_compliant(
        &self,
        joints: &[f64],
        feedforward: &[Feedforward],
        compliant: &[Option<CompliantCommand>],
    ) -> Result<(), CompliantError<Self::Error>> {
        check_compliant(self.axes().len(), joints, feedforward, compliant)?;
        if let Some(axis) = compliant.iter().position(Option::is_some) {
            return Err(CompliantError::Unsupported { axis });
        }
        Ok(())
    }

    /// Apply a mixed request after validating every axis before any write.
    /// The caller supplies observed-state freshness, velocity and workspace guards;
    /// compliant control has no position-target tracking or spring stopping proof.
    ///
    /// # Errors
    /// A preflight refusal or an underlying bus failure.
    fn command_compliant(
        &mut self,
        joints: &[f64],
        feedforward: &[Feedforward],
        compliant: &[Option<CompliantCommand>],
    ) -> Result<Receipt<Self::Feedback>, CompliantError<Self::Error>> {
        self.validate_compliant(joints, feedforward, compliant)?;
        self.command_with(joints, feedforward)
            .map_err(CompliantError::Driver)
    }

    /// Bound, or switch off, each axis' feed-forward, in native state order. Every part is off
    /// until this bounds it. A chain whose actuators take only a position target accepts any
    /// bounds and sends none.
    ///
    /// # Errors
    ///
    /// A vendor chain refuses a list of another length and a bound that is not finite and
    /// non-negative, keeping the bounds in force.
    fn set_feedforward_limits(&mut self, limits: &[FeedforwardLimit]) -> Result<(), Self::Error> {
        let _ = limits;
        Ok(())
    }

    /// Enable no actuator while `stop` is set: it is read before each one a command would
    /// enable, so a Stop set from any thread ends an enable at the actuator it is on, never
    /// after the whole group. The command then fails as one that failed part way
    /// ([`ChainFailure::Fault`]), and the caller stops the chain, which disables those already
    /// enabled. Setting it stops nothing by itself: a chain that is enabled is commanded as
    /// before, for the caller to stop. It is kept until another is given; a chain that replaces
    /// this one, or is composed of its parts again, is given its own.
    ///
    /// Required of every chain: one that kept no `stop` would finish its enable past a Stop.
    fn heed_stop(&mut self, stop: Arc<AtomicBool>);

    /// Poll measured joint coordinates without enabling an actuator or changing its target:
    /// one [`AxisReading`] per axis, always `axes().len()` of them in native state order, an
    /// axis that did not answer this poll freshly reported as missing or faulted rather than
    /// dropped. A read never fails as a whole; a link that is down reads every axis
    /// [`MissingReason::Unavailable`].
    fn read_positions(&mut self) -> Axes<AxisReading>;

    /// Each axis's reading from the last command's own observation, in native state order:
    /// what the bus answered while the body moved, so a caller can keep it beside the command.
    /// `None` when the chain observes nothing with its commands, or no command has answered
    /// since open or the last stop. A value in [`Receipt::observed`] that is NaN is an axis
    /// here that is not [`AxisReading::Fresh`].
    fn command_readings(&self) -> Option<Axes<AxisReading>> {
        None
    }

    /// Disable every actuator, whatever an earlier one answered, and report what the answers
    /// prove. The chain stays disabled until the next command. Every axis released: what a
    /// deliberate Park ends with once its arrival is measured, and what [`Self::stop_holding`]
    /// is with every axis [`crate::Rest::Release`].
    fn stop(&mut self) -> StopReport;

    /// Stop, leaving each axis as `rests` says (one per axis, in native state order): brake a
    /// moving body as [`Self::stop`] does, then release every [`crate::Rest::Release`] axis and
    /// keep every [`crate::Rest::Hold`] axis under torque at where it stopped, with zero
    /// planned velocity and its gravity torque (bounded as a command's feed-forward is), named
    /// in [`StopReport::held`] once an answer proves it. An actuator that was not under torque
    /// at the stop (a body nothing drove since open, one a stop already released) is released:
    /// it already rests wherever gravity left it. Commands are refused as after any stop until
    /// the next command re-enables the chain. A hold is kept only while the caller re-sends it
    /// ([`Self::keep_holding`]): a motor with a communication watchdog drops it otherwise.
    ///
    /// A chain whose actuators cannot hold at a stop releases every axis: its report names
    /// none held, and the caller says so.
    fn stop_holding(&mut self, rests: &[crate::Rest]) -> StopReport {
        let _ = rests;
        self.stop()
    }

    /// Re-send every held axis's hold, as its last stop established it, and read the body: one
    /// exchange a caller repeats every control tick while the body is held. The receipt
    /// observes every axis that answered (`NaN` where none did) and carries each actuator's
    /// answer (temperature, torque) through [`Reports`]; [`Self::command_readings`] then reads
    /// each axis as fresh, missing or faulted, so the caller releases a held joint whose motor
    /// faults or stays silent. Nothing moves: every target is where its joint stopped.
    ///
    /// # Errors
    ///
    /// The link failed; the holds may not have been sent.
    fn keep_holding(&mut self) -> Result<Receipt<Self::Feedback>, Self::Error> {
        Ok(Receipt {
            evidence: Evidence::DispatchAttempted,
            observed: Axes::new(),
            feedback: Axes::new(),
        })
    }

    /// The longest [`ActuatorChain::stop`] can take, whatever the actuators answer.
    fn stop_budget(&self) -> Duration;

    /// The joint coordinates every actuator last reported, in native state order, or `None`
    /// when the bus answers nothing or an actuator has not answered. A chain that observes
    /// reports them from open and from each stop, so a caller can start from where the body
    /// rests before it commands anything.
    fn last_observed(&self) -> Option<Axes<f64>> {
        None
    }

    /// The axes (indices in native state order) commissioning marked unavailable: kept in the
    /// vector as data, read as [`MissingReason::OutOfService`], observed as `NaN`, and never
    /// commanded ([`crate::Masked`]). Fixed once the chain is open.
    fn unavailable(&self) -> Vec<usize> {
        Vec::new()
    }

    /// Each out-of-service actuator its read-only observer sent a disable, by bus id, in
    /// order, since open ([`Observe::sent_disables`]): the only write one ever gets.
    fn read_only_disables(&self) -> Vec<u16> {
        Vec::new()
    }

    /// The axes (indices in native state order) commissioning's rails put over their model's
    /// supported supply, each with what it is held to: a [`crate::Governor`] applies them.
    /// Fixed once the chain is open.
    fn derated(&self) -> Vec<crate::rail::AxisDerate> {
        Vec::new()
    }

    /// The axes whose own controller follows no faster, or no harder, than a ceiling without
    /// lagging or coasting past what the governor's tracking bound allows, each with that
    /// ceiling: a [`crate::Governor`] holds each axis to it. A vendor chain derives it from its
    /// controller's gains and the inertia its axis moves; a chain with none limits nothing.
    fn tracking_ceilings(&self) -> Vec<(usize, crate::chain::TrackingCeiling)> {
        Vec::new()
    }

    /// Release faults a chain latched from a proven stop. The caller's policy decides when; a
    /// chain that latches nothing has nothing to release.
    /// How many single exchanges the chain tried once more, since it opened, after an answer
    /// came back corrupt or not at all: line noise shows here before it ever stops the body.
    /// Each chain's command times on its bus since it opened, one per chain a composition
    /// drives one after another; empty for a single chain, which nothing composes.
    fn bus_timing(&self) -> Vec<crate::BusTiming> {
        Vec::new()
    }

    fn retried(&self) -> u64 {
        0
    }

    fn clear_faults(&mut self) {}
}

/// Bound actuators that are only read, never commanded: the read half of an
/// [`ActuatorChain`], for a recorder or monitor running beside a body nothing drives. A type
/// implementing only this cannot enable, configure or move an actuator, by construction; each
/// vendor crate's observer also speaks through a port that refuses any request but a read.
pub trait Observe {
    /// The bound axes, in native state order, exactly as the chain opened on the same buses
    /// lists them.
    fn axes(&self) -> &[BoundAxis];

    /// One [`AxisReading`] per axis in native state order, in joint coordinates through each
    /// axis's drive map and unit calibration, as [`ActuatorChain::read_positions`] reports them.
    /// An axis that did not answer is missing or faulted in its place, never dropped.
    fn read_positions(&mut self) -> Axes<AxisReading>;

    /// Each actuator this observer sent a disable, by bus id, in order, since it opened: an
    /// out-of-service motor's observer beside a chain does ([`crate::Masked::reading`]); one
    /// that writes nothing never does.
    fn sent_disables(&self) -> Vec<u16> {
        Vec::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::binding::{ActuatorBinding, ActuatorBus, ActuatorModel};

    #[test]
    fn only_a_fully_answered_stop_is_proven() {
        let report = StopReport {
            faults: vec![(3, 0xA)],
            ..StopReport::default()
        };
        let proven = report.prove().expect("every actuator answered");
        assert_eq!(proven.faults(), &[(3, 0xA)]);
        assert!(proven.observed_disabled());
        let report = StopReport {
            unobserved: vec![4],
            ..StopReport::default()
        };
        let proven = report.prove().expect("answered, state unobservable");
        assert_eq!(proven.unobserved(), &[4]);
        // An actuator out of the body's reach is never observed disabled.
        let proven = StopReport {
            unreached: vec![5],
            ..StopReport::default()
        }
        .prove()
        .expect("nothing it drives is unproven");
        assert_eq!(proven.unreached(), &[5]);
        assert!(!proven.observed_disabled());
        assert!(!proven.observed_disabled());
        let report = StopReport {
            unproven: vec![2],
            ..StopReport::default()
        };
        assert_eq!(report.clone().prove(), Err(report));
    }

    #[test]
    fn a_range_reaches_where_the_joint_is_and_no_further() {
        let range = CommandRange {
            lower: -1.0,
            upper: 1.0,
        };
        assert_eq!(range.reaching(0.5), range);
        assert_eq!(
            range.reaching(-2.5),
            CommandRange {
                lower: -2.5,
                upper: 1.0
            }
        );
        assert_eq!(
            range.reaching(3.0),
            CommandRange {
                lower: -1.0,
                upper: 3.0
            }
        );
        assert_eq!(range.reaching(f64::NAN), range);
    }

    #[test]
    fn targets_are_checked_against_width_and_bounds() {
        let axes = [BoundAxis {
            joint: "joint1".into(),
            port: "can".into(),
            lower: -1.0,
            upper: 1.0,
            binding: ActuatorBinding {
                model: ActuatorModel::new("model"),
                bus: ActuatorBus::new("bus"),
                bus_id: 1,
                sign: 1,
                reduction: 1.0,
            },
            zero: crate::binding::UNCALIBRATED_ZERO,
            direction: crate::binding::UNCALIBRATED_DIRECTION,
            home: None,
            gripper: false,
            motion: crate::binding::AxisMotion {
                speed: 1.0,
                acceleration: 10.0,
                inertia: 0.0,
            },
        }];
        assert_eq!(check_targets(&axes, &[0.5]), Ok(()));
        assert_eq!(
            check_targets(&axes, &[]),
            Err(TargetError::Width {
                expected: 1,
                actual: 0
            })
        );
        for bad in [1.5, f64::NAN] {
            assert!(matches!(
                check_targets(&axes, &[bad]),
                Err(TargetError::OutOfBounds { .. })
            ));
        }
    }

    #[test]
    fn reach_allows_read_noise_past_where_the_joint_is_and_no_more() {
        let axes = [BoundAxis {
            joint: "joint1".into(),
            port: "can".into(),
            lower: -1.0,
            upper: 1.0,
            binding: ActuatorBinding {
                model: ActuatorModel::new("model"),
                bus: ActuatorBus::new("bus"),
                bus_id: 1,
                sign: 1,
                reduction: 1.0,
            },
            zero: crate::binding::UNCALIBRATED_ZERO,
            direction: crate::binding::UNCALIBRATED_DIRECTION,
            home: None,
            gripper: false,
            motion: crate::binding::AxisMotion {
                speed: 1.0,
                acceleration: 10.0,
                inertia: 0.0,
            },
        }];
        let ranges = [CommandRange {
            lower: -0.9,
            upper: 0.9,
        }];
        let at = [1.2];
        let reach = |joint: f64| check_reach(&axes, &ranges, Some(&at), &[joint]);
        assert_eq!(reach(1.2 + 0.5 * READ_NOISE_RAD), Ok(()));
        assert!(reach(1.2 + 2.0 * READ_NOISE_RAD).is_err());
        // Without an observation, the plain range.
        assert!(check_reach(&axes, &ranges, None, &[0.9 + 0.5 * READ_NOISE_RAD]).is_err());
        // The one rule, as the chain and the governor read it.
        let admissible = ranges[0].admissible(Some(1.2));
        assert!(admissible.admits(1.1) && admissible.admits(1.2 + 0.5 * READ_NOISE_RAD));
        assert!(!admissible.admits(1.2 + 2.0 * READ_NOISE_RAD));
        assert_eq!(ranges[0].admissible(None), ranges[0]);
        assert_eq!(ranges[0].admissible(Some(f64::NAN)), ranges[0]);
        // A position stated outright is held to the declared bounds.
        assert!(crate::masked::check_available(&axes, &[], &[1.1]).is_err());
    }
}
