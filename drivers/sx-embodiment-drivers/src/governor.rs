//! A speed and tracking-error bound around any actuator chain.
//!
//! A chain drives each axis to whatever target it is given, as fast as its gains pull. The
//! [`Governor`] stands in front of it as the same [`ActuatorChain`], and owns two bounds per axis
//! ([`AxisLimits`]). [`AxisLimits::rated`] gives them from what the hardware can do, the one
//! source every motion path's limits come from: the joint's [`crate::AxisMotion`] (its
//! actuator's rated speed, and the acceleration its torque leaves over the arm it carries,
//! rendered from the registry), times the share of it a session runs at, and a tracking bound
//! that grows with that speed ([`AxisLimits::rated`]):
//!
//! - **Speed.** Each command moves every axis from the position last sent toward its target by
//!   at most `max_speed` times the time since the last accepted command, that time capped at
//!   [`MAX_STEP_INTERVAL`] so a caller that stalls earns no larger step. The speed each axis
//!   was stepped at is sent with it as its planned velocity (`command_with`), so a motor whose
//!   law damps toward a planned velocity (Damiao's MIT `kd (v_des - v)`) follows the step
//!   instead of braking against it: with `v_des = 0` the elbow lags `kd / kp` seconds of travel,
//!   0.58 rad at its rated 3.77 rad/s (`tools/sim_speed_ceiling.py`). The first command after the chain was opened,
//!   stopped or failed starts from where the body rests: a position given with
//!   [`Governor::start_at`], else the chain's own [`ActuatorChain::last_observed`]. With
//!   neither, the command is refused.
//! - **Acceleration.** With `max_acceleration`, the commanded speed changes by at most that
//!   times the step's time, and never exceeds the speed from which the axis can still brake to
//!   its target at that rate: it ramps up, cruises and brakes instead of jumping to `max_speed`
//!   (an abrupt brake regenerates a spike onto the supply). The speed is held on the governor in
//!   a fixed [`Axes`], so the bound allocates nothing per tick; it restarts from rest at the
//!   first command after open, a stop or a failure.
//! - **Derate.** Each axis the chain reports derated ([`ActuatorChain::derated`]: commissioning
//!   measured its rail over its model's supported supply, [`crate::rail`]) is held to the
//!   tighter of its limits and the derate's: a lower speed, an acceleration cap, and
//!   feed-forward torque at most a share of its model's peak, whatever is asked or set by
//!   [`ActuatorChain::set_feedforward_limits`]. The derate is data on the chain, so it lifts
//!   when the body is next opened on a rail in range.
//! - **Range is a limit on motion, not on state.** Each step is held inside an interval per
//!   axis: when the governor takes the body up (after open, a stop or a failure), the chain's
//!   commandable range widened to where the joint is ([`CommandRange::reaching`]):
//!   `[min(lower, now), max(upper, now)]`, `now` being the chain's latest observation
//!   ([`ActuatorChain::last_observed`]) or the position a command starts from; after that it
//!   only narrows, to the range widened to where the joint is now, as the joint comes in. A
//!   joint resting outside its range can hold or move toward it at `max_speed`, never further
//!   out, and one pushed further out (an arm sagging, a hand) is not followed: the command stays
//!   at the interval's edge and the tracking check catches a joint that does not come back. The
//!   chains check every command against the same rule ([`CommandRange::admissible`], plus read
//!   noise). A finite target outside the interval is not refused: it is brought in to the edge
//!   ([`Governor::brought_in`] says which axis), so a caller that read the joint a moment before
//!   the chain did (a joint drifting out while idle) is not stopped for it. Nothing is refused
//!   or latched for where a joint rests.
//! - **Fail closed.** Every receipt must observe every axis: a short or empty observation stops
//!   the chain and latches [`GovernorError::Unobserved`], so a chain that observes nothing
//!   cannot be governed. A chain error other than a refusal (the chain may have applied part
//!   of the command) stops the chain and latches [`GovernorError::Faulted`]; a refusal, which
//!   changed nothing, is returned as it is.
//! - **A silent axis holds; silence is data, never a fault.** An axis the receipt observes as
//!   `NaN` (its actuator's answer missed the command's deadline: [`AxisReading::Missing`] in
//!   [`ActuatorChain::command_readings`]) is not tracked that tick, and every later command
//!   holds it at the position last sent, at rest (its target is not followed, it is never
//!   stepped), until a receipt observes it again; then it is stepped and tracked as before. The
//!   hold frame keeps its torque on: a motor left without frames would trip its own watchdog
//!   and drop the joint (Damiao arms have no brakes). Nothing is latched for silence (owner,
//!   2026-11-03: one missed reading ended 15 sessions and safe-stopped the whole body); a bus
//!   that stays silent is the chain's to close, and a motor reporting a fault is the caller's
//!   to stop. A late answer is usually the host, not the motor: an overloaded macOS scheduler
//!   parks a thread for tens of milliseconds (run CSVs of 2026-10-26 show 50 Hz ticks up to
//!   98 ms apart at load 30–100).
//! - **Unavailable axes** ([`ActuatorChain::unavailable`], marked by commissioning) keep their
//!   place in every vector but are neither stepped nor tracked: their targets reach no
//!   actuator, and their observations are `NaN`.
//! - **Tracking error.** When a command's receipt carries observed positions, each should lie
//!   within `max_tracking_error` of what was just sent. One that does not is pulled back: the
//!   next command steps that axis from where it was observed, at rest, so it pushes no torque
//!   into whatever stopped it ([`Governor::pulled_back`] says which, for the caller's warning).
//!   The same axis straying again within [`TRACKING_REPEAT`] is stuck or broken: that stops the
//!   chain and latches [`GovernorError::Tracking`], and every later command is refused until
//!   [`ActuatorChain::clear_faults`].
//! - **A gripper's finger stalls, it never faults.** A finger ([`BoundAxis::gripper`], a part
//!   the registry declares a gripper) observed past its tracking bound *short of its command*,
//!   on the way to its target, has closed on something or is blocked: the gripper's stall rule
//!   (`sx_embodiment_ik::teleop::STALL`), never a fault (11-05: a finger closed on its other
//!   finger latched the Spark's whole body). It is held, not pulled back: every command keeps
//!   it pressing [`GRIP_PRESS_SHARE`] of its range past where it stands (never more than its
//!   at-rest `max_tracking_error`), in the joint's own unit, so a grip keeps its hold without
//!   driving a position servo deep into its torque limit ([`Governor::stalls`]); nothing stops
//!   or latches, and once the target asks it back within that press it follows again. A
//!   finger that gives way *backwards* from where it stalled, or strays past its command
//!   away from its target (a pull, a slipping horn, a wrong sign), is no grip: it is judged
//!   by the tracking rule above and latches on a repeat. A finger whose motor reports a fault
//!   code is the caller's to stop, as any motor's is.
//!
//! The governor bounds what the station asks; it is not a substitute for the motors' own
//! protections.

use std::sync::Arc;
use std::sync::atomic::AtomicBool;
use std::time::{Duration, Instant};

use thiserror::Error;

use crate::axes::Axes;
use crate::binding::BoundAxis;
use crate::chain::{
    ActuatorChain, AxisReading, ChainError, ChainFailure, CommandRange, Feedforward,
    FeedforwardLimit, Receipt, StopReport, TargetError,
};
use crate::masked::check_available;
use crate::rail::AxisDerate;

/// The longest time one command's speed bound counts: one control period at 50 Hz.
pub const MAX_STEP_INTERVAL: Duration = Duration::from_millis(20);

/// The share of a gripper finger's declared range (`upper - lower`, in its own unit, radians or
/// metres) a stalled finger is held pressing past where it stands: enough to keep a grip, far
/// less than the tracking bound, which drives a position servo to its torque limit and,
/// sustained, into its overload protection. Not yet measured as a force on a real finger.
pub const GRIP_PRESS_SHARE: f64 = 0.05;

/// How soon one axis straying past its tracking bound again latches a fault. A first stray is
/// pulled back (a bump, a lag on a fast move, a hand pushing the arm); a joint that strays again
/// within 2 s of being pulled back to where it stands is stuck or broken, not lagging, and
/// pulling it back again and again would only hide that.
pub const TRACKING_REPEAT: Duration = Duration::from_secs(2);
/// A joint resting outside its range that comes no closer to it by this much (rad, a few
/// encoder counts above read noise) within [`OUTSIDE_STALL`] cannot come in.
pub const OUTSIDE_PROGRESS: f64 = 0.005;
/// How far past its range (rad) a joint must be observed to count as outside it: a few
/// encoder counts and more than a servo's sag or deadband at the edge, which is not a stuck
/// joint (a joint 3 mrad past the edge it holds must never be given up on).
pub const OUTSIDE_TOLERANCE: f64 = 0.01;
/// How long a joint outside its range may make no progress toward it before the governor stops
/// pushing it in and holds it where it is.
pub const OUTSIDE_STALL: Duration = Duration::from_secs(2);

/// The farthest a joint may lie from the position just sent while it is not moving: what PD
/// alone leaves a heavy joint short of its target against gravity its model lacks (the static
/// upper body's left elbow, 2026-10-26). `sx_embodiments.calibrate.motion.SETTLED_TRACKING_RAD`.
pub const SETTLED_TRACKING: f64 = 0.2;

/// How many [`MAX_STEP_INTERVAL`]s of travel at the speed an axis is moving the tracking bound
/// allows on top of its `max_tracking_error`: the step just sent leads the joint by one, the
/// motor's own loop lags it by about another, and one more covers a late answer.
/// `sx_embodiments.calibrate.motion.TRACKING_PERIODS`.
pub const TRACKING_PERIODS: f64 = 3.0;

/// How long a speed an axis was stepped at keeps widening its tracking bound after the step
/// slows: the time the motor's loop takes to close the lag it built up (about `kd / kp`, 0.15 s
/// on the static upper body's elbow). Each tick the remembered speed decays by
/// `exp(-dt / TRACKING_MEMORY)` unless the step is faster, so the bound is the at-rest one again
/// a few tenths of a second after the axis stops, and a blocked joint creeping slowly is
/// stopped at it.
pub const TRACKING_MEMORY: Duration = Duration::from_millis(100);

/// One axis's bounds, in the joint's own unit (rad or m) and per second.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AxisLimits {
    /// The fastest a command moves the axis, unit/s.
    pub max_speed: f64,
    /// The farthest an observed position may lie from the position just sent while the axis
    /// is at rest, unit; the governor widens it by the speed the axis is moving at
    /// ([`TRACKING_PERIODS`], [`TRACKING_MEMORY`]).
    pub max_tracking_error: f64,
    /// The fastest the commanded speed changes, unit/s², or `None` for no bound.
    pub max_acceleration: Option<f64>,
    /// The shortest time the commanded acceleration takes to rise from zero to
    /// `max_acceleration`, seconds: the follower's own response time, `sqrt(J / kp)` from its
    /// gains ([`crate::chain::TrackingCeiling::rise_s`]); `None` where no follower is known.
    /// Its jerk bound is [`AxisLimits::max_jerk`] ([`crate::jerk`]).
    pub acceleration_rise_s: Option<f64>,
}

impl AxisLimits {
    /// What the hardware can do for `axis` (its [`crate::AxisMotion`]), at `share` of it: the
    /// speed and acceleration scaled by `share`, and a tracking bound of [`SETTLED_TRACKING`] at
    /// rest, which the governor widens by [`TRACKING_PERIODS`] steps of travel at the speed the
    /// axis is actually stepped at (so a slow or blocked joint is held to 0.2 rad). A share
    /// is the person's runtime choice (a first run on a robot ramps 0.25, 0.5, 1); the hardware's
    /// own figures change only in the registry.
    ///
    /// # Errors
    ///
    /// [`LimitsError::Share`] for a share outside `(0, 1]`.
    pub fn rated(axis: &BoundAxis, share: f64) -> Result<Self, LimitsError> {
        if !(share.is_finite() && share > 0.0 && share <= 1.0) {
            return Err(LimitsError::Share(share));
        }
        Ok(Self {
            max_speed: axis.motion.speed * share,
            max_tracking_error: SETTLED_TRACKING,
            max_acceleration: Some(axis.motion.acceleration * share),
            acceleration_rise_s: None,
        })
    }

    /// The fastest the commanded acceleration changes, unit/s³: the acceleration cap over the
    /// rise time; `None` where either is unknown ([`crate::jerk`]).
    #[must_use]
    pub fn max_jerk(&self) -> Option<f64> {
        let rise = self
            .acceleration_rise_s
            .filter(|r| r.is_finite() && *r > 0.0)?;
        self.max_acceleration.map(|a| a / rise)
    }

    /// [`AxisLimits::rated`] for every one of `axes`, in their order.
    ///
    /// # Errors
    ///
    /// As [`AxisLimits::rated`].
    pub fn rated_all(axes: &[BoundAxis], share: f64) -> Result<Vec<Self>, LimitsError> {
        axes.iter().map(|axis| Self::rated(axis, share)).collect()
    }
}

/// The time the governor measures steps by.
pub trait Clock {
    fn now(&self) -> Instant;
}

/// The host's monotonic clock.
#[derive(Clone, Copy, Debug, Default)]
pub struct MonotonicClock;

impl Clock for MonotonicClock {
    fn now(&self) -> Instant {
        Instant::now()
    }
}

/// Limits the governor refuses to construct or apply.
#[derive(Debug, Error, PartialEq)]
pub enum LimitsError {
    #[error("expected limits for {expected} axes, got {actual}")]
    Width { expected: usize, actual: usize },
    #[error(
        "joint {0} needs a finite, positive speed and tracking-error bound, and acceleration bound where given"
    )]
    NotPositive(String),
    /// A run's chosen over-rail derate whose speed or acceleration is not finite and positive:
    /// taken as asked it would lift the derate (NaN) or stall or crash the step.
    #[error("a chosen derate needs a finite, positive speed and acceleration")]
    Derate,
    /// A share of the hardware's speed outside `(0, 1]`.
    #[error("the share of the hardware's speed must be above 0 and at most 1, not {0}")]
    Share(f64),
    /// The chain refused the governor's velocity bounds.
    #[error("the chain refused its planned-velocity bounds: {0}")]
    Feedforward(String),
    #[error("a speed cap must be finite and positive, not {0}")]
    SpeedCap(f64),
    #[error(
        "reset the motion profile with start_at or a proven stop before changing its speed cap"
    )]
    ActiveProfile,
}

/// A command the governor refused, or a fault it stopped the chain for.
#[derive(Debug, Error)]
pub enum GovernorError<E> {
    /// The chain refused the command before any frame changed what an actuator holds.
    #[error(transparent)]
    Chain(E),
    /// The chain failed mid-command, so something may have been applied: it was stopped and
    /// the fault is latched.
    #[error("{error}; the chain was stopped and the fault is latched")]
    Faulted { error: E, stop: Box<StopReport> },
    #[error(transparent)]
    Target(#[from] TargetError),
    #[error("no start position: the chain observes none and none was given")]
    NoStart,
    #[error(
        "joint {joint} was sent {commanded} but observed at {observed}, more than {limit} away; the chain was stopped and the fault is latched"
    )]
    Tracking {
        joint: String,
        commanded: f64,
        observed: f64,
        limit: f64,
        stop: Box<StopReport>,
    },
    #[error(
        "the receipt observed {found} of {expected} axes, so tracking could not be checked; the chain was stopped and the fault is latched"
    )]
    Unobserved {
        expected: usize,
        found: usize,
        stop: Box<StopReport>,
    },
    #[error("a fault is latched; recover the body and clear it before commanding")]
    Latched,
}

impl<E: ChainError> ChainError for GovernorError<E> {
    fn failure(&self) -> ChainFailure {
        match self {
            Self::Chain(error) | Self::Faulted { error, .. } => error.failure(),
            Self::Target(_) | Self::NoStart | Self::Latched => ChainFailure::Refused,
            Self::Tracking { .. } | Self::Unobserved { .. } => ChainFailure::Fault,
        }
    }

    /// The codes the chain's error carried, and those its motors reported at the stop a fault
    /// made.
    fn motor_faults(&self) -> Vec<(u16, u8)> {
        match self {
            Self::Chain(error) => error.motor_faults(),
            Self::Faulted { error, stop } => {
                let mut faults = error.motor_faults();
                faults.extend(stop.faults.iter().copied());
                faults
            }
            Self::Tracking { stop, .. } | Self::Unobserved { stop, .. } => stop.faults.clone(),
            Self::Target(_) | Self::NoStart | Self::Latched => Vec::new(),
        }
    }
}

/// An axis observed outside its range: since when it last came closer, how far out it was then,
/// and whether the governor gave up pushing it in.
#[derive(Clone, Copy, Debug)]
struct Outside {
    since: Instant,
    out: f64,
    given_up: bool,
    /// Once given up on: the deepest the caller's target has asked it in since (how far past
    /// the edge it rests outside of; negative inside). Only a target deeper still approaches it
    /// again.
    asked: Option<f64>,
}

/// How many times one joint given up on outside its range is approached again, each on a
/// deeper request: bounded, so a joint that truly cannot come in (a stop, a wrong range) is
/// not pushed again and again.
pub const MAX_REAPPROACHES: u8 = 3;

/// The position last sent, the speed it was stepped at, and when.
#[derive(Clone, Copy)]
struct Held {
    position: Axes<f64>,
    velocity: Axes<f64>,
    at: Option<Instant>,
    /// Per axis, the interval steps may go to: the range widened to where the joint was when
    /// the governor took it up, narrowed as it comes in, never widened again. A joint pushed
    /// further out (a sagging arm, a hand) is not followed out: the command stays at the edge
    /// it had, and the tracking check catches a joint that does not come back.
    lower: Axes<f64>,
    upper: Axes<f64>,
}

/// A chain whose commands are slewed and whose tracking is checked; see the module docs.
pub struct Governor<C, K = MonotonicClock> {
    chain: C,
    limits: Vec<AxisLimits>,
    /// Constructor speeds after validated tracking/rail limits; temporary caps cannot lift them.
    original_speeds: Vec<f64>,
    /// The complete bounds most recently accepted by the underlying chain.
    feedforward_limits: Vec<FeedforwardLimit>,
    clock: K,
    held: Option<Held>,
    start: Option<Axes<f64>>,
    latched: bool,
    /// The chain's unavailable axes, neither stepped nor tracked.
    unavailable: Vec<usize>,
    /// Per axis, the recent speed its tracking bound is widened by ([`TRACKING_MEMORY`]); zero
    /// whenever the governor takes the body up.
    recent: Vec<f64>,
    /// Per available axis, whether the last receipt did not observe it: held where it was last
    /// sent until one does.
    silent: Vec<bool>,
    /// Per axis, when it last strayed past its tracking bound and was pulled back.
    tripped: Vec<Option<Instant>>,
    /// Per axis, whether it is a gripper's finger ([`BoundAxis::gripper`]): it stalls, never
    /// faults.
    gripper: Vec<bool>,
    /// Per finger stalled on something: where it was last observed standing. Every command
    /// holds it within its press of there.
    stall: Vec<Option<f64>>,
    /// Per axis, how far past where a stalled finger stands it is held pressing
    /// ([`GRIP_PRESS_SHARE`] of its range, at most its at-rest tracking bound).
    press: Vec<f64>,
    /// The first axis the last command pulled back to where it was observed.
    pulled_back: Option<usize>,
    /// Per axis, how many times it was approached again outside its range since the chain
    /// was last stopped or cleared: kept apart from the outside record, which a joint reading
    /// near its edge clears and recreates, so the cap holds (refute of the re-approach).
    reapproached: Vec<u8>,
    /// The chain's derated axes, already applied to `limits` and `torque_caps`.
    derated: Vec<AxisDerate>,
    /// The largest feed-forward torque each axis is sent, N·m, where a derate bounds it.
    torque_caps: Vec<Option<f64>>,
    /// Where the chain observed the body when the governor was built over it; on the heap,
    /// read once at the end, so the governor a control future holds stays small.
    opened_at: Option<Vec<f64>>,
    /// The first axis whose last target lay outside where it may go, and was brought in.
    brought_in: Option<usize>,
    /// Per axis observed outside its range: since when it last came closer, how far out it was
    /// then, and whether it was given up on (held where it rests, not pushed against its stop).
    outside: Vec<Option<Outside>>,
    /// When the last receipt was noted: a pause in commands is not time to make progress in.
    noted: Option<Instant>,
    /// Each axis's interval (`Held::lower`), kept across a refused command, which re-seeds the
    /// position from the chain but must not widen the interval; cleared only where the governor
    /// takes the joint up anew (open, a stop, a fault, `clear_faults`, `start_at`).
    interval: Option<(Axes<f64>, Axes<f64>)>,
    /// Per axis, the gravity torque its last command carried: what a fault's stop holds it
    /// with.
    gravity: Vec<f64>,
}

impl<C: ActuatorChain> Governor<C> {
    /// Govern `chain` with one [`AxisLimits`] per axis, in native state order.
    ///
    /// # Errors
    ///
    /// Refuses limits of the wrong width, and a bound that is not finite and positive. Each
    /// axis the chain reports derated is held to the tighter of its limits and the derate's.
    pub fn new(chain: C, limits: Vec<AxisLimits>) -> Result<Self, LimitsError> {
        Self::with_clock(chain, limits, MonotonicClock)
    }

    /// [`Governor::new`], each derated axis held to `derate`'s speed and acceleration instead
    /// of the rail's automatic ones ([`crate::rail::OVER_RAIL`]) when given: a person's
    /// declared decision for this run (the owner's 0.6 rad/s for the J8009P on the 54 V
    /// battery, 2026-10-26). The derate's feed-forward torque share is kept.
    ///
    /// # Errors
    ///
    /// As [`Governor::new`].
    pub fn with_derate(
        chain: C,
        limits: Vec<AxisLimits>,
        derate: Option<crate::rail::DerateLimits>,
    ) -> Result<Self, LimitsError> {
        Self::governed(chain, limits, MonotonicClock, derate)
    }
}

impl<C: ActuatorChain, K: Clock> Governor<C, K> {
    /// [`Governor::new`], measuring time by `clock`.
    ///
    /// # Errors
    ///
    /// As [`Governor::new`].
    pub fn with_clock(chain: C, limits: Vec<AxisLimits>, clock: K) -> Result<Self, LimitsError> {
        Self::governed(chain, limits, clock, None)
    }

    #[allow(clippy::too_many_lines)] // One construction: limits checked against the axes, derates applied, velocity planned.
    fn governed(
        chain: C,
        limits: Vec<AxisLimits>,
        clock: K,
        derate: Option<crate::rail::DerateLimits>,
    ) -> Result<Self, LimitsError> {
        let axes = chain.axes();
        if limits.len() != axes.len() {
            return Err(LimitsError::Width {
                expected: axes.len(),
                actual: limits.len(),
            });
        }
        let positive = |value: f64| value.is_finite() && value > 0.0;
        let chain_unavailable = chain.unavailable();
        let width = axes.len();
        let gripper: Vec<bool> = axes.iter().map(|axis| axis.gripper).collect();
        if let Some((axis, _)) = axes.iter().zip(&limits).find(|(_, limit)| {
            !(positive(limit.max_speed)
                && positive(limit.max_tracking_error)
                && limit.max_acceleration.is_none_or(positive))
        }) {
            return Err(LimitsError::NotPositive(axis.joint.clone()));
        }
        if derate.is_some_and(|d| !(positive(d.max_speed) && positive(d.max_acceleration))) {
            return Err(LimitsError::Derate);
        }
        let opened_at = chain
            .last_observed()
            .filter(|observed| observed.len() == width)
            .map(|observed| observed.to_vec());
        let mut limits = limits;
        hold_to_ceilings(&mut limits, chain.tracking_ceilings());
        let press: Vec<f64> = axes
            .iter()
            .zip(&limits)
            .map(|(axis, limit)| {
                (GRIP_PRESS_SHARE * (axis.upper - axis.lower)).min(limit.max_tracking_error)
            })
            .collect();
        let mut torque_caps = vec![None; limits.len()];
        let mut derated = chain.derated();
        if let Some(chosen) = derate {
            for axis in &mut derated {
                axis.limits.max_speed = chosen.max_speed;
                axis.limits.max_acceleration = chosen.max_acceleration;
            }
        }
        for derate in &derated {
            let (Some(limit), Some(bound)) = (limits.get_mut(derate.axis), axes.get(derate.axis))
            else {
                continue;
            };
            limit.max_speed = limit.max_speed.min(derate.limits.max_speed);
            limit.max_acceleration = Some(
                limit
                    .max_acceleration
                    .map_or(derate.limits.max_acceleration, |own| {
                        own.min(derate.limits.max_acceleration)
                    }),
            );
            torque_caps[derate.axis] =
                Some(derate.limits.torque_share * bound.binding.model.rating().peak_torque_nm);
        }
        // Each derate says what its axis is held to in force: the tighter of the derate and
        // the governor's own limit, so a derate never reports a speed the axis cannot reach.
        for derate in &mut derated {
            if let Some(limit) = limits.get(derate.axis) {
                derate.limits.max_speed = limit.max_speed;
                derate.limits.max_acceleration = limit
                    .max_acceleration
                    .unwrap_or(derate.limits.max_acceleration);
            }
        }
        let mut chain = chain;
        // The planned velocity is the governor's own step speed, bounded by each axis's cap;
        // feed-forward torque stays off until the caller bounds it.
        let velocity: Vec<FeedforwardLimit> = limits
            .iter()
            .map(|limit| FeedforwardLimit {
                velocity: Some(limit.max_speed),
                torque: None,
            })
            .collect();
        chain
            .set_feedforward_limits(&velocity)
            .map_err(|error| LimitsError::Feedforward(error.to_string()))?;
        let original_speeds = limits.iter().map(|limit| limit.max_speed).collect();
        Ok(Self {
            chain,
            limits,
            original_speeds,
            feedforward_limits: velocity,
            clock,
            held: None,
            start: None,
            latched: false,
            unavailable: chain_unavailable,
            recent: vec![0.0; width],
            silent: vec![false; width],
            tripped: vec![None; width],
            gripper,
            stall: vec![None; width],
            press,
            pulled_back: None,
            reapproached: vec![0; width],
            derated,
            torque_caps,
            opened_at,
            brought_in: None,
            outside: vec![None; width],
            noted: None,
            interval: None,
            gravity: vec![0.0; width],
        })
    }

    /// Where the body rests, as the operator states it: the next command after open, a stop or
    /// a failure starts from it, ahead of the chain's own observation. It is how a chain that
    /// observes nothing is started.
    ///
    /// # Errors
    ///
    /// Refuses a vector of the wrong width or outside the declared bounds.
    pub fn start_at(&mut self, joints: &[f64]) -> Result<(), TargetError> {
        check_available(self.chain.axes(), &self.unavailable, joints)?;
        self.start = Some(Axes::from_slice(joints));
        self.held = None;
        self.interval = None;
        self.outside.fill(None);
        self.noted = None;
        Ok(())
    }

    /// Set a temporary phase speed cap, or restore the constructor's validated speeds.
    /// Tracking ceilings, rail derates, acceleration, jerk, tracking and torque bounds are
    /// retained. The caller must first establish a stationary transition and reset the motion
    /// profile with [`Governor::start_at`] or a stop. This setter sends no motion command and
    /// never clears a latched fault.
    ///
    /// # Errors
    /// Invalid cap, an active motion profile, or the chain refusing new feed-forward bounds.
    /// A refused change leaves the governor's limits and cached accepted bounds unchanged.
    pub fn set_speed_cap(&mut self, cap: Option<f64>) -> Result<(), LimitsError> {
        if let Some(cap) = cap
            && !(cap.is_finite() && cap > 0.0)
        {
            return Err(LimitsError::SpeedCap(cap));
        }
        if self.held.is_some() {
            return Err(LimitsError::ActiveProfile);
        }
        let capped_speed = |original: f64| cap.map_or(original, |cap| original.min(cap));
        let bounded: Vec<_> = self
            .original_speeds
            .iter()
            .zip(&self.feedforward_limits)
            .map(|(original, accepted)| FeedforwardLimit {
                velocity: Some(capped_speed(*original)),
                torque: accepted.torque,
            })
            .collect();
        self.chain
            .set_feedforward_limits(&bounded)
            .map_err(|error| LimitsError::Feedforward(error.to_string()))?;
        for (limit, original) in self.limits.iter_mut().zip(&self.original_speeds) {
            limit.max_speed = capped_speed(*original);
        }
        self.feedforward_limits = bounded;
        for derate in &mut self.derated {
            if let Some(limit) = self.limits.get(derate.axis) {
                derate.limits.max_speed = limit.max_speed;
            }
        }
        Ok(())
    }

    /// What the last accepted command sent the chain, each axis slewed toward its target:
    /// `None` since open, a stop or a failure.
    #[must_use]
    pub fn sent(&self) -> Option<&[f64]> {
        self.held
            .as_ref()
            .filter(|held| held.at.is_some())
            .map(|held| &*held.position)
    }

    /// Each axis's limits in force: the ones given, tightened by any derate.
    #[must_use]
    pub fn limits(&self) -> &[AxisLimits] {
        &self.limits
    }

    /// Where the chain observed the body when this governor was built over it: the rest an
    /// [`crate::AtEnd::Start`] returns to. `None` for a chain that observed none.
    #[must_use]
    pub fn opened_at(&self) -> Option<&[f64]> {
        self.opened_at.as_deref()
    }

    /// The first axis whose last command's target lay outside where that axis may go and was
    /// brought in to the edge instead ([`CommandRange::admissible`]); `None` when every target
    /// was taken as asked. A caller that should never ask past a range (a policy, a solver
    /// bounded by the same ranges) reports it.
    #[must_use]
    pub const fn brought_in(&self) -> Option<usize> {
        self.brought_in
    }

    /// The first axis the last command found past its tracking bound and pulled back: the next
    /// command steps it from where it was observed, at rest. `None` when every axis tracked. A
    /// second stray of it within [`TRACKING_REPEAT`] latches [`GovernorError::Tracking`]. A
    /// caller warns once per pull-back.
    #[must_use]
    pub const fn pulled_back(&self) -> Option<usize> {
        self.pulled_back
    }

    /// Each gripper finger stalled on something (closed on an object, or blocked): its index,
    /// where it stands, and how far past that the last command holds it pressing (signed, at
    /// most its press, [`GRIP_PRESS_SHARE`] of its range): the held force's measure. A caller reports each
    /// stall once; none of them stops or latches anything. Allocates nothing.
    pub fn stalls(&self) -> impl Iterator<Item = (usize, f64, f64)> + '_ {
        let sent = self.held.as_ref().map(|held| &held.position);
        self.stall
            .iter()
            .enumerate()
            .filter_map(move |(index, at)| {
                let at = (*at)?;
                let pressing = sent
                    .and_then(|sent| sent.get(index))
                    .map_or(0.0, |sent| sent - at);
                Some((index, at, pressing))
            })
    }

    /// The first axis resting outside its range that made no progress toward it for
    /// [`OUTSIDE_STALL`] (a servo too weak against gravity on its stop): it is held where it
    /// rests, no longer pushed in, until it is observed inside its range again or the governor
    /// takes the body up anew. A caller reports it.
    #[must_use]
    pub fn held_outside(&self) -> Option<usize> {
        self.outside
            .iter()
            .position(|outside| outside.is_some_and(|outside| outside.given_up))
    }

    /// Each axis observed outside its range: its index, how far out it was last seen (rad),
    /// whether it was given up on, and how many times it was approached again since the last
    /// stop. For the station's log of every give-up and re-approach; allocates nothing.
    pub fn outside_axes(&self) -> impl Iterator<Item = (usize, f64, bool, u8)> + '_ {
        self.outside
            .iter()
            .zip(&self.reapproached)
            .enumerate()
            .filter_map(|(index, (outside, again))| {
                outside.map(|outside| (index, outside.out, outside.given_up, *again))
            })
    }

    /// Whether a fault is latched: every command is refused until
    /// [`ActuatorChain::clear_faults`].
    #[must_use]
    pub const fn is_latched(&self) -> bool {
        self.latched
    }

    /// The clock steps are measured by.
    pub const fn clock(&self) -> &K {
        &self.clock
    }

    /// The governed chain.
    pub const fn chain(&self) -> &C {
        &self.chain
    }

    /// The governed chain, for what only it offers.
    pub const fn chain_mut(&mut self) -> &mut C {
        &mut self.chain
    }

    /// The governed chain, given up: everything this governor learned of it (where it rests,
    /// a latched fault, its derates) is dropped with it, so the chain is governed again only
    /// by a new governor, which takes it up from what it reads.
    pub fn into_chain(self) -> C {
        self.chain
    }

    /// Where the next command starts: the operator's start, else the chain's observation.
    fn seed(&mut self) -> Result<Held, GovernorError<C::Error>> {
        let width = self.chain.axes().len();
        self.recent.fill(0.0);
        // An axis the chain holds no number for is held where the body starts until a
        // receipt observes it.
        let observed = self.chain.last_observed();
        for (index, silent) in self.silent.iter_mut().enumerate() {
            *silent = !self.unavailable.contains(&index)
                && observed
                    .as_ref()
                    .is_some_and(|observed| observed.get(index).is_none_or(|at| !at.is_finite()));
        }
        let position = match self.start.take() {
            Some(start) => start,
            None => self
                .chain
                .last_observed()
                .filter(|observed| observed.len() == width)
                .ok_or(GovernorError::NoStart)?,
        };
        let (lower, upper): (Axes<f64>, Axes<f64>) = position
            .iter()
            .zip(self.chain.commandable())
            .enumerate()
            .map(|(index, (at, range))| {
                let reach = range.reaching(*at);
                match &self.interval {
                    Some((lower, upper)) => {
                        (reach.lower.max(lower[index]), reach.upper.min(upper[index]))
                    }
                    None => (reach.lower, reach.upper),
                }
            })
            .unzip();
        Ok(Held {
            velocity: Axes::filled(0.0, position.len()),
            position,
            at: None,
            lower,
            upper,
        })
    }

    /// Stop the chain and latch a fault, returning the error `make` builds from the stop.
    fn fault(
        &mut self,
        make: impl FnOnce(StopReport) -> GovernorError<C::Error>,
    ) -> GovernorError<C::Error> {
        self.latched = true;
        self.held = None;
        self.interval = None;
        self.outside.fill(None);
        self.noted = None;
        self.silent.fill(false);
        self.tripped.fill(None);
        self.stall.fill(None);
        // A fault stops the body where it is and holds it there: no joint is released here,
        // whatever it carries, since the governor knows no model of what would fall. The
        // caller's own stop releases those that would not ([`crate::rest`]); a joint whose
        // motor faulted answers its hold with the fault, for the caller to release.
        let rests: Axes<crate::Rest> = self
            .gravity
            .iter()
            .map(|gravity| crate::Rest::Hold { gravity: *gravity })
            .collect();
        let stop = self.chain.stop_holding(&rests);
        make(stop)
    }
}

/// Each axis no faster or harder than its own controller follows
/// ([`ActuatorChain::tracking_ceilings`]): the Damiao MIT gains' lag and coast, where its motor
/// could go faster still.
fn hold_to_ceilings(
    limits: &mut [AxisLimits],
    ceilings: Vec<(usize, crate::chain::TrackingCeiling)>,
) {
    let positive = |value: f64| value.is_finite() && value > 0.0;
    for (axis, ceiling) in ceilings {
        let Some(limit) = limits.get_mut(axis) else {
            continue;
        };
        if positive(ceiling.speed) {
            limit.max_speed = limit.max_speed.min(ceiling.speed);
        }
        if let Some(acceleration) = ceiling.acceleration.filter(|a| positive(*a)) {
            limit.max_acceleration = Some(
                limit
                    .max_acceleration
                    .map_or(acceleration, |own| own.min(acceleration)),
            );
        }
        if let Some(rise) = ceiling.rise_s.filter(|r| positive(*r)) {
            limit.acceleration_rise_s =
                Some(limit.acceleration_rise_s.map_or(rise, |own| own.max(rise)));
        }
    }
}

/// Whether `observed` lies within `limit` of `sent`; never for a NaN.
fn within(observed: f64, sent: f64, limit: f64) -> bool {
    (observed - sent).abs() <= limit
}

/// `value` moved toward `target` for `dt` seconds at most `limit.max_speed`, the speed changed
/// from `speed` by at most `limit.max_acceleration * dt` and never past the speed it can brake
/// to `target` from, held inside `reach`. Returns the position and the speed it was stepped at.
fn slew(
    value: f64,
    target: f64,
    speed: f64,
    limit: &AxisLimits,
    dt: f64,
    reach: CommandRange,
) -> (f64, f64) {
    // The target brought inside `reach` first, so the axis brakes onto the edge rather than
    // meeting it at speed; every step stays inside it too.
    let target = target.clamp(reach.lower, reach.upper);
    if dt <= 0.0 {
        return (value.clamp(reach.lower, reach.upper), speed);
    }
    let gap = target - value;
    let mut wanted = (gap / dt).clamp(-limit.max_speed, limit.max_speed);
    if let Some(acceleration) = limit.max_acceleration {
        let braking = (2.0 * acceleration * gap.abs()).sqrt();
        let change = acceleration * dt;
        wanted = wanted
            .clamp(-braking, braking)
            .clamp(speed - change, speed + change);
    }
    let next = (value + wanted * dt).clamp(reach.lower, reach.upper);
    (next, (next - value) / dt)
}

impl<C: ActuatorChain, K: Clock> Governor<C, K> {
    /// Each axis moved from `held` toward `joints` for `step` seconds within its limits, inside
    /// its interval (`Held::lower`) narrowed to its range widened to where it is now; an
    /// unavailable axis at any in-range value, at rest. Returns the positions, their speeds,
    /// the narrowed intervals and the first axis whose target lay outside its interval.
    #[allow(clippy::type_complexity)] // One step's four answers, used once.
    fn step(
        &self,
        held: &Held,
        joints: &[f64],
        step: f64,
    ) -> (Axes<f64>, Axes<f64>, (Axes<f64>, Axes<f64>), Option<usize>) {
        // Where each joint is now: the chain's latest observation, else the position last sent.
        let observed = self
            .chain
            .last_observed()
            .filter(|observed| observed.len() == held.position.len());
        let mut positions = Axes::new();
        let mut speeds = Axes::new();
        let (mut lowers, mut uppers) = (Axes::new(), Axes::new());
        let mut brought_in = None;
        for (index, ((value, target), (limit, range))) in held
            .position
            .iter()
            .zip(joints)
            .zip(self.limits.iter().zip(self.chain.commandable()))
            .enumerate()
        {
            if self.unavailable.contains(&index) {
                // Never reaches an actuator: any in-range value keeps the vector whole.
                let target = if target.is_finite() {
                    *target
                } else {
                    range.lower
                };
                positions.push(target.clamp(range.lower, range.upper));
                speeds.push(0.0);
                lowers.push(range.lower);
                uppers.push(range.upper);
                continue;
            }
            if self.silent[index] {
                // Silent: held at the position last sent, at rest, whatever it is asked.
                positions.push(*value);
                speeds.push(0.0);
                lowers.push(held.lower[index]);
                uppers.push(held.upper[index]);
                continue;
            }
            let at = observed
                .as_ref()
                .map(|observed| observed[index])
                .filter(|at| at.is_finite())
                .unwrap_or(*value);
            let speed = held.velocity.get(index).copied().unwrap_or(0.0);
            // Given up on: held where it rests, never pushed against its stop.
            let target = if self.outside[index].is_some_and(|outside| outside.given_up) {
                &at
            } else {
                target
            };
            let now = range.reaching(at);
            // Never empty: both contain the range itself.
            let reach = CommandRange {
                lower: held.lower[index].max(now.lower),
                upper: held.upper[index].min(now.upper),
            };
            if brought_in.is_none() && !reach.admits(*target) {
                brought_in = Some(index);
            }
            let (mut position, mut speed) = slew(*value, *target, speed, limit, step, reach);
            // A joint being brought in from outside its range is never commanded further in
            // than half its tracking bound from where it is: enough error to move it, never a
            // tracking fault for a joint slow to come. Only ever toward where it is, and always
            // inside this step's interval: a joint pushed further out is not followed out, and
            // the tracking check still catches it.
            if self.outside[index].is_some() {
                let lead = limit.max_tracking_error / 2.0;
                let brought = if at > range.upper {
                    position.max((at - lead).min(reach.upper))
                } else if at < range.lower {
                    position.min((at + lead).max(reach.lower))
                } else {
                    position
                };
                // Two commands at one instant move nothing further.
                if step > 0.0 {
                    if (brought - position).abs() > f64::EPSILON {
                        // The speed sent, held to the axis's bound so a later step's
                        // acceleration limit never starts from past it.
                        speed = ((brought - value) / step).clamp(-limit.max_speed, limit.max_speed);
                    }
                    position = brought;
                }
            }
            positions.push(position);
            speeds.push(speed);
            lowers.push(reach.lower);
            uppers.push(reach.upper);
        }
        (positions, speeds, (lowers, uppers), brought_in)
    }

    /// The feed-forward each axis is sent: as planned velocity, the speed the governor stepped
    /// it at (the velocity of the very positions it sends, whatever the caller planned), held
    /// to its speed; the caller's torque, held to its derate's cap; and none for an axis given
    /// up on outside its range, which rests on its stop with neither planned motion nor torque
    /// lifting it.
    fn held_feedforward(
        &self,
        stepped: &[f64],
        wanted: Option<&[Feedforward]>,
    ) -> Axes<Feedforward> {
        stepped
            .iter()
            .enumerate()
            .zip(self.limits.iter().zip(&self.torque_caps))
            .zip(&self.outside)
            .map(|(((index, speed), (limit, cap)), outside)| {
                if outside.is_some_and(|outside| outside.given_up) {
                    Feedforward::default()
                } else {
                    let torque = wanted.map_or(0.0, |wanted| wanted[index].torque);
                    let gravity = wanted.map_or(0.0, |wanted| wanted[index].gravity);
                    let held = |value: f64| cap.map_or(value, |cap| value.clamp(-cap, cap));
                    Feedforward {
                        // A joint being brought in from outside its range is led by position
                        // alone: a planned velocity would ramp against a joint that is not
                        // moving (a resting elbow on its gravity stop) and kick it in.
                        velocity: if outside.is_some() {
                            0.0
                        } else {
                            speed.clamp(-limit.max_speed, limit.max_speed)
                        },
                        torque: held(torque),
                        gravity: held(gravity),
                    }
                }
            })
            .collect()
    }

    /// Approach again a joint given up on outside its range once the caller asks it further in
    /// than any request since, by more than [`OUTSIDE_TOLERANCE`], at most [`MAX_REAPPROACHES`]
    /// times: a steady or jittering request never re-arms it.
    /// A joint that stalled at the edge (friction or a cable holding it against the small
    /// error the edge leaves; 10-28, the Spark's right forearm yaw stuck 0.021 rad out) is
    /// pushed with the error the operator's target gives, within the tracking bound, rather
    /// than held for the rest of the session. One that again makes no progress is given up on
    /// again after [`OUTSIDE_STALL`]; nothing is ever pushed further out.
    fn rearm_outside(&mut self, joints: &[f64], now: Instant) {
        let Some(observed) = self.chain.last_observed() else {
            return;
        };
        for (index, ((target, at), range)) in joints
            .iter()
            .zip(observed.iter())
            .zip(self.chain.commandable())
            .enumerate()
        {
            let Some(outside) = self.outside.get_mut(index).and_then(Option::as_mut) else {
                continue;
            };
            if !outside.given_up || !at.is_finite() {
                continue;
            }
            // How far past the edge it rests outside of the target lies (negative: inside).
            let past = |value: f64| {
                if *at > range.upper {
                    value - range.upper
                } else {
                    range.lower - value
                }
            };
            let asked = past(*target);
            match outside.asked {
                // The request it was given up on (or last approached again on): the anchor a
                // request must go deeper than, fixed, so an operator easing it in slowly
                // re-arms it once the request is OUTSIDE_TOLERANCE deeper, and jitter never does.
                None => outside.asked = Some(asked),
                Some(anchor)
                    if asked + OUTSIDE_TOLERANCE < anchor
                        && asked < past(*at)
                        && self.reapproached[index] < MAX_REAPPROACHES =>
                {
                    outside.given_up = false;
                    outside.since = now;
                    outside.asked = None;
                    self.reapproached[index] += 1;
                }
                Some(_) => {}
            }
        }
    }

    /// Note how far each available axis observed outside its range is from it, and give up on
    /// one that came no closer by [`OUTSIDE_PROGRESS`] within [`OUTSIDE_STALL`]; one observed
    /// inside is followed as usual again.
    fn note_outside(&mut self, observed: &[f64], now: Instant) {
        // After a pause in commands (longer than a step), every approach starts its wait anew:
        // nothing was asked of the joint meanwhile, so it had no chance to come in.
        let paused = self
            .noted
            .is_none_or(|noted| now.saturating_duration_since(noted) > MAX_STEP_INTERVAL);
        self.noted = Some(now);
        for (index, (at, range)) in observed.iter().zip(self.chain.commandable()).enumerate() {
            if self.unavailable.contains(&index) || !at.is_finite() {
                continue;
            }
            let out = (range.lower - at).max(at - range.upper);
            let slot = &mut self.outside[index];
            if out <= OUTSIDE_TOLERANCE {
                *slot = None;
                continue;
            }
            match slot {
                None => {
                    *slot = Some(Outside {
                        since: now,
                        out,
                        given_up: false,
                        asked: None,
                    });
                }
                Some(outside) if paused || out < outside.out - OUTSIDE_PROGRESS => {
                    outside.since = now;
                    outside.out = outside.out.min(out);
                }
                Some(outside) => {
                    if now.saturating_duration_since(outside.since) >= OUTSIDE_STALL {
                        outside.given_up = true;
                    }
                }
            }
        }
    }

    /// Refuse a vector of the wrong width, or a target that is not a number on an available
    /// axis. Any finite target is taken: each step moves toward it only as far as it is
    /// admissible ([`CommandRange::admissible`]), so one outside its axis's range is brought in
    /// to the nearest edge from where the joint is, never refused for where the joint has moved
    /// since the caller read it.
    fn check_finite(&self, joints: &[f64]) -> Result<(), TargetError> {
        let axes = self.chain.axes();
        if joints.len() != axes.len() {
            return Err(TargetError::Width {
                expected: axes.len(),
                actual: joints.len(),
            });
        }
        match axes
            .iter()
            .zip(joints)
            .enumerate()
            .find(|(index, (_, value))| !self.unavailable.contains(index) && !value.is_finite())
        {
            Some((_, (refused, value))) => Err(TargetError::OutOfBounds {
                joint: refused.joint.clone(),
                value: *value,
            }),
            None => Ok(()),
        }
    }

    /// Slew toward `joints` and command the chain, with `feedforward` when given.
    #[allow(clippy::too_many_lines)] // One command: send, then read each finger's stall and pull-back, top to bottom.
    fn drive(
        &mut self,
        joints: &[f64],
        feedforward: Option<&[Feedforward]>,
        dispatched: Option<&mut [f64]>,
    ) -> Result<Receipt<C::Feedback>, GovernorError<C::Error>> {
        self.pulled_back = None;
        if self.latched {
            return Err(GovernorError::Latched);
        }
        self.check_finite(joints)?;
        if let Some(trace) = dispatched.as_ref()
            && trace.len() != joints.len()
        {
            return Err(TargetError::Width {
                expected: joints.len(),
                actual: trace.len(),
            }
            .into());
        }
        if let Some(wanted) = feedforward
            && wanted.len() != joints.len()
        {
            return Err(TargetError::Width {
                expected: joints.len(),
                actual: wanted.len(),
            }
            .into());
        }
        let now = self.clock.now();
        let held = match self.held.take() {
            Some(held) => held,
            None => self.seed()?,
        };
        let elapsed = held.at.map_or(MAX_STEP_INTERVAL, |at| {
            now.saturating_duration_since(at).min(MAX_STEP_INTERVAL)
        });
        self.rearm_outside(joints, now);
        let (mut next, mut velocity, (lower, upper), brought_in) =
            self.step(&held, joints, elapsed.as_secs_f64());
        self.hold_stalled(&mut next, &mut velocity, &lower, &upper);
        self.brought_in = brought_in;
        self.interval = Some((lower, upper));
        let held_feedforward = self.held_feedforward(&velocity, feedforward);
        for (kept, sent) in self.gravity.iter_mut().zip(held_feedforward.iter()) {
            *kept = sent.gravity;
        }
        let receipt = self.chain.command_with(&next, &held_feedforward);
        let receipt = match receipt {
            Ok(receipt) => receipt,
            // Refused before any frame: nothing was applied, and the next command starts again
            // from where the chain reports the body.
            Err(error) if error.failure() == ChainFailure::Refused => {
                return Err(GovernorError::Chain(error));
            }
            // Failed mid-command: something may have been applied.
            Err(error) => {
                return Err(self.fault(|stop| GovernorError::Faulted {
                    error,
                    stop: Box::new(stop),
                }));
            }
        };
        if let Some(trace) = dispatched {
            trace.copy_from_slice(&next);
        }
        let width = next.len();
        if receipt.observed.len() < width {
            let found = receipt.observed.len();
            return Err(self.fault(|stop| GovernorError::Unobserved {
                expected: width,
                found,
                stop: Box::new(stop),
            }));
        }
        let fade = (-elapsed.as_secs_f64() / TRACKING_MEMORY.as_secs_f64()).exp();
        for (recent, speed) in self.recent.iter_mut().zip(velocity.iter()) {
            *recent = speed.abs().max(*recent * fade);
        }
        let step = MAX_STEP_INTERVAL.as_secs_f64();
        for index in 0..width {
            let observed = receipt.observed[index];
            if self.unavailable.contains(&index) || observed.is_nan() {
                continue;
            }
            let target = joints[index];
            let press = self.press[index];
            let mut receded = false;
            if let Some(at) = self.stall[index] {
                // How far it moved toward its target since it stalled: a soft object gives
                // (the hold follows it in); giving way backwards is no grip.
                let toward = (observed - at) * (target - at).signum();
                if toward < -press / 2.0 {
                    self.stall[index] = None;
                    receded = true;
                } else if toward > 0.0 {
                    self.stall[index] = Some(observed);
                }
            }
            let bound = self.limits[index].max_tracking_error
                + TRACKING_PERIODS * self.recent[index] * step;
            if within(observed, next[index], bound) {
                continue;
            }
            // A finger short of its command on the way to its target, not stray within the
            // repeat window, closed on something or is blocked: a stall, never a fault. Held
            // pressing its press past where it stands.
            let short = (next[index] - observed) * (target - observed) > 0.0;
            let recent_stray = self.tripped[index]
                .is_some_and(|at| now.saturating_duration_since(at) < TRACKING_REPEAT);
            if self.gripper[index] && short && !recent_stray && !receded {
                self.stall[index] = Some(observed);
                next[index] = (observed + (next[index] - observed).clamp(-press, press))
                    .clamp(lower[index], upper[index]);
                velocity[index] = 0.0;
                self.recent[index] = 0.0;
                continue;
            }
            self.stall[index] = None;
            let again = self.tripped[index]
                .is_some_and(|at| now.saturating_duration_since(at) < TRACKING_REPEAT);
            if again {
                let joint = self.chain.axes()[index].joint.clone();
                let commanded = next[index];
                return Err(self.fault(|stop| GovernorError::Tracking {
                    joint,
                    commanded,
                    observed,
                    limit: bound,
                    stop: Box::new(stop),
                }));
            }
            // Pulled back: the next command steps it from where it stands, at rest, pushing
            // nothing into what stopped it; never past its interval (a joint pushed further out
            // of its range is not followed out).
            self.tripped[index] = Some(now);
            self.pulled_back.get_or_insert(index);
            next[index] = observed.clamp(lower[index], upper[index]);
            velocity[index] = 0.0;
            self.recent[index] = 0.0;
        }
        for (index, silent) in self.silent.iter_mut().enumerate() {
            *silent = !self.unavailable.contains(&index) && receipt.observed[index].is_nan();
        }
        self.note_outside(&receipt.observed[..width], now);
        self.held = Some(Held {
            position: next,
            velocity,
            at: Some(now),
            lower,
            upper,
        });
        Ok(receipt)
    }
}

impl<C: ActuatorChain, K: Clock> Governor<C, K> {
    /// Command as usual and copy the exact joint positions sent, before reconciling feedback.
    ///
    /// # Errors
    /// As for a normal command, or a trace buffer of the wrong width.
    pub fn command_traced(
        &mut self,
        joints: &[f64],
        feedforward: &[Feedforward],
        dispatched: &mut [f64],
    ) -> Result<Receipt<C::Feedback>, GovernorError<C::Error>> {
        self.drive(joints, Some(feedforward), Some(dispatched))
    }

    /// Stop holding every joint under torque where it stands, each with the gravity torque
    /// its last command carried: the one stop a bench tool ends with, so no tool drops a joint
    /// that would fall (a joint nothing drove is released, as every stop releases it). The
    /// hold lasts only while the caller re-sends it ([`Self::hold_until_released`]).
    pub fn hold(&mut self) -> StopReport {
        let rests: Axes<crate::Rest> = self
            .gravity
            .iter()
            .map(|gravity| crate::Rest::Hold { gravity: *gravity })
            .collect();
        self.stop_holding(&rests)
    }

    /// Keep a held body held, re-sending its hold at each `pace`, until `release` says a
    /// person asked to let go; then release every joint (what nothing holds up drops) and
    /// return that stop. A hold the link cannot carry ends here at once with a plain stop.
    pub fn hold_until_released(
        &mut self,
        release: &dyn Fn() -> bool,
        pace: &mut dyn FnMut(),
    ) -> StopReport {
        while !release() {
            if self.keep_holding().is_err() {
                break;
            }
            pace();
        }
        self.stop()
    }

    /// What every stop clears: the motion in progress, so the next command starts afresh.
    fn forget_motion(&mut self) {
        self.held = None;
        self.interval = None;
        self.outside.fill(None);
        self.noted = None;
        self.silent.fill(false);
        self.tripped.fill(None);
        self.stall.fill(None);
        self.reapproached.fill(0);
    }

    /// Each stalled finger's step held within its press of where it stands, at rest: it keeps
    /// pressing, never further. A step that comes back within that press on its own (the
    /// target asks it open) releases the stall, and the finger follows again.
    fn hold_stalled(
        &mut self,
        next: &mut Axes<f64>,
        velocity: &mut Axes<f64>,
        lower: &Axes<f64>,
        upper: &Axes<f64>,
    ) {
        for (index, stall) in self.stall.iter_mut().enumerate() {
            let Some(at) = *stall else {
                continue;
            };
            let press = self.press[index];
            if (next[index] - at).abs() <= press {
                *stall = None;
                continue;
            }
            next[index] =
                (at + (next[index] - at).clamp(-press, press)).clamp(lower[index], upper[index]);
            velocity[index] = 0.0;
        }
    }
}

impl<C: ActuatorChain, K: Clock> ActuatorChain for Governor<C, K> {
    type Error = GovernorError<C::Error>;
    type Feedback = C::Feedback;

    fn axes(&self) -> &[BoundAxis] {
        self.chain.axes()
    }

    fn commandable(&self) -> &[CommandRange] {
        self.chain.commandable()
    }

    fn command(&mut self, joints: &[f64]) -> Result<Receipt<Self::Feedback>, Self::Error> {
        self.drive(joints, None, None)
    }

    /// The slewed positions with each axis' feed-forward, its planned velocity held to the
    /// axis's `max_speed`.
    fn command_with(
        &mut self,
        joints: &[f64],
        feedforward: &[Feedforward],
    ) -> Result<Receipt<Self::Feedback>, Self::Error> {
        self.drive(joints, Some(feedforward), None)
    }

    /// The torque bounds given, each derated axis's no more than its derate's cap; the planned
    /// velocity is always the governor's step speed, bounded by each axis's speed cap,
    /// whatever is asked.
    fn set_feedforward_limits(&mut self, limits: &[FeedforwardLimit]) -> Result<(), Self::Error> {
        if limits.len() != self.limits.len() {
            return Err(GovernorError::Target(TargetError::Width {
                expected: self.limits.len(),
                actual: limits.len(),
            }));
        }
        let bounded: Vec<FeedforwardLimit> = limits
            .iter()
            .zip(&self.limits)
            .enumerate()
            .map(|(index, (limit, own))| FeedforwardLimit {
                velocity: Some(own.max_speed),
                // Off stays off; a bound is held to the derate's cap.
                torque: match self.torque_caps.get(index).copied().flatten() {
                    Some(cap) => limit.torque.map(|torque| torque.min(cap)),
                    None => limit.torque,
                },
            })
            .collect();
        self.chain
            .set_feedforward_limits(&bounded)
            .map_err(GovernorError::Chain)?;
        self.feedforward_limits = bounded;
        Ok(())
    }

    fn heed_stop(&mut self, stop: Arc<AtomicBool>) {
        self.chain.heed_stop(stop);
    }

    fn stop(&mut self) -> StopReport {
        self.forget_motion();
        self.chain.stop()
    }

    /// A stop that holds where `rests` says: the governor forgets its motion as at any stop,
    /// so the next command starts from where the body rests.
    fn stop_holding(&mut self, rests: &[crate::Rest]) -> StopReport {
        self.forget_motion();
        self.chain.stop_holding(rests)
    }

    /// The chain's holds: nothing moves, so it passes through even while a fault is latched,
    /// as a read does.
    fn keep_holding(&mut self) -> Result<Receipt<Self::Feedback>, Self::Error> {
        self.chain.keep_holding().map_err(GovernorError::Chain)
    }

    fn stop_budget(&self) -> Duration {
        self.chain.stop_budget()
    }

    /// A read moves nothing, so it passes through even while a fault is latched.
    fn read_positions(&mut self) -> Axes<AxisReading> {
        self.chain.read_positions()
    }

    fn last_observed(&self) -> Option<Axes<f64>> {
        self.chain.last_observed()
    }

    fn command_readings(&self) -> Option<Axes<AxisReading>> {
        self.chain.command_readings()
    }

    fn unavailable(&self) -> Vec<usize> {
        self.unavailable.clone()
    }

    fn read_only_disables(&self) -> Vec<u16> {
        self.chain.read_only_disables()
    }

    fn derated(&self) -> Vec<AxisDerate> {
        self.derated.clone()
    }

    fn tracking_ceilings(&self) -> Vec<(usize, crate::chain::TrackingCeiling)> {
        self.chain.tracking_ceilings()
    }

    fn bus_timing(&self) -> Vec<crate::BusTiming> {
        self.chain.bus_timing()
    }

    fn retried(&self) -> u64 {
        self.chain.retried()
    }

    fn clear_faults(&mut self) {
        self.latched = false;
        self.silent.fill(false);
        self.tripped.fill(None);
        self.stall.fill(None);
        self.reapproached.fill(0);
        self.held = None;
        self.interval = None;
        self.outside.fill(None);
        self.noted = None;
        self.chain.clear_faults();
    }
}

#[cfg(test)]
mod tests {
    use std::cell::Cell;
    use std::rc::Rc;

    use super::*;
    use crate::binding::{ActuatorBinding, ActuatorBus, ActuatorModel};
    use crate::chain::check_reach;

    #[derive(Debug, Error)]
    #[error("fake chain failure: {0:?}")]
    struct FakeError(ChainFailure);

    impl ChainError for FakeError {
        fn failure(&self) -> ChainFailure {
            self.0
        }
    }

    /// Two axes on -1..1 rad, commandable -0.9..0.9; observes the target plus `lag` when
    /// `observes`, resting at `rest` until commanded and again once stopped. It refuses a target
    /// outside its ranges widened to where it observes the axis, as every chain does.
    struct Fake {
        axes: Vec<BoundAxis>,
        commandable: Vec<CommandRange>,
        observes: bool,
        rest: Vec<f64>,
        lag: f64,
        sent: Vec<Vec<f64>>,
        stops: usize,
        fail: Option<ChainFailure>,
        /// Observe only the first axis.
        short: bool,
        /// An axis whose answer misses every command while set: observed as NaN.
        silent: Option<usize>,
        /// Where the last command's answer observed each axis; `None` once stopped.
        at: Option<Vec<f64>>,
        /// What the chain reports derated.
        derated: Vec<AxisDerate>,
        /// Each `command_with`'s feed-forward, and each feed-forward bound set.
        feedforward: Vec<Vec<Feedforward>>,
        feedforward_limits: Vec<Vec<FeedforwardLimit>>,
        refuse_feedforward: bool,
        /// An axis that never moves: it observes this whatever it is sent.
        pinned: Option<(usize, f64)>,
        /// What the chain's own controller follows at most.
        ceilings: Vec<(usize, crate::chain::TrackingCeiling)>,
    }

    fn axis(joint: &str, bus_id: u16) -> BoundAxis {
        BoundAxis {
            joint: joint.to_owned(),
            port: "can".to_owned(),
            lower: -1.0,
            upper: 1.0,
            binding: ActuatorBinding {
                model: ActuatorModel::new("model"),
                bus: ActuatorBus::new("bus"),
                bus_id,
                sign: 1,
                reduction: 1.0,
            },
            zero: 0.0,
            direction: 1,
            home: None,
            gripper: false,
            motion: crate::binding::AxisMotion {
                speed: 1.0,
                acceleration: 10.0,
                inertia: 0.0,
            },
        }
    }

    fn fake(observes: bool) -> Fake {
        Fake {
            axes: vec![axis("a", 1), axis("b", 2)],
            commandable: vec![
                CommandRange {
                    lower: -0.9,
                    upper: 0.9
                };
                2
            ],
            observes,
            rest: vec![0.0, 0.5],
            lag: 0.0,
            sent: Vec::new(),
            stops: 0,
            fail: None,
            short: false,
            silent: None,
            at: None,
            derated: Vec::new(),
            feedforward: Vec::new(),
            feedforward_limits: Vec::new(),
            refuse_feedforward: false,
            pinned: None,
            ceilings: Vec::new(),
        }
    }

    impl ActuatorChain for Fake {
        type Error = FakeError;
        type Feedback = ();

        fn axes(&self) -> &[BoundAxis] {
            &self.axes
        }

        fn commandable(&self) -> &[CommandRange] {
            &self.commandable
        }

        fn command(&mut self, joints: &[f64]) -> Result<Receipt<()>, FakeError> {
            let now = self.last_observed();
            assert!(
                check_reach(&self.axes, &self.commandable, now.as_deref(), joints).is_ok(),
                "the governor sent {joints:?} outside the commandable ranges widened to {now:?}"
            );
            if let Some(failure) = self.fail {
                return Err(FakeError(failure));
            }
            self.sent.push(joints.to_vec());
            let mut observed: Vec<f64> = joints.iter().map(|joint| joint + self.lag).collect();
            if let Some((index, at)) = self.pinned {
                observed[index] = at;
            }
            self.at = Some(observed.clone());
            if let Some(index) = self.silent {
                observed[index] = f64::NAN;
            }
            Ok(Receipt {
                evidence: crate::chain::Evidence::BusObservedComplete,
                observed: if self.observes {
                    observed
                        .into_iter()
                        .take(if self.short { 1 } else { usize::MAX })
                        .collect()
                } else {
                    Axes::new()
                },
                feedback: Axes::new(),
            })
        }

        fn command_with(
            &mut self,
            joints: &[f64],
            feedforward: &[Feedforward],
        ) -> Result<Receipt<()>, FakeError> {
            self.feedforward.push(feedforward.to_vec());
            self.command(joints)
        }

        fn set_feedforward_limits(&mut self, limits: &[FeedforwardLimit]) -> Result<(), FakeError> {
            if self.refuse_feedforward {
                return Err(FakeError(ChainFailure::Refused));
            }
            self.feedforward_limits.push(limits.to_vec());
            Ok(())
        }

        fn derated(&self) -> Vec<AxisDerate> {
            self.derated.clone()
        }

        fn tracking_ceilings(&self) -> Vec<(usize, crate::chain::TrackingCeiling)> {
            self.ceilings.clone()
        }

        fn heed_stop(&mut self, _stop: Arc<AtomicBool>) {}

        fn stop(&mut self) -> StopReport {
            self.stops += 1;
            self.at = None;
            StopReport::default()
        }

        fn stop_budget(&self) -> Duration {
            Duration::from_millis(5)
        }

        fn last_observed(&self) -> Option<Axes<f64>> {
            self.observes
                .then(|| Axes::from_slice(self.at.as_ref().unwrap_or(&self.rest)))
        }

        fn read_positions(&mut self) -> Axes<AxisReading> {
            Axes::filled(
                AxisReading::Missing(crate::chain::MissingReason::Timeout),
                self.axes.len(),
            )
        }
    }

    /// A clock the test moves.
    #[derive(Clone)]
    struct Manual(Rc<Cell<Instant>>);

    impl Manual {
        fn advance(&self, by: Duration) {
            self.0.set(self.0.get() + by);
        }
    }

    impl Clock for Manual {
        fn now(&self) -> Instant {
            self.0.get()
        }
    }

    const LIMITS: AxisLimits = AxisLimits {
        max_speed: 0.25,
        max_tracking_error: 0.2,
        max_acceleration: None,
        acceleration_rise_s: None,
    };

    fn governed(chain: Fake) -> (Governor<Fake, Manual>, Manual) {
        let clock = Manual(Rc::new(Cell::new(Instant::now())));
        let governor = Governor::with_clock(chain, vec![LIMITS; 2], clock.clone()).expect("limits");
        (governor, clock)
    }

    fn close(left: &[f64], right: &[f64]) -> bool {
        left.iter().zip(right).all(|(a, b)| (a - b).abs() < 1e-12)
    }

    impl<K: Clock> Governor<Fake, K> {
        /// The planned velocity the last command sent axis `index`.
        fn feedforward_velocity_of_last(&self, index: usize) -> f64 {
            self.chain()
                .feedforward
                .last()
                .map_or(0.0, |sent| sent[index].velocity)
        }
    }

    #[test]
    fn rated_limits_are_the_hardwares_at_the_share_asked() {
        let axis = axis("a", 1);
        let full = AxisLimits::rated(&axis, 1.0).expect("full");
        assert!((full.max_speed - 1.0).abs() < 1e-12);
        assert_eq!(full.max_acceleration, Some(10.0));
        assert!((full.max_tracking_error - SETTLED_TRACKING).abs() < 1e-12);
        let quarter = AxisLimits::rated(&axis, 0.25).expect("a quarter");
        assert!((quarter.max_speed - 0.25).abs() < 1e-12);
        assert_eq!(quarter.max_acceleration, Some(2.5));
        for share in [0.0, -0.5, 1.5, f64::NAN, f64::INFINITY] {
            assert!(
                matches!(AxisLimits::rated(&axis, share), Err(LimitsError::Share(_))),
                "{share}"
            );
        }
    }

    /// REFUTE H2 (10-30): the bound grows with the speed the axis is stepped at, not its cap. A
    /// joint blocked while moving slowly (a hand, the coffee machine) is caught by about
    /// 0.2 rad, however fast the joint could go: pulled back to where it stands the first time
    /// (2026-11-03), and stopped when it is pushed past the bound again within
    /// [`TRACKING_REPEAT`]. At full speed the bound is wide enough for the step's lead.
    #[test]
    fn a_slow_joint_that_is_blocked_trips_at_the_at_rest_bound() {
        let fast = AxisLimits {
            max_speed: 10.0,
            max_tracking_error: SETTLED_TRACKING,
            max_acceleration: None,
            acceleration_rise_s: None,
        };
        let mut chain = fake(true);
        chain.pinned = Some((0, 0.0));
        let clock = Manual(Rc::new(Cell::new(Instant::now())));
        let mut governor =
            Governor::with_clock(chain, vec![fast; 2], clock.clone()).expect("limits");
        governor.command(&[0.0, 0.5]).expect("held");
        let started = clock.now();
        let mut target = 0.0;
        let mut pulled = None;
        loop {
            clock.advance(MAX_STEP_INTERVAL);
            target += 0.1 * MAX_STEP_INTERVAL.as_secs_f64();
            match governor.command(&[target, 0.5]) {
                Ok(_) => {
                    assert!(target < 0.4, "never stopped");
                    if pulled.is_none() && governor.pulled_back() == Some(0) {
                        // Observed at 0: the error it was caught at is what was sent.
                        pulled = Some(governor.chain().sent.last().expect("sent")[0]);
                    }
                }
                Err(GovernorError::Tracking { .. }) => break,
                Err(other) => panic!("{other:?}"),
            }
        }
        let pulled = pulled.expect("pulled back before it latched");
        assert!(
            pulled < 0.21,
            "a joint creeping at 0.1 rad/s was caught only at {pulled}"
        );
        assert!(clock.now().saturating_duration_since(started) < Duration::from_secs(4));
        // Stepping at 10 rad/s, the same axis may lead by three steps of it.
        let mut chain = fake(true);
        chain.pinned = Some((0, 0.0));
        let clock = Manual(Rc::new(Cell::new(Instant::now())));
        let mut governor =
            Governor::with_clock(chain, vec![fast; 2], clock.clone()).expect("limits");
        governor.command(&[0.0, 0.5]).expect("held");
        for _ in 0..3 {
            clock.advance(MAX_STEP_INTERVAL);
            governor
                .command(&[2.0, 0.5])
                .expect("up to 0.6 behind at 10 rad/s is inside 0.8");
        }
    }

    /// Each axis is held to what its chain's own controller follows: the slower of its limit
    /// and its ceiling, and the gentler acceleration.
    #[test]
    fn an_axis_is_held_to_its_controllers_tracking_ceiling() {
        let mut chain = fake(true);
        chain.ceilings = vec![(
            1,
            crate::chain::TrackingCeiling {
                speed: 0.1,
                acceleration: Some(0.5),
                rise_s: None,
            },
        )];
        let (governor, _) = governed(chain);
        assert_eq!(governor.limits()[0], LIMITS);
        assert!((governor.limits()[1].max_speed - 0.1).abs() < 1e-12);
        assert_eq!(governor.limits()[1].max_acceleration, Some(0.5));
    }

    /// REFUTE M1 (10-30): a joint resting outside its range is brought in by position alone,
    /// never with a planned velocity ramping against a joint that is not moving.
    #[test]
    fn a_joint_brought_in_from_outside_gets_no_planned_velocity() {
        let mut chain = fake(true);
        chain.rest = vec![1.2, 0.0];
        chain.pinned = Some((0, 1.2));
        let (mut governor, clock) = governed(chain);
        governor.command(&[0.0, 0.0]).expect("held");
        for _ in 0..6 {
            clock.advance(MAX_STEP_INTERVAL);
            governor.command(&[0.0, 0.0]).expect("brought in");
        }
        assert!(
            governor.chain().feedforward[1..]
                .iter()
                .all(|ff| ff[0].velocity == 0.0),
            "{:?}",
            governor.chain().feedforward
        );
    }

    /// Every command carries, as planned velocity, the speed the governor stepped it at: the
    /// derivative of the positions it sends, whatever the caller planned; the chain's velocity
    /// bound is the speed cap from the moment the governor is built.
    #[test]
    fn every_command_carries_the_step_speed_as_planned_velocity() {
        let (mut governor, clock) = governed(fake(true));
        assert_eq!(
            governor.chain().feedforward_limits[0],
            vec![
                FeedforwardLimit {
                    velocity: Some(LIMITS.max_speed),
                    torque: None,
                };
                2
            ]
        );
        governor.command(&[0.0, 0.5]).expect("held");
        for _ in 0..3 {
            clock.advance(MAX_STEP_INTERVAL);
            governor.command(&[0.5, 0.5]).expect("steps");
        }
        let planned = &governor.chain().feedforward;
        assert_eq!(planned.len(), 4, "position-only commands carry it too");
        assert!(
            planned[0]
                .iter()
                .all(|ff| ff.velocity == 0.0 && ff.torque == 0.0)
        );
        for step in &planned[1..] {
            assert!(
                (step[0].velocity - LIMITS.max_speed).abs() < 1e-9,
                "{step:?}"
            );
            assert!(step[1].velocity.abs() < 1e-12, "{step:?}");
        }
        // A caller's planned velocity is replaced by the step's; its torque is kept.
        clock.advance(MAX_STEP_INTERVAL);
        let asked = [Feedforward {
            velocity: 9.0,
            torque: 1.5,
            gravity: 0.0,
        }; 2];
        governor.command_with(&[0.5, 0.5], &asked).expect("steps");
        let last = governor.chain().feedforward.last().expect("sent");
        assert!((last[0].velocity - LIMITS.max_speed).abs() < 1e-9);
        assert!(last[1].velocity.abs() < 1e-12);
        assert!((last[0].torque - 1.5).abs() < 1e-12);
    }

    /// Refute pass on #123: a chosen derate's NaN speed lifted the over-rail derate, and a
    /// zero, negative or NaN one stalled or panicked the step. Each is refused at build.
    #[test]
    fn a_chosen_derate_that_is_not_a_speed_and_acceleration_is_refused() {
        let over = crate::rail::OVER_RAIL;
        for (max_speed, max_acceleration) in [
            (f64::NAN, 3.0),
            (0.0, 3.0),
            (-0.6, 3.0),
            (0.6, f64::NAN),
            (0.6, -1.0),
            (f64::INFINITY, 3.0),
        ] {
            let derate = crate::rail::DerateLimits {
                max_speed,
                max_acceleration,
                ..over
            };
            assert!(matches!(
                Governor::with_derate(fake(true), vec![LIMITS; 2], Some(derate)),
                Err(LimitsError::Derate)
            ));
        }
        assert!(Governor::with_derate(fake(true), vec![LIMITS; 2], Some(over)).is_ok());
    }

    #[test]
    fn commands_slew_from_where_the_body_rests_at_the_speed_bound() {
        let (mut governor, clock) = governed(fake(true));
        governor.command(&[0.9, -0.9]).expect("first");
        // One capped interval from rest (0, 0.5): 0.25 rad/s for 20 ms.
        assert!(close(&governor.chain().sent[0], &[0.005, 0.495]));
        clock.advance(Duration::from_millis(10));
        governor.command(&[0.9, -0.9]).expect("second");
        assert!(close(&governor.chain().sent[1], &[0.0075, 0.4925]));
        // A target closer than one step is reached exactly.
        clock.advance(Duration::from_millis(10));
        governor.command(&[0.008, 0.4925]).expect("third");
        assert!(close(&governor.chain().sent[2], &[0.008, 0.4925]));
    }

    /// Owner 2026-11-03: one missed reading must not end a session. A silent axis is held where
    /// it was last sent, at rest, for as long as it is silent, whatever it is asked; the other
    /// axis keeps following; nothing latches; once it answers it is stepped again.
    #[test]
    fn a_silent_axis_is_held_where_it_was_sent_and_follows_again_when_it_answers() {
        let (mut governor, clock) = governed(fake(true));
        governor.command(&[0.0, 0.5]).expect("hold");
        clock.advance(MAX_STEP_INTERVAL);
        governor.command(&[0.0, 0.5]).expect("still");
        governor.chain_mut().silent = Some(1);
        clock.advance(MAX_STEP_INTERVAL);
        governor.command(&[0.9, -0.9]).expect("the miss is data");
        let held = governor.chain().sent.last().expect("sent")[1];
        for _ in 0..200 {
            clock.advance(MAX_STEP_INTERVAL);
            governor
                .command(&[0.9, -0.9])
                .expect("a silent axis never latches");
            let sent = governor.chain().sent.last().expect("sent");
            assert!(
                (sent[1] - held).abs() < 1e-12,
                "the silent axis moved: {sent:?}"
            );
            assert!(governor.feedforward_velocity_of_last(1).abs() < 1e-12);
        }
        let sent = governor.chain().sent.last().expect("sent").clone();
        assert!(
            (sent[0] - 0.9).abs() < 1e-9,
            "the answering axis follows: {sent:?}"
        );
        assert_eq!(governor.chain().stops, 0);
        assert!(!governor.is_latched());
        governor.chain_mut().silent = None;
        clock.advance(MAX_STEP_INTERVAL);
        governor.command(&[0.9, -0.9]).expect("answered");
        clock.advance(MAX_STEP_INTERVAL);
        governor.command(&[0.9, -0.9]).expect("stepped again");
        let sent = governor.chain().sent.last().expect("sent");
        assert!(sent[1] < held - 1e-6, "it follows again: {sent:?}");
    }

    #[test]
    fn a_stalled_caller_earns_no_bigger_step() {
        let (mut governor, clock) = governed(fake(true));
        governor.command(&[0.0, 0.5]).expect("hold");
        clock.advance(Duration::from_secs(5));
        governor.command(&[0.9, 0.5]).expect("after a stall");
        assert!(close(&governor.chain().sent[1], &[0.005, 0.5]));
    }

    #[test]
    fn steps_stay_inside_the_commandable_ranges() {
        let mut chain = fake(true);
        // Resting just past the commandable edge, as a joint against its stop can read: it
        // comes in at the speed bound, never jumped to the edge.
        chain.rest = vec![0.95, 0.0];
        let (mut governor, _) = governed(chain);
        governor.command(&[0.9, 0.0]).expect("from past the edge");
        assert!(close(&governor.chain().sent[0], &[0.945, 0.0]));
        // Asked past every bound: brought in to the edge of where it may go, not refused.
        governor.command(&[1.5, 0.0]).expect("brought in");
        assert!(governor.chain().sent[1][0] <= 0.95 + 1e-12);
    }

    /// Row 10 of the soft-gates plan: a first stray past the bound is pulled back to where the
    /// joint is observed (no torque into what stopped it) and the body keeps going; the same
    /// joint straying again within `TRACKING_REPEAT` latches, as before.
    #[test]
    fn a_stray_is_pulled_back_once_and_a_repeat_within_the_window_latches() {
        let mut chain = fake(true);
        chain.lag = 0.3;
        let (mut governor, clock) = governed(chain);
        governor
            .command(&[0.1, 0.5])
            .expect("a first stray is pulled back");
        assert_eq!(governor.pulled_back(), Some(0));
        assert_eq!(governor.chain().stops, 0);
        // The next step starts from where "a" was observed (0.005 + 0.3), not from what was sent.
        clock.advance(MAX_STEP_INTERVAL);
        match governor.command(&[0.1, 0.5]) {
            Err(GovernorError::Tracking { joint, limit, .. }) => {
                assert_eq!(joint, "a");
                assert!((0.2..0.3).contains(&limit), "{limit}");
            }
            other => panic!("expected a tracking fault, got {other:?}"),
        }
        assert!((governor.chain().sent[1][0] - (0.305 - 0.005)).abs() < 1e-9);
        assert_eq!(governor.chain().stops, 1);
        assert!(matches!(
            governor.command(&[0.0, 0.5]),
            Err(GovernorError::Latched)
        ));
        assert_eq!(governor.chain().sent.len(), 2, "nothing sent while latched");
        governor.chain_mut().lag = 0.0;
        governor.clear_faults();
        governor.command(&[0.0, 0.5]).expect("after clearing");
        assert_eq!(governor.pulled_back(), None);
    }

    /// A gripper's finger that stops short of its command has closed on something (11-05, the
    /// Spark: `left_gripper_right_finger_joint` sent 0.837, observed at 0.506, latched the whole
    /// body): a stall. It is held pressing its press (a twentieth of its range) past where it
    /// stands for as long as it is asked further, and nothing stops or latches; asked back
    /// open, it follows.
    #[test]
    fn a_finger_short_of_its_command_stalls_and_never_latches() {
        let mut chain = fake(true);
        chain.axes[0].gripper = true;
        chain.pinned = Some((0, 0.1));
        let (mut governor, clock) = governed(chain);
        let mut onset = None;
        for tick in 0..300 {
            governor
                .command(&[0.9, 0.5])
                .expect("a stalled finger never faults");
            if onset.is_none() && governor.stalls().count() > 0 {
                onset = Some(tick);
            }
            clock.advance(MAX_STEP_INTERVAL);
        }
        let onset = onset.expect("the finger stalled");
        assert!(!governor.is_latched());
        assert_eq!(governor.chain().stops, 0, "nothing stopped");
        assert_eq!(governor.pulled_back(), None, "a stall is not a pull-back");
        // A twentieth of its 2 rad range, well inside its 0.2 rad tracking bound.
        let reach = GRIP_PRESS_SHARE * 2.0;
        assert!(reach < governor.limits()[0].max_tracking_error);
        let stalls: Vec<_> = governor.stalls().collect();
        assert_eq!(stalls.len(), 1);
        let (axis, at, pressing) = stalls[0];
        assert_eq!(axis, 0);
        assert!((at - 0.1).abs() < 1e-12, "{at}");
        assert!(
            pressing > 0.0 && pressing <= reach + 1e-12,
            "held pressing {pressing}"
        );
        // Every command after the stall keeps it pressing, never further than its press.
        for sent in &governor.chain().sent[onset + 1..] {
            assert!(sent[0] - 0.1 <= reach + 1e-12, "{}", sent[0]);
            assert!(sent[0] > 0.1, "it keeps its grip");
        }
        // The arm joint beside it went on following.
        assert!((governor.sent().expect("sent")[1] - 0.5).abs() < 1e-12);
        // Asked back open, it lets go of the stall and follows.
        governor.chain_mut().pinned = None;
        for _ in 0..100 {
            governor.command(&[-0.5, 0.5]).expect("opens");
            clock.advance(MAX_STEP_INTERVAL);
        }
        assert_eq!(governor.stalls().count(), 0);
        assert!(governor.sent().expect("sent")[0] < 0.1, "following open");
    }

    /// A finger that gives way backwards from its command (a pull, a slipping horn, a wrong
    /// sign: it reads half a radian behind whatever it is sent) is no grip: the hold does not
    /// follow it away from its target. It strays again within 2 s and latches, as any joint
    /// (refute of 11-06: the first stall rule followed such a finger to the far end of its
    /// range and never latched).
    #[test]
    fn a_finger_giving_way_backwards_is_not_a_stall_and_latches_on_a_repeat() {
        let mut chain = fake(true);
        chain.axes[0].gripper = true;
        chain.axes[1].gripper = true;
        chain.lag = -0.5;
        let (mut governor, clock) = governed(chain);
        let mut latched = None;
        for _ in 0..200 {
            match governor.command(&[0.9, 0.9]) {
                Ok(_) => {}
                Err(GovernorError::Tracking { joint, .. }) => {
                    latched = Some(joint);
                    break;
                }
                Err(other) => panic!("{other:?}"),
            }
            clock.advance(MAX_STEP_INTERVAL);
        }
        assert!(latched.is_some(), "a finger giving way backwards latches");
        assert!(governor.is_latched());
        // Within a few commands: one stall, the stray it gives way by (pulled back, as any
        // joint), and the repeat; never a hold that follows it for ever.
        let sent = governor.chain().sent.len();
        assert!(sent <= 4, "{sent} commands before it latched");
    }

    /// The same stop on a joint that is not a finger is still a tracking fault on a repeat.
    #[test]
    fn a_joint_that_is_not_a_finger_still_latches_on_a_repeat() {
        let mut chain = fake(true);
        chain.axes[1].gripper = true;
        chain.pinned = Some((0, 0.1));
        let (mut governor, clock) = governed(chain);
        let mut latched = false;
        for _ in 0..300 {
            match governor.command(&[0.9, 0.5]) {
                Ok(_) => {}
                Err(GovernorError::Tracking { joint, .. }) => {
                    assert_eq!(joint, "a");
                    latched = true;
                    break;
                }
                Err(other) => panic!("{other:?}"),
            }
            clock.advance(MAX_STEP_INTERVAL);
        }
        assert!(latched && governor.is_latched());
        assert_eq!(governor.stalls().count(), 0);
    }

    #[test]
    fn a_stray_after_the_window_is_pulled_back_again() {
        let mut chain = fake(true);
        chain.lag = 0.3;
        let (mut governor, clock) = governed(chain);
        governor.command(&[0.1, 0.5]).expect("pulled back");
        assert_eq!(governor.pulled_back(), Some(0));
        governor.chain_mut().lag = 0.0;
        clock.advance(MAX_STEP_INTERVAL);
        governor.command(&[0.3, 0.5]).expect("tracks");
        assert_eq!(governor.pulled_back(), None);
        clock.advance(TRACKING_REPEAT);
        governor.chain_mut().lag = 0.3;
        governor
            .command(&[0.3, 0.5])
            .expect("past the window: pulled back again, not latched");
        assert_eq!(governor.pulled_back(), Some(0));
        assert!(!governor.is_latched());
        assert_eq!(governor.chain().stops, 0);
    }

    #[test]
    fn an_axis_never_observed_is_held_where_it_starts() {
        let mut chain = fake(true);
        chain.lag = f64::NAN;
        let (mut governor, clock) = governed(chain);
        governor.command(&[0.9, -0.9]).expect("one unobserved tick");
        let first = governor.chain().sent[0].clone();
        for _ in 0..50 {
            clock.advance(MAX_STEP_INTERVAL);
            governor.command(&[0.9, -0.9]).expect("never latched");
            assert!(close(governor.chain().sent.last().expect("sent"), &first));
        }
        assert!(!governor.is_latched());
    }

    #[test]
    fn a_chain_that_observes_nothing_cannot_be_governed() {
        let (mut governor, _) = governed(fake(false));
        assert!(matches!(
            governor.command(&[0.0, 0.0]),
            Err(GovernorError::NoStart)
        ));
        assert!(governor.chain().sent.is_empty());
        assert!(governor.start_at(&[0.0]).is_err());
        governor.start_at(&[0.2, -0.2]).expect("start");
        // One step from the given start goes out; its receipt observes nothing, so tracking
        // cannot be checked: the chain is stopped and the fault latched.
        assert!(matches!(
            governor.command(&[0.9, -0.9]),
            Err(GovernorError::Unobserved {
                expected: 2,
                found: 0,
                ..
            })
        ));
        assert!(close(&governor.chain().sent[0], &[0.205, -0.205]));
        assert_eq!(governor.chain().stops, 1);
        assert!(matches!(
            governor.command(&[0.0, 0.0]),
            Err(GovernorError::Latched)
        ));
    }

    #[test]
    fn a_short_observation_stops_and_latches() {
        let mut chain = fake(true);
        chain.short = true;
        let (mut governor, _) = governed(chain);
        assert!(matches!(
            governor.command(&[0.0, 0.5]),
            Err(GovernorError::Unobserved {
                expected: 2,
                found: 1,
                ..
            })
        ));
        assert_eq!(governor.chain().stops, 1);
        governor.chain_mut().short = false;
        assert!(matches!(
            governor.command(&[0.0, 0.5]),
            Err(GovernorError::Latched)
        ));
        governor.clear_faults();
        governor.command(&[0.0, 0.5]).expect("after clearing");
    }

    #[test]
    fn a_chain_that_failed_mid_command_is_stopped_and_latched() {
        for failure in [
            ChainFailure::Fault,
            ChainFailure::Timeout,
            ChainFailure::Unavailable,
        ] {
            let mut chain = fake(true);
            chain.fail = Some(failure);
            let (mut governor, _) = governed(chain);
            match governor.command(&[0.0, 0.5]) {
                Err(error @ GovernorError::Faulted { .. }) => assert_eq!(error.failure(), failure),
                other => panic!("expected a latched fault, got {other:?}"),
            }
            assert_eq!(governor.chain().stops, 1, "{failure:?}");
            governor.chain_mut().fail = None;
            assert!(matches!(
                governor.command(&[0.0, 0.5]),
                Err(GovernorError::Latched)
            ));
        }
        // A refusal is not latched.
        let mut chain = fake(true);
        chain.fail = Some(ChainFailure::Refused);
        let (mut governor, _) = governed(chain);
        assert!(matches!(
            governor.command(&[0.0, 0.5]),
            Err(GovernorError::Chain(_))
        ));
        assert_eq!(governor.chain().stops, 0);
        governor.chain_mut().fail = None;
        governor.command(&[0.0, 0.5]).expect("not latched");
    }

    #[test]
    fn after_a_stop_or_a_failure_the_next_command_starts_from_the_rest_again() {
        let (mut governor, _) = governed(fake(true));
        governor.command(&[0.9, 0.5]).expect("first");
        governor.stop();
        // The body sagged while disabled.
        governor.chain_mut().rest = vec![-0.3, 0.5];
        governor.command(&[0.9, 0.5]).expect("after the stop");
        assert!(close(&governor.chain().sent[1], &[-0.295, 0.5]));
        // A refusal changed nothing: returned as it is, and the next command starts again.
        governor.chain_mut().fail = Some(ChainFailure::Refused);
        assert!(matches!(
            governor.command(&[0.9, 0.5]),
            Err(GovernorError::Chain(_))
        ));
        governor.chain_mut().fail = None;
        governor.chain_mut().at = None;
        governor.chain_mut().rest = vec![0.1, 0.5];
        governor.command(&[0.9, 0.5]).expect("after the failure");
        assert!(close(&governor.chain().sent[2], &[0.105, 0.5]));
    }

    #[test]
    fn limits_are_one_finite_positive_pair_per_axis() {
        assert!(matches!(
            Governor::new(fake(true), vec![LIMITS]),
            Err(LimitsError::Width { .. })
        ));
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            let limits = vec![
                LIMITS,
                AxisLimits {
                    max_speed: bad,
                    max_tracking_error: 0.2,
                    max_acceleration: None,
                    acceleration_rise_s: None,
                },
            ];
            assert!(matches!(
                Governor::new(fake(true), limits),
                Err(LimitsError::NotPositive(joint)) if joint == "b"
            ));
        }
    }

    /// A governor over axis "a" resting at `rest` (range -0.9..0.9, declared -1..1) and "b" at
    /// 0.5, one 20 ms step a command.
    fn resting(rest: f64) -> (Governor<Fake, Manual>, Manual) {
        let mut chain = fake(true);
        chain.rest = vec![rest, 0.5];
        governed(chain)
    }

    /// Command `target` once, one 20 ms period after the last, and return what was sent.
    fn step(governor: &mut Governor<Fake, Manual>, clock: &Manual, target: &[f64]) -> Vec<f64> {
        clock.advance(MAX_STEP_INTERVAL);
        governor
            .command(target)
            .unwrap_or_else(|error| panic!("{error}"));
        governor.chain().sent.last().expect("sent").clone()
    }

    #[test]
    fn a_joint_resting_outside_its_range_holds_where_it_is() {
        // Past the range's lower edge, inside the declared bounds; asked further out.
        let (mut governor, clock) = resting(-0.95);
        for _ in 0..10 {
            let sent = step(&mut governor, &clock, &[-1.0, 0.5]);
            assert!(
                close(&sent, &[-0.95, 0.5]),
                "held, not stepped out: {sent:?}"
            );
        }
        assert_eq!(governor.chain().stops, 0, "nothing refused or latched");
        // The edge is never jumped to.
        assert!(governor.chain().sent.iter().all(|sent| sent[0] < -0.9));
    }

    #[test]
    fn a_joint_outside_moves_inward_at_the_speed_bound_and_never_outward() {
        // 1.5 rad below its range and past its declared bounds, as an aliased joint reads.
        let (mut governor, clock) = resting(-2.4);
        let mut last = -2.4;
        for round in 0..20 {
            // Every declared target lies inward of it: a step goes in at most 0.25 rad/s for
            // 20 ms, whatever is asked.
            let target = if round % 2 == 0 {
                [0.5, 0.5]
            } else {
                [-1.0, 0.5]
            };
            let sent = step(&mut governor, &clock, &target)[0];
            assert!(
                sent >= last - 1e-12,
                "round {round}: moved out to {sent} from {last}"
            );
            assert!(
                sent - last <= 0.005 + 1e-12,
                "round {round}: {sent} from {last}"
            );
            last = sent;
        }
        assert!((last + 2.3).abs() < 1e-9, "{last}");
    }

    #[test]
    fn the_interval_shrinks_as_the_joint_comes_in() {
        let (mut governor, clock) = resting(-0.95);
        // In: 0.005 rad a step, past the edge at -0.9 on the eleventh.
        let mut sent = Vec::new();
        for _ in 0..12 {
            sent = step(&mut governor, &clock, &[0.0, 0.5]);
        }
        assert!((sent[0] + 0.89).abs() < 1e-9, "{sent:?}");
        // Asked back out, it stops at the range's edge: where it was is no longer reachable.
        for _ in 0..10 {
            sent = step(&mut governor, &clock, &[-1.0, 0.5]);
            assert!(sent[0] >= -0.9 - 1e-12, "{sent:?}");
        }
        assert!((sent[0] + 0.9).abs() < 1e-12);
    }

    /// Bench 2026-10-26: an arm resting just past its limit drifted further out while idle,
    /// the station commanded where it then read it, and the governor, checking against its
    /// older observation, refused and the run safe-stopped. A target further out than the
    /// joint is, or past every bound, is brought in to the interval's edge, never refused; a
    /// target that is not a number still is.
    #[test]
    fn a_target_further_out_than_the_joint_is_brought_in_not_refused() {
        let (mut governor, clock) = resting(1.2);
        for target in [1.2 + 0.0119, 5.0, 1.2] {
            let sent = step(&mut governor, &clock, &[target, 0.5]);
            assert!(sent[0] <= 1.2 + 1e-12, "{target} sent {sent:?}");
        }
        assert_eq!(governor.chain().stops, 0, "nothing refused or latched");
        clock.advance(MAX_STEP_INTERVAL);
        assert!(matches!(
            governor.command(&[f64::NAN, 0.5]),
            Err(GovernorError::Target(TargetError::OutOfBounds { .. }))
        ));
        assert!(matches!(
            governor.command(&[0.0]),
            Err(GovernorError::Target(TargetError::Width { .. }))
        ));
    }

    /// Refute pass on 9e58e58: with the interval widened to wherever the joint was last read,
    /// a joint that settles a little outward of each command (gravity, a hand) was followed out
    /// past every bound. The interval only narrows once the governor has the joint, so the
    /// command stays at its edge whatever the joint does.
    #[test]
    fn a_joint_pushed_outward_is_not_followed_out() {
        for rest in [0.85, 1.2] {
            let mut chain = fake(true);
            chain.rest = vec![rest, 0.5];
            chain.lag = 0.004;
            let (mut governor, clock) = governed(chain);
            let edge = rest.max(0.9);
            for _ in 0..200 {
                let sent = step(&mut governor, &clock, &[5.0, 0.5]);
                assert!(sent[0] <= edge + 1e-12, "rest {rest}: sent {sent:?}");
            }
            assert_eq!(governor.brought_in(), Some(0));
            assert_eq!(governor.chain().stops, 0);
        }
    }

    /// Refute correction pass: a refused command or a malformed feed-forward re-seeded the
    /// interval from the sagged reading, so alternating one with a good command walked the
    /// joint out again. The interval survives both; only a stop or a fault takes it up anew.
    #[test]
    fn a_refused_or_malformed_command_does_not_widen_the_interval() {
        for refuse in [true, false] {
            let mut chain = fake(true);
            chain.rest = vec![0.85, 0.5];
            chain.lag = 0.004;
            let (mut governor, clock) = governed(chain);
            for _ in 0..200 {
                clock.advance(MAX_STEP_INTERVAL);
                if refuse {
                    governor.chain_mut().fail = Some(ChainFailure::Refused);
                    assert!(governor.command(&[5.0, 0.5]).is_err());
                    governor.chain_mut().fail = None;
                } else {
                    assert!(governor.command_with(&[5.0, 0.5], &[]).is_err());
                }
                let sent = step(&mut governor, &clock, &[5.0, 0.5]);
                assert!(sent[0] <= 0.9 + 1e-12, "refuse {refuse}: sent {sent:?}");
            }
        }
    }

    #[test]
    fn a_target_past_the_edge_is_braked_onto_it_not_hit_at_speed() {
        let limits = AxisLimits {
            max_acceleration: Some(1.5),
            ..LIMITS
        };
        let clock = Manual(Rc::new(Cell::new(Instant::now())));
        let mut governor =
            Governor::with_clock(fake(true), vec![limits; 2], clock.clone()).expect("limits");
        let dt = MAX_STEP_INTERVAL.as_secs_f64();
        let mut position = 0.0_f64;
        let mut speeds = Vec::new();
        for _ in 0..400 {
            governor.command(&[5.0, 0.5]).expect("step");
            clock.advance(MAX_STEP_INTERVAL);
            let sent = governor.chain().sent.last().expect("sent")[0];
            speeds.push((sent - position) / dt);
            position = sent;
        }
        assert!((position - 0.9).abs() < 1e-9, "{position}");
        // It reached the edge decelerating: the step before arriving was slower than the cruise.
        let arrived = speeds.iter().position(|v| *v < 1e-9).expect("arrived");
        let cruise = speeds.iter().copied().fold(0.0, f64::max);
        assert!(
            speeds[arrived - 1] < 0.5 * cruise,
            "{:?}",
            &speeds[..arrived]
        );
    }

    #[test]
    fn in_range_and_out_of_range_axes_move_together_each_by_its_own_interval() {
        // "a" rests far below its range; "b" inside it.
        let (mut governor, clock) = resting(-2.4);
        let sent = step(&mut governor, &clock, &[0.9, 0.9]);
        assert!(close(&sent, &[-2.395, 0.505]), "{sent:?}");
        // "b" stays inside its range; "a" keeps coming in.
        let mut sent = sent;
        for _ in 0..200 {
            sent = step(&mut governor, &clock, &[0.9, 1.0]);
            assert!(sent[1] <= 0.9 + 1e-12);
        }
        assert!((sent[1] - 0.9).abs() < 1e-12);
        assert!((sent[0] + 1.395).abs() < 1e-9, "{sent:?}");
    }

    #[test]
    fn a_joint_outside_that_does_not_follow_is_still_a_tracking_fault() {
        let mut chain = fake(true);
        chain.rest = vec![-2.4, 0.5];
        chain.lag = -0.3;
        let (mut governor, clock) = governed(chain);
        clock.advance(MAX_STEP_INTERVAL);
        governor
            .command(&[0.0, 0.5])
            .expect("a first stray is pulled back");
        assert_eq!(governor.pulled_back(), Some(0));
        clock.advance(MAX_STEP_INTERVAL);
        assert!(matches!(
            governor.command(&[0.0, 0.5]),
            Err(GovernorError::Tracking { joint, .. }) if joint == "a"
        ));
        assert_eq!(governor.chain().stops, 1);
        assert!(matches!(
            governor.command(&[0.0, 0.5]),
            Err(GovernorError::Latched)
        ));
    }

    #[test]
    fn acceleration_ramps_the_speed_up_and_brakes_it_down() {
        const ACCELERATION: f64 = 1.5;
        let limits = AxisLimits {
            max_acceleration: Some(ACCELERATION),
            ..LIMITS
        };
        let clock = Manual(Rc::new(Cell::new(Instant::now())));
        let mut governor =
            Governor::with_clock(fake(true), vec![limits; 2], clock.clone()).expect("limits");
        let dt = MAX_STEP_INTERVAL.as_secs_f64();
        let (mut position, mut speed) = (0.0_f64, 0.0_f64);
        let mut fastest = 0.0_f64;
        for _ in 0..200 {
            governor.command(&[0.2, 0.5]).expect("step");
            clock.advance(MAX_STEP_INTERVAL);
            let sent = governor.chain().sent.last().expect("sent")[0];
            let step_speed = (sent - position) / dt;
            assert!(
                (step_speed - speed).abs() <= ACCELERATION * dt + 1e-9,
                "the speed jumped from {speed} to {step_speed}"
            );
            assert!(step_speed <= LIMITS.max_speed + 1e-12);
            fastest = fastest.max(step_speed);
            (position, speed) = (sent, step_speed);
        }
        // The first step starts from rest: 1.5 rad/s² for 20 ms is 0.03 rad/s.
        assert!(close(&governor.chain().sent[0][..1], &[0.03 * dt]));
        assert!(
            (fastest - LIMITS.max_speed).abs() < 1e-9,
            "it cruised at {fastest}"
        );
        assert!(
            (position - 0.2).abs() < 1e-6,
            "it braked to {position}, not 0.2"
        );
        assert!(speed.abs() < 1e-6, "it ends at rest, not {speed}");
        // A stop restarts from rest, where the fake rests once stopped (0).
        governor.stop();
        governor.command(&[-0.2, 0.5]).expect("after a stop");
        let sent = governor.chain().sent.last().expect("sent")[0];
        assert!((sent + 0.03 * dt).abs() < 1e-9);
    }

    fn rated(mut chain: Fake) -> Fake {
        chain.axes[0].binding.model = ActuatorModel::new("damiao_dm8009p");
        chain.axes[1].binding.model = ActuatorModel::new("damiao_dm4340");
        chain
    }

    #[test]
    fn a_derated_axis_is_held_to_the_derate_and_reported() {
        let mut chain = rated(fake(true));
        let derate = AxisDerate {
            axis: 0,
            over: crate::rail::OverRail {
                rail_volts: 54.0,
                max_volts: 48.0,
            },
            limits: crate::rail::OVER_RAIL,
        };
        chain.derated = vec![derate];
        let fast = AxisLimits {
            max_speed: 1.0,
            ..LIMITS
        };
        let mut governor = Governor::new(chain, vec![fast; 2]).expect("limits");
        assert_eq!(governor.derated(), vec![derate]);
        assert_eq!(
            derate.to_string(),
            "derated: over-rail 54 V > 48 V, held to 0.30 rad/s and 1.5 rad/s², feed-forward at most 50 % of peak"
        );
        let held = governor.limits()[0];
        assert!((held.max_speed - 0.3).abs() < 1e-12);
        assert_eq!(held.max_acceleration, Some(1.5));
        assert_eq!(
            governor.limits()[1],
            fast,
            "the axis in range keeps its limits"
        );
        // Feed-forward torque: at most half the J8009P's 40 N·m peak; the DM4340 as asked.
        governor
            .set_feedforward_limits(&[
                FeedforwardLimit {
                    velocity: None,
                    torque: Some(30.0),
                },
                FeedforwardLimit {
                    velocity: None,
                    torque: Some(30.0),
                },
            ])
            .expect("bounds");
        governor
            .set_feedforward_limits(&[FeedforwardLimit::default(); 2])
            .expect("off");
        // The first bounds are the governor's own, set when it was built: velocity only.
        let bounds = &governor.chain().feedforward_limits;
        assert_eq!(bounds[0][0].torque, None);
        assert_eq!(bounds[0][0].velocity, Some(governor.limits()[0].max_speed));
        assert_eq!(bounds[1][0].torque, Some(20.0));
        assert_eq!(bounds[1][1].torque, Some(30.0));
        assert_eq!(
            bounds[1][0].velocity,
            Some(governor.limits()[0].max_speed),
            "the planned velocity is the governor's, whatever is asked"
        );
        assert_eq!(
            bounds[2][0].torque, None,
            "feed-forward switched off stays off"
        );
        let asked = Feedforward {
            velocity: 0.0,
            torque: -30.0,
            gravity: 0.0,
        };
        governor
            .command_with(&[0.0, 0.5], &[asked; 2])
            .expect("command");
        let sent = &governor.chain().feedforward[0];
        assert!((sent[0].torque + 20.0).abs() < 1e-12);
        assert!((sent[1].torque + 30.0).abs() < 1e-12);
    }

    #[test]
    fn a_chain_with_no_derate_keeps_every_limit() {
        let governor = Governor::new(rated(fake(true)), vec![LIMITS; 2]).expect("limits");
        assert!(governor.derated().is_empty());
        assert_eq!(governor.limits(), &[LIMITS; 2]);
    }

    /// A joint resting past its range that its servo cannot lift (a gravity stop, a weak
    /// servo) while the caller asks it inward: after [`OUTSIDE_STALL`] without progress it is
    /// held where it rests, not driven against its stop, and nothing else stops.
    #[test]
    fn a_joint_outside_that_cannot_come_in_is_held_where_it_rests() {
        let mut chain = fake(true);
        chain.rest = vec![-0.993, 0.5];
        chain.pinned = Some((0, -0.993));
        let (mut governor, clock) = governed(chain);
        for _ in 0..500 {
            clock.advance(MAX_STEP_INTERVAL);
            governor
                .command(&[-0.9, 0.6])
                .expect("a stuck joint is not a fault");
        }
        let sent = governor.chain().sent.last().expect("sent").clone();
        assert!((sent[0] + 0.993).abs() < 1e-9, "still pushed: {}", sent[0]);
        assert!(
            (sent[1] - 0.6).abs() < 1e-9,
            "the other joint follows: {}",
            sent[1]
        );
        assert_eq!(governor.held_outside(), Some(0));
    }

    /// A joint stalled just past its edge (10-28, the Spark's right forearm yaw: 0.021 rad out,
    /// friction holding it against the edge's small error) is given up on while the caller asks
    /// only for the edge, approached again once the caller asks it further in, and never sent
    /// further than half its tracking bound from where it is meanwhile.
    #[test]
    fn a_joint_given_up_on_is_approached_again_when_asked_further_in() {
        let mut chain = fake(true);
        chain.rest = vec![-0.921, 0.5];
        chain.pinned = Some((0, -0.921));
        let (mut governor, clock) = governed(chain);
        for _ in 0..200 {
            clock.advance(MAX_STEP_INTERVAL);
            governor.command(&[-0.9, 0.5]).expect("the edge");
        }
        assert_eq!(governor.held_outside(), Some(0), "stalled at the edge");
        // Asked further in: approached again, within half its tracking bound of where it is.
        clock.advance(MAX_STEP_INTERVAL);
        governor.command(&[-0.6, 0.5]).expect("further in");
        assert_eq!(governor.held_outside(), None, "approached again");
        for _ in 0..20 {
            clock.advance(MAX_STEP_INTERVAL);
            governor.command(&[-0.6, 0.5]).expect("pushed");
            let sent = governor.chain().sent.last().expect("sent")[0];
            assert!(
                (sent + 0.921).abs() <= LIMITS.max_tracking_error / 2.0 + 1e-9,
                "sent {sent} too far from where it rests"
            );
        }
        // The stall breaks: it comes in and follows.
        governor.chain_mut().pinned = None;
        for _ in 0..500 {
            clock.advance(MAX_STEP_INTERVAL);
            governor.command(&[-0.6, 0.5]).expect("comes in");
        }
        let sent = governor.chain().sent.last().expect("sent")[0];
        assert!((sent + 0.6).abs() < 1e-9, "reached its target: {sent}");
        assert_eq!(governor.held_outside(), None);
    }

    /// A joint pushed further out after take-up is not followed out by the lead toward where it
    /// is: the command stays at the interval's edge (refute of the re-approach).
    #[test]
    fn a_joint_pushed_further_out_is_not_led_out() {
        // Taken up outside its range (upper edge 0.9) at 1.0, so the interval reaches 1.0;
        // then pushed to 1.15, within the tracking bound of what is sent.
        let mut chain = fake(true);
        chain.rest = vec![1.0, 0.5];
        let (mut governor, clock) = governed(chain);
        clock.advance(MAX_STEP_INTERVAL);
        governor.chain_mut().pinned = Some((0, 1.0));
        governor.command(&[0.5, 0.5]).expect("taken up outside");
        governor.chain_mut().pinned = Some((0, 1.15));
        for _ in 0..20 {
            clock.advance(MAX_STEP_INTERVAL);
            if governor.command(&[0.5, 0.5]).is_err() {
                break;
            }
            let sent = governor.chain().sent.last().expect("sent")[0];
            assert!(sent <= 1.0 + 1e-9, "led out to {sent}");
        }
    }

    /// The re-approaches of one joint are capped, however often its record is cleared by its
    /// reading crossing the tolerance line.
    #[test]
    fn re_approaches_are_capped() {
        let mut chain = fake(true);
        chain.rest = vec![-0.921, 0.5];
        chain.pinned = Some((0, -0.921));
        let (mut governor, clock) = governed(chain);
        let mut target = -0.9;
        let mut rearmed = 0;
        for _ in 0..(usize::from(MAX_REAPPROACHES) + 3) {
            for _ in 0..150 {
                clock.advance(MAX_STEP_INTERVAL);
                governor.command(&[target, 0.5]).expect("held or pushed");
            }
            assert_eq!(governor.held_outside(), Some(0));
            target += 0.05;
            clock.advance(MAX_STEP_INTERVAL);
            governor.command(&[target, 0.5]).expect("deeper");
            if governor.held_outside().is_none() {
                rearmed += 1;
            }
        }
        assert_eq!(rearmed, usize::from(MAX_REAPPROACHES));
    }

    /// One coming in, however slowly, is never given up on; once inside it is a normal joint.
    #[test]
    fn a_joint_outside_that_comes_in_is_followed_and_never_given_up_on() {
        let mut chain = fake(true);
        chain.rest = vec![-1.05, 0.5];
        let (mut governor, clock) = governed(chain);
        for _ in 0..500 {
            clock.advance(MAX_STEP_INTERVAL);
            governor.command(&[-0.5, 0.5]).expect("comes in");
            assert_eq!(governor.held_outside(), None);
        }
        let sent = governor.chain().sent.last().expect("sent")[0];
        assert!((sent + 0.5).abs() < 1e-9, "reached its target: {sent}");
    }

    // ---- refute pass: attempts to break the outside-progress hold ----

    /// A joint outside its range that has been idle (the caller sent nothing) for longer than
    /// [`OUTSIDE_STALL`] is given up on at its first tick back, though nothing was commanded.
    #[test]
    fn a_pause_in_commands_is_not_counted_as_a_stall() {
        let mut chain = fake(true);
        chain.rest = vec![-0.993, 0.5];
        let (mut governor, clock) = governed(chain);
        clock.advance(MAX_STEP_INTERVAL);
        governor.command(&[-0.5, 0.5]).expect("first");
        clock.advance(Duration::from_secs(3));
        governor.command(&[-0.5, 0.5]).expect("after idle");
        assert_eq!(governor.held_outside(), None, "given up after an idle gap");
    }

    /// A joint that settles a few mrad past its edge while the caller holds the edge (steady
    /// state error) is given up on, then ignores every later inward command for good.
    #[test]
    fn a_joint_sagging_just_past_the_edge_it_holds_is_never_given_up_on() {
        let mut chain = fake(true);
        chain.rest = vec![0.0, 0.5];
        chain.lag = -0.003; // observes 3 mrad short of what it is sent
        let (mut governor, clock) = governed(chain);
        for _ in 0..350 {
            clock.advance(MAX_STEP_INTERVAL);
            governor.command(&[-0.9, 0.5]).expect("hold the edge");
        }
        for _ in 0..500 {
            clock.advance(MAX_STEP_INTERVAL);
            governor.command(&[0.0, 0.5]).expect("inward");
        }
        let sent = governor.chain().sent.last().expect("sent")[0];
        assert!(sent > -0.5, "joint frozen near the edge: {sent}");
    }

    /// Given up: the feed-forward torque and velocity the caller planned still go out with it.
    #[test]
    fn a_joint_given_up_on_is_sent_no_feed_forward() {
        let mut chain = fake(true);
        chain.rest = vec![-0.993, 0.5];
        chain.pinned = Some((0, -0.993));
        let (mut governor, clock) = governed(chain);
        let ff = [Feedforward {
            velocity: 0.2,
            torque: 1.0,
            gravity: 0.0,
        }; 2];
        for _ in 0..500 {
            clock.advance(MAX_STEP_INTERVAL);
            governor.command_with(&[-0.9, 0.5], &ff).expect("ok");
        }
        assert_eq!(governor.held_outside(), Some(0));
        let last = governor.chain().feedforward.last().expect("ff")[0];
        assert!(
            last.torque == 0.0 && last.velocity == 0.0,
            "still pushing: {last:?}"
        );
    }
    #[test]
    fn phase_speed_cap_restores_only_validated_hardware_tracking_and_rail_speeds() {
        let mut chain = rated(fake(true));
        chain.axes[1].motion.speed = 0.4;
        chain.ceilings = vec![(
            1,
            crate::chain::TrackingCeiling {
                speed: 0.2,
                acceleration: Some(2.0),
                rise_s: Some(0.1),
            },
        )];
        chain.derated = vec![AxisDerate {
            axis: 0,
            over: crate::rail::OverRail {
                rail_volts: 54.0,
                max_volts: 48.0,
            },
            limits: crate::rail::OVER_RAIL,
        }];
        let limits = AxisLimits::rated_all(chain.axes(), 1.0).unwrap();
        let mut governor = Governor::new(chain, limits).unwrap();
        let original = governor.limits().to_vec();
        assert!(close(
            &original
                .iter()
                .map(|limit| limit.max_speed)
                .collect::<Vec<_>>(),
            &[0.3, 0.2]
        ));
        governor.set_speed_cap(Some(0.05)).unwrap();
        assert!(close(
            &governor
                .limits()
                .iter()
                .map(|limit| limit.max_speed)
                .collect::<Vec<_>>(),
            &[0.05, 0.05]
        ));
        assert!((governor.derated()[0].limits.max_speed - 0.05).abs() < 1e-12);
        assert!(
            governor
                .chain()
                .feedforward_limits
                .last()
                .unwrap()
                .iter()
                .all(|limit| limit.torque.is_none())
        );
        governor.set_speed_cap(Some(10.0)).unwrap();
        assert_eq!(governor.limits(), original);
        governor.set_speed_cap(None).unwrap();
        assert_eq!(governor.limits(), original);
        assert!((governor.derated()[0].limits.max_speed - 0.3).abs() < 1e-12);
        governor
            .set_feedforward_limits(
                &[FeedforwardLimit {
                    velocity: None,
                    torque: Some(30.0),
                }; 2],
            )
            .unwrap();
        governor.set_speed_cap(Some(0.1)).unwrap();
        governor.set_speed_cap(None).unwrap();
        let accepted = governor.chain().feedforward_limits.last().unwrap();
        assert_eq!(accepted[0].torque, Some(20.0));
        assert_eq!(accepted[1].torque, Some(30.0));
        assert_eq!(
            governor.limits(),
            original,
            "acceleration/jerk/tracking must remain unchanged"
        );
        assert!(governor.chain().sent.is_empty());
        assert_eq!(
            governor.chain().stops,
            0,
            "changing a cap must not issue any motor command"
        );
    }

    #[test]
    fn phase_speed_cap_rejects_invalid_or_active_profiles_and_preserves_faults() {
        let (mut governor, _) = governed(fake(true));
        let accepted = governor.chain().feedforward_limits.len();
        for cap in [0.0, -0.1, f64::NAN, f64::INFINITY] {
            assert!(matches!(
                governor.set_speed_cap(Some(cap)),
                Err(LimitsError::SpeedCap(_))
            ));
        }
        assert_eq!(governor.chain().feedforward_limits.len(), accepted);
        governor.command(&[0.0, 0.5]).unwrap();
        assert!(matches!(
            governor.set_speed_cap(None),
            Err(LimitsError::ActiveProfile)
        ));
        governor.start_at(&[0.0, 0.5]).unwrap();
        governor.set_speed_cap(Some(0.1)).unwrap();
        governor.chain_mut().fail = Some(ChainFailure::Fault);
        assert!(matches!(
            governor.command(&[0.0, 0.5]),
            Err(GovernorError::Faulted { .. })
        ));
        governor.chain_mut().fail = None;
        let commands = governor.chain().sent.len();
        governor.start_at(&[0.0, 0.5]).unwrap();
        governor.set_speed_cap(None).unwrap();
        assert!(governor.is_latched());
        assert!(matches!(
            governor.command(&[0.0, 0.5]),
            Err(GovernorError::Latched)
        ));
        assert_eq!(governor.chain().sent.len(), commands);
    }

    #[test]
    fn rejected_phase_or_torque_bounds_never_replace_accepted_feedforward_state() {
        let (mut governor, _) = governed(fake(true));
        governor
            .set_feedforward_limits(
                &[FeedforwardLimit {
                    velocity: None,
                    torque: Some(2.0),
                }; 2],
            )
            .unwrap();
        governor.set_speed_cap(Some(0.1)).unwrap();
        let capped = governor.limits().to_vec();
        governor.chain_mut().refuse_feedforward = true;
        assert!(matches!(
            governor.set_speed_cap(None),
            Err(LimitsError::Feedforward(_))
        ));
        assert_eq!(governor.limits(), capped);
        assert!(
            governor
                .set_feedforward_limits(&[FeedforwardLimit::default(); 2])
                .is_err()
        );
        governor.chain_mut().refuse_feedforward = false;
        governor.set_speed_cap(None).unwrap();
        let accepted = governor.chain().feedforward_limits.last().unwrap();
        assert!(accepted.iter().all(|limit| limit.torque == Some(2.0)));
        assert!(close(
            &accepted
                .iter()
                .map(|limit| limit.velocity.unwrap())
                .collect::<Vec<_>>(),
            &[0.25, 0.25]
        ));
        assert!(
            governor
                .set_feedforward_limits(&[FeedforwardLimit::default(); 1])
                .is_err()
        );
        governor.set_speed_cap(Some(0.05)).unwrap();
        assert!(
            governor
                .chain()
                .feedforward_limits
                .last()
                .unwrap()
                .iter()
                .all(|limit| limit.torque == Some(2.0))
        );
    }
}
