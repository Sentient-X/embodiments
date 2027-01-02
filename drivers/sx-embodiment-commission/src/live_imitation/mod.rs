//! Attended Bimanual Arm control for the DGX actor protocol. The actor owns inference.
//! This controller owns the governor, support, hand guidance and release for one session.

pub mod policy;

use std::collections::{BTreeMap, BTreeSet};
use std::time::{Duration, Instant};

use sx_embodiment_drivers::dynamics::Scratch;
use sx_embodiment_drivers::guidance::{GuidanceProfile, GuidanceScratch, HandFeelState};
use sx_embodiment_drivers::{
    ActuatorChain, AxisLimits, AxisReading, Clock, CommandRange, CompliantCommand, Dynamics,
    Feedforward, FeedforwardLimit, Governor, MissingReason, Receipt, Reports, Rest,
};

const FRESH: Duration = Duration::from_millis(50);
/// How long an active axis may go without a fresh answer before the session stops. One or two
/// missed answers keep the axis's last position (operator request, policy runs stopped on one
/// late motor reply); a motor silent this long is dead or unplugged.
const MISSED_ANSWER_LIMIT: Duration = Duration::from_millis(300);

/// `--speed 1` leaves each axis at its own commissioned maximum speed. A lower value is an
/// absolute cap in the axis's units per second (rad/s, or m/s for a jaw).
fn speed_cap(speed: f64) -> Option<f64> {
    (speed < 1.0).then_some(speed)
}

#[cfg(test)]
mod speed_cap_tests {
    use super::speed_cap;

    #[test]
    fn full_speed_removes_the_cap_and_lower_values_cap_absolutely() {
        assert_eq!(speed_cap(1.0), None);
        assert_eq!(speed_cap(0.1), Some(0.1));
    }
}
const HOLD_ERROR: f64 = 0.2;
const SUPPORT_WINDOW: Duration = Duration::from_millis(500);
const SUPPORT_SPREAD: f64 = 0.003;
// Stationary B601 Hold feedback measured up to 0.083 N·m on an arm
// axis and 1.74 N on a jaw. These floors apply only to the settling
// window's effort spread; commanded and measured effort caps still apply.
const B601_HOLD_ARM_NOISE_NM: f64 = 0.10;
const B601_HOLD_JAW_NOISE_N: f64 = 2.0;
const ENGAGEMENT_RAMP: Duration = Duration::from_secs(1);
const ACTIVATION_BUDGET: Duration = Duration::from_secs(1);
const GUIDANCE_RAMP: Duration = Duration::from_secs(2);

/// Continuous effort ceilings for hand guidance, in the units of each joint.
///
/// # Errors
/// A torque actuator must have a finite continuous rating.
pub fn continuous_torque_caps<C: ActuatorChain>(chain: &C) -> Result<Vec<f64>, String> {
    let derated = chain.derated();
    chain
        .axes()
        .iter()
        .enumerate()
        .map(|(index, axis)| {
            let rating = axis.binding.model.rating();
            let reduction = axis.binding.reduction;
            let cap = match rating.rated_torque_nm {
                Some(rated) => rated * reduction * 0.8,
                None if axis
                    .binding
                    .bus
                    .command_answer()
                    .is_some_and(|answer| answer.reports_motion) =>
                {
                    return Err(format!("{} has no continuous torque rating", axis.joint));
                }
                None => 0.0,
            };
            if !(cap.is_finite() && cap >= 0.0) {
                return Err("invalid continuous torque rating".into());
            }
            Ok(derated.iter().find(|d| d.axis == index).map_or(cap, |d| {
                cap.min(d.limits.torque_share * rating.peak_torque_nm * reduction)
            }))
        })
        .collect()
}

// Operator-selected standalone B601 ceilings, not changes to motor nameplate ratings.
// Joint-force coordinates (jaws) use the binding reduction to convert motor N·m.
fn operator_b601_torque_caps<C: ActuatorChain>(chain: &C) -> Result<Vec<f64>, String> {
    let mut caps = continuous_torque_caps(chain)?;
    let derated = chain.derated();
    for (index, axis) in chain.axes().iter().enumerate() {
        if !matches!(
            axis.binding.model.wire(),
            "damiao_dm8009p" | "damiao_dm4340" | "damiao_dm4310"
        ) {
            continue;
        }
        let cap = 20.0 * axis.binding.reduction;
        caps[index] = derated.iter().find(|d| d.axis == index).map_or(cap, |d| {
            cap.min(
                d.limits.torque_share
                    * axis.binding.model.rating().peak_torque_nm
                    * axis.binding.reduction,
            )
        });
    }
    Ok(caps)
}

/// Local operator's choices. `held` supplies explicitly measured, mechanically fixed
/// coordinates that the body cannot observe; they are not recorded as measured axes.
#[derive(Clone, Debug)]
pub struct Config {
    pub joints: Vec<String>,
    /// Canonical gripper opening maps, remapped into the opened body's native axis order.
    pub held: BTreeMap<String, f64>,
    pub speed: f64,
    pub share: f64,
    pub damping: f64,
    pub period: Duration,
    pub max_seconds: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Disarmed,
    Hold,
    Teach,
    Policy,
    Fault,
    Released,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Action {
    Engage,
    Teach,
    Hold,
    Stop,
    Release,
    /// Explicit supported-arm exit: brake/hold, then confirm torque release.
    Exit,
}

#[derive(Clone, Debug)]
pub struct Snapshot {
    pub mode: Mode,
    pub measured_at: Instant,
    pub position: Vec<f64>,
    pub velocity: Vec<f64>,
}

/// Read-only diagnostics in the same active-joint order as [`Controller::joints`].
/// Times are host receipt/model-observation instants; motors supply no native clock here.
#[derive(Clone, Copy, Debug, Default)]
pub struct JointDiagnostic {
    pub calculated_gravity_nm: Option<f64>,
    /// Session-local frozen correction estimated from an explicitly accepted settled Hold.
    pub support_offset_nm: Option<f64>,
    /// Requested gravity retained after a completed dispatch, not measured applied torque.
    pub completed_gravity_command_nm: Option<f64>,
    /// Controller position target; a fault brake may hold a different measured position.
    pub position_target_rad: Option<f64>,
    pub feedback_velocity_rad_s: Option<f64>,
    pub feedback_torque_nm: Option<f64>,
    pub model_observed_at: Option<Instant>,
    pub gravity_command_completed_at: Option<Instant>,
    pub feedback_received_at: Option<Instant>,
}

#[derive(Clone, Copy, Debug, Default)]
struct MeasuredMotion {
    velocity: Option<f64>,
    torque: Option<f64>,
    received_at: Option<Instant>,
}

/// Lowest position a jaw may read below its commandable range (finger travel, metres): a jaw
/// squeezing shut reads a little below zero (operator request, 2026-12-24).
pub const JAW_LOWER_BOUND: f64 = -0.01;

impl MeasuredMotion {
    fn from_native(velocity: f64, torque: f64, gain: f64, received_at: Option<Instant>) -> Self {
        let gain_valid = gain.is_finite() && gain != 0.0;
        Self {
            velocity: gain_valid
                .then(|| velocity / gain)
                .filter(|value| value.is_finite()),
            torque: gain_valid
                .then_some(torque * gain)
                .filter(|value| value.is_finite()),
            received_at,
        }
    }
}

/// One contiguous stationary Hold, discarded on movement or a target/load change.
struct SettledSupport {
    began: Option<Instant>,
    last: Option<Instant>,
    count: u32,
    residual: Vec<f64>,
    q_min: Vec<f64>,
    q_max: Vec<f64>,
    torque_min: Vec<f64>,
    torque_max: Vec<f64>,
    target: Vec<f64>,
}

impl SettledSupport {
    fn new(width: usize) -> Self {
        Self {
            began: None,
            last: None,
            count: 0,
            residual: vec![0.0; width],
            q_min: vec![0.0; width],
            q_max: vec![0.0; width],
            torque_min: vec![0.0; width],
            torque_max: vec![0.0; width],
            target: vec![0.0; width],
        }
    }
    fn reset(&mut self) {
        self.began = None;
        self.last = None;
        self.count = 0;
        self.residual.fill(0.0);
    }
    fn ready(&self) -> bool {
        self.count >= 2
            && self.began.zip(self.last).is_some_and(|(first, last)| {
                last.saturating_duration_since(first) >= SUPPORT_WINDOW && last.elapsed() <= FRESH
            })
    }
}

/// Separately calibrated hand-guidance support. None of these settings change the
/// position controller or its calibrated Hold/Replay model.
struct Guidance {
    profile: GuidanceProfile,
    scratch: GuidanceScratch,
    axes: Vec<Option<usize>>,
    required: Vec<bool>,
    q: Vec<f64>,
    torque: Vec<f64>,
    hand_feel: Vec<HandFeelState>,
    applied_torque: Vec<f64>,
    damping: Vec<f64>,
    started: Option<Instant>,
    last: Option<Instant>,
    from: Vec<f64>,
    returning: bool,
}

pub struct Controller<C: ActuatorChain> {
    governor: Governor<C>,
    state: ControllerState,
}

impl<C: ActuatorChain> Controller<C> {
    /// Validate the model and the opened chain without enabling the motors.
    /// Construct the controller without a guidance profile.
    ///
    /// # Errors
    /// See [`Self::with_guidance`].
    pub fn new(chain: C, model: Dynamics, config: Config) -> Result<Self, String> {
        Self::with_guidance(chain, model, config, None)
    }

    /// Configure the optional, independently bound hand-guidance profile.
    /// Bind the governor and read the initial joint state.
    ///
    /// # Errors
    /// Refuses incompatible limits, model, feedback or guidance.
    pub fn with_guidance(
        chain: C,
        model: Dynamics,
        config: Config,
        profile: Option<GuidanceProfile>,
    ) -> Result<Self, String> {
        let limits =
            AxisLimits::rated_all(chain.axes(), config.share).map_err(|error| error.to_string())?;
        let mut governor = Governor::new(chain, limits).map_err(|error| error.to_string())?;
        let mut state = ControllerStep::new_state(&mut governor, model, config, profile.as_ref())?;
        ControllerStep {
            governor: &mut governor,
            state: &mut state,
        }
        .configure_guidance(profile)?;
        Ok(Self { governor, state })
    }

    /// Intersect the standalone guidance session with its assigned action layout before engagement.
    /// # Errors
    /// Rejects an incomplete or invalid layout.
    pub fn set_guided_ranges(&mut self, ranges: Vec<CommandRange>) -> Result<(), String> {
        if self.state.mode != Mode::Disarmed
            || ranges.len() != self.governor.axes().len()
            || ranges
                .iter()
                .zip(self.governor.commandable())
                .any(|(r, n)| r.lower > r.upper || !n.admits(r.lower) || !n.admits(r.upper))
        {
            return Err("invalid standalone guidance ranges".into());
        }
        self.state.guided_ranges = Some(ranges);
        self.controller().observe(false)
    }
    /// Active soft limits in the same column order as the recording and diagnostics.
    pub fn teach_wall_mask(&self) -> u64 {
        if self.state.mode != Mode::Teach {
            return 0;
        }
        self.state
            .active
            .iter()
            .enumerate()
            .fold(0, |mask, (column, &i)| {
                mask | (u64::from(self.state.teach_walls[i].is_some()) << column)
            })
    }

    /// Terminal evidence when a standalone release could not confirm every drive disabled.
    pub fn unconfirmed_release(&self) -> Option<&str> {
        self.state.unconfirmed_release.as_deref()
    }

    fn controller(&mut self) -> ControllerStep<'_, C, sx_embodiment_drivers::MonotonicClock> {
        ControllerStep {
            governor: &mut self.governor,
            state: &mut self.state,
        }
    }

    #[must_use]
    pub fn mode(&self) -> Mode {
        self.state.mode()
    }

    /// One line per axis: the governor's motion limits, for the operator's log.
    #[must_use]
    pub fn limits_report(&self) -> String {
        let number = |value: Option<f64>, places: usize| {
            value.map_or_else(|| "-".to_string(), |v| format!("{v:.places$}"))
        };
        self.governor
            .limits()
            .iter()
            .zip(self.governor.axes())
            .map(|(limit, axis)| {
                format!(
                    "{}: speed {:.3} accel {} jerk {} rise_s {} tracking {:.3}",
                    axis.joint,
                    limit.max_speed,
                    number(limit.max_acceleration, 2),
                    number(limit.max_jerk(), 1),
                    number(limit.acceleration_rise_s, 4),
                    limit.max_tracking_error,
                )
            })
            .collect::<Vec<_>>()
            .join("\n")
    }

    #[must_use]
    pub fn engagement_ready(&self) -> bool {
        self.state.engagement_ready()
    }

    #[must_use]
    pub fn teaching_ready(&self) -> bool {
        self.state.teaching_ready() && self.guidance_handoff_blocker().is_none()
    }

    pub fn guidance_handoff_blocker(&self) -> Option<(&str, f64, f64)> {
        self.state.guidance_handoff_blocker()
    }

    #[must_use]
    pub fn joints(&self) -> Vec<String> {
        joint_names(&self.state, &self.governor)
    }

    /// Fixed-size diagnostic copy without hardware reads, formatting or allocation.
    #[must_use]
    pub fn diagnostics(&self) -> [JointDiagnostic; crate::teach_episode::MAX_AXES] {
        self.state.diagnostics()
    }

    /// Fresh actuator feedback in recorded joint order, in joint N·m or N.
    #[must_use]
    pub fn recording_effort(&self) -> [Option<f64>; crate::teach_episode::MAX_AXES] {
        let now = Instant::now();
        let mut effort = [None; crate::teach_episode::MAX_AXES];
        for (column, &index) in self.state.active.iter().enumerate() {
            let motion = self.state.last_motion[index];
            if motion.received_at.is_some_and(|at| {
                at >= self.state.read_at && now.saturating_duration_since(at) <= FRESH
            }) {
                effort[column] = motion.torque;
            }
        }
        effort
    }

    /// Terminal stop: preserve hold refresh and never resume motion automatically.
    pub fn fault(&mut self, reason: &str) {
        self.controller().fault(reason);
    }

    fn policy_observed(&self, index: usize) -> Option<Instant> {
        self.state.q_received[index]
    }

    fn policy_width(&self) -> usize {
        self.state
            .selected
            .iter()
            .filter(|selected| **selected)
            .count()
    }

    fn policy_axis(&self, axis: &policy::Axis) -> Result<usize, String> {
        let i = self
            .governor
            .axes()
            .iter()
            .position(|a| a.joint == axis.joint)
            .ok_or_else(|| format!("unknown policy joint {}", axis.joint))?;
        let range = self.governor.commandable()[i];
        if !self.state.selected[i]
            || self
                .state
                .guidance
                .as_ref()
                .and_then(|g| g.profile.joint_settings(&axis.joint))
                .is_none()
            || !self.state.active.contains(&i)
            || axis.range.lower >= axis.range.upper
            || !range.admits(axis.range.lower)
            || !range.admits(axis.range.upper)
        {
            return Err(format!(
                "{} is outside configured hand guidance",
                axis.joint
            ));
        }
        let assigned = self
            .state
            .guided_ranges
            .as_ref()
            .ok_or("missing guided ranges")?[i];
        if !assigned.admits(axis.range.lower) || !assigned.admits(axis.range.upper) {
            return Err("policy range exceeds the assignment".into());
        }
        if let Some(settings) = self
            .state
            .guidance
            .as_ref()
            .and_then(|g| g.profile.joint_settings(&axis.joint))
            && let Some([lower, upper]) = settings
                .hand_feel
                .as_ref()
                .and_then(sx_embodiment_drivers::guidance::HandFeel::permitted_position)
            && [axis.range.lower, axis.range.upper].iter().any(|q| {
                !(lower..=upper)
                    .contains(&(settings.coordinate_gain * q + settings.coordinate_offset))
            })
        {
            return Err("policy range exceeds the guidance envelope".into());
        }
        Ok(i)
    }

    fn policy_ready(&self) -> bool {
        self.teaching_ready() && !self.state.guidance.as_ref().is_some_and(|g| g.returning)
    }

    /// A policy may start from an engaged Hold. It does not wait for settled or stationary
    /// support (operator request: remove the settled-support check from the policy path).
    /// Hand guidance and the takeover to it keep `policy_ready`.
    fn policy_start_ready(&self) -> bool {
        self.mode() == Mode::Hold
            && self.state.engagement_ready()
            && !self.state.guidance.as_ref().is_some_and(|g| g.returning)
    }

    fn policy_stationary(&self) -> bool {
        self.state.support_stationary()
    }

    fn policy_tick(&mut self, demand: &policy::Demand) -> Result<Snapshot, String> {
        // Settled support is checked once, when the policy starts (policy_ready). A tick
        // later in Hold no longer re-checks it (operator request, a replay stopped on
        // "policy requires settled, supported Hold" right after it started).
        if !matches!(self.mode(), Mode::Hold | Mode::Policy) {
            return Err("policy requires Hold".into());
        }
        self.controller().advance(None, Some(demand))
    }

    /// Execute one local tick. Any error latches a hold before returning.
    /// # Errors
    /// Returns the latched controller fault or a failed motor exchange.
    pub fn tick(&mut self, action: Option<Action>) -> Result<Snapshot, String> {
        self.controller().tick(action)
    }
}

fn joint_names<C: ActuatorChain, K: Clock>(
    state: &ControllerState,
    governor: &Governor<C, K>,
) -> Vec<String> {
    state
        .active
        .iter()
        .map(|i| governor.axes()[*i].joint.clone())
        .collect()
}

/// The two end positions are independently quantized. Allocate one position code
/// per endpoint using the largest accepted B601 Damiao PMAX, in motor radians.
/// Carry overshoot forward so a series of slightly fast intervals cannot each
/// spend the same allowance. Slow intervals only pay back past excess.
#[derive(Clone, Copy, Default)]
struct TeachEncoderSpeed {
    excess_travel: f64,
}

impl TeachEncoderSpeed {
    fn exceeds(&mut self, travel: f64, dt: f64, speed_limit: f64, reduction: f64) -> bool {
        const TWO_POSITION_CODES: f64 = 2.0 * (2.0 * 12.57) / u16::MAX as f64;
        self.excess_travel = (self.excess_travel + (travel.abs() - speed_limit * dt)).max(0.0);
        self.excess_travel > TWO_POSITION_CODES / reduction
    }
}

#[derive(Clone, Copy)]
struct TeachWall {
    range: CommandRange,
    edge: f64,
    effort: f64,
    preload: f64,
    position: f64,
    encoder_velocity: f64,
    sampled: Instant,
}

impl TeachWall {
    fn update(
        previous: Option<Self>,
        range: CommandRange,
        q: f64,
        velocity: f64,
        axis: &sx_embodiment_drivers::BoundAxis,
        cap: f64,
        sampled: Instant,
    ) -> Self {
        let reduction = axis.binding.reduction;
        let edge = q.clamp(range.lower, range.upper);
        let error = edge - q;
        // Reference elbow stiffness is 2 Nm/rad. Map motor error and effort
        // independently for prismatic jaws, preserving virtual work.
        let return_speed = if axis.is_b601_jaw() { 0.001 } else { 0.02 };
        let previous = previous.filter(|p| p.edge.to_bits() == edge.to_bits() && error != 0.0);
        let dt = previous.map_or(0.0, |p| {
            sampled.saturating_duration_since(p.sampled).as_secs_f64()
        });
        // Native velocity straddles zero by half a motor code even at rest.
        // Resolve slow motion with the higher-resolution position encoder.
        let encoder_velocity = previous.map_or(velocity, |p| {
            (0.03 * p.encoder_velocity + q - p.position) / (0.03 + dt)
        });
        let direction = error.signum();
        let inward_speed = if velocity * direction >= return_speed {
            velocity * direction
        } else {
            encoder_velocity * direction
        };
        let taper = (1.0 - inward_speed / return_speed).clamp(0.0, 1.0);
        let max_effort = (1.5 * reduction).min(0.5 * cap);
        // A pure spring can stop just outside the limit on static friction.
        // Build a bounded bias across successive fresh observations. Unwind it
        // while moving inward at speed and discard it on exit or a side change.
        let preload = previous.map_or(0.0, |p| {
            let dt = dt.min(sx_embodiment_drivers::MAX_STEP_INTERVAL.as_secs_f64());
            let rate = (1.0 - 2.0 * inward_speed / return_speed).clamp(-1.0, 1.0);
            (p.preload + max_effort * dt * rate).clamp(0.0, max_effort)
        });
        let spring = 2.0 * reduction * reduction * error.abs();
        let effort = (spring + preload).min(max_effort).copysign(error) * taper;
        Self {
            range,
            edge,
            effort,
            preload,
            position: q,
            encoder_velocity,
            sampled,
        }
    }
}

#[allow(clippy::struct_excessive_bools)] // Independent motor, support and handoff state.
struct ControllerState {
    teach_walls: Vec<Option<TeachWall>>,
    guided_ranges: Option<Vec<CommandRange>>,
    unconfirmed_release: Option<String>,
    model: Dynamics,
    scratch: Scratch,
    guidance: Option<Guidance>,
    config: Config,
    selected: Vec<bool>,
    active: Vec<usize>,
    model_axes: Vec<Option<usize>>,
    model_fixed: Vec<f64>,
    gravity_required: Vec<bool>,
    model_required: Vec<bool>,
    model_q: Vec<f64>,
    model_tau: Vec<f64>,
    q: Vec<f64>,
    q_received: Vec<Option<Instant>>,
    dq: Vec<f64>,
    target: Vec<f64>,
    gravity: Vec<f64>,
    feedforward: Vec<Feedforward>,
    compliant: Vec<Option<CompliantCommand>>,
    torque_caps: Vec<f64>,
    observed_speed_limits: Vec<f64>,
    teach_encoder_speed: Vec<TeachEncoderSpeed>,
    last: Instant,
    read_at: Instant,
    engaged: bool,
    engagement_started: Option<Instant>,
    engagement_complete: bool,
    support_offset: Vec<f64>,
    settled_support: SettledSupport,
    standalone_b601: bool,
    applied_gravity: Vec<f64>,
    last_motion: Vec<MeasuredMotion>,
    model_observed_at: Option<Instant>,
    gravity_command_completed_at: Option<Instant>,
    hold_problem: Option<String>,
    released_axes: Vec<bool>,
    silent_since: Vec<Option<Instant>>,
    began: Instant,
    mode: Mode,
}

impl ControllerState {
    fn mode(&self) -> Mode {
        self.mode
    }

    fn engagement_ready(&self) -> bool {
        self.engaged
            && !matches!(self.mode, Mode::Fault | Mode::Released)
            && self.engagement_complete
    }

    fn teaching_ready(&self) -> bool {
        self.mode == Mode::Hold
            && self.engagement_ready()
            && self.settled_support.ready()
            && self.support_stationary()
    }

    fn guidance_handoff_blocker(&self) -> Option<(&str, f64, f64)> {
        if !self.standalone_b601 || self.guided_ranges.is_none() || !self.teaching_ready() {
            return None;
        }
        let guidance = self.guidance.as_ref()?;
        guidance
            .axes
            .iter()
            .zip(guidance.profile.settings())
            .find_map(|(index, settings)| {
                let i = (*index)?;
                let cap = settings.torque_limit?;
                let support = self.gravity[i]
                    + self.settled_support.residual[i] / f64::from(self.settled_support.count);
                (self.selected[i]
                    && support.is_finite()
                    && support.abs() > cap
                    && support.abs() <= self.torque_caps[i])
                    .then_some((settings.joint.as_str(), support, cap))
            })
    }

    fn diagnostics(&self) -> [JointDiagnostic; crate::teach_episode::MAX_AXES] {
        let mut result = [JointDiagnostic::default(); crate::teach_episode::MAX_AXES];
        for (column, &index) in self.active.iter().enumerate() {
            let torque_controlled = self.torque_caps[index] > 0.0;
            let motion = self.last_motion[index];
            result[column] = JointDiagnostic {
                calculated_gravity_nm: torque_controlled.then_some(self.gravity[index]),
                support_offset_nm: (torque_controlled
                    && !(self.mode == Mode::Teach && self.guidance.is_some()))
                .then_some(self.support_offset[index]),
                completed_gravity_command_nm: if torque_controlled {
                    self.gravity_command_completed_at
                        .map(|_| self.applied_gravity[index])
                } else {
                    None
                },
                position_target_rad: Some(self.target[index]),
                feedback_velocity_rad_s: motion.velocity,
                feedback_torque_nm: motion.torque,
                model_observed_at: self.model_observed_at,
                gravity_command_completed_at: self.gravity_command_completed_at,
                feedback_received_at: motion.received_at,
            };
        }
        result
    }

    fn support_stationary(&self) -> bool {
        self.active
            .iter()
            .all(|index| self.dq[*index].is_finite() && self.dq[*index].abs() <= 0.05)
            && self
                .active
                .iter()
                .filter(|index| self.selected[**index])
                .all(|index| {
                    let motion = self.last_motion[*index];
                    motion.received_at.is_some_and(|at| at.elapsed() <= FRESH)
                        && motion.velocity.is_some_and(|v| v.abs() <= 0.05)
                        && motion.torque.is_some_and(f64::is_finite)
                })
    }
}

struct ControllerStep<'a, C: ActuatorChain, K: Clock> {
    governor: &'a mut Governor<C, K>,
    state: &'a mut ControllerState,
}

impl<C: ActuatorChain, K: Clock> ControllerStep<'_, C, K> {
    /// Validate every control/model input and read the complete state before enabling.
    ///
    /// # Errors
    /// Unknown, unsupported or unobserved joints, model coverage, and unsafe limits.
    // Keep the complete pre-enable refusal pass together; none of it sends a goal.
    #[allow(clippy::too_many_lines)]
    fn new_state(
        governor: &mut Governor<C, K>,
        model: Dynamics,
        config: Config,
        guidance: Option<&GuidanceProfile>,
    ) -> Result<ControllerState, String> {
        let chain = &*governor;
        if !(config.speed.is_finite()
            && config.speed > 0.0
            && config.speed <= 1.0
            && config.damping.is_finite()
            && config.damping > 0.0
            && config.max_seconds.is_finite()
            && config.max_seconds > 0.0
            && config.period >= Duration::from_nanos(6_666_667)
            && config.period <= FRESH)
        {
            return Err(
                "speed must be in (0,1], damping/duration positive; period 6.666667..50 ms".into(),
            );
        }
        let names: BTreeSet<_> = config.joints.iter().collect();
        if names.is_empty() || names.len() != config.joints.len() {
            return Err("--joints must contain unique selected joints".into());
        }
        let unavailable: BTreeSet<_> = chain.unavailable().into_iter().collect();
        let active: Vec<_> = (0..chain.axes().len())
            .filter(|i| !unavailable.contains(i))
            .collect();
        if active.is_empty() || active.len() > crate::teach_episode::MAX_AXES {
            return Err("the recorder requires 1..32 in-service axes".into());
        }
        for name in &config.joints {
            let index = chain
                .axes()
                .iter()
                .position(|a| &a.joint == name)
                .ok_or_else(|| format!("unknown selected joint {name}"))?;
            let axis = &chain.axes()[index];
            if unavailable.contains(&index) {
                return Err(format!("{name} is unavailable for guidance"));
            }
            if axis.gripper
                && !(axis
                    .binding
                    .bus
                    .command_answer()
                    .is_some_and(|answer| answer.reports_motion)
                    && guidance
                        .and_then(|profile| profile.joint_settings(name))
                        .is_some_and(sx_embodiment_drivers::JointSettings::uses_encoder_assist))
            {
                return Err(format!("{name} has no commissioned jaw guidance"));
            }
        }
        let selected: Vec<_> = chain
            .axes()
            .iter()
            .map(|a| names.contains(&a.joint))
            .collect();
        for (name, value) in &config.held {
            if !value.is_finite() {
                return Err(format!("non-finite held coordinate {name}"));
            }
            if let Some(index) = chain.axes().iter().position(|a| &a.joint == name) {
                if !unavailable.contains(&index) {
                    return Err(format!(
                        "{name} is observable; do not override it with --held"
                    ));
                }
                if !chain.axes()[index].admits(*value) {
                    return Err(format!("held coordinate {name} is out of range"));
                }
            } else if !model.tree().joints().iter().any(|a| &a.name == name) {
                return Err(format!("unknown held coordinate {name}"));
            }
        }
        // Share and tracking ceilings govern commands; --speed caps positioning.
        // Measured motion is checked against hardware and physical rail derates.
        let derated = chain.derated();
        let hardware_limits =
            AxisLimits::rated_all(chain.axes(), 1.0).map_err(|e| e.to_string())?;
        let observed_speed_limits = hardware_limits
            .iter()
            .enumerate()
            .map(|(index, rated)| {
                let speed = rated.max_speed;
                derated
                    .iter()
                    .find(|d| d.axis == index)
                    .map_or(speed, |d| speed.min(d.limits.max_speed))
            })
            .collect();
        let standalone_b601 = chain
            .axes()
            .iter()
            .any(sx_embodiment_drivers::BoundAxis::is_b601_jaw);
        let torque_caps = if standalone_b601 {
            operator_b601_torque_caps(chain)?
        } else {
            continuous_torque_caps(chain)?
        };

        let width = chain.axes().len();
        let model_required: Vec<_> = model
            .tree()
            .joints()
            .iter()
            .map(|coordinate| {
                active.iter().any(|&index| {
                    torque_caps[index] > 0.0
                        && model.gravity_depends_on(&chain.axes()[index].joint, &coordinate.name)
                })
            })
            .collect();
        let mut model_axes = Vec::new();
        let mut model_fixed = Vec::new();
        for (model_index, joint) in model.tree().joints().iter().enumerate() {
            let index = chain.axes().iter().position(|a| a.joint == joint.name);
            // An out-of-service actuator can still provide live encoder feedback.
            // Only coordinates absent from the chain require a fixed model value.
            let fixed = if index.is_none() {
                if let Some(value) = config.held.get(&joint.name) {
                    *value
                } else if model_required[model_index] {
                    return Err(format!(
                        "{} is unobserved: supply its measured, mechanically fixed --held coordinate",
                        joint.name
                    ));
                } else {
                    joint
                        .limits
                        .map_or(0.0, |[low, high]| 0.0_f64.clamp(low, high))
                }
            } else {
                joint
                    .limits
                    .map_or(0.0, |[low, high]| 0.0_f64.clamp(low, high))
            };
            if let Some([low, high]) = joint.limits
                && index.is_none()
                && !(low..=high).contains(&fixed)
            {
                return Err(format!("held {} is out of model range", joint.name));
            }
            model_axes.push(index);
            model_fixed.push(fixed);
        }
        for &index in &active {
            if !model_axes.contains(&Some(index)) {
                return Err(format!(
                    "{} is absent from the dynamics model",
                    chain.axes()[index].joint
                ));
            }
        }
        // Only coordinates affecting controlled torque axes are observation dependencies.
        // Isolated branches cannot block this side's gravity compensation.
        let gravity_required = chain
            .axes()
            .iter()
            .map(|axis| {
                model
                    .tree()
                    .joints()
                    .iter()
                    .position(|joint| joint.name == axis.joint)
                    .is_some_and(|index| model_required[index])
            })
            .collect();
        let model_width = model_axes.len();
        let scratch = model.scratch();
        governor
            .set_speed_cap(speed_cap(config.speed))
            .map_err(|e| e.to_string())?;
        let ff_limits: Vec<_> = torque_caps
            .iter()
            .map(|cap| FeedforwardLimit {
                velocity: Some(0.0),
                torque: Some(*cap),
            })
            .collect();
        governor
            .set_feedforward_limits(&ff_limits)
            .map_err(|e| e.to_string())?;
        let now = Instant::now();
        let mut state = ControllerState {
            teach_walls: vec![None; width],
            guided_ranges: None,
            unconfirmed_release: None,
            model,
            scratch,
            guidance: None,
            config,
            selected,
            active,
            model_axes,
            model_fixed,
            gravity_required,
            model_required,
            model_q: vec![0.0; model_width],
            model_tau: vec![0.0; model_width],
            q: vec![0.0; width],
            q_received: vec![None; width],
            dq: vec![0.0; width],
            target: vec![0.0; width],
            gravity: vec![0.0; width],
            feedforward: vec![Feedforward::default(); width],
            compliant: vec![None; width],
            torque_caps,
            observed_speed_limits,
            teach_encoder_speed: vec![TeachEncoderSpeed::default(); width],
            last: now,
            read_at: now,
            engaged: false,
            engagement_started: None,
            engagement_complete: false,
            support_offset: vec![0.0; width],
            settled_support: SettledSupport::new(width),
            standalone_b601,
            applied_gravity: vec![0.0; width],
            last_motion: vec![MeasuredMotion::default(); width],
            model_observed_at: None,
            gravity_command_completed_at: None,
            hold_problem: None,
            released_axes: vec![false; width],
            silent_since: vec![None; width],
            began: now,
            mode: Mode::Disarmed,
        };
        let mut this = ControllerStep {
            governor,
            state: &mut state,
        };
        this.observe(false)?;
        this.state.target.copy_from_slice(&this.state.q);
        this.compute_gravity()?;
        this.fill_compliant();
        this.governor
            .chain()
            .validate_compliant(
                &this.state.target,
                &this.state.feedforward,
                &this.state.compliant,
            )
            .map_err(|e| e.to_string())?;
        this.state.last = Instant::now();
        Ok(state)
    }

    fn configure_guidance(&mut self, profile: Option<GuidanceProfile>) -> Result<(), String> {
        let Some(profile) = profile else {
            return Ok(());
        };
        for name in &self.state.config.joints {
            if profile.joint_settings(name).is_none() {
                return Err(format!(
                    "guidance profile does not cover selected joint {name}"
                ));
            }
        }
        let mut mapping = Vec::new();
        let mut required = Vec::new();
        let mut damping = vec![self.state.config.damping; self.state.q.len()];
        for (coordinate, settings) in profile.tree().joints().iter().zip(profile.settings()) {
            if !self
                .state
                .model
                .tree()
                .joints()
                .iter()
                .any(|j| j.name == coordinate.name)
            {
                return Err(format!(
                    "guidance profile names unknown physical joint {}",
                    coordinate.name
                ));
            }
            let needed = self
                .state
                .config
                .joints
                .iter()
                .any(|joint| profile.gravity_depends_on(joint, &coordinate.name));
            let axis = self
                .governor
                .axes()
                .iter()
                .position(|a| a.joint == coordinate.name);
            if needed && axis.is_none() {
                return Err(format!(
                    "guidance coordinate {} is unobserved",
                    coordinate.name
                ));
            }
            if let Some(index) = axis {
                self.state.gravity_required[index] |= needed;
                damping[index] = settings.damping;
            }
            mapping.push(axis);
            required.push(needed);
        }
        let width = mapping.len();
        let scratch = profile.scratch();
        self.state.guidance = Some(Guidance {
            profile,
            scratch,
            axes: mapping,
            required,
            q: vec![0.0; width],
            torque: vec![0.0; width],
            hand_feel: vec![HandFeelState::default(); width],
            applied_torque: vec![0.0; self.state.q.len()],
            damping,
            started: None,
            last: None,
            from: vec![0.0; self.state.q.len()],
            returning: false,
        });
        // Validate the actual guiding damping through the driver before enabling.
        let mut commands = self.state.compliant.clone();
        if let Some(guidance) = &self.state.guidance {
            for (index, command) in commands.iter_mut().enumerate() {
                if self.state.selected[index] {
                    *command = Some(CompliantCommand::Guided {
                        damping: guidance.damping[index],
                    });
                }
            }
        }
        self.governor
            .chain()
            .validate_compliant(&self.state.target, &self.state.feedforward, &commands)
            .map_err(|error| error.to_string())?;
        self.state.last = Instant::now();
        Ok(())
    }

    /// Terminal stop: preserve hold refresh and never resume motion automatically.
    pub fn fault(&mut self, _reason: &str) {
        self.state.settled_support.reset();
        self.state.engagement_started = None;
        self.state.engagement_complete = false;
        if matches!(self.state.mode, Mode::Disarmed | Mode::Released) {
            self.state.mode = Mode::Fault;
            return;
        }
        if self.state.mode != Mode::Fault {
            self.establish_hold();
        }
        self.state.mode = Mode::Fault;
    }

    /// Execute one local tick. Any error latches a hold before returning.
    ///
    /// # Errors
    /// Bad/missing state, control deadline, unsafe command or motor response.
    pub fn tick(&mut self, action: Option<Action>) -> Result<Snapshot, String> {
        let result = self.advance(action, None);
        if let Err(reason) = &result
            && self.state.unconfirmed_release.is_none()
        {
            self.fault(reason);
        }
        result
    }

    // Explicit transitions and their dispatch stay in one state-machine match.
    #[allow(clippy::too_many_lines)]
    fn advance(
        &mut self,
        action: Option<Action>,
        demand: Option<&policy::Demand>,
    ) -> Result<Snapshot, String> {
        if let Some(reason) = self.state.unconfirmed_release.as_ref() {
            return Err(reason.clone());
        }
        if self.state.mode == Mode::Released {
            return Ok(self.snapshot());
        }
        let action = if action == Some(Action::Exit) {
            self.fault("operator Ctrl-C: stop and release");
            Some(Action::Release)
        } else {
            action
        };
        if action == Some(Action::Release) {
            if !matches!(self.state.mode, Mode::Hold | Mode::Fault | Mode::Disarmed) {
                return Err("hold before releasing torque".into());
            }
            self.state.settled_support.reset();
            self.state.engagement_started = None;
            self.state.engagement_complete = false;
            let stop = self.governor.stop();
            if self.state.guided_ranges.is_some()
                && !stop
                    .clone()
                    .prove()
                    .is_ok_and(|proof| proof.observed_disabled() && proof.faults().is_empty())
            {
                let reason = if stop.is_proven()
                    && stop.faults.is_empty()
                    && stop.unreached.is_empty()
                    && stop.held.is_empty()
                    && !stop.unobserved.is_empty()
                {
                    format!(
                        "release unconfirmed: disable replies received but torque state could not be verified for CAN IDs {:?}",
                        stop.unobserved
                    )
                } else {
                    format!("release unconfirmed: {stop:?}")
                };
                self.state.mode = Mode::Fault;
                self.state.unconfirmed_release = Some(reason.clone());
                return Err(reason);
            }
            self.state.mode = Mode::Released;
            if !stop.unproven.is_empty() || !stop.unreached.is_empty() {
                return Err(format!("release unproven: {stop:?}"));
            }
            return Ok(self.snapshot());
        }
        if self.state.mode == Mode::Fault {
            if !self.state.engaged {
                return Ok(self.snapshot());
            }
            let receipt = match self.governor.keep_holding() {
                Ok(receipt) => receipt,
                Err(error) => {
                    let missing = Receipt {
                        evidence: sx_embodiment_drivers::Evidence::DispatchAttempted,
                        observed: sx_embodiment_drivers::Axes::new(),
                        feedback: sx_embodiment_drivers::Axes::new(),
                    };
                    self.monitor_hold(&missing);
                    return Err(error.to_string());
                }
            };
            self.monitor_hold(&receipt);
            let receipt = self.fill_stale(receipt)?;
            let receipt = self.fill_stale(receipt)?;
            self.check_feedback(&receipt, false)?;
            if let Some(problem) = self.state.hold_problem.take() {
                return Err(problem);
            }
            self.state.last = Instant::now();
            return Ok(self.snapshot());
        }
        self.state.last = Instant::now();
        self.observe(self.state.mode != Mode::Disarmed)?;
        if self.state.standalone_b601
            && self.state.engaged
            && matches!(self.state.mode, Mode::Teach | Mode::Hold)
            && self.state.active.iter().any(|&index| {
                (!self.uses_teach_wall(index) || action == Some(Action::Hold))
                    && self.needs_recovery(index)
            })
        {
            self.begin_limit_recovery()?;
        }
        self.compute_gravity()?;
        if self.state.mode == Mode::Hold && !self.state.support_stationary() {
            self.state.settled_support.reset();
        }
        if demand.is_some() && self.state.mode == Mode::Hold {
            // Settled support is checked once, when the policy starts (policy_ready). The
            // first dispatch no longer repeats it (operator request, a replay stopped on
            // "lost settled support before first policy dispatch").
            if self.state.guidance.as_ref().is_some_and(|g| g.returning) {
                return Err("hand guidance is still returning to Hold".into());
            }
            self.state.mode = Mode::Policy;
        }
        if action == Some(Action::Stop) {
            return Err("operator Stop: live imitation ended".into());
        }
        // No session duration limit (operator request, 2026-12-24): an attended session ran past
        // an hour and was stopped by `max_seconds`. The field stays for the sx-teach binary.
        match action {
            Some(Action::Engage) if self.state.mode == Mode::Disarmed => {
                self.state.mode = Mode::Hold;
                self.state.engaged = true;
                self.state.engagement_started = None;
                self.state.engagement_complete = false;
                self.state.settled_support.reset();
                self.state.began = Instant::now();
                self.activate().map_err(|error| {
                    format!(
                        "engagement failed after {:.3} ms: {error}",
                        self.state.began.elapsed().as_secs_f64() * 1000.0
                    )
                })?;
            }
            Some(Action::Teach) if self.state.guidance_handoff_blocker().is_some() => {
                // Keep refreshing the existing powered Hold while the handoff exceeds the
                // verified guidance budget. A later handoff still requires an operator key.
            }
            Some(Action::Teach) if self.state.mode == Mode::Hold => {
                if self.state.guided_ranges.is_some() {
                    if !self.state.teaching_ready() {
                        return Err(
                            "hand guidance requires settled measured support in Hold".into()
                        );
                    }
                    self.accept_settled_support()?;
                    for &index in &self.state.active {
                        if !self.state.selected[index] {
                            continue;
                        }
                        let torque = self.state.feedforward[index].gravity;
                        let joint = &self.governor.axes()[index].joint;
                        if self
                            .state
                            .guidance
                            .as_ref()
                            .and_then(|guide| guide.profile.joint_settings(joint))
                            .and_then(|settings| settings.torque_limit)
                            .is_some_and(|limit| torque.abs() > limit)
                        {
                            return Err(format!(
                                "{joint} measured support exceeds its guidance cap"
                            ));
                        }
                        self.state.applied_gravity[index] = torque;
                    }
                } else if self.state.guidance.is_none() && self.state.teaching_ready() {
                    self.accept_settled_support()?;
                }
                self.state.target.copy_from_slice(&self.state.q);
                self.state.settled_support.reset();
                self.state.mode = Mode::Teach;
                if self.state.standalone_b601
                    && self
                        .state
                        .active
                        .iter()
                        .any(|&index| !self.uses_teach_wall(index) && self.needs_recovery(index))
                {
                    self.begin_limit_recovery()?;
                    self.compute_gravity()?;
                } else if let Some(guidance) = &mut self.state.guidance {
                    let now = Instant::now();
                    guidance.returning = false;
                    guidance.started = Some(now);
                    guidance.last = Some(now);
                    guidance.from.copy_from_slice(&self.state.applied_gravity);
                    guidance
                        .applied_torque
                        .copy_from_slice(&self.state.applied_gravity);
                    guidance.hand_feel.fill(HandFeelState::default());
                    self.state.teach_walls.fill(None);
                    self.compute_gravity()?;
                }
            }
            Some(Action::Hold) if !matches!(self.state.mode, Mode::Disarmed) => {
                self.state.settled_support.reset();
                // No second speed check here (operator request): the operator side already refuses a
                // hand-back while the arm is moving, and joint speed reads in steps of 0.029 rad/s, so
                // a still arm read 0.059 about one tick in 40 and ended the session at random.
                let leaving_guidance =
                    self.state.mode == Mode::Teach && self.state.guidance.is_some();
                let pause_began = Instant::now();
                self.establish_hold();
                if let Some(problem) = self.state.hold_problem.take() {
                    return Err(problem);
                }
                self.observe(false)?;
                self.state.mode = Mode::Hold;
                if leaving_guidance {
                    let guidance = self.state.guidance.as_mut().expect("guidance selected");
                    let now = Instant::now();
                    guidance.started = Some(now);
                    guidance.last = Some(now);
                    guidance.from.copy_from_slice(&self.state.applied_gravity);
                    guidance.returning = true;
                }
                self.compute_gravity()?;
                self.state.last = Instant::now();
                self.state.target.copy_from_slice(&self.state.q);
                self.governor
                    .start_at(&self.state.q)
                    .map_err(|e| e.to_string())?;
                self.governor
                    .set_speed_cap(speed_cap(self.state.config.speed))
                    .map_err(|e| e.to_string())?;
                // Braking intentionally blocks while retaining the previous support.
                // Resume the ramp from that support, without catching up in one frame.
                if let Some(started) = self.state.engagement_started.as_mut() {
                    *started += pause_began.elapsed();
                }
                self.state.mode = Mode::Hold;
            }
            _ => {}
        }
        match self.state.mode {
            Mode::Teach => {
                for &index in &self.state.active {
                    if !self.state.selected[index]
                        && !self.releases_gripper(index)
                        && (self.state.q[index] - self.state.target[index]).abs() > HOLD_ERROR
                    {
                        return Err(format!(
                            "{} moved away from its held target",
                            self.governor.axes()[index].joint
                        ));
                    }
                }
                self.fill_compliant();
                let applied = self.governor.chain_mut().command_compliant(
                    &self.state.target,
                    &self.state.feedforward,
                    &self.state.compliant,
                );
                let receipt = applied.map_err(|error| error.to_string())?;
                self.remember_support();
                let receipt = self.fill_stale(receipt)?;
                self.check_feedback(&receipt, true)?;
                // Teach has delivered full support; returning to Hold must not
                // restart an earlier engagement ramp or block replay/gripper keys.
                self.state.engagement_complete = true;
            }
            Mode::Hold | Mode::Policy => {
                if self.state.mode == Mode::Policy {
                    demand
                        .ok_or("missing local policy target")?
                        .apply(&self.state.q, &mut self.state.target)?;
                }
                let support_scale = self.scale_engagement_support();
                if let Some(policy) = demand {
                    policy.check(&self.state.q)?;
                }
                let receipt = self
                    .governor
                    .command_with(&self.state.target, &self.state.feedforward)
                    .map_err(|e| e.to_string())?;
                self.remember_support();
                // Start after the first command returns: watchdog setup/enable time
                // must not consume the zero-to-full support ramp.
                self.state
                    .engagement_started
                    .get_or_insert_with(Instant::now);
                self.state.engagement_complete |= support_scale >= 1.0;
                let receipt = self.fill_stale(receipt)?;
                let receipt = self.fill_stale(receipt)?;
                let receipt = self.fill_stale(receipt)?;
                self.check_feedback(&receipt, false)?;
                if let Some(policy) = demand {
                    policy.check(&receipt.observed)?;
                }
                if self.state.mode == Mode::Hold && support_scale >= 1.0 {
                    self.accumulate_settled_support(&receipt);
                } else {
                    self.state.settled_support.reset();
                }
            }
            Mode::Disarmed | Mode::Fault | Mode::Released => {}
        }
        Ok(self.snapshot())
    }

    fn uses_teach_wall(&self, index: usize) -> bool {
        self.state.mode == Mode::Teach
            && self.state.standalone_b601
            && self.state.engaged
            && self.state.selected[index]
            && self.state.guidance.is_some()
    }

    fn can_recover_position(&self, index: usize) -> bool {
        self.state.standalone_b601
            && self.state.engaged
            && self.state.active.contains(&index)
            && matches!(self.state.mode, Mode::Teach | Mode::Hold)
    }

    fn recovery_range(&self, index: usize) -> CommandRange {
        let mut range = self.governor.commandable()[index];
        if let Some(assigned) = self.state.guided_ranges.as_ref().map(|r| r[index]) {
            range.lower = range.lower.max(assigned.lower);
            range.upper = range.upper.min(assigned.upper);
        }
        if matches!(self.state.mode, Mode::Teach)
            && let Some(settings) = self
                .state
                .guidance
                .as_ref()
                .and_then(|g| g.profile.joint_settings(&self.governor.axes()[index].joint))
            && let Some([lower, upper]) = settings
                .hand_feel
                .as_ref()
                .and_then(sx_embodiment_drivers::guidance::HandFeel::permitted_position)
        {
            let ends = [
                (lower - settings.coordinate_offset) / settings.coordinate_gain,
                (upper - settings.coordinate_offset) / settings.coordinate_gain,
            ];
            range.lower = range.lower.max(ends[0].min(ends[1]) + 1e-6);
            range.upper = range.upper.min(ends[0].max(ends[1]) - 1e-6);
        }
        range
    }

    /// Whether a joint's reading is past its recovery range. A jaw may read down to
    /// `JAW_LOWER_BOUND`: squeezing shut reads a little below zero (operator request, 2026-12-24).
    fn needs_recovery(&self, index: usize) -> bool {
        let mut range = self.recovery_range(index);
        if self.governor.axes()[index].gripper {
            range.lower = range.lower.min(JAW_LOWER_BOUND);
        }
        !range.admits(self.state.q[index])
    }

    fn begin_limit_recovery(&mut self) -> Result<(), String> {
        let named: Vec<String> = self
            .state
            .active
            .iter()
            .filter(|&&index| self.needs_recovery(index))
            .map(|&index| {
                format!(
                    "{} read {:.6}",
                    self.governor.axes()[index].joint,
                    self.state.q[index]
                )
            })
            .collect();
        Err(format!(
            "local policy does not authorize automatic limit recovery ({})",
            named.join(", ")
        ))
    }
    #[allow(clippy::too_many_lines)] // Process feedback in one pass across all axes.
    fn observe(&mut self, check_speed: bool) -> Result<(), String> {
        let before = Instant::now();
        let readings = self.governor.read_positions();
        let now = Instant::now();
        if now.duration_since(before) > FRESH {
            return Err("joint read exceeded 50 ms".into());
        }
        let dt = now
            .saturating_duration_since(self.state.read_at)
            .as_secs_f64()
            .max(1e-6);
        if readings.len() != self.state.q.len() {
            return Err("incomplete body reading".into());
        }
        for (index, reading) in readings.iter().enumerate() {
            let axis = &self.governor.axes()[index];
            let active = self.state.active.contains(&index);
            let received = match reading {
                AxisReading::Fresh { received, .. } => Some(*received),
                _ => None,
            };
            let value = match reading {
                AxisReading::Fresh { position, received }
                    if position.is_finite()
                        && now.saturating_duration_since(*received) <= FRESH =>
                {
                    if !active
                        && let Some(fixed) = self.state.config.held.get(&axis.joint)
                        && (position - fixed).abs() > 0.02
                    {
                        return Err(format!("fixed {} moved", axis.joint));
                    }
                    self.state.silent_since[index] = None;
                    *position
                }
                _ if !active => {
                    if let Some(fixed) = self.state.config.held.get(&axis.joint) {
                        *fixed
                    } else if !self.state.gravity_required[index] {
                        // This coordinate is not measured here and is never recorded or
                        // commanded. Any in-range value gives the same gravity torques.
                        let range = self.governor.commandable()[index];
                        self.state.q[index].clamp(range.lower, range.upper)
                    } else {
                        return Err(format!("{} has no fresh passive-joint reading", axis.joint));
                    }
                }
                AxisReading::Missing(MissingReason::Stale) => {
                    let began = *self.state.silent_since[index].get_or_insert(now);
                    if now.duration_since(began) >= MISSED_ANSWER_LIMIT {
                        return Err(format!(
                            "{} gave no fresh answer for {} ms",
                            axis.joint,
                            MISSED_ANSWER_LIMIT.as_millis()
                        ));
                    }
                    self.state.q[index]
                }
                _ => {
                    return Err(format!(
                        "{} has no fresh fault-free reading: {reading:?}",
                        axis.joint
                    ));
                }
            };
            let value = if self.governor.commandable()[index].lower == 0.0 {
                axis.b601_closed_jaw_position(value)
            } else {
                value
            };
            // A reading past the command range never ends a session (li-v17.75.7,
            // operator request): a jaw squeezing shut reads a millimetre below zero.
            // The governor clamps what is commanded to the range.
            if active
                && let Some(mut range) = self
                    .state
                    .guided_ranges
                    .as_ref()
                    .map(|r| r[index])
                // A jaw squeezing shut reads a little below zero: for the jaws the reading may go
                // down to JAW_LOWER_BOUND (operator request, 2026-12-24). What is commanded stays
                // inside the commandable range.
                && {
                    if axis.gripper {
                        range.lower = range.lower.min(JAW_LOWER_BOUND);
                    }
                    true
                }
                && !range.admits(value)
                && self.state.engaged
                && !self.can_recover_position(index)
            {
                return Err(format!(
                    "{} is outside the station action layout: observed {value:.6}, allowed [{:.6}, {:.6}]",
                    axis.joint, range.lower, range.upper
                ));
            }
            let travel = value - self.state.q[index];
            let speed_limit = self.observed_speed_limit(index);
            let checking = check_speed && active && Self::enforce_observed_speed(index);
            let guided_arm = checking && self.uses_teach_wall(index) && !axis.gripper;
            let sample_dt = if guided_arm {
                let interval = received
                    .zip(self.state.q_received[index])
                    .and_then(|(at, previous)| at.checked_duration_since(previous))
                    .filter(|interval| !interval.is_zero() && *interval <= FRESH)
                    .ok_or_else(|| {
                        format!("{} has no fresh increasing encoder interval", axis.joint)
                    })?;
                interval.as_secs_f64()
            } else {
                dt
            };
            self.state.dq[index] = if check_speed && active {
                travel / sample_dt
            } else {
                0.0
            };
            let exceeds = if guided_arm {
                self.state.teach_encoder_speed[index].exceeds(
                    travel,
                    sample_dt,
                    speed_limit,
                    axis.binding.reduction,
                )
            } else {
                self.state.teach_encoder_speed[index] = TeachEncoderSpeed::default();
                checking && self.state.dq[index].abs() > speed_limit
            };
            if exceeds {
                let receive_dt = received.zip(self.state.q_received[index]).map_or_else(
                    || "unavailable".to_owned(),
                    |(current, previous)| {
                        format!(
                            "{:.6}",
                            current.saturating_duration_since(previous).as_secs_f64()
                        )
                    },
                );
                return Err(format!(
                    "{} exceeds observed speed limit: {:.6} rad/s > {:.6} rad/s; previous={:.9}, current={:.9}, delta={:.9} rad, batch_dt={dt:.6} s, host_receive_dt={receive_dt} s",
                    axis.joint,
                    self.state.dq[index].abs(),
                    speed_limit,
                    self.state.q[index],
                    value,
                    value - self.state.q[index],
                ));
            }
            self.state.q[index] = value;
            self.state.q_received[index] = received;
        }
        self.state.read_at = now;
        Ok(())
    }

    fn compute_gravity(&mut self) -> Result<(), String> {
        let guiding = self.state.mode == Mode::Teach && self.state.guidance.is_some();
        // Held, nonselected axes can still depend on a guided joint's position.
        // Refresh their normal model every tick, then overlay selected guidance.
        for (i, axis) in self.state.model_axes.iter().enumerate() {
            self.state.model_q[i] = if self.state.model_required[i] {
                axis.map_or(self.state.model_fixed[i], |index| self.state.q[index])
            } else {
                self.state.model_fixed[i]
            };
        }
        self.state
            .model
            .gravity_torque_into(
                &self.state.model_q,
                &mut self.state.scratch,
                &mut self.state.model_tau,
            )
            .map_err(|e| e.to_string())?;
        self.state.gravity.fill(0.0);
        for (i, axis) in self.state.model_axes.iter().enumerate() {
            if let Some(index) = *axis {
                self.state.gravity[index] = self.state.model_tau[i];
            }
        }
        self.state.model_observed_at = Some(self.state.read_at);
        for &index in &self.state.active {
            let torque = self.state.gravity[index];
            if self.state.torque_caps[index] == 0.0 {
                self.state.gravity[index] = 0.0;
                self.state.feedforward[index] = Feedforward::default();
                continue;
            }
            if guiding && self.state.selected[index] {
                continue;
            }
            if !torque.is_finite() || torque.abs() > self.state.torque_caps[index] {
                return Err(format!(
                    "{} gravity torque exceeds continuous cap",
                    self.governor.axes()[index].joint
                ));
            }
        }
        self.apply_support_offset()?;
        if guiding {
            return self.compute_guidance();
        }
        if self
            .state
            .guidance
            .as_ref()
            .is_some_and(|guide| guide.returning)
        {
            self.blend_guidance_support();
        }
        Ok(())
    }

    fn update_teach_walls(&mut self) -> Result<(), String> {
        for &index in &self.state.active {
            if !self.uses_teach_wall(index) {
                continue;
            }
            let range = self.recovery_range(index);
            if !range.lower.is_finite() || !range.upper.is_finite() || range.lower >= range.upper {
                return Err(format!(
                    "{} has an empty Teach interval",
                    self.governor.axes()[index].joint
                ));
            }
            let q = self.state.q[index];
            if q > range.lower && q < range.upper {
                if self.state.teach_walls[index].take().is_some() {
                    self.state.guidance.as_mut().unwrap().applied_torque[index] =
                        self.state.applied_gravity[index];
                }
                continue;
            }
            let motion = self.state.last_motion[index];
            let axis = &self.governor.axes()[index];
            let velocity = motion
                .received_at
                .filter(|at| at.elapsed() <= FRESH)
                .and(motion.velocity)
                .ok_or_else(|| format!("{} lacks fresh soft-limit velocity", axis.joint))?;
            let settings = self
                .state
                .guidance
                .as_ref()
                .unwrap()
                .profile
                .joint_settings(&axis.joint)
                .ok_or_else(|| format!("{} lacks soft-limit settings", axis.joint))?;
            let cap = settings
                .torque_limit
                .unwrap_or(self.state.torque_caps[index])
                .min(self.state.torque_caps[index]);
            self.state.teach_walls[index] = Some(TeachWall::update(
                self.state.teach_walls[index],
                range,
                q,
                velocity,
                axis,
                cap,
                self.state.q_received[index].ok_or("missing soft-limit observation")?,
            ));
        }
        Ok(())
    }

    fn compute_guidance(&mut self) -> Result<(), String> {
        self.update_teach_walls()?;
        let guidance = self.state.guidance.as_mut().expect("guidance selected");
        for (i, axis) in guidance.axes.iter().enumerate() {
            guidance.q[i] = if guidance.required[i] {
                self.state.q[axis.expect("required guidance coordinate mapped")]
            } else {
                0.0
            };
        }
        guidance
            .profile
            .uncapped_gravity_into(&guidance.q, &mut guidance.scratch, &mut guidance.torque)
            .map_err(|error| error.to_string())?;
        for (i, axis) in guidance.axes.iter().enumerate() {
            let Some(index) = *axis else { continue };
            if !self.state.selected[index] {
                continue;
            }
            let settings = &guidance.profile.settings()[i];
            let motion = self.state.last_motion[index];
            let velocity = motion
                .received_at
                .filter(|at| at.elapsed() <= FRESH)
                .and(motion.velocity);
            let gravity = settings.bounded_torque(guidance.torque[i]);
            let torque = if let Some(wall) = self.state.teach_walls[index] {
                guidance.hand_feel[i] = HandFeelState::default();
                let cap = self.state.torque_caps[index];
                settings
                    .bounded_torque(gravity + wall.effort)
                    .clamp(-cap, cap)
            } else {
                let assist = settings
                    .teach_assist(
                        self.state.q[index],
                        self.state.q_received[index],
                        velocity,
                        &mut guidance.hand_feel[i],
                    )
                    .map_err(|error| error.to_string())?;
                settings.bounded_torque(guidance.torque[i] + assist)
            };
            let cap = self.state.torque_caps[index];
            if !torque.is_finite()
                || !gravity.is_finite()
                || torque.abs() > cap
                || gravity.abs() > cap
            {
                return Err(format!(
                    "{} guidance torque exceeds continuous cap",
                    self.governor.axes()[index].joint
                ));
            }
            self.state.gravity[index] = gravity;
            self.state.feedforward[index] = Feedforward {
                torque,
                gravity,
                velocity: 0.0,
            };
        }
        self.blend_guidance_support();
        self.state.model_observed_at = Some(self.state.read_at);
        Ok(())
    }

    /// Both mode changes retain the last completed support command and slew toward
    /// the destination model. Position-mode stiffness and damping do not change.
    /// A guidance torque cap takes precedence over slew on entry if inherited Hold
    /// support is already outside that cap; Hold itself keeps its normal bounds.
    fn blend_guidance_support(&mut self) {
        let guidance = self.state.guidance.as_mut().expect("guidance selected");
        let now = Instant::now();
        let ramp = guidance.started.map_or(0.0, |started| {
            (now.duration_since(started).as_secs_f64() / GUIDANCE_RAMP.as_secs_f64()).min(1.0)
        });
        let dt = guidance
            .last
            .map_or(0.0, |last| now.duration_since(last).as_secs_f64());
        let mut finished = ramp >= 1.0;
        for (i, axis) in guidance.axes.iter().enumerate() {
            let Some(index) = *axis else { continue };
            if !self.state.selected[index] {
                continue;
            }
            let desired = self.state.feedforward[index];
            let settings = &guidance.profile.settings()[i];
            let desired_gravity = desired.gravity;
            let wanted = guidance.from[index] * (1.0 - ramp) + desired_gravity * ramp;
            let delta = settings.torque_slew_rate * dt;
            let applied = self.state.applied_gravity[index];
            let gravity = wanted.clamp(applied - delta, applied + delta);
            let (mut gravity, mut torque) = if self.state.mode == Mode::Teach {
                let applied = guidance.applied_torque[index];
                let wanted = guidance.from[index] * (1.0 - ramp) + desired.torque * ramp;
                let torque = wanted.clamp(applied - delta, applied + delta);
                (
                    settings.bounded_torque(gravity),
                    settings.bounded_torque(torque),
                )
            } else {
                (gravity, gravity)
            };
            if self.state.mode == Mode::Teach
                && let Some(wall) = self.state.teach_walls[index]
            {
                // Drop outgoing friction assist immediately. Only the inward portion of
                // the slew-limited command may survive; gravity support remains independent.
                let lower = gravity + wall.effort.min(0.0);
                let upper = gravity + wall.effort.max(0.0);
                torque = torque.clamp(lower, upper);
            } else if self.state.mode == Mode::Teach && self.governor.axes()[index].gripper {
                let range = self
                    .state
                    .guided_ranges
                    .as_ref()
                    .map_or(self.governor.commandable()[index], |r| r[index]);
                let position = self.state.q[index];
                if (position <= range.lower && torque < 0.0)
                    || (position >= range.upper && torque > 0.0)
                {
                    torque = 0.0;
                }
            }
            if self.governor.axes()[index].is_b601_jaw()
                && self.governor.commandable()[index].lower == 0.0
                && self.state.q[index] == 0.0
            {
                gravity = gravity.max(0.0);
                torque = torque.max(0.0);
            }
            self.state.feedforward[index] = Feedforward {
                torque,
                gravity,
                velocity: 0.0,
            };
            finished &= (gravity - desired_gravity).abs() < 1e-9;
        }
        guidance.last = Some(now);
        if finished && guidance.returning {
            guidance.returning = false;
        }
    }

    fn standalone_b601_jaw_closed(&self, index: usize) -> bool {
        self.governor.axes()[index].is_b601_jaw()
            && self.governor.commandable()[index].lower == 0.0
            && self.state.q[index] == 0.0
    }

    fn apply_support_offset(&mut self) -> Result<(), String> {
        for &index in &self.state.active {
            if self.state.torque_caps[index] == 0.0
                || (self.state.mode == Mode::Teach
                    && self.state.guidance.is_some()
                    && self.state.selected[index])
            {
                continue;
            }
            let torque = self.state.gravity[index] + self.state.support_offset[index];
            if !torque.is_finite() || torque.abs() > self.state.torque_caps[index] {
                return Err(format!(
                    "{} corrected gravity exceeds continuous cap",
                    self.governor.axes()[index].joint
                ));
            }
            let torque = if self.standalone_b601_jaw_closed(index) {
                torque.max(0.0)
            } else {
                torque
            };
            self.state.feedforward[index] = Feedforward {
                torque,
                gravity: torque,
                velocity: 0.0,
            };
        }
        Ok(())
    }

    fn releases_gripper(&self, index: usize) -> bool {
        let axis = &self.governor.axes()[index];
        axis.gripper
            && !self.state.selected[index]
            && axis.binding.bus == sx_feetech_serial::FEETECH_SERIAL
    }

    fn fill_compliant(&mut self) {
        for (index, selected) in self.state.selected.iter().enumerate() {
            self.state.compliant[index] = selected.then_some(CompliantCommand::Guided {
                // Activation also uses compliant commands, before position Hold.
                // The B601 reduction would quantize the generic damping to zero.
                damping: if self.state.mode == Mode::Teach
                    || (self.state.mode == Mode::Hold && self.governor.axes()[index].is_b601_jaw())
                {
                    self.state
                        .guidance
                        .as_ref()
                        .map_or(self.state.config.damping, |guide| guide.damping[index])
                } else {
                    self.state.config.damping
                },
            });
            let release = self.state.mode == Mode::Teach
                && self.state.active.contains(&index)
                && self.releases_gripper(index);
            if release {
                self.state.compliant[index] = Some(CompliantCommand::Released);
            }
            if *selected && self.governor.axes()[index].gripper && self.state.mode == Mode::Disarmed
            {
                self.state.compliant[index] = None;
            }
            if *selected || release {
                self.state.target[index] = self.state.q[index];
            }
            if self.state.mode == Mode::Teach
                && let Some(wall) = self.state.teach_walls[index]
            {
                self.state.compliant[index] = Some(CompliantCommand::SoftLimit {
                    range: wall.range,
                    damping: self
                        .state
                        .guidance
                        .as_ref()
                        .expect("wall needs guidance")
                        .damping[index],
                });
                self.state.target[index] = wall.edge;
            }
        }
    }

    fn enforce_observed_speed(_index: usize) -> bool {
        // No speed stop (li-v17.75.7, operator request): neither the motor's velocity
        // report nor the encoder travel ends a session. The governor still limits the
        // speed it commands; the torque stop is unchanged.
        false
    }

    fn observed_speed_limit(&self, index: usize) -> f64 {
        self.state.observed_speed_limits[index]
    }

    /// A motor that answered before and missed this phase keeps its last position where the
    /// controller needs a number to track, until it has been silent `MISSED_ANSWER_LIMIT` (operator
    /// request, three policy runs stopped on one late motor reply). The driver still reports it as
    /// NaN and holds the motor where it was last sent; only this layer's tracking uses the stand-in.
    fn fill_stale(
        &mut self,
        mut receipt: Receipt<C::Feedback>,
    ) -> Result<Receipt<C::Feedback>, String> {
        let readings = self.governor.command_readings();
        let now = Instant::now();
        for position in 0..self.state.active.len() {
            let index = self.state.active[position];
            if receipt.observed.get(index).is_none_or(|q| q.is_finite()) {
                self.state.silent_since[index] = None;
                continue;
            }
            let stale = readings
                .as_ref()
                .and_then(|readings| readings.get(index))
                .is_some_and(|reading| {
                    matches!(reading, AxisReading::Missing(MissingReason::Stale))
                });
            if !stale {
                continue;
            }
            let began = *self.state.silent_since[index].get_or_insert(now);
            if now.duration_since(began) >= MISSED_ANSWER_LIMIT {
                return Err(format!(
                    "{} gave no fresh answer for {} ms",
                    self.governor.axes()[index].joint,
                    MISSED_ANSWER_LIMIT.as_millis()
                ));
            }
            receipt.observed[index] = self.state.q[index];
        }
        Ok(receipt)
    }

    fn check_feedback(
        &mut self,
        receipt: &Receipt<C::Feedback>,
        teaching: bool,
    ) -> Result<(), String> {
        // Capture every available answer before any guard returns, including a partial/faulting reply.
        self.capture_motion(receipt);
        if receipt.observed.len() != self.state.q.len()
            || receipt.feedback.len() != self.state.q.len()
        {
            return Err("command did not observe the complete body".into());
        }
        for &index in &self.state.active {
            let axis = &self.governor.axes()[index];
            if !receipt.observed[index].is_finite() {
                return Err(format!("{} did not answer the command", axis.joint));
            }
            let answer = receipt.feedback[index];
            if let Some((velocity, torque)) = answer.motion() {
                let gain = axis.actuator_from_joint(axis.zero + 1.0);
                let speed = velocity.abs() / gain.abs();
                let effort = torque.abs() * gain.abs();
                let speed_limit = self.observed_speed_limit(index);
                let torque_limit = self.state.torque_caps[index];
                if !velocity.is_finite() || !torque.is_finite() {
                    return Err(format!(
                        "{} nonfinite motor feedback: velocity={velocity}, torque={torque}, gain={gain}",
                        axis.joint
                    ));
                }
                if Self::enforce_observed_speed(index) && speed > speed_limit {
                    return Err(format!(
                        "{} feedback speed: {speed:.6} rad/s > {speed_limit:.6} rad/s; joint_torque={effort:.6} Nm, torque_limit={torque_limit:.6} Nm; raw_velocity={velocity:.6}, raw_torque={torque:.6}, gain={gain:.6}",
                        axis.joint
                    ));
                }
                if effort > torque_limit {
                    return Err(format!(
                        "{} feedback torque: {effort:.6} Nm > {torque_limit:.6} Nm; joint_speed={speed:.6} rad/s, speed_limit={speed_limit:.6} rad/s; raw_velocity={velocity:.6}, raw_torque={torque:.6}, gain={gain:.6}",
                        axis.joint
                    ));
                }
            } else if teaching && self.state.selected[index] {
                return Err(format!("{} supplies no motion feedback", axis.joint));
            }
            if let Some((_, temperature)) = answer.temperature()
                && let Some(limit) = axis.binding.model.rating().thermal_limit_celsius
                && f64::from(temperature.hottest()) >= limit - 10.0
            {
                return Err(format!("{} reached its temperature margin", axis.joint));
            }
        }
        Ok(())
    }

    fn capture_motion(&mut self, receipt: &Receipt<C::Feedback>) {
        let readings = self.governor.command_readings();
        for &index in &self.state.active {
            self.state.last_motion[index] = receipt
                .feedback
                .get(index)
                .and_then(Reports::motion)
                .map_or_else(MeasuredMotion::default, |(velocity, torque)| {
                    let axis = &self.governor.axes()[index];
                    let gain = axis.actuator_from_joint(axis.zero + 1.0);
                    let received_at = readings
                        .as_ref()
                        .and_then(|readings| readings.get(index))
                        .and_then(|reading| match reading {
                            AxisReading::Fresh { received, .. } => Some(*received),
                            AxisReading::Missing(_) | AxisReading::Faulted(_) => None,
                        });
                    MeasuredMotion::from_native(velocity, torque, gain, received_at)
                });
        }
    }

    fn monitor_hold(&mut self, receipt: &Receipt<C::Feedback>) {
        self.capture_motion(receipt);
        let now = Instant::now();
        let readings = self.governor.command_readings();
        let mut changed = false;
        for &index in &self.state.active {
            if self.state.released_axes[index] {
                continue;
            }
            let mut release = readings
                .as_ref()
                .is_some_and(|r| matches!(r.get(index), Some(AxisReading::Faulted(_))));
            if receipt.observed.get(index).is_some_and(|q| q.is_finite()) {
                self.state.silent_since[index] = None;
            } else {
                let began = *self.state.silent_since[index].get_or_insert(now);
                release |= now.duration_since(began) >= Duration::from_millis(300);
            }
            let rating = self.governor.axes()[index].binding.model.rating();
            if let Some(answer) = receipt.feedback.get(index) {
                if let Some((_, temperature)) = answer.temperature() {
                    release |= rating
                        .thermal_limit_celsius
                        .is_some_and(|limit| f64::from(temperature.hottest()) >= limit);
                }
                if let Some((_, torque)) = answer.motion() {
                    release |= !torque.is_finite() || torque.abs() >= rating.peak_torque_nm;
                }
            }
            if release {
                self.state.released_axes[index] = true;
                changed = true;
                self.state.hold_problem = Some(format!(
                    "{} released after a motor fault, thermal/peak-torque limit or sustained silence; support the arm",
                    self.governor.axes()[index].joint
                ));
            }
        }
        if changed {
            self.establish_hold();
        }
    }

    fn accumulate_settled_support(&mut self, receipt: &Receipt<C::Feedback>) {
        if !self.state.support_stationary() {
            self.state.settled_support.reset();
            return;
        }
        let window = &mut self.state.settled_support;
        let changed = self
            .state
            .active
            .iter()
            .any(|i| window.target[*i].to_bits() != self.state.target[*i].to_bits());
        let spread = self.state.active.iter().any(|i| {
            let q = receipt.observed[*i];
            (window.q_max[*i].max(q) - window.q_min[*i].min(q)) > SUPPORT_SPREAD
        }) || self
            .state
            .active
            .iter()
            .filter(|i| self.state.selected[**i])
            .any(|i| {
                let torque = self.state.last_motion[*i]
                    .torque
                    .expect("stationary native torque");
                // Jaw effort is measured in joint-force units. Use the
                // calibrated jaw damping to distinguish its load changes from
                // adjacent motor torque codes at rest.
                let mut damping = self.state.config.damping;
                if self.governor.axes()[*i].is_b601_jaw()
                    && let Some(guidance) = &self.state.guidance
                {
                    damping = guidance.damping[*i];
                }
                let mut allowed_spread = damping * self.governor.limits()[*i].max_speed;
                if self.state.standalone_b601 {
                    let noise = if self.governor.axes()[*i].is_b601_jaw() {
                        B601_HOLD_JAW_NOISE_N
                    } else {
                        B601_HOLD_ARM_NOISE_NM
                    };
                    allowed_spread = allowed_spread.max(noise);
                }
                (window.torque_max[*i].max(torque) - window.torque_min[*i].min(torque))
                    > allowed_spread
            });
        if changed
            || window.last.is_some_and(|at| at.elapsed() > FRESH)
            || window.count > 0 && spread
        {
            window.reset();
        }
        let now = Instant::now();
        if window.count == 0 {
            window.began = Some(now);
            window.target.copy_from_slice(&self.state.target);
            for &index in &self.state.active {
                window.q_min[index] = receipt.observed[index];
                window.q_max[index] = receipt.observed[index];
                if self.state.selected[index] {
                    let torque = self.state.last_motion[index]
                        .torque
                        .expect("stationary native torque");
                    window.torque_min[index] = torque;
                    window.torque_max[index] = torque;
                }
            }
        }
        window.last = Some(now);
        window.count += 1;
        for &index in &self.state.active {
            let q = receipt.observed[index];
            window.q_min[index] = window.q_min[index].min(q);
            window.q_max[index] = window.q_max[index].max(q);
            if !self.state.selected[index] {
                continue;
            }
            let torque = self.state.last_motion[index]
                .torque
                .expect("stationary native torque");
            window.torque_min[index] = window.torque_min[index].min(torque);
            window.torque_max[index] = window.torque_max[index].max(torque);
            window.residual[index] += torque - self.state.gravity[index];
        }
    }

    fn accept_settled_support(&mut self) -> Result<(), String> {
        let mut offset = self.state.support_offset.clone();
        for &index in &self.state.active {
            if !self.state.selected[index] {
                continue;
            }
            offset[index] = self.state.settled_support.residual[index]
                / f64::from(self.state.settled_support.count);
            let torque = self.state.gravity[index] + offset[index];
            if !offset[index].is_finite()
                || !torque.is_finite()
                || torque.abs() > self.state.torque_caps[index]
            {
                return Err(format!(
                    "{} measured support exceeds continuous cap",
                    self.governor.axes()[index].joint
                ));
            }
        }
        self.state.support_offset.copy_from_slice(&offset);
        self.apply_support_offset()
    }

    /// Activation uses no arm position spring and no support torque. A fresh read
    /// after watchdog setup/enable supplies the first stiff hold's actual target.
    fn activate(&mut self) -> Result<(), String> {
        self.state.target.copy_from_slice(&self.state.q);
        self.fill_compliant();
        self.state.feedforward.fill(Feedforward::default());
        let began = Instant::now();
        let receipt = self
            .governor
            .chain_mut()
            .command_compliant(
                &self.state.target,
                &self.state.feedforward,
                &self.state.compliant,
            )
            .map_err(|error| error.to_string())?;
        let took = began.elapsed();
        if took > ACTIVATION_BUDGET {
            return Err(format!(
                "activation took {:.3} ms, exceeding the separate 1000 ms startup budget",
                took.as_secs_f64() * 1000.0
            ));
        }
        let receipt = self.fill_stale(receipt)?;
        self.check_feedback(&receipt, true)?;
        let readings = self
            .governor
            .chain()
            .command_readings()
            .ok_or("activation did not establish fresh joint feedback")?;
        for &index in &self.state.active {
            if !matches!(readings.get(index), Some(AxisReading::Fresh { received, .. }) if *received >= began && received.elapsed() <= ACTIVATION_BUDGET)
            {
                return Err(format!(
                    "{} has no fresh activation feedback",
                    self.governor.axes()[index].joint
                ));
            }
        }
        // From here, the fresh read, computation and stiff hold retain the ordinary
        // 50 ms cyclic bound. Only watchdog/enable work had the startup budget.
        self.state.last = Instant::now();
        self.observe(false)?;
        self.compute_gravity()?;
        self.state.target.copy_from_slice(&self.state.q);
        self.governor
            .start_at(&self.state.q)
            .map_err(|error| error.to_string())
    }

    fn scale_engagement_support(&mut self) -> f64 {
        let scale = if self.state.engagement_complete {
            1.0
        } else {
            self.state.engagement_started.map_or(0.0, |at| {
                (at.elapsed().as_secs_f64() / ENGAGEMENT_RAMP.as_secs_f64()).min(1.0)
            })
        };
        for ff in &mut self.state.feedforward {
            ff.torque *= scale;
            ff.gravity *= scale;
        }
        scale
    }

    fn remember_support(&mut self) {
        self.state.gravity_command_completed_at = Some(Instant::now());
        for (applied, command) in self
            .state
            .applied_gravity
            .iter_mut()
            .zip(&self.state.feedforward)
        {
            *applied = command.gravity;
        }
        if let Some(guidance) = &mut self.state.guidance {
            for (applied, command) in guidance
                .applied_torque
                .iter_mut()
                .zip(&self.state.feedforward)
            {
                *applied = command.torque;
            }
        }
    }

    fn establish_hold(&mut self) {
        let rests: Vec<_> = self
            .state
            .applied_gravity
            .iter()
            .enumerate()
            .map(|(index, gravity)| {
                if self.state.released_axes[index] {
                    Rest::Release
                } else {
                    Rest::Hold { gravity: *gravity }
                }
            })
            .collect();
        let stop = self.governor.stop_holding(&rests);
        if !stop.unproven.is_empty() || !stop.unreached.is_empty() || !stop.faults.is_empty() {
            self.state.hold_problem = Some(format!("hold not fully proven: {stop:?}"));
        }
    }

    fn snapshot(&self) -> Snapshot {
        Snapshot {
            mode: self.state.mode,
            measured_at: self.state.read_at,
            position: self.state.active.iter().map(|i| self.state.q[*i]).collect(),
            velocity: self
                .state
                .active
                .iter()
                .map(|i| self.state.dq[*i])
                .collect(),
        }
    }
}

#[cfg(test)]
#[allow(clippy::float_cmp, clippy::unreadable_literal, clippy::too_many_lines)] // Recorded values and exact command boundaries.
mod diagnostic_tests {
    use super::*;
    use std::fmt::Write as _;

    use sx_embodiment_drivers::{
        ActuatorBinding, ActuatorBus, ActuatorModel, Axes, AxisMotion, BoundAxis, ChainError,
        ChainFailure, CompliantError, Evidence, StopReport,
    };

    #[derive(Debug, thiserror::Error)]
    #[error("unexpected test chain configuration")]
    struct TestError;

    impl ChainError for TestError {
        fn failure(&self) -> ChainFailure {
            ChainFailure::Refused
        }
    }

    #[derive(Clone, Copy, Default, Debug, PartialEq)]
    struct Support(f64, f64);

    impl Reports for Support {
        fn motion(&self) -> Option<(f64, f64)> {
            Some((self.1, self.0))
        }

        fn temperature(&self) -> Option<(u16, sx_embodiment_drivers::MotorTemperature)> {
            None
        }
    }

    struct TestChain {
        axis: BoundAxis,
        range: CommandRange,
        measured: f64,
        reading: Option<Axes<AxisReading>>,
        commands: Vec<(f64, Option<CompliantCommand>)>,
        configured: Vec<FeedforwardLimit>,
        read_delay: Duration,
        stop_report: StopReport,
    }

    impl TestChain {
        fn dispatch(
            &mut self,
            feedforward: f64,
            compliant: Option<CompliantCommand>,
        ) -> Receipt<Support> {
            self.commands.push((feedforward, compliant));
            self.reading = Some(self.read_positions());
            Receipt {
                evidence: Evidence::BusObservedComplete,
                observed: [self.measured].into_iter().collect(),
                // Measured support includes the spring's effort during the initial Hold.
                feedback: [Support(0.3, 0.0)].into_iter().collect(),
            }
        }
    }

    impl ActuatorChain for TestChain {
        type Error = TestError;
        type Feedback = Support;

        fn axes(&self) -> &[BoundAxis] {
            std::slice::from_ref(&self.axis)
        }

        fn commandable(&self) -> &[CommandRange] {
            std::slice::from_ref(&self.range)
        }

        fn command(&mut self, _joints: &[f64]) -> Result<Receipt<Self::Feedback>, Self::Error> {
            Ok(self.dispatch(0.0, None))
        }

        fn command_with(
            &mut self,
            _joints: &[f64],
            feedforward: &[Feedforward],
        ) -> Result<Receipt<Self::Feedback>, Self::Error> {
            Ok(self.dispatch(feedforward[0].gravity, None))
        }

        fn validate_compliant(
            &self,
            joints: &[f64],
            feedforward: &[Feedforward],
            compliant: &[Option<CompliantCommand>],
        ) -> Result<(), CompliantError<Self::Error>> {
            sx_embodiment_drivers::check_compliant(1, joints, feedforward, compliant)
        }

        fn command_compliant(
            &mut self,
            joints: &[f64],
            feedforward: &[Feedforward],
            compliant: &[Option<CompliantCommand>],
        ) -> Result<Receipt<Self::Feedback>, CompliantError<Self::Error>> {
            self.validate_compliant(joints, feedforward, compliant)?;
            Ok(self.dispatch(feedforward[0].gravity, compliant[0]))
        }

        fn set_feedforward_limits(
            &mut self,
            limits: &[FeedforwardLimit],
        ) -> Result<(), Self::Error> {
            self.configured = limits.to_vec();
            Ok(())
        }

        fn read_positions(&mut self) -> Axes<AxisReading> {
            std::thread::sleep(self.read_delay);
            [AxisReading::Fresh {
                position: self.measured,
                received: Instant::now(),
            }]
            .into_iter()
            .collect()
        }

        fn command_readings(&self) -> Option<Axes<AxisReading>> {
            self.reading
        }

        fn last_observed(&self) -> Option<Axes<f64>> {
            Some([self.measured].into_iter().collect())
        }

        fn keep_holding(&mut self) -> Result<Receipt<Self::Feedback>, Self::Error> {
            Ok(self.dispatch(0.0, None))
        }

        fn heed_stop(&mut self, _stop: std::sync::Arc<std::sync::atomic::AtomicBool>) {}

        fn stop(&mut self) -> StopReport {
            self.stop_report.clone()
        }

        fn stop_budget(&self) -> Duration {
            Duration::from_millis(20)
        }
    }

    fn controller_fixture() -> (Governor<TestChain>, Dynamics, Config) {
        let mut governor = Governor::new(
            TestChain {
                axis: BoundAxis {
                    joint: "shoulder".into(),
                    port: "can".into(),
                    lower: -1.0,
                    upper: 1.0,
                    binding: ActuatorBinding {
                        model: ActuatorModel::new("damiao_dm4340"),
                        bus: ActuatorBus::new("damiao_can"),
                        bus_id: 1,
                        sign: 1,
                        reduction: 1.0,
                    },
                    zero: 0.0,
                    direction: 1,
                    home: None,
                    gripper: false,
                    motion: AxisMotion {
                        speed: 1.0,
                        acceleration: 2.0,
                        inertia: 0.0,
                    },
                },
                range: CommandRange {
                    lower: -1.0,
                    upper: 1.0,
                },
                measured: 0.0,
                reading: None,
                commands: Vec::new(),
                configured: Vec::new(),
                read_delay: Duration::ZERO,
                stop_report: StopReport::default(),
            },
            vec![AxisLimits {
                max_speed: 0.4,
                max_tracking_error: 0.2,
                max_acceleration: Some(1.0),
                acceleration_rise_s: None,
            }],
        )
        .expect("station governor");
        governor
            .set_feedforward_limits(&[FeedforwardLimit {
                velocity: Some(0.4),
                torque: Some(0.8),
            }])
            .expect("station feed-forward bounds");
        let model = Dynamics::of(
            "<robot name='station'><link name='base'/><link name='arm'><inertial><origin xyz='0.1 0 0'/><mass value='0.2'/><inertia ixx='0.001' ixy='0' ixz='0' iyy='0.001' iyz='0' izz='0.001'/></inertial></link><joint name='shoulder' type='revolute'><parent link='base'/><child link='arm'/><axis xyz='0 1 0'/><limit lower='-1' upper='1' effort='100' velocity='1'/></joint></robot>",
            [0.0, 0.0, -9.81]
        ).expect("gravity model");
        let config = Config {
            joints: vec!["shoulder".into()],
            held: BTreeMap::new(),
            speed: 0.1,
            share: 0.2,
            damping: 0.5,
            period: Duration::from_millis(10),
            max_seconds: 5.0,
        };
        (governor, model, config)
    }

    #[test]
    fn standalone_accepts_150_hz_and_refuses_faster_periods() {
        let (governor, model, mut config) = controller_fixture();
        config.period = Duration::from_nanos(6_666_667);
        assert!(Controller::new(governor.into_chain(), model, config).is_ok());
        let (governor, model, mut config) = controller_fixture();
        config.period = Duration::from_nanos(6_666_666);
        assert!(Controller::new(governor.into_chain(), model, config).is_err());
    }

    #[test]
    fn standalone_exit_and_release_require_clean_observed_disable() {
        let missed = [
            StopReport {
                unproven: vec![1],
                ..Default::default()
            },
            StopReport {
                faults: vec![(1, 2)],
                ..Default::default()
            },
            StopReport {
                unreached: vec![1],
                ..Default::default()
            },
            StopReport {
                unobserved: vec![1],
                ..Default::default()
            },
            StopReport {
                held: vec![sx_embodiment_drivers::Motor {
                    port: "can".into(),
                    bus_id: 1,
                }],
                ..Default::default()
            },
        ];
        for action in [Action::Release, Action::Exit] {
            for report in &missed {
                let (governor, model, config) = controller_fixture();
                let mut chain = governor.into_chain();
                chain.stop_report = report.clone();
                let range = chain.range;
                let mut c = Controller::new(chain, model, config).unwrap();
                c.set_guided_ranges(vec![range]).unwrap();
                let reason = c.tick(Some(action)).unwrap_err();
                if !report.unobserved.is_empty() {
                    assert!(reason.contains("disable replies received"));
                }
                assert_eq!(c.unconfirmed_release(), Some(reason.as_str()));
                assert_eq!(c.mode(), Mode::Fault);
                assert_eq!(c.tick(Some(Action::Engage)).unwrap_err(), reason);
                assert!(c.governor.chain().commands.is_empty());
            }
        }
        let (governor, model, config) = controller_fixture();
        let mut c = Controller::new(governor.into_chain(), model, config).unwrap();
        c.set_guided_ranges(vec![c.governor.chain().range]).unwrap();
        assert_eq!(c.tick(Some(Action::Exit)).unwrap().mode, Mode::Released);
    }

    #[test]
    fn teach_encoder_speed_accounts_for_a_single_edge_sample_but_accumulates_excess() {
        let mut check = TeachEncoderSpeed::default();
        let limit = 3.769911;
        let dt = 0.009591; // Right elbow receive interval from the field report.
        let travel = 0.963797987 - 0.927176297;
        assert!(!check.exceeds(travel, dt, limit, 1.0));
        assert!(check.exceeds(travel, dt, limit, 1.0));
        // A slower interval pays back the debt. No credit builds up at rest.
        assert!(!check.exceeds(0.0, dt, limit, 1.0));
        assert!(!check.exceeds(-travel, dt, limit, 1.0));
        assert!(!check.exceeds(0.0, dt, limit, 1.0));
        assert!(check.exceeds(-travel - 0.001, dt, limit, 1.0));
    }

    #[test]
    fn standalone_guidance_waits_for_settled_measured_support() {
        let (governor, model, config) = controller_fixture();
        let mut c = Controller::new(governor.into_chain(), model, config).unwrap();
        c.set_guided_ranges(vec![c.governor.chain().range]).unwrap();
        c.state.mode = Mode::Hold;
        assert!(
            c.tick(Some(Action::Teach))
                .unwrap_err()
                .contains("settled measured support")
        );
        assert_ne!(c.mode(), Mode::Teach);
    }

    #[test]
    fn standalone_guidance_refuses_excess_measured_hold_torque() {
        check_guidance_handoff_with_optional_cap(Some(0.1));
    }

    #[test]
    fn standalone_guidance_with_no_profile_cap_hands_off_settled_support() {
        check_guidance_handoff_with_optional_cap(None);
    }

    fn guidance_fixture(torque_limit: Option<f64>) -> Controller<TestChain> {
        let (governor, model, config) = controller_fixture();
        let digest = "a".repeat(64);
        let profile = serde_json::json!({
            "schema": "sx.guidance/v1",
            "description_sha256": digest,
            "drive_sha256": digest,
            "gravity": [0.0, 0.0, -9.81],
            "model_urdf": "<robot name='guide'><link name='base'/><link name='finger'/><joint name='shoulder' type='prismatic'><parent link='base'/><child link='finger'/><axis xyz='0 1 0'/></joint></robot>",
            "joints": [{
                "joint": "shoulder", "coordinate_gain": 1.0, "coordinate_offset": 0.0,
                "gravity_scale": 0.0, "damping": 0.001, "friction_coulomb": 0.0,
                "friction_scale": 0.0, "torque_limit": torque_limit, "torque_slew_rate": 20.0,
                "hand_feel": {"encoder_velocity_bin": 0.01465, "friction": [
                    {"magnitude": 0.04, "deadband": 0.02, "ramp": 0.22}
                ]}
            }]
        });
        let profile = GuidanceProfile::parse(&profile.to_string(), &digest, &digest).unwrap();
        let mut c =
            Controller::with_guidance(governor.into_chain(), model, config, Some(profile)).unwrap();
        c.set_guided_ranges(vec![c.governor.chain().range]).unwrap();
        c
    }

    #[test]
    fn hand_guided_joints_have_no_speed_stop() {
        let mut c = guidance_fixture(None);
        c.governor.chain_mut().axis.joint = "left_elbow_pitch_joint".into();
        c.state.standalone_b601 = true;
        c.state.engaged = true;
        c.state.mode = Mode::Teach;
        c.state.selected[0] = true;
        c.state.observed_speed_limits[0] = 3.769911;
        c.state.torque_caps[0] = 20.0;
        let mut sample = Receipt {
            evidence: Evidence::BusObservedComplete,
            observed: [0.0].into_iter().collect(),
            feedback: [Support(1.688889, -3.785104)].into_iter().collect(),
        };
        let mut step = c.controller();
        step.check_feedback(&sample, true).unwrap();
        sample.feedback[0] = Support(20.1, -3.785104);
        assert!(
            step.check_feedback(&sample, true)
                .unwrap_err()
                .contains("feedback torque")
        );
        sample.feedback[0] = Support(1.0, -3.785104);
        step.state.mode = Mode::Hold;
        step.check_feedback(&sample, true).unwrap();
        step.state.mode = Mode::Teach;
        step.governor.chain_mut().axis.joint = "right_elbow_pitch_joint".into();
        step.check_feedback(&sample, true).unwrap();
        step.state.selected[0] = false;
        step.check_feedback(&sample, true).unwrap();
    }

    #[test]
    fn reset_wait_refreshes_feedback_without_advancing_target() {
        use super::policy::{Axis, Operator, Phase, Session};
        let mut c = guidance_fixture(None);
        c.state.standalone_b601 = true;
        let axis = Axis {
            joint: "shoulder".into(),
            jaw: None,
            range: c.governor.chain().range,
            tracking: 0.05,
        };
        let mut session = Session::new(c, vec![axis]).unwrap();
        session.tick(Some(Operator::Engage), None).unwrap();
        for _ in 0..400 {
            std::thread::sleep(Duration::from_millis(10));
            if session.tick(Some(Operator::Start), None).unwrap().phase == Phase::Waiting {
                break;
            }
        }
        let held = session.tick(None, None).unwrap();
        assert_eq!(held.phase, Phase::Waiting);
        let q = [held.snapshot.position[0]];
        let target = |ticket, positions| super::policy::Target { ticket, positions };
        let first = session
            .tick(None, Some(target(held.ticket.unwrap(), &q)))
            .unwrap();
        let waiting = session.tick(None, None).unwrap();
        assert_eq!(waiting.phase, Phase::Running);
        assert!(waiting.snapshot.measured_at > first.snapshot.measured_at);
        assert_eq!(waiting.snapshot.position, first.snapshot.position);
        let late = session
            .tick(None, Some(target(first.ticket.unwrap(), &q)))
            .unwrap();
        assert_eq!(late.phase, Phase::Running);

        let old_ticket = late.ticket.unwrap();
        let paused = session.hold(Phase::Idle).unwrap();
        assert_eq!(paused.snapshot.mode, Mode::Hold);
        assert!(paused.ticket.is_none());
        let refreshed = session.tick(None, None).unwrap();
        assert!(refreshed.snapshot.measured_at > paused.snapshot.measured_at);
        for _ in 0..400 {
            std::thread::sleep(Duration::from_millis(10));
            if session.tick(Some(Operator::Start), None).unwrap().phase == Phase::Waiting {
                break;
            }
        }
        let discarded = session.tick(None, Some(target(old_ticket, &q))).unwrap();
        assert_eq!(discarded.phase, Phase::Waiting);
        assert_eq!(discarded.snapshot.mode, Mode::Hold);
        let fresh = [discarded.snapshot.position[0]];
        let resumed = session
            .tick(None, Some(target(discarded.ticket.unwrap(), &fresh)))
            .unwrap();
        assert_eq!(resumed.phase, Phase::Running);
    }

    #[test]
    fn waiting_to_guidance_keeps_settled_support() {
        use super::policy::{Axis, Operator, Phase, Session};
        let mut c = guidance_fixture(None);
        c.state.standalone_b601 = true;
        let axis = Axis {
            joint: "shoulder".into(),
            jaw: None,
            range: c.governor.chain().range,
            tracking: 0.05,
        };
        let mut session = Session::new(c, vec![axis]).unwrap();
        session.tick(Some(Operator::Engage), None).unwrap();
        for _ in 0..400 {
            std::thread::sleep(Duration::from_millis(10));
            if session.tick(Some(Operator::Start), None).unwrap().phase == Phase::Waiting {
                break;
            }
        }
        let handoff = session.tick(Some(Operator::Toggle), None).unwrap();
        assert_eq!(handoff.phase, Phase::TakingOver);
        assert_eq!(handoff.snapshot.mode, Mode::Hold);
        // A policy now starts before support settles, so the takeover waits for it.
        let mut guided = session.tick(None, None).unwrap();
        for _ in 0..400 {
            if guided.phase == Phase::Teaching {
                break;
            }
            std::thread::sleep(Duration::from_millis(10));
            guided = session.tick(None, None).unwrap();
        }
        assert_eq!(guided.phase, Phase::Teaching);
        assert_eq!(guided.snapshot.mode, Mode::Teach);
        let refreshed = session.tick(None, None).unwrap();
        assert_eq!(refreshed.phase, Phase::Teaching);
        assert_eq!(refreshed.snapshot.mode, Mode::Teach);
        assert!(refreshed.snapshot.measured_at > guided.snapshot.measured_at);
        assert!(refreshed.ticket.is_none());
        let stopped = session.tick(Some(Operator::Stop), None).unwrap();
        assert_eq!(stopped.phase, Phase::Stopped);
    }

    fn check_guidance_handoff_with_optional_cap(torque_limit: Option<f64>) {
        let mut c = guidance_fixture(torque_limit);
        c.tick(Some(Action::Engage)).unwrap();
        let deadline = Instant::now() + Duration::from_secs(4);
        while !c.teaching_ready() {
            assert!(
                Instant::now() < deadline,
                "fixture did not establish stationary measured support"
            );
            std::thread::sleep(Duration::from_millis(10));
            c.tick(None).unwrap();
        }
        c.state.standalone_b601 = true;
        if torque_limit.is_none() {
            assert!(c.guidance_handoff_blocker().is_none());
            assert!(c.teaching_ready());
            assert_eq!(c.tick(Some(Action::Teach)).unwrap().mode, Mode::Teach);
            return;
        }
        assert!(c.guidance_handoff_blocker().is_some());
        assert!(!c.teaching_ready());
        assert_eq!(c.tick(Some(Action::Teach)).unwrap().mode, Mode::Hold);
        assert!(c.state.engaged);
        assert_eq!(c.governor.chain().commands.last().unwrap().1, None);
        c.state.standalone_b601 = false;
        let reason = c.tick(Some(Action::Teach)).unwrap_err();
        assert!(
            reason.contains("measured support exceeds its guidance cap"),
            "{reason}"
        );
        assert_ne!(c.mode(), Mode::Teach);
    }

    #[test]
    fn operator_motor_caps_scale_jaw_force_and_keep_feedback_bounded() {
        for (model, cap) in [
            ("damiao_dm8009p", 20.0),
            ("damiao_dm4340", 20.0),
            ("damiao_dm4310", 20.0),
        ] {
            for reduction in [1.0, 118.6314] {
                let (governor, _, _) = controller_fixture();
                let mut chain = governor.into_chain();
                chain.axis.binding.model = sx_embodiment_drivers::ActuatorModel::new(model);
                chain.axis.binding.reduction = reduction;
                let caps = operator_b601_torque_caps(&chain).unwrap();
                assert!((caps[0] - cap * reduction).abs() < 1e-8);
            }
        }
        let (governor, model, config) = controller_fixture();
        let mut controller = Controller::new(governor.into_chain(), model, config).unwrap();
        let mut step = controller.controller();
        step.state.torque_caps[0] = 20.0;
        let mut sample = Receipt {
            evidence: Evidence::BusObservedComplete,
            observed: [0.0].into_iter().collect(),
            feedback: [Support(-20.0, 0.0)].into_iter().collect(),
        };
        step.state.mode = Mode::Teach;
        step.check_feedback(&sample, true).unwrap();
        sample.feedback[0] = Support(-20.01, 0.0);
        assert!(
            step.check_feedback(&sample, true)
                .unwrap_err()
                .contains("20.000000")
        );
    }

    #[test]
    fn standalone_b601_jaws_and_wrists_share_the_twenty_nm_motor_ceiling() {
        for (name, jaw, expected) in [
            ("left_gripper_joint1", true, 20.0),
            ("right_gripper_joint1", true, 20.0),
            ("left_wrist_roll_joint", false, 20.0),
            ("right_wrist_pitch_joint", false, 20.0),
        ] {
            let (governor, _, _) = controller_fixture();
            let mut chain = governor.into_chain();
            chain.axis.joint = name.into();
            chain.axis.gripper = jaw;
            chain.axis.lower = -0.0075;
            chain.axis.upper = 0.0575;
            chain.axis.binding.model = ActuatorModel::new("damiao_dm4310");
            chain.axis.binding.reduction = 109.5978;
            assert!(
                (operator_b601_torque_caps(&chain).unwrap()[0] / 109.5978 - expected).abs() < 1e-10
            );
        }
    }

    #[test]
    fn standalone_guidance_observes_a_disarmed_wrist_outside_the_layout_without_commands() {
        let (mut governor, model, config) = controller_fixture();
        governor.chain_mut().measured = 0.25;
        let mut controller = Controller::new(governor.into_chain(), model, config).unwrap();
        // Since li-v17.64 a Disarmed joint past its layout is observed, not refused.
        controller
            .set_guided_ranges(vec![CommandRange {
                lower: -0.1,
                upper: 0.1,
            }])
            .unwrap();
        assert!(controller.governor.chain().commands.is_empty());
    }

    #[test]
    fn standalone_engagement_uses_calibrated_b601_jaw_damping() {
        check_standalone_jaw_engagement("left_gripper_joint1", 7, 114.22140836715698);
        check_standalone_jaw_engagement("right_gripper_joint1", 8, 114.24429893493652);
    }

    #[test]
    fn wrist_reference_guard_on_teach_entry_keeps_hand_guidance_active() {
        let (governor, model, config) = controller_fixture();
        let digest = "a".repeat(64);
        let profile = serde_json::json!({
            "schema": "sx.guidance/v1", "description_sha256": digest, "drive_sha256": digest,
            "gravity": [0.0, 0.0, -9.81],
            "model_urdf": "<robot name='guide'><link name='base'/><link name='arm'/><joint name='shoulder' type='revolute'><parent link='base'/><child link='arm'/><axis xyz='0 1 0'/><limit lower='-1' upper='1' effort='100' velocity='1'/></joint></robot>",
            "joints": [{"joint": "shoulder", "coordinate_gain": 1.0, "coordinate_offset": 0.0,
                "gravity_scale": 0.0, "damping": 0.5, "friction_coulomb": 0.0,
                "friction_scale": 0.0, "torque_limit": 0.8, "torque_slew_rate": 20.0,
                "hand_feel": {"permitted_position": [-0.2, 0.2]}}]
        });
        let profile = GuidanceProfile::parse(&profile.to_string(), &digest, &digest).unwrap();
        let mut c =
            Controller::with_guidance(governor.into_chain(), model, config, Some(profile)).unwrap();
        c.state.standalone_b601 = true;
        c.state.engaged = true;
        c.state.engagement_complete = true;
        c.state.mode = Mode::Hold;
        c.governor.chain_mut().measured = 0.25;
        c.state.q[0] = 0.25;
        c.state.read_at = Instant::now()
            .checked_sub(Duration::from_millis(10))
            .unwrap();
        c.state.last_motion[0] = MeasuredMotion {
            velocity: Some(0.0),
            torque: Some(0.0),
            received_at: Some(Instant::now()),
        };
        assert_eq!(c.tick(Some(Action::Teach)).unwrap().mode, Mode::Teach);
        assert_eq!(c.teach_wall_mask(), 1);
        assert!((c.state.target[0] - 0.2).abs() < 0.00001);
        assert!(matches!(
            c.state.compliant[0],
            Some(CompliantCommand::SoftLimit { .. })
        ));
        c.state.guidance.as_mut().unwrap().started =
            Some(Instant::now().checked_sub(GUIDANCE_RAMP).unwrap());
        std::thread::sleep(Duration::from_millis(8));
        assert_eq!(c.tick(None).unwrap().mode, Mode::Teach);
        assert!(c.state.feedforward[0].torque < c.state.feedforward[0].gravity);
        c.governor.chain_mut().measured = 0.19;
        c.state.q[0] = 0.19;
        assert_eq!(c.tick(None).unwrap().mode, Mode::Teach);
        assert_eq!(c.teach_wall_mask(), 0);
        assert!(matches!(
            c.state.compliant[0],
            Some(CompliantCommand::Guided { .. })
        ));
    }

    #[test]
    fn two_soft_limits_keep_the_third_joint_guidable_and_return_in_the_damiao_plant() {
        use sx_damiao_can::{
            chain::{DamiaoAxis, DamiaoChain, MAX_COAST},
            sim::Sim,
        };
        let (base, _, mut config) = controller_fixture();
        let mut motors = Vec::new();
        let mut links = String::from("<robot name='wall'><link name='base'/>");
        let mut settings = Vec::new();
        config.joints.clear();
        config.max_seconds = 20.0;
        for (i, name) in [
            "left_elbow_pitch_joint",
            "right_elbow_pitch_joint",
            "left_gripper_joint1",
        ]
        .into_iter()
        .enumerate()
        {
            let jaw = i == 2;
            let mut axis = base.axes()[0].clone();
            axis.joint = name.into();
            axis.gripper = jaw;
            axis.binding.bus_id = [1, 2, 7][i];
            axis.binding.model = ActuatorModel::new(if jaw {
                "damiao_dm4310"
            } else {
                "damiao_dm4340"
            });
            axis.binding.reduction = if jaw { 110.0 } else { 1.0 };
            axis.binding.sign = if jaw || i == 1 { -1 } else { 1 };
            axis.lower = if jaw { 0.0 } else { -1.0 };
            axis.upper = if jaw { 0.05 } else { 1.0 };
            let ends = [
                axis.actuator_from_joint(axis.lower),
                axis.actuator_from_joint(axis.upper),
            ];
            let kind = if jaw { "prismatic" } else { "revolute" };
            let mass = if i == 1 {
                "<inertial><origin xyz='0 0.1 0'/><mass value='0.4'/><inertia ixx='0.01' ixy='0' ixz='0' iyy='0.01' iyz='0' izz='0.01'/></inertial>"
            } else {
                ""
            };
            write!(links, "<link name='part{i}'>{mass}</link><joint name='{name}' type='{kind}'><parent link='base'/><child link='part{i}'/><axis xyz='1 0 0'/><limit lower='{}' upper='{}' effort='150' velocity='1'/></joint>", axis.lower, axis.upper).unwrap();
            settings.push(serde_json::json!({"joint":name,"coordinate_gain":1.0,"coordinate_offset":0.0,
                "gravity_scale":1.0,"damping":if jaw {12.1} else {0.04},
                "friction_coulomb":0.0,"friction_scale":0.0,"torque_limit":if jaw {88.0} else {11.2},
                "torque_slew_rate":if jaw {2200.0} else {20.0}, "hand_feel": {"encoder_velocity_bin":0.01465}}));
            config.joints.push(name.into());
            motors.push(DamiaoAxis {
                axis,
                master_id: u16::try_from(17 + i).unwrap(),
                kp: 1.0,
                kd: 0.01,
                motor_lower: ends[0].min(ends[1]),
                motor_upper: ends[0].max(ends[1]),
                can_timeout: None,
                coast: MAX_COAST,
                reports_enable_state: true,
            });
        }
        links.push_str("</robot>");
        let digest = "a".repeat(64);
        let profile = serde_json::json!({"schema":"sx.guidance/v1","description_sha256":digest,
            "drive_sha256":digest,"gravity":[0,0,-9.81],"model_urdf":links,"joints":settings});
        let profile = GuidanceProfile::parse(&profile.to_string(), &digest, &digest).unwrap();
        let model = Dynamics::of(&links, [0.0, 0.0, -9.81]).unwrap();
        let bus = Sim::for_axes(&motors).with_mit_dynamics();
        let chain = DamiaoChain::open(bus.clone(), motors.clone()).unwrap();
        let mut c = Controller::with_guidance(chain, model, config, Some(profile)).unwrap();
        c.tick(Some(Action::Engage)).unwrap();
        c.tick(Some(Action::Teach)).unwrap();
        c.state.guidance.as_mut().unwrap().started =
            Some(Instant::now().checked_sub(GUIDANCE_RAMP).unwrap());
        let set_pose = |i: usize, q: f64| {
            bus.state()
                .motors
                .get_mut(&motors[i].axis.binding.bus_id)
                .unwrap()
                .q = motors[i].axis.actuator_from_joint(q);
        };
        // Simulate an upper arm limit and an upper jaw limit simultaneously.
        set_pose(0, 1.004);
        set_pose(2, 0.0503);
        c.state.q[0] = 1.004;
        c.state.read_at = Instant::now()
            .checked_sub(Duration::from_millis(7))
            .unwrap();
        let before = bus.state().frames.len();
        assert_eq!(c.tick(None).unwrap().mode, Mode::Teach);
        assert_eq!(c.teach_wall_mask(), 5);
        set_pose(1, 0.001);
        std::thread::sleep(Duration::from_millis(7));
        c.tick(None).unwrap();
        assert!(c.state.q[1] > 0.0005);
        assert!(matches!(
            c.state.compliant[1],
            Some(CompliantCommand::Guided { .. })
        ));
        assert!(c.state.feedforward[1].gravity.abs() > 0.02);
        let elbow_id = motors[0].axis.binding.bus_id;
        // A person resisting the spring can hold the elbow past the old stall deadline.
        let ordinary_friction = bus.state().motors[&elbow_id].dynamics.unwrap().coulomb;
        bus.state()
            .motors
            .get_mut(&elbow_id)
            .unwrap()
            .dynamics
            .as_mut()
            .unwrap()
            .coulomb = 5.0;
        let held_since = Instant::now();
        while held_since.elapsed() < Duration::from_millis(3150) {
            std::thread::sleep(Duration::from_millis(7));
            assert_eq!(c.tick(None).unwrap().mode, Mode::Teach);
            assert_ne!(c.teach_wall_mask() & 1, 0);
            assert!(c.state.feedforward[1].gravity.abs() > 0.02);
            assert!((c.state.feedforward[0].torque - c.state.feedforward[0].gravity).abs() <= 1.5);
        }
        bus.state()
            .motors
            .get_mut(&elbow_id)
            .unwrap()
            .dynamics
            .as_mut()
            .unwrap()
            .coulomb = ordinary_friction;
        let end = Instant::now() + Duration::from_secs(8);
        while c.teach_wall_mask() != 0 {
            assert!(
                Instant::now() < end,
                "plant did not return: q={:?}, efforts={:?}, motion={:?}",
                c.state.q,
                c.state.feedforward,
                c.state.last_motion
            );
            std::thread::sleep(Duration::from_millis(7));
            assert_eq!(c.tick(None).unwrap().mode, Mode::Teach);
            for motor in bus.state().motors.values() {
                assert_eq!(motor.state, 1);
                assert_eq!(motor.dynamics.unwrap().kp, 0.0);
            }
        }
        assert!(c.state.q[0] <= 1.0 && c.state.q[2] <= 0.05);
        assert!(
            bus.state().frames[before..]
                .iter()
                .all(|f| f.data != [255, 255, 255, 255, 255, 255, 255, 253])
        );
    }

    fn check_standalone_jaw_engagement(joint: &str, id: u16, reduction: f64) {
        use sx_damiao_can::{
            chain::{DamiaoAxis, DamiaoChain, MAX_COAST},
            sim::Sim,
        };

        let (lower, upper) = (0.0, 0.05);
        let damping = 0.001 * reduction.powi(2);
        let (governor, _, mut config) = controller_fixture();
        let mut axis = governor.axes()[0].clone();
        axis.joint = joint.into();
        axis.binding.bus_id = id;
        axis.binding.model = ActuatorModel::new("damiao_dm4310");
        axis.binding.sign = -1;
        axis.binding.reduction = reduction;
        axis.lower = lower;
        axis.upper = upper;
        axis.gripper = true;
        assert!(axis.is_b601_jaw());
        assert_eq!(axis.b601_closed_jaw_position(-0.00079), 0.0);
        axis.motion.speed = std::f64::consts::TAU * 2.0 / reduction;
        let motor = DamiaoAxis {
            axis: axis.clone(),
            master_id: 17,
            kp: 0.8,
            kd: 0.001,
            motor_lower: axis.actuator_from_joint(axis.upper),
            motor_upper: axis.actuator_from_joint(axis.lower),
            can_timeout: None,
            coast: MAX_COAST,
            reports_enable_state: true,
        };
        let bus = Sim::for_axes(std::slice::from_ref(&motor));
        bus.state().motors.get_mut(&axis.binding.bus_id).unwrap().q =
            axis.actuator_from_joint(-0.00079);

        let chain = DamiaoChain::open(bus, vec![motor]).unwrap();
        let urdf = format!(
            "<robot name='b601'><link name='base'/><link name='finger'/><joint name='{joint}' type='prismatic'><parent link='base'/><child link='finger'/><axis xyz='1 0 0'/><limit lower='{lower}' upper='{upper}' effort='120' velocity='0.1'/></joint></robot>"
        );
        let model = Dynamics::of(&urdf, [0.0, 0.0, -9.81]).unwrap();
        let digest = "a".repeat(64);
        let profile = serde_json::json!({
            "schema": "sx.guidance/v1", "description_sha256": digest, "drive_sha256": digest,
            "gravity": [0.0, 0.0, -9.81],
            "model_urdf": urdf,
            "joints": [{
                "joint": joint, "coordinate_gain": -reduction, "coordinate_offset": 0.0,
                "gravity_scale": 0.0, "damping": damping, "friction_coulomb": 0.0,
                "friction_scale": 0.0, "torque_limit": 0.8, "torque_slew_rate": 20.0,
                "hand_feel": {"encoder_velocity_bin": 0.01465, "friction": [
                    {"magnitude": 0.04, "deadband": 0.02, "ramp": 0.22}
                ]}
            }]
        });
        let profile = GuidanceProfile::parse(&profile.to_string(), &digest, &digest).unwrap();
        config.joints = vec![joint.into()];
        let mut controller =
            Controller::with_guidance(chain, model, config, Some(profile)).unwrap();
        assert_eq!(
            controller.tick(Some(Action::Engage)).unwrap().mode,
            Mode::Hold
        );

        // A stopped motor can report either torque code on either side of zero.
        let half_torque_bin = 10.0 * reduction / 4095.0;
        let receipt = controller.governor.chain_mut().command(&[0.0]).unwrap();
        let mut step = controller.controller();
        step.state.dq[0] = 0.0;
        step.state.last_motion[0].velocity = Some(0.0);
        step.state.last_motion[0].received_at = Some(Instant::now());
        step.state.last_motion[0].torque = Some(half_torque_bin);
        step.accumulate_settled_support(&receipt);
        step.state.settled_support.began =
            Some(Instant::now().checked_sub(SUPPORT_WINDOW).unwrap());
        step.state.last_motion[0].torque = Some(-5.0 * half_torque_bin);
        step.accumulate_settled_support(&receipt);
        assert!(step.state.settled_support.ready());
        step.state.last_motion[0].torque = Some(6.0 * half_torque_bin);
        step.accumulate_settled_support(&receipt);
        assert!(!step.state.settled_support.ready());

        // Reproduce the reported overspeed with the actual right-jaw motor feedback rate.
        let mut fast = receipt;
        fast.feedback[0].velocity = 12.637362;
        fast.feedback[0].torque = -0.100122;
        assert!(step.check_feedback(&fast, false).is_ok());
        step.state.mode = Mode::Teach;
        assert!(step.check_feedback(&fast, true).is_ok());
        step.state.selected[0] = false;
        assert!(step.check_feedback(&fast, true).is_ok());
        step.state.selected[0] = true;

        step.state.q[0] = 0.02;
        step.state.read_at = Instant::now()
            .checked_sub(Duration::from_millis(20))
            .unwrap();
        assert!(step.observe(true).is_ok());
        step.state.mode = Mode::Hold;
        step.state.q[0] = 0.02;
        step.state.read_at = Instant::now()
            .checked_sub(Duration::from_millis(20))
            .unwrap();
        assert!(step.observe(true).is_ok());

        step.state.mode = Mode::Teach;
        fast.feedback[0].torque = 20.0;
        assert!(step.check_feedback(&fast, true).is_ok());
        fast.feedback[0].torque = 20.01;
        assert!(
            step.check_feedback(&fast, true)
                .unwrap_err()
                .contains("feedback torque")
        );
    }

    #[test]
    fn motion_diagnostics_preserve_signed_joint_units_and_real_receipt_time() {
        let received = Instant::now()
            .checked_sub(Duration::from_millis(20))
            .expect("20 ms clock history");
        let motion = MeasuredMotion::from_native(1.5, -3.0, -2.0, Some(received));
        assert!((motion.velocity.unwrap() + 0.75).abs() < 1e-12);
        assert!((motion.torque.unwrap() - 6.0).abs() < 1e-12);
        assert_eq!(motion.received_at, Some(received));
        let absent = MeasuredMotion::from_native(f64::NAN, f64::INFINITY, -2.0, None);
        assert!(
            absent.velocity.is_none() && absent.torque.is_none() && absent.received_at.is_none()
        );
        let invalid_gain = MeasuredMotion::from_native(1.0, 1.0, 0.0, Some(received));
        assert!(invalid_gain.velocity.is_none() && invalid_gain.torque.is_none());
    }
}
