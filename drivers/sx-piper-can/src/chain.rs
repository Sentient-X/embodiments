//! A guarded whole-body controller as seven native position channels. The
//! actuator identity is the commissioned controller port, with no claims about
//! the individual motors behind it.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use sx_embodiment_drivers::can::CanPort;
use sx_embodiment_drivers::{
    ActuatorBinding, ActuatorBus, ActuatorChain, ActuatorModel, Axes, AxisMotion, AxisReading,
    BoundAxis, ChainError, ChainFailure, Clock, CommandRange, Evidence, Receipt, StopReport,
    TargetError, check_reach,
};
use thiserror::Error;

use crate::limits::{narrow_inside_lower, narrow_inside_upper, widen};
use crate::wire::{MICRON_PER_METER, MILLIDEG_PER_RAD};
use crate::{GuardedPiper, MeasuredState, PiperError, PiperLimits};

/// A refusal before the first write or a possibly partial dispatch.
#[derive(Debug, Error)]
pub enum PiperChainError {
    #[error(transparent)]
    Target(#[from] TargetError),
    #[error("the first target must hold the measured position")]
    FirstHold,
    #[error(transparent)]
    Driver(#[from] PiperError),
    #[error("controller failure: {source}. Disable unconfirmed: {disable}")]
    UnconfirmedStop {
        source: PiperError,
        disable: PiperError,
    },
}

impl ChainError for PiperChainError {
    fn failure(&self) -> ChainFailure {
        match self {
            Self::FirstHold | Self::Target(_) => ChainFailure::Refused,
            Self::Driver(_) | Self::UnconfirmedStop { .. } => ChainFailure::Fault,
        }
    }
}

/// The same guarded command, feedback and ownership rules on every CAN link.
pub struct PiperChain<P: CanPort, C: Clock> {
    arm: GuardedPiper<P, C>,
    observed: Option<Axes<f64>>,
    commanded: Option<Axes<AxisReading>>,
    axes: [BoundAxis; 7],
    ranges: [CommandRange; 7],
    maximum_step: [f64; 7],
    poll_budget: Duration,
    stop_budget: Duration,
    /// Read before the controller is enabled ([`ActuatorChain::heed_stop`]): one frame enables
    /// all seven of its channels.
    stop: Arc<AtomicBool>,
}

fn duration(seconds: f64) -> Result<Duration, PiperError> {
    Duration::try_from_secs_f64(seconds)
        .ok()
        .filter(|d| !d.is_zero())
        .ok_or(PiperError::Limits(
            "controller timing outside representable range",
        ))
}

impl<P: CanPort, C: Clock> PiperChain<P, C> {
    /// Bind an exclusively opened controller with its evidence and cancellation
    /// handlers already installed. Acquire only by observation. Recovery, when
    /// required, is a separate explicit guarded operation before this point.
    ///
    /// # Errors
    /// Unknown ownership, invalid limits, or a missing, untrusted or enabled reading.
    pub fn new(
        arm: GuardedPiper<P, C>,
        port: &str,
        names: &[String; 7],
    ) -> Result<Self, PiperError> {
        if arm.enable_attempted() {
            return Err(PiperError::AlreadyActive);
        }
        if port.is_empty() || port.chars().any(char::is_whitespace) {
            return Err(PiperError::Startup(
                "missing commissioned controller identity",
            ));
        }
        let limits = arm.limits();
        let poll_budget = duration(limits.maximum_age_s)?.min(duration(limits.period_s())?);
        let stop_budget = duration(limits.startup_timeout_s)?
            .saturating_add(crate::guarded::POLL)
            .saturating_add(arm.port().frame_allowance().saturating_mul(2))
            .saturating_add(poll_budget);
        // Leave one wire increment for the driver's independent bit-exact step check.
        let maximum_step = std::array::from_fn(|i| {
            limits.maximum_step[i]
                - if i == 6 {
                    MICRON_PER_METER.recip()
                } else {
                    MILLIDEG_PER_RAD.recip()
                }
        });
        if maximum_step.iter().any(|step| {
            let speed = step * limits.control_hz;
            speed <= 0.0 || !(speed * limits.control_hz).is_finite()
        }) {
            return Err(PiperError::Limits(
                "insufficient wire margin or invalid controller speed",
            ));
        }
        let axes = std::array::from_fn(|i| {
            let speed = maximum_step[i] * limits.control_hz;
            BoundAxis {
                joint: names[i].clone(),
                lower: limits.lower[i],
                upper: limits.upper[i],
                port: port.to_owned(),
                binding: ActuatorBinding {
                    model: ActuatorModel::INTEGRATED_POSITION,
                    bus: ActuatorBus::new("integrated_position"),
                    bus_id: [1, 2, 3, 4, 5, 6, 7][i],
                    sign: 1,
                    reduction: 1.0,
                },
                zero: 0.0,
                direction: 1,
                home: None,
                gripper: i == 6,
                motion: AxisMotion {
                    speed,
                    acceleration: speed * limits.control_hz,
                    inertia: 0.0,
                },
            }
        });
        let ranges = std::array::from_fn(|i| CommandRange {
            lower: f64::from(narrow_inside_lower(limits.lower[i])),
            upper: f64::from(narrow_inside_upper(limits.upper[i])),
        });
        if ranges.iter().any(|r| r.lower >= r.upper) {
            return Err(PiperError::Limits("no representable travel inside limits"));
        }
        let mut chain = Self {
            arm,
            observed: None,
            commanded: None,
            axes,
            ranges,
            maximum_step,
            poll_budget,
            stop_budget,
            stop: Arc::default(),
        };
        chain.observe()?;
        Ok(chain)
    }

    /// The controller's independently enforced limits.
    #[must_use]
    pub fn limits(&self) -> &PiperLimits {
        self.arm.limits()
    }

    /// Steps safe for projection before the driver's quantized check.
    #[must_use]
    pub const fn maximum_step(&self) -> &[f64; 7] {
        &self.maximum_step
    }

    fn readings(sample: MeasuredState) -> Axes<AxisReading> {
        widen(&sample.position)
            .into_iter()
            .map(|position| AxisReading::Fresh {
                position,
                // Charge every axis the oldest plausible arrival.
                received: sample.oldest,
            })
            .collect()
    }

    fn observe(&mut self) -> Result<MeasuredState, PiperError> {
        self.observed = None;
        let sample = self.arm.poll(self.poll_budget)?;
        self.observed = Some(Axes::from_slice(&widen(&sample.position)));
        Ok(sample)
    }

    /// A failed enable can have reached the controller. Keep that uncertainty
    /// across stops if the drivers never acknowledged the enable.
    fn abort(&mut self, source: PiperError) -> PiperChainError {
        self.observed = None;
        if self.arm.enable_attempted()
            && let Err(disable) = self.arm.disable()
        {
            return PiperChainError::UnconfirmedStop { source, disable };
        }
        PiperChainError::Driver(source)
    }
}

impl<P: CanPort, C: Clock> ActuatorChain for PiperChain<P, C> {
    type Error = PiperChainError;
    type Feedback = ();

    fn axes(&self) -> &[BoundAxis] {
        &self.axes
    }
    fn commandable(&self) -> &[CommandRange] {
        &self.ranges
    }

    fn last_observed(&self) -> Option<Axes<f64>> {
        self.observed
    }

    fn command_readings(&self) -> Option<Axes<AxisReading>> {
        self.commanded
    }

    fn read_positions(&mut self) -> Axes<AxisReading> {
        match self.observe() {
            Ok(sample) => Self::readings(sample),
            Err(_) => Axes::from_slice(&[AxisReading::default(); 7]),
        }
    }

    fn command(&mut self, joints: &[f64]) -> Result<Receipt<()>, PiperChainError> {
        self.observed = None;
        self.commanded = None;
        check_reach(&self.axes, &self.ranges, None, joints)?;
        let target: &[f64; 7] = joints.try_into().map_err(|_| TargetError::Width {
            expected: self.axes.len(),
            actual: joints.len(),
        })?;
        if self.arm.is_active() {
            self.arm.command(target).map_err(|e| self.abort(e))?;
        } else {
            if self.arm.enable_attempted() {
                return Err(self.abort(PiperError::DisableUnconfirmed));
            }
            // Only the measured hold may acquire the controller. A refused
            // acquisition confers no authority to send even a disable.
            let sample = self.arm.poll(self.poll_budget)?;
            if widen(&sample.position).map(f64::to_bits) != target.map(f64::to_bits) {
                return Err(PiperChainError::FirstHold);
            }
            if self.stop.load(Ordering::Acquire) {
                return Err(PiperError::Cancelled.into());
            }
            self.arm.enable().map_err(|e| self.abort(e))?;
        }
        let sample = self.observe().map_err(|e| self.abort(e))?;
        self.commanded = Some(Self::readings(sample));
        let observed = Axes::from_slice(&widen(&sample.position));
        Ok(Receipt {
            evidence: Evidence::DispatchAttempted,
            observed,
            feedback: Axes::new(),
        })
    }

    fn heed_stop(&mut self, stop: Arc<AtomicBool>) {
        self.stop = stop;
    }

    fn stop(&mut self) -> StopReport {
        self.observed = None;
        self.commanded = None;
        let mut report = StopReport::default();
        // Startup and probing stops are read-only until we attempted enable.
        if (self.arm.enable_attempted() && self.arm.disable().is_err()) || self.observe().is_err() {
            report.unproven = self.axes.iter().map(|a| a.binding.bus_id).collect();
        }
        report
    }

    fn stop_budget(&self) -> Duration {
        self.stop_budget
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sx_embodiment_drivers::fresh_positions;

    use crate::limits::example;
    use crate::sim::{SimClock, SimPort, controller, paced_controller};

    fn open(port: SimPort, clock: SimClock) -> Result<PiperChain<SimPort, SimClock>, PiperError> {
        let arm = GuardedPiper::new(port, clock, example())?;
        PiperChain::new(
            arm,
            "controller",
            &std::array::from_fn(|i| format!("axis{i}")),
        )
    }

    fn chain() -> PiperChain<SimPort, SimClock> {
        let (port, clock) = paced_controller(Duration::from_secs_f64(example().period_s()));
        open(port, clock).unwrap()
    }

    #[test]
    fn no_write_before_first_measured_hold_and_no_unproven_stop() {
        let mut body = chain();
        assert!(body.last_observed().is_some());
        let rest = fresh_positions(&body.read_positions()).unwrap();
        let mut target = rest.clone();
        target[0] += body.maximum_step()[0];
        assert!(matches!(
            body.command(&target),
            Err(PiperChainError::FirstHold)
        ));
        assert!(body.last_observed().is_none());
        assert!(body.arm.port().firmware().sent.is_empty());
        body.command(&rest).unwrap();
        assert!(
            body.arm
                .port()
                .firmware()
                .enabled
                .iter()
                .all(|&enabled| enabled)
        );
        let receipt = body.command(&target).unwrap();
        assert_eq!(body.last_observed(), Some(receipt.observed));
        assert!(body.command_readings().is_some());
        assert_eq!(receipt.evidence, Evidence::DispatchAttempted);
        assert!(receipt.observed[0] > rest[0]);
        body.arm.port().firmware().ignore_disable = true;
        assert!(!body.stop().is_proven());
        assert!(body.last_observed().is_none());
        assert!(body.command_readings().is_none());
        body.arm.port().firmware().ignore_disable = false;
        assert!(body.stop().is_proven());
        assert!(body.last_observed().is_some());
    }

    #[test]
    fn startup_refuses_foreign_or_missing_enable_feedback_without_writing() {
        for i in 0..7 {
            let (port, clock) = controller();
            port.firmware().enabled[i] = true;
            assert!(matches!(
                open(port.clone(), clock),
                Err(PiperError::StartupEnabled { .. })
            ));
            assert!(port.firmware().sent.is_empty());
        }
        let (port, clock) = controller();
        port.firmware().silent.push(crate::wire::GRIPPER_FEEDBACK);
        assert!(matches!(
            open(port.clone(), clock),
            Err(PiperError::MissingFeedback(_))
        ));
        assert!(port.firmware().sent.is_empty());
    }

    #[test]
    fn before_the_first_hold_even_stop_is_an_observation() {
        let (port, clock) = controller();
        let mut body = open(port.clone(), clock).unwrap();
        assert!(body.stop().is_proven());
        let rest = fresh_positions(&body.read_positions()).unwrap();
        port.firmware().enabled[2] = true;
        assert!(!body.stop().is_proven());
        assert!(body.last_observed().is_none());
        assert!(matches!(
            body.command(&rest),
            Err(PiperChainError::Driver(PiperError::StartupEnabled { .. }))
        ));
        assert!(port.firmware().sent.is_empty());
        port.firmware().enabled[2] = false;
        port.firmware().silent.push(crate::wire::MOTOR_FEEDBACK[2]);
        assert!(!body.stop().is_proven());
        assert!(port.firmware().sent.is_empty());
    }

    #[test]
    fn no_cached_feedback_is_returned_as_a_new_measurement() {
        let (port, clock) = controller();
        let mut body = open(port.clone(), clock).unwrap();
        let initial = body.last_observed().unwrap();
        port.run(Duration::from_secs(1));
        port.firmware().joints_millideg[0] += 10;
        let measured = fresh_positions(&body.read_positions()).unwrap();
        assert!(measured[0] > initial[0]);
        // Queue a complete second broadcast, then silence one joint.
        // Taking even the newest frame from that queue would falsely pass.
        port.run(crate::sim::BROADCAST);
        port.firmware().silent.push(crate::wire::JOINT_FEEDBACK[0]);
        assert!(fresh_positions(&body.read_positions()).is_none());
        assert!(body.last_observed().is_none());
        assert!(port.firmware().sent.is_empty());
    }

    #[test]
    fn unpaced_port_keeps_cadence_and_does_not_sleep_a_control_period() {
        let (port, clock) = controller();
        let mut body = open(port.clone(), clock).unwrap();
        let rest = fresh_positions(&body.read_positions()).unwrap();
        body.command(&rest).unwrap();
        port.run(Duration::from_millis(100));
        let mut target = fresh_positions(&body.read_positions()).unwrap();
        target[0] += body.maximum_step()[0] / 2.0;
        let before = port.firmware().time;
        body.command(&target).unwrap();
        assert!(port.firmware().time.checked_sub(before).unwrap() < Duration::from_millis(100));
        assert!(matches!(
            body.command(&rest),
            Err(PiperChainError::Driver(PiperError::Cadence))
        ));
        assert!(body.stop().is_proven());
    }

    #[test]
    fn a_failed_setup_disables_only_the_arm_we_tried_to_enable_and_preserves_both_errors() {
        for phase in [
            crate::DispatchPhase::Requested,
            crate::DispatchPhase::Dispatched,
        ] {
            let (port, clock) = controller();
            let mut body = open(port.clone(), clock).unwrap();
            body.arm.try_observe_setup(move |event| {
                if event.phase == phase {
                    return Err("full journal".to_owned());
                }
                Ok(())
            });
            let rest = fresh_positions(&body.read_positions()).unwrap();
            port.firmware().ignore_disable = true;
            let result = body.command(&rest);
            assert!(matches!(result, Err(PiperChainError::UnconfirmedStop{
                source: PiperError::SetupEvidence { phase: p, .. },
                disable: PiperError::DisableUnconfirmed
            }) if p == phase));
            assert!(body.arm.enable_attempted());
            assert!(body.last_observed().is_none());
            assert!(port.firmware().sent.contains(&crate::wire::disable_all()));
            assert_eq!(
                port.firmware()
                    .sent
                    .iter()
                    .any(|f| crate::wire::JOINT_CTRL.contains(&f.id)),
                phase == crate::DispatchPhase::Dispatched
            );
            port.firmware().ignore_disable = false;
            assert!(body.stop().is_proven());
            assert!(!body.arm.enable_attempted());
        }
    }

    #[test]
    fn cancellation_before_acknowledgement_cannot_prove_a_stop() {
        use std::sync::{
            Arc,
            atomic::{AtomicBool, Ordering},
        };
        // Cover both a superseded enable and a delayed one that actually
        // executes after the first fresh disabled reports.
        for (delay, ignored) in [(20, false), (120, true)] {
            let (port, clock) = controller();
            let mut body = open(port.clone(), clock).unwrap();
            let rest = fresh_positions(&body.read_positions()).unwrap();
            let flag = Arc::new(AtomicBool::new(false));
            body.arm.set_cancellation(flag.clone());
            port.firmware().enable_delay = Duration::from_millis(delay);
            port.firmware().ignore_disable = ignored;
            port.at(Duration::from_millis(15), move |_| {
                flag.store(true, Ordering::Release);
            });
            assert!(matches!(
                body.command(&rest),
                Err(PiperChainError::UnconfirmedStop {
                    source: PiperError::Cancelled,
                    disable: PiperError::DisableUnconfirmed,
                })
            ));
            assert!(port.ever_enabled());
            assert!(port.firmware().sent.contains(&crate::wire::disable_all()));
            assert!(!body.stop().is_proven());
            assert_eq!(port.firmware().enabled, [false; 7]);
            port.run(Duration::from_millis(200));
            assert_eq!(port.firmware().enabled, [ignored; 7]);
            assert!(body.arm.enable_attempted());
            assert!(!body.stop().is_proven());
            assert!(body.last_observed().is_none());
        }
    }

    #[test]
    fn failed_enable_send_retains_ownership_until_a_stop_can_be_proven() {
        let (port, clock) = controller();
        let mut body = open(port.clone(), clock).unwrap();
        let rest = fresh_positions(&body.read_positions()).unwrap();
        port.firmware().refuse_sends = true;
        assert!(matches!(
            body.command(&rest),
            Err(PiperChainError::UnconfirmedStop {
                source: PiperError::Link(_),
                disable: PiperError::DisableRequestsFailed(_),
            })
        ));
        port.firmware().refuse_sends = false;
        assert!(!body.stop().is_proven());
        assert!(body.arm.enable_attempted());
        assert!(!port.ever_enabled());
    }

    #[test]
    fn position_channels_cannot_be_opened_as_a_physical_drive() {
        let axis = &chain().axes[0];
        assert!(ActuatorModel::parse(axis.binding.model.wire()).is_none());
        assert!(ActuatorBus::parse(axis.binding.bus.wire()).is_none());
        assert!(axis.binding.model.rating().peak_torque_nm.abs() < f64::EPSILON);
    }
}
