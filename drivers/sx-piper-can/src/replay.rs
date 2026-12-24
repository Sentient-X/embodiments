//! The simulated integrated controller as a chain of virtual position channels.
//! It has no physical port constructor. Motor identities and ratings are undocumented,
//! so these channels cannot be resolved as a drive by the hardware registry.

use std::time::{Duration, Instant};

use sx_embodiment_drivers::{
    ActuatorBinding, ActuatorBus, ActuatorChain, ActuatorModel, Axes, AxisMotion, AxisReading,
    BoundAxis, ChainError, ChainFailure, CommandRange, Evidence, Receipt, StopReport, TargetError,
    check_reach,
};
use thiserror::Error;

use crate::limits::{example, narrow_inside_lower, narrow_inside_upper, widen};
use crate::sim::{BROADCAST, SimClock, SimPort, controller};
use crate::wire::{MICRON_PER_METER, MILLIDEG_PER_RAD};
use crate::{GuardedPiper, PiperError, PiperLimits};

/// A refusal before the first write or a possibly partial dispatch.
#[derive(Debug, Error)]
pub enum PiperChainError {
    #[error(transparent)]
    Target(#[from] TargetError),
    #[error("the first target must hold the measured position")]
    FirstHold,
    #[error(transparent)]
    Driver(#[from] PiperError),
}

impl ChainError for PiperChainError {
    fn failure(&self) -> ChainFailure {
        match self {
            Self::FirstHold | Self::Target(_) => ChainFailure::Refused,
            Self::Driver(_) => ChainFailure::Fault,
        }
    }
}

/// Simulated controller whose actual device and timing checks are the guarded driver's.
pub struct PiperChain {
    arm: GuardedPiper<SimPort, SimClock>,
    observed: Option<Axes<f64>>,
    commanded: Option<Axes<AxisReading>>,
    axes: [BoundAxis; 7],
    ranges: [CommandRange; 7],
    maximum_step: [f64; 7],
}

impl PiperChain {
    /// Open a disabled controller at the example calibration in native order.
    ///
    /// # Errors
    /// The driver rejected its setup or the simulated link failed.
    pub fn open(names: &[String; 7]) -> Result<Self, PiperError> {
        let limits = example();
        let (port, clock) = controller();
        let arm = GuardedPiper::new(port, clock, limits.clone())?;
        // Leave one wire increment for the driver's independent bit-exact step check.
        let maximum_step = std::array::from_fn(|i| {
            limits.maximum_step[i]
                - if i == 6 {
                    MICRON_PER_METER.recip()
                } else {
                    MILLIDEG_PER_RAD.recip()
                }
        });
        let axes = std::array::from_fn(|i| {
            let speed = maximum_step[i] * limits.control_hz;
            BoundAxis {
                joint: names[i].clone(),
                lower: limits.lower[i],
                upper: limits.upper[i],
                port: "replay".into(),
                binding: ActuatorBinding {
                    model: ActuatorModel::REPLAY,
                    bus: ActuatorBus::new("simulated_position"),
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
        let mut chain = Self {
            arm,
            observed: None,
            commanded: None,
            axes,
            ranges,
            maximum_step,
        };
        chain.observed = Some(Axes::from_slice(&chain.observe()?));
        Ok(chain)
    }

    /// A probe of this link's history, including an enable followed by an immediate stop.
    pub fn enable_probe(&self) -> impl Fn() -> bool + Send + Sync + 'static + use<> {
        let link = self.arm.port().clone();
        move || link.firmware().sent.contains(&crate::wire::enable_all())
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

    fn readings(pose: [f64; 7]) -> Axes<AxisReading> {
        let received = Instant::now();
        pose.into_iter()
            .map(|position| AxisReading::Fresh { position, received })
            .collect()
    }

    fn observe(&mut self) -> Result<[f64; 7], PiperError> {
        self.arm.wait(BROADCAST)?;
        let pose = if self.arm.is_active() {
            self.arm.held_state()?
        } else {
            self.arm.state()?
        };
        Ok(widen(&pose))
    }
}

impl ActuatorChain for PiperChain {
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
        self.observed = None;
        match self.observe() {
            Ok(pose) => {
                self.observed = Some(Axes::from_slice(&pose));
                Self::readings(pose)
            }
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
            self.arm.command(target)?;
        } else {
            // Enable is itself the first measured hold. Never write a second target here.
            if self.observe()?.map(f64::to_bits) != target.map(f64::to_bits) {
                return Err(PiperChainError::FirstHold);
            }
            self.arm.enable()?;
        }
        self.arm
            .wait(Duration::from_secs_f64(self.limits().period_s()))?;
        let pose = self.observe()?;
        self.commanded = Some(Self::readings(pose));
        let observed = Axes::from_slice(&pose);
        self.observed = Some(observed);
        Ok(Receipt {
            evidence: Evidence::DispatchAttempted,
            observed,
            feedback: Axes::new(),
        })
    }

    fn stop(&mut self) -> StopReport {
        self.observed = None;
        self.commanded = None;
        let mut report = StopReport::default();
        if self.arm.disable().is_err() {
            report.unproven = self.axes.iter().map(|a| a.binding.bus_id).collect();
        } else if let Ok(pose) = self.observe() {
            self.observed = Some(Axes::from_slice(&pose));
        }
        report
    }

    fn stop_budget(&self) -> Duration {
        Duration::from_secs_f64(self.arm.limits().startup_timeout_s) + BROADCAST
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sx_embodiment_drivers::fresh_positions;

    fn chain() -> PiperChain {
        PiperChain::open(&std::array::from_fn(|i| format!("axis{i}"))).unwrap()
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
    fn position_channels_cannot_be_opened_as_a_physical_drive() {
        let axis = &chain().axes[0];
        assert!(ActuatorModel::parse(axis.binding.model.wire()).is_none());
        assert!(ActuatorBus::parse(axis.binding.bus.wire()).is_none());
        assert!(axis.binding.model.rating().peak_torque_nm.abs() < f64::EPSILON);
    }
}
