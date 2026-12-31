//! Local, attended policy and hand-guidance handoff. One owner, one motor tick.
//! Inference belongs outside this module. There is no arming or release action
//! in a policy reply and no queue of future targets.
use super::{Action, Controller, Mode, Snapshot};
use crate::teach_episode::MAX_AXES;
use std::time::Instant;
use sx_embodiment_drivers::{ActuatorChain, BoundAxis, CommandRange};

/// A local input event. Never derive an operator edge from policy output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Operator {
    Engage,
    Start,
    Toggle,
    Stop,
    Release,
}

/// One policy column. Tracking is in joint units (metres per finger for jaws).
pub struct Axis {
    pub joint: String,
    /// Native commandable travel within the installed action layout.
    pub range: CommandRange,
    pub tracking: f64,
    /// A B601 jaw's body axis. Its closed-position rule (a small negative reading is
    /// closed) applies to measured feedback here as it does in the driver.
    pub jaw: Option<BoundAxis>,
}

/// The host retains this ticket alongside the exact observation it submitted.
/// The model supplies only positions. Reuse after takeover is forbidden.
#[derive(Clone, Copy, Debug)]
pub struct Ticket {
    epoch: Instant,
    measured: Instant,
}

#[derive(Clone, Copy)]
pub struct Target<'a> {
    pub ticket: Ticket,
    pub positions: &'a [f64],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    Idle,
    Waiting,
    Running,
    TakingOver,
    Teaching,
    Returning,
    Stopped,
}

pub struct Sample {
    pub snapshot: Snapshot,
    pub phase: Phase,
    pub ticket: Option<Ticket>,
}

struct Column {
    index: usize,
    axis: Axis,
}

pub(super) struct Demand {
    columns: Vec<Column>,
    position: [f64; MAX_AXES],
}

impl Demand {
    pub(super) fn check(&self, measured: &[f64]) -> Result<(), String> {
        for (slot, col) in self.columns.iter().enumerate() {
            let q = measured.get(col.index).ok_or("missing policy feedback")?;
            let q = col
                .axis
                .jaw
                .as_ref()
                .map_or(*q, |jaw| jaw.b601_closed_jaw_position(*q));
            let error = (self.position[slot] - q).abs();
            if !q.is_finite() || !error.is_finite() || error > col.axis.tracking {
                return Err(format!(
                    "{} policy tracking or range error: measured {q:.5}, target {:.5}, error {error:.5} (limit {}), range [{:.5}, {:.5}]",
                    col.axis.joint,
                    self.position[slot],
                    col.axis.tracking,
                    col.axis.range.lower,
                    col.axis.range.upper,
                ));
            }
        }
        Ok(())
    }

    pub(super) fn apply(&self, q: &[f64], target: &mut [f64]) -> Result<(), String> {
        self.check(q)?;
        for (slot, col) in self.columns.iter().enumerate() {
            target[col.index] = self.position[slot];
        }
        Ok(())
    }
}

/// Owns a previously disarmed controller. Continue ticking after a fault to
/// maintain the controller's native hold. Only the operator requests release.
pub struct Session<C: ActuatorChain> {
    control: Controller<C>,
    phase: Phase,
    demand: Demand,
    epoch: Instant,
    last: Option<Instant>,
}

impl<C: ActuatorChain> Session<C> {
    /// Bind every selected axis once, in actor order, before engagement.
    ///
    /// # Errors
    /// Refuses a live controller, missing guidance, a partial or duplicate layout,
    /// or a range beyond the assignment or native chain.
    pub fn new(control: Controller<C>, layout: Vec<Axis>) -> Result<Self, String> {
        if control.mode() != Mode::Disarmed || layout.is_empty() || layout.len() > MAX_AXES {
            return Err("bind a nonempty policy to a disarmed controller".into());
        }
        let mut columns: Vec<Column> = Vec::with_capacity(layout.len());
        for axis in layout {
            let index = control.policy_axis(&axis)?;
            if columns.iter().any(|c| c.index == index)
                || !axis.tracking.is_finite()
                || axis.tracking <= 0.0
            {
                return Err("duplicate policy joint or invalid tracking tolerance".into());
            }
            columns.push(Column { index, axis });
        }
        if columns.len() != control.policy_width() {
            return Err("missing selected policy joint".into());
        }
        let now = Instant::now();
        Ok(Self {
            control,
            phase: Phase::Idle,
            demand: Demand {
                columns,
                position: [0.0; MAX_AXES],
            },
            epoch: now,
            last: None,
        })
    }

    /// Native feedback order. Targets follow the bound actor layout instead.
    #[must_use]
    pub fn joints(&self) -> Vec<String> {
        self.control.joints()
    }

    /// Run once per native tick, including when inference is pending. The operator
    /// always wins a same-tick race. Expiry and faults never restart the policy.
    ///
    /// # Errors
    /// Invalid data, lost feedback, expiry or native control failure latches a fault.
    pub fn tick(
        &mut self,
        event: Option<Operator>,
        target: Option<Target<'_>>,
    ) -> Result<Sample, String> {
        let result = self.step(event, target);
        if let Err(reason) = &result {
            self.phase = Phase::Stopped;
            if !matches!(self.control.mode(), Mode::Fault | Mode::Released) {
                self.control.fault(reason);
            }
        }
        result
    }

    fn step(
        &mut self,
        event: Option<Operator>,
        target: Option<Target<'_>>,
    ) -> Result<Sample, String> {
        let mut action = None;
        match (event, self.phase) {
            (Some(Operator::Stop), _) => {
                self.phase = Phase::Stopped;
                self.control.fault("local operator stop");
            }
            (Some(Operator::Release), _) => {
                self.phase = Phase::Stopped;
                action = Some(Action::Release);
            }
            (Some(Operator::Engage), Phase::Idle) if self.control.mode() == Mode::Disarmed => {
                action = Some(Action::Engage);
            }
            (Some(Operator::Start), Phase::Idle) | (None, Phase::Returning)
                if self.control.policy_start_ready() =>
            {
                self.begin();
            }
            (Some(Operator::Toggle), Phase::Running) => {
                self.phase = Phase::TakingOver;
                action = Some(Action::Hold);
            }
            (Some(Operator::Toggle), Phase::Teaching) if self.control.policy_stationary() => {
                self.phase = Phase::Returning;
                action = Some(Action::Hold);
            }
            // Both phases already hold. Re-entering Hold brakes again and clears
            // settled support. Refresh feedback normally before testing policy_ready.
            (Some(Operator::Toggle), Phase::Waiting | Phase::Returning) => {
                self.phase = Phase::TakingOver;
            }
            (None, Phase::TakingOver) if self.control.policy_ready() => {
                action = Some(Action::Teach);
            }
            _ => (),
        }
        if event.is_none()
            && matches!(self.phase, Phase::Waiting | Phase::Running)
            && let Some(frame) = target
        {
            self.accept(frame)?;
        }
        let snapshot = if self.phase == Phase::Running {
            self.control.policy_tick(&self.demand)?
        } else {
            self.control.tick(action)?
        };
        if self.phase == Phase::TakingOver && snapshot.mode == Mode::Teach {
            self.phase = Phase::Teaching;
        }
        let expected = match self.phase {
            Phase::Idle => matches!(snapshot.mode, Mode::Disarmed | Mode::Hold),
            Phase::Waiting | Phase::TakingOver | Phase::Returning => snapshot.mode == Mode::Hold,
            Phase::Running => snapshot.mode == Mode::Policy,
            Phase::Teaching => snapshot.mode == Mode::Teach,
            Phase::Stopped => matches!(snapshot.mode, Mode::Fault | Mode::Released),
        };
        if !expected {
            return Err("unexpected local controller mode".into());
        }
        let ticket = if matches!(self.phase, Phase::Waiting | Phase::Running) {
            let mut measured = snapshot.measured_at;
            for col in &self.demand.columns {
                measured = measured.min(
                    self.control
                        .policy_observed(col.index)
                        .ok_or("missing policy axis timestamp")?,
                );
            }
            Some(Ticket {
                epoch: self.epoch,
                measured,
            })
        } else {
            None
        };
        Ok(Sample {
            snapshot,
            phase: self.phase,
            ticket,
        })
    }

    pub(super) fn hold(&mut self, phase: Phase) -> Result<Sample, String> {
        let snapshot = self.control.tick(Some(Action::Hold))?;
        if snapshot.mode != Mode::Hold {
            return Err("could not return to Hold".into());
        }
        self.phase = phase;
        Ok(Sample {
            snapshot,
            phase,
            ticket: None,
        })
    }

    fn begin(&mut self) {
        self.epoch = Instant::now();
        self.phase = Phase::Waiting;
        self.last = None;
    }

    fn accept(&mut self, target: Target<'_>) -> Result<(), String> {
        let Ticket { epoch, measured } = target.ticket;
        if epoch != self.epoch {
            return Ok(());
        }
        if self.last.is_some_and(|last| measured <= last)
            || target.positions.len() != self.demand.columns.len()
        {
            return Err("late, repeated or incomplete policy target".into());
        }
        for (col, q) in self.demand.columns.iter().zip(target.positions) {
            if !q.is_finite() {
                return Err(format!("{} policy target is not finite", col.axis.joint));
            }
        }
        // A target past a travel limit is held at the limit (li-v17.47).
        for ((col, q), slot) in self
            .demand
            .columns
            .iter()
            .zip(target.positions)
            .zip(&mut self.demand.position)
        {
            *slot = q.clamp(col.axis.range.lower, col.axis.range.upper);
        }
        self.last = Some(measured);
        self.phase = Phase::Running;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::{Axis, Column, CommandRange, Demand, MAX_AXES};

    #[test]
    fn tracking_refuses_the_elbow_and_finger_errors_before_dispatch() {
        for (joint, limit, error) in [
            ("left_elbow_pitch_joint", 0.05, -0.052_232_8),
            ("right_gripper_joint1", 0.003, 0.003_026_561_019_278_905_4),
        ] {
            let mut request = Demand {
                columns: vec![Column {
                    index: 1,
                    axis: Axis {
                        joint: joint.into(),
                        jaw: None,
                        tracking: limit,
                        range: CommandRange {
                            lower: -0.1,
                            upper: 0.1,
                        },
                    },
                }],
                position: [0.0; MAX_AXES],
            };
            let mut commands = [0.0, 0.0];
            request.position[0] = error;
            assert!(
                request
                    .apply(&[0., 0.], &mut commands)
                    .unwrap_err()
                    .contains(joint)
            );
            assert_eq!(commands[1].to_bits(), 0.0f64.to_bits());
            request.position[0] = limit / 2.;
            request.apply(&[0., 0.], &mut commands).unwrap();
            assert_eq!(commands[1].to_bits(), (limit / 2.).to_bits());
            assert!(request.check(&[0., f64::NAN]).is_err());
        }
    }
}

pub mod live;
