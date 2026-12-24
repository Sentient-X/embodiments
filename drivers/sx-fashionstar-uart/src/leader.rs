//! The StarArm102-LD leader read through its FashionStar servos, never written: ported from the
//! bench recorder's `StarArmLeader` (`fleet/human-demonstrations/station_demonstrations/drivers/
//! stararm102.py`, retired by its follow-up).
//!
//! Each read discards unread input, asks all seven servos for their monitor answer, and returns
//! the seven joint coordinates only when every servo answered for itself within the read budget.
//! Calibration maps each encoder's degrees into the registered StarArm102-LD's radians:
//! `q = radians((deg - turn_deg - zero_deg) * scale)`. With [`EncoderTurns::StartupModelRange`]
//! the whole-turn offset of each encoder is chosen once, from the first complete read, as the one
//! turn that puts it inside its joint's range, and is never recomputed.

use std::time::Instant;

use sx_embodiment_drivers::Clock;
use sx_embodiment_drivers::serial::SerialPort;
use thiserror::Error;

use crate::protocol::{Packets, sync_monitor_request};

/// The leader's seven coordinates, by servo id 0..6.
pub const JOINTS: [&str; 7] = [
    "joint1",
    "joint2",
    "joint3",
    "joint4",
    "joint5",
    "joint6",
    "joint7_left",
];
/// The registered StarArm102-LD's joint box (`sx_embodiments/known/stararm102.py`, read through
/// `sx_actions.joint_readout`), radians.
#[allow(clippy::approx_constant)]
pub const LOWER: [f64; 7] = [-2.27, 0.0, -3.14, -1.57, -1.2, -3.14, 0.0];
// 3.14 and 1.57 are the description's declared bounds, not approximations of pi.
#[allow(clippy::approx_constant)]
pub const UPPER: [f64; 7] = [2.27, 3.14, 0.0, 2.2, 1.2, 3.14, 1.57];
/// The leader's serial rate (`stararm102.py`, `PortHandler(port, 1_000_000)`).
pub const BAUD: u32 = 1_000_000;

#[derive(Debug, Error, PartialEq)]
pub enum LeaderError {
    #[error(
        "calibration requires seven finite zeros, nonzero scales, and nonnegative input margins"
    )]
    Calibration,
    #[cfg(any(test, feature = "sim"))]
    #[error("leader pose requires one in-range, representable angle per joint")]
    Pose,
    #[error("leader read budget must be finite and positive")]
    Budget,
    #[error("leader serial link failed: {0}")]
    Link(String),
    #[error("leader monitor read exceeded its freshness budget")]
    Late,
    #[error("missing/wrong leader servo reply: {0}")]
    MissingReply(&'static str),
    #[error(
        "no unique startup turn for {0}; check the default mapping or supply measured calibration"
    )]
    NoUniqueTurn(&'static str),
    #[error("encoder turn calculation exceeds numeric range")]
    TurnRange,
    #[error("leader measurement exceeds calibrated input margin: {0}")]
    OutsideMargin(&'static str),
}

/// Whether the encoders' whole turns are taken as calibrated or chosen at startup.
#[derive(Clone, Copy, Debug, Eq, PartialEq, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EncoderTurns {
    Calibrated,
    StartupModelRange,
}

/// `q_rad = radians((encoder_deg - session_turns_deg - zero_deg) * scale)`, every coordinate
/// explicit; no vendor signs or offsets assumed.
#[derive(Clone, Debug, PartialEq, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StarArmCalibration {
    pub zero_deg: [f64; 7],
    pub scale: [f64; 7],
    /// Admits boundary jitter before a value is bounded to its joint's range.
    pub input_margin_deg: [f64; 7],
    pub encoder_turns: EncoderTurns,
}

impl StarArmCalibration {
    /// # Errors
    ///
    /// [`LeaderError::Calibration`] for a non-finite value, a zero scale or a negative margin.
    pub fn checked(self) -> Result<Self, LeaderError> {
        let finite = self
            .zero_deg
            .iter()
            .chain(&self.scale)
            .chain(&self.input_margin_deg)
            .all(|v| v.is_finite());
        if !finite || self.scale.contains(&0.0) || self.input_margin_deg.iter().any(|m| *m < 0.0) {
            return Err(LeaderError::Calibration);
        }
        Ok(self)
    }
}

/// One calibrated leader pose and the host-side span of the serial exchange it came from.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LeaderSample {
    pub joints: [f64; 7],
    pub started: Instant,
    pub completed: Instant,
}

/// The leader on its serial link.
pub struct StarArmLeader<S: SerialPort, C: Clock> {
    port: S,
    clock: C,
    calibration: StarArmCalibration,
    maximum_read_s: f64,
    turns_deg: Option<[f64; 7]>,
    packets: Packets,
}

impl<S: SerialPort, C: Clock> StarArmLeader<S, C> {
    /// # Errors
    ///
    /// [`LeaderError::Budget`] for a read budget that is not finite and positive.
    pub fn new(
        port: S,
        clock: C,
        calibration: StarArmCalibration,
        maximum_read_s: f64,
    ) -> Result<Self, LeaderError> {
        if !maximum_read_s.is_finite() || maximum_read_s <= 0.0 {
            return Err(LeaderError::Budget);
        }
        Ok(Self {
            port,
            clock,
            calibration,
            maximum_read_s,
            turns_deg: None,
            packets: Packets::default(),
        })
    }

    /// The link, for its own counters.
    #[must_use]
    pub const fn port(&self) -> &S {
        &self.port
    }

    /// One complete, fresh, calibrated pose.
    ///
    /// # Errors
    ///
    /// The link's error; [`LeaderError::Late`] past the read budget; a servo that did not answer
    /// for itself; no unique startup turn; a coordinate beyond its range and margin. A refused
    /// read leaves the session's turn choice unmade.
    pub fn read(&mut self) -> Result<LeaderSample, LeaderError> {
        let link = |error: std::io::Error| LeaderError::Link(error.to_string());
        let started = self.clock.now();
        // A fresh exchange: nothing from an earlier one is taken for this one's answer.
        self.port.clear_port().map_err(link)?;
        self.packets = Packets::default();
        let request = sync_monitor_request(&[0, 1, 2, 3, 4, 5, 6]);
        self.port.write_port(&request).map_err(link)?;
        let mut degrees: [Option<f64>; 7] = [None; 7];
        let mut buffer = [0u8; 256];
        while degrees.iter().any(Option::is_none) {
            if self.elapsed_s(started) > self.maximum_read_s {
                break;
            }
            let read = self.port.read_port(&mut buffer).map_err(link)?;
            self.packets.extend(&buffer[..read]);
            while let Some(monitor) = self.packets.next_monitor() {
                if let Some(slot) = degrees.get_mut(usize::from(monitor.id)) {
                    *slot = monitor.degrees().or(*slot);
                }
            }
            if read == 0 {
                std::thread::yield_now();
            }
        }
        let completed = self.clock.now();
        // A servo still silent at the budget is named; a complete read that took too long is late.
        let mut raw = [0.0f64; 7];
        for (index, value) in degrees.iter().enumerate() {
            raw[index] = value.ok_or(LeaderError::MissingReply(JOINTS[index]))?;
        }
        if completed.saturating_duration_since(started).as_secs_f64() > self.maximum_read_s {
            return Err(LeaderError::Late);
        }
        let turns = match self.turns_deg {
            Some(turns) => turns,
            None => self.startup_turns(&raw)?,
        };
        let mut joints = [0.0f64; 7];
        for i in 0..7 {
            let measured = ((raw[i] - turns[i] - self.calibration.zero_deg[i])
                * self.calibration.scale[i])
                .to_radians();
            let margin = self.calibration.input_margin_deg[i].to_radians();
            if !measured.is_finite() || measured < LOWER[i] - margin || measured > UPPER[i] + margin
            {
                return Err(LeaderError::OutsideMargin(JOINTS[i]));
            }
            joints[i] = measured.clamp(LOWER[i], UPPER[i]);
        }
        // Chosen once, from a complete accepted read; never recomputed during control.
        self.turns_deg = Some(turns);
        Ok(LeaderSample {
            joints,
            started,
            completed,
        })
    }

    fn elapsed_s(&self, since: Instant) -> f64 {
        self.clock
            .now()
            .saturating_duration_since(since)
            .as_secs_f64()
    }

    /// The whole-turn offsets this session reads with (`stararm102.py`, `read`'s first-sample
    /// branch).
    fn startup_turns(&self, raw: &[f64; 7]) -> Result<[f64; 7], LeaderError> {
        let calibration = &self.calibration;
        if calibration.encoder_turns == EncoderTurns::Calibrated {
            return Ok([0.0; 7]);
        }
        let mut turns = [0.0f64; 7];
        for i in 0..7 {
            let (zero, scale, margin) = (
                calibration.zero_deg[i],
                calibration.scale[i],
                calibration.input_margin_deg[i],
            );
            let lower_deg = LOWER[i].to_degrees() - margin;
            let upper_deg = UPPER[i].to_degrees() + margin;
            let (a, b) = (zero + lower_deg / scale, zero + upper_deg / scale);
            let (low, high) = (a.min(b), a.max(b));
            let lower_turn = (raw[i] - high) / 360.0;
            let upper_turn = (raw[i] - low) / 360.0;
            if ![low, high, lower_turn, upper_turn]
                .iter()
                .all(|v| v.is_finite())
            {
                return Err(LeaderError::TurnRange);
            }
            let (first, last) = (lower_turn.ceil(), upper_turn.floor());
            // Whole numbers from ceil and floor: equal or a whole turn apart.
            #[allow(clippy::float_cmp)]
            let ambiguous = first != last;
            if ambiguous {
                return Err(LeaderError::NoUniqueTurn(JOINTS[i]));
            }
            turns[i] = 360.0 * first;
        }
        Ok(turns)
    }
}

#[cfg(any(test, feature = "sim"))]
impl StarArmLeader<crate::sim::SimLeader, crate::sim::SimClock> {
    /// Set a simulated joint pose in radians, then read it through the normal serial exchange.
    ///
    /// # Errors
    /// Refuses incomplete or unrepresentable poses before encoding, then all errors of
    /// [`Self::read`]. A saturating float cast in the simulated servo must never turn an
    /// invalid input into a plausible encoder reading.
    pub fn read_at(&mut self, pose: &[f64]) -> Result<LeaderSample, LeaderError> {
        if pose.len() != JOINTS.len() {
            return Err(LeaderError::Pose);
        }
        let mut degrees = [0.0; JOINTS.len()];
        for (i, angle) in pose.iter().enumerate() {
            // A whole turn outside the model is not a valid startup pose, even if
            // startup turn selection would wrap that encoder back into range.
            if !(LOWER[i]..=UPPER[i]).contains(angle) {
                return Err(LeaderError::Pose);
            }
            degrees[i] =
                self.calibration.zero_deg[i] + angle.to_degrees() / self.calibration.scale[i];
            let ticks = (degrees[i] * 10.0).round();
            // Exact integer comparison after rounding to servo ticks.
            #[allow(clippy::float_cmp)]
            let sentinel = ticks == f64::from(crate::protocol::NO_READING.0);
            if !(f64::from(i32::MIN)..=f64::from(i32::MAX)).contains(&ticks) || sentinel {
                return Err(LeaderError::Pose);
            }
        }
        for (i, value) in degrees.into_iter().enumerate() {
            self.port.set_degrees(i, value);
        }
        self.read()
    }
}

#[cfg(test)]
#[allow(clippy::float_cmp)]
mod tests {
    use std::time::Duration;

    use super::*;
    use crate::sim::{self, SimLeader};

    fn default_calibration() -> StarArmCalibration {
        // fleet/human-demonstrations/config/stararm102-default.json
        StarArmCalibration {
            zero_deg: [0.0; 7],
            scale: [1.0; 7],
            input_margin_deg: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            encoder_turns: EncoderTurns::StartupModelRange,
        }
        .checked()
        .expect("valid")
    }

    fn leader(degrees: [f64; 7]) -> (SimLeader, StarArmLeader<SimLeader, sim::SimClock>) {
        let (port, clock) = sim::leader(degrees);
        let reader =
            StarArmLeader::new(port.clone(), clock, default_calibration(), 0.02).expect("budget");
        (port, reader)
    }

    #[test]
    fn invalid_calibration_or_budget_is_refused() {
        let mut zero_scale = default_calibration();
        zero_scale.scale[2] = 0.0;
        assert_eq!(zero_scale.checked(), Err(LeaderError::Calibration));
        let mut negative = default_calibration();
        negative.input_margin_deg[0] = -1.0;
        assert_eq!(negative.checked(), Err(LeaderError::Calibration));
        let mut nan = default_calibration();
        nan.zero_deg[6] = f64::NAN;
        assert_eq!(nan.checked(), Err(LeaderError::Calibration));
        let (port, clock) = sim::leader([0.0; 7]);
        assert!(matches!(
            StarArmLeader::new(port, clock, default_calibration(), 0.0),
            Err(LeaderError::Budget)
        ));
    }

    #[test]
    fn a_complete_read_is_calibrated_into_joint_radians() {
        let (port, mut reader) = leader([10.0, 45.0, -90.0, 0.0, 30.0, -10.0, 20.0]);
        let sample = reader.read().expect("read");
        assert!((sample.joints[1] - 45f64.to_radians()).abs() < 1e-12);
        assert!((sample.joints[2] + 90f64.to_radians()).abs() < 1e-12);
        assert!(sample.completed >= sample.started);
        // Read only: the one packet ever written is the monitor query.
        let written = port.written();
        assert!(
            written
                .iter()
                .all(|p| *p == sync_monitor_request(&[0, 1, 2, 3, 4, 5, 6]))
        );
    }

    #[test]
    fn a_servo_that_does_not_answer_refuses_the_read() {
        let (port, mut reader) = leader([0.0, 45.0, -90.0, 0.0, 0.0, 0.0, 20.0]);
        port.silence(4);
        assert_eq!(reader.read(), Err(LeaderError::MissingReply("joint5")));
    }

    #[test]
    fn a_servo_with_no_reading_refuses_the_read() {
        let (port, mut reader) = leader([0.0, 45.0, -90.0, 0.0, 0.0, 0.0, 20.0]);
        port.no_reading(6);
        assert_eq!(reader.read(), Err(LeaderError::MissingReply("joint7_left")));
    }

    #[test]
    fn an_answer_from_an_earlier_exchange_is_never_taken() {
        let (port, mut reader) = leader([0.0, 45.0, -90.0, 0.0, 0.0, 0.0, 20.0]);
        port.stale_answer(3, 170.0);
        port.silence(3);
        assert_eq!(reader.read(), Err(LeaderError::MissingReply("joint4")));
    }

    #[test]
    fn a_read_past_its_budget_refuses() {
        let (port, mut reader) = leader([0.0, 45.0, -90.0, 0.0, 0.0, 0.0, 20.0]);
        port.answer_after(Duration::from_millis(30));
        // Nothing has answered when the budget runs out: the read stops waiting and refuses.
        assert!(matches!(
            reader.read(),
            Err(LeaderError::Late | LeaderError::MissingReply(_))
        ));
    }

    #[test]
    fn a_complete_read_that_took_longer_than_its_budget_is_late() {
        let (port, clock) = sim::leader([0.0, 45.0, -90.0, 0.0, 0.0, 0.0, 20.0]);
        let mut reader =
            StarArmLeader::new(port.clone(), clock, default_calibration(), 0.004).expect("budget");
        // Every answer is in the first read, which itself takes 5 ms of a 4 ms budget.
        port.read_cost(Duration::from_millis(5));
        assert_eq!(reader.read(), Err(LeaderError::Late));
    }

    #[test]
    fn the_startup_turn_is_chosen_once_and_kept() {
        // joint1 reads 370 degrees: one turn past its range, so this session takes 360 off.
        let (port, mut reader) = leader([370.0, 45.0, -90.0, 0.0, 0.0, 0.0, 20.0]);
        let first = reader.read().expect("read");
        assert!((first.joints[0] - 10f64.to_radians()).abs() < 1e-12);
        // The encoder then crosses 360: the offset is not recomputed, so the joint follows.
        port.set_degrees(0, 350.0);
        let second = reader.read().expect("read");
        assert!((second.joints[0] + 10f64.to_radians()).abs() < 1e-12);
    }

    #[test]
    fn an_ambiguous_startup_turn_refuses() {
        // joint6 spans about +-180 degrees: at 180 (with a one-degree margin) two turns fit.
        let mut calibration = default_calibration();
        calibration.input_margin_deg[5] = 1.0;
        let (port, clock) = sim::leader([0.0, 45.0, -90.0, 0.0, 0.0, 180.0, 20.0]);
        let mut reader = StarArmLeader::new(port, clock, calibration, 0.02).expect("budget");
        assert_eq!(reader.read(), Err(LeaderError::NoUniqueTurn("joint6")));
    }

    #[test]
    fn a_pose_beyond_its_range_and_margin_refuses_and_inside_the_margin_is_bounded() {
        let (port, mut reader) = leader([0.0, 45.0, -90.0, 0.0, 0.0, 0.0, 20.0]);
        reader.read().expect("read");
        // joint7_left's margin is 1 degree: 90.5 is bounded onto 1.57 rad, 92 refused.
        port.set_degrees(6, 90.5);
        assert_eq!(reader.read().expect("bounded").joints[6], 1.57);
        port.set_degrees(6, 92.0);
        assert_eq!(
            reader.read(),
            Err(LeaderError::OutsideMargin("joint7_left"))
        );
        port.set_degrees(1, -5.0);
        assert_eq!(reader.read(), Err(LeaderError::OutsideMargin("joint2")));
    }
}
