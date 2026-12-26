//! Calibrated observations from the commissioned leader. Both links use the same
//! monitor exchange, freshness checks, encoder calibration and startup turn choice.
//! Only the simulation input can set an encoder pose.

use std::time::Duration;

use sx_embodiment_drivers::Clock;
pub use sx_fashionstar_uart::leader::JOINTS;
use sx_fashionstar_uart::{LeaderError, StarArmCalibration, StarArmLeader, leader::BAUD};
#[cfg(any(test, feature = "replay"))]
use sx_fashionstar_uart::{
    leader::{LOWER, UPPER},
    sim,
};
use thiserror::Error;

use crate::{OpenError, PortSource, SerialLink, bench::require_identity};

/// A complete calibrated read in native joint order and the measured exchange time.
#[derive(Debug, PartialEq)]
pub struct Sample {
    pub joints: [f64; JOINTS.len()],
    pub elapsed: Duration,
}

#[derive(Debug, Error)]
pub enum Error {
    #[error("invalid leader calibration: {0}")]
    Calibration(#[from] serde_json::Error),
    #[error(transparent)]
    Open(#[from] OpenError),
    #[error(transparent)]
    Monitor(#[from] LeaderError),
}

/// Read-only input. No transport handle or command interface escapes the reader.
pub struct Leader<C: Clock>(StarArmLeader<SerialLink, C>);

fn profile(calibration_json: &[u8], maximum_read: Duration) -> Result<StarArmCalibration, Error> {
    if maximum_read.is_zero() {
        return Err(LeaderError::Budget.into());
    }
    Ok(serde_json::from_slice::<StarArmCalibration>(calibration_json)?.checked()?)
}

impl<C: Clock> Leader<C> {
    /// Check the commissioned identity, calibration and read budget before opening
    /// the exclusive leader link. The clock must advance during a serial exchange.
    ///
    /// # Errors
    /// Invalid inputs or a missing, busy or unavailable bridge.
    pub fn open(
        ports: &mut dyn PortSource,
        serial: &str,
        clock: C,
        calibration_json: &[u8],
        maximum_read: Duration,
    ) -> Result<Self, Error> {
        require_identity(serial)?;
        let calibration = profile(calibration_json, maximum_read)?;
        let port = ports.open_serial(serial, BAUD)?;
        Self::on_link(port, clock, calibration, maximum_read)
    }

    fn on_link(
        port: SerialLink,
        clock: C,
        calibration: StarArmCalibration,
        maximum_read: Duration,
    ) -> Result<Self, Error> {
        Ok(Self(StarArmLeader::new(
            port,
            clock,
            calibration,
            maximum_read.as_secs_f64(),
        )?))
    }

    /// Read all coordinates together in radians.
    ///
    /// # Errors
    /// A missing, late or out-of-range reading refuses the entire sample.
    pub fn read(&mut self) -> Result<Sample, Error> {
        let sample = self.0.read()?;
        Ok(Sample {
            joints: sample.joints,
            elapsed: sample.completed.duration_since(sample.started),
        })
    }
}

/// Encoder input for a simulated link. No commissioned device can construct one.
#[cfg(any(test, feature = "replay"))]
pub struct SimInput {
    port: sim::SimLeader,
    calibration: StarArmCalibration,
}

#[cfg(any(test, feature = "replay"))]
impl SimInput {
    /// Place the simulated leader at a joint pose in radians before the next read.
    ///
    /// # Errors
    /// Invalid or unrepresentable poses leave all encoders unchanged.
    pub fn set_pose(&self, pose: &[f64]) -> Result<(), Error> {
        Ok(self.port.set_pose(&self.calibration, pose)?)
    }
}

#[cfg(any(test, feature = "replay"))]
impl Leader<sim::SimClock> {
    /// Open a reader and its separate simulation input with the capture profile.
    ///
    /// # Errors
    /// Refuses an invalid calibration or a zero read budget.
    pub fn simulated(
        calibration_json: &[u8],
        maximum_read: Duration,
    ) -> Result<(Self, SimInput), Error> {
        let calibration = profile(calibration_json, maximum_read)?;
        let (port, clock) = sim::leader(calibration.zero_deg);
        let input = SimInput {
            port: port.clone(),
            calibration: calibration.clone(),
        };
        Ok((
            Self::on_link(Box::new(port), clock, calibration, maximum_read)?,
            input,
        ))
    }
}

/// The offline station example supplies a pose and reads the result in one call.
#[cfg(any(test, feature = "replay"))]
pub struct ReplayLeader(Leader<sim::SimClock>, SimInput);

#[cfg(any(test, feature = "replay"))]
impl ReplayLeader {
    /// # Errors
    /// See [`Leader::simulated`].
    pub fn stararm(calibration_json: &[u8], maximum_read: Duration) -> Result<Self, Error> {
        let (leader, input) = Leader::simulated(calibration_json, maximum_read)?;
        Ok(Self(leader, input))
    }

    /// The model's neutral pose in radians, before encoder quantization.
    #[must_use]
    pub fn rest(&self) -> [f64; JOINTS.len()] {
        std::array::from_fn(|i| 0.0_f64.clamp(LOWER[i], UPPER[i]))
    }

    /// # Errors
    /// Refuses a malformed pose or a failed monitor read.
    pub fn read(&mut self, pose: &[f64]) -> Result<Sample, Error> {
        self.1.set_pose(pose)?;
        self.0.read()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const CALIBRATION: &[u8] = br#"{
        "zero_deg":[20,0,0,0,0,0,0],
        "scale":[-2,1,1,1,1,1,1],
        "input_margin_deg":[0,0,0,0,0,0,1],
        "encoder_turns":"startup_model_range"
    }"#;

    const BUDGET: Duration = Duration::from_millis(20);

    struct Bridge(sim::SimLeader);

    impl PortSource for Bridge {
        fn open(&mut self, _: &str) -> Result<crate::Port, OpenError> {
            panic!("a leader never opens a CAN link")
        }

        fn open_serial(&mut self, serial: &str, baud: u32) -> Result<SerialLink, OpenError> {
            assert_eq!(serial, "commissioned-leader");
            assert_eq!(baud, BAUD);
            Ok(Box::new(self.0.clone()))
        }
    }

    #[test]
    fn invalid_profile_budget_or_identity_never_opens_the_bridge() {
        let (port, clock) = sim::leader([0.0; 7]);
        let mut bridge = Bridge(port);
        // The bridge panics on any open with this identity.
        for serial in ["", "leader with spaces"] {
            assert!(matches!(
                Leader::open(&mut bridge, serial, clock.clone(), CALIBRATION, BUDGET),
                Err(Error::Open(_))
            ));
        }
        let mut config: serde_json::Value = serde_json::from_slice(CALIBRATION).unwrap();
        config["scale"][0] = 0.into();
        let zero_scale = serde_json::to_vec(&config).unwrap();
        for (profile, budget) in [
            (zero_scale.as_slice(), BUDGET),
            (b"{}".as_slice(), BUDGET),
            (CALIBRATION, Duration::ZERO),
        ] {
            assert!(Leader::open(&mut bridge, "unopened", clock.clone(), profile, budget).is_err());
            assert!(Leader::simulated(profile, budget).is_err());
        }
    }

    #[test]
    fn commissioned_and_simulated_links_use_the_same_read_path() {
        let (port, clock) = sim::leader([14.0, 45.0, -30.0, 0.0, 0.0, 0.0, 10.0]);
        let mut capture = Leader::open(
            &mut Bridge(port.clone()),
            "commissioned-leader",
            clock,
            CALIBRATION,
            BUDGET,
        )
        .unwrap();
        let (mut replay, input) = Leader::simulated(CALIBRATION, BUDGET).unwrap();
        let pose = [12.08_f64, 45.0, -30.0, 0.0, 0.0, 0.0, 10.0].map(f64::to_radians);
        input.set_pose(&pose).unwrap();
        assert_eq!(capture.read().unwrap(), replay.read().unwrap());
        assert_eq!(port.written(), input.port.written());
        // Starting with a good sample must not allow cached data to fill a missing reply.
        for bus in [&port, &input.port] {
            bus.silence(2);
            bus.stale_answer(2, -30.0);
        }
        for reader in [&mut capture, &mut replay] {
            assert!(matches!(
                reader.read(),
                Err(Error::Monitor(LeaderError::MissingReply("joint3")))
            ));
        }
    }

    #[test]
    fn replay_reads_the_calibrated_quantized_pose_and_charges_the_exchange() {
        let mut leader = ReplayLeader::stararm(CALIBRATION, Duration::from_millis(20)).unwrap();
        let mut pose = leader.rest();
        pose[0] = 12.08_f64.to_radians();
        let sample = leader.read(&pose).unwrap();
        // The offset and negative scale put the encoder at 13.96 degrees, read as 14.
        assert!((sample.joints[0] - 12.0_f64.to_radians()).abs() < 1e-12);
        assert_eq!(sample.elapsed, Duration::from_millis(2));
    }

    #[test]
    fn bad_input_and_an_expired_read_never_supply_a_pose() {
        let mut leader = ReplayLeader::stararm(CALIBRATION, Duration::from_millis(1)).unwrap();
        assert!(leader.read(&leader.rest()).is_err());
        let mut leader = ReplayLeader::stararm(CALIBRATION, Duration::from_millis(20)).unwrap();
        assert!(leader.read(&[]).is_err());
        for invalid in [std::f64::consts::TAU, f64::NAN] {
            let mut pose = leader.rest();
            pose[0] = invalid;
            assert!(leader.read(&pose).is_err());
        }
        assert!(leader.read(&leader.rest()).is_ok());
    }
}
