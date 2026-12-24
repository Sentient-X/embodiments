//! Read a simulated leader in native joint coordinates. Only the embodiment knows how to
//! produce the encoder readings for a requested pose or interpret the resulting packets.

use std::time::Duration;

use sx_fashionstar_uart::leader::{JOINTS, LOWER, UPPER};
use sx_fashionstar_uart::{StarArmCalibration, StarArmLeader, sim};
use thiserror::Error;

/// A complete calibrated read and its cost on the simulated link. The station owns the
/// session clock and places this span on its timeline.
#[derive(Debug)]
pub struct Sample {
    pub joints: [f64; JOINTS.len()],
    pub elapsed: Duration,
}

#[derive(Debug, Error)]
pub enum ReplayError {
    #[error("invalid leader calibration: {0}")]
    Calibration(#[from] serde_json::Error),
    #[error("leader replay refused: {0}")]
    Leader(String),
}

/// One leader per session. The reader keeps its startup turn choice across samples.
pub struct ReplayLeader(StarArmLeader<sim::SimLeader, sim::SimClock>);

impl ReplayLeader {
    /// Open a simulated StarArm102-LD with the same calibration document used for capture.
    ///
    /// # Errors
    /// Refuses an invalid calibration or a zero read budget.
    pub fn stararm(calibration_json: &[u8], maximum_read: Duration) -> Result<Self, ReplayError> {
        let calibration = serde_json::from_slice::<StarArmCalibration>(calibration_json)?
            .checked()
            .map_err(|e| ReplayError::Leader(e.to_string()))?;
        let (port, clock) = sim::leader(calibration.zero_deg);
        StarArmLeader::new(port, clock, calibration, maximum_read.as_secs_f64())
            .map(Self)
            .map_err(|e| ReplayError::Leader(e.to_string()))
    }

    /// The model's neutral pose in radians, before encoder quantization.
    #[must_use]
    pub fn rest(&self) -> [f64; JOINTS.len()] {
        std::array::from_fn(|i| 0.0_f64.clamp(LOWER[i], UPPER[i]))
    }

    /// Place the simulated leader at a joint pose in radians and perform one monitor read.
    ///
    /// # Errors
    /// Refuses malformed poses, invalid encoder readings, and late or incomplete exchanges.
    pub fn read(&mut self, pose: &[f64]) -> Result<Sample, ReplayError> {
        let sample = self
            .0
            .read_at(pose)
            .map_err(|e| ReplayError::Leader(e.to_string()))?;
        Ok(Sample {
            joints: sample.joints,
            elapsed: sample.completed.duration_since(sample.started),
        })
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
