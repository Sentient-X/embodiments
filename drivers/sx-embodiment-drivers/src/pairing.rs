//! Retarget calibrated leader positions to a follower in its native state order.
//!
//! The matrix handles permutation, direction and units. The arm approaches its mapped pose
//! along one line from the measured pose. A finger can move independently on that same tick.
//! These are requested positions. The governor and the driver still own actual motion.

use crate::{ActuatorChain, Axes, CommandRange, MAX_AXES};
use thiserror::Error;

#[derive(Debug, Error, PartialEq, Eq)]
pub enum PairingError {
    #[error("pairing requires one row and one step limit per follower axis")]
    Width,
    #[error("invalid leader coefficients for follower axis {0}")]
    Coefficients(usize),
    #[error("invalid command range or step limit for follower axis {0}")]
    Limits(usize),
    #[error("the leader sample must be finite and match the matrix columns")]
    Leader,
    #[error("follower axis {0} is outside its calibrated range")]
    Measurement(usize),
    #[error("no representable step toward the goal for follower axis {0}")]
    Step(usize),
    #[error("non-finite mapping for follower axis {0}")]
    Overflow(usize),
}

#[derive(Debug)]
struct Row {
    weights: Vec<f64>,
    range: CommandRange,
    maximum_step: f64,
    gripper: bool,
}

/// A pairing starts with absolute targets. [`Self::rebase`] captures a relative handover.
#[derive(Debug)]
pub struct Pairing {
    rows: Vec<Row>,
    leader_reference: Axes<f64>,
    follower_reference: Axes<f64>,
}

/// One leader sample in follower coordinates, before station control and driver dispatch.
#[derive(Debug, PartialEq)]
pub struct Mapped {
    /// The full request, including any excursion beyond the calibrated travel.
    pub requested: Axes<f64>,
    /// The goal clipped to each axis's commandable range.
    pub target: Axes<f64>,
    /// Indices clipped in `target`, in native order.
    pub clamped: Axes<usize>,
    /// The next step from measured positions toward `target`.
    pub admitted: Axes<f64>,
    /// Whether every measured coordinate is already within one step of its goal.
    pub aligned: bool,
}

impl Pairing {
    /// Bind the matrix and per-sample step limits to the opened follower's travel and fingers.
    ///
    /// # Errors
    ///
    /// Refuses missing, non-finite or unmapped rows, invalid limits and rows that
    /// do not cover the calibrated leader's coordinates exactly.
    pub fn new(
        chain: &impl ActuatorChain,
        matrix: Vec<Vec<f64>>,
        maximum_step: &[f64],
        leader_width: usize,
    ) -> Result<Self, PairingError> {
        Self::calibrated(
            matrix,
            chain.commandable(),
            chain.axes().iter().map(|axis| axis.gripper),
            maximum_step,
            leader_width,
        )
    }

    fn calibrated(
        matrix: Vec<Vec<f64>>,
        ranges: &[CommandRange],
        grippers: impl ExactSizeIterator<Item = bool>,
        maximum_step: &[f64],
        leader_width: usize,
    ) -> Result<Self, PairingError> {
        let width = matrix.len();
        if !(1..=MAX_AXES).contains(&width)
            || width != ranges.len()
            || width != grippers.len()
            || width != maximum_step.len()
        {
            return Err(PairingError::Width);
        }
        if !(1..=MAX_AXES).contains(&leader_width) {
            return Err(PairingError::Leader);
        }
        let mut rows = Vec::with_capacity(width);
        for (i, (weights, gripper)) in matrix.into_iter().zip(grippers).enumerate() {
            if weights.len() != leader_width
                || !weights.iter().all(|w| w.is_finite())
                || weights.iter().all(|w| *w == 0.0)
            {
                return Err(PairingError::Coefficients(i));
            }
            let range = ranges[i];
            let step = maximum_step[i];
            let span = range.upper - range.lower;
            if !(step.is_finite() && step > 0.0 && span.is_finite() && span > 0.0) {
                return Err(PairingError::Limits(i));
            }
            rows.push(Row {
                weights,
                range,
                maximum_step: step,
                gripper,
            });
        }
        Ok(Self {
            rows,
            leader_reference: Axes::filled(0.0, leader_width),
            follower_reference: Axes::filled(0.0, width),
        })
    }

    fn check(&self, leader: &[f64], measured: &[f64]) -> Result<(), PairingError> {
        if leader.len() != self.leader_reference.len() || !leader.iter().all(|v| v.is_finite()) {
            return Err(PairingError::Leader);
        }
        if measured.len() != self.rows.len() {
            return Err(PairingError::Width);
        }
        for (i, row) in self.rows.iter().enumerate() {
            if !row.range.admits(measured[i]) {
                return Err(PairingError::Measurement(i));
            }
        }
        Ok(())
    }

    /// Capture both measured poses together so an unchanged leader requests no motion.
    ///
    /// # Errors
    ///
    /// A missing, non-finite or out-of-range coordinate leaves both references unchanged.
    pub fn rebase(&mut self, leader: &[f64], measured: &[f64]) -> Result<(), PairingError> {
        self.check(leader, measured)?;
        self.leader_reference.copy_from_slice(leader);
        self.follower_reference.copy_from_slice(measured);
        Ok(())
    }

    /// Map one calibrated position sample from the current references.
    ///
    /// # Errors
    ///
    /// Refuses invalid poses, arithmetic overflow or a cap too small to make progress.
    pub fn map(&self, leader: &[f64], measured: &[f64]) -> Result<Mapped, PairingError> {
        self.check(leader, measured)?;
        let mut moved = Axes::from_slice(leader);
        for (value, reference) in moved.iter_mut().zip(self.leader_reference.iter()) {
            *value -= reference;
        }
        let mut requested = Axes::new();
        let mut target = Axes::new();
        let mut clamped = Axes::new();
        let mut aligned = true;
        let mut arm_scale = 1.0_f64;
        for (i, row) in self.rows.iter().enumerate() {
            let offset: f64 = row
                .weights
                .iter()
                .zip(moved.iter())
                .map(|(w, x)| w * x)
                .sum();
            let goal = self.follower_reference[i] + offset;
            if !goal.is_finite() {
                return Err(PairingError::Overflow(i));
            }
            if !row.range.admits(goal) {
                clamped.push(i);
            }
            requested.push(goal);
            target.push(goal.clamp(row.range.lower, row.range.upper));
            let distance = (target[i] - measured[i]).abs();
            if distance > row.maximum_step {
                aligned = false;
                if !row.gripper {
                    arm_scale = arm_scale.min(row.maximum_step / distance);
                }
            }
        }
        let mut admitted = Axes::new();
        for (i, row) in self.rows.iter().enumerate() {
            let start = measured[i];
            let delta = target[i] - start;
            let scale = if row.gripper { 1.0 } else { arm_scale };
            let next = if scale < 1.0 || delta.abs() > row.maximum_step {
                start + (delta * scale).clamp(-row.maximum_step, row.maximum_step)
            } else {
                target[i]
            };
            // Adding a small step to a large position can round outward by one ulp.
            let next = if (next - start).abs() > row.maximum_step {
                if next > start {
                    next.next_down()
                } else {
                    next.next_up()
                }
            } else {
                next
            };
            let next = next.clamp(start.min(target[i]), start.max(target[i]));
            if (next - start).abs() > row.maximum_step
                || (delta.abs() > row.maximum_step && (next - start).abs() == 0.0)
            {
                return Err(PairingError::Step(i));
            }
            admitted.push(next);
        }
        Ok(Mapped {
            requested,
            target,
            clamped,
            admitted,
            aligned,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const RANGE: CommandRange = CommandRange {
        lower: -1.0,
        upper: 1.0,
    };

    // Two arm coordinates and one finger from four leader coordinates. The finger is
    // deliberately in the middle. The fourth coordinate is unused.
    fn pairing() -> Pairing {
        Pairing::calibrated(
            vec![
                vec![0.0, -1.0, 0.0, 0.0],
                vec![0.0, 0.0, 2.0, 0.0],
                vec![0.5, 0.0, 0.0, 0.0],
            ],
            &[RANGE; 3],
            [false, true, false].into_iter(),
            &[0.25, 0.125, 0.25],
            4,
        )
        .unwrap()
    }

    #[test]
    fn clips_before_scaling_and_moves_fingers_independently() {
        let mapped = pairing().map(&[1.0, 2.0, 1.0, 0.0], &[0.0; 3]).unwrap();
        assert_eq!(mapped.requested.as_slice(), &[-2.0, 2.0, 0.5]);
        assert_eq!(mapped.clamped.as_slice(), &[0, 1]);
        assert_eq!(mapped.target.as_slice(), &[-1.0, 1.0, 0.5]);
        assert_eq!(mapped.admitted.as_slice(), &[-0.25, 0.125, 0.125]);
        assert!(!mapped.aligned);
        let pairing = pairing();
        let allocations = allocation_counter::measure(|| {
            let sample = pairing.map(&[1.0, 2.0, 1.0, 0.0], &[0.0; 3]).unwrap();
            assert_eq!(sample, mapped);
        });
        assert_eq!(allocations.count_total, 0);
    }

    #[test]
    fn relative_handover_is_atomic_and_keeps_the_measured_pose() {
        let mut pairing = pairing();
        let leader = [1.0, 0.25, -0.5, 0.5];
        let rest = [0.8, -0.25, 0.5];
        pairing.rebase(&leader, &rest).unwrap();
        assert_eq!(
            pairing.rebase(&[0.0; 4], &[0.0, 0.0, 1.01]),
            Err(PairingError::Measurement(2))
        );
        let held = pairing.map(&leader, &rest).unwrap();
        assert!(held.aligned);
        assert_eq!(held.admitted.as_slice(), &rest);
        let moved = pairing.map(&[0.75, 0.25, -0.4375, 1.0], &rest).unwrap();
        assert_eq!(moved.admitted.as_slice(), &[0.8, -0.125, 0.375]);
        assert!(moved.aligned);
    }

    #[test]
    fn never_saturates_invalid_measurements_or_overflow() {
        let pairing = pairing();
        for invalid in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(
                pairing.map(&[invalid; 4], &[0.0; 3]),
                Err(PairingError::Leader)
            );
            assert_eq!(
                pairing.map(&[0.0; 4], &[invalid; 3]),
                Err(PairingError::Measurement(0))
            );
        }
        assert_eq!(
            pairing.map(&[f64::MAX; 4], &[0.0; 3]),
            Err(PairingError::Overflow(1))
        );
        assert_eq!(pairing.map(&[0.0; 3], &[0.0; 3]), Err(PairingError::Leader));
        assert_eq!(pairing.map(&[0.0; 4], &[0.0; 4]), Err(PairingError::Width));
    }

    #[test]
    fn refuses_incomplete_or_invalid_calibration_at_construction() {
        let build = |matrix, steps: &[f64]| {
            Pairing::calibrated(matrix, &[RANGE; 2], [false, true].into_iter(), steps, 1)
        };
        for row in [vec![], vec![1.0, 0.0], vec![0.0], vec![f64::NAN]] {
            assert_eq!(
                build(vec![vec![1.0], row], &[1.0; 2]).unwrap_err(),
                PairingError::Coefficients(1)
            );
        }
        assert_eq!(
            build(vec![vec![1.0]; 2], &[1.0]).unwrap_err(),
            PairingError::Width
        );
        assert_eq!(
            build(vec![vec![1.0]; 2], &[1.0, 0.0]).unwrap_err(),
            PairingError::Limits(1)
        );
        // A rectangular matrix can still describe the wrong leader.
        assert_eq!(
            build(vec![vec![1.0, 0.0]; 2], &[1.0; 2]).unwrap_err(),
            PairingError::Coefficients(0)
        );
    }

    #[test]
    fn refuses_a_cap_smaller_than_the_next_position() {
        let pairing = Pairing::calibrated(
            vec![vec![1.0]],
            &[RANGE],
            [false].into_iter(),
            &[f64::MIN_POSITIVE],
            1,
        )
        .unwrap();
        assert_eq!(pairing.map(&[1.0], &[-1.0]), Err(PairingError::Step(0)));
    }

    #[test]
    fn steps_toward_either_endpoint_stay_within_the_cap_after_rounding() {
        let pairing =
            Pairing::calibrated(vec![vec![1.0]], &[RANGE], [false].into_iter(), &[0.1], 1).unwrap();
        for goal in [1.0, -1.0] {
            let mut measured = -goal;
            for _ in 0..22 {
                let mapped = pairing.map(&[goal], &[measured]).unwrap();
                let next = mapped.admitted[0];
                assert!((next - measured).abs() <= 0.1 && RANGE.admits(next));
                measured = next;
            }
            assert_eq!(measured.to_bits(), goal.to_bits());
        }
    }
}
