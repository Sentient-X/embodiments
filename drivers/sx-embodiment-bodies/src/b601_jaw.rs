//! Resolve a B601 jaw encoder turn before opening the guarded motion chain.

use super::{BIMANUAL_ARM_D405, registered_body};
use std::time::{Duration, Instant};
use sx_embodiment_drivers::{AxisReading, BoundAxis};

/// Historical body named by the original review evidence.
pub const REVIEW_BODY: &str = "a01b32df0bd2bf624e582eab71af88d16969abfa7010107628150743f0950db0";

/// The reviewed calibration has its adjacent encoder turn below the nominal reading.
#[must_use]
pub fn alternate_turn(embodiment: &str) -> i8 {
    if embodiment == REVIEW_BODY
        || registered_body(embodiment).is_ok_and(|body| body.embodiment == BIMANUAL_ARM_D405)
    {
        -1
    } else {
        1
    }
}

const FRESH: Duration = Duration::from_millis(50);
pub(super) const JAW_NAMES: [&str; 2] = ["left_gripper_joint1", "right_gripper_joint1"];

fn check_jaw_feedback(
    axis: &BoundAxis,
    reading: &AxisReading,
    now: Instant,
    alternate: i8,
) -> Result<i8, String> {
    if let AxisReading::Fresh { position, received } = *reading
        && now
            .checked_duration_since(received)
            .is_some_and(|age| age <= FRESH)
        && axis.is_b601_jaw()
        && axis.binding.reduction.is_finite()
        && axis.binding.reduction > 0.0
    {
        let period = std::f64::consts::TAU / axis.binding.reduction;
        let mut matches = [0_i8, alternate].into_iter().filter(|&turn| {
            let q = position - f64::from(turn) * period;
            (axis.lower..=axis.upper).contains(&axis.b601_closed_jaw_position(q))
        });
        if let (Some(turn), None) = (matches.next(), matches.next()) {
            return Ok(turn);
        }
    }
    Err(format!(
        "{} needs a fresh unambiguous jaw reading",
        axis.joint
    ))
}

/// Resolve the measured left and right encoder turns before opening the motion chain.
/// This admission check issues no commands and leaves physical travel intact.
///
/// # Errors
/// Refuses a missing, stale or out-of-turn jaw reading.
pub fn resolve_startup_turns(
    bindings: &[BoundAxis],
    readings: &[AxisReading],
    now: Instant,
    alternate: i8,
) -> Result<[i8; 2], String> {
    if !matches!(alternate, -1 | 1) {
        return Err("Invalid alternate jaw encoder turn".into());
    }
    if bindings.len() != readings.len() {
        return Err("Incomplete startup feedback".into());
    }
    let mut turns = [0; 2];
    for (index, jaw) in JAW_NAMES.into_iter().enumerate() {
        let mut feedback = bindings
            .iter()
            .zip(readings)
            .filter(|(axis, _)| axis.joint == jaw);
        let (axis, reading) = feedback
            .next()
            .ok_or_else(|| format!("Missing startup feedback for {jaw}"))?;
        if feedback.next().is_some() {
            return Err(format!("Duplicate startup feedback for {jaw}"));
        }
        turns[index] = check_jaw_feedback(axis, reading, now, alternate)?;
    }
    Ok(turns)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn startup_refuses_stale_incomplete_or_ambiguous_feedback() {
        let body =
            registered_body("fb2c31c03f44983e2a8913f36f76076fd99ac430b3bcbf2fcb7e279c53a5bf9e")
                .unwrap();
        let mut jaws = body.axes[15..].to_vec();
        let now = Instant::now();
        let fresh = AxisReading::Fresh {
            position: 0.025,
            received: now,
        };
        let resolve = |axes: &[BoundAxis], readings: &[AxisReading]| {
            resolve_startup_turns(axes, readings, now, alternate_turn(&body.id))
        };
        assert_eq!(resolve(&jaws, &[fresh; 2]), Ok([0, 0]));
        assert!(resolve(&jaws, &[fresh]).is_err());
        for received in [
            now.checked_sub(FRESH + Duration::from_millis(1)).unwrap(),
            now + Duration::from_millis(1),
        ] {
            assert!(
                resolve(
                    &jaws,
                    &[
                        fresh,
                        AxisReading::Fresh {
                            position: 0.025,
                            received
                        }
                    ]
                )
                .is_err()
            );
        }
        jaws[0].binding.reduction = 160.0;
        assert!(
            resolve(
                &jaws,
                &[
                    AxisReading::Fresh {
                        position: 0.005,
                        received: now
                    },
                    fresh
                ]
            )
            .is_err()
        );
    }
}
