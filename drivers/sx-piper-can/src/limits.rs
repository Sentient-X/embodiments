//! A bench's measured PiPER limits and its recovery allowance, ported from the bench recorder's
//! `PiperLimits` and `PiperRecovery` (`fleet/human-demonstrations/station_demonstrations/drivers/
//! piper/guarded.py:160-352`, removed by its follow-up). Positions are seven native coordinates:
//! six joint radians, then the gripper drive joint (`joint7`) in metres.
//!
//! Positions are held as `f32`, as the recorder's `Proprioception` arrays were, and compared with
//! `f64` limits, so a value at a bound is admitted or refused exactly as it was there.

use crate::error::PiperError;
use crate::wire::{
    MICRON_PER_METER, MILLIDEG_PER_RAD, meters_to_micron, millideg_to_rad, rad_to_millideg,
};

/// Seven native coordinates.
pub type Position = [f32; 7];

/// The registered PiPER's physical joint box (`sx_embodiments/known/piper.py`, `PIPER_ARM` and
/// `PIPER_GRIPPER`): a bench envelope must lie inside it.
pub const PHYSICAL_LOWER: [f64; 7] = [-2.6179, 0.0, -2.967, -1.745, -1.22, -2.09439, 0.0];
// 3.14 is the registry's declared bound, not an approximation of pi.
#[allow(clippy::approx_constant)]
pub const PHYSICAL_UPPER: [f64; 7] = [2.6179, 3.14, 0.0, 1.745, 1.22, 2.09439, 0.035];
/// The parallel jaw's travel: aperture is twice the drive joint (`PIPER_GRIPPER.travel_m`).
pub const APERTURE_TRAVEL_M: (f64, f64) = (0.0, 0.07);

/// Aperture from drive, clamped to the travel (`GripperSpec.aperture_from_drive`).
#[must_use]
pub fn aperture_from_drive(drive: f64) -> f64 {
    let (lo, hi) = (PHYSICAL_LOWER[6], PHYSICAL_UPPER[6]);
    let (closed, opened) = APERTURE_TRAVEL_M;
    let clamped = drive.clamp(lo, hi);
    closed + (clamped - lo) / (hi - lo) * (opened - closed)
}

/// Drive from aperture, clamped to the travel (`GripperSpec.drive_from_aperture`).
#[must_use]
pub fn drive_from_aperture(aperture: f64) -> f64 {
    let (lo, hi) = (PHYSICAL_LOWER[6], PHYSICAL_UPPER[6]);
    let (closed, opened) = APERTURE_TRAVEL_M;
    let clamped = aperture.clamp(closed, opened);
    lo + (clamped - closed) / (opened - closed) * (hi - lo)
}

/// Explicit bench limits and gripper feedback calibration; no hardware defaults.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "sim", derive(serde::Serialize))]
pub struct PiperLimits {
    pub lower: [f64; 7],
    pub upper: [f64; 7],
    pub maximum_step: [f64; 7],
    pub measured_endpoint_tolerance: [f64; 7],
    pub maximum_age_s: f64,
    pub maximum_skew_s: f64,
    pub startup_timeout_s: f64,
    pub control_hz: f64,
    pub speed_pct: u8,
    pub gripper_effort: u16,
    /// Aperture metres added to signed CAN feedback before physical-limit checks.
    pub gripper_aperture_feedback_offset_m: f64,
}

impl PiperLimits {
    /// The limits, checked as the recorder's `__post_init__` checked them (`guarded.py:176-216`).
    ///
    /// # Errors
    ///
    /// [`PiperError::Limits`] naming the first rule broken.
    pub fn checked(self) -> Result<Self, PiperError> {
        let positive = self
            .maximum_step
            .iter()
            .chain(&[
                self.maximum_age_s,
                self.maximum_skew_s,
                self.startup_timeout_s,
                self.control_hz,
            ])
            .all(|v| v.is_finite() && *v > 0.0);
        if !positive
            || !(1..=100).contains(&self.speed_pct)
            || !(1..=5000).contains(&self.gripper_effort)
            || !self.gripper_aperture_feedback_offset_m.is_finite()
        {
            return Err(PiperError::Limits(
                "invalid Piper timing, speed, effort, feedback calibration or step limits",
            ));
        }
        if self
            .measured_endpoint_tolerance
            .iter()
            .zip(&self.maximum_step)
            .any(|(t, s)| !t.is_finite() || *t < 0.0 || t > s)
        {
            return Err(PiperError::Limits(
                "measured endpoint tolerances must be finite, nonnegative and no larger than motion-step limits",
            ));
        }
        for i in 0..7 {
            let (lo, hi) = (self.lower[i], self.upper[i]);
            if !(PHYSICAL_LOWER[i] <= lo && lo < hi && hi <= PHYSICAL_UPPER[i]) {
                return Err(PiperError::Limits(
                    "bench envelope must be inside Piper physical bounds",
                ));
            }
        }
        Ok(self)
    }

    /// The command period, `1 / control_hz`.
    #[must_use]
    pub fn period_s(&self) -> f64 {
        1.0 / self.control_hz
    }

    /// Refuse a position outside the bench envelope (`guarded.py:218-240`).
    ///
    /// # Errors
    ///
    /// [`PiperError::OutsideEnvelope`] naming every coordinate out of bounds.
    pub fn require_position(&self, position: &[f64; 7]) -> Result<(), PiperError> {
        let mut violations = Vec::new();
        for (i, value) in position.iter().enumerate() {
            let name = if i < 6 {
                format!("joint{}", i + 1)
            } else {
                "gripper".to_owned()
            };
            let (scale, unit) = if i < 6 {
                (180.0 / std::f64::consts::PI, "deg")
            } else {
                (1000.0, "mm")
            };
            if !value.is_finite() {
                violations.push(format!("{name}=non-finite"));
            } else if !(self.lower[i] <= *value && *value <= self.upper[i]) {
                violations.push(format!(
                    "{name}={:.3}{unit} outside [{:.3}, {:.3}]{unit}",
                    value * scale,
                    self.lower[i] * scale,
                    self.upper[i] * scale
                ));
            }
        }
        if violations.is_empty() {
            Ok(())
        } else {
            Err(PiperError::OutsideEnvelope(violations.join("; ")))
        }
    }

    /// Snap only bounded endpoint feedback jitter onto the bound; command bounds stay exact
    /// (`guarded.py:242-263`).
    ///
    /// One departure: the recorder stored the bound itself into its `float32` array, and for
    /// seven of the example limits' fourteen bounds (gripper 0.035, joint3 -2.967, joints 4 and
    /// 5 both ends, joint2 3.14) that `float32` lies just outside the `f64` bound, so the check
    /// that followed refused the very jitter it meant to admit. Here the snapped value is the
    /// nearest `f32` inside the bound: never further out than the recorder's, and admitted.
    ///
    /// # Errors
    ///
    /// [`PiperError::OutsideEnvelope`] when the normalized position is still outside.
    pub fn normalize_measured_position(&self, position: &Position) -> Result<Position, PiperError> {
        let mut normalized = *position;
        for i in 0..7 {
            let measured = f64::from(position[i]);
            let tolerance = self.measured_endpoint_tolerance[i];
            if self.lower[i] - tolerance <= measured && measured < self.lower[i] {
                normalized[i] = narrow_inside_lower(self.lower[i]);
            } else if self.upper[i] < measured && measured <= self.upper[i] + tolerance {
                normalized[i] = narrow_inside_upper(self.upper[i]);
            }
        }
        self.require_position(&widen(&normalized))?;
        Ok(normalized)
    }

    /// Reject the original request first. Only the cast may be rounded inward.
    pub(crate) fn narrow_target(&self, target: &[f64; 7]) -> Result<Position, PiperError> {
        self.require_position(target)?;
        let mut proposal = target.map(narrow);
        for (i, value) in proposal.iter_mut().enumerate() {
            if f64::from(*value) > self.upper[i] {
                *value = narrow_inside_upper(self.upper[i]);
            } else if f64::from(*value) < self.lower[i] {
                *value = narrow_inside_lower(self.lower[i]);
            }
        }
        self.require_position(&widen(&proposal))?;
        Ok(proposal)
    }

    /// One aperture micron is half a drive micron. Compare the actual grid point
    /// without clamping it through the physical travel conversion.
    pub(crate) fn wire_gripper(&self, drive: f64) -> Result<(i32, f64), PiperError> {
        if !(self.lower[6] <= drive && drive <= self.upper[6]) {
            return Err(PiperError::Unrepresentable);
        }
        let decode = |um: i32| f64::from(um) / (2.0 * MICRON_PER_METER);
        let mut um = meters_to_micron(aperture_from_drive(drive))
            .map_err(|_| PiperError::Unrepresentable)?;
        if decode(um) > self.upper[6] {
            um -= 1;
        } else if decode(um) < self.lower[6] {
            um += 1;
        }
        let sent = decode(um);
        if !(self.lower[6] <= sent && sent <= self.upper[6]) {
            return Err(PiperError::Unrepresentable);
        }
        Ok((um, sent))
    }

    /// The joints' 0.001-degree integers for `joints`, never past a bound the joint is inside.
    ///
    /// Nearest rounding takes a joint within half a unit of a bound off the grid past it:
    /// 2.6179 rad is 149994.6 mdeg, nearest 149995, outside, and the wire recheck then refused
    /// the session's own command (sx#7612, the class of sx#7493). That integer steps one unit
    /// back in. A joint already outside its bound is left as rounded, for the recheck to refuse.
    ///
    /// # Errors
    ///
    /// [`PiperError::Unrepresentable`] for a non-finite or out-of-range joint, or a joint whose
    /// bounds hold no 0.001-degree integer.
    pub fn wire_joints(&self, joints: &[f32]) -> Result<[i32; 6], PiperError> {
        let mut millideg = [0i32; 6];
        for (i, (slot, value)) in millideg.iter_mut().zip(joints).enumerate() {
            let value = f64::from(*value);
            let mut wire = rad_to_millideg(value).map_err(|_| PiperError::Unrepresentable)?;
            let inside = self.lower[i] <= value && value <= self.upper[i];
            if inside && millideg_to_rad(wire) > self.upper[i] {
                wire -= 1;
            } else if inside && millideg_to_rad(wire) < self.lower[i] {
                wire += 1;
            }
            // A box narrower than one unit holds no integer: refuse rather than send past it.
            let sent = millideg_to_rad(wire);
            if inside && !(self.lower[i] <= sent && sent <= self.upper[i]) {
                return Err(PiperError::Unrepresentable);
            }
            *slot = wire;
        }
        Ok(millideg)
    }
}

/// An explicit MOVE-J correction to the nearest legal position, not calibration
/// (`guarded.py:273-352`). Correction allowances apply only during recovery.
#[derive(Clone, Debug, PartialEq)]
pub struct PiperRecovery {
    pub maximum_correction: [f64; 7],
    pub position_tolerance: [f64; 7],
    pub speed_pct: u8,
    pub timeout_s: f64,
}

impl PiperRecovery {
    /// # Errors
    ///
    /// [`PiperError::Recovery`] when a correction, tolerance, speed or timeout is invalid.
    pub fn checked(self) -> Result<Self, PiperError> {
        if !self
            .maximum_correction
            .iter()
            .all(|v| v.is_finite() && *v >= 0.0)
            || !self
                .position_tolerance
                .iter()
                .all(|v| v.is_finite() && *v > 0.0)
            || !(1..=100).contains(&self.speed_pct)
            || !self.timeout_s.is_finite()
            || self.timeout_s <= 0.0
        {
            return Err(PiperError::Recovery(
                "invalid recovery correction, position tolerance, speed or timeout",
            ));
        }
        Ok(self)
    }

    /// # Errors
    ///
    /// [`PiperError::Recovery`] when the allowance is wider than the bench limits.
    pub fn require_limits(&self, limits: &PiperLimits) -> Result<(), PiperError> {
        let too_wide = (0..7).any(|i| {
            self.position_tolerance[i] > limits.maximum_step[i]
                || self.maximum_correction[i] > limits.upper[i] - limits.lower[i]
        });
        if too_wide || self.speed_pct > limits.speed_pct {
            return Err(PiperError::Recovery(
                "recovery tolerance/speed exceeds bench limits or correction exceeds range",
            ));
        }
        Ok(())
    }

    /// # Errors
    ///
    /// As [`Self::require_limits`], and [`PiperError::Recovery`] when feedback lies beyond the
    /// envelope widened by the correction allowance.
    pub fn require_feedback(
        &self,
        position: &Position,
        limits: &PiperLimits,
    ) -> Result<(), PiperError> {
        self.require_limits(limits)?;
        let outside = (0..7).any(|i| {
            let value = f64::from(position[i]);
            !value.is_finite()
                || value < limits.lower[i] - self.maximum_correction[i]
                || value > limits.upper[i] + self.maximum_correction[i]
        });
        if outside {
            return Err(PiperError::Recovery(
                "Piper feedback exceeds explicit recovery correction allowance",
            ));
        }
        Ok(())
    }

    /// Keep legal joints; correct excursions to an inward-rounded legal endpoint that the wire
    /// can carry exactly (`guarded.py:320-352`).
    ///
    /// # Errors
    ///
    /// As [`Self::require_feedback`]; [`PiperError::Recovery`] when no wire target lies in the
    /// envelope or the target needs more than the allowance; [`PiperError::OutsideEnvelope`].
    pub fn target(
        &self,
        position: &Position,
        limits: &PiperLimits,
    ) -> Result<Position, PiperError> {
        self.require_feedback(position, limits)?;
        let mut wire_lower = limits.lower;
        let mut wire_upper = limits.upper;
        for i in 0..6 {
            wire_lower[i] = (limits.lower[i] * MILLIDEG_PER_RAD).ceil() / MILLIDEG_PER_RAD;
            wire_upper[i] = (limits.upper[i] * MILLIDEG_PER_RAD).floor() / MILLIDEG_PER_RAD;
        }
        if (0..7).any(|i| wire_lower[i] > wire_upper[i]) {
            return Err(PiperError::Recovery(
                "recovery envelope contains no representable wire target",
            ));
        }
        let mut target = [0.0f64; 7];
        for i in 0..7 {
            target[i] = f64::from(position[i]).clamp(wire_lower[i], wire_upper[i]);
        }
        for value in target.iter_mut().take(6) {
            // The recorder quantised the joints through float32 (`target[:6].astype(float32)`).
            let millideg = rad_to_millideg(f64::from(narrow(*value)))
                .map_err(|_| PiperError::Recovery("recovery target is not representable"))?;
            *value = millideg_to_rad(millideg);
        }
        target[6] = limits
            .wire_gripper(target[6])
            .map_err(|_| PiperError::Recovery("recovery target is not representable"))?
            .1;
        limits.require_position(&target)?;
        if (0..7).any(|i| {
            (target[i] - f64::from(position[i])).abs()
                > self.maximum_correction[i] + self.position_tolerance[i]
        }) {
            return Err(PiperError::Recovery(
                "recovery target exceeds correction allowance",
            ));
        }
        limits.narrow_target(&target)
    }
}

/// `f64` to the `f32` the recorder's arrays held.
#[must_use]
#[allow(clippy::cast_possible_truncation)]
pub fn narrow(value: f64) -> f32 {
    value as f32
}

/// The nearest `f32` at or above `lower`.
#[must_use]
pub fn narrow_inside_lower(lower: f64) -> f32 {
    let value = narrow(lower);
    if f64::from(value) < lower {
        value.next_up()
    } else {
        value
    }
}

/// The nearest `f32` at or below `upper`.
#[must_use]
pub fn narrow_inside_upper(upper: f64) -> f32 {
    let value = narrow(upper);
    if f64::from(value) > upper {
        value.next_down()
    } else {
        value
    }
}

/// A held position in `f64` for comparison against limits.
#[must_use]
pub fn widen(position: &Position) -> [f64; 7] {
    position.map(f64::from)
}

/// The reference controller setup for replay (`piper-limits.example.json`).
///
/// # Panics
/// If the embedded example no longer satisfies the driver.
#[cfg(any(test, feature = "sim"))]
#[allow(clippy::approx_constant)]
#[must_use]
pub fn example() -> PiperLimits {
    let step = 0.026_179_938_779_914_945;
    let tol = 0.001_745_329_251_994_329_6;
    PiperLimits {
        lower: [
            -2.6179,
            0.0,
            -2.967,
            -1.553_343_034_274_953_2,
            -1.22,
            -2.09439,
            0.0,
        ],
        upper: [
            2.6179,
            3.14,
            0.0,
            1.553_343_034_274_953_2,
            1.22,
            2.09439,
            0.035,
        ],
        maximum_step: [step, step, step, step, step, step, 0.0008],
        measured_endpoint_tolerance: [tol, tol, tol, tol, tol, tol, 0.0002],
        maximum_age_s: 0.1,
        maximum_skew_s: 0.04,
        startup_timeout_s: 2.0,
        control_hz: 10.0,
        speed_pct: 5,
        gripper_effort: 1000,
        gripper_aperture_feedback_offset_m: 0.0,
    }
    .checked()
    .expect("the example limits are valid")
}

#[cfg(test)]
// Exact float comparison is the point: a bound is admitted or refused bit for bit.
#[allow(clippy::float_cmp, clippy::approx_constant)]
pub(crate) mod tests {
    use super::*;

    /// `fleet/human-demonstrations/config/piper-recovery.example.json` shape.
    pub fn recovery() -> PiperRecovery {
        PiperRecovery {
            maximum_correction: [0.02; 7].map(|v| v * 0.1),
            position_tolerance: [0.002, 0.002, 0.002, 0.002, 0.002, 0.002, 0.0002],
            speed_pct: 3,
            timeout_s: 3.0,
        }
        .checked()
        .expect("valid recovery")
    }

    #[test]
    fn invalid_timing_speed_effort_or_offset_is_refused() {
        for broken in [
            PiperLimits {
                control_hz: 0.0,
                ..example()
            },
            PiperLimits {
                maximum_age_s: f64::NAN,
                ..example()
            },
            PiperLimits {
                speed_pct: 0,
                ..example()
            },
            PiperLimits {
                speed_pct: 101,
                ..example()
            },
            PiperLimits {
                gripper_effort: 0,
                ..example()
            },
            PiperLimits {
                gripper_effort: 5001,
                ..example()
            },
            PiperLimits {
                gripper_aperture_feedback_offset_m: f64::INFINITY,
                ..example()
            },
        ] {
            assert!(
                matches!(broken.checked(), Err(PiperError::Limits(m)) if m.starts_with("invalid Piper timing"))
            );
        }
    }

    #[test]
    fn an_endpoint_tolerance_above_its_step_is_refused() {
        let mut limits = example();
        limits.measured_endpoint_tolerance[3] = limits.maximum_step[3] * 2.0;
        assert!(
            matches!(limits.checked(), Err(PiperError::Limits(m)) if m.starts_with("measured endpoint"))
        );
    }

    #[test]
    fn an_envelope_outside_the_physical_box_is_refused() {
        let mut limits = example();
        limits.upper[1] = 3.2;
        assert!(
            matches!(limits.checked(), Err(PiperError::Limits(m)) if m.contains("physical bounds"))
        );
        let mut inverted = example();
        inverted.lower[0] = inverted.upper[0];
        assert!(inverted.checked().is_err());
    }

    #[test]
    fn a_position_outside_the_envelope_names_every_coordinate() {
        let limits = example();
        let error = limits
            .require_position(&[0.0, -0.1, -1.0, 0.0, 0.0, 0.0, 0.04])
            .expect_err("outside");
        let PiperError::OutsideEnvelope(detail) = error else {
            panic!()
        };
        assert!(detail.contains("joint2=") && detail.contains("gripper=40.000mm"));
        assert!(
            limits
                .require_position(&[0.0, 0.0, -1.0, 0.0, 0.0, 0.0, f64::NAN])
                .is_err()
        );
    }

    #[test]
    fn endpoint_jitter_snaps_onto_the_bound_and_no_further() {
        let limits = example();
        let jitter = [0.0, -0.001, -1.0, 0.0, 0.0, 0.0, 0.0351];
        let normalized = limits
            .normalize_measured_position(&jitter.map(narrow))
            .expect("snapped");
        assert_eq!(normalized[1], 0.0);
        assert!(f64::from(normalized[6]) <= 0.035 && f64::from(normalized[6]) > 0.034_999_99);
        // Every example bound snaps to an f32 inside it (the recorder's float32 cast did not).
        let limits = example();
        for i in 0..7 {
            assert!(f64::from(narrow_inside_lower(limits.lower[i])) >= limits.lower[i]);
            assert!(f64::from(narrow_inside_upper(limits.upper[i])) <= limits.upper[i]);
            let below = narrow(limits.lower[i] - limits.measured_endpoint_tolerance[i] / 2.0);
            let mut jittered = [0.0f32, 1.0, -1.0, 0.0, 0.0, 0.0, 0.01];
            jittered[i] = below;
            assert!(
                limits.normalize_measured_position(&jittered).is_ok(),
                "lower {i}"
            );
            jittered[i] = narrow(limits.upper[i] + limits.measured_endpoint_tolerance[i] / 2.0);
            assert!(
                limits.normalize_measured_position(&jittered).is_ok(),
                "upper {i}"
            );
        }
        let beyond = [0.0, -0.01, -1.0, 0.0, 0.0, 0.0, 0.0];
        assert!(
            limits
                .normalize_measured_position(&beyond.map(narrow))
                .is_err()
        );
    }

    #[test]
    fn recovery_corrects_only_the_excursion_to_a_wire_exact_endpoint() {
        let limits = example();
        let recovery = recovery();
        let measured = [0.1, -0.001, -1.0, 0.0, 0.0, 0.0, 0.0].map(narrow);
        let target = recovery.target(&measured, &limits).expect("recovered");
        assert_eq!(target[1], 0.0, "the excursion is moved onto the bound");
        assert!(
            (f64::from(target[0]) - 0.1).abs() < 1e-5,
            "a legal joint is kept"
        );
    }

    #[test]
    fn recovery_refuses_feedback_beyond_its_allowance() {
        let limits = example();
        let measured = [0.0, -0.1, -1.0, 0.0, 0.0, 0.0, 0.0].map(narrow);
        assert!(matches!(
            recovery().target(&measured, &limits),
            Err(PiperError::Recovery(m)) if m.contains("correction allowance")
        ));
    }

    #[test]
    fn recovery_wider_than_the_bench_is_refused() {
        let limits = example();
        let mut fast = recovery();
        fast.speed_pct = limits.speed_pct + 1;
        assert!(fast.require_limits(&limits).is_err());
        let mut loose = recovery();
        loose.position_tolerance[0] = limits.maximum_step[0] * 2.0;
        assert!(loose.require_limits(&limits).is_err());
        assert!(
            PiperRecovery {
                timeout_s: 0.0,
                ..recovery()
            }
            .checked()
            .is_err()
        );
    }

    #[test]
    fn the_gripper_relation_is_the_registered_parallel_jaw() {
        assert!((aperture_from_drive(0.035) - 0.07).abs() < 1e-15);
        assert!((drive_from_aperture(0.035) - 0.0175).abs() < 1e-15);
        assert_eq!(aperture_from_drive(1.0), 0.07);
    }
}
