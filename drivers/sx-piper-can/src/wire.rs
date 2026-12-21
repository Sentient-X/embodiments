//! The PiPER controller's CAN frames, translated from AgileX's `piper_sdk` 0.6.1.
//!
//! Every layout cites the SDK file and line it was read from (paths below `piper_sdk/`). The SDK
//! packs every multi-byte field big-endian (`protocol/piper_protocol_base.py:395`,
//! `ConvertBytesToInt(..., byteorder='big')`; `:357-367`, `ConvertToList_int32_t` writes the high
//! byte first) and pads each command to eight bytes.
//!
//! Departures from the SDK:
//! - Only the frames the bench's guarded joint control sends or reads are here: no Cartesian
//!   (`EndPoseCtrl`), MIT, teaching, parameter-write or zero-set frames, so none can be sent.
//! - The SDK's optional software joint and gripper clamps (`interface/piper_interface_v2.py:1668`,
//!   `:1676`, off by default at `:355-356`) are not ported: a target outside its envelope is
//!   refused by [`crate::guarded`], never clamped.
//! - Unit conversion rounds half to even, as Python's `round` does in the bench recorder's
//!   `units.py`, so a target encodes to the same integers it did.

use sx_embodiment_drivers::can::CanFrame;

/// `piper_msgs/msg_v2/can_id.py:18`: controller status (mode, arm status, faults).
pub const STATUS: u32 = 0x2A1;
/// `can_id.py:22-24`: joint feedback, two joints a frame, 0.001 degree.
pub const JOINT_FEEDBACK: [u32; 3] = [0x2A5, 0x2A6, 0x2A7];
/// `can_id.py:25`: gripper feedback (travel, effort, driver status).
pub const GRIPPER_FEEDBACK: u32 = 0x2A8;
/// `can_id.py:97-102`: each joint driver's low-speed feedback (voltage, temperatures, status).
pub const MOTOR_FEEDBACK: [u32; 6] = [0x261, 0x262, 0x263, 0x264, 0x265, 0x266];

/// `can_id.py:31`: control mode, move mode and speed.
pub const MOTION_CTRL_2: u32 = 0x151;
/// `can_id.py` (`ARM_JOINT_CTRL_12/34/56`, beside `:42`): joint targets, two a frame.
pub const JOINT_CTRL: [u32; 3] = [0x155, 0x156, 0x157];
/// `can_id.py:42`: gripper target.
pub const GRIPPER_CTRL: u32 = 0x159;
/// `can_id.py:61`: motor enable and disable.
pub const MOTOR_ENABLE: u32 = 0x471;

/// Every feedback frame the guarded control requires fresh in each snapshot
/// (`station_demonstrations/drivers/piper/guarded.py:38`, `_REQUIRED`).
pub const REQUIRED: [u32; 11] = [
    STATUS,
    JOINT_FEEDBACK[0],
    JOINT_FEEDBACK[1],
    JOINT_FEEDBACK[2],
    GRIPPER_FEEDBACK,
    MOTOR_FEEDBACK[0],
    MOTOR_FEEDBACK[1],
    MOTOR_FEEDBACK[2],
    MOTOR_FEEDBACK[3],
    MOTOR_FEEDBACK[4],
    MOTOR_FEEDBACK[5],
];

/// Driver status bit 6: the driver is enabled (`piper_msgs/msg_v2/feedback/arm_feedback_low_spd.py:33`,
/// `arm_feedback_gripper.py:33`).
pub const DRIVER_ENABLED: u8 = 0x40;
/// Joint driver status bits that report protection: under-voltage, over-temperature, over-current,
/// driver over-temperature, collision, driver error and stall (`arm_feedback_low_spd.py:27-34`;
/// every bit but enable). `guarded.py:516`.
pub const MOTOR_PROTECTION: u8 = 0xBF;
/// Gripper driver status bits that report a fault (`arm_feedback_gripper.py:27-32`; bit 7 is
/// "has homed", not a fault). `guarded.py:518`.
pub const GRIPPER_FAULT: u8 = 0x3F;

/// 0.001 degree per radian: the SDK's joint unit (`JointCtrl` docstring,
/// `interface/piper_interface_v2.py:2716`).
pub const MILLIDEG_PER_RAD: f64 = 180_000.0 / std::f64::consts::PI;
/// 0.001 mm per metre: the SDK's gripper travel unit (`GripperCtrl`, `:2895`).
pub const MICRON_PER_METER: f64 = 1_000_000.0;

/// The controller's control mode, byte 0 of [`STATUS`] and of [`MOTION_CTRL_2`]
/// (`interface/piper_interface_v2.py:2508`).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u8)]
pub enum CtrlMode {
    Standby = 0x00,
    Can = 0x01,
}

/// MOVE-J, the only move mode the guarded control sends (`MotionCtrl_2`'s `move_mode` 0x01).
pub const MOVE_J: u8 = 0x01;

/// Gripper control code, byte 6 of [`GRIPPER_CTRL`] (`GripperCtrl`'s `gripper_code`).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u8)]
pub enum GripperCode {
    Disable = 0x00,
    Enable = 0x01,
}

/// A value the SDK's integer fields cannot carry.
#[derive(Clone, Copy, Debug, PartialEq, thiserror::Error)]
#[error("{0} does not encode as a PiPER wire integer")]
pub struct Unrepresentable(pub f64);

/// Radians to the SDK's 0.001-degree integer, rounding half to even.
///
/// # Errors
///
/// A non-finite value, or one outside `i32`.
pub fn rad_to_millideg(radians: f64) -> Result<i32, Unrepresentable> {
    to_i32(radians * MILLIDEG_PER_RAD).ok_or(Unrepresentable(radians))
}

/// The SDK's 0.001-degree integer to radians.
#[must_use]
pub fn millideg_to_rad(millideg: i32) -> f64 {
    f64::from(millideg) / MILLIDEG_PER_RAD
}

/// Metres to the SDK's 0.001-mm integer, rounding half to even.
///
/// # Errors
///
/// A non-finite value, or one outside `i32`.
pub fn meters_to_micron(meters: f64) -> Result<i32, Unrepresentable> {
    to_i32(meters * MICRON_PER_METER).ok_or(Unrepresentable(meters))
}

fn to_i32(scaled: f64) -> Option<i32> {
    let rounded = scaled.round_ties_even();
    // The range check makes the cast exact.
    #[allow(clippy::cast_possible_truncation)]
    (rounded.is_finite() && rounded >= f64::from(i32::MIN) && rounded <= f64::from(i32::MAX))
        .then_some(rounded as i32)
}

fn frame(id: u32, data: [u8; 8]) -> CanFrame {
    CanFrame { id, data }
}

/// Enable every motor: `EnableArm(7)` (`interface/piper_interface_v2.py:3035`, `motor_num` 7 is
/// all seven, `enable_flag` 0x02), encoded at `protocol/protocol_v2/piper_protocol_v2.py:374-377`.
#[must_use]
pub fn enable_all() -> CanFrame {
    frame(MOTOR_ENABLE, [7, 0x02, 0, 0, 0, 0, 0, 0])
}

/// Disable every motor: `DisableArm(7)` (`:3001`, `enable_flag` 0x01).
#[must_use]
pub fn disable_all() -> CanFrame {
    frame(MOTOR_ENABLE, [7, 0x01, 0, 0, 0, 0, 0, 0])
}

/// `MotionCtrl_2(ctrl_mode, MOVE-J, speed, 0)` with the SDK's default residence time and
/// installation position, both 0 (`interface/piper_interface_v2.py:2508`), encoded at
/// `piper_protocol_v2.py:334-341`.
#[must_use]
pub fn motion_ctrl_2(ctrl_mode: CtrlMode, speed_pct: u8) -> CanFrame {
    frame(
        MOTION_CTRL_2,
        [ctrl_mode as u8, MOVE_J, speed_pct, 0x00, 0, 0, 0, 0],
    )
}

/// `JointCtrl`'s three frames, joint 1 and 2 first (`interface/piper_interface_v2.py:2716`),
/// each two big-endian `i32` (`piper_protocol_v2.py:351-359`).
#[must_use]
pub fn joint_ctrl(millideg: [i32; 6]) -> [CanFrame; 3] {
    let pair = |a: i32, b: i32| {
        let mut data = [0u8; 8];
        data[..4].copy_from_slice(&a.to_be_bytes());
        data[4..].copy_from_slice(&b.to_be_bytes());
        data
    };
    [
        frame(JOINT_CTRL[0], pair(millideg[0], millideg[1])),
        frame(JOINT_CTRL[1], pair(millideg[2], millideg[3])),
        frame(JOINT_CTRL[2], pair(millideg[4], millideg[5])),
    ]
}

/// `GripperCtrl(aperture, effort, code, 0)`: travel as a big-endian `i32` in 0.001 mm, effort a
/// big-endian `u16` in 0.001 N·m, then code and set-zero (`piper_protocol_v2.py:363-367`).
/// Set-zero is always 0: this crate never zeroes the gripper.
#[must_use]
pub fn gripper_ctrl(aperture_um: i32, effort: u16, code: GripperCode) -> CanFrame {
    let mut data = [0u8; 8];
    data[..4].copy_from_slice(&aperture_um.to_be_bytes());
    data[4..6].copy_from_slice(&effort.to_be_bytes());
    data[6] = code as u8;
    frame(GRIPPER_CTRL, data)
}

/// The controller status frame (`piper_protocol_v2.py:74-80`).
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct Status {
    /// 0 standby, 1 CAN, 2 teaching, ...
    pub ctrl_mode: u8,
    /// 0 normal; anything else a fault.
    pub arm_status: u8,
    /// The move mode the controller reports (1 MOVE-J).
    pub mode_feed: u8,
    /// 0 off, 2 teaching stopped; anything else teaching or playback running.
    pub teach_status: u8,
    pub motion_status: u8,
    pub trajectory_num: u8,
    /// Joint angle-limit and communication fault bits; 0 when healthy.
    pub err_code: u16,
}

impl Status {
    #[must_use]
    pub fn decode(data: &[u8; 8]) -> Self {
        Self {
            ctrl_mode: data[0],
            arm_status: data[1],
            mode_feed: data[2],
            teach_status: data[3],
            motion_status: data[4],
            trajectory_num: data[5],
            err_code: u16::from_be_bytes([data[6], data[7]]),
        }
    }

    #[must_use]
    pub fn encode(&self) -> [u8; 8] {
        let err = self.err_code.to_be_bytes();
        [
            self.ctrl_mode,
            self.arm_status,
            self.mode_feed,
            self.teach_status,
            self.motion_status,
            self.trajectory_num,
            err[0],
            err[1],
        ]
    }
}

/// Two joints' feedback in 0.001 degree (`piper_protocol_v2.py:101-112`).
#[must_use]
pub fn joint_pair(data: &[u8; 8]) -> (i32, i32) {
    (
        i32::from_be_bytes([data[0], data[1], data[2], data[3]]),
        i32::from_be_bytes([data[4], data[5], data[6], data[7]]),
    )
}

/// The gripper's travel in 0.001 mm (`piper_protocol_v2.py:117`).
#[must_use]
pub fn gripper_travel_um(data: &[u8; 8]) -> i32 {
    i32::from_be_bytes([data[0], data[1], data[2], data[3]])
}

/// The gripper driver's status byte (`piper_protocol_v2.py:119`).
#[must_use]
pub const fn gripper_status(data: &[u8; 8]) -> u8 {
    data[6]
}

/// A joint driver's status byte in its low-speed frame (`piper_protocol_v2.py:171`).
#[must_use]
pub const fn motor_status(data: &[u8; 8]) -> u8 {
    data[5]
}

#[cfg(test)]
mod tests {
    use super::*;

    // Byte fixtures: what piper_sdk 0.6.1 puts on the bus for the same call, read off the
    // encoder lines cited on each function above.

    #[test]
    fn enable_and_disable_address_all_seven_motors() {
        // EnableArm(7) -> ArmMsgMotorEnableDisableConfig(7, 0x02) -> [7, 2] + [0]*6
        // (piper_protocol_v2.py:374-377; piper_interface_v2.py:3035).
        assert_eq!(enable_all(), frame(0x471, [7, 2, 0, 0, 0, 0, 0, 0]));
        // DisableArm(7) -> (7, 0x01) (piper_interface_v2.py:3001).
        assert_eq!(disable_all(), frame(0x471, [7, 1, 0, 0, 0, 0, 0, 0]));
    }

    #[test]
    fn motion_ctrl_2_is_mode_move_j_speed_then_zeros() {
        // MotionCtrl_2(0x01, 0x01, 30, 0x00) -> [1, 1, 30, 0, 0, 0] + [0, 0]
        // (piper_protocol_v2.py:334-341; residence_time and installation_pos default 0,
        // piper_interface_v2.py:2508-2513).
        assert_eq!(
            motion_ctrl_2(CtrlMode::Can, 30),
            frame(0x151, [1, 1, 30, 0, 0, 0, 0, 0])
        );
        assert_eq!(
            motion_ctrl_2(CtrlMode::Standby, 5),
            frame(0x151, [0, 1, 5, 0, 0, 0, 0, 0])
        );
    }

    #[test]
    fn joint_ctrl_packs_two_big_endian_i32_a_frame() {
        // JointCtrl(90000, -45000, 1, -1, 0, 2147483647) -> 0x155..0x157
        // (piper_protocol_v2.py:351-359; ConvertToList_int32_t, piper_protocol_base.py:357-367).
        let frames = joint_ctrl([90_000, -45_000, 1, -1, 0, i32::MAX]);
        assert_eq!(
            frames[0],
            frame(0x155, [0x00, 0x01, 0x5F, 0x90, 0xFF, 0xFF, 0x50, 0x38])
        );
        assert_eq!(
            frames[1],
            frame(0x156, [0, 0, 0, 1, 0xFF, 0xFF, 0xFF, 0xFF])
        );
        assert_eq!(
            frames[2],
            frame(0x157, [0, 0, 0, 0, 0x7F, 0xFF, 0xFF, 0xFF])
        );
    }

    #[test]
    fn gripper_ctrl_is_travel_effort_code_and_never_set_zero() {
        // GripperCtrl(35000, 1000, 0x01, 0) -> i32 35000, u16 1000, 1, 0
        // (piper_protocol_v2.py:363-367).
        assert_eq!(
            gripper_ctrl(35_000, 1000, GripperCode::Enable),
            frame(0x159, [0x00, 0x00, 0x88, 0xB8, 0x03, 0xE8, 0x01, 0x00])
        );
        assert_eq!(
            gripper_ctrl(0, 1000, GripperCode::Disable),
            frame(0x159, [0, 0, 0, 0, 0x03, 0xE8, 0, 0])
        );
    }

    #[test]
    fn feedback_decodes_as_the_sdk_parses_it() {
        // 0x2A1: ctrl_mode, arm_status, mode_feed, teach_status, motion_status,
        // trajectory_num, err_code big-endian u16 (piper_protocol_v2.py:74-80).
        let status = Status::decode(&[1, 0, 1, 2, 0, 3, 0x01, 0x02]);
        assert_eq!(
            status,
            Status {
                ctrl_mode: 1,
                arm_status: 0,
                mode_feed: 1,
                teach_status: 2,
                motion_status: 0,
                trajectory_num: 3,
                err_code: 0x0102,
            }
        );
        assert_eq!(status.encode(), [1, 0, 1, 2, 0, 3, 0x01, 0x02]);
        // 0x2A5: joint_1, joint_2 signed big-endian (piper_protocol_v2.py:101-102).
        assert_eq!(
            joint_pair(&[0xFF, 0xFF, 0x50, 0x38, 0, 0, 0x03, 0xE8]),
            (-45_000, 1000)
        );
        // 0x2A8: travel i32, effort i16, status u8 (piper_protocol_v2.py:117-119).
        let gripper = [0, 0, 0x88, 0xB8, 0, 0, 0x40, 0];
        assert_eq!(gripper_travel_um(&gripper), 35_000);
        assert_eq!(gripper_status(&gripper), DRIVER_ENABLED);
        // 0x261: status code is byte 5 (piper_protocol_v2.py:171).
        assert_eq!(motor_status(&[0, 0, 0, 0, 0, 0x41, 0, 0]), 0x41);
    }

    #[test]
    fn units_round_half_to_even_as_the_recorder_did() {
        // Python round(): 0.5 -> 0, 1.5 -> 2, -0.5 -> 0 (units.py rad_to_millideg).
        assert_eq!(rad_to_millideg(0.5 / MILLIDEG_PER_RAD), Ok(0));
        assert_eq!(rad_to_millideg(1.5 / MILLIDEG_PER_RAD), Ok(2));
        assert_eq!(rad_to_millideg(-0.5 / MILLIDEG_PER_RAD), Ok(0));
        assert_eq!(rad_to_millideg(std::f64::consts::FRAC_PI_2), Ok(90_000));
        assert_eq!(meters_to_micron(0.035), Ok(35_000));
        assert_eq!(meters_to_micron(2.5e-6), Ok(2));
        assert!(rad_to_millideg(f64::NAN).is_err());
        assert!(meters_to_micron(1e9).is_err());
        assert!((millideg_to_rad(90_000) - std::f64::consts::FRAC_PI_2).abs() < 1e-15);
    }
}
