//! A chain of bound Feetech STS3215 servos as one `ActuatorChain`, driven through
//! [`crate::scservo_sdk`].
//!
//! Every bus operation is an `scservo_sdk` call. The order they are called in, and what a
//! goal position means on the wire, are those of the driver the SO-101 is run with today,
//! `LeRobot`'s Feetech bus (<https://github.com/huggingface/lerobot> at `v0.6.0`,
//! `30da8e687a6dfc617fcd94afc367ac7071c376ce`):
//!
//! - Open follows `SOFollower.connect` (`src/lerobot/robots/so_follower/so_follower.py:91-108`),
//!   without its interactive calibration:
//!   1. It reads each servo's model number (`read2ByteTxRx` at `SMS_STS_MODEL_L`) and refuses
//!      anything but the STS3215's 777 (`src/lerobot/motors/feetech/tables.py`,
//!      `MODEL_NUMBER_TABLE`).
//!   2. It ports `FeetechMotorsBus.is_calibrated` and `read_calibration`
//!      (`src/lerobot/motors/feetech/feetech.py:228-266`): per servo, `Min_Position_Limit`
//!      (`SMS_STS_MIN_ANGLE_LIMIT_L`), `Max_Position_Limit` (`SMS_STS_MAX_ANGLE_LIMIT_L`) and
//!      `Homing_Offset` (`SMS_STS_OFS_L`, sign-magnitude at bit 11, `tables.py`
//!      `STS_SMS_SERIES_ENCODINGS_TABLE`, decoded by the vendor's `scs_tohost`), each compared
//!      with the [`MotorCalibration`] the caller supplied. Where `LeRobot` would recalibrate
//!      interactively, open refuses ([`FeetechChainError::Uncalibrated`]): the station never
//!      writes a calibration.
//!   3. Before the first write, it also checks that every servo reports torque off.
//!      Reconnecting must never release a load held by a previous controller.
//!   4. It ports `SOFollower.configure` (`so_follower.py:159-173`) inside
//!      `torque_disabled` (`src/lerobot/motors/motors_bus.py:676-690`): `disable_torque` on
//!      every servo; then `configure_motors` (`feetech.py:209-226`) per servo:
//!      `Return_Delay_Time` 0, `Maximum_Acceleration` 254, `Acceleration` 254, and the
//!      `Phase` register read with its bit 4 cleared if set; then per servo `Operating_Mode`
//!      `POSITION` (0), `P_Coefficient` 16, `I_Coefficient` 0, `D_Coefficient` 32, and for a
//!      servo with a [`TorqueProtection`] (the SO-101 gripper) `Max_Torque_Limit` 500,
//!      `Protection_Current` 250 and `Overload_Torque` 25. Every write is acknowledged and an
//!      error flag refuses, as `LeRobot`'s `write` raises. The addresses the vendor's table
//!      does not carry are `LeRobot`'s `STS_SMS_SERIES_CONTROL_TABLE`. Where `torque_disabled`
//!      re-enables torque on leaving, open leaves the chain disabled: the first command
//!      enables it.
//! - Command enables a disabled chain as `FeetechMotorsBus.enable_torque` does
//!   (`src/lerobot/motors/feetech/feetech.py:302-305`): per servo, `Torque_Enable` 1, then
//!   `Lock` 1 (`sms_sts.LockEprom`), each acknowledged. It then sends one broadcast SYNC WRITE
//!   of every goal position (`GroupSyncWrite` at `SMS_STS_GOAL_POSITION_L`, two bytes), as
//!   `SOFollower.send_action` does (`sync_write("Goal_Position", ...)`,
//!   `src/lerobot/robots/so_follower/so_follower.py:231`). The bus answers nothing to it, so a
//!   command's receipt claims only a dispatch. Right after it, one SYNC READ of every servo's
//!   `Present_Position` (`GroupSyncRead` at `SMS_STS_PRESENT_POSITION_L`, two bytes, as
//!   `sms_sts/sync_read.py` reads it) is the receipt's observed joints, in native state order;
//!   a servo that misses it is reported `NaN`, so a tracking check fails closed. The read
//!   covers `Torque_Enable` (40) through `Present_Position` (56..=57) in one range.
//! - Stop disables as `disable_torque` does (`feetech.py:291-294`): per servo, `Torque_Enable`
//!   0, then `Lock` 0 (`sms_sts.unLockEprom`), each acknowledged, on every servo whatever an
//!   earlier one answered. Then it reads every servo's `Torque_Enable` back
//!   (`read1ByteTxRx`); a servo is proven stopped only when it reads 0.
//! - After open and after every stop it reads each servo's `Present_Position`
//!   (`read2ByteTxRx`, sign-magnitude at bit 15), as `LeRobot` reads an observation, and
//!   reports it as [`ActuatorChain::last_observed`], as it does every command's SYNC READ where
//!   every servo answered, so a caller can start from where the body rests. A servo resting
//!   outside its calibrated range is reported there, unclamped. A position read that fails
//!   reports nothing; it does not fail open.
//!
//! A goal position is computed from a joint target in three steps:
//!
//! 1. The registry's drive map gives the actuator coordinate
//!    (`BoundAxis::actuator_from_joint`: `sign * direction * (joint - zero) * reduction`).
//! 2. That coordinate becomes `LeRobot`'s wire value. For a [`MotorNormMode::Degrees`] servo it
//!    is in degrees. For a [`MotorNormMode::Range0100`] servo (the gripper) it is the percent
//!    of the axis's declared range, mapped through the binding.
//! 3. `MotorsBus._unnormalize` (`src/lerobot/motors/motors_bus.py:879-907`) takes it to raw
//!    ticks with the servo's calibration. Degrees are `int(val * 4095 / 360 + (min + max) / 2)`,
//!    with no drive mode applied. Percent is `int(clamp(val or 100 - val, 0, 100) / 100 *
//!    (max - min) + min)`, inverted when `drive_mode` is set. The vendor's `scs_toscs(ticks, 15)`
//!    encodes the result as the register's sign-magnitude value.
//!
//! What this chain adds over those calls, and why:
//!
//! - **The servo bounds its own approach speed, where its body declares one.** At the end of
//!   open, with torque still off, the `Acceleration` (41) and `Goal_Speed` (46, `sms_sts.py`'s
//!   memory table) of each servo whose [`ServoConfiguration`] carries an approach limit are
//!   written from its [`ApproachLimit`] (the joint's rad/s and rad/s², through the binding's
//!   reduction, in encoder steps per second and 100 steps/s² per step, rounded down) and
//!   read back; open refuses a servo that does not hold them. `LeRobot` leaves `Goal_Speed` at
//!   0, which the servo reads as its full speed, and writes `Acceleration` 254; here they
//!   replace that, so a goal the servo's own position limits clamp, or any first goal far from
//!   where it rests, is approached at the limit. A servo without one (the SO-101 follower's)
//!   keeps `LeRobot`'s registers and is never given a goal its limits would clamp.
//!
//!   **`Goal_Speed` is in encoder steps per second** (1/4096 rev/s), measured on the static
//!   upper body's STS3215s (firmware 3.10) on 2026-10-26: a timed 100-tick move ran at 50
//!   steps/s with `Goal_Speed` 3 and with 20, and a finger given `Goal_Speed` 52 moved one tick
//!   per 20 ms in the station's log. Below 50 the firmware still runs at 50 steps/s
//!   ([`SLOWEST_GOAL_SPEED`]), so a limit that rounds below it is refused rather than run
//!   faster than declared. The vendor's `sms_sts/write.py` comment ("V=60 * 0.732=43.92rpm")
//!   reads one step as 0.732 rpm, which is 50 steps/s: taken per register step, as this chain
//!   did before, it made every declared approach about 50 times slower than declared (4 rad/s
//!   wrote 52, about 0.08 rad/s, and the governor's tracking stop fired on every gripper move).
//!   The measurements sit at or below the floor (3, 20 and 52 all ran at about 50 steps/s,
//!   by position slope, not only `Present_Speed`); under any linear reading they bound one
//!   step to at most 1 step/s, so the true unit cannot be faster than this one, only slower,
//!   which trips tracking rather than overspeeding. Proportionality above 50 (162 at
//!   bring-up, 2607 at 4 rad/s) and the `Acceleration` unit (the vendor's 8.7 °/s², not
//!   measured) are confirmed by timing the first bring-up move.
//!
//!   Those registers are RAM: a servo whose power cycles while its USB link stays up comes back with
//!   `Goal_Speed` 0 (full speed) and torque off. So the limit is never trusted for the
//!   chain's life: every enable reads it back (and rewrites and reads again where it differs,
//!   refusing a servo that still does not hold it), and every command's SYNC READ covers
//!   `Torque_Enable` through `Present_Position`, so a servo found limp or unlimited is `NaN`
//!   and no longer approach-limited, and the chain enables afresh on the next command.
//! - **Enabling never drives toward a stale goal.** Before `Torque_Enable` 1, each servo's
//!   `Present_Position` is read and written to its `Goal_Position`; `LeRobot` enables with
//!   whatever goal the register last held. That holds a servo where it rests only when it rests
//!   inside its `Min_Angle_Limit`..`Max_Angle_Limit` (9, 11): the firmware clamps every goal
//!   into them, so a servo resting outside drives to its nearest limit the instant torque comes
//!   on. The chain makes that move explicit: such a servo's goal is written as `Present_Position`
//!   clamped into its calibrated limits, recorded in [`FeetechChain::held_inside`], and only
//!   when the servo's approach limit was confirmed by this same enable's read-back. That
//!   pull-in is the one move no governor bounds, so it runs at [`BRING_UP_APPROACH`] (or the
//!   servo's own limit where that is slower), written and read back before torque comes on;
//!   the first command whose SYNC READ finds the servo inside its limits raises it to its
//!   declared approach ([`FeetechChain::pulling_in`] lists the servos still coming in). A
//!   raise that fails leaves the servo at the slow limit and is tried again on the next
//!   command. A servo resting outside without one (the SO-101 follower's)
//!   refuses the enable ([`FeetechChainError::RestsOutside`]): move it inside by hand. Open and
//!   every stop report the unclamped rest through [`ActuatorChain::last_observed`], outside the
//!   axis's commandable range.
//! - **Range limits motion, not state.** Each axis is commanded within its commandable range
//!   widened to where it was last observed (`CommandRange::reaching`), as every chain is, so a
//!   governor holds a servo resting outside or steps it in, never further out. The firmware
//!   cannot hold a goal outside its limits: a servo whose approach limit is confirmed is given
//!   such a target's nearest in-range goal, which it approaches at that limit; one without is
//!   refused it.
//! - **The commandable range is what the unit reaches.** A [`MotorNormMode::Degrees`] axis is
//!   commanded within its declared bounds intersected with its unit's calibrated reach,
//!   `normalize(range_min)..normalize(range_max)` through the drive map in the axis's unit
//!   ([`FeetechServo::calibrated_reach`]). A goal past the limit registers is one the firmware
//!   clamps, so the servo would sit at its limit while a governor tracked it toward the
//!   declared bound and faulted; narrowed here, a governor holds the target at the reachable
//!   edge instead. An axis whose two ranges do not overlap is refused at open
//!   ([`FeetechChainError::RangeMismatch`]). This applies to every Degrees servo, the SO-101
//!   follower's arm included, whose commandable range was its declared bounds before. A
//!   [`MotorNormMode::Range0100`] servo (a gripper) cannot mismatch: its percent maps the
//!   calibrated range onto the declared bounds by construction.
//! - It refuses before any frame: a wrong width, a target outside the axis's commandable range
//!   or not finite, an axis whose declared and calibrated ranges do not overlap, a magnitude that reaches the sign bit (`LeRobot`'s `encode_sign_magnitude`
//!   raises there; the vendor's `scs_toscs` would set overlapping bits), a model or bus this
//!   crate is not qualified for, an address the protocol cannot carry, and an empty or
//!   out-of-resolution calibration.
//! - A target is converted at float32 precision, as the station's earlier Python follower
//!   did: `sx_drivers.feetech.radians_to_wire` (`packages/sx-drivers/sx_drivers/feetech.py:
//!   291-313` in `Sentient-X/sx` at `d6d4a3ea6`, the source the station's golden was first
//!   minted from) took a float32 target and compared it with each bound at float32 under
//!   `NumPy`'s promotion rules. Each axis's commandable range is the union of its declared
//!   bounds and those bounds rounded to float32: `[min(lower, f32(lower)), max(upper,
//!   f32(upper))]`, intersected for a Degrees axis with its calibrated reach as above. Every declared bound is admitted, and so is a bound's float32 rounding
//!   where that lands outside it, by less than half a float32 step, which moves no servo by a
//!   tick; that much departs from the trait's "inside the declared bounds". Admission is that
//!   range, in `f64`, exactly as [`ActuatorChain::commandable`] reports it, and every later step
//!   runs on the target rounded to `f32`, in `f64`, as Python does; rounding is monotone, so an
//!   admitted target rounds to within the bounds' float32 roundings. This matches the Python
//!   follower on every target it could receive (it received float32 values, so a bound's
//!   rounding at most). It refuses an `f64` target outside both a bound and that bound's
//!   rounding, which the Python follower never saw: rounded to float32 first, such a target
//!   could have been admitted there.
//! - A stop is proven servo by servo by the torque read-back, not by the acknowledgements. The
//!   error bytes the servos report while stopping, such as overload or overheating, are faults
//!   of a stop that may still be proven; they are latched, and every command is refused until
//!   [`FeetechChain::clear_faults`] clears them. After an unproven stop every command is refused
//!   until a stop is proven.

use std::sync::{
    Arc,
    atomic::{AtomicBool, Ordering},
};
use std::time::{Duration, Instant};

pub use sx_embodiment_drivers::lerobot::{MotorCalibration, MotorNormMode};
use sx_embodiment_drivers::lerobot::{normalize, unnormalize};
use sx_embodiment_drivers::serial::SerialPort;
use sx_embodiment_drivers::{
    ActuatorBus, ActuatorChain, ActuatorModel, Axes, AxisReading, BindingError, BodyError,
    BoundAxis, ChainError, ChainFailure, CommandRange, CompliantCommand, CompliantError, Evidence,
    Feedforward, MissingReason, Motor, Receipt, ServoAnswer, ServoReading, StopReport, TargetError,
    check_compliant, check_reach, fresh_positions, validate_chain,
};
pub use sx_embodiment_drivers::{ApproachLimit, BRING_UP_APPROACH};
use thiserror::Error;

#[cfg(feature = "gripper-diagnostics")]
use crate::grasp_hold::{Finger as GraspFinger, RUNTIME_CAP, Sample as GraspSample};
use crate::scservo_sdk::{
    CommResult, GroupSyncRead, GroupSyncWrite, MAX_ID, ProtocolPacketHandler, SMS_STS_ACC,
    SMS_STS_GOAL_POSITION_L, SMS_STS_GOAL_SPEED_L, SMS_STS_MAX_ANGLE_LIMIT_L,
    SMS_STS_MIN_ANGLE_LIMIT_L, SMS_STS_MODE, SMS_STS_MODEL_L, SMS_STS_OFS_L,
    SMS_STS_PRESENT_LOAD_L, SMS_STS_PRESENT_POSITION_L, SMS_STS_PRESENT_SPEED_L,
    SMS_STS_PRESENT_TEMPERATURE, SMS_STS_TORQUE_ENABLE, SmsSts,
};

/// `ActuatorModel.FEETECH_STS3215` in the registry.
pub const FEETECH_STS3215: ActuatorModel = ActuatorModel::new("feetech_sts3215");
/// `ActuatorBus.FEETECH_SERIAL` in the registry.
pub const FEETECH_SERIAL: ActuatorBus = ActuatorBus::new("feetech_serial");
/// The STS3215's model number (`LeRobot` `MODEL_NUMBER_TABLE["sts3215"]`).
pub const STS3215_MODEL_NUMBER: u16 = 777;
/// Encoder steps per turn (`LeRobot` `MODEL_RESOLUTION["sts3215"]`).
const RESOLUTION: f64 = 4096.0;
/// `FeetechMotorsBus.apply_drive_mode`: an inverted percent servo is inverted in software.
const APPLY_DRIVE_MODE: bool = true;
/// `Goal_Position`'s sign bit: `sms_sts`'s `scs_toscs(position, 15)`, and `LeRobot`'s
/// `STS_SMS_SERIES_ENCODINGS_TABLE`.
const GOAL_POSITION_SIGN_BIT: u32 = 15;
/// The register's largest magnitude below its sign bit.
const GOAL_POSITION_MAGNITUDE: f64 = 32_767.0;
/// Exchanges a stop makes per servo: torque off, unlock, the torque read-back, and the
/// position read.
const STOP_EXCHANGES_PER_SERVO: u32 = 4;
/// The registers each command's SYNC READ covers: `Torque_Enable` (40) to `Present_Position`'s
/// high byte (57).
const SYNC_READ_LENGTH: u8 = SMS_STS_PRESENT_POSITION_L + 2 - SMS_STS_TORQUE_ENABLE;
/// `Present_Position`'s sign bit (`LeRobot` `STS_SMS_SERIES_ENCODINGS_TABLE`).
const PRESENT_POSITION_SIGN_BIT: u32 = 15;
/// `Homing_Offset`'s sign bit (`LeRobot` `STS_SMS_SERIES_ENCODINGS_TABLE`).
const HOMING_OFFSET_SIGN_BIT: u32 = 11;
/// `Present_Speed`'s sign bit (`SMS_STS::ReadSpeed` in `FTServo_Arduino` `src/SMS_STS.cpp`;
/// `LeRobot` `STS_SMS_SERIES_ENCODINGS_TABLE`), its magnitude in `Goal_Speed` steps.
const PRESENT_SPEED_SIGN_BIT: u32 = 15;
/// `Present_Load`'s sign bit: sign-magnitude at bit 10 (`SMS_STS::ReadLoad` in `FTServo_Arduino`
/// `src/SMS_STS.cpp`; `LeRobot` `STS_SMS_SERIES_ENCODINGS_TABLE`).
pub(crate) const PRESENT_LOAD_SIGN_BIT: u32 = 10;
/// `Present_Load`'s full scale: its magnitude counts tenths of a percent of the drive's output
/// (the vendor's "0.1%"), so 1000 is the servo driving at its stall torque.
const PRESENT_LOAD_FULL_SCALE: f64 = 1000.0;
/// A hold read's registers: `Present_Position` (56) through `Present_Temperature` (63), which
/// carry `Present_Speed` (58) and `Present_Load` (60) between them.
const HOLD_READ_LENGTH: u8 = SMS_STS_PRESENT_TEMPERATURE + 1 - SMS_STS_PRESENT_POSITION_L;

// The control-table addresses `sms_sts.py` does not name, from `LeRobot`'s
// `STS_SMS_SERIES_CONTROL_TABLE` (`src/lerobot/motors/feetech/tables.py:41-100`).
const RETURN_DELAY_TIME: u8 = 7;
const MAX_TORQUE_LIMIT: u8 = 16;
const PHASE: u8 = 18;
const P_COEFFICIENT: u8 = 21;
const D_COEFFICIENT: u8 = 22;
const I_COEFFICIENT: u8 = 23;
const PROTECTION_CURRENT: u8 = 28;
const OVERLOAD_TORQUE: u8 = 36;
const MAXIMUM_ACCELERATION: u8 = 85;

/// `configure_motors`' defaults (`feetech.py:209`) and `OperatingMode.POSITION`.
const RETURN_DELAY: u8 = 0;
const ACCELERATION: u8 = 254;
const OPERATING_MODE_POSITION: u8 = 0;
/// `Phase` bit 4: angle feedback mode, cleared on the STS3215 (`feetech.py:219-225`).
const PHASE_ANGLE_FEEDBACK: u8 = 0x10;

/// The torque and current limits `SOFollower.configure` writes to the gripper "to avoid
/// burnout".
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct TorqueProtection {
    pub max_torque_limit: u16,
    pub protection_current: u16,
    pub overload_torque: u8,
}

/// The position loop `SOFollower.configure` writes to every servo, and the speed the servo
/// itself approaches any goal at.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ServoConfiguration {
    pub p_coefficient: u8,
    pub i_coefficient: u8,
    pub d_coefficient: u8,
    pub protection: Option<TorqueProtection>,
    /// The speed the servo itself approaches any goal at, for a body that declares one;
    /// `None` leaves `LeRobot`'s registers (`Goal_Speed` 0, full speed; `Acceleration` 254).
    pub approach: Option<ApproachLimit>,
}

/// One `Goal_Speed` step: one encoder step per second, in rad/s (measured; see the module's
/// header).
pub const SPEED_STEP_RAD_PER_S: f64 = std::f64::consts::TAU / RESOLUTION;
/// The slowest the firmware moves: a `Goal_Speed` from 1 to 49 runs at 50 steps/s (measured),
/// the vendor's "0.732 rpm".
pub const SLOWEST_GOAL_SPEED: u16 = 50;
/// One `Acceleration` step: 100 steps/s², in rad/s² (the vendor's "8.7deg/s^2", 8.79 exactly).
pub const ACCELERATION_STEP_RAD_PER_S2: f64 = 100.0 * std::f64::consts::TAU / RESOLUTION;
/// `Goal_Speed`'s largest magnitude below its sign bit.
const GOAL_SPEED_MAX: u32 = 32_767;

/// The `Goal_Speed` and `Acceleration` register values that move an actuator geared at
/// `reduction` no faster than `approach`, rounded down; `None` when a value rounds to 0, which
/// the servo reads as no limit at all, when the speed rounds below [`SLOWEST_GOAL_SPEED`],
/// which the firmware would run faster than asked, or when a value does not fit its register.
#[must_use]
pub fn approach_registers(approach: &ApproachLimit, reduction: f64) -> Option<(u16, u8)> {
    let (speed, acceleration) = approach.steps(
        reduction,
        (SPEED_STEP_RAD_PER_S, GOAL_SPEED_MAX),
        (ACCELERATION_STEP_RAD_PER_S2, 254),
    )?;
    let speed = u16::try_from(speed).ok()?;
    if speed < SLOWEST_GOAL_SPEED {
        return None;
    }
    Some((speed, u8::try_from(acceleration).ok()?))
}

/// The registers a servo resting outside its limits is pulled in at: [`BRING_UP_APPROACH`],
/// or `declared` where that is slower, each register the slower of the two. `None` when
/// `declared` is already no faster, so there is nothing to raise once the servo is inside.
#[must_use]
pub fn pull_in_registers(declared: (u16, u8), reduction: f64) -> Option<(u16, u8)> {
    // Bring-up in register steps, held inside the registers rather than refused: at a high
    // reduction its acceleration overflows `Acceleration`'s 254, and the slower of the two must
    // still be taken register by register, never the declared approach whole.
    let steps = |rate: f64, step: f64, low: f64, high: f64| {
        (rate * reduction / step).floor().clamp(low, high)
    };
    let speed = steps(
        BRING_UP_APPROACH.speed,
        SPEED_STEP_RAD_PER_S,
        f64::from(SLOWEST_GOAL_SPEED),
        f64::from(GOAL_SPEED_MAX),
    );
    let acceleration = steps(
        BRING_UP_APPROACH.acceleration,
        ACCELERATION_STEP_RAD_PER_S2,
        1.0,
        254.0,
    );
    // Both are integers clamped inside their registers just above.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let bring_up = (speed as u16, acceleration as u8);
    let slower = (declared.0.min(bring_up.0), declared.1.min(bring_up.1));
    (slower != declared).then_some(slower)
}

/// One bound axis with what its Feetech servo needs beyond the registry's binding.
#[derive(Clone, Debug, PartialEq)]
pub struct FeetechServo {
    pub axis: BoundAxis,
    pub norm_mode: MotorNormMode,
    pub calibration: MotorCalibration,
    pub configuration: ServoConfiguration,
}

impl FeetechServo {
    pub(crate) fn scs_id(&self) -> u8 {
        // Open refuses an address above `MAX_ID`, so the narrowing never saturates.
        u8::try_from(self.axis.binding.bus_id).unwrap_or(u8::MAX)
    }

    /// The joint range this servo is commanded within: its declared bounds, widened to their
    /// float32 roundings where those land outside them, and for a Degrees servo intersected
    /// with its [`FeetechServo::calibrated_reach`]. Empty (`lower > upper`) when the two do not
    /// overlap, which open refuses.
    #[must_use]
    pub fn commandable(&self) -> CommandRange {
        let declared = CommandRange {
            lower: self.axis.lower.min(float32(self.axis.lower)),
            upper: self.axis.upper.max(float32(self.axis.upper)),
        };
        self.calibrated_reach()
            .map_or(declared, |reach| CommandRange {
                lower: declared.lower.max(reach.lower),
                upper: declared.upper.min(reach.upper),
            })
    }

    /// The joint range the unit's calibrated limit registers reach, in the axis's unit:
    /// `normalize(range_min)..normalize(range_max)` through the drive map, ordered. `None` for
    /// a `RANGE_0_100` servo, whose percent maps the calibrated range onto the declared bounds,
    /// so the two cannot disagree.
    #[must_use]
    pub fn calibrated_reach(&self) -> Option<CommandRange> {
        if self.norm_mode != MotorNormMode::Degrees {
            return None;
        }
        let ends = [
            self.joint_from_raw(i32::from(self.calibration.range_min)),
            self.joint_from_raw(i32::from(self.calibration.range_max)),
        ];
        Some(CommandRange {
            lower: ends[0].min(ends[1]),
            upper: ends[0].max(ends[1]),
        })
    }

    /// The goal-position register value that drives this servo to `joint`.
    ///
    /// # Errors
    ///
    /// Refuses a target outside the commandable range or not finite, and a raw value whose
    /// magnitude reaches the sign bit.
    pub fn goal_position(&self, joint: f64) -> Result<u16, FeetechChainError> {
        let axis = &self.axis;
        if !self.commandable().admits(joint) {
            return Err(TargetError::OutOfBounds {
                joint: axis.joint.clone(),
                value: joint,
            }
            .into());
        }
        let single = float32(joint);
        let binding = axis.binding;
        let ends = [
            axis.actuator_from_joint(axis.lower),
            axis.actuator_from_joint(axis.upper),
        ];
        let raw = unnormalize(
            self.norm_mode,
            &self.calibration,
            APPLY_DRIVE_MODE,
            RESOLUTION,
            axis.actuator_from_joint(single),
            (ends[0].min(ends[1]), ends[0].max(ends[1])),
        );
        if raw.abs() > GOAL_POSITION_MAGNITUDE {
            return Err(FeetechChainError::Unencodable(binding.bus_id));
        }
        // Both conversions are exact: `raw` is an integer below 2^15 in magnitude, and so is
        // its sign-magnitude encoding below 2^16.
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let encoded =
            ProtocolPacketHandler::<()>::scs_toscs(raw as i32, GOAL_POSITION_SIGN_BIT) as u16;
        Ok(encoded)
    }
}

impl FeetechServo {
    /// The joint coordinate a `Present_Position` reading of `raw` ticks is at, not clamped to
    /// the calibrated range ([`sx_embodiment_drivers::lerobot::normalize`]).
    #[must_use]
    pub fn joint_from_raw(&self, raw: i32) -> f64 {
        let axis = &self.axis;
        let ends = [
            axis.actuator_from_joint(axis.lower),
            axis.actuator_from_joint(axis.upper),
        ];
        axis.joint_from_actuator(normalize(
            self.norm_mode,
            &self.calibration,
            APPLY_DRIVE_MODE,
            RESOLUTION,
            f64::from(raw),
            (ends[0].min(ends[1]), ends[0].max(ends[1])),
        ))
    }
}

impl FeetechServo {
    /// The joint's units per radian of this servo's shaft, through its calibrated map
    /// ([`sx_embodiment_drivers::lerobot::joint_per_shaft_radian`]).
    #[must_use]
    pub fn joint_per_shaft_radian(&self) -> Option<f64> {
        sx_embodiment_drivers::lerobot::joint_per_shaft_radian(
            &self.calibration,
            RESOLUTION,
            |raw| self.joint_from_raw(raw),
        )
    }

    /// Whether `joint` lies within the unit's calibrated limit registers
    /// (`range_min..=range_max` through [`FeetechServo::joint_from_raw`]), where the firmware
    /// holds any goal: a servo resting there is no longer being pulled in.
    #[must_use]
    pub fn within_limits(&self, joint: f64) -> bool {
        let ends = [
            self.joint_from_raw(i32::from(self.calibration.range_min)),
            self.joint_from_raw(i32::from(self.calibration.range_max)),
        ];
        (ends[0].min(ends[1])..=ends[0].max(ends[1])).contains(&joint)
    }
}

/// `value` rounded to float32, the precision targets are converted at.
fn float32(value: f64) -> f64 {
    // Rounding to float32 is the intended conversion.
    #[allow(clippy::cast_possible_truncation)]
    let single = value as f32;
    f64::from(single)
}

#[derive(Debug, Error)]
pub enum FeetechChainError {
    #[error("attended control was cancelled")]
    Cancelled,
    #[error("a Stop was called: bus_id {0} and those after it were not enabled")]
    Stopped(u16),
    #[error("the first command must hold the measured in-range position of servo {0}")]
    FirstHold(u16),
    #[error(transparent)]
    Binding(#[from] BindingError),
    #[error(transparent)]
    Body(#[from] BodyError),
    #[error(transparent)]
    Target(#[from] TargetError),
    #[error(
        "bus_id {0} is not on the feetech_serial bus or binds a model this crate is not qualified for"
    )]
    Unqualified(u16),
    #[error("bus_id {0} is above the protocol's last servo id, 252")]
    Ids(u16),
    #[error("{found} servo calibrations supplied for {expected} servos")]
    CalibrationCount { expected: usize, found: usize },
    #[error("bus_id {0}'s approach limit rounds to no limit or overflows its registers")]
    ApproachLimit(u16),
    #[error(
        "bus_id {bus_id} reads back Goal_Speed {speed} and Acceleration {acceleration}, not the \
         approach limit written"
    )]
    ApproachUnconfirmed {
        bus_id: u16,
        speed: u16,
        acceleration: u8,
    },
    #[error("bus_id {0} could not be added to a group packet: its id is already in it")]
    GroupParam(u16),
    #[error(
        "joint {joint} is declared {declared_lower}..{declared_upper} but its unit's calibrated \
         range reaches {calibrated_lower}..{calibrated_upper}: the two do not overlap"
    )]
    RangeMismatch {
        joint: String,
        declared_lower: f64,
        declared_upper: f64,
        calibrated_lower: f64,
        calibrated_upper: f64,
    },
    #[error(
        "bus_id {bus_id} rests at tick {present}, outside its calibrated limits \
         {range_min}..{range_max}, with no confirmed approach limit to bring it in slowly; move \
         it inside by hand"
    )]
    RestsOutside {
        bus_id: u16,
        present: i32,
        range_min: u16,
        range_max: u16,
    },
    #[error("the chain's axes are on ports {0:?}; one chain drives one bus")]
    Ports(Vec<String>),
    #[error("bus_id {0} has an empty or out-of-resolution calibrated range")]
    Calibration(u16),
    #[error("bus_id {bus_id} reports model {model}; only the STS3215 (777) is qualified")]
    UnqualifiedServo { bus_id: u16, model: u16 },
    #[error("bus_id {bus_id} reports Torque_Enable {torque}; refusing to release a held load")]
    AlreadyEnabled { bus_id: u16, torque: u8 },
    #[error("bus_id {0} target does not fit its sign-magnitude register")]
    Unencodable(u16),
    #[error("bus_id {bus_id}: {result:?}")]
    Comm { bus_id: u16, result: CommResult },
    #[error("the goal-position SYNC WRITE failed: {0:?}")]
    SyncWrite(CommResult),
    #[cfg(feature = "gripper-diagnostics")]
    #[error("bus_id {0}: invalid Spark gripper hold configuration or unavailable effort feedback")]
    GraspHoldConfiguration(u16),
    #[cfg(feature = "gripper-diagnostics")]
    #[error("bus_id {bus_id}: gripper effort cap readback {actual:?}, expected {expected}")]
    GraspCapUnconfirmed {
        bus_id: u16,
        actual: Option<u16>,
        expected: u16,
    },
    #[error("bus_id {bus_id} reported error flags {error:#04x}")]
    ServoError { bus_id: u16, error: u8 },
    #[error(
        "bus_id {bus_id} reports homing offset {homing_offset} and range {range_min}..{range_max}, \
         which is not the calibration supplied"
    )]
    Uncalibrated {
        bus_id: u16,
        homing_offset: i32,
        range_min: u16,
        range_max: u16,
    },
    #[error("an earlier stop is unproven; motion is refused until a stop is proven")]
    StopPending,
    #[error(
        "a stop reported status flags (id, flags) {faults:x?}; motion is refused until they \
         are cleared"
    )]
    FaultedAtStop { faults: Vec<(u16, u8)> },
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum TorqueState {
    Disabled,
    Position,
    /// A gripper's disable was proven; subsequent ticks only read.
    Released,
}

/// A demonstration may only release torque it attempted to acquire. Keep this
/// separate from the control mode, which can reset on a failed read or write.
struct Attendance {
    cancelled: Arc<AtomicBool>,
    attempted: Vec<bool>,
}

/// Bound Feetech servos on one serial link, in native state order.
pub struct FeetechChain<P> {
    attendance: Option<Attendance>,
    sms: SmsSts<P>,
    servos: Vec<FeetechServo>,
    axes: Vec<BoundAxis>,
    commandable: Vec<CommandRange>,
    torque_state: TorqueState,
    stop_pending: bool,
    faults: Vec<(u16, u8)>,
    /// Every servo's position, read at open and after each stop; `None` once a command may
    /// have moved it, or when a read failed.
    observed: Option<Axes<f64>>,
    /// Each servo's reading from the last command's SYNC READ; none since open or a stop.
    command_readings: Option<Axes<AxisReading>>,
    /// The command's SYNC READ of every servo, its servos added at open and reused.
    reader: GroupSyncRead,
    #[cfg(feature = "gripper-diagnostics")]
    grasp: Option<crate::grasp::GraspDiagnostics>,
    #[cfg(feature = "gripper-diagnostics")]
    grasp_hold: Vec<GraspFinger>,
    /// The command's SYNC WRITE of every goal, refilled each command in buffers it keeps.
    writer: GroupSyncWrite,
    /// Per servo, whether its approach limit was written and read back.
    approach_limited: Vec<bool>,
    /// Per servo, whether it is being pulled in from outside its limits at its pull-in
    /// registers, not yet raised to its declared approach.
    pulling_in: Vec<bool>,
    /// The servos the last enable found resting outside their calibrated limits, and the
    /// goal each was given inside them.
    held_inside: Vec<HeldInside>,
    /// Exchanges answered corrupt or not at all and tried once more ([`Self::retried`]).
    retried: u64,
    /// Per servo, whether the last stop left it holding its present position under torque.
    holding: Vec<bool>,
    /// Whether an exchange may be tried once more: opening and enabling only, never a command's
    /// tick, where a repeat would only stretch the tick (a failed raise of a pulled-in servo is
    /// already tried again on the next command).
    retrying: bool,
    /// Read before each servo is enabled ([`ActuatorChain::heed_stop`]).
    stop: Arc<AtomicBool>,
}

/// A servo an enable found resting outside its calibrated limits: its goal was written as its
/// `Present_Position` clamped into them, which it then approached at its confirmed limit.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct HeldInside {
    pub bus_id: u16,
    /// Where it rested, in ticks.
    pub present: i32,
    /// The goal written before `Torque_Enable`, in ticks.
    pub goal: u16,
}

/// An acknowledged exchange's `(result, error)`, as the chain requires it: success, no flags.
fn expect(bus_id: u16, (result, error): (CommResult, u8)) -> Result<(), FeetechChainError> {
    if result != CommResult::Success {
        return Err(FeetechChainError::Comm { bus_id, result });
    }
    if error != 0 {
        return Err(FeetechChainError::ServoError { bus_id, error });
    }
    Ok(())
}

/// Refuse axes that are not one valid chain on one port of qualified STS3215s at addressable
/// ids, before any byte.
pub(crate) fn qualify(axes: &[BoundAxis]) -> Result<(), FeetechChainError> {
    validate_chain(axes)?;
    let mut ports: Vec<String> = axes.iter().map(|axis| axis.port.clone()).collect();
    ports.dedup();
    if ports.len() > 1 {
        return Err(FeetechChainError::Ports(ports));
    }
    for axis in axes {
        let binding = axis.binding;
        if binding.bus != FEETECH_SERIAL || binding.model != FEETECH_STS3215 {
            return Err(FeetechChainError::Unqualified(binding.bus_id));
        }
        if binding.bus_id > u16::from(MAX_ID) {
            return Err(FeetechChainError::Ids(binding.bus_id));
        }
    }
    Ok(())
}

/// Refuse a calibration whose range is empty or beyond the encoder's resolution.
pub(crate) fn check_calibration(
    bus_id: u16,
    calibration: MotorCalibration,
) -> Result<(), FeetechChainError> {
    if calibration.range_min >= calibration.range_max
        || f64::from(calibration.range_max) >= RESOLUTION
    {
        return Err(FeetechChainError::Calibration(bus_id));
    }
    Ok(())
}

/// The calibration a servo's registers hold, read as `LeRobot`'s `read_calibration` reads it:
/// `Min_Position_Limit`, `Max_Position_Limit` and `Homing_Offset` (sign-magnitude at bit 11).
/// The STS has no drive-mode register; `LeRobot` records 0, and so does this.
pub(crate) fn held_calibration<P: SerialPort>(
    ph: &mut ProtocolPacketHandler<P>,
    bus_id: u16,
    scs_id: u8,
) -> Result<MotorCalibration, FeetechChainError> {
    let mut read2 = |address: u8| {
        let (value, result, error) = ph.read2_byte_tx_rx(scs_id, address);
        expect(bus_id, (result, error)).map(|()| value)
    };
    let range_min = read2(SMS_STS_MIN_ANGLE_LIMIT_L)?;
    let range_max = read2(SMS_STS_MAX_ANGLE_LIMIT_L)?;
    let offset =
        ProtocolPacketHandler::<()>::scs_tohost(read2(SMS_STS_OFS_L)?, HOMING_OFFSET_SIGN_BIT);
    Ok(MotorCalibration {
        drive_mode: false,
        // Eleven bits of magnitude always fit.
        homing_offset: i16::try_from(offset).unwrap_or(i16::MAX),
        range_min,
        range_max,
    })
}

/// What a read that did not succeed says about its axis: faulted with the servo's error flags
/// when it answered, else missing for why it did not.
pub(crate) const fn unanswered(result: CommResult, error: u8) -> AxisReading {
    match result {
        CommResult::Success => AxisReading::Faulted(error),
        CommResult::RxTimeout => AxisReading::Missing(MissingReason::Timeout),
        CommResult::RxCorrupt => AxisReading::Missing(MissingReason::Corrupt),
        CommResult::TxFail
        | CommResult::RxFail
        | CommResult::TxError
        | CommResult::NotAvailable => AxisReading::Missing(MissingReason::Unavailable),
    }
}

/// One servo's `Present_Position` (56..=57), one `READ`, as its axis's reading. The answer is
/// fresh: the packet handler clears the port before it writes the `READ`. A servo that is
/// silent, answers corrupt or cannot be reached is missing; one that answers with error flags
/// is faulted with them. Reading writes no register, so nothing moves and torque stays as it
/// was.
pub(crate) fn present_position<P: SerialPort>(
    ph: &mut ProtocolPacketHandler<P>,
    servo: &FeetechServo,
) -> AxisReading {
    let (raw, result, error) = ph.read2_byte_tx_rx(servo.scs_id(), SMS_STS_PRESENT_POSITION_L);
    let received = Instant::now();
    if result != CommResult::Success || error != 0 {
        return unanswered(result, error);
    }
    AxisReading::Fresh {
        position: servo.joint_from_raw(ProtocolPacketHandler::<()>::scs_tohost(
            raw,
            PRESENT_POSITION_SIGN_BIT,
        )),
        received,
    }
}

/// `Present_Load` (60..=61) as a signed share of the servo's drive, -1 to 1, positive driving
/// toward increasing ticks: sign-magnitude at bit 10, tenths of a percent of output duty. A duty,
/// not a torque: it scales with supply and reads a held joint's gravity less gear friction.
#[must_use]
pub fn load_share(raw: u16) -> f64 {
    f64::from(ProtocolPacketHandler::<()>::scs_tohost(
        raw,
        PRESENT_LOAD_SIGN_BIT,
    )) / PRESENT_LOAD_FULL_SCALE
}

/// One servo's hold read: `Present_Position` through `Present_Temperature` (56..=63) in one
/// `READ`, as its axis's reading (as [`present_position`] reads it) and its answer: velocity
/// from `Present_Speed` (steps/s, sign at bit 15), its drive share from `Present_Load`
/// ([`load_share`]), both at the shaft, and its temperature. A servo that is silent, answers
/// corrupt or with error flags answers nothing: its load is unknown, never zero. An answer that
/// stops short after its position keeps the position and reports no load.
pub(crate) fn present_answer<P: SerialPort>(
    ph: &mut ProtocolPacketHandler<P>,
    servo: &FeetechServo,
    held: bool,
) -> (AxisReading, ServoAnswer) {
    let (data, result, error) =
        ph.read_tx_rx(servo.scs_id(), SMS_STS_PRESENT_POSITION_L, HOLD_READ_LENGTH);
    let received = Instant::now();
    let mut answer = ServoAnswer {
        bus_id: servo.axis.binding.bus_id,
        held,
        reading: None,
    };
    if result != CommResult::Success || error != 0 {
        return (unanswered(result, error), answer);
    }
    let data = data.as_slice();
    let word = |address: u8| {
        let at = usize::from(address - SMS_STS_PRESENT_POSITION_L);
        match (data.get(at), data.get(at + 1)) {
            (Some(low), Some(high)) => Some(ph.scs_makeword(*low, *high)),
            _ => None,
        }
    };
    let celsius = data
        .get(usize::from(
            SMS_STS_PRESENT_TEMPERATURE - SMS_STS_PRESENT_POSITION_L,
        ))
        .copied();
    // The position is read as a position-only read reads it: an answer that carries it is
    // Fresh even when it stops short of the registers after it, so the longer read never
    // makes a held joint fall silent where a position read would not. Its load is reported
    // only when every register of it arrived, and is unknown (never zero) otherwise.
    let Some(position) = word(SMS_STS_PRESENT_POSITION_L) else {
        return (AxisReading::Missing(MissingReason::Corrupt), answer);
    };
    if let (Some(speed), Some(load), Some(celsius)) = (
        word(SMS_STS_PRESENT_SPEED_L),
        word(SMS_STS_PRESENT_LOAD_L),
        celsius,
    ) {
        answer.reading = Some(ServoReading {
            velocity: f64::from(ProtocolPacketHandler::<()>::scs_tohost(
                speed,
                PRESENT_SPEED_SIGN_BIT,
            )) * SPEED_STEP_RAD_PER_S,
            drive_share: load_share(load),
            celsius,
        });
    }
    let reading = AxisReading::Fresh {
        position: servo.joint_from_raw(ProtocolPacketHandler::<()>::scs_tohost(
            position,
            PRESENT_POSITION_SIGN_BIT,
        )),
        received,
    };
    (reading, answer)
}

impl<P: SerialPort> FeetechChain<P> {
    /// Validate every servo, prove each answers as a qualified STS3215 holding the calibration
    /// supplied and torque off, configure every servo and leave the chain disabled.
    /// The arm must be at rest: with torque off, a held pose slumps under gravity.
    ///
    /// # Errors
    ///
    /// Refuses an invalid or unqualified axis, an unaddressable id, an invalid calibration, a
    /// servo that does not answer or reports error flags, any servo whose model is not the
    /// STS3215, and any servo whose registers disagree with its calibration. An enabled
    /// or unconfirmed servo refuses the entire chain before the first register write.
    pub fn open(port: P, servos: Vec<FeetechServo>) -> Result<Self, FeetechChainError> {
        let axes: Vec<BoundAxis> = servos.iter().map(|servo| servo.axis.clone()).collect();
        qualify(&axes)?;
        for servo in &servos {
            let binding = servo.axis.binding;
            check_calibration(binding.bus_id, servo.calibration)?;
            if servo
                .configuration
                .approach
                .is_some_and(|approach| approach_registers(&approach, binding.reduction).is_none())
            {
                return Err(FeetechChainError::ApproachLimit(binding.bus_id));
            }
            if let Some(reach) = servo.calibrated_reach() {
                let commandable = servo.commandable();
                if commandable.lower > commandable.upper {
                    return Err(FeetechChainError::RangeMismatch {
                        joint: servo.axis.joint.clone(),
                        declared_lower: servo.axis.lower,
                        declared_upper: servo.axis.upper,
                        calibrated_lower: reach.lower,
                        calibrated_upper: reach.upper,
                    });
                }
            }
        }
        let mut sms = SmsSts::new(port);
        for servo in &servos {
            let bus_id = servo.axis.binding.bus_id;
            let (model, result, error) = sms.ph.read2_byte_tx_rx(servo.scs_id(), SMS_STS_MODEL_L);
            expect(bus_id, (result, error))?;
            if model != STS3215_MODEL_NUMBER {
                return Err(FeetechChainError::UnqualifiedServo { bus_id, model });
            }
        }
        let commandable = servos.iter().map(FeetechServo::commandable).collect();
        let mut chain = Self {
            attendance: None,
            sms,
            servos,
            axes,
            commandable,
            torque_state: TorqueState::Disabled,
            stop_pending: false,
            faults: Vec::new(),
            observed: None,
            command_readings: None,
            reader: GroupSyncRead::new(SMS_STS_TORQUE_ENABLE, SYNC_READ_LENGTH),
            #[cfg(feature = "gripper-diagnostics")]
            grasp: None,
            #[cfg(feature = "gripper-diagnostics")]
            grasp_hold: Vec::new(),
            writer: GroupSyncWrite::new(SMS_STS_GOAL_POSITION_L, 2),
            approach_limited: Vec::new(),
            pulling_in: Vec::new(),
            held_inside: Vec::new(),
            retried: 0,
            retrying: true,
            holding: Vec::new(),
            stop: Arc::default(),
        };
        chain.holding = vec![false; chain.servos.len()];
        chain.is_calibrated()?;
        // Check the entire chain on this same link. Even the first disable in
        // configure could release a held load if a later servo is still enabled.
        chain.require_disabled()?;
        chain.configure()?;
        for servo in &chain.servos {
            if !chain.reader.add_param(servo.scs_id()) {
                return Err(FeetechChainError::GroupParam(servo.axis.binding.bus_id));
            }
        }
        #[cfg(feature = "gripper-diagnostics")]
        if !chain.axes.is_empty() && chain.axes.iter().all(|axis| axis.gripper) {
            if let Some((reader, grasp)) = crate::grasp::open(&mut chain.sms.ph, &chain.axes) {
                chain.reader = reader;
                chain.grasp = Some(grasp);
            }
            if matches!(
                chain.axes[0].port.as_str(),
                "left_gripper" | "right_gripper"
            ) && let Some(setting) = std::env::var_os("SX_FEETECH_GRASP_HOLD_CAP")
            {
                let cap = setting
                    .to_str()
                    .and_then(|value| value.parse::<u16>().ok())
                    .ok_or(FeetechChainError::GraspHoldConfiguration(
                        chain.axes[0].binding.bus_id,
                    ))?;
                chain.configure_grasp_hold(cap)?;
            }
        }
        chain.observed = fresh_positions(&chain.present_positions()).map(Axes::from);
        Ok(chain)
    }

    #[cfg(feature = "gripper-diagnostics")]
    fn configure_grasp_hold(&mut self, cap: u16) -> Result<(), FeetechChainError> {
        let first_id = self.axes[0].binding.bus_id;
        if !(1..=200).contains(&cap) {
            return Err(FeetechChainError::GraspHoldConfiguration(first_id));
        }
        if self.grasp.is_none() {
            self.reader = crate::grasp::qualified_reader(&mut self.sms.ph, &self.axes)
                .ok_or(FeetechChainError::GraspHoldConfiguration(first_id))?;
        }
        let end = self.sms.ph.scs_getend();
        for servo in &self.servos {
            let id = servo.scs_id();
            let bus_id = servo.axis.binding.bus_id;
            let invalid = FeetechChainError::GraspHoldConfiguration(bus_id);
            // Raw closing direction from the Spark's confirmed gripper endpoints in
            // static_upper_body_feetech.json. The opt-in is scoped to these exact fingers.
            let close =
                match (servo.axis.joint.as_str(), bus_id) {
                    ("right_gripper_left_finger_joint", 1)
                    | ("left_gripper_right_finger_joint", 4) => -1,
                    ("right_gripper_right_finger_joint", 2)
                    | ("left_gripper_left_finger_joint", 3) => 1,
                    _ => return Err(invalid),
                };
            let protection = servo.configuration.protection.ok_or(invalid)?;
            let (threshold, result, error) = self.sms.ph.read1_byte_tx_rx(id, OVERLOAD_TORQUE);
            expect(bus_id, (result, error))?;
            let baseline = protection.max_torque_limit;
            let actual = self.reader.get_data2(end, id, RUNTIME_CAP);
            if threshold != protection.overload_torque
                || cap + 30 > u16::from(threshold) * 10
                || cap >= baseline
                || !matches!(actual, Some(value) if value == baseline || value == cap)
            {
                return Err(FeetechChainError::GraspHoldConfiguration(bus_id));
            }
            let mut finger = GraspFinger::new(close, baseline, cap);
            finger.expected_cap = actual.unwrap_or(baseline);
            self.grasp_hold.push(finger);
        }
        Ok(())
    }

    #[cfg(feature = "gripper-diagnostics")]
    fn write_grasp_cap(&mut self, index: usize, cap: u16) -> Result<(), FeetechChainError> {
        let servo = &self.servos[index];
        let bus_id = servo.axis.binding.bus_id;
        let id = servo.scs_id();
        self.grasp_hold[index].cap_write_unconfirmed = true;
        expect(bus_id, self.sms.ph.write2_byte_tx_rx(id, RUNTIME_CAP, cap))?;
        let (actual, result, error) = self.sms.ph.read2_byte_tx_rx(id, RUNTIME_CAP);
        expect(bus_id, (result, error))?;
        if actual != cap {
            return Err(FeetechChainError::GraspCapUnconfirmed {
                bus_id,
                actual: Some(actual),
                expected: cap,
            });
        }
        self.grasp_hold[index].expected_cap = cap;
        self.grasp_hold[index].cap_write_unconfirmed = false;
        Ok(())
    }

    fn read2(&mut self, bus_id: u16, scs_id: u8, address: u8) -> Result<u16, FeetechChainError> {
        let (value, result, error) = self.retried_once(
            |sms| sms.ph.read2_byte_tx_rx(scs_id, address),
            |answer| answer.1,
        );
        expect(bus_id, (result, error))?;
        Ok(value)
    }

    fn write1(
        &mut self,
        bus_id: u16,
        scs_id: u8,
        address: u8,
        value: u8,
    ) -> Result<(), FeetechChainError> {
        let answer = self.retried_once(
            |sms| sms.ph.write1_byte_tx_rx(scs_id, address, value),
            |answer| answer.0,
        );
        expect(bus_id, answer)
    }

    /// `FeetechMotorsBus.is_calibrated` over `read_calibration`: every servo's position limits
    /// and homing offset equal the calibration supplied.
    fn is_calibrated(&mut self) -> Result<(), FeetechChainError> {
        let ids: Vec<(u16, u8, MotorCalibration)> = self
            .servos
            .iter()
            .map(|servo| (servo.axis.binding.bus_id, servo.scs_id(), servo.calibration))
            .collect();
        for (bus_id, scs_id, calibration) in ids {
            let held = held_calibration(&mut self.sms.ph, bus_id, scs_id)?;
            if held.range_min != calibration.range_min
                || held.range_max != calibration.range_max
                || held.homing_offset != calibration.homing_offset
            {
                return Err(FeetechChainError::Uncalibrated {
                    bus_id,
                    homing_offset: i32::from(held.homing_offset),
                    range_min: held.range_min,
                    range_max: held.range_max,
                });
            }
        }
        Ok(())
    }

    /// `SOFollower.configure` inside `torque_disabled`, leaving torque disabled.
    fn configure(&mut self) -> Result<(), FeetechChainError> {
        let ids: Vec<(u16, u8, ServoConfiguration)> = self
            .servos
            .iter()
            .map(|servo| {
                (
                    servo.axis.binding.bus_id,
                    servo.scs_id(),
                    servo.configuration,
                )
            })
            .collect();
        for (bus_id, scs_id, _) in &ids {
            self.write1(*bus_id, *scs_id, SMS_STS_TORQUE_ENABLE, 0)?;
            expect(*bus_id, self.sms.un_lock_eprom(*scs_id))?;
        }
        // configure_motors
        for (bus_id, scs_id, _) in &ids {
            self.write1(*bus_id, *scs_id, RETURN_DELAY_TIME, RETURN_DELAY)?;
            self.write1(*bus_id, *scs_id, MAXIMUM_ACCELERATION, ACCELERATION)?;
            self.write1(*bus_id, *scs_id, SMS_STS_ACC, ACCELERATION)?;
            let (phase, result, error) = self.sms.ph.read1_byte_tx_rx(*scs_id, PHASE);
            expect(*bus_id, (result, error))?;
            if phase & PHASE_ANGLE_FEEDBACK != 0 {
                self.write1(*bus_id, *scs_id, PHASE, phase & !PHASE_ANGLE_FEEDBACK)?;
            }
        }
        for (bus_id, scs_id, configuration) in ids {
            self.write1(bus_id, scs_id, SMS_STS_MODE, OPERATING_MODE_POSITION)?;
            self.write1(bus_id, scs_id, P_COEFFICIENT, configuration.p_coefficient)?;
            self.write1(bus_id, scs_id, I_COEFFICIENT, configuration.i_coefficient)?;
            self.write1(bus_id, scs_id, D_COEFFICIENT, configuration.d_coefficient)?;
            if let Some(protection) = configuration.protection {
                let ph = &mut self.sms.ph;
                expect(
                    bus_id,
                    ph.write2_byte_tx_rx(scs_id, MAX_TORQUE_LIMIT, protection.max_torque_limit),
                )?;
                expect(
                    bus_id,
                    ph.write2_byte_tx_rx(scs_id, PROTECTION_CURRENT, protection.protection_current),
                )?;
                self.write1(bus_id, scs_id, OVERLOAD_TORQUE, protection.overload_torque)?;
            }
        }
        self.limit_approach()?;
        Ok(())
    }

    /// Write the `Acceleration` and `Goal_Speed` of every servo that declares an approach limit
    /// and read both back, so the servo itself moves slowly toward whatever goal it is given.
    fn limit_approach(&mut self) -> Result<(), FeetechChainError> {
        self.approach_limited = vec![false; self.servos.len()];
        self.pulling_in = vec![false; self.servos.len()];
        for index in 0..self.servos.len() {
            self.hold_approach(index, true)?;
        }
        Ok(())
    }

    /// The approach registers servo `index` declares: `None` when it declares none.
    fn approach_registers(&self, index: usize) -> Result<Option<(u16, u8)>, FeetechChainError> {
        let servo = &self.servos[index];
        let binding = servo.axis.binding;
        servo
            .configuration
            .approach
            .map(|approach| {
                approach_registers(&approach, binding.reduction)
                    .ok_or(FeetechChainError::ApproachLimit(binding.bus_id))
            })
            .transpose()
    }

    /// The approach registers servo `index` should hold now: its pull-in registers while it
    /// is being pulled in from outside its limits, else the ones it declares.
    fn expected_registers(&self, index: usize) -> Result<Option<(u16, u8)>, FeetechChainError> {
        let declared = self.approach_registers(index)?;
        if !self.pulling_in.get(index).copied().unwrap_or(false) {
            return Ok(declared);
        }
        let reduction = self.servos[index].axis.binding.reduction;
        Ok(declared.map(|declared| pull_in_registers(declared, reduction).unwrap_or(declared)))
    }

    /// Prove servo `index` holds the approach limit it should now ([`Self::expected_registers`]):
    /// read its `Acceleration` and `Goal_Speed` (one read of 41..=47), and where they differ
    /// (or `rewrite`) write them and read them again. A servo whose power cycled while its link
    /// stayed up has lost them: the registers are RAM and come back as `Goal_Speed` 0, full
    /// speed. Only a servo that reads them back is approach-limited; one that does not is
    /// refused.
    fn hold_approach(&mut self, index: usize, rewrite: bool) -> Result<(), FeetechChainError> {
        let Some((speed, acceleration)) = self.expected_registers(index)? else {
            return Ok(());
        };
        let (bus_id, scs_id) = {
            let servo = &self.servos[index];
            (servo.axis.binding.bus_id, servo.scs_id())
        };
        let mut held = !rewrite && self.reads_approach(bus_id, scs_id)? == (speed, acceleration);
        if !held {
            self.approach_limited[index] = false;
            self.write1(bus_id, scs_id, SMS_STS_ACC, acceleration)?;
            let answer = self.retried_once(
                |sms| {
                    sms.ph
                        .write2_byte_tx_rx(scs_id, SMS_STS_GOAL_SPEED_L, speed)
                },
                |answer| answer.0,
            );
            expect(bus_id, answer)?;
            let (read_speed, read_acceleration) = self.reads_approach(bus_id, scs_id)?;
            if (read_speed, read_acceleration) != (speed, acceleration) {
                return Err(FeetechChainError::ApproachUnconfirmed {
                    bus_id,
                    speed: read_speed,
                    acceleration: read_acceleration,
                });
            }
            held = true;
        }
        self.approach_limited[index] = held;
        Ok(())
    }

    /// A servo's `Goal_Speed` and `Acceleration`, read as one range from `Acceleration` (41) to
    /// `Goal_Speed`'s high byte (47).
    fn reads_approach(&mut self, bus_id: u16, scs_id: u8) -> Result<(u16, u8), FeetechChainError> {
        let length = SMS_STS_GOAL_SPEED_L + 2 - SMS_STS_ACC;
        let (data, result, error) = self.retried_once(
            |sms| sms.ph.read_tx_rx(scs_id, SMS_STS_ACC, length),
            |answer| answer.1,
        );
        expect(bus_id, (result, error))?;
        let speed_at = usize::from(SMS_STS_GOAL_SPEED_L - SMS_STS_ACC);
        match (data.first(), data.get(speed_at), data.get(speed_at + 1)) {
            (Some(acceleration), Some(low), Some(high)) => {
                Ok((self.sms.ph.scs_makeword(*low, *high), *acceleration))
            }
            _ => Err(FeetechChainError::Comm {
                bus_id,
                result: CommResult::RxCorrupt,
            }),
        }
    }

    /// Every servo's `Present_Position` (56..=57), one `READ` per servo, as an
    /// [`AxisReading`] per axis in native state order. Each answer is fresh: the packet handler
    /// clears the port before it writes each `READ`. A servo that is silent, answers corrupt or
    /// cannot be reached is missing; one that answers with error flags is faulted with them. The
    /// other servos' readings stand. Reading writes no register, so nothing moves and torque
    /// stays as it was.
    fn present_positions(&mut self) -> sx_embodiment_drivers::Axes<AxisReading> {
        self.servos
            .iter()
            .map(|servo| present_position(&mut self.sms.ph, servo))
            .collect()
    }

    /// One SYNC READ of every servo's registers from `Torque_Enable` (40) to `Present_Position`
    /// (56..=57), as joint coordinates in native state order. A servo whose answer is missing
    /// or corrupt, that reports error flags, that no longer holds torque, or that no longer
    /// holds its declared approach limit is `NaN`, which no tracking bound admits; any of those
    /// marks the chain disabled, so the next enable holds every servo where it rests and proves
    /// its limits again. Each servo's [`AxisReading`] is kept as the command's readings: missing
    /// (`Timeout`: the vendor's read cannot tell a corrupt answer from none), faulted with its
    /// error flags, or faulted with 0 for a torque or approach limit it no longer holds.
    /// A servo being pulled in that this read finds inside its limits is then raised to its
    /// declared approach ([`Self::raise_pulled_in`]).
    fn sync_read_positions(&mut self, powered: bool) -> Result<Axes<f64>, FeetechChainError> {
        let _ = self.reader.tx_rx_packet(&mut self.sms.ph);
        // One lost answer is asked again, once: a read moves nothing, and every servo must
        // still answer this command's own read. The miss already waited the packet timeout
        // (50 ms); a second read that answers adds about 1-2 ms, one that does not, another
        // timeout. A noisy line drops a single reply now and then
        // (10-28: the Spark's left gripper, three in three minutes, each ending the session).
        if self
            .servos
            .iter()
            .any(|servo| self.reader.get_error(servo.scs_id()).is_none())
        {
            // Counted with every other exchange tried once more, so a line that drops replies
            // still shows in the chain's retry count, whose owner logs it.
            self.retried += 1;
            let _ = self.reader.tx_rx_lost(&mut self.sms.ph);
        }
        let received = Instant::now();
        let end = self.sms.ph.scs_getend();
        let mut readings: Axes<AxisReading> = Axes::new();
        let mut arrived = false;
        #[cfg(feature = "gripper-diagnostics")]
        if let Some(grasp) = &mut self.grasp {
            grasp.observe(&self.reader, end, received);
        }
        for index in 0..self.servos.len() {
            let reader = &self.reader;
            let servo = &self.servos[index];
            let id = servo.scs_id();
            let torque = reader.get_data1(id, SMS_STS_TORQUE_ENABLE);
            let approach = match self.expected_registers(index)? {
                None => true,
                Some((speed, acceleration)) => {
                    reader.get_data1(id, SMS_STS_ACC) == Some(acceleration)
                        && reader.get_data2(end, id, SMS_STS_GOAL_SPEED_L) == Some(speed)
                }
            };
            let reading = match (
                reader.get_data2(end, id, SMS_STS_PRESENT_POSITION_L),
                reader.get_error(id),
            ) {
                (None, _) | (_, None) => AxisReading::Missing(MissingReason::Timeout),
                (Some(_), Some(error)) if error != 0 => AxisReading::Faulted(error),
                (Some(_), Some(_))
                    if torque != Some(u8::from(powered)) || (powered && !approach) =>
                {
                    AxisReading::Faulted(0)
                }
                (Some(raw), Some(_)) => AxisReading::Fresh {
                    position: servo.joint_from_raw(ProtocolPacketHandler::<()>::scs_tohost(
                        raw,
                        PRESENT_POSITION_SIGN_BIT,
                    )),
                    received,
                },
            };
            #[cfg(feature = "gripper-diagnostics")]
            let reading = if powered {
                self.observe_grasp(index, reading, received)?
            } else {
                reading
            };
            arrived |= self.pulling_in[index]
                && reading
                    .position()
                    .is_some_and(|joint| self.servos[index].within_limits(joint));
            if !approach {
                self.approach_limited[index] = false;
            }
            if !reading.is_fresh() {
                self.torque_state = TorqueState::Disabled;
            }
            readings.push(reading);
        }
        let observed = readings
            .iter()
            .map(|reading| reading.position().unwrap_or(f64::NAN))
            .collect();
        if powered && arrived {
            self.raise_pulled_in(&readings);
        }
        self.command_readings = Some(readings);
        Ok(observed)
    }

    #[cfg(feature = "gripper-diagnostics")]
    fn observe_grasp(
        &mut self,
        index: usize,
        reading: AxisReading,
        received: Instant,
    ) -> Result<AxisReading, FeetechChainError> {
        let Some(finger) = self.grasp_hold.get_mut(index) else {
            return Ok(reading);
        };
        let servo = &self.servos[index];
        let id = servo.scs_id();
        let end = self.sms.ph.scs_getend();
        let read = |address| self.reader.get_data2(end, id, address);
        let status = self.reader.get_data1(id, crate::grasp::HARDWARE_STATUS);
        let reading = match (reading, status) {
            (AxisReading::Fresh { .. }, Some(error)) if error != 0 => AxisReading::Faulted(error),
            (AxisReading::Fresh { .. }, None) => AxisReading::Missing(MissingReason::Timeout),
            (reading, _) => reading,
        };
        if !reading.is_fresh() || self.pulling_in[index] {
            finger.observe(None);
            return Ok(reading);
        }
        let cap = read(RUNTIME_CAP);
        if cap != Some(finger.expected_cap) {
            finger.cap_write_unconfirmed = true;
            self.torque_state = TorqueState::Disabled;
            return Err(FeetechChainError::GraspCapUnconfirmed {
                bus_id: servo.axis.binding.bus_id,
                actual: cap,
                expected: finger.expected_cap,
            });
        }
        let sample = || {
            let position = read(SMS_STS_PRESENT_POSITION_L)?;
            let goal = read(SMS_STS_GOAL_POSITION_L)?;
            let stroke = servo.calibration.range_min..=servo.calibration.range_max;
            if !stroke.contains(&position) || !stroke.contains(&goal) {
                return None;
            }
            Some(GraspSample {
                at: received,
                position: i32::from(position),
                goal: i32::from(goal),
                load: read(crate::scservo_sdk::SMS_STS_PRESENT_LOAD_L)? & 0x03ff,
            })
        };
        finger.observe(sample());
        Ok(reading)
    }

    /// Raise every servo being pulled in whose `reading` is inside its limits to its declared
    /// approach, written and read back. A raise that fails leaves the servo at its pull-in
    /// registers, still pulling in, and is tried on the next command; a servo the failure left
    /// holding neither is caught by the next SYNC READ and enabled afresh.
    fn raise_pulled_in(&mut self, readings: &[AxisReading]) {
        self.retrying = false;
        for (index, reading) in readings.iter().enumerate() {
            let inside = reading
                .position()
                .is_some_and(|joint| self.servos[index].within_limits(joint));
            if !self.pulling_in[index] || !inside {
                continue;
            }
            self.pulling_in[index] = false;
            if self.hold_approach(index, true).is_err() {
                self.pulling_in[index] = true;
            }
        }
        self.retrying = true;
    }

    /// The servos being pulled in from outside their limits at their pull-in registers, by bus
    /// id, not yet raised to their declared approach.
    pub fn pulling_in(&self) -> impl Iterator<Item = u16> + '_ {
        self.servos
            .iter()
            .zip(&self.pulling_in)
            .filter(|(_, pulling)| **pulling)
            .map(|(servo, _)| servo.axis.binding.bus_id)
    }

    /// The status flags every stop since the last [`ActuatorChain::clear_faults`] reported,
    /// proven or not, as (bus id, flags).
    #[must_use]
    pub fn faults(&self) -> &[(u16, u8)] {
        &self.faults
    }

    /// The servos the last enable found resting outside their calibrated limits, each with
    /// the goal it was given inside them.
    #[must_use]
    pub fn held_inside(&self) -> &[HeldInside] {
        &self.held_inside
    }

    /// One exchange, tried once more when its answer came back corrupt or never came (10-28: one
    /// corrupt acknowledgement from the Spark's neck, among dozens of exchanges enabling it,
    /// latched the body and ended the session). Only exchanges that set or read an absolute
    /// register use this, so the repeat writes the same value again and cannot move anything
    /// further; a second failure in a row is the fault, exactly as before. The stop and its
    /// torque read-back keep their own proof and never use it.
    fn retried_once<T>(
        &mut self,
        mut exchange: impl FnMut(&mut SmsSts<P>) -> T,
        result: impl Fn(&T) -> CommResult,
    ) -> T {
        let first = exchange(&mut self.sms);
        if !self.retrying
            || !matches!(
                result(&first),
                CommResult::RxCorrupt | CommResult::RxTimeout
            )
        {
            return first;
        }
        self.retried = self.retried.saturating_add(1);
        exchange(&mut self.sms)
    }

    /// The servos, in native state order.
    #[must_use]
    pub fn servos(&self) -> &[FeetechServo] {
        &self.servos
    }

    /// The serial link, for inspection.
    #[must_use]
    pub const fn port(&self) -> &P {
        self.sms.ph.port()
    }

    pub const fn port_mut(&mut self) -> &mut P {
        self.sms.ph.port_mut()
    }

    /// Open a demonstration session with cancellable, measured hold acquisition.
    ///
    /// # Errors
    /// As for [`Self::open`]. A cancelled session cannot acquire torque.
    pub fn open_attended(
        port: P,
        servos: Vec<FeetechServo>,
        cancelled: Arc<AtomicBool>,
    ) -> Result<Self, FeetechChainError> {
        let mut chain = Self::open(port, servos)?;
        chain.attendance = Some(Attendance {
            cancelled,
            attempted: vec![false; chain.servos.len()],
        });
        chain.check_session()?;
        Ok(chain)
    }

    /// Before servo `bus_id` is readied or enabled: a Stop ends the enable here.
    fn check_stop(&self, bus_id: u16) -> Result<(), FeetechChainError> {
        if self.stop.load(Ordering::Acquire) {
            return Err(FeetechChainError::Stopped(bus_id));
        }
        Ok(())
    }

    fn check_session(&self) -> Result<(), FeetechChainError> {
        if self
            .attendance
            .as_ref()
            .is_some_and(|a| a.cancelled.load(Ordering::Acquire))
        {
            return Err(FeetechChainError::Cancelled);
        }
        Ok(())
    }

    fn require_disabled(&mut self) -> Result<(), FeetechChainError> {
        for servo in &self.servos {
            let bus_id = servo.axis.binding.bus_id;
            let (torque, result, error) = self
                .sms
                .ph
                .read1_byte_tx_rx(servo.scs_id(), SMS_STS_TORQUE_ENABLE);
            expect(bus_id, (result, error))?;
            if torque != 0 {
                return Err(FeetechChainError::AlreadyEnabled { bus_id, torque });
            }
        }
        Ok(())
    }

    fn may_release(&self, index: usize) -> bool {
        self.attendance.as_ref().is_none_or(|a| a.attempted[index])
    }

    /// A stop: every servo `hold` marks keeps torque at its present position as its goal;
    /// every other is disabled as `disable_torque` does (`feetech.py:291-294`): per servo,
    /// `Torque_Enable` 0, then `Lock` 0 (`sms_sts.unLockEprom`), each acknowledged, on every
    /// servo whatever an earlier one answered, then each `Torque_Enable` read back; a servo is
    /// proven released only when it reads 0.
    #[allow(clippy::too_many_lines)] // Holding and releasing each servo share the stop proof.
    fn settle(&mut self, hold: &[bool]) -> StopReport {
        fn note(bus_id: u16, error: u8, faults: &mut Vec<(u16, u8)>) {
            if error != 0 && !faults.contains(&(bus_id, error)) {
                faults.push((bus_id, error));
            }
        }
        self.torque_state = TorqueState::Disabled;
        self.stop_pending = true;
        let ids: Vec<(usize, u16, u8)> = self
            .servos
            .iter()
            .enumerate()
            .map(|(index, servo)| (index, servo.axis.binding.bus_id, servo.scs_id()))
            .collect();
        let mut report = StopReport::default();
        // A held servo's goal is its present position: torque stays on and nothing moves. One
        // that answers with an error flag (overload, overheat) or not at all is released below
        // instead: a faulting motor is never left holding.
        let mut keeps = vec![false; ids.len()];
        for (index, bus_id, scs_id) in &ids {
            if !self.may_release(*index) || !hold.get(*index).copied().unwrap_or(false) {
                continue;
            }
            #[cfg(feature = "gripper-diagnostics")]
            if self.grasp_hold.get(*index).is_some() {
                let (status, result, error) = self
                    .sms
                    .ph
                    .read1_byte_tx_rx(*scs_id, crate::grasp::HARDWARE_STATUS);
                if result != CommResult::Success || error != 0 || status != 0 {
                    if result == CommResult::Success {
                        note(*bus_id, error | status, &mut report.faults);
                    }
                    continue;
                }
            }
            let (present, result, error) = self
                .sms
                .ph
                .read2_byte_tx_rx(*scs_id, SMS_STS_PRESENT_POSITION_L);
            if result != CommResult::Success || error != 0 {
                note(*bus_id, error, &mut report.faults);
                continue;
            }
            // A servo already holding keeps the goal it was given when it first stopped: never
            // re-targeted at where it sagged to (the refute of 2026-11-03).
            if self.holding[*index] {
                keeps[*index] = true;
                report.held.push(Motor::of(&self.servos[*index].axis));
                continue;
            }
            match self
                .sms
                .ph
                .write2_byte_tx_rx(*scs_id, SMS_STS_GOAL_POSITION_L, present)
            {
                (CommResult::Success, 0) => {
                    keeps[*index] = true;
                    report.held.push(Motor::of(&self.servos[*index].axis));
                }
                (CommResult::Success, error) => note(*bus_id, error, &mut report.faults),
                _ => {}
            }
        }
        for (index, bus_id, scs_id) in &ids {
            if keeps[*index] || !self.may_release(*index) {
                continue;
            }
            let torque_off = self
                .sms
                .ph
                .write1_byte_tx_rx(*scs_id, SMS_STS_TORQUE_ENABLE, 0);
            let unlocked = self.sms.un_lock_eprom(*scs_id);
            let mut answered = true;
            for (result, error) in [torque_off, unlocked] {
                if result == CommResult::Success {
                    note(*bus_id, error, &mut report.faults);
                } else {
                    answered = false;
                }
            }
            if !answered {
                report.unproven.push(*bus_id);
            }
        }
        for (index, bus_id, scs_id) in ids {
            if keeps[index] {
                continue;
            }
            let (value, result, error) =
                self.sms.ph.read1_byte_tx_rx(scs_id, SMS_STS_TORQUE_ENABLE);
            let proven = result == CommResult::Success && value == 0;
            if result == CommResult::Success {
                note(bus_id, error, &mut report.faults);
            }
            if proven && let Some(a) = &mut self.attendance {
                a.attempted[index] = false;
            }
            if !proven && !report.unproven.contains(&bus_id) {
                report.unproven.push(bus_id);
            }
            #[cfg(feature = "gripper-diagnostics")]
            if proven
                && self.attendance.is_none()
                && error == 0
                && let Some(finger) = self.grasp_hold.get(index)
                && finger.needs_cap_restore()
                && let Err(error) = self.write_grasp_cap(index, finger.baseline_cap)
            {
                if let FeetechChainError::ServoError { error, .. } = error {
                    note(bus_id, error, &mut report.faults);
                }
                if !report.unproven.contains(&bus_id) {
                    report.unproven.push(bus_id);
                }
            }
        }
        self.holding.copy_from_slice(&keeps);
        #[cfg(feature = "gripper-diagnostics")]
        for finger in &mut self.grasp_hold {
            finger.reset();
        }
        self.stop_pending = !report.is_proven();
        for fault in &report.faults {
            if !self.faults.contains(fault) {
                self.faults.push(*fault);
            }
        }
        self.observed = fresh_positions(&self.present_positions()).map(Axes::from);
        self.command_readings = None;
        #[cfg(feature = "gripper-diagnostics")]
        if let Some(grasp) = &mut self.grasp {
            grasp.flush();
        }
        report
    }

    /// `FeetechMotorsBus.enable_torque`: `Torque_Enable` 1, then `Lock` 1, on every servo.
    fn enable_torque(
        &mut self,
        joints: &[f64],
        goals: &mut [u16],
    ) -> Result<(), FeetechChainError> {
        if let Some(a) = &self.attendance {
            if a.attempted.contains(&true) {
                return Err(FeetechChainError::StopPending);
            }
            self.require_disabled()?;
        }
        // Hold every servo where it is first, so enabling never drives toward a stale goal; a
        // servo resting outside its limits is given the nearest one, which the firmware would
        // drive it to anyway, and only at an approach limit this enable just confirmed.
        self.held_inside.clear();
        let ids: Vec<(u16, u8, MotorCalibration)> = self
            .servos
            .iter()
            .map(|servo| (servo.axis.binding.bus_id, servo.scs_id(), servo.calibration))
            .collect();
        for (index, (bus_id, scs_id, calibration)) in ids.into_iter().enumerate() {
            self.check_stop(bus_id)?;
            let register = self.read2(bus_id, scs_id, SMS_STS_PRESENT_POSITION_L)?;
            let present =
                ProtocolPacketHandler::<()>::scs_tohost(register, PRESENT_POSITION_SIGN_BIT);
            let (range_min, range_max) = (calibration.range_min, calibration.range_max);
            let inside = (i32::from(range_min)..=i32::from(range_max)).contains(&present);
            if self.attendance.is_some() {
                // Never pull an attended arm in from outside its calibration. Reuse
                // the exact tick to avoid drift from the normalized float round trip.
                if !inside
                    || self.servos[index].joint_from_raw(present).to_bits()
                        != joints[index].to_bits()
                {
                    return Err(FeetechChainError::FirstHold(bus_id));
                }
                goals[index] = register;
            }
            // Where the servo rests decides which approach it must hold before anything else is
            // written to it: resting outside its limits, its slower pull-in registers, so its
            // declared (faster) approach is never written while it is outside, even on a
            // re-enable with its torque still on (a SYNC READ another servo missed marks the
            // chain disabled without turning any torque off). Then prove that approach: a servo
            // that power-cycled has lost it, and one an earlier enable was pulling in may still
            // hold the slower registers.
            let reduction = self.servos[index].axis.binding.reduction;
            self.pulling_in[index] = !inside
                && self
                    .approach_registers(index)?
                    .is_some_and(|declared| pull_in_registers(declared, reduction).is_some());
            self.hold_approach(index, false)?;
            let goal = if inside {
                register
            } else if self.approach_limited[index] {
                // The pull-in is the one move no governor bounds: it runs at the pull-in
                // registers proven above, before torque comes on, until a command finds it
                // inside. Inside `range_min..=range_max`, both below 4096: positive, so its
                // sign-magnitude encoding is itself.
                let goal = if present < i32::from(range_min) {
                    range_min
                } else {
                    range_max
                };
                self.held_inside.push(HeldInside {
                    bus_id,
                    present,
                    goal,
                });
                goal
            } else {
                return Err(FeetechChainError::RestsOutside {
                    bus_id,
                    present,
                    range_min,
                    range_max,
                });
            };
            let answer = self.retried_once(
                |sms| {
                    sms.ph
                        .write2_byte_tx_rx(scs_id, SMS_STS_GOAL_POSITION_L, goal)
                },
                |answer| answer.0,
            );
            expect(bus_id, answer)?;
        }
        let ids: Vec<(u16, u8)> = self
            .servos
            .iter()
            .map(|servo| (servo.axis.binding.bus_id, servo.scs_id()))
            .collect();
        #[cfg(feature = "gripper-diagnostics")]
        for (index, &(bus_id, id)) in ids.iter().take(self.grasp_hold.len()).enumerate() {
            // The old closing goal has been replaced with the measured rest goal.
            let cap = self.grasp_hold[index].reenable();
            if self.read2(bus_id, id, RUNTIME_CAP)? != cap {
                self.write_grasp_cap(index, cap)?;
            }
            self.grasp_hold[index].expected_cap = cap;
            self.grasp_hold[index].cap_write_unconfirmed = false;
        }
        for (index, (bus_id, scs_id)) in ids.into_iter().enumerate() {
            self.check_session()?;
            self.check_stop(bus_id)?;
            let enabled = if let Some(a) = &mut self.attendance {
                // A lost acknowledgement can still mean torque came on. Never
                // retry the enable across cancellation, and release it on stop.
                a.attempted[index] = true;
                self.sms
                    .ph
                    .write1_byte_tx_rx(scs_id, SMS_STS_TORQUE_ENABLE, 1)
            } else {
                self.retried_once(
                    |sms| sms.ph.write1_byte_tx_rx(scs_id, SMS_STS_TORQUE_ENABLE, 1),
                    |answer| answer.0,
                )
            };
            expect(bus_id, enabled)?;
            let locked = self.retried_once(|sms| sms.lock_eprom(scs_id), |answer| answer.0);
            expect(bus_id, locked)?;
        }
        Ok(())
    }
}

impl<P: SerialPort> ActuatorChain for FeetechChain<P> {
    type Error = FeetechChainError;
    /// The SYNC WRITE that carries a command has no answer, so a command's feedback is empty
    /// (its observed joints are the SYNC READ that follows it); a hold read answers per servo.
    type Feedback = ServoAnswer;

    /// Exchanges on the way to enabling (a register write and its acknowledgement, or a
    /// register read) answered corrupt or not at all and tried once more.
    fn retried(&self) -> u64 {
        self.retried
    }

    fn axes(&self) -> &[BoundAxis] {
        &self.axes
    }

    fn commandable(&self) -> &[CommandRange] {
        &self.commandable
    }

    fn command(&mut self, joints: &[f64]) -> Result<Receipt<ServoAnswer>, FeetechChainError> {
        self.check_session()?;
        if self.stop_pending {
            return Err(FeetechChainError::StopPending);
        }
        if !self.faults.is_empty() {
            return Err(FeetechChainError::FaultedAtStop {
                faults: self.faults.clone(),
            });
        }
        if joints.len() != self.servos.len() {
            return Err(TargetError::Width {
                expected: self.servos.len(),
                actual: joints.len(),
            }
            .into());
        }
        check_reach(
            &self.axes,
            &self.commandable,
            self.observed.as_deref(),
            joints,
        )?;
        // A target outside the range, toward it from where the servo is, goes to the servo as
        // its nearest in-range goal, which the firmware would clamp it to anyway, only where the
        // servo approaches any goal at its confirmed limit.
        let mut goals = self
            .servos
            .iter()
            .zip(joints)
            .zip(&self.commandable)
            .enumerate()
            .map(|(index, ((servo, joint), range))| {
                let limited = self.approach_limited.get(index).copied().unwrap_or(false);
                let goal = if limited {
                    joint.clamp(range.lower, range.upper)
                } else {
                    *joint
                };
                servo.goal_position(goal)
            })
            .collect::<Result<Axes<u16>, _>>()?;
        // From here the servos may move: what open or the last stop read no longer holds.
        if self.torque_state == TorqueState::Released {
            self.torque_state = TorqueState::Disabled;
        }
        self.observed = None;
        self.command_readings = None;
        if self.torque_state != TorqueState::Position {
            self.enable_torque(joints, &mut goals)?;
            self.torque_state = TorqueState::Position;
        }
        #[cfg(feature = "gripper-diagnostics")]
        let goals = {
            let mut goals = goals;
            let now = Instant::now();
            for (index, finger) in (0..self.grasp_hold.len()).zip(goals.iter_mut()) {
                let requested =
                    ProtocolPacketHandler::<()>::scs_tohost(*finger, GOAL_POSITION_SIGN_BIT);
                let (goal, cap) = self.grasp_hold[index].plan(requested, now);
                if let Some(cap) = cap
                    && let Err(error) = self.write_grasp_cap(index, cap)
                {
                    self.torque_state = TorqueState::Disabled;
                    return Err(error);
                }
                *finger = u16::try_from(ProtocolPacketHandler::<()>::scs_toscs(
                    goal,
                    GOAL_POSITION_SIGN_BIT,
                ))
                .map_err(|_| {
                    FeetechChainError::Unencodable(self.servos[index].axis.binding.bus_id)
                })?;
            }
            goals
        };
        self.writer.clear_param();
        for (servo, goal) in self.servos.iter().zip(goals) {
            if !self.writer.add_param(
                servo.scs_id(),
                &[self.sms.ph.scs_lobyte(goal), self.sms.ph.scs_hibyte(goal)],
            ) {
                return Err(FeetechChainError::GroupParam(servo.axis.binding.bus_id));
            }
        }
        // Driven now: no servo is held where a stop left it.
        self.holding.fill(false);
        self.check_session()?;
        match self.writer.tx_packet(&mut self.sms.ph) {
            CommResult::Success => {
                let observed = self.sync_read_positions(true)?;
                self.observed = observed
                    .iter()
                    .all(|joint| joint.is_finite())
                    .then_some(observed);
                Ok(Receipt {
                    evidence: Evidence::DispatchAttempted,
                    observed,
                    feedback: sx_embodiment_drivers::Axes::new(),
                })
            }
            result => {
                // Whatever the servos hold now, the next command proves it again.
                self.torque_state = TorqueState::Disabled;
                Err(FeetechChainError::SyncWrite(result))
            }
        }
    }

    fn validate_compliant(
        &self,
        joints: &[f64],
        feedforward: &[Feedforward],
        compliant: &[Option<CompliantCommand>],
    ) -> Result<(), CompliantError<Self::Error>> {
        check_compliant(self.axes.len(), joints, feedforward, compliant)?;
        check_reach(
            &self.axes,
            &self.commandable,
            self.observed.as_deref(),
            joints,
        )
        .map_err(|error| CompliantError::Driver(error.into()))?;
        if compliant.iter().any(Option::is_some) {
            // Release only an entire gripper bus. A mixed arm/gripper bus or a
            // partially selected gripper cannot silently lose position support.
            if let Some(axis) = self.axes.iter().zip(compliant).position(|(axis, command)| {
                !axis.gripper || *command != Some(CompliantCommand::Released)
            }) {
                return Err(CompliantError::Unsupported { axis });
            }
        }
        if self.stop_pending {
            return Err(CompliantError::Driver(FeetechChainError::StopPending));
        }
        if !self.faults.is_empty() {
            return Err(CompliantError::Driver(FeetechChainError::FaultedAtStop {
                faults: self.faults.clone(),
            }));
        }
        Ok(())
    }

    fn command_compliant(
        &mut self,
        joints: &[f64],
        feedforward: &[Feedforward],
        compliant: &[Option<CompliantCommand>],
    ) -> Result<Receipt<Self::Feedback>, CompliantError<Self::Error>> {
        self.validate_compliant(joints, feedforward, compliant)?;
        if compliant.iter().all(Option::is_none) {
            return self.command(joints).map_err(CompliantError::Driver);
        }
        if self.torque_state != TorqueState::Released {
            let report = self.stop();
            if !report.is_proven() {
                return Err(CompliantError::Driver(FeetechChainError::StopPending));
            }
            if !self.faults.is_empty() {
                return Err(CompliantError::Driver(FeetechChainError::FaultedAtStop {
                    faults: self.faults.clone(),
                }));
            }
            self.torque_state = TorqueState::Released;
        }
        // The same batch reads torque-enable and position: torque must still be
        // off. No goals, enables, or approach-register writes happen while released.
        let observed = self
            .sync_read_positions(false)
            .map_err(CompliantError::Driver)?;
        self.observed = observed
            .iter()
            .all(|joint| joint.is_finite())
            .then_some(observed);
        Ok(Receipt {
            // The common enabled-command evidence does not describe a released
            // servo; fresh per-axis readings carry its position/torque-off proof.
            evidence: Evidence::DispatchAttempted,
            observed,
            feedback: Axes::new(),
        })
    }

    fn heed_stop(&mut self, stop: Arc<AtomicBool>) {
        self.stop = stop;
    }

    fn stop(&mut self) -> StopReport {
        let none = vec![false; self.servos.len()];
        self.settle(&none)
    }

    /// The stop above for every servo `rests` releases; each it holds that had torque on is
    /// given its own `Present_Position` as its goal, torque left on, and named held once the
    /// write is acknowledged with no error. A position servo holds itself against gravity:
    /// there is no watchdog to feed, so [`ActuatorChain::keep_holding`] only reads.
    fn stop_holding(&mut self, rests: &[sx_embodiment_drivers::Rest]) -> StopReport {
        let hold: Vec<bool> = (0..self.servos.len())
            .map(|index| {
                (self.torque_state == TorqueState::Position || self.holding[index])
                    && rests.get(index).is_some_and(|rest| rest.holds())
            })
            .collect();
        self.settle(&hold)
    }

    /// Every servo's hold read ([`present_answer`]): one `READ` of 56..=63 per servo, as many
    /// exchanges as a position read, six more bytes in each answer. Nothing is written: a held
    /// servo holds its goal on its own. Each answer is the servo's measured velocity, drive
    /// share (from `Present_Load`) and temperature, or nothing for one that did not answer.
    fn keep_holding(&mut self) -> Result<Receipt<ServoAnswer>, FeetechChainError> {
        let mut readings: Axes<AxisReading> = Axes::new();
        let mut feedback: Axes<ServoAnswer> = Axes::new();
        for (servo, held) in self.servos.iter().zip(&self.holding) {
            let (reading, answer) = present_answer(&mut self.sms.ph, servo, *held);
            readings.push(reading);
            feedback.push(answer);
        }
        let observed: Axes<f64> = readings
            .iter()
            .map(|reading| reading.position().unwrap_or(f64::NAN))
            .collect();
        self.command_readings = Some(readings);
        Ok(Receipt {
            evidence: Evidence::DispatchAttempted,
            observed,
            feedback,
        })
    }

    /// Every servo's `Present_Position`, freshly read; see `present_positions`.
    fn read_positions(&mut self) -> sx_embodiment_drivers::Axes<AxisReading> {
        self.present_positions()
    }

    fn command_readings(&self) -> Option<Axes<AxisReading>> {
        self.command_readings
    }

    /// Where every servo was read at open, after the last stop, or by the last command's SYNC
    /// READ, when every servo answered.
    fn last_observed(&self) -> Option<Axes<f64>> {
        self.observed
    }

    /// The stop's serial time budget, including the opted-in gripper status check and,
    /// when the cap has changed, its restore and readback after torque-off.
    fn stop_budget(&self) -> Duration {
        let servos = u32::try_from(self.servos.len()).unwrap_or(u32::MAX);
        let exchanges = STOP_EXCHANGES_PER_SERVO.saturating_mul(servos);
        #[cfg(feature = "gripper-diagnostics")]
        let exchanges =
            exchanges.saturating_add(3 * u32::try_from(self.grasp_hold.len()).unwrap_or(2));
        self.sms.ph.port().timeout().saturating_mul(exchanges)
    }

    /// Release the latched stop faults, letting motion resume. Whoever calls this has decided
    /// the servos that reported them are fit to move.
    fn clear_faults(&mut self) {
        self.faults.clear();
    }

    /// Each servo no faster or harder than its own registers move its joint: its approach's
    /// `Goal_Speed` and `Acceleration` where it declares one, else its rated motion at the
    /// shaft (the binding's speed and acceleration times its reduction), each in the joint's
    /// units through the servo's calibrated map ([`FeetechServo::joint_per_shaft_radian`]).
    /// For a Degrees servo that is the rated motion again; for a percent servo (a gripper
    /// finger) whose calibrated span is wider than its declared range it is slower, and the
    /// governor ramping it at the rated speed instead tripped its tracking stop (act-sim,
    /// 2026-10-30: "sent 0.153 but observed at 0.533").
    fn tracking_ceilings(&self) -> Vec<(usize, sx_embodiment_drivers::TrackingCeiling)> {
        self.servos
            .iter()
            .enumerate()
            .filter_map(|(index, servo)| {
                let joint_per_shaft = servo.joint_per_shaft_radian()?;
                let reduction = servo.axis.binding.reduction;
                let (speed, acceleration) = match self.approach_registers(index).ok().flatten() {
                    Some((speed, acceleration)) => (
                        f64::from(speed) * SPEED_STEP_RAD_PER_S,
                        f64::from(acceleration) * ACCELERATION_STEP_RAD_PER_S2,
                    ),
                    None => (
                        servo.axis.motion.speed * reduction,
                        servo.axis.motion.acceleration * reduction,
                    ),
                };
                Some((
                    index,
                    sx_embodiment_drivers::TrackingCeiling::of_shaft(
                        speed,
                        acceleration,
                        joint_per_shaft,
                    ),
                ))
            })
            .collect()
    }
}

#[cfg(all(test, feature = "gripper-diagnostics"))]
mod hold_tests {
    use super::*;
    use crate::{sim::SimBus, static_upper_body::RIGHT_GRIPPER};
    use sx_embodiment_drivers::BodyBindings;

    fn trial_gripper() -> (SimBus, FeetechChain<SimBus>, [f64; 2]) {
        let calibration = MotorCalibration {
            drive_mode: false,
            homing_offset: 0,
            range_min: 1000,
            range_max: 2500,
        };
        let bus = SimBus::sts3215(&[(1, calibration), (2, calibration)]);
        for registers in bus.state().servos.values_mut() {
            registers[48..50].copy_from_slice(&500_u16.to_le_bytes());
        }
        let axes = RIGHT_GRIPPER
            .axes(BodyBindings::parse(RIGHT_GRIPPER.bindings).unwrap())
            .unwrap();
        let axes = axes
            .into_iter()
            .map(|axis| axis.calibrated(0.0, 1).unwrap())
            .collect();
        let servos = RIGHT_GRIPPER.servos(axes, &[calibration; 2]).unwrap();
        let wanted = [
            servos[0].joint_from_raw(1750),
            servos[1].joint_from_raw(1900),
        ];
        let mut chain = FeetechChain::open(bus.clone(), servos).unwrap();
        chain.configure_grasp_hold(180).unwrap();
        chain.command(&wanted).unwrap();
        (bus, chain, wanted)
    }

    #[test]
    fn an_unconfirmed_contact_cap_refuses_the_next_goal() {
        let (bus, mut chain, wanted) = trial_gripper();
        let start = Instant::now()
            .checked_sub(Duration::from_millis(100))
            .unwrap();
        for step in 0..=10 {
            chain.grasp_hold[1].observe(Some(GraspSample {
                at: start + Duration::from_millis(step * 10),
                position: 1750,
                goal: 1900,
                load: 380,
            }));
        }
        bus.state().ignored.insert((2, RUNTIME_CAP));
        let error = chain.command(&wanted).unwrap_err();
        assert!(matches!(
            error,
            FeetechChainError::GraspCapUnconfirmed {
                bus_id: 2,
                expected: 180,
                actual: Some(500)
            }
        ));
        assert_eq!(bus.state().goal(2), 1900);
        bus.state().ignored.remove(&(2, RUNTIME_CAP));
        assert!(chain.stop().is_proven());
        assert_eq!(bus.state().torque(2), 0);
    }

    #[test]
    fn stop_releases_a_hardware_fault_and_restores_only_the_released_cap() {
        let (bus, mut chain, _) = trial_gripper();
        chain.write_grasp_cap(0, 180).unwrap();
        chain.write_grasp_cap(1, 180).unwrap();
        bus.state().servos.get_mut(&2).unwrap()[usize::from(crate::grasp::HARDWARE_STATUS)] = 32;
        let stop = chain.settle(&[true, true]);
        assert!(stop.is_proven());
        assert_eq!(stop.faults, [(2, 32)]);
        let state = bus.state();
        assert_eq!(state.torque(1), 1);
        assert_eq!(state.torque(2), 0);
        assert_eq!(state.servos[&1][48..50], 180_u16.to_le_bytes());
        assert_eq!(state.servos[&2][48..50], 500_u16.to_le_bytes());
        let torque_off = state
            .written
            .iter()
            .rposition(|packet| packet.get(2) == Some(&2) && packet.get(4..7) == Some(&[3, 40, 0]))
            .unwrap();
        let restored = state
            .written
            .iter()
            .rposition(|packet| {
                packet.get(2) == Some(&2) && packet.get(4..8) == Some(&[3, 48, 244, 1])
            })
            .unwrap();
        assert!(torque_off < restored);
        drop(state);
        assert!(chain.stop().is_proven());
        assert_eq!(bus.state().servos[&1][48..50], 500_u16.to_le_bytes());
    }

    #[test]
    fn an_unexpected_runtime_cap_is_restored_after_torque_off() {
        let (bus, mut chain, wanted) = trial_gripper();
        bus.state().servos.get_mut(&2).unwrap()[48..50].copy_from_slice(&160_u16.to_le_bytes());
        assert!(matches!(
            chain.command(&wanted),
            Err(FeetechChainError::GraspCapUnconfirmed {
                bus_id: 2,
                expected: 500,
                actual: Some(160),
            })
        ));
        assert!(chain.stop().is_proven());
        assert_eq!(bus.state().torque(2), 0);
        assert_eq!(bus.state().servos[&2][48..50], 500_u16.to_le_bytes());
    }

    #[test]
    fn teaching_release_restores_contact_effort_and_keeps_later_ticks_read_only() {
        let (bus, mut chain, wanted) = trial_gripper();
        chain.write_grasp_cap(1, 180).unwrap();
        let released = [Some(CompliantCommand::Released); 2];
        let feedforward = [Feedforward::default(); 2];
        chain
            .command_compliant(&wanted, &feedforward, &released)
            .unwrap();
        {
            let state = bus.state();
            assert_eq!(state.torque(2), 0);
            assert_eq!(state.servos[&2][48..50], 500_u16.to_le_bytes());
        }
        bus.rest_at(2, 1710);
        // A torque-off sample still answers when the servo's RAM cap has changed.
        bus.state().servos.get_mut(&2).unwrap()[48..50].copy_from_slice(&160_u16.to_le_bytes());
        let before = bus.state().written.len();
        chain
            .command_compliant(&wanted, &feedforward, &released)
            .unwrap();
        assert!(
            chain
                .command_readings()
                .unwrap()
                .iter()
                .all(AxisReading::is_fresh)
        );
        assert!(
            bus.state().written[before..]
                .iter()
                .all(|packet| packet[4] == 0x82)
        );
        let manual_pose = chain.last_observed().unwrap();
        chain.command(&manual_pose).unwrap();
        let state = bus.state();
        assert_eq!(state.torque(2), 1);
        assert_eq!(state.servos[&2][48..50], 500_u16.to_le_bytes());
    }
}

impl ChainError for FeetechChainError {
    fn failure(&self) -> ChainFailure {
        match self {
            Self::Body(_)
            | Self::Target(_)
            | Self::Unencodable(_)
            | Self::CalibrationCount { .. }
            | Self::ApproachLimit(_)
            | Self::GroupParam(_)
            | Self::RangeMismatch { .. }
            | Self::FirstHold(_)
            | Self::AlreadyEnabled { .. }
            | Self::RestsOutside { .. }
            | Self::Ports(_)
            | Self::StopPending
            | Self::FaultedAtStop { .. } => ChainFailure::Refused,
            Self::Comm {
                result: CommResult::RxTimeout,
                ..
            } => ChainFailure::Timeout,
            Self::Comm {
                result: CommResult::TxFail | CommResult::RxFail,
                ..
            }
            | Self::SyncWrite(CommResult::TxFail) => ChainFailure::Unavailable,
            _ => ChainFailure::Fault,
        }
    }

    /// A servo's error byte: on an answer, or at a stop.
    fn motor_faults(&self) -> Vec<(u16, u8)> {
        match self {
            Self::ServoError { bus_id, error } => vec![(*bus_id, *error)],
            Self::FaultedAtStop { faults } => faults.clone(),
            _ => Vec::new(),
        }
    }
}
