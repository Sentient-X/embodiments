//! A chain of bound Damiao motors as one `ActuatorChain`, driven through [`crate::dm_can`].
//!
//! Every frame is one `DM_CAN.py` sends; the order they are sent in is this chain's. Each
//! motor gets the vendor demo's bring-up (`DM_Motor_Test.py:14-26`, same commit:
//! `switchControlMode`, then `read_motor_param` of `PMAX`, `VMAX` and `TMAX`, which the demo
//! prints), then a disable. Two deviations from the demo: it switches to `POS_VEL` where the
//! chain switches to `MIT`, and it refuses nothing where the chain refuses a register value
//! (below). Command arms each motor's watchdog and `enable`s it when the chain is disabled,
//! then sends one `controlMIT` per motor holding its target. `ActuatorChain::command` sends zero
//! velocity and feed-forward torque; `DamiaoChain::command_with` sends each axis' planned
//! velocity and model torque, mapped to the motor through its sign and reduction, bounded per
//! axis (each part off until bounded) and clamped to the motor's own `VMAX` and `TMAX`. Stop
//! `disable`s every motor.
//!
//! **Phases, not one motor at a time.** The vendor's calls bring one motor up at a time, each
//! frame followed by its own wait (0.05 s per register, 0.1 s per enable): fifteen motors took
//! over 4 s to open and 2.25 s to enable, and the first motor enabled sat silent for 1.4 s
//! while the other fourteen were, past the static upper body's 0.75 s `TIMEOUT`, so it latched
//! fault 0xD, communication lost, before its first command (2026-10-26, ZLG USBCANFD-200U, 14
//! motors). Here every multi-motor operation is a sequence of phases: one frame to every motor
//! back to back, then every answer awaited once against one deadline, the phase judged only
//! once all answered or the deadline passed. Open: disable all; switch all to MIT; read every
//! motor's `PMAX`, `VMAX` and `TMAX`; disable all and settle. The enable a command starts with:
//! write every `TIMEOUT`; read every one back; enable all; and the command's `controlMIT` for
//! all. Stop: disable all; ask the silent once more. A stop that holds
//! ([`ActuatorChain::stop_holding`]) disables only the joints its rests release and sends
//! each held motor one MIT frame at where it stopped, with zero velocity and its gravity
//! torque; [`ActuatorChain::keep_holding`] re-sends those frames, one phase a tick, so the
//! motors' `TIMEOUT` watchdog never drops a held arm while the caller keeps holding it. Each motor's own frames keep the vendor's
//! order; only the interleaving across motors and the waits differ. A frame the link refuses
//! for a full transmit queue (`WouldBlock`, as the ZLG adapter's bounded queue does) is sent
//! again once the bus drains, within the link's `frame_allowance`. Bring-up of the static upper
//! body's fifteen is now eight round trips instead of over a hundred, and no motor is ever
//! silent while enabled for longer than one phase.
//!
//! What this chain adds over the vendor's calls, and why:
//!
//! - It refuses before any frame: ids or gains the protocol cannot carry, a model or bus this
//!   crate is not qualified for, and a target outside where its axis may be commanded now
//!   (below). `DM_CAN.py` clamps silently.
//! - It reads each motor's `PMAX`, `VMAX` and `TMAX` registers at open and scales that motor's
//!   frames by them, refusing values no Damiao table carries for its model, since a wrong row
//!   rescales every position, velocity and torque on the wire. Damiao's own tables disagree on
//!   the DM4340's velocity range — 10 rad/s in `DM_CAN.py`, 8 rad/s in its C++ SDK
//!   (`C++例程/u2can/include/damiao.h`, same commit) — so either is accepted for that model, and
//!   [`DamiaoChain::limits`] records which the motor reported. The vendor's own answer to a
//!   motor on another table is `DM_CAN.py`'s `change_limit_param`, which rewrites the row every
//!   motor of that model shares; this crate rescales the one motor instead
//!   ([`crate::dm_can::MotorControl::change_limit_param`]).
//! - Every answer is awaited fresh: a register's cached value is forgotten before it is asked
//!   for, and feedback counts only when it arrived after the phase's frames were sent. Each is
//!   judged by the feedback's first-byte high nibble ([`MotorState`]). `DM_CAN.py` stores the
//!   nibble unread and answers a lost register read from its cache.
//! - **A late answer is data.** A command whose phase ends with a motor unanswered still
//!   succeeds when any motor answered: that axis is observed as `NaN` and read
//!   [`MissingReason::Stale`] in [`ActuatorChain::command_readings`], and its answer, when it
//!   lands, is decoded at the next phase's drain. The governor decides what a missing reading
//!   means (`sx_embodiment_drivers::governor`: a silent axis is held where it was last sent until it
//!   answers). Until
//!   2026-10-26 one late answer failed the whole command as `Silent(<id>)` and stopped the run;
//!   on the static upper body these came from the host parking the adapter's I/O thread
//!   (`sx_zlg_usbcanfd` now runs it under the time-constraint policy), not from the motors.
//! - A stop is proven motor by motor: an answer to the disable frames reporting disabled. Answers
//!   already on the link when the stop begins are drained first, so a late answer to an earlier
//!   command never counts as the disable's. A silent motor is asked once more with
//!   `refresh_motor_status`. Where firmware does not report its enable state
//!   ([`DamiaoAxis::reports_enable_state`]), a fault-free answer to the disable proves the stop
//!   only weakly, and the motor is named in [`StopReport::unobserved`]. After an unproven stop
//!   every command is refused until a stop is proven.
//! - **Communication timeout.** An axis that carries a `can_timeout` has it written to the
//!   motor's `TIMEOUT` register (0x09) right before every enable (a motor power-cycled since
//!   comes back with whatever its flash holds), in RAM and never saved to flash, then confirmed
//!   by the motor's echo and by reading the register back. No motor is enabled until every
//!   motor confirmed, and the first command follows the enable at once. Damiao's "DM-J4340-2EC
//!   User Manual V1.1" (2026-09-08; gitee `kit-miao/DM-J4340-2EC` at `c1d567db`, `说明书/`),
//!   "Register Map" (p. 20: `0x09 TIMEOUT`, uint32) and "Parameter Management" (p. 30: "Time
//!   base: 50 μs per count. Only effective when the motor is enabled."): an enabled motor that
//!   hears no command for that long leaves enable mode and reports fault 0xD, communication
//!   lost. "Write Parameters" (p. 18): a write "takes effect immediately" and is "lost upon
//!   power-off" unless saved. This crate never sends the save. A motor that tripped keeps
//!   reporting 0xD until it is power-cycled or sent Damiao's clear frame (`FF..FB`, p. 17),
//!   which `DM_CAN.py` does not carry: its stop stays unproven. Open's settle phase sends the
//!   clear frame ([`DamiaoChain::clear_fault`]) once to each motor answering 0xD while
//!   disabled, then asks again, and still refuses a motor whose fault persists. No other fault
//!   is cleared at open.
//! - **Range limits motion, not state.** Each axis is commanded within its commandable range
//!   widened to where its motor last answered ([`CommandRange::reaching`]): a joint resting
//!   outside can be held or moved toward the range, never further out, and the interval
//!   shrinks as it comes in. `sx_embodiment_drivers::Governor` steps within the same interval.
//!   Nothing is refused for where a joint rests.
//! - **One turn.** Damiao's joint motors report the output shaft's position from a single-turn
//!   absolute encoder (same manual, "Motor Features", p. 5), so after power-up a joint sitting
//!   more than half a turn from zero reads as its alias within one turn. Where an axis's motor
//!   range spans more than one turn, its commandable range is cut to the motor's single-turn
//!   window, -pi..pi in actuator coordinates, so this chain never drives a joint into where its
//!   position would read ambiguously after a power cycle. A joint that rests on an alias reads
//!   as resting there, outside or inside its range, and is commanded from that reading.

use std::io;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use sx_embodiment_drivers::can::{CanFrame, CanPort, LinkHealth};
use sx_embodiment_drivers::{
    ActuatorBus, ActuatorChain, ActuatorModel, Axes, AxisReading, BindingError, BodyError,
    BoundAxis, ChainError, ChainFailure, CommandRange, CompliantCommand, CompliantError, Evidence,
    Feedforward, FeedforwardLimit, MissingReason, Receipt, Rest, StopReport, TargetError,
    check_compliant, check_reach, validate_chain,
};
use thiserror::Error;

use crate::dm_can::{
    ControlType, DmCanError, DmMotorType, DmVariable, ENABLE_WAIT, MitResidual, Motor,
    MotorCommand, MotorControl, ParamValue, float_to_uint,
};

/// `ActuatorModel.DAMIAO_DM4310` in the registry.
pub const DAMIAO_DM4310: ActuatorModel = ActuatorModel::new("damiao_dm4310");
/// `ActuatorModel.DAMIAO_DM4340` in the registry.
pub const DAMIAO_DM4340: ActuatorModel = ActuatorModel::new("damiao_dm4340");
/// `ActuatorModel.DAMIAO_DM8009` in the registry.
pub const DAMIAO_DM8009: ActuatorModel = ActuatorModel::new("damiao_dm8009");
/// `ActuatorModel.DAMIAO_DM8009P` in the registry: the DM-J8009P-2EC, driven with the DM8009's
/// limit row (`[12.5, 45, 54]`).
pub const DAMIAO_DM8009P: ActuatorModel = ActuatorModel::new("damiao_dm8009p");
/// `ActuatorModel.DAMIAO_DM10010` in the registry: the DM-J10010-2EC, driven with `DM_CAN.py`'s
/// DM10010 limit row (`[12.5, 20, 200]`). Not yet driven on the bench; every body binding one
/// marks it provisional.
pub const DAMIAO_DM10010: ActuatorModel = ActuatorModel::new("damiao_dm10010");
/// `ActuatorBus.DAMIAO_CAN` in the registry.
pub const DAMIAO_CAN: ActuatorBus = ActuatorBus::new("damiao_can");

const KP_MAX: f64 = 500.0;
const KD_MAX: f64 = 5.0;
/// `0x7FF` addresses register requests; no motor may sit on it.
const MAX_MOTOR_ID: u16 = 0x7FE;
/// How long a phase off the tick path awaits feedback (to a disable, a clear or a stop's refresh) once its frames
/// are sent.
pub(crate) const FEEDBACK_WAIT: Duration = Duration::from_millis(20);
/// How many disable phases a stop sends before it reports the motors still unanswered.
const STOP_ATTEMPTS: usize = 3;
/// The longest a stop brakes a moving body before it disables the motors: each motor held at
/// where it was when the stop began, under its own gains, until every joint is nearly still.
/// A disabled motor has no torque, so disabling a joint at speed lets it coast on friction
/// alone (the refute of 2026-10-30: a shoulder stopped at 2.5 rad/s swung 2 rad limp in the
/// MIT simulation).
pub const BRAKE_TIME: Duration = Duration::from_millis(300);
/// How often the brake re-sends its hold and reads the motors: it sends
/// `BRAKE_TIME / BRAKE_PERIOD` phases at most, the waits between them adding up to less than
/// [`BRAKE_TIME`], all inside the stop's budget.
const BRAKE_PERIOD: Duration = Duration::from_millis(10);
/// A joint slower than this, rad/s at the joint, is still: the brake ends when every one is.
pub const BRAKE_STILL: f64 = 0.05;
/// One classic CAN data frame of 8 bytes on an 11-bit id at the Damiao bus's 1 Mbit/s, at
/// worst-case bit stuffing with its interframe space: 135 bits. The static upper body measured
/// about 245 µs per motor for a refresh and its answer (2026-10-26).
pub(crate) const FRAME_TIME: Duration = Duration::from_micros(135);
/// What the host adds to a tick's round trip beyond the bus's own time: USB turnaround and the
/// scheduler. Measured read-only on the static upper body (13 motors, ZLG USBCANFD-200U on
/// macOS at load 40–70, `sx-identify --part latency`, 2026-10-26): with nusb's event thread at
/// default priority the slowest answer came 27.5 ms after its phase began (p99 16.4 ms), and in
/// bursts later still; with it, the adapter's I/O thread and the tick under the time-constraint
/// policy, p99 3.7 ms and max 10.1 ms over 6000 phases, of which about 3.5 ms is the bus. 25 ms
/// leaves over twice the worst measured; an answer later still is a stale reading, not a
/// failure.
pub(crate) const HOST_MARGIN: Duration = Duration::from_millis(25);
/// How long a phase awaits register answers: `DM_CAN.py`'s one 0.05 s poll per register.
pub(crate) const REGISTER_WAIT: Duration = Duration::from_millis(50);
/// A range of exactly one turn, as the humanoid's shoulder pitches declare to the URDF's
/// rounding, is not cut: it aliases only at its two ends.
const TURN_SLACK: f64 = 1e-6;
/// The `TIMEOUT` register's time base: 50 µs per count.
const TIMEOUT_COUNT: Duration = Duration::from_micros(50);
/// The DM4340 velocity ranges Damiao publishes: `DM_CAN.py`'s row, then `damiao.h`'s; and 20,
/// which the static upper body's upper-arm yaw and elbow motors (0x1A, 0x1B, 0x11, 0x12) report
/// (read 2026-10-25). `VMAX` only scales the velocity field of MIT frames and feedback, and each
/// motor is scaled by the value it reports.
/// The feedback fault code for communication lost: the motor's own `TIMEOUT` watchdog tripped.
/// The one fault open clears by itself.
pub const COMMUNICATION_LOST: u8 = 0xD;
const DM4340_VMAX: [f64; 3] = [10.0, 8.0, 20.0];
/// `PMAX` values reported beside a model's table row: 12.57 (≈ 4π) on the static upper body's
/// right shoulder roll (0x10, read 2026-10-25). Positions are scaled by the value reported.
const EXTRA_PMAX: [f64; 1] = [12.57];

/// The `DM_CAN.py` limit row a qualified registry model is driven with.
#[must_use]
pub fn motor_type(model: ActuatorModel) -> Option<DmMotorType> {
    if model == DAMIAO_DM4310 {
        Some(DmMotorType::DM4310)
    } else if model == DAMIAO_DM4340 {
        Some(DmMotorType::DM4340)
    } else if model == DAMIAO_DM8009 || model == DAMIAO_DM8009P {
        Some(DmMotorType::DM8009)
    } else if model == DAMIAO_DM10010 {
        Some(DmMotorType::DM10010)
    } else {
        None
    }
}

/// The `VMAX` values a Damiao table carries for `model`.
fn accepted_vmax(model: DmMotorType) -> Vec<f64> {
    match model {
        DmMotorType::DM4340 => DM4340_VMAX.to_vec(),
        other => vec![other.limit_param()[1]],
    }
}

/// The farthest a motor may settle past the position last sent if commands stop mid-move, rad
/// at the joint. A Damiao motor holds its last MIT frame until its `TIMEOUT` (0.75 s on the
/// static upper body): with planned velocity `v` it settles `kd v / kp` past the position, so
/// the planned velocity sent is capped at `MAX_COAST kp / kd` (refute of 2026-10-30: uncapped,
/// the elbow coasted 0.58 rad and the left upper-arm yaw 0.79 rad at full speed).
///
/// It is each axis's coast bound by default ([`DamiaoAxis::coast`], Standard); a robot may open
/// with up to [`BRISK_COAST`].
pub const MAX_COAST: f64 = 0.1;

/// The largest coast bound an axis opens with ([`DamiaoAxis::coast`], a robot's Brisk motion),
/// rad at the joint: twice [`MAX_COAST`]. It doubles the planned velocity a frame carries, so the
/// elbows and arm yaws carry their whole planned velocity up to their top speed instead of the
/// motor's `kd` dragging them above half of it. The speed ceilings stay [`MAX_COAST`]'s
/// ([`ActuatorChain::tracking_ceilings`]), so the speeds and the tracking bound are Standard's.
/// The bound gives way as a joint falls behind its target, from the whole of it at `2 MAX_LAG -
/// MAX_COAST` of error to [`MAX_COAST`]'s at `2 MAX_LAG`, the governor's at-rest tracking bound,
/// so a blocked joint pushes `kp e + kd v_des` at most as hard as at Standard (refute of
/// 2026-11-16: without it the elbow's push before the trip rose from 11.6 to 14.6 N m; the
/// shoulder's is 17.9 N m with its `kd v_des`). In free motion the error stays under that (0.092
/// rad at most in five real sessions), so the whole bound is sent. What it gives up: a host
/// that stops commanding mid-move lets a DM4340 joint, whose clip bound before, run on up to 82
/// mm at the tool (upper-arm yaw; elbow 69 mm, forearm yaw 68 mm) against about 24 mm at
/// Standard, holding after 0.47-0.58 s: past the solve's 10 mm collision margin, so people stay
/// out of forearm reach. The shoulders, whose clip never bound, are unchanged. Acceleration,
/// rise time, the range-end allowance for gravity and the brake are unchanged.
pub const BRISK_COAST: f64 = 0.2;

/// The farthest the capped planned velocity may let a joint lag the position sent at its
/// speed ceiling, rad: half the governor's at-rest tracking bound, so the stop still has room
/// for the error gravity and friction leave. With [`MAX_COAST`] it sets each axis's speed
/// ceiling ([`ActuatorChain::tracking_ceilings`]): `(MAX_COAST + MAX_LAG) kp / kd`, above which
/// the MIT law's `kd (v_des - v)` lags the joint further than its tracking bound allows.
pub const MAX_LAG: f64 = 0.1;

/// One bound axis with what its Damiao motor needs beyond the registry's binding.
#[derive(Clone, Debug, PartialEq)]
pub struct DamiaoAxis {
    pub axis: BoundAxis,
    /// The id the motor answers on (`MasterID`).
    pub master_id: u16,
    /// MIT position gain (0..=500) and damping (0..=5).
    pub kp: f64,
    pub kd: f64,
    /// The motor's own commandable range, radians, inside its model's `Q_MAX`.
    pub motor_lower: f64,
    pub motor_upper: f64,
    /// How long the enabled motor may hear no command before it disables itself, written to
    /// its `TIMEOUT` register at open; `None` leaves the register as the motor holds it.
    pub can_timeout: Option<Duration>,
    /// How far past its last position the joint may settle when commands stop mid-move, rad at
    /// the joint: the planned velocity a frame carries is capped at `coast kp / kd`, and above
    /// [`MAX_COAST`] that cap gives way to the joint's error ([`BRISK_COAST`]). The speed
    /// ceilings stay [`MAX_COAST`]'s. Above 0 and at most [`BRISK_COAST`];
    /// [`MAX_COAST`] unless the robot opens Brisk.
    pub coast: f64,
    /// Whether the motor's feedback state field reports enable and disable. Firmware on the
    /// static upper body's motors answers state 1 whether enabled or not (verified 2026-10-25:
    /// a wrist motor held at kp 5 and released on disable, LED green then red, while the field
    /// read 1 throughout). Where it does not, a fresh answer with no fault code is accepted for
    /// either state, and stop is proven by that answer to the disable.
    pub reports_enable_state: bool,
}

impl DamiaoAxis {
    /// Bind a freshly loaded B601 gripper axis to a turn selected from a measured
    /// physical aperture. A positive turn is subtracted from the nominal reading
    /// in metres per finger. The raw motor window and drive zero move together,
    /// preserving both the physical command range and the inverse position map.
    ///
    /// The caller supplies a turn for this power session from the original calibration.
    /// Applying this method does not verify how powered firmware interprets that turn.
    ///
    /// # Errors
    ///
    /// Refuses other axes, shifts beyond one revolution, travel that spans a turn,
    /// and a translated motor window outside the motor's supported position range.
    fn with_b601_jaw_encoder_turn(
        mut self,
        turns_subtracted: i8,
    ) -> Result<Self, DamiaoChainError> {
        self.axis.validate()?;
        validate(&self, &mut Vec::new())?;
        let id = self.axis.binding.bus_id;
        let revolution = std::f64::consts::TAU;
        let reduction = self.axis.binding.reduction;
        let travel = (self.axis.upper - self.axis.lower) * reduction;
        if !self.axis.is_b601_jaw()
            || self.axis.binding.model != DAMIAO_DM4310
            || self.axis.lower != 0.0
            || travel >= revolution
            || self.motor_upper - self.motor_lower >= revolution
            || !(-1..=1).contains(&turns_subtracted)
        {
            return Err(DamiaoChainError::JawEncoderTurn(id));
        }
        let direction = self.axis.direction;
        let shift = f64::from(turns_subtracted) * revolution;
        let wire_shift = shift * f64::from(self.axis.binding.sign) * f64::from(direction);
        let zero = self.axis.zero - shift / reduction;
        self.axis = self.axis.calibrated(zero, direction)?;
        self.motor_lower += wire_shift;
        self.motor_upper += wire_shift;
        validate(&self, &mut Vec::new())?;
        Ok(self)
    }

    /// Pick an in-range wire code when rounding a validated jaw target at a stop.
    /// Only an adjacent code is eligible. Never project a far-away command into travel.
    ///
    /// # Errors
    /// No usable code at this boundary or the axis is not a B601 jaw.
    fn guarded_jaw_code(&self, code: u16) -> Result<u16, DamiaoChainError> {
        let refused = || DamiaoChainError::JawCommandOutsideWindow(self.axis.binding.bus_id);
        if !self.axis.is_b601_jaw() {
            return Err(refused());
        }
        let pmax = motor_type(self.axis.binding.model)
            .ok_or_else(refused)?
            .limit_param()[0];
        let range = self.commandable();
        [Some(code), code.checked_sub(1), code.checked_add(1)]
            .into_iter()
            .flatten()
            .find(|&candidate| {
                let raw = crate::dm_can::uint_to_float(candidate, -pmax, pmax, 16);
                range.admits(self.axis.joint_from_actuator(f64::from(raw)))
            })
            .ok_or_else(refused)
    }

    /// The motor range this axis is driven within, radians: the configured range, cut to the
    /// motor's single-turn window when it spans more than one turn.
    #[must_use]
    pub fn motor_window(&self) -> (f64, f64) {
        let turn = std::f64::consts::TAU;
        if self.motor_upper - self.motor_lower > turn + TURN_SLACK {
            let half = std::f64::consts::PI;
            (self.motor_lower.max(-half), self.motor_upper.min(half))
        } else {
            (self.motor_lower, self.motor_upper)
        }
    }

    /// The joint range this axis is commanded within: the declared bounds intersected with the
    /// motor's window ([`DamiaoAxis::motor_window`]) mapped back through the binding.
    #[must_use]
    pub fn commandable(&self) -> CommandRange {
        let (motor_lower, motor_upper) = self.motor_window();
        let ends = [
            self.axis.joint_from_actuator(motor_lower),
            self.axis.joint_from_actuator(motor_upper),
        ];
        let mut lower = ends[0].min(ends[1]);
        let mut upper = ends[0].max(ends[1]);
        if self.axis.is_b601_jaw() {
            // Converting the shifted motor window back to metres can move an exact
            // jaw endpoint a few ULPs inward. Preserve the declared endpoint when
            // the difference is only numerical roundoff.
            const ENDPOINT_ROUNDOFF_M: f64 = 1e-12;
            if (lower - self.axis.lower).abs() <= ENDPOINT_ROUNDOFF_M {
                lower = self.axis.lower;
            }
            if (upper - self.axis.upper).abs() <= ENDPOINT_ROUNDOFF_M {
                upper = self.axis.upper;
            }
        }
        CommandRange {
            lower: self.axis.lower.max(lower),
            upper: self.axis.upper.min(upper),
        }
    }
}

/// The state a feedback frame's first-byte high nibble reports.
///
/// The codes are Damiao's: "DM-J4310-2EC V1.2 Geared Motor User Manual V1.4 2026-09-14" and
/// "DM-J4340P-2EC V1.1 Geared Motor User Manual V1.4 2026-09-14", chapter "CAN Communication",
/// subsection "Feedback Frames" (p. 14-15; gitee `kit-miao/DM-J4310-2EC` at `dc15860d`,
/// `kit-miao/DM-J4340P-2EC` at `0f93050a`, `说明书/`), and `status_name` in
/// `motorbridge/motorbridge` at `e8b3ac66f73a4a5a82e79c48a1707935ca4c8b96`,
/// `motor_vendors/damiao/src/protocol.rs:29-41`, the driver Seeed's controller runs: 0 disabled
/// (the power-on state), 1 enabled, 8 over-voltage, 9 under-voltage, 0xA over-current, 0xB MOSFET
/// over-temperature, 0xC motor coil over-temperature, 0xD communication lost, 0xE overload. The
/// Chinese editions of both manuals (subsection "反馈帧") also list 3 output-shaft calibration
/// error, 4 sensor output error and 5 motor encoder calibration error. Every code other than 0
/// and 1 is a [`MotorState::Fault`].
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum MotorState {
    Disabled,
    Enabled,
    Fault(u8),
    /// Never asked: commissioning put the motor out of service, so no frame addresses it.
    /// No feedback nibble carries it.
    Unavailable,
}

/// A motor no frame has addressed: what a feedback slot holds before its answer.
impl Default for MotorFeedback {
    fn default() -> Self {
        Self::unavailable(0)
    }
}

impl MotorFeedback {
    /// The place of a motor no frame addresses, its readings `NaN`.
    #[must_use]
    pub const fn unavailable(bus_id: u16) -> Self {
        Self {
            bus_id,
            state: MotorState::Unavailable,
            position: f32::NAN,
            velocity: f32::NAN,
            torque: f32::NAN,
            mos_celsius: 0,
            rotor_celsius: 0,
            drive_share: None,
        }
    }
}

impl MotorState {
    #[must_use]
    pub const fn from_err(err: u8) -> Self {
        match err {
            0 => Self::Disabled,
            1 => Self::Enabled,
            code => Self::Fault(code),
        }
    }
}

/// One motor's latest answer, in the motor's own units (rad, rad/s, N·m, °C).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotorFeedback {
    pub bus_id: u16,
    pub state: MotorState,
    pub position: f32,
    pub velocity: f32,
    pub torque: f32,
    pub mos_celsius: u8,
    pub rotor_celsius: u8,
    /// A serial servo's drive share ([`sx_embodiment_drivers::Reports::drive_share`]) when a
    /// body's answer carries one; `None` for a Damiao motor, which measures its torque.
    pub drive_share: Option<f32>,
}

/// A Damiao motor's MIT answer measures its velocity and torque and carries both temperatures,
/// as the registry declares for `damiao_can` (`command_answer`); a motor that was never asked
/// (out of service) reports neither, and a non-finite reading is no measurement.
impl sx_embodiment_drivers::Reports for MotorFeedback {
    fn motion(&self) -> Option<(f64, f64)> {
        (self.state != MotorState::Unavailable
            && self.velocity.is_finite()
            && self.torque.is_finite())
        .then_some((f64::from(self.velocity), f64::from(self.torque)))
    }

    fn temperature(&self) -> Option<(u16, sx_embodiment_drivers::MotorTemperature)> {
        (self.state != MotorState::Unavailable).then_some((
            self.bus_id,
            sx_embodiment_drivers::MotorTemperature {
                mos_celsius: self.mos_celsius,
                rotor_celsius: self.rotor_celsius,
            },
        ))
    }

    fn drive_share(&self) -> Option<f64> {
        self.drive_share
            .filter(|share| self.state != MotorState::Unavailable && share.is_finite())
            .map(f64::from)
    }
}

/// The limit row a motor reported at open, and its frames are scaled by.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotorLimits {
    pub bus_id: u16,
    pub p_max: f32,
    pub v_max: f32,
    pub t_max: f32,
}

#[derive(Debug, Error)]
pub enum DamiaoChainError {
    #[error("axis {axis} cannot be torque-released through compliant control")]
    ReleasedControl { axis: usize },
    #[error(transparent)]
    Binding(#[from] BindingError),
    #[error(transparent)]
    Body(#[from] BodyError),
    #[error(transparent)]
    Target(#[from] TargetError),
    #[error(
        "bus_id {0} is not on the damiao_can bus or binds a model this crate is not qualified for"
    )]
    Unqualified(u16),
    #[error("bus_id {0} or its master id is 0, 0x7FF or above, or shared with another motor")]
    Ids(u16),
    #[error("bus_id {0} has MIT gains outside kp 0..=500, kd 0..=5")]
    Gains(u16),
    #[error("bus_id {0} has a coast bound outside 0 < coast <= BRISK_COAST (0.2 rad)")]
    Coast(u16),
    #[error("bus_id {0} has a motor range that is not finite lower < upper inside its Q_MAX")]
    MotorRange(u16),
    #[error("bus_id {0} cannot use the requested B601 jaw encoder turn")]
    JawEncoderTurn(u16),
    #[error("bus_id {0} was commanded outside the commissioned jaw travel")]
    JawCommandOutsideWindow(u16),
    #[error("bus_id {0} did not confirm MIT control mode")]
    ModeNotConfirmed(u16),
    #[error(
        "{refused}; and the disable of bus_ids {unsent:?} could not be sent, so they may hold torque"
    )]
    DisableUnsent {
        refused: Box<DamiaoChainError>,
        unsent: Vec<u16>,
    },
    #[error(
        "bus_id {bus_id} reports {register:?} = {motor:?}, which no Damiao table carries for its model"
    )]
    LimitMismatch {
        bus_id: u16,
        register: DmVariable,
        motor: Option<ParamValue>,
    },
    #[error("bus_id {0} did not answer")]
    Silent(u16),
    /// An open on a bus where nothing acknowledges a frame and no motor answered anything:
    /// no powered node is on the bus (a CAN frame is acknowledged by any node that receives
    /// it), so its motors are powered off or their cable is out. Silence, not a fault.
    #[error(
        "nothing on {bus} acknowledges a frame, so its motors are powered off or their cable is out ({refused})"
    )]
    NothingAnswering {
        bus: String,
        refused: Box<DamiaoChainError>,
    },
    #[error("bus_id {bus_id} reports {state:?} where {expected:?} was required")]
    UnexpectedState {
        bus_id: u16,
        state: MotorState,
        expected: MotorState,
    },
    #[error("an earlier stop is unproven; motion is refused until a stop is proven")]
    StopPending,
    #[error("bus_id {bus_id} still reports fault {code:#x} after its fault was cleared")]
    FaultPersists { bus_id: u16, code: u8 },
    #[error("a fault is cleared only while the chain is disabled")]
    ClearWhileEnabled,
    #[error("bus_id {0} has a CAN timeout its TIMEOUT register cannot hold")]
    TimeoutRange(u16),
    #[error("bus_id {bus_id} did not confirm its TIMEOUT register at {counts} counts of 50 µs")]
    TimeoutNotConfirmed { bus_id: u16, counts: u32 },
    #[error("joint {joint} has a non-finite feed-forward velocity or torque")]
    Feedforward { joint: String },
    #[error("joint {joint} has a feed-forward bound that is not finite and non-negative")]
    FeedforwardLimit { joint: String },
    #[error("expected {expected} feed-forward entries, one per axis, got {found}")]
    FeedforwardLength { expected: usize, found: usize },
    #[error(transparent)]
    DmCan(#[from] DmCanError),
}

/// The newest acceptable answer must be as fresh as the existing compliant-control check.
const JAW_FEEDBACK_MAX_AGE: Duration = Duration::from_millis(50);

/// Fixed for the lifetime of one guarded chain; only reopening can clear a rejected turn.
struct JawTurnGuard {
    index: usize,
    id: u16,
    axis: BoundAxis,
    range: CommandRange,
    accepted: Option<Instant>,
    outside_window: bool,
    unexpected_state: Option<u8>,
    disabled_in_brake: bool,
}

impl JawTurnGuard {
    fn check<P: CanPort>(&mut self, control: &MotorControl<P>) -> Result<(), DmCanError> {
        let raw = f64::from(control.motor(self.id)?.get_position());
        let position = self.axis.joint_from_actuator(raw);
        // A wrong turn reads a whole turn away. Travel is shorter than a turn, so a reading
        // within the spare travel of either end, less 1 mm, cannot be one: it is the jaw
        // itself, snapped shut or pulled open past its travel by a hand (li-v17.48, operator
        // request). Only a reading that could be a wrong turn latches.
        let turn = std::f64::consts::TAU / self.axis.binding.reduction;
        let spare = (turn - (self.range.upper - self.range.lower) - 0.001).max(0.0);
        if !position.is_finite()
            || position < self.range.lower - spare
            || position > self.range.upper + spare
        {
            self.outside_window = true;
        }
        if self.outside_window {
            return Err(DmCanError::JawOutsideEncoderWindow(self.id));
        }
        if let Some(code) = self.unexpected_state {
            return Err(DmCanError::JawUnexpectedState {
                bus_id: self.id,
                code,
            });
        }
        Ok(())
    }

    fn fresh(&self) -> bool {
        self.accepted
            .is_some_and(|at| at.elapsed() <= JAW_FEEDBACK_MAX_AGE)
    }

    fn accepts_hold<P: CanPort>(&mut self, control: &MotorControl<P>) -> bool {
        !self.disabled_in_brake
            && self.fresh()
            && self.check(control).is_ok()
            && control.motor(self.id).is_ok_and(|motor| {
                if MotorState::from_err(motor.get_error()) != MotorState::Enabled {
                    return false;
                }
                // The closure allowance can validate the turn but cannot widen a stop target.
                self.range.admits(
                    self.axis
                        .joint_from_actuator(f64::from(motor.get_position())),
                )
            })
    }
}

fn inspect_jaws<P: CanPort>(
    guards: &mut [JawTurnGuard],
    control: &MotorControl<P>,
) -> Result<(), DmCanError> {
    let mut first = None;
    for jaw in guards {
        if let Err(error) = jaw.check(control) {
            first.get_or_insert(error);
        }
    }
    first.map_or(Ok(()), Err)
}

fn inspect_fresh_jaws<P: CanPort>(
    guards: &mut [JawTurnGuard],
    control: &MotorControl<P>,
) -> Result<(), DmCanError> {
    inspect_jaws(guards, control)?;
    if let Some(jaw) = guards.iter().find(|jaw| !jaw.fresh()) {
        return Err(DmCanError::JawFeedbackStale(jaw.id));
    }
    Ok(())
}

fn inspect_driven_jaws<P: CanPort>(
    guards: &mut [JawTurnGuard],
    control: &MotorControl<P>,
) -> Result<(), DmCanError> {
    // The phase may have drained a disabled or fault reply since the host's last read.
    for jaw in guards.iter_mut() {
        let code = control.motor(jaw.id)?.get_error();
        if MotorState::from_err(code) != MotorState::Enabled {
            jaw.unexpected_state.get_or_insert(code);
        }
    }
    inspect_jaws(guards, control)
}

fn observe_jaws<P: CanPort>(guards: &mut [JawTurnGuard], control: &MotorControl<P>, phase: &Phase) {
    for jaw in guards {
        if phase.drained
            && let Some(at) = phase.received[jaw.index]
        {
            jaw.accepted = Some(at);
            let _ = jaw.check(control);
        } else {
            // Require a new reply after each guarded polling phase, even inside max age.
            jaw.accepted = None;
        }
    }
}

/// Bound Damiao motors on one CAN link, in native state order.
pub struct DamiaoChain<P> {
    control: MotorControl<P>,
    motors: Vec<DamiaoAxis>,
    /// Every motor's bus id, in native state order.
    ids: Vec<u16>,
    axes: Vec<BoundAxis>,
    commandable: Vec<CommandRange>,
    limits: Vec<MotorLimits>,
    enabled: bool,
    stop_pending: bool,
    /// Every motor's answer to the last command, all fresh (a command that misses one fails);
    /// none since open or a stop.
    command_readings: Option<Axes<AxisReading>>,
    /// One feedback request per motor, the shape of every command and refresh phase.
    every_feedback: Vec<Request>,
    /// The command phase's buffers, allocated at open and reused every tick.
    tick: Phase,
    /// Per axis; every part off until [`DamiaoChain::set_feedforward_limits`].
    feedforward_limits: Vec<FeedforwardLimit>,
    /// What the last command sent, at the joint, after every clamp; for a held motor, its
    /// hold's feed-forward.
    applied: Vec<Feedforward>,
    /// Per motor, the MIT frame its hold re-sends, while a stop holds it
    /// ([`ActuatorChain::stop_holding`]); `None` for a motor released or driven.
    holding: Vec<Option<CanFrame>>,
    jaw_turn_guards: Vec<JawTurnGuard>,
    /// Read before each motor is enabled ([`ActuatorChain::heed_stop`]).
    stop: Arc<AtomicBool>,
}

/// How long a phase awaits its answers once its last frame is sent.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Wait {
    /// This long plus the link's frame allowance: bring-up, a stop, a register exchange, where
    /// a missed answer refuses or leaves a stop unproven, so the wait is generous.
    Link(Duration),
    /// A control tick (a command or a refresh of every motor): the bus's time for every
    /// request and its answer ([`FRAME_TIME`] each) plus [`HOST_MARGIN`]. A later answer is a
    /// stale reading, not a failure, so the tick is not held for the link's worst case (the
    /// ZLG adapter's allowance is 42 ms; the wait before 2026-10-26 was 62 ms).
    Tick,
    /// A read of out-of-service motors beside a commanded chain ([`crate::observe`]): the
    /// bus's time plus [`SENSE_MARGIN`], so a silent one holds a control tick a few
    /// milliseconds at most; a later answer is a stale reading, read again after a back-off.
    Sense,
}

/// What a read of out-of-service motors waits beyond the bus's time: the host's p99 round trip
/// measured on the static upper body (3.7 ms, 2026-10-26) and some.
pub(crate) const SENSE_MARGIN: Duration = Duration::from_millis(6);

impl Wait {
    fn after_last_frame(self, requests: usize, allowance: Duration) -> Duration {
        let bus = FRAME_TIME * u32::try_from(2 * requests).unwrap_or(u32::MAX);
        match self {
            Self::Link(wait) => wait + allowance,
            Self::Tick => bus + HOST_MARGIN,
            Self::Sense => bus + SENSE_MARGIN,
        }
    }
}

/// What a phase awaits from the motor it sends one frame to.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum Awaits {
    /// A feedback frame that arrived after the phase's frames were sent.
    Feedback,
    /// The motor's answer about one register, its cached value forgotten first.
    Register(DmVariable),
}

/// One frame of a phase: the motor it goes to and what is awaited back.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Request {
    pub(crate) bus_id: u16,
    pub(crate) awaits: Awaits,
}

/// One request per motor of `ids`, each awaiting the same.
pub(crate) fn every(ids: &[u16], awaits: Awaits) -> Vec<Request> {
    ids.iter()
        .map(|bus_id| Request {
            bus_id: *bus_id,
            awaits,
        })
        .collect()
}

/// What one phase saw, request by request.
pub(crate) struct Phase {
    /// When the link took the request's frame; `None` when it did not.
    pub(crate) sent: Vec<Option<Instant>>,
    /// Each request's motor's feedback count before the phase's frames.
    pub(crate) before: Vec<u64>,
    /// When each request's answer was first seen.
    pub(crate) received: Vec<Option<Instant>>,
    /// Whether every answer already on the link was taken before the frames were sent, so none
    /// of them can pass for this phase's.
    drained: bool,
    /// The first link failure; every frame was still attempted.
    pub(crate) failure: Option<DmCanError>,
}

impl Phase {
    /// Buffers for `requests` requests.
    pub(crate) fn with_capacity(requests: usize) -> Self {
        Self {
            sent: Vec::with_capacity(requests),
            before: Vec::with_capacity(requests),
            received: Vec::with_capacity(requests),
            drained: false,
            failure: None,
        }
    }

    fn answered(&self, index: usize) -> bool {
        self.received[index].is_some()
    }

    /// The phase, unless the link failed in it.
    pub(crate) fn checked(mut self) -> Result<Self, DmCanError> {
        self.failure.take().map_or(Ok(self), Err)
    }
}

/// How long a full transmit queue is waited out in one slice, taking answers meanwhile.
const QUEUE_SLICE: Duration = Duration::from_millis(1);

/// Decode one received frame as the phase's kind of answer.
fn take<P: CanPort>(control: &mut MotorControl<P>, frame: CanFrame, registers: bool) {
    if registers {
        control.take_param(frame);
    } else {
        control.take_feedback(frame);
    }
}

/// Stamp `arrival`, the moment the link handed over the frame just decoded, on every request
/// whose answer is now in, and tell the link how long the answer took: this is where a command
/// and its answer are paired (its motor's feedback count moved past the phase's start, or the
/// register it asked for came back), so the round trip is measured here, from the moment the
/// link took the command's frame to the moment its answer came off the link. Called once per
/// frame received, so no answer waits for later frames of the phase to be sent.
fn stamp<P: CanPort>(
    control: &mut MotorControl<P>,
    requests: &[Request],
    phase: &mut Phase,
    arrival: Instant,
) {
    for (index, request) in requests.iter().enumerate() {
        let Some(sent) = phase.sent[index] else {
            continue;
        };
        if phase.received[index].is_some() {
            continue;
        }
        let Ok(motor) = control.motor(request.bus_id) else {
            continue;
        };
        let answered = match request.awaits {
            Awaits::Feedback => motor.feedback_count > phase.before[index],
            Awaits::Register(rid) => motor.get_param(rid).is_some(),
        };
        if answered {
            phase.received[index] = Some(arrival);
            control
                .port_mut()
                .answered(arrival.saturating_duration_since(sent));
        }
    }
}

/// One phase: every request's frame sent back to back by `frame`, then the answers read until
/// each request has its own or `wait` (plus the link's frame allowance) has passed since the
/// last frame. A frame the link refuses for a full transmit queue is sent again as the queue
/// drains, for up to the link's frame allowance. Every frame is attempted whatever an earlier
/// one met.
pub(crate) fn phase<P: CanPort>(
    control: &mut MotorControl<P>,
    requests: &[Request],
    wait: Duration,
    frame: impl FnMut(&mut MotorControl<P>, usize, Request) -> Result<(), DmCanError>,
) -> Phase {
    let mut phase = Phase::with_capacity(requests.len());
    phase_into(control, requests, Wait::Link(wait), frame, &mut phase);
    phase
}

/// [`phase`] into `phase`'s buffers, which allocate nothing once they hold `requests.len()`.
pub(crate) fn phase_into<P: CanPort>(
    control: &mut MotorControl<P>,
    requests: &[Request],
    wait: Wait,
    mut frame: impl FnMut(&mut MotorControl<P>, usize, Request) -> Result<(), DmCanError>,
    phase: &mut Phase,
) {
    phase_groups_into(
        control,
        requests,
        wait,
        1,
        |control, index, _| frame(control, index, requests[index]),
        phase,
    );
}

/// The same phase with atomic, bounded transmit groups. Every group is attempted; retrying a
/// refused group cannot duplicate any admitted prefix (`CanPort::send_batch`).
fn phase_groups_into<P: CanPort>(
    control: &mut MotorControl<P>,
    requests: &[Request],
    wait: Wait,
    group_size: usize,
    mut frame: impl FnMut(&mut MotorControl<P>, usize, usize) -> Result<(), DmCanError>,
    phase: &mut Phase,
) {
    let registers = requests
        .iter()
        .any(|request| matches!(request.awaits, Awaits::Register(_)));
    let drained = if registers {
        control.recv_set_param_data()
    } else {
        control.recv()
    };
    phase.sent.clear();
    phase.sent.resize(requests.len(), None);
    phase.received.clear();
    phase.received.resize(requests.len(), None);
    phase.before.clear();
    phase.drained = drained.is_ok();
    phase.failure = drained.err();
    for request in requests {
        phase.before.push(
            control
                .motor(request.bus_id)
                .map_or(0, |motor| motor.feedback_count),
        );
        if let Awaits::Register(rid) = request.awaits {
            let _ = control.forget_param(request.bus_id, rid);
        }
    }
    let allowance = control.port().frame_allowance();
    for index in (0..requests.len()).step_by(group_size) {
        let end = (index + group_size).min(requests.len());
        let give_up = Instant::now() + allowance;
        let result = loop {
            let attempt = Instant::now();
            match frame(control, index, end) {
                // A full queue, or a link its driver just recovered from a stall without a
                // replug (the ZLG's `Interrupted`: "this frame was not sent: send again"): wait
                // for room, reading answers meanwhile, and send the frame again.
                Err(DmCanError::Io(error))
                    if matches!(
                        error.kind(),
                        io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted
                    ) && Instant::now() < give_up =>
                {
                    let until = (Instant::now() + QUEUE_SLICE).min(give_up);
                    match control.port_mut().receive_until(until) {
                        Ok(Some(answer)) => {
                            let arrival = Instant::now();
                            take(control, answer, registers);
                            stamp(control, requests, phase, arrival);
                        }
                        Ok(None) => {}
                        Err(error) => break Err(DmCanError::Io(error)),
                    }
                }
                other => break other.map(|()| attempt),
            }
        };
        match result {
            Ok(sent) => phase.sent[index..end].fill(Some(sent)),
            Err(error) => {
                phase.failure.get_or_insert(error);
            }
        }
    }
    let deadline = Instant::now() + wait.after_last_frame(requests.len(), allowance);
    loop {
        let pending =
            (0..requests.len()).any(|index| phase.sent[index].is_some() && !phase.answered(index));
        if !pending {
            break;
        }
        match control.port_mut().receive_until(deadline) {
            Ok(Some(answer)) => {
                let arrival = Instant::now();
                take(control, answer, registers);
                stamp(control, requests, phase, arrival);
            }
            Ok(None) => break,
            Err(error) => {
                phase.failure.get_or_insert(DmCanError::Io(error));
                break;
            }
        }
    }
}

/// Check the `PMAX`, `VMAX` and `TMAX` a motor last answered against the Damiao tables for its
/// model, and scale its frames by them.
///
/// # Errors
///
/// [`DamiaoChainError::LimitMismatch`] for a register unanswered (`None`) or off every table.
// A register holds the exact float32 of a table literal; equality is the comparison meant.
#[allow(clippy::float_cmp)]
pub(crate) fn held_limits<P: CanPort>(
    control: &mut MotorControl<P>,
    bus_id: u16,
) -> Result<MotorLimits, DamiaoChainError> {
    let model = control.motor(bus_id)?.motor_type;
    let row = model.limit_param();
    let mut found = [0.0_f32; 3];
    for (index, register) in LIMIT_REGISTERS.into_iter().enumerate() {
        let accepted = match register {
            DmVariable::VMAX => accepted_vmax(model),
            DmVariable::PMAX => std::iter::once(row[index]).chain(EXTRA_PMAX).collect(),
            _ => vec![row[index]],
        };
        let value = control.motor(bus_id)?.get_param(register);
        match value {
            Some(ParamValue::Float(reported))
                if accepted.iter().any(|table| reported == narrow(*table)) =>
            {
                found[index] = reported;
            }
            _ => {
                return Err(DamiaoChainError::LimitMismatch {
                    bus_id,
                    register,
                    motor: value,
                });
            }
        }
    }
    let reported = found.map(f64::from);
    if reported != row.map(|table| f64::from(narrow(table))) {
        control.change_limit_param(bus_id, reported[0], reported[1], reported[2])?;
    }
    Ok(MotorLimits {
        bus_id,
        p_max: found[0],
        v_max: found[1],
        t_max: found[2],
    })
}

/// The registers open reads from every motor, in the vendor demo's order.
pub(crate) const LIMIT_REGISTERS: [DmVariable; 3] =
    [DmVariable::PMAX, DmVariable::VMAX, DmVariable::TMAX];

/// Bring every motor up as the vendor does, in two phases: MIT mode for all, then every limit
/// register of every motor; see [`DamiaoChain::open`].
// A register holds the exact float32 of a table literal; equality is the comparison meant.
#[allow(clippy::float_cmp)]
fn bring_up<P: CanPort>(
    control: &mut MotorControl<P>,
    ids: &[u16],
) -> Result<Vec<MotorLimits>, DamiaoChainError> {
    let mode = ControlType::MIT as u8;
    phase(
        control,
        &every(ids, Awaits::Register(DmVariable::CTRL_MODE)),
        REGISTER_WAIT,
        |control, _, request| {
            control.send_write_param(request.bus_id, DmVariable::CTRL_MODE, f64::from(mode))
        },
    )
    .checked()?;
    for bus_id in ids {
        if control.motor(*bus_id)?.get_param(DmVariable::CTRL_MODE)
            != Some(ParamValue::Uint32(u32::from(mode)))
        {
            return Err(DamiaoChainError::ModeNotConfirmed(*bus_id));
        }
    }
    let reads: Vec<Request> = ids
        .iter()
        .flat_map(|bus_id| {
            LIMIT_REGISTERS.map(|register| Request {
                bus_id: *bus_id,
                awaits: Awaits::Register(register),
            })
        })
        .collect();
    phase(control, &reads, REGISTER_WAIT, |control, index, request| {
        control.send_read_param(
            request.bus_id,
            LIMIT_REGISTERS[index % LIMIT_REGISTERS.len()],
        )
    })
    .checked()?;
    let mut limits = Vec::with_capacity(ids.len());
    for bus_id in ids.iter().copied() {
        limits.push(held_limits(control, bus_id)?);
    }
    Ok(limits)
}

/// `timeout` in the `TIMEOUT` register's counts of 50 µs, when it is at least one count and
/// the register can hold it.
fn timeout_counts(timeout: Duration) -> Option<u32> {
    u32::try_from(timeout.as_micros() / TIMEOUT_COUNT.as_micros())
        .ok()
        .filter(|counts| *counts > 0)
}

/// Send every named motor its disable frame, whatever any answered: the last word of an open
/// that failed, returned as `refused` unless a disable could not be sent, which is then named
/// beside it, since that motor may still hold torque.
fn disable_all<P: CanPort>(
    control: &mut MotorControl<P>,
    ids: &[u16],
    refused: DamiaoChainError,
) -> DamiaoChainError {
    let disabled = phase(
        control,
        &every(ids, Awaits::Feedback),
        FEEDBACK_WAIT,
        |control, _, request| control.send_command(request.bus_id, MotorCommand::Disable),
    );
    let unsent: Vec<u16> = ids
        .iter()
        .zip(&disabled.sent)
        .filter(|(_, sent)| sent.is_none())
        .map(|(bus_id, _)| *bus_id)
        .collect();
    if unsent.is_empty() {
        refused
    } else {
        DamiaoChainError::DisableUnsent {
            refused: Box::new(refused),
            unsent,
        }
    }
}

/// The longest an open that failed waits for its link's verdict on the bus
/// ([`silence_of`]): a ZLG channel judges an empty bus after three refused batches of its 20 ms
/// transmit timeout and the restart that follows, well inside this.
const VERDICT_WAIT: Duration = Duration::from_secs(1);

/// `refused`, an open's failure, as [`DamiaoChainError::NothingAnswering`] when the link reports
/// that nothing on its bus acknowledges what it sends ([`LinkHealth::NothingAnswering`]) and no
/// motor of `ids` answered anything during the open: no feedback frame and no register. Only
/// that signature is silence; a motor that answered at all, wrongly or with a fault, a link
/// that reports anything else or no health, is `refused` as it is.
///
/// A link still making up its mind ([`LinkHealth::Quiet`]: a ZLG channel between its first
/// refused batch and the restart that judges the bus empty) is given its verdict, for up to
/// [`VERDICT_WAIT`], by sending only disables: whatever answers on the bus, if anything, is
/// told to hold no torque.
fn silence_of<P: CanPort>(
    control: &mut MotorControl<P>,
    ids: &[u16],
    refused: DamiaoChainError,
) -> DamiaoChainError {
    let none_answered = |control: &MotorControl<P>| {
        ids.iter().all(|bus_id| {
            control.motor(*bus_id).is_ok_and(|motor| {
                motor.feedback_count == 0
                    && std::iter::once(DmVariable::CTRL_MODE)
                        .chain(LIMIT_REGISTERS)
                        .all(|register| motor.get_param(register).is_none())
            })
        })
    };
    let until = Instant::now() + VERDICT_WAIT;
    loop {
        if !none_answered(control) {
            return refused;
        }
        match control.port().health() {
            LinkHealth::NothingAnswering { bus } => {
                return DamiaoChainError::NothingAnswering {
                    bus,
                    refused: Box::new(refused),
                };
            }
            LinkHealth::Quiet if Instant::now() < until => {}
            _ => return refused,
        }
        let _ = phase(
            control,
            &every(ids, Awaits::Feedback),
            FEEDBACK_WAIT,
            |control, _, request| control.send_command(request.bus_id, MotorCommand::Disable),
        );
    }
}

impl<P: CanPort> DamiaoChain<P> {
    /// Validate every axis, bring every motor up as the vendor does, scale each by its own
    /// limit registers, and leave the chain disabled with every motor's disabled answer in
    /// hand, in phases: disable all, MIT mode for all, every limit register, disable and
    /// settle all.
    ///
    /// # Errors
    ///
    /// Refuses an invalid or unqualified axis, a motor that does not confirm MIT mode or whose
    /// limit registers no Damiao table carries, and a motor that does not answer disabled.
    pub fn open(port: P, motors: Vec<DamiaoAxis>) -> Result<Self, DamiaoChainError> {
        let axes: Vec<BoundAxis> = motors.iter().map(|motor| motor.axis.clone()).collect();
        validate_chain(&axes)?;
        let mut ids: Vec<u16> = Vec::new();
        for motor in &motors {
            validate(motor, &mut ids)?;
        }
        let mut control = MotorControl::new(port);
        for motor in &motors {
            let binding = motor.axis.binding;
            let model =
                motor_type(binding.model).ok_or(DamiaoChainError::Unqualified(binding.bus_id))?;
            control.add_motor(Motor::new(model, binding.bus_id, motor.master_id));
        }
        let ids: Vec<u16> = motors
            .iter()
            .map(|motor| motor.axis.binding.bus_id)
            .collect();
        // Disable every motor before anything is written: a motor left enabled by an earlier
        // run (which firmware that does not report its enable state hides) would otherwise
        // hold torque through bring-up. Its answers prove nothing yet; they are taken here so
        // none is mistaken for a register's.
        if let Err(error) = phase(
            &mut control,
            &every(&ids, Awaits::Feedback),
            FEEDBACK_WAIT,
            |control, _, request| control.send_command(request.bus_id, MotorCommand::Disable),
        )
        .checked()
        {
            return Err(silence_of(&mut control, &ids, error.into()));
        }
        // A motor brought up before a later one failed may hold MIT mode with torque enabled
        // (a motor left enabled by a crashed run answers its mode switch as it is): every motor
        // the chain names is disabled before the failure is returned.
        let limits = match bring_up(&mut control, &ids) {
            Ok(limits) => limits,
            Err(error) => {
                let refused = disable_all(&mut control, &ids, error);
                return Err(silence_of(&mut control, &ids, refused));
            }
        };
        let commandable = motors.iter().map(DamiaoAxis::commandable).collect();
        let count = motors.len();
        let every_feedback = every(&ids, Awaits::Feedback);
        let mut chain = Self {
            control,
            motors,
            ids,
            axes,
            commandable,
            limits,
            enabled: false,
            stop_pending: false,
            command_readings: None,
            every_feedback,
            tick: Phase::with_capacity(count),
            feedforward_limits: vec![FeedforwardLimit::default(); count],
            applied: vec![Feedforward::default(); count],
            holding: vec![None; count],
            jaw_turn_guards: Vec::new(),
            stop: Arc::default(),
        };
        if let Err(error) = chain.settle_disabled() {
            let refused = disable_all(&mut chain.control, &chain.ids, error);
            return Err(silence_of(&mut chain.control, &chain.ids, refused));
        }
        if chain.axes.iter().any(BoundAxis::is_b601_jaw) {
            chain.bind_jaw_turns()?;
        }
        Ok(chain)
    }

    // Resolve the commissioned jaw's nominal or adjacent negative turn once,
    // from disabled feedback. Never change turns while the chain is open.
    fn bind_jaw_turns(&mut self) -> Result<(), DamiaoChainError> {
        let readings = self.read_positions();
        for (index, motor) in self
            .motors
            .iter_mut()
            .enumerate()
            .filter(|(_, m)| m.axis.is_b601_jaw())
        {
            let id = motor.axis.binding.bus_id;
            let AxisReading::Fresh { position, received } = readings[index] else {
                return Err(DamiaoChainError::JawEncoderTurn(id));
            };
            if received.elapsed() > JAW_FEEDBACK_MAX_AGE {
                return Err(DamiaoChainError::JawEncoderTurn(id));
            }
            let period = std::f64::consts::TAU / motor.axis.binding.reduction;
            let turn = if motor
                .commandable()
                .admits(motor.axis.b601_closed_jaw_position(position))
            {
                0
            } else if motor
                .commandable()
                .admits(motor.axis.b601_closed_jaw_position(position + period))
            {
                -1
            } else {
                return Err(DamiaoChainError::JawEncoderTurn(id));
            };
            *motor = motor.clone().with_b601_jaw_encoder_turn(turn)?;
            self.axes[index] = motor.axis.clone();
            // Refuse any window that spans a turn or overlaps its closing allowance.
            let id = motor.axis.binding.bus_id;
            let range = motor.commandable();
            let turn = std::f64::consts::TAU / motor.axis.binding.reduction;
            if motor.axis.binding.model != DAMIAO_DM4310
                || !motor.reports_enable_state
                || motor.axis.lower != 0.0
                || range.upper - range.lower + 0.001 >= turn
            {
                return Err(DamiaoChainError::JawEncoderTurn(id));
            }
            self.commandable[index] = range;
            self.jaw_turn_guards.push(JawTurnGuard {
                index,
                id,
                axis: motor.axis.clone(),
                range,
                accepted: None,
                outside_window: false,
                unexpected_state: None,
                disabled_in_brake: false,
            });
        }
        self.refresh_guarded_jaws()
    }

    fn refresh_guarded_jaws(&mut self) -> Result<(), DamiaoChainError> {
        if self.jaw_turn_guards.is_empty() {
            return Ok(());
        }
        let _ = self.read_positions();
        inspect_fresh_jaws(&mut self.jaw_turn_guards, &self.control)?;
        for jaw in &self.jaw_turn_guards {
            let expected = if self.enabled || self.holding[jaw.index].is_some() {
                MotorState::Enabled
            } else {
                MotorState::Disabled
            };
            let state = MotorState::from_err(self.control.motor(jaw.id)?.get_error());
            if state != expected {
                return Err(DamiaoChainError::UnexpectedState {
                    bus_id: jaw.id,
                    state,
                    expected,
                });
            }
        }
        Ok(())
    }

    /// Disable every motor and hold each one's disabled answer. Motors answering
    /// [`COMMUNICATION_LOST`] are cleared once ([`DamiaoChain::clear_fault`]) and asked again.
    fn settle_disabled(&mut self) -> Result<(), DamiaoChainError> {
        let disabled = phase(
            &mut self.control,
            &every(&self.ids, Awaits::Feedback),
            FEEDBACK_WAIT,
            |control, _, request| control.send_command(request.bus_id, MotorCommand::Disable),
        )
        .checked()?;
        let mut lost = Vec::new();
        for (index, bus_id) in self.ids.iter().enumerate() {
            let state = MotorState::from_err(self.control.motor(*bus_id)?.get_error());
            if disabled.answered(index) && state == MotorState::Fault(COMMUNICATION_LOST) {
                lost.push(*bus_id);
            }
        }
        if !lost.is_empty() {
            self.clear(&lost)?;
        }
        self.expect_all(&disabled, MotorState::Disabled)
    }

    /// Send one motor Damiao's clear-error frame (`FF..FB`) after its disable, then ask for its
    /// state, while the chain is disabled.
    ///
    /// # Errors
    ///
    /// Refuses while the chain is enabled; returns a motor that stays silent, or whose answer
    /// still carries a fault, as [`DamiaoChainError::FaultPersists`].
    pub fn clear_fault(&mut self, bus_id: u16) -> Result<(), DamiaoChainError> {
        self.clear(&[bus_id])
    }

    /// [`DamiaoChain::clear_fault`] for every motor of `ids` at once: a disable phase, a clear
    /// phase, then a refresh phase, each awaiting its answers so none passes for the next's.
    fn clear(&mut self, ids: &[u16]) -> Result<(), DamiaoChainError> {
        if self.enabled || self.holding.iter().any(Option::is_some) {
            return Err(DamiaoChainError::ClearWhileEnabled);
        }
        let requests = every(ids, Awaits::Feedback);
        for command in [MotorCommand::Disable, MotorCommand::ClearError] {
            phase(
                &mut self.control,
                &requests,
                FEEDBACK_WAIT,
                |control, _, request| control.send_command(request.bus_id, command),
            )
            .checked()?;
        }
        let asked = phase(
            &mut self.control,
            &requests,
            FEEDBACK_WAIT,
            |control, _, request| control.send_refresh(request.bus_id),
        )
        .checked()?;
        for (index, bus_id) in ids.iter().copied().enumerate() {
            if !asked.answered(index) {
                return Err(DamiaoChainError::Silent(bus_id));
            }
            if let MotorState::Fault(code) =
                MotorState::from_err(self.control.motor(bus_id)?.get_error())
            {
                return Err(DamiaoChainError::FaultPersists { bus_id, code });
            }
        }
        Ok(())
    }

    /// Arm every motor's watchdog, then enable every motor, the last step before the first
    /// command: a `TIMEOUT` write phase, a read-back phase, then an enable phase, so no motor
    /// is ever silent while enabled for longer than one phase.
    fn arm_and_enable(&mut self) -> Result<(), DamiaoChainError> {
        let mut armed: Vec<(u16, u32)> = Vec::new();
        for motor in &self.motors {
            if let Some(timeout) = motor.can_timeout {
                let bus_id = motor.axis.binding.bus_id;
                let counts =
                    timeout_counts(timeout).ok_or(DamiaoChainError::TimeoutRange(bus_id))?;
                armed.push((bus_id, counts));
            }
        }
        if !armed.is_empty() {
            let ids: Vec<u16> = armed.iter().map(|(bus_id, _)| *bus_id).collect();
            let requests = every(&ids, Awaits::Register(DmVariable::TIMEOUT));
            // A motor power-cycled since open holds its flash TIMEOUT (often none): every
            // motor's watchdog is written, echoed and read back before any motor is enabled.
            for write in [true, false] {
                phase(
                    &mut self.control,
                    &requests,
                    REGISTER_WAIT,
                    |control, index, request| {
                        if write {
                            control.send_write_param(
                                request.bus_id,
                                DmVariable::TIMEOUT,
                                f64::from(armed[index].1),
                            )
                        } else {
                            control.send_read_param(request.bus_id, DmVariable::TIMEOUT)
                        }
                    },
                )
                .checked()?;
                for (bus_id, counts) in armed.iter().copied() {
                    if self.control.motor(bus_id)?.get_param(DmVariable::TIMEOUT)
                        != Some(ParamValue::Uint32(counts))
                    {
                        return Err(DamiaoChainError::TimeoutNotConfirmed { bus_id, counts });
                    }
                }
            }
        }
        self.refresh_guarded_jaws()?;
        let guards = &mut self.jaw_turn_guards;
        let stop = &self.stop;
        let mut stopped = None;
        let enabled = phase(
            &mut self.control,
            &every(&self.ids, Awaits::Feedback),
            ENABLE_WAIT,
            |control, _, request| {
                // Once seen it ends this enable, though a press lifts the Stop meanwhile.
                if stopped.is_none() && stop.load(Ordering::Acquire) {
                    stopped = Some(request.bus_id);
                }
                if let Some(first) = stopped {
                    return Err(DmCanError::Stopped(first));
                }
                inspect_fresh_jaws(guards, control)?;
                control.send_command(request.bus_id, MotorCommand::Enable)
            },
        )
        .checked()?;
        self.expect_all(&enabled, MotorState::Enabled)?;
        self.enabled = true;
        observe_jaws(&mut self.jaw_turn_guards, &self.control, &enabled);
        inspect_fresh_jaws(&mut self.jaw_turn_guards, &self.control)?;
        Ok(())
    }

    /// Bound, or switch off, each axis' feed-forward, in native state order.
    ///
    /// # Errors
    ///
    /// Refuses a list of another length and a bound that is not finite and non-negative; the
    /// bounds in force are kept.
    pub fn set_feedforward_limits(
        &mut self,
        limits: &[FeedforwardLimit],
    ) -> Result<(), DamiaoChainError> {
        if limits.len() != self.motors.len() {
            return Err(DamiaoChainError::FeedforwardLength {
                expected: self.motors.len(),
                found: limits.len(),
            });
        }
        for (motor, limit) in self.motors.iter().zip(limits) {
            let valid = |bound: Option<f64>| bound.is_none_or(|b| b.is_finite() && b >= 0.0);
            if !(valid(limit.velocity) && valid(limit.torque)) {
                return Err(DamiaoChainError::FeedforwardLimit {
                    joint: motor.axis.joint.clone(),
                });
            }
        }
        self.feedforward_limits.copy_from_slice(limits);
        Ok(())
    }

    /// The feed-forward each axis' last MIT frame carried, at the joint, after every clamp:
    /// what a journal records as the commanded torque beside the measured one.
    #[must_use]
    pub fn applied_feedforward(&self) -> &[Feedforward] {
        &self.applied
    }

    /// [`ActuatorChain::command`] with each axis' planned velocity and feed-forward torque in
    /// its MIT frame, each bounded by [`DamiaoChain::set_feedforward_limits`] (a part switched
    /// off sends zero) and then by the motor's `VMAX` and `TMAX`.
    ///
    /// # Errors
    ///
    /// As [`ActuatorChain::command`], and refuses before any frame a feed-forward list of
    /// another length or a non-finite entry.
    pub fn command_with(
        &mut self,
        joints: &[f64],
        feedforward: &[Feedforward],
    ) -> Result<Receipt<MotorFeedback>, DamiaoChainError> {
        if feedforward.len() != self.motors.len() {
            return Err(DamiaoChainError::FeedforwardLength {
                expected: self.motors.len(),
                found: feedforward.len(),
            });
        }
        if let Some((motor, _)) = self
            .motors
            .iter()
            .zip(feedforward)
            .find(|(_, ff)| !(ff.velocity.is_finite() && ff.torque.is_finite()))
        {
            return Err(DamiaoChainError::Feedforward {
                joint: motor.axis.joint.clone(),
            });
        }
        self.drive(joints, Some(feedforward))
    }

    /// One axis' feed-forward in the motor's own coordinates, `(velocity, torque)`, and what
    /// that is at the joint. `actuator = g (joint - zero)` with `g = sign * direction *
    /// reduction`, so velocity scales by `g` and torque, by power, by `1 / g`.
    ///
    /// Feed-forward moves where the motor settles: unloaded, `(kd dq + tau) / kp` past the
    /// target. The planned velocity and the torque other than gravity's
    /// ([`Feedforward::gravity`]) are scaled together so they stay inside the axis' commandable
    /// range from `target` (actuator coordinates); gravity's torque alone may take the unloaded
    /// settling point at most [`MAX_COAST`] past the range end, so a joint near its end can be
    /// held up against gravity; with `kp` zero nothing is sent. With the load gone (a dropped
    /// cup, a wrong model) such a joint settles within [`MAX_COAST`] past the end, never
    /// further.
    fn actuator_feedforward(
        &self,
        index: usize,
        target: f64,
        observed: Option<f64>,
        wanted: Feedforward,
    ) -> ((f64, f64), Feedforward) {
        let DamiaoAxis { kp, kd, coast, .. } = self.motors[index];
        let axis = &self.motors[index].axis;
        let gain = axis.actuator_from_joint(axis.zero + 1.0);
        let FeedforwardLimit { velocity, torque } = self.feedforward_limits[index];
        let MotorLimits { v_max, t_max, .. } = self.limits[index];
        let (v_max, t_max) = (f64::from(v_max), f64::from(t_max));
        let speed = velocity.map_or(0.0, |bound| wanted.velocity.clamp(-bound, bound));
        let effort = torque.map_or(0.0, |bound| wanted.torque.clamp(-bound, bound));
        // Of the torque, the part holding the joint against gravity (never more than the whole).
        let gravity = if effort == 0.0 {
            0.0
        } else {
            wanted.gravity.clamp(-effort.abs(), effort.abs())
        };
        // The coast past the last position if commands stop: `kd dq / kp`, at most the axis's
        // coast bound. Above MAX_COAST (Brisk) the bound gives way to the joint's error toward
        // where it is going, so a blocked joint pushes `kp e + kd dq` no harder than at
        // Standard: the whole bound while it lags at most `2 MAX_LAG - MAX_COAST`, MAX_COAST's
        // from `2 MAX_LAG`, the governor's at-rest tracking bound, where its push would trip.
        let wanted_dq = (gain * speed).clamp(-v_max, v_max);
        let coast = if coast > MAX_COAST {
            let lag = observed.map_or(f64::INFINITY, |at| {
                (target - at) * wanted_dq.signum() / gain.abs()
            });
            if lag.is_finite() {
                (MAX_COAST + 2.0 * MAX_LAG - lag).clamp(MAX_COAST, coast)
            } else {
                MAX_COAST
            }
        } else {
            coast
        };
        let coast = if kd > 0.0 {
            coast * gain.abs() * kp / kd
        } else {
            v_max
        };
        let mut dq = wanted_dq.clamp(-coast, coast);
        let tau_all = (effort / gain).clamp(-t_max, t_max);
        let mut held = (gravity / gain).clamp(-t_max, t_max);
        let mut rest = tau_all - held;
        let range = self.commandable[index];
        let ends = [
            axis.actuator_from_joint(range.lower),
            axis.actuator_from_joint(range.upper),
        ];
        // How far the settling point may lie from `target` toward `push`'s side: to the range
        // end on that side.
        let room = |push: f64| {
            if push > 0.0 {
                (ends[0].max(ends[1]) - target).max(0.0)
            } else {
                (target - ends[0].min(ends[1])).max(0.0)
            }
        };
        // The planned velocity and every torque but gravity's stay inside the range, as they
        // always have: unloaded (a stalled host, a dropped load, a wrong model) they never settle
        // a joint past its end.
        let inside = kd.mul_add(dq, rest);
        let inside_allowed = kp * room(inside);
        if inside.abs() > inside_allowed {
            let scale = inside_allowed / inside.abs();
            dq *= scale;
            rest *= scale;
        }
        // Gravity's torque may take the unloaded settling point up to MAX_COAST past the end
        // (what a stalled host lets a joint coast anyway): held to the end itself, a joint near
        // it on its gravity side could not be held up at all (it sagged its load over kp, 8 mm
        // at the coffee machine's retreat in act-sim).
        let inside = kd.mul_add(dq, rest);
        let push = inside + held;
        let allowed = kp * (room(push) + MAX_COAST * gain.abs());
        if push.abs() > allowed {
            let limit = allowed.copysign(push) - inside;
            held = if limit.signum() == held.signum() {
                limit
            } else {
                0.0
            };
        }
        let tau = rest + held;
        (
            (dq, tau),
            Feedforward {
                velocity: dq / gain,
                torque: tau * gain,
                gravity: held * gain,
            },
        )
    }

    /// Command each axis' target, with `feedforward` in its MIT frame where given: refuse a
    /// target outside its axis's range widened to where its motor last answered, then (when
    /// disabled) arm and enable every motor, then one MIT phase.
    fn drive(
        &mut self,
        joints: &[f64],
        feedforward: Option<&[Feedforward]>,
    ) -> Result<Receipt<MotorFeedback>, DamiaoChainError> {
        self.drive_control(joints, feedforward, None)
    }

    fn compliant_feedforward(
        &self,
        index: usize,
        torque: f64,
        gravity: f64,
    ) -> ((f64, f64), Feedforward) {
        let motor = &self.motors[index];
        let gain = motor.axis.actuator_from_joint(motor.axis.zero + 1.0);
        (
            (0.0, torque / gain),
            Feedforward {
                velocity: 0.0,
                torque,
                gravity,
            },
        )
    }

    #[allow(clippy::too_many_lines)] // Keep the preflight-to-dispatch transaction contiguous.
    fn drive_control(
        &mut self,
        joints: &[f64],
        feedforward: Option<&[Feedforward]>,
        compliant: Option<&[Option<CompliantCommand>]>,
    ) -> Result<Receipt<MotorFeedback>, DamiaoChainError> {
        if self.stop_pending {
            return Err(DamiaoChainError::StopPending);
        }
        if self.enabled {
            inspect_driven_jaws(&mut self.jaw_turn_guards, &self.control)?;
        } else {
            self.refresh_guarded_jaws()?;
        }
        for jaw in &self.jaw_turn_guards {
            if joints
                .get(jaw.index)
                .is_some_and(|joint| !jaw.range.admits(*joint))
            {
                return Err(DamiaoChainError::JawCommandOutsideWindow(jaw.id));
            }
        }
        check_reach(
            &self.axes,
            &self.commandable,
            self.last_observed().as_deref(),
            joints,
        )?;
        let targets: Axes<f64> = self
            .motors
            .iter()
            .zip(joints)
            .map(|(motor, joint)| motor.axis.actuator_from_joint(*joint))
            .collect();
        // Each axis' feed-forward in the motor's coordinates, and what that is at the joint.
        let stands = self.feedback().ok();
        let mut sent: Axes<(f64, f64)> = Axes::new();
        let mut applied: Axes<Feedforward> = Axes::new();
        for index in 0..self.motors.len() {
            let wanted = feedforward.map_or(Feedforward::default(), |all| all[index]);
            let (frame, at_joint) = match compliant.and_then(|all| all[index]) {
                Some(CompliantCommand::Torque { torque, .. }) => {
                    self.compliant_feedforward(index, torque, torque)
                }
                Some(CompliantCommand::Guided { .. } | CompliantCommand::SoftLimit { .. }) => {
                    self.compliant_feedforward(index, wanted.torque, wanted.gravity)
                }
                Some(CompliantCommand::Released) => {
                    return Err(DamiaoChainError::ReleasedControl { axis: index });
                }
                None => self.actuator_feedforward(
                    index,
                    targets[index],
                    stands
                        .as_ref()
                        .map(|feedback| f64::from(feedback[index].position)),
                    wanted,
                ),
            };
            sent.push(frame);
            applied.push(at_joint);
        }
        let mut frames: Axes<CanFrame> = Axes::new();
        let mut residuals: Axes<MitResidual> = Axes::new();
        for (index, motor) in self.motors.iter().enumerate() {
            let (dq, tau) = sent[index];
            let (kp, kd) = match compliant.and_then(|all| all[index]) {
                Some(
                    CompliantCommand::Torque { damping, .. }
                    | CompliantCommand::Guided { damping }
                    | CompliantCommand::SoftLimit { damping, .. },
                ) => {
                    let gain = motor.axis.actuator_from_joint(motor.axis.zero + 1.0);
                    (0.0, damping / (gain * gain))
                }
                Some(CompliantCommand::Released) => {
                    return Err(DamiaoChainError::ReleasedControl { axis: index });
                }
                None => (motor.kp, motor.kd),
            };
            let (mut frame, mut residual) =
                self.control
                    .mit_frame(self.ids[index], kp, kd, targets[index], dq, tau)?;
            if self.jaw_turn_guards.iter().any(|jaw| jaw.index == index) {
                let code = u16::from_be_bytes([frame.data[0], frame.data[1]]);
                let inside = motor.guarded_jaw_code(code)?;
                if inside != code {
                    frame.data[..2].copy_from_slice(&inside.to_be_bytes());
                    // Do not diffuse the rejected position error into the next frame.
                    residual[0] = 0.0;
                }
            }
            frames.push(frame);
            residuals.push(residual);
        }
        if !self.enabled {
            self.arm_and_enable()?;
        }
        // Driven now: no motor is held where a stop left it.
        self.holding.fill(None);
        self.command_readings = None;
        let group_size = self.control.port().batch_capacity().get();
        let guards = &mut self.jaw_turn_guards;
        phase_groups_into(
            &mut self.control,
            &self.every_feedback,
            Wait::Tick,
            group_size,
            |control, start, end| {
                inspect_driven_jaws(guards, control)?;
                Ok(control.port_mut().send_batch(&frames[start..end])?)
            },
            &mut self.tick,
        );
        observe_jaws(&mut self.jaw_turn_guards, &self.control, &self.tick);
        if let Some(failure) = self.tick.failure.take() {
            return Err(failure.into());
        }
        // Recorded only once every frame went out. A phase that failed part way leaves every
        // motor's residuals as they were, those whose frame went out too: their next frame
        // repeats at most half a code of error, once.
        self.applied.copy_from_slice(&applied);
        for (id, residual) in self.ids.iter().zip(residuals.iter()) {
            self.control.set_mit_residual(*id, *residual)?;
        }
        self.expect_answered(&self.tick, MotorState::Enabled)?;
        inspect_driven_jaws(&mut self.jaw_turn_guards, &self.control)?;
        let feedback = self.feedback()?;
        let mut observed: Axes<f64> = Axes::new();
        let mut readings: Axes<AxisReading> = Axes::new();
        for (index, (motor, answer)) in self.motors.iter().zip(feedback.iter()).enumerate() {
            // A motor whose answer missed the phase is data, not a failure: NaN observed, its
            // reading missing (stale once it ever answered). Its late answer is decoded at the
            // next phase's drain, so its position is never lost, only not vouched for now.
            if let Some(received) = self.tick.received[index] {
                let position = motor.axis.joint_from_actuator(f64::from(answer.position));
                observed.push(position);
                readings.push(AxisReading::Fresh { position, received });
            } else {
                observed.push(f64::NAN);
                readings.push(AxisReading::Missing(if self.tick.before[index] > 0 {
                    MissingReason::Stale
                } else {
                    MissingReason::Timeout
                }));
            }
        }
        self.command_readings = Some(readings);
        Ok(Receipt {
            evidence: Evidence::BusObservedComplete,
            observed,
            feedback,
        })
    }

    fn stop_frame(&self, index: usize, at: f64, tau: f64) -> Result<CanFrame, DmCanError> {
        let id = self.ids[index];
        let motor = &self.motors[index];
        let (mut frame, _) = self
            .control
            .mit_frame(id, motor.kp, motor.kd, at, 0.0, tau)?;
        if self.jaw_turn_guards.iter().any(|jaw| jaw.index == index) {
            // Repeat the exact accepted feedback code in a brake or stop Hold.
            // A residual from the preceding command must not move this target.
            let pmax = self.control.motor(id)?.limit_param[0];
            let measured = float_to_uint(at, -pmax, pmax, 16)?;
            frame.data[..2].copy_from_slice(&measured.to_be_bytes());
        }
        Ok(frame)
    }

    /// Brake a body that may be moving before a stop disables it: each motor is sent an MIT
    /// frame holding where it last answered, at its own `kp` and `kd`, with no planned velocity
    /// and the feed-forward torque it was last sent (the gravity it carries), every
    /// [`BRAKE_PERIOD`] until every joint that answers is slower than [`BRAKE_STILL`], for at
    /// most `BRAKE_TIME / BRAKE_PERIOD` phases. A held position stops a joint within its
    /// momentum ceiling ([`ActuatorChain::tracking_ceilings`]). A motor that does not answer
    /// is not waited for, and the others are still braked; a link that fails, or a body with no
    /// motor answering, ends the brake at once: the stop disables as it always did, and a dead
    /// link ends limp by the motors' own watchdog.
    fn brake(&mut self) {
        let Ok(feedback) = self.feedback() else {
            return;
        };
        // A body every motor last reported still needs no brake: the stop is the vendor's.
        let all = vec![true; self.ids.len()];
        if self.still(&feedback, &all) {
            return;
        }
        let mut frames: Axes<CanFrame> = Axes::new();
        for (index, (motor, answer)) in self.motors.iter().zip(feedback.iter()).enumerate() {
            if let Some(guard) = self
                .jaw_turn_guards
                .iter_mut()
                .find(|jaw| jaw.index == index)
                && !guard.accepts_hold(&self.control)
            {
                // Guarded dispatch below never sends this slot.
                frames.push(CanFrame::default());
                continue;
            }
            let hold = f64::from(answer.position);
            if !hold.is_finite() {
                return;
            }
            // The gravity torque the joint was last sent, kept: a brake that dropped it would let a
            // loaded joint sag while it brakes. The rest of the feed-forward (inertia, friction
            // in the direction of motion) is not: it would push a stopping joint on.
            let gain = motor.axis.actuator_from_joint(motor.axis.zero + 1.0);
            let tau = self.applied[index].gravity / gain;
            match self.stop_frame(index, hold, tau) {
                Ok(frame) => frames.push(frame),
                Err(_) => return,
            }
        }
        let group_size = self.control.port().batch_capacity().get();
        let phases = BRAKE_TIME.as_millis() / BRAKE_PERIOD.as_millis();
        for phase in 0..phases {
            if self.jaw_turn_guards.is_empty() {
                phase_groups_into(
                    &mut self.control,
                    &self.every_feedback,
                    Wait::Tick,
                    group_size,
                    |control, start, end| Ok(control.port_mut().send_batch(&frames[start..end])?),
                    &mut self.tick,
                );
            } else {
                let guards = &mut self.jaw_turn_guards;
                phase_into(
                    &mut self.control,
                    &self.every_feedback,
                    Wait::Tick,
                    |control, index, request| {
                        if guards
                            .iter_mut()
                            .find(|jaw| jaw.index == index)
                            .is_some_and(|guard| {
                                guard.disabled_in_brake |= !guard.accepts_hold(control)
                                    || frames[index] == CanFrame::default();
                                guard.disabled_in_brake
                            })
                            || frames[index] == CanFrame::default()
                        {
                            control.send_command(request.bus_id, MotorCommand::Disable)
                        } else {
                            Ok(control.port_mut().send(&frames[index])?)
                        }
                    },
                    &mut self.tick,
                );
                observe_jaws(guards, &self.control, &self.tick);
            }
            // A failing link ends the brake: the stop disables at once.
            if self.tick.failure.take().is_some() {
                return;
            }
            // A motor that does not answer is not waited for: the others are still braked, and
            // the brake ends when every one that answers is still.
            let answering: Vec<bool> = (0..self.ids.len())
                .map(|index| self.tick.answered(index))
                .collect();
            if !answering.iter().any(|answered| *answered) {
                return;
            }
            let Ok(feedback) = self.feedback() else {
                return;
            };
            if self.still(&feedback, &answering) || phase + 1 == phases {
                return;
            }
            self.control.port_mut().sleep(BRAKE_PERIOD);
        }
    }

    /// Each motor's hold frame and its feed-forward at the joint, where `rests` holds it and it
    /// was `under_torque`: one MIT frame at where it stands once the brake ended (a held motor
    /// is held exactly there), zero velocity, its gravity torque bounded as a command's
    /// feed-forward is. `None` for every motor released, and for one with no position known.
    fn hold_frames(
        &mut self,
        rests: &[Rest],
        under_torque: &[bool],
    ) -> Vec<Option<(CanFrame, Feedforward)>> {
        let stands = self.feedback().ok();
        let mut holds: Vec<Option<(CanFrame, Feedforward)>> = vec![None; self.ids.len()];
        for (index, torque) in under_torque.iter().enumerate() {
            let Some(Rest::Hold { gravity }) = rests.get(index).copied() else {
                continue;
            };
            if let Some(guard) = self
                .jaw_turn_guards
                .iter_mut()
                .find(|jaw| jaw.index == index)
                && !guard.accepts_hold(&self.control)
            {
                continue;
            }
            // A motor already holding keeps its hold where it first stopped: re-targeting it
            // at where it sagged to since would ratchet it down a little at every re-stop (the
            // refute of 2026-11-03, when another joint is released).
            if let Some(frame) = self.holding[index] {
                holds[index] = Some((frame, self.applied[index]));
                continue;
            }
            let Some(at) = stands
                .as_ref()
                .map(|feedback| f64::from(feedback[index].position))
                .filter(|at| *torque && at.is_finite())
            else {
                continue;
            };
            let ((_, tau), applied) = self.actuator_feedforward(
                index,
                at,
                None,
                Feedforward {
                    velocity: 0.0,
                    torque: gravity,
                    gravity,
                },
            );
            if let Ok(frame) = self.stop_frame(index, at, tau) {
                holds[index] = Some((frame, applied));
            }
        }
        holds
    }

    /// What each motor's answer to its stop proves: released (disabled), held (an answer to
    /// its hold with no fault), or unproven.
    fn stop_report(
        &self,
        answered: &[bool],
        holds: &[Option<(CanFrame, Feedforward)>],
    ) -> StopReport {
        let mut report = StopReport::default();
        for (index, bus_id) in self.ids.iter().copied().enumerate() {
            let state = self
                .control
                .motor(bus_id)
                .map(|motor| MotorState::from_err(motor.get_error()));
            if let (true, Ok(MotorState::Fault(code))) = (answered[index], &state) {
                report.faults.push((bus_id, *code));
                report.unproven.push(bus_id);
                continue;
            }
            let holding = holds[index].is_some();
            if holding
                && self.jaw_turn_guards.iter().any(|guard| {
                    guard.index == index
                        && (guard.outside_window
                            || guard
                                .accepted
                                .is_none_or(|at| at.elapsed() > JAW_FEEDBACK_MAX_AGE))
                })
            {
                report.unproven.push(bus_id);
                continue;
            }
            match (answered[index], state) {
                // Answered enabled; or, firmware that never reports its enable state, answered
                // with no fault; or sent its hold and silent at the stop (the second refute of
                // 2026-11-03: one missed answer dropped it), kept holding with its frame re-sent
                // until it answers or its caller's silence bound releases it.
                (true, Ok(MotorState::Enabled)) | (false, _) if holding => {
                    report
                        .held
                        .push(sx_embodiment_drivers::Motor::of(&self.motors[index].axis));
                }
                (true, Ok(MotorState::Disabled))
                    if holding && !self.motors[index].reports_enable_state =>
                {
                    report
                        .held
                        .push(sx_embodiment_drivers::Motor::of(&self.motors[index].axis));
                }
                (true, Ok(MotorState::Disabled)) if !holding => {}
                (true, Ok(MotorState::Enabled))
                    if !holding && !self.motors[index].reports_enable_state =>
                {
                    report.unobserved.push(bus_id);
                }
                _ => report.unproven.push(bus_id),
            }
        }
        report
    }

    /// Confirm held motors after the release phase. A jaw may have changed
    /// encoder turns while draining the bus, so recheck it before sending.
    fn confirm_holds(
        &mut self,
        holds: &mut [Option<(CanFrame, Feedforward)>],
        answered: &mut [bool],
    ) {
        let held: Vec<usize> = (0..self.ids.len())
            .filter(|index| holds[*index].is_some())
            .collect();
        if !held.is_empty() {
            let ids: Vec<u16> = held.iter().map(|index| self.ids[*index]).collect();
            let frames: Vec<CanFrame> = held
                .iter()
                .filter_map(|index| holds[*index].map(|(frame, _)| frame))
                .collect();
            let guards = &mut self.jaw_turn_guards;
            let mut disabled = vec![false; held.len()];
            let asked = phase(
                &mut self.control,
                &every(&ids, Awaits::Feedback),
                FEEDBACK_WAIT,
                |control, slot, request| {
                    disabled[slot] = guards
                        .iter_mut()
                        .find(|jaw| jaw.index == held[slot])
                        .is_some_and(|jaw| !jaw.accepts_hold(control));
                    if disabled[slot] {
                        control.send_command(request.bus_id, MotorCommand::Disable)
                    } else {
                        Ok(control.port_mut().send(&frames[slot])?)
                    }
                },
            );
            for (slot, index) in held.iter().copied().enumerate() {
                answered[index] = asked.drained && asked.answered(slot);
                if let Some(guard) = guards.iter_mut().find(|jaw| jaw.index == index) {
                    guard.accepted = asked.received[slot].filter(|_| asked.drained);
                    let acceptable = guard.accepts_hold(&self.control);
                    if disabled[slot] {
                        // Report release only when this position-free disable was answered.
                        holds[index] = None;
                        self.holding[index] = None;
                        self.applied[index] = Feedforward::default();
                    } else if !acceptable {
                        // A fresh Enabled reply outside the hold range is not evidence of
                        // a hold. Keep its actual answer for fault reporting and drop it.
                        guard.accepted = None;
                    }
                }
            }
        }
    }

    /// A stop leaving each motor as `rests` says (a missing rest releases): the brake, then a
    /// disable phase to every motor released, up to [`STOP_ATTEMPTS`] times while the link
    /// fails, a refresh to any that stayed silent, and one hold phase to every motor held.
    ///
    /// A link that failed mid-operation (the station's run 11 on 2026-10-26: the CAN link
    /// failed during a return, and one disable phase on the failing link left every motor
    /// unproven and enabled until its watchdog latched 0xD) is not given up on after one
    /// phase: each attempt drains the link again and sends the disable to every motor not yet
    /// proven disabled.
    fn settle(&mut self, rests: &[Rest]) -> StopReport {
        self.command_readings = None;
        for guard in &mut self.jaw_turn_guards {
            guard.disabled_in_brake = false;
        }
        let was_enabled = self.enabled;
        let under_torque: Vec<bool> = self
            .holding
            .iter()
            .map(|held| was_enabled || held.is_some())
            .collect();
        if under_torque.iter().any(|torque| *torque) {
            self.brake();
        }
        let mut holds = self.hold_frames(rests, &under_torque);
        self.enabled = false;
        for (index, hold) in holds.iter().enumerate() {
            self.holding[index] = hold.map(|(frame, _)| frame);
            self.applied[index] = hold.map(|(_, applied)| applied).unwrap_or_default();
        }
        let mut answered = vec![false; self.ids.len()];
        // A held motor is not disabled: it is proven by its answer to the hold below.
        let released: Vec<usize> = (0..self.ids.len())
            .filter(|index| holds[*index].is_none())
            .collect();
        let mut drained = false;
        for _ in 0..STOP_ATTEMPTS {
            let pending: Vec<usize> = released.iter().copied().filter(|i| !answered[*i]).collect();
            if pending.is_empty() {
                break;
            }
            let ids: Vec<u16> = pending.iter().map(|index| self.ids[*index]).collect();
            // Only answers to the disable frames count: whatever is already on the link (a
            // late answer to the last command) is decoded before the phase's frames are sent.
            let disabled = phase(
                &mut self.control,
                &every(&ids, Awaits::Feedback),
                FEEDBACK_WAIT,
                |control, _, request| control.send_command(request.bus_id, MotorCommand::Disable),
            );
            drained |= disabled.drained;
            for (slot, index) in pending.into_iter().enumerate() {
                answered[index] = disabled.drained && disabled.answered(slot);
            }
            // Only a link that failed is tried again; a motor that is merely silent on a
            // working link gets the refresh below, as the vendor's driver does.
            if disabled.drained && disabled.failure.is_none() {
                break;
            }
        }
        let silent: Vec<usize> = released.iter().copied().filter(|i| !answered[*i]).collect();
        if drained && !silent.is_empty() {
            let ids: Vec<u16> = silent.iter().map(|index| self.ids[*index]).collect();
            let asked = phase(
                &mut self.control,
                &every(&ids, Awaits::Feedback),
                FEEDBACK_WAIT,
                |control, _, request| control.send_refresh(request.bus_id),
            );
            for (slot, index) in silent.into_iter().enumerate() {
                answered[index] = asked.drained && asked.answered(slot);
            }
        }
        self.confirm_holds(&mut holds, &mut answered);
        let report = self.stop_report(&answered, &holds);
        // A motor meant to hold that answered with a fault is not left holding: its hold is
        // never re-sent, and it is sent the disable (it is unproven). A silent one is kept.
        let dropped: Vec<u16> = (0..self.ids.len())
            .filter(|index| holds[*index].is_some() && !report.holds(&self.motors[*index].axis))
            .map(|index| self.ids[index])
            .collect();
        if !dropped.is_empty() {
            for (index, id) in self.ids.iter().enumerate() {
                if dropped.contains(id) {
                    self.holding[index] = None;
                    self.applied[index] = Feedforward::default();
                }
            }
            let _ = phase(
                &mut self.control,
                &every(&dropped, Awaits::Feedback),
                FEEDBACK_WAIT,
                |control, _, request| control.send_command(request.bus_id, MotorCommand::Disable),
            );
        }
        self.stop_pending = !report.is_proven();
        report
    }

    /// Whether every motor `counted` answers reports its joint slower than [`BRAKE_STILL`].
    fn still(&self, feedback: &[MotorFeedback], counted: &[bool]) -> bool {
        self.motors
            .iter()
            .zip(feedback)
            .zip(counted)
            .filter(|(_, counted)| **counted)
            .all(|((motor, answer), _)| {
                let gain = motor.axis.actuator_from_joint(motor.axis.zero + 1.0).abs();
                f64::from(answer.velocity).abs() / gain < BRAKE_STILL
            })
    }

    /// The limit row each motor reported at open, in native state order.
    #[must_use]
    pub fn limits(&self) -> &[MotorLimits] {
        &self.limits
    }

    /// Each motor's latest answer, as cached from its last feedback frame.
    ///
    /// # Errors
    ///
    /// Never for a chain that opened; the lookup is by the chain's own ids.
    pub fn feedback(&self) -> Result<Axes<MotorFeedback>, DamiaoChainError> {
        self.motors
            .iter()
            .map(|motor| {
                let bus_id = motor.axis.binding.bus_id;
                let cached = self.control.motor(bus_id)?;
                Ok(MotorFeedback {
                    bus_id,
                    state: MotorState::from_err(cached.get_error()),
                    position: cached.get_position(),
                    velocity: cached.get_velocity(),
                    torque: cached.get_torque(),
                    mos_celsius: cached.state_t_mos,
                    rotor_celsius: cached.state_t_rotor,
                    drive_share: None,
                })
            })
            .collect()
    }

    #[must_use]
    pub const fn port(&self) -> &P {
        self.control.port()
    }

    /// Whether motor `index`'s answered state is `expected`, or (where its firmware does not
    /// report its enable state) any state but a fault.
    fn in_state(&self, index: usize, state: MotorState, expected: MotorState) -> bool {
        state == expected
            || (!self.motors[index].reports_enable_state
                && matches!(state, MotorState::Enabled | MotorState::Disabled))
    }

    /// Require every motor that answered `phase` (one request per motor, in native state
    /// order) to report `expected`, and at least one to have answered: a motor that missed the
    /// deadline is the caller's data, a bus where none answered is [`DamiaoChainError::Silent`].
    fn expect_answered(&self, phase: &Phase, expected: MotorState) -> Result<(), DamiaoChainError> {
        if !(0..self.ids.len()).any(|index| phase.answered(index)) {
            return Err(DamiaoChainError::Silent(self.ids[0]));
        }
        for (index, bus_id) in self.ids.iter().copied().enumerate() {
            if !phase.answered(index) {
                continue;
            }
            let state = MotorState::from_err(self.control.motor(bus_id)?.get_error());
            if !self.in_state(index, state, expected) {
                return Err(DamiaoChainError::UnexpectedState {
                    bus_id,
                    state,
                    expected,
                });
            }
        }
        Ok(())
    }

    /// Require every motor to have answered `phase` (one request per motor, in native state
    /// order) and to report `expected`.
    fn expect_all(&self, phase: &Phase, expected: MotorState) -> Result<(), DamiaoChainError> {
        for (index, bus_id) in self.ids.iter().copied().enumerate() {
            if !phase.answered(index) {
                return Err(DamiaoChainError::Silent(bus_id));
            }
            let state = MotorState::from_err(self.control.motor(bus_id)?.get_error());
            if !self.in_state(index, state, expected) {
                return Err(DamiaoChainError::UnexpectedState {
                    bus_id,
                    state,
                    expected,
                });
            }
        }
        Ok(())
    }
}

#[allow(clippy::cast_possible_truncation)]
fn narrow(value: f64) -> f32 {
    value as f32
}

pub(crate) fn validate(motor: &DamiaoAxis, ids: &mut Vec<u16>) -> Result<(), DamiaoChainError> {
    let binding = motor.axis.binding;
    let bus_id = binding.bus_id;
    let Some(model) = motor_type(binding.model).filter(|_| binding.bus == DAMIAO_CAN) else {
        return Err(DamiaoChainError::Unqualified(bus_id));
    };
    for id in [bus_id, motor.master_id] {
        if id == 0 || id > MAX_MOTOR_ID || ids.contains(&id) {
            return Err(DamiaoChainError::Ids(bus_id));
        }
        ids.push(id);
    }
    if !((0.0..=KP_MAX).contains(&motor.kp) && (0.0..=KD_MAX).contains(&motor.kd)) {
        return Err(DamiaoChainError::Gains(bus_id));
    }
    if !(motor.coast > 0.0 && motor.coast <= BRISK_COAST) {
        return Err(DamiaoChainError::Coast(bus_id));
    }
    if motor
        .can_timeout
        .is_some_and(|timeout| timeout_counts(timeout).is_none())
    {
        return Err(DamiaoChainError::TimeoutRange(bus_id));
    }
    let q_max = model.limit_param()[0];
    let range = motor.commandable();
    if !(motor.motor_lower.is_finite()
        && motor.motor_upper.is_finite()
        && -q_max <= motor.motor_lower
        && motor.motor_lower < motor.motor_upper
        && motor.motor_upper <= q_max
        && range.lower < range.upper)
    {
        return Err(DamiaoChainError::MotorRange(bus_id));
    }
    Ok(())
}

impl<P: CanPort> ActuatorChain for DamiaoChain<P> {
    type Error = DamiaoChainError;
    type Feedback = MotorFeedback;

    /// Each axis's ceiling from its MIT gains, at the joint (`kp` and `kd` scale by the drive's
    /// gain `g` squared):
    ///
    /// - the speed `(MAX_COAST + MAX_LAG) kp / kd` above which the capped planned velocity
    ///   lags the joint more than [`MAX_LAG`];
    /// - where the bindings carry the inertia `J` the joint moves, the speed
    ///   `MAX_COAST sqrt(kp / J)`: a stalled host leaves the motor holding its last position,
    ///   a spring that stops a joint moving at `v` within `v sqrt(J / kp)`, so its momentum
    ///   carries it at most [`MAX_COAST`] past (the shoulders at kp 61 on about 0.4 kg m^2
    ///   coasted 0.58 rad from their rated 10.47 rad/s in the MIT simulation; refute
    ///   2026-10-30), and no faster than the motor's peak torque decelerates it within
    ///   [`MAX_COAST`], `sqrt(2 MAX_COAST peak / J)`, where a stiffer spring would saturate;
    /// - the acceleration `kp MAX_LAG / J`, whose inertial torque the position term gives
    ///   within [`MAX_LAG`]: braking harder overshoots and rings (the shoulders' kd 1.09 damps
    ///   their arm at a damping ratio near 0.1);
    /// - and the rise time `sqrt(J / kp)`, the PD's natural period over 2 pi: every motion's
    ///   acceleration rises and falls no faster than over it (`sx_embodiment_drivers::jerk`;
    ///   12-200 ms on the static upper body, the shoulders 83 ms).
    ///
    /// Re-tuned gains lift every one of these. An axis with no damping limits nothing.
    fn tracking_ceilings(&self) -> Vec<(usize, sx_embodiment_drivers::TrackingCeiling)> {
        self.motors
            .iter()
            .enumerate()
            .filter(|(_, motor)| motor.kd > 0.0)
            .map(|(index, motor)| {
                let axis = &motor.axis;
                let gain = axis.actuator_from_joint(axis.zero + 1.0);
                let kp = motor.kp * gain * gain;
                let inertia = axis.motion.inertia;
                // The ceilings are Standard's at every coast bound: a wider bound carries more of
                // the planned velocity, never a faster joint (BRISK_COAST).
                let coast = MAX_COAST;
                let lag = (coast + MAX_LAG) * motor.kp / motor.kd;
                // The held position stops the joint like a spring, until its torque saturates at
                // the motor's peak: then no faster than the peak decelerates within MAX_COAST.
                let peak = axis.binding.model.rating().peak_torque_nm * gain.abs();
                let momentum = if inertia > 0.0 {
                    (coast * (kp / inertia).sqrt()).min((2.0 * coast * peak / inertia).sqrt())
                } else {
                    f64::INFINITY
                };
                (
                    index,
                    sx_embodiment_drivers::TrackingCeiling {
                        speed: lag.min(momentum),
                        acceleration: (inertia > 0.0).then(|| kp * MAX_LAG / inertia),
                        // The PD's own response time, `sqrt(J / kp)`: an acceleration that
                        // rises faster than this is a step to the joint, and it rings.
                        rise_s: (inertia > 0.0 && kp > 0.0).then(|| (inertia / kp).sqrt()),
                    },
                )
            })
            .collect()
    }

    fn axes(&self) -> &[BoundAxis] {
        &self.axes
    }

    fn commandable(&self) -> &[CommandRange] {
        &self.commandable
    }

    /// One refresh phase: drain older answers, request status from every motor with the
    /// vendor's `0xCC` operation, and read the answers. A motor that answered since its frame
    /// was sent is fresh, faulted when it reports a fault code or a state contradicting the
    /// chain's; one that did not is stale (or, never having answered, timed out); a link that
    /// failed is unavailable for every motor it could not reach.
    fn read_positions(&mut self) -> Axes<AxisReading> {
        phase_into(
            &mut self.control,
            &self.every_feedback,
            Wait::Tick,
            |control, _, request| control.send_refresh(request.bus_id),
            &mut self.tick,
        );
        observe_jaws(&mut self.jaw_turn_guards, &self.control, &self.tick);
        let asked = &self.tick;
        let link_failed = asked.failure.is_some();
        (0..self.ids.len())
            .map(|index| {
                let expected = if self.enabled || self.holding[index].is_some() {
                    MotorState::Enabled
                } else {
                    MotorState::Disabled
                };
                let Ok(cached) = self.control.motor(self.ids[index]) else {
                    return AxisReading::Missing(MissingReason::Unavailable);
                };
                let Some(at) = asked.received[index] else {
                    return AxisReading::Missing(if asked.sent[index].is_none() || link_failed {
                        MissingReason::Unavailable
                    } else if asked.before[index] > 0 {
                        MissingReason::Stale
                    } else {
                        MissingReason::Timeout
                    });
                };
                let code = cached.get_error();
                if !self.in_state(index, MotorState::from_err(code), expected) {
                    return AxisReading::Faulted(code);
                }
                if self
                    .jaw_turn_guards
                    .iter()
                    .any(|guard| guard.index == index && guard.outside_window)
                {
                    return AxisReading::Missing(MissingReason::Corrupt);
                }
                AxisReading::Fresh {
                    position: self.motors[index]
                        .axis
                        .joint_from_actuator(f64::from(cached.get_position())),
                    received: at,
                }
            })
            .collect()
    }

    fn command_with(
        &mut self,
        joints: &[f64],
        feedforward: &[Feedforward],
    ) -> Result<Receipt<MotorFeedback>, DamiaoChainError> {
        DamiaoChain::command_with(self, joints, feedforward)
    }

    fn validate_compliant(
        &self,
        joints: &[f64],
        feedforward: &[Feedforward],
        compliant: &[Option<CompliantCommand>],
    ) -> Result<(), CompliantError<Self::Error>> {
        check_compliant(self.motors.len(), joints, feedforward, compliant)?;
        check_reach(
            &self.axes,
            &self.commandable,
            self.last_observed().as_deref(),
            joints,
        )
        .map_err(|error| CompliantError::Driver(error.into()))?;
        if self.stop_pending {
            return Err(CompliantError::Driver(DamiaoChainError::StopPending));
        }
        for (index, wanted) in compliant.iter().enumerate() {
            let Some(wanted) = wanted else {
                continue;
            };
            let (torque, gravity, damping) = match *wanted {
                CompliantCommand::Torque { torque, damping } => (torque, torque, damping),
                CompliantCommand::Guided { damping }
                | CompliantCommand::SoftLimit { damping, .. } => (
                    feedforward[index].torque,
                    feedforward[index].gravity,
                    damping,
                ),
                CompliantCommand::Released => {
                    return Err(CompliantError::Unsupported { axis: index });
                }
            };
            let motor = &self.motors[index];
            let gain = motor.axis.actuator_from_joint(motor.axis.zero + 1.0);
            let kd = damping / (gain * gain);
            let configured = self.feedforward_limits[index].torque;
            let limit = f64::from(self.limits[index].t_max) * gain.abs();
            let effort = torque.abs().max(gravity.abs());
            let damping_ok = if motor.axis.is_b601_jaw() {
                (0.0..=5.0).contains(&kd)
                    && float_to_uint(kd, 0.0, 5.0, 12).is_ok_and(|code| code > 0)
            } else {
                (5.0 / 4095.0..=5.0).contains(&kd)
            };
            if !damping_ok
                || configured.is_none_or(|bound| bound <= 0.0 || effort > bound)
                || effort > limit
                || self
                    .tick
                    .received
                    .get(index)
                    .copied()
                    .flatten()
                    .is_none_or(|at| at.elapsed() > Duration::from_millis(50))
            {
                return Err(CompliantError::Invalid { axis: index });
            }
            let cached = self
                .control
                .motor(self.ids[index])
                .map_err(|_| CompliantError::Invalid { axis: index })?;
            let expected = if self.enabled || self.holding[index].is_some() {
                MotorState::Enabled
            } else {
                MotorState::Disabled
            };
            let position = motor
                .axis
                .joint_from_actuator(f64::from(cached.get_position()));
            let range = self.commandable[index];
            let tolerated_closure = position < 0.0
                && motor.axis.b601_closed_jaw_position(position) == 0.0
                && range.admits(joints[index])
                && torque >= 0.0
                && gravity >= 0.0;
            #[allow(clippy::float_cmp)] // The command must name the exact assigned boundary.
            let position_ok = match *wanted {
                CompliantCommand::SoftLimit { range: wall, .. } => {
                    // Only a running motor can use the wall. Recheck the caller's direction
                    // against the driver's own fresh encoder before any frame is sent.
                    self.enabled
                        && position.is_finite()
                        && range.admits(wall.lower)
                        && range.admits(wall.upper)
                        && ((position <= wall.lower
                            && joints[index] == wall.lower
                            && torque >= feedforward[index].gravity)
                            || (position >= wall.upper
                                && joints[index] == wall.upper
                                && torque <= feedforward[index].gravity))
                }
                _ => range.admits(position) || tolerated_closure,
            };
            if !self.in_state(index, MotorState::from_err(cached.get_error()), expected)
                || !position_ok
            {
                return Err(CompliantError::Invalid { axis: index });
            }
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
        self.drive_control(joints, Some(feedforward), Some(compliant))
            .map_err(CompliantError::Driver)
    }

    fn set_feedforward_limits(
        &mut self,
        limits: &[FeedforwardLimit],
    ) -> Result<(), DamiaoChainError> {
        DamiaoChain::set_feedforward_limits(self, limits)
    }

    fn command(&mut self, joints: &[f64]) -> Result<Receipt<MotorFeedback>, DamiaoChainError> {
        self.drive(joints, None)
    }

    fn command_readings(&self) -> Option<Axes<AxisReading>> {
        self.command_readings
    }

    fn heed_stop(&mut self, stop: Arc<AtomicBool>) {
        self.stop = stop;
    }

    /// A disable phase to every motor, again to any that did not answer while the link
    /// failed, up to [`STOP_ATTEMPTS`] times, then a refresh phase to any that stayed silent.
    ///
    /// A link that failed mid-operation (the station's run 11 on 2026-10-26: the CAN link
    /// failed during a return, and one disable phase on the failing link left every motor
    /// unproven and enabled until its watchdog latched 0xD) is not given up on after one
    /// phase: each attempt drains the link again and sends the disable to every motor not yet
    /// proven disabled.
    fn stop(&mut self) -> StopReport {
        let release = vec![Rest::Release; self.ids.len()];
        self.settle(&release)
    }

    /// The stop above for every motor `rests` releases; each it holds, and that was under
    /// torque (enabled, or held by an earlier stop), is sent one MIT frame at where it stands
    /// once the brake ends, zero velocity, its gravity torque bounded as a command's
    /// feed-forward is, and named held when it answers with no fault.
    fn stop_holding(&mut self, rests: &[Rest]) -> StopReport {
        self.settle(rests)
    }

    /// One phase: each held motor its hold frame again, every other motor a status refresh,
    /// every answer read as a command's are. Nothing moves; a motor that faults or is silent is
    /// the caller's to release.
    fn keep_holding(&mut self) -> Result<Receipt<MotorFeedback>, DamiaoChainError> {
        let holding = &self.holding;
        let guards = &mut self.jaw_turn_guards;
        phase_into(
            &mut self.control,
            &self.every_feedback,
            Wait::Tick,
            |control, index, request| match holding[index] {
                Some(_)
                    if guards
                        .iter_mut()
                        .find(|jaw| jaw.index == index)
                        .is_some_and(|guard| !guard.accepts_hold(control)) =>
                {
                    control.send_command(request.bus_id, MotorCommand::Disable)
                }
                Some(frame) => Ok(control.port_mut().send(&frame)?),
                None => control.send_refresh(request.bus_id),
            },
            &mut self.tick,
        );
        observe_jaws(guards, &self.control, &self.tick);
        self.command_readings = None;
        inspect_fresh_jaws(guards, &self.control)?;
        if let Some(failure) = self.tick.failure.take() {
            // Every axis of a failed link is unread: the caller's silence rule releases them.
            self.command_readings = Some(
                (0..self.ids.len())
                    .map(|_| AxisReading::Missing(MissingReason::Unavailable))
                    .collect(),
            );
            return Err(failure.into());
        }
        let feedback = self.feedback()?;
        let mut observed: Axes<f64> = Axes::new();
        let mut readings: Axes<AxisReading> = Axes::new();
        for (index, (motor, answer)) in self.motors.iter().zip(feedback.iter()).enumerate() {
            let Some(received) = self.tick.received[index] else {
                observed.push(f64::NAN);
                readings.push(AxisReading::Missing(if self.tick.before[index] > 0 {
                    MissingReason::Stale
                } else {
                    MissingReason::Timeout
                }));
                continue;
            };
            // An enabled chain's motors answer enabled (a command took the hold up), as a held
            // motor does; only a released one answers disabled.
            let expected = if self.enabled || self.holding[index].is_some() {
                MotorState::Enabled
            } else {
                MotorState::Disabled
            };
            if self.in_state(index, answer.state, expected) {
                let position = motor.axis.joint_from_actuator(f64::from(answer.position));
                observed.push(position);
                readings.push(AxisReading::Fresh { position, received });
            } else {
                observed.push(f64::NAN);
                readings.push(AxisReading::Faulted(match answer.state {
                    MotorState::Fault(code) => code,
                    MotorState::Enabled => 1,
                    MotorState::Disabled | MotorState::Unavailable => 0,
                }));
            }
        }
        self.command_readings = Some(readings);
        Ok(Receipt {
            evidence: Evidence::BusObservedComplete,
            observed,
            feedback,
        })
    }

    /// The longest [`ActuatorChain::stop`] takes on this chain, from its own constants: the
    /// brake ([`BRAKE_TIME`], and a phase per [`BRAKE_PERIOD`]), then [`STOP_ATTEMPTS`]
    /// disable phases and a refresh phase, each a frame per motor that may wait the link's own
    /// allowance for queue room (`CanPort::frame_allowance`), then the answer wait and one more
    /// allowance.
    fn stop_budget(&self) -> Duration {
        let motors = u32::try_from(self.motors.len()).unwrap_or(u32::MAX);
        let frame = self.control.port().frame_allowance();
        let one = frame * motors + FEEDBACK_WAIT + frame;
        // The brake's phases, each its frames and answer wait, and the waits between them.
        let brakes = u32::try_from(BRAKE_TIME.as_millis() / BRAKE_PERIOD.as_millis()).unwrap_or(30);
        BRAKE_TIME + one * brakes + one * u32::try_from(STOP_ATTEMPTS + 1).unwrap_or(4)
    }

    /// Every motor's latest answered position, in joint coordinates: from open, each stop and
    /// each command.
    fn last_observed(&self) -> Option<Axes<f64>> {
        let feedback = self.feedback().ok()?;
        Some(
            self.motors
                .iter()
                .zip(feedback)
                .map(|(motor, answer)| motor.axis.joint_from_actuator(f64::from(answer.position)))
                .collect(),
        )
    }
}

impl ChainError for DamiaoChainError {
    fn failure(&self) -> ChainFailure {
        match self {
            Self::Body(_)
            | Self::Target(_)
            | Self::StopPending
            | Self::JawCommandOutsideWindow(_)
            | Self::ClearWhileEnabled
            | Self::Feedforward { .. }
            | Self::FeedforwardLimit { .. }
            | Self::FeedforwardLength { .. }
            | Self::ReleasedControl { .. } => ChainFailure::Refused,
            Self::Silent(_) => ChainFailure::Timeout,
            Self::NothingAnswering { .. } => ChainFailure::Unavailable,
            _ => ChainFailure::Fault,
        }
    }

    /// A motor's own fault code (over-voltage, over-temperature, communication lost, ...): one
    /// that persists after a clear, or a fault state where another was required.
    fn motor_faults(&self) -> Vec<(u16, u8)> {
        match self {
            Self::FaultPersists { bus_id, code }
            | Self::UnexpectedState {
                bus_id,
                state: MotorState::Fault(code),
                ..
            } => vec![(*bus_id, *code)],
            Self::DmCan(DmCanError::JawUnexpectedState { bus_id, code }) if *code > 1 => {
                vec![(*bus_id, *code)]
            }
            Self::DisableUnsent { refused, .. } | Self::NothingAnswering { refused, .. } => {
                refused.motor_faults()
            }
            _ => Vec::new(),
        }
    }
}

#[cfg(test)]
mod jaw_tests {
    use super::*;
    use crate::sim::Sim;
    use sx_embodiment_drivers::binding::{ActuatorBinding, AxisMotion};

    fn jaw() -> (Sim, DamiaoChain<Sim>) {
        let motor = DamiaoAxis {
            axis: BoundAxis {
                joint: "left_gripper_joint1".into(),
                port: "can".into(),
                lower: 0.0,
                upper: 0.05,
                binding: ActuatorBinding {
                    model: DAMIAO_DM4310,
                    bus: DAMIAO_CAN,
                    bus_id: 7,
                    sign: -1,
                    reduction: 114.0,
                },
                zero: 0.0,
                direction: 1,
                home: None,
                gripper: true,
                motion: AxisMotion {
                    speed: 0.1,
                    acceleration: 1.0,
                    inertia: 0.0,
                },
            },
            master_id: 0x17,
            kp: 0.8,
            kd: 0.001,
            motor_lower: -5.7,
            motor_upper: 0.0,
            can_timeout: None,
            coast: MAX_COAST,
            reports_enable_state: true,
        };
        let bus = Sim::for_axes(std::slice::from_ref(&motor))
            .with_mit_dynamics()
            .with_manual_time();
        bus.state().motors.get_mut(&7).unwrap().q = -2.85;
        let chain = DamiaoChain::open(bus.clone(), vec![motor]).unwrap();
        (bus, chain)
    }

    #[test]
    fn stale_jaw_feedback_cannot_authorize_enable_or_hold() {
        let (bus, mut chain) = jaw();
        chain.command(&[0.025]).unwrap();
        let guard = &mut chain.jaw_turn_guards[0];
        assert!(guard.accepts_hold(&chain.control));
        guard.accepted =
            Instant::now().checked_sub(JAW_FEEDBACK_MAX_AGE + Duration::from_millis(1));
        assert!(!guard.accepts_hold(&chain.control));
        bus.kill(7);
        assert!(chain.refresh_guarded_jaws().is_err());
        assert!(!chain.jaw_turn_guards[0].accepts_hold(&chain.control));
    }

    #[test]
    fn enabled_confirmation_outside_jaw_travel_is_unproven() {
        let (bus, mut chain) = jaw();
        chain.command(&[0.025]).unwrap();
        let mut holds = chain.hold_frames(&[Rest::Hold { gravity: 0.0 }], &[true]);
        assert!(holds[0].is_some());
        // The jaw snaps 0.5 mm beyond closed between preparing the stop and its answer.
        bus.state().motors.get_mut(&7).unwrap().q = chain.axes[0].actuator_from_joint(-0.0005);
        let mut answered = [false];
        chain.confirm_holds(&mut holds, &mut answered);
        assert!(answered[0]);
        let report = chain.stop_report(&answered, &holds);
        assert!(report.held.is_empty());
        assert_eq!(report.unproven, [7]);
    }
}
