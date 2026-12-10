//! A held neck's hold read reports each servo's load: one `READ` of `Present_Position` through
//! `Present_Temperature` per servo, as many exchanges as a position read, its `Present_Load`
//! (sign-magnitude at bit 10, tenths of a percent) as a signed drive share and never as a
//! torque, and a silent servo reporting nothing rather than zero load.

use sx_embodiment_drivers::{ActuatorChain, BodyBindings, Reports, Rest};
use sx_feetech_serial::sim::SimBus;
use sx_feetech_serial::static_upper_body::{BINDINGS, NECK};
use sx_feetech_serial::{FeetechChain, MotorCalibration};

const CALIBRATION: MotorCalibration = MotorCalibration {
    drive_mode: false,
    homing_offset: 0,
    range_min: 0,
    range_max: 4095,
};

/// `READ` (0x02) of eight registers from `Present_Position` (56).
const HOLD_READ: [u8; 2] = [56, 8];

fn neck() -> (FeetechChain<SimBus>, SimBus) {
    let bus = SimBus::sts3215(&(1..=6).map(|id| (id, CALIBRATION)).collect::<Vec<_>>());
    let axes = NECK
        .axes(BodyBindings::parse(BINDINGS).expect("bindings"))
        .expect("the neck's axes");
    let servos = NECK.servos(axes, &[CALIBRATION; 6]).expect("servos");
    let chain = FeetechChain::open(bus.clone(), servos).expect("the neck opens");
    (chain, bus)
}

/// Write `value` to servo `id`'s two-byte register at `address`, as its firmware would show it.
fn put(bus: &SimBus, id: u8, address: usize, value: u16) {
    let mut state = bus.state();
    let registers = state.servos.get_mut(&id).expect("a servo");
    registers[address..address + 2].copy_from_slice(&value.to_le_bytes());
}

/// The neck held where it rests, every servo holding but the first, released.
fn held_neck() -> (FeetechChain<SimBus>, SimBus) {
    let (mut chain, bus) = neck();
    let rest = chain.last_observed().expect("rest");
    chain.command(&rest).expect("enabled where it rests");
    let mut rests = vec![Rest::Hold { gravity: 0.0 }; 6];
    rests[0] = Rest::Release;
    let report = chain.stop_holding(&rests);
    assert!(report.is_proven(), "{report:?}");
    (chain, bus)
}

fn close(actual: f64, expected: f64) -> bool {
    (actual - expected).abs() < 1e-9
}

#[test]
fn a_held_servos_load_is_its_signed_drive_share_and_never_a_torque() {
    let (mut chain, bus) = held_neck();
    // Servo 2 drives a quarter of stall toward decreasing ticks; servo 3 half toward increasing.
    put(&bus, 2, 60, 0x0400 | 250);
    put(&bus, 3, 60, 500);
    // Servo 4 turns at 100 steps/s toward decreasing ticks, at 41 °C.
    put(&bus, 4, 58, 0x8000 | 100);
    bus.state().servos.get_mut(&4).expect("a servo")[63] = 41;
    let receipt = chain.keep_holding().expect("read");
    let feedback = &receipt.feedback;
    assert_eq!(feedback.len(), 6);
    let share = |index: usize| feedback[index].drive_share().expect("measured");
    assert!(close(share(1), -0.25), "{}", share(1));
    assert!(close(share(2), 0.5), "{}", share(2));
    assert!(close(share(3), 0.0), "unloaded reads zero");
    assert!(
        feedback.iter().all(|answer| answer.motion().is_none()),
        "a drive share is never reported as a torque"
    );
    let velocity = feedback[3].reading.expect("answered").velocity;
    assert!(
        close(velocity, -100.0 * std::f64::consts::TAU / 4096.0),
        "{velocity}"
    );
    let (bus_id, temperature) = feedback[3].temperature().expect("its temperature");
    assert_eq!((bus_id, temperature.hottest()), (4, 41));
    assert!(!feedback[0].held, "the released servo is named released");
    assert!(feedback[1..].iter().all(|answer| answer.held));
    assert!(receipt.observed.iter().all(|joint| joint.is_finite()));
}

#[test]
fn a_silent_servo_reports_no_load_never_zero_and_the_rest_stand() {
    let (mut chain, bus) = held_neck();
    put(&bus, 2, 60, 300);
    bus.kill(5);
    let receipt = chain.keep_holding().expect("read");
    assert_eq!(
        receipt.feedback[4].drive_share(),
        None,
        "silent: unknown, not zero load"
    );
    assert_eq!(receipt.feedback[4].temperature(), None);
    assert_eq!(receipt.feedback[4].bus_id, 5);
    assert!(receipt.observed[4].is_nan());
    let readings = chain.command_readings().expect("readings");
    assert!(!readings[4].is_fresh());
    assert!(close(
        receipt.feedback[1].drive_share().expect("measured"),
        0.3
    ));
    assert!(
        receipt
            .feedback
            .iter()
            .enumerate()
            .all(|(index, answer)| index == 4 || answer.drive_share().is_some())
    );
}

#[test]
fn a_hold_read_is_one_read_per_servo_as_a_position_read_is() {
    let (mut chain, bus) = held_neck();
    let before = bus.state().written.len();
    chain.read_positions();
    let positions = bus.state().written.len() - before;
    let before = bus.state().written.len();
    chain.keep_holding().expect("read");
    let written: Vec<Vec<u8>> = bus.state().written[before..].to_vec();
    assert_eq!(
        written.len(),
        positions,
        "as many exchanges as a position read"
    );
    assert_eq!(written.len(), 6, "one per servo");
    for (packet, id) in written.iter().zip(1..=6) {
        // FF FF id len READ address length checksum
        assert_eq!(packet[2], id);
        assert_eq!(packet[4], 0x02, "a READ, nothing written");
        assert_eq!(packet[5..7], HOLD_READ);
    }
}

#[test]
fn a_commands_feedback_stays_empty_as_its_bus_declares() {
    let (mut chain, _bus) = neck();
    let rest = chain.last_observed().expect("rest");
    let receipt = chain.command(&rest).expect("commanded");
    assert!(receipt.feedback.is_empty());
}

/// A reply that stops short but is well formed: one that still carries `Present_Position` keeps
/// the joint Fresh, as a position read would, and reports no load; one shorter than the
/// position is corrupt. Neither reads a missing load as zero.
#[test]
fn a_short_answer_keeps_its_position_and_reports_no_load_never_zero() {
    let (mut chain, bus) = held_neck();
    put(&bus, 2, 60, 300);
    put(&bus, 3, 60, 300);
    bus.short_reads(2, 4);
    bus.short_reads(3, 1);
    let receipt = chain.keep_holding().expect("read");
    let readings = chain.command_readings().expect("readings");
    assert!(
        readings[1].is_fresh(),
        "the position arrived: {:?}",
        readings[1]
    );
    assert!(receipt.observed[1].is_finite());
    assert_eq!(receipt.feedback[1].reading, None);
    assert_eq!(
        receipt.feedback[1].drive_share(),
        None,
        "unknown, not zero load"
    );
    assert!(
        !readings[2].is_fresh(),
        "no position arrived: {:?}",
        readings[2]
    );
    assert!(receipt.observed[2].is_nan());
    assert_eq!(receipt.feedback[2].drive_share(), None);
    assert!(close(
        receipt.feedback[3].drive_share().expect("whole answer"),
        0.0
    ));
}
