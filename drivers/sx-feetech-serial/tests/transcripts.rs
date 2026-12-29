//! The crate replays what Feetech's own `scservo_sdk` did, byte for byte.
//!
//! `fixtures/scservo/sts3215_so101.json` is minted by `fixtures/scservo/mint.py`, which runs
//! the vendor SDK itself; see its header for the sources.

use std::collections::VecDeque;
use std::io;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use serde::Deserialize;
use serde_json::Value;
use sha2::{Digest, Sha256};
use sx_embodiment_drivers::serial::SerialPort;
use sx_embodiment_drivers::{
    ActuatorChain, AxisReading, BindingError, Evidence, MissingReason, StopReport, TargetError,
    fresh_positions,
};
use sx_feetech_serial::scservo_sdk::CommResult;
use sx_feetech_serial::so101::so101;
use sx_feetech_serial::{FeetechChain, FeetechChainError, FeetechServo, MotorCalibration};

/// Exchanges per servo in `read_calibration`: minimum, maximum, homing offset.
const CALIBRATION_READS: usize = 3;

const GOLDEN: &str = include_str!("fixtures/scservo/sts3215_so101.json");

#[derive(Deserialize)]
struct Golden {
    motors: Vec<Motor>,
    calibrations: std::collections::BTreeMap<String, Vec<Calibration>>,
    goal_positions: Vec<GoalPosition>,
    identify: Vec<Exchange>,
    safe_stop: Vec<Exchange>,
    torque_enable: Vec<Exchange>,
    homing_offsets: Vec<HomingOffset>,
    read_calibration: Vec<Exchange>,
    configure: Vec<Exchange>,
    present_position: Vec<Exchange>,
    present_joints: Vec<f64>,
    sync_read: Exchange,
}

#[derive(Deserialize)]
struct HomingOffset {
    id: u16,
    homing_offset: i16,
}

#[derive(Deserialize)]
struct Motor {
    id: u16,
}

#[derive(Deserialize)]
struct Calibration {
    id: u16,
    drive_mode: u8,
    range_min: u16,
    range_max: u16,
}

#[derive(Deserialize)]
struct GoalPosition {
    calibration: String,
    radians: Vec<f64>,
    ticks: Vec<u16>,
    packet: String,
}

#[derive(Clone, Deserialize)]
struct Exchange {
    request: String,
    response: String,
}

fn golden() -> Golden {
    serde_json::from_str(GOLDEN).expect("golden transcript")
}

fn bytes(hex: &str) -> Vec<u8> {
    (0..hex.len())
        .step_by(2)
        .map(|index| u8::from_str_radix(&hex[index..index + 2], 16).expect("hex"))
        .collect()
}

fn hex(bytes: &[u8]) -> String {
    bytes.iter().fold(String::new(), |mut text, byte| {
        use std::fmt::Write as _;
        write!(text, "{byte:02x}").expect("hex");
        text
    })
}

/// A serial link that accepts only the expected requests, in order, and answers each with its
/// recorded status packet. Broadcast writes expect no answer. Like the mint's port, its packet
/// timeout runs out as soon as it has nothing more to hand out.
#[derive(Default)]
struct FakePort {
    expected: VecDeque<(Vec<u8>, Vec<u8>)>,
    pending: VecDeque<u8>,
    written: Vec<Vec<u8>>,
    read_only: bool,
    /// Shared with the test, which flips it to make the input buffer undiscardable.
    clear_fails: Arc<AtomicBool>,
}

impl FakePort {
    fn expecting(exchanges: &[Exchange]) -> Self {
        Self {
            expected: exchanges
                .iter()
                .map(|exchange| (bytes(&exchange.request), bytes(&exchange.response)))
                .collect(),
            ..Self::default()
        }
    }
}

impl SerialPort for FakePort {
    fn clear_port(&mut self) -> io::Result<()> {
        if self.clear_fails.load(Ordering::SeqCst) {
            return Err(io::Error::other("the input buffer cannot be flushed"));
        }
        self.pending.clear();
        Ok(())
    }

    fn write_port(&mut self, packet: &[u8]) -> io::Result<usize> {
        if self.read_only {
            assert!(
                sx_feetech_serial::scan::is_read_only(packet),
                "unexpected write: {packet:?}"
            );
        }
        self.written.push(packet.to_vec());
        // A broadcast has no answer unless an expectation names it (a SYNC READ).
        if packet.get(2) == Some(&0xFE)
            && self
                .expected
                .front()
                .is_none_or(|(request, _)| request.as_slice() != packet)
        {
            return Ok(packet.len());
        }
        if let Some((request, response)) = self.expected.pop_front() {
            assert_eq!(hex(packet), hex(&request), "request bytes");
            self.pending.extend(response);
        }
        Ok(packet.len())
    }

    fn read_port(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        let available = buffer.len().min(self.pending.len());
        for (slot, byte) in buffer.iter_mut().zip(self.pending.drain(..available)) {
            *slot = byte;
        }
        Ok(available)
    }

    fn timeout(&self) -> Duration {
        Duration::from_millis(10)
    }

    fn set_packet_timeout(&mut self, _packet_length: usize) {}

    /// The wait runs out as soon as nothing more is pending.
    fn is_packet_timeout(&mut self) -> bool {
        self.pending.is_empty()
    }
}

fn servos(golden: &Golden, calibration: &str) -> Vec<FeetechServo> {
    let rows = &golden.calibrations[calibration];
    for (motor, row) in golden.motors.iter().zip(rows) {
        assert_eq!(motor.id, row.id);
    }
    let calibration: [MotorCalibration; 6] = rows
        .iter()
        .zip(&golden.homing_offsets)
        .map(|(row, homing)| MotorCalibration {
            drive_mode: row.drive_mode != 0,
            homing_offset: {
                assert_eq!(homing.id, row.id);
                homing.homing_offset
            },
            range_min: row.range_min,
            range_max: row.range_max,
        })
        .collect::<Vec<_>>()
        .try_into()
        .expect("six servos");
    so101(calibration).expect("the SO-101 composes")
}

fn open(exchanges: &[Exchange], calibration: &str) -> FeetechChain<FakePort> {
    FeetechChain::open(
        FakePort::expecting(exchanges),
        servos(&golden(), calibration),
    )
    .expect("open")
}

/// Reuse the vendor stop transcript's six `Torque_Enable` readbacks.
fn torque_checks(golden: &Golden) -> &[Exchange] {
    &golden.safe_stop[golden.safe_stop.len() - golden.motors.len()..]
}

/// The entire chain must answer torque-off before the first configure write.
fn opening(golden: &Golden) -> Vec<Exchange> {
    with(&[
        &golden.identify,
        &golden.read_calibration,
        torque_checks(golden),
        &golden.configure,
        &golden.present_position,
    ])
}

/// A stop and the position read that follows it.
fn stopping(golden: &Golden, stop: &[Exchange]) -> Vec<Exchange> {
    with(&[stop, &golden.present_position])
}

fn with(parts: &[&[Exchange]]) -> Vec<Exchange> {
    parts.iter().flat_map(|part| part.iter().cloned()).collect()
}

/// Rewrite the status packet of `exchange` to carry `error` and `params`.
fn answer(exchange: &mut Exchange, error: u8, params: &[u8]) {
    let id = bytes(&exchange.request)[2];
    let mut body = vec![id, u8::try_from(params.len() + 2).expect("length"), error];
    body.extend_from_slice(params);
    let sum = !body
        .iter()
        .fold(0_u8, |total, byte| total.wrapping_add(*byte));
    let mut packet = vec![0xFF, 0xFF];
    packet.extend(body);
    packet.push(sum);
    exchange.response = hex(&packet);
}

/// The safe-stop transcript's exchanges for `id`: torque off, unlock, torque read-back.
fn stop_exchanges(golden: &Golden, id: u8) -> Vec<usize> {
    golden
        .safe_stop
        .iter()
        .enumerate()
        .filter(|(_, exchange)| bytes(&exchange.request)[2] == id)
        .map(|(index, _)| index)
        .collect()
}

#[test]
fn the_transcript_is_the_bytes_its_sources_record_names() {
    let sources_record: Value =
        serde_json::from_str(include_str!("fixtures/scservo/sources.json")).expect("sources");
    assert_eq!(
        hex(&Sha256::digest(GOLDEN.as_bytes())),
        sources_record["sts3215_so101.json"]["sha256"]
            .as_str()
            .unwrap()
    );
    assert_eq!(
        hex(&Sha256::digest(include_bytes!("fixtures/scservo/mint.py"))),
        sources_record["sources"]["mint.py"]["sha256"]
            .as_str()
            .unwrap()
    );
    assert_eq!(
        hex(&Sha256::digest(include_bytes!("../bindings/so101.json"))),
        sources_record["sources"]["so101_bindings.json"]["sha256"]
            .as_str()
            .unwrap()
    );
}

#[test]
fn goal_positions_are_the_vendors_packets_byte_for_byte() {
    let golden = golden();
    assert!(golden.goal_positions.len() >= 8);
    for case in &golden.goal_positions {
        let mut chain = open(
            &with(&[
                &opening(&golden),
                &golden.torque_enable,
                std::slice::from_ref(&golden.sync_read),
            ]),
            &case.calibration,
        );
        let ticks: Vec<u16> = chain
            .servos()
            .iter()
            .zip(&case.radians)
            .map(|(servo, joint)| servo.goal_position(*joint).expect("ticks"))
            .collect();
        assert_eq!(ticks, case.ticks, "{} {:?}", case.calibration, case.radians);
        let receipt = chain.command(&case.radians).expect("command");
        assert_eq!(receipt.evidence, Evidence::DispatchAttempted);
        assert!(
            receipt.observed.len() == 6 && receipt.observed.iter().all(|joint| joint.is_finite())
        );
        assert!(receipt.feedback.is_empty());
        assert!(
            chain.port().expected.is_empty(),
            "torque was enabled first, then the read"
        );
        let written = chain.port().written.len();
        assert_eq!(
            chain
                .port()
                .written
                .get(written - 2)
                .map(|packet| hex(packet)),
            Some(case.packet.clone()),
            "{} {:?}",
            case.calibration,
            case.radians
        );
        assert_eq!(
            chain.port().written.last().map(|packet| hex(packet)),
            Some(golden.sync_read.request.clone()),
            "the SYNC READ follows it"
        );
        // An enabled chain sends the SYNC WRITE and the SYNC READ alone, and the SYNC READ once
        // more for answers it lost. Nothing answers either read: every axis is unobserved,
        // NaN, and the chain will enable afresh.
        let before = chain.port().written.len();
        let observed = chain
            .command(&case.radians)
            .expect("second command")
            .observed;
        assert_eq!(chain.port().written.len(), before + 3);
        assert!(observed.iter().all(|joint| joint.is_nan()));
    }
}

#[test]
fn a_stop_disables_torque_proves_it_and_the_next_command_re_enables() {
    let golden = golden();
    let mut chain = open(
        &with(&[
            &opening(&golden),
            &golden.torque_enable,
            &stopping(&golden, &golden.safe_stop),
            &golden.torque_enable,
        ]),
        "so101",
    );
    // Four exchanges per servo (torque off, unlock, read-back, position), each within the
    // link's 10 ms timeout.
    assert_eq!(
        chain.stop_budget(),
        Duration::from_millis(10) * 4 * u32::try_from(golden.motors.len()).unwrap()
    );
    assert_eq!(
        chain.last_observed().as_deref(),
        Some(golden.present_joints.as_slice())
    );
    let radians = &golden.goal_positions[1].radians;
    chain.command(radians).expect("command");
    assert_eq!(
        chain.last_observed(),
        None,
        "a command may have moved every servo"
    );
    let report = chain.stop();
    assert_eq!(report, StopReport::default());
    assert!(report.prove().is_ok());
    assert_eq!(
        chain.last_observed().as_deref(),
        Some(golden.present_joints.as_slice())
    );
    chain.command(radians).expect("command after a proven stop");
    assert!(chain.port().expected.is_empty(), "torque was enabled again");
}

#[test]
fn a_servo_still_holding_torque_leaves_the_stop_unproven() {
    let golden = golden();
    let mut stop = golden.safe_stop.clone();
    let last = stop.last_mut().expect("read-back");
    answer(last, 0, &[1]);
    let mut chain = open(&with(&[&opening(&golden), &stop]), "so101");
    let report = chain.stop();
    assert_eq!(report.unproven, vec![6]);
    assert!(matches!(
        chain.command(&golden.goal_positions[0].radians),
        Err(FeetechChainError::StopPending)
    ));
}

#[test]
fn an_unqualified_silent_or_misdeclared_servo_is_refused_at_open() {
    let golden = golden();
    let mut identify = golden.identify.clone();
    answer(&mut identify[2], 0, &[0x0A, 0x03]);
    assert!(matches!(
        FeetechChain::open(FakePort::expecting(&identify), servos(&golden, "so101")),
        Err(FeetechChainError::UnqualifiedServo {
            bus_id: 3,
            model: 778
        })
    ));
    assert!(matches!(
        FeetechChain::open(
            FakePort::expecting(&golden.identify[..2]),
            servos(&golden, "so101")
        ),
        Err(FeetechChainError::Comm {
            bus_id: 3,
            result: CommResult::RxTimeout
        })
    ));
    let mut flagged = golden.identify.clone();
    answer(&mut flagged[0], 0x04, &[0x09, 0x03]);
    assert!(matches!(
        FeetechChain::open(FakePort::expecting(&flagged), servos(&golden, "so101")),
        Err(FeetechChainError::ServoError {
            bus_id: 1,
            error: 0x04
        })
    ));
    let mut duplicated = servos(&golden, "so101");
    duplicated[1].axis.binding.bus_id = 1;
    assert!(matches!(
        FeetechChain::open(FakePort::default(), duplicated),
        Err(FeetechChainError::Binding(BindingError::DuplicateAddress(
            1
        )))
    ));
    let mut broadcast = servos(&golden, "so101");
    broadcast[0].axis.binding.bus_id = 0xFE;
    assert!(matches!(
        FeetechChain::open(FakePort::default(), broadcast),
        Err(FeetechChainError::Ids(0xFE))
    ));
    let mut uncalibrated = servos(&golden, "so101");
    uncalibrated[4].calibration.range_max = 4096;
    assert!(matches!(
        FeetechChain::open(FakePort::default(), uncalibrated),
        Err(FeetechChainError::Calibration(5))
    ));
    let mut other_model = servos(&golden, "so101");
    other_model[0].axis.binding.model = sx_embodiment_drivers::ActuatorModel::new("damiao_dm4310");
    assert!(matches!(
        FeetechChain::open(FakePort::default(), other_model),
        Err(FeetechChainError::Unqualified(1))
    ));
}

#[test]
fn out_of_range_or_wrong_width_targets_are_refused_before_the_bus() {
    let golden = golden();
    let mut chain = open(&opening(&golden), "so101");
    let written = chain.port().written.len();
    assert!(matches!(
        chain.command(&[0.0; 5]),
        Err(FeetechChainError::Target(TargetError::Width {
            expected: 6,
            actual: 5
        }))
    ));
    for values in [vec![0.0, 0.0, 0.0, 0.0, 0.0, 3.0], vec![f64::NAN; 6]] {
        assert!(matches!(
            chain.command(&values),
            Err(FeetechChainError::Target(TargetError::OutOfBounds { .. }))
        ));
    }
    assert_eq!(
        chain.port().written.len(),
        written,
        "nothing reached the bus"
    );
}

#[test]
fn a_stalled_servo_mid_chain_still_lets_every_later_servo_torque_off() {
    let golden = golden();
    let mut stop = golden.safe_stop.clone();
    // Servo 2 is stalled: its torque-off acknowledgement carries the overload flag.
    let torque_off = stop_exchanges(&golden, 2)[0];
    answer(&mut stop[torque_off], 0x20, &[]);
    let mut chain = open(&with(&[&opening(&golden), &stop]), "so101");
    let report = chain.stop();
    assert!(
        chain.port().expected.is_empty(),
        "every servo was commanded"
    );
    // The overload is not hidden behind the proven stop.
    assert_eq!(
        report,
        StopReport {
            faults: vec![(2, 0x20)],
            ..StopReport::default()
        }
    );
    assert_eq!(report.prove().expect("proven").faults(), &[(2, 0x20)]);
}

#[test]
fn a_link_that_cannot_flush_its_input_still_sends_every_torque_off() {
    let golden = golden();
    let port = FakePort::expecting(&with(&[&opening(&golden), &golden.safe_stop]));
    let clear_fails = Arc::clone(&port.clear_fails);
    let mut chain = FeetechChain::open(port, servos(&golden, "so101")).expect("open");
    clear_fails.store(true, Ordering::SeqCst);
    assert!(chain.stop().is_proven());
    assert!(
        chain.port().expected.is_empty(),
        "every servo was commanded"
    );
}

#[test]
fn a_silent_servo_is_reported_after_every_other_servo_is_stopped() {
    let golden = golden();
    let mut stop = golden.safe_stop.clone();
    for index in stop_exchanges(&golden, 2) {
        stop[index].response = String::new();
    }
    let mut chain = open(&with(&[&opening(&golden), &stop]), "so101");
    let report = chain.stop();
    assert_eq!(report.unproven, vec![2]);
    assert!(
        chain.port().expected.is_empty(),
        "servos 3 to 6 were still commanded"
    );
    assert!(matches!(
        chain.command(&golden.goal_positions[0].radians),
        Err(FeetechChainError::StopPending)
    ));
}

#[test]
fn a_reply_from_another_servo_is_skipped_as_the_vendor_skips_it() {
    let golden = golden();
    let mut identify = golden.identify.clone();
    // Servo 1's answer arrives behind a stray status packet from servo 9.
    let stray = {
        let mut stray = identify[0].clone();
        stray.request = "ffff0904020302ed".to_owned();
        answer(&mut stray, 0, &[0x09, 0x03]);
        stray.response
    };
    identify[0].response = format!("{stray}{}", identify[0].response);
    let exchanges = with(&[
        &identify,
        &golden.read_calibration,
        torque_checks(&golden),
        &golden.configure,
    ]);
    FeetechChain::open(FakePort::expecting(&exchanges), servos(&golden, "so101"))
        .expect("the stray packet is skipped");
}

#[test]
fn open_checks_the_calibration_and_configures_every_servo_as_the_vendor_sequence_does() {
    let golden = golden();
    let chain = open(&opening(&golden), "so101");
    assert!(
        chain.port().expected.is_empty(),
        "every read and write of open was made"
    );
    // Servo 6's Phase answered with bit 4 set, so open wrote it back cleared.
    let phase_writes = golden
        .configure
        .iter()
        .filter(|exchange| bytes(&exchange.request)[4..6] == [0x03, 18])
        .count();
    assert_eq!(phase_writes, 1);
}

#[test]
fn a_servo_whose_registers_disagree_with_its_calibration_is_refused_at_open() {
    let golden = golden();
    for (field, value) in [(0, [0xEF, 0x02]), (1, [0x17, 0x0D]), (2, [0x1F, 0x00])] {
        let mut reads = golden.read_calibration.clone();
        // Servo 2: a minimum of 751, a maximum of 3351, or a homing offset of +31.
        answer(&mut reads[CALIBRATION_READS + field], 0, &value);
        let exchanges = with(&[&golden.identify, &reads]);
        let error = FeetechChain::open(FakePort::expecting(&exchanges), servos(&golden, "so101"))
            .err()
            .expect("refused");
        assert!(
            matches!(error, FeetechChainError::Uncalibrated { bus_id: 2, .. }),
            "{error}"
        );
    }
    let mut supplied = servos(&golden, "so101");
    supplied[0].calibration.homing_offset = 31;
    let exchanges = with(&[&golden.identify, &golden.read_calibration]);
    assert!(matches!(
        FeetechChain::open(FakePort::expecting(&exchanges), supplied),
        Err(FeetechChainError::Uncalibrated {
            bus_id: 1,
            homing_offset: -31,
            ..
        })
    ));
}

#[test]
fn enabled_or_unconfirmed_last_servo_refuses_open_without_any_register_write() {
    let golden = golden();
    for (flags, data) in [(0, &[1][..]), (0, &[2]), (0x08, &[0]), (0, &[])] {
        let mut checks = torque_checks(&golden).to_vec();
        answer(checks.last_mut().unwrap(), flags, data);
        let exchanges = with(&[&golden.identify, &golden.read_calibration, &checks]);
        let port = FakePort {
            read_only: true,
            ..FakePort::expecting(&exchanges)
        };
        let err = FeetechChain::open(port, servos(&golden, "so101"))
            .err()
            .expect("refused");
        match (flags, data) {
            (0, [value]) => assert!(
                matches!(err, FeetechChainError::AlreadyEnabled { bus_id: 6, torque } if torque == *value)
            ),
            (0, []) => assert!(matches!(
                err,
                FeetechChainError::Comm {
                    bus_id: 6,
                    result: CommResult::RxCorrupt
                }
            )),
            _ => assert!(matches!(
                err,
                FeetechChainError::ServoError {
                    bus_id: 6,
                    error: 0x08
                }
            )),
        }
    }
}

#[test]
fn a_configure_write_the_servo_flags_refuses_open() {
    let golden = golden();
    let mut configure = golden.configure.clone();
    // The gripper's Overload_Torque (36) write, the last of SOFollower.configure's.
    let last = configure
        .iter_mut()
        .rfind(|exchange| bytes(&exchange.request)[4..6] == [0x03, 36])
        .expect("overload torque");
    answer(last, 0x08, &[]);
    let exchanges = with(&[
        &golden.identify,
        &golden.read_calibration,
        torque_checks(&golden),
        &configure,
    ]);
    assert!(matches!(
        FeetechChain::open(FakePort::expecting(&exchanges), servos(&golden, "so101")),
        Err(FeetechChainError::ServoError {
            bus_id: 6,
            error: 0x08
        })
    ));
}

#[test]
fn faults_a_proven_stop_reported_refuse_motion_until_cleared() {
    let golden = golden();
    let mut stop = golden.safe_stop.clone();
    let torque_off = stop_exchanges(&golden, 2)[0];
    answer(&mut stop[torque_off], 0x20, &[]);
    let mut chain = open(
        &with(&[
            &opening(&golden),
            &stopping(&golden, &stop),
            &stopping(&golden, &golden.safe_stop),
            &golden.torque_enable,
        ]),
        "so101",
    );
    assert!(chain.stop().is_proven());
    let radians = &golden.goal_positions[0].radians;
    assert!(matches!(
        chain.command(radians),
        Err(FeetechChainError::FaultedAtStop { ref faults }) if faults == &[(2, 0x20)]
    ));
    // A later clean stop does not release the latch; only clear_faults does.
    assert_eq!(chain.stop(), StopReport::default());
    assert_eq!(chain.faults(), &[(2, 0x20)]);
    assert!(chain.command(radians).is_err());
    chain.clear_faults();
    chain
        .command(radians)
        .expect("motion after the faults were cleared");
}

#[test]
fn the_commandable_range_is_the_bounds_and_their_float32_roundings_and_admission_agrees() {
    let golden = golden();
    let chain = open(&opening(&golden), "so101");
    for (range, axis) in chain.commandable().iter().zip(chain.axes()) {
        #[allow(clippy::cast_possible_truncation)]
        let (lower, upper) = (axis.lower as f32, axis.upper as f32);
        assert!(range.lower.to_bits() == axis.lower.min(f64::from(lower)).to_bits());
        assert!(range.upper.to_bits() == axis.upper.max(f64::from(upper)).to_bits());
    }
    for case in &golden.goal_positions {
        for ((servo, range), joint) in chain
            .servos()
            .iter()
            .zip(chain.commandable())
            .zip(&case.radians)
        {
            assert!(range.admits(*joint), "{joint}");
            assert!(servo.goal_position(*joint).is_ok());
        }
    }
    // Outside both a bound and its float32 rounding: refused by admission and conversion.
    for (servo, range) in chain.servos().iter().zip(chain.commandable()) {
        for beyond in [range.lower - 1e-6, range.upper + 1e-6] {
            assert!(!range.admits(beyond), "{beyond}");
            assert!(servo.goal_position(beyond).is_err(), "{beyond}");
        }
    }
}

#[test]
fn every_declared_bound_of_every_so101_axis_is_admitted_and_converts() {
    let golden = golden();
    for calibration in ["so101", "so101-inverted-gripper"] {
        let chain = open(&opening(&golden), calibration);
        for ((servo, range), axis) in chain
            .servos()
            .iter()
            .zip(chain.commandable())
            .zip(chain.axes())
        {
            #[allow(clippy::cast_possible_truncation)]
            let rounded = [axis.lower as f32, axis.upper as f32].map(f64::from);
            for bound in [axis.lower, axis.upper, rounded[0], rounded[1]] {
                assert!(range.admits(bound), "{} {bound}", axis.joint);
                servo
                    .goal_position(bound)
                    .unwrap_or_else(|error| panic!("{} {bound}: {error}", axis.joint));
            }
            assert!(range.lower <= axis.lower && axis.upper <= range.upper);
        }
    }
}

/// A line that never stops delivering bytes that are not a packet; its wait runs out after
/// a fixed number of checks.
struct Babbling {
    byte: u8,
    checks: usize,
    reads: usize,
}

impl SerialPort for Babbling {
    fn clear_port(&mut self) -> io::Result<()> {
        Ok(())
    }

    fn write_port(&mut self, packet: &[u8]) -> io::Result<usize> {
        Ok(packet.len())
    }

    fn read_port(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        self.reads += 1;
        assert!(
            self.reads < 10_000,
            "the read loop never checked its deadline"
        );
        buffer.fill(self.byte);
        Ok(buffer.len())
    }

    fn timeout(&self) -> Duration {
        Duration::from_millis(10)
    }

    fn set_packet_timeout(&mut self, _packet_length: usize) {}

    fn is_packet_timeout(&mut self) -> bool {
        self.checks += 1;
        self.checks > 100
    }
}

/// A line that answers every request with a valid status packet from another servo.
struct Foreign {
    checks: usize,
    reads: usize,
    pending: VecDeque<u8>,
}

impl SerialPort for Foreign {
    fn clear_port(&mut self) -> io::Result<()> {
        Ok(())
    }

    fn write_port(&mut self, packet: &[u8]) -> io::Result<usize> {
        Ok(packet.len())
    }

    fn read_port(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        self.reads += 1;
        assert!(
            self.reads < 10_000,
            "the exchange never checked its deadline"
        );
        if self.pending.is_empty() {
            // Servo 9 answers, status only, over and over: a packet whose declared length is
            // the minimum read, so only the foreign-id deadline check can end the exchange.
            self.pending.extend([0xFF, 0xFF, 0x09, 0x02, 0x00, 0xF4]);
        }
        let available = buffer.len().min(self.pending.len());
        for (slot, byte) in buffer.iter_mut().zip(self.pending.drain(..available)) {
            *slot = byte;
        }
        Ok(available)
    }

    fn timeout(&self) -> Duration {
        Duration::from_millis(10)
    }

    fn set_packet_timeout(&mut self, _packet_length: usize) {}

    fn is_packet_timeout(&mut self) -> bool {
        self.checks += 1;
        self.checks > 100
    }
}

#[test]
fn a_line_that_keeps_delivering_foreign_bytes_still_times_out() {
    let golden = golden();
    // 0x00 never forms a header (each pass skips to the last byte); 0xFF always forms one
    // with an invalid id (each pass drops a byte). Each reaches a different deadline check.
    for byte in [0x00, 0xFF] {
        let babbling = FeetechChain::open(
            Babbling {
                byte,
                checks: 0,
                reads: 0,
            },
            servos(&golden, "so101"),
        );
        assert!(
            matches!(
                babbling,
                Err(FeetechChainError::Comm {
                    bus_id: 1,
                    result: CommResult::RxCorrupt | CommResult::RxTimeout
                })
            ),
            "{byte:#04x}: {:?}",
            babbling.err()
        );
    }
    let foreign = Foreign {
        checks: 0,
        reads: 0,
        pending: VecDeque::new(),
    };
    assert!(matches!(
        FeetechChain::open(foreign, servos(&golden, "so101")),
        Err(FeetechChainError::Comm {
            bus_id: 1,
            result: CommResult::RxCorrupt | CommResult::RxTimeout
        })
    ));
}

#[test]
fn the_so101_keeps_lerobots_speed_registers() {
    let golden = golden();
    open(&opening(&golden), "so101");
    // Nothing writes Goal_Speed (46); Acceleration (41) is configure_motors' 254 alone.
    let writes = |address: u8| {
        golden
            .configure
            .iter()
            .filter(|exchange| bytes(&exchange.request)[4..6] == [0x03, address])
            .map(|exchange| bytes(&exchange.request)[6])
            .collect::<Vec<u8>>()
    };
    assert!(writes(46).is_empty());
    assert_eq!(writes(41), [254; 6]);
}

#[test]
fn enabling_first_holds_every_servo_where_it_rests() {
    let golden = golden();
    let mut chain = open(&with(&[&opening(&golden), &golden.torque_enable]), "so101");
    chain
        .command(&golden.goal_positions[0].radians)
        .expect("command");
    // Each servo's Present_Position was read and written to Goal_Position before any
    // Torque_Enable 1.
    let written: Vec<Vec<u8>> = chain.port().written[opening(&golden).len()..].to_vec();
    let first_enable = written
        .iter()
        .position(|packet| packet[4..7] == [0x03, 40, 1])
        .expect("an enable");
    let holds = written[..first_enable]
        .iter()
        .filter(|packet| packet[4..6] == [0x03, 42])
        .count();
    assert_eq!(holds, 6);
}

#[test]
fn every_command_observes_every_servo_through_one_sync_read() {
    let golden = golden();
    let mut chain = open(
        &with(&[
            &opening(&golden),
            &golden.torque_enable,
            std::slice::from_ref(&golden.sync_read),
        ]),
        "so101",
    );
    let receipt = chain
        .command(&golden.goal_positions[0].radians)
        .expect("command");
    assert_eq!(receipt.observed, golden.present_joints);
    assert!(
        chain.port().expected.is_empty(),
        "the vendor's SYNC READ, byte for byte"
    );
    // Servo 4's answer corrupted: that axis alone is NaN.
    let mut corrupt = golden.sync_read.clone();
    let mut response = bytes(&corrupt.response);
    let at = 3 * 24 + 23; // servo 4's checksum
    response[at] ^= 0xFF;
    corrupt.response = hex(&response);
    let mut chain = open(
        &with(&[
            &opening(&golden),
            &golden.torque_enable,
            std::slice::from_ref(&corrupt),
        ]),
        "so101",
    );
    let observed = chain
        .command(&golden.goal_positions[0].radians)
        .expect("command")
        .observed;
    assert!(observed[3].is_nan());
    for (index, (seen, rested)) in observed.iter().zip(&golden.present_joints).enumerate() {
        if index != 3 {
            assert_eq!(seen.to_bits(), rested.to_bits());
        }
    }
    assert_eq!(
        chain.command_readings().expect("readings")[3],
        AxisReading::Missing(MissingReason::Timeout)
    );
    // Servo 4 answers whole, with its overload flag set: its axis is faulted, not measured, so
    // a body moving on it is refused rather than tracked.
    let mut flagged = golden.sync_read.clone();
    let mut response = bytes(&flagged.response);
    response[3 * 24 + 4] = 0x20; // servo 4's error byte
    response[3 * 24 + 23] = response[3 * 24 + 23].wrapping_sub(0x20);
    flagged.response = hex(&response);
    let mut chain = open(
        &with(&[
            &opening(&golden),
            &golden.torque_enable,
            std::slice::from_ref(&flagged),
        ]),
        "so101",
    );
    let observed = chain
        .command(&golden.goal_positions[0].radians)
        .expect("command")
        .observed;
    assert!(observed[3].is_nan());
    let readings = chain.command_readings().expect("readings");
    assert_eq!(readings[3], AxisReading::Faulted(0x20));
    assert!(
        readings
            .iter()
            .enumerate()
            .all(|(index, reading)| index == 3 || reading.is_fresh())
    );
    // A stop forgets them: no command has answered since.
    let _ = chain.stop();
    assert_eq!(chain.command_readings(), None);
}

#[test]
fn a_chain_of_servos_on_two_ports_is_refused_before_the_bus() {
    let golden = golden();
    let mut split = servos(&golden, "so101");
    split[5].axis.port = "elsewhere".to_owned();
    split[5].axis.binding.bus_id = 1;
    let port = FakePort::default();
    assert!(matches!(
        FeetechChain::open(port, split),
        Err(FeetechChainError::Ports(ports)) if ports == ["serial", "elsewhere"]
    ));
}

#[test]
fn a_read_is_one_present_position_read_per_servo_and_writes_nothing() {
    let golden = golden();
    let mut chain = open(
        &with(&[&opening(&golden), &golden.present_position]),
        "so101",
    );
    let before = chain.port().written.len();
    assert_eq!(
        fresh_positions(&chain.read_positions()),
        Some(golden.present_joints.clone())
    );
    assert!(chain.port().expected.is_empty());
    let sent: Vec<String> = chain.port().written[before..]
        .iter()
        .map(|packet| hex(packet))
        .collect();
    let reads: Vec<String> = golden
        .present_position
        .iter()
        .map(|exchange| exchange.request.clone())
        .collect();
    assert_eq!(sent, reads, "only READs of Present_Position");
}

#[test]
fn a_silent_corrupt_or_flagged_servo_is_marked_on_its_own_axis() {
    let golden = golden();
    // Servo 3 is silent; a status packet it sent before the read waits in the buffer and is
    // never taken for this poll's answer. Servo 5's answer fails its checksum.
    let mut partial = golden.present_position.clone();
    let stale = partial[2].response.clone();
    partial[2].response = String::new();
    let mut corrupt = bytes(&partial[4].response);
    *corrupt.last_mut().expect("checksum") ^= 0xFF;
    partial[4].response = hex(&corrupt);
    let mut chain = open(&with(&[&opening(&golden), &partial]), "so101");
    chain.port_mut().pending.extend(bytes(&stale));
    let read = chain.read_positions();
    assert_eq!(read.len(), 6);
    assert_eq!(read[2], AxisReading::Missing(MissingReason::Timeout));
    assert_eq!(read[4], AxisReading::Missing(MissingReason::Corrupt));
    for index in [0, 1, 3, 5] {
        assert_eq!(read[index].position(), Some(golden.present_joints[index]));
    }
    assert_eq!(fresh_positions(&read), None);
    // Servo 4 answers with its overload flag set.
    let mut flagged = golden.present_position.clone();
    let params = bytes(&flagged[3].response)[5..7].to_vec();
    answer(&mut flagged[3], 0x20, &params);
    let mut chain = open(&with(&[&opening(&golden), &flagged]), "so101");
    let read = chain.read_positions();
    assert_eq!(read[3], AxisReading::Faulted(0x20));
    assert!(read.iter().enumerate().all(|(i, r)| i == 3 || r.is_fresh()));
}

#[test]
fn one_corrupt_acknowledgement_while_enabling_is_tried_again_and_two_are_the_fault() {
    // 10-28, the Spark: servo 5's acknowledgement of Torque_Enable came back corrupt once,
    // among dozens of exchanges enabling the neck, and the body latched. The same write is
    // now tried once more; only a second corrupt answer in a row is the fault.
    let golden = golden();
    let torque_enable_5 = |exchange: &Exchange| {
        let request = bytes(&exchange.request);
        request.get(2) == Some(&5) && request.get(4..7) == Some(&[0x03, 40, 1][..])
    };
    let position = golden
        .torque_enable
        .iter()
        .position(torque_enable_5)
        .expect("servo 5 enables");
    let corrupt = |exchange: &Exchange| {
        let mut exchange = exchange.clone();
        let mut response = bytes(&exchange.response);
        let last = response.len() - 1;
        response[last] ^= 0xFF;
        exchange.response = hex(&response);
        exchange
    };
    // Once corrupt: the retry finds the real answer and the command goes out.
    let mut enable = golden.torque_enable.clone();
    enable.insert(position, corrupt(&golden.torque_enable[position]));
    let mut chain = open(&with(&[&opening(&golden), &enable]), "so101");
    chain
        .command(&golden.goal_positions[1].radians)
        .expect("one corrupt answer is tried again");
    // The enable's retry, and the command's own read asked once more (no answer is scripted
    // for it here).
    assert_eq!(chain.retried(), 2);
    assert!(chain.port().expected.is_empty(), "every exchange was made");
    // Twice corrupt: the fault, as before.
    let mut enable = golden.torque_enable.clone();
    enable.insert(position, corrupt(&golden.torque_enable[position]));
    enable[position + 1] = corrupt(&golden.torque_enable[position]);
    let mut chain = open(&with(&[&opening(&golden), &enable]), "so101");
    assert!(matches!(
        chain.command(&golden.goal_positions[1].radians),
        Err(FeetechChainError::Comm {
            bus_id: 5,
            result: CommResult::RxCorrupt
        })
    ));
}
