//! A body opens from its drive and its commissioning, on simulated Damiao and Feetech buses,
//! and every mismatch is refused before a byte reaches a bus.

use std::collections::BTreeMap;
use std::io;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::time::{Duration, Instant};

use sx_damiao_can::b601::b601;
use sx_damiao_can::humanoid::humanoid_upper_body;
use sx_damiao_can::sim::Sim;

use sx_damiao_can::static_upper_body::STATIC_UPPER_BODY;
use sx_embodiment_bodies::{
    Body, BusError, Commissioning, OpenError, OpenOptions, Port, PortSource, SerialLink,
    ServoCalibrations, Setup, changed_ports, close_silent, closed_ports, lend_port, observe, open,
    open_available, open_calibrated, open_unopened, open_with, ports, probe_unopened, reopen_ports,
};
use sx_embodiment_drivers::can::{CanFrame, CanPort};
use sx_embodiment_drivers::lerobot::MotorCalibration;
use sx_embodiment_drivers::serial::SerialPort;
use sx_embodiment_drivers::{
    ActuatorChain, AxisLimits, BodyBindings, Evidence, Governor, GovernorError, InstanceDrive,
    Observe, fresh_positions,
};
use sx_feetech_serial::FeetechChainError;
use sx_feetech_serial::sim::SimBus;

const DRIVES: &str = include_str!("../../sx-damiao-can/tests/fixtures/drives.json");

fn drive(body: &str) -> InstanceDrive {
    let drives: serde_json::Value = serde_json::from_str(DRIVES).expect("drives");
    let nominal = &drives[body]["nominal"];
    InstanceDrive::parse(
        &nominal.to_string(),
        nominal["instance"].as_str().expect("instance"),
    )
    .expect("drive")
}

fn commissioning(drive: &InstanceDrive, ports: &[(&str, &str)]) -> Commissioning {
    let document = serde_json::json!({
        "schema": "sx.station-commissioning/v1",
        "instance": drive.instance,
        "pod_id": "pod-a",
        "pod_revision": 3,
        "ports": ports.iter().map(|(name, serial)| ((*name).to_owned(), (*serial).to_owned()))
            .collect::<BTreeMap<_, _>>(),
    });
    Commissioning::parse(&document.to_string(), &drive.instance).expect("commissioning")
}

/// Every SO-101 servo's calibration on its simulated bus: mid-range 2000.
const SO101_CALIBRATION: MotorCalibration = MotorCalibration {
    drive_mode: false,
    homing_offset: -40,
    range_min: 1000,
    range_max: 3000,
};

/// `LeRobot`'s calibration file for servos `ids`, each holding [`SO101_CALIBRATION`].
fn lerobot_calibration(ids: std::ops::RangeInclusive<u16>) -> String {
    let motors: serde_json::Map<String, serde_json::Value> = ids
        .map(|id| {
            (
                format!("motor_{id}"),
                serde_json::json!({
                    "id": id, "drive_mode": 0, "homing_offset": SO101_CALIBRATION.homing_offset,
                    "range_min": SO101_CALIBRATION.range_min, "range_max": SO101_CALIBRATION.range_max,
                }),
            )
        })
        .collect();
    serde_json::Value::Object(motors).to_string()
}

/// The SO-101 follower's nominal drive: every joint uncalibrated.
fn so101_drive() -> InstanceDrive {
    let body = BodyBindings::parse(sx_feetech_serial::so101::BINDINGS).expect("bindings");
    let document = serde_json::json!({
        "schema": "sx.instance-drive/v1",
        "embodiment": body.id,
        "instance": "so101-unit",
        "joints": body.axes.iter().map(|axis| serde_json::json!({
            "joint": axis.joint, "zero": 0.0, "direction": 1, "calibration": null,
        })).collect::<Vec<_>>(),
    });
    InstanceDrive::parse(&document.to_string(), "so101-unit").expect("drive")
}

/// Bridges by serial, each a simulated bus; records every serial opened, a serial bus with
/// its rate.
#[derive(Default)]
struct Bridges {
    buses: BTreeMap<String, Sim>,
    serial: BTreeMap<String, SimBus>,
    opened: Vec<String>,
}

impl PortSource for Bridges {
    fn open(&mut self, serial: &str) -> Result<Port, OpenError> {
        self.opened.push(serial.to_owned());
        self.buses
            .get(serial)
            .map(|sim| Box::new(sim.clone()) as Port)
            .ok_or_else(|| OpenError::NotAttached(serial.to_owned()))
    }

    fn open_serial(&mut self, serial: &str, baud: u32) -> Result<SerialLink, OpenError> {
        self.opened.push(format!("{serial}@{baud}"));
        self.serial
            .get(serial)
            .map(|bus| Box::new(bus.clone()) as SerialLink)
            .ok_or_else(|| OpenError::NotAttached(serial.to_owned()))
    }
}

/// A source carrying only CAN bridges, every one the same simulated bus.
struct CanOnly(Sim);

impl PortSource for CanOnly {
    fn open(&mut self, _serial: &str) -> Result<Port, OpenError> {
        Ok(Box::new(self.0.clone()))
    }
}

#[test]
fn a_b601_opens_on_two_bridges_or_one_shared_bridge() {
    let drive = drive("b601-dm");
    assert_eq!(ports(&drive).expect("ports"), &["arm", "gripper"]);
    let mut two = Bridges {
        buses: BTreeMap::from([
            ("ARM".to_owned(), Sim::b601(&[1, 2, 3, 4, 5, 6])),
            ("GRIP".to_owned(), Sim::b601(&[7])),
        ]),
        ..Bridges::default()
    };
    let body = open(
        &drive,
        &commissioning(&drive, &[("arm", "ARM"), ("gripper", "GRIP")]),
        &mut two,
    )
    .expect("two bridges");
    assert_eq!(body.axes().len(), b601(&drive).expect("axes").len());
    let mut one = Bridges {
        buses: BTreeMap::from([("BOTH".to_owned(), Sim::b601(&[1, 2, 3, 4, 5, 6, 7]))]),
        ..Bridges::default()
    };
    let mut body = open(
        &drive,
        &commissioning(&drive, &[("arm", "BOTH"), ("gripper", "BOTH")]),
        &mut one,
    )
    .expect("one shared bridge");
    // One bridge carrying both chains is opened once.
    assert_eq!(one.opened, ["BOTH"]);
    let receipt = body
        .command(&[0.0; 7])
        .expect("a command on the shared bridge");
    assert_eq!(receipt.observed.len(), 7);
    assert!(body.stop().is_proven());
}

#[test]
fn the_humanoid_upper_body_opens_on_its_one_bridge() {
    let drive = drive("sentient-humanoid-upper-body");
    assert_eq!(ports(&drive).expect("ports"), &["can"]);
    let axes = humanoid_upper_body(&drive).expect("axes");
    let mut bridges = Bridges {
        buses: BTreeMap::from([("CAN".to_owned(), Sim::for_axes(&axes))]),
        ..Bridges::default()
    };
    let mut body = open(
        &drive,
        &commissioning(&drive, &[("can", "CAN")]),
        &mut bridges,
    )
    .expect("humanoid");
    assert_eq!(body.axes().len(), axes.len());
    assert!(body.stop().is_proven());
}

/// The static upper body's provisional ports, opened for a supervised bring-up.
const BRING_UP: OpenOptions = OpenOptions {
    allow_provisional: &["left_gripper", "right_gripper", "neck"],
    motion: sx_embodiment_bodies::Motion::Standard,
};

/// Open with every provisional port opted in, as a supervised bring-up does.
fn bring_up(
    drive: &InstanceDrive,
    commissioning: &Commissioning,
    calibrations: &ServoCalibrations,
    source: &mut dyn PortSource,
) -> Result<Body, OpenError> {
    open_with(drive, commissioning, calibrations, BRING_UP, source)
}

/// The static upper body's Feetech ports, by the bridge serial commissioning names each.
const FEETECH_PORTS: [(&str, &str); 3] = [
    ("left_gripper", "5AB0158173"),
    ("right_gripper", "5B91028463"),
    ("neck", "5A7C118709"),
];

/// What the read-only probe of the robot found on its Feetech buses.
fn probe() -> serde_json::Value {
    serde_json::from_str(include_str!("fixtures/static-upper-body-probe.json")).expect("probe")
}

/// The probe's calibration registers, as `LeRobot` calibration files per port.
fn probed_calibrations() -> ServoCalibrations {
    let probe = probe();
    FEETECH_PORTS
        .iter()
        .fold(ServoCalibrations::new(), |calibrations, (port, _)| {
            calibrations
                .with_lerobot(port, &probe["calibration"][port].to_string())
                .expect("a LeRobot calibration")
        })
}

/// A simulated bus per Feetech port, holding the probe's registers and resting where the
/// probe found each servo.
fn probed_buses() -> BTreeMap<String, SimBus> {
    let probe = probe();
    FEETECH_PORTS
        .iter()
        .map(|(port, serial)| {
            let servos: Vec<(u8, MotorCalibration)> = probe["calibration"][port]
                .as_object()
                .expect("motors")
                .values()
                .map(|motor| {
                    let field = |name: &str| motor[name].as_i64().expect(name);
                    (
                        u8::try_from(field("id")).expect("id"),
                        MotorCalibration {
                            drive_mode: field("drive_mode") == 1,
                            homing_offset: i16::try_from(field("homing_offset")).expect("offset"),
                            range_min: u16::try_from(field("range_min")).expect("min"),
                            range_max: u16::try_from(field("range_max")).expect("max"),
                        },
                    )
                })
                .collect();
            let bus = SimBus::sts3215(&servos);
            for (id, raw) in probe["present_position"][port].as_object().expect("rest") {
                bus.rest_at(
                    id.parse().expect("an id"),
                    u16::try_from(raw.as_u64().expect("ticks")).expect("ticks"),
                );
            }
            ((*serial).to_owned(), bus)
        })
        .collect()
}

fn static_commissioning(drive: &InstanceDrive) -> Commissioning {
    let mut ports = vec![("can", "CAN")];
    ports.extend(FEETECH_PORTS);
    commissioning(drive, &ports)
}

#[test]
fn the_static_upper_body_opens_across_its_can_bus_and_three_feetech_buses_and_stops_all() {
    let drive = drive("sentient-static-upper-body");
    assert_eq!(
        ports(&drive).expect("ports"),
        &["can", "left_gripper", "right_gripper", "neck"]
    );
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    assert_eq!(axes.len(), 15);
    let can = Sim::for_axes(&axes);
    let serial = probed_buses();
    let mut bridges = Bridges {
        buses: BTreeMap::from([("CAN".to_owned(), can.clone())]),
        serial: serial.clone(),
        opened: Vec::new(),
    };
    let mut body = bring_up(
        &drive,
        &static_commissioning(&drive),
        &probed_calibrations(),
        &mut bridges,
    )
    .expect("static upper body");
    assert_eq!(
        bridges.opened,
        [
            "CAN",
            "5AB0158173@1000000",
            "5B91028463@1000000",
            "5A7C118709@1000000"
        ]
    );
    // The torso and arms, then each gripper's two fingers, then the neck, as the native state
    // order has them.
    let joints: Vec<&str> = body.axes().iter().map(|axis| axis.joint.as_str()).collect();
    assert_eq!(joints.len(), 25);
    assert_eq!(joints[0], "torso_joint");
    assert_eq!(
        joints[15..21],
        [
            "left_gripper_left_finger_joint",
            "left_gripper_right_finger_joint",
            "right_gripper_left_finger_joint",
            "right_gripper_right_finger_joint",
            "so101_shoulder_pan_joint",
            "so101_shoulder_lift_joint",
        ]
    );
    // The Damiao bus's own budget, then four 10 ms exchanges for each of ten servos.
    let damiao = sx_damiao_can::static_upper_body::STATIC_UPPER_BODY
        .open(Sim::for_axes(&axes), &drive)
        .expect("a lone Damiao chain")
        .stop_budget();
    assert_eq!(body.stop_budget(), damiao + Duration::from_millis(400));
    // Where every axis rests, in state order: the neck's camera tilt (id 6), found ~1000 ticks
    // below its calibrated minimum, is reported there, far outside what its unit reaches.
    let rest = body.last_observed().expect("every bus observed at open");
    assert_eq!(rest.len(), 25);
    let tilt = rest[24];
    assert!(tilt < body.commandable()[24].lower - 1.0, "{tilt}");
    let receipt = body.command(&rest_inside(&body)).expect("a command");
    // The Feetech SYNC WRITEs have no answer, so the evidence is a dispatch; every bus still
    // observes every axis, the Feetech ones through their SYNC READs.
    assert_eq!(receipt.evidence, Evidence::DispatchAttempted);
    assert_eq!(receipt.observed.len(), 25);
    assert!(receipt.observed.iter().all(|joint| joint.is_finite()));
    assert!(
        (receipt.observed[24] - tilt).abs() < 1e-9,
        "the tilt has not moved yet"
    );
    assert_eq!(
        body.last_observed(),
        Some(receipt.observed),
        "every bus reports where its command's answers observed it"
    );
    assert!(can.state().motors.values().any(|motor| motor.state == 1));
    assert!(torques(&serial, 1));
    let stop = body.stop();
    assert!(stop.is_proven(), "{stop:?}");
    assert!(can.state().motors.values().all(|motor| motor.state == 0));
    assert!(torques(&serial, 0));
    assert!(body.last_observed().is_some(), "read again after the stop");
    // A neck servo that stops answering leaves the whole stop unproven; every bus still stops.
    body.command(&rest_inside(&body)).expect("re-enabled");
    serial["5A7C118709"].kill(4);
    let stop = body.stop();
    assert_eq!(stop.unproven, [4]);
    assert!(can.state().motors.values().all(|motor| motor.state == 0));
    assert_eq!(body.last_observed(), None, "the neck could not be read");
    // A target outside a neck joint's bounds reaches no bus.
    let sent = can.sent();
    let written: Vec<usize> = serial
        .values()
        .map(|bus| bus.state().written.len())
        .collect();
    let mut far = rest_inside(&body);
    far[24] = 3.0;
    assert!(body.command(&far).is_err());
    assert_eq!(can.sent(), sent);
    assert_eq!(
        serial
            .values()
            .map(|bus| bus.state().written.len())
            .collect::<Vec<_>>(),
        written
    );
}

/// The static upper body's commissioning with `out` out of service.
fn static_commissioning_without(drive: &InstanceDrive, out: &[&str]) -> Commissioning {
    let mut ports: BTreeMap<String, String> =
        BTreeMap::from([("can".to_owned(), "CAN".to_owned())]);
    ports.extend(FEETECH_PORTS.map(|(port, serial)| (port.to_owned(), serial.to_owned())));
    let document = serde_json::json!({
        "schema": "sx.station-commissioning/v1",
        "instance": drive.instance,
        "pod_id": "pod-a",
        "pod_revision": 3,
        "ports": ports,
        "out_of_service": out,
    });
    Commissioning::parse(&document.to_string(), &drive.instance).expect("commissioning")
}

/// The joints of `body` on `port`, in state order.
fn joints_on(body: &Body, port: &str) -> Vec<String> {
    body.axes()
        .iter()
        .filter(|axis| axis.port == port)
        .map(|axis| axis.joint.clone())
        .collect()
}

/// Every one of `readings` is an axis out of service.
fn all_out_of_service(readings: &[sx_embodiment_drivers::AxisReading]) -> bool {
    readings.iter().all(|reading| {
        *reading
            == sx_embodiment_drivers::AxisReading::Missing(
                sx_embodiment_drivers::MissingReason::OutOfService,
            )
    })
}

#[test]
fn a_bus_wholly_out_of_service_keeps_its_axes_and_nothing_reaches_it_while_the_rest_drives() {
    let drive = drive("sentient-static-upper-body");
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let calibrations = probed_calibrations();
    let arms: Vec<&str> = axes.iter().map(|axis| axis.axis.joint.as_str()).collect();
    let out = static_commissioning_without(&drive, &arms);
    for available in [false, true] {
        let (can, serial, mut bridges) = static_bridges(&axes);
        let mut body = if available {
            let opened = open_available(&drive, &out, &calibrations, BRING_UP, &mut bridges)
                .expect("opens without its arms");
            assert!(opened.unopened.is_empty(), "nothing was asked and silent");
            opened.body
        } else {
            bring_up(&drive, &out, &calibrations, &mut bridges).expect("opens without its arms")
        };
        assert!(!bridges.opened.contains(&"CAN".to_owned()));
        assert_eq!(body.axes().len(), 25);
        assert_eq!(body.unavailable(), (0..15).collect::<Vec<_>>());
        let readings = body.read_positions();
        assert!(all_out_of_service(&readings[..15]));
        assert!(
            readings[15..]
                .iter()
                .all(sx_embodiment_drivers::AxisReading::is_fresh)
        );
        // A whole target, one for every joint, drives the grippers and the neck alone.
        let receipt = body.command(&rest_inside(&body)).expect("a command");
        assert_eq!(receipt.observed.len(), 25);
        assert!(receipt.observed[..15].iter().all(|joint| joint.is_nan()));
        assert!(receipt.observed[15..].iter().all(|joint| joint.is_finite()));
        assert!(torques(&serial, 1));
        let stop = body.stop();
        assert!(stop.is_proven(), "{stop:?}");
        assert_eq!(stop.unreached.len(), 15, "no stop reached the arms");
        assert!(torques(&serial, 0));
        assert_eq!(can.state().frames.len(), 0, "not one frame on the CAN bus");
    }
    // Read only, the same layout, and the bus is not opened either.
    let (can, _, mut bridges) = static_bridges(&axes);
    let mut observer =
        observe(&drive, &out, &calibrations, BRING_UP, &mut bridges).expect("observer");
    assert_eq!(observer.axes().len(), 25);
    let readings = observer.read_positions();
    assert!(all_out_of_service(&readings[..15]));
    assert!(
        readings[15..]
            .iter()
            .all(sx_embodiment_drivers::AxisReading::is_fresh)
    );
    assert_eq!(can.state().frames.len(), 0);
}

#[test]
fn a_bus_is_taken_wholly_out_of_service_and_put_back_in_place() {
    let drive = drive("sentient-static-upper-body");
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let calibrations = probed_calibrations();
    let whole = static_commissioning(&drive);
    let arms: Vec<&str> = axes.iter().map(|axis| axis.axis.joint.as_str()).collect();
    let out = static_commissioning_without(&drive, &arms);
    let serving = static_setup(&whole, &calibrations);
    let without = static_setup(&out, &calibrations);
    let (can, _, mut bridges) = static_bridges(&axes);
    let mut body = bring_up(&drive, &whole, &calibrations, &mut bridges).expect("body");
    assert!(body.stop().is_proven());
    let can_port = ["can".to_owned()];
    assert_eq!(
        changed_ports(&drive, serving, without).expect("in place"),
        can_port
    );
    bridges.opened.clear();
    let sent = can.state().frames.len();
    let mut body =
        reopen_ports(body, &drive, without, &can_port, &mut bridges).expect("without its arms");
    assert!(bridges.opened.is_empty(), "no bridge is opened");
    assert_eq!(body.unavailable(), (0..15).collect::<Vec<_>>());
    body.command(&rest_inside(&body)).expect("the rest drives");
    assert!(body.stop().is_proven());
    assert_eq!(can.state().frames.len(), sent);
    // There is no bridge to close for silence, and no probe asks it.
    assert!(matches!(
        close_silent(&mut body, &drive, without, "can"),
        Err(OpenError::NotInPlace(_))
    ));
    let probed = probe_unopened(&drive, without, &can_port, &mut bridges).expect("a probe");
    assert!(probed.opened.is_empty() && probed.refused.is_empty());
    assert!(bridges.opened.is_empty());
    // Measured again on a lent bus and put back, every arm axis is available again.
    lend_port(&mut body, &drive, without, "can").expect("lent to the calibration tool");
    assert_eq!(
        changed_ports(&drive, without, serving).expect("in place"),
        can_port
    );
    let mut body =
        reopen_ports(body, &drive, serving, &can_port, &mut bridges).expect("with its arms");
    assert_eq!(bridges.opened, ["CAN"]);
    assert!(body.unavailable().is_empty());
    assert!(fresh_positions(&body.read_positions()).is_some());
}

#[test]
fn a_provisional_bus_wholly_out_of_service_keeps_its_axes_with_no_calibration_and_no_opt_in() {
    let drive = drive("sentient-static-upper-body");
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let calibrations = probed_calibrations();
    let (_, _, mut bridges) = static_bridges(&axes);
    let whole = bring_up(
        &drive,
        &static_commissioning(&drive),
        &calibrations,
        &mut bridges,
    )
    .expect("body");
    let fingers = joints_on(&whole, "left_gripper");
    let fingers: Vec<&str> = fingers.iter().map(String::as_str).collect();
    assert_eq!(fingers.len(), 2);
    // Its servo table was lost: it is calibrated on no file, so nothing opts it in.
    let others = OpenOptions {
        allow_provisional: &["right_gripper", "neck"],
        motion: sx_embodiment_bodies::Motion::Standard,
    };
    let (_, _, mut bridges) = static_bridges(&axes);
    let mut out = static_commissioning_without(&drive, &fingers);
    let body = open_with(&drive, &out, &calibrations, others, &mut bridges).expect("opens");
    assert_eq!(body.axes(), whole.axes());
    assert_eq!(body.unavailable(), [15, 16]);
    assert!(!bridges.opened.iter().any(|port| port.starts_with("5AB0")));
    // It needs no bridge named, and one it shares with a serial bus is no conflict.
    out.ports.remove("left_gripper");
    let (_, _, mut bridges) = static_bridges(&axes);
    let body = open_with(&drive, &out, &calibrations, others, &mut bridges).expect("opens");
    assert_eq!(body.axes().len(), 25);
    out.ports.insert("left_gripper".to_owned(), NECK.to_owned());
    let (_, _, mut bridges) = static_bridges(&axes);
    let body = open_with(&drive, &out, &calibrations, others, &mut bridges).expect("opens");
    assert_eq!(body.axes().len(), 25);
    // With a joint still in service it is a closed port as before, outside the body.
    let one = static_commissioning_without(&drive, &fingers[..1]);
    let (_, _, mut bridges) = static_bridges(&axes);
    let body = open_with(&drive, &one, &calibrations, others, &mut bridges).expect("opens");
    assert_eq!(body.axes().len(), 23);
}

#[test]
fn a_body_whose_only_bus_is_wholly_out_of_service_opens_with_every_axis_unavailable() {
    // A serial body with no calibration at all, and a CAN body.
    let so101 = so101_drive();
    let humanoid = drive("sentient-humanoid-upper-body");
    for (drive, port) in [(&so101, "serial"), (&humanoid, "can")] {
        let mut out = commissioning(drive, &[(port, "ONLY")]);
        out.out_of_service = drive
            .joints
            .iter()
            .map(|joint| joint.joint.clone())
            .collect();
        // Nothing is attached: any bridge asked for would refuse the open.
        let mut bridges = Bridges::default();
        let mut body = open(drive, &out, &mut bridges).expect("opens");
        let width = body.axes().len();
        assert_eq!(width, drive.joints.len());
        assert_eq!(body.unavailable(), (0..width).collect::<Vec<_>>());
        assert!(all_out_of_service(&body.read_positions()));
        let receipt = body.command(&rest_inside(&body)).expect("reaches nothing");
        assert!(receipt.observed.iter().all(|joint| joint.is_nan()));
        let stop = body.stop();
        assert!(stop.is_proven(), "{stop:?}");
        assert_eq!(stop.unreached.len(), width);
        assert!(bridges.opened.is_empty());
    }
}

#[test]
fn a_bus_wholly_out_of_service_leaves_the_bus_on_the_same_can_bridge_driving() {
    let drive = drive("b601-dm");
    let bus = Sim::b601(&[1, 2, 3, 4, 5, 6, 7]);
    let mut bridges = Bridges {
        buses: BTreeMap::from([("BOTH".to_owned(), bus.clone())]),
        ..Bridges::default()
    };
    let mut out = commissioning(&drive, &[("arm", "BOTH"), ("gripper", "BOTH")]);
    let gripper = drive.joints.last().expect("the gripper").joint.clone();
    out.out_of_service.insert(gripper);
    let mut body = open(&drive, &out, &mut bridges).expect("opens");
    assert_eq!(bridges.opened, ["BOTH"]);
    assert_eq!(body.unavailable(), [6]);
    let receipt = body.command(&[0.0; 7]).expect("the arm drives");
    assert!(receipt.observed[..6].iter().all(|joint| joint.is_finite()));
    assert!(receipt.observed[6].is_nan());
    assert!(body.stop().is_proven());
    assert!(
        !bus.state().frames.iter().any(|frame| addresses(frame, 7)),
        "no frame reached the gripper's motor"
    );
}

/// The neck's pan servo recalibrated on the robot (homing offset -700): its register written,
/// as `sx-commission calibrate apply` writes it, and the calibrations with its new file.
fn recalibrate_neck_pan(neck: &SimBus) -> ServoCalibrations {
    let mut probe = probe();
    probe["calibration"]["neck"]["so101_shoulder_pan_joint"]["homing_offset"] = (-700).into();
    let recalibrated =
        FEETECH_PORTS
            .iter()
            .fold(ServoCalibrations::new(), |calibrations, (port, _)| {
                calibrations
                    .with_lerobot(port, &probe["calibration"][port].to_string())
                    .expect("a LeRobot calibration")
            });
    {
        // Sign-magnitude at bit 11, at Ofs_L (31).
        let offset = (700_u16 | (1 << 11)).to_le_bytes();
        let mut state = neck.state();
        let registers = state.servos.get_mut(&1).expect("the pan servo");
        registers[31] = offset[0];
        registers[32] = offset[1];
    }
    recalibrated
}

#[test]
fn a_changed_commissioning_reopens_only_the_buses_it_changes_and_leaves_the_rest_open() {
    let drive = drive("sentient-static-upper-body");
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let can = Sim::for_axes(&axes);
    let serial = probed_buses();
    let mut bridges = Bridges {
        buses: BTreeMap::from([("CAN".to_owned(), can.clone())]),
        serial: serial.clone(),
        opened: Vec::new(),
    };
    let commissioning = static_commissioning(&drive);
    let calibrations = probed_calibrations();
    let before = Setup {
        commissioning: &commissioning,
        calibrations: &calibrations,
        options: BRING_UP,
    };
    let body = bring_up(&drive, &commissioning, &calibrations, &mut bridges).expect("body");
    bridges.opened.clear();
    assert!(
        changed_ports(&drive, before, before)
            .expect("same")
            .is_empty(),
        "an unchanged setup reopens nothing"
    );

    // The neck's pan servo is recalibrated: its register is written on the robot, then its
    // calibration file. Only the neck's bus closes and opens again; the CAN bus is untouched.
    let recalibrated = recalibrate_neck_pan(&serial["5A7C118709"]);
    let after = Setup {
        calibrations: &recalibrated,
        ..before
    };
    assert_eq!(
        changed_ports(&drive, before, after).expect("in place"),
        ["neck"]
    );
    let frames = can.state().frames.len();
    let body = reopen_ports(body, &drive, after, &["neck".to_owned()], &mut bridges)
        .expect("the neck opens again");
    assert_eq!(bridges.opened, ["5A7C118709@1000000"]);
    assert_eq!(
        can.state().frames.len(),
        frames,
        "the CAN bus is not touched"
    );
    assert_eq!(body.axes().len(), 25);

    // A finger taken out of service reopens its gripper; the torso, the CAN bus. Each keeps
    // its place in the vector.
    let out = static_commissioning_without(&drive, &["left_gripper_left_finger_joint"]);
    let finger = Setup {
        commissioning: &out,
        ..after
    };
    assert_eq!(
        changed_ports(&drive, after, finger).expect("in place"),
        ["left_gripper"]
    );
    bridges.opened.clear();
    let body = reopen_ports(
        body,
        &drive,
        finger,
        &["left_gripper".to_owned()],
        &mut bridges,
    )
    .expect("the gripper opens again");
    assert_eq!(bridges.opened, ["5AB0158173@1000000"]);
    assert_eq!(body.axes().len(), 25);
    assert_eq!(body.unavailable(), [15]);
    let torso = static_commissioning_without(&drive, &["torso_joint"]);
    let torso = Setup {
        commissioning: &torso,
        ..after
    };
    assert_eq!(
        changed_ports(&drive, finger, torso).expect("in place"),
        ["can", "left_gripper"]
    );

    // A calibration the servo does not hold refuses as it opens, and the body is gone with it:
    // the station opens it anew.
    let mut body = reopen_ports(
        body,
        &drive,
        after,
        &["left_gripper".to_owned()],
        &mut bridges,
    )
    .expect("the finger back in service");
    assert!(body.unavailable().is_empty());
    assert!(body.stop().is_proven());
    let stale = probed_calibrations();
    let stale = Setup {
        calibrations: &stale,
        ..after
    };
    assert!(reopen_ports(body, &drive, stale, &["neck".to_owned()], &mut bridges).is_err());
}

#[test]
fn a_bus_lent_to_a_tool_keeps_its_axes_as_unavailable_data_and_comes_back() {
    let drive = drive("sentient-static-upper-body");
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let can = Sim::for_axes(&axes);
    let serial = probed_buses();
    let mut bridges = Bridges {
        buses: BTreeMap::from([("CAN".to_owned(), can.clone())]),
        serial: serial.clone(),
        opened: Vec::new(),
    };
    let commissioning = static_commissioning(&drive);
    let calibrations = probed_calibrations();
    let setup = Setup {
        commissioning: &commissioning,
        calibrations: &calibrations,
        options: BRING_UP,
    };
    let mut body = bring_up(&drive, &commissioning, &calibrations, &mut bridges).expect("body");
    assert!(body.stop().is_proven());
    let neck = &serial["5A7C118709"];
    let written = neck.state().written.len();
    let frames = can.state().frames.len();
    lend_port(&mut body, &drive, setup, "neck").expect("lent");
    // The neck's six axes keep their place, unavailable; nothing reaches its bus or the CAN.
    assert_eq!(body.axes().len(), 25);
    let readings = body.read_positions();
    assert!(readings[19..25].iter().all(|reading| !reading.is_fresh()));
    assert!(
        readings[..15]
            .iter()
            .all(sx_embodiment_drivers::AxisReading::is_fresh)
    );
    let stop = body.stop();
    assert!(stop.is_proven(), "{stop:?}");
    assert_eq!(stop.unreached, [1, 2, 3, 4, 5, 6]);
    assert_eq!(
        neck.state().written.len(),
        written,
        "the lent bus is the tool's"
    );
    // The tool recalibrates the pan servo, then the station takes the bus back with it.
    let recalibrated = recalibrate_neck_pan(neck);
    let back = Setup {
        calibrations: &recalibrated,
        ..setup
    };
    bridges.opened.clear();
    let mut body =
        reopen_ports(body, &drive, back, &["neck".to_owned()], &mut bridges).expect("taken back");
    assert_eq!(bridges.opened, ["5A7C118709@1000000"]);
    assert!(
        body.read_positions()
            .iter()
            .all(sx_embodiment_drivers::AxisReading::is_fresh)
    );
    assert!(body.stop().is_proven());
    assert!(
        can.state().frames.len() > frames,
        "the CAN bus answered the stops throughout"
    );
    assert!(matches!(
        lend_port(&mut body, &drive, back, "tail"),
        Err(OpenError::NotInPlace(_))
    ));
    assert_eq!(body.axes().len(), 25, "a refusal leaves the body whole");
}

#[test]
fn a_port_on_another_bridge_or_another_set_of_open_ports_is_another_body() {
    let drive = drive("sentient-static-upper-body");
    let commissioning = static_commissioning(&drive);
    let calibrations = probed_calibrations();
    let before = Setup {
        commissioning: &commissioning,
        calibrations: &calibrations,
        options: BRING_UP,
    };
    let mut moved = commissioning.clone();
    moved.ports.insert("neck".to_owned(), "ANOTHER".to_owned());
    let moved = Setup {
        commissioning: &moved,
        ..before
    };
    assert!(matches!(
        changed_ports(&drive, before, moved),
        Err(OpenError::NotInPlace(_))
    ));
    let fewer = Setup {
        options: OpenOptions {
            allow_provisional: &["left_gripper", "right_gripper"],
            motion: sx_embodiment_bodies::Motion::Standard,
        },
        ..before
    };
    assert!(matches!(
        changed_ports(&drive, before, fewer),
        Err(OpenError::NotInPlace(_))
    ));
}

/// The static upper body's bridges: the CAN bus answering and each Feetech bus as probed.
fn static_bridges(
    axes: &[sx_damiao_can::chain::DamiaoAxis],
) -> (Sim, BTreeMap<String, SimBus>, Bridges) {
    let can = Sim::for_axes(axes);
    let serial = probed_buses();
    let bridges = Bridges {
        buses: BTreeMap::from([("CAN".to_owned(), can.clone())]),
        serial: serial.clone(),
        opened: Vec::new(),
    };
    (can, serial, bridges)
}

const NECK: &str = "5A7C118709";

#[test]
fn a_silent_serial_bus_stays_in_the_body_as_unavailable_data_its_bridge_held_and_disabled() {
    let drive = drive("sentient-static-upper-body");
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let commissioning = static_commissioning(&drive);
    // The Spark, 10-27: one neck servo did not answer the open ("bus_id 3: RxTimeout"); the
    // rest were left holding torque by an earlier run.
    let (_, serial, mut bridges) = static_bridges(&axes);
    serial[NECK].kill(3);
    assert!(
        matches!(
            open_with(
                &drive,
                &commissioning,
                &probed_calibrations(),
                BRING_UP,
                &mut bridges
            ),
            Err(OpenError::Chain(BusError::Feetech(
                FeetechChainError::Comm { bus_id: 3, .. }
            )))
        ),
        "a supervised bring-up still refuses it"
    );
    let (can, serial, mut bridges) = static_bridges(&axes);
    serial[NECK].kill(3);
    let alive: Vec<u8> = serial[NECK]
        .state()
        .servos
        .keys()
        .copied()
        .filter(|id| *id != 3)
        .collect();
    for id in &alive {
        serial[NECK].state().servos.get_mut(id).expect("servo")[40] = 1;
    }
    let opened = open_available(
        &drive,
        &commissioning,
        &probed_calibrations(),
        BRING_UP,
        &mut bridges,
    )
    .expect("the robot opens without its neck");
    let mut body = opened.body;
    assert_eq!(opened.unopened.len(), 1);
    assert_eq!(opened.unopened[0].0, "neck");
    assert!(opened.unopened[0].1.is_chain_silence());
    // Its bridge was opened again and is held: no other process can take the bus.
    assert_eq!(
        bridges
            .opened
            .iter()
            .filter(|opened| opened.starts_with(NECK))
            .count(),
        2
    );
    // Every servo that answers was sent its torque off at once.
    assert!(alive.iter().all(|id| serial[NECK].state().torque(*id) == 0));
    // The contract never shrinks: all 25 axes, the neck's six unavailable in their places.
    assert_eq!(body.axes().len(), 25);
    assert_eq!(body.unavailable(), vec![19, 20, 21, 22, 23, 24]);
    let readings = body.read_positions();
    for reading in &readings[19..] {
        assert_eq!(
            *reading,
            sx_embodiment_drivers::AxisReading::Missing(
                sx_embodiment_drivers::MissingReason::Unavailable
            )
        );
    }
    assert!(
        readings[..19]
            .iter()
            .all(|reading| reading.position().is_some())
    );
    // The rest drives; the neck is never commanded.
    let rest = body
        .last_observed()
        .expect("the opened buses report where they rest");
    assert!(rest[..19].iter().all(|joint| joint.is_finite()));
    let written = serial[NECK].state().written.len();
    let receipt = body.command(&rest_inside(&body)).expect("a command");
    assert!(receipt.observed[19..].iter().all(|joint| joint.is_nan()));
    assert!(can.state().motors.values().any(|motor| motor.state == 1));
    assert_eq!(
        serial[NECK].state().written.len(),
        written,
        "the neck is never commanded"
    );
    // A stop proves what it drives and names the neck's servos unreached: nothing proves them.
    let stop = body.stop();
    assert!(stop.is_proven(), "{stop:?}");
    assert_eq!(stop.unreached.len(), 6);
    assert_eq!(
        serial[NECK].state().written.len(),
        written + 1,
        "a disable at the stop"
    );
    assert!(can.state().motors.values().all(|motor| motor.state == 0));
    assert!(!stop.prove().expect("proven").observed_disabled());
}

#[test]
fn an_absent_bridge_leaves_its_bus_unavailable_and_any_other_bridge_refusal_refuses_untouched() {
    let drive = drive("sentient-static-upper-body");
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let commissioning = static_commissioning(&drive);
    let (_, _, mut bridges) = static_bridges(&axes);
    bridges.serial.remove("5AB0158173");
    assert!(matches!(
        open_with(&drive, &commissioning, &probed_calibrations(), BRING_UP, &mut bridges),
        Err(OpenError::NotAttached(serial)) if serial == "5AB0158173"
    ));
    let (_, _, mut bridges) = static_bridges(&axes);
    bridges.serial.remove("5AB0158173");
    let opened = open_available(
        &drive,
        &commissioning,
        &probed_calibrations(),
        BRING_UP,
        &mut bridges,
    )
    .expect("the robot opens without its left gripper");
    assert_eq!(opened.unopened.len(), 1);
    assert_eq!(opened.unopened[0].0, "left_gripper");
    assert!(matches!(opened.unopened[0].1, OpenError::NotAttached(_)));
    assert_eq!(opened.body.unavailable(), vec![15, 16]);
    // A bridge that is attached and refused (held by another process, refused by the host)
    // refuses the body before any chain opens: no bus is written.
    let (can, serial, bridges) = static_bridges(&axes);
    let mut refusing = Refusing {
        inner: bridges,
        serial: "5B91028463",
    };
    assert!(matches!(
        open_available(
            &drive,
            &commissioning,
            &probed_calibrations(),
            BRING_UP,
            &mut refusing
        ),
        Err(OpenError::Port { .. })
    ));
    assert_eq!(can.sent(), 0, "no CAN frame before the refusal");
    assert!(serial.values().all(|bus| bus.state().written.is_empty()));
    // Nothing attached is still the robot, every axis unavailable: its cameras are a robot's.
    let opened = open_available(
        &drive,
        &commissioning,
        &probed_calibrations(),
        BRING_UP,
        &mut Bridges::default(),
    )
    .expect("a robot with nothing attached opens");
    assert_eq!(opened.unopened.len(), 4);
    assert_eq!(opened.body.unavailable(), (0..25).collect::<Vec<_>>());
}

/// The static upper body's setup as `static_commissioning` places it, opened with `BRING_UP`.
fn static_setup<'a>(
    commissioning: &'a Commissioning,
    calibrations: &'a ServoCalibrations,
) -> Setup<'a> {
    Setup {
        commissioning,
        calibrations,
        options: BRING_UP,
    }
}

#[test]
fn a_can_bus_nothing_acknowledges_opens_as_unavailable_data_and_is_opened_live_when_it_answers() {
    let drive = drive("sentient-static-upper-body");
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let commissioning = static_commissioning(&drive);
    let calibrations = probed_calibrations();
    // The Spark, 11-03: the arms' power off, the ZLG's channel judged nothing answering after
    // the open's first frames went out ("the CAN link failed; and the disable of bus_ids [24]
    // could not be sent, so they may hold torque").
    let (can, serial, mut bridges) = static_bridges(&axes);
    can.power(false);
    can.fail_next(&[std::io::ErrorKind::NotConnected; 64]);
    let opened = open_available(
        &drive,
        &commissioning,
        &calibrations,
        BRING_UP,
        &mut bridges,
    )
    .expect("the robot opens with its arms powered off");
    can.state().failures.clear();
    assert_eq!(opened.unopened.len(), 1);
    assert_eq!(opened.unopened[0].0, "can");
    assert!(
        opened.unopened[0].1.is_nothing_answering(),
        "{}",
        opened.unopened[0].1
    );
    assert!(opened.unopened[0].1.is_chain_silence());
    let mut body = opened.body;
    assert_eq!(body.axes().len(), 25);
    assert_eq!(body.unavailable(), (0..15).collect::<Vec<_>>());
    // The grippers and neck drive; the arms are never commanded.
    let sent = can.sent();
    let receipt = body.command(&rest_inside(&body)).expect("a command");
    assert!(receipt.observed[..15].iter().all(|joint| joint.is_nan()));
    assert_eq!(
        can.sent(),
        sent,
        "nothing is sent to a bus that did not open"
    );
    let stop = body.stop();
    assert!(stop.is_proven(), "{stop:?}");
    assert_eq!(
        stop.unreached.len(),
        15,
        "every motor of the bus is unreached"
    );
    // While the power is off a probe finds nothing, and asks no serial bus.
    let written: usize = serial.values().map(|bus| bus.state().written.len()).sum();
    let setup = static_setup(&commissioning, &calibrations);
    let every = ["can".to_owned(), "neck".to_owned()];
    let probed = probe_unopened(&drive, setup, &every, &mut bridges).expect("a probe");
    assert!(probed.opened.is_empty() && probed.refused.is_empty());
    assert_eq!(
        serial
            .values()
            .map(|bus| bus.state().written.len())
            .sum::<usize>(),
        written,
        "a probe never touches a serial bus"
    );
    let answered =
        open_unopened(&mut body, &drive, setup, &every[..1], &mut bridges).expect("still silent");
    assert!(answered.opened.is_empty() && answered.refused.is_empty());
    assert_eq!(body.unavailable(), (0..15).collect::<Vec<_>>());
    // Power back: the probe finds the bus answering and leaves every motor disabled, and the
    // bus opens into the running body.
    can.power(true);
    assert_eq!(
        probe_unopened(&drive, setup, &every, &mut bridges)
            .expect("a probe")
            .opened,
        ["can"]
    );
    assert!(can.state().motors.values().all(|motor| motor.state == 0));
    let answered =
        open_unopened(&mut body, &drive, setup, &every[..1], &mut bridges).expect("opened");
    assert_eq!(answered.opened, ["can"]);
    assert!(answered.refused.is_empty());
    assert!(
        body.unavailable().is_empty(),
        "every arm axis available again"
    );
    let receipt = body.command(&rest_inside(&body)).expect("a command");
    assert!(
        receipt.observed[1..15]
            .iter()
            .all(|joint| joint.is_finite())
    );
    assert!(body.stop().is_proven());
}

#[test]
fn a_can_bus_whose_power_is_cut_while_the_body_runs_closes_as_unavailable_data_and_opens_again() {
    let drive = drive("sentient-static-upper-body");
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let commissioning = static_commissioning(&drive);
    let calibrations = probed_calibrations();
    let setup = static_setup(&commissioning, &calibrations);
    // The Spark, 11-03: the robot opened with its arms answering, then their power was cut.
    let (can, _serial, mut bridges) = static_bridges(&axes);
    let mut body = open_available(
        &drive,
        &commissioning,
        &calibrations,
        BRING_UP,
        &mut bridges,
    )
    .expect("opens with every bus")
    .body;
    assert!(body.unavailable().is_empty());
    assert!(
        body.read_positions()[..15]
            .iter()
            .all(sx_embodiment_drivers::AxisReading::is_fresh)
    );
    assert!(body.stop().is_proven());
    can.power(false);
    assert!(
        body.read_positions()[..15]
            .iter()
            .all(|reading| !reading.is_fresh()),
        "no arm answers once the power is cut"
    );
    // A serial bus is never closed for silence: it is read again as its servos answer.
    assert!(matches!(
        close_silent(&mut body, &drive, setup, "neck"),
        Err(OpenError::NotInPlace(_))
    ));
    close_silent(&mut body, &drive, setup, "can").expect("closed");
    assert_eq!(body.unavailable(), (0..15).collect::<Vec<_>>());
    let sent = can.sent();
    let receipt = body
        .command(&rest_inside(&body))
        .expect("the neck and grippers drive");
    assert!(receipt.observed[..15].iter().all(|joint| joint.is_nan()));
    assert_eq!(can.sent(), sent, "nothing is sent to the closed bus");
    let stop = body.stop();
    assert!(stop.is_proven(), "{stop:?}");
    assert_eq!(stop.unreached.len(), 15);
    // Asked like a bus that did not open: silent while the power is off, opened when it is on.
    let ports = ["can".to_owned()];
    let probed = probe_unopened(&drive, setup, &ports, &mut bridges).expect("a probe");
    assert!(probed.opened.is_empty() && probed.refused.is_empty());
    can.power(true);
    assert_eq!(
        probe_unopened(&drive, setup, &ports, &mut bridges)
            .expect("a probe")
            .opened,
        ports
    );
    let answered = open_unopened(&mut body, &drive, setup, &ports, &mut bridges).expect("opened");
    assert_eq!(answered.opened, ports);
    assert!(body.unavailable().is_empty());
    assert!(
        can.state().motors.values().all(|motor| motor.state == 0),
        "opened disabled"
    );
    assert!(
        body.read_positions()[1..15]
            .iter()
            .all(sx_embodiment_drivers::AxisReading::is_fresh)
    );
    assert!(body.stop().is_proven());
}

#[test]
fn a_body_every_bus_of_which_is_silent_opens_and_a_can_motor_that_answers_wrongly_is_refused() {
    let drive = drive("sentient-static-upper-body");
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let commissioning = static_commissioning(&drive);
    let (can, serial, mut bridges) = static_bridges(&axes);
    can.power(false);
    for bus in serial.values() {
        let ids: Vec<u8> = bus.state().servos.keys().copied().collect();
        for id in ids {
            bus.kill(id);
        }
    }
    let opened = open_available(
        &drive,
        &commissioning,
        &probed_calibrations(),
        BRING_UP,
        &mut bridges,
    )
    .expect("a robot whose every bus is silent opens");
    assert_eq!(opened.unopened.len(), 4);
    assert_eq!(opened.body.unavailable(), (0..25).collect::<Vec<_>>());
    // Power back with one motor silent: that bus is refused, stays unavailable, and the
    // rest of the body is as it was.
    let calibrations = probed_calibrations();
    let setup = static_setup(&commissioning, &calibrations);
    let mut body = opened.body;
    can.power(true);
    can.kill(24);
    let probed = probe_unopened(&drive, setup, &["can".to_owned()], &mut bridges).expect("probe");
    assert!(probed.opened.is_empty(), "a refused bus does not answer");
    assert_eq!(probed.refused.len(), 1);
    let answered =
        open_unopened(&mut body, &drive, setup, &["can".to_owned()], &mut bridges).expect("asked");
    assert!(answered.opened.is_empty());
    assert_eq!(answered.refused.len(), 1);
    assert!(!answered.refused[0].1.is_chain_silence());
    assert_eq!(body.unavailable(), (0..25).collect::<Vec<_>>());
    // A link still making up its mind is given its verdict, by disables alone: the open
    // waits until it judges the bus empty.
    let (can, _, mut bridges) = static_bridges(&axes);
    can.power(false);
    can.state().verdict_after = 60;
    let opened = open_available(
        &drive,
        &commissioning,
        &probed_calibrations(),
        BRING_UP,
        &mut bridges,
    )
    .expect("opens once the link judges the bus empty");
    assert!(opened.unopened[0].1.is_nothing_answering());
    let frames = can.state().frames.clone();
    let mode = frames
        .iter()
        .position(|frame| frame.id == 0x7FF)
        .expect("a mode write");
    assert!(
        frames[mode..]
            .iter()
            .filter(|frame| frame.id != 0x7FF)
            .all(|frame| frame.data[7] == 0xFD),
        "after the mode writes, only disables"
    );
    // A link that never judges is refused, as before.
    let (can, _, mut bridges) = static_bridges(&axes);
    can.power(false);
    can.state().verdict_after = usize::MAX;
    assert!(
        open_available(
            &drive,
            &commissioning,
            &probed_calibrations(),
            BRING_UP,
            &mut bridges
        )
        .is_err()
    );
    // A powered bus with one motor silent is not silence: some node acknowledges.
    let (can, _, mut bridges) = static_bridges(&axes);
    can.kill(24);
    assert!(matches!(
        open_available(&drive, &commissioning, &probed_calibrations(), BRING_UP, &mut bridges),
        Err(error) if !error.is_chain_silence() && !error.is_nothing_answering()
    ));
    // A link that fails while something answers is refused, as before.
    let (can, _, mut bridges) = static_bridges(&axes);
    can.fail_next(&[std::io::ErrorKind::NotConnected]);
    assert!(
        open_available(
            &drive,
            &commissioning,
            &probed_calibrations(),
            BRING_UP,
            &mut bridges
        )
        .is_err()
    );
}

/// Bridges where one is attached but refused by the host.
struct Refusing {
    inner: Bridges,
    serial: &'static str,
}

impl PortSource for Refusing {
    fn open(&mut self, serial: &str) -> Result<Port, OpenError> {
        self.inner.open(serial)
    }

    fn open_serial(&mut self, serial: &str, baud: u32) -> Result<SerialLink, OpenError> {
        if serial == self.serial {
            return Err(OpenError::Port {
                serial: serial.to_owned(),
                reason: "permission denied".to_owned(),
            });
        }
        self.inner.open_serial(serial, baud)
    }
}

/// Whether every servo on every simulated bus has `Torque_Enable` at `value`.
fn torques(serial: &BTreeMap<String, SimBus>, value: u8) -> bool {
    serial.values().all(|bus| {
        let state = bus.state();
        state.servos.keys().all(|id| state.torque(*id) == value)
    })
}

/// Each axis's commandable midpoint: a target every bus admits.
fn rest_inside(body: &Body) -> Vec<f64> {
    body.commandable()
        .iter()
        .map(|range| range.lower.midpoint(range.upper))
        .collect()
}

#[test]
fn the_feetech_buses_are_refused_without_their_calibration_or_on_a_shared_bridge() {
    let drive = drive("sentient-static-upper-body");
    let mut bridges = Bridges::default();
    let every = static_commissioning(&drive);
    // Opted in with no calibration: refused before any bridge is opened, naming the first
    // Feetech port.
    assert!(matches!(
        bring_up(&drive, &every, &ServoCalibrations::new(), &mut bridges),
        Err(OpenError::Uncalibrated { port, bus_id: 3 }) if port == "left_gripper"
    ));
    // The neck's calibration file missing one servo.
    let probe = probe();
    let mut neck = probe["calibration"]["neck"].clone();
    neck.as_object_mut()
        .expect("motors")
        .remove("so101_camera_tilt_joint");
    let partial = ServoCalibrations::new()
        .with_lerobot(
            "left_gripper",
            &probe["calibration"]["left_gripper"].to_string(),
        )
        .and_then(|c| {
            c.with_lerobot(
                "right_gripper",
                &probe["calibration"]["right_gripper"].to_string(),
            )
        })
        .and_then(|c| c.with_lerobot("neck", &neck.to_string()))
        .expect("parses");
    assert!(matches!(
        bring_up(&drive, &every, &partial, &mut bridges),
        Err(OpenError::Uncalibrated { port, bus_id: 6 }) if port == "neck"
    ));
    // The neck commissioned on a gripper's bridge, and the neck not commissioned at all.
    let mut shared: Vec<(&str, &str)> = vec![("can", "CAN")];
    shared.extend(FEETECH_PORTS[..2].iter().copied());
    shared.push(("neck", FEETECH_PORTS[0].1));
    assert!(matches!(
        bring_up(&drive, &commissioning(&drive, &shared), &probed_calibrations(), &mut bridges),
        Err(OpenError::SharedBridge(serial)) if serial == FEETECH_PORTS[0].1
    ));
    shared.pop();
    assert!(matches!(
        bring_up(&drive, &commissioning(&drive, &shared), &probed_calibrations(), &mut bridges),
        Err(OpenError::MissingPort(port)) if port == "neck"
    ));
    assert!(
        bridges.opened.is_empty(),
        "nothing opened before the refusals"
    );
    // A source that carries no serial bus refuses the first Feetech port after the CAN bridge.
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    assert!(matches!(
        bring_up(&drive, &every, &probed_calibrations(), &mut CanOnly(Sim::for_axes(&axes))),
        Err(OpenError::Port { serial, .. }) if serial == FEETECH_PORTS[0].1
    ));
    // A neck servo whose registers disagree with the calibration supplied.
    let serial = probed_buses();
    {
        let mut state = serial["5A7C118709"].state();
        // Servo 3's maximum position limit (address 11) one tick lower.
        let registers = state.servos.get_mut(&3).expect("servo 3");
        registers[11] -= 1;
    }
    let mut bridges = Bridges {
        buses: BTreeMap::from([("CAN".to_owned(), Sim::for_axes(&axes))]),
        serial,
        opened: Vec::new(),
    };
    assert!(matches!(
        bring_up(&drive, &every, &probed_calibrations(), &mut bridges),
        Err(OpenError::Chain(BusError::Feetech(
            FeetechChainError::Uncalibrated { bus_id: 3, .. }
        )))
    ));
    // A malformed LeRobot calibration.
    for document in [
        r#"{"a": {"id": 1, "drive_mode": 2, "homing_offset": 0, "range_min": 1, "range_max": 2}}"#,
        r#"{"a": {"id": 1, "drive_mode": 0, "homing_offset": 0, "range_min": 1, "range_max": 2},
            "b": {"id": 1, "drive_mode": 0, "homing_offset": 0, "range_min": 1, "range_max": 2}}"#,
        r#"{"a": {"id": 1, "drive_mode": 0, "homing_offset": 0, "range_min": 1}}"#,
    ] {
        assert!(matches!(
            ServoCalibrations::new().with_lerobot("neck", document),
            Err(OpenError::Document(_))
        ));
    }
}

#[test]
fn the_so101_follower_opens_on_its_one_serial_bus() {
    let drive = so101_drive();
    assert_eq!(ports(&drive).expect("ports"), &["serial"]);
    let calibration = ServoCalibrations::new()
        .with_lerobot("serial", &lerobot_calibration(1..=6))
        .expect("parses");
    let bus = SimBus::sts3215(
        &(1..=6)
            .map(|id| (id, SO101_CALIBRATION))
            .collect::<Vec<_>>(),
    );
    let mut bridges = Bridges {
        serial: BTreeMap::from([("ARM".to_owned(), bus.clone())]),
        ..Bridges::default()
    };
    let mut body = open_calibrated(
        &drive,
        &commissioning(&drive, &[("serial", "ARM")]),
        &calibration,
        &mut bridges,
    )
    .expect("so101");
    assert_eq!(body.axes().len(), 6);
    body.command(&[0.0; 6]).expect("commanded");
    assert!(body.stop().is_proven());
    assert!((1..=6).all(|id| bus.state().torque(id) == 0));
    // Governed, the first command starts from where the stop read the arm resting (mid-range,
    // tick 2000) and moves it one step: 0.25 rad/s for 20 ms is under four ticks.
    let limits = vec![
        AxisLimits {
            max_speed: 0.25,
            max_tracking_error: 0.2,
            max_acceleration: None,
            acceleration_rise_s: None,
        };
        6
    ];
    let mut governed = Governor::new(body, limits).expect("limits");
    governed
        .command(&[1.0; 6])
        .expect("a first, slewed command");
    let goal = bus.state().goal(1);
    assert!((2000..=2004).contains(&goal), "{goal}");
}

/// Bridges on which a Stop comes as the enable numbered `after` (from 1) goes out, whichever
/// bus it is on.
struct StoppedAt {
    inner: Bridges,
    after: usize,
    enables: Arc<AtomicUsize>,
    stop: Arc<AtomicBool>,
}

/// One of its links.
struct StoppedLink<P> {
    port: P,
    after: usize,
    enables: Arc<AtomicUsize>,
    stop: Arc<AtomicBool>,
}

impl StoppedAt {
    fn link<P>(&self, port: P) -> StoppedLink<P> {
        StoppedLink {
            port,
            after: self.after,
            enables: Arc::clone(&self.enables),
            stop: Arc::clone(&self.stop),
        }
    }
}

impl<P> StoppedLink<P> {
    fn enabled(&self) {
        if self.enables.fetch_add(1, Ordering::AcqRel) + 1 == self.after {
            self.stop.store(true, Ordering::Release);
        }
    }
}

impl PortSource for StoppedAt {
    fn open(&mut self, serial: &str) -> Result<Port, OpenError> {
        let port = self.inner.open(serial)?;
        Ok(Box::new(self.link(port)))
    }

    fn open_serial(&mut self, serial: &str, baud: u32) -> Result<SerialLink, OpenError> {
        let port = self.inner.open_serial(serial, baud)?;
        Ok(Box::new(self.link(port)))
    }
}

impl CanPort for StoppedLink<Port> {
    fn send(&mut self, frame: &CanFrame) -> io::Result<()> {
        if frame.data == [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC] {
            self.enabled();
        }
        self.port.send(frame)
    }

    fn receive(&mut self) -> io::Result<Option<CanFrame>> {
        self.port.receive()
    }

    fn receive_until(&mut self, deadline: Instant) -> io::Result<Option<CanFrame>> {
        self.port.receive_until(deadline)
    }
}

impl SerialPort for StoppedLink<SerialLink> {
    fn clear_port(&mut self) -> io::Result<()> {
        self.port.clear_port()
    }

    fn write_port(&mut self, packet: &[u8]) -> io::Result<usize> {
        // WRITE `Torque_Enable` (40) 1.
        if packet.get(4..7) == Some(&[0x03, 40, 1]) {
            self.enabled();
        }
        self.port.write_port(packet)
    }

    fn read_port(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        self.port.read_port(buffer)
    }

    fn timeout(&self) -> Duration {
        self.port.timeout()
    }

    fn set_packet_timeout(&mut self, packet_length: usize) {
        self.port.set_packet_timeout(packet_length);
    }

    fn is_packet_timeout(&mut self) -> bool {
        self.port.is_packet_timeout()
    }
}

/// A Stop during the first enable of a governed body ends it at the motor each bus is on, and
/// one called before it lets none begin: through every layer a station drives a body by.
#[test]
fn a_stop_ends_an_enable_between_motors_on_every_bus() {
    let drive = drive("sentient-static-upper-body");
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    for after in [0, 1, 5] {
        let can = Sim::for_axes(&axes);
        let serial = probed_buses();
        let mut bridges = StoppedAt {
            inner: Bridges {
                buses: BTreeMap::from([("CAN".to_owned(), can.clone())]),
                serial: serial.clone(),
                opened: Vec::new(),
            },
            after,
            enables: Arc::default(),
            stop: Arc::default(),
        };
        let body = bring_up(
            &drive,
            &static_commissioning(&drive),
            &probed_calibrations(),
            &mut bridges,
        )
        .expect("open");
        let rest = rest_held(&body);
        let mut governed = Governor::new(body, bring_up_limits()).expect("limits");
        governed.heed_stop(Arc::clone(&bridges.stop));
        bridges.stop.store(after == 0, Ordering::Release);

        let error = governed.command(&rest).expect_err("stopped");
        assert!(error.to_string().contains("a Stop was called"), "{error}");
        // Each of the four buses runs on its own thread: at most the one enable each had
        // already begun follows the Stop.
        let enables = bridges.enables.load(Ordering::Acquire);
        assert!(
            if after == 0 {
                enables == 0
            } else {
                (after..after + 4).contains(&enables)
            },
            "{enables} enables for a Stop at {after}"
        );
        // The governor stopped the body: every motor that came on is off again.
        assert!(torques(&serial, 0), "a servo is on");
        assert!(can.state().motors.values().all(|motor| motor.state == 0));

        // Lifted, the same body enables and drives.
        bridges.stop.store(false, Ordering::Release);
        assert!(governed.stop().is_proven());
        governed.clear_faults();
        governed.command(&rest).expect("driven");
        assert!(torques(&serial, 1));
        assert!(governed.stop().is_proven());
    }
}

/// On one serial bus, a Stop as the third of six servos is enabled leaves three never enabled.
#[test]
fn a_stop_leaves_the_rest_of_a_servo_bus_never_enabled() {
    let bus = SimBus::sts3215(
        &(1..=6)
            .map(|id| (id, SO101_CALIBRATION))
            .collect::<Vec<_>>(),
    );
    let mut bridges = StoppedAt {
        inner: Bridges {
            serial: BTreeMap::from([("ARM".to_owned(), bus.clone())]),
            ..Bridges::default()
        },
        after: 3,
        enables: Arc::default(),
        stop: Arc::default(),
    };
    let drive = so101_drive();
    let mut body = open_calibrated(
        &drive,
        &commissioning(&drive, &[("serial", "ARM")]),
        &ServoCalibrations::new()
            .with_lerobot("serial", &lerobot_calibration(1..=6))
            .expect("parses"),
        &mut bridges,
    )
    .expect("so101");
    body.heed_stop(Arc::clone(&bridges.stop));
    assert!(body.command(&[0.0; 6]).is_err());
    assert_eq!(bridges.enables.load(Ordering::Acquire), 3);
    let on = (1..=6).filter(|id| bus.state().torque(*id) == 1).count();
    assert_eq!(on, 3, "the caller stops those already on");
    assert!(body.stop().is_proven());
    assert!((1..=6).all(|id| bus.state().torque(id) == 0));
}

#[test]
fn every_mismatch_is_refused_before_a_bus_is_opened() {
    let drive = drive("b601-dm");
    let mut bridges = Bridges::default();
    // Commissioning for another instance.
    let other = serde_json::json!({
        "schema": "sx.station-commissioning/v1", "instance": "another-instance",
        "pod_id": "pod-a", "pod_revision": 1, "ports": {"arm": "A", "gripper": "G"},
    })
    .to_string();
    assert!(matches!(
        Commissioning::parse(&other, &drive.instance),
        Err(OpenError::Instance { .. })
    ));
    let mut foreign = commissioning(&drive, &[("arm", "A"), ("gripper", "G")]);
    foreign.instance = "another-instance".to_owned();
    assert!(matches!(
        open(&drive, &foreign, &mut bridges),
        Err(OpenError::Instance { .. })
    ));
    // A port the opener does not declare, and a declared port commissioning does not name.
    assert!(matches!(
        open(
            &drive,
            &commissioning(&drive, &[("arm", "A"), ("gripper", "G"), ("neck", "N")]),
            &mut bridges
        ),
        Err(OpenError::UndeclaredPort(port)) if port == "neck"
    ));
    assert!(matches!(
        open(&drive, &commissioning(&drive, &[("arm", "A")]), &mut bridges),
        Err(OpenError::MissingPort(port)) if port == "gripper"
    ));
    assert!(
        bridges.opened.is_empty(),
        "nothing opened before the refusals"
    );
    // A bridge that is not attached.
    assert!(matches!(
        open(
            &drive,
            &commissioning(&drive, &[("arm", "A"), ("gripper", "G")]),
            &mut bridges
        ),
        Err(OpenError::NotAttached(serial)) if serial == "A"
    ));
    // A drive of this body whose joints are not the ones its opener composes.
    let mut missing = drive.clone();
    missing.joints.pop();
    assert!(matches!(
        open(
            &missing,
            &commissioning(&drive, &[("arm", "A"), ("gripper", "G")]),
            &mut bridges
        ),
        Err(OpenError::Bindings(_))
    ));
    assert_eq!(
        bridges.opened,
        ["A"],
        "only the absent bridge above was asked for"
    );
    // A drive for a body no opener composes.
    let mut unknown = drive.clone();
    unknown.embodiment = "0".repeat(64);
    assert!(matches!(ports(&unknown), Err(OpenError::Body(_))));
    // A malformed document.
    for document in [
        r#"{"schema": "sx.station-commissioning/v2", "instance": "x", "pod_id": "p", "pod_revision": 1, "ports": {}}"#,
        r#"{"schema": "sx.station-commissioning/v1", "instance": "x", "pod_id": "", "pod_revision": 1, "ports": {}}"#,
        r#"{"schema": "sx.station-commissioning/v1", "instance": "x", "pod_id": "p", "pod_revision": 0, "ports": {}}"#,
        r#"{"schema": "sx.station-commissioning/v1", "instance": "x", "pod_id": "p", "pod_revision": 1, "ports": {"arm": "a b"}}"#,
        r#"{"schema": "sx.station-commissioning/v1", "instance": "x", "pod_id": "p", "pod_revision": 1, "ports": {}, "extra": 1}"#,
    ] {
        assert!(matches!(
            Commissioning::parse(document, "x"),
            Err(OpenError::Document(_))
        ));
    }
}

#[test]
fn an_open_that_fails_part_way_leaves_every_motor_it_reached_disabled() {
    let drive = drive("sentient-humanoid-upper-body");
    let axes = humanoid_upper_body(&drive).expect("axes");
    let bus = Sim::for_axes(&axes);
    // The first motor was left enabled by a crashed run; the second does not answer.
    let first = axes[0].axis.binding.bus_id;
    bus.state().motors.get_mut(&first).expect("first").state = 1;
    bus.kill(axes[1].axis.binding.bus_id);
    let mut bridges = Bridges {
        buses: BTreeMap::from([("CAN".to_owned(), bus.clone())]),
        ..Bridges::default()
    };
    assert!(matches!(
        open(
            &drive,
            &commissioning(&drive, &[("can", "CAN")]),
            &mut bridges
        ),
        Err(OpenError::Chain(_))
    ));
    assert_eq!(
        bus.state().motors[&first].state,
        0,
        "the motor it reached is disabled"
    );
}

#[test]
fn a_neck_servo_resting_outside_its_range_is_held_then_brought_in_at_the_servos_own_speed() {
    let drive = drive("sentient-static-upper-body");
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let serial = probed_buses();
    let neck = serial["5A7C118709"].clone();
    // The camera tilt (id 6) rests at tick 753, about 1000 below its calibrated 1760.
    assert_eq!(neck.present(6), 753);
    let mut bridges = Bridges {
        buses: BTreeMap::from([("CAN".to_owned(), Sim::for_axes(&axes))]),
        serial,
        opened: Vec::new(),
    };
    let mut body = bring_up(
        &drive,
        &static_commissioning(&drive),
        &probed_calibrations(),
        &mut bridges,
    )
    .expect("open does not refuse a servo resting outside its range");
    // Open writes every Feetech servo its port's registry approach: Goal_Speed 2607 and
    // Acceleration 104 (4 rad/s, 16 rad/s², in steps/s and 100 steps/s²); the enable below
    // slows a servo resting outside its limits to the bring-up pull-in.
    {
        let state = neck.state();
        let registers = &state.servos[&6];
        assert_eq!(
            (
                u16::from_le_bytes([registers[46], registers[47]]),
                registers[41]
            ),
            (2607, 104)
        );
    }
    // The first command asks for the tilt's nearest commandable joint, its lower bound.
    let mut target = rest_inside(&body);
    target[24] = body.commandable()[24].lower;
    let before = neck.state().written.len();
    body.command(&target).expect("commanded");
    let written: Vec<Vec<u8>> = neck.state().written[before..].to_vec();
    // Before torque came on, servo 6's goal was written to where it rests clamped into its
    // calibrated limits, 1760: the firmware would have driven it there anyway, and this enable
    // had just confirmed its approach limit.
    let enable = written
        .iter()
        .position(|packet| packet[2] == 6 && packet[4..7] == [0x03, 40, 1])
        .expect("servo 6 enabled");
    let [low, high] = TILT_MIN.to_le_bytes();
    assert!(
        written[..enable]
            .iter()
            .any(|packet| packet[2] == 6 && packet[4..8] == [0x03, 42, low, high]),
        "the goal was held at the nearest limit before enabling"
    );
    assert!(
        !written[..enable]
            .iter()
            .any(|packet| packet[2] == 6 && packet[4..8] == [0x03, 42, 0xF1, 0x02]),
        "never at the rest tick 753, outside the limits"
    );
    // Its declared range reaches below what its unit does, so its goal is that reach's edge,
    // tick 1760 to within the radian round trip.
    let goal = neck.state().goal(6);
    assert!(
        goal + 1 >= TILT_MIN,
        "the goal is at the calibrated range's edge: {goal}"
    );
    // The servo itself moves at most 162 steps a second.
    neck.advance(Duration::from_millis(100));
    let moved = neck.present(6) - 753;
    assert!((1..=17).contains(&moved), "{moved} ticks in 100 ms");
    neck.advance(Duration::from_secs(1));
    assert!(neck.present(6) - 753 <= 17 + 162);
    assert!(body.stop().is_proven());
}

/// The static upper body opened on simulated buses resting where the probe found every servo,
/// with its neck's bus.
fn probed_body() -> (Body, SimBus, BTreeMap<String, SimBus>) {
    let drive = drive("sentient-static-upper-body");
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let serial = probed_buses();
    let mut bridges = Bridges {
        buses: BTreeMap::from([("CAN".to_owned(), Sim::for_axes(&axes))]),
        serial: serial.clone(),
        opened: Vec::new(),
    };
    let body = bring_up(
        &drive,
        &static_commissioning(&drive),
        &probed_calibrations(),
        &mut bridges,
    )
    .expect("open");
    (body, serial["5A7C118709"].clone(), serial)
}

/// Where each axis rests, held inside its declared bounds.
fn rest_held(body: &Body) -> Vec<f64> {
    body.last_observed()
        .expect("rest")
        .iter()
        .zip(body.axes())
        .map(|(rest, axis)| rest.clamp(axis.lower, axis.upper))
        .collect()
}

/// Every axis 0.2 rad/s and 0.2 rad: slower than the servos' own 0.23 rad/s, so a following
/// servo never falls behind.
fn bring_up_limits() -> Vec<AxisLimits> {
    vec![
        AxisLimits {
            max_speed: 0.2,
            max_tracking_error: 0.2,
            max_acceleration: None,
            acceleration_rise_s: None,
        };
        25
    ]
}

/// The tilt's lowest calibrated tick.
const TILT_MIN: u16 = 1760;

/// A clock the test moves: one 20 ms control period per command.
#[derive(Clone)]
struct Stepped(std::sync::Arc<std::sync::Mutex<std::time::Instant>>);

impl Stepped {
    fn new() -> Self {
        Self(std::sync::Arc::new(std::sync::Mutex::new(
            std::time::Instant::now(),
        )))
    }

    fn tick(&self) {
        *self.0.lock().expect("clock") += Duration::from_millis(20);
    }
}

impl sx_embodiment_drivers::Clock for Stepped {
    fn now(&self) -> std::time::Instant {
        *self.0.lock().expect("clock")
    }
}

#[test]
fn a_governed_static_upper_body_brings_the_neck_in_from_where_the_probe_found_it() {
    let (body, neck, serial) = probed_body();
    let target = rest_held(&body);
    let clock = Stepped::new();
    let mut governed =
        Governor::with_clock(body, bring_up_limits(), clock.clone()).expect("limits");
    // Hold every axis where it rests, the out-of-range neck axes at their nearest in-range
    // position, which the servos themselves approach at their own speed.
    let mut tilt = Vec::new();
    for _ in 0..900 {
        clock.tick();
        governed
            .command(&target)
            .unwrap_or_else(|error| panic!("{error}"));
        for bus in serial.values() {
            bus.advance(Duration::from_millis(20));
        }
        tilt.push(neck.present(6));
    }
    // The camera tilt left tick 753 at the servo's pace, 162 ticks a second and no faster
    // (3.24 a 20 ms step), until it reached its range about 6.2 s later.
    assert!(tilt[0] > 753 && tilt[0] <= 753 + 4);
    let moved = tilt[99] - 753;
    assert!((300..=330).contains(&moved), "{moved}");
    // It came to rest at the in-range position the governor held: its declared range reaches
    // below its unit's, so the edge its unit reaches, tick 1760 to within the radian round trip.
    let held = neck.state().goal(6);
    assert!(held + 1 >= TILT_MIN && held <= TILT_MIN + 1, "{held}");
    // The servo stops at its own calibrated minimum.
    assert_eq!(*tilt.last().expect("ticks"), TILT_MIN);
    // Inside, the tilt is tracked again like any axis: commanded away while its servo stalls,
    // the governor pulls it back once, then stops the body and latches a tracking fault.
    let mut away = target.clone();
    away[24] = -0.5;
    let mut failure = None;
    for _ in 0..200 {
        clock.tick();
        if let Err(error) = governed.command(&away) {
            failure = Some(error);
            break;
        }
    }
    assert!(
        matches!(failure, Some(GovernorError::Tracking { ref joint, .. }) if joint == "so101_camera_tilt_joint"),
        "{failure:?}"
    );
}

#[test]
fn a_neck_axis_resting_past_its_calibrated_reach_is_brought_in_and_held_at_what_it_reaches() {
    let drive = drive("sentient-static-upper-body");
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let serial = probed_buses();
    let neck = serial["5A7C118709"].clone();
    // The shoulder lift (id 2) rests at +1.7 rad: inside its declared +/-1.745 rad, past its
    // unit's calibrated 932..3039 ticks, 1985.5 +/- 1053.5 (1.616 rad) about the drive's zero.
    let resting = 3093;
    neck.rest_at(2, resting);
    let mut bridges = Bridges {
        buses: BTreeMap::from([("CAN".to_owned(), Sim::for_axes(&axes))]),
        serial: serial.clone(),
        opened: Vec::new(),
    };
    let body = bring_up(
        &drive,
        &static_commissioning(&drive),
        &probed_calibrations(),
        &mut bridges,
    )
    .expect("open");
    let lift = body
        .axes()
        .iter()
        .position(|axis| axis.joint == "so101_shoulder_lift_joint")
        .expect("the shoulder lift");
    let declared = body.axes()[lift].upper;
    let range = body.commandable()[lift];
    let reach = 1053.5 * std::f64::consts::TAU / 4095.0;
    assert!((range.upper - reach).abs() < 1e-9, "{range:?}");
    assert!(range.upper < 1.7 && 1.7 < declared);
    let rest = body.last_observed().expect("rest");
    assert!((rest[lift] - 1.7).abs() < 1e-3, "{}", rest[lift]);
    // Asked for 1.74 rad, inside the declared bound and past what the unit reaches.
    let mut target = rest_held(&body);
    target[lift] = 1.74;
    let clock = Stepped::new();
    let mut governed =
        Governor::with_clock(body, bring_up_limits(), clock.clone()).expect("limits");
    let before = neck.state().written.len();
    let mut lifts = Vec::new();
    for _ in 0..900 {
        clock.tick();
        governed
            .command(&target)
            .unwrap_or_else(|error| panic!("{error}"));
        for bus in serial.values() {
            bus.advance(Duration::from_millis(20));
        }
        lifts.push(neck.present(2));
    }
    // Before torque came on, its goal was its rest clamped into its limits: 3039.
    let written = neck.state().written[before..].to_vec();
    let enable = written
        .iter()
        .position(|packet| packet[2] == 2 && packet[4..7] == [0x03, 40, 1])
        .expect("servo 2 enabled");
    let [low, high] = 3039_u16.to_le_bytes();
    assert!(
        written[..enable]
            .iter()
            .any(|packet| packet[2] == 2 && packet[4..8] == [0x03, 42, low, high])
    );
    // It came in at the servo's own pace, then held at the edge it reaches: the governor
    // never tracked it toward 1.74 rad, which the firmware would clamp.
    assert!(
        lifts[0] < resting && resting - lifts[0] <= 52,
        "{}",
        lifts[0]
    );
    let last = *lifts.last().expect("ticks");
    assert!((3030..=3039).contains(&last), "{last}");
    assert!(neck.state().goal(2) <= 3039);
}

#[test]
fn by_default_the_provisional_neck_and_grippers_stay_off_and_the_damiao_bus_drives() {
    let drive = drive("sentient-static-upper-body");
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    assert_eq!(
        closed_ports(&drive, OpenOptions::default()).expect("closed"),
        ["left_gripper", "right_gripper", "neck"]
    );
    let can = Sim::for_axes(&axes);
    let mut bridges = Bridges {
        buses: BTreeMap::from([("CAN".to_owned(), can.clone())]),
        serial: probed_buses(),
        opened: Vec::new(),
    };
    // Commissioning may name the provisional ports; nothing opens them, and no calibration is
    // needed.
    let mut body = open(&drive, &static_commissioning(&drive), &mut bridges).expect("open");
    assert_eq!(bridges.opened, ["CAN"]);
    assert_eq!(body.axes().len(), 15);
    assert!(body.axes().iter().all(|axis| axis.port == "can"));
    body.command(&[0.0; 15]).expect("the Damiao axes drive");
    assert!(body.stop().is_proven());
    // An opt-in for a port that is not provisional is refused.
    for wrong in ["can", "elbow"] {
        let options = OpenOptions {
            allow_provisional: &[wrong],
            motion: sx_embodiment_bodies::Motion::Standard,
        };
        assert!(matches!(
            open_with(
                &drive,
                &static_commissioning(&drive),
                &probed_calibrations(),
                options,
                &mut bridges
            ),
            Err(OpenError::NotProvisional(port)) if port == wrong
        ));
    }
    // One port opted in opens that one alone beside the verified bus.
    let neck_only = OpenOptions {
        allow_provisional: &["neck"],
        motion: sx_embodiment_bodies::Motion::Standard,
    };
    let mut bridges = Bridges {
        buses: BTreeMap::from([("CAN".to_owned(), Sim::for_axes(&axes))]),
        serial: probed_buses(),
        opened: Vec::new(),
    };
    let body = open_with(
        &drive,
        &static_commissioning(&drive),
        &probed_calibrations(),
        neck_only,
        &mut bridges,
    )
    .expect("open with the neck");
    assert_eq!(bridges.opened, ["CAN", "5A7C118709@1000000"]);
    assert_eq!(body.axes().len(), 21);
}

#[test]
fn the_whole_static_upper_body_reads_its_measured_joints_without_moving_anything() {
    let (mut body, neck, serial) = probed_body();
    let rest = body.last_observed().expect("observed at open");
    let written: Vec<usize> = serial
        .values()
        .map(|bus| bus.state().written.len())
        .collect();
    // All 15 Damiao axes, both grippers' fingers and the neck, freshly read, where open found
    // them.
    let read = fresh_positions(&body.read_positions()).expect("every axis answered");
    assert_eq!(read.len(), 25);
    for (index, (read, rest)) in read.iter().zip(&rest).enumerate() {
        assert!((read - rest).abs() < 1e-3, "axis {index}: {read} vs {rest}");
    }
    // Only READ instructions (0x02) reached the Feetech buses; no torque came on.
    for (bus, before) in serial.values().zip(&written) {
        let state = bus.state();
        assert!(state.written.len() > *before);
        assert!(
            state.written[*before..]
                .iter()
                .all(|packet| packet[4] == 0x02)
        );
    }
    assert!(torques(&serial, 0));
    // A silent neck servo is missing on its own axis; the layout keeps all 25, every other
    // axis fresh in its place.
    neck.kill(4);
    let read = body.read_positions();
    assert_eq!(read.len(), 25);
    let silent: Vec<usize> = (0..25).filter(|index| !read[*index].is_fresh()).collect();
    assert_eq!(silent.len(), 1, "{read:?}");
    assert_eq!(
        read[silent[0]],
        sx_embodiment_drivers::AxisReading::Missing(sx_embodiment_drivers::MissingReason::Timeout)
    );
    assert_eq!(body.axes()[silent[0]].binding.bus_id, 4);
}

#[test]
fn observing_the_static_upper_body_writes_nothing_and_reads_as_the_opened_body_does() {
    let drive = drive("sentient-static-upper-body");
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let can = Sim::for_axes(&axes);
    let serial = probed_buses();
    let mut bridges = Bridges {
        buses: BTreeMap::from([("CAN".to_owned(), can.clone())]),
        serial: serial.clone(),
        opened: Vec::new(),
    };
    let mut observer = observe(
        &drive,
        &static_commissioning(&drive),
        &ServoCalibrations::new(),
        BRING_UP,
        &mut bridges,
    )
    .expect("observer, the Feetech servos read with their own registers");
    let readings = observer.read_positions();
    // Only register reads and status refreshes reached the CAN bus; only READs and PINGs the
    // serial buses.
    assert!(
        can.state()
            .frames
            .iter()
            .all(sx_damiao_can::observe::only_asks)
    );
    for bus in serial.values() {
        assert!(
            bus.state()
                .written
                .iter()
                .all(|packet| sx_feetech_serial::scan::is_read_only(packet))
        );
    }
    let seen_all = fresh_positions(&readings).expect("every axis answered");
    // The same layout and the same joint coordinates as the opened body.
    let mut opened = Bridges {
        buses: BTreeMap::from([("CAN".to_owned(), can.clone())]),
        serial: serial.clone(),
        opened: Vec::new(),
    };
    let mut body = bring_up(
        &drive,
        &static_commissioning(&drive),
        &probed_calibrations(),
        &mut opened,
    )
    .expect("body");
    assert_eq!(observer.axes(), body.axes());
    let read = fresh_positions(&body.read_positions()).expect("every axis answered");
    for (index, (seen, read)) in seen_all.iter().zip(&read).enumerate() {
        assert!((seen - read).abs() < 1e-9, "axis {index}: {seen} vs {read}");
    }
    // A silent motor is missing in its place; every other axis stays fresh.
    can.kill(0x18);
    let readings = observer.read_positions();
    assert_eq!(readings.len(), 25);
    let silent: Vec<usize> = (0..25)
        .filter(|index| !readings[*index].is_fresh())
        .collect();
    assert_eq!(silent.len(), 1, "{readings:?}");
    assert_eq!(observer.axes()[silent[0]].binding.bus_id, 0x18);
}

/// Whether `frame` addresses Damiao motor `id`: a control or MIT frame on its own id, or a
/// register or status request on `0x7FF` naming it.
fn addresses(frame: &sx_embodiment_drivers::can::CanFrame, id: u16) -> bool {
    frame.id == u32::from(id)
        || (frame.id == 0x7FF && u16::from_le_bytes([frame.data[0], frame.data[1]]) == id)
}

/// Every frame on `can` from `from` on that addresses `id`, each held to asking (a register
/// read or a status refresh) or disabling: never an enable, MIT, clear, zero, mode, register
/// write or save frame. Returns how many asked and how many disabled.
fn only_asked(can: &Sim, from: usize, id: u16) -> (usize, usize) {
    let state = can.state();
    let (mut asked, mut disabled) = (0, 0);
    for frame in state.frames[from..]
        .iter()
        .filter(|frame| addresses(frame, id))
    {
        if sx_damiao_can::observe::only_asks(frame) {
            asked += 1;
        } else if sx_damiao_can::observe::is_disable(frame) {
            disabled += 1;
        } else {
            panic!("a frame that commands reached the read-only motor {id:#x}: {frame:x?}");
        }
    }
    (asked, disabled)
}

/// The static upper body's commissioning on its one CAN port, `out` out of service.
fn can_commissioning(drive: &InstanceDrive, out: &[&str]) -> Commissioning {
    let document = serde_json::json!({
        "schema": "sx.station-commissioning/v1",
        "instance": drive.instance,
        "pod_id": "pod-a",
        "pod_revision": 3,
        "ports": {"can": "CAN"},
        "out_of_service": out,
    });
    Commissioning::parse(&document.to_string(), &drive.instance).expect("commissioning")
}

fn governed(body: Body) -> Governor<Body> {
    Governor::new(
        body,
        vec![
            AxisLimits {
                max_speed: 0.25,
                max_tracking_error: 0.2,
                max_acceleration: None,
                acceleration_rise_s: None,
            };
            15
        ],
    )
    .expect("limits")
}

#[test]
fn a_joint_out_of_service_that_does_not_answer_stays_in_the_body_as_data_and_is_only_asked() {
    let drive = drive("sentient-static-upper-body");
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let torso = axes
        .iter()
        .position(|axis| axis.axis.joint == "torso_joint")
        .expect("the torso");
    let id = axes[torso].axis.binding.bus_id;
    assert_eq!(id, 0x1F);
    // The torso motor is faulty: it never answers, and unmarked it fails the whole open.
    let can = Sim::for_axes(&axes);
    can.kill(id);
    let mut bridges = Bridges {
        buses: BTreeMap::from([("CAN".to_owned(), can.clone())]),
        ..Bridges::default()
    };
    assert!(open(&drive, &can_commissioning(&drive, &[]), &mut bridges).is_err());
    let commissioning = can_commissioning(&drive, &["torso_joint"]);
    // Marked, it opens with all fifteen axes, the torso unavailable and read out of service.
    let sent = can.state().frames.len();
    let body = open(&drive, &commissioning, &mut bridges).expect("opens without the torso");
    assert_eq!(body.axes().len(), 15);
    assert_eq!(body.axes()[torso].joint, "torso_joint");
    assert_eq!(body.unavailable(), vec![torso]);
    let unavailable = sx_embodiment_drivers::AxisReading::Missing(
        sx_embodiment_drivers::MissingReason::OutOfService,
    );
    let mut governed = governed(body);
    let readings = governed.read_positions();
    assert_eq!(readings[torso], unavailable);
    assert!(
        readings
            .iter()
            .enumerate()
            .all(|(index, reading)| index == torso || reading.is_fresh())
    );
    // A silent read-only motor is asked again only after its back-off, not every read.
    let (asked, disabled) = only_asked(&can, sent, id);
    assert!(asked > 0, "the torso is asked, by reads only");
    assert_eq!(disabled, 1, "and disabled once, at open");
    for _ in 0..3 {
        assert_eq!(governed.read_positions()[torso], unavailable);
    }
    assert_eq!(only_asked(&can, sent, id).0, asked, "backed off");
    let rest = governed.last_observed().expect("rest");
    assert!(rest[torso].is_nan());
    // Governed commands drive the other fourteen; the torso is neither stepped nor tracked.
    let receipt = governed.command(&rest).expect("a governed command");
    assert_eq!(receipt.observed.len(), 15);
    assert!(receipt.observed[torso].is_nan());
    assert!(governed.stop().is_proven());
    only_asked(&can, sent, id);
    // The observer keeps the same layout, the torso out of service in its place.
    let mut observer = observe(
        &drive,
        &commissioning,
        &ServoCalibrations::new(),
        OpenOptions::default(),
        &mut bridges,
    )
    .expect("observer");
    assert_eq!(observer.axes().len(), 15);
    assert_eq!(observer.read_positions()[torso], unavailable);
    only_asked(&can, sent, id);
    assert!(matches!(
        open(&drive, &can_commissioning(&drive, &["no_such_joint"]), &mut bridges),
        Err(OpenError::OutOfService(joint)) if joint == "no_such_joint"
    ));
}

#[test]
#[allow(clippy::too_many_lines)] // one motor, followed through every path that opens or drives its bus
fn a_joint_out_of_service_that_answers_is_read_fresh_disabled_and_never_sent_a_command() {
    let drive = drive("sentient-static-upper-body");
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let torso = axes
        .iter()
        .position(|axis| axis.axis.joint == "torso_joint")
        .expect("the torso");
    let id = axes[torso].axis.binding.bus_id;
    let can = Sim::for_axes(&axes);
    // Turned by hand to 0.2 rad at its motor, and it stays there: nothing moves it. A crashed
    // run left it enabled.
    {
        let mut state = can.state();
        let motor = state.motors.get_mut(&id).expect("the torso motor");
        motor.q = 0.2;
        motor.state = 1;
    }
    let at = axes[torso].axis.joint_from_actuator(f64::from(0.2_f32));
    let mut bridges = Bridges {
        buses: BTreeMap::from([("CAN".to_owned(), can.clone())]),
        ..Bridges::default()
    };
    let commissioning = can_commissioning(&drive, &["torso_joint"]);
    let calibrations = ServoCalibrations::new();
    let setup = Setup {
        commissioning: &commissioning,
        calibrations: &calibrations,
        options: OpenOptions::default(),
    };
    let measured = |reading: &sx_embodiment_drivers::AxisReading| {
        reading
            .position()
            .is_some_and(|position| (position - at).abs() < 1e-3)
    };
    let body = open(&drive, &commissioning, &mut bridges).expect("opens");
    assert_eq!(body.unavailable(), vec![torso], "still never commanded");
    assert_eq!(can.state().motors[&id].state, 0, "disabled at open");
    assert_eq!(body.read_only_disables(), [id]);
    let mut governed = governed(body);
    let readings = governed.read_positions();
    assert!(
        readings
            .iter()
            .all(sx_embodiment_drivers::AxisReading::is_fresh),
        "{readings:?}"
    );
    assert!(measured(&readings[torso]), "{:?}", readings[torso]);
    let rest = governed.last_observed().expect("rest");
    assert!((rest[torso] - at).abs() < 1e-3);
    // Commands drive the other fourteen; the torso's reading rides each receipt.
    let mut target = rest;
    target[torso] = at + 0.5;
    for _ in 0..5 {
        let receipt = governed.command(&target).expect("a governed command");
        assert!((receipt.observed[torso] - at).abs() < 1e-3);
    }
    let readings = governed.command_readings().expect("the command's readings");
    assert!(measured(&readings[torso]));
    // Every other command path: feed-forward bounds and commands with feed-forward.
    governed
        .set_feedforward_limits(
            &[sx_embodiment_drivers::FeedforwardLimit {
                velocity: Some(1.0),
                torque: Some(5.0),
            }; 15],
        )
        .expect("limits");
    let push = [sx_embodiment_drivers::Feedforward {
        velocity: 0.5,
        torque: 2.0,
        gravity: 1.0,
    }; 15];
    for _ in 0..3 {
        governed
            .command_with(&target, &push)
            .expect("a command with feed-forward");
    }
    governed.clear_faults();
    // Enabled again behind the body's back: the next read finds it so and disables it.
    can.state()
        .motors
        .get_mut(&id)
        .expect("the torso motor")
        .state = 1;
    assert!(measured(&governed.read_positions()[torso]));
    assert_eq!(
        can.state().motors[&id].state,
        0,
        "disabled when found enabled"
    );
    assert!(governed.stop().is_proven());
    assert!(
        (can.state().motors[&id].q - 0.2).abs() < 1e-6 && can.state().motors[&id].state == 0,
        "never enabled, never moved"
    );
    // Lent, reopened, opened again after its bus went silent: the torso is only ever asked.
    let mut body = governed.into_chain();
    lend_port(&mut body, &drive, setup, "can").expect("lent");
    assert!(body.stop().is_proven());
    let mut body =
        reopen_ports(body, &drive, setup, &["can".to_owned()], &mut bridges).expect("back");
    assert!(measured(&body.read_positions()[torso]));
    assert!(body.stop().is_proven());
    drop(body);
    can.power(false);
    let mut opened = open_available(
        &drive,
        &commissioning,
        &calibrations,
        OpenOptions::default(),
        &mut bridges,
    )
    .expect("opens with its bus unavailable");
    assert_eq!(opened.unopened.len(), 1);
    assert!(
        opened.body.stop().unreached.contains(&id),
        "an unopened bus's stop reaches for its out-of-service motor too"
    );
    can.power(true);
    let answered = open_unopened(
        &mut opened.body,
        &drive,
        setup,
        &["can".to_owned()],
        &mut bridges,
    )
    .expect("opened live");
    assert_eq!(answered.opened, ["can"]);
    assert!(measured(&opened.body.read_positions()[torso]));
    assert!(opened.body.stop().is_proven());
    let mut observer = observe(
        &drive,
        &commissioning,
        &calibrations,
        OpenOptions::default(),
        &mut bridges,
    )
    .expect("observer");
    let before_observing = can.state().frames.len();
    assert!(measured(&observer.read_positions()[torso]));
    assert_eq!(
        only_asked(&can, before_observing, id).1,
        0,
        "observing writes nothing"
    );
    // Opened, reopened and opened live: a disable each, and one with every read that finds it
    // enabled (this firmware does not report its enable state, so its feedback always reads
    // enabled: the disable rides every read).
    let (asked, disabled) = only_asked(&can, 0, id);
    assert!(asked > 0, "read, through every path");
    assert!(disabled >= 4, "{disabled}");
    assert!(
        (can.state().motors[&id].q - 0.2).abs() < 1e-6 && can.state().motors[&id].state == 0,
        "never enabled, never moved"
    );
}

#[test]
fn an_out_of_service_motor_on_another_limit_row_reads_unavailable_never_fresh() {
    let drive = drive("sentient-static-upper-body");
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let torso = axes
        .iter()
        .position(|axis| axis.axis.joint == "torso_joint")
        .expect("the torso");
    let id = axes[torso].axis.binding.bus_id;
    let can = Sim::for_axes(&axes);
    // Its PMAX register reads 12.57, a row the chain accepts beside the DM8009's 12.5 for a
    // driven shoulder: out of service, only its model's own row scales a reading.
    can.state()
        .motors
        .get_mut(&id)
        .expect("the torso motor")
        .registers
        .insert(21, 12.57_f32.to_le_bytes());
    let mut bridges = Bridges {
        buses: BTreeMap::from([("CAN".to_owned(), can.clone())]),
        ..Bridges::default()
    };
    let mut body = open(
        &drive,
        &can_commissioning(&drive, &["torso_joint"]),
        &mut bridges,
    )
    .expect("opens");
    let readings = body.read_positions();
    assert_eq!(
        readings[torso],
        sx_embodiment_drivers::AxisReading::Missing(
            sx_embodiment_drivers::MissingReason::Unavailable
        )
    );
    assert!(body.last_observed().expect("observed")[torso].is_nan());
    assert!(body.stop().is_proven());
    only_asked(&can, 0, id);
}

/// Each packet written to a Feetech bus that reaches servo `id`, held to only asking: one
/// addressed to it is a `PING` or a `READ`, and no broadcast but a SYNC READ carries it.
fn feetech_only_asked(bus: &SimBus, from: usize, id: u8) -> usize {
    const SYNC_READ: u8 = 0x82;
    const SYNC_WRITE: u8 = 0x83;
    let state = bus.state();
    let mut asked = 0;
    for packet in &state.written[from..] {
        if packet[2] == id {
            assert!(
                sx_feetech_serial::scan::is_read_only(packet),
                "servo {id} was sent more than a read: {packet:x?}"
            );
            asked += 1;
        } else if packet[2] == 0xFE && packet[4] != SYNC_READ {
            assert_eq!(
                packet[4], SYNC_WRITE,
                "an unexpected broadcast: {packet:x?}"
            );
            let width = usize::from(packet[6]) + 1;
            let ids = packet[7..packet.len() - 1]
                .chunks(width)
                .map(|group| group[0]);
            assert!(
                !ids.clone().any(|written| written == id),
                "a SYNC WRITE carried servo {id}: {packet:x?}"
            );
        }
    }
    asked
}

#[test]
fn a_serial_servo_out_of_service_is_read_on_its_bus_and_never_written() {
    let drive = drive("sentient-static-upper-body");
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let serial = probed_buses();
    let mut bridges = Bridges {
        buses: BTreeMap::from([("CAN".to_owned(), Sim::for_axes(&axes))]),
        serial: serial.clone(),
        opened: Vec::new(),
    };
    let neck = &serial["5A7C118709"];
    let commissioning = static_commissioning_without(&drive, &["so101_wrist_roll_joint"]);
    let calibrations = probed_calibrations();
    let mut body = bring_up(&drive, &commissioning, &calibrations, &mut bridges).expect("body");
    let roll = body
        .axes()
        .iter()
        .position(|axis| axis.joint == "so101_wrist_roll_joint")
        .expect("the wrist roll");
    assert_eq!(body.unavailable(), vec![roll]);
    let readings = body.read_positions();
    assert!(readings[roll].is_fresh(), "{:?}", readings[roll]);
    let rest = body.last_observed().expect("rest");
    assert!(rest[roll].is_finite());
    let mut governed = Governor::new(
        body,
        vec![
            AxisLimits {
                max_speed: 0.25,
                max_tracking_error: 0.2,
                max_acceleration: None,
                acceleration_rise_s: None,
            };
            25
        ],
    )
    .expect("limits");
    let receipt = governed.command(&rest).expect("a governed command");
    assert!(receipt.observed[roll].is_finite());
    assert!(governed.stop().is_proven());
    assert!(feetech_only_asked(neck, 0, 5) > 0, "read only");
    assert_eq!(neck.state().torque(5), 0, "never torqued");
}

/// The static upper body's commissioning on its CAN bus with `rails` recorded.
fn railed(drive: &InstanceDrive, rails: &serde_json::Value, out: &[&str]) -> Commissioning {
    let document = serde_json::json!({
        "schema": "sx.station-commissioning/v1",
        "instance": drive.instance,
        "pod_id": "pod-a",
        "pod_revision": 3,
        "ports": {"can": "CAN"},
        "out_of_service": out,
        "rails": rails,
    });
    Commissioning::parse(&document.to_string(), &drive.instance).expect("commissioning")
}

#[test]
fn a_derate_commissioning_declares_holds_the_over_rail_axes_to_it() {
    let drive = drive("sentient-static-upper-body");
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let document = serde_json::json!({
        "schema": "sx.station-commissioning/v1",
        "instance": drive.instance,
        "pod_id": "pod-a",
        "pod_revision": 3,
        "ports": {"can": "CAN"},
        "rails": {"damiao_dm8009p": 54.0, "*": 24.0},
        "derate": {"max_speed": 0.6, "decided": "owner, 2026-10-26: lifts the derate to 0.6"},
    });
    let commissioning =
        Commissioning::parse(&document.to_string(), &drive.instance).expect("commissioning");
    let mut bridges = Bridges {
        buses: BTreeMap::from([("CAN".to_owned(), Sim::for_axes(&axes))]),
        ..Bridges::default()
    };
    let body = open(&drive, &commissioning, &mut bridges).expect("opens derated");
    let limits = vec![
        AxisLimits {
            max_speed: 3.0,
            max_tracking_error: 0.2,
            max_acceleration: None,
            acceleration_rise_s: None,
        };
        15
    ];
    let derated: Vec<usize> = body.derated().iter().map(|derate| derate.axis).collect();
    assert_eq!(derated.len(), 5);
    let governed = Governor::new(body, limits).expect("limits");
    for index in derated {
        // The declared 0.6 rad/s, or the joint's gains' ceiling where that is lower (the
        // torso's, about 0.51).
        assert!(governed.limits()[index].max_speed <= 0.6 + 1e-12);
        // The declared 3.0 rad/s², or the joint's gains' ceiling where that is lower.
        assert!(
            governed.limits()[index]
                .max_acceleration
                .is_some_and(|a| a <= 3.0 + 1e-12)
        );
    }
    // A derate that is not a speed is refused with the commissioning.
    let mut bad = document.clone();
    bad["derate"] = serde_json::json!({"max_speed": 0.6, "decided": ""});
    assert!(Commissioning::parse(&bad.to_string(), &drive.instance).is_err());
}

#[test]
fn a_rail_over_the_supported_supply_derates_its_axes_until_one_in_range_is_recorded() {
    let drive = drive("sentient-static-upper-body");
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let bridges = || Bridges {
        buses: BTreeMap::from([("CAN".to_owned(), Sim::for_axes(&axes))]),
        ..Bridges::default()
    };
    // Below every axis's own speed ceiling (the slowest, the left upper-arm yaw's kp 24 and
    // kd 5, is 0.96 rad/s), so only the derate changes a limit.
    let limits = vec![
        AxisLimits {
            max_speed: 0.5,
            max_tracking_error: 0.2,
            max_acceleration: None,
            acceleration_rise_s: None,
        };
        15
    ];
    // The bench: the J8009P torso and shoulders on the 54 V battery, the rest on 24 V.
    let bench = railed(
        &drive,
        &serde_json::json!({"damiao_dm8009p": 54.0, "*": 24.0}),
        &[],
    );
    let body = open(&drive, &bench, &mut bridges()).expect("opens derated");
    let derated: Vec<String> = body
        .derated()
        .iter()
        .map(|derate| body.axes()[derate.axis].joint.clone())
        .collect();
    assert_eq!(
        derated,
        [
            "torso_joint",
            "left_shoulder_pitch_joint",
            "left_shoulder_roll_joint",
            "right_shoulder_pitch_joint",
            "right_shoulder_roll_joint"
        ]
    );
    assert_eq!(
        body.derated()[0].to_string(),
        "derated: over-rail 54 V > 48 V, held to 0.30 rad/s and 1.5 rad/s², feed-forward at most 50 % of peak"
    );
    let governed = Governor::new(body, limits.clone()).expect("limits");
    for (axis, limit) in governed.axes().iter().zip(governed.limits()) {
        if derated.contains(&axis.joint) {
            assert!((limit.max_speed - 0.3).abs() < 1e-12, "{}", axis.joint);
            assert_eq!(limit.max_acceleration, Some(1.5), "{}", axis.joint);
        } else {
            // Its speed is kept; its acceleration is its gains' ceiling over its inertia.
            assert!(
                (limit.max_speed - limits[0].max_speed).abs() < 1e-12,
                "{} keeps its speed",
                axis.joint
            );
        }
    }
    // The 48 V converter fitted and recorded: the derate lifts.
    let converted = railed(
        &drive,
        &serde_json::json!({"damiao_dm8009p": 48.0, "*": 24.0}),
        &[],
    );
    let body = open(&drive, &converted, &mut bridges()).expect("opens in range");
    assert!(body.derated().is_empty());
    let governed = Governor::new(body, limits.clone()).expect("limits");
    // Every axis at the speed asked; no derate's 1.5 rad/s² (each its gains' ceiling).
    // The torso's own ceiling (its gains over the arms and shoulder mounts it carries, 1.65
    // kg m² since the left yaw's 160 degree reach of 2026-11-24) is 0.4928 rad/s, under the
    // 0.5 asked.
    for (axis, limit) in governed.axes().iter().zip(governed.limits()) {
        assert!(
            limit.max_speed <= 0.5 + 1e-12
                && limit.max_speed > 0.492
                && limit.max_acceleration.is_some_and(|a| a > 1.5),
            "{}: {limit:?}",
            axis.joint
        );
    }
}

#[test]
fn a_rail_far_over_the_supported_supply_or_naming_nothing_is_refused() {
    let drive = drive("sentient-static-upper-body");
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let bridges = || Bridges {
        buses: BTreeMap::from([("CAN".to_owned(), Sim::for_axes(&axes))]),
        ..Bridges::default()
    };
    // More than 15 % over: refused, before any bridge, unless those axes are out of service.
    let over = serde_json::json!({"damiao_dm8009p": 58.8, "*": 24.0});
    let mut untouched = bridges();
    assert!(matches!(
        open(&drive, &railed(&drive, &over, &[]), &mut untouched),
        Err(OpenError::OverRail { ref joint, rail_volts, max_volts, .. })
            if joint == "torso_joint" && (rail_volts - 58.8).abs() < 1e-9
                && (max_volts - 48.0).abs() < 1e-9
    ));
    assert!(untouched.opened.is_empty());
    let shoulders_out = [
        "torso_joint",
        "left_shoulder_pitch_joint",
        "left_shoulder_roll_joint",
        "right_shoulder_pitch_joint",
        "right_shoulder_roll_joint",
    ];
    let body = open(
        &drive,
        &railed(&drive, &over, &shoulders_out),
        &mut bridges(),
    )
    .expect("the rest opens");
    assert_eq!(body.unavailable().len(), 5);
    assert!(body.derated().is_empty());
    // A rail naming no port of the body, or no model, is refused.
    let mut untouched = bridges();
    assert!(matches!(
        open(
            &drive,
            &railed(&drive, &serde_json::json!({"elbow": 24.0}), &[]),
            &mut untouched
        ),
        Err(OpenError::RailPort(selector)) if selector == "elbow"
    ));
    let document = serde_json::json!({
        "schema": "sx.station-commissioning/v1",
        "instance": drive.instance,
        "pod_id": "pod-a",
        "pod_revision": 3,
        "ports": {"can": "CAN"},
        "rails": {"can/damiao_dm9999": 24.0},
    });
    assert!(matches!(
        Commissioning::parse(&document.to_string(), &drive.instance),
        Err(OpenError::Document(_))
    ));
}

/// A robot still assigned the static upper body's id from before its 10-27 head mount and
/// neck limit corrections (Fleet renders the id it was assigned) opens as today's body: the
/// earlier revision drives exactly as this one.
#[test]
fn a_drive_naming_a_superseded_id_of_the_body_opens_it() {
    let mut drive = drive("sentient-static-upper-body");
    drive.embodiment =
        "d3b5f72b9a397358ba9eede23af77976c03481013cfe342ff4e9141de2ce0834".to_owned();
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let can = Sim::for_axes(&axes);
    let mut bridges = Bridges {
        buses: BTreeMap::from([("CAN".to_owned(), can)]),
        serial: probed_buses(),
        opened: Vec::new(),
    };
    let body = bring_up(
        &drive,
        &static_commissioning(&drive),
        &probed_calibrations(),
        &mut bridges,
    )
    .expect("the superseded id opens the body");
    assert_eq!(body.axes().len(), 25);
    drive.embodiment = "not-a-body".to_owned();
    assert!(STATIC_UPPER_BODY.axes(&drive).is_err());
}

/// A robot's motion is how its Damiao buses open: Brisk changes the CAN port (and nothing
/// else), reopening it keeps every ceiling Standard's, and Standard reopens it back.
#[test]
fn a_change_of_motion_reopens_the_damiao_bus_alone() {
    use sx_embodiment_bodies::Motion;
    let drive = drive("sentient-static-upper-body");
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let (_, _, mut bridges) = static_bridges(&axes);
    let commissioning = static_commissioning(&drive);
    let calibrations = probed_calibrations();
    let standard = Setup {
        commissioning: &commissioning,
        calibrations: &calibrations,
        options: BRING_UP,
    };
    let brisk = Setup {
        options: OpenOptions {
            motion: Motion::Brisk,
            ..BRING_UP
        },
        ..standard
    };
    assert!(
        changed_ports(&drive, standard, standard)
            .expect("in place")
            .is_empty()
    );
    assert_eq!(
        changed_ports(&drive, standard, brisk).expect("in place"),
        ["can"]
    );
    assert_eq!(
        changed_ports(&drive, brisk, standard).expect("in place"),
        ["can"]
    );
    let mut body = bring_up(&drive, &commissioning, &calibrations, &mut bridges).expect("body");
    let before = body.tracking_ceilings();
    assert!(body.stop().is_proven());
    let mut body = reopen_ports(body, &drive, brisk, &["can".to_owned()], &mut bridges)
        .expect("reopened Brisk");
    assert_eq!(body.tracking_ceilings(), before);
    assert!(body.stop().is_proven());
    let body = reopen_ports(body, &drive, standard, &["can".to_owned()], &mut bridges)
        .expect("reopened Standard");
    assert_eq!(body.tracking_ceilings(), before);
}
