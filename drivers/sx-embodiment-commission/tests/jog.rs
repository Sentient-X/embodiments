//! `sx-jog`'s run on the simulated static upper body, opened through the embodiment layer:
//! the governor's slewed command is what the log records beside the target, the out-of-service
//! torso keeps its place and is only ever asked (read, never commanded), the log is written off the tick path, and a
//! finished run returns the body home before it stops it.

use std::cell::Cell;
use std::collections::BTreeMap;
use std::io::{self, Write};
use std::rc::Rc;
use std::sync::atomic::AtomicBool;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use serde_json::Value;
use sx_damiao_can::sim::Sim;
use sx_damiao_can::static_upper_body::STATIC_UPPER_BODY;
use sx_embodiment_bodies::{Body, Commissioning, OpenError, Port, PortSource, open};
use sx_embodiment_commission::gravity::{GravityModel, GravitySupport};
use sx_embodiment_commission::jog::{self, Step, TickLog};
use sx_embodiment_drivers::can::CanFrame;
use sx_embodiment_drivers::{
    ActuatorChain, AtEnd, AxisLimits, Clock, Dynamics, Ending, Feedforward, FeedforwardFn,
    FeedforwardLimit, Governor, GuidanceProfile, InstanceDrive, Progress, Return, ReturnFailure,
    UPRIGHT,
};

const DRIVES: &str = include_str!("../../sx-damiao-can/tests/fixtures/drives.json");
const PERIOD: Duration = Duration::from_millis(20);
const SPEED: f64 = 0.25;

struct Can(Sim);

impl PortSource for Can {
    fn open(&mut self, _serial: &str) -> Result<Port, OpenError> {
        Ok(Box::new(self.0.clone()))
    }
}

#[derive(Clone)]
struct Manual(Rc<Cell<Instant>>);

impl Clock for Manual {
    fn now(&self) -> Instant {
        self.0.get()
    }
}

/// A sink the test reads after the writer thread is done.
#[derive(Clone, Default)]
struct Sink(Arc<Mutex<Vec<u8>>>);

impl Write for Sink {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.0.lock().expect("sink").extend_from_slice(buf);
        Ok(buf.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

fn drive() -> InstanceDrive {
    let drives: Value = serde_json::from_str(DRIVES).expect("drives");
    let nominal = &drives["sentient-static-upper-body"]["nominal"];
    InstanceDrive::parse(
        &nominal.to_string(),
        nominal["instance"].as_str().expect("instance"),
    )
    .expect("drive")
}

/// The static upper body on `bus`, its torso out of service, governed at [`SPEED`] on a
/// clock the test moves, with its joint names.
fn governed(drive: &InstanceDrive, bus: &Sim) -> (Governor<Body, Manual>, Manual, Vec<String>) {
    governed_without(drive, bus, &["torso_joint"])
}

/// As [`governed`], with these joints out of service.
fn governed_without(
    drive: &InstanceDrive,
    bus: &Sim,
    out_of_service: &[&str],
) -> (Governor<Body, Manual>, Manual, Vec<String>) {
    let document = serde_json::json!({
        "schema": "sx.station-commissioning/v1",
        "instance": drive.instance,
        "pod_id": "bench",
        "pod_revision": 1,
        "ports": {"can": "CAN"},
        "out_of_service": out_of_service,
    });
    let commissioning =
        Commissioning::parse(&document.to_string(), &drive.instance).expect("commissioning");
    let body = open(drive, &commissioning, &mut Can(bus.clone())).expect("opens");
    let joints: Vec<String> = body.axes().iter().map(|axis| axis.joint.clone()).collect();
    let clock = Manual(Rc::new(Cell::new(Instant::now())));
    let governor = Governor::with_clock(
        body,
        vec![
            AxisLimits {
                max_speed: SPEED,
                max_tracking_error: 0.2,
                max_acceleration: None,
                acceleration_rise_s: None,
            };
            joints.len()
        ],
        clock.clone(),
    )
    .expect("limits");
    (governor, clock, joints)
}

#[test]
fn a_jog_logs_the_slewed_command_and_keeps_the_out_of_service_torso_in_its_place() {
    let drive = drive();
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let torso_id = 0x1F;
    let bus = Sim::for_axes(&axes);
    bus.kill(torso_id);
    let (mut governor, clock, joints) = governed(&drive, &bus);
    let torso = joints
        .iter()
        .position(|joint| joint == "torso_joint")
        .expect("the torso keeps its place");
    let steps =
        jog::parse_sequence("right_elbow_pitch_joint:10,pause:0.1", &joints).expect("a sequence");
    let elbow = joints
        .iter()
        .position(|joint| joint == "right_elbow_pitch_joint")
        .expect("the elbow");
    assert!(matches!(steps[0], Step::Move { axis, .. } if axis == elbow));
    let sink = Sink::default();
    let log = TickLog::spawn(Box::new(sink.clone()), joints.clone(), 1000);
    let stop = AtomicBool::new(false);
    let sent = bus.sent();
    let ended = jog::run(
        &mut governor,
        &steps,
        PERIOD,
        &stop,
        Some(&log),
        AtEnd::Release,
        None,
        &mut || clock.0.set(clock.0.get() + PERIOD),
    )
    .expect("runs");
    assert!(ended.failure.is_none(), "{:?}", ended.failure);
    assert!(matches!(ended.ending, Ending::Released { .. }));
    assert!(ended.ending.stop().is_proven());
    let (written, dropped) = log.finish().expect("log");
    assert_eq!(dropped, 0);
    // 10 degrees at 0.25 rad/s is 0.7 s, plus 0.4 s settling and the 0.1 s pause: 60 ticks.
    assert_eq!(written, 60);
    let addressed = |frame: &CanFrame| {
        frame.id == u32::from(torso_id)
            || (frame.id == 0x7FF && u16::from_le_bytes([frame.data[0], frame.data[1]]) == torso_id)
    };
    assert!(
        bus.state().frames[sent..]
            .iter()
            .filter(|frame| addressed(frame))
            .all(sx_damiao_can::observe::only_asks),
        "the out-of-service torso is only asked"
    );
    let text = String::from_utf8(sink.0.lock().expect("sink").clone()).expect("utf-8");
    let lines: Vec<Value> = text
        .lines()
        .map(|line| serde_json::from_str(line).expect("a JSON line"))
        .collect();
    assert_eq!(lines.len(), 60);
    let elbow_name = "right_elbow_pitch_joint";
    let first = &lines[0];
    let requested = first["requested"][elbow_name].as_f64().expect("requested");
    let commanded = first["commanded"][elbow_name].as_f64().expect("commanded");
    let rest = lines[0]["observed"][elbow_name].as_f64().expect("observed");
    // The target is the whole 10 degrees away; the command went one 20 ms step of it.
    assert!(
        (requested - commanded).abs() > 0.1,
        "{requested} {commanded}"
    );
    assert!((commanded - (requested - 10_f64.to_radians())).abs() <= SPEED * 0.02 + 1e-9);
    assert!((rest - commanded).abs() < 1e-2);
    // Every step of the command is within the speed bound; it reaches the target.
    let commands: Vec<f64> = lines
        .iter()
        .map(|line| line["commanded"][elbow_name].as_f64().expect("commanded"))
        .collect();
    assert!(
        commands
            .windows(2)
            .all(|pair| (pair[1] - pair[0]).abs() <= SPEED * 0.02 + 1e-9)
    );
    assert!((commands[59] - requested).abs() < 1e-9);
    // The torso is in every record, with nothing commanded, observed or answered for it.
    for line in &lines {
        assert!(line["observed"]["torso_joint"].is_null());
        assert_eq!(line["motors"].as_array().expect("motors").len(), 15);
        assert_eq!(line["motors"][torso]["state"], "unavailable");
        assert_eq!(line["motors"][torso]["bus_id"], torso_id);
        assert!(line["motors"][torso]["q"].is_null());
        assert_eq!(line["outcome"], "commanded");
    }
    assert!(lines[0]["motors"][elbow]["tau"].is_number());
}

#[test]
fn an_ampersand_step_moves_with_the_next() {
    let joints = vec!["a".to_owned(), "b".to_owned()];
    let steps = jog::parse_sequence("&a:10,b:-20,pause:1", &joints).expect("parses");
    assert!(
        matches!(steps[0], Step::With { axis: 0, delta } if (delta - 10f64.to_radians()).abs() < 1e-12)
    );
    assert!(matches!(steps[1], Step::Move { axis: 1, .. }));
    assert!(matches!(steps[2], Step::Pause(_)));
    assert!(jog::parse_sequence("&pause:1", &joints).is_err());
}

#[test]
fn a_finished_jog_returns_home_then_stops_and_never_commands_the_torso() {
    let drive = drive();
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let torso_id = 0x1F;
    let bus = Sim::for_axes(&axes);
    bus.kill(torso_id);
    let (mut governor, clock, joints) = governed(&drive, &bus);
    let elbow = joints
        .iter()
        .position(|joint| joint == "right_elbow_pitch_joint")
        .expect("the elbow");
    let steps = jog::parse_sequence("right_elbow_pitch_joint:10", &joints).expect("a sequence");
    let stop = AtomicBool::new(false);
    let sent = bus.sent();
    let ended = jog::run(
        &mut governor,
        &steps,
        PERIOD,
        &stop,
        None,
        AtEnd::default(),
        None,
        &mut || clock.0.set(clock.0.get() + PERIOD),
    )
    .expect("runs");
    assert!(ended.failure.is_none(), "{:?}", ended.failure);
    let Ending::Returned { to, stop, .. } = &ended.ending else {
        panic!("expected a return home, got {}", ended.ending);
    };
    assert_eq!(*to, AtEnd::Home);
    assert!(stop.is_proven(), "{stop:?}");
    let home = governor.axes()[elbow]
        .home
        .expect("the elbow declares a home");
    let readings = governor.read_positions();
    let at = readings[elbow].position().expect("the elbow answers");
    assert!((at - home).abs() < 0.05, "elbow at {at}, home {home}");
    let addressed = |frame: &CanFrame| {
        frame.id == u32::from(torso_id)
            || (frame.id == 0x7FF && u16::from_le_bytes([frame.data[0], frame.data[1]]) == torso_id)
    };
    assert!(
        bus.state().frames[sent..]
            .iter()
            .filter(|frame| addressed(frame))
            .all(sx_damiao_can::observe::only_asks),
        "the out-of-service torso is only asked"
    );
}

#[test]
fn a_jog_whose_step_is_refused_stops_where_it_is_and_never_returns() {
    let drive = drive();
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let bus = Sim::for_axes(&axes);
    bus.kill(0x1F);
    let (mut governor, clock, joints) = governed(&drive, &bus);
    // The second move asks for the elbow far outside its range: refused before the bus.
    let steps = jog::parse_sequence(
        "right_elbow_pitch_joint:10,right_elbow_pitch_joint:-60",
        &joints,
    )
    .expect("a sequence");
    let stop = AtomicBool::new(false);
    let ended = jog::run(
        &mut governor,
        &steps,
        PERIOD,
        &stop,
        None,
        AtEnd::Start,
        None,
        &mut || clock.0.set(clock.0.get() + PERIOD),
    )
    .expect("runs");
    assert!(ended.failure.is_some(), "the step was refused");
    assert!(
        matches!(ended.ending, Ending::Held { .. }),
        "a refused run must not return, and is held where it stopped: {}",
        ended.ending
    );
}

/// The static upper body jogged away from home, as an operation leaves it.
fn jogged(bus: &Sim, drive: &InstanceDrive) -> (Governor<Body, Manual>, Manual, usize) {
    let (mut governor, clock, joints) = governed(drive, bus);
    let elbow = joints
        .iter()
        .position(|joint| joint == "right_elbow_pitch_joint")
        .expect("the elbow");
    let steps = jog::parse_sequence("right_elbow_pitch_joint:10", &joints).expect("a sequence");
    let stop = AtomicBool::new(false);
    // Release here only to get a driven body: re-drive it where it rests below.
    let _ = jog::run(
        &mut governor,
        &steps,
        PERIOD,
        &stop,
        None,
        AtEnd::Release,
        None,
        &mut || clock.0.set(clock.0.get() + PERIOD),
    )
    .expect("runs");
    let rest = governor.last_observed().expect("rest");
    governor.command(&rest).expect("driven where it rests");
    (governor, clock, elbow)
}

#[test]
fn a_disengaged_body_returns_home_and_is_held_there_enabled() {
    let drive = drive();
    let bus = Sim::for_axes(&STATIC_UPPER_BODY.axes(&drive).expect("axes"));
    bus.kill(0x1F);
    let (mut governor, clock, elbow) = jogged(&bus, &drive);
    let mut ret = Return::begin(&mut governor, AtEnd::Home, &[]).expect("begins");
    let mut gravity = |_: &[f64], out: &mut [sx_embodiment_drivers::Feedforward]| {
        for out in out.iter_mut() {
            out.torque = 0.5;
        }
    };
    let mut ticks = 0;
    while ret
        .tick(&mut governor, Some(&mut gravity))
        .expect("returns")
        == Progress::Moving
    {
        clock.0.set(clock.0.get() + PERIOD);
        ticks += 1;
        assert!(ticks < 10_000, "never settled");
    }
    for _ in 0..500 {
        clock.0.set(clock.0.get() + PERIOD);
        ret.hold(&mut governor, Some(&mut gravity)).expect("held");
    }
    // Still enabled (a stop clears what was sent), at home.
    assert!(governor.sent().is_some(), "never stopped while held");
    let home = governor.axes()[elbow].home.expect("a home");
    let at = governor.last_observed().expect("observed")[elbow];
    assert!((at - home).abs() < 0.05, "elbow at {at}, home {home}");
}

#[test]
fn a_motor_lost_during_the_return_ends_it_for_the_plain_stop() {
    let drive = drive();
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let bus = Sim::for_axes(&axes);
    bus.kill(0x1F);
    let (mut governor, clock, elbow) = jogged(&bus, &drive);
    let mut ret = Return::begin(&mut governor, AtEnd::Home, &[]).expect("begins");
    for _ in 0..5 {
        assert_eq!(ret.tick(&mut governor, None), Ok(Progress::Moving));
        clock.0.set(clock.0.get() + PERIOD);
    }
    bus.kill(governor.axes()[elbow].binding.bus_id);
    let failure = loop {
        match ret.tick(&mut governor, None) {
            Ok(_) => clock.0.set(clock.0.get() + PERIOD),
            Err(failure) => break failure,
        }
    };
    let joint = governor.axes()[elbow].joint.clone();
    assert_eq!(
        failure,
        ReturnFailure::Unobserved {
            joint: joint.clone()
        }
    );
    // Nothing returns again while it is silent.
    assert_eq!(
        Return::begin(&mut governor, AtEnd::Home, &[]).err(),
        Some(ReturnFailure::Unobserved { joint })
    );
}

const URDF: &str =
    include_str!("../../../assets/sentient_static_upper_body/sentient_static_upper_body.urdf");

/// A measured angle for each joint of the description the chain cannot read: the torso out
/// of service, and the gripper fingers this chain does not carry.
fn torso_held() -> BTreeMap<String, f64> {
    let model = Dynamics::of(URDF, UPRIGHT).expect("a description");
    let carried: Vec<String> = STATIC_UPPER_BODY
        .axes(&drive())
        .expect("axes")
        .iter()
        .map(|axis| axis.axis.joint.clone())
        .collect();
    model
        .tree()
        .joints()
        .iter()
        .filter(|joint| joint.name == "torso_joint" || !carried.contains(&joint.name))
        .map(|joint| (joint.name.clone(), 0.0))
        .collect()
}

#[test]
fn gravity_support_writes_the_descriptions_torques_ramped_in_and_only_where_bounded() {
    let drive = drive();
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let bus = Sim::for_axes(&axes);
    bus.kill(0x1F);
    let (governor, _clock, joints) = governed(&drive, &bus);
    let rest = governor.last_observed().expect("rest");
    let model = GravityModel::Description(Dynamics::of(URDF, UPRIGHT).expect("a description"));
    let (mut support, bounds) =
        GravitySupport::new(model, governor.chain(), &rest, &torso_held(), 4).expect("support");
    let torso = joints
        .iter()
        .position(|j| j == "torso_joint")
        .expect("torso");
    let elbow = joints
        .iter()
        .position(|j| j == "right_elbow_pitch_joint")
        .expect("elbow");
    assert_eq!(bounds.len(), joints.len());
    assert_eq!(bounds[torso].torque, None, "out of service: sent none");
    assert!(bounds[elbow].torque.is_some_and(|bound| bound > 0.0));
    assert!(bounds.iter().all(|bound| bound.velocity.is_none()));

    // The whole torque is the description's own gravity torque at the pose.
    let model = Dynamics::of(URDF, UPRIGHT).expect("a description");
    let names: Vec<&str> = model
        .tree()
        .joints()
        .iter()
        .map(|j| j.name.as_str())
        .collect();
    let pose: Vec<f64> = names
        .iter()
        .map(|name| {
            joints
                .iter()
                .position(|joint| joint == name)
                .map(|index| rest[index])
                .filter(|value| value.is_finite())
                .unwrap_or(0.0)
        })
        .collect();
    let mut expected = vec![0.0; names.len()];
    model
        .gravity_torque_into(&pose, &mut model.scratch(), &mut expected)
        .expect("gravity");
    let whole = support.torques();
    assert_eq!(whole[torso], None);
    for (index, joint) in joints.iter().enumerate() {
        let Some(torque) = whole[index] else { continue };
        let coordinate = names.iter().position(|name| name == joint).expect("named");
        assert!((torque - expected[coordinate]).abs() < 1e-9, "{joint}");
    }
    let held = whole[elbow].expect("the elbow is supported");
    assert!(held.abs() > 0.1, "the elbow carries its forearm: {held}");

    // A quarter per write up the ramp, all of it gravity, then the whole; never past it.
    let mut out = vec![Feedforward::default(); joints.len()];
    for step in 1..=6_u32 {
        out.fill(Feedforward::default());
        support.write(&rest, &mut out);
        let share = f64::from(step.min(4)) / 4.0;
        assert!(
            (out[elbow].torque - share * held).abs() < 1e-9,
            "write {step}"
        );
        assert!((out[elbow].torque - out[elbow].gravity).abs() < 1e-12);
        assert!(out[elbow].velocity.abs() < 1e-12);
        assert_eq!(out[torso], Feedforward::default());
    }

    // An axis that stops answering keeps its last angle: the support does not move.
    let mut silent = rest.to_vec();
    silent[elbow] = f64::NAN;
    out.fill(Feedforward::default());
    support.write(&silent, &mut out);
    assert!((out[elbow].torque - held).abs() < 1e-9);
    // A moved elbow changes what holds it.
    let mut moved = rest.to_vec();
    moved[elbow] += 0.5;
    support.write(&moved, &mut out);
    assert!((out[elbow].torque - held).abs() > 1e-3);
}

#[test]
fn gravity_support_from_a_guidance_profile_applies_its_offsets_and_scales() {
    // A profile over the description itself: the elbow's coordinate shifted and its gravity
    // doubled, every other joint as the description has it.
    let drive = drive();
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let bus = Sim::for_axes(&axes);
    bus.kill(0x1F);
    let (governor, _clock, joints) = governed(&drive, &bus);
    let rest = governor.last_observed().expect("rest");
    let elbow = joints
        .iter()
        .position(|j| j == "right_elbow_pitch_joint")
        .expect("elbow");
    let description = Dynamics::of(URDF, UPRIGHT).expect("a description");
    let settings: Vec<Value> = description
        .tree()
        .joints()
        .iter()
        .map(|joint| {
            let elbow = joint.name == "right_elbow_pitch_joint";
            serde_json::json!({
                "joint": joint.name,
                "coordinate_gain": 1.0,
                "coordinate_offset": if elbow { 0.5 } else { 0.0 },
                "gravity_scale": if elbow { 2.0 } else { 1.0 },
                "damping": 0.5,
                "friction_coulomb": 0.0,
                "friction_scale": 0.0,
                "torque_slew_rate": 20.0,
            })
        })
        .collect();
    let (body, station) = ("a".repeat(64), "b".repeat(64));
    let document = serde_json::json!({
        "schema": "sx.guidance/v1",
        "description_sha256": body,
        "drive_sha256": station,
        "model_urdf": URDF,
        "gravity": UPRIGHT,
        "joints": settings,
    })
    .to_string();
    assert!(
        GuidanceProfile::parse(&document, &body, &"c".repeat(64)).is_err(),
        "a profile for another drive is refused"
    );
    let profile = GuidanceProfile::parse(&document, &body, &station).expect("a profile");
    let (guided, _) = GravitySupport::new(
        GravityModel::Guidance(profile),
        governor.chain(),
        &rest,
        &torso_held(),
        0,
    )
    .expect("support");
    // The description's own torque with the elbow where the profile's offset puts it.
    let mut shifted = rest.to_vec();
    shifted[elbow] += 0.5;
    let (plain, _) = GravitySupport::new(
        GravityModel::Description(description),
        governor.chain(),
        &shifted,
        &torso_held(),
        0,
    )
    .expect("support");
    let guided = guided.torques();
    let plain = plain.torques();
    let at_elbow = plain[elbow].expect("the elbow is supported");
    assert!(at_elbow.abs() > 0.1, "{at_elbow}");
    assert!((guided[elbow].expect("supported") - 2.0 * at_elbow).abs() < 1e-9);
    let shoulder = joints
        .iter()
        .position(|j| j == "right_shoulder_pitch_joint")
        .expect("shoulder");
    assert!(
        (guided[shoulder].expect("supported") - plain[shoulder].expect("supported")).abs() < 1e-9,
        "the shoulder carries the shifted forearm at its own scale"
    );
}

#[test]
fn gravity_support_refuses_a_joint_it_depends_on_and_cannot_read() {
    let drive = drive();
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let bus = Sim::for_axes(&axes);
    bus.kill(0x1F);
    let (governor, _clock, joints) = governed(&drive, &bus);
    let mut rest = governor.last_observed().expect("rest").to_vec();
    let shoulder = joints
        .iter()
        .position(|j| j == "right_shoulder_pitch_joint")
        .expect("shoulder");
    rest[shoulder] = f64::NAN;
    let model = || GravityModel::Description(Dynamics::of(URDF, UPRIGHT).expect("a description"));
    let error = GravitySupport::new(model(), governor.chain(), &rest, &torso_held(), 0)
        .err()
        .expect("a guessed shoulder angle is a guessed torque");
    assert!(error.contains("right_shoulder_pitch_joint"), "{error}");
    // A joint the run drives is followed, never held: a `held` for it is refused.
    let rest = governor.last_observed().expect("rest");
    let mut held = torso_held();
    held.insert("right_shoulder_pitch_joint".to_owned(), 0.1);
    let error = GravitySupport::new(model(), governor.chain(), &rest, &held, 0)
        .err()
        .expect("held for a driven joint");
    assert!(error.contains("right_shoulder_pitch_joint"), "{error}");
    // The torso turns about the vertical, so no gravity torque depends on it: not needed.
    let mut held = torso_held();
    held.remove("torso_joint");
    assert!(GravitySupport::new(model(), governor.chain(), &rest, &held, 0).is_ok());
    // A finger the chain does not carry moves mass the arm holds: its angle is needed.
    let mut held = torso_held();
    held.remove("left_gripper_left_finger_joint");
    let error = GravitySupport::new(model(), governor.chain(), &rest, &held, 0)
        .err()
        .expect("the finger's angle is needed");
    assert!(
        error.contains("--held left_gripper_left_finger_joint"),
        "{error}"
    );
    let mut held = torso_held();
    held.insert("torso_joint".to_owned(), 100.0);
    let error = GravitySupport::new(model(), governor.chain(), &rest, &held, 0)
        .err()
        .expect("outside the torso's range");
    assert!(error.contains("torso_joint"), "{error}");
    let mut held = torso_held();
    held.insert("no_such_joint".to_owned(), 0.0);
    let error = GravitySupport::new(model(), governor.chain(), &rest, &held, 0)
        .err()
        .expect("an unknown joint");
    assert!(error.contains("no_such_joint"), "{error}");
}

#[test]
fn a_held_joints_angle_is_the_models_through_the_ramp_the_moves_and_the_return() {
    // The left elbow out of service and bent -0.7 rad, as a person measured it: the left
    // shoulder's support is for that elbow on every command, though the commanded vector
    // carries only a placeholder for it (its range's edge in the moves, 0 on the return).
    let drive = drive();
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let bus = Sim::for_axes(&axes);
    bus.kill(0x1F);
    let (mut governor, clock, joints) =
        governed_without(&drive, &bus, &["torso_joint", "left_elbow_pitch_joint"]);
    let index = |name: &str| joints.iter().position(|j| j == name).expect("a joint");
    let (shoulder, elbow) = (
        index("left_shoulder_pitch_joint"),
        index("left_elbow_pitch_joint"),
    );
    let rest = governor.last_observed().expect("rest");
    let model = || GravityModel::Description(Dynamics::of(URDF, UPRIGHT).expect("a description"));
    let supported = |bent: f64| {
        let mut held = torso_held();
        held.insert("left_elbow_pitch_joint".to_owned(), bent);
        GravitySupport::new(model(), governor.chain(), &rest, &held, 5).expect("support")
    };
    let (bent, bounds) = supported(-0.7);
    let (straight, _) = supported(-2.0);
    assert_eq!(bounds[elbow].torque, None, "out of service: sent none");
    let whole = bent.torques()[shoulder].expect("the shoulder is supported");
    let other = straight.torques()[shoulder].expect("the shoulder is supported");
    assert!(
        (whole - other).abs() > 0.05,
        "the elbow's bend changes what holds the shoulder: {whole} {other}"
    );
    governor.set_feedforward_limits(&bounds).expect("bounds");

    let mut support = bent;
    let mut written = Vec::new();
    let mut write = |pose: &[f64], out: &mut [Feedforward]| {
        support.write(pose, out);
        written.push((pose[elbow], out[shoulder].torque, out[elbow]));
    };
    // The ramp's pause, a move of another joint, then the return to the start.
    let steps = jog::parse_sequence("pause:0.1,right_elbow_pitch_joint:5", &joints).expect("steps");
    let stop = AtomicBool::new(false);
    let ended = jog::run(
        &mut governor,
        &steps,
        PERIOD,
        &stop,
        None,
        AtEnd::Start,
        Some(&mut write),
        &mut || clock.0.set(clock.0.get() + PERIOD),
    )
    .expect("runs");
    assert!(ended.failure.is_none(), "{:?}", ended.failure);
    assert!(
        matches!(
            ended.ending,
            Ending::Returned {
                to: AtEnd::Start,
                ..
            }
        ),
        "{}",
        ended.ending
    );
    // The placeholder really differed from the held angle, in the moves and on the return.
    assert!(
        written
            .iter()
            .skip(1)
            .all(|(placeholder, ..)| (placeholder + 0.7).abs() > 0.05),
        "the commanded vector never carried the elbow's angle"
    );
    // A fifth per command up the ramp, then the whole torque for the held elbow, to the end.
    for (tick, (_, torque, at_elbow)) in (1_u32..).zip(&written) {
        let share = f64::from(tick.min(5)) / 5.0;
        assert!(
            (torque - share * whole).abs() < 1e-6,
            "command {tick}: {torque}, expected {}",
            share * whole
        );
        assert_eq!(*at_elbow, Feedforward::default());
    }
    assert!(written.len() > 40, "{}", written.len());
}

/// The right elbow under a constant `load` at its motor, jogged 10 degrees and returned to
/// its start on a bus whose motors run their MIT law, with the feed-forward given: how far
/// from its start it ends, the torque its motor was last sent, and how the run ended.
fn loaded_jog(
    load: f64,
    at_end: AtEnd,
    feedforward: Option<&mut FeedforwardFn<'_>>,
) -> (f64, f64, Ending) {
    let drive = drive();
    let axes = STATIC_UPPER_BODY.axes(&drive).expect("axes");
    let bus = Sim::for_axes(&axes).with_mit_dynamics().with_manual_time();
    bus.kill(0x1F);
    let (mut governor, clock, joints) = governed(&drive, &bus);
    let elbow = joints
        .iter()
        .position(|joint| joint == "right_elbow_pitch_joint")
        .expect("the elbow");
    let id = governor.axes()[elbow].binding.bus_id;
    if feedforward.is_some() {
        let bounds: Vec<FeedforwardLimit> = (0..joints.len())
            .map(|index| FeedforwardLimit {
                velocity: None,
                torque: (index == elbow).then_some(10.0),
            })
            .collect();
        governor.set_feedforward_limits(&bounds).expect("bounds");
    }
    let start = bus.state().motors[&id].q;
    {
        let mut state = bus.state();
        let dynamics = state
            .motors
            .get_mut(&id)
            .and_then(|motor| motor.dynamics.as_mut())
            .expect("the elbow's dynamics");
        dynamics.load = load;
        // Little static friction, so where the joint rests is the torques' balance.
        dynamics.coulomb = 0.05;
    }
    let steps = jog::parse_sequence("right_elbow_pitch_joint:10,pause:2", &joints).expect("steps");
    let stop = AtomicBool::new(false);
    let ended = jog::run(
        &mut governor,
        &steps,
        PERIOD,
        &stop,
        None,
        at_end,
        feedforward,
        &mut || {
            clock.0.set(clock.0.get() + PERIOD);
            bus.advance_time(PERIOD);
        },
    )
    .expect("runs");
    assert!(ended.failure.is_none(), "{:?}", ended.failure);
    let state = bus.state();
    let motor = &state.motors[&id];
    let sent = motor.dynamics.as_ref().expect("dynamics").tau_ff;
    ((motor.q - start).abs(), sent, ended.ending)
}

/// 3 N·m at the elbow joint on every command.
fn three(_pose: &[f64], out: &mut [Feedforward]) {
    for out in out.iter_mut() {
        *out = Feedforward {
            velocity: 0.0,
            torque: 3.0,
            gravity: 3.0,
        };
    }
}

#[test]
fn a_jog_with_feedforward_sends_it_through_the_moves_the_return_and_the_hold() {
    // Which way the joint's torque turns the motor: what it last heard on an unloaded run.
    let mut write = three;
    let (_, heard, _) = loaded_jog(0.0, AtEnd::Release, Some(&mut write));
    assert!((heard.abs() - 3.0).abs() < 0.05, "the motor heard {heard}");
    let (_, plain, _) = loaded_jog(0.0, AtEnd::Release, None);
    // Zero is one of the two torque codes either side of it.
    assert!(plain.abs() < 0.02, "no feed-forward sends none: {plain}");

    // Under the load that torque cancels, what the motor last heard after the moves, the
    // return to the start and the stop that holds it there is still the torque every command
    // carried, and the joint is where it was sent.
    let mut calls = 0_u32;
    let mut write = |pose: &[f64], out: &mut [Feedforward]| {
        calls += 1;
        three(pose, out);
    };
    let (carried, sent, ending) = loaded_jog(-heard, AtEnd::Start, Some(&mut write));
    assert!(
        matches!(
            ending,
            Ending::Returned {
                to: AtEnd::Start,
                ..
            }
        ),
        "{ending}"
    );
    assert!(
        (sent - heard).abs() < 0.05,
        "held with {sent}, sent {heard}"
    );
    // 10 degrees at 0.25 rad/s, settling and the pause, then the return: every tick asked.
    assert!(calls > 150, "{calls}");
    // Without it the position spring alone rests short by the load over its stiffness.
    let (sagged, _, _) = loaded_jog(-heard, AtEnd::Start, None);
    assert!(
        carried < 0.01 && sagged > 3.0 * carried.max(0.003),
        "carried {carried} rad off its start, sagged {sagged} rad off"
    );
}
