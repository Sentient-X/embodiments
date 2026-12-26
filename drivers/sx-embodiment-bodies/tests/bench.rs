//! The production opener over deterministic commissioned links. No hardware.
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use serde_json::{Value, json};
use sx_embodiment_bodies::bench::{
    BenchError, DispatchPhase, Follower, Preparation, Profile, Session, Setup, SetupKind,
};
use sx_embodiment_bodies::{COMMISSIONING_SCHEMA, Commissioning, OpenError, Port, PortSource};
use sx_embodiment_drivers::{ActuatorChain, Governor, InstanceDrive, fresh_positions};
use sx_piper_can::limits::example;
use sx_piper_can::sim::{self, SimClock, SimPort};
use sx_piper_can::{PiperError, wire};

struct Bridge(SimPort);

impl PortSource for Bridge {
    fn open(&mut self, serial: &str) -> Result<Port, OpenError> {
        assert_eq!(serial, "follower");
        Ok(Box::new(self.0.clone()))
    }
}

fn drive_for(name: &str, port: &str) -> (InstanceDrive, Commissioning) {
    let registry: Value = serde_json::from_str(include_str!(
        "../../sx-embodiment-ik/tests/fixtures/registry.json"
    ))
    .unwrap();
    let digest = &registry
        .as_array()
        .unwrap()
        .iter()
        .find(|e| e["embodiment"] == name)
        .unwrap()["pack"]["embodiment_digest"];
    let drive = InstanceDrive {
        instance: "unit".into(),
        embodiment: digest.as_str().unwrap().into(),
        joints: vec![],
    };
    let commissioning = Commissioning::parse(
        &json!({
            "schema": COMMISSIONING_SCHEMA, "instance":"unit",
            "pod_id":"bench", "pod_revision":1, "ports":{(port):"follower"}
        })
        .to_string(),
        "unit",
    )
    .unwrap();
    (drive, commissioning)
}

fn unit() -> (InstanceDrive, Commissioning) {
    drive_for("piper", "can")
}

fn profile<'a>(drive: &'a InstanceDrive, commissioning: &'a Commissioning) -> Profile<'a> {
    Profile::parse(
        drive,
        commissioning,
        &serde_json::to_string(&example()).unwrap(),
    )
    .unwrap()
}

fn session<F: FnMut(&Setup) -> Result<(), String>>(record: F) -> Session<F> {
    Session {
        cancelled: Arc::new(AtomicBool::new(false)),
        record,
    }
}

fn connect<F: FnMut(&Setup) -> Result<(), String> + Send + 'static>(
    port: &SimPort,
    clock: SimClock,
    session: Session<F>,
) -> Result<Follower, BenchError> {
    let (drive, commissioning) = unit();
    profile(&drive, &commissioning).open(&mut Bridge(port.clone()), clock, session)
}

fn opened<F: FnMut(&Setup) -> Result<(), String> + Send + 'static>(
    record: F,
) -> (SimPort, Follower) {
    let (port, clock) = sim::controller();
    let body = connect(&port, clock, session(record)).unwrap();
    assert!(port.firmware().sent.is_empty());
    (port, body)
}

#[test]
fn wrong_unit_partial_drive_or_invalid_calibration_cannot_open() {
    let (mut drive, mut commissioning) = unit();
    let mut limits = example();
    limits.maximum_skew_s = 0.0;
    let invalid = serde_json::to_string(&limits).unwrap();
    assert!(Profile::parse(&drive, &commissioning, &invalid).is_err());
    let valid = serde_json::to_string(&example()).unwrap();
    let mut extra = json!(example());
    extra["unknown"] = true.into();
    assert!(Profile::parse(&drive, &commissioning, &extra.to_string()).is_err());
    commissioning.out_of_service.insert("joint1".into());
    assert!(Profile::parse(&drive, &commissioning, &valid).is_err());
    commissioning.out_of_service.clear();
    drive.instance = "different".into();
    assert!(Profile::parse(&drive, &commissioning, &valid).is_err());
    drive.instance = commissioning.instance.clone();
    drive.embodiment = "different".into();
    assert!(matches!(
        Profile::parse(&drive, &commissioning, &valid),
        Err(BenchError::Unknown(_))
    ));
}

#[test]
fn open_and_startup_stop_never_take_over_another_operators_arm() {
    for change in [
        |state: &mut sim::Firmware| state.enabled[6] = true,
        |state: &mut sim::Firmware| state.motor_faults[0] = 1,
        |state: &mut sim::Firmware| state.silent.push(wire::MOTOR_FEEDBACK[0]),
    ] {
        let (port, clock) = sim::controller();
        change(&mut port.firmware());
        assert!(connect(&port, clock, session(|_| panic!("no target"))).is_err());
        assert!(port.firmware().sent.is_empty());
    }
    let (port, mut body) = opened(|_| panic!("no target"));
    port.firmware().enabled = [true; 7];
    assert!(!body.chain.stop().is_proven());
    assert!(body.chain.command(&body.initial).is_err());
    assert!(port.firmware().sent.is_empty());
}

#[test]
fn governor_performs_measured_hold_before_motion_and_stop() {
    let events = Arc::new(Mutex::new(Vec::new()));
    let sink = events.clone();
    let (port, body) = opened(move |event| {
        sink.lock().unwrap().push(event.clone());
        Ok(())
    });
    assert_eq!(body.joints[6], "gripper/joint7");
    let mut chain = Governor::new(body.chain, body.limits).unwrap();
    assert!(chain.stop().is_proven());
    assert!(port.firmware().sent.is_empty());
    let rest = fresh_positions(&chain.read_positions()).unwrap();
    chain.command(&rest).unwrap();
    let events = events.lock().unwrap();
    assert_eq!(events.len(), 2);
    assert_eq!(events[0].kind, SetupKind::Hold);
    assert_eq!(events[0].phase, DispatchPhase::Requested);
    assert_eq!(events[1].phase, DispatchPhase::Dispatched);
    assert_eq!(events[0].target, events[1].target);
    assert_eq!(events[0].target, body.initial);
    drop(events);
    port.run(body.period);
    let measured = fresh_positions(&chain.read_positions()).unwrap();
    chain.command(&measured).unwrap();
    // The stop can land a full interval after the last read. Never use that
    // interval's queued frames as proof of a post-disable observation.
    port.run(body.period);
    assert!(chain.stop().is_proven());
    assert_eq!(port.firmware().enabled, [false; 7]);
}

#[test]
fn failure_on_either_side_of_setup_stops_and_keeps_the_error() {
    for phase in [DispatchPhase::Requested, DispatchPhase::Dispatched] {
        let (port, mut body) = opened(move |event| {
            if event.phase == phase {
                Err("disk full".into())
            } else {
                Ok(())
            }
        });
        let err = body.chain.command(&body.initial).unwrap_err();
        assert!(err.to_string().contains("disk full"));
        let firmware = port.firmware();
        assert_eq!(firmware.enabled, [false; 7]);
        assert_eq!(
            firmware
                .sent
                .iter()
                .any(|f| wire::JOINT_CTRL.contains(&f.id)),
            phase == DispatchPhase::Dispatched
        );
    }
}

#[test]
fn interrupted_setup_never_claims_a_stop_it_cannot_prove() {
    let (port, mut body) = opened(|_| Err("evidence failure".into()));
    port.firmware().ignore_disable = true;
    let error = body.chain.command(&body.initial).unwrap_err().to_string();
    assert!(error.contains("evidence failure"));
    assert!(!body.chain.stop().is_proven());
    port.firmware().ignore_disable = false;
    assert!(body.chain.stop().is_proven());
}

#[test]
fn cancellation_before_and_during_setup_is_terminal() {
    for phase in [
        None,
        Some(DispatchPhase::Requested),
        Some(DispatchPhase::Dispatched),
    ] {
        let (port, clock) = sim::controller();
        let flag = Arc::new(AtomicBool::new(phase.is_none()));
        let interrupt = flag.clone();
        let hooks = Session {
            cancelled: flag,
            record: move |event: &Setup| {
                if Some(event.phase) == phase {
                    interrupt.store(true, Ordering::Release);
                }
                Ok(())
            },
        };
        let result = connect(&port, clock, hooks);
        if phase.is_none() {
            assert!(matches!(result, Err(BenchError::Cancelled)));
            assert!(port.firmware().sent.is_empty());
        } else {
            let mut body = result.unwrap();
            assert!(body.chain.command(&body.initial).is_err());
            assert_eq!(port.firmware().enabled, [false; 7]);
            assert_eq!(
                port.firmware()
                    .sent
                    .iter()
                    .any(|f| wire::JOINT_CTRL.contains(&f.id)),
                phase == Some(DispatchPhase::Dispatched)
            );
        }
    }
}

#[test]
fn pending_faults_during_the_evidence_write_cancel_the_target() {
    for change in [
        |state: &mut sim::Firmware| state.motor_faults[0] = 1,
        |state: &mut sim::Firmware| state.status.teach_status = 1,
        |state: &mut sim::Firmware| state.joints_millideg[0] += 5_000,
    ] {
        let (port, clock) = sim::controller();
        let link = port.clone();
        let mut body = connect(
            &port,
            clock,
            session(move |event| {
                assert_eq!(event.phase, DispatchPhase::Requested);
                change(&mut link.firmware());
                link.run(Duration::from_millis(10));
                Ok(())
            }),
        )
        .unwrap();
        assert!(body.chain.command(&body.initial).is_err());
        let firmware = port.firmware();
        assert_eq!(firmware.enabled, [false; 7]);
        assert!(
            !firmware
                .sent
                .iter()
                .any(|f| wire::JOINT_CTRL.contains(&f.id))
        );
    }
}

#[test]
fn recovery_requires_explicit_permission_and_releases_its_hold() {
    let (drive, commissioning) = unit();
    let profile = profile(&drive, &commissioning);
    let allowance = json!({
        "maximum_correction":[0.002,0.002,0.002,0.002,0.002,0.002,0.0002],
        "position_tolerance":[0.002,0.002,0.002,0.002,0.002,0.002,0.0002],
        "speed_pct":3,"timeout_s":3.0
    })
    .to_string();
    for refuse in [true, false] {
        let (port, clock) = sim::controller();
        port.firmware().joints_millideg[1] = -110;
        assert!(
            connect(
                &port,
                clock.clone(),
                session(|_| panic!("no implicit correction"))
            )
            .is_err()
        );
        assert!(port.firmware().sent.is_empty());
        let result = profile.prepare(
            &mut Bridge(port.clone()),
            clock,
            session(move |event| {
                assert_eq!(event.kind, SetupKind::Recovery);
                if refuse {
                    Err("disk full".into())
                } else {
                    Ok(())
                }
            }),
            Preparation::Recovery {
                allowance: &allowance,
                teaching_zero_confirmed: false,
            },
        );
        if refuse {
            assert!(matches!(
                result,
                Err(BenchError::Controller(PiperError::SetupEvidence {
                    phase: DispatchPhase::Requested,
                    ..
                }))
            ));
            assert!(
                !port
                    .firmware()
                    .sent
                    .iter()
                    .any(|f| wire::JOINT_CTRL.contains(&f.id))
            );
        } else {
            result.unwrap();
        }
        assert_eq!(port.firmware().enabled, [false; 7]);
    }
}

mod serial {
    use super::*;
    use sx_embodiment_bodies::SerialLink;
    use sx_embodiment_drivers::{BodyBindings, JointDrive, MonotonicClock};
    use sx_feetech_serial::{MotorCalibration, sim::SimBus, so101};

    struct Adapter(SimBus);
    impl PortSource for Adapter {
        fn open(&mut self, _: &str) -> Result<Port, OpenError> {
            panic!("unexpected CAN port")
        }
        fn open_serial(&mut self, serial: &str, baud: u32) -> Result<SerialLink, OpenError> {
            assert_eq!((serial, baud), ("follower", so101::LEROBOT_BAUD));
            Ok(Box::new(self.0.clone()))
        }
    }

    fn connected() -> (SimBus, Follower, Arc<AtomicBool>) {
        let (mut drive, commission) = drive_for("so101", so101::SO101.port);
        let mut table = serde_json::Map::new();
        let motors =
            BodyBindings::parse(so101::BINDINGS)
                .unwrap()
                .axes
                .into_iter()
                .map(|axis| {
                    let id = u8::try_from(axis.binding.bus_id).unwrap();
                    table.insert(axis.joint.clone(), json!({
                "id":id,"drive_mode":0,"homing_offset":0,"range_min":800,"range_max":3200
            }));
                    drive.joints.push(JointDrive {
                        joint: axis.joint,
                        zero: axis.zero,
                        direction: axis.direction,
                        calibration: None,
                    });
                    (
                        id,
                        MotorCalibration {
                            drive_mode: false,
                            homing_offset: 0,
                            range_min: 800,
                            range_max: 3200,
                        },
                    )
                })
                .collect::<Vec<_>>();
        let bus = SimBus::sts3215(&motors);
        let session = session(|_| Ok(()));
        let cancelled = session.cancelled.clone();
        let body = Profile::parse(&drive, &commission, &Value::Object(table).to_string())
            .unwrap()
            .open(&mut Adapter(bus.clone()), MonotonicClock, session)
            .unwrap();
        (bus, body, cancelled)
    }

    #[test]
    fn first_hold_requires_live_permission_and_the_fresh_rest_pose() {
        for case in 0..3 {
            let (bus, body, cancelled) = connected();
            let mut chain = Governor::new(body.chain, body.limits).unwrap();
            assert!(chain.stop().is_proven());
            let mut rest = fresh_positions(&chain.read_positions()).unwrap();
            match case {
                0 => cancelled.store(true, Ordering::Release),
                1 => rest[0] += 0.01,
                _ => bus.rest_at(1, 2001),
            }
            assert!(chain.command(&rest).is_err());
            assert!(chain.stop().is_proven());
            assert!(!bus.state().ever_enabled);
        }
    }

    #[test]
    fn neither_startup_nor_a_second_stop_disables_foreign_torque() {
        for after_release in [false, true] {
            let (bus, body, _) = connected();
            let mut chain = Governor::new(body.chain, body.limits).unwrap();
            if after_release {
                assert!(chain.stop().is_proven());
                chain.command(&body.initial).unwrap();
                assert!(chain.stop().is_proven());
            }
            bus.state().servos.get_mut(&1).unwrap()[40] = 1;
            bus.state().written.clear();
            assert!(!chain.stop().is_proven());
            assert!(chain.command(&body.initial).is_err());
            let state = bus.state();
            assert_eq!(state.torque(1), 1);
            assert!(state.written.iter().all(|packet| packet[4] == 2));
        }
    }

    #[test]
    fn released_arm_requires_a_new_hold_and_cancellation_still_allows_release() {
        let (bus, mut body, cancelled) = connected();
        body.chain.command(&body.initial).unwrap();
        assert!(body.chain.stop().is_proven());
        let mut moving = body.initial.clone();
        moving[0] += 0.01;
        assert!(body.chain.command(&moving).is_err());
        assert_eq!(bus.state().torque(1), 0);
        body.chain.command(&body.initial).unwrap();
        assert_eq!(bus.state().torque(1), 1);
        cancelled.store(true, Ordering::Release);
        assert!(body.chain.command(&moving).is_err());
        assert!(body.chain.stop().is_proven());
        assert_eq!(bus.state().torque(1), 0);
    }
}
