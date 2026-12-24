//! Real body openers on simulated bridges, including failure at both setup evidence barriers.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;
use sx_embodiment_bodies::bench::{
    BenchError, DispatchPhase, EncoderTurns, PIPER_EMBODIMENT_ID, Piper, PiperLimits,
    PiperRecovery, SetupDispatch, SetupKind, StarArm, StarArmCalibration,
};
use sx_embodiment_bodies::{OpenError, Port, PortSource, SerialLink};
use sx_fashionstar_uart::sim::{self as leader, SimLeader};
use sx_piper_can::limits::{PHYSICAL_LOWER, PHYSICAL_UPPER};
use sx_piper_can::sim::{self, SimClock, SimPort};
use sx_piper_can::wire;

#[derive(Default)]
struct Bridges {
    arm: Option<SimPort>,
    leader: Option<SimLeader>,
}

impl PortSource for Bridges {
    fn open(&mut self, serial: &str) -> Result<Port, OpenError> {
        assert_eq!(serial, "follower");
        Ok(Box::new(self.arm.take().expect("one arm open")))
    }

    fn open_serial(&mut self, serial: &str, baud: u32) -> Result<SerialLink, OpenError> {
        assert_eq!(serial, "leader");
        assert_eq!(baud, sx_fashionstar_uart::leader::BAUD);
        Ok(Box::new(self.leader.take().expect("one leader open")))
    }
}

fn limits() -> PiperLimits {
    PiperLimits {
        lower: PHYSICAL_LOWER,
        upper: PHYSICAL_UPPER,
        maximum_step: [0.025, 0.025, 0.025, 0.025, 0.025, 0.025, 0.0008],
        measured_endpoint_tolerance: [0.001, 0.001, 0.001, 0.001, 0.001, 0.001, 0.0002],
        maximum_age_s: 0.1,
        maximum_skew_s: 0.04,
        startup_timeout_s: 2.0,
        control_hz: 10.0,
        speed_pct: 5,
        gripper_effort: 1000,
        gripper_aperture_feedback_offset_m: 0.0,
    }
}

fn open(
    evidence: impl FnMut(&SetupDispatch) -> Result<(), String> + Send + 'static,
) -> (SimPort, Piper<SimClock>) {
    let (port, clock) = sim::controller();
    let mut ports = Bridges {
        arm: Some(port.clone()),
        leader: None,
    };
    let mut arm = Piper::open(&mut ports, "follower", clock, limits(), evidence).unwrap();
    arm.wait(Duration::from_millis(20)).unwrap();
    assert!(port.firmware().sent.is_empty());
    (port, arm)
}

#[test]
fn invalid_calibration_and_limits_refuse_before_open() {
    let (_, clock) = sim::controller();
    let mut limits = limits();
    limits.lower[0] = f64::NAN;
    assert!(
        Piper::open(&mut Bridges::default(), "follower", clock, limits, |_| Ok(
            ()
        ))
        .is_err()
    );
    let (_, clock) = leader::leader([0.0; 7]);
    let invalid = StarArmCalibration {
        zero_deg: [0.0; 7],
        scale: [0.0; 7],
        input_margin_deg: [0.0; 7],
        encoder_turns: EncoderTurns::Calibrated,
    };
    assert!(StarArm::open(&mut Bridges::default(), "leader", clock, invalid, 0.1).is_err());
}

#[test]
fn calibrated_leader_refuses_an_incomplete_read() {
    let (bus, clock) = leader::leader([0.0, 30.0, -30.0, 0.0, 20.0, 0.0, 0.0]);
    let mut ports = Bridges {
        arm: None,
        leader: Some(bus.clone()),
    };
    let calibration = StarArmCalibration {
        zero_deg: [0.0; 7],
        scale: [1.0; 7],
        input_margin_deg: [0.0; 7],
        encoder_turns: EncoderTurns::StartupModelRange,
    };
    let mut arm = StarArm::open(&mut ports, "leader", clock, calibration, 0.02).unwrap();
    assert!((arm.read().unwrap()[1] - 30.0_f64.to_radians()).abs() < 1e-6);
    bus.silence(2);
    assert!(arm.read().is_err());
}

#[test]
fn startup_refusal_before_enable_does_not_claim_the_controller() {
    for change in [
        |state: &mut sim::Firmware| state.motor_faults[0] = 1,
        |state: &mut sim::Firmware| state.status.ctrl_mode = 2,
        |state: &mut sim::Firmware| state.silent.push(wire::MOTOR_FEEDBACK[0]),
    ] {
        let (port, mut arm) = open(|_| panic!("no target"));
        port.firmware().enabled = [true; 7];
        change(&mut port.firmware());
        arm.wait(Duration::from_millis(200)).unwrap();
        assert!(matches!(arm.enable(), Err(BenchError::NotAcquired(_))));
        assert!(port.firmware().sent.is_empty());
    }
}

#[test]
fn a_failed_enable_send_still_requires_a_confirmed_stop() {
    let (port, mut arm) = open(|_| panic!("no target"));
    port.firmware().refuse_sends = true;
    assert!(matches!(arm.enable(), Err(BenchError::Follower(_))));
    port.firmware().refuse_sends = false;
    arm.disable().unwrap();
    port.firmware().motor_faults[0] = 1;
    arm.wait(Duration::from_millis(20)).unwrap();
    assert!(matches!(arm.enable(), Err(BenchError::NotAcquired(_))));
}

#[test]
fn pre_enabled_arm_is_neither_targeted_nor_disabled() {
    let (port, mut arm) = open(|_| panic!("no target"));
    port.firmware().enabled = [true; 7];
    arm.wait(Duration::from_millis(20)).unwrap();
    assert!(matches!(arm.enable(), Err(BenchError::AlreadyEnabled(_))));
    assert!(port.firmware().sent.is_empty());
}

#[test]
fn setup_precedes_the_first_action_and_the_driver_checks_the_step() {
    let events = Arc::new(Mutex::new(Vec::new()));
    let sink = Arc::clone(&events);
    let (port, mut arm) = open(move |event| {
        sink.lock().unwrap().push(*event);
        Ok(())
    });
    let pose = arm.measure().unwrap();
    arm.enable().unwrap();
    let events = events.lock().unwrap();
    assert_eq!(events.len(), 2);
    assert_eq!(events[0].kind, SetupKind::Hold);
    assert_eq!(events[0].phase, DispatchPhase::Requested);
    assert_eq!(events[1].phase, DispatchPhase::Dispatched);
    assert_eq!(
        events[0].target.map(f32::to_bits),
        events[1].target.map(f32::to_bits)
    );
    arm.wait(Duration::from_millis(120)).unwrap();
    arm.held().unwrap();
    arm.execute(&pose).unwrap();
    let mut unsafe_step = pose;
    unsafe_step[0] += 0.2;
    arm.wait(Duration::from_millis(120)).unwrap();
    assert!(arm.execute(&unsafe_step).is_err());
    arm.disable().unwrap();
    assert_eq!(port.firmware().enabled, [false; 7]);
}

#[test]
fn refusing_a_setup_intent_or_receipt_disables_and_preserves_which_it_was() {
    for phase in [DispatchPhase::Requested, DispatchPhase::Dispatched] {
        let (port, mut arm) = open(move |event| {
            if event.phase == phase {
                Err("disk full".into())
            } else {
                Ok(())
            }
        });
        assert!(
            matches!(arm.enable(), Err(BenchError::Evidence { phase: got, reason, stop_failure: None }) if got == phase && reason == "disk full")
        );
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
fn failed_disable_does_not_hide_the_journal_failure() {
    let (port, mut arm) = open(|_| Err("no evidence".into()));
    port.firmware().ignore_disable = true;
    assert!(
        matches!(arm.enable(), Err(BenchError::Evidence { stop_failure: Some(_), reason, .. }) if reason == "no evidence")
    );
}

#[test]
fn a_recovery_intent_can_refuse_the_first_correction() {
    let (port, mut arm) = open(|event| {
        assert_eq!(event.kind, SetupKind::Recovery);
        assert_eq!(event.phase, DispatchPhase::Requested);
        Err("evidence refused".into())
    });
    port.firmware().joints_millideg[1] = -110;
    arm.wait(Duration::from_millis(20)).unwrap();
    let recovery = PiperRecovery {
        maximum_correction: [0.002, 0.002, 0.002, 0.002, 0.002, 0.002, 0.0002],
        position_tolerance: [0.002, 0.002, 0.002, 0.002, 0.002, 0.002, 0.0002],
        speed_pct: 3,
        timeout_s: 3.0,
    };
    assert!(matches!(
        arm.recover(&recovery, false),
        Err(BenchError::Evidence {
            stop_failure: None,
            ..
        })
    ));
    let firmware = port.firmware();
    assert!(
        firmware
            .sent
            .iter()
            .all(|f| !wire::JOINT_CTRL.contains(&f.id))
    );
    assert_eq!(firmware.enabled, [false; 7]);
}

#[test]
fn piper_identity_matches_the_registry_render() {
    let bodies: serde_json::Value = serde_json::from_str(include_str!(
        "../../sx-embodiment-ik/tests/fixtures/registry.json"
    ))
    .unwrap();
    let piper = bodies
        .as_array()
        .unwrap()
        .iter()
        .find(|entry| entry["embodiment"] == "piper")
        .unwrap();
    assert_eq!(piper["pack"]["embodiment_digest"], PIPER_EMBODIMENT_ID);
}

#[test]
fn pending_faults_during_the_evidence_write_cancel_the_target() {
    for change in [
        |state: &mut sim::Firmware| state.motor_faults[0] = 1,
        |state: &mut sim::Firmware| state.enabled[2] = false,
        |state: &mut sim::Firmware| state.status.teach_status = 1,
        |state: &mut sim::Firmware| state.joints_millideg[0] += 5_000,
    ] {
        let (port, clock) = sim::controller();
        let mut ports = Bridges {
            arm: Some(port.clone()),
            leader: None,
        };
        let during_write = port.clone();
        let mut arm = Piper::open(&mut ports, "follower", clock, limits(), move |event| {
            assert_eq!(event.phase, DispatchPhase::Requested);
            change(&mut during_write.firmware());
            during_write.run(Duration::from_millis(10));
            Ok(())
        })
        .unwrap();
        arm.wait(Duration::from_millis(20)).unwrap();
        assert!(matches!(
            arm.enable(),
            Err(BenchError::Evidence {
                phase: DispatchPhase::Requested,
                stop_failure: None,
                ..
            })
        ));
        let firmware = port.firmware();
        assert_eq!(firmware.enabled, [false; 7]);
        assert!(
            firmware
                .sent
                .iter()
                .all(|f| !wire::JOINT_CTRL.contains(&f.id))
        );
    }
}

#[test]
fn cancellation_before_acquisition_preserves_the_previous_owner() {
    let (port, mut arm) = open(|_| panic!("no target"));
    port.firmware().enabled = [true; 7];
    arm.set_cancellation(Arc::new(AtomicBool::new(true)));
    assert!(matches!(
        arm.prepare_standby(),
        Err(BenchError::NotAcquired(_))
    ));
    assert!(matches!(arm.enable(), Err(BenchError::NotAcquired(_))));
    assert!(port.firmware().sent.is_empty());
}

#[test]
fn cancellation_during_evidence_respects_the_dispatch_boundary_and_allows_disable() {
    for phase in [DispatchPhase::Requested, DispatchPhase::Dispatched] {
        let flag = Arc::new(AtomicBool::new(false));
        let interrupt = Arc::clone(&flag);
        let (port, mut arm) = open(move |event| {
            if event.phase == phase {
                interrupt.store(true, Ordering::Release);
            }
            Ok(())
        });
        arm.set_cancellation(flag);
        assert!(matches!(arm.enable(), Err(BenchError::Follower(_))));
        assert_eq!(
            port.firmware()
                .sent
                .iter()
                .any(|f| wire::JOINT_CTRL.contains(&f.id)),
            phase == DispatchPhase::Dispatched
        );
        arm.disable().unwrap();
        assert_eq!(port.firmware().enabled, [false; 7]);
    }
}
