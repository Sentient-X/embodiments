//! One test per refusal of the bench recorder's `GuardedPiperArm`, against the simulated
//! controller. Each test names the `guarded.py` rule it ports.

// 3.14 is the registry's joint-2 bound, not pi.
#![allow(clippy::approx_constant)]

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use sx_embodiment_drivers::can::{CanFrame, CanPort};
use sx_piper_can::limits::{narrow_inside_lower, narrow_inside_upper};
use sx_piper_can::sim::{self, SimClock, SimPort};
use sx_piper_can::{DispatchPhase, GuardedPiper, PiperError, PiperRecovery, SetupKind, wire};

use sx_piper_can::limits::example as limits;

fn recovery() -> PiperRecovery {
    PiperRecovery {
        maximum_correction: [0.002, 0.002, 0.002, 0.002, 0.002, 0.002, 0.0002],
        position_tolerance: [0.002, 0.002, 0.002, 0.002, 0.002, 0.002, 0.0002],
        speed_pct: 3,
        timeout_s: 3.0,
    }
    .checked()
    .expect("valid")
}

/// A disabled, healthy controller in standby, broadcasting, and the guarded control over it.
fn bench() -> (SimPort, GuardedPiper<SimPort, SimClock>) {
    let (port, clock) = sim::controller();
    let piper = GuardedPiper::new(port.clone(), clock, limits()).expect("open");
    port.run(Duration::from_millis(20));
    (port, piper)
}

fn active() -> (SimPort, GuardedPiper<SimPort, SimClock>) {
    let (port, mut piper) = bench();
    piper.enable().expect("enabled");
    piper.wait(Duration::from_millis(200)).expect("idle");
    (port, piper)
}

fn sent(port: &SimPort) -> Vec<CanFrame> {
    port.firmware().sent.clone()
}

fn message(error: &PiperError) -> String {
    error.to_string()
}

fn as_target(position: [f32; 7]) -> [f64; 7] {
    position.map(f64::from)
}

// --- feedback (guarded.py:385-405) ---

#[test]
fn a_missing_feedback_frame_refuses() {
    let (port, clock) = sim::controller();
    port.firmware().silent.push(wire::GRIPPER_FEEDBACK);
    let mut piper = GuardedPiper::new(port.clone(), clock, limits()).expect("open");
    port.run(Duration::from_millis(20));
    assert!(matches!(
        piper.state(),
        Err(PiperError::MissingFeedback(0x2A8))
    ));
}

#[test]
fn a_stale_feedback_frame_refuses() {
    let (port, mut piper) = bench();
    piper.state().expect("fresh");
    port.firmware().silent.push(wire::STATUS);
    piper.wait(Duration::from_millis(150)).expect("idle");
    assert!(matches!(
        piper.state(),
        Err(PiperError::StaleFeedback(0x2A1))
    ));
}

#[test]
fn joint_and_gripper_frames_too_far_apart_refuse() {
    let (port, mut piper) = bench();
    piper.state().expect("fresh");
    port.firmware().silent.push(wire::GRIPPER_FEEDBACK);
    // Older than the skew bound (0.04 s), younger than the age bound (0.1 s).
    piper.wait(Duration::from_millis(60)).expect("idle");
    assert!(matches!(piper.state(), Err(PiperError::FeedbackSkew)));
}

// --- health (guarded.py:512-519) ---

#[test]
fn a_controller_fault_refuses_startup() {
    for fault in [
        |f: &mut sim::Firmware| f.status.arm_status = 1,
        |f: &mut sim::Firmware| f.status.err_code = 0x0001,
    ] {
        let (port, mut piper) = bench();
        fault(&mut port.firmware());
        port.run(Duration::from_millis(10));
        assert!(matches!(piper.enable(), Err(PiperError::ControllerFault)));
        assert!(
            sent(&port).is_empty(),
            "nothing is sent to a faulted controller"
        );
    }
}

#[test]
fn motor_protection_refuses_startup() {
    let (port, mut piper) = bench();
    port.firmware().motor_faults[3] = 0x04;
    port.run(Duration::from_millis(10));
    assert!(matches!(piper.enable(), Err(PiperError::MotorProtection)));
}

#[test]
fn a_gripper_fault_refuses_startup() {
    let (port, mut piper) = bench();
    port.firmware().gripper_faults = 0x20;
    port.run(Duration::from_millis(10));
    assert!(matches!(piper.enable(), Err(PiperError::GripperFault)));
}

#[test]
fn a_gripper_aperture_outside_the_bench_refuses() {
    let (port, mut piper) = bench();
    port.firmware().gripper_um = 80_000;
    port.run(Duration::from_millis(10));
    assert!(matches!(piper.enable(), Err(PiperError::Aperture { .. })));
}

#[test]
fn a_position_outside_the_envelope_refuses_startup() {
    let (port, mut piper) = bench();
    port.firmware().joints_millideg[1] = -10_000;
    port.run(Duration::from_millis(10));
    let error = piper.enable().expect_err("outside");
    assert!(message(&error).contains("joint2="), "{error}");
}

// --- held state (guarded.py:482-494) ---

#[test]
fn held_state_requires_active_control() {
    let (_port, mut piper) = bench();
    assert!(matches!(piper.held_state(), Err(PiperError::NotActive)));
}

#[test]
fn held_state_requires_can_mode() {
    let (port, mut piper) = active();
    port.firmware().status.ctrl_mode = 0;
    piper.wait(Duration::from_millis(10)).expect("idle");
    assert!(matches!(piper.held_state(), Err(PiperError::NotCanMode)));
}

#[test]
fn held_state_requires_every_driver_enabled() {
    let (port, mut piper) = active();
    port.firmware().enabled[2] = false;
    piper.wait(Duration::from_millis(10)).expect("idle");
    assert!(matches!(piper.held_state(), Err(PiperError::LostEnable)));
}

// --- ordinary startup (guarded.py:580-770) ---

#[test]
fn startup_enables_then_holds_the_measured_pose_at_session_speed() {
    let (port, clock) = sim::controller();
    let mut piper = GuardedPiper::new(port.clone(), clock, limits()).expect("open");
    let setups = Arc::new(Mutex::new(Vec::new()));
    let seen = Arc::clone(&setups);
    piper.observe_setup(move |dispatch| seen.lock().expect("lock").push(*dispatch));
    port.run(Duration::from_millis(20));
    piper.enable().expect("enabled");
    assert!(piper.is_active());
    let frames = sent(&port);
    assert_eq!(frames[0], wire::enable_all(), "enable precedes any target");
    let hold = frames
        .iter()
        .position(|f| f.id == wire::MOTION_CTRL_2)
        .expect("a hold");
    assert!(frames[..hold].iter().all(|f| *f == wire::enable_all()));
    assert_eq!(frames[hold], wire::motion_ctrl_2(wire::CtrlMode::Can, 5));
    // The measured pose, never a home pose: the simulated arm's own joints.
    assert_eq!(
        &frames[hold + 1..hold + 4],
        &wire::joint_ctrl([0, 30_000, -30_000, 0, 20_000, 0])
    );
    assert_eq!(
        frames[hold + 4],
        wire::gripper_ctrl(10_000, 1000, wire::GripperCode::Enable)
    );
    let setups = setups.lock().expect("lock");
    assert_eq!(setups.len(), 2);
    assert_eq!(
        (setups[0].kind, setups[0].phase),
        (SetupKind::Hold, DispatchPhase::Requested)
    );
    assert_eq!(setups[1].phase, DispatchPhase::Dispatched);
}

#[test]
fn startup_refuses_when_already_active() {
    let (_port, mut piper) = active();
    assert!(matches!(piper.enable(), Err(PiperError::AlreadyActive)));
}

#[test]
fn startup_refuses_teaching_mode_without_explicit_recovery() {
    let (port, mut piper) = bench();
    port.firmware().status.ctrl_mode = 2;
    port.firmware().status.teach_status = 2;
    port.run(Duration::from_millis(10));
    assert!(matches!(
        piper.enable(),
        Err(PiperError::StartupMode { ctrl_mode: 2, .. })
    ));
    assert!(matches!(
        piper.recover(&recovery(), false),
        Err(PiperError::StartupMode { .. })
    ));
}

#[test]
fn startup_refuses_running_teaching_or_playback() {
    let (port, mut piper) = bench();
    port.firmware().status.teach_status = 1;
    port.run(Duration::from_millis(10));
    assert!(matches!(
        piper.enable(),
        Err(PiperError::TeachingNotStopped(1))
    ));
}

#[test]
fn startup_refuses_an_already_enabled_arm_and_sends_nothing() {
    let (port, mut piper) = bench();
    port.firmware().enabled = [true; 7];
    port.run(Duration::from_millis(10));
    assert!(matches!(
        piper.enable(),
        Err(PiperError::StartupEnabled { .. })
    ));
    assert!(sent(&port).is_empty());
}

#[test]
fn an_unconfirmed_enable_is_retried_then_times_out_without_a_target() {
    let (port, mut piper) = bench();
    port.firmware().enable_delay = Duration::from_secs(60);
    let error = piper.enable().expect_err("never enabled");
    assert!(
        message(&error).contains("native enable confirmation"),
        "{error}"
    );
    let frames = sent(&port);
    assert!(frames.len() > 1, "the enable request is repeated");
    assert!(
        frames.iter().all(|f| *f == wire::enable_all()),
        "no target was ever sent"
    );
}

#[test]
fn motion_during_startup_beyond_one_step_refuses() {
    let (port, mut piper) = bench();
    port.firmware().enable_delay = Duration::from_millis(100);
    port.at(Duration::from_millis(30), |f| f.joints_millideg[0] += 2_000);
    let error = piper.enable().expect_err("moved");
    assert!(
        message(&error).contains("moved beyond startup hold tolerance"),
        "{error}"
    );
}

#[test]
fn an_unacknowledged_hold_times_out_in_hold_convergence() {
    let (port, mut piper) = bench();
    port.firmware().ignore_mode = true;
    let error = piper.enable().expect_err("hold never confirmed");
    assert!(message(&error).contains("hold convergence"), "{error}");
}

#[test]
fn losing_enable_after_the_hold_request_refuses() {
    let (port, mut piper) = bench();
    port.firmware().ignore_mode = true;
    port.at(Duration::from_millis(80), |f| f.enabled[4] = false);
    let error = piper.enable().expect_err("lost enable");
    assert!(
        message(&error).contains("lost enable feedback during startup"),
        "{error}"
    );
}

#[test]
fn teaching_resuming_during_startup_refuses() {
    let (port, mut piper) = bench();
    port.firmware().enable_delay = Duration::from_millis(100);
    port.at(Duration::from_millis(30), |f| f.status.teach_status = 1);
    let error = piper.enable().expect_err("teaching");
    assert!(
        message(&error).contains("teaching/playback resumed"),
        "{error}"
    );
}

#[test]
fn an_unexpected_control_mode_during_startup_refuses() {
    let (port, mut piper) = bench();
    port.firmware().enable_delay = Duration::from_millis(100);
    port.at(Duration::from_millis(30), |f| f.status.ctrl_mode = 3);
    let error = piper.enable().expect_err("mode");
    assert!(
        message(&error).contains("unexpected Piper control mode"),
        "{error}"
    );
}

// --- standby preparation (guarded.py:538-556, 781-823) ---

#[test]
fn standby_preparation_is_refused_during_active_control() {
    let (_port, mut piper) = active();
    assert!(
        message(&piper.prepare_standby().expect_err("active")).contains("during active control")
    );
}

#[test]
fn standby_preparation_requires_teaching_to_report_stopped() {
    let (port, mut piper) = bench();
    port.firmware().status.ctrl_mode = 2;
    port.firmware().status.teach_status = 0;
    port.run(Duration::from_millis(10));
    assert!(
        message(&piper.prepare_standby().expect_err("teaching"))
            .contains("explicitly report stopped")
    );
    port.firmware().status.teach_status = 1;
    port.run(Duration::from_millis(10));
    assert!(
        message(&piper.prepare_standby().expect_err("running"))
            .contains("requires stopped teaching")
    );
}

#[test]
fn standby_preparation_refuses_an_enabled_arm() {
    let (port, mut piper) = bench();
    port.firmware().enabled = [true; 7];
    port.run(Duration::from_millis(10));
    assert!(matches!(
        piper.prepare_standby(),
        Err(PiperError::StartupEnabled { .. })
    ));
}

#[test]
fn standby_preparation_from_stopped_teaching_moves_to_move_j_standby_without_enabling() {
    let (port, mut piper) = bench();
    port.firmware().status.ctrl_mode = 2;
    port.firmware().status.teach_status = 2;
    port.run(Duration::from_millis(10));
    piper.prepare_standby().expect("prepared");
    assert_eq!(
        sent(&port),
        vec![wire::motion_ctrl_2(wire::CtrlMode::Standby, 5)]
    );
    assert!(port.firmware().enabled.iter().all(|e| !e));
}

#[test]
fn a_standby_transition_that_never_confirms_times_out() {
    let (port, mut piper) = bench();
    port.firmware().status.ctrl_mode = 2;
    port.firmware().status.teach_status = 2;
    port.firmware().ignore_mode = true;
    port.run(Duration::from_millis(10));
    assert!(
        message(&piper.prepare_standby().expect_err("timeout"))
            .contains("standby transition timed out")
    );
}

#[test]
fn motors_enabling_during_the_standby_transition_refuse() {
    let (port, mut piper) = bench();
    port.firmware().status.ctrl_mode = 2;
    port.firmware().status.teach_status = 2;
    port.firmware().ignore_mode = true;
    port.at(Duration::from_millis(30), |f| f.enabled = [true; 7]);
    port.run(Duration::from_millis(10));
    assert!(
        message(&piper.prepare_standby().expect_err("enabled")).contains("enabled unexpectedly")
    );
}

#[test]
fn motion_during_the_standby_transition_refuses() {
    let (port, mut piper) = bench();
    port.firmware().status.ctrl_mode = 2;
    port.firmware().status.teach_status = 2;
    port.firmware().ignore_mode = true;
    port.at(Duration::from_millis(30), |f| f.joints_millideg[0] += 2_000);
    port.run(Duration::from_millis(10));
    assert!(message(&piper.prepare_standby().expect_err("moved")).contains("moved during standby"));
}

// --- recovery (guarded.py:558-770) ---

/// Joint 2 rests 110 millidegrees below its bound, beyond its endpoint tolerance (100), as the bench's disabled feedback has.
fn excursion() -> (SimPort, GuardedPiper<SimPort, SimClock>) {
    let (port, piper) = bench();
    port.firmware().joints_millideg[1] = -110;
    port.run(Duration::from_millis(10));
    (port, piper)
}

#[test]
fn ordinary_startup_refuses_an_excursion_that_recovery_corrects() {
    let (_port, mut piper) = excursion();
    assert!(matches!(
        piper.enable(),
        Err(PiperError::OutsideEnvelope(_))
    ));
}

#[test]
fn recovery_moves_only_the_excursion_onto_its_bound_then_hands_over() {
    let (port, mut piper) = excursion();
    piper.recover(&recovery(), false).expect("recovered");
    let frames = sent(&port);
    assert_eq!(
        frames[0],
        wire::motion_ctrl_2(wire::CtrlMode::Standby, 3),
        "MOVE-J standby first, at recovery speed"
    );
    assert_eq!(frames[1], wire::enable_all());
    let target = frames
        .iter()
        .position(|f| *f == wire::motion_ctrl_2(wire::CtrlMode::Can, 3))
        .expect("a recovery target");
    assert_eq!(
        &frames[target + 1..target + 4],
        &wire::joint_ctrl([0, 0, -30_000, 0, 20_000, 0]),
        "joint 2 onto 0, every legal joint kept"
    );
    assert_eq!(port.firmware().joints_millideg[1], 0);
    let before = sent(&port).len();
    piper.enable().expect("handed over");
    let after = sent(&port);
    assert_eq!(
        after[before],
        wire::motion_ctrl_2(wire::CtrlMode::Can, 5),
        "reissued at session speed"
    );
}

#[test]
fn stopped_teaching_recovery_needs_the_zero_pose_confirmation() {
    let (port, mut piper) = excursion();
    port.firmware().status.ctrl_mode = 2;
    port.firmware().status.teach_status = 2;
    port.run(Duration::from_millis(10));
    assert!(matches!(
        piper.recover(&recovery(), false),
        Err(PiperError::StartupMode { .. })
    ));
    piper.recover(&recovery(), true).expect("confirmed");
}

#[test]
fn a_recovery_reference_moving_during_standby_refuses() {
    let (port, mut piper) = excursion();
    port.at(Duration::from_millis(1), |f| f.joints_millideg[0] += 200);
    let error = piper.recover(&recovery(), false).expect_err("moved");
    assert!(
        message(&error).contains("reference moved during standby"),
        "{error}"
    );
}

#[test]
fn motion_before_the_recovery_target_refuses() {
    let (port, mut piper) = excursion();
    port.firmware().enable_delay = Duration::from_millis(100);
    port.at(Duration::from_millis(40), |f| f.joints_millideg[0] += 200);
    let error = piper.recover(&recovery(), false).expect_err("moved");
    assert!(
        message(&error).contains("moved before recovery target dispatch"),
        "{error}"
    );
}

#[test]
fn leaving_the_recovery_corridor_refuses() {
    let (port, mut piper) = excursion();
    port.firmware().joint_rate = 0;
    port.at(Duration::from_millis(80), |f| f.joints_millideg[0] += 2_000);
    assert!(matches!(
        piper.recover(&recovery(), false),
        Err(PiperError::RecoveryCorridor(_))
    ));
}

#[test]
fn losing_move_j_during_recovery_refuses() {
    let (port, mut piper) = excursion();
    port.firmware().joint_rate = 0;
    port.at(Duration::from_millis(80), |f| f.status.mode_feed = 0);
    let error = piper.recover(&recovery(), false).expect_err("mode");
    assert!(message(&error).contains("lost confirmed MOVE-J"), "{error}");
}

#[test]
fn recovery_enable_requires_the_prepared_standby() {
    let (port, mut piper) = excursion();
    port.firmware().enable_delay = Duration::from_millis(100);
    port.at(Duration::from_millis(40), |f| f.status.mode_feed = 0);
    let error = piper.recover(&recovery(), false).expect_err("standby");
    assert!(
        message(&error).contains("requires prepared MOVE-J standby"),
        "{error}"
    );
}

#[test]
fn a_recovery_that_never_settles_times_out() {
    let (port, mut piper) = excursion();
    port.firmware().joint_rate = 0;
    let error = piper
        .recover(&recovery(), false)
        .expect_err("never settles");
    assert!(message(&error).contains("hold convergence"), "{error}");
    assert!(!piper.is_active());
}

// --- commands (guarded.py:836-872) ---

#[test]
fn a_command_requires_active_control() {
    let (_port, mut piper) = bench();
    assert!(matches!(
        piper.command(&[0.0, 0.5, -0.5, 0.0, 0.3, 0.0, 0.005]),
        Err(PiperError::NotActive)
    ));
}

#[test]
fn a_target_outside_the_envelope_refuses() {
    let (_port, mut piper) = active();
    let mut target = as_target(piper.held_state().expect("held"));
    target[6] = 0.05;
    assert!(matches!(
        piper.command(&target),
        Err(PiperError::OutsideEnvelope(_))
    ));
}

#[test]
fn a_target_beyond_one_step_refuses() {
    let (_port, mut piper) = active();
    let mut target = as_target(piper.held_state().expect("held"));
    target[0] += 0.03;
    assert!(matches!(
        piper.command(&target),
        Err(PiperError::StepExceeded)
    ));
}

#[test]
fn a_target_one_step_away_only_after_quantisation_refuses() {
    let (_port, mut piper) = active();
    let measured = as_target(piper.held_state().expect("held"));
    let mut refused = false;
    for k in 1..2000 {
        let mut target = measured;
        target[6] += 0.0008 - f64::from(k) * 1e-10;
        piper.wait(Duration::from_millis(100)).expect("idle");
        match piper.command(&target) {
            Err(PiperError::QuantizedStepExceeded) => {
                refused = true;
                break;
            }
            Err(PiperError::StepExceeded) => {}
            Ok(_) => break,
            Err(other) => panic!("{other}"),
        }
    }
    assert!(
        refused,
        "a proposal inside the step whose wire value is outside it is refused"
    );
}

#[test]
fn a_second_command_within_one_period_refuses_unless_it_repeats_the_measured_pose() {
    let (_port, mut piper) = active();
    let measured = piper.held_state().expect("held");
    let mut target = as_target(measured);
    target[0] += 0.01;
    piper.command(&target).expect("first");
    piper.wait(Duration::from_millis(20)).expect("idle");
    target[0] += 0.001;
    assert!(matches!(piper.command(&target), Err(PiperError::Cadence)));
    let held = piper.held_state().expect("held");
    piper
        .command(&as_target(held))
        .expect("repeating the measured pose is exempt");
    piper.wait(Duration::from_millis(100)).expect("idle");
    piper.command(&target).expect("one period later");
}

#[test]
fn a_command_writes_move_j_joints_and_gripper_aperture() {
    let (port, mut piper) = active();
    let mut target = as_target(piper.held_state().expect("held"));
    target[0] = 0.01;
    target[6] = 0.0055;
    let before = sent(&port).len();
    piper.command(&target).expect("sent");
    let frames = &sent(&port)[before..];
    assert_eq!(frames[0], wire::motion_ctrl_2(wire::CtrlMode::Can, 5));
    assert_eq!(
        &frames[1..4],
        &wire::joint_ctrl([573, 30_000, -30_000, 0, 20_000, 0])
    );
    assert_eq!(
        frames[4],
        wire::gripper_ctrl(11_000, 1000, wire::GripperCode::Enable)
    );
}

// --- disable (guarded.py:874-904) ---

#[test]
fn disable_requests_gripper_and_arm_disable_and_confirms_both() {
    let (port, mut piper) = active();
    let before = sent(&port).len();
    piper.disable().expect("disabled");
    let frames = &sent(&port)[before..];
    assert_eq!(
        frames[0],
        wire::gripper_ctrl(0, 1000, wire::GripperCode::Disable)
    );
    assert_eq!(frames[1], wire::disable_all());
    assert!(port.firmware().enabled.iter().all(|e| !e));
    assert!(!piper.is_active());
}

#[test]
fn disable_attempts_both_requests_and_reports_every_failure() {
    let (port, mut piper) = active();
    port.firmware().refuse_sends = true;
    let Err(PiperError::DisableRequestsFailed(failures)) = piper.disable() else {
        panic!()
    };
    assert_eq!(failures.len(), 2);
    assert!(
        !piper.is_active(),
        "commands are refused whatever the disable did"
    );
}

#[test]
fn an_unconfirmed_disable_is_reported_never_claimed() {
    let (port, mut piper) = active();
    port.firmware().ignore_disable = true;
    assert!(matches!(
        piper.disable(),
        Err(PiperError::DisableUnconfirmed)
    ));
}

#[test]
fn disable_with_stale_feedback_refuses_rather_than_claiming_success() {
    let (port, mut piper) = active();
    port.firmware().silent.push(wire::MOTOR_FEEDBACK[0]);
    piper.wait(Duration::from_millis(150)).expect("idle");
    assert!(matches!(
        piper.disable(),
        Err(PiperError::StaleFeedback(0x261))
    ));
}

// --- refute pass findings, and the checks its mutants survived ---

#[test]
fn frames_queued_before_the_control_opened_are_never_read_as_fresh() {
    // The controller broadcasts "disabled, standby", then goes silent; minutes later it is in
    // teaching mode with every driver enabled, and only then is the control opened.
    let (port, clock) = sim::controller();
    port.run(Duration::from_millis(20));
    port.firmware().silent.extend(wire::REQUIRED);
    port.run(Duration::from_secs(5));
    port.firmware().status.ctrl_mode = 2;
    port.firmware().enabled = [true; 7];
    let mut piper = GuardedPiper::new(port.clone(), clock, limits()).expect("open");
    assert!(matches!(piper.state(), Err(PiperError::MissingFeedback(_))));
    assert!(matches!(
        piper.enable(),
        Err(PiperError::MissingFeedback(_))
    ));
    assert!(sent(&port).is_empty(), "nothing is sent on the backlog");
}

#[test]
fn skew_counts_the_whole_interval_a_drain_covers() {
    let (port, mut piper) = bench();
    piper.state().expect("fresh");
    // One drain after 60 ms: its frames arrived anywhere in those 60 ms, wider than 0.04 s.
    port.run(Duration::from_millis(60));
    assert!(matches!(piper.state(), Err(PiperError::FeedbackSkew)));
    piper.wait(Duration::from_millis(20)).expect("idle");
    piper
        .state()
        .expect("polled every 10 ms the span is narrow again");
}

#[test]
fn a_stall_report_is_motor_protection() {
    let (port, mut piper) = bench();
    port.firmware().motor_faults[0] = 0x80;
    port.run(Duration::from_millis(10));
    assert!(matches!(piper.enable(), Err(PiperError::MotorProtection)));
}

#[test]
fn the_hold_waits_for_every_frame_to_arrive_after_the_enable_request() {
    let (port, mut piper) = bench();
    // The status frame stops at the request: the others report enabled, but no hold may be
    // sent on a status read before it.
    port.at(Duration::ZERO, |f| f.silent.push(wire::STATUS));
    assert!(matches!(
        piper.enable(),
        Err(PiperError::StaleFeedback(0x2A1))
    ));
    assert!(
        sent(&port).iter().all(|f| *f == wire::enable_all()),
        "no hold was sent"
    );
}

#[test]
fn the_hold_is_the_pose_measured_when_it_is_sent() {
    let (port, mut piper) = bench();
    port.firmware().enable_delay = Duration::from_millis(60);
    port.at(Duration::from_millis(10), |f| f.joints_millideg[0] += 500);
    piper.enable().expect("enabled");
    let frames = sent(&port);
    let hold = frames
        .iter()
        .position(|f| f.id == wire::MOTION_CTRL_2)
        .expect("hold");
    assert_eq!(
        frames[hold + 1],
        wire::joint_ctrl([500, 30_000, -30_000, 0, 20_000, 0])[0]
    );
}

#[test]
fn a_recovery_jump_larger_than_one_step_inside_the_corridor_refuses() {
    let (port, mut piper) = excursion();
    port.firmware().joint_rate = 0;
    // Each pose stays within one step of the segment; the jump between them is 1.7 steps.
    port.at(Duration::from_millis(70), |f| f.joints_millideg[0] = -1_300);
    port.at(Duration::from_millis(120), |f| f.joints_millideg[0] = 1_300);
    assert!(matches!(
        piper.recover(&recovery(), false),
        Err(PiperError::RecoveryCorridor(_))
    ));
}

#[test]
fn the_standby_transition_waits_for_status_after_its_request() {
    let (port, mut piper) = excursion();
    // Already in MOVE-J standby, so only the after-the-request rule can hold it back.
    port.firmware().status.mode_feed = 1;
    port.run(Duration::from_millis(10));
    port.at(Duration::ZERO, |f| f.silent.push(wire::STATUS));
    assert!(matches!(
        piper.recover(&recovery(), false),
        Err(PiperError::StaleFeedback(0x2A1))
    ));
    assert!(
        !sent(&port).contains(&wire::enable_all()),
        "no enable on a status from before"
    );
}

#[test]
fn recovery_holds_its_endpoint_for_a_whole_period_before_handing_over() {
    let (port, mut piper) = excursion();
    piper.recover(&recovery(), false).expect("recovered");
    let target = wire::motion_ctrl_2(wire::CtrlMode::Can, 3);
    let dispatches = sent(&port).iter().filter(|f| **f == target).count();
    assert!(
        dispatches >= 2,
        "the target is refreshed while settling, got {dispatches}"
    );
}

// --- the wire grid at a bound (sx#7612, the class of sx#7493) ---

/// The joint-1 integers in the last joint target sent.
fn last_joint_1(port: &SimPort) -> i32 {
    let frame = sent(port)
        .into_iter()
        .rev()
        .find(|f| f.id == wire::JOINT_CTRL[0])
        .expect("a joint target");
    i32::from_be_bytes(frame.data[..4].try_into().expect("four bytes"))
}

/// 2.6179 rad is 149994.6 mdeg: nearest rounding gives 149995, past the bound.
const UPPER_1: i32 = 149_994;

/// Feedback one wire unit past joint 1's upper bound is normalized onto the bound; holding that
/// pose (at startup, then as a command) is sent one unit inside it, never refused or sent past.
#[test]
fn a_hold_at_a_normalized_off_grid_bound_is_sent_inside() {
    let (port, clock) = sim::controller();
    port.firmware().joints_millideg[0] = UPPER_1 + 2;
    let mut piper = GuardedPiper::new(port.clone(), clock, limits()).expect("open");
    port.run(Duration::from_millis(20));
    piper.enable().expect("enabled");
    assert_eq!(last_joint_1(&port), UPPER_1, "the startup hold");
    piper.wait(Duration::from_millis(200)).expect("idle");
    let measured = piper.held_state().expect("held");
    piper
        .command(&as_target(measured))
        .expect("a hold at the bound");
    assert_eq!(last_joint_1(&port), UPPER_1, "the commanded hold");
}

/// A step the arm's common scaling lands within half a wire unit of joint 1's bound (inside
/// it, as admission leaves it) is sent one unit inside, not refused.
#[test]
fn a_step_within_half_a_unit_of_a_bound_is_sent_inside() {
    let (port, clock) = sim::controller();
    port.firmware().joints_millideg[0] = UPPER_1 - 10;
    let mut piper = GuardedPiper::new(port.clone(), clock, limits()).expect("open");
    port.run(Duration::from_millis(20));
    piper.enable().expect("enabled");
    piper.wait(Duration::from_millis(200)).expect("idle");
    let mut target = as_target(piper.held_state().expect("held"));
    // 149994.57 mdeg: inside the bound, and nearest rounding gives 149995, past it.
    target[0] = 2.6179 - 0.05 / wire::MILLIDEG_PER_RAD;
    piper
        .command(&target)
        .expect("inside the bound, so admitted");
    assert_eq!(last_joint_1(&port), UPPER_1);
}

/// Every example bound: a joint exactly at it goes on the wire at or inside it.
#[test]
fn every_example_bound_is_held_on_the_wire_inside() {
    let limits = limits();
    for i in 0..6 {
        for (bound, narrowed) in [
            (limits.lower[i], narrow_inside_lower(limits.lower[i])),
            (limits.upper[i], narrow_inside_upper(limits.upper[i])),
        ] {
            let mut joints = [0.0f32; 6];
            joints[i] = narrowed;
            let sent = limits.wire_joints(&joints).expect("finite")[i];
            let radians = wire::millideg_to_rad(sent);
            assert!(
                limits.lower[i] <= radians && radians <= limits.upper[i],
                "joint{}: {bound} sent as {sent}",
                i + 1
            );
        }
    }
}

/// Only a joint inside its bound and rounding past it moves: a joint already on the grid keeps
/// its integer, and a joint outside its bound is left as rounded for the recheck to refuse.
#[test]
#[allow(clippy::cast_possible_truncation)] // joints are f32 on this path
fn wire_joints_moves_only_what_rounds_past_a_bound() {
    let limits = limits();
    let on_grid = [
        wire::millideg_to_rad(UPPER_1) as f32,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
    ];
    assert_eq!(limits.wire_joints(&on_grid).expect("inside")[0], UPPER_1);
    let mut near = [0.0f32; 6];
    near[0] = wire::millideg_to_rad(1_000) as f32;
    assert_eq!(limits.wire_joints(&near).expect("inside")[0], 1_000);
    let outside = [2.6181f32, 0.0, 0.0, 0.0, 0.0, 0.0];
    let rounded = wire::rad_to_millideg(f64::from(outside[0])).expect("finite");
    assert_eq!(limits.wire_joints(&outside).expect("rounded")[0], rounded);
}

/// A bench box narrower than one 0.001-degree unit holds no integer: refused, never sent past.
#[test]
fn a_box_holding_no_wire_integer_refuses() {
    let mut narrow = limits();
    narrow.lower[0] = 1.000_004;
    narrow.upper[0] = 1.000_010;
    let joints = [1.000_007f32, 0.0, 0.0, 0.0, 0.0, 0.0];
    assert!(matches!(
        narrow.wire_joints(&joints),
        Err(PiperError::Unrepresentable)
    ));
}

#[test]
fn a_delayed_intent_cannot_dispatch_an_expired_setup_pose() {
    let (port, mut arm) = bench();
    let delayed = port.clone();
    arm.try_observe_setup(move |event| {
        assert_eq!(event.phase, DispatchPhase::Requested);
        delayed.run(Duration::from_millis(200));
        Ok(())
    });
    assert!(matches!(
        arm.enable(),
        Err(PiperError::SetupEvidence {
            phase: DispatchPhase::Requested,
            ..
        })
    ));
    assert!(sent(&port).iter().all(|frame| *frame == wire::enable_all()));
    let _ = arm.disable();
}

fn cancel_after(port: &SimPort, piper: &mut GuardedPiper<SimPort, SimClock>, ms: u64) {
    let flag = Arc::new(AtomicBool::new(false));
    piper.set_cancellation(Arc::clone(&flag));
    port.at(Duration::from_millis(ms), move |_| {
        flag.store(true, Ordering::Release);
    });
}

#[test]
fn cancellation_in_standby_refuses_before_enable() {
    let (port, mut piper) = bench();
    port.firmware().status.ctrl_mode = 2;
    port.firmware().status.teach_status = 2;
    port.firmware().ignore_mode = true;
    port.run(Duration::from_millis(10));
    cancel_after(&port, &mut piper, 20);
    assert!(matches!(
        piper.prepare_standby(),
        Err(PiperError::Cancelled)
    ));
    assert!(!piper.enable_attempted());
    assert_eq!(
        sent(&port),
        [wire::motion_ctrl_2(wire::CtrlMode::Standby, 5)]
    );
}

#[test]
fn cancellation_stops_enable_retries_but_cannot_confirm_a_pending_transition() {
    let (port, mut piper) = bench();
    port.firmware().enable_delay = Duration::from_millis(200);
    cancel_after(&port, &mut piper, 50);
    assert!(matches!(piper.enable(), Err(PiperError::Cancelled)));
    assert!(piper.enable_attempted());
    assert_eq!(sent(&port), [wire::enable_all()]);
    assert!(matches!(
        piper.disable(),
        Err(PiperError::DisableUnconfirmed)
    ));
    assert!(piper.enable_attempted());
    assert_eq!(sent(&port).last(), Some(&wire::disable_all()));
    // Fresh disabled feedback, a new authorization and even a full timeout
    // cannot acknowledge the earlier request.
    port.run(Duration::from_secs(3));
    piper.set_cancellation(Arc::new(AtomicBool::new(false)));
    assert!(matches!(
        piper.disable(),
        Err(PiperError::DisableUnconfirmed)
    ));
    assert!(matches!(
        piper.enable(),
        Err(PiperError::DisableUnconfirmed)
    ));
    assert!(matches!(
        piper.prepare_standby(),
        Err(PiperError::DisableUnconfirmed)
    ));
    assert!(matches!(
        piper.recover(&recovery(), false),
        Err(PiperError::DisableUnconfirmed)
    ));
    assert_eq!(
        sent(&port)
            .iter()
            .filter(|&&f| f == wire::enable_all())
            .count(),
        1
    );
}

#[test]
fn cancellation_after_enable_acknowledgement_allows_disable_confirmation() {
    let (port, mut piper) = bench();
    let cancelled = Arc::new(AtomicBool::new(false));
    piper.set_cancellation(cancelled.clone());
    // A setup target is attempted only once all seven enabled bits arrived.
    piper.observe_setup(move |_| cancelled.store(true, Ordering::Release));
    assert!(matches!(piper.enable(), Err(PiperError::Cancelled)));
    assert!(piper.enable_attempted());
    assert_eq!(sent(&port), [wire::enable_all()]);
    piper.disable().unwrap();
    assert!(!piper.enable_attempted());
    assert_eq!(sent(&port).last(), Some(&wire::disable_all()));
}

#[test]
fn cancellation_during_recovery_blocks_target_refresh() {
    let (port, mut piper) = excursion();
    cancel_after(&port, &mut piper, 80);
    assert!(matches!(
        piper.recover(&recovery(), false),
        Err(PiperError::Cancelled)
    ));
    assert_eq!(
        sent(&port)
            .iter()
            .filter(|f| f.id == wire::JOINT_CTRL[0])
            .count(),
        1
    );
    piper.disable().unwrap();
    assert_eq!(port.firmware().enabled, [false; 7]);
}

#[test]
fn cancellation_during_a_command_inhibits_the_remaining_frames() {
    struct Interrupt(SimPort, Arc<AtomicBool>);
    impl CanPort for Interrupt {
        fn send(&mut self, frame: &CanFrame) -> std::io::Result<()> {
            self.0.send(frame)?;
            if frame.id == wire::JOINT_CTRL[0] {
                self.1.store(true, Ordering::Release);
            }
            Ok(())
        }
        fn receive(&mut self) -> std::io::Result<Option<CanFrame>> {
            self.0.receive()
        }
        fn sleep(&mut self, duration: Duration) {
            self.0.sleep(duration);
        }
    }
    let (port, clock) = sim::controller();
    let flag = Arc::new(AtomicBool::new(false));
    let mut piper =
        GuardedPiper::new(Interrupt(port.clone(), Arc::clone(&flag)), clock, limits()).unwrap();
    port.run(Duration::from_millis(20));
    piper.enable().unwrap();
    let target = as_target(piper.held_state().unwrap());
    let before = sent(&port).len();
    flag.store(false, Ordering::Release);
    piper.set_cancellation(flag);
    assert!(matches!(piper.command(&target), Err(PiperError::Cancelled)));
    assert_eq!(
        sent(&port)[before..]
            .iter()
            .map(|frame| frame.id)
            .collect::<Vec<_>>(),
        [wire::MOTION_CTRL_2, wire::JOINT_CTRL[0]]
    );
    piper.disable().unwrap();
    assert_eq!(port.firmware().enabled, [false; 7]);
}

fn gripper_bench(
    mut cfg: sx_piper_can::PiperLimits,
    um: i32,
    offset: f64,
) -> (SimPort, GuardedPiper<SimPort, SimClock>) {
    let (port, clock) = sim::controller();
    port.firmware().gripper_um = um;
    cfg.gripper_aperture_feedback_offset_m = offset;
    let piper = GuardedPiper::new(port.clone(), clock, cfg).expect("open");
    port.run(Duration::from_millis(20));
    (port, piper)
}

#[test]
fn fully_open_command_accepts_the_limit_but_no_more() {
    let (port, mut piper) = gripper_bench(limits(), 70_000, 0.0);
    piper.enable().expect("fully open startup");
    piper.wait(Duration::from_millis(200)).expect("idle");
    let mut target = as_target(piper.held_state().expect("held"));
    let before = sent(&port).len();
    target[6] = 0.035_f64.next_up();
    assert!(matches!(
        piper.command(&target),
        Err(PiperError::OutsideEnvelope(_))
    ));
    assert_eq!(sent(&port).len(), before);
    target[6] = 0.035;
    let proposal = piper.command(&target).expect("exact endpoint");
    assert!(f64::from(proposal[6]) <= target[6]);
    assert_eq!(
        sent(&port)[before + 4],
        wire::gripper_ctrl(70_000, 1000, wire::GripperCode::Enable)
    );
}

#[test]
fn calibrated_gripper_holds_and_commands_round_inside_both_bounds() {
    for (um, offset, endpoint) in [
        (69_999, 0.65e-6, 0.069_999_7 / 2.0),
        (10_001, -0.65e-6, 0.010_000_3 / 2.0),
    ] {
        let mut cfg = limits();
        if offset > 0.0 {
            cfg.upper[6] = endpoint;
        } else {
            cfg.lower[6] = endpoint;
        }
        let (port, mut piper) = gripper_bench(cfg, um, offset);
        piper.enable().expect("calibrated hold");
        piper.wait(Duration::from_millis(200)).expect("idle");
        let mut target = as_target(piper.held_state().expect("held"));
        target[6] = endpoint;
        piper.command(&target).expect("calibrated endpoint");
        let frames: Vec<_> = sent(&port)
            .into_iter()
            .filter(|f| f.id == wire::GRIPPER_CTRL)
            .collect();
        assert_eq!(
            frames,
            vec![wire::gripper_ctrl(um, 1000, wire::GripperCode::Enable); 2]
        );
    }
}

#[test]
fn no_aperture_integer_refuses_before_enable() {
    let mut cfg = limits();
    cfg.lower[6] = 0.069_999_2 / 2.0;
    cfg.upper[6] = 0.069_999_8 / 2.0;
    let (port, mut piper) = gripper_bench(cfg, 69_999, 0.5e-6);
    assert!(matches!(piper.enable(), Err(PiperError::Unrepresentable)));
    assert!(sent(&port).is_empty());
}

#[test]
fn recovery_can_hold_a_fully_open_gripper() {
    let (port, mut piper) = gripper_bench(limits(), 70_000, 0.0);
    piper.recover(&recovery(), false).expect("recovered");
    assert!(sent(&port).contains(&wire::gripper_ctrl(70_000, 1000, wire::GripperCode::Enable)));
}

#[test]
fn exact_lower_aperture_survives_startup_and_command_feedback() {
    for (lower_um, initial_um) in [(69_999, 69_999), (69_984, 70_000)] {
        let mut cfg = limits();
        let lower = f64::from(lower_um) / 2_000_000.0;
        cfg.lower[6] = lower;
        let (port, mut piper) = gripper_bench(cfg, initial_um, 0.0);
        piper.enable().expect("exact startup");
        piper.wait(Duration::from_millis(200)).expect("idle");
        let mut target = as_target(piper.held_state().expect("held"));
        target[6] = lower;
        piper.command(&target).expect("exact lower bound");
        assert_eq!(
            sent(&port).last(),
            Some(&wire::gripper_ctrl(
                lower_um,
                1000,
                wire::GripperCode::Enable
            ))
        );
        piper.wait(Duration::from_millis(200)).expect("settled");
        piper.held_state().expect("accept the command's feedback");
    }
}
