//! Planned velocity and feed-forward torque in the static upper body's MIT frames, on the
//! simulated bus: off by default, mapped through each axis' sign and reduction, bounded per
//! axis, clamped to the motor's `VMAX` and `TMAX`, refused when not finite.
//!
//! The MIT encoder itself is held byte for byte to Damiao's `DM_CAN.py`, nonzero velocity and
//! torque included, by `transcripts.rs` (`control_mit_frames_are_the_vendors`); here each frame
//! is packed with that same encoder from what the chain should have sent.

use serde_json::Value;
use sx_damiao_can::chain::{DamiaoChain, DamiaoChainError, MAX_COAST};
use sx_damiao_can::dm_can::float_to_uint;
use sx_damiao_can::sim::Sim;
use sx_damiao_can::static_upper_body::STATIC_UPPER_BODY;
use sx_embodiment_drivers::can::CanFrame;
use sx_embodiment_drivers::{ActuatorChain, InstanceDrive};
use sx_embodiment_drivers::{Feedforward, FeedforwardLimit};

fn drive() -> InstanceDrive {
    let drives: Value = serde_json::from_str(include_str!("fixtures/drives.json")).expect("drives");
    let nominal = &drives["sentient-static-upper-body"]["nominal"];
    InstanceDrive::parse(
        &nominal.to_string(),
        nominal["instance"].as_str().expect("an instance"),
    )
    .expect("a drive")
}

fn index_of(joint: &str) -> usize {
    STATIC_UPPER_BODY
        .joints
        .iter()
        .position(|gains| gains.joint == joint)
        .expect("a joint of the body")
}

fn opened() -> (Sim, DamiaoChain<Sim>, Vec<f64>) {
    let axes = STATIC_UPPER_BODY.axes(&drive()).expect("axes");
    let bus = Sim::for_axes(&axes);
    let chain = DamiaoChain::open(bus.clone(), axes).expect("opens");
    let rest = chain.last_observed().expect("rest").to_vec();
    (bus, chain, rest)
}

/// The last MIT frame each axis was sent (an MIT frame is any frame to the motor's id that is
/// not one of the `FF..` mode frames).
fn last_mit(bus: &Sim, id: u16) -> [u8; 8] {
    bus.state()
        .frames
        .iter()
        .rev()
        .find(|frame: &&CanFrame| frame.id == u32::from(id) && frame.data[..7] != [0xFF; 7])
        .expect("an MIT frame")
        .data
}

fn mit_bytes(kp: f64, kd: f64, q: f64, dq: f64, tau: f64, limits: [f64; 3]) -> [u8; 8] {
    let [q_max, dq_max, tau_max] = limits;
    let kp = float_to_uint(kp, 0.0, 500.0, 12).expect("kp");
    let kd = float_to_uint(kd, 0.0, 5.0, 12).expect("kd");
    let q = float_to_uint(q, -q_max, q_max, 16).expect("q");
    let dq = float_to_uint(dq, -dq_max, dq_max, 12).expect("dq");
    let tau = float_to_uint(tau, -tau_max, tau_max, 12).expect("tau");
    let low = |value: u16| value.to_le_bytes()[0];
    [
        low(q >> 8),
        low(q),
        low(dq >> 4),
        low(((dq & 0xf) << 4) | ((kp >> 8) & 0xf)),
        low(kp),
        low(kd >> 4),
        low(((kd & 0xf) << 4) | ((tau >> 8) & 0xf)),
        low(tau),
    ]
}

#[test]
fn feedforward_is_off_until_bounded() {
    let (bus, mut chain, rest) = opened();
    chain.command(&rest).expect("plain");
    let ids: Vec<u16> = chain.axes().iter().map(|a| a.binding.bus_id).collect();
    let plain: Vec<[u8; 8]> = ids.iter().map(|id| last_mit(&bus, *id)).collect();
    // A zero velocity alternates between the two codes either side of zero (error diffusion,
    // `tests/mit_encoding.rs`), so the frame compared is the one two commands later.
    chain.command(&rest).expect("plain again");
    let wanted = vec![
        Feedforward {
            velocity: 0.3,
            torque: 4.0,
            gravity: 0.0,
        };
        rest.len()
    ];
    chain.command_with(&rest, &wanted).expect("with");
    let with: Vec<[u8; 8]> = ids.iter().map(|id| last_mit(&bus, *id)).collect();
    assert_eq!(
        plain, with,
        "an axis with no bound sends zero velocity and torque"
    );
    assert!(
        chain
            .applied_feedforward()
            .iter()
            .all(|ff| *ff == Feedforward::default())
    );
}

#[test]
fn feedforward_maps_through_sign_and_clamps_to_the_bound_and_tmax() {
    let (bus, mut chain, rest) = opened();
    let wrist = index_of("left_wrist_roll_joint"); // sign -1, DM4310 (TMAX 10)
    let elbow = index_of("left_elbow_pitch_joint"); // sign +1, DM4340
    let mut limits = vec![FeedforwardLimit::default(); rest.len()];
    limits[wrist] = FeedforwardLimit {
        velocity: Some(0.5),
        torque: Some(100.0),
    };
    limits[elbow] = FeedforwardLimit {
        velocity: Some(0.5),
        torque: Some(3.0),
    };
    chain.set_feedforward_limits(&limits).expect("bounds");
    let mut wanted = vec![Feedforward::default(); rest.len()];
    wanted[wrist] = Feedforward {
        velocity: 0.3,
        torque: 40.0,
        gravity: 0.0,
    };
    wanted[elbow] = Feedforward {
        velocity: -0.9,
        torque: 2.5,
        gravity: 0.0,
    };
    // Mid-range targets, so the excursion bound leaves the feed-forward whole.
    let mut targets = rest.clone();
    for index in [wrist, elbow] {
        let range = chain.commandable()[index];
        targets[index] = f64::midpoint(range.lower, range.upper);
    }
    chain.command_with(&targets, &wanted).expect("command");
    let axes = STATIC_UPPER_BODY.axes(&drive()).expect("axes");
    for (index, (dq, tau)) in [(wrist, (-0.3, -10.0)), (elbow, (-0.5, 2.5))] {
        let motor = &axes[index];
        let reported = chain.limits()[index];
        let limit = [
            f64::from(reported.p_max),
            f64::from(reported.v_max),
            f64::from(reported.t_max),
        ];
        let target = motor.axis.actuator_from_joint(targets[index]);
        assert_eq!(
            last_mit(&bus, motor.axis.binding.bus_id),
            mit_bytes(motor.kp, motor.kd, target, dq, tau, limit),
            "{}",
            motor.axis.joint
        );
    }
    let applied = chain.applied_feedforward();
    // The wrist turns against its motor: +0.3 rad/s at the joint is -0.3 at the motor, and
    // 40 N·m is cut to the DM4310's 10 N·m.
    assert_eq!(
        applied[wrist],
        Feedforward {
            velocity: 0.3,
            torque: 10.0,
            gravity: 0.0,
        }
    );
    assert_eq!(
        applied[elbow],
        Feedforward {
            velocity: -0.5,
            torque: 2.5,
            gravity: 0.0,
        }
    );
}

#[test]
fn a_non_finite_feedforward_or_bound_is_refused_before_any_frame() {
    let (bus, mut chain, rest) = opened();
    let sent = bus.sent();
    let mut wanted = vec![Feedforward::default(); rest.len()];
    wanted[3].torque = f64::NAN;
    assert!(matches!(
        chain.command_with(&rest, &wanted),
        Err(DamiaoChainError::Feedforward { .. })
    ));
    assert!(matches!(
        chain.command_with(&rest, &wanted[1..]),
        Err(DamiaoChainError::FeedforwardLength { .. })
    ));
    assert_eq!(bus.sent(), sent);
    let mut limits = vec![FeedforwardLimit::default(); rest.len()];
    limits[0].torque = Some(-1.0);
    assert!(matches!(
        chain.set_feedforward_limits(&limits),
        Err(DamiaoChainError::FeedforwardLimit { .. })
    ));
}

#[test]
fn feedforward_never_pushes_a_joint_past_its_range() {
    let (bus, mut chain, rest) = opened();
    let elbow = index_of("left_elbow_pitch_joint");
    let mut limits = vec![FeedforwardLimit::default(); rest.len()];
    limits[elbow] = FeedforwardLimit {
        velocity: Some(0.5),
        torque: Some(5.0),
    };
    chain.set_feedforward_limits(&limits).expect("bounds");
    let range = chain.commandable()[elbow];
    let mut targets = rest.clone();
    let mut wanted = vec![Feedforward::default(); rest.len()];
    // At the upper edge, a push upwards has no room for the planned velocity or for torque
    // other than gravity's; gravity's torque alone may put the unloaded settling point
    // (kd v + tau) / kp up to MAX_COAST past it (what a stalled host may coast anyway).
    let axes = STATIC_UPPER_BODY.axes(&drive()).expect("axes");
    let excursion = |applied: Feedforward| {
        axes[elbow].kd.mul_add(applied.velocity, applied.torque) / axes[elbow].kp
    };
    targets[elbow] = range.upper;
    wanted[elbow] = Feedforward {
        velocity: 0.4,
        torque: 4.0,
        gravity: 0.0,
    };
    chain.command_with(&targets, &wanted).expect("command");
    assert_eq!(chain.applied_feedforward()[elbow], Feedforward::default());
    wanted[elbow].gravity = 4.0;
    chain.command_with(&targets, &wanted).expect("command");
    let applied = chain.applied_feedforward()[elbow];
    assert!(applied.velocity.abs() < 1e-12, "{applied:?}");
    assert!(
        (applied.gravity - applied.torque).abs() < 1e-9,
        "{applied:?}"
    );
    let at_edge = excursion(applied);
    assert!(at_edge > 0.0 && at_edge <= MAX_COAST + 1e-9, "{at_edge}");
    // 0.05 rad inside it, with no gravity: within those 0.05 rad.
    targets[elbow] = range.upper - 0.05;
    wanted[elbow].gravity = 0.0;
    chain.command_with(&targets, &wanted).expect("command");
    let inside = excursion(chain.applied_feedforward()[elbow]);
    assert!(inside > 0.0 && inside <= 0.05 + 1e-9, "{inside}");
    // Pushing away from the edge it is whole.
    wanted[elbow] = Feedforward {
        velocity: -0.4,
        torque: -4.0,
        gravity: 0.0,
    };
    chain.command_with(&targets, &wanted).expect("command");
    assert_eq!(chain.applied_feedforward()[elbow], wanted[elbow]);
    let _ = bus;
    // A stop clears what the record says was sent.
    let _ = chain.stop();
    assert!(
        chain
            .applied_feedforward()
            .iter()
            .all(|ff| *ff == Feedforward::default())
    );
}

#[test]
fn a_geared_axis_scales_velocity_by_its_reduction_and_torque_by_its_inverse() {
    use sx_damiao_can::b601::b601;
    let drives: Value = serde_json::from_str(include_str!("fixtures/drives.json")).expect("drives");
    let nominal = &drives["b601-dm"]["nominal"];
    let drive = InstanceDrive::parse(
        &nominal.to_string(),
        nominal["instance"].as_str().expect("instance"),
    )
    .expect("drive");
    let axes = b601(&drive).expect("axes");
    let gripper = axes
        .iter()
        .position(|axis| (axis.axis.binding.reduction - 1.0).abs() > 1e-9)
        .expect("a geared axis");
    let gain = axes[gripper]
        .axis
        .actuator_from_joint(axes[gripper].axis.zero + 1.0);
    let bus = Sim::for_axes(&axes);
    let mut chain = DamiaoChain::open(bus.clone(), axes.clone()).expect("opens");
    let mut limits = vec![FeedforwardLimit::default(); axes.len()];
    limits[gripper] = FeedforwardLimit {
        velocity: Some(1.0),
        torque: Some(100.0),
    };
    chain.set_feedforward_limits(&limits).expect("bounds");
    let mut targets = chain.last_observed().expect("rest");
    let range = chain.commandable()[gripper];
    targets[gripper] = f64::midpoint(range.lower, range.upper);
    let mut wanted = vec![Feedforward::default(); axes.len()];
    // Small enough at the joint that nothing clamps: 0.01 rad/s and 0.5 N (or N·m).
    wanted[gripper] = Feedforward {
        velocity: 0.01,
        torque: 0.5,
        gravity: 0.0,
    };
    chain.command_with(&targets, &wanted).expect("command");
    let reported = chain.limits()[gripper];
    let limit = [
        f64::from(reported.p_max),
        f64::from(reported.v_max),
        f64::from(reported.t_max),
    ];
    let motor = &axes[gripper];
    assert_eq!(
        last_mit(&bus, motor.axis.binding.bus_id),
        mit_bytes(
            motor.kp,
            motor.kd,
            motor.axis.actuator_from_joint(targets[gripper]),
            gain * 0.01,
            0.5 / gain,
            limit
        )
    );
    let applied = chain.applied_feedforward()[gripper];
    assert!((applied.velocity - 0.01).abs() < 1e-12 && (applied.torque - 0.5).abs() < 1e-12);
}

/// Each axis' position code, sent tick after tick to a target between two codes, is the one
/// that axis' own residual makes: the chain commits each motor's residual to that motor.
#[test]
fn each_motor_carries_its_own_residual_through_the_chain() {
    use sx_damiao_can::chain::motor_type;
    use sx_damiao_can::dm_can::float_to_uint_diffused;
    let (bus, mut chain, rest) = opened();
    // A different fraction of a position code on each axis, so no two residuals agree.
    let step = 25.0 / 65535.0;
    let targets: Vec<f64> = rest
        .iter()
        .enumerate()
        .map(|(i, q)| q + step * (0.1 + 0.8 * f64::from(u32::try_from(i).unwrap()) / 16.0))
        .collect();
    let axes: Vec<_> = chain.axes().to_vec();
    let mut residuals = vec![0.0; axes.len()];
    for _ in 0..6 {
        chain.command(&targets).expect("a command");
        for (i, axis) in axes.iter().enumerate() {
            let q_max = motor_type(axis.binding.model)
                .expect("Damiao")
                .limit_param()[0];
            let at_motor = axis.actuator_from_joint(targets[i]);
            let (code, carried) =
                float_to_uint_diffused(at_motor, -q_max, q_max, 16, residuals[i]).expect("q");
            residuals[i] = carried;
            let data = last_mit(&bus, axis.binding.bus_id);
            let sent = (u16::from(data[0]) << 8) | u16::from(data[1]);
            assert_eq!(sent, code, "{}", axis.joint);
        }
    }
}

#[test]
fn compliant_joint_has_zero_stiffness_real_gravity_torque_and_restores_position_gains() {
    use sx_embodiment_drivers::{CompliantCommand, Rest};
    let wrist = index_of("left_wrist_roll_joint");
    let mut axes = STATIC_UPPER_BODY.axes(&drive()).expect("axes");
    axes[wrist].axis.binding.reduction = 2.0;
    let bus = Sim::for_axes(&axes);
    let mut chain = DamiaoChain::open(bus.clone(), axes.clone()).expect("opens");
    let rest = chain.last_observed().expect("rest").to_vec();
    let motor = &axes[wrist];
    let gain = motor.axis.actuator_from_joint(motor.axis.zero + 1.0);
    let mut limits = vec![FeedforwardLimit::default(); rest.len()];
    limits[wrist].torque = Some(2.0);
    chain.set_feedforward_limits(&limits).expect("bounds");
    let ff = vec![Feedforward::default(); rest.len()];
    let mut compliant = vec![None; rest.len()];
    compliant[wrist] = Some(CompliantCommand::Torque {
        torque: 1.0,
        damping: 0.5,
    });
    chain.read_positions();
    chain
        .command_compliant(&rest, &ff, &compliant)
        .expect("gravity teaching");
    let bytes = last_mit(&bus, motor.axis.binding.bus_id);
    let kp = (u16::from(bytes[3] & 0xf) << 8) | u16::from(bytes[4]);
    let kd = (u16::from(bytes[5]) << 4) | u16::from(bytes[6] >> 4);
    let tau = (u16::from(bytes[6] & 0xf) << 8) | u16::from(bytes[7]);
    assert_eq!(kp, 0, "hand guidance must not pull toward a position");
    assert_eq!(
        kd,
        float_to_uint(0.5 / (gain * gain), 0.0, 5.0, 12).expect("damping")
    );
    let tmax = f64::from(chain.limits()[wrist].t_max);
    assert_eq!(
        tau,
        float_to_uint(1.0 / gain, -tmax, tmax, 12).expect("support torque")
    );
    assert!((chain.applied_feedforward()[wrist].gravity - 1.0).abs() < 1e-12);
    let rests = vec![Rest::Hold { gravity: 1.0 }; rest.len()];
    let stop = chain.stop_holding(&rests);
    assert!(stop.is_proven());
    assert!(!stop.held.is_empty());
    let bytes = last_mit(&bus, motor.axis.binding.bus_id);
    let kp = (u16::from(bytes[3] & 0xf) << 8) | u16::from(bytes[4]);
    assert_eq!(
        kp,
        float_to_uint(motor.kp, 0.0, 500.0, 12).expect("position stiffness")
    );
}

#[test]
fn invalid_compliant_request_never_enables_or_writes_a_frame() {
    use sx_embodiment_drivers::CompliantCommand;
    let (bus, mut chain, rest) = opened();
    let wrist = index_of("left_wrist_roll_joint");
    let mut limits = vec![FeedforwardLimit::default(); rest.len()];
    limits[wrist].torque = Some(2.0);
    chain.set_feedforward_limits(&limits).expect("bounds");
    let ff = vec![Feedforward::default(); rest.len()];
    chain.read_positions();
    let mut valid = vec![None; rest.len()];
    valid[wrist] = Some(CompliantCommand::Torque {
        torque: 1.0,
        damping: 0.5,
    });
    chain
        .validate_compliant(&rest, &ff, &valid)
        .expect("fresh bounded request is admissible");
    for (torque, damping) in [(2.1, 0.5), (1.0, 0.0), (f64::NAN, 0.5), (1.0, 6.0)] {
        let mut control = vec![None; rest.len()];
        control[wrist] = Some(CompliantCommand::Torque { torque, damping });
        let before = bus.state().frames.len();
        assert!(chain.command_compliant(&rest, &ff, &control).is_err());
        assert_eq!(bus.state().frames.len(), before);
    }
    let mut released = vec![None; rest.len()];
    released[wrist] = Some(CompliantCommand::Released);
    let before = bus.state().frames.len();
    assert!(matches!(
        chain.command_compliant(&rest, &ff, &released),
        Err(sx_embodiment_drivers::CompliantError::Unsupported { axis }) if axis == wrist
    ));
    assert_eq!(
        bus.state().frames.len(),
        before,
        "an arm release must never reach CAN"
    );
    let mut control = vec![None; rest.len()];
    control[wrist] = Some(CompliantCommand::Torque {
        torque: 1.0,
        damping: 0.5,
    });
    std::thread::sleep(std::time::Duration::from_millis(55));
    let before = bus.state().frames.len();
    assert!(
        chain.command_compliant(&rest, &ff, &control).is_err(),
        "old measurements cannot support torque-only control"
    );
    assert_eq!(bus.state().frames.len(), before);
}

#[test]
fn composite_preflights_later_compliant_axis_before_any_bus_moves() {
    use sx_embodiment_drivers::{Chains, CompliantCommand};
    let (first_bus, first, first_rest) = opened();
    let (second_bus, second, second_rest) = opened();
    let mut body = Chains::new(vec![first, second]);
    let mut rest = first_rest.clone();
    rest.extend(second_rest);
    let limits = vec![
        FeedforwardLimit {
            velocity: None,
            torque: Some(2.0)
        };
        rest.len()
    ];
    body.set_feedforward_limits(&limits).expect("bounds");
    let ff = vec![Feedforward::default(); rest.len()];
    let mut compliant = vec![None; rest.len()];
    let wrist = index_of("left_wrist_roll_joint");
    compliant[wrist] = Some(CompliantCommand::Torque {
        torque: 1.0,
        damping: 0.5,
    });
    compliant[first_rest.len() + wrist] = Some(CompliantCommand::Torque {
        torque: 3.0,
        damping: 0.5,
    });
    body.read_positions();
    let before = (
        first_bus.state().frames.len(),
        second_bus.state().frames.len(),
    );
    assert!(body.command_compliant(&rest, &ff, &compliant).is_err());
    assert_eq!(
        (
            first_bus.state().frames.len(),
            second_bus.state().frames.len()
        ),
        before
    );
}

#[test]
fn hand_assist_is_never_brake_support_even_without_any_jaws() {
    use sx_embodiment_drivers::CompliantCommand;
    let (_, mut chain, rest) = opened();
    let wrist = index_of("left_wrist_roll_joint");
    let mut limits = vec![FeedforwardLimit::default(); rest.len()];
    limits[wrist].torque = Some(2.0);
    chain.set_feedforward_limits(&limits).unwrap();
    let mut ff = vec![Feedforward::default(); rest.len()];
    let mut command = vec![None; rest.len()];
    command[wrist] = Some(CompliantCommand::Guided { damping: 0.5 });
    ff[wrist].torque = 1.0;
    ff[wrist].gravity = 0.25;
    chain.read_positions();
    chain.command_compliant(&rest, &ff, &command).unwrap();
    let applied = chain.applied_feedforward()[wrist];
    assert!((applied.torque - 1.0).abs() < 1e-12);
    assert!((applied.gravity - 0.25).abs() < 1e-12);
    ff[wrist].gravity = 3.0;
    assert!(chain.command_compliant(&rest, &ff, &command).is_err());
}
