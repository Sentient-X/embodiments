//! The shared teleoperation solve on the static upper body: where the camera looks, the holds,
//! the grippers, the reference rule, and one config both sides build from.

#![allow(clippy::float_cmp)]

use std::collections::BTreeMap;

use sx_embodiment_ik::teleop::{
    CLUTCH_RAMP_S, CLUTCH_SETTLE_S, Clutch, GLITCH_HOLD, MAX_HANDS, REFERENCE_GAP, STALL, STEADY_S,
    TELEOP_SCHEMA, Targets, Teleop, TeleopConfig, TeleopStep,
};
use sx_embodiment_ik::{READING_JITTER, Solve, ToolSpeed};
use sx_frames::{Pose, QuaternionLayout};

/// The static upper body's committed render pack: one fixture among the registry's bodies.
fn static_files() -> sx_embodiment_ik::BodyFiles<'static> {
    sx_embodiment_ik::registered("sentient-static-upper-body").expect("its pack is committed")
}

const DT: f64 = 0.01;

/// Every joint at 1 rad/s, reached in a quarter second.
fn config() -> TeleopConfig {
    let body = static_files().body().expect("the static upper body solves");
    let speed: BTreeMap<String, f64> = body
        .model()
        .axes()
        .iter()
        .map(|axis| (axis.name.clone(), 1.0))
        .collect();
    TeleopConfig {
        schema: TELEOP_SCHEMA.into(),
        limbs: static_files().limbs().expect("its limbs"),
        speed,
        accel: BTreeMap::new(),
        jerk: std::collections::BTreeMap::new(),
        ramp_s: 0.25,
        max_step_rad: 0.03,
        held: Vec::new(),
        obstacles: Vec::new(),
        posture: std::collections::BTreeMap::new(),
        human_reach_m: sx_embodiment_ik::teleop::HUMAN_REACH_M,
    }
}

fn teleop() -> Teleop {
    let mut solve =
        Teleop::new(static_files().urdf, static_files().collision, &config()).expect("solve");
    // Answers, not the clock: a loaded host (the clearance cases on every core) past the
    // station's budget would hold steps.
    solve.set_deadline(std::time::Duration::from_secs(3600));
    solve
}

/// Every axis inside its range, the mid of zero and its range's middle.
/// The left upper-arm yaw's upper bound when [`start`]'s posture was chosen.
const LEFT_YAW_POSED_UPPER: f64 = 0.807_011_520_561_532_7;

fn start(teleop: &Teleop) -> Vec<f64> {
    teleop
        .model()
        .axes()
        .iter()
        .map(|a| {
            a.limits.map_or(0.0, |[l, u]| {
                // The suite's scenarios are tuned from this posture; the left yaw's reach rose to
                // 160 degrees on 2026-11-24, so it keeps the bound it was posed from.
                let u = if a.name == "left_upper_arm_yaw_joint" {
                    LEFT_YAW_POSED_UPPER
                } else {
                    u
                };
                0.0_f64.clamp(l, u).midpoint(f64::midpoint(l, u))
            })
        })
        .collect()
}

fn index(teleop: &Teleop, name: &str) -> usize {
    teleop
        .model()
        .axes()
        .iter()
        .position(|a| a.name == name)
        .expect(name)
}

/// Run `ticks` steps as a ghost would (its own reference, nothing measured).
fn run(teleop: &mut Teleop, q: &mut [f64], targets: &Targets, ticks: usize) {
    let width = q.len();
    let measured = vec![None; width];
    let available = vec![true; width];
    for _ in 0..ticks {
        let step = teleop
            .step(q, &measured, &available, targets, DT)
            .expect("a step");
        q.copy_from_slice(&step.q);
    }
}

fn camera_forward(teleop: &Teleop, q: &[f64]) -> ([f64; 3], [f64; 3]) {
    let body = teleop.ik().body();
    let head = body
        .limbs()
        .iter()
        .position(|l| *l == "head")
        .expect("a head");
    let frame = body.frame(&body.model().poses(q), head);
    ([frame.r[0][0], frame.r[1][0], frame.r[2][0]], frame.t)
}

fn tcp(teleop: &Teleop, q: &[f64], hand: usize) -> Pose {
    let body = teleop.ik().body();
    body.frame(&body.model().poses(q), hand).pose()
}

#[test]
fn the_config_round_trips_and_a_foreign_schema_is_refused() {
    let config = config();
    let json = config.to_json();
    assert_eq!(TeleopConfig::parse(&json).expect("parsed"), config);
    assert!(
        !json.contains("\"head\":"),
        "no head choice in the config: who looks decides"
    );
    let foreign = json.replace(TELEOP_SCHEMA, "sx.teleop-solve/v0");
    assert!(TeleopConfig::parse(&foreign).is_err());
}

#[test]
fn gaze_turns_the_camera_to_the_head_and_holds_the_rest() {
    let mut solve = teleop();
    let mut q = start(&solve);
    let begun = q.clone();
    let (f0, _) = camera_forward(&solve, &q);
    let yaw = f0[1].atan2(f0[0]) + 0.5;
    let gaze = Pose {
        translation_m: [0.0, 0.0, 1.0],
        rotation: QuaternionLayout::Xyzw.read([0.0, 0.0, (yaw / 2.0).sin(), (yaw / 2.0).cos()]),
    };
    let targets = Targets {
        head: Some(gaze),
        ..Targets::default()
    };
    solve.reset();
    run(&mut solve, &mut q, &targets, 400);
    let (f, _) = camera_forward(&solve, &q);
    let dot = f[0] * yaw.cos() + f[1] * yaw.sin();
    assert!(dot > 0.99, "camera forward {f:?}");
    // The arms and the torso carry undriven limbs: held.
    for (axis, (now, was)) in solve.model().axes().iter().zip(q.iter().zip(&begun)) {
        if !axis.name.starts_with("so101_") {
            assert_eq!(now, was, "{} moved", axis.name);
        }
    }
    // No head pose: the neck comes to rest (the look-at point is shaped, `crate::shaper`), then
    // holds.
    run(&mut solve, &mut q, &Targets::default(), 150);
    let turned = q.clone();
    run(&mut solve, &mut q, &Targets::default(), 50);
    assert_eq!(q, turned);
}

#[test]
fn hands_looks_at_the_commanded_hands_even_from_facing_away() {
    let mut solve = teleop();
    let mut q: Vec<f64> = solve
        .model()
        .axes()
        .iter()
        .map(|a| a.limits.map_or(0.0, |[l, u]| 0.0_f64.clamp(l, u)))
        .collect();
    let (left, right) = (tcp(&solve, &q, 0), tcp(&solve, &q, 1));
    let middle: Vec<f64> = (0..3)
        .map(|k| f64::midpoint(left.translation_m[k], right.translation_m[k]))
        .collect();
    let targets = Targets {
        tcp: sx_embodiment_ik::teleop::hands([Some(left), Some(right)]),
        ..Targets::default()
    };
    solve.reset();
    run(&mut solve, &mut q, &targets, 400);
    let (forward, at) = camera_forward(&solve, &q);
    let to: Vec<f64> = (0..3).map(|k| middle[k] - at[k]).collect();
    let distance = to.iter().map(|v| v * v).sum::<f64>().sqrt();
    let dot: f64 = (0..3).map(|k| forward[k] * to[k] / distance).sum();
    assert!(dot > 0.99, "the camera looks {dot} toward the hands");
}

#[test]
fn an_idle_hand_and_the_torso_hold_while_one_hand_drives() {
    let mut solve = teleop();
    let mut q = start(&solve);
    let begun = q.clone();
    let mut target = tcp(&solve, &q, 0);
    target.translation_m[2] += 0.05;
    let targets = Targets {
        tcp: sx_embodiment_ik::teleop::hands([Some(target), None]),
        ..Targets::default()
    };
    solve.reset();
    run(&mut solve, &mut q, &targets, 200);
    let torso = index(&solve, "torso_joint");
    assert_eq!(q[torso], begun[torso], "the torso holds with one hand idle");
    for (axis, (now, was)) in solve.model().axes().iter().zip(q.iter().zip(&begun)) {
        if axis.name.starts_with("right_") {
            assert_eq!(now, was, "{} moved", axis.name);
        }
    }
    assert!(
        q.iter().zip(&begun).any(|(a, b)| a != b),
        "the left arm moved"
    );
}

#[test]
fn each_gripper_maps_the_fingertip_distance_onto_its_fingers() {
    let mut solve = teleop();
    let hands = solve.hands().to_vec();
    assert_eq!(hands, ["left", "right"]);
    for (hand, gripper) in hands.iter().zip(solve.grippers()) {
        let gripper = gripper.as_ref().expect(hand);
        assert_eq!(gripper.fingers.len(), 2);
        assert!(
            gripper.open_width_m > gripper.closed_width_m + 0.01,
            "{gripper:?}"
        );
    }
    let open = solve.grippers()[0].clone().expect("left").open_width_m;
    let mut q = start(&solve);
    let targets = Targets {
        gripper_width_m: sx_embodiment_ik::teleop::hands([Some(open), None]),
        ..Targets::default()
    };
    run(&mut solve, &mut q, &targets, 1);
    for &(axis, _, far) in &solve.grippers()[0].clone().expect("left").fingers {
        assert_eq!(q[axis], far);
        assert!(far.abs() > 0.5);
    }
}

#[test]
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)] // a tick count
fn the_reference_seeds_from_the_measurement_at_engage_and_stays_within_the_gap() {
    let mut solve = teleop();
    let q = start(&solve);
    let width = q.len();
    let elbow = index(&solve, "left_elbow_pitch_joint");
    let available = vec![true; width];
    let mut measured: Vec<Option<f64>> = q.iter().map(|v| Some(*v)).collect();
    let reference = vec![0.0; width];
    // Engage: every answering axis starts where it is measured, whatever the reference.
    solve.reset();
    let step = solve
        .step(&reference, &measured, &available, &Targets::default(), DT)
        .expect("a step");
    assert_eq!(step.q[elbow], q[elbow]);
    // Within the gap the reference wins; past it, the reference is held at the gap. Each new
    // reading is fed until the solve has taken it and its smoothing (STEADY_S) has settled: a
    // jump no joint makes in a tick is set aside for GLITCH_HOLD first.
    let mut reference = step.q.clone();
    let held = ((GLITCH_HOLD + STEADY_S * 15).as_secs_f64() / DT).ceil() as usize;
    let mut settle = |measured: &[Option<f64>], reference: &mut Vec<f64>| {
        for _ in 0..held {
            let step = solve
                .step(reference, measured, &available, &Targets::default(), DT)
                .expect("a step");
            reference.clone_from(&step.q);
        }
    };
    measured[elbow] = Some(q[elbow] + REFERENCE_GAP / 2.0);
    settle(&measured, &mut reference);
    assert_eq!(reference[elbow], q[elbow]);
    measured[elbow] = Some(q[elbow] + REFERENCE_GAP * 2.0);
    settle(&measured, &mut reference);
    assert!((reference[elbow] - (q[elbow] + REFERENCE_GAP)).abs() < 1e-6);
}

#[test]
fn the_clutch_takes_hold_where_the_robot_stands_and_moves_the_gripper_as_the_hand_moves() {
    let mut solve = teleop();
    let q = start(&solve);
    let tools = solve.tool_poses(&q);
    let (left, right) = (tcp(&solve, &q, 0), tcp(&solve, &q, 1));
    for (pose, at) in [(left, tools[0]), (right, tools[1])] {
        let at = at.expect("a gripper per hand");
        assert!((0..3).all(|k| (pose.translation_m[k] - at.translation_m[k]).abs() < 1e-12));
    }
    // The operator's hand is 30 cm away and turned: holding on, the target is the gripper.
    let quarter = [
        0.0,
        0.0,
        std::f64::consts::FRAC_1_SQRT_2,
        std::f64::consts::FRAC_1_SQRT_2,
    ];
    let hand = Pose {
        translation_m: [0.3, -0.2, 0.9],
        rotation: QuaternionLayout::Xyzw.read(quarter),
    };
    let mut clutch = Clutch::default();
    let mut targets = Targets {
        tcp: sx_embodiment_ik::teleop::hands([Some(hand), None]),
        ..Targets::default()
    };
    clutch.apply(&tools, &mut targets, DT);
    let held = targets.tcp[0].expect("left");
    assert!((0..3).all(|k| (held.translation_m[k] - left.translation_m[k]).abs() < 1e-12));
    assert!(
        angle(
            QuaternionLayout::Xyzw.write(held.rotation),
            QuaternionLayout::Xyzw.write(left.rotation)
        ) < 1e-9
    );
    assert!(clutch.holds(0) && !clutch.holds(1));
    // The hold eases in while the hand stands still.
    let mut eased_s = 0.0;
    while eased_s <= CLUTCH_SETTLE_S + CLUTCH_RAMP_S + DT {
        eased_s += DT;
        let mut still = Targets {
            tcp: sx_embodiment_ik::teleop::hands([Some(hand), None]),
            ..Targets::default()
        };
        clutch.apply(&tools, &mut still, DT);
    }
    // The hand moves 5 cm up and turns 0.2 rad about the robot's z: the gripper does the same.
    let turn = [0.0, 0.0, 0.1_f64.sin(), 0.1_f64.cos()];
    let moved = Pose {
        translation_m: [0.3, -0.2, 0.95],
        rotation: QuaternionLayout::Xyzw.read(turned(turn, quarter)),
    };
    let mut targets = Targets {
        tcp: sx_embodiment_ik::teleop::hands([Some(moved), None]),
        ..Targets::default()
    };
    clutch.apply(&tools, &mut targets, DT);
    let followed = targets.tcp[0].expect("left");
    assert!((followed.translation_m[2] - (left.translation_m[2] + 0.05)).abs() < 1e-12);
    assert!(
        (angle(
            QuaternionLayout::Xyzw.write(followed.rotation),
            turned(turn, QuaternionLayout::Xyzw.write(left.rotation))
        )) < 1e-9
    );
    // The hand drops out of tracking: it lets go, and takes hold afresh where it is seen next.
    let mut gone = Targets::default();
    clutch.apply(&tools, &mut gone, DT);
    assert!(!clutch.holds(0));
    let mut back = Targets {
        tcp: sx_embodiment_ik::teleop::hands([Some(moved), None]),
        ..Targets::default()
    };
    clutch.apply(&tools, &mut back, DT);
    let again = back.tcp[0].expect("left");
    assert!((0..3).all(|k| (again.translation_m[k] - left.translation_m[k]).abs() < 1e-12));
    // Released (a regrip): the next target takes hold afresh too.
    clutch.release();
    assert!(!clutch.holds(0));
}

/// A press's first readings are not a hand's motion (Spark sessions 41eb2d39 and b968c187: the
/// second reading 58-136 ms after the first and 35-88 mm from it). Taken at once on a 90/s stream
/// the step threw the tool 76 mm past its target at 1.34 m/s. A new hold eases in instead: a step
/// inside its first `CLUTCH_SETTLE_S` moves nothing, then the gripper blends onto the hand over
/// `CLUTCH_RAMP_S` at a bounded speed, and ends exactly where the hand's whole motion since the
/// press takes it, so none of the operator's motion is lost.
#[test]
fn a_press_step_eases_in_and_no_motion_is_lost() {
    let mut solve = teleop();
    let q = start(&solve);
    let tools = solve.tool_poses(&q);
    let left = tools[0].expect("left gripper");
    let at = |x: f64| Pose {
        translation_m: [0.3 + x, -0.2, 0.9],
        rotation: sx_frames::Quaternion::IDENTITY,
    };
    let mut clutch = Clutch::default();
    let apply = |clutch: &mut Clutch, x: f64| {
        let mut t = Targets {
            tcp: sx_embodiment_ik::teleop::hands([Some(at(x)), None]),
            ..Targets::default()
        };
        clutch.apply(&tools, &mut t, DT);
        t.tcp[0].expect("held").translation_m[0] - left.translation_m[0]
    };
    // The press: held at 0, then 88 mm away within 130 ms, the 41eb2d39 right hand's step.
    assert!(apply(&mut clutch, 0.0).abs() < 1e-12);
    let burst = 13_u32; // ticks of DT
    assert!(f64::from(burst) * DT < CLUTCH_SETTLE_S);
    let mut x = 0.0;
    for _ in 0..burst {
        x += 0.088 / f64::from(burst);
        assert!(
            apply(&mut clutch, x).abs() < 1e-12,
            "a press step moved the gripper"
        );
    }
    // Then the hand moves on at 0.2 m/s: the gripper eases onto it no faster than the hand plus 1.5 times the gap over the ramp, never past
    // it, and from then on follows it exactly.
    let mut last = 0.0;
    let mut fastest = 0.0_f64;
    let mut eased_s = 0.0;
    while eased_s <= CLUTCH_SETTLE_S + CLUTCH_RAMP_S + DT {
        eased_s += DT;
        x += 0.2 * DT;
        let now = apply(&mut clutch, x);
        fastest = fastest.max((now - last) / DT);
        assert!(now <= x + 1e-12, "the gripper went past the hand");
        last = now;
    }
    assert!(
        fastest <= 0.2 + 1.5 * 0.092 / CLUTCH_RAMP_S + 1e-9,
        "eased in at {fastest} m/s"
    );
    assert!(
        (last - x).abs() < 1e-12,
        "lost {} m of the hand's motion",
        x - last
    );
    x += 0.01;
    assert!((apply(&mut clutch, x) - x).abs() < 1e-12);
    // A hand lost and seen again in the same engage takes hold at once and is followed at once;
    // the next engage eases in again.
    let mut gone = Targets::default();
    clutch.apply(&tools, &mut gone, DT);
    assert!(apply(&mut clutch, x).abs() < 1e-12);
    assert!((apply(&mut clutch, x + 0.02) - 0.02).abs() < 1e-12);
    clutch.release();
    assert!(apply(&mut clutch, x).abs() < 1e-12);
    assert!(apply(&mut clutch, x + 0.02).abs() < 1e-12);
}

/// The refute's probes (2026-11-16): a hand already moving at the press, with and without the
/// press step, and a fast turn through more than half a turn inside the ease. Blending the whole
/// pose drove the eased target at twice the hand's speed and flipped the slerp's shortest path
/// past 180 degrees; only the gap left at the end of the still is blended now. Bounds: never
/// faster than the hand plus 1.5 times the gap over `CLUTCH_RAMP_S`, no tick's turn more than the
/// hand's own plus the gap's share, never past the hand, and exactly the hand after the ease.
#[test]
fn a_moving_or_turning_hand_at_the_press_is_eased_without_outrunning_it() {
    // (hand speed m/s, press step m, turn rate rad/s)
    for (speed, step, rate) in [
        (0.5_f64, 0.0_f64, 0.0_f64),
        (1.0, 0.0, 0.0),
        (0.5, 0.088, 0.0),
        (1.0, 0.088, 0.0),
        (0.0, 0.0, 6.0),
        (0.0, 0.0, 8.0),
        (0.5, 0.088, 8.0),
    ] {
        ease_probe(speed, step, rate);
    }
}

/// One refute probe: a hand moving at `speed` m/s along x from the press, `step` m more over its
/// first 130 ms, and turning at `rate` rad/s about z, through an engage's eased hold.
fn ease_probe(speed: f64, step: f64, rate: f64) {
    let mut solve = teleop();
    let q = start(&solve);
    let tools = solve.tool_poses(&q);
    let left = tools[0].expect("left gripper");
    let yaw = |theta: f64| sx_frames::Quaternion {
        x: 0.0,
        y: 0.0,
        z: (theta / 2.0).sin(),
        w: (theta / 2.0).cos(),
    };
    {
        let hand = |t: f64| {
            let burst = if t > 0.0 {
                step.min(step * t / 0.13)
            } else {
                0.0
            };
            Pose {
                translation_m: [0.3 + speed * t + burst, -0.2, 0.9],
                rotation: yaw(rate * t),
            }
        };
        let mut clutch = Clutch::default();
        let mut out = Vec::new();
        let mut t = 0.0;
        while t < 1.2 {
            let mut asks = Targets {
                tcp: sx_embodiment_ik::teleop::hands([Some(hand(t)), None]),
                ..Targets::default()
            };
            clutch.apply(&tools, &mut asks, DT);
            out.push((t, asks.tcp[0].expect("held")));
            t += DT;
        }
        // Where the hand's motion since the press takes the gripper, unsettled.
        let followed = |t: f64| {
            let h0 = hand(0.0);
            let h = hand(t);
            Pose {
                translation_m: [0, 1, 2]
                    .map(|k| left.translation_m[k] + h.translation_m[k] - h0.translation_m[k]),
                rotation: h.rotation * h0.rotation.conjugate() * left.rotation,
            }
        };
        let freeze = out
            .iter()
            .find(|(t, _)| *t >= CLUTCH_SETTLE_S)
            .expect("the still ends")
            .0;
        let gap = followed(freeze).translation_m[0] - left.translation_m[0];
        let gap_turn = turn_between(followed(freeze).rotation, left.rotation);
        let label = format!("hand {speed} m/s, step {step} m, turn {rate} rad/s");
        for pair in out.windows(2) {
            let ((_, a), (t, b)) = (pair[0], pair[1]);
            let moved = (0..3)
                .map(|k| (b.translation_m[k] - a.translation_m[k]).powi(2))
                .sum::<f64>()
                .sqrt();
            let hand_moved = speed * DT
                + if t <= 0.13 + DT {
                    step * DT / 0.13
                } else {
                    0.0
                };
            assert!(
                moved <= hand_moved + 1.5 * gap.abs() / CLUTCH_RAMP_S * DT + 1e-9,
                "{label}: {} m/s at {t:.2} s",
                moved / DT
            );
            assert!(
                turn_between(a.rotation, b.rotation)
                    <= rate * DT + 1.5 * gap_turn / CLUTCH_RAMP_S * DT + 1e-9,
                "{label}: turned {} rad in a tick at {t:.2} s",
                turn_between(a.rotation, b.rotation)
            );
            assert!(
                b.translation_m[0] <= followed(t).translation_m[0] + 1e-9,
                "{label}: past the hand at {t:.2} s"
            );
        }
        for (t, pose) in &out {
            if *t < CLUTCH_SETTLE_S - 1e-9 {
                assert!(
                    (pose.translation_m[0] - left.translation_m[0]).abs() < 1e-12,
                    "{label}: moved in the still"
                );
            }
            if *t > CLUTCH_SETTLE_S + CLUTCH_RAMP_S + DT {
                let f = followed(*t);
                assert!(
                    (pose.translation_m[0] - f.translation_m[0]).abs() < 1e-9,
                    "{label}: not following at {t:.2} s"
                );
                assert!(
                    turn_between(pose.rotation, f.rotation) < 1e-9,
                    "{label}: not turned with the hand at {t:.2} s"
                );
            }
        }
    }
}

/// The angle between two rotations, radians.
fn turn_between(a: sx_frames::Quaternion, b: sx_frames::Quaternion) -> f64 {
    let dot = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    2.0 * dot.abs().min(1.0).acos()
}

/// The angle between two unit quaternions' rotations, radians.
fn angle(a: [f64; 4], b: [f64; 4]) -> f64 {
    let dot: f64 = a.iter().zip(b).map(|(x, y)| x * y).sum();
    2.0 * dot.abs().min(1.0).acos()
}

/// `turn` applied after `rotation`, both unit quaternions (x, y, z, w).
fn turned(turn: [f64; 4], rotation: [f64; 4]) -> [f64; 4] {
    let ([tx, ty, tz, tw], [rx, ry, rz, rw]) = (turn, rotation);
    [
        tw * rx + tx * rw + ty * rz - tz * ry,
        tw * ry - tx * rz + ty * rw + tz * rx,
        tw * rz + tx * ry - ty * rx + tz * rw,
        tw * rw - tx * rx - ty * ry - tz * rz,
    ]
}

/// Hands given a tool speed move and turn their tools no faster than that, every tick, however
/// far their targets and however much they must turn on the way, and end as near them as
/// without one; without one they go as fast as the joints allow, which let act-sim's tipped
/// grasp reach 0.55 m/s against a 0.288 m/s goal (2026-10-31). Both hands and the head are
/// driven, so the torso is free and carries both arms: the whole step is shortened, never one
/// limb's columns (which rescaled the shared torso under the other hand, and broke the rows it
/// held). The joints accelerate as act-sim's do (a twentieth of a second to full speed), where
/// holding the tool never needs a joint to slow past its cap; past that the cap gives way to
/// the joints'.
#[test]
fn a_tool_speed_holds_every_ticks_tool_step_and_ends_as_near() {
    let peak = |speed: Option<ToolSpeed>| {
        let mut solve = Teleop::new(
            static_files().urdf,
            static_files().collision,
            &TeleopConfig {
                ramp_s: 0.05,
                ..config()
            },
        )
        .expect("solve");
        solve.set_deadline(std::time::Duration::from_secs(3600));
        let mut q = start(&solve);
        // The torso upright: from the suite's start it rests on the table, and the solve holds.
        q[index(&solve, "torso_joint")] = 0.0;
        let from = [tcp(&solve, &q, 0), tcp(&solve, &q, 1)];
        // 7.5 cm away and turned 20 degrees about y: a reach the joints could close fast.
        let half = 10_f64.to_radians();
        let target = |from: Pose, dy: f64| Pose {
            translation_m: [
                from.translation_m[0] + 0.05,
                from.translation_m[1] + dy,
                from.translation_m[2] - 0.04,
            ],
            rotation: QuaternionLayout::Xyzw.read(turned(
                [0.0, half.sin(), 0.0, half.cos()],
                QuaternionLayout::Xyzw.write(from.rotation),
            )),
        };
        let targets = Targets {
            tcp: sx_embodiment_ik::teleop::hands([
                Some(target(from[0], -0.04)),
                Some(target(from[1], 0.04)),
            ]),
            tool_speed: [speed; MAX_HANDS],
            head: Some(from[0]),
            ..Targets::default()
        };
        let width = q.len();
        let (measured, available) = (vec![None; width], vec![true; width]);
        solve.reset();
        let mut fastest = 0.0_f64;
        let mut turned = 0.0_f64;
        let mut last = from;
        for _ in 0..800 {
            let step = solve
                .step(&q, &measured, &available, &targets, DT)
                .expect("a step");
            q.copy_from_slice(&step.q);
            for (hand, last) in last.iter_mut().enumerate() {
                let now = tcp(&solve, &q, hand);
                let moved = (0..3)
                    .map(|k| (now.translation_m[k] - last.translation_m[k]).powi(2))
                    .sum::<f64>()
                    .sqrt();
                fastest = fastest.max(moved / DT);
                turned = turned.max(now.rotation.angle_to(last.rotation) / DT);
                *last = now;
            }
        }
        let goal = targets.tcp[0].expect("left").translation_m;
        let off = (0..3)
            .map(|k| (last[0].translation_m[k] - goal[k]).powi(2))
            .sum::<f64>()
            .sqrt();
        (fastest, turned, off)
    };
    let (free, free_turn, free_off) = peak(None);
    let (capped, turned, off) = peak(Some(ToolSpeed {
        m_s: 0.05,
        rad_s: 0.1,
    }));
    assert!(free > 0.1, "unbounded, the joints go faster: {free} m/s");
    assert!(
        free_turn > 0.2,
        "unbounded, they turn faster: {free_turn} rad/s"
    );
    assert!(capped <= 0.05 * (1.0 + 1e-5), "{capped} m/s against 0.05");
    assert!(turned <= 0.1 * (1.0 + 1e-5), "{turned} rad/s against 0.1");
    // It ends as near its target as the unbounded hand does, only later.
    assert!(off <= free_off + 0.001, "{off} m off, unbounded {free_off}");
}

/// A joint that something stops pushes at most the gripper's stall time: its reference held at
/// the gap, its measurement coming no nearer, it stalls within [`STALL`] and a tick, its
/// reference goes to where it stands (no push left) and stays there while the hand still asks
/// that way; when the hand asks the other way, the joint is free and moves back.
#[test]
#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    clippy::cast_precision_loss
)] // tick counts and seconds
fn a_blocked_joint_stops_pushing_within_the_stall_time_and_backs_off_when_asked() {
    let mut solve = teleop();
    let mut q = start(&solve);
    q[index(&solve, "torso_joint")] = 0.0;
    let elbow = index(&solve, "left_elbow_pitch_joint");
    let from = tcp(&solve, &q, 0);
    let width = q.len();
    let available = vec![true; width];
    let blocked_at = q[elbow];
    // Every joint lands where it is sent but the elbow, which something holds where it is.
    let measure = |sent: &[f64]| -> Vec<Option<f64>> {
        sent.iter()
            .enumerate()
            .map(|(axis, at)| Some(if axis == elbow { blocked_at } else { *at }))
            .collect()
    };
    let reach = |dz: f64| Targets {
        tcp: sx_embodiment_ik::teleop::hands([
            Some(Pose {
                translation_m: [
                    from.translation_m[0] + 0.06,
                    from.translation_m[1],
                    from.translation_m[2] + dz,
                ],
                rotation: from.rotation,
            }),
            None,
        ]),
        ..Targets::default()
    };
    solve.reset();
    let mut reference = q.clone();
    let mut stalled_at = None;
    let mut at_gap = None;
    let ticks = ((STALL.as_secs_f64() + 2.0) / DT) as usize;
    for tick in 0..ticks {
        let step = solve
            .step(
                &reference,
                &measure(&reference),
                &available,
                &reach(-0.08),
                DT,
            )
            .expect("a step");
        reference.copy_from_slice(&step.q);
        if step.stalled[elbow] {
            stalled_at.get_or_insert(tick);
            assert!(
                (reference[elbow] - blocked_at).abs() < 1e-9,
                "stalled, it pushes no more: {} against {blocked_at}",
                reference[elbow]
            );
        } else {
            assert!(
                stalled_at.is_none(),
                "it stays stalled while the hand asks that way"
            );
            // At most the gap and one tick's step (max_step_rad) ahead of where it stands.
            assert!((reference[elbow] - blocked_at).abs() <= REFERENCE_GAP + 0.03 + 1e-9);
            if (reference[elbow] - blocked_at).abs() >= REFERENCE_GAP - 0.005 {
                at_gap.get_or_insert(tick);
            }
        }
    }
    let stalled_at = stalled_at.expect("the blocked elbow stalled");
    let at_gap = at_gap.expect("the elbow reached its gap");
    assert!(
        // The gap is reached as fast as the shaped hand carries it there (under a second on this
        // config's 16 rad/s^3 jerk caps), then the stall time runs.
        ((stalled_at - at_gap) as f64) * DT <= STALL.as_secs_f64() + 0.1,
        "stalled {:.2} s after reaching the gap",
        (stalled_at - at_gap) as f64 * DT
    );
    // The hand asks back up: the elbow is free and moves away from what stopped it.
    let mut freed = false;
    for _ in 0..200 {
        let step = solve
            .step(
                &reference,
                &measure(&reference),
                &available,
                &reach(0.08),
                DT,
            )
            .expect("a step");
        reference.copy_from_slice(&step.q);
        if !step.stalled[elbow] {
            freed = true;
            break;
        }
    }
    assert!(freed, "asked the other way, the stall lets go");
}

/// A blocked joint stalls though every reading jitters by [`READING_JITTER`] either way, at the
/// Spark's 90 Hz, 50 Hz and 100 Hz, and stays stalled while the hand pushes on. Its step ends
/// on the window's edge whatever the reading, so the jitter moves the gap, not the push (at
/// 8d151e9, ±0.4 mrad of noise kept it from ever stalling: embodiments#206's refute).
#[test]
#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    clippy::cast_precision_loss
)] // tick counts and seconds
fn a_blocked_joint_stalls_through_a_readings_jitter() {
    // The Spark's rates with the jitter tests assume, and 250 and 500 Hz with twice it (there
    // 1.5 mrad kept a pushing elbow from ever stalling, embodiments#210).
    for (dt, noise) in [
        (0.011, READING_JITTER),
        (0.02, READING_JITTER),
        (0.01, READING_JITTER),
        (0.004, 2.0 * READING_JITTER),
        (0.002, 2.0 * READING_JITTER),
    ] {
        let mut solve = teleop();
        let mut q = start(&solve);
        q[index(&solve, "torso_joint")] = 0.0;
        let elbow = index(&solve, "left_elbow_pitch_joint");
        let from = tcp(&solve, &q, 0);
        let available = vec![true; q.len()];
        let blocked_at = q[elbow];
        let mut state = 0x9e37_79b9_7f4a_7c15_u64;
        let mut jitter = move || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            let unit = (state >> 11) as f64 / (1_u64 << 53) as f64;
            noise * 2.0f64.mul_add(unit, -1.0)
        };
        let targets = Targets {
            tcp: sx_embodiment_ik::teleop::hands([
                Some(Pose {
                    translation_m: [
                        from.translation_m[0] + 0.06,
                        from.translation_m[1],
                        from.translation_m[2] - 0.08,
                    ],
                    rotation: from.rotation,
                }),
                None,
            ]),
            ..Targets::default()
        };
        solve.reset();
        let (mut at_gap, mut stalled_at) = (None, None);
        for tick in 0..((STALL.as_secs_f64() + 1.5) / dt) as usize {
            let measured: Vec<Option<f64>> = q
                .iter()
                .enumerate()
                .map(|(axis, at)| Some(if axis == elbow { blocked_at } else { *at } + jitter()))
                .collect();
            let step = solve
                .step(&q, &measured, &available, &targets, dt)
                .expect("a step");
            q.copy_from_slice(&step.q);
            if (q[elbow] - blocked_at).abs() >= REFERENCE_GAP - 0.003 {
                at_gap.get_or_insert(tick);
            }
            if step.stalled[elbow] {
                stalled_at.get_or_insert(tick);
            } else {
                assert!(
                    stalled_at.is_none(),
                    "at {dt} s it stays stalled while pushed"
                );
            }
        }
        let at_gap = at_gap.unwrap_or_else(|| panic!("at {dt} s the elbow never reached the gap"));
        let stalled_at = stalled_at.unwrap_or_else(|| panic!("at {dt} s the elbow never stalled"));
        // The stall time from when it reached the gap; at 100 Hz the solve swings the elbow off
        // the gap once on the way, and the stall time starts again (1.20 s).
        let late = (stalled_at - at_gap) as f64 * dt;
        assert!(
            late <= 1.3,
            "at {dt} s it stalled {late:.2} s after reaching the gap"
        );
    }
}

/// A stalled joint is held stiff where it stopped, not where it is measured each tick: under a
/// load that pulls it away from what stopped it, it stays there rather than follow the load
/// down (held at its measurement, it went limp and fell 7.9 rad in 6 s; refute, 2026-10-31).
/// Only a driven arm's solved joints stall: a finger closed on an object, written from a
/// width, never does, nor does an idle arm someone pushes.
#[test]
#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    clippy::cast_precision_loss
)] // tick counts and seconds
fn a_stalled_joint_holds_under_load_and_only_a_driven_arms_joints_stall() {
    let mut solve = teleop();
    let mut q = start(&solve);
    q[index(&solve, "torso_joint")] = 0.0;
    let elbow = index(&solve, "left_elbow_pitch_joint");
    let right_elbow = index(&solve, "right_elbow_pitch_joint");
    let finger = index(&solve, "left_gripper_left_finger_joint");
    let from = tcp(&solve, &q, 0);
    let width = q.len();
    let available = vec![true; width];
    // The elbow cannot pass where it starts (the way the hand asks it), and a load sags it
    // 0.05 rad the other way from its command; the right elbow is pushed 0.15 rad by someone;
    // the left finger is held open by an object; the rest land where they are sent.
    let targets = Targets {
        tcp: sx_embodiment_ik::teleop::hands([
            Some(Pose {
                translation_m: [
                    from.translation_m[0] + 0.06,
                    from.translation_m[1],
                    from.translation_m[2] - 0.08,
                ],
                rotation: from.rotation,
            }),
            None,
        ]),
        gripper_width_m: sx_embodiment_ik::teleop::hands([Some(0.0), None]),
        ..Targets::default()
    };
    let stop_at = q[elbow];
    let reach_dir = {
        let mut probe = teleop();
        probe.reset();
        let measured: Vec<Option<f64>> = q.iter().copied().map(Some).collect();
        let mut reference = q.clone();
        for _ in 0..10 {
            let step = probe
                .step(&reference, &measured, &available, &targets, DT)
                .expect("a step");
            reference.copy_from_slice(&step.q);
        }
        (reference[elbow] - stop_at).signum()
    };
    let finger_open = q[finger];
    let measure = |sent: &[f64]| -> Vec<Option<f64>> {
        sent.iter()
            .enumerate()
            .map(|(axis, at)| {
                Some(if axis == elbow {
                    let sagged = at - 0.05 * reach_dir;
                    if (sagged - stop_at) * reach_dir > 0.0 {
                        stop_at
                    } else {
                        sagged
                    }
                } else if axis == right_elbow {
                    at + 0.15
                } else if axis == finger {
                    finger_open
                } else {
                    *at
                })
            })
            .collect()
    };
    solve.reset();
    let mut reference = q.clone();
    let mut stalled = false;
    for _ in 0..((STALL.as_secs_f64() + 3.0) / DT) as usize {
        let measured = measure(&reference);
        let step = solve
            .step(&reference, &measured, &available, &targets, DT)
            .expect("a step");
        reference.copy_from_slice(&step.q);
        stalled |= step.stalled[elbow];
        assert!(
            !step.stalled[finger],
            "a finger on an object is not a stall"
        );
        assert!(
            !step.stalled[right_elbow],
            "an idle arm someone pushes does not stall"
        );
        let elbow_at = measured[elbow].expect("measured");
        assert!(
            (elbow_at - stop_at).abs() <= 0.05 + REFERENCE_GAP + 0.03 + 1e-9,
            "the elbow fell {} rad from where it stopped",
            (elbow_at - stop_at).abs()
        );
    }
    assert!(stalled, "the elbow stalled on its stop_at");
    let measured = measure(&reference);
    assert!(
        (measured[elbow].expect("measured") - stop_at).abs() <= 0.05 + 1e-9,
        "held where it stopped, it sags only by its load"
    );
}

/// The station's own solve (`fixtures/static-teleop-config.json`, the commissioned Ready
/// posture) from Ready at a tick of `dt`, its left elbow stopped where it stands by something
/// it cannot pass the way the hand pushes it (more negative); it is free the other way, and
/// every other joint lands where it is sent. `push(t)` is where the hand's target sits from
/// the tool at Ready at `t` seconds; `check` sees each tick's time and step (the elbow's index
/// given) and returns false to stop.
fn hold_the_elbow(
    dt: f64,
    push: impl Fn(f64) -> [f64; 3],
    mut check: impl FnMut(f64, usize, &TeleopStep) -> bool,
) -> f64 {
    let config = TeleopConfig::parse(include_str!("fixtures/static-teleop-config.json"))
        .expect("the station's solve config");
    let ready: BTreeMap<String, f64> =
        serde_json::from_str(include_str!("fixtures/static-ready.json")).expect("ready");
    let mut solve =
        Teleop::new(static_files().urdf, static_files().collision, &config).expect("solve");
    // Answers, not the clock: a debug build past the station's budget would hold steps.
    solve.set_deadline(std::time::Duration::from_secs(3600));
    // The stall rules on the targets as scripted: a hand turning back at once, which no
    // operator's hand does, would reach the solve through the tremor filter over 100 ms later,
    // and through its shaper jerk-limited (released 0.4 s after the turn).
    solve.set_input_filter(None);
    solve.set_target_shaping(false);
    let rest: Vec<f64> = solve
        .model()
        .axes()
        .iter()
        .map(|a| ready.get(&a.name).copied().unwrap_or(0.0))
        .collect();
    let elbow = index(&solve, "left_elbow_pitch_joint");
    let from = tcp(&solve, &rest, 0);
    let stopped_at = rest[elbow];
    let available = vec![true; rest.len()];
    let mut reference = rest.clone();
    solve.reset();
    for tick in 0_u32.. {
        let t = f64::from(tick) * dt;
        let measured: Vec<Option<f64>> = reference
            .iter()
            .enumerate()
            .map(|(axis, at)| {
                Some(if axis == elbow {
                    at.max(stopped_at)
                } else {
                    *at
                })
            })
            .collect();
        let offset = push(t);
        let targets = Targets {
            tcp: sx_embodiment_ik::teleop::hands([
                Some(Pose {
                    translation_m: [0, 1, 2].map(|k| from.translation_m[k] + offset[k]),
                    rotation: from.rotation,
                }),
                None,
            ]),
            ..Targets::default()
        };
        let step = solve
            .step(&reference, &measured, &available, &targets, dt)
            .expect("a step");
        reference.copy_from_slice(&step.q);
        if !check(t, elbow, step) {
            break;
        }
    }
    stopped_at
}

/// The loop rates a station may run the solve at.
const RATES: [f64; 3] = [0.01, 0.004, 0.002];

/// Where the hand first pushes the elbow into its stop.
const INTO: [f64; 3] = [0.03, 0.0, -0.04];

/// A hand that goes on asking into a stall keeps the joint stalled, commanded exactly where it
/// stopped, for as long as it asks, in every direction that drives the elbow into its stop and
/// at every rate. Released on the sliver a one-way blocked solve left the joint inside its block
/// (1e-9 rad), the elbow pushed into the obstacle again by the whole reference gap while the
/// hand still asked that way (embodiments#198, the station's held-elbow test at 2f357e7).
#[test]
fn a_stall_holds_for_as_long_as_the_hand_pushes_into_it() {
    let pushes = [
        INTO,
        [0.06, 0.0, -0.08],
        [0.03, 0.02, -0.05],
        [0.0, 0.0, -0.06],
        [0.05, -0.02, -0.03],
        [0.02, 0.01, -0.10],
    ];
    for dt in RATES {
        for push in pushes {
            let mut stalled_at = None;
            let mut commanded = Vec::new();
            let stopped_at = hold_the_elbow(
                dt,
                |_| push,
                |t, elbow, step| {
                    if step.stalled[elbow] {
                        stalled_at.get_or_insert(t);
                        commanded.push((t, step.q[elbow], step.qdot[elbow]));
                    } else {
                        assert!(
                            stalled_at.is_none(),
                            "{push:?} at {dt} s a tick: released at {t:.3} s while the hand \
                             still asks that way"
                        );
                    }
                    t < 10.0
                },
            );
            let stalled_at =
                stalled_at.unwrap_or_else(|| panic!("{push:?} at {dt}: the held elbow stalled"));
            assert!(
                stalled_at <= STALL.as_secs_f64() + 0.6,
                "{push:?} at {dt}: stalled at {stalled_at:.2} s"
            );
            // From the stall on, the command never leaves where the elbow stopped: not by the
            // gap, not by a sliver, and it stands.
            for (t, elbow, speed) in commanded {
                assert!(
                    elbow == stopped_at && speed == 0.0,
                    "{push:?} at {dt}: at {t:.3} s commanded {elbow} at {speed} rad/s against \
                     its stop {stopped_at}"
                );
            }
        }
    }
}

/// A hand target that jumps, as tracking regained or a network gap resumed makes it, to where
/// a free arm would still drive the elbow into its stop keeps the elbow stalled: the solve's
/// first ticks toward a jumped target ask the elbow back a little while the rest of the arm
/// catches up, which is not the hand turning back. (A jump whose free path itself first draws
/// the elbow back past `STALL_RELEASE`, [0.06, 0, 0.06] at 250 Hz: 11 mm, is a release, and
/// what follows pushes the stop as a fresh contact does, at most the reference gap. Since the
/// approach closes on the full acceleration caps of the joints that move (#243, 2026-11-05: no
/// longer paced by the held torso or the stalled elbow itself), [0.04, 0, 0.03] is one too, and
/// so is [0.02, 0, 0.01] at 250 and 500 Hz: its first two ticks ask the elbow back 7.2 and
/// 5.6 mrad, 12.8 past `STALL_RELEASE`; at 100 Hz it keeps the stall. Those releases are held to
/// the gap by `a_jump_that_releases_the_stall_pushes_no_further_than_the_reference_gap`.)
#[test]
fn a_jumped_target_that_still_drives_into_the_stop_keeps_the_stall() {
    // Each, from Ready, drives a free elbow 0.05 to 0.07 rad into the stop.
    let jumps = [[0.0, 0.0, -0.01], [0.02, 0.0, 0.01]];
    let turn = STALL.as_secs_f64() + 1.5;
    for dt in RATES {
        for jump in jumps {
            if dt < 0.01 && jump == [0.02, 0.0, 0.01] {
                continue;
            }
            let mut stalled = false;
            hold_the_elbow(
                dt,
                |t| if t < turn { INTO } else { jump },
                |t, elbow, step| {
                    if t >= turn {
                        assert!(
                            step.stalled[elbow],
                            "{jump:?} at {dt}: released at {:.3} s after the jump",
                            t - turn
                        );
                    }
                    stalled |= step.stalled[elbow];
                    t < turn + 3.0
                },
            );
            assert!(stalled, "{jump:?} at {dt}: stalled before the jump");
        }
    }
}

/// A jump whose first ticks ask the stalled elbow back past `STALL_RELEASE` releases it, and the
/// push that follows is a fresh contact's: at every rate the elbow is commanded no further past
/// where it stopped than the reference gap, the bound every contact keeps. Measured at #243's
/// faster approach: 0.052 rad for [0.02, 0, 0.01], 0.060 for [0.04, 0, 0.03] and 0.041 for
/// [0.06, 0, 0.06].
#[test]
fn a_jump_that_releases_the_stall_pushes_no_further_than_the_reference_gap() {
    let turn = STALL.as_secs_f64() + 1.5;
    for dt in RATES {
        for jump in [[0.02, 0.0, 0.01], [0.04, 0.0, 0.03], [0.06, 0.0, 0.06]] {
            let mut stalled = false;
            let mut deepest = f64::INFINITY;
            let stopped_at = hold_the_elbow(
                dt,
                |t| if t < turn { INTO } else { jump },
                |t, elbow, step| {
                    stalled |= step.stalled[elbow];
                    if t >= turn {
                        deepest = deepest.min(step.q[elbow]);
                    }
                    t < turn + 3.0
                },
            );
            assert!(stalled, "{jump:?} at {dt}: stalled before the jump");
            assert!(
                stopped_at - deepest <= REFERENCE_GAP + 1e-9,
                "{jump:?} at {dt}: commanded {:.4} rad past its stop",
                stopped_at - deepest
            );
        }
    }
}

/// A stalled joint lets go within 10 ms of the hand turning back (one tick at 100 Hz), at every rate, starts
/// from rest within its acceleration cap, and moves away from what stopped it.
#[test]
fn a_stall_lets_go_as_soon_as_the_hand_turns_back() {
    let config = TeleopConfig::parse(include_str!("fixtures/static-teleop-config.json"))
        .expect("the station's solve config");
    let accel = config.accel["left_elbow_pitch_joint"];
    let turn = STALL.as_secs_f64() + 1.5;
    for dt in RATES {
        let mut stalled_before = false;
        let mut released = None;
        let mut speed = 0.0;
        let mut last = f64::NAN;
        let stopped_at = hold_the_elbow(
            dt,
            |t| if t < turn { INTO } else { [0.03, 0.0, 0.04] },
            |t, elbow, step| {
                if t < turn {
                    stalled_before = step.stalled[elbow];
                } else if !step.stalled[elbow] {
                    released.get_or_insert(t - turn);
                }
                let v = step.qdot[elbow];
                if t >= turn {
                    assert!(
                        (v - speed).abs() <= accel * dt * (1.0 + 1e-6),
                        "at {dt}: the elbow's speed jumped {speed} to {v} rad/s at {t:.3} s"
                    );
                }
                speed = v;
                last = step.q[elbow];
                t < turn + 0.5
            },
        );
        assert!(
            stalled_before,
            "at {dt}: stalled before the hand turns back"
        );
        let released = released.unwrap_or_else(|| panic!("at {dt}: released"));
        assert!(
            released <= 0.01,
            "at {dt}: released {released:.3} s after the hand turned back"
        );
        assert!(
            last - stopped_at > 0.01,
            "at {dt}: moved back {} rad",
            last - stopped_at
        );
    }
}

/// How the robot follows its commands in [`least_clearance`].
#[derive(Clone, Copy, Debug)]
enum Follower {
    /// Reaches each command exactly, this many ticks late.
    Late(usize),
    /// A PD on each command this many ticks late (natural frequency rad/s, damping ratio),
    /// as the motors of `follow_lag.rs`: act-sim-like (9.5, 0.2) rings past its commands.
    Pd(usize, f64, f64),
}

/// The least clearance, metres, where the robot really is, from 1.5 s after the left elbow
/// first stalls on a stop (when `stopped`) to 2.5 s on, the pair, and the right arm's sharpest
/// turn as a multiple of its acceleration cap: `case` "reach" sends the right gripper to where
/// the left one really is, "box" sweeps the left hand inward past a keep-out box beside its
/// forearm. The robot is `follower`, its left elbow never past the stop; it is measured where
/// it is, each reading off by up to `noise` either way.
fn least_clearance(
    dt: f64,
    case: &str,
    stopped: bool,
    follower: Follower,
    noise: f64,
    glitch: Option<(&str, f64)>,
) -> (f64, String, String, f64, u32) {
    let (clear, a, b, lurch, relaxed, _) =
        least_clearance_at(dt, case, stopped, follower, noise, glitch, None);
    (clear, a, b, lurch, relaxed)
}

/// [`least_clearance`] with both hands' tool points held to `tool_speed` m/s, and the
/// fastest either hand's commanded tool point moved in a tick, m/s.
#[allow(clippy::too_many_lines)] // one scene, one follower, one loop
fn least_clearance_at(
    dt: f64,
    case: &str,
    stopped: bool,
    follower: Follower,
    noise: f64,
    glitch: Option<(&str, f64)>,
    tool_speed: Option<f64>,
) -> (f64, String, String, f64, u32, f64) {
    let mut config = TeleopConfig::parse(include_str!("fixtures/static-teleop-config.json"))
        .expect("the station's solve config");
    let ready: BTreeMap<String, f64> =
        serde_json::from_str(include_str!("fixtures/static-ready.json")).expect("ready");
    let probe = Teleop::new(static_files().urdf, static_files().collision, &config).expect("solve");
    let rest: Vec<f64> = probe
        .model()
        .axes()
        .iter()
        .map(|a| ready.get(&a.name).copied().unwrap_or(0.0))
        .collect();
    let link = |name: &str| {
        probe
            .model()
            .links()
            .iter()
            .position(|l| l == name)
            .expect(name)
    };
    if case == "box" {
        // Beside the forearm, where the left hand's sweep inward carries it.
        let f = probe.model().poses(&rest).links[link("left_forearm_yaw_link")].t;
        config.obstacles = vec![[
            f[0] - 0.06,
            f[1] - 0.16,
            f[2] - 0.06,
            f[0] + 0.06,
            f[1] - 0.09,
            f[2] + 0.06,
        ]];
    }
    let left_tcp = link("left_gripper_tcp");
    let mut solve =
        Teleop::new(static_files().urdf, static_files().collision, &config).expect("solve");
    solve.set_deadline(std::time::Duration::from_secs(3600));
    let elbow = index(&solve, "left_elbow_pitch_joint");
    let (left0, right0) = (tcp(&solve, &rest, 0), tcp(&solve, &rest, 1));
    let stop_at = rest[elbow];
    let available = vec![true; rest.len()];
    let mut q = rest.clone();
    // The commands the follower has yet to reach, oldest first.
    let (Follower::Late(lag) | Follower::Pd(lag, ..)) = follower;
    let mut sent = std::collections::VecDeque::from(vec![rest.clone(); lag + 1]);
    let mut real = rest.clone();
    let mut speed = vec![0.0; rest.len()];
    // A reading's jitter, uniform within `noise`, the same every run.
    let mut state = 0x2545_f491_4f6c_dd1d_u64;
    let mut jitter = move || {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        #[allow(clippy::cast_precision_loss)] // 53 bits are plenty
        let unit = (state >> 11) as f64 / (1_u64 << 53) as f64;
        noise * 2.0f64.mul_add(unit, -1.0)
    };
    let turn = STALL.as_secs_f64() + 1.5;
    let mut least = (f64::INFINITY, String::new(), String::new());
    let (mut before, mut lurch, mut relaxed) = (rest.clone(), 0.0_f64, 0_u32);
    let caps = solve.ik().caps().accel.clone();
    let arms: Vec<usize> = solve
        .model()
        .axes()
        .iter()
        .enumerate()
        .filter(|(_, a)| {
            (a.name.starts_with("right_") || a.name.starts_with("left_") || a.name == "torso_joint")
                && !a.name.contains("finger")
        })
        .map(|(axis, _)| axis)
        .collect();
    let mut was_stalled = vec![false; rest.len()];
    let mut fastest = 0.0_f64;
    solve.reset();
    for tick in 0_u32.. {
        let t = f64::from(tick) * dt;
        if t > turn + 2.5 {
            break;
        }
        // One reading off by the glitch, half a second after the turn.
        let glitched = glitch.and_then(|(joint, by)| {
            ((t - turn - 0.5).abs() < dt / 2.0).then(|| (index(&solve, joint), by))
        });
        let measured: Vec<Option<f64>> = real
            .iter()
            .enumerate()
            .map(|(axis, at)| {
                let off = glitched
                    .filter(|(glitched, _)| *glitched == axis)
                    .map_or(0.0, |g| g.1);
                Some(at + jitter() + off)
            })
            .collect();
        let inward = if case == "box" && t >= turn {
            -0.25 * ((t - turn) / 2.0).min(1.0)
        } else {
            0.0
        };
        let mut targets = Targets {
            tcp: sx_embodiment_ik::teleop::hands([
                Some(Pose {
                    translation_m: [0, 1, 2]
                        .map(|k| left0.translation_m[k] + [INTO[0], inward, INTO[2]][k]),
                    rotation: left0.rotation,
                }),
                None,
            ]),
            ..Targets::default()
        };
        targets.tool_speed = [tool_speed.map(linear); MAX_HANDS];
        if case == "reach" && t >= turn {
            targets.tcp[1] = Some(Pose {
                translation_m: solve.model().poses(&real).links[left_tcp].t,
                rotation: right0.rotation,
            });
        }
        let step = solve
            .step(&q, &measured, &available, &targets, dt)
            .expect("a step");
        relaxed += u32::from(step.solve == Solve::Relaxed);
        // A joint stalling or let go jumps its command to where it stands: no motion of the arm.
        let stall_change = arms
            .iter()
            .any(|&axis| step.stalled[axis] != was_stalled[axis]);
        // How far past its acceleration cap any arm or torso joint's command turned this tick
        // (a stalled joint's jump to where it stands, or its release, is not a turn).
        for axis in arms.iter().copied() {
            let turned = (step.q[axis] - q[axis]) - (q[axis] - before[axis]);
            let stall_change = step.stalled[axis] || was_stalled[axis];
            was_stalled[axis] = step.stalled[axis];
            if caps[axis].is_finite() && caps[axis] > 0.0 && t >= turn && !stall_change {
                lurch = lurch.max(turned.abs() / (caps[axis] * dt * dt));
            }
        }
        before.copy_from_slice(&q);
        q.copy_from_slice(&step.q);
        for hand in 0..2 {
            let (from, to) = (tcp(&solve, &before, hand), tcp(&solve, &q, hand));
            let moved = (0..3)
                .map(|k| (to.translation_m[k] - from.translation_m[k]).powi(2))
                .sum::<f64>()
                .sqrt();
            if tick > 0 && !stall_change {
                fastest = fastest.max(moved / dt);
            }
        }
        sent.push_back(q.clone());
        let command = sent.pop_front().expect("a command");
        match follower {
            Follower::Late(_) => real = command,
            Follower::Pd(_, omega, zeta) => {
                // Ten substeps of the motor over the tick.
                let h = dt / 10.0;
                for _ in 0..10 {
                    for ((at, v), goal) in real.iter_mut().zip(&mut speed).zip(&command) {
                        let accel = omega * omega * (goal - *at) - 2.0 * zeta * omega * *v;
                        *v += accel * h;
                        *at += *v * h;
                    }
                    if stopped && real[elbow] < stop_at {
                        real[elbow] = stop_at;
                        speed[elbow] = 0.0;
                    }
                }
            }
        }
        if stopped {
            real[elbow] = real[elbow].max(stop_at);
        }
        if t >= turn {
            let c = solve.ik().clearance(&real);
            if c.0 < least.0 {
                least = c;
            }
        }
    }
    (least.0, least.1, least.2, lurch, relaxed, fastest)
}

/// How far past its speed a tool may be commanded where a joint at its acceleration cap stops
/// the shortening: the speed's fixed faces' furthest corner (1.128) and the linearisation.
const WITHIN_A_CORNER: f64 = 1.2;

/// The collision margin less a millimetre: a step's linearisation.
const MARGIN_WITHIN_A_MILLIMETRE: f64 = 0.009;
/// A command turns no harder than twice its acceleration cap, a window's most (main d41fcf2: up
/// to 23x with these followers; #207: 94x the torso, 155x a shoulder, embodiments#208).
const WITHIN_THE_CAP: f64 = 2.05;

const CASES: [(&str, bool); 4] = [
    ("reach", true),
    ("box", true),
    ("reach", false),
    ("box", false),
];

/// Every case at `rates`, each of `followers`, its readings exact and jittering by
/// [`READING_JITTER`], keeps `clear_m` metres where the robot really is, and turns no arm or
/// torso joint's command harder than `turn` times its acceleration cap.
fn keeps(rates: &[f64], followers: &[Follower], clear_m: f64, turn: f64) {
    // Each case on its own thread: a debug build runs them all in the time of the longest.
    std::thread::scope(|scope| {
        let mut runs = Vec::new();
        for &dt in rates {
            for (case, stopped) in CASES {
                for &follower in followers {
                    for noise in [0.0, READING_JITTER] {
                        runs.push(scope.spawn(move || {
                            let got = least_clearance(dt, case, stopped, follower, noise, None);
                            (dt, case, stopped, follower, noise, got)
                        }));
                    }
                }
            }
        }
        for run in runs {
            let (dt, case, stopped, follower, noise, (clear, a, b, lurch, _)) =
                run.join().expect("a case");
            assert!(
                clear >= clear_m && lurch <= turn,
                "{case} at {dt} s, stop {stopped}, {follower:?}, noise {noise}: {a} and {b} {clear} m apart, turned {lurch}x a cap"
            );
        }
    });
}

/// A pair is kept where the robot really is, a joint pushing a stop or a follower behind its
/// command alike, at the static body's 50 Hz, the 90 Hz its sessions ran at, and 100 Hz: a
/// follower 0, 2 and 4 ticks late (the Spark's arm joints trail their commands 26-63 ms, its
/// neck 80-140 ms; its 2026-10-27..30 journals) and a stiff PD, on time and two ticks late.
/// Planned from the command with the gap clamped onto it, three ticks of lag at 50 Hz brought
/// the grippers to -41 mm with the left elbow on a stop (d41fcf2).
#[test]
fn a_pushing_arm_keeps_its_pairs_clear_where_it_really_is() {
    keeps(
        &[0.02, 0.011, 0.01],
        &[
            Follower::Late(0),
            Follower::Late(2),
            Follower::Late(4),
            Follower::Pd(0, 30.0, 0.7),
            Follower::Pd(2, 30.0, 0.7),
        ],
        MARGIN_WITHIN_A_MILLIMETRE,
        WITHIN_THE_CAP,
    );
}

/// The same at 250 and 500 Hz.
#[test]
fn a_pushing_arm_keeps_its_pairs_clear_at_faster_rates() {
    keeps(
        &[0.004, 0.002],
        &[
            Follower::Late(0),
            Follower::Late(2),
            Follower::Pd(0, 30.0, 0.7),
        ],
        MARGIN_WITHIN_A_MILLIMETRE,
        WITHIN_THE_CAP,
    );
}

/// An underdamped follower (act-sim-like, zeta 0.2, and 0.1), on time or a few ticks late,
/// rings past its commands and is kept off the other arm and the box: 7.7 mm at worst
/// (main d41fcf2: 62 mm into the other gripper; without its measured speed counted, 5.1 mm at
/// zeta 0.2 and 46 mm in at 0.1, embodiments#208). Its turns are not bounded here: a ringing
/// arm's command turns as main's does.
#[test]
fn an_underdamped_follower_never_touches() {
    keeps(
        &[0.02, 0.011, 0.01],
        &[
            Follower::Pd(0, 9.5, 0.2),
            Follower::Pd(1, 9.5, 0.2),
            Follower::Pd(3, 9.5, 0.2),
            Follower::Pd(0, 9.5, 0.1),
            Follower::Pd(1, 9.5, 0.1),
        ],
        0.007,
        f64::INFINITY,
    );
}

/// One bad reading turns no arm or torso joint harder than twice its acceleration cap, at
/// 90, 250 and 500 Hz: the idle right arm's elbow or the torso read 0.15 / 0.1 rad off for one
/// tick while the left hand sweeps past the box, and the left elbow 0.05 rad off on its stop
/// while the right hand reaches for the left. Taken as it came, the idle elbow's reference
/// jumped 342x its cap and a reaching shoulder turned 139x (embodiments#210, 4ea9e84); now a
/// jump no follower makes waits for the next reading to confirm it.
#[test]
fn a_single_bad_reading_moves_nothing() {
    std::thread::scope(|scope| {
        let mut runs = Vec::new();
        for dt in [0.011, 0.004, 0.002] {
            for (case, glitch) in [
                ("box", ("right_elbow_pitch_joint", -0.15)),
                ("box", ("torso_joint", 0.1)),
                ("reach", ("left_elbow_pitch_joint", 0.05)),
            ] {
                for follower in [Follower::Late(1), Follower::Pd(0, 9.5, 0.2)] {
                    runs.push(scope.spawn(move || {
                        let got =
                            least_clearance(dt, case, true, follower, READING_JITTER, Some(glitch));
                        (dt, case, glitch, follower, got.3)
                    }));
                }
            }
        }
        for run in runs {
            let (dt, case, glitch, follower, turned) = run.join().expect("a case");
            assert!(
                turned <= WITHIN_THE_CAP,
                "{case} {glitch:?} at {dt} s, {follower:?}: turned {turned}x a cap"
            );
        }
    });
}

/// A collision row no step inside the acceleration caps keeps widens no cap up front: the
/// solve finds no step, and the elastic retry keeps the rows as nearly as the caps allow, and
/// says so (`Solve::Relaxed`). Underdamped followers that ring into the box and the other hand
/// turned 7-121x a cap with the row's axes widened to their whole range (4ea9e84;
/// embodiments#210, #211). Since the null-space smoothness (`Settings::smoothness`,
/// 2026-11-05) these five keep every row inside the caps (17 relaxed steps before, none after)
/// and the margin: least clearance 10.8-15.1 mm (10.6-13.7 before). That moves where rows give
/// way rather than removing it (a 280-case grid: 86 -> 91 cases with a relaxed step, 307 -> 289
/// steps, least clearance 10.15 -> 10.17 mm); the elastic retry's own coverage is
/// `a_pushing_arm_keeps_its_pairs_clear_*` and `a_single_bad_reading_moves_nothing`, which fail
/// without it.
#[test]
fn a_row_the_caps_cannot_keep_widens_no_cap() {
    std::thread::scope(|scope| {
        let runs: Vec<_> = [
            (0.002, "box", Follower::Pd(0, 9.5, 0.1), 0.0),
            (0.004, "reach", Follower::Pd(0, 9.5, 0.15), 0.0),
            (0.011, "reach", Follower::Pd(1, 9.5, 0.1), READING_JITTER),
            // With the approach paced by its room (`Settings::approach_time_s`) the three above
            // keep their rows inside the caps; these two still need more.
            (0.002, "reach", Follower::Pd(0, 9.5, 0.1), 0.0),
            (0.02, "reach", Follower::Pd(3, 9.5, 0.1), READING_JITTER),
        ]
        .into_iter()
        .map(|(dt, case, follower, noise)| {
            scope.spawn(move || {
                let got = least_clearance(dt, case, true, follower, noise, None);
                (dt, case, follower, got.0, got.3)
            })
        })
        .collect();
        for run in runs {
            let (dt, case, follower, clear, turned) = run.join().expect("a case");
            assert!(
                turned <= WITHIN_THE_CAP,
                "{case} at {dt} s, {follower:?}: turned {turned}x a cap"
            );
            assert!(
                clear >= sx_embodiment_ik::Settings::default().collision_margin_m,
                "{case} at {dt} s, {follower:?}: {clear} m clear, inside the margin"
            );
        }
    });
}

/// A tool speed never shortens a step past a row that asks its pair to open: shortened, then
/// held for breaking it, an underdamped follower's step broke such rows by up to 26 mm and came
/// within 3.0 mm of the box (refute of embodiments 885f73b; 8.6 mm without the tool speed);
/// shortened past it without being held, 7.0-7.9 mm at 100 and 500 Hz (its second refute).
/// Nor does a row give the tool its joints' speed: with the tool's speed only a shortening
/// after the solve, a row asking a lagging arm's command back moved it at up to 1.16 m/s
/// against 0.2 here (act-sim's 1 m/s burst, 2026-11-04). Held as a cap in the solve, the most
/// is 0.232: within the speed but where a joint at its acceleration cap stops the shortening
/// of a step the speed's faces let through at a corner.
#[test]
fn a_tool_speed_never_shortens_a_step_past_a_row() {
    std::thread::scope(|scope| {
        let mut runs = Vec::new();
        for dt in [0.02, 0.011, 0.01, 0.002] {
            for case in ["box", "reach"] {
                for follower in [Follower::Pd(0, 9.5, 0.1), Follower::Pd(1, 9.5, 0.1)] {
                    for (tool, noise) in [
                        (0.05, READING_JITTER),
                        (0.2, READING_JITTER),
                        (0.05, 0.0),
                        (0.2, 0.0),
                    ] {
                        runs.push(scope.spawn(move || {
                            let got = least_clearance_at(
                                dt,
                                case,
                                true,
                                follower,
                                noise,
                                None,
                                Some(tool),
                            );
                            (dt, case, follower, tool, got)
                        }));
                    }
                }
            }
        }
        for run in runs {
            let (dt, case, follower, tool, (clear, a, b, _, _, fastest)) =
                run.join().expect("a case");
            println!(
                "{case} at {dt} s, {follower:?}, tool {tool} m/s: {a} and {b} {clear} m, \
                 tool at {fastest} m/s"
            );
            assert!(
                clear >= 0.0085,
                "{case} at {dt} s, {follower:?}, tool {tool} m/s: {a} and {b} {clear} m apart"
            );
            assert!(
                fastest <= tool * WITHIN_A_CORNER,
                "{case} at {dt} s, {follower:?}: tool at {fastest} m/s against {tool}"
            );
        }
    });
}

/// The least clearance and the right arm's sharpest turn against its acceleration cap, every
/// rate, case, follower and jitter: `cargo test --release -p sx-embodiment-ik --test teleop
/// clearance_table -- --ignored --nocapture`.
#[test]
#[ignore = "prints the clearance table"]
fn clearance_table() {
    let followers = [
        Follower::Late(0),
        Follower::Late(1),
        Follower::Late(2),
        Follower::Late(3),
        Follower::Late(4),
        Follower::Pd(0, 9.5, 0.2),
        Follower::Pd(1, 9.5, 0.2),
        Follower::Pd(3, 9.5, 0.2),
        Follower::Pd(0, 9.5, 0.15),
        Follower::Pd(0, 9.5, 0.1),
        Follower::Pd(1, 9.5, 0.1),
        Follower::Pd(0, 30.0, 0.7),
        Follower::Pd(2, 30.0, 0.7),
    ];
    std::thread::scope(|scope| {
        let mut runs = Vec::new();
        for dt in [0.02, 0.011, 0.01, 0.004, 0.002] {
            for (case, stopped) in CASES {
                for follower in followers {
                    for noise in [0.0, 0.001] {
                        runs.push(scope.spawn(move || {
                            let (c, a, b, lurch, _) = least_clearance(dt, case, stopped, follower, noise, None);
                            format!("TABLE dt={dt} {case} stop={stopped} {follower:?} noise={noise}: {:.1} mm ({a} / {b}) accel x{lurch:.1}", c * 1e3)
                        }));
                    }
                }
            }
        }
        for run in runs {
            println!("{}", run.join().expect("a case"));
        }
    });
}

/// A tool speed bounding only the tool point's motion, `m_s`; its turn is the joints' to bound.
fn linear(m_s: f64) -> ToolSpeed {
    ToolSpeed {
        m_s,
        rad_s: f64::INFINITY,
    }
}

#[test]
fn elbow_deadband_crossing_has_no_step_snap() {
    let mut solve = teleop();
    solve.set_input_filter(None);
    solve.set_target_shaping(false);
    let mut q = start(&solve);
    let width = q.len();
    let available = vec![true; width];
    let measured: Vec<Option<f64>> = q.iter().copied().map(Some).collect();
    let initial = solve.tool_poses(&q);
    let left_pose = initial[0].expect("left pose");
    let mut prev_weight = 0.0_f64;
    let mut max_weight_step_deadband = 0.0_f64;
    let mut max_weight_step_expiry = 0.0_f64;
    let mut decayed_weight = f64::INFINITY;
    let mut post_expiry_weight = 0.0_f64;

    solve.reset();
    // Phase 1 (0..15): elbow outside deadband (radius 0.15 m in the shoulder-wrist z=0.4 plane).
    // Phase 2 (15..45): elbow drops to 0.01 m inside the 0.04 m deadband and decays toward zero.
    // Phase 3 (45..85): arm disappears past ARM_HOLD_S (0.25 s), engaging ELBOW_PRIOR smoothly.
    for tick in 0..85 {
        let arm = if tick < 45 {
            let elbow_offset = if tick < 15 { 0.15 } else { 0.01 };
            Some(sx_embodiment_ik::teleop::OperatorArm {
                shoulder_m: [0.0, 0.2, 0.4],
                elbow_m: [0.2, 0.2 + elbow_offset, 0.4],
                wrist_m: [0.4, 0.2, 0.4],
            })
        } else {
            None
        };
        let targets = Targets {
            tcp: sx_embodiment_ik::teleop::hands([Some(left_pose), None]),
            arm: sx_embodiment_ik::teleop::hands([arm, None]),
            ..Targets::default()
        };
        let step = solve
            .step(&q, &measured, &available, &targets, DT)
            .expect("step");
        assert_eq!(step.solve, Solve::Solved);
        q.copy_from_slice(&step.q);

        let weight = solve.ik().elbow_aim()[0].map_or(0.0, |aim| aim.weight);
        if (15..45).contains(&tick) {
            max_weight_step_deadband = max_weight_step_deadband.max((weight - prev_weight).abs());
            decayed_weight = decayed_weight.min(weight);
        } else if tick >= 45 {
            max_weight_step_expiry = max_weight_step_expiry.max((weight - prev_weight).abs());
            post_expiry_weight = post_expiry_weight.max(weight);
        }
        prev_weight = weight;
    }
    let blend = 1.0 - (-DT / 0.038_69).exp();
    assert!(
        decayed_weight < 1e-3,
        "deadband decay never reached < 1e-3: {decayed_weight}"
    );
    assert!(
        post_expiry_weight > 0.5,
        "ELBOW_PRIOR never re-engaged after ARM_HOLD_S expiry: {post_expiry_weight}"
    );
    // Past deadband weight ~0.2037 at 0.15 m: instant drop would step ~0.20 (vs ~blend * 0.20).
    assert!(
        max_weight_step_deadband <= blend * 0.35,
        "deadband entry snapped elbow weight by {max_weight_step_deadband:.4}"
    );
    // Re-engaging ELBOW_PRIOR (weight 2.0) must ramp from 0.0 (~blend * 2.0 <= 0.5), not jump to 2.0.
    assert!(
        max_weight_step_expiry <= blend * 2.5,
        "ARM_HOLD_S expiry snapped ELBOW_PRIOR weight by {max_weight_step_expiry:.4}"
    );

    // Engaging straight inside the deadband, then losing the arm past ARM_HOLD_S, also ramps.
    let mut solve_in = teleop();
    solve_in.set_input_filter(None);
    solve_in.set_target_shaping(false);
    let mut q_in = start(&solve_in);
    let mut prev_w_in = 0.0_f64;
    let mut max_step_in = 0.0_f64;
    let mut post_in_weight = 0.0_f64;
    solve_in.reset();
    for tick in 0..50 {
        let arm = (tick < 10).then_some(sx_embodiment_ik::teleop::OperatorArm {
            shoulder_m: [0.0, 0.2, 0.4],
            elbow_m: [0.2, 0.2 + 0.01, 0.4],
            wrist_m: [0.4, 0.2, 0.4],
        });
        let targets = Targets {
            tcp: sx_embodiment_ik::teleop::hands([Some(left_pose), None]),
            arm: sx_embodiment_ik::teleop::hands([arm, None]),
            ..Targets::default()
        };
        let step = solve_in
            .step(&q_in, &measured, &available, &targets, DT)
            .expect("step");
        assert_eq!(step.solve, Solve::Solved);
        q_in.copy_from_slice(&step.q);
        let w = solve_in.ik().elbow_aim()[0].map_or(0.0, |aim| aim.weight);
        if tick >= 10 {
            max_step_in = max_step_in.max((w - prev_w_in).abs());
            post_in_weight = post_in_weight.max(w);
        }
        prev_w_in = w;
    }
    assert!(post_in_weight > 0.5);
    assert!(
        max_step_in <= blend * 2.5,
        "deadband-engage expiry snapped ELBOW_PRIOR weight by {max_step_in:.4}"
    );
}

/// Cross the shoulder-wrist line before the old aim has decayed, then hold on the new side.
#[test]
fn the_elbow_reacquires_the_opposite_side_without_a_jump_in_its_weighted_aim() {
    use sx_embodiment_ik::teleop::{ELBOW_FILTER_S, OperatorArm, hands};

    let blend = 1.0 - (-DT / ELBOW_FILTER_S).exp();
    for (side, skew_m) in [(1.0, 0.0), (-1.0, 1e-7)] {
        let mut solve = teleop();
        solve.set_input_filter(None);
        solve.set_target_shaping(false);
        let mut q = start(&solve);
        let available = vec![true; q.len()];
        let hand = solve.tool_poses(&q)[0].expect("left tool");
        let mut previous = [0.0; 3];
        let mut initial_weight = 0.0;
        for tick in 0..125_u32 {
            let y = (0.15 - 0.01 * f64::from(tick.saturating_sub(25))).max(-0.15);
            let targets = Targets {
                tcp: hands([Some(hand), None]),
                arm: hands([
                    Some(OperatorArm {
                        shoulder_m: [0.0, 0.0, 0.4],
                        elbow_m: [0.2, side * y, 0.4 + skew_m],
                        wrist_m: [0.4, 0.0, 0.4],
                    }),
                    None,
                ]),
                ..Targets::default()
            };
            let measured = q.iter().copied().map(Some).collect::<Vec<_>>();
            let step = solve
                .step(&q, &measured, &available, &targets, DT)
                .expect("step");
            q.copy_from_slice(&step.q);
            let aim = solve.ik().elbow_aim()[0];
            let weighted = aim.map_or([0.0; 3], |a| a.direction.map(|x| a.weight * x));
            if tick == 24 {
                initial_weight = aim.expect("initial elbow aim").weight;
                assert!(side * weighted[1] > 0.9 * initial_weight);
            }
            if tick >= 25 {
                let change = (0..3)
                    .map(|k| (weighted[k] - previous[k]).powi(2))
                    .sum::<f64>()
                    .sqrt();
                assert!(
                    change <= 2.0 * blend * initial_weight + 1e-8,
                    "elbow aim jumped {change} at tick {tick}"
                );
            }
            previous = weighted;
        }
        assert!(
            side * previous[1] < -0.9 * initial_weight,
            "elbow remained on the old side or lost its weight: {previous:?}"
        );
    }
}

fn project_null(rows: &[Vec<f64>], vector: &[f64]) -> Vec<f64> {
    let row_count = rows.len();
    let mut gram = vec![vec![0.0; row_count]; row_count];
    for i in 0..row_count {
        for j in 0..row_count {
            gram[i][j] = rows[i].iter().zip(&rows[j]).map(|(x, y)| x * y).sum();
        }
        gram[i][i] += 1e-10;
    }
    let mut rhs: Vec<f64> = rows
        .iter()
        .map(|row| row.iter().zip(vector).map(|(x, y)| x * y).sum())
        .collect();
    for j in 0..row_count {
        let mut diag = gram[j][j];
        for &entry in &gram[j][..j] {
            diag -= entry * entry;
        }
        let diag = diag.max(1e-18).sqrt();
        gram[j][j] = diag;
        for i in (j + 1)..row_count {
            let dot: f64 = gram[i][..j]
                .iter()
                .zip(&gram[j][..j])
                .map(|(a, b)| a * b)
                .sum();
            gram[i][j] = (gram[i][j] - dot) / diag;
        }
    }
    for i in 0..row_count {
        for col in 0..i {
            rhs[i] -= gram[i][col] * rhs[col];
        }
        rhs[i] /= gram[i][i];
    }
    for i in (0..row_count).rev() {
        for col in (i + 1)..row_count {
            rhs[i] -= gram[col][i] * rhs[col];
        }
        rhs[i] /= gram[i][i];
    }
    let mut projected = vector.to_vec();
    for (row, &coeff) in rows.iter().zip(&rhs) {
        for (out, &entry) in projected.iter_mut().zip(row) {
            *out -= entry * coeff;
        }
    }
    projected
}

fn left_arm_jacobian(
    body: &sx_embodiment_ik::Body,
    q: &[f64],
    left_limb: usize,
    left_cols: &[usize],
) -> Vec<Vec<f64>> {
    let step_h = 1e-6;
    let mut rows = vec![vec![0.0; left_cols.len()]; 6];
    let mut moved = q.to_vec();
    for (col_idx, &axis) in left_cols.iter().enumerate() {
        moved[axis] = q[axis] + step_h;
        let plus = body.model().poses(&moved);
        moved[axis] = q[axis] - step_h;
        let minus = body.model().poses(&moved);
        moved[axis] = q[axis];
        let pose_plus = body.frame(&plus, left_limb);
        let pose_minus = body.frame(&minus, left_limb);
        for (axis_idx, row) in rows.iter_mut().enumerate().take(3) {
            row[col_idx] = (pose_plus.t[axis_idx] - pose_minus.t[axis_idx]) / (2.0 * step_h);
        }
        let mut rot_delta = [[0.0; 3]; 3];
        for (row_idx, delta_row) in rot_delta.iter_mut().enumerate() {
            for (inner_idx, entry) in delta_row.iter_mut().enumerate() {
                *entry = (0..3)
                    .map(|dim| pose_plus.r[row_idx][dim] * pose_minus.r[inner_idx][dim])
                    .sum();
            }
        }
        let omega = [
            rot_delta[2][1] - rot_delta[1][2],
            rot_delta[0][2] - rot_delta[2][0],
            rot_delta[1][0] - rot_delta[0][1],
        ];
        for (axis_idx, &omega_comp) in omega.iter().enumerate() {
            rows[3 + axis_idx][col_idx] = 0.15 * omega_comp / 2.0 / (2.0 * step_h);
        }
    }
    rows
}

#[allow(clippy::cast_precision_loss)]
fn mixed_null_rms_jerk(
    body: &sx_embodiment_ik::Body,
    history: &[Vec<f64>],
    left_limb: usize,
    left_cols: &[usize],
    active_len: usize,
    tick_dt: f64,
) -> f64 {
    let dt3 = tick_dt * tick_dt * tick_dt;
    let mut null_jerk_sq = 0.0_f64;
    let mut sample_count = 0usize;
    for win in 3..active_len {
        let j_left = left_arm_jacobian(body, &history[win], left_limb, left_cols);
        let third_diff: Vec<f64> = left_cols
            .iter()
            .map(|&col| {
                (history[win][col] - 3.0 * history[win - 1][col] + 3.0 * history[win - 2][col]
                    - history[win - 3][col])
                    / dt3
            })
            .collect();
        let null = project_null(&j_left, &third_diff);
        null_jerk_sq += null.iter().map(|val| val * val).sum::<f64>();
        sample_count += 1;
    }
    (null_jerk_sq / (sample_count as f64)).sqrt()
}

#[allow(clippy::cast_precision_loss, clippy::too_many_lines)]
fn run_mixed_session_with_pace(
    smoothness: f64,
    tick_dt: f64,
    release_right: bool,
    sweep_left: bool,
    pace_right: bool,
) -> (f64, f64, f64, f64) {
    let mut solve = teleop();
    solve.set_input_filter(None);
    solve.set_target_shaping(release_right);
    solve.set_smoothness(smoothness);
    let mut q = start(&solve);
    let width = q.len();
    let available = vec![true; width];
    let measured: Vec<Option<f64>> = q.iter().copied().map(Some).collect();
    let initial = solve.tool_poses(&q);
    let left_pose = initial[0].expect("left pose");
    let mut right_goal = initial[1].expect("right pose");
    if !sweep_left {
        right_goal.translation_m[0] += 0.12;
    }
    let left_cols: Vec<usize> = solve
        .model()
        .axes()
        .iter()
        .enumerate()
        .filter_map(|(idx, axis)| {
            (axis.name.starts_with("left_") || (sweep_left && axis.name == "torso_joint"))
                .then_some(idx)
        })
        .collect();
    let right_cols: Vec<usize> = solve
        .model()
        .axes()
        .iter()
        .enumerate()
        .filter_map(|(idx, axis)| axis.name.starts_with("right_").then_some(idx))
        .collect();
    let torso_axis = solve
        .model()
        .axes()
        .iter()
        .position(|axis| axis.name == "torso_joint")
        .expect("torso_joint");
    let body = solve.ik().body().clone();
    let left_limb = body
        .limbs()
        .iter()
        .position(|limb| *limb == "left")
        .expect("left limb");
    let total_ticks = if tick_dt < 0.005 { 100 } else { 80 };
    let mut history: Vec<Vec<f64>> = Vec::with_capacity(total_ticks + 1);
    history.push(q.clone());
    let mut right_max_speed = 0.0_f64;
    let mut right_rest_peak_jerk = 0.0_f64;
    let mut prev_right_accel = vec![0.0_f64; right_cols.len()];
    let mut prev_right_vel = vec![0.0_f64; right_cols.len()];
    let mut right_settled_any = false;

    solve.reset();
    for tick in 0..total_ticks {
        let time_s = f64::from(u32::try_from(tick).expect("tick")) * tick_dt;
        let elbow_y = 0.35 + 0.04 * (time_s * 2.0 * std::f64::consts::PI * 9.0).sin();
        let mut tcp_left = left_pose;
        if sweep_left {
            tcp_left.translation_m[0] += 0.12 * (time_s * 2.0 * std::f64::consts::PI * 0.8).sin();
            tcp_left.translation_m[1] += 0.08 * (time_s * 2.0 * std::f64::consts::PI * 1.1).sin();
        }
        tcp_left.translation_m[1] += 0.001 * (time_s * 2.0 * std::f64::consts::PI * 10.0).sin();
        tcp_left.translation_m[2] += 0.0008 * (time_s * 2.0 * std::f64::consts::PI * 7.5).cos();
        let arm = sx_embodiment_ik::teleop::OperatorArm {
            shoulder_m: [0.0, 0.2, 0.4],
            elbow_m: [0.2, elbow_y, 0.4],
            wrist_m: [0.4, 0.2, 0.4],
        };
        let right_active = !release_right || tick < total_ticks / 2;
        let targets = Targets {
            tcp: sx_embodiment_ik::teleop::hands([
                Some(tcp_left),
                right_active.then_some(right_goal),
            ]),
            arm: sx_embodiment_ik::teleop::hands([Some(arm), None]),
            tool_speed: sx_embodiment_ik::teleop::hands([None, pace_right.then_some(linear(0.15))]),
            ..Targets::default()
        };
        let before_right = solve.tool_poses(&q)[1].expect("right pose").translation_m;
        let step = solve
            .step(&q, &measured, &available, &targets, tick_dt)
            .expect("step");
        assert_eq!(step.solve, Solve::Solved);
        q.copy_from_slice(&step.q);
        history.push(q.clone());
        for (slot, &col) in right_cols.iter().enumerate() {
            let vel = step.qdot[col];
            let accel = (vel - prev_right_vel[slot]) / tick_dt;
            if tick >= total_ticks / 2 + 2 && release_right {
                right_rest_peak_jerk =
                    right_rest_peak_jerk.max((accel - prev_right_accel[slot]).abs() / tick_dt);
            }
            prev_right_vel[slot] = vel;
            prev_right_accel[slot] = accel;
        }
        if !right_active && solve.settling() {
            right_settled_any = true;
        }
        if right_active {
            let after_right = solve.tool_poses(&q)[1].expect("right pose").translation_m;
            let dist = ((after_right[0] - before_right[0]).powi(2)
                + (after_right[1] - before_right[1]).powi(2)
                + (after_right[2] - before_right[2]).powi(2))
            .sqrt();
            right_max_speed = right_max_speed.max(dist / tick_dt);
        }
    }
    if release_right {
        assert!(
            right_settled_any,
            "release_right never entered Target::Rest settling"
        );
        assert!(
            right_rest_peak_jerk > 0.0,
            "release_right moved nothing on rest"
        );
    }

    let active_len = if release_right {
        total_ticks / 2
    } else {
        history.len()
    };
    let null_rms_jerk =
        mixed_null_rms_jerk(&body, &history, left_limb, &left_cols, active_len, tick_dt);
    let dt3 = tick_dt * tick_dt * tick_dt;
    let mut torso_sq = 0.0_f64;
    for win in 3..active_len {
        let j = (history[win][torso_axis] - 3.0 * history[win - 1][torso_axis]
            + 3.0 * history[win - 2][torso_axis]
            - history[win - 3][torso_axis])
            / dt3;
        torso_sq += j * j;
    }
    let torso_rms_jerk = (torso_sq / ((active_len - 3) as f64)).sqrt();
    (
        right_max_speed,
        null_rms_jerk,
        right_rest_peak_jerk,
        torso_rms_jerk,
    )
}

#[test]
fn mixed_tool_speed_keeps_cap_and_smooths_operator_limb() {
    let (before_speed, before_null_jerk, _, _) =
        run_mixed_session_with_pace(0.0, DT, false, false, true);
    let (after_speed, after_null_jerk, _, _) =
        run_mixed_session_with_pace(1e-4, DT, false, false, true);
    assert!(before_speed <= 0.15 + 1e-3);
    assert!(
        after_speed <= 0.15 + 1e-3,
        "right tool exceeded speed cap: {after_speed:.4} m/s"
    );
    assert!(
        after_null_jerk < before_null_jerk,
        "mixed-session smoothing did not reduce operator-arm null-space jerk: before {before_null_jerk:.2} vs after {after_null_jerk:.2}"
    );

    // The torso is shared on this sweep, including when the other hand is paced.
    let (_, n_unpaced_0, _, t_unpaced_0) = run_mixed_session_with_pace(0.0, DT, false, true, false);
    let (_, n_unpaced_1, _, t_unpaced_1) =
        run_mixed_session_with_pace(1e-4, DT, false, true, false);
    let (sweep_speed_off, n_paced_0, _, torso_off) =
        run_mixed_session_with_pace(0.0, DT, false, true, true);
    let (sweep_speed_on, sweep_null_on, _, torso_on) =
        run_mixed_session_with_pace(1e-4, DT, false, true, true);
    eprintln!(
        "unpaced null {n_unpaced_0:.2}->{n_unpaced_1:.2}, torso {t_unpaced_0:.2}->{t_unpaced_1:.2} | paced null {n_paced_0:.2}->{sweep_null_on:.2}, torso {torso_off:.2}->{torso_on:.2}"
    );
    assert!(sweep_speed_off <= 0.15 + 1e-3 && sweep_speed_on <= 0.15 + 1e-3);
    assert!(
        torso_on <= torso_off,
        "shared torso jerk regressed in mixed session: before {torso_off:.2} vs after {torso_on:.2}"
    );
    assert!(
        sweep_null_on <= n_paced_0 + 1e-6,
        "operator left null-space jerk regressed on shared-torso sweep: before {n_paced_0:.2} vs after {sweep_null_on:.2} (torso {torso_off:.2} -> {torso_on:.2})"
    );

    // Genuine Target::Rest (shaping enabled) keeps operator smoothing without spiking Rest release jerk.
    let (_, rest_off_null_jerk, rest_off_peak_jerk, _) =
        run_mixed_session_with_pace(0.0, DT, true, false, true);
    let (_, rest_on_null_jerk, rest_on_peak_jerk, _) =
        run_mixed_session_with_pace(1e-4, DT, true, false, true);
    assert!(
        rest_on_null_jerk < rest_off_null_jerk,
        "operator limb not smoothed with mixed Target::Rest: {rest_off_null_jerk:.2} vs {rest_on_null_jerk:.2}"
    );
    assert!(
        rest_on_peak_jerk <= rest_off_peak_jerk + 5.0,
        "mixed Target::Rest jerk jumped under operator smoothing: {rest_off_peak_jerk:.2} vs {rest_on_peak_jerk:.2}"
    );
}

fn held_torso_teleop_config() -> sx_embodiment_ik::teleop::TeleopConfig {
    let mut cfg_json: serde_json::Value =
        serde_json::from_str(include_str!("fixtures/static-teleop-config.json")).expect("cfg");
    cfg_json["held"] = serde_json::json!(["torso_joint"]);
    sx_embodiment_ik::teleop::TeleopConfig::parse(&cfg_json.to_string()).expect("held cfg")
}

fn measure_off_center_held_torso_sweep(smoothness: f64) -> (f64, f64) {
    use std::collections::BTreeMap;
    use sx_embodiment_ik::ToolSpeed;
    use sx_embodiment_ik::teleop::{OperatorArm, Targets, Teleop, hands};

    let files = sx_embodiment_ik::registered("sentient-static-upper-body").expect("pack");
    let config = held_torso_teleop_config();
    let ready_map: BTreeMap<String, f64> =
        serde_json::from_str(include_str!("fixtures/static-ready.json")).expect("ready");
    let mut solve = Teleop::new(files.urdf, files.collision, &config).expect("solve");
    solve.set_deadline(std::time::Duration::from_secs(3600));
    solve.set_smoothness(smoothness);
    let body = solve.ik().body().clone();
    let left_limb = body
        .limbs()
        .iter()
        .position(|limb| *limb == "left")
        .expect("left");
    let left_cols: Vec<usize> = solve
        .model()
        .axes()
        .iter()
        .enumerate()
        .filter_map(|(idx, axis)| axis.name.starts_with("left_").then_some(idx))
        .collect();
    let mut q: Vec<f64> = solve
        .model()
        .axes()
        .iter()
        .map(|axis| ready_map.get(&axis.name).copied().unwrap_or(0.0))
        .collect();
    let available = vec![true; q.len()];
    let initial = solve.tool_poses(&q);
    let left0 = initial[0].expect("left");
    let mut right_hold = initial[1].expect("right");
    right_hold.translation_m[1] -= 0.15;
    let step_dt = 0.01;
    let mut history = Vec::with_capacity(80);
    let mut left_err_sq = 0.0;
    solve.reset();
    for tick in 0..80_u32 {
        let time_s = f64::from(tick) * step_dt;
        let mut left_goal = left0;
        left_goal.translation_m[0] += 0.15 * (time_s * std::f64::consts::TAU * 0.8).sin();
        left_goal.translation_m[1] += 0.10 * (time_s * std::f64::consts::TAU * 1.1).sin();
        let arm = OperatorArm {
            shoulder_m: [0.0, 0.2, 0.4],
            elbow_m: [
                0.2,
                0.35 + 0.04 * (time_s * std::f64::consts::TAU * 9.0).sin(),
                0.4,
            ],
            wrist_m: [0.4, 0.2, 0.4],
        };
        let targets = Targets {
            tcp: hands([Some(left_goal), Some(right_hold)]),
            arm: hands([Some(arm), None]),
            tool_speed: hands([
                None,
                Some(ToolSpeed {
                    m_s: 0.15,
                    rad_s: 1.0,
                }),
            ]),
            ..Targets::default()
        };
        let measured: Vec<Option<f64>> = q.iter().copied().map(Some).collect();
        let next_q = solve
            .step(&q, &measured, &available, &targets, step_dt)
            .expect("step")
            .q
            .clone();
        let after_left = solve.tool_poses(&next_q)[0].expect("left").translation_m;
        left_err_sq += (after_left[0] - left_goal.translation_m[0]).powi(2)
            + (after_left[1] - left_goal.translation_m[1]).powi(2)
            + (after_left[2] - left_goal.translation_m[2]).powi(2);
        history.push(next_q.clone());
        q.copy_from_slice(&next_q);
    }
    let null_jerk = mixed_null_rms_jerk(
        &body,
        &history,
        left_limb,
        &left_cols,
        history.len(),
        step_dt,
    );
    (null_jerk, (left_err_sq / 80.0).sqrt())
}

fn measure_fast_mixed_tool_speed(smoothness: f64) -> f64 {
    use std::collections::BTreeMap;
    use sx_embodiment_ik::ToolSpeed;
    use sx_embodiment_ik::teleop::{Targets, Teleop, hands};

    let files = sx_embodiment_ik::registered("sentient-static-upper-body").expect("pack");
    let ready_map: BTreeMap<String, f64> =
        serde_json::from_str(include_str!("fixtures/static-ready.json")).expect("ready");
    let held_cfg = held_torso_teleop_config();
    let mut solve = Teleop::new(files.urdf, files.collision, &held_cfg).expect("solve");
    solve.set_deadline(std::time::Duration::from_secs(3600));
    solve.set_smoothness(smoothness);
    let mut q: Vec<f64> = solve
        .model()
        .axes()
        .iter()
        .map(|axis| ready_map.get(&axis.name).copied().unwrap_or(0.0))
        .collect();
    let available = vec![true; q.len()];
    let init = solve.tool_poses(&q);
    let left0 = init[0].expect("left");
    let mut right_goal = init[1].expect("right");
    right_goal.translation_m[0] += 0.15;
    solve.reset();
    let fast_dt = 0.002;
    let mut max_right_speed = 0.0_f64;
    for tick in 0..200_u32 {
        let time_s = f64::from(tick) * fast_dt;
        let mut left_goal = left0;
        left_goal.translation_m[1] += 0.05 * (time_s * 40.0).sin();
        let targets = Targets {
            tcp: hands([Some(left_goal), Some(right_goal)]),
            tool_speed: hands([
                None,
                Some(ToolSpeed {
                    m_s: 0.15,
                    rad_s: f64::INFINITY,
                }),
            ]),
            ..Targets::default()
        };
        let measured: Vec<Option<f64>> = q.iter().copied().map(Some).collect();
        let before_right = solve.tool_poses(&q)[1].expect("right").translation_m;
        let next_q = solve
            .step(&q, &measured, &available, &targets, fast_dt)
            .expect("step")
            .q
            .clone();
        let after_right = solve.tool_poses(&next_q)[1].expect("right").translation_m;
        let speed = ((after_right[0] - before_right[0]).powi(2)
            + (after_right[1] - before_right[1]).powi(2)
            + (after_right[2] - before_right[2]).powi(2))
        .sqrt()
            / fast_dt;
        max_right_speed = max_right_speed.max(speed);
        q.copy_from_slice(&next_q);
    }
    max_right_speed
}

#[test]
fn mixed_off_center_sweep_and_500hz_pace_keep_smoothing_contract() {
    let (null_jerk_off, left_err_off) = measure_off_center_held_torso_sweep(0.0);
    let (null_jerk_on, left_err_on) = measure_off_center_held_torso_sweep(1e-4);
    assert!(
        null_jerk_on < null_jerk_off,
        "operator left null-space jerk regressed on off-center mixed sweep: {null_jerk_off:.2} vs {null_jerk_on:.2}"
    );
    assert!(
        left_err_on <= left_err_off + 2e-3,
        "left tracking regressed on off-center mixed sweep: {left_err_off:.4} m vs {left_err_on:.4} m"
    );

    let max_right_speed = measure_fast_mixed_tool_speed(1e-2);
    assert!(
        (0.145..=0.15 + 1e-3).contains(&max_right_speed),
        "500 Hz mixed right tool failed to track its 0.15 m/s pace: {max_right_speed:.4} m/s"
    );
}

/// The mixed session at the station's 500 Hz with the torso shared and smoothed: the left
/// hand operator-driven on a sweep that swings the torso, the right paced at 0.15 m/s toward
/// a goal 0.10 m out, then (at 0.8 s, still moving) one 0.10 m the other way, so the run
/// covers the speed-up from rest, cruise at the cap, the reversal and the stop. Returns the
/// right tool's speed per tick, measured from the last command (the cap's own origin) by FK.
fn fast_shared_torso_mixed_speeds(smoothness: f64) -> Vec<f64> {
    let mut solve = teleop();
    solve.set_input_filter(None);
    solve.set_target_shaping(false);
    solve.set_smoothness(smoothness);
    let mut q = start(&solve);
    let available = vec![true; q.len()];
    let torso = index(&solve, "torso_joint");
    let initial = solve.tool_poses(&q);
    let left_pose = initial[0].expect("left pose");
    let right_pose = initial[1].expect("right pose");
    let dt = 0.002;
    let mut speeds = Vec::with_capacity(1000);
    let mut torso_travel = 0.0_f64;
    solve.reset();
    for tick in 0..1000_u32 {
        let time_s = f64::from(tick) * dt;
        let mut tcp_left = left_pose;
        tcp_left.translation_m[0] += 0.12 * (time_s * std::f64::consts::TAU * 0.8).sin();
        tcp_left.translation_m[1] += 0.08 * (time_s * std::f64::consts::TAU * 1.1).sin();
        let arm = sx_embodiment_ik::teleop::OperatorArm {
            shoulder_m: [0.0, 0.2, 0.4],
            elbow_m: [
                0.2,
                0.35 + 0.04 * (time_s * std::f64::consts::TAU * 9.0).sin(),
                0.4,
            ],
            wrist_m: [0.4, 0.2, 0.4],
        };
        let mut right_goal = right_pose;
        right_goal.translation_m[0] += if tick < 400 { 0.10 } else { -0.10 };
        let targets = Targets {
            tcp: sx_embodiment_ik::teleop::hands([Some(tcp_left), Some(right_goal)]),
            arm: sx_embodiment_ik::teleop::hands([Some(arm), None]),
            tool_speed: sx_embodiment_ik::teleop::hands([None, Some(linear(0.15))]),
            ..Targets::default()
        };
        let measured: Vec<Option<f64>> = q.iter().copied().map(Some).collect();
        let before = solve.tool_poses(&q)[1].expect("right pose").translation_m;
        let step = solve
            .step(&q, &measured, &available, &targets, dt)
            .expect("step");
        assert_eq!(step.solve, Solve::Solved, "tick {tick} not solved");
        let next = step.q.clone();
        torso_travel += (next[torso] - q[torso]).abs();
        let after = solve.tool_poses(&next)[1]
            .expect("right pose")
            .translation_m;
        let moved = ((after[0] - before[0]).powi(2)
            + (after[1] - before[1]).powi(2)
            + (after[2] - before[2]).powi(2))
        .sqrt();
        speeds.push(moved / dt);
        q = next;
    }
    // The case is only the shared-torso case if the torso actually moves under both hands.
    assert!(
        torso_travel > 0.05,
        "torso barely moved ({torso_travel:.4} rad): not a shared-torso run"
    );
    speeds
}

#[test]
fn mixed_500hz_shared_torso_keeps_tool_cap_every_tick() {
    // The cap is the QP's linearised tool rows, then `bound_tool_speed`'s shortening by forward
    // kinematics. At 500 Hz the shortening has almost no room: a joint braking at its
    // acceleration cap sets the floor at 1 (measured: every over-cap tick here has floor 1.0
    // and scale 1.0), so what is left is the rows' linearisation residual, second order in the
    // step: about the 0.3 mm step over the arm's ~0.3 m lever, 1e-3 relative (seen: 0.15014,
    // 9e-4 over, with smoothing off as on). 2e-3 relative (0.3 mm/s) bounds that and nothing
    // more; the 0.26 m/s against 0.2 m/s failure this guards was 30 % over.
    const CAP: f64 = 0.15;
    let tolerance = CAP * 2e-3;
    for smoothness in [0.0, 1e-4, 1e-2] {
        let speeds = fast_shared_torso_mixed_speeds(smoothness);
        let (worst_tick, worst) =
            speeds
                .iter()
                .copied()
                .enumerate()
                .fold(
                    (0, 0.0_f64),
                    |best, (i, v)| if v > best.1 { (i, v) } else { best },
                );
        eprintln!(
            "smoothness {smoothness:e}: max right tool speed {worst:.6} m/s at tick {worst_tick}"
        );
        for (tick, &speed) in speeds.iter().enumerate() {
            assert!(
                speed <= CAP + tolerance,
                "smoothness {smoothness:e}: right tool {speed:.6} m/s over its {CAP} m/s cap at tick {tick}"
            );
        }
        // The pace is reached, before and after the reversal, so the cap was exercised.
        let reached = |range: std::ops::Range<usize>| {
            speeds[range].iter().copied().fold(0.0_f64, f64::max) >= CAP * 0.97
        };
        assert!(
            reached(0..400) && reached(400..1000),
            "smoothness {smoothness:e}: right tool never reached its pace"
        );
    }
}

fn measure_rest_peak_jerk(smoothness: f64) -> f64 {
    use sx_embodiment_ik::{Caps, Ik, Settings, Target};

    let body = sx_embodiment_ik::registered("sentient-static-upper-body")
        .expect("pack")
        .body()
        .expect("body");
    let available = vec![true; body.model().axes().len()];
    let mut ik_rest = Ik::new(
        body.clone(),
        Caps::declared(&body, 0.25).expect("caps").at_most(1.0),
        Settings::default(),
        Vec::new(),
    )
    .expect("ik");
    ik_rest.set_deadline(std::time::Duration::from_secs(3600));
    ik_rest.set_smoothness(smoothness);
    let right_cols: Vec<usize> = body
        .model()
        .axes()
        .iter()
        .enumerate()
        .filter_map(|(idx, axis)| axis.name.starts_with("right_").then_some(idx))
        .collect();
    let mut q_rest = ik_rest.rest().to_vec();
    let base_frames = body.model().poses(&q_rest);
    let left_base = body.frame(&base_frames, 0).pose();
    let mut right_goal = body.frame(&base_frames, 1).pose();
    right_goal.translation_m[0] += 0.20;
    let mut prev_v = vec![0.0; q_rest.len()];
    let mut prev_a = vec![0.0; q_rest.len()];
    let mut max_jerk = 0.0_f64;
    ik_rest.reset();
    for tick in 0..40 {
        let right_target = if tick < 15 {
            Some(Target::Pose(right_goal))
        } else {
            Some(Target::Rest)
        };
        let step = ik_rest
            .step(
                &q_rest,
                &available,
                &[Some(Target::Pose(left_base)), right_target, None],
                0.01,
            )
            .expect("step");
        for &col in &right_cols {
            let vel = step.qdot[col];
            let accel = (vel - prev_v[col]) / 0.01;
            let jerk = (accel - prev_a[col]) / 0.01;
            if tick >= 17 {
                max_jerk = max_jerk.max(jerk);
            }
            prev_v[col] = vel;
            prev_a[col] = accel;
        }
        q_rest.copy_from_slice(&step.q);
    }
    max_jerk
}

#[test]
fn paced_limb_projects_elbow_aim_without_tool_drift() {
    use sx_embodiment_ik::{Caps, ElbowAim, Ik, Settings, Target, ToolSpeed};

    let body = sx_embodiment_ik::registered("sentient-static-upper-body")
        .expect("pack")
        .body()
        .expect("body");
    let link = |name: &str| body.model().link(name).expect(name);
    let rest_q: Vec<f64> = body
        .model()
        .axes()
        .iter()
        .map(|axis| axis.limits.map_or(0.0, |[lo, hi]| 0.0_f64.clamp(lo, hi)))
        .collect();
    let available = vec![true; rest_q.len()];
    let base_frames = body.model().poses(&rest_q);
    let left_base = body.frame(&base_frames, 0).pose();
    let right_base = body.frame(&base_frames, 1).pose();

    // mut5: paced right + elbow_aim projects elbow gradient into null space so hold error stays tiny.
    let mut ik_elbow = Ik::new(
        body.clone(),
        Caps::declared(&body, 0.25).expect("caps").at_most(1.0),
        Settings::default(),
        Vec::new(),
    )
    .expect("ik");
    ik_elbow.set_deadline(std::time::Duration::from_secs(3600));
    ik_elbow.set_smoothness(1e-4);
    ik_elbow.set_tool_speed(
        1,
        Some(ToolSpeed {
            m_s: 0.05,
            rad_s: 0.2,
        }),
        None,
    );
    ik_elbow.set_elbow_aim(
        1,
        Some(ElbowAim {
            shoulder: link("right_shoulder_roll_link"),
            elbow: link("right_elbow_pitch_link"),
            wrist: link("right_wrist_pitch_link"),
            direction: [0.0, 0.0, -1.0],
            weight: 2.0,
            slack_rad: 0.0,
        }),
    );
    let mut q_elbow = ik_elbow.rest().to_vec();
    let mut max_right_hold_err = 0.0_f64;
    ik_elbow.reset();
    for _ in 0..50 {
        let step = ik_elbow
            .step(
                &q_elbow,
                &available,
                &[
                    Some(Target::Pose(left_base)),
                    Some(Target::Pose(right_base)),
                    None,
                ],
                0.01,
            )
            .expect("step");
        q_elbow.copy_from_slice(&step.q);
        max_right_hold_err = max_right_hold_err.max(step.limbs[1].residual_m);
    }
    assert!(
        max_right_hold_err < 5e-5,
        "paced limb elbow gradient leaked into task pose hold: {max_right_hold_err:.6} m"
    );
}

#[test]
fn idle_none_target_and_rest_limb_keep_expected_smoothing() {
    use sx_embodiment_ik::{Active, Caps, Ik, Settings, Target, ToolSpeed};

    let body = sx_embodiment_ik::registered("sentient-static-upper-body")
        .expect("pack")
        .body()
        .expect("body");
    let rest_q: Vec<f64> = body
        .model()
        .axes()
        .iter()
        .map(|axis| axis.limits.map_or(0.0, |[lo, hi]| 0.0_f64.clamp(lo, hi)))
        .collect();
    let available = vec![true; rest_q.len()];
    let left_base = body.frame(&body.model().poses(&rest_q), 0).pose();

    // mut7: tool_speed on an idle limb (Target None) keeps null-space smoothing active.
    let mut ik_idle = Ik::new(
        body.clone(),
        Caps::declared(&body, 0.25).expect("caps").at_most(1.0),
        Settings::default(),
        Vec::new(),
    )
    .expect("ik");
    let right_elbow_axis = body
        .model()
        .axes()
        .iter()
        .position(|axis| axis.name == "right_elbow_pitch_joint")
        .expect("right elbow");
    let mut pref = rest_q.clone();
    pref[right_elbow_axis] = 0.5;
    ik_idle.prefer_posture(&pref).expect("pref");
    ik_idle.set_deadline(std::time::Duration::from_secs(3600));
    ik_idle.set_smoothness(1e-2);
    ik_idle.set_tool_speed(
        1,
        Some(ToolSpeed {
            m_s: 0.01,
            rad_s: 0.05,
        }),
        None,
    );
    let mut q_idle = rest_q;
    let mut right_capped_ticks = 0_usize;
    let mut max_idle_right_speed = 0.0_f64;
    ik_idle.reset();
    for tick in 0..30 {
        let before_r = body.frame(&body.model().poses(&q_idle), 1).t;
        let step = ik_idle
            .step(
                &q_idle,
                &available,
                &[Some(Target::Pose(left_base)), None, None],
                0.01,
            )
            .expect("step");
        if step.limbs[1]
            .active
            .iter()
            .any(|active| matches!(active, Active::ToolSpeed { .. }))
        {
            right_capped_ticks += 1;
        }
        let after_r = body.frame(&body.model().poses(&step.q), 1).t;
        let speed = ((after_r[0] - before_r[0]).powi(2)
            + (after_r[1] - before_r[1]).powi(2)
            + (after_r[2] - before_r[2]).powi(2))
        .sqrt()
            / 0.01;
        if tick > 0 {
            max_idle_right_speed = max_idle_right_speed.max(speed);
        }
        q_idle.copy_from_slice(&step.q);
    }
    assert_eq!(right_capped_ticks, 0);
    assert!(
        max_idle_right_speed < 0.005,
        "idle None-target limb stopped being smoothed when tool_speed was set: {max_idle_right_speed:.6} m/s"
    );

    // mut6: Target::Rest exclusion keeps rest deceleration invariant under smoothing.
    let rest_jerk_0 = measure_rest_peak_jerk(0.0);
    let rest_jerk_high = measure_rest_peak_jerk(0.5);
    assert!(
        (rest_jerk_high - rest_jerk_0).abs() <= 0.05,
        "Target::Rest deceleration changed under high smoothing: 0 -> {rest_jerk_0:.3}, 0.5 -> {rest_jerk_high:.3}"
    );
}

/// With only a head target, the E16 outward-elbow solver steps exactly as stock does and
/// never moves the held torso.
fn track_head_only_as_stock(
    e16: &mut Teleop,
    stock: &mut Teleop,
    q: &mut [f64],
    head: &Targets,
    torso: usize,
) {
    let held_torso = q[torso];
    let available = vec![true; q.len()];
    for _ in 0..400 {
        let measured: Vec<_> = q.iter().copied().map(Some).collect();
        let old = stock
            .step(q, &measured, &available, head, DT)
            .expect("stock head");
        let new = e16
            .step(q, &measured, &available, head, DT)
            .expect("E16 head");
        assert_eq!(old.q, new.q);
        assert_eq!(old.qdot, new.qdot);
        assert_eq!(new.q[torso], held_torso);
        assert_eq!(new.qdot[torso], 0.0);
        q.copy_from_slice(&new.q);
    }
}

#[test]
fn e16_moves_both_arms_with_a_held_torso_and_keeps_head_only_tracking_stock() {
    let files = static_files();
    let config = held_torso_teleop_config();
    let mut e16 = Teleop::new(files.urdf, files.collision, &config).expect("E16");
    let mut stock = Teleop::new(files.urdf, files.collision, &config).expect("stock");
    for solver in [&mut e16, &mut stock] {
        solver.set_deadline(std::time::Duration::from_secs(10));
    }
    e16.set_outward_elbows(true);

    let pose: BTreeMap<String, f64> =
        serde_json::from_str(include_str!("fixtures/static-ready.json")).expect("ready pose");
    let torso = index(&e16, "torso_joint");
    let mut initial: Vec<f64> = e16
        .model()
        .axes()
        .iter()
        .map(|axis| pose.get(&axis.name).copied().unwrap_or(0.0))
        .collect();
    initial[torso] = 0.12;
    let available = vec![true; initial.len()];
    let mut q = start(&e16);
    q[torso] = initial[torso];
    let (forward, _) = camera_forward(&e16, &q);
    let yaw = forward[1].atan2(forward[0]) + 0.5;
    let head = Targets {
        head: Some(Pose {
            translation_m: [0.0, 0.0, 1.0],
            rotation: QuaternionLayout::Xyzw.read([0.0, 0.0, (yaw / 2.0).sin(), (yaw / 2.0).cos()]),
        }),
        ..Targets::default()
    };
    track_head_only_as_stock(&mut e16, &mut stock, &mut q, &head, torso);
    let (look, _) = camera_forward(&e16, &q);
    assert!(
        look[0] * yaw.cos() + look[1] * yaw.sin() > 0.98,
        "camera forward {look:?}"
    );

    q.copy_from_slice(&initial);
    let mut stock_q = initial.clone();
    e16.reset();
    stock.reset();
    let initial_tools = e16.tool_poses(&q);
    for tick in 0..280 {
        let phase = (f64::from(tick) / 160.0).min(1.0);
        let mut targets = head;
        for (hand, (start, target)) in initial_tools
            .iter()
            .zip(&mut targets.tcp)
            .enumerate()
            .take(2)
        {
            let mut tool = start.expect("registered gripper");
            tool.translation_m[0] += 0.08 * phase;
            let side = if hand == 0 { 1.0 } else { -1.0 };
            tool.translation_m[1] -= 0.03 * phase * side;
            *target = Some(tool);
        }
        let measured: Vec<_> = q.iter().copied().map(Some).collect();
        let step = e16
            .step(&q, &measured, &available, &targets, DT)
            .expect("E16 arms");
        assert_eq!(step.q[torso], initial[torso]);
        assert_eq!(step.qdot[torso], 0.0);
        q.copy_from_slice(&step.q);
        let measured: Vec<_> = stock_q.iter().copied().map(Some).collect();
        let step = stock
            .step(&stock_q, &measured, &available, &targets, DT)
            .expect("stock arms");
        stock_q.copy_from_slice(&step.q);
    }
    let elbow = e16
        .model()
        .link("left_elbow_pitch_link")
        .expect("left elbow");
    let e16_elbow = e16.model().poses(&q).links[elbow].t;
    let stock_elbow = stock.model().poses(&stock_q).links[elbow].t;
    let squared_gap: f64 = e16_elbow
        .iter()
        .zip(stock_elbow)
        .map(|(a, b)| (a - b).powi(2))
        .sum();
    assert!(
        squared_gap > 0.001_f64.powi(2),
        "E16 left elbow followed the stock elbow"
    );
    for (goal, actual) in initial_tools.into_iter().zip(e16.tool_poses(&q)).take(2) {
        let x = actual.expect("gripper").translation_m[0] - goal.expect("start").translation_m[0];
        assert!(x > 0.06, "an arm failed to follow with torso held: {x}");
    }
}
