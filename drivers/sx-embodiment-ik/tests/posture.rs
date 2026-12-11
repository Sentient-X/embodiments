//! The arms' redundancy resolves toward a preferred posture (a robot's commissioned Ready pose,
//! elbows down): a hand moved along a line keeps a natural arm instead of reconfiguring.

// Step counts of a few hundred, as f64 and back.
#![allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    clippy::cast_precision_loss
)]

use std::collections::BTreeMap;

use sx_embodiment_ik::ToolSpeed;
use sx_embodiment_ik::teleop::{TELEOP_SCHEMA, Targets, Teleop, TeleopConfig};
use sx_frames::{Pose, QuaternionLayout};

/// The static upper body's committed render pack: one fixture among the registry's bodies.
fn static_files() -> sx_embodiment_ik::BodyFiles<'static> {
    sx_embodiment_ik::registered("sentient-static-upper-body").expect("its pack is committed")
}

const DT: f64 = 0.02;
const TOOL_SPEED: f64 = 0.15;

/// The static upper body's declared work-ready configuration (`sx_embodiments`, static upper
/// body `ready`): each arm off its elbow stop, the camera tilted to the cell.
fn ready() -> BTreeMap<String, f64> {
    let left = [-0.15, 0.15, 0.0, -0.3, 0.0, 0.2, 0.0];
    let right = [0.15, -0.15, 0.0, 0.3, 0.0, -0.2, 0.0];
    let arm = [
        "shoulder_pitch_joint",
        "shoulder_roll_joint",
        "upper_arm_yaw_joint",
        "elbow_pitch_joint",
        "forearm_yaw_joint",
        "wrist_pitch_joint",
        "wrist_roll_joint",
    ];
    let mut pose = BTreeMap::new();
    for (joint, (l, r)) in arm.iter().zip(left.iter().zip(&right)) {
        pose.insert(format!("left_{joint}"), *l);
        pose.insert(format!("right_{joint}"), *r);
    }
    pose.insert("so101_camera_tilt_joint".into(), -0.8865);
    pose
}

fn teleop(posture: BTreeMap<String, f64>) -> Teleop {
    let body = static_files().body().expect("the static upper body solves");
    let speed = body
        .model()
        .axes()
        .iter()
        .map(|a| (a.name.clone(), 3.77))
        .collect();
    let config = TeleopConfig {
        schema: TELEOP_SCHEMA.into(),
        limbs: static_files().limbs().expect("its limbs"),
        speed,
        accel: BTreeMap::new(),
        jerk: std::collections::BTreeMap::new(),
        ramp_s: 0.1,
        max_step_rad: 0.08,
        held: vec!["torso_joint".into()],
        obstacles: Vec::new(),
        posture,
        human_reach_m: sx_embodiment_ik::teleop::HUMAN_REACH_M,
    };
    Teleop::with_body(
        static_files().body().expect("the static upper body solves"),
        &config,
    )
    .expect("solve")
}

struct Run {
    /// The largest joint speed over the move per unit tool speed, rad per metre.
    peak_rad_per_m: f64,
    /// The wrist roll's peak speed per unit tool speed, rad per metre.
    wrist_roll_rad_per_m: f64,
    /// The arm's whole joint-space travel per metre of tool travel, rad per metre.
    travel_rad_per_m: f64,
    /// How far the elbow rose above the shoulder at worst, metres (negative: always below).
    elbow_over_shoulder_m: f64,
    /// The tool's residual at the end, metres and radians.
    residual_m: f64,
    residual_rad: f64,
}

/// The left hand from Ready along a straight line to the cup's grasp pose, the target moving at
/// `TOOL_SPEED` and tracked perfectly.
fn run(posture: BTreeMap<String, f64>) -> Run {
    run_holding(posture, false)
}

/// [`run`], holding only the tool's approach axis when `free_roll`.
fn run_holding(posture: BTreeMap<String, f64>, free_roll: bool) -> Run {
    let mut teleop = teleop(posture);
    let names: Vec<String> = teleop
        .model()
        .axes()
        .iter()
        .map(|a| a.name.clone())
        .collect();
    let pose = ready();
    let mut q: Vec<f64> = names
        .iter()
        .zip(teleop.ik().rest())
        .map(|(name, rest)| pose.get(name).copied().unwrap_or(*rest))
        .collect();
    let body = teleop.ik().body();
    let left = body
        .limbs()
        .iter()
        .position(|l| *l == "left")
        .expect("left");
    let frames = body.model().poses(&q);
    let start = body.frame(&frames, left);
    let model = body.model();
    let elbow = model.link("left_elbow_pitch_link").expect("elbow link");
    let shoulder = model
        .link("left_shoulder_pitch_link")
        .expect("shoulder link");
    let rotation = start.r;
    let goal = [0.41, 0.12, 0.155];
    let length = (0..3)
        .map(|k| (goal[k] - start.t[k]).powi(2))
        .sum::<f64>()
        .sqrt();
    let steps = (length / TOOL_SPEED / DT).ceil() as usize + 50;
    let available = vec![true; q.len()];
    let measured: Vec<Option<f64>> = q.iter().copied().map(Some).collect();
    let free = vec![None; q.len()];
    let quaternion = to_quaternion(&rotation);
    let (mut peak, mut over, mut travel) = (0.0_f64, f64::NEG_INFINITY, 0.0_f64);
    let mut wrist_roll = 0.0_f64;
    let (mut residual_m, mut residual_rad) = (0.0, 0.0);
    teleop.reset();
    for step in 0..steps {
        let fraction = ((step as f64) * DT * TOOL_SPEED / length).min(1.0);
        let mut targets = Targets::default();
        targets.free_roll[0] = free_roll;
        targets.tcp[0] = Some(Pose {
            translation_m: [0, 1, 2].map(|k| start.t[k] + (goal[k] - start.t[k]) * fraction),
            rotation: QuaternionLayout::Xyzw.read(quaternion),
        });
        let given = if step == 0 { &measured } else { &free };
        let answer = teleop
            .step(&q, given, &available, &targets, DT)
            .expect("step");
        for (axis, name) in names.iter().enumerate() {
            if name.starts_with("left_") && !name.contains("gripper") {
                let speed = (answer.q[axis] - q[axis]).abs() / DT;
                peak = peak.max(speed);
                if name == "left_wrist_roll_joint" {
                    wrist_roll = wrist_roll.max(speed);
                }
                travel += (answer.q[axis] - q[axis]).abs();
            }
        }
        residual_m = answer.limbs[left].residual_m;
        residual_rad = answer.limbs[left].residual_rad;
        q.copy_from_slice(&answer.q);
        let frames = teleop.model().poses(&q);
        over = over.max(frames.links[elbow].t[2] - frames.links[shoulder].t[2]);
    }
    Run {
        peak_rad_per_m: peak / TOOL_SPEED,
        wrist_roll_rad_per_m: wrist_roll / TOOL_SPEED,
        travel_rad_per_m: travel / length,
        elbow_over_shoulder_m: over,
        residual_m,
        residual_rad,
    }
}

fn to_quaternion(r: &[[f64; 3]; 3]) -> [f64; 4] {
    let trace = r[0][0] + r[1][1] + r[2][2];
    let s = (trace + 1.0).max(1e-12).sqrt() * 2.0;
    let q = [
        (r[2][1] - r[1][2]) / s,
        (r[0][2] - r[2][0]) / s,
        (r[1][0] - r[0][1]) / s,
        0.25 * s,
    ];
    let n = q.iter().map(|v| v * v).sum::<f64>().sqrt();
    q.map(|v| v / n)
}

#[test]
fn the_cup_grasp_keeps_the_elbow_down_and_its_joints_calm_with_the_ready_posture() {
    let anchored_at_engage = run(BTreeMap::new());
    let preferred = run(ready());
    for (name, run) in [
        ("anchored at engage", &anchored_at_engage),
        ("ready posture", &preferred),
    ] {
        eprintln!(
            "{name}: {:.2} rad/m peak, {:.2} rad of joint travel per m, elbow over shoulder {:.3} m, residual {:.4} m {:.4} rad",
            run.peak_rad_per_m,
            run.travel_rad_per_m,
            run.elbow_over_shoulder_m,
            run.residual_m,
            run.residual_rad
        );
    }
    assert!(
        preferred.elbow_over_shoulder_m < 0.0,
        "the elbow stays below the shoulder"
    );
    // The arm travels less in joint space for the same tool travel, and its forearm and wrist
    // counter-spin less: a lower peak joint speed per metre of tool travel (measured where the
    // solve meets its 4 ms deadline every tick: an unoptimised build misses it, holding steps).
    assert!(preferred.travel_rad_per_m < anchored_at_engage.travel_rad_per_m);
    // Pacing each pair's approach by its room (`Settings::approach_time_s`) calmed both runs,
    // the anchored more: 13.49 -> 10.23 rad/m, the Ready 11.89 -> 9.36. The Ready run stays
    // calmer. Since the solve follows a moving target's velocity
    // (`Ik::set_target_velocity`, 2026-11-06) both peak higher at the start, where the tool now
    // keeps pace with the goal from its first tick instead of falling behind it (the wrist and
    // forearm counter-spin to hold the hand's turn): the anchored 10.29 -> 15.52, the Ready
    // 9.25 -> 14.23 rad/m, every joint inside its speed cap.
    if cfg!(not(debug_assertions)) {
        assert!(preferred.peak_rad_per_m < 0.95 * anchored_at_engage.peak_rad_per_m);
        assert!(preferred.peak_rad_per_m < 14.5);
    }
    // ...and the tool still arrives, well inside a goal's 5 mm and 3 degrees.
    assert!(preferred.residual_m < 0.002 && preferred.residual_rad < 0.02);
}

#[test]
fn a_grasp_that_holds_only_its_approach_axis_lets_the_wrist_roll_float() {
    let whole_pose = run_holding(ready(), false);
    let axis_only = run_holding(ready(), true);
    for (name, run) in [("whole pose", &whole_pose), ("approach axis", &axis_only)] {
        eprintln!(
            "{name}: {:.2} rad/m peak, wrist roll {:.2} rad/m, {:.2} rad of joint travel per m, residual {:.4} m {:.4} rad",
            run.peak_rad_per_m,
            run.wrist_roll_rad_per_m,
            run.travel_rad_per_m,
            run.residual_m,
            run.residual_rad
        );
    }
    // Holding the whole pose, the wrist rolls 13 rad/m to keep a roll nobody needs; with the
    // roll free it barely turns, and the arm travels a fifth less in joint space for the same
    // tool travel. (The forearm and upper arm still yaw together at the move's middle: that is
    // the elbow swinging round its circle, which the roll does not cure.)
    assert!(axis_only.wrist_roll_rad_per_m < 0.4 * whole_pose.wrist_roll_rad_per_m);
    assert!(axis_only.travel_rad_per_m < 0.85 * whole_pose.travel_rad_per_m);
    // ...and it arrives with its tool point and axis where they were asked.
    assert!(axis_only.residual_m < 0.002 && axis_only.residual_rad < 0.02);
}

#[test]
fn a_target_rolled_about_the_approach_axis_turns_the_wrist_only_when_the_roll_is_held() {
    let turned = |free_roll: bool| {
        let mut teleop = teleop(ready());
        let names: Vec<String> = teleop
            .model()
            .axes()
            .iter()
            .map(|a| a.name.clone())
            .collect();
        let pose = ready();
        let mut q: Vec<f64> = names
            .iter()
            .zip(teleop.ik().rest())
            .map(|(name, rest)| pose.get(name).copied().unwrap_or(*rest))
            .collect();
        let body = teleop.ik().body();
        let left = body
            .limbs()
            .iter()
            .position(|l| *l == "left")
            .expect("left");
        let start = body.frame(&body.model().poses(&q), left);
        // The same tool point and approach axis (+x), rolled half a turn's quarter about it.
        let roll = [
            std::f64::consts::FRAC_PI_4.sin(),
            0.0,
            0.0,
            std::f64::consts::FRAC_PI_4.cos(),
        ];
        let rotation = multiply(to_quaternion(&start.r), roll);
        let available = vec![true; q.len()];
        let measured: Vec<Option<f64>> = q.iter().copied().map(Some).collect();
        let free = vec![None; q.len()];
        let mut targets = Targets::default();
        targets.free_roll[0] = free_roll;
        targets.tcp[0] = Some(Pose {
            translation_m: start.t,
            rotation: QuaternionLayout::Xyzw.read(rotation),
        });
        let (mut travel, mut residual) = (0.0, (0.0, 0.0));
        teleop.reset();
        for step in 0..200 {
            let given = if step == 0 { &measured } else { &free };
            let answer = teleop
                .step(&q, given, &available, &targets, DT)
                .expect("step");
            travel += names
                .iter()
                .enumerate()
                .filter(|(_, name)| name.starts_with("left_") && !name.contains("gripper"))
                .map(|(axis, _)| (answer.q[axis] - q[axis]).abs())
                .sum::<f64>();
            residual = (
                answer.limbs[left].residual_m,
                answer.limbs[left].residual_rad,
            );
            q.copy_from_slice(&answer.q);
        }
        (travel, residual)
    };
    let (held_travel, held_residual) = turned(false);
    let (free_travel, free_residual) = turned(true);
    eprintln!(
        "roll held: {held_travel:.3} rad, residual {held_residual:?}; free: {free_travel:.3} rad, residual {free_residual:?}"
    );
    // Held, the wrist turns the quarter turn; free, the arm stays where it is.
    assert!(held_travel > 1.0);
    assert!(held_residual.1 < 0.02);
    assert!(free_travel < 0.01);
    assert!(free_residual.0 < 0.001 && free_residual.1 < 0.001);
}

/// The Hamilton product `a b` of quaternions (x, y, z, w).
fn multiply(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    let [ax, ay, az, aw] = a;
    let [bx, by, bz, bw] = b;
    [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ]
}

#[test]
fn a_free_roll_on_a_limb_with_no_approach_axis_is_refused() {
    let body = static_files().body().expect("the static upper body solves");
    let mut config = teleop(ready()).config().clone();
    for limb in &mut config.limbs {
        limb.approach = None;
    }
    let mut teleop = Teleop::with_body(body, &config).expect("solve");
    let q = teleop.ik().rest().to_vec();
    let mut targets = Targets::default();
    targets.free_roll[0] = true;
    targets.tcp[0] = Some(Pose {
        translation_m: [0.4, 0.1, 0.2],
        rotation: QuaternionLayout::Xyzw.read([0.0, 0.0, 0.0, 1.0]),
    });
    let measured: Vec<Option<f64>> = q.iter().copied().map(Some).collect();
    assert!(
        teleop
            .step(&q, &measured, &vec![true; q.len()], &targets, DT)
            .is_err()
    );
}

/// What holding a free roll did: how far the solve turned the wrist while free and how fast it
/// turned at the hold, then the most the tool turned from where it was held, where it ended,
/// how far its point went, and the wrist roll's peak jerk before and after the hold.
struct Held {
    turned: f64,
    rate: f64,
    swung: f64,
    ended: f64,
    off: f64,
    jerk_free: f64,
    jerk_held: f64,
}

/// The left hand's target held still with its roll free for `free_ticks`, the wrist off its
/// posture's roll so the solve turns it, then held where the solve has the tool.
fn hold_after(free_ticks: usize) -> Held {
    let mut teleop = teleop(ready());
    let names: Vec<String> = teleop
        .model()
        .axes()
        .iter()
        .map(|a| a.name.clone())
        .collect();
    let roll = names
        .iter()
        .position(|n| n == "left_wrist_roll_joint")
        .expect("a wrist roll");
    let pose = ready();
    let mut q: Vec<f64> = names
        .iter()
        .zip(teleop.ik().rest())
        .map(|(name, rest)| pose.get(name).copied().unwrap_or(*rest))
        .collect();
    q[roll] += 0.8;
    let body = teleop.ik().body().clone();
    let left = body
        .limbs()
        .iter()
        .position(|l| *l == "left")
        .expect("left");
    let tool = |q: &[f64]| {
        let frame = body.frame(&body.model().poses(q), left);
        Pose {
            translation_m: frame.t,
            rotation: QuaternionLayout::Xyzw.read(to_quaternion(&frame.r)),
        }
    };
    let start = tool(&q);
    let available = vec![true; q.len()];
    let measured: Vec<Option<f64>> = q.iter().copied().map(Some).collect();
    let free = vec![None; q.len()];
    teleop.reset();
    let mut targets = Targets::default();
    targets.free_roll[0] = true;
    targets.tcp[0] = Some(start);
    // A program's goal: its tool speed bounded, as the station sends it.
    targets.tool_speed[0] = Some(ToolSpeed {
        m_s: TOOL_SPEED,
        rad_s: f64::INFINITY,
    });
    let mut rolls = vec![q[roll]];
    for step in 0..free_ticks {
        let given = if step == 0 { &measured } else { &free };
        let answer = teleop
            .step(&q, given, &available, &targets, DT)
            .expect("step");
        q.copy_from_slice(&answer.q);
        rolls.push(q[roll]);
    }
    let turned = q[roll] - rolls[0];
    let rate = (rolls[rolls.len() - 1] - rolls[rolls.len() - 2]) / DT;
    let held = tool(&q);
    targets.free_roll[0] = false;
    targets.tcp[0] = Some(held);
    let angle = |a: Pose, b: Pose| {
        let dot = QuaternionLayout::Xyzw
            .write(a.rotation)
            .iter()
            .zip(QuaternionLayout::Xyzw.write(b.rotation))
            .map(|(x, y)| x * y)
            .sum::<f64>();
        2.0 * dot.abs().min(1.0).acos()
    };
    let (mut swung, mut off) = (0.0_f64, 0.0_f64);
    for _ in 0..150 {
        let answer = teleop
            .step(&q, &free, &available, &targets, DT)
            .expect("step");
        q.copy_from_slice(&answer.q);
        rolls.push(q[roll]);
        let now = tool(&q);
        swung = swung.max(angle(now, held));
        off = off.max(
            (0..3)
                .map(|k| (now.translation_m[k] - start.translation_m[k]).powi(2))
                .sum::<f64>()
                .sqrt(),
        );
    }
    let jerk: Vec<f64> = rolls
        .windows(4)
        .map(|w| ((w[3] - 3.0 * w[2] + 3.0 * w[1] - w[0]) / DT.powi(3)).abs())
        .collect();
    let split = free_ticks.saturating_sub(3);
    Held {
        turned,
        rate,
        swung,
        ended: angle(tool(&q), held),
        off,
        jerk_free: jerk[..split].iter().copied().fold(0.0, f64::max),
        jerk_held: jerk[split..].iter().copied().fold(0.0, f64::max),
    }
}

/// A free roll the solve turned (its posture weight, as a program's settle does) and then held
/// where the solve has it: the wrist stays there, never pulled back first to the roll the hand
/// started with (sx#4969: the held roll was shaped from the start, and the wrist swung back
/// about 1.5 rad). Held while it still turns, it is braked from the solve's own turn, within
/// the wrist's jerk cap.
#[test]
fn a_free_roll_held_where_the_solve_turned_it_stays_there() {
    for (ticks, swing) in [(150, 0.02), (12, 0.1)] {
        let held = hold_after(ticks);
        eprintln!(
            "{ticks} ticks free: the wrist rolled {:.3} rad, {:.2} rad/s at the hold; held, the \
             tool turned up to {:.4} rad and ended {:.4} rad from it, its point {:.2} mm off; \
             wrist roll jerk {:.0} free, {:.0} held",
            held.turned,
            held.rate,
            held.swung,
            held.ended,
            held.off * 1e3,
            held.jerk_free,
            held.jerk_held
        );
        // The solve turned the roll while it was free, and still turned it at the hold.
        assert!(held.turned.abs() > 0.03, "{:.3} rad", held.turned);
        assert!(
            ticks > 100 || held.rate.abs() > 0.2,
            "{:.2} rad/s",
            held.rate
        );
        assert!(held.swung < swing, "{:.4} rad", held.swung);
        assert!(held.ended < 0.01, "{:.4} rad", held.ended);
        assert!(held.off < 0.002, "{:.2} mm", held.off * 1e3);
        // Within the wrist's jerk cap (its speed cap over the ramp squared, 377 rad/s^3): braked
        // from rest instead of from the solve's turn, 820 at 0.49 rad/s.
        assert!(held.jerk_held <= 3.77 / 0.01, "{:.0}", held.jerk_held);
    }
}
