//! The whole-answer solve on registered descriptions: reach, limits, held joints, refusals.

// A joint's index in a small chain, as f64; a held joint keeps exactly its position.
#![allow(clippy::cast_precision_loss, clippy::float_cmp)]

use sx_embodiment_ik::whole::{Ask, Kinematics, KinematicsError, rigid};

const SO101: &str = include_str!("../../../assets/so101/so101.urdf");
const UPPER_BODY: &str =
    include_str!("../../../assets/sentient_static_upper_body/sentient_static_upper_body.urdf");
const ARM: [&str; 5] = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
];

fn names(joints: &[&str]) -> Vec<String> {
    joints.iter().map(|j| (*j).to_owned()).collect()
}

fn ask(kin: &Kinematics, joints: &[&str], orientation: bool) -> (Ask, Vec<usize>) {
    let (base, tip) = kin.chain_for(&names(joints)).expect("chain");
    let axes = kin.path(&base, &tip).expect("path");
    (
        Ask {
            tips: vec![tip],
            moving: names(joints),
            frames: vec![base],
            orientation,
            position_tolerance_m: 1e-4,
            orientation_tolerance_rad: 1e-3,
            max_steps: 400,
            max_step: 0.2,
            windows: None,
        },
        axes,
    )
}

#[test]
fn the_chain_for_the_arm_runs_base_to_tool_in_path_order() {
    let kin = Kinematics::parse(SO101).expect("so101");
    let (base, tip) = kin.chain_for(&names(&ARM)).expect("chain");
    let joints = kin.joints();
    let order: Vec<&str> = kin
        .path(&base, &tip)
        .unwrap()
        .iter()
        .map(|&a| joints[a])
        .collect();
    assert_eq!(order, ARM);
    let shuffled = names(&["shoulder_lift", "shoulder_pan"]);
    assert!(kin.chain_for(&shuffled).is_err());
}

#[test]
fn a_reachable_pose_is_solved_and_a_target_sequence_is_one_call() {
    let kin = Kinematics::parse(SO101).expect("so101");
    let (ask, axes) = ask(&kin, &ARM, true);
    let width = kin.joints().len();
    let mut goal = vec![0.0; width];
    let goals: Vec<Vec<f64>> = (0..5)
        .map(|k| {
            for (i, &a) in axes.iter().enumerate() {
                goal[a] = 0.3 * ((i + k) as f64 * 0.7).sin();
            }
            goal.clone()
        })
        .collect();
    let targets: Vec<_> = kin
        .poses(&goals, &[ask.tips[0].clone()], &ask.frames[0])
        .unwrap();
    let answers = kin.solve(&ask, &vec![0.0; width], &targets).expect("solve");
    assert_eq!(answers.len(), 5);
    for answer in &answers {
        assert!(answer.converged, "{answer:?}");
        assert!(answer.position_error_m <= 1e-4 && answer.orientation_error_rad <= 1e-3);
    }
}

#[test]
fn windows_bound_the_answer_and_held_joints_do_not_move() {
    let kin = Kinematics::parse(SO101).expect("so101");
    let (mut ask, axes) = ask(&kin, &ARM, false);
    ask.windows = Some(vec![[-0.05, 0.05]; ARM.len()]);
    let width = kin.joints().len();
    let mut goal = vec![0.0; width];
    for &a in &axes {
        goal[a] = 0.8;
    }
    let target = kin
        .poses(&[goal], &[ask.tips[0].clone()], &ask.frames[0])
        .unwrap();
    let mut seed = vec![0.0; width];
    let gripper = kin.joints().iter().position(|j| *j == "gripper").unwrap();
    seed[gripper] = 0.4;
    let answer = &kin.solve(&ask, &seed, &target).unwrap()[0];
    assert!(!answer.converged);
    for &a in &axes {
        assert!(answer.q[a].abs() <= 0.05 + 1e-9, "{}", answer.q[a]);
    }
    assert_eq!(answer.q[gripper], 0.4);
}

#[test]
fn a_target_in_a_frame_the_solve_moves_rides_that_frame() {
    // Two arms sharing the torso: the left target in the root, the right in the torso link,
    // the torso solved too (rby1's mixed command frames in `solve_cartesian`).
    let kin = Kinematics::parse(UPPER_BODY).expect("upper body");
    let arm = |side: &str| -> Vec<String> {
        [
            "shoulder_pitch",
            "shoulder_roll",
            "upper_arm_yaw",
            "elbow_pitch",
            "forearm_yaw",
        ]
        .iter()
        .map(|j| format!("{side}_{j}_joint"))
        .collect()
    };
    let (_, left_tip) = kin.chain_for(&arm("left")).unwrap();
    let (_, right_tip) = kin.chain_for(&arm("right")).unwrap();
    let mut moving = vec!["torso_joint".to_owned()];
    moving.extend(arm("left"));
    moving.extend(arm("right"));
    let joints = kin.joints();
    let mut goal = vec![0.0; joints.len()];
    for (i, name) in moving.iter().enumerate() {
        let axis = joints.iter().position(|j| j == name).unwrap();
        let [lower, upper] = kin.limits()[axis].unwrap_or([-1.0, 1.0]);
        let middle = 0.5 * (lower + upper);
        goal[axis] = middle + 0.2 * (upper - lower) * ((i as f64) * 1.3).sin();
    }
    let root = kin.root().to_owned();
    let frames = vec![root.clone(), "torso_link".to_owned()];
    let left = kin
        .poses(&[goal.clone()], std::slice::from_ref(&left_tip), &frames[0])
        .unwrap()[0][0];
    let right = kin
        .poses(
            &[goal.clone()],
            std::slice::from_ref(&right_tip),
            &frames[1],
        )
        .unwrap()[0][0];
    let ask = Ask {
        tips: vec![left_tip.clone(), right_tip.clone()],
        moving,
        frames: frames.clone(),
        orientation: false,
        position_tolerance_m: 1e-4,
        orientation_tolerance_rad: 1e-3,
        max_steps: 400,
        max_step: 0.2,
        windows: None,
    };
    let seed: Vec<f64> = kin
        .limits()
        .iter()
        .map(|l| l.map_or(0.0, |[a, b]| 0.5 * (a + b)))
        .collect();
    let answer = &kin.solve(&ask, &seed, &[vec![left, right]]).unwrap()[0];
    assert!(answer.converged, "{answer:?}");
    let reached = kin
        .poses(std::slice::from_ref(&answer.q), &[right_tip], &frames[1])
        .unwrap()[0][0];
    let gap: f64 = (0..3)
        .map(|k| (reached.t[k] - right.t[k]).powi(2))
        .sum::<f64>()
        .sqrt();
    assert!(gap <= 1e-4, "{gap}");
}

#[test]
fn non_finite_input_duplicate_joints_and_empty_windows_are_refused() {
    let kin = Kinematics::parse(SO101).expect("so101");
    let (mut ask, _) = ask(&kin, &ARM, true);
    let width = kin.joints().len();
    let here = vec![rigid([0.1, 0.0, 0.1], [1.0, 0.0, 0.0, 0.0])];
    let mut seed = vec![0.0; width];
    seed[0] = f64::NAN;
    assert!(kin.solve(&ask, &seed, std::slice::from_ref(&here)).is_err());
    let far = vec![rigid([f64::INFINITY, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0])];
    assert!(kin.solve(&ask, &vec![0.0; width], &[far]).is_err());
    let mut twice = ask.clone();
    twice.moving.push(ARM[0].to_owned());
    assert!(
        kin.solve(&twice, &vec![0.0; width], std::slice::from_ref(&here))
            .is_err()
    );
    // Every so101 arm joint is limited to a few radians: a window at 50 rad meets none of them.
    ask.windows = Some(vec![[50.0, 51.0]; ARM.len()]);
    assert!(kin.solve(&ask, &vec![0.0; width], &[here]).is_err());
}

#[test]
fn a_chain_or_pose_through_a_floating_joint_is_refused() {
    const RIG: &str = r#"<robot name="rig">
      <link name="world"/><link name="rig"/><link name="tool"/>
      <joint name="mount" type="floating"><parent link="world"/><child link="rig"/></joint>
      <joint name="turn" type="revolute"><parent link="rig"/><child link="tool"/>
        <axis xyz="0 0 1"/><limit lower="-1" upper="1"/></joint>
    </robot>"#;
    let kin = Kinematics::parse(RIG).expect("rig");
    assert!(kin.path("rig", "tool").is_ok());
    assert_eq!(
        kin.path("world", "tool"),
        Err(KinematicsError::Held("mount".to_owned()))
    );
    assert!(matches!(
        kin.poses(&[vec![0.0]], &["tool".to_owned()], "world"),
        Err(KinematicsError::Held(_))
    ));
}
