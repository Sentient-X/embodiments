//! The fit on a made-up arm, sighted without noise: it recovers what the views determine,
//! names what they do not, and reads the same whether the camera rides the arm or watches it.

use std::collections::BTreeMap;

use nalgebra::{Point3, Vector3};
use sx_calibrate::board::{Board, Corner};
use sx_calibrate::fit::{Camera, MountSource, Sighting, Solution, Target, fit, pose_of_transform};
use sx_calibrate::pose::{Pose, pose_from_rows, pose_of};
use sx_embodiment_drivers::kinematics::Tree;
use sx_jaw::lens::Lens;

/// Four joints in a row; a camera (`eye`) on the last link looking along the arm and one
/// (`post`) on the base looking back at it.
const REACH: &str = r#"<robot name="reach">
  <link name="base"/><link name="l1"/><link name="l2"/><link name="l3"/><link name="l4"/>
  <link name="eye"/><link name="post"/>
  <joint name="j1" type="revolute"><parent link="base"/><child link="l1"/>
    <origin xyz="0 0 0.2"/><axis xyz="0 0 1"/><limit lower="-3" upper="3" effort="1" velocity="1"/></joint>
  <joint name="j2" type="revolute"><parent link="l1"/><child link="l2"/>
    <origin xyz="0.2 0 0"/><axis xyz="0 1 0"/><limit lower="-3" upper="3" effort="1" velocity="1"/></joint>
  <joint name="j3" type="revolute"><parent link="l2"/><child link="l3"/>
    <origin xyz="0.2 0 0"/><axis xyz="0 1 0"/><limit lower="-3" upper="3" effort="1" velocity="1"/></joint>
  <joint name="j4" type="revolute"><parent link="l3"/><child link="l4"/>
    <origin xyz="0.15 0 0"/><axis xyz="1 0 0"/><limit lower="-3" upper="3" effort="1" velocity="1"/></joint>
  <joint name="eye_mount" type="fixed"><parent link="l4"/><child link="eye"/>
    <origin xyz="0.03 0 0.04" rpy="0 1.5707963267948966 0"/></joint>
  <joint name="post_mount" type="fixed"><parent link="base"/><child link="post"/>
    <origin xyz="1.2 0 0.3" rpy="0 -1.5707963267948966 0"/></joint>
</robot>"#;

const JOINTS: [&str; 4] = ["j1", "j2", "j3", "j4"];
const BOARD: Board = Board::BENCH;

fn lens() -> Lens {
    Lens::new(
        1280,
        720,
        [900.0, 0.0, 640.0, 0.0, 900.0, 360.0, 0.0, 0.0, 1.0],
        "none",
        &[],
    )
    .expect("a pinhole lens")
}

/// `link_from_frame` at the true angles.
fn between(tree: &Tree, angles: &BTreeMap<String, f64>, link: &str, frame: &str) -> Pose {
    let poses = tree
        .link_poses(|name| angles.get(name).copied())
        .expect("every joint has an angle");
    let of = |name: &str| {
        let index = tree.links().iter().position(|l| l == name).expect("a link");
        pose_of_transform(&poses[index])
    };
    of(link).inverse() * of(frame)
}

/// Forty views of the board, fixed to `on` at `on_from_board`, by `camera` sitting at
/// `carrier_from_camera` on `carrier`; the joints report their true angle less `wrong`.
fn views(
    tree: &Tree,
    camera: &str,
    carrier: &str,
    carrier_from_camera: &Pose,
    on: &str,
    on_from_board: &Pose,
    wrong: [f64; 4],
) -> Vec<Sighting> {
    let mut state = 0x2545_f491_u64;
    let mut next = || {
        state = state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        ((state >> 33) as f64 / f64::from(1_u32 << 31)) * 0.7 - 0.35
    };
    (0..40)
        .map(|view| {
            let truth: BTreeMap<String, f64> =
                JOINTS.iter().map(|j| ((*j).to_owned(), next())).collect();
            let camera_from_board = (between(tree, &truth, on, carrier) * carrier_from_camera)
                .inverse()
                * on_from_board;
            let corners = (0..BOARD.corners())
                .map(|id| {
                    let at = BOARD.corner(id);
                    let p = camera_from_board * Point3::new(at[0], at[1], at[2]);
                    Corner {
                        id,
                        pixel: lens().project([p.x, p.y, p.z]).expect("in front"),
                    }
                })
                .collect();
            Sighting {
                source: format!("made-up:{view}"),
                camera: camera.to_owned(),
                lens: lens(),
                position: JOINTS
                    .iter()
                    .zip(wrong)
                    .map(|(j, wrong)| ((*j).to_owned(), truth[*j] - wrong))
                    .collect(),
                corners,
                camera_from_board,
            }
        })
        .collect()
}

fn zero<'a>(solution: &'a Solution, joint: &str) -> &'a sx_calibrate::fit::Zero {
    solution
        .zeros
        .iter()
        .find(|zero| zero.joint == joint)
        .expect("the joint is in the answer")
}

#[test]
fn a_camera_on_the_arm_sighting_a_table_board_recovers_the_inner_zeros_and_its_mount() {
    let tree = Tree::parse(REACH).expect("the arm");
    let described = between(
        &tree,
        &BTreeMap::from_iter(JOINTS.map(|j| (j.to_owned(), 0.0))),
        "l4",
        "eye",
    );
    // A third of a radian about its own axis and a few millimetres off the description.
    let mount = described
        * pose_of(
            Vector3::new(0.0, 0.0, 0.4),
            Vector3::new(0.005, -0.003, 0.002),
        );
    let table = pose_of(Vector3::new(0.0, -1.5, 0.2), Vector3::new(0.95, -0.05, 0.1));
    let sightings = views(
        &tree,
        "eye",
        "l4",
        &mount,
        "base",
        &table,
        [0.03, -0.04, 0.05, 0.0],
    );
    let cameras = [Camera {
        camera: "eye".into(),
        optical: "eye".into(),
        trusted: false,
    }];
    let target = Target {
        board: BOARD,
        on: "base".into(),
    };
    let solution = fit(&tree, &target, &cameras, &sightings).expect("a fit");

    // The first joint turns the whole arm against the table, which moving the board answers.
    assert_eq!(
        solution.undetermined.len(),
        1,
        "{:?}",
        solution.undetermined
    );
    let held = &solution.undetermined[0].joints;
    assert!(held.len() == 1 && held["j1"].abs() > 0.99, "{held:?}");
    // Held where the description has it (30 mrad was put in), not guessed.
    assert!(zero(&solution, "j1").correction_rad.abs() < 5e-3);
    // The last joint turns the camera's own link.
    assert!(zero(&solution, "j4").left.is_some());
    for (joint, wrong) in [("j2", -0.04), ("j3", 0.05)] {
        let found = zero(&solution, joint);
        assert!(found.left.is_none());
        assert!(
            (found.correction_rad - wrong).abs() < 1e-4,
            "{joint}: {} for {wrong}",
            found.correction_rad
        );
    }
    let found = &solution.mounts[0];
    assert_eq!(found.source, MountSource::Fitted);
    assert_eq!(found.carrier, "l4");
    let apart = pose_from_rows(&found.carrier_from_optical).inverse() * mount;
    assert!(apart.translation.vector.norm() < 1e-4 && apart.rotation.angle() < 1e-4);
    assert!(found.held_out.rms_px < 0.01, "{:?}", found.held_out);
}

#[test]
fn a_fixed_camera_watching_the_arm_carry_the_board_recovers_every_zero_but_the_boards_own() {
    let tree = Tree::parse(REACH).expect("the arm");
    let rest = BTreeMap::from_iter(JOINTS.map(|j| (j.to_owned(), 0.0)));
    let post = between(&tree, &rest, "base", "post");
    let in_hand = pose_of(Vector3::new(0.3, 0.2, -0.1), Vector3::new(0.05, 0.0, 0.03));
    let sightings = views(
        &tree,
        "post",
        "base",
        &post,
        "l4",
        &in_hand,
        [0.03, -0.04, 0.05, 0.02],
    );
    let cameras = [Camera {
        camera: "post".into(),
        optical: "post".into(),
        trusted: true,
    }];
    let target = Target {
        board: BOARD,
        on: "l4".into(),
    };
    let solution = fit(&tree, &target, &cameras, &sightings).expect("a fit");

    assert!(
        solution.undetermined.is_empty(),
        "{:?}",
        solution.undetermined
    );
    assert!(zero(&solution, "j4").left.is_some());
    for (joint, wrong) in [("j1", 0.03), ("j2", -0.04), ("j3", 0.05)] {
        let found = zero(&solution, joint);
        assert!(
            found.left.is_none() && (found.correction_rad - wrong).abs() < 1e-4,
            "{joint}: {found:?} for {wrong}"
        );
    }
    assert_eq!(solution.mounts[0].source, MountSource::Described);
    assert!(solution.mounts[0].held_out.rms_px < 0.01);
}

#[test]
fn a_view_that_lacks_a_joint_between_the_camera_and_the_board_is_refused_by_name() {
    let tree = Tree::parse(REACH).expect("the arm");
    let rest = BTreeMap::from_iter(JOINTS.map(|j| (j.to_owned(), 0.0)));
    let mount = between(&tree, &rest, "l4", "eye");
    let table = pose_of(Vector3::new(0.0, -1.5, 0.2), Vector3::new(0.95, -0.05, 0.1));
    let mut sightings = views(&tree, "eye", "l4", &mount, "base", &table, [0.0; 4]);
    sightings[7].position.remove("j2");
    let cameras = [Camera {
        camera: "eye".into(),
        optical: "eye".into(),
        trusted: false,
    }];
    let target = Target {
        board: BOARD,
        on: "base".into(),
    };
    let refusal = fit(&tree, &target, &cameras, &sightings).expect_err("a view lacks j2");
    assert!(refusal.contains("made-up:7 reports no j2"), "{refusal}");
}

#[test]
fn a_fixed_camera_and_a_table_board_alone_say_nothing_about_joints() {
    let tree = Tree::parse(REACH).expect("the arm");
    let rest = BTreeMap::from_iter(JOINTS.map(|j| (j.to_owned(), 0.0)));
    let post = between(&tree, &rest, "base", "post");
    let table = pose_of(Vector3::new(0.0, 1.5, 0.2), Vector3::new(0.6, -0.05, 0.1));
    let sightings = views(&tree, "post", "base", &post, "base", &table, [0.0; 4]);
    let cameras = [Camera {
        camera: "post".into(),
        optical: "post".into(),
        trusted: false,
    }];
    let target = Target {
        board: BOARD,
        on: "base".into(),
    };
    let refusal = fit(&tree, &target, &cameras, &sightings).expect_err("nothing to fit");
    assert!(
        refusal.contains("no camera has a view with a joint between"),
        "{refusal}"
    );
}
