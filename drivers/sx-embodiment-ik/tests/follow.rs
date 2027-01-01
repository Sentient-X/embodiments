//! A recorded motion followed by a body: where it is stood, what it reaches, how fast it goes.

// A moment's index in a short motion, as f64.
#![allow(clippy::cast_precision_loss)]

use sx_embodiment_ik::follow::{Motion, Stand};
use sx_embodiment_ik::placement::Placement;
use sx_embodiment_ik::whole::{Kinematics, KinematicsError};
use sx_frames::{Rigid, about};

const PAIR: &str =
    include_str!("../../../assets/sentient_static_upper_body/sentient_static_upper_body.urdf");
const FIVE: &str = include_str!("../../../assets/so101/so101.urdf");

const HERE: Placement = Placement {
    yaw: 0.0,
    translation: [0.0; 3],
};

/// A motion the body can make, because its own joints made it.
struct Made {
    kinematics: Kinematics,
    tips: Vec<String>,
    moving: Vec<String>,
    ready: Vec<f64>,
    at_s: Vec<f64>,
    q: Vec<Vec<f64>>,
    goals: Vec<Vec<Rigid>>,
}

fn made(urdf: &str, chains: &[Vec<String>], moments: usize) -> Made {
    let kinematics = Kinematics::parse(urdf).expect("a tree");
    let tips: Vec<String> = chains
        .iter()
        .map(|joints| kinematics.chain_for(joints).expect("a chain").1)
        .collect();
    let moving: Vec<String> = chains.concat();
    let names = kinematics.joints();
    let ready = vec![0.0; names.len()];
    let q: Vec<Vec<f64>> = (0..moments)
        .map(|moment| {
            let mut q = ready.clone();
            for (k, joint) in moving.iter().enumerate() {
                let axis = names.iter().position(|name| name == joint).expect("named");
                let [low, high] = kinematics.limits()[axis].unwrap_or([-1.0, 1.0]);
                let phase = moment as f64 * 0.05 + k as f64;
                q[axis] = f64::midpoint(low, high) + 0.15 * (high - low) * phase.sin();
            }
            q
        })
        .collect();
    let goals = kinematics
        .poses(&q, &tips, kinematics.root())
        .expect("poses");
    Made {
        at_s: (0..moments).map(|moment| moment as f64 * 0.1).collect(),
        kinematics,
        tips,
        moving,
        ready,
        q,
        goals,
    }
}

fn pair(moments: usize) -> Made {
    let arm = |side: &str| {
        [
            "shoulder_pitch",
            "shoulder_roll",
            "upper_arm_yaw",
            "elbow_pitch",
            "forearm_yaw",
            "wrist_pitch",
            "wrist_roll",
        ]
        .map(|joint| format!("{side}_{joint}_joint"))
        .to_vec()
    };
    made(PAIR, &[arm("left"), arm("right")], moments)
}

fn five(moments: usize) -> Made {
    let arm = [
        "shoulder_pan",
        "shoulder_lift",
        "elbow_flex",
        "wrist_flex",
        "wrist_roll",
    ];
    made(FIVE, &[arm.map(str::to_owned).to_vec()], moments)
}

impl Made {
    fn motion<'a>(
        &'a self,
        goals: &'a [Vec<Rigid>],
        ways: &'a [Vec<Option<Rigid>>],
        speed: &'a [Option<f64>],
    ) -> Motion<'a> {
        Motion {
            at_s: &self.at_s,
            goals,
            tips: &self.tips,
            ways,
            moving: &self.moving,
            speed,
            ready: &self.ready,
            within_m: 0.005,
            within_rad: 5.0_f64.to_radians(),
        }
    }

    fn held(&self) -> Vec<Vec<Option<Rigid>>> {
        vec![vec![Some(Rigid::IDENTITY); self.tips.len()]]
    }

    /// The same motion seen from a scene the body does not stand in the middle of.
    fn elsewhere(&self) -> Vec<Vec<Rigid>> {
        let scene = Rigid {
            r: about([0.0, 0.0, 1.0], 2.0),
            t: [3.0, -2.0, 0.7],
        };
        self.goals
            .iter()
            .map(|row| row.iter().map(|goal| scene.then(goal)).collect())
            .collect()
    }

    fn fastest(&self, q: &[Vec<f64>]) -> f64 {
        q.windows(2)
            .zip(self.at_s.windows(2))
            .flat_map(|(q, at)| {
                let within = at[1] - at[0];
                q[0].iter()
                    .zip(&q[1])
                    .map(move |(a, b)| (b - a).abs() / within)
            })
            .fold(0.0, f64::max)
    }
}

#[test]
fn a_body_follows_what_it_did_from_where_it_stood() {
    let made = pair(60);
    let (ways, speed) = (made.held(), vec![Some(2.5); made.moving.len()]);
    let motion = made.motion(&made.goals, &ways, &speed);
    let here = Stand {
        way: 0,
        root_from_scene: HERE,
    };
    let followed = made.kinematics.follow(motion, &[here]).expect("followed");
    assert!(followed.reached >= 1.0, "{}", followed.reached);
    assert!(made.fastest(&followed.q) <= 2.5 + 1e-6);
    // What it says it reached is where the tree puts the tools.
    let at = made
        .kinematics
        .poses(&followed.q, &made.tips, made.kinematics.root())
        .expect("poses");
    for (at, goals) in at.iter().flatten().zip(made.goals.iter().flatten()) {
        let off = (0..3).map(|k| (at.t[k] - goal(goals, k)).powi(2));
        assert!(off.sum::<f64>().sqrt() <= 0.005);
    }
    // The joints nobody named stay where they were.
    let names = made.kinematics.joints();
    for (axis, name) in names.iter().enumerate() {
        if !made.moving.iter().any(|moving| moving == name) {
            assert!(followed.q.iter().all(|q| q[axis].to_bits() == 0));
        }
    }
}

fn goal(pose: &Rigid, k: usize) -> f64 {
    pose.t[k]
}

#[test]
fn a_motion_somewhere_else_is_stood_before() {
    let made = pair(40);
    let goals = made.elsewhere();
    let (ways, speed) = (made.held(), vec![Some(2.5); made.moving.len()]);
    let motion = made.motion(&goals, &ways, &speed);
    let here = Stand {
        way: 0,
        root_from_scene: HERE,
    };
    let stood = made.kinematics.follow(motion, &[here]).expect("followed");
    assert!(stood.reached <= 0.0, "it is metres away: {}", stood.reached);
    let stands = made.kinematics.stand(motion).expect("stands");
    let found = made.kinematics.follow(motion, &stands).expect("followed");
    assert!(found.reached >= 0.95, "{}", found.reached);
    // A stand that is given is never lost to the ones beside it.
    let both = [vec![here], stands.clone()].concat();
    let kept = made.kinematics.follow(motion, &both).expect("followed");
    assert!(kept.reached >= found.reached);
    // The same question has the same answer.
    assert_eq!(made.kinematics.stand(motion).expect("stands"), stands);
}

#[test]
fn a_slow_joint_follows_less_and_is_never_outrun() {
    let made = pair(60);
    let ways = made.held();
    let here = [Stand {
        way: 0,
        root_from_scene: HERE,
    }];
    let needed = made.fastest(&made.q);
    let slow = vec![Some(0.3 * needed); made.moving.len()];
    let followed = made
        .kinematics
        .follow(made.motion(&made.goals, &ways, &slow), &here)
        .expect("followed");
    assert!(made.fastest(&followed.q) <= 0.3 * needed + 1e-6);
    assert!(followed.reached < 1.0);
    let free = vec![None; made.moving.len()];
    let followed = made
        .kinematics
        .follow(made.motion(&made.goals, &ways, &free), &here)
        .expect("followed");
    assert!(followed.reached >= 1.0, "{}", followed.reached);
}

#[test]
fn an_infinite_angle_asks_only_for_the_position() {
    // Five joints cannot take every turn: turn each goal away from what the arm did.
    let made = five(40);
    let turned: Vec<Vec<Rigid>> = made
        .goals
        .iter()
        .enumerate()
        .map(|(moment, row)| {
            let turn = Rigid {
                r: about([0.6, 0.8, 0.0], 0.5 + 0.02 * moment as f64),
                t: [0.0; 3],
            };
            row.iter().map(|goal| goal.then(&turn)).collect()
        })
        .collect();
    let (ways, speed) = (made.held(), vec![None; made.moving.len()]);
    let whole = made.motion(&turned, &ways, &speed);
    let here = [Stand {
        way: 0,
        root_from_scene: HERE,
    }];
    let pose = made.kinematics.follow(whole, &here).expect("followed");
    let position = Motion {
        within_rad: f64::INFINITY,
        ..whole
    };
    let position = made.kinematics.follow(position, &here).expect("followed");
    assert!(pose.reached < 0.9, "{}", pose.reached);
    assert!(position.reached >= 1.0, "{}", position.reached);
}

#[test]
fn a_tool_nobody_says_how_to_hold_starts_as_it_is_ready() {
    let made = pair(5);
    let speed = vec![None; made.moving.len()];
    let ways = vec![vec![None; made.tips.len()]];
    // The goals do not turn, so the tools keep their ready turn wherever the body stands.
    let still: Vec<Vec<Rigid>> = vec![made.goals[0].clone(); 5];
    let home = made
        .kinematics
        .poses(
            std::slice::from_ref(&made.ready),
            &made.tips,
            made.kinematics.root(),
        )
        .expect("poses");
    let there = Stand {
        way: 0,
        root_from_scene: HERE,
    };
    let near_ready: Vec<Vec<Rigid>> = still
        .iter()
        .map(|row| {
            row.iter()
                .zip(&home[0])
                .map(|(goal, home)| Rigid {
                    r: goal.r,
                    t: home.t,
                })
                .collect()
        })
        .collect();
    let followed = made
        .kinematics
        .follow(made.motion(&near_ready, &ways, &speed), &[there])
        .expect("followed");
    assert!(followed.reached >= 1.0, "{}", followed.reached);
}

#[test]
fn a_motion_that_does_not_fit_is_refused() {
    let made = pair(4);
    let (ways, speed) = (made.held(), vec![Some(1.0); made.moving.len()]);
    let good = made.motion(&made.goals, &ways, &speed);
    let here = Stand {
        way: 0,
        root_from_scene: HERE,
    };
    let refused = |motion: Motion<'_>, stands: &[Stand]| {
        matches!(
            made.kinematics.follow(motion, stands),
            Err(KinematicsError::Ask(_)
                | KinematicsError::Targets { .. }
                | KinematicsError::Positions { .. })
        )
    };
    assert!(!refused(good, &[here]));
    assert!(refused(good, &[]));
    assert!(refused(good, &[Stand { way: 1, ..here }]));
    let backwards: Vec<f64> = made.at_s.iter().rev().copied().collect();
    assert!(refused(
        Motion {
            at_s: &backwards,
            ..good
        },
        &[here]
    ));
    assert!(refused(Motion { goals: &[], ..good }, &[here]));
    let still = vec![Some(0.0); made.moving.len()];
    assert!(refused(
        Motion {
            speed: &still,
            ..good
        },
        &[here]
    ));
    assert!(refused(
        Motion {
            ready: &[0.0],
            ..good
        },
        &[here]
    ));
    let one = vec![made.goals[0][..1].to_vec(); 4];
    assert!(refused(
        Motion {
            goals: &one,
            ..good
        },
        &[here]
    ));
}
