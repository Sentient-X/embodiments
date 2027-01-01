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

/// Every joint of `chains` swinging about the middle of its limits, from `phase` on.
fn made(urdf: &str, chains: &[Vec<String>], moments: usize, phase: f64) -> Made {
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
                let phase = phase + moment as f64 * 0.05 + k as f64;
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
    made(PAIR, &[arm("left"), arm("right")], moments, 0.0)
}

fn five(moments: usize, phase: f64) -> Made {
    let arm = [
        "shoulder_pan",
        "shoulder_lift",
        "elbow_flex",
        "wrist_flex",
        "wrist_roll",
    ];
    made(FIVE, &[arm.map(str::to_owned).to_vec()], moments, phase)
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
    let stand = || made.kinematics.stand(motion, &[], None).expect("stands");
    let stands = stand();
    let found = made.kinematics.follow(motion, &stands).expect("followed");
    assert!(found.reached >= 0.95, "{}", found.reached);
    // The same question has the same answer.
    assert_eq!(stand(), stands);
    let again = made.kinematics.follow(motion, &stands).expect("followed");
    assert_eq!(again, found);
}

/// Five joints reach few poses from few places, so a search can miss the place a caller has.
#[test]
fn a_search_is_never_worse_than_the_placement_it_is_given() {
    let (yaw, t) = (2.0_f64, [3.0, -2.0, 0.7]);
    let (s, c) = yaw.sin_cos();
    for phase in [0.0, 1.0, 2.0, 3.0, 4.0] {
        let made = five(40, phase);
        let goals = made.elsewhere();
        let (ways, speed) = (made.held(), vec![None; made.moving.len()]);
        let motion = made.motion(&goals, &ways, &speed);
        // Where the arm stood: the inverse of what `elsewhere` did to the scene.
        let stood = Stand {
            way: 0,
            root_from_scene: Placement {
                yaw: -yaw,
                translation: [-(c * t[0] + s * t[1]), s * t[0] - c * t[1], -t[2]],
            },
        };
        let today = made.kinematics.follow(motion, &[stood]).expect("followed");
        assert!(today.reached >= 1.0, "{phase}: {}", today.reached);
        let stands = made.kinematics.stand(motion, &[stood], None);
        let stands = stands.expect("stands");
        assert!(stands.contains(&stood), "it is answered as it was given");
        let found = made.kinematics.follow(motion, &stands).expect("followed");
        assert!(found.reached >= today.reached, "{phase}: {}", found.reached);
    }
}

#[test]
fn a_body_stands_at_a_height_it_may_have() {
    let made = pair(20);
    let goals = made.elsewhere();
    let (ways, speed) = (made.held(), vec![Some(2.5); made.moving.len()]);
    let motion = made.motion(&goals, &ways, &speed);
    let up = |stand: &Stand| -stand.root_from_scene.translation[2];
    for [low, high] in [[0.7, 0.7], [0.6, 0.65]] {
        let stands = made.kinematics.stand(motion, &[], Some([low, high]));
        for stand in stands.expect("stands") {
            let up = up(&stand);
            assert!(
                (low..=high).contains(&up),
                "{up} is not from {low} to {high}"
            );
        }
    }
    let refused = |given: &[Stand], height| {
        let stands = made.kinematics.stand(motion, given, Some(height));
        matches!(stands, Err(KinematicsError::Ask(_)))
    };
    let floor = Stand {
        way: 0,
        root_from_scene: HERE,
    };
    assert!(!refused(&[floor], [0.0, 0.0]));
    assert!(refused(&[floor], [0.5, 0.7]), "it is not at that height");
    assert!(refused(&[], [0.7, 0.5]));
    assert!(refused(&[], [f64::NAN, 0.5]));
}

/// A joint nobody gives a speed is held back by nothing, so a path with a jump in it reaches as
/// much as one without. The one that moves least is the answer, and it says which joints were
/// free to jump.
#[test]
fn joints_with_no_speed_do_not_jump_where_they_need_not() {
    let link = |name: &str| format!("<link name='{name}'/>");
    let joint = |name: &str, parent: &str, child: &str, kind: &str, x: f64| {
        let limit = "<limit lower='-3' upper='3' effort='1' velocity='1'/>";
        format!(
            "<joint name='{name}' type='{kind}'><parent link='{parent}'/><child link='{child}'/>\
             <origin xyz='{x} 0 0'/><axis xyz='0 0 1'/>{limit}</joint>"
        )
    };
    let urdf = [
        "<robot name='two'>".to_owned(),
        ["base", "upper", "lower", "tip"].map(link).concat(),
        joint("shoulder", "base", "upper", "revolute", 0.0),
        joint("elbow", "upper", "lower", "revolute", 0.5),
        joint("end", "lower", "tip", "fixed", 0.4),
        "</robot>".to_owned(),
    ]
    .concat();
    let names = ["shoulder", "elbow"].map(str::to_owned).to_vec();
    let mut made = made(&urdf, std::slice::from_ref(&names), 90, 0.0);
    made.at_s = (0..90).map(|moment| f64::from(moment) / 30.0).collect();
    // The elbow either way reaches each of these points.
    made.q = (0..90)
        .map(|moment| {
            vec![
                0.2 + 0.005 * f64::from(moment),
                1.6 - 0.003 * f64::from(moment),
            ]
        })
        .collect();
    made.goals = made
        .kinematics
        .poses(&made.q, &made.tips, made.kinematics.root())
        .expect("poses");
    let here = [Stand {
        way: 0,
        root_from_scene: HERE,
    }];
    let ways = made.held();
    for speed in [vec![None; 2], vec![Some(2.5), None], vec![Some(2.5); 2]] {
        let motion = Motion {
            within_rad: f64::INFINITY,
            ..made.motion(&made.goals, &ways, &speed)
        };
        let followed = made.kinematics.follow(motion, &here).expect("followed");
        assert!(followed.reached >= 1.0, "{}", followed.reached);
        let step = made.fastest(&followed.q) / 30.0;
        assert!(step < 0.05, "a joint went {step} rad in one sample");
        let free: Vec<String> = names
            .iter()
            .zip(&speed)
            .filter(|(_, speed)| speed.is_none())
            .map(|(name, _)| name.clone())
            .collect();
        assert_eq!(followed.unlimited, free);
    }
}

/// The same motion looked at more or less often, or at uneven times, is the same motion.
#[test]
fn how_often_a_motion_is_sampled_does_not_change_its_score() {
    let lasts_s = 8.0;
    let score = |at_s: Vec<f64>, most: f64| {
        let mut made = pair(2);
        let (names, limits) = (made.kinematics.joints(), made.kinematics.limits());
        made.q = at_s
            .iter()
            .map(|t| {
                let mut q = made.ready.clone();
                for (k, joint) in made.moving.iter().enumerate() {
                    let axis = names.iter().position(|name| name == joint).expect("named");
                    let [low, high] = limits[axis].expect("limited");
                    let swing = (1.2 * t + k as f64).sin();
                    q[axis] = f64::midpoint(low, high) + 0.15 * (high - low) * swing;
                }
                q
            })
            .collect();
        made.goals = made
            .kinematics
            .poses(&made.q, &made.tips, made.kinematics.root())
            .expect("poses");
        made.at_s = at_s;
        let (ways, speed) = (made.held(), vec![Some(most); made.moving.len()]);
        let here = Stand {
            way: 0,
            root_from_scene: HERE,
        };
        let motion = made.motion(&made.goals, &ways, &speed);
        let followed = made.kinematics.follow(motion, &[here]).expect("followed");
        assert!(made.fastest(&followed.q) <= most + 1e-6);
        followed.reached
    };
    let even = |rate: f64| {
        let count = (lasts_s * rate).round();
        let mut at_s = Vec::new();
        while (at_s.len() as f64) < count {
            at_s.push(at_s.len() as f64 / rate);
        }
        at_s
    };
    let uneven: Vec<f64> = even(20.0)
        .iter()
        .enumerate()
        .map(|(k, t)| t + 0.02 * (k as f64 * 2.4).sin())
        .collect();
    // Slower than the motion at its fastest, so some of it is passed over. A tighter speed has
    // it pass over more, and each pass begins and ends on a sample: the scores then differ more.
    let scores = [even(10.0), even(30.0), even(60.0), uneven].map(|at| score(at, 1.5));
    let (low, high) = scores
        .iter()
        .fold((1.0_f64, 0.0_f64), |(a, b), v| (a.min(*v), b.max(*v)));
    assert!(high < 1.0, "nothing was passed over, so nothing was tested");
    assert!(high - low <= 0.02, "{scores:?}");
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

/// Each goal is 4 mm and 4 degrees from a pose the arm was in: inside what is allowed, and no
/// pose of five joints is exactly there. An answer that trades the one for the other at a fixed
/// rate ends outside.
#[test]
fn a_pose_that_is_near_enough_is_found_where_none_is_exact() {
    let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let here = [Stand {
        way: 0,
        root_from_scene: HERE,
    }];
    for turned in axes {
        for shifted in axes {
            let made = five(40, 0.0);
            let off = Rigid {
                r: about(turned, 4.0_f64.to_radians()),
                t: shifted.map(|v| 0.004 * v),
            };
            let goals: Vec<Vec<Rigid>> = made
                .goals
                .iter()
                .map(|row| row.iter().map(|goal| goal.then(&off)).collect())
                .collect();
            let (ways, speed) = (made.held(), vec![None; made.moving.len()]);
            let motion = made.motion(&goals, &ways, &speed);
            let followed = made.kinematics.follow(motion, &here).expect("followed");
            println!("{turned:?} {shifted:?} {}", followed.reached);
            assert!(followed.reached >= 1.0, "{}", followed.reached);
        }
    }
}

#[test]
fn an_infinite_angle_asks_only_for_the_position() {
    // Five joints cannot take every turn: turn each goal away from what the arm did.
    let made = five(40, 0.0);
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

#[test]
fn what_is_not_a_number_is_refused() {
    let made = pair(4);
    let (ways, speed) = (made.held(), vec![Some(1.0); made.moving.len()]);
    let good = made.motion(&made.goals, &ways, &speed);
    let here = Stand {
        way: 0,
        root_from_scene: HERE,
    };
    let refused = |motion: Motion<'_>, stand: Stand| {
        let asked = |told| matches!(told, KinematicsError::Ask(_));
        made.kinematics.follow(motion, &[stand]).is_err_and(asked)
            && made
                .kinematics
                .stand(motion, &[stand], None)
                .is_err_and(asked)
    };
    let mut lost = made.goals.clone();
    lost[2][0].t[1] = f64::NAN;
    assert!(refused(
        Motion {
            goals: &lost,
            ..good
        },
        here
    ));
    let never = vec![0.0, 0.1, f64::NAN, 0.3];
    assert!(refused(
        Motion {
            at_s: &never,
            ..good
        },
        here
    ));
    let unsaid = vec![Some(f64::NAN); made.moving.len()];
    assert!(refused(
        Motion {
            speed: &unsaid,
            ..good
        },
        here
    ));
    let nowhere = Placement {
        yaw: f64::NAN,
        ..HERE
    };
    assert!(refused(
        good,
        Stand {
            root_from_scene: nowhere,
            ..here
        }
    ));
}

#[test]
fn a_joint_that_is_ready_where_it_cannot_be_is_refused_by_name() {
    let made = pair(4);
    let (ways, speed) = (made.held(), vec![Some(1.0); made.moving.len()]);
    let here = Stand {
        way: 0,
        root_from_scene: HERE,
    };
    let axis = made
        .kinematics
        .limits()
        .iter()
        .position(Option::is_some)
        .expect("a joint with limits");
    let [_, high] = made.kinematics.limits()[axis].expect("limited");
    let mut ready = made.ready.clone();
    ready[axis] = high + 0.1;
    let outside = Motion {
        ready: &ready,
        ..made.motion(&made.goals, &ways, &speed)
    };
    let told = made
        .kinematics
        .follow(outside, &[here])
        .expect_err("refused");
    assert!(told.to_string().contains(made.kinematics.joints()[axis]));
}
