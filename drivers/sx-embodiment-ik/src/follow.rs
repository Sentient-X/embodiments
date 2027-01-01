//! Following a motion: where to stand a body, and the joints with which its tools go through a
//! recorded sequence of poses in time.
//!
//! [`Kinematics::stand`] searches for the placements (a shift and a turn about the vertical)
//! from which the tools reach most of the motion: pose by pose on a few moments at first, then
//! by the path. The placements a caller already has are answered with the ones found, so what
//! is followed from the answer is never worse than from those. [`Kinematics::follow`] is given
//! placements and answers with the best of them and its joint path. A pose reached alone is not
//! yet a motion, so every placement is scored by its path: many joint paths are grown along the
//! motion, each from another start, and the chain through them that reaches the most while no
//! joint outruns its speed, and then moves the joints least, is kept ([`crate::chain`]).
//!
//! The body is one tree. Several robots that share a cell are followed together as the one
//! composed tree they are, and a base that drives is moving joints above the body's root.
//!
//! The steps here are damped least squares with the positions kept inside the joint limits, not
//! the station's constrained program: a search asks for some hundred thousand of them, and the
//! answer is measured on the tree itself. Nothing here knows of collisions or balance.

use sx_frames::linalg::{Vec3, dot, norm, scale, sub, transpose};
use sx_frames::{Rigid, about, matrix_rotation_vector};

use crate::chain::{Candidates, Worth, best_chain};
use crate::placement::Placement;
use crate::qp::{cholesky, cholesky_solve};
use crate::whole::{Kinematics, KinematicsError};
use crate::{Frames, Model};

/// What a radian of a tool's turn counts for beside a metre of its distance, in a step.
const M_PER_RAD: f64 = 0.3;
/// How often the two are weighed again for a pose that is missed, and how many times over what
/// is allowed a miss is given up at once.
const FAIR: usize = 3;
const HOPELESS: f64 = 4.0;
/// A step settles to this share of the tolerance asked for.
const SETTLED: f64 = 0.2;
/// Joint states sampled over the limits: where a search and a path may start.
const SAMPLED: usize = 2048;
/// Moments a placement is searched on, and how many placements [`Kinematics::stand`] finds.
const JUDGED: usize = 20;
const STANDS: usize = 3;
/// Placements tried for each way at first, then in each of the rounds around the best ones.
const FIRST: usize = 48;
const ROUNDS: usize = 6;
const DRAWN: usize = 24;
const ELITE: usize = 5;
/// Moments paths are grown from and the starts taken at each: for the answer, and to compare
/// placements by.
const THOROUGH: (usize, usize) = (4, 10);
const THIN: (usize, usize) = (3, 4);
/// Placements compared by their paths around the best one, at each of these distances.
const NEARER_M: [f64; 3] = [0.06, 0.03, 0.015];
const NEARER: usize = 8;
/// How far a tool is from where its body turns, about: what makes a turn of a shift.
const REACH_M: f64 = 0.4;
/// A given placement stands at a height it is allowed when it is within this of one, metres.
const SAME_HEIGHT_M: f64 = 1e-6;

/// A motion, and the tools that are to follow it.
#[derive(Clone, Copy, Debug)]
pub struct Motion<'a> {
    /// When each moment is, seconds, increasing.
    pub at_s: &'a [f64],
    /// `scene_from_goal`, `[moment][tool]`.
    pub goals: &'a [Vec<Rigid>],
    /// The link that carries each tool.
    pub tips: &'a [String],
    /// The ways the tools may take their goals, `[way][tool]`: `goal_from_tip`, or `None` for a
    /// tool nobody says how to hold, which keeps the turn from its own ready pose that the goal
    /// makes from its first.
    pub ways: &'a [Vec<Option<Rigid>>],
    /// The joints that may move; every other holds its `ready` position.
    pub moving: &'a [String],
    /// The most each of `moving` moves in a second; `None` where nobody states it. Nothing
    /// holds such a joint back, and [`Followed::unlimited`] names it.
    pub speed: &'a [Option<f64>],
    /// One position for every joint ([`Kinematics::joints`] order), within its limits.
    pub ready: &'a [f64],
    /// A tool is at its goal within this distance and angle. An infinite angle asks only for
    /// the position.
    pub within_m: f64,
    pub within_rad: f64,
}

/// A body stood before the motion: `root_from_scene`, and which of the motion's ways it takes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stand {
    pub way: usize,
    pub root_from_scene: Placement,
}

impl Stand {
    /// How high the body's root is in the scene.
    fn height(&self) -> f64 {
        -self.root_from_scene.translation[2]
    }
}

/// A motion followed from one stand.
#[derive(Clone, Debug, PartialEq)]
pub struct Followed {
    pub stand: Stand,
    /// The joints that move a tool and whose speed nobody states: the path is in time only as
    /// far as the other joints go, because these are taken to be wherever they are asked.
    pub unlimited: Vec<String>,
    /// Every joint at every moment, no joint outrunning its speed.
    pub q: Vec<Vec<f64>>,
    /// How far each tool is from its goal at `q`, `[moment][tool]`.
    pub miss: Vec<Vec<Miss>>,
    /// The share of the tools' goals that `q` reaches.
    pub reached: f64,
}

/// How far a tool is from its goal: metres, and radians (0 when no angle is asked for).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Miss {
    pub m: f64,
    pub rad: f64,
}

/// Numbers that are the same on every run.
struct Draw(u64);

impl Draw {
    /// In `[0, 1)`.
    fn uniform(&mut self) -> f64 {
        // SplitMix64.
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        ((z ^ (z >> 31)) >> 11) as f64 / (1_u64 << 53) as f64
    }

    fn normal(&mut self) -> f64 {
        let radius = (-2.0 * (1.0 - self.uniform()).ln()).sqrt();
        radius * (std::f64::consts::TAU * self.uniform()).cos()
    }

    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    fn below(&mut self, count: usize) -> usize {
        ((self.uniform() * count as f64) as usize).min(count - 1)
    }
}

/// How near the tools are to their goals.
#[derive(Clone, Copy, Debug)]
struct Near {
    reached: usize,
    /// 0 when every tool is exactly there, 1 when every tool is far off.
    off: f64,
}

/// Tools that share a moving joint, and every joint that moves them, by index. Two arms on a
/// fixed stand are two of these, each on its own time; two arms on one turning waist are one.
struct Arms<'a> {
    model: &'a Model,
    motion: Motion<'a>,
    /// Which of the motion's tools these are, and the links that carry them.
    tools: Vec<usize>,
    tips: Vec<usize>,
    /// Indices into [`Kinematics::joints`], with each one's limits and speed.
    moving: Vec<usize>,
    limits: Vec<[f64; 2]>,
    speed: Vec<Option<f64>>,
    /// Those of them whose speed nobody states, as indices into [`Motion::moving`].
    free: Vec<usize>,
    /// Each tool's pose at the ready position.
    home: Vec<Rigid>,
    /// Joint states over the limits, the ready one first, and the tools' poses at each.
    sampled: Vec<(Vec<f64>, Vec<Rigid>)>,
    frames: Frames,
    linear: Vec<Vec3>,
    angular: Vec<Vec3>,
    normal: Vec<f64>,
    pull: Vec<f64>,
}

impl<'a> Arms<'a> {
    /// Every tool of `motion`, those that share a moving joint together.
    fn of(
        kinematics: &'a Kinematics,
        motion: Motion<'a>,
        draw: &mut Draw,
    ) -> Result<Vec<Self>, KinematicsError> {
        check(kinematics, &motion)?;
        let moving = motion
            .moving
            .iter()
            .map(|name| kinematics.axis(name))
            .collect::<Result<Vec<_>, _>>()?;
        let mut groups: Vec<(Vec<usize>, Vec<usize>)> = Vec::new();
        for (tool, tip) in motion.tips.iter().enumerate() {
            let above = kinematics.path(kinematics.root(), tip)?;
            let mut joined = (
                vec![tool],
                above
                    .into_iter()
                    .filter(|axis| moving.contains(axis))
                    .collect::<Vec<_>>(),
            );
            // A tool may join two groups that were apart until now.
            groups.retain(|(tools, joints)| {
                let apart = !joints.iter().any(|axis| joined.1.contains(axis));
                if !apart {
                    joined.0.extend(tools);
                    joined.1.extend(joints);
                }
                apart
            });
            groups.push(joined);
        }
        groups
            .into_iter()
            .map(|(mut tools, joints)| {
                tools.sort_unstable();
                let chosen: Vec<usize> = (0..moving.len())
                    .filter(|&k| joints.contains(&moving[k]))
                    .collect();
                Self::new(kinematics, motion, tools, &chosen, draw)
            })
            .collect()
    }

    /// `tools` of the motion, moved by the joints `chosen` (indices into `motion.moving`).
    fn new(
        kinematics: &'a Kinematics,
        motion: Motion<'a>,
        tools: Vec<usize>,
        chosen: &[usize],
        draw: &mut Draw,
    ) -> Result<Self, KinematicsError> {
        let model = kinematics.model();
        let moving = chosen
            .iter()
            .map(|&k| kinematics.axis(&motion.moving[k]))
            .collect::<Result<Vec<_>, _>>()?;
        let tips = tools
            .iter()
            .map(|&tool| kinematics.link(&motion.tips[tool]))
            .collect::<Result<Vec<_>, _>>()?;
        let all = kinematics.limits();
        // A joint with no limit turns freely: one turn holds all its poses, and it may go on.
        let limits = moving
            .iter()
            .map(|&axis| all[axis].unwrap_or([f64::NEG_INFINITY, f64::INFINITY]))
            .collect();
        let frames = model.poses(motion.ready);
        let count = model.axes().len();
        let mut arms = Self {
            home: tips.iter().map(|&tip| frames.links[tip]).collect(),
            model,
            motion,
            tools,
            tips,
            limits,
            speed: chosen.iter().map(|&k| motion.speed[k]).collect(),
            free: chosen
                .iter()
                .copied()
                .filter(|&k| motion.speed[k].is_none())
                .collect(),
            sampled: Vec::new(),
            frames,
            linear: vec![[0.0; 3]; count],
            angular: vec![[0.0; 3]; count],
            normal: vec![0.0; moving.len() * moving.len()],
            pull: vec![0.0; moving.len()],
            moving,
        };
        arms.sample(draw);
        Ok(arms)
    }

    /// What each tool's link is asked at each of `moments`, in the root, from `stand`.
    fn goals(&self, stand: Stand, moments: &[usize]) -> Vec<Vec<Rigid>> {
        let Stand {
            way,
            root_from_scene,
        } = stand;
        let root = Rigid {
            r: about([0.0, 0.0, 1.0], root_from_scene.yaw),
            t: root_from_scene.translation,
        };
        let hold: Vec<Rigid> = self
            .tools
            .iter()
            .zip(&self.home)
            .map(|(&tool, home)| {
                self.motion.ways[way][tool].unwrap_or_else(|| {
                    let first = Rigid {
                        t: [0.0; 3],
                        ..root.then(&self.motion.goals[0][tool])
                    };
                    Rigid {
                        t: [0.0; 3],
                        ..first.inverse().then(home)
                    }
                })
            })
            .collect();
        moments
            .iter()
            .map(|&moment| {
                self.tools
                    .iter()
                    .zip(&hold)
                    .map(|(&tool, hold)| root.then(&self.motion.goals[moment][tool]).then(hold))
                    .collect()
            })
            .collect()
    }

    /// Each tool's distance and turn to its goal, in the root, at the poses in `frames`.
    fn miss(&self, tool: usize, goal: &Rigid) -> (Vec3, Vec3) {
        let at = self.frames.links[self.tips[tool]];
        let turn = if self.motion.within_rad.is_finite() {
            let back = Rigid {
                r: transpose(&at.r),
                t: [0.0; 3],
            };
            matrix_rotation_vector(
                &Rigid {
                    r: goal.r,
                    t: [0.0; 3],
                }
                .then(&back)
                .r,
            )
        } else {
            [0.0; 3]
        };
        (sub(goal.t, at.t), turn)
    }

    fn near(&self, goals: &[Rigid]) -> Near {
        let mut near = Near {
            reached: 0,
            off: 0.0,
        };
        for (tool, goal) in goals.iter().enumerate() {
            let (shift, turn) = self.miss(tool, goal);
            let (shift, turn) = (norm(shift), norm(turn));
            if shift <= self.motion.within_m && turn <= self.motion.within_rad {
                near.reached += 1;
            }
            near.off += 0.5 * (shift / 0.3).min(1.0) + 0.5 * (turn / 1.5).min(1.0);
        }
        near.off /= goals.len() as f64;
        near
    }

    /// Step `q` toward `goals`, at most `steps` times and each joint at most `most` a step; and
    /// where that leaves a tool outside what is allowed, look for a pose that is inside it.
    ///
    /// An arm short of joints, or at a limit, cannot be exactly there. The nearest it comes by
    /// [`M_PER_RAD`] may be 6 mm and no angle off where 4 mm and 2 degrees would do. So the
    /// distance and the angle are then weighed by what each is allowed, and in every round more
    /// by whichever is further over.
    fn settle(&mut self, q: &mut [f64], goals: &[Rigid], steps: usize, most: f64) -> Near {
        let near = self.step(q, goals, steps, most, M_PER_RAD);
        if near.reached == goals.len() || !self.motion.within_rad.is_finite() {
            return near;
        }
        let allowed = self.motion.within_m / self.motion.within_rad;
        let (mut trial, mut m_per_rad) = (q.to_vec(), allowed);
        for _ in 0..FAIR {
            let weighed = self.step(&mut trial, goals, steps, most, m_per_rad);
            if weighed.reached > near.reached {
                q.copy_from_slice(&trial);
                return weighed;
            }
            let (mut far, mut turned) = (0.0_f64, 0.0_f64);
            for (tool, goal) in goals.iter().enumerate() {
                let (shift, turn) = self.miss(tool, goal);
                far = far.max(norm(shift) / self.motion.within_m);
                turned = turned.max(norm(turn) / self.motion.within_rad);
            }
            if far.min(turned) > 1.0 || far.max(turned) > HOPELESS {
                break;
            }
            m_per_rad *= (turned.max(0.1) / far.max(0.1)).sqrt();
        }
        self.model.poses_into(q, &mut self.frames);
        near
    }

    /// [`Arms::settle`] with a radian of turn counted as `m_per_rad` metres.
    fn step(
        &mut self,
        q: &mut [f64],
        goals: &[Rigid],
        steps: usize,
        most: f64,
        m_per_rad: f64,
    ) -> Near {
        let n = self.moving.len();
        let (close_m, close_rad) = (
            SETTLED * self.motion.within_m,
            SETTLED * self.motion.within_rad,
        );
        for _ in 0..steps {
            self.model.poses_into(q, &mut self.frames);
            self.normal.fill(0.0);
            self.pull.fill(0.0);
            let mut square = 0.0;
            let mut there = true;
            for (tool, goal) in goals.iter().enumerate() {
                let (shift, turn) = self.miss(tool, goal);
                there &= norm(shift) <= close_m && norm(turn) <= close_rad;
                let turn = scale(turn, m_per_rad);
                square += norm(shift).powi(2) + norm(turn).powi(2);
                let link = self.tips[tool];
                self.linear.fill([0.0; 3]);
                self.angular.fill([0.0; 3]);
                self.model.point_jacobian(
                    &self.frames,
                    link,
                    self.frames.links[link].t,
                    &mut self.linear,
                );
                if self.motion.within_rad.is_finite() {
                    self.model
                        .angular_jacobian(&self.frames, link, &mut self.angular);
                }
                for i in 0..n {
                    let (v, w) = (self.linear[self.moving[i]], self.angular[self.moving[i]]);
                    let w = scale(w, m_per_rad);
                    self.pull[i] += dot(v, shift) + dot(w, turn);
                    for j in 0..=i {
                        let (a, b) = (self.linear[self.moving[j]], self.angular[self.moving[j]]);
                        self.normal[i * n + j] += dot(v, a) + dot(w, scale(b, m_per_rad));
                    }
                }
            }
            if there {
                break;
            }
            let damping = 1e-5 + 0.02 * square.min(0.5);
            // A joint at its limit and pulled past it takes no part in the step.
            for i in 0..n {
                let [low, high] = self.limits[i];
                let at = q[self.moving[i]];
                if (at <= low + 1e-6 && self.pull[i] < 0.0)
                    || (at >= high - 1e-6 && self.pull[i] > 0.0)
                {
                    self.pull[i] = 0.0;
                    for j in 0..n {
                        self.normal[i * n + j] = 0.0;
                        self.normal[j * n + i] = 0.0;
                    }
                }
                self.normal[i * n + i] += damping;
            }
            if !cholesky(&mut self.normal, n) {
                break;
            }
            cholesky_solve(&self.normal, n, &mut self.pull);
            for i in 0..n {
                let [low, high] = self.limits[i];
                let at = &mut q[self.moving[i]];
                *at = (*at + self.pull[i].clamp(-most, most)).clamp(low, high);
            }
        }
        self.model.poses_into(q, &mut self.frames);
        self.near(goals)
    }

    fn sample(&mut self, draw: &mut Draw) {
        self.sampled = (0..SAMPLED)
            .map(|index| {
                let mut q = self.motion.ready.to_vec();
                if index > 0 {
                    for (&axis, &[low, high]) in self.moving.iter().zip(&self.limits) {
                        let (low, high) = if low.is_finite() && high.is_finite() {
                            (low, high)
                        } else {
                            (-std::f64::consts::PI, std::f64::consts::PI)
                        };
                        q[axis] = low + (high - low) * draw.uniform();
                    }
                }
                self.model.poses_into(&q, &mut self.frames);
                let tools = self.tips.iter().map(|&t| self.frames.links[t]).collect();
                (q, tools)
            })
            .collect();
    }

    /// The `count` sampled states whose tools are nearest `goals`, by index.
    fn nearest(&self, goals: &[Rigid], count: usize) -> Vec<usize> {
        let turns = self.motion.within_rad.is_finite();
        let mut far: Vec<(f64, usize)> = self
            .sampled
            .iter()
            .enumerate()
            .map(|(index, (_, tools))| {
                let far = tools
                    .iter()
                    .zip(goals)
                    .map(|(at, goal)| {
                        let mut same = 0.0;
                        for (a, b) in at.r.iter().zip(&goal.r) {
                            same += dot(*a, *b);
                        }
                        // The chord of the turn between them, which is the turn when it is small.
                        let turn = if turns {
                            (3.0 - same).max(0.0).sqrt()
                        } else {
                            0.0
                        };
                        norm(sub(at.t, goal.t)) + 0.2 * turn
                    })
                    .sum();
                (far, index)
            })
            .collect();
        let count = count.min(far.len());
        far.select_nth_unstable_by(count - 1, |a, b| a.0.total_cmp(&b.0));
        far.truncate(count);
        far.sort_by(|a, b| a.0.total_cmp(&b.0));
        far.into_iter().map(|(_, index)| index).collect()
    }

    /// How many of its tools' goals `stand` reaches, a little less for each the further off it
    /// is: each of `moments` alone, from its nearest `seeds` starts.
    fn judge(&mut self, stand: Stand, moments: &[usize], seeds: usize, steps: usize) -> f64 {
        let tools = self.tips.len() as f64;
        let mut sum = 0.0;
        for goals in self.goals(stand, moments) {
            let mut best = f64::NEG_INFINITY;
            for start in self.nearest(&goals, seeds) {
                let mut q = self.sampled[start].0.clone();
                let near = self.settle(&mut q, &goals, steps, 0.5);
                best = best.max(near.reached as f64 - 0.1 * tools * near.off);
                if near.reached == goals.len() {
                    break;
                }
            }
            sum += best;
        }
        sum
    }

    /// Paths along `goals`, each grown both ways from one of `seeds` starts at one of `anchors`
    /// moments and continued from its own last answer.
    fn grow(&mut self, goals: &[Vec<Rigid>], (anchors, seeds): (usize, usize)) -> Grown {
        let count = goals.len();
        let mut from: Vec<usize> = (1..=anchors)
            .map(|k| k * (count - 1) / (anchors + 1))
            .collect();
        from.dedup();
        let mut grown = Grown {
            q: vec![Vec::new(); count],
            reached: vec![Vec::new(); count],
            off: vec![Vec::new(); count],
        };
        for anchor in from {
            for start in self.nearest(&goals[anchor], seeds) {
                let mut first = self.sampled[start].0.clone();
                self.settle(&mut first, &goals[anchor], 40, 0.3);
                let ahead: Vec<usize> = (anchor..count).collect();
                let behind: Vec<usize> = (0..anchor).rev().collect();
                for moments in [ahead, behind] {
                    let mut q = first.clone();
                    for moment in moments {
                        let near = self.settle(&mut q, &goals[moment], 8, 0.3);
                        let all = near.reached == self.tips.len();
                        grown.q[moment].push(self.moving.iter().map(|&axis| q[axis]).collect());
                        grown.reached[moment].push(near.reached);
                        grown.off[moment].push(if all { 0.0 } else { near.off });
                    }
                }
            }
        }
        grown
    }

    /// The best chain through the paths grown from `stand`, written into `q` at every moment,
    /// and how far each of these tools is from its goal there. Answers what the chain costs.
    fn follow(
        &mut self,
        stand: Stand,
        effort: (usize, usize),
        q: &mut [Vec<f64>],
        miss: &mut [Vec<Miss>],
    ) -> f64 {
        let every: Vec<usize> = (0..q.len()).collect();
        let goals = self.goals(stand, &every);
        let grown = self.grow(&goals, effort);
        let chain = best_chain(Candidates {
            at_s: self.motion.at_s,
            q: &grown.q,
            reached: &grown.reached,
            off: &grown.off,
            speed: &self.speed,
        })
        .expect("a motion has a moment, and a path is grown from each start");
        for (moment, (here, goals)) in chain.q.into_iter().zip(&goals).enumerate() {
            for (&axis, value) in self.moving.iter().zip(here) {
                q[moment][axis] = value;
            }
            self.model.poses_into(&q[moment], &mut self.frames);
            for (k, goal) in goals.iter().enumerate() {
                let (shift, turn) = self.miss(k, goal);
                miss[moment][self.tools[k]] = Miss {
                    m: norm(shift),
                    rad: norm(turn),
                };
            }
        }
        chain.worth.cost
    }
}

/// The paths [`Arms::grow`] grew, `[moment][path]`: the moving joints, how many goals they
/// reach, and how far off they are where they do not reach them all.
struct Grown {
    q: Vec<Vec<Vec<f64>>>,
    reached: Vec<Vec<usize>>,
    off: Vec<Vec<f64>>,
}

/// `motion` followed by all its tools from `stand`, and what that is worth.
fn followed(
    groups: &mut [Arms<'_>],
    motion: &Motion<'_>,
    stand: Stand,
    effort: (usize, usize),
) -> (Worth, Followed) {
    let mut q = vec![motion.ready.to_vec(); motion.goals.len()];
    let mut miss = vec![vec![Miss::default(); motion.tips.len()]; motion.goals.len()];
    let mut cost = 0.0;
    for arms in groups.iter_mut() {
        cost += arms.follow(stand, effort, &mut q, &mut miss);
    }
    let within = |miss: &&Miss| miss.m <= motion.within_m && miss.rad <= motion.within_rad;
    let reached = miss.iter().flatten().filter(within).count();
    let free = |k: &usize| groups.iter().any(|arms| arms.free.contains(k));
    let followed = Followed {
        stand,
        unlimited: (0..motion.moving.len())
            .filter(free)
            .map(|k| motion.moving[k].clone())
            .collect(),
        q,
        miss,
        reached: reached as f64 / (motion.goals.len() * motion.tips.len()) as f64,
    };
    (Worth { reached, cost }, followed)
}

/// A placement as a search moves it: where the middle of the motion goes in the body's root,
/// and the turn about it.
type Where = [f64; 4];

/// What a search may choose: the middle of the motion it turns about, and the heights the
/// body's root may have in the scene.
#[derive(Clone, Copy)]
struct Ground {
    middle: Vec3,
    height: Option<[f64; 2]>,
}

impl Ground {
    fn turned(&self, yaw: f64) -> Vec3 {
        Placement {
            yaw,
            translation: [0.0; 3],
        }
        .apply(self.middle)
    }

    fn stand(&self, way: usize, [x, y, z, yaw]: Where) -> Stand {
        let mut translation = sub([x, y, z], self.turned(yaw));
        if let Some([low, high]) = self.height {
            translation[2] = translation[2].clamp(-high, -low);
        }
        Stand {
            way,
            root_from_scene: Placement { yaw, translation },
        }
    }

    fn place(&self, stand: Stand) -> Where {
        let [x, y, z] = stand.root_from_scene.apply(self.middle);
        [x, y, z, stand.root_from_scene.yaw]
    }
}

/// `stands` and a better one near the best of them, the best first, each worth what its path
/// is: the placement that reaches every pose may still ask the joints to hurry between them.
/// Of two worth the same the earlier stays ahead. Every one of `stands` is answered as it is.
fn by_path(
    stands: Vec<Stand>,
    ground: Ground,
    whole: usize,
    mut worth: impl FnMut(Stand) -> Worth,
    draw: &mut Draw,
) -> Vec<Stand> {
    let mut found: Vec<(Worth, Stand)> = stands
        .into_iter()
        .map(|stand| (worth(stand), stand))
        .collect();
    found.sort_by(|(a, _), (b, _)| {
        b.reached
            .cmp(&a.reached)
            .then_with(|| a.cost.total_cmp(&b.cost))
    });
    let first = found[0];
    let (mut kept, mut best) = first;
    for spread_m in NEARER_M {
        for _ in 0..NEARER {
            if kept.reached >= whole {
                break;
            }
            let mut x = ground.place(best);
            for shift in &mut x[..3] {
                *shift += spread_m * draw.normal();
            }
            x[3] += spread_m / REACH_M * draw.normal();
            let stand = ground.stand(best.way, x);
            let value = worth(stand);
            if value.beats(&kept) {
                (kept, best) = (value, stand);
            }
        }
    }
    if kept.beats(&first.0) {
        found.insert(0, (kept, best));
    }
    found.into_iter().map(|(_, stand)| stand).collect()
}

/// At most `count` of `0..of`, evenly spread, the first and the last among them.
fn spread(of: usize, count: usize) -> Vec<usize> {
    if of <= count {
        return (0..of).collect();
    }
    (0..count).map(|k| k * (of - 1) / (count - 1)).collect()
}

fn check(kinematics: &Kinematics, motion: &Motion<'_>) -> Result<(), KinematicsError> {
    let refuse = |what: &str| Err(KinematicsError::Ask(what.to_owned()));
    let tools = motion.tips.len();
    if tools == 0 || motion.moving.is_empty() || motion.goals.is_empty() || motion.ways.is_empty() {
        return refuse("a motion needs a tool, a moving joint, a moment and a way");
    }
    if motion.at_s.len() != motion.goals.len() || motion.speed.len() != motion.moving.len() {
        return refuse("every moment has its time and every moving joint its speed");
    }
    if !motion.at_s.iter().all(|t| t.is_finite()) || motion.at_s.windows(2).any(|w| w[1] <= w[0]) {
        return refuse("the moments are finite and in order of time");
    }
    for row in motion.goals {
        if row.len() != tools {
            return Err(KinematicsError::Targets {
                expected: tools,
                given: row.len(),
            });
        }
    }
    if motion.ways.iter().any(|way| way.len() != tools) {
        return refuse("every way says how each tool is held");
    }
    let holds = motion.ways.iter().flatten().flatten();
    let finite = |r: &Rigid| {
        r.t.iter()
            .chain(r.r.iter().flatten())
            .all(|v| v.is_finite())
    };
    if !motion.goals.iter().flatten().chain(holds).all(finite) {
        return refuse("a goal is not finite");
    }
    if motion
        .speed
        .iter()
        .flatten()
        .any(|v| v.is_nan() || *v <= 0.0)
    {
        return refuse("a joint's speed is above zero");
    }
    if !(motion.within_m > 0.0 && motion.within_m.is_finite() && motion.within_rad > 0.0) {
        return refuse("the distance and angle to be within are above zero");
    }
    let expected = kinematics.joints().len();
    if motion.ready.len() != expected {
        return Err(KinematicsError::Positions {
            expected,
            given: motion.ready.len(),
        });
    }
    if !motion.ready.iter().all(|v| v.is_finite()) {
        return refuse("the ready position is not finite");
    }
    // A joint that does not move is answered where it is ready, so that is a place it can be.
    for ((name, at), limits) in kinematics
        .joints()
        .into_iter()
        .zip(motion.ready)
        .zip(kinematics.limits())
    {
        if let Some([low, high]) = limits
            && !(low..=high).contains(at)
        {
            return refuse(&format!(
                "{name} is ready at {at}, outside its limits {low} to {high}"
            ));
        }
    }
    Ok(())
}

/// Whether `stand` is a placement this motion can be followed from.
fn check_stand(motion: &Motion<'_>, stand: &Stand) -> Result<(), KinematicsError> {
    let Placement { yaw, translation } = stand.root_from_scene;
    if stand.way >= motion.ways.len() || !translation.iter().chain([&yaw]).all(|v| v.is_finite()) {
        return Err(KinematicsError::Ask(
            "a stand is finite and names one of the motion's ways".into(),
        ));
    }
    Ok(())
}

impl Kinematics {
    /// Where to stand the body so that its tools reach most of `motion`: a few placements that
    /// differ, the best first. [`Kinematics::follow`] chooses between them on more paths.
    ///
    /// `given` are the placements the caller already has: where the body stands today, where
    /// another search put it. They are scored and searched around like the ones found here, and
    /// every one of them is in the answer, so following the answer reaches at least what
    /// following `given` does. `height` is the lowest and the highest the body's root may be in
    /// the scene, when something says (its floor, its table); `None` leaves the height free.
    ///
    /// # Errors
    ///
    /// A motion or a given placement that does not fit the body, or one at a height it may not
    /// have ([`KinematicsError`]).
    pub fn stand(
        &self,
        motion: Motion<'_>,
        given: &[Stand],
        height: Option<[f64; 2]>,
    ) -> Result<Vec<Stand>, KinematicsError> {
        if let Some([low, high]) = height
            && !(low.is_finite() && high.is_finite() && low <= high)
        {
            return Err(KinematicsError::Ask(
                "the heights a body may stand at are finite, the lowest first".into(),
            ));
        }
        for stand in given {
            check_stand(&motion, stand)?;
            let at = stand.height();
            if let Some([low, high]) = height
                && !(low - SAME_HEIGHT_M..=high + SAME_HEIGHT_M).contains(&at)
            {
                return Err(KinematicsError::Ask(format!(
                    "a given placement is {at} m up, and the body stands from {low} to {high}"
                )));
            }
        }
        let mut draw = Draw(0);
        let mut groups = Arms::of(self, motion, &mut draw)?;
        let judge = |groups: &mut [Arms<'_>], stand, moments: &[usize], seeds, steps| {
            let judged = groups
                .iter_mut()
                .map(|arms| arms.judge(stand, moments, seeds, steps));
            judged.sum::<f64>() / (moments.len() * motion.tips.len()) as f64
        };
        let judged = spread(motion.goals.len(), JUDGED);
        let few: Vec<usize> = judged.iter().copied().step_by(2).collect();
        // A placement is where the middle of the motion goes, and a turn about it.
        let ground = Ground {
            middle: scale(
                motion.goals.iter().flatten().fold([0.0; 3], |sum, goal| {
                    [sum[0] + goal.t[0], sum[1] + goal.t[1], sum[2] + goal.t[2]]
                }),
                1.0 / (motion.goals.len() * motion.tips.len()) as f64,
            ),
            height,
        };
        let mut found: Vec<(f64, usize, Where)> = Vec::new();
        for (way, holds) in motion.ways.iter().enumerate() {
            let mut tried: Vec<(f64, usize, Where)> = (0..FIRST)
                .map(|_| {
                    // The middle of the motion goes where the tools can be.
                    let mut x = [0.0; 4];
                    for arms in &groups {
                        let at = &arms.sampled[draw.below(SAMPLED)].1;
                        for (tip, &tool) in at.iter().zip(&arms.tools) {
                            let hold = holds[tool].unwrap_or(Rigid::IDENTITY);
                            let goal = tip.then(&hold.inverse());
                            for k in 0..3 {
                                x[k] += goal.t[k] / holds.len() as f64;
                            }
                        }
                    }
                    x[3] = std::f64::consts::TAU * draw.uniform();
                    let stand = ground.stand(way, x);
                    (judge(&mut groups, stand, &few, 2, 14), way, x)
                })
                .collect();
            tried.sort_by(|a, b| b.0.total_cmp(&a.0));
            found.extend(&tried[..STANDS]);
        }
        found.sort_by(|a, b| b.0.total_cmp(&a.0));
        found.truncate(STANDS);
        // Cross-entropy: draw around the best, keep the best few, draw nearer.
        for (kept, way, best) in &mut found {
            let mut mean = *best;
            let mut wide = [0.15, 0.15, 0.15, 0.8];
            *kept = f64::NEG_INFINITY;
            for _ in 0..ROUNDS {
                let mut tried: Vec<(f64, Where)> = (0..DRAWN)
                    .map(|index| {
                        let mut x = *best;
                        if index > 0 {
                            for k in 0..4 {
                                x[k] = mean[k] + wide[k] * draw.normal();
                            }
                        }
                        (judge(&mut groups, ground.stand(*way, x), &judged, 3, 18), x)
                    })
                    .collect();
                tried.sort_by(|a, b| b.0.total_cmp(&a.0));
                if tried[0].0 > *kept {
                    (*kept, *best) = tried[0];
                }
                for k in 0..4 {
                    let elite = || tried[..ELITE].iter().map(|(_, x)| x[k]);
                    let centre = elite().sum::<f64>() / ELITE as f64;
                    let square = elite().map(|v| (v - centre).powi(2)).sum::<f64>();
                    mean[k] = 0.3 * mean[k] + 0.7 * centre;
                    wide[k] = (0.4 * wide[k] + 0.6 * (square / ELITE as f64).sqrt()).max(0.004);
                }
            }
        }
        let found = found.into_iter().map(|(_, way, x)| ground.stand(way, x));
        Ok(by_path(
            given.iter().copied().chain(found).collect(),
            ground,
            motion.goals.len() * motion.tips.len(),
            |stand| followed(&mut groups, &motion, stand, THIN).0,
            &mut draw,
        ))
    }

    /// `motion` followed from whichever of `stands` is worth the most ([`Worth`]); the first one
    /// that reaches all of it ends the search. The joints keep to their limits and to the speeds
    /// the motion states. The same question has the same answer.
    ///
    /// # Errors
    ///
    /// A motion or a stand that does not fit the body ([`KinematicsError`]). A motion out of
    /// reach is not an error: its answer comes as near as it can.
    pub fn follow(
        &self,
        motion: Motion<'_>,
        stands: &[Stand],
    ) -> Result<Followed, KinematicsError> {
        let mut groups = Arms::of(self, motion, &mut Draw(0))?;
        let mut kept: Option<(Worth, Followed)> = None;
        for &stand in stands {
            check_stand(&motion, &stand)?;
            let here = followed(&mut groups, &motion, stand, THOROUGH);
            let whole = here.0.reached >= motion.goals.len() * motion.tips.len();
            if kept.as_ref().is_none_or(|kept| here.0.beats(&kept.0)) {
                kept = Some(here);
            }
            if whole {
                break;
            }
        }
        kept.map(|(_, followed)| followed)
            .ok_or_else(|| KinematicsError::Ask("a motion is followed from some stand".into()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_spread_keeps_both_ends() {
        assert_eq!(spread(3, 20), [0, 1, 2]);
        let of_many = spread(100, 20);
        assert_eq!((of_many.len(), of_many[0], of_many[19]), (20, 0, 99));
    }

    #[test]
    fn the_draws_are_the_same_every_time_and_fill_their_range() {
        let (mut a, mut b) = (Draw(7), Draw(7));
        let drawn: Vec<f64> = (0..1000).map(|_| a.uniform()).collect();
        assert!(drawn.iter().all(|v| (0.0..1.0).contains(v)));
        assert!((drawn.iter().sum::<f64>() / 1000.0 - 0.5).abs() < 0.05);
        assert!(drawn.iter().all(|v| v.to_bits() == b.uniform().to_bits()));
    }
}
