//! The embodiment IK, solved to a whole answer: what Python's sim, TAMP and action code ask.
//!
//! There is one IK solver, [`Ik`]: the constrained QP step the station runs
//! on measured joints and the headset runs for its ghost. A planner does not tick; it asks
//! "which positions put these tools at these poses?" and wants the answer. [`Kinematics::solve`]
//! is that question: it steps the same `Ik` from the seed until every tool is within tolerance
//! or the step stops making progress, with the speed and acceleration caps lifted (a plan has no
//! clock) and the positions kept inside the joint limits (or the caller's narrower window) as
//! hard rows, never clamped after the fact. A sequence of targets is one call: each target is
//! solved from the last one's answer, so a trajectory or a plan's rows cross the language
//! boundary once.
//!
//! [`Kinematics::poses`] is the forward half: every link's pose from the same compiled tree
//! (`sx_embodiment_drivers::kinematics::Tree`, the one URDF reading in Rust), for a batch of
//! configurations at once.
//!
//! [`crate::follow`] asks the same tree a longer question: where to stand the body, and the
//! joint path in time with which its tools follow a whole motion.

use std::time::Duration;

use sx_embodiment_drivers::kinematics::{JointType, Tree};
use sx_frames::{Pose, Rigid, matrix_rotation_vector};
use thiserror::Error;

use crate::{Body, Caps, Frames, Ik, IkError, Limb, Model, Settings, Target, Task};

/// No collision proxies: a plan's IK keeps joint limits, not clearance (that is the planner's
/// collision check, on the composed scene).
const NO_PROXIES: &str = r#"{"schema":"sx.collision-proxies/v4","embodiment_id":"","urdf_sha256":"","capsules":[],"hulls":[],"ignored_pairs":{"adjacent":[],"touching_at_zero":[]},"adjacent_joints":0,"generated_by":"sx-embodiment-ik","support":null}"#;

/// A tick long enough, with caps high enough, that only reach, limits and the step length bind.
const TICK_S: f64 = 0.01;
const UNCAPPED_SPEED: f64 = 1.0e4;
const UNCAPPED_ACCEL: f64 = 1.0e8;

/// A solve stops when no tool's weighed residual improved by this much over [`STALL_TICKS`].
const STALL_M: f64 = 1.0e-9;
const STALL_TICKS: u32 = 8;

/// The most rounds over the groups one target takes (more than one only when a group's
/// joints move another group's tools).
const MAX_ROUNDS: u32 = 50;

#[derive(Debug, Error, PartialEq)]
pub enum KinematicsError {
    #[error(transparent)]
    Ik(#[from] IkError),
    #[error("{0:?} is not a link of this description")]
    UnknownLink(String),
    #[error("{0:?} is not an independent moving joint of this description")]
    UnknownJoint(String),
    #[error("{expected} positions are needed, {given} were given")]
    Positions { expected: usize, given: usize },
    #[error("{expected} targets are needed per row (one per tool), {given} were given")]
    Targets { expected: usize, given: usize },
    #[error(
        "joint {0:?} is floating or planar: no one position places it, so no chain or pose is read through it"
    )]
    Held(String),
    #[error("{0}")]
    Ask(String),
}

/// Each link whose parent joint is floating or planar, and that joint (the tree holds both at
/// their origin and does not say which they were).
fn held_links(urdf: &str, links: &[String]) -> Vec<(usize, String)> {
    let Ok(document) = roxmltree::Document::parse(urdf) else {
        return Vec::new();
    };
    document
        .root_element()
        .children()
        .filter(|n| n.is_element() && n.tag_name().name() == "joint")
        .filter(|n| matches!(n.attribute("type"), Some("floating" | "planar")))
        .filter_map(|joint| {
            let child = joint
                .children()
                .find(|n| n.is_element() && n.tag_name().name() == "child")?
                .attribute("link")?;
            let index = links.iter().position(|l| l == child)?;
            Some((
                index,
                joint.attribute("name").unwrap_or_default().to_owned(),
            ))
        })
        .collect()
}

/// One URDF's tree, compiled once.
#[derive(Clone, Debug)]
pub struct Kinematics {
    body: Body,
    tree: Tree,
    /// Links hung from a floating or planar joint, with that joint's name. The tree holds such
    /// a joint at its origin (its subtree is placed by a consumer: a UMI rig, a YUBI hand); a
    /// chain or pose through one is refused, never answered from that origin.
    held: Vec<(usize, String)>,
}

/// What to solve: which tools reach, which joints may move, how close is close enough.
#[derive(Clone, Debug)]
pub struct Ask {
    /// The links that carry the tools, one target each.
    pub tips: Vec<String>,
    /// The independent joints the solve may move; every other joint holds the seed's position.
    pub moving: Vec<String>,
    /// Per tool, the link its target is expressed in; a frame the solve moves carries its
    /// target with it.
    pub frames: Vec<String>,
    /// Whether the tools' orientations are targets too (false: position only).
    pub orientation: bool,
    pub position_tolerance_m: f64,
    pub orientation_tolerance_rad: f64,
    /// The most QP steps one target may take.
    pub max_steps: u32,
    /// The most any joint moves in one step, radians (or metres).
    pub max_step: f64,
    /// Per moving joint, `[low, high]` the answer must stay within (inside the description's
    /// own limits); `None` keeps the description's.
    pub windows: Option<Vec<[f64; 2]>>,
}

/// One target's answer.
#[derive(Clone, Debug, PartialEq)]
pub struct Answer {
    /// Every independent joint, [`Kinematics::joints`] order.
    pub q: Vec<f64>,
    /// The worst tool's position residual, metres.
    pub position_error_m: f64,
    /// The worst tool's orientation residual, radians (0 for a position-only ask).
    pub orientation_error_rad: f64,
    pub steps: u32,
    pub converged: bool,
}

impl Kinematics {
    /// # Errors
    ///
    /// [`KinematicsError::Ik`] when the description is not a joint tree.
    pub fn parse(urdf: &str) -> Result<Self, KinematicsError> {
        let tree = Tree::parse(urdf).map_err(IkError::from)?;
        let held = held_links(urdf, tree.links());
        Ok(Self {
            body: Body::new(urdf, NO_PROXIES, &[])?,
            tree,
            held,
        })
    }

    /// Refuse a path through a joint the tree only holds.
    fn through_held(&self, joints: &[usize]) -> Result<(), KinematicsError> {
        let placed = self.tree.placed_joints();
        for &j in joints {
            if let Some((_, name)) = self.held.iter().find(|(link, _)| *link == placed[j].child) {
                return Err(KinematicsError::Held(name.clone()));
            }
        }
        Ok(())
    }

    /// The placed joints above `link`, nearest first.
    fn ancestry(&self, link: usize) -> Vec<usize> {
        let joints = self.tree.placed_joints();
        let mut out = Vec::new();
        let mut at = link;
        while let Some(j) = joints.iter().position(|j| j.child == at) {
            out.push(j);
            at = joints[j].parent;
        }
        out
    }

    /// The independent joints that move `tip` relative to `base`, in path order: climbing from
    /// `base` to the links' common ancestor, then down to `tip` (indices into
    /// [`Kinematics::joints`]). Mimics count toward their leader, at its first appearance.
    ///
    /// # Errors
    ///
    /// [`KinematicsError::UnknownLink`].
    pub fn path(&self, base: &str, tip: &str) -> Result<Vec<usize>, KinematicsError> {
        let (mut up, mut down) = (
            self.ancestry(self.link(base)?),
            self.ancestry(self.link(tip)?),
        );
        while let (Some(a), Some(b)) = (up.last(), down.last())
            && a == b
        {
            up.pop();
            down.pop();
        }
        down.reverse();
        self.through_held(&up)?;
        self.through_held(&down)?;
        let placed = self.tree.placed_joints();
        let mut axes: Vec<usize> = Vec::new();
        for j in up.into_iter().chain(down) {
            let joint = &placed[j];
            if joint.kind == JointType::Fixed {
                continue;
            }
            let leader = self.axis(&joint.leader)?;
            if !axes.contains(&leader) {
                axes.push(leader);
            }
        }
        Ok(axes)
    }

    /// The chain driven by exactly `joints`, as `(base, tip)` links: the base is the first
    /// joint's parent, the tip the last joint's child carried down any lone fixed joints (what
    /// mounts a tool on a wrist), stopping at the first moving one or a branch.
    ///
    /// # Errors
    ///
    /// An unknown joint, one whose own placement is ambiguous (a mimic of it with the same
    /// motion), or joints that do not drive one chain in this order.
    // A mimic that moves as its leader does says exactly 1 and 0.
    #[allow(clippy::float_cmp)]
    pub fn chain_for(&self, joints: &[String]) -> Result<(String, String), KinematicsError> {
        let placed = self.tree.placed_joints();
        let own = |name: &str| -> Result<usize, KinematicsError> {
            self.axis(name)?;
            let found: Vec<usize> = (0..placed.len())
                .filter(|&j| {
                    let p = &placed[j];
                    p.kind != JointType::Fixed
                        && p.leader == name
                        && p.multiplier == 1.0
                        && p.offset == 0.0
                })
                .collect();
            match found[..] {
                [j] => Ok(j),
                _ => Err(KinematicsError::Ask(format!(
                    "joint {name:?} cannot be told from a mimic that moves as it does"
                ))),
            }
        };
        let (Some(first), Some(last)) = (joints.first(), joints.last()) else {
            return Err(KinematicsError::Ask(
                "a chain needs at least one joint".into(),
            ));
        };
        let base = placed[own(first)?].parent;
        let mut tip = placed[own(last)?].child;
        let mut seen = vec![tip];
        loop {
            let onward: Vec<usize> = placed
                .iter()
                .filter(|j| {
                    j.parent == tip
                        && j.kind == JointType::Fixed
                        && !self.held.iter().any(|(link, _)| *link == j.child)
                })
                .map(|j| j.child)
                .collect();
            let [next] = onward[..] else { break };
            if seen.contains(&next) {
                break;
            }
            seen.push(next);
            tip = next;
        }
        let links = self.tree.links();
        let (base, tip) = (links[base].clone(), links[tip].clone());
        let driven: Vec<&str> = self
            .path(&base, &tip)?
            .into_iter()
            .map(|a| self.body.model().axes()[a].name.as_str())
            .collect();
        if driven != joints.iter().map(String::as_str).collect::<Vec<_>>() {
            return Err(KinematicsError::Ask(format!(
                "the chain from {base:?} to {tip:?} is driven by {driven:?}, not by {joints:?}"
            )));
        }
        Ok((base, tip))
    }

    /// The independent moving joints: the order of every position vector.
    #[must_use]
    pub fn joints(&self) -> Vec<&str> {
        self.body
            .model()
            .axes()
            .iter()
            .map(|a| a.name.as_str())
            .collect()
    }

    /// Each joint's `[lower, upper]`, `None` for a continuous joint.
    #[must_use]
    pub fn limits(&self) -> Vec<Option<[f64; 2]>> {
        self.body.model().axes().iter().map(|a| a.limits).collect()
    }

    /// The root link, the frame every pose is in unless another is named.
    #[must_use]
    pub fn root(&self) -> &str {
        self.tree.root()
    }

    #[must_use]
    pub fn links(&self) -> &[String] {
        self.body.model().links()
    }

    pub(crate) fn model(&self) -> &Model {
        self.body.model()
    }

    pub(crate) fn link(&self, name: &str) -> Result<usize, KinematicsError> {
        self.body
            .model()
            .link(name)
            .ok_or_else(|| KinematicsError::UnknownLink(name.to_owned()))
    }

    pub(crate) fn axis(&self, name: &str) -> Result<usize, KinematicsError> {
        self.body
            .model()
            .axes()
            .iter()
            .position(|a| a.name == name)
            .ok_or_else(|| KinematicsError::UnknownJoint(name.to_owned()))
    }

    fn check(&self, q: &[f64]) -> Result<(), KinematicsError> {
        let expected = self.body.model().axes().len();
        if q.len() == expected {
            Ok(())
        } else {
            Err(KinematicsError::Positions {
                expected,
                given: q.len(),
            })
        }
    }

    /// The joints that move `link` (indices into [`Kinematics::joints`]).
    ///
    /// # Errors
    ///
    /// [`KinematicsError::UnknownLink`].
    pub fn joints_moving(&self, link: &str) -> Result<Vec<usize>, KinematicsError> {
        self.path(self.root(), link)?;
        let body = self.body.clone().with_limbs(&[Limb {
            name: link.to_owned(),
            frame: link.to_owned(),
            task: Task::Pose,
        }])?;
        Ok(body.limb_axes(0).to_vec())
    }

    /// `frame_from_link` for each of `links`, at each configuration of `q` (rows of
    /// [`Kinematics::joints`] positions).
    ///
    /// # Errors
    ///
    /// An unknown link, or a row of the wrong length.
    pub fn poses(
        &self,
        q: &[Vec<f64>],
        links: &[String],
        frame: &str,
    ) -> Result<Vec<Vec<Rigid>>, KinematicsError> {
        let frame_name = frame;
        let frame = self.link(frame)?;
        let indices = links
            .iter()
            .map(|l| self.link(l))
            .collect::<Result<Vec<_>, _>>()?;
        for link in links {
            self.path(frame_name, link)?;
        }
        let model = self.body.model();
        let mut frames = model.poses(&vec![0.0; model.axes().len()]);
        q.iter()
            .map(|row| {
                self.check(row)?;
                model.poses_into(row, &mut frames);
                let from = frames.links[frame].inverse();
                Ok(indices
                    .iter()
                    .map(|&i| from.then(&frames.links[i]))
                    .collect())
            })
            .collect()
    }

    /// Solve each row of `targets` (one pose per [`Ask::tips`], in [`Ask::frame`]) in turn,
    /// the first from `seed` and each next from the answer before it.
    ///
    /// # Errors
    ///
    /// A malformed ask, seed or target. An unreachable target is not an error: its answer is
    /// as close as the limits allow, `converged: false`.
    #[allow(clippy::too_many_lines)]
    pub fn solve(
        &self,
        ask: &Ask,
        seed: &[f64],
        targets: &[Vec<Rigid>],
    ) -> Result<Vec<Answer>, KinematicsError> {
        self.check(seed)?;
        if seed.iter().any(|v| !v.is_finite()) {
            return Err(KinematicsError::Ask("the seed is not finite".into()));
        }
        let finite = |r: &Rigid| {
            r.t.iter()
                .chain(r.r.iter().flatten())
                .all(|v| v.is_finite())
        };
        if !targets.iter().flatten().all(finite) {
            return Err(KinematicsError::Ask("a target is not finite".into()));
        }
        if ask.tips.is_empty() {
            return Err(KinematicsError::Ask(
                "an ask needs at least one tool".into(),
            ));
        }
        let tolerances = [
            ask.position_tolerance_m,
            ask.orientation_tolerance_rad,
            ask.max_step,
        ];
        if !tolerances.iter().all(|v| v.is_finite() && *v > 0.0) {
            return Err(KinematicsError::Ask(
                "tolerances and the step are positive and finite".into(),
            ));
        }
        let axes_count = self.body.model().axes().len();
        let mut available = vec![false; axes_count];
        let moving = ask
            .moving
            .iter()
            .map(|name| self.axis(name))
            .collect::<Result<Vec<_>, _>>()?;
        for (&axis, name) in moving.iter().zip(&ask.moving) {
            if available[axis] {
                return Err(KinematicsError::Ask(format!(
                    "{name:?} is named twice in moving"
                )));
            }
            available[axis] = true;
        }
        if ask.frames.len() != ask.tips.len() {
            return Err(KinematicsError::Ask(format!(
                "{} frames for {} tools",
                ask.frames.len(),
                ask.tips.len()
            )));
        }
        // A tool's target rides its frame. Neither path may cross a joint the tree only holds.
        for (frame, tip) in ask.frames.iter().zip(&ask.tips) {
            self.path(frame, tip)?;
            self.path(self.root(), tip)?;
        }
        let tips: Vec<usize> = ask
            .tips
            .iter()
            .map(|t| self.link(t))
            .collect::<Result<_, _>>()?;
        let frame_links: Vec<usize> = ask
            .frames
            .iter()
            .map(|f| self.link(f))
            .collect::<Result<_, _>>()?;
        // Groups solved in turn. The tools whose frames no solved joint moves are one coupled
        // solve over every moving joint. A tool whose frame the solve moves (a target in the
        // torso while the torso is solved) is its own solve over the joints between its frame
        // and its tip: its target is relative to that frame, so the frame's own joints are
        // not its to use (the coupled DLS this replaces gave them a zero column for it).
        let mut groups: Vec<(Vec<usize>, Vec<bool>)> = Vec::new();
        let mut fixed_frame: Vec<usize> = Vec::new();
        for (tool, frame) in ask.frames.iter().enumerate() {
            if self.joints_moving(frame)?.iter().any(|&a| available[a]) {
                let mut own = vec![false; axes_count];
                for axis in self.path(frame, &ask.tips[tool])? {
                    own[axis] = available[axis];
                }
                groups.push((vec![tool], own));
            } else {
                fixed_frame.push(tool);
            }
        }
        if !fixed_frame.is_empty() {
            groups.insert(0, (fixed_frame, available.clone()));
        }
        let caps = Caps {
            speed: vec![UNCAPPED_SPEED; axes_count],
            accel: vec![UNCAPPED_ACCEL; axes_count],
        };
        let settings = Settings {
            // Position only: the orientation rows weigh (next to) nothing.
            orientation_m_per_rad: if ask.orientation { 0.15 } else { 1.0e-6 },
            // A plan's answer is where the tools are, not where the arm was engaged: no pull
            // toward the seed (it left a residual just above a 0.1 mm tolerance on ALOHA).
            // These settings are this crate's own; the station's teleop solve keeps its own.
            smoothness: 0.0,
            posture_weight: 0.0,
            shared_posture_weight: 0.0,
            preferred_posture_weight: 0.0,
            elbow_gain: 0.0,
            limit_margin_rad: 0.0,
            approach_time_s: 0.0,
            max_step_rad: ask.max_step,
            max_iterations: 100,
            deadline: Duration::from_secs(1),
            ..Settings::default()
        };
        if let Some(windows) = &ask.windows {
            if windows.len() != moving.len() {
                return Err(KinematicsError::Ask(format!(
                    "{} windows for {} moving joints",
                    windows.len(),
                    moving.len()
                )));
            }
            for (&axis, &[low, high]) in moving.iter().zip(windows) {
                let [lower, upper] =
                    self.limits()[axis].unwrap_or([f64::NEG_INFINITY, f64::INFINITY]);
                if low.is_nan() || high.is_nan() || low.max(lower) > high.min(upper) {
                    return Err(KinematicsError::Ask(format!(
                        "window [{low}, {high}] leaves {} no position within its limits \
                         [{lower}, {upper}]",
                        self.body.model().axes()[axis].name
                    )));
                }
            }
        }
        let mut solvers: Vec<Ik> = Vec::with_capacity(groups.len());
        for (tools, _) in &groups {
            let limbs: Vec<Limb> = tools
                .iter()
                .map(|&tool| Limb {
                    name: ask.tips[tool].clone(),
                    frame: ask.tips[tool].clone(),
                    task: Task::Pose,
                })
                .collect();
            let body = self.body.clone().with_limbs(&limbs)?;
            let mut ik = Ik::new(body, caps.clone(), settings.clone(), Vec::new())?;
            if let Some(windows) = &ask.windows {
                for (&axis, &[low, high]) in moving.iter().zip(windows) {
                    ik.set_window(axis, low, high);
                }
            }
            solvers.push(ik);
        }

        let model = self.body.model();
        let mut q = seed.to_vec();
        // The seed inside the windows and limits: a solve never starts outside them.
        clamp_into(&mut q, &moving, ask.windows.as_deref(), &self.limits());
        let mut frames = model.poses(&q);
        let within =
            |p: f64, r: f64| p <= ask.position_tolerance_m && r <= ask.orientation_tolerance_rad;
        let mut answers = Vec::with_capacity(targets.len());
        for row in targets {
            if row.len() != ask.tips.len() {
                return Err(KinematicsError::Targets {
                    expected: ask.tips.len(),
                    given: row.len(),
                });
            }
            // Where each target is in the root frame, read from where its frame is at `q`.
            let goals_at = |frames: &Frames| -> Vec<Rigid> {
                row.iter()
                    .zip(&frame_links)
                    .map(|(t, &f)| frames.links[f].then(t))
                    .collect()
            };
            let mut steps = 0;
            let (mut pos, mut rot);
            let mut rounds = 0;
            loop {
                model.poses_into(&q, &mut frames);
                let goals = goals_at(&frames);
                (pos, rot) = residuals(&frames, &tips, &goals, ask.orientation);
                if within(pos, rot) || steps >= ask.max_steps || rounds >= MAX_ROUNDS {
                    break;
                }
                rounds += 1;
                let before = steps;
                for ((tools, available), ik) in groups.iter().zip(solvers.iter_mut()) {
                    model.poses_into(&q, &mut frames);
                    let goals = goals_at(&frames);
                    let group_tips: Vec<usize> = tools.iter().map(|&t| tips[t]).collect();
                    let group_goals: Vec<Rigid> = tools.iter().map(|&t| goals[t]).collect();
                    let asked: Vec<Option<Target>> = group_goals
                        .iter()
                        .map(|g| Some(Target::Pose(g.pose())))
                        .collect();
                    let measure = |frames: &Frames| {
                        let (p, r) = residuals(frames, &group_tips, &group_goals, ask.orientation);
                        (p, r)
                    };
                    let (mut p, mut r) = measure(&frames);
                    let weighed = |p: f64, r: f64| p.max(0.15 * r);
                    let mut best = weighed(p, r);
                    let mut since_better = 0;
                    ik.reset();
                    while steps < ask.max_steps && !within(p, r) {
                        let step = ik.step(&q, available, &asked, TICK_S)?;
                        q.copy_from_slice(&step.q);
                        steps += 1;
                        model.poses_into(&q, &mut frames);
                        (p, r) = measure(&frames);
                        let now = weighed(p, r);
                        if now < best - STALL_M {
                            best = now;
                            since_better = 0;
                        } else {
                            since_better += 1;
                            if since_better >= STALL_TICKS {
                                break;
                            }
                        }
                    }
                }
                if steps == before {
                    break;
                }
            }
            answers.push(Answer {
                q: q.clone(),
                position_error_m: pos,
                orientation_error_rad: rot,
                steps,
                converged: within(pos, rot),
            });
        }
        Ok(answers)
    }
}

fn clamp_into(
    q: &mut [f64],
    moving: &[usize],
    windows: Option<&[[f64; 2]]>,
    limits: &[Option<[f64; 2]>],
) {
    for (k, &axis) in moving.iter().enumerate() {
        let [mut low, mut high] = limits[axis].unwrap_or([f64::NEG_INFINITY, f64::INFINITY]);
        if let Some(windows) = windows {
            low = low.max(windows[k][0]);
            high = high.min(windows[k][1]);
        }
        if low <= high {
            q[axis] = q[axis].clamp(low, high);
        }
    }
}

/// The worst tool's position and orientation residual (orientation 0 when not asked).
fn residuals(frames: &Frames, tips: &[usize], goals: &[Rigid], orientation: bool) -> (f64, f64) {
    let mut pos: f64 = 0.0;
    let mut rot: f64 = 0.0;
    for (&tip, goal) in tips.iter().zip(goals) {
        let at = frames.links[tip];
        let d = [
            goal.t[0] - at.t[0],
            goal.t[1] - at.t[1],
            goal.t[2] - at.t[2],
        ];
        pos = keep_nan_max(pos, (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt());
        if orientation {
            let err = at.inverse().then(goal).r;
            let v = matrix_rotation_vector(&err);
            rot = keep_nan_max(rot, (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt());
        }
    }
    (pos, rot)
}

/// The larger of two residuals, NaN if either is: a NaN residual is never "within tolerance".
fn keep_nan_max(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else {
        a.max(b)
    }
}

/// A pose from `[x, y, z]` and a `(w, x, y, z)` quaternion.
#[must_use]
pub fn rigid(translation: [f64; 3], wxyz: [f64; 4]) -> Rigid {
    let pose = Pose {
        translation_m: translation,
        rotation: sx_frames::QuaternionLayout::Wxyz.read(wxyz).normalized(),
    };
    pose.rigid()
}

/// `([x, y, z], (w, x, y, z))` with `w >= 0`.
#[must_use]
pub fn components(r: &Rigid) -> ([f64; 3], [f64; 4]) {
    let pose = r.pose();
    (
        pose.translation_m,
        sx_frames::QuaternionLayout::Wxyz.write(pose.rotation),
    )
}
