//! The teleoperation solve: one operator's task-space ask to the next joint positions, the same
//! code on the station (the authority, on measured joints) and in the headset (its ghost).
//!
//! [`Teleop`] wraps one [`Ik`] built from a [`TeleopConfig`]: the body's limbs, each joint's
//! speed and acceleration caps (the governor's, derate included, on the station), the
//! per-tick step bound, the joints held this run and the scene. The station
//! builds the config from its open body and serves it (`sx.teleop-solve/v2`, JSON); the
//! headset builds its solver from those same bytes, so both answer the same step to the same
//! inputs. On top of [`Ik::step`] it owns every teleoperation rule:
//!
//! - **reference**: the solve integrates from the positions it last commanded, not from the
//!   measured ones: a position-controlled joint lags its target, and re-seeding from where it
//!   is measured every tick asks it to move one tick's step at a time, which its PD never
//!   lifts against friction and gravity (the first bench run: commands dithered by 3 mrad and
//!   the arm stayed put). It seeds from the measured joints at the first step after
//!   [`Teleop::reset`] (engage), and holds each axis's reference within [`REFERENCE_GAP`] of
//!   its measurement: one that strays further is brought back to the gap, never snapped onto
//!   the measurement (a snap is a one-tick jump of the whole gap: act-sim's yaw joints, lagging
//!   0.1 rad at speed, jumped 0.08 rad back in a tick, 1.9 m/s at the tool, 2026-10-31). A
//!   joint the solve moves is brought back by the step itself ([`crate::Ik::set_window`]), so
//!   the collision rows see the move; moving the reference there first skipped every pair
//!   (embodiments#206). A ghost with no measurement integrates freely.
//! - **pairs where the robot is**: between ticks a joint is somewhere between where it was
//!   measured and where it was commanded, so pairs are kept clear at both
//!   ([`crate::Ik::set_measured`]); a joint that does not follow (stalled, at the gap and
//!   coming no nearer, or led past a stop it stalled on) is kept where it stands and never
//!   counted on to open a pair.
//! - **holds**: an axis is held where it is while any limb it moves has no target: an idle
//!   arm stays put (left free, the posture task swung it by up to 1 rad on the first bench
//!   A/B), and so does the torso, which carries both arms and the neck, unless both hands and
//!   the head are driven. Joints the config holds are never solved.
//! - **hands**: every pose limb is a hand, in the config's order ([`TeleopConfig::hands`]; one
//!   per tool the body carries, named by its side or component, `crate::BodyFiles`), at most
//!   [`MAX_HANDS`]; [`Targets`] carries one slot per hand in that order.
//! - **head**: the limb that looks (a camera, [`Task::LookAt`]) looks along the operator's
//!   gaze when the ask carries their head (they look through the robot: the head pose's local
//!   +x, as the point [`GAZE_DISTANCE_M`] ahead of the camera along it), and otherwise between
//!   the commanded hands. There is no choice to make: who is looking decides. The neck alone
//!   turns it ([`Ik`] owns that).
//! - **grippers**: each hand's gripper width moves its fingers, linear between the fingertips'
//!   closed and open distance ([`Gripper`]).
//! - **tremor**: an operator's hand (a tool target with no [`Targets::tool_speed`]) passes a
//!   One-Euro filter ([`crate::smoothing`], [`Teleop::set_input_filter`]) on its whole pose
//!   before anything reads it, so the station and the headset's ghost filter it identically and
//!   it is the only tremor filter between the operator and the robot. A program's goal (a tool
//!   speed) is smooth by construction and passes as given. Each hand's filter starts afresh at
//!   [`Teleop::reset`] and whenever the hand stops being driven.
//! - **starts and ends**: each hand's target, filtered, then passes its [`ToolShaper`]
//!   ([`crate::shaper`]) before the solve reads it: from where the tool stands at rest, the
//!   shaped target reaches the asked one jerk-limited and never past it, rides it while it
//!   moves within the tool's bounds (the joints' caps carried to the tool at the pose), and
//!   when the hand's target goes (released, let go, a program's end) comes to rest
//!   jerk-limited before the hand is held ([`Teleop::settling`]). The solve follows the
//!   shaped target with every row in force. A program's goal is shaped too, under its tool
//!   speed. Each joint's jerk cap is [`TeleopConfig::jerk`].
//!
//! - **the operator's arm** (IAIE Bimanual-Teleoperation, MIT, commit 9c30cf8): a hand whose
//!   ask carries the operator's shoulder, elbow and wrist ([`Targets::arm`]) on a limb whose
//!   arm the config names ([`LimbConfig::arm`]) has its elbow turned toward the side of the
//!   operator's (adaptive elbow control, [`ElbowAim`]: weighted by how far their elbow stands
//!   off their shoulder-wrist line past [`ELBOW_DEADBAND_M`], both low-passed over
//!   [`ELBOW_FILTER_S`]) in what the tool leaves free, and its posture falls back to the
//!   preferred one at the reference's home gain ([`Settings::home_gain`]). An arm that stops
//!   coming is kept for [`ARM_HOLD_S`]. The arm never places the hand: every hand is clutched
//!   alike ([`Clutch`]), so it moves as the operator's hand has moved since the hold. The
//!   reference's shoulder-wrist geometric retargeting (SWGR, the robot's shoulder plus the
//!   operator's shoulder-to-hand vector scaled to the robot's reach) was tried and taken out
//!   (refute of 2026-11-14): an absolute place threw the arm 0.89 m at a press, an estimated
//!   shoulder that swings with the head (30 degrees: 0.10 m) moved a still hand 0.12 m, and a
//!   tracked/estimated flicker buzzed the tool. Where this departs from the reference: the elbow
//!   gain is 10, not 0.5 ([`Settings::elbow_gain`]); no 0.08 s engage blend (the shaper brings
//!   an engage in within the joints' jerk caps).
//!   A driven hand whose operator's arm is not known has its elbow aimed
//!   down at [`ELBOW_PRIOR_WEIGHT`] past [`ELBOW_PRIOR_SLACK_RAD`] off hanging (no home pull):
//!   an elbow hangs unless the operator's says otherwise. Every aim pulls only across the robot's own
//!   shoulder-wrist line, weighed by how far across it lies (a hanging arm aimed down is asked
//!   nothing).
//!
//! Nothing here allocates per step after [`Teleop::new`], and nothing reads a clock.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};
use sx_frames::{Pose, Quaternion};

use crate::IkError;
use crate::body::{Body, Limb, Target, Task};
use crate::geometry::Obstacle;
use crate::model::{Frames, Model};
use crate::shaper::{Aim, Shaped, ToolMap, ToolShaper};
use crate::smoothing::{OneEuro, PoseFilter};
use crate::solve::{
    Caps, ElbowAim, FOLLOWER_SPEED, Ik, LimbReport, READING_JITTER, Reach, Settings, Solve,
    ToolSpeed, elbow_direction,
};

/// The config's schema, written in every config and refused when another.
pub const TELEOP_SCHEMA: &str = "sx.teleop-solve/v2";

/// The most hands one solve drives: [`Targets`] carries one slot per hand, fixed so a tick
/// copies it without allocating. A body's hands are its config's pose limbs, in order
/// ([`TeleopConfig::hands`]: one per tool, `crate::BodyFiles`); a body with more is refused.
pub const MAX_HANDS: usize = 4;

/// The hand an operator's `side` hand (`left`, `right`) drives on a body whose hands are
/// `hands` ([`TeleopConfig::hands`]): the hand of that side, and on a body whose one hand has no
/// side (a single arm, named by its component) the right hand, as the control contract names a
/// one-armed body's arm. The station's intents and the headset's ghost both map hands by it.
#[must_use]
pub fn hand_of_side(hands: &[String], side: &str) -> Option<usize> {
    if let Some(hand) = hands.iter().position(|hand| hand == side) {
        return Some(hand);
    }
    let sided = |hand: &String| hand == "left" || hand == "right";
    (side == "right" && hands.len() == 1 && !hands.iter().any(sided)).then_some(0)
}

/// Per-hand values given for the first hands, the rest at their default (`None`, `false`).
#[must_use]
pub fn hands<T: Copy + Default, const N: usize>(given: [T; N]) -> [T; MAX_HANDS] {
    let mut all = [T::default(); MAX_HANDS];
    all[..N.min(MAX_HANDS)].copy_from_slice(&given[..N.min(MAX_HANDS)]);
    all
}

/// How far a joint's reference may lead its measurement: one that strays further is held at
/// this far; well inside the governor's tracking stop.
pub const REFERENCE_GAP: f64 = 0.1;

/// How far ahead of the camera the gaze is turned into a look-at point: far enough that the
/// camera's offset from the operator's eyes does not bend the gaze, near enough to stay a
/// well-conditioned pointing task.
pub const GAZE_DISTANCE_M: f64 = 1.0;

/// The stall rule, the one a gripper closing on something uses too: a joint whose reference
/// stands at [`REFERENCE_GAP`] from its measurement for this long, with its measurement come no
/// nearer the reference than [`STALL_STILL`], is pushing on something that does not give. Only
/// a driven arm's solved joints stall (not a finger written from a width, a held joint or an
/// idle arm), and a stalled one is held stiff where it stopped. Something soft that keeps
/// giving faster than [`STALL_STILL`] a stall time is not a stall: the joint goes on pushing at
/// most the gap, as a gripper closing on something soft goes on closing.
pub const STALL: std::time::Duration = std::time::Duration::from_millis(500);

/// Movement under this (metres of a gripper's opening, radians of a joint) is no progress.
pub const STALL_STILL: f64 = 0.0005;

/// The least jump a reading is doubted for, radians: well past any reading's noise (the
/// clearance tests jitter readings by 1-3 mrad, and doubting noise held a reading back a tick
/// and lurched an arm 150x its cap); a glitch worth catching is 0.05 rad and more.
pub const GLITCH_FLOOR: f64 = 0.01;

/// Over how long readings are smoothed where a stall is judged (whether the joint pushes at the
/// gap, and whether it comes nearer): long enough to quiet a few mrad of noise at 500 Hz. The
/// gap itself is kept from the reading: a window from the smoothed one lagged the joint and
/// cost clearance.
pub const STEADY_S: std::time::Duration = std::time::Duration::from_millis(20);

/// How near the reference gap, from the smoothed reading, a joint whose stall clock runs still
/// pushes at it: at 500 Hz the acceleration cap holds the step near the noisy edge's lowest
/// jitter, 2-3 mrad inside.
pub const AT_THE_GAP: f64 = 0.005;

/// How long a reading that jumps further than the joint could move is set aside before it is
/// taken as real (someone moved the arm, a joint slipped).
pub const GLITCH_HOLD: std::time::Duration = std::time::Duration::from_millis(20);

/// A stalled joint lets go when its targets have asked it back off what stopped it by more
/// than this, radians: what each tick's solve asks of it ([`crate::Ik::asked`]), summed over
/// the ticks since they last asked it on, so a distance rather than a rate. On the static
/// body's held left elbow (2026-11-02) a hand pushing on asks it 2e-4 to 5e-4 rad a tick on; a
/// hand turned back 8 cm asks 1.2e-2 rad back in its first 10 ms at 100, 250 and 500 Hz, a
/// release at once. Once the rest of the arm takes up a slow turn back, a tick asks little:
/// the release waits (0.2 to 1 s, the tool within 5 mm of a slow hand) while it stands still.
/// A jump whose free path first draws the joint back by more than this releases it, as any
/// genuine ask back does ([0.06, 0, 0.06] from Ready at 250 and 500 Hz, not at 100 Hz); the
/// push that follows is a fresh contact's, at most the reference gap, and lasts while the
/// hand stays there, as a fresh contact under the gap does.
pub const STALL_RELEASE: f64 = 0.01;

/// An easing hold's gap, frozen at the end of its still: the followed pose's translation minus the
/// tool's, and the rotation taking the followed pose's onto the tool's.
type EaseGap = ([f64; 3], Quaternion);

/// The operator's hands as offsets from where they took hold: a clutch. At engage (after
/// [`Clutch::release`]) each hand's first target is taken as its gripper's tool point where
/// the robot stands, and from then on the gripper moves as the hand moves from there: the hand's
/// translation since, added in the robot's frame, and its turn since, applied in the robot's
/// frame. So control starts from the robot's own pose wherever the operator's hand is, with no
/// lining up, and a regrip anywhere re-takes it (the 6 cm match it replaces refused every
/// resume whose hand had drifted, 2026-11-03). A hand that loses its target lets go, and takes
/// hold afresh when it is seen again. Only an operator's hands are clutched; a program's goals
/// are where they are. The station's follower and the headset's ghost hold one each, so both
/// answer the same targets.
///
/// A hand's first hold after an engage eases in: for [`CLUTCH_SETTLE_S`] the gripper stays where it
/// was taken, then the gap
/// left between it and where the hand's motion since the press takes it is frozen and closed over
/// [`CLUTCH_RAMP_S`] (smoothstep; the turn as a fixed relative rotation), while the hand's motion
/// from then passes through live. From then on it follows the hand exactly as an unsettled hold
/// would: no motion is lost, only its first half second is eased, and the eased target is never
/// faster than the hand plus 1.5 times the gap over [`CLUTCH_RAMP_S`]. The first readings
/// after a press are not a hand's motion: on the Spark's sessions the second reading came
/// 58-136 ms after the first and 35-88 mm from it (41eb2d39, b968c187), and then the hand moved
/// at 0.1-0.2 m/s. Taken at once, that step pushed the tool 69-105 mm past its target at up to
/// 1.34 m/s on a 90/s stream (`retarget_bench`, 2026-11-16), which the stream's old 200-245 ms
/// playback lag had hidden. Re-taking the hold while the hand moved fast instead dropped that
/// motion, so the arm then worked up to 117 mm from where the operator put it (4x the tool's
/// jerk where that was past reach); holding a fixed 150 ms then letting go moved the shove to
/// the hold's end (49 mm at 1.07 m/s on a 200 ms stream). A hand seen again within the same engage
/// (tracking lost, a stalled stream) takes hold at once, as before: easing those in held the
/// gripper while the hand moved on and then caught up, and on a stream that stalls once a second
/// raised the tool's jerk (99th percentile) by up to 60 %.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Clutch {
    /// Per hand: the translation added to the hand, and the rotation applied after the hand's
    /// own (its rotation at hold, inverted, then the gripper's). A hand with the operator's arm
    /// is held as any other ([`Targets::arm`] only aims the elbow), so gaining or losing its
    /// arm takes no new hold.
    held: [Option<([f64; 3], Quaternion)>; MAX_HANDS],
    /// Per hand while its hold eases in: the tool pose it was taken at, the time since
    /// (seconds), and from the end of the still the gap frozen then (the followed pose's
    /// translation minus the tool's, and the rotation taking the followed pose's onto the tool's).
    settling: [Option<(Pose, f64, Option<EaseGap>)>; MAX_HANDS],
    /// Per hand: whether it has taken hold since the last [`Clutch::release`].
    engaged: [bool; MAX_HANDS],
}

/// How long a new hold keeps its gripper still, seconds ([`Clutch`]): longer than the slowest
/// second reading after a press measured (136 ms).
pub const CLUTCH_SETTLE_S: f64 = 0.15;
/// Over how long the gap left at the end of the still is then closed, seconds: at most 1.5 times
/// the gap over this faster than the hand, 0.33 m/s for an 88 mm press step (the shaper threw it
/// at 1.34 m/s before).
pub const CLUTCH_RAMP_S: f64 = 0.4;

impl Clutch {
    /// Let go of both hands: the next targets take hold afresh. Every engage.
    pub fn release(&mut self) {
        self.held = [None; MAX_HANDS];
        self.settling = [None; MAX_HANDS];
        self.engaged = [false; MAX_HANDS];
    }

    /// Whether `hand` holds on.
    #[must_use]
    pub fn holds(&self, hand: usize) -> bool {
        self.held.get(hand).is_some_and(Option::is_some)
    }

    /// Whether [`Clutch::apply`] takes hold of any of `targets`' hands, so needs the grippers'
    /// tool points: a hand seen first.
    #[must_use]
    pub fn takes_hold(&self, targets: &Targets) -> bool {
        (0..MAX_HANDS).any(|hand| targets.tcp[hand].is_some() && self.held[hand].is_none())
    }

    /// `targets`' hands moved onto the grippers they hold, taking hold with `tools` (each
    /// gripper's tool point where the robot stands, [`Teleop::tool_poses`]) for a hand seen
    /// first; a hand whose gripper has no pose is left as given. `dt` is the time since the last
    /// call, seconds: a new hold eases in over [`CLUTCH_SETTLE_S`] and [`CLUTCH_RAMP_S`] of it.
    pub fn apply(&mut self, tools: &[Option<Pose>; MAX_HANDS], targets: &mut Targets, dt: f64) {
        for hand in 0..MAX_HANDS {
            let Some(target) = targets.tcp[hand] else {
                self.held[hand] = None;
                self.settling[hand] = None;
                continue;
            };
            let take = |tool: Pose| {
                let offset = [0, 1, 2].map(|k| tool.translation_m[k] - target.translation_m[k]);
                let local = target.rotation.conjugate() * tool.rotation;
                (offset, local)
            };
            if self.held[hand].is_none() {
                let Some(tool) = tools[hand] else { continue };
                self.held[hand] = Some(take(tool));
                if !self.engaged[hand] {
                    self.engaged[hand] = true;
                    self.settling[hand] = Some((tool, 0.0, None));
                }
            } else if let Some((tool, since_s, gap)) = self.settling[hand] {
                let step = if dt.is_finite() { dt.max(0.0) } else { 0.0 };
                self.settling[hand] = Some((tool, since_s + step, gap));
            }
            let Some((offset, local)) = self.held[hand] else {
                continue;
            };
            let followed = Pose {
                translation_m: [0, 1, 2].map(|k| target.translation_m[k] + offset[k]),
                rotation: target.rotation * local,
            };
            targets.tcp[hand] = Some(match self.settling[hand] {
                Some((tool, since_s, _)) if since_s < CLUTCH_SETTLE_S => tool,
                Some((tool, since_s, gap)) => {
                    // Only the gap left at the end of the still is blended out; the hand's own
                    // motion from then passes through live, and the turn closed is a fixed one.
                    let (dx, turn) = gap.unwrap_or_else(|| {
                        (
                            [0, 1, 2].map(|k| followed.translation_m[k] - tool.translation_m[k]),
                            followed.rotation.conjugate() * tool.rotation,
                        )
                    });
                    let u = ((since_s - CLUTCH_SETTLE_S) / CLUTCH_RAMP_S).clamp(0.0, 1.0);
                    self.settling[hand] = (u < 1.0).then_some((tool, since_s, Some((dx, turn))));
                    let left = 1.0 - u * u * (3.0 - 2.0 * u);
                    Pose {
                        translation_m: [0, 1, 2].map(|k| followed.translation_m[k] - left * dx[k]),
                        rotation: followed.rotation * Quaternion::IDENTITY.slerp(turn, left),
                    }
                }
                None => followed,
            });
        }
    }
}

/// One tick of a limb whose target went (`still`: it can be held without a jolt, [`holds`]): a
/// shaper that ran is reset and the limb comes to rest (`resting`, its joints braking each
/// within its caps, `Target::Rest`) until it is still, or [`COAST_MAX_S`] has passed whatever it
/// does; then it is held.
fn come_to_rest(
    resting: &mut bool,
    gone_s: &mut f64,
    shaper: &mut ToolShaper,
    still: bool,
    dt: f64,
) {
    if shaper.is_active() {
        shaper.reset();
        *resting = true;
        *gone_s = 0.0;
    }
    if !*resting {
        return;
    }
    if *gone_s >= COAST_MAX_S || still {
        *resting = false;
        *gone_s = 0.0;
    } else {
        *gone_s += dt;
    }
}

/// Whether every joint of `limb` can be held where it is next tick within its acceleration cap
/// and half its jerk cap, from the velocity `qdot` the last step commanded and `before` the one
/// before it, both on the tick it stops (to `-v / dt`) and the tick after (back to none): a limb
/// whose target went is let go then, so it is held without a jolt. Testing the first alone, a
/// limb let go at 0.05 rad/s jerked a shoulder 3x its cap the tick after.
fn holds(ik: &Ik, limb: usize, qdot: &[f64], before: &[f64], jerk: &[f64], dt: f64) -> bool {
    let caps = ik.caps();
    ik.body().limb_axes(limb).iter().all(|&axis| {
        let v = qdot[axis];
        let a = (v - before[axis]) / dt;
        let stop = -v / dt;
        let most = 0.5 * jerk[axis] * dt;
        stop.abs() <= caps.accel[axis] && (stop - a).abs() <= most && stop.abs() <= most
    })
}

/// The rotation vector turning unit `from` onto unit `to` the least.
fn least_turn(from: [f64; 3], to: [f64; 3]) -> [f64; 3] {
    let axis = [
        from[1] * to[2] - from[2] * to[1],
        from[2] * to[0] - from[0] * to[2],
        from[0] * to[1] - from[1] * to[0],
    ];
    let sin = axis.iter().map(|x| x * x).sum::<f64>().sqrt();
    let cos: f64 = (0..3).map(|k| from[k] * to[k]).sum();
    if sin < 1e-12 {
        return [0.0; 3];
    }
    let angle = sin.atan2(cos);
    axis.map(|x| x / sin * angle)
}

/// One limb of the config: a frame of the description and its task.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LimbConfig {
    pub name: String,
    pub frame: String,
    /// `None`: reach a pose (a gripper's tool frame); a unit vector in the frame: point it at
    /// a target (a camera).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub look_forward: Option<[f64; 3]>,
    /// A pose limb's approach axis, a unit vector in its frame (out between a gripper's
    /// fingers): a target may hold only it and let the roll about it float
    /// ([`Targets::free_roll`]). `None`: the limb is only ever asked for whole poses.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub approach: Option<[f64; 3]>,
    /// A pose limb's arm as an operator's is matched to it ([`Targets::arm`]): its shoulder,
    /// elbow and wrist links. `None`: the hand is always clutched.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub arm: Option<ArmLinks>,
}

/// The links a robot arm's shoulder, elbow and wrist are at: each link's origin is the point.
/// `crate::BodyFiles` names them for every registry arm by one rule.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ArmLinks {
    pub shoulder: String,
    pub elbow: String,
    pub wrist: String,
}

/// An operator's arm for one hand, in the robot's root frame as the hand's pose is: shoulder,
/// elbow and wrist, metres (`TeleoperationArmPose`, tracked by the headset or estimated). The
/// three give only the elbow's direction off the shoulder-wrist line; the hand is the tool
/// point, clutched.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct OperatorArm {
    pub shoulder_m: [f64; 3],
    pub elbow_m: [f64; 3],
    pub wrist_m: [f64; 3],
}

impl OperatorArm {
    fn finite(&self) -> bool {
        self.shoulder_m
            .iter()
            .chain(&self.elbow_m)
            .chain(&self.wrist_m)
            .all(|v| v.is_finite())
    }
}

/// The operator's shoulder-to-wrist reach, metres, when the config names none: the reference's
/// `HUMAN_REACH`, the elbow radius an aim weighs fully at ([`elbow_weight`]).
pub const HUMAN_REACH_M: f64 = 0.58;

/// How long an operator's arm that stops coming with its hand is kept, seconds: a page that
/// loses its head pose or body tracking for a sample or two (20 ms each at 50 Hz) keeps the
/// elbow aimed and the home pull on, instead of dropping and re-taking both.
pub const ARM_HOLD_S: f64 = 0.25;

/// An operator's elbow nearer their shoulder-wrist line than this aims no robot elbow, metres:
/// the reference's `elbow_deadband`.
pub const ELBOW_DEADBAND_M: f64 = 0.04;

/// The most an aimed elbow weighs: the reference's `elbow_weight_max`.
pub const ELBOW_WEIGHT_MAX: f64 = 1.0;

/// A driven hand whose operator's arm is not known (the console's local view, a headset with
/// no body tracking, an older sender) has its elbow aimed down at this
/// weight, past [`ELBOW_PRIOR_SLACK_RAD`] off hanging: a person's elbow hangs. Twice an
/// operator's full weight ([`ELBOW_WEIGHT_MAX`]), because nothing draws this arm home: the
/// home pull, which an operator's own elbow turns on, weakened Ready 10-20x and roughened the
/// desk's tracking and engage (refute of embodiments b0aff0e). Without the prior the hand's
/// 6-D pose and a weak posture left the redundancy wherever the solve wandered: the Spark's
/// right elbow sat 60-180 degrees off hanging for 77 % of session 9a273e41 (11-15, local
/// view, no arm), and 70-100 % of one arm in three of four earlier sessions. Replayed through
/// the fitted followers (robot-bench `retarget_bench`, five sessions pooled), the swivel's
/// median went 69 -> 39 degrees and the share past 60 57 % -> 11 %, for 1.6 mm more median
/// tracking (18.8 -> 20.4) and arm jerk RMS 402 -> 423.
/// At 0.6 and 1.0 four of ten arms stayed 29-89 % past 60; at 3.0 an engage at rest jerked
/// 10x its cap (`tests/rest.rs`).
pub const ELBOW_PRIOR_WEIGHT: f64 = 2.0;

/// The prior's direction in the root frame: down.
pub const ELBOW_PRIOR_DIRECTION: [f64; 3] = [0.0, 0.0, -1.0];

/// How far off hanging the prior leaves an elbow alone, radians (30 degrees; in full from 60).
pub const ELBOW_PRIOR_SLACK_RAD: f64 = 0.52;

/// The time constant the operator's elbow direction and weight are low-passed over, seconds:
/// the reference's `elbow_filter_alpha` 0.35 a tick at its 60 Hz, `-dt / ln(1 - 0.35)`, so
/// every control rate filters alike.
pub const ELBOW_FILTER_S: f64 = 0.038_69;

/// How much an operator's elbow `radius_m` off their shoulder-wrist line weighs, for an
/// operator of reach `reach_m`: none within [`ELBOW_DEADBAND_M`], rising to
/// [`ELBOW_WEIGHT_MAX`] at their reach (the reference's `adaptive_elbow_weight`).
#[must_use]
pub fn elbow_weight(radius_m: f64, reach_m: f64) -> f64 {
    ((radius_m - ELBOW_DEADBAND_M) / (reach_m - ELBOW_DEADBAND_M).max(1e-6)).clamp(0.0, 1.0)
        * ELBOW_WEIGHT_MAX
}

const fn human_reach() -> f64 {
    HUMAN_REACH_M
}

#[derive(Clone, Copy)]
enum ElbowPreference {
    Hanging,
    Outward(OutwardTuning),
}

#[derive(Clone, Copy)]
struct OutwardTuning {
    mean_deg: f64,
    gain_deg: f64,
    transition_m: f64,
    slack_rad: f64,
    motion_ramp_m: f64,
}

const CONTROLLER_ELBOW: OutwardTuning = OutwardTuning {
    mean_deg: 45.0,
    gain_deg: 5.0,
    transition_m: 0.110,
    slack_rad: 0.27,
    motion_ramp_m: 0.075,
};

#[derive(Clone, Copy)]
struct ElbowEngage {
    position: [f64; 3],
    approach: [f64; 3],
    blend: f64,
}

impl ElbowEngage {
    fn advance(&mut self, position: [f64; 3], approach: [f64; 3], ramp_m: f64) -> f64 {
        let travel = self
            .position
            .into_iter()
            .zip(position)
            .map(|(a, b)| (b - a).powi(2))
            .sum::<f64>()
            .sqrt();
        let turn = self
            .approach
            .into_iter()
            .zip(approach)
            .map(|(a, b)| a * b)
            .sum::<f64>()
            .clamp(-1.0, 1.0)
            .acos();
        // The orientation contribution uses the direction of approach, leaving pure roll free.
        let t = (travel.hypot(0.10 * turn) / ramp_m).clamp(0.0, 1.0);
        self.blend = self.blend.max(t * t * (3.0 - 2.0 * t));
        self.blend
    }
}

/// The jaws' approach toward the torso asks for a little extra outward bend. Roll about that
/// axis leaves the preference alone. Fade to the hanging prior as the elbow straightens.
fn outward_elbow(
    approach: [f64; 3],
    outward: [f64; 3],
    radius_m: f64,
    tuning: OutwardTuning,
) -> ([f64; 3], f64) {
    let inward = -(approach[0] * outward[0] + approach[1] * outward[1]);
    let bend = ((radius_m - ELBOW_DEADBAND_M) / tuning.transition_m).clamp(0.0, 1.0);
    let bend = bend * bend * (3.0 - 2.0 * bend);
    let angle = (bend * (tuning.mean_deg + tuning.gain_deg * inward.clamp(-1.0, 1.0))).to_radians();
    let (side, down) = angle.sin_cos();
    let slack = ELBOW_PRIOR_SLACK_RAD + bend * (tuning.slack_rad - ELBOW_PRIOR_SLACK_RAD);
    ([outward[0] * side, outward[1] * side, -down], slack)
}

/// One limb's arm as the solve reads it: its links' indices and its reach.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Arm {
    shoulder: usize,
    elbow: usize,
    wrist: usize,
    /// From the shoulder through each joint below it to the tool frame, metres: the reach of
    /// the arm stretched straight (the reference's `robot_reach`).
    reach_m: f64,
}

impl Arm {
    fn of(body: &Body, limb: usize, links: &ArmLinks) -> Result<Self, IkError> {
        let model = body.model();
        let link = |name: &str| {
            model.link(name).ok_or_else(|| {
                IkError::Caps(format!("arm link {name:?} is not in the description"))
            })
        };
        let (shoulder, elbow, wrist) = (
            link(&links.shoulder)?,
            link(&links.elbow)?,
            link(&links.wrist)?,
        );
        let tool = body.limbs[limb].frame;
        if !(model.descends(tool, wrist)
            && model.descends(wrist, elbow)
            && model.descends(elbow, shoulder)
            && shoulder != elbow
            && elbow != wrist)
        {
            return Err(IkError::Caps(format!(
                "arm {links:?} is not a shoulder above an elbow above a wrist above the tool"
            )));
        }
        let mut rest = vec![0.0; model.axes().len()];
        for (slot, axis) in rest.iter_mut().zip(model.axes()) {
            if let Some([lower, upper]) = axis.limits {
                *slot = 0.0_f64.clamp(lower, upper);
            }
        }
        let frames = model.poses(&rest);
        let distance =
            |a: [f64; 3], b: [f64; 3]| (0..3).map(|k| (a[k] - b[k]).powi(2)).sum::<f64>().sqrt();
        let mut last = frames.links[shoulder].t;
        let mut reach_m = 0.0;
        for term in model.above(tool) {
            let child = model.child(term.joint);
            if child != shoulder && model.descends(child, shoulder) {
                reach_m += distance(frames.links[child].t, last);
                last = frames.links[child].t;
            }
        }
        reach_m += distance(frames.links[tool].t, last);
        Ok(Self {
            shoulder,
            elbow,
            wrist,
            reach_m,
        })
    }
}

/// Everything the solve is built from besides the description, so a station and a headset
/// that read the same config answer the same step: [`TELEOP_SCHEMA`] as JSON.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TeleopConfig {
    pub schema: String,
    pub limbs: Vec<LimbConfig>,
    /// Per joint (by name), its speed cap in rad/s (unit/s): every joint the limbs move.
    pub speed: BTreeMap<String, f64>,
    /// Per joint, its acceleration cap in rad/s²; absent: its speed reached in `ramp_s`.
    #[serde(default)]
    pub accel: BTreeMap<String, f64>,
    /// Per joint, its jerk cap in rad/s³, the most its acceleration changes: its acceleration
    /// cap over its follower's rise time (`sx_embodiment_drivers::governor::AxisLimits::max_jerk`).
    /// Absent: its acceleration reached in `ramp_s`. The tool's target is shaped within it
    /// ([`crate::shaper`]).
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub jerk: BTreeMap<String, f64>,
    /// The time a joint takes to reach its speed cap from rest where `accel` names none.
    pub ramp_s: f64,
    /// The most any joint moves in one tick ([`Settings::max_step_rad`]).
    pub max_step_rad: f64,
    /// Joints never solved this run: held where they are.
    #[serde(default)]
    pub held: Vec<String>,
    /// Boxes beside the body's own support, `[min x, y, z, max x, y, z]` in the root frame.
    #[serde(default)]
    pub obstacles: Vec<[f64; 6]>,
    /// The posture the arms' redundancy resolves toward, by joint (a robot's commissioned Ready
    /// pose, elbows down; [`crate::Ik::prefer_posture`]); empty: the posture at engage. A
    /// joint it does not name stays at its own value at engage.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub posture: BTreeMap<String, f64>,
    /// The operator's shoulder-to-wrist reach, metres: an operator's elbow this far off their
    /// shoulder-wrist line aims the robot's at full weight ([`elbow_weight`]).
    #[serde(default = "human_reach")]
    pub human_reach_m: f64,
}

impl TeleopConfig {
    /// The hands' names, in the order [`Targets`] carries them: the pose limbs, in order.
    pub fn hands(&self) -> impl Iterator<Item = &str> {
        self.limbs
            .iter()
            .filter(|limb| limb.look_forward.is_none())
            .map(|limb| limb.name.as_str())
    }

    /// Parse a config.
    ///
    /// # Errors
    ///
    /// [`IkError::Caps`] for a document that is not [`TELEOP_SCHEMA`].
    pub fn parse(json: &str) -> Result<Self, IkError> {
        let config: Self =
            serde_json::from_str(json).map_err(|e| IkError::Caps(format!("teleop config: {e}")))?;
        if config.schema != TELEOP_SCHEMA {
            return Err(IkError::Caps(format!(
                "teleop config is {:?}, not {TELEOP_SCHEMA}",
                config.schema
            )));
        }
        Ok(config)
    }

    /// The config as its JSON document.
    ///
    /// # Panics
    ///
    /// Never: every field serialises.
    #[must_use]
    pub fn to_json(&self) -> String {
        serde_json::to_string(self).expect("a teleop config serialises")
    }
}

/// One tick's ask, the operator's intent as the solve takes it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Targets {
    /// Per hand, in the config's order ([`TeleopConfig::hands`]): the tool point, absent when
    /// that hand is not driven.
    pub tcp: [Option<Pose>; MAX_HANDS],
    /// Per hand: the gripper opening in metres.
    pub gripper_width_m: [Option<f64>; MAX_HANDS],
    /// Per hand: hold only `tcp`'s approach axis (the limb's [`LimbConfig::approach`] turned
    /// by `tcp`'s rotation) and let the roll about it float: a grasp or a press whose roll
    /// does not matter.
    pub free_roll: [bool; MAX_HANDS],
    /// Per hand: the most its tool may move and turn ([`crate::Ik::set_tool_speed`]): a
    /// program's goal or timed plan at the robot's caps. `None`: as fast as the joints' caps
    /// allow (an operator's hands, whose own motion is the speed).
    pub tool_speed: [Option<ToolSpeed>; MAX_HANDS],
    /// The operator's head when they look through the robot (remote): its local +x is the
    /// gaze, and the camera follows it. Absent (beside the robot, or no operator): the camera
    /// looks between the commanded hands.
    pub head: Option<Pose>,
    /// Per hand: how it is moving, its point's velocity (m/s) and turn rate (rad/s) in the root
    /// frame, for the solve to follow it by ([`crate::Ik::set_target_velocity`]): a person's
    /// hand as the station measured it (`Intent::motion`), a goal's path speed. `None`: for a
    /// person's hand the tremor filter's own estimate, for a goal none.
    pub velocity: [Option<([f64; 3], [f64; 3])>; MAX_HANDS],
    /// How old the hands' sample is, seconds (the link's latency on arrival plus the time held
    /// since): a person's hand is carried forward by it after its tremor is filtered out, along
    /// the filter's own tremor-free motion ([`LEAD_MAX_S`], [`LEAD_MAX_M`], [`LEAD_MAX_RAD`]),
    /// and the filter
    /// reads it on the sender's clock (now less its age). `None`: as read, filtered on the
    /// solve's clock.
    pub age_s: Option<f64>,
    /// Per hand: the operator's arm, when the sender knows it: on a limb whose arm the config
    /// names ([`LimbConfig::arm`]) it aims the elbow and turns the home pull on (see the module
    /// docs). The hand itself is clutched either way.
    pub arm: [Option<OperatorArm>; MAX_HANDS],
}

/// The longest a shaped target may still run after its target went, seconds: then the limb is
/// held whatever it does. A stop from 2 m/s ends within 0.2 s; at 250 and 500 Hz the joints'
/// creep after a release never met [`holds`]' one-tick test, and the station never held (refute).
pub const COAST_MAX_S: f64 = 0.6;

/// The longest a person's hand is carried forward by its sample's age ([`Targets::age_s`]). The
/// station gives the age bounded by its own horizon (the sample's latency on arrival plus one
/// send period), so a stall does not carry the hand on; this is the backstop. At 0.3 s a hand
/// that stopped in a stall was carried 3 cm past where it stopped (refute, 2026-11-06).
pub const LEAD_MAX_S: f64 = 0.15;
/// The furthest it is carried, metres.
pub const LEAD_MAX_M: f64 = 0.03;
/// The most it is turned, radians: a twist moves the tool point nowhere, so the distance cap
/// alone let a 4 rad/s twist carry 0.52 rad past the stopped hand (refute, 2026-11-06).
pub const LEAD_MAX_RAD: f64 = 0.25;

/// How one gripper's opening in metres becomes its finger angles: linear between the fingers'
/// closed angles at `closed_width_m` and their open angles at `open_width_m`. The width is the
/// distance between the two fingertips (each finger link's collision capsule end furthest from
/// its hinge; the finger links' origins sit on their hinges and never part).
#[derive(Clone, Debug, PartialEq)]
pub struct Gripper {
    /// Per finger: (axis, angle closed, angle open).
    pub fingers: Vec<(usize, f64, f64)>,
    pub closed_width_m: f64,
    pub open_width_m: f64,
}

impl Gripper {
    /// The finger angles for `width_m`, written into `q`.
    pub fn write(&self, width_m: f64, q: &mut [f64]) {
        let span = self.open_width_m - self.closed_width_m;
        let fraction = if span > 0.0 {
            ((width_m - self.closed_width_m) / span).clamp(0.0, 1.0)
        } else {
            0.0
        };
        for &(axis, closed, open) in &self.fingers {
            q[axis] = closed + (open - closed) * fraction;
        }
    }

    /// The gripper on `body`'s limb `limb`: the joints that move anything below the link its
    /// frame rides rigidly with (a gripper's base, on the arm's last joint), each finger from
    /// the end of its range nearest zero to the far end; the end at which the fingertips stand
    /// further apart is open. A fingertip is the end of a finger link's collision capsule
    /// furthest from its hinge. `None` when the limb carries no two fingers.
    #[must_use]
    pub fn of(body: &Body, limb: usize) -> Option<Self> {
        let model = body.model();
        let mut base = body.limbs.get(limb)?.frame;
        while let Some((parent, true)) = model.parent(base) {
            base = parent;
        }
        let moved = model.axes_below(base);
        let axes: Vec<(usize, [f64; 2])> = moved
            .iter()
            .filter_map(|&index| model.axes()[index].limits.map(|limits| (index, limits)))
            .collect();
        let norm = |v: [f64; 3]| v.iter().map(|x| x * x).sum::<f64>().sqrt();
        let tips: Vec<(usize, [f64; 3])> = (0..model.links().len())
            .filter(|&link| {
                model
                    .above(link)
                    .last()
                    .is_some_and(|term| moved.contains(&term.axis))
                    && model.descends(link, base)
            })
            .filter_map(|index| {
                body.proxies()
                    .capsules
                    .iter()
                    .filter(|capsule| capsule.link == index)
                    .flat_map(|capsule| [capsule.a, capsule.b])
                    .max_by(|a, b| norm(*a).total_cmp(&norm(*b)))
                    .map(|tip| (index, tip))
            })
            .collect();
        if axes.is_empty() || tips.len() < 2 {
            return None;
        }
        let near = |[lower, upper]: [f64; 2]| 0.0_f64.clamp(lower, upper);
        let far = |[lower, upper]: [f64; 2]| {
            if lower.abs() >= upper.abs() {
                lower
            } else {
                upper
            }
        };
        let rest: Vec<f64> = model
            .axes()
            .iter()
            .map(|axis| axis.limits.map_or(0.0, near))
            .collect();
        let width = |at_far: bool| {
            let mut q = rest.clone();
            for (index, limits) in &axes {
                q[*index] = if at_far { far(*limits) } else { near(*limits) };
            }
            let frames = model.poses(&q);
            let (a, b) = (
                frames.links[tips[0].0].apply(tips[0].1),
                frames.links[tips[1].0].apply(tips[1].1),
            );
            norm([0, 1, 2].map(|k| a[k] - b[k]))
        };
        let (near_width, far_width) = (width(false), width(true));
        let far_opens = far_width >= near_width;
        let fingers = axes
            .iter()
            .map(|(index, limits)| {
                let (closed, open) = if far_opens {
                    (near(*limits), far(*limits))
                } else {
                    (far(*limits), near(*limits))
                };
                (*index, closed, open)
            })
            .collect();
        let (closed_width_m, open_width_m) = if far_opens {
            (near_width, far_width)
        } else {
            (far_width, near_width)
        };
        Some(Self {
            fingers,
            closed_width_m,
            open_width_m,
        })
    }
}

/// One teleoperation step: every axis in [`Model::axes`] order.
#[derive(Clone, Debug, PartialEq)]
pub struct TeleopStep {
    /// The next positions: the new reference.
    pub q: Vec<f64>,
    /// The planned velocity to them (zero where held, and for the fingers).
    pub qdot: Vec<f64>,
    /// Per limb in the config's order.
    pub limbs: Vec<LimbReport>,
    pub solve: Solve,
    /// Per axis: stalled ([`STALL`]): its reference is at its measurement and it stands
    /// rather than push on, until the hand asks it back ([`STALL_RELEASE`]). The caller may
    /// end what it was doing.
    pub stalled: Vec<bool>,
}

/// The shared teleoperation solve; see the module docs.
pub struct Teleop {
    ik: Ik,
    config: TeleopConfig,
    /// Per axis, the limbs it moves, one bit per limb.
    limbs_of: Vec<u64>,
    /// Per limb, its hand's index in [`Targets`] (`None` for the look).
    hand_of: Vec<Option<usize>>,
    /// The hands' names, in [`Targets`] order ([`TeleopConfig::hands`]).
    hands: Vec<String>,
    /// Per limb, its approach axis in its frame ([`LimbConfig::approach`]).
    approach: Vec<Option<[f64; 3]>>,
    head: Option<usize>,
    /// Axes the config holds.
    held: Vec<bool>,
    grippers: [Option<Gripper>; MAX_HANDS],
    /// Whether the next step seeds from the measured joints (after [`Teleop::reset`]).
    seed: bool,
    q: Vec<f64>,
    available: Vec<bool>,
    wanted: Vec<Option<Target>>,
    frames: Frames,
    step: TeleopStep,
    /// Per axis: where it was measured when its reference first stood at the gap, and the
    /// seconds since, while it comes no nearer ([`STALL`]).
    leashed: Vec<Option<(f64, f64)>>,
    /// Per axis: the way it pushed when it stalled (+1, -1), until the targets ask it back.
    stall: Vec<f64>,
    /// Per axis: where it stands when it does not follow its reference (stalled, or at the
    /// gap and coming no nearer), for the solve's pairs ([`Ik::set_measured`]).
    stuck: Vec<bool>,
    /// Per axis, a stop it stalled on (where, and the way it pushed), until it is measured
    /// past it.
    stop: Vec<Option<(f64, f64)>>,
    /// Per axis, the window its last step was given ([`Ik::set_window`]).
    window: Vec<Option<[f64; 2]>>,
    /// Per stalled axis: how far its targets have asked it back since they last asked it on,
    /// radians ([`STALL_RELEASE`]).
    asked_back: Vec<f64>,
    /// The operator's tremor filter ([`Teleop::set_input_filter`]), each hand's state, and the
    /// solve's own clock for it (the sum of its ticks).
    input_filter: Option<OneEuro>,
    filters: [PoseFilter; MAX_HANDS],
    clock_s: f64,
    /// The last step's targets as the solve took them, the operator's hands filtered.
    taken: Targets,
    /// Per axis: where it stood when it stalled, the reference it is held at: stiff there, so
    /// it neither pushes on what stopped it nor sags away from it under a load.
    hold: Vec<f64>,
    /// Per axis: the last reading taken as where the joint is, the ticks since it was read
    /// (a missing reading leaves the joint free to move), and for how many in a row a reading
    /// has been refused as a jump it could not make ([`Teleop::gate_readings`]).
    trusted: Vec<f64>,
    /// Per axis, the last reading refused: a next one that agrees with it is a real move.
    doubted: Vec<f64>,
    /// Per axis, the reference the last tick was given: how fast the command moves.
    reference_before: Vec<f64>,
    since_read: Vec<u32>,
    refused: Vec<u32>,
    /// This tick's readings as the solve takes them.
    gated: Vec<Option<f64>>,
    /// Per axis, the readings smoothed over [`STEADY_S`]: where the gap and a stall are judged.
    steady: Vec<f64>,
    /// Per hand, how its filtered target moves (the filter's estimate, or the caller's).
    rates: [Option<([f64; 3], [f64; 3])>; MAX_HANDS],
    /// Per axis, its jerk cap ([`TeleopConfig::jerk`]).
    jerk: Vec<f64>,
    /// Per hand, its target's shaper ([`crate::shaper`]); the camera's look-at point's; the map
    /// their bounds are read from.
    shapers: [ToolShaper; MAX_HANDS],
    gaze: ToolShaper,
    map: ToolMap,
    /// Per limb, the axes its tool's bounds are carried from; per axis, whether it moves this
    /// tick; the limb's Jacobian.
    shape_axes: Vec<Vec<usize>>,
    shape_moving: Vec<bool>,
    jv: Vec<[f64; 3]>,
    jw: Vec<[f64; 3]>,
    /// Per hand, whether its target went while its arm still moved: its joints come to rest
    /// ([`Target::Rest`]) until they can be held without a jolt ([`holds`]).
    resting: [bool; MAX_HANDS],
    /// Per axis, the velocity the step before the last commanded.
    qdot_before: Vec<f64>,
    /// Whether targets pass their shapers ([`Teleop::set_target_shaping`]).
    shaping: bool,
    /// Per hand, and the camera's look: seconds since its target went while it still comes to
    /// rest ([`COAST_MAX_S`]).
    gone_s: [f64; MAX_HANDS],
    gaze_gone_s: f64,
    /// Whether the camera's look went while the neck still moved: it comes to rest as a hand does.
    gaze_resting: bool,
    /// Per limb, its arm ([`LimbConfig::arm`]); per hand, its operator's elbow direction and
    /// weight as low-passed ([`ELBOW_FILTER_S`]).
    arms: Vec<Option<Arm>>,
    elbows: [Option<([f64; 3], f64, f64)>; MAX_HANDS],
    /// Per hand, the operator's arm last given and the seconds since ([`ARM_HOLD_S`]).
    operator_arms: [Option<(OperatorArm, f64)>; MAX_HANDS],
    elbow_preference: ElbowPreference,
    elbow_engage: [Option<ElbowEngage>; MAX_HANDS],
}

impl Teleop {
    /// The solve for the description `urdf` with its `collision` proxies, as `config` says.
    ///
    /// # Errors
    ///
    /// [`IkError`] for a description, limb or cap the solver refuses, and a config whose
    /// caps name a joint the description lacks or leave a solved joint without a speed.
    pub fn new(urdf: &str, collision: &str, config: &TeleopConfig) -> Result<Self, IkError> {
        let limbs: Vec<Limb> = config
            .limbs
            .iter()
            .map(|limb| Limb {
                name: limb.name.clone(),
                frame: limb.frame.clone(),
                task: limb
                    .look_forward
                    .map_or(Task::Pose, |forward| Task::LookAt { forward }),
            })
            .collect();
        let body = Body::new(urdf, collision, &limbs)?;
        Self::with_body(body, config)
    }

    /// [`Teleop::new`] over a body already parsed.
    ///
    /// # Errors
    ///
    /// As [`Teleop::new`].
    #[allow(clippy::too_many_lines)] // One build: caps, holds, limbs, grippers, buffers.
    pub fn with_body(body: Body, config: &TeleopConfig) -> Result<Self, IkError> {
        let names: Vec<String> = body.model().axes().iter().map(|a| a.name.clone()).collect();
        for joint in config
            .speed
            .keys()
            .chain(config.accel.keys())
            .chain(config.jerk.keys())
            .chain(&config.held)
            .chain(config.posture.keys())
        {
            if !names.contains(joint) {
                return Err(IkError::Caps(format!(
                    "no joint {joint:?} in the description"
                )));
            }
        }
        let positive = |value: f64| value.is_finite() && value > 0.0;
        if !positive(config.ramp_s) || !positive(config.max_step_rad) {
            return Err(IkError::Caps("ramp and step must be positive".into()));
        }
        if !positive(config.human_reach_m) {
            return Err(IkError::Caps(
                "the operator's reach must be positive".into(),
            ));
        }
        let mut speed = Vec::with_capacity(names.len());
        let mut accel = Vec::with_capacity(names.len());
        let mut jerk = Vec::with_capacity(names.len());
        for (index, name) in names.iter().enumerate() {
            let cap = match config.speed.get(name) {
                Some(cap) => *cap,
                None if !body.solved().contains(&index) => 0.0,
                None => return Err(IkError::NoSpeed(name.clone())),
            };
            speed.push(cap);
            let a = config
                .accel
                .get(name)
                .copied()
                .unwrap_or(cap / config.ramp_s);
            accel.push(a);
            jerk.push(config.jerk.get(name).copied().unwrap_or(a / config.ramp_s));
        }
        let settings = Settings {
            max_step_rad: config.max_step_rad,
            ..Settings::default()
        };
        let scene = config
            .obstacles
            .iter()
            .map(|o| Obstacle {
                min: [o[0], o[1], o[2]],
                max: [o[3], o[4], o[5]],
            })
            .collect();
        let width = names.len();
        let limb_names: Vec<&str> = body.limbs();
        let mut limbs_of = vec![0_u64; width];
        for index in 0..limb_names.len().min(64) {
            for &axis in body.limb_axes(index) {
                limbs_of[axis] |= 1 << index;
            }
        }
        // Each pose limb is a hand, in order; the limb that looks is the head.
        let mut hands = Vec::new();
        let mut hand_of = Vec::with_capacity(limb_names.len());
        let mut head = None;
        for (index, name) in limb_names.iter().enumerate() {
            if matches!(body.limbs[index].task, Task::LookAt { .. }) {
                head = head.or(Some(index));
                hand_of.push(None);
            } else {
                if hands.len() == MAX_HANDS {
                    return Err(IkError::Caps(format!(
                        "more than {MAX_HANDS} hands: the solve carries {MAX_HANDS}"
                    )));
                }
                hand_of.push(Some(hands.len()));
                hands.push((*name).to_owned());
            }
        }
        let mut approach = Vec::with_capacity(limb_names.len());
        for name in &limb_names {
            let axis = config
                .limbs
                .iter()
                .find(|limb| limb.name == *name)
                .and_then(|limb| limb.approach);
            if let Some(axis) = axis {
                let length = axis.iter().map(|v| v * v).sum::<f64>().sqrt();
                if !(length.is_finite() && (length - 1.0).abs() < 1e-6) {
                    return Err(IkError::Caps(format!(
                        "limb {name:?}'s approach axis is not a unit vector"
                    )));
                }
            }
            approach.push(axis);
        }
        let held_axes = names
            .iter()
            .map(|name| config.held.contains(name))
            .collect();
        let mut grippers: [Option<Gripper>; MAX_HANDS] = Default::default();
        for (limb, hand) in hand_of.iter().enumerate() {
            if let Some(hand) = *hand {
                grippers[hand] = Gripper::of(&body, limb);
            }
        }
        // The axes a hand's tool bounds are carried from: its own, not one it shares (a torso,
        // held unless every limb is driven, which the damped least-squares motion would hand a
        // share its low caps never take: the bounds fell to a third and it still saturated).
        let shape_axes = (0..limb_names.len())
            .map(|index| {
                body.limb_axes(index)
                    .iter()
                    .copied()
                    .filter(|&axis| limbs_of[axis].is_power_of_two())
                    .collect()
            })
            .collect();
        let mut q = vec![0.0; width];
        for (slot, axis) in q.iter_mut().zip(body.model().axes()) {
            if let Some([lower, upper]) = axis.limits {
                *slot = 0.0_f64.clamp(lower, upper);
            }
        }
        let frames = body.model().poses(&q);
        let limb_count = limb_names.len();
        let mut arms = Vec::with_capacity(limb_count);
        for (index, name) in limb_names.iter().enumerate() {
            let links = config
                .limbs
                .iter()
                .find(|limb| limb.name == *name)
                .and_then(|limb| limb.arm.as_ref());
            arms.push(match (links, hand_of[index]) {
                (Some(links), Some(_)) => Some(Arm::of(&body, index, links)?),
                _ => None,
            });
        }
        let mut ik = Ik::new(body, Caps { speed, accel }, settings, scene)?;
        if !config.posture.is_empty() {
            let posture: Vec<f64> = names
                .iter()
                .zip(ik.rest())
                .map(|(name, rest)| config.posture.get(name).copied().unwrap_or(*rest))
                .collect();
            ik.prefer_posture(&posture)?;
        }
        for (axis, &j) in jerk.iter().enumerate() {
            ik.set_jerk_rule(axis, j);
        }
        let step = TeleopStep {
            q: q.clone(),
            qdot: vec![0.0; width],
            limbs: (0..limb_count)
                .map(|_| LimbReport {
                    residual_m: 0.0,
                    residual_rad: 0.0,
                    reach: Reach::Idle,
                    // Sized as the solve's own, so copying its reports each tick never grows it.
                    active: Vec::with_capacity(ik.report_capacity()),
                    hidden_by: None,
                })
                .collect(),
            solve: Solve::Solved,
            stalled: vec![false; width],
        };
        Ok(Self {
            ik,
            config: config.clone(),
            limbs_of,
            hand_of,
            hands,
            approach,
            head,
            held: held_axes,
            grippers,
            seed: true,
            q,
            available: vec![false; width],
            wanted: vec![None; limb_count],
            frames,
            step,
            leashed: vec![None; width],
            stall: vec![0.0; width],
            asked_back: vec![0.0; width],
            stuck: vec![false; width],
            stop: vec![None; width],
            window: vec![None; width],
            hold: vec![0.0; width],
            trusted: vec![f64::NAN; width],
            doubted: vec![f64::NAN; width],
            reference_before: vec![f64::NAN; width],
            since_read: vec![0; width],
            refused: vec![0; width],
            gated: vec![None; width],
            steady: vec![f64::NAN; width],
            input_filter: Some(OneEuro::TOOL),
            filters: [PoseFilter::default(); MAX_HANDS],
            clock_s: 0.0,
            taken: Targets::default(),
            rates: [None; MAX_HANDS],
            jerk,
            shapers: [ToolShaper::default(); MAX_HANDS],
            gaze: ToolShaper::default(),
            map: ToolMap::with_capacity(3 * width),
            shape_axes,
            shape_moving: vec![false; width],
            jv: vec![[0.0; 3]; width],
            jw: vec![[0.0; 3]; width],
            resting: [false; MAX_HANDS],
            qdot_before: vec![0.0; width],
            shaping: true,
            gone_s: [0.0; MAX_HANDS],
            gaze_gone_s: 0.0,
            gaze_resting: false,
            arms,
            elbows: [None; MAX_HANDS],
            operator_arms: [None; MAX_HANDS],
            elbow_preference: ElbowPreference::Hanging,
            elbow_engage: [None; MAX_HANDS],
        })
    }

    /// Each limb's arm reach, metres, in [`Body::limbs`] order: `None` for a limb the config
    /// names no arm for ([`LimbConfig::arm`]).
    #[must_use]
    pub fn arm_reach(&self) -> Vec<Option<f64>> {
        self.arms
            .iter()
            .map(|arm| arm.map(|arm| arm.reach_m))
            .collect()
    }

    /// Aim the elbow of each hand given with its operator's arm (an arm that stopped coming is
    /// kept for [`ARM_HOLD_S`]) and pull its posture home (see the module docs); every other
    /// limb's elbow goes unaimed and its posture weighs as before. The hand is never moved.
    /// Horizontal torso side from the actual shoulder origins, in the solver's root frame.
    fn leftward(&self) -> Option<[f64; 3]> {
        let shoulder = |name| {
            let limb = self
                .config
                .limbs
                .iter()
                .position(|limb| limb.name == name)?;
            let arm = self.arms[limb]?;
            Some(self.frames.links[arm.shoulder].t)
        };
        let left = shoulder("left")?;
        let right = shoulder("right")?;
        let lateral = [left[0] - right[0], left[1] - right[1], 0.0];
        let width = lateral[0].hypot(lateral[1]);
        (width > 1e-6).then(|| lateral.map(|x| x / width))
    }

    fn controller_elbow(
        &mut self,
        limb: usize,
        arm: Arm,
        hand: usize,
        tool: Pose,
        leftward: [f64; 3],
        tuning: OutwardTuning,
    ) -> Option<([f64; 3], f64)> {
        let config = &self.config.limbs[limb];
        let outward = match config.name.as_str() {
            "left" => leftward,
            "right" => leftward.map(|x| -x),
            _ => return None,
        };
        let approach = tool.rotation.rotate(config.approach?);
        let links = &self.frames.links;
        let radius = elbow_direction(
            links[arm.shoulder].t,
            links[arm.elbow].t,
            links[arm.wrist].t,
        )
        .map_or(0.0, |(_, radius)| radius);
        let (direction, slack) = outward_elbow(approach, outward, radius, tuning);
        if tuning.motion_ramp_m <= 0.0 {
            return Some((direction, slack));
        }
        let engage = self.elbow_engage[hand].get_or_insert(ElbowEngage {
            position: tool.translation_m,
            approach,
            blend: 0.0,
        });
        let gain = engage.advance(tool.translation_m, approach, tuning.motion_ramp_m);
        let mixed = [0, 1, 2]
            .map(|k| ELBOW_PRIOR_DIRECTION[k] + gain * (direction[k] - ELBOW_PRIOR_DIRECTION[k]));
        let length = mixed.into_iter().map(|x| x * x).sum::<f64>().sqrt();
        let slack = ELBOW_PRIOR_SLACK_RAD + gain * (slack - ELBOW_PRIOR_SLACK_RAD);
        Some((mixed.map(|x| x / length), slack))
    }

    fn aim_elbows(&mut self, targets: &Targets, dt: f64) {
        let leftward = match self.elbow_preference {
            ElbowPreference::Hanging => None,
            ElbowPreference::Outward(tuning) => self.leftward().map(|left| (left, tuning)),
        };
        let blend = 1.0 - (-dt / ELBOW_FILTER_S).exp();
        let human = self.config.human_reach_m;
        for limb in 0..self.hand_of.len() {
            let Some(hand) = self.hand_of[limb] else {
                continue;
            };
            let kept = &mut self.operator_arms[hand];
            *kept = match (targets.tcp[hand], targets.arm[hand], *kept) {
                (Some(_), Some(given), _) => Some((given, 0.0)),
                (Some(_), None, Some((last, since))) if since + dt <= ARM_HOLD_S => {
                    Some((last, since + dt))
                }
                // No hand, or an arm gone longer than the hold.
                _ => None,
            };
            let kept = *kept;
            let Some(arm) = self.arms[limb] else {
                self.elbows[hand] = None;
                self.ik.set_elbow_aim(limb, None);
                self.ik.set_home_pull(limb, false);
                continue;
            };
            // The operator's elbow off their shoulder-wrist line, weighted past the deadband, is
            // followed exactly (no slack). With no operator arm known a driven hand's elbow hangs: [`ELBOW_PRIOR_WEIGHT`] past
            // [`ELBOW_PRIOR_SLACK_RAD`]. Only a known operator arm draws the arm home: the home
            // pull is 10-20x weaker toward Ready than the preferred posture, and with it on for
            // the prior the desk (local view) tracked 65 % worse and an engage at rest jerked 2x
            // its cap (refute of embodiments b0aff0e).
            let operator = kept
                .and_then(|(o, _)| elbow_direction(o.shoulder_m, o.elbow_m, o.wrist_m))
                .map(|(direction, radius)| (direction, elbow_weight(radius, human)))
                .filter(|(_, weight)| *weight > 0.0);
            let seen = match (targets.tcp[hand], kept, operator) {
                (_, _, Some((direction, weight))) => (direction, weight, 0.0),
                // An operator arm held straight, or within the deadband, ramps weight smoothly to
                // zero instead of snapping off in one tick; seed/keep weight 0.0 while `kept` is
                // active so bending out later or `ARM_HOLD_S` expiry into `ELBOW_PRIOR` also
                // ramps smoothly from zero.
                (_, Some(_), None) => {
                    if let Some((before, weighed, slacked)) = self.elbows[hand] {
                        let next_weight = weighed + blend * (0.0 - weighed);
                        if next_weight < 1e-3 {
                            self.elbows[hand] = Some((before, 0.0, slacked));
                            self.ik.set_elbow_aim(limb, None);
                            self.ik.set_home_pull(limb, true);
                            continue;
                        }
                        (before, 0.0, slacked)
                    } else {
                        self.elbows[hand] =
                            Some((ELBOW_PRIOR_DIRECTION, 0.0, ELBOW_PRIOR_SLACK_RAD));
                        self.ik.set_elbow_aim(limb, None);
                        self.ik.set_home_pull(limb, true);
                        continue;
                    }
                }
                (Some(tool), None, None) => {
                    let (direction, slack) = leftward
                        .filter(|_| targets.tool_speed[hand].is_none() && !targets.free_roll[hand])
                        .and_then(|(left, tuning)| {
                            self.controller_elbow(limb, arm, hand, tool, left, tuning)
                        })
                        .unwrap_or((ELBOW_PRIOR_DIRECTION, ELBOW_PRIOR_SLACK_RAD));
                    (direction, ELBOW_PRIOR_WEIGHT, slack)
                }
                // No hand: nothing to aim, and the limb is held as before.
                (None, None, None) => {
                    self.elbow_engage[hand] = None;
                    self.elbows[hand] = None;
                    self.ik.set_elbow_aim(limb, None);
                    self.ik.set_home_pull(limb, false);
                    continue;
                }
            };
            // Direction, weight and slack are low-passed together, so a hand changing between
            // the prior and the operator's elbow eases across rather than switching in a tick.
            let (direction, weight, slack) = seen;
            let filtered = match self.elbows[hand] {
                Some((_, weighed, _)) if weighed <= 1e-6 => (direction, blend * weight, slack),
                Some((before, weighed, slacked)) => {
                    // The gradient is proportional to weight * direction. Filter that vector
                    // so opposing readings first cancel and then pull toward the new side.
                    let mixed = [0, 1, 2].map(|k| {
                        let previous = weighed * before[k];
                        previous + blend * (weight * direction[k] - previous)
                    });
                    let magnitude = mixed.iter().map(|x| x * x).sum::<f64>().sqrt();
                    let unit = if magnitude > 0.0 {
                        mixed.map(|x| x / magnitude)
                    } else {
                        direction
                    };
                    (unit, magnitude, slacked + blend * (slack - slacked))
                }
                None => seen,
            };
            self.elbows[hand] = Some(filtered);
            let (direction, weight, slack_rad) = filtered;
            self.ik.set_elbow_aim(
                limb,
                Some(ElbowAim {
                    shoulder: arm.shoulder,
                    elbow: arm.elbow,
                    wrist: arm.wrist,
                    direction,
                    weight,
                    slack_rad,
                }),
            );
            self.ik.set_home_pull(limb, kept.is_some());
        }
    }

    /// Prefer outward, gripper-oriented elbows for controller-only bimanual following.
    /// A supplied operator arm takes precedence. Enable on an operator's solver only.
    /// This is off by default so each station and its matching preview can opt in together.
    pub fn set_outward_elbows(&mut self, enabled: bool) {
        self.elbow_preference = if enabled {
            ElbowPreference::Outward(CONTROLLER_ELBOW)
        } else {
            ElbowPreference::Hanging
        };
    }

    /// Whether each target passes its shaper ([`crate::shaper`], the default); `false` hands the
    /// solve the targets as given, with the filter's estimate of a hand's motion, as before the
    /// shaper: a measurement of the solve's own rules on scripted targets (a hand turning back in
    /// a tick, which the shaper takes jerk-limited). Every shaper starts afresh.
    pub fn set_target_shaping(&mut self, shaping: bool) {
        self.shaping = shaping;
        self.shapers = [ToolShaper::default(); MAX_HANDS];
        self.gaze = ToolShaper::default();
    }

    /// The filter an operator's tool targets pass (default [`OneEuro::TOOL`]); `None` passes
    /// them as given (a measurement of the filter itself). Each hand's filter starts afresh.
    pub fn set_input_filter(&mut self, filter: Option<OneEuro>) {
        self.input_filter = filter;
        self.filters = [PoseFilter::default(); MAX_HANDS];
    }

    /// Override the underlying IK solver's null-space smoothness weight.
    pub fn set_smoothness(&mut self, smoothness: f64) {
        self.ik.set_smoothness(smoothness);
    }

    /// The last step's targets as the solve took them: the operator's hands with their tremor
    /// filtered out. A ghost draws these to show what the robot follows.
    #[must_use]
    pub const fn taken(&self) -> &Targets {
        &self.taken
    }

    /// `targets` with each operator hand's tremor filtered out (see the module docs).
    fn filtered(&mut self, targets: &Targets, dt: f64) -> Targets {
        if dt.is_finite() && dt > 0.0 {
            self.clock_s += dt;
        }
        let sample_age = targets.age_s.filter(|a| a.is_finite() && *a >= 0.0);
        let lead = sample_age.map_or(0.0, |a| a.min(LEAD_MAX_S));
        let mut out = *targets;
        for (hand, filter) in self.filters.iter_mut().enumerate() {
            let rates = match (
                targets.tcp[hand],
                targets.tool_speed[hand],
                self.input_filter,
            ) {
                (Some(pose), None, Some(params)) => {
                    // Read on the sender's clock when the age is known: a sample held between
                    // arrivals, or bunched after a stall, is the same reading, not a hand that
                    // stopped and leapt (the filter's velocity, carried by the age, turned that
                    // into shake: 9 shiver windows to 4, `examples/trace.rs --network --age`). Past
                    // the station's horizon the age stops growing, so a stalled hand reads as
                    // one that stopped and its carry winds down.
                    let read_s = sample_age.map_or(self.clock_s, |a| self.clock_s - a);
                    let filtered = filter.filter(&params, read_s, pose);
                    let (v, turning) = filter.rates();
                    // Carried forward by the sample's age along the filtered motion: a raw
                    // two-sample velocity carries the tremor too, and over a 150 ms lead turned
                    // a still hand's 1.6 mm shake into 2.8-5.7 mm (`examples/trace.rs --network`).
                    let step = v.map(|x| x * lead);
                    let length = step.iter().map(|x| x * x).sum::<f64>().sqrt();
                    let shorten = if length > LEAD_MAX_M {
                        LEAD_MAX_M / length
                    } else {
                        1.0
                    };
                    let mut carried = filtered;
                    for k in 0..3 {
                        carried.translation_m[k] += step[k] * shorten;
                    }
                    let turn = turning.map(|w| w * lead);
                    let angle = turn.iter().map(|x| x * x).sum::<f64>().sqrt();
                    let turn = if angle > LEAD_MAX_RAD {
                        turn.map(|x| x * LEAD_MAX_RAD / angle)
                    } else {
                        turn
                    };
                    carried.rotation = sx_frames::Quaternion::from_matrix(
                        &sx_frames::rotation_vector_matrix(turn),
                    ) * carried.rotation;
                    out.tcp[hand] = Some(carried);
                    Some(targets.velocity[hand].unwrap_or((v, turning)))
                }
                // A person's hand unfiltered, or a program's goal: followed by the velocity the
                // caller gives (a goal's own path speed), if any.
                (Some(_), _, _) => {
                    filter.reset();
                    targets.velocity[hand]
                }
                (None, _, _) => {
                    filter.reset();
                    None
                }
            };
            // Where the hand is going, for its shaper to follow it.
            self.rates[hand] = rates;
        }
        self.taken = out;
        out
    }

    /// The config this solve was built from.
    #[must_use]
    pub const fn config(&self) -> &TeleopConfig {
        &self.config
    }

    /// The solver underneath.
    #[must_use]
    pub const fn ik(&self) -> &Ik {
        &self.ik
    }

    /// The description's joints, the order of every vector here.
    #[must_use]
    pub fn model(&self) -> &Model {
        self.ik.body().model()
    }

    /// Each hand's gripper, in [`Targets`] order.
    #[must_use]
    pub const fn grippers(&self) -> &[Option<Gripper>; MAX_HANDS] {
        &self.grippers
    }

    /// The hands' names, in [`Targets`] order ([`TeleopConfig::hands`]).
    #[must_use]
    pub fn hands(&self) -> &[String] {
        &self.hands
    }

    /// Each hand's gripper tool point at `q` (every axis, [`Teleop::model`] order), in
    /// [`Targets`] order; `None` for a hand this body has no limb for, or a `q` of the
    /// wrong width. What a [`Clutch`] takes hold with.
    pub fn tool_poses(&mut self, q: &[f64]) -> [Option<Pose>; MAX_HANDS] {
        let mut poses = [None; MAX_HANDS];
        if q.len() != self.q.len() {
            return poses;
        }
        self.ik.body().model().poses_into(q, &mut self.frames);
        for (limb, hand) in self.hand_of.iter().enumerate() {
            let Some(hand) = *hand else { continue };
            poses[hand] = Some(self.ik.body().frame(&self.frames, limb).pose());
        }
        poses
    }

    /// The longest one step may take ([`crate::Ik::set_deadline`]): for an evaluation that
    /// scores answers, not the clock of a loaded host.
    pub fn set_deadline(&mut self, budget: std::time::Duration) {
        self.ik.set_deadline(budget);
    }

    /// How far `joint`'s follower lags its command, seconds ([`Ik::set_follower_lag`]): a moving
    /// hand is followed to where it will be that much later. An unknown joint is ignored.
    pub fn set_follower_lag(&mut self, joint: &str, seconds: f64) {
        if let Some(axis) = self
            .ik
            .body()
            .model()
            .axes()
            .iter()
            .position(|a| a.name == joint)
        {
            self.ik.set_follower_lag(axis, seconds);
        }
    }

    /// The most `joint`'s acceleration may change, unit/s^3 ([`Ik::set_jerk_cap`]). An unknown
    /// joint is ignored.
    pub fn set_jerk_cap(&mut self, joint: &str, jerk: f64) {
        if let Some(axis) = self
            .ik
            .body()
            .model()
            .axes()
            .iter()
            .position(|a| a.name == joint)
        {
            self.ik.set_jerk_cap(axis, jerk);
        }
    }

    /// Engage: the next step seeds from the measured joints, starts from standing still and
    /// anchors posture there.
    pub fn reset(&mut self) {
        self.ik.reset();
        self.seed = true;
        self.filters = [PoseFilter::default(); MAX_HANDS];
        self.shapers = [ToolShaper::default(); MAX_HANDS];
        self.gaze = ToolShaper::default();
        self.gone_s = [0.0; MAX_HANDS];
        self.resting = [false; MAX_HANDS];
        self.gaze_gone_s = 0.0;
        self.gaze_resting = false;
        self.elbows = [None; MAX_HANDS];
        self.operator_arms = [None; MAX_HANDS];
        self.elbow_engage = [None; MAX_HANDS];
    }

    /// Whether a shaped target still has motion to bring to rest: a caller whose targets went
    /// (the operator let go, the intent went stale, a plan ended) keeps stepping with none until
    /// this is false, then holds; each limb is held as soon as it can be without a jolt. A stop at
    /// the jerk bound from 0.5 m/s takes about a quarter of a second.
    #[must_use]
    pub fn settling(&self) -> bool {
        self.shaping
            && (self.shapers.iter().any(ToolShaper::is_active)
                || self.resting.iter().any(|r| *r)
                || self.gaze.is_active()
                || self.gaze_resting)
    }

    /// Each hand's target as the solve last followed it, shaped ([`crate::shaper`]).
    #[must_use]
    pub fn shaped(&self) -> [Option<Pose>; MAX_HANDS] {
        self.shapers.map(|s| s.shaped().map(|s| s.pose))
    }

    /// Each hand's target shaped from where its tool stands ([`crate::shaper`]): `asked` holds
    /// the targets the solve then takes. A hand whose target went comes to rest.
    #[allow(clippy::too_many_lines)] // each hand: its hold, its aim, its bounds, its step
    fn shape(&mut self, targets: &Targets, asked: &mut Targets, available: &[bool], dt: f64) {
        if !self.shaping {
            *asked = *targets;
            for (limb, hand) in self.hand_of.iter().enumerate() {
                if let Some(hand) = *hand {
                    self.ik.set_target_velocity(limb, self.rates[hand]);
                }
            }
            return;
        }
        self.ik.body().model().poses_into(&self.q, &mut self.frames);
        // The limbs driven this tick, as the step will hold them: an axis moves only while every
        // limb it carries is (a torso carries both arms and the neck).
        let mut driven = 0_u64;
        let hands = (0..MAX_HANDS).any(|hand| {
            targets.tcp[hand].is_some() || self.shapers[hand].is_active() || self.resting[hand]
        });
        for (index, hand) in self.hand_of.iter().enumerate().take(64) {
            let on = match hand {
                Some(hand) => {
                    targets.tcp[*hand].is_some()
                        || self.shapers[*hand].is_active()
                        || self.resting[*hand]
                }
                None => {
                    Some(index) == self.head
                        && (targets.head.is_some()
                            || hands
                            || self.gaze.is_active()
                            || self.gaze_resting)
                }
            };
            if on {
                driven |= 1 << index;
            }
        }
        for (axis, moving) in self.shape_moving.iter_mut().enumerate() {
            *moving = available[axis]
                && !self.held[axis]
                && self.limbs_of[axis] != 0
                && self.limbs_of[axis] & !driven == 0;
        }
        let rho = self.ik.settings().orientation_m_per_rad;
        let damping = self.ik.settings().damping;
        for (limb, hand) in self.hand_of.iter().enumerate() {
            let Some(hand) = *hand else { continue };
            // Its target went: its joints come to rest each within its own caps (`Target::Rest`).
            if targets.tcp[hand].is_none() {
                let still = holds(
                    &self.ik,
                    limb,
                    &self.step.qdot,
                    &self.qdot_before,
                    &self.jerk,
                    dt,
                );
                come_to_rest(
                    &mut self.resting[hand],
                    &mut self.gone_s[hand],
                    &mut self.shapers[hand],
                    still,
                    dt,
                );
                asked.tcp[hand] = None;
                self.ik.set_target_velocity(limb, None);
                continue;
            }
            self.resting[hand] = false;
            self.gone_s[hand] = 0.0;
            let shaper = &mut self.shapers[hand];
            let Some(pose) = targets.tcp[hand] else {
                continue;
            };
            // Aimed where the target will be at the tick's end, along its own motion: the solve
            // once led a moving hand by a tick this way itself.
            let aim = Aim {
                pose: self.rates[hand].map_or(pose, |(v, w)| {
                    Shaped {
                        pose,
                        velocity: v,
                        turning: w,
                    }
                    .at(dt)
                }),
                motion: self.rates[hand],
                free_axis: targets.free_roll[hand]
                    .then_some(self.approach[limb])
                    .flatten()
                    .map(|axis| pose.rotation.rotate(axis)),
            };
            let body = self.ik.body();
            body.jacobian(&self.frames, limb, &mut self.jv, &mut self.jw);
            let caps = self.ik.caps();
            self.map.of_limb(
                &self.jv,
                &self.jw,
                &self.shape_axes[limb],
                &self.shape_moving,
                (&caps.speed, &caps.accel, &self.jerk),
                rho,
                damping,
            );
            if let Some(speed) = asked.tool_speed[hand] {
                self.map.at_most(speed.m_s, speed.rad_s);
            }
            let (frames, jw, qdot) = (&self.frames, &self.jw, &self.step.qdot);
            // Where the tool stands and how its last step turned it.
            let tool = || Shaped {
                pose: body.frame(frames, limb).pose(),
                velocity: [0.0; 3],
                turning: jw.iter().zip(qdot).fold([0.0; 3], |sum, (w, rate)| {
                    [0, 1, 2].map(|k| w[k].mul_add(*rate, sum[k]))
                }),
            };
            let next = shaper.step(tool, &aim, &self.map, dt);
            // The solve carries its target over the tick by the target's velocity: it is given
            // where the shaped target stands at the tick's start and arrives where it ends, so
            // the tool moves exactly as the shaped target does. Given the end, the tool landed a
            // tick on along the velocity, and the shaped target's jerk steps came through as
            // three times its jerk.
            asked.tcp[hand] = next.map(|s| s.at(-dt));
            self.ik
                .set_target_velocity(limb, next.map(|s| (s.velocity, s.turning)));
        }
    }

    /// Where the camera looks, shaped as a hand's target is: its look direction turned
    /// jerk-limited from where it looks now (a first look, a turn to the operator's gaze, a
    /// hand's engage). The direction is a rotation whose roll about the view is free, bounded
    /// through the camera's turn per joint with that roll taken out (the pointing the neck
    /// does). A look-at point bounded by each neck joint's own caps missed a program's 3 s
    /// settle on a slow neck (the six-joint SO-101 points with several at once); the solve's
    /// look-at carries no target velocity, so the neck still passes a wrist's jerk cap about 2x
    /// engaging (main: 13-20x, the look jumping), and feeding the turn forward made it worse.
    fn shape_gaze(&mut self, head: usize, dt: f64) {
        if !self.shaping {
            return;
        }
        let asked = match self.wanted[head] {
            Some(Target::LookAt { point_m }) => Some(point_m),
            _ => None,
        };
        // Its look went: the neck comes to rest as a hand does.
        if asked.is_none() {
            let still = holds(
                &self.ik,
                head,
                &self.step.qdot,
                &self.qdot_before,
                &self.jerk,
                dt,
            );
            come_to_rest(
                &mut self.gaze_resting,
                &mut self.gaze_gone_s,
                &mut self.gaze,
                still,
                dt,
            );
            self.ik.set_target_velocity(head, None);
            if self.gaze_resting {
                self.wanted[head] = Some(Target::Rest);
            }
            return;
        }
        self.gaze_resting = false;
        self.gaze_gone_s = 0.0;
        let body = self.ik.body();
        let Task::LookAt { forward } = body.limbs[head].task else {
            return;
        };
        let camera = body.frame(&self.frames, head);
        let unit = |v: [f64; 3]| {
            let n = v.iter().map(|x| x * x).sum::<f64>().sqrt();
            (n > 1e-12).then(|| v.map(|x| x / n))
        };
        let Some(local) = unit(forward) else { return };
        let ahead = [0, 1, 2].map(|k| (0..3).map(|j| camera.r[k][j] * local[j]).sum::<f64>());
        // The look's turn per joint as the solve's look-at rows take it: the camera's turn plus
        // the turn its own motion gives the line to the point it looks at, its roll about the
        // view held (the solve asks none). With the roll taken out and the camera's motion left
        // out, the solve moved the neck past the bounds the map gave (1.04x engaging again).
        body.jacobian(&self.frames, head, &mut self.jv, &mut self.jw);
        for (v, w) in self.jv.iter_mut().zip(self.jw.iter_mut()) {
            let line = [
                ahead[1] * v[2] - ahead[2] * v[1],
                ahead[2] * v[0] - ahead[0] * v[2],
                ahead[0] * v[1] - ahead[1] * v[0],
            ];
            for k in 0..3 {
                w[k] += line[k] / GAZE_DISTANCE_M;
            }
            *v = [0.0; 3];
        }
        let caps = self.ik.caps();
        self.map.of_limb(
            &self.jv,
            &self.jw,
            &self.shape_axes[head],
            &self.shape_moving,
            (&caps.speed, &caps.accel, &self.jerk),
            1.0,
            self.ik.settings().damping / self.ik.settings().orientation_m_per_rad.powi(2),
        );
        let start = Pose {
            translation_m: camera.t,
            rotation: Quaternion::from_matrix(&camera.r),
        };
        // The asked direction as the shaped orientation turned the least that lays its view
        // along it.
        let now = self.gaze.shaped().map_or(start, |s| s.pose);
        let aim = asked.and_then(|p| {
            let toward = unit([0, 1, 2].map(|k| p[k] - camera.t[k]))?;
            let looking = now.rotation.rotate(local);
            Some(Aim {
                pose: Pose {
                    translation_m: camera.t,
                    rotation: Quaternion::from_matrix(&sx_frames::rotation_vector_matrix(
                        least_turn(looking, toward),
                    )) * now.rotation,
                },
                motion: None,
                free_axis: Some(toward),
            })
        });
        let Some(aim) = aim else { return };
        let shaped = self.gaze.step(|| Shaped::still(start), &aim, &self.map, dt);
        self.wanted[head] = shaped.map(|s| {
            let look = s.pose.rotation.rotate(local);
            Target::LookAt {
                point_m: [0, 1, 2].map(|k| GAZE_DISTANCE_M.mul_add(look[k], camera.t[k])),
            }
        });
    }

    /// Each hand's target as the solve takes it: its whole pose, or with its roll free only
    /// its approach axis.
    fn want_hands(&mut self, targets: &Targets) -> Result<(), IkError> {
        for (limb, (slot, hand)) in self.wanted.iter_mut().zip(&self.hand_of).enumerate() {
            let Some(hand) = *hand else {
                *slot = None;
                continue;
            };
            *slot = match (targets.tcp[hand], targets.free_roll[hand]) {
                (None, _) if self.resting[hand] => Some(Target::Rest),
                (None, _) => None,
                (Some(p), false) => Some(Target::Pose(p)),
                (Some(p), true) => {
                    let axis = self.approach[limb]
                        .ok_or_else(|| IkError::Target(self.hands[hand].clone()))?;
                    Some(Target::Axis {
                        translation_m: p.translation_m,
                        axis,
                        toward: p.rotation.rotate(axis),
                    })
                }
            };
        }
        Ok(())
    }

    /// Each hand's tool speed for this step, held from where `reference` (the last command)
    /// puts the tool, not from where the reference was held back to; at engage (`seeded`)
    /// there is no last command, only the measurement.
    fn bound_tools(&mut self, reference: &[f64], targets: &Targets, seeded: bool) {
        let from_last = !seeded && targets.tool_speed.iter().any(Option::is_some);
        if from_last {
            self.ik
                .body()
                .model()
                .poses_into(reference, &mut self.frames);
        }
        for (limb, hand) in self.hand_of.iter().enumerate() {
            let speed = hand.and_then(|hand| targets.tool_speed[hand]);
            let from = speed
                .filter(|_| from_last)
                .map(|_| self.ik.body().frame(&self.frames, limb));
            self.ik.set_tool_speed(limb, speed, from);
        }
    }

    /// The reference the step integrates from: seeded from the measurement at engage, at the
    /// measurement for a joint that stalled there ([`STALL`]), and the last command otherwise,
    /// with the step's window within [`REFERENCE_GAP`] of the measurement for a joint the solve
    /// moves (clamped there for one it does not); and which joints do not follow.
    #[allow(clippy::too_many_lines)] // every axis's gap and stall rule, in one pass
    fn take_reference(
        &mut self,
        reference: &[f64],
        measured: &[Option<f64>],
        available: &[bool],
        targets: &Targets,
        seeded: bool,
        dt: f64,
    ) {
        // The limbs driven this tick: only their solved joints can stall (a finger is written
        // from a width, a held or unavailable joint is not moved, an idle arm is held).
        let mut driven = 0_u64;
        for (index, hand) in self.hand_of.iter().enumerate().take(64) {
            let asked = match hand {
                Some(hand) => targets.tcp[*hand].is_some(),
                // The camera turns while a hand is driven or the operator's head is given.
                None => {
                    Some(index) == self.head
                        && (targets.head.is_some() || targets.tcp.iter().any(Option::is_some))
                }
            };
            if asked {
                driven |= 1 << index;
            }
        }
        if seeded {
            self.stop.fill(None);
            self.leashed.fill(None);
            self.stall.fill(0.0);
        }
        let stall_s = STALL.as_secs_f64();
        // The gap and a stall are judged from the readings smoothed over STEADY_S: at 250 Hz and
        // faster a reading's noise of 1.5 mrad moved the gap's edge past the stall's tolerance
        // every few ticks, and a joint pushing a stop never stalled (embodiments#210).
        let blend = 1.0 - (-dt / STEADY_S.as_secs_f64()).exp();
        for (steady, reading) in self.steady.iter_mut().zip(measured) {
            *steady = match reading {
                Some(at) if at.is_finite() && !seeded && steady.is_finite() => {
                    *steady + blend * (at - *steady)
                }
                Some(at) if at.is_finite() => *at,
                _ => f64::NAN,
            };
        }
        for (axis, (slot, (sent, reading))) in self
            .q
            .iter_mut()
            .zip(reference.iter().zip(measured))
            .enumerate()
        {
            self.ik.set_window(axis, f64::NEG_INFINITY, f64::INFINITY);
            let window = self.window[axis].take();
            self.stuck[axis] = false;
            *slot = match reading {
                Some(at) if seeded => *at,
                // A reading that is not a number leaves the reference (as the old rule did,
                // and f64::clamp would panic on it).
                Some(raw) if raw.is_finite() && self.steady[axis].is_finite() => {
                    // The gap is kept from the reading; whether the joint pushes at it, and
                    // whether it comes nearer, from the smoothed one.
                    let raw = *raw;
                    let at = &self.steady[axis];
                    let lead = sent - at;
                    // Whether the last step ended on its window's edge. It starts the stall's
                    // clock; a noisy tick off the edge does not stop it while the smoothed
                    // reading stays at the gap (at 250 Hz and faster the acceleration cap keeps
                    // the step from following the edge's jitter, and a pushing joint never
                    // stalled). A joint is counted on to open no pair only on the edge.
                    let on_edge = window.is_some_and(|[low, high]| {
                        let near = STALL_STILL + 2.0 * READING_JITTER;
                        if *sent - raw > 0.0 {
                            *sent >= high - near
                        } else {
                            *sent <= low + near
                        }
                    });
                    let solved = available[axis]
                        && !self.held[axis]
                        && self.limbs_of[axis] != 0
                        && self.limbs_of[axis] & !driven == 0;
                    if !solved {
                        self.stall[axis] = 0.0;
                        self.stop[axis] = None;
                        self.leashed[axis] = None;
                    } else if self.stall[axis] == 0.0
                        && (on_edge
                            || (self.leashed[axis].is_some()
                                && lead.abs() >= REFERENCE_GAP - AT_THE_GAP))
                    {
                        // At the gap (the step ended on its window's edge, whatever the reading
                        // now: noise in it moves the gap, not the push): pushing on something,
                        // or only lagging? It stalls when the measurement comes no nearer for
                        // the gripper's stall time.
                        let push = lead.signum();
                        self.leashed[axis] = match self.leashed[axis] {
                            Some((from, since))
                                if (at - from) * push <= STALL_STILL + 2.0 * READING_JITTER =>
                            {
                                let since = since + dt;
                                // Never on a reading in doubt: it may be a glitch, and the hold
                                // is where the joint is taken to stand (a glitch on the stall's
                                // tick held the elbow 0.09 rad off its stop, #211 refute).
                                if since >= stall_s && self.refused[axis] == 0 {
                                    self.stall[axis] = push;
                                    self.asked_back[axis] = 0.0;
                                    self.hold[axis] = raw;
                                    None
                                } else {
                                    Some((from, since))
                                }
                            }
                            _ => Some((*at, 0.0)),
                        };
                    } else {
                        self.leashed[axis] = None;
                    }
                    // A stop it stalled on stays where it was until the joint is measured past
                    // it (never by two readings' jitter): released, it pushes the same stop
                    // again.
                    if self.stall[axis] != 0.0 {
                        self.stop[axis] = Some((self.hold[axis], self.stall[axis]));
                    } else if let Some((stop, push)) = self.stop[axis]
                        && (raw - stop) * push > STALL_STILL + 2.0 * READING_JITTER
                    {
                        self.stop[axis] = None;
                    }
                    // Not following: stalled, at the gap and come no nearer for a tick, or led
                    // past a stop it stalled on. Planned where it stands, never counted on to
                    // open a pair.
                    let past_stop = self.stop[axis]
                        .is_some_and(|(stop, push)| (sent - stop) * push > STALL_STILL);
                    if self.stall[axis] != 0.0
                        || past_stop
                        || (on_edge
                            && matches!(self.leashed[axis], Some((_, since)) if since > 0.0))
                    {
                        self.stuck[axis] = true;
                    }
                    if self.stall[axis] != 0.0 {
                        // Stalled: held stiff where it stood, pushing no further.
                        self.hold[axis]
                    } else if solved {
                        // Within the gap of its measurement by the step, not by moving the
                        // reference: a reference moved there skipped every pair the solve
                        // keeps clear (a lagging right arm's commands touched the left gripper,
                        // 2026-11-02).
                        self.ik
                            .set_window(axis, raw - REFERENCE_GAP, raw + REFERENCE_GAP);
                        self.window[axis] = Some([raw - REFERENCE_GAP, raw + REFERENCE_GAP]);
                        *sent
                    } else {
                        // Not moved by the solve this tick (held, idle): within the gap of
                        // where it is, as someone moving it takes it.
                        sent.clamp(raw - REFERENCE_GAP, raw + REFERENCE_GAP)
                    }
                }
                Some(_) | None => *sent,
            };
        }
    }

    /// The readings the solve takes: one that jumps further from the last trusted reading than
    /// the joint could move since ([`FOLLOWER_SPEED`] times its speed cap, and two readings'
    /// jitter) is taken as that reading again, for up to [`GLITCH_HOLD`]; a jump that lasts
    /// longer is real and taken. One bad reading moved the window by the gap and the measured
    /// speed by radians a second: an arm turned 70-140x its acceleration cap and a hand
    /// strayed 12-31 mm (embodiments#210).
    fn gate_readings(
        &mut self,
        reference: &[f64],
        measured: &[Option<f64>],
        gated: &mut [Option<f64>],
        seeded: bool,
        dt: f64,
    ) {
        let hold_ticks = (GLITCH_HOLD.as_secs_f64() / dt).ceil().max(1.0);
        for (axis, (out, reading)) in gated.iter_mut().zip(measured).enumerate() {
            let speed = self
                .ik
                .caps()
                .speed
                .get(axis)
                .copied()
                .unwrap_or(f64::INFINITY);
            let sent = reference[axis];
            let before = std::mem::replace(&mut self.reference_before[axis], sent);
            let trusted = &mut self.trusted[axis];
            let since_read = &mut self.since_read[axis];
            let refused = &mut self.refused[axis];
            let doubted = &mut self.doubted[axis];
            // How far the joint could have moved since it was last read: after a dropout, the
            // reading that catches up is news, not a glitch. (A station sends a stale reading
            // as missing; a joint at rest may read the same count every tick.)
            *since_read = since_read.saturating_add(1);
            *out = match reading {
                Some(at) if at.is_finite() => {
                    // Where a follower can be: toward its command by up to all of its lag, past
                    // it by a few of the command's own steps, or by the speed cap over a
                    // dropout; anything further waits for the next reading to confirm it.
                    let commanded = if before.is_finite() {
                        (sent - before).abs()
                    } else {
                        0.0
                    };
                    // Its lag only toward the command: a jump away from it (off a stop it
                    // pushes, by up to the gap) is no move a follower makes, and taken on the
                    // tick a stall fired it became the hold (embodiments#211 refute).
                    let toward = if trusted.is_finite() && (at - *trusted) * (sent - *trusted) > 0.0
                    {
                        (sent - *trusted).abs()
                    } else {
                        0.0
                    };
                    let missed = f64::from(since_read.saturating_sub(1) + *refused);
                    let reach = toward
                        + FOLLOWER_SPEED * commanded
                        + FOLLOWER_SPEED * speed * dt * missed
                        + GLITCH_FLOOR;
                    let step =
                        FOLLOWER_SPEED * speed * dt * f64::from(*since_read) + 2.0 * READING_JITTER;
                    *since_read = 0;
                    let jump = (at - *trusted).abs();
                    // A jump the next reading confirms is a move: it agrees with the doubted one,
                    // or goes on past it the same way (a joint shoved faster than its cap; held
                    // back until GLITCH_HOLD, it landed in one jump, 10,000x a cap). A glitch
                    // comes back.
                    let further = (at - *trusted) * (*doubted - *trusted) > 0.0
                        && (at - *trusted).abs() >= (*doubted - *trusted).abs() - step;
                    let confirmed = (at - *doubted).abs() <= step || further;
                    if seeded
                        || !trusted.is_finite()
                        || jump <= reach
                        || confirmed
                        || f64::from(*refused) >= hold_ticks
                    {
                        *trusted = *at;
                        *refused = 0;
                        *doubted = f64::NAN;
                        Some(*at)
                    } else {
                        *refused += 1;
                        *doubted = *at;
                        Some(*trusted)
                    }
                }
                Some(_) | None => *reading,
            };
        }
    }

    /// One tick. `reference` is what the solve last commanded (the page's ghost: its own last
    /// answer); `measured` each axis's fresh reading, `None` where it did not answer or there
    /// is none (a ghost); `available[i]` false for an axis that must stay where it is.
    ///
    /// # Errors
    ///
    /// [`IkError`] for vectors of the wrong length, a non-finite position or `dt`, and a free
    /// roll asked of a limb that declares no approach axis.
    #[allow(clippy::too_many_lines)] // one tick, in its order
    pub fn step(
        &mut self,
        reference: &[f64],
        measured: &[Option<f64>],
        available: &[bool],
        targets: &Targets,
        dt: f64,
    ) -> Result<&TeleopStep, IkError> {
        let width = self.q.len();
        for (given, expected) in [
            (reference.len(), width),
            (measured.len(), width),
            (available.len(), width),
        ] {
            if given != expected {
                return Err(IkError::Positions { expected, given });
            }
        }
        if !(dt.is_finite() && dt > 0.0) {
            return Err(IkError::Tick(dt));
        }
        // A target that is not a number is refused before it reaches the filter or the shaper,
        // as the solve refused it before them: one infinite target once refused every later step.
        let pose_finite = |p: &Pose| {
            p.translation_m.iter().all(|x| x.is_finite())
                && [p.rotation.x, p.rotation.y, p.rotation.z, p.rotation.w]
                    .iter()
                    .all(|x| x.is_finite())
        };
        for hand in 0..MAX_HANDS {
            if targets.tcp[hand].is_some_and(|p| !pose_finite(&p))
                || targets.gripper_width_m[hand].is_some_and(|w| !w.is_finite())
                || targets.arm[hand].is_some_and(|arm| !arm.finite())
            {
                return Err(IkError::Target(
                    self.hands
                        .get(hand)
                        .cloned()
                        .unwrap_or_else(|| format!("hand {hand}")),
                ));
            }
        }
        if targets.head.is_some_and(|p| !pose_finite(&p)) {
            return Err(IkError::Target(crate::HEAD.to_owned()));
        }
        // A motion that is not a number is no motion (as the solve took it before the shaper).
        let mut cleaned = *targets;
        for velocity in &mut cleaned.velocity {
            if velocity.is_some_and(|(v, w)| !v.iter().chain(&w).all(|x| x.is_finite())) {
                *velocity = None;
            }
        }
        let outward = matches!(self.elbow_preference, ElbowPreference::Outward(_));
        if !outward {
            self.aim_elbows(&cleaned, dt);
        }
        let targets = &cleaned;
        // Filtered once the step is taken: a refused step leaves the filter and `taken` as
        // they were.
        let targets = &self.filtered(targets, dt);
        let mut asked = *targets;
        if self.seed {
            self.shapers = [ToolShaper::default(); MAX_HANDS];
            self.resting = [false; MAX_HANDS];
            self.gaze = ToolShaper::default();
            self.gaze_resting = false;
        }
        // The reference, seeded from the measurement at engage and held within the gap of it.
        let seeded = self.seed;
        let mut gated = std::mem::take(&mut self.gated);
        self.gate_readings(reference, measured, &mut gated, seeded, dt);
        let measured = &gated[..];
        self.take_reference(reference, measured, available, &asked, seeded, dt);
        self.seed = false;
        self.shape(targets, &mut asked, available, dt);
        if outward {
            if !self.shaping {
                self.ik.body().model().poses_into(&self.q, &mut self.frames);
            }
            // Use the filtered gripper pose and the geometry the IK will solve.
            self.aim_elbows(targets, dt);
        }
        let targets = &asked;
        for (slot, (available, held)) in self
            .available
            .iter_mut()
            .zip(available.iter().zip(&self.held))
        {
            *slot = *available && !held;
        }
        self.want_hands(targets)?;
        if let Some(head) = self.head {
            self.wanted[head] = if let Some(gaze) = targets.head {
                self.ik.body().model().poses_into(&self.q, &mut self.frames);
                let camera = self.ik.body().frame(&self.frames, head);
                let forward = gaze.rotation.rotate([1.0, 0.0, 0.0]);
                Some(Target::LookAt {
                    point_m: [0, 1, 2].map(|k| GAZE_DISTANCE_M.mul_add(forward[k], camera.t[k])),
                })
            } else {
                self.ik.body().model().poses_into(&self.q, &mut self.frames);
                let camera = self.ik.body().frame(&self.frames, head).t;
                let mut sum = [0.0; 3];
                let mut bisector = [0.0; 3];
                let mut distance = 0.0;
                let mut count = 0.0;
                for pose in targets.tcp.iter().flatten() {
                    let to = [0, 1, 2].map(|k| pose.translation_m[k] - camera[k]);
                    let length = to.iter().map(|v| v * v).sum::<f64>().sqrt().max(1e-9);
                    for k in 0..3 {
                        sum[k] += pose.translation_m[k];
                        bisector[k] += to[k] / length;
                    }
                    distance += length;
                    count += 1.0;
                }
                let across = bisector.iter().map(|v| v * v).sum::<f64>().sqrt();
                (count > 0.0).then(|| Target::LookAt {
                    // Hands on opposite sides of the camera have no bisector: their midpoint.
                    point_m: if across > 1e-6 {
                        let reach = distance / count / across;
                        [0, 1, 2].map(|k| reach.mul_add(bisector[k], camera[k]))
                    } else {
                        sum.map(|total| total / count)
                    },
                })
            };
        }
        if let Some(head) = self.head {
            self.shape_gaze(head, dt);
        }
        let mut idle = 0_u64;
        for (index, wanted) in self.wanted.iter().enumerate().take(64) {
            if wanted.is_none() {
                idle |= 1 << index;
            }
        }
        for (avail, limbs) in self.available.iter_mut().zip(&self.limbs_of) {
            if limbs & idle != 0 {
                *avail = false;
            }
        }
        self.bound_tools(reference, targets, seeded);
        // A stalled joint stands where it stopped (its reference is there): the solve moves the
        // rest of the arm around it, and its own velocity is zero, so a release starts it from
        // rest within its caps.
        for (avail, push) in self.available.iter_mut().zip(&self.stall) {
            if *push != 0.0 {
                *avail = false;
            }
        }
        // Pairs are kept clear with a joint that does not follow where it stands, not where
        // its reference says: planned from the reference, a pair beside an elbow pushing a
        // stop was kept clear on a move the stop never let it make, and the right gripper
        // reaching for the left one touched it (2026-11-02).
        let set = self.ik.set_measured(measured, &self.stuck);
        self.gated = gated;
        set?;
        let solved = self.ik.step(&self.q, &self.available, &self.wanted, dt)?;
        self.qdot_before.copy_from_slice(&self.step.qdot);
        self.step.q.copy_from_slice(&solved.q);
        self.step.qdot.copy_from_slice(&solved.qdot);
        self.step.limbs.clone_from(&solved.limbs);
        self.step.solve = solved.solve;
        // It lets go once the targets have asked it back by STALL_RELEASE since they last asked
        // it on. A step's own move is no sign: one-way blocked, the solve left it a sliver
        // inside its block (1e-9 rad) whichever way the targets pressed, and releasing on that
        // pushed it into what stopped it again while the hand still asked that way
        // (embodiments#198).
        for (axis, (push, back)) in self.stall.iter_mut().zip(&mut self.asked_back).enumerate() {
            if *push != 0.0 {
                let on = self.ik.asked(axis) * *push;
                *back = if on >= 0.0 { 0.0 } else { *back - on };
                if *back > STALL_RELEASE {
                    *push = 0.0;
                }
            }
            self.step.stalled[axis] = *push != 0.0;
        }
        for (gripper, width) in self.grippers.iter().zip(targets.gripper_width_m) {
            if let (Some(gripper), Some(width)) = (gripper, width) {
                gripper.write(width, &mut self.step.q);
                for &(axis, _, _) in &gripper.fingers {
                    self.step.qdot[axis] = 0.0;
                }
            }
        }
        Ok(&self.step)
    }
}

#[cfg(test)]
mod hand_tests {
    use super::{
        CONTROLLER_ELBOW, ELBOW_PRIOR_DIRECTION, ELBOW_PRIOR_SLACK_RAD, hand_of_side, outward_elbow,
    };

    #[test]
    fn stationary_tool_and_roll_do_not_activate_outward_aim() {
        let mut engage = super::ElbowEngage {
            position: [0.0; 3],
            approach: [1.0, 0.0, 0.0],
            blend: 0.0,
        };
        let forward = [1.0, 0.0, 0.0];
        let ramp = CONTROLLER_ELBOW.motion_ramp_m;
        assert!(engage.advance([0.0; 3], forward, ramp).abs() < 1e-12);
        assert!((engage.advance([0.5 * ramp, 0.0, 0.0], forward, ramp) - 0.5).abs() < 1e-12);
        assert!((engage.advance([0.0; 3], forward, ramp) - 0.5).abs() < 1e-12);
        assert!((engage.advance([0.0; 3], [0.0, 1.0, 0.0], ramp) - 1.0).abs() < 1e-12);
    }

    #[test]
    fn inward_approach_flares_the_elbow_and_a_straight_arm_uses_the_hanging_prior() {
        let left = [0.0, 1.0, 0.0];
        let right = [0.0, -1.0, 0.0];
        let (left_inward, _) = outward_elbow(right, left, 0.12, CONTROLLER_ELBOW);
        let (left_outward, _) = outward_elbow(left, left, 0.12, CONTROLLER_ELBOW);
        let (right_inward, _) = outward_elbow(left, right, 0.12, CONTROLLER_ELBOW);
        assert!(left_inward[1] > left_outward[1]);
        assert!((left_inward[1] + right_inward[1]).abs() < 1e-12);
        let (straight, slack) = outward_elbow(right, left, 0.0, CONTROLLER_ELBOW);
        for (component, down) in straight.into_iter().zip(ELBOW_PRIOR_DIRECTION) {
            assert!((component - down).abs() < 1e-12);
        }
        assert!((slack - ELBOW_PRIOR_SLACK_RAD).abs() < 1e-12);
    }

    /// Each operator hand drives the body's hand of its side; a single unsided arm is the right
    /// hand's; nothing else maps.
    #[test]
    fn an_operators_side_drives_the_bodys_hand_of_that_side() {
        let two = ["left".to_owned(), "right".to_owned()];
        assert_eq!(hand_of_side(&two, "left"), Some(0));
        assert_eq!(hand_of_side(&two, "right"), Some(1));
        let one = ["gripper".to_owned()];
        assert_eq!(hand_of_side(&one, "right"), Some(0));
        assert_eq!(hand_of_side(&one, "left"), None);
        assert_eq!(hand_of_side(&one, "gripper"), Some(0));
        let left_only = ["left".to_owned()];
        assert_eq!(hand_of_side(&left_only, "right"), None);
    }
}
