//! Attended local peer of the Bimanual Arm actor. The sole owner of the native
//! controller keeps ticking even if the operator window or learner disappears.
use super::{Action, Axis, Controller, Mode, Operator, Phase, Sample, Session, Target};
use nix::time::{ClockId, clock_gettime};
use prost::Message;
use std::io::{self, Read, Write};
use std::os::unix::{fs::MetadataExt, net::UnixDatagram};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{TryRecvError, sync_channel};
use std::time::{Duration, Instant};
use sx_embodiment_drivers::{ActuatorChain, CommandRange, guidance::GuidanceProfile};

#[allow(dead_code, clippy::doc_markdown, clippy::trivially_copy_pass_by_ref)] // TickRecord is consumed by the Python journal.
mod wire {
    include!(concat!(env!("OUT_DIR"), "/allisa.native.rs"));
}
use wire::{Intent, Observation, Response, State};

// The deployed learner sends one endpoint every two native ticks (26 ms).
const PERIOD: Duration = Duration::from_millis(13);
const IDLE_HOLD_REPLY_WINDOW: Duration = Duration::from_millis(3);
const ENDPOINT_TICKS: u32 = 2;
// Hold refreshes feedback during the drain. The next published observation
// starts a new exchange if the outstanding reply never arrives.
const RESET_DRAIN: Duration = Duration::from_millis(100);
// A late policy goal is discarded after braking into Hold.
const POLICY_DRAIN: Duration = Duration::from_millis(200);
// Extra cycles allowed for a missing hand-guidance response.
const REPLY_WAITS: u32 = 10;
// Existing native endpoint tracking limits in radians and metres per finger.
const ARM_TRACKING: f64 = 0.5;

const JAW_TRACKING: f64 = 0.06;
const WIDTH: usize = 16;
const ORDER: [&str; WIDTH] = [
    "left_shoulder_pitch_joint",
    "left_shoulder_roll_joint",
    "left_upper_arm_yaw_joint",
    "left_elbow_pitch_joint",
    "left_forearm_yaw_joint",
    "left_wrist_pitch_joint",
    "left_wrist_roll_joint",
    "left_gripper_joint1",
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_upper_arm_yaw_joint",
    "right_elbow_pitch_joint",
    "right_forearm_yaw_joint",
    "right_wrist_pitch_joint",
    "right_wrist_roll_joint",
    "right_gripper_joint1",
];

fn err(e: impl std::fmt::Display) -> String {
    e.to_string()
}

pub(super) const REVIEW_CONFIG: &str =
    "056a8491ec906e73ac4bc1edf39abbb0447b8ba587b553d23382b6e9c92debbe";
use sx_embodiment_bodies::b601_jaw::REVIEW_BODY;

// J4 travel changed. The original calibration evidence still names its measured parent.
const ACTIVE_BODY: &str = "fb2c31c03f44983e2a8913f36f76076fd99ac430b3bcbf2fcb7e279c53a5bf9e";
const ACTIVE_CONFIG: &str = "5e1ab25cc145a3771b344ecd6f515d6aa986627a90e7ebd4bf5b282869e8dafd";
const REVIEW_DESCRIPTION: &str = "d9bcbd286755842477c42deb83d9e1760e24dcd11924d23b59f481da3cbb94b3";
const REVIEW_DRIVE: &str = "6bcd1dd0a8b56a0699edf3e7ddbf921be8f95753fa1b1cecf74c2f4dd9977460";
const REVIEW_MAPPING: &str = "24282f2646536ee880d8d3028cda340278a13d9561ff11ce0007f5ac10315422";
const TOWEL_CHECKPOINT: &str = "ca208aff5afa83d4f8f7d73ce09b9a79239f33ae652c283dffbe5c20047f0217";

#[derive(serde::Deserialize)]
struct Jaw {
    closed_mm_per_finger: f64,
    open_mm_per_finger: f64,
    observed_physical_gap_mm: f64,
    declared_full_travel_mm: [f64; 2],
}

#[derive(serde::Deserialize)]
struct GapFit {
    configuration_sha256: String,
    description_sha256: String,
    tool_chain: String,
    sides: std::collections::BTreeMap<String, Jaw>,
}
#[derive(serde::Deserialize)]
struct Calibration {
    release_sha256: String,
    checkpoint_sha256: String,
    resolution: u32,
    drive_sha256: String,
    model_to_can1_j2_rad: f64,
    mapping_sha256: String,
    pack: serde_json::Value,
    gap_fit: GapFit,
}

fn hash(bytes: &[u8]) -> String {
    use sha2::{Digest, Sha256};
    format!("{:x}", Sha256::digest(bytes))
}

fn calibration_bytes(path: &Path) -> Result<Vec<u8>, String> {
    let owner = nix::unistd::geteuid().as_raw();
    let meta = path
        .symlink_metadata()
        .map_err(|e| format!("physical measurements missing at {}: {e}", path.display()))?;
    if !meta.is_file()
        || ![0, owner].contains(&meta.uid())
        || meta.mode() & 0o022 != 0
        || path.canonicalize().map_err(err)? != path
        || meta.len() == 0
    {
        return Err("invalid local calibration file or permissions".into());
    }
    std::fs::read(path).map_err(err)
}

fn inherited_exclusive(path: &Path) -> Result<(), String> {
    let expected = path.symlink_metadata().map_err(err)?;
    if !expected.is_file() {
        return Err("invalid station lock".into());
    }
    for fd in std::fs::read_dir("/proc/self/fd").map_err(err)?.flatten() {
        let Ok(m) = fd.path().metadata() else {
            continue;
        };
        if m.ino() != expected.ino() || m.dev() != expected.dev() {
            continue;
        }
        let info = std::fs::read_to_string(Path::new("/proc/self/fdinfo").join(fd.file_name()))
            .map_err(err)?;
        for line in info.lines().filter(|l| l.starts_with("lock:")) {
            let fields = line.split_whitespace().collect::<Vec<_>>();
            if fields.get(2..5) == Some(&["FLOCK", "ADVISORY", "WRITE"][..]) {
                return Ok(());
            }
        }
    }
    Err(format!(
        "missing exclusive inherited lock {}",
        path.display()
    ))
}

const GEOMETRY: &str = "acecb0ffe0e98e1b23b46f668402689345e1732f42c36049384e99e7900ecb51";

fn calibration_id() -> Result<String, String> {
    let base = std::env::var_os("SX_LI_COMMISSIONING")
        .map(PathBuf::from)
        .filter(|dir| dir.is_absolute())
        .ok_or("SX_LI_COMMISSIONING must name an absolute directory")?;
    let data = calibration_bytes(&base.join("calibration.json"))?;
    let calibration: Calibration = serde_json::from_slice(&data).map_err(err)?;
    let manifest = hash(&std::fs::read(base.join("SHA256SUMS")).map_err(err)?);
    // A named learner owns its evolving weights. The hardware calibration stays fixed.
    let weights = match std::env::var_os("SX_LI_WEIGHTS").filter(|path| !path.is_empty()) {
        Some(model) => Some(hash(&std::fs::read(model).map_err(err)?)),
        None if std::env::var_os("SX_LI_RUN").is_some_and(|run| !run.is_empty()) => None,
        None => return Err("Supply a named run or the frozen towel checkpoint".into()),
    };
    let mapping = std::fs::read(base.join("coordinates.json")).map_err(err)?;
    check_reviewed_trial(&calibration, &manifest, weights.as_deref(), &mapping)?;
    Ok(hash(&data))
}
#[allow(clippy::float_cmp)] // The measured reference values must match exactly.
fn check_reviewed_trial(
    calibration: &Calibration,
    release: &str,
    weights: Option<&str>,
    mapping: &[u8],
) -> Result<(), String> {
    // This joint-space trial binds the exact measured profile. Live feedback and the
    // operator's Engage/Start remain in the controller path.
    let fit = &calibration.gap_fit;
    let axes: serde_json::Value = serde_json::from_slice(mapping).map_err(err)?;
    let binding = sx_embodiment_bodies::registered_body(ACTIVE_BODY).map_err(err)?;
    if calibration.resolution != 256
        || calibration.release_sha256 != release
        || calibration.drive_sha256 != REVIEW_DRIVE
        || calibration.checkpoint_sha256 != TOWEL_CHECKPOINT
        || weights.is_some_and(|digest| digest != TOWEL_CHECKPOINT)
        || calibration.mapping_sha256 != REVIEW_MAPPING
        || hash(mapping) != REVIEW_MAPPING
        || axes[1]["joint"] != ORDER[1]
        || axes[1]["offset"].as_f64() != Some(calibration.model_to_can1_j2_rad)
        || fit.configuration_sha256 != REVIEW_CONFIG
        || fit.description_sha256 != REVIEW_DESCRIPTION
        || fit.tool_chain != GEOMETRY
        || binding
            .tool_chain(ACTIVE_BODY)
            .is_some_and(|chain| chain != GEOMETRY)
        || calibration.pack["urdf_sha256"] != REVIEW_DESCRIPTION
        || calibration.pack["embodiment_digest"] != REVIEW_BODY
        || fit.sides.len() != 2
        || !["left", "right"].iter().all(|side| {
            fit.sides.get(*side).is_some_and(|jaw| {
                jaw.closed_mm_per_finger == 0.0
                    && jaw.open_mm_per_finger == 50.0
                    && jaw.observed_physical_gap_mm == 100.0
                    && jaw.declared_full_travel_mm == [0.0, 100.0]
            })
        })
    {
        return Err(
            "Towel trial requires the exact reviewed B601 calibration and checkpoint".into(),
        );
    }
    Ok(())
}

/// Verify the commissioned configuration and, for motion, inherited ownership.
///
/// # Errors
/// Returns a mismatch, invalid session, or missing commissioning evidence.
pub fn validate(
    config: &str,
    embodiment: &str,
    root: &Path,
    check: bool,
    demonstration: bool,
) -> Result<(), String> {
    use std::os::unix::fs::FileTypeExt;
    let reviewed_trial = config == ACTIVE_CONFIG && embodiment == ACTIVE_BODY;
    if reviewed_trial {
        if demonstration {
            let reason = "Supply the frozen towel checkpoint for this joint-space trial";
            if check {
                println!("Motion unavailable. {reason}.");
                println!("Joint configuration matched for read-only checks.");
                return Ok(());
            }
            return Err(reason.into());
        }
    } else {
        return Err(format!("unexpected controller configuration {config}"));
    }
    sx_embodiment_bodies::registered_body(embodiment).map_err(err)?;
    if check {
        match calibration_id() {
            Ok(digest) if demonstration => println!("Joint demonstration checks matched. {digest}"),
            Ok(digest) => println!("Joint policy checks matched. {digest}"),
            Err(reason) => println!("Motion unavailable. {reason}"),
        }
    } else {
        let digest = calibration_id()?;
        inherited_exclusive(Path::new("/run/lock/sx-station-session.lock"))?;
        inherited_exclusive(Path::new("/var/lib/sx-pod/device-owner.lock"))?;
        let meta = root.symlink_metadata().map_err(err)?;
        let peer = root.join("actor").symlink_metadata().map_err(err)?;
        if !meta.is_dir()
            || meta.mode() & 0o077 != 0
            || meta.uid() == 0
            || meta.uid() != nix::unistd::geteuid().as_raw()
            || root.canonicalize().map_err(err)? != root
            || peer.uid() != meta.uid()
            || !peer.file_type().is_socket()
            || std::fs::read_to_string(root.join("calibration.sha256")).map_err(err)? != digest
        {
            return Err("private active operator session and matching calibration required".into());
        }
    }
    Ok(())
}

/// Resolve policy columns in the learner's joint order.
///
/// # Errors
/// Rejects missing axes, layout or guidance.
pub fn axes<C: ActuatorChain>(
    body: &C,
    ranges: Option<&[CommandRange]>,
    guidance: Option<&GuidanceProfile>,
) -> Result<Vec<Axis>, String> {
    let ranges = ranges.ok_or("missing assignment")?;
    let guidance = guidance.ok_or("missing guidance")?;
    ORDER
        .into_iter()
        .map(|joint| {
            let i = body
                .axes()
                .iter()
                .position(|a| a.joint == joint)
                .ok_or("absent axis")?;
            let jaw = body.axes()[i].gripper;
            if jaw != joint.ends_with("_gripper_joint1") {
                return Err("wrong axis kind".into());
            }
            guidance
                .joint_settings(joint)
                .ok_or("missing joint guidance")?;
            let range = ranges[i];
            Ok(Axis {
                joint: joint.into(),
                range,
                tracking: if jaw { JAW_TRACKING } else { ARM_TRACKING },
                jaw: body.axes()[i].is_b601_jaw().then(|| body.axes()[i].clone()),
            })
        })
        .collect()
}

fn measured_ns(at: Instant) -> Result<u64, String> {
    let clock = clock_gettime(ClockId::CLOCK_MONOTONIC).map_err(err)?;
    let now = Duration::new(
        clock.tv_sec().try_into().map_err(err)?,
        clock.tv_nsec().try_into().map_err(err)?,
    );
    u64::try_from(now.saturating_sub(at.elapsed()).as_nanos()).map_err(err)
}

// One 50 Hz endpoint, no pipeline of future setpoints. Each 100 Hz correction
// consumes the ticket of a different measured sample. No extension on silence.
#[derive(Default)]
struct Segment {
    reset_target: bool,
    goal: [f64; WIDTH],
    previous_endpoint: Option<[f64; WIDTH]>,
    left: u32,
    last: Option<Instant>,
}
impl Segment {
    fn point(
        &mut self,
        goal: &[f64],
        q: &[f64],
        axes: &[super::Column],
        at: Instant,
    ) -> Result<[f64; WIDTH], String> {
        if self.last.is_some_and(|prev| at <= prev) {
            return Err("repeated substep feedback".into());
        }
        self.last = Some(at);
        if self.left == 0 {
            self.goal = goal.try_into().map_err(|_| "missing 50 Hz target")?;
            self.left = ENDPOINT_TICKS;
        } else if !goal.is_empty() {
            return Err("overlapping 50 Hz target".into());
        }
        if q.len() != WIDTH {
            return Err("wrong feedback width".into());
        }
        let mut point = [0.; WIDTH];
        for (i, col) in axes.iter().enumerate() {
            let measured = q[i];
            // A goal past a travel limit is held at the limit, and a reading past it is
            // not a fault (li-v17.47). A non-finite goal still fails through `delta`.
            self.goal[i] = self.goal[i].clamp(col.axis.range.lower, col.axis.range.upper);
            let delta = self.goal[i] - measured;
            if !delta.is_finite() || delta.abs() > col.axis.tracking {
                return Err(format!(
                    "{} endpoint outside tracking or range",
                    col.axis.joint
                ));
            }
            // Spread a streamed goal across the two ticks. Start from the last
            // endpoint, or measured position after entering the stream.
            let range = col.axis.range;
            point[i] = if self.left == 1 || self.reset_target {
                self.goal[i]
            } else {
                let start = self.previous_endpoint.as_ref().map_or(measured, |q| q[i]);
                let start = start.clamp(range.lower, range.upper);
                start + (self.goal[i] - start) / f64::from(ENDPOINT_TICKS)
            };
            if (point[i] - measured).abs() > col.axis.tracking {
                return Err(format!("{} substep outside tracking range", col.axis.joint));
            }
        }
        if self.left == 1 {
            *self = Self {
                last: Some(at),
                previous_endpoint: Some(self.goal),
                ..Self::default()
            };
        } else {
            self.left -= 1;
        }
        Ok(point)
    }
}

fn state<C: ActuatorChain>(s: &Session<C>) -> State {
    match s.phase {
        Phase::Idle if s.control.mode() == Mode::Disarmed => State::Disarmed,
        Phase::Idle if s.control.policy_start_ready() => State::Ready,
        Phase::Idle => State::Hold,
        Phase::Waiting => State::Waiting,
        Phase::Running => State::Policy,
        Phase::TakingOver => State::Settling,
        Phase::Teaching => State::Guiding,
        Phase::Returning => State::Returning,
        Phase::Stopped => State::Stopped,
    }
}

/// One late cycle in motion passes. A second in a row stops (li-v17.63, operator request).
fn stops_on_overrun(moving: bool, previous_overran: bool) -> bool {
    moving && previous_overran
}

fn ms(d: Duration) -> f64 {
    d.as_secs_f64() * 1e3
}

fn can_wait(phase: Phase, resetting: bool, waits: u32) -> bool {
    // Idle, waiting and takeover can keep refreshing Hold without a target.
    // Hand guidance and running resets have bounded waits.
    matches!(phase, Phase::Idle | Phase::Waiting | Phase::TakingOver)
        || (phase == Phase::Teaching && waits < REPLY_WAITS)
        || (resetting && matches!(phase, Phase::Waiting | Phase::Running) && waits == 0)
}

/// A missing policy reply initiates Hold. Reset has its own drain path.
fn policy_reply_late(phase: Phase, resetting: bool, has_reply: bool) -> bool {
    phase == Phase::Running && !resetting && !has_reply
}

/// What the operator chose on the tick whose policy reply was late: Space, Enter and Backspace
/// are applied once the arms are held, because Python has already acted on them. A late
/// target is discarded once the controller has begun holding.
fn policy_late_reply_applies(intent: Intent) -> bool {
    matches!(intent, Intent::Take | Intent::Pause | Intent::Finish)
}

fn read_response(
    sock: &UnixDatagram,
    tick: u64,
    allow_wait: bool,
) -> Result<Option<Response>, String> {
    let mut bytes = [0u8; 1024];
    let n = match sock.recv(&mut bytes) {
        Ok(n) => n,
        Err(e) if allow_wait && e.kind() == io::ErrorKind::WouldBlock => return Ok(None),
        Err(e) => return Err(format!("missing operator frame {tick}: {e}")),
    };
    let reply = Response::decode(&bytes[..n]).map_err(err)?;
    if n == bytes.len()
        || reply.tick != tick
        || (reply.reset_target
            && reply.intent() != Intent::Start
            && (reply.intent() != Intent::Track || reply.goal.len() != WIDTH))
        || (reply.intent() != Intent::Track && !reply.goal.is_empty())
    {
        return Err("unsolicited, stale or ambiguous operator response".into());
    }
    Ok(Some(reply))
}

/// A reset reply that is still missing after the extra cycle holds the arms and drains it.
/// A reply that arrives is applied however late it is.
fn reset_needs_hold(response: Option<&Response>, waited: bool) -> bool {
    response.is_none() && waited
}

fn next_dispatch_after_publish(
    scheduled: Instant,
    published: Instant,
    phase: Phase,
    mode: Mode,
) -> Instant {
    if matches!(phase, Phase::Idle | Phase::Waiting) && mode == Mode::Hold {
        // A powered Hold read and refresh can consume most of its slot.
        // Leave the local operator peer a short reply window once it can
        // actually see the observation. Priming holds the arm with no goal
        // issued. Never use this for policy or Teach.
        scheduled.max(published + IDLE_HOLD_REPLY_WINDOW)
    } else {
        scheduled
    }
}

fn admits_operator_intent(demonstration: bool, intent: Intent) -> bool {
    !demonstration || !matches!(intent, Intent::Track | Intent::Return)
}

fn stop_while_disarmed(mode: Mode, intent: Intent) -> bool {
    mode == Mode::Disarmed && intent == Intent::Stop
}

fn advance<C: ActuatorChain>(
    session: &mut Session<C>,
    prior: &Sample,
    obs: &Observation,
    response: &Response,
    segment: &mut Segment,
) -> Result<Sample, String> {
    let phase = obs.state();
    let intent = response.intent();
    if intent != Intent::Track {
        *segment = Segment::default();
    }
    let op = match (phase, intent) {
        (_, Intent::Stop) => Some(Operator::Stop),
        (State::Disarmed, Intent::Engage) => Some(Operator::Engage),
        (State::Ready, Intent::Start) => Some(Operator::Start),
        (State::Policy | State::Waiting | State::Returning, Intent::Take) => Some(Operator::Toggle),
        (State::Guiding, Intent::Return) if obs.stationary => Some(Operator::Toggle),
        (State::Waiting | State::Policy, Intent::Pause)
        | (State::Waiting | State::Policy | State::Guiding, Intent::Finish)
            if phase != State::Guiding || obs.stationary =>
        {
            return session.hold(if intent == Intent::Pause {
                Phase::Waiting
            } else {
                Phase::Idle
            });
        }
        (State::Policy | State::Waiting, Intent::Track) => {
            let ticket = prior.ticket.ok_or("no valid feedback ticket")?;
            if segment.left == 0 {
                segment.reset_target = response.reset_target;
            }
            let positions = segment.point(
                &response.goal,
                &obs.position,
                &session.demand.columns,
                ticket.measured,
            )?;
            return session.tick(
                None,
                Some(Target {
                    ticket,
                    positions: &positions,
                }),
            );
        }
        (
            State::Disarmed
            | State::Ready
            | State::Hold
            | State::Waiting
            | State::Settling
            | State::Guiding
            | State::Returning,
            Intent::Observe,
        ) => None,
        _ => return Err(format!("invalid {intent:?} in {phase:?}")),
    };
    session.tick(op, None)
}

/// Which joint's feedback was oldest at each publish, reported when a session stops.
#[derive(Default)]
struct FeedbackAge {
    ticks: u64,
    over: u64,
    max: Duration,
    max_at: usize,
    oldest_over: [u64; WIDTH],
}

impl FeedbackAge {
    const SLOW: Duration = Duration::from_millis(7);

    fn record<C: ActuatorChain>(&mut self, s: &Session<C>, sample: &Sample) {
        let mut oldest = (sample.snapshot.measured_at, WIDTH);
        for (k, col) in s.demand.columns.iter().enumerate() {
            if let Some(at) = s.control.policy_observed(col.index)
                && at < oldest.0
            {
                oldest = (at, k);
            }
        }
        let age = oldest.0.elapsed();
        self.ticks += 1;
        if age > self.max {
            self.max = age;
            self.max_at = oldest.1;
        }
        if age > Self::SLOW {
            self.over += 1;
            if oldest.1 < WIDTH {
                self.oldest_over[oldest.1] += 1;
            }
        }
    }

    fn report(&self) -> String {
        let name = |k: usize| ORDER.get(k).copied().unwrap_or("batch");
        let mut by_joint: Vec<_> = self
            .oldest_over
            .iter()
            .enumerate()
            .filter(|(_, n)| **n > 0)
            .collect();
        by_joint.sort_by_key(|(_, n)| std::cmp::Reverse(**n));
        let top: Vec<_> = by_joint
            .iter()
            .take(4)
            .map(|(k, n)| format!("{}={n}", name(*k)))
            .collect();
        format!(
            "Feedback age: max {:.1} ms ({}); over {} ms on {} of {} ticks; oldest then: {}",
            self.max.as_secs_f64() * 1e3,
            name(self.max_at),
            Self::SLOW.as_millis(),
            self.over,
            self.ticks,
            if top.is_empty() {
                "none".to_string()
            } else {
                top.join(", ")
            },
        )
    }
}

fn publish<C: ActuatorChain>(
    s: &Session<C>,
    sample: &Sample,
    map: &[usize],
    tick: u64,
    sock: &UnixDatagram,
) -> Result<Observation, String> {
    let snap = &sample.snapshot;
    let mut oldest = snap.measured_at;
    for col in &s.demand.columns {
        oldest = oldest.min(
            s.control
                .policy_observed(col.index)
                .ok_or("missing native position")?,
        );
    }
    let diag = s.control.diagnostics();
    let effort = s.control.recording_effort();
    let mut obs = Observation {
        tick,
        state: state(s) as i32,
        measured_ns: measured_ns(oldest)?,
        stationary: s.control.policy_stationary(),
        ..Observation::default()
    };
    for (k, &i) in map.iter().enumerate() {
        let (q, v) = (snap.position[i], snap.velocity[i]);
        if !q.is_finite() || !v.is_finite() {
            return Err(format!("{} invalid measured state", ORDER[k]));
        }
        // A hand can push a joint a little past its travel limit against the teach wall.
        // Report the limit and carry on (operator request, li-v17.47): it is not a stop.
        let range = &s.demand.columns[k].axis.range;
        let q = q.clamp(range.lower, range.upper);
        obs.position.push(q);
        obs.velocity.push(v);
        // In Teach, use the same stationary decision as the native Hold transition.
        if obs.state() != State::Guiding && k % 8 == 7 && v.abs() > 0.005 {
            obs.stationary = false;
        }
        if let Some(t) = diag[i].position_target_rad {
            obs.requested.push(t);
        }
        if let Some(e) = effort[i] {
            obs.effort.push(e);
        }
    }
    if obs.effort.len() != WIDTH {
        obs.effort.clear();
    }
    if obs.requested.len() != WIDTH {
        obs.requested.clear();
    }
    if tick == 1 {
        obs.joints = ORDER.map(str::to_owned).to_vec();
    }
    sock.send(&obs.encode_to_vec()).map_err(err)?;
    Ok(obs)
}

#[derive(Default)]
struct ReleaseKey {
    after: Option<Instant>,
    matched: usize,
}
impl ReleaseKey {
    fn accept(&mut self, code: &[u8], at: Instant, key: u8) -> bool {
        if self.after.is_none_or(|t| t >= at)
            || at.elapsed() > Duration::from_secs(1)
            || code.get(self.matched) != Some(&key)
        {
            self.matched = 0;
            return false;
        }
        self.matched += 1;
        if self.matched == code.len() {
            self.matched = 0;
            return true;
        }
        false
    }
}

/// Exchange one observation and response per native tick.
///
/// # Errors
/// Reports failed startup, protocol, controller or release operations.
#[allow(clippy::too_many_lines)] // Single owner for dispatch, hold, drain and release.
pub fn serve<C: ActuatorChain>(
    control: Controller<C>,
    axes: Vec<Axis>,
    root: &Path,
    interrupted: &AtomicBool,
    exit: &AtomicBool,
    demonstration: bool,
) -> Result<(), String> {
    let mut session = Session::new(control, axes)?;
    eprintln!(
        "Governor limits (unit/s, unit/s2, unit/s3):\n{}",
        session.control.limits_report()
    );
    let joints = session.joints();
    if joints.len() != WIDTH {
        return Err("unexpected active axis count".into());
    }
    let map = ORDER
        .iter()
        .map(|n| {
            joints
                .iter()
                .position(|j| j == n)
                .ok_or("unknown feedback axis")
        })
        .collect::<Result<Vec<_>, _>>()?;
    let sock = UnixDatagram::bind(root.join("controller")).map_err(err)?;
    sock.connect(root.join("actor")).map_err(err)?;
    sock.set_read_timeout(Some(Duration::from_secs(5)))
        .map_err(err)?;
    if read_response(&sock, 0, false)?.is_none_or(|r| r.intent() != Intent::Observe) {
        return Err("missing local operator handshake".into());
    }
    sock.set_nonblocking(true).map_err(err)?;
    let (tx, rx) = sync_channel(16);
    std::thread::Builder::new()
        .name("operator-terminal".into())
        .spawn(move || {
            let mut byte = [0u8; 1];
            while io::stdin().read_exact(&mut byte).is_ok() {
                if tx.send((Instant::now(), byte[0])).is_err() {
                    break;
                }
            }
        })
        .map_err(err)?;
    // Create a fresh terminal challenge before any possible engagement.
    // An already buffered key, including auto-repeat, cannot release torque.
    let mut random = [0u8; 4];
    std::fs::File::open("/dev/urandom")
        .and_then(|mut f| f.read_exact(&mut random))
        .map_err(err)?;
    let code = format!("x{:04}", u32::from_ne_bytes(random) % 10000);
    // Allocate both communication workers while disarmed. Terminal I/O
    // cannot block the control loop, including on the fault path.
    let (alerts, reader) = sync_channel::<String>(2);
    let (shown, confirmed) = sync_channel(1);
    std::thread::Builder::new()
        .name("operator-notice".into())
        .spawn(move || {
            for (index, text) in reader.iter().enumerate() {
                if writeln!(io::stderr(), "{text}").is_ok() && index == 0 {
                    let _ = shown.try_send(Instant::now());
                }
            }
        })
        .map_err(err)?;
    let _priority = sx_realtime::elevate(sx_realtime::Role::ControlLoop { period: PERIOD });
    let mut segment = Segment::default();
    let mut tick = 1;
    let mut next = Instant::now() + PERIOD;
    let mut prior = session.tick(None, None)?;
    let mut obs = publish(&session, &prior, &map, tick, &sock)?;
    let mut age = FeedbackAge::default();
    let mut reset = false;
    let mut waits = 0u32;
    let mut draining_reset = None;
    let mut draining_policy = false;
    let mut guidance_waits = 0u64;
    let mut last_guidance_wait = None;
    let mut overran = false;
    let reason = loop {
        std::thread::sleep(next.saturating_duration_since(Instant::now()));
        let woke_late = Instant::now().saturating_duration_since(next);
        if interrupted.load(Ordering::Acquire)
            || exit.load(Ordering::Acquire)
            || !matches!(rx.try_recv(), Err(TryRecvError::Empty))
        {
            break "terminal input, interrupt or loss".to_string();
        }
        if Instant::now() >= next + PERIOD {
            break format!(
                "overrun before controller dispatch: woke {:.1} ms late",
                ms(woke_late)
            );
        }
        next += PERIOD;
        let step_started = Instant::now();
        let reset_running = reset && prior.phase == Phase::Running;
        let policy_running = !reset && prior.phase == Phase::Running;
        let response = match read_response(
            &sock,
            tick,
            draining_reset.is_some()
                || reset_running
                || policy_running
                || can_wait(prior.phase, reset, waits),
        ) {
            Ok(reply) => reply,
            Err(reason) if waits > 0 => {
                let state = match prior.phase {
                    Phase::Teaching => "hand guidance",
                    Phase::Idle => "idle hold",
                    Phase::Waiting => "waiting hold",
                    _ => "reset",
                };
                break format!("{reason} after {waits} extra cycles in {state}");
            }
            Err(reason) => break reason,
        };
        let recover_reset = reset_running && reset_needs_hold(response.as_ref(), waits > 0);
        let recover_policy = policy_reply_late(prior.phase, reset, response.is_some());
        let apply_late = draining_policy
            && response
                .as_ref()
                .is_some_and(|reply| policy_late_reply_applies(reply.intent()));
        if apply_late {
            draining_reset = None;
            draining_policy = false;
        }
        if recover_policy {
            draining_policy = true;
            eprintln!(
                "Policy reply late at tick {tick}: holding the arms and waiting up to {} ms for it",
                POLICY_DRAIN.as_millis()
            );
        }
        if !apply_late && (recover_reset || recover_policy || draining_reset.is_some()) {
            if response
                .as_ref()
                .is_some_and(|reply| reply.intent() == Intent::Stop)
            {
                break "operator stop".to_string();
            }
            if response
                .as_ref()
                .is_some_and(|reply| !matches!(reply.intent(), Intent::Track | Intent::Finish))
            {
                break if draining_policy {
                    "unexpected response while holding after a late policy reply".into()
                } else {
                    "unexpected response while recovering reset".into()
                };
            }
            // A reply still missing at the end of the drain does not stop the session
            // (operator request, after a replay stopped on "missing policy reply while holding
            // after a late reply"). The arms stay held. Drop anything stale in the socket and
            // publish fresh Hold feedback, which is what Python is waiting for.
            let expired = draining_reset.is_some_and(|deadline| step_started >= deadline);
            if expired {
                eprintln!(
                    "No {} reply at tick {tick}: publishing fresh Hold feedback and continuing",
                    if draining_policy { "policy" } else { "reset" }
                );
                let mut stale = [0u8; 1024];
                let _ = sock.set_nonblocking(true);
                while sock.recv(&mut stale).is_ok() {}
                let _ = sock.set_nonblocking(false);
            }
            // Discard the old target. While waiting for its reply, refresh Hold
            // with native feedback without publishing another observation on this
            // wire tick. Consume that reply once, then publish fresh Hold feedback.
            let holding = if recover_reset {
                session.hold(Phase::Idle)
            } else if recover_policy {
                session.hold(Phase::Waiting)
            } else {
                session.tick(None, None)
            };
            prior = match holding {
                Ok(sample) => sample,
                Err(reason) => break reason,
            };
            segment = Segment::default();
            reset = false;
            waits = 0;
            if response.is_none() && !expired {
                draining_reset.get_or_insert(
                    step_started
                        + if draining_policy {
                            POLICY_DRAIN
                        } else {
                            RESET_DRAIN
                        },
                );
                let done = Instant::now();
                if done >= next {
                    next = done + PERIOD;
                }
                continue;
            }
            draining_reset = None;
            draining_policy = false;
        } else {
            let guiding = prior.phase == Phase::Teaching;
            let response = match response {
                Some(response) => response,
                None if can_wait(prior.phase, reset, waits) => {
                    // Refresh support and feedback only. Keep the original observation,
                    // ticket, command expiry and wire tick until its reply arrives.
                    waits += 1;
                    // One full Teach tick reads the motors and recomputes compliant
                    // gravity support. Never reuse an old gravity command or issue a goal.
                    let refreshed = match session.tick(None, None) {
                        Ok(sample) => sample,
                        Err(reason) => break reason,
                    };
                    if guiding {
                        if refreshed.phase != Phase::Teaching
                            || refreshed.snapshot.mode != Mode::Teach
                        {
                            break "left hand guidance during reply wait".into();
                        }
                        // A late Finish or Return must still be stationary now.
                        obs.stationary &= session.control.policy_stationary();
                        guidance_waits += 1;
                        last_guidance_wait = Some(tick);
                    }
                    if Instant::now() >= next {
                        if !matches!(
                            prior.phase,
                            Phase::Idle | Phase::Waiting | Phase::TakingOver
                        ) {
                            break "missed controller period while waiting for reply".into();
                        }
                        // A powered Hold refresh can fill its slot; idle has no path to keep.
                        next = Instant::now() + PERIOD;
                    }
                    continue;
                }
                None => {
                    let state = match prior.phase {
                        Phase::Teaching => "hand guidance",
                        Phase::Idle => "idle hold",
                        Phase::Waiting => "waiting hold",
                        _ => "reset",
                    };
                    break format!(
                        "missing operator frame {tick} after {waits} extra cycles in {state}"
                    );
                }
            };
            waits = 0;
            reset = match response.intent() {
                Intent::Start => response.reset_target && !demonstration,
                Intent::Track if response.goal.is_empty() => reset,
                Intent::Track => reset && response.reset_target,
                _ => false,
            };
            if !admits_operator_intent(demonstration, response.intent()) {
                break "policy targets and hand-back are unavailable during demonstrations".into();
            }
            if stop_while_disarmed(session.control.mode(), response.intent()) {
                // Engage changes the mode before opening drive torque. An explicit
                // Stop in Disarmed must not manufacture a powered fault or Hold.
                return Ok(());
            }
            prior = match advance(&mut session, &prior, &obs, &response, &mut segment) {
                Ok(v) => v,
                Err(reason) => break reason,
            };
        }
        if prior.phase == Phase::Stopped {
            break "operator stop".to_string();
        }
        tick += 1;
        // Engagement and a native transition to Hold may include braking. Do
        // not compress later feedback intervals to catch up after that edge.
        let done = Instant::now();
        if done >= next {
            let moving = matches!(prior.phase, Phase::Running | Phase::Teaching);
            let detail = format!(
                "cycle {tick} ended {:.1} ms late, woke {:.1} ms late, control step took {:.1} ms",
                ms(done - next),
                ms(woke_late),
                ms(done - step_started)
            );
            if stops_on_overrun(moving, overran) {
                break format!("missed controller period twice in a row: {detail}");
            }
            if moving {
                eprintln!("Late controller cycle tolerated: {detail}");
            }
            overran = moving;
            next = done + PERIOD;
        } else {
            overran = false;
        }
        obs = match publish(&session, &prior, &map, tick, &sock) {
            Ok(v) => v,
            Err(reason) => break reason,
        };
        age.record(&session, &prior);
        next =
            next_dispatch_after_publish(next, Instant::now(), prior.phase, session.control.mode());
    };
    if session.control.mode() == Mode::Disarmed {
        return Err(reason);
    }
    session.control.fault(&reason);
    let stopped = Observation {
        tick: tick + 1,
        state: State::Stopped as i32,
        ..Observation::default()
    };
    let _ = sock.send(&stopped.encode_to_vec());
    // No release on timeout, panic in the actor, loss of focus or Ctrl-C.
    // Remain in the native hold until a deliberate local terminal release.
    let mut release_key = ReleaseKey::default();
    let _=alerts.try_send(format!("Stop requested ({reason}). Hold unconfirmed. With both arms supported, type {code} in this terminal to release."));
    let mut report = age.report();
    if let Some(last) = last_guidance_wait {
        use std::fmt::Write as _;
        let _ = write!(
            report,
            "\nHand guidance reply waits: {guidance_waits}, last tick {last}"
        );
    }
    let _ = alerts.try_send(report);
    let mut notice = false;
    loop {
        if release_key.after.is_none() {
            release_key.after = confirmed.try_recv().ok();
        }
        let release = rx
            .try_recv()
            .is_ok_and(|(at, key)| release_key.accept(code.as_bytes(), at, key));
        let result = session.control.tick(release.then_some(Action::Release));
        if let Some(why) = session.control.unconfirmed_release() {
            return Err(why.to_owned());
        }
        if session.control.mode() == Mode::Released {
            result?;
            return Err(format!("local session ended: {reason}"));
        }
        if let Err(error) = result
            && !notice
        {
            let _ = alerts.try_send(format!("Native hold unconfirmed: {error}"));
            notice = true;
        }
        std::thread::sleep(PERIOD);
    }
}

#[cfg(test)]
#[allow(clippy::float_cmp, clippy::unreadable_literal)] // The actor sends exact measured endpoints.
mod tests {
    #[test]
    fn demonstrations_cannot_dispatch_policy_targets_or_hand_back() {
        use super::{Intent, admits_operator_intent};
        for intent in [Intent::Track, Intent::Return] {
            assert!(!admits_operator_intent(true, intent));
            assert!(admits_operator_intent(false, intent));
        }
        for intent in [
            Intent::Observe,
            Intent::Engage,
            Intent::Start,
            Intent::Take,
            Intent::Finish,
            Intent::Stop,
        ] {
            assert!(admits_operator_intent(true, intent));
        }
    }

    #[test]
    fn idle_hold_reply_window_starts_after_observation_publication() {
        use super::{IDLE_HOLD_REPLY_WINDOW, Mode, PERIOD, Phase, next_dispatch_after_publish};
        use std::time::{Duration, Instant};

        let began = Instant::now();
        let scheduled = began + PERIOD;
        let early = began + Duration::from_millis(5);
        let late = (began + PERIOD)
            .checked_sub(Duration::from_micros(200))
            .unwrap();
        assert_eq!(
            next_dispatch_after_publish(scheduled, early, Phase::Idle, Mode::Hold),
            scheduled
        );
        assert_eq!(
            next_dispatch_after_publish(scheduled, late, Phase::Waiting, Mode::Hold),
            late + IDLE_HOLD_REPLY_WINDOW
        );
        assert_eq!(
            next_dispatch_after_publish(scheduled, late, Phase::Idle, Mode::Hold),
            late + IDLE_HOLD_REPLY_WINDOW
        );
        for (phase, mode) in [
            (Phase::Idle, Mode::Disarmed),
            (Phase::Returning, Mode::Hold),
            (Phase::Running, Mode::Policy),
            (Phase::Teaching, Mode::Teach),
        ] {
            assert_eq!(
                next_dispatch_after_publish(scheduled, late, phase, mode),
                scheduled
            );
        }
    }

    #[test]
    fn disarmed_stop_exits_without_entering_the_powered_fault_path() {
        assert!(super::stop_while_disarmed(
            super::Mode::Disarmed,
            super::Intent::Stop
        ));
        assert!(!super::stop_while_disarmed(
            super::Mode::Disarmed,
            super::Intent::Engage
        ));
        for mode in [
            super::Mode::Hold,
            super::Mode::Policy,
            super::Mode::Teach,
            super::Mode::Fault,
        ] {
            assert!(!super::stop_while_disarmed(mode, super::Intent::Stop));
        }
    }

    use super::super::Column;
    use super::*;

    #[test]
    #[ignore = "Set SX_LI_COMMISSIONING to the packaged calibration and SX_LI_RUN to a run name"]
    fn packaged_calibration_matches_the_installed_digest() {
        let digest = calibration_id().unwrap();
        let dir = PathBuf::from(std::env::var_os("SX_LI_COMMISSIONING").unwrap());
        assert_eq!(
            digest,
            hash(&std::fs::read(dir.join("calibration.json")).unwrap())
        );
    }

    #[test]
    fn reviewed_trial_rejects_demo_only_and_other_assignments_before_controller_open() {
        let demo = validate(ACTIVE_CONFIG, ACTIVE_BODY, Path::new("."), false, true);
        assert!(demo.unwrap_err().contains("frozen towel checkpoint"));
        let legacy = validate(ACTIVE_CONFIG, REVIEW_BODY, Path::new("."), false, false);
        assert!(
            legacy
                .unwrap_err()
                .contains("unexpected controller configuration")
        );
        let mismatch = validate(REVIEW_CONFIG, ACTIVE_BODY, Path::new("."), false, false);
        assert!(
            mismatch
                .unwrap_err()
                .contains("unexpected controller configuration")
        );
    }

    #[test]
    fn old_release_keys_are_refused() {
        let now = Instant::now();
        let code = b"x1234";
        let mut input = ReleaseKey {
            after: Some(now),
            matched: 0,
        };
        for key in code {
            assert!(!input.accept(code, now, *key));
        }
        for _ in 0..10 {
            assert!(!input.accept(code, Instant::now(), b'x'));
        }
        assert!(
            code.iter()
                .any(|key| input.accept(code, Instant::now(), *key))
        );
    }

    #[test]
    fn exclusive_ownership_is_required() {
        let file = std::env::temp_dir().join(format!("allisa-lock-{}", std::process::id()));
        let descriptor = std::fs::File::create_new(&file).unwrap();
        assert!(inherited_exclusive(&file).is_err());
        descriptor.try_lock_shared().unwrap();
        assert!(inherited_exclusive(&file).is_err());
        descriptor.unlock().unwrap();
        descriptor.try_lock().unwrap();
        inherited_exclusive(&file).unwrap();
        drop(descriptor);
        assert!(inherited_exclusive(&file).is_err());
        std::fs::remove_file(file).unwrap();
    }

    fn layout() -> Vec<Column> {
        ORDER
            .into_iter()
            .enumerate()
            .map(|(i, joint)| Column {
                index: i,
                axis: Axis {
                    joint: joint.into(),
                    range: CommandRange {
                        lower: -1.,
                        upper: 1.,
                    },
                    tracking: if i % 8 == 7 { 0.003 } else { 0.05 },
                    jaw: None,
                },
            })
            .collect()
    }

    #[test]
    fn travel_limit_excursions_are_held_at_the_limit_not_refused() {
        let axes = layout();
        // A hand pushed joint 0 past its upper limit and the goal asks for more.
        let mut q = [0.; WIDTH];
        q[0] = 1.02;
        let mut goal = [0.; WIDTH];
        goal[0] = 1.04;
        let mut segment = Segment::default();
        let first = segment.point(&goal, &q, &axes, Instant::now()).unwrap();
        assert!(first[0] <= 1.0, "commanded {} past the limit", first[0]);
        let last = segment.point(&[], &q, &axes, Instant::now()).unwrap();
        assert_eq!(last[0], 1.0);
        // A non-finite goal is still refused.
        goal[0] = f64::NAN;
        assert!(
            Segment::default()
                .point(&goal, &q, &axes, Instant::now())
                .is_err()
        );
    }

    #[test]
    fn policy_requires_exactly_sixteen_joint_positions() {
        let columns = layout();
        for n in [3, 6, 7, 12, 14, 15, 17] {
            assert!(
                Segment::default()
                    .point(&vec![0.; n], &[0.; WIDTH], &columns, Instant::now())
                    .is_err()
            );
        }
    }

    #[test]
    fn lease_requires_two_distinct_measurements_and_exactly_one_goal() {
        let now = Instant::now();
        let columns = layout();
        let mut segments = Segment::default();
        let mut goal = [0.; WIDTH];
        goal[3] = 0.02;
        let q = [0.; WIDTH];
        for tick in 0..100 {
            let input: &[f64] = if tick % ENDPOINT_TICKS == 0 {
                &goal
            } else {
                &[]
            };
            let request = segments
                .point(input, &q, &columns, now + PERIOD * tick)
                .unwrap();
            assert_eq!(request[3], if tick == 0 { 0.01 } else { goal[3] });
            if tick % ENDPOINT_TICKS == 1 {
                assert_eq!(segments.left, 0);
            }
        }
        assert!(
            segments
                .point(&[], &q, &columns, now + PERIOD * 100)
                .is_err()
        );
        let mut segment = Segment::default();
        segment.point(&goal, &q, &columns, now).unwrap();
        assert!(segment.point(&goal, &q, &columns, now + PERIOD).is_err());
    }
    #[test]
    fn policy_moves_by_two_linear_substeps_and_restarts_from_feedback() {
        let now = Instant::now();
        let axes = layout();
        let mut segment = Segment::default();
        let mut goal = [0.; WIDTH];
        let mut q = [0.; WIDTH];
        goal[0] = 0.02;
        assert_eq!(segment.point(&goal, &q, &axes, now).unwrap()[0], 0.01);
        q[0] = 0.008;
        assert_eq!(
            segment.point(&[], &q, &axes, now + PERIOD).unwrap()[0],
            0.02
        );
        goal[0] = 0.04;
        assert_eq!(
            segment.point(&goal, &q, &axes, now + PERIOD * 2).unwrap()[0],
            0.03
        );
        assert_eq!(
            segment.point(&[], &q, &axes, now + PERIOD * 3).unwrap()[0],
            0.04
        );

        q[0] = 0.02;
        segment = Segment::default();
        assert_eq!(
            segment.point(&goal, &q, &axes, now + PERIOD * 4).unwrap()[0],
            0.03
        );
        let mut reset = Segment {
            reset_target: true,
            ..Segment::default()
        };
        assert_eq!(reset.point(&goal, &q, &axes, now).unwrap()[0], 0.04);
    }

    #[test]
    fn midpoint_cannot_reuse_an_endpoint_outside_tracking_range() {
        let mut segment = Segment {
            previous_endpoint: Some([0.2; WIDTH]),
            ..Segment::default()
        };
        let error = segment.point(&[0.; WIDTH], &[0.; WIDTH], &layout(), Instant::now());
        assert!(
            error
                .unwrap_err()
                .contains("substep outside tracking range")
        );
    }

    #[test]
    fn subdivision_cannot_hide_either_measured_tracking_incident() {
        for (index, delta) in [(3, -0.0522328), (15, 0.0030265610192789054), (6, f64::NAN)] {
            let mut goal = [0.; WIDTH];
            goal[index] = delta;
            assert!(
                Segment::default()
                    .point(&goal, &[0.; WIDTH], &layout(), Instant::now())
                    .is_err()
            );
        }
    }
    #[test]
    fn reset_recovery_holds_only_after_a_missing_reply_was_waited_for() {
        let goal = Response {
            intent: Intent::Track as i32,
            goal: vec![0.; WIDTH],
            reset_target: true,
            ..Response::default()
        };
        let continuation = Response {
            intent: Intent::Track as i32,
            ..Response::default()
        };
        let finish = Response {
            intent: Intent::Finish as i32,
            ..Response::default()
        };
        // A goal is applied however late it is; only a reply still missing after the wait holds.
        assert!(!reset_needs_hold(Some(&goal), false));
        assert!(!reset_needs_hold(Some(&goal), true));
        assert!(!reset_needs_hold(Some(&continuation), true));
        assert!(!reset_needs_hold(None, false));
        assert!(reset_needs_hold(None, true));
        assert!(!reset_needs_hold(Some(&finish), true));
    }

    #[test]
    fn a_second_tick_is_applied_however_late_it_comes() {
        let axes = layout();
        let q = [0.; WIDTH];
        for (reset_target, ms, accepted) in [
            (false, 35, true),
            (true, 40, true),
            (true, 45, true),
            (false, 500, true),
        ] {
            let mut segment = Segment {
                reset_target,
                ..Segment::default()
            };
            let now = Instant::now();
            segment.point(&q, &q, &axes, now).unwrap();
            let result = segment.point(&[], &q, &axes, now + Duration::from_millis(ms));
            assert_eq!(result.is_ok(), accepted);
        }
    }

    #[test]
    fn one_late_motion_cycle_passes_and_a_second_stops() {
        use super::stops_on_overrun;
        assert!(!stops_on_overrun(true, false));
        assert!(stops_on_overrun(true, true));
        assert!(!stops_on_overrun(false, true));
        assert!(!stops_on_overrun(false, false));
    }

    #[test]
    fn a_late_policy_reply_holds_instead_of_stopping() {
        for phase in [
            Phase::Idle,
            Phase::Waiting,
            Phase::TakingOver,
            Phase::Running,
            Phase::Teaching,
            Phase::Returning,
            Phase::Stopped,
        ] {
            assert_eq!(
                policy_reply_late(phase, false, false),
                phase == Phase::Running
            );
            assert!(!policy_reply_late(phase, false, true));
            assert!(!policy_reply_late(phase, true, false));
        }
        // Space, Enter and Backspace on the late tick are applied; a late target is dropped.
        for (intent, applies) in [
            (Intent::Take, true),
            (Intent::Pause, true),
            (Intent::Finish, true),
            (Intent::Track, false),
            (Intent::Observe, false),
            (Intent::Stop, false),
        ] {
            assert_eq!(policy_late_reply_applies(intent), applies);
        }
        // Reset keeps its own recovery, and the other phases keep their one extra cycle.
        assert!(can_wait(Phase::Running, true, 0));
        assert!(!can_wait(Phase::Running, false, 0));
    }

    #[test]
    fn holding_phases_wait_a_few_cycles_and_reset_waits_once() {
        for phase in [
            Phase::Idle,
            Phase::Waiting,
            Phase::TakingOver,
            Phase::Running,
            Phase::Teaching,
            Phase::Returning,
            Phase::Stopped,
        ] {
            let holds = matches!(
                phase,
                Phase::Teaching | Phase::Idle | Phase::Waiting | Phase::TakingOver
            );
            let unlimited = matches!(phase, Phase::Idle | Phase::Waiting | Phase::TakingOver);
            for waits in 0..REPLY_WAITS {
                assert_eq!(can_wait(phase, false, waits), holds);
            }
            // Idle and the Waiting Hold wait without limit; hand guidance stops at REPLY_WAITS.
            assert_eq!(can_wait(phase, false, REPLY_WAITS), unlimited);
            assert_eq!(can_wait(phase, false, REPLY_WAITS + 1), unlimited);
            assert_eq!(can_wait(phase, false, u32::MAX), unlimited);
            // A reset waits once and no more outside those holds.
            assert_eq!(can_wait(phase, true, REPLY_WAITS), unlimited);
        }
        assert!(can_wait(Phase::Waiting, true, 0));
        assert!(can_wait(Phase::Running, true, 0));
        assert!(!can_wait(Phase::Running, true, 1));
        const { assert!(REPLY_WAITS >= 10) };
    }

    #[test]
    fn reply_wait_only_accepts_the_outstanding_frame() {
        let (a, b) = UnixDatagram::pair().unwrap();
        b.set_nonblocking(true).unwrap();
        assert!(read_response(&b, 7, false).is_err());
        assert!(read_response(&b, 7, true).unwrap().is_none());
        assert!(read_response(&b, 7, false).is_err());
        for intent in [Intent::Observe, Intent::Track, Intent::Finish, Intent::Stop] {
            let r = Response {
                tick: 7,
                intent: intent as i32,
                ..Response::default()
            };
            a.send(&r.encode_to_vec()).unwrap();
            assert_eq!(read_response(&b, 7, false).unwrap().unwrap(), r);
        }
        a.send(&[0xff]).unwrap();
        assert!(read_response(&b, 7, true).is_err());
    }

    #[test]
    fn rejects_replayed_or_mixed_packets() {
        let (a, b) = UnixDatagram::pair().unwrap();
        for (tick, intent, goal) in [(1, Intent::Track, vec![]), (2, Intent::Take, vec![0.; 16])] {
            let data = Response {
                tick,
                intent: intent as i32,
                reset_target: false,
                goal,
            }
            .encode_to_vec();
            a.send(&data).unwrap();
            assert!(read_response(&b, 2, true).is_err());
        }
    }
}
