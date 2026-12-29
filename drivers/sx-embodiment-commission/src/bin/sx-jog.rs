//! `sx-jog`: move a body's joints by relative amounts, supervised, through the embodiment layer.
//!
//! ```text
//! sx-jog --drive <drive.json> --commissioning <commissioning.json>
//!        [--calibration <port>=<lerobot.json>]... [--allow-provisional <port>]...
//!        [--exclude <joint,...>] --share <0..1> [--speed <rad/s>] [--log <ticks.jsonl>]
//!        [--at-end home|start|release]
//!        [--urdf <body.urdf> [--dynamics <dynamics.json> | --guidance <guidance.json>]
//!         [--held <joint>=<rad>]... [--feedforward-ramp-s <s>]]
//!        (--joint <joint> --delta-deg <deg> [--hold-seconds <s>]
//!         | --sequence <joint:deg|pause:s,...>)
//! ```
//!
//! The body is opened as a station opens it (`sx_embodiment_bodies::open_with` on the bridges
//! the commissioning names), inside the `Governor` under the hardware's own limits
//! (`AxisLimits::rated`: each joint's rated speed and acceleration, at `--share` of them, which
//! the person at the robot must give: a first run on a robot ramps 0.25, 0.5, 1), `--speed` capping every joint lower
//! still, from where the body rests, with the tracking stop that grows with the speed. A joint in the
//! commissioning's `out_of_service`, or in `--exclude` for this run, keeps its place in the
//! vector and is never addressed. Relative moves need no zero calibration. When the moves are
//! done, `--at-end` decides (`sx_embodiment_drivers::AtEnd`): `home`, the default, returns every
//! joint under the governor to its registry home (where the calibrated zeros put it), then holds
//! it there; `start` returns to where the body rested when it was opened and holds it; `release`
//! stops it where it is with torque off. A return that cannot run or finish holds the body where
//! it is, says why and exits non-zero, as does a stop that is not proven. On any refusal or
//! fault, and on Ctrl-C at any time (during the moves or the return), the body is held where it
//! is. A held body is re-sent its hold until a second Ctrl-C releases every joint (the arms drop
//! unless something holds them up). `--urdf` adds gravity feed-forward
//! (`sx_embodiment_commission::gravity`): every command carries the torque the description
//! says holds the commanded pose still, so a loaded joint reaches its target instead of
//! resting short of it by its sag, and follows a sub-degree step. `--dynamics` applies the
//! body's identified masses (an `sx.calibration/v1` dynamics file, refused unless it is keyed
//! to that description); without it the description's own masses hold only part of the load.
//! `--guidance` takes the torques from the body's hand-guidance profile instead (`sx.guidance/v1`,
//! the gravity model `sx-teach` supports it with, refused unless it is bound to that description
//! and this drive). `--held` gives the measured, mechanically fixed angle of a joint this run
//! does not drive (out of service, in `--exclude`, or not in the chain) that the torques
//! depend on: refused by name until given, and used for the whole run.
//! The torque comes in over `--feedforward-ramp-s` (2 s) before the first move, each actuator
//! held to 0.8 of its rated continuous torque, and the stop at the end keeps holding it.
//! `--log` writes every tick as one JSON
//! line (the target asked for, the slewed command sent, what was observed, each motor's
//! position, velocity, torque, temperatures and state) from a writer thread; the control loop
//! only copies a fixed-size record into a preallocated queue.

use std::collections::BTreeMap;
use std::fs::File;
use std::process::ExitCode;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use sx_embodiment_commission::bench::BodyFlags;
use sx_embodiment_commission::gravity::{GravityModel, GravitySupport};
use sx_embodiment_commission::jog::{self, Step, TickLog};
use sx_embodiment_drivers::dynamics::sha256_hex;
use sx_embodiment_drivers::{
    ActuatorChain, AtEnd, AxisLimits, Dynamics, DynamicsCalibration, Feedforward, FeedforwardFn,
    FeedforwardLimit, Governor, GuidanceProfile, UPRIGHT,
};

const PERIOD: Duration = Duration::from_millis(20);
/// How long the gravity torque takes to come in, unless `--feedforward-ramp-s` says.
const RAMP: Duration = Duration::from_secs(2);
/// The longest ramp a run may ask for.
const MAX_RAMP: Duration = Duration::from_secs(30);
/// The shortest: the first frame also enables the motors, so the torque never steps in.
const MIN_RAMP: Duration = Duration::from_millis(500);
/// Ten seconds of ticks queued for the log writer.
const LOG_CAPACITY: usize = 500;

/// Hold a body its ending left held until a person presses Ctrl-C (`stop` set again), then
/// release every joint; `None` when nothing was held.
fn hold_until_released<C: ActuatorChain>(
    governor: &mut Governor<C>,
    ending: &sx_embodiment_drivers::Ending,
    stop: &AtomicBool,
    pace: &mut dyn FnMut(),
) -> Option<sx_embodiment_drivers::StopReport> {
    let held = ending.stop().held.len();
    if held == 0 {
        return None;
    }
    stop.store(false, Ordering::SeqCst);
    eprintln!(
        "holding {held} joints where they stopped: press Ctrl-C to release torque (the arms drop unless something holds them up)"
    );
    Some(governor.hold_until_released(&|| stop.load(Ordering::SeqCst), pace))
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("sx-jog: {error}");
            ExitCode::FAILURE
        }
    }
}

#[derive(Default)]
struct Args {
    body: BodyFlags,
    speed: Option<f64>,
    share: Option<f64>,
    log: Option<String>,
    joint: Option<String>,
    delta_deg: Option<f64>,
    hold: f64,
    sequence: Option<String>,
    at_end: AtEnd,
    urdf: Option<String>,
    dynamics: Option<String>,
    guidance: Option<String>,
    held: BTreeMap<String, f64>,
    ramp: Option<Duration>,
}

fn parse() -> Result<Args, String> {
    let mut parsed = Args::default();
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        let mut value = || args.next().ok_or(format!("{arg} needs a value"));
        if parsed.body.take(&arg, &mut value)? {
            continue;
        }
        match arg.as_str() {
            "--speed" => parsed.speed = Some(value()?.parse().map_err(|_| "bad --speed")?),
            "--share" => parsed.share = Some(value()?.parse().map_err(|_| "bad --share")?),
            "--log" => parsed.log = Some(value()?),
            "--joint" => parsed.joint = Some(value()?),
            "--delta-deg" => {
                parsed.delta_deg = Some(value()?.parse().map_err(|_| "bad --delta-deg")?);
            }
            "--hold-seconds" => parsed.hold = value()?.parse().map_err(|_| "bad --hold-seconds")?,
            "--sequence" => parsed.sequence = Some(value()?),
            "--at-end" => parsed.at_end = value()?.parse()?,
            "--urdf" => parsed.urdf = Some(value()?),
            "--dynamics" => parsed.dynamics = Some(value()?),
            "--guidance" => parsed.guidance = Some(value()?),
            "--held" => {
                let entry = value()?;
                let (joint, angle) = entry.split_once('=').ok_or("--held is joint=rad")?;
                let angle: f64 = angle.parse().map_err(|_| "bad --held angle")?;
                if joint.is_empty()
                    || !angle.is_finite()
                    || parsed.held.insert(joint.to_owned(), angle).is_some()
                {
                    return Err("--held joints are unique, named and finite".into());
                }
            }
            "--feedforward-ramp-s" => {
                let ramp = value()?
                    .parse()
                    .ok()
                    .and_then(|seconds| Duration::try_from_secs_f64(seconds).ok())
                    .filter(|ramp| (MIN_RAMP..=MAX_RAMP).contains(ramp))
                    .ok_or("--feedforward-ramp-s is 0.5 to 30 seconds")?;
                parsed.ramp = Some(ramp);
            }
            other => return Err(format!("unknown argument {other}")),
        }
    }
    Ok(parsed)
}

/// The run's steps: a sequence, or one jog and its hold.
fn steps(args: &Args, joints: &[String]) -> Result<Vec<Step>, String> {
    Ok(match (&args.sequence, &args.joint, args.delta_deg) {
        (Some(sequence), None, None) => jog::parse_sequence(sequence, joints)?,
        (None, Some(joint), Some(delta)) => {
            if delta.abs() > 45.0 {
                return Err("--delta-deg is at most 45 degrees per jog".into());
            }
            let mut steps = jog::parse_sequence(&format!("{joint}:{delta}"), joints)?;
            if args.hold > 0.0 {
                steps.push(Step::Pause(
                    Duration::try_from_secs_f64(args.hold).map_err(|_| "bad --hold-seconds")?,
                ));
            }
            steps
        }
        _ => return Err("give --sequence, or --joint with --delta-deg".into()),
    })
}

/// The gravity support `--urdf` asks for with the bound each axis takes, said to the person
/// as the torque each joint is held with where the body rests; `None` without `--urdf`.
fn support(
    args: &Args,
    body: &impl ActuatorChain,
) -> Result<Option<(GravitySupport, Vec<FeedforwardLimit>)>, String> {
    let Some(urdf) = &args.urdf else {
        if args.dynamics.is_some()
            || args.guidance.is_some()
            || !args.held.is_empty()
            || args.ramp.is_some()
        {
            return Err(
                "--dynamics, --guidance, --held and --feedforward-ramp-s belong to --urdf".into(),
            );
        }
        return Ok(None);
    };
    let read = |path: &str| std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"));
    let description = read(urdf)?;
    let model = match (&args.guidance, &args.dynamics) {
        (Some(_), Some(_)) => return Err("give --dynamics or --guidance, not both".into()),
        (Some(guidance), None) => GravityModel::Guidance(
            GuidanceProfile::parse(
                &read(guidance)?,
                &sha256_hex(&description),
                &sha256_hex(&read(&args.body.drive)?),
            )
            .map_err(|error| error.to_string())?,
        ),
        (None, dynamics) => {
            let mut model =
                Dynamics::of(&description, UPRIGHT).map_err(|error| error.to_string())?;
            if let Some(dynamics) = dynamics {
                let calibration = DynamicsCalibration::parse(&read(dynamics)?)
                    .map_err(|error| error.to_string())?;
                model = model
                    .calibrated(&calibration)
                    .map_err(|error| error.to_string())?;
            }
            GravityModel::Description(model)
        }
    };
    let rest = body
        .last_observed()
        .ok_or("the body reports no rest position")?;
    let ramp = args.ramp.unwrap_or(RAMP);
    let ticks = u32::try_from(ramp.as_nanos().div_ceil(PERIOD.as_nanos()))
        .map_err(|_| "--feedforward-ramp-s is 0.5 to 30 seconds")?;
    let (support, bounds) = GravitySupport::new(model, body, &rest, &args.held, ticks)?;
    let said: Vec<String> = body
        .axes()
        .iter()
        .zip(support.torques())
        .zip(&bounds)
        .filter_map(|((axis, torque), bound)| {
            Some(format!(
                "{} {:+.2} of {:.1}",
                axis.joint, torque?, bound.torque?
            ))
        })
        .collect();
    eprintln!(
        "gravity feed-forward where the body rests, in over {:.1} s (N·m of each bound): {}",
        ramp.as_secs_f64(),
        said.join(", ")
    );
    Ok(Some((support, bounds)))
}

fn run() -> Result<(), String> {
    let args = parse()?;
    if args
        .speed
        .is_some_and(|speed| !(speed.is_finite() && speed > 0.0))
    {
        return Err("--speed is above 0".into());
    }
    let share = args.share.ok_or(
        "give --share: the share of the robot's rated speed this run moves at (0.25 first)",
    )?;
    let body = args.body.open()?;
    let joints: Vec<String> = body.axes().iter().map(|axis| axis.joint.clone()).collect();
    let mut steps = steps(&args, &joints)?;
    let support = support(&args, &body)?;
    let mut limits =
        AxisLimits::rated_all(body.axes(), share).map_err(|error| error.to_string())?;
    if let Some(speed) = args.speed {
        for limit in &mut limits {
            limit.max_speed = limit.max_speed.min(speed);
        }
    }
    let mut governor = Governor::new(body, limits).map_err(|error| error.to_string())?;
    let mut write = match support {
        Some((mut support, bounds)) => {
            governor
                .set_feedforward_limits(&bounds)
                .map_err(|error| error.to_string())?;
            // The torque comes in with the body at rest, before the first move.
            steps.insert(0, Step::Pause(args.ramp.unwrap_or(RAMP)));
            Some(move |pose: &[f64], out: &mut [Feedforward]| support.write(pose, out))
        }
        None => None,
    };
    let feedforward: Option<&mut FeedforwardFn<'_>> = match write.as_mut() {
        Some(write) => Some(write),
        None => None,
    };
    let log = match &args.log {
        Some(path) => Some(TickLog::spawn(
            Box::new(File::create(path).map_err(|error| format!("{path}: {error}"))?),
            joints,
            LOG_CAPACITY,
        )),
        None => None,
    };
    let stop = Arc::new(AtomicBool::new(false));
    {
        let stop = Arc::clone(&stop);
        ctrlc::set_handler(move || stop.store(true, Ordering::SeqCst))
            .map_err(|error| error.to_string())?;
    }
    let mut next = Instant::now();
    let mut pace = || {
        next += PERIOD;
        match next.checked_duration_since(Instant::now()) {
            Some(wait) => std::thread::sleep(wait),
            None => next = Instant::now(),
        }
    };
    let ended = jog::run(
        &mut governor,
        &steps,
        PERIOD,
        &stop,
        log.as_ref(),
        args.at_end,
        feedforward,
        &mut pace,
    )?;
    eprintln!("at end: {}", ended.ending);
    // The run ends held (a return's arrival, a fallback, Ctrl-C): torque comes off only on a
    // person's second Ctrl-C, so nothing that would fall drops while the tool runs.
    let released = hold_until_released(&mut governor, &ended.ending, &stop, &mut pace);
    if let Some(released) = &released {
        eprintln!(
            "released: unproven {:?} faults {:?}",
            released.unproven, released.faults
        );
    }
    let stop = ended.ending.stop();
    eprintln!(
        "stopped: unproven {:?} faults {:?} answered disable, enable state unobservable {:?}",
        stop.unproven, stop.faults, stop.unobserved
    );
    if let Some(log) = log {
        let (written, dropped) = log.finish().map_err(|error| error.to_string())?;
        eprintln!("log: {written} ticks written, {dropped} dropped");
    }
    if let Some(failure) = ended.failure {
        return Err(failure);
    }
    if ended.ending.is_clean() {
        Ok(())
    } else {
        Err(format!(
            "the end of the run: {}; stop proven: {}",
            ended.ending,
            ended.ending.stop().is_proven()
        ))
    }
}
