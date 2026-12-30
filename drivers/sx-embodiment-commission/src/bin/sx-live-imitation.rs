//! Station's attended live imitation peer. The Python actor owns the learner
//! and recorder. This process owns motor ticks and the terminal until release.
use std::collections::BTreeMap;
use std::io::{self, IsTerminal};
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::{Duration, Instant};

use nix::sys::signal::{self, SigSet, SigmaskHow, Signal};
use nix::sys::termios::{self, SetArg, Termios};
use sx_embodiment_bodies::system::SystemPorts;
use sx_embodiment_bodies::{
    Body, Commissioning, OpenOptions, PortSource, ServoCalibrations, observe,
    open_with_b601_jaw_turn_guard, validate_setup,
};
use sx_embodiment_commission::bench::BodyFlags;
use sx_embodiment_commission::live_imitation::{
    Config, Controller,
    policy::{Axis, live},
};
use sx_embodiment_drivers::dynamics::{Dynamics, sha256_hex};
use sx_embodiment_drivers::guidance::GuidanceProfile;
use sx_embodiment_drivers::{ActuatorChain, CommandRange, InstanceDrive, Observe, RobotLayout};

// The action layout uses the commissioned 100 Hz period. The socket exchange
// runs at the independent cadence selected by live::serve.
const PERIOD: Duration = Duration::from_millis(10);
/// The configuration identity stays at the speed it was commissioned with. `--speed` is a
/// runtime cap. The actor and controller both verify the original digest.
const COMMISSIONED_SPEED: f64 = 0.1;

const HELP: &str =
    "sx-live-imitation (--check-config | --move) --body FILE --drive FILE --commissioning FILE
  --urdf FILE --guidance FILE --joints NAMES --out-dir DIR [--exclude NAMES]
  [--share N] [--speed N] [--damping N] [--held joint=rad] [--max-seconds N] [--demonstration]";

struct Args {
    body: BodyFlags,
    urdf: PathBuf,
    guidance: PathBuf,
    joints: Vec<String>,
    held: BTreeMap<String, f64>,
    out_dir: PathBuf,
    body_document: PathBuf,
    moving: bool,
    check_config: bool,
    demonstration: bool,
    speed: f64,
    share: f64,
    damping: f64,
    max_seconds: f64,
}

impl Args {
    fn validate(&self) -> Result<(), String> {
        if self.moving == self.check_config {
            return Err("Select either --move or --check-config".into());
        }
        if self.urdf.as_os_str().is_empty()
            || self.body_document.as_os_str().is_empty()
            || self.guidance.as_os_str().is_empty()
            || self.joints.is_empty()
            || self.out_dir.as_os_str().is_empty()
        {
            return Err(HELP.into());
        }
        if !(self.speed.is_finite()
            && 0.0 < self.speed
            && self.speed <= 1.0
            && self.share.is_finite()
            && 0.0 < self.share
            && self.share <= 1.0
            && self.damping.is_finite()
            && self.damping > 0.0
            && self.max_seconds.is_finite()
            && 0.0 < self.max_seconds
            && self.max_seconds <= 3600.0)
        {
            return Err(
                "speed and share must be in (0,1], damping positive and max-seconds in (0,3600]"
                    .into(),
            );
        }
        Ok(())
    }
}

fn parse(mut args: impl Iterator<Item = String>) -> Result<Option<Args>, String> {
    let mut parsed = Args {
        body: BodyFlags::default(),
        urdf: PathBuf::new(),
        guidance: PathBuf::new(),
        joints: Vec::new(),
        held: BTreeMap::new(),
        out_dir: PathBuf::new(),
        body_document: PathBuf::new(),
        moving: false,
        check_config: false,
        demonstration: false,
        speed: 0.2,
        share: 0.25,
        damping: 0.5,
        max_seconds: 3600.0,
    };
    while let Some(arg) = args.next() {
        let mut value = || args.next().ok_or_else(|| format!("{arg} needs a value"));

        if matches!(arg.as_str(), "--drive" | "--commissioning" | "--exclude") {
            parsed.body.take(&arg, &mut value)?;
            continue;
        }
        match arg.as_str() {
            "--help" | "-h" => {
                println!("{HELP}");
                return Ok(None);
            }
            "--urdf" => parsed.urdf = value()?.into(),
            "--body" => parsed.body_document = value()?.into(),
            "--guidance" => parsed.guidance = value()?.into(),
            "--joints" => parsed.joints = value()?.split(',').map(str::to_owned).collect(),
            "--held" => {
                let entry = value()?;
                let (joint, number) = entry.split_once('=').ok_or("--held is joint=rad")?;
                let number: f64 = number.parse().map_err(|_| "bad --held angle")?;
                if joint.is_empty()
                    || !number.is_finite()
                    || parsed.held.insert(joint.to_owned(), number).is_some()
                {
                    return Err("--held joints must be unique, named and finite".into());
                }
            }
            "--out-dir" => parsed.out_dir = value()?.into(),
            "--move" => parsed.moving = true,
            "--check-config" => parsed.check_config = true,
            "--demonstration" => parsed.demonstration = true,
            "--speed" => parsed.speed = value()?.parse().map_err(|_| "bad --speed")?,
            "--share" => parsed.share = value()?.parse().map_err(|_| "bad --share")?,
            "--damping" => parsed.damping = value()?.parse().map_err(|_| "bad --damping")?,
            "--max-seconds" => {
                parsed.max_seconds = value()?.parse().map_err(|_| "bad --max-seconds")?;
            }
            _ => return Err(format!("unknown argument {arg}")),
        }
    }
    parsed.validate()?;
    Ok(Some(parsed))
}

fn read(path: &Path) -> Result<String, String> {
    std::fs::read_to_string(path).map_err(|error| format!("{}: {error}", path.display()))
}

/// One immutable snapshot: the exact parsed values opened and the raw bytes hashed.
struct Inputs {
    model: Dynamics,
    layout: RobotLayout,
    guidance: GuidanceProfile,
    config_sha: String,
    drive: InstanceDrive,
    commissioning: Commissioning,
}

fn inputs(args: &Args) -> Result<Inputs, String> {
    let urdf = read(&args.urdf)?;
    let model = Dynamics::of(&urdf, [0.0, 0.0, -9.81]).map_err(|error| error.to_string())?;
    let description_sha = sha256_hex(&urdf);
    let drive_raw = read(Path::new(&args.body.drive))?;
    let instance = serde_json::from_str::<serde_json::Value>(&drive_raw)
        .map_err(|error| error.to_string())?["instance"]
        .as_str()
        .ok_or("drive names no instance")?
        .to_owned();
    let drive = InstanceDrive::parse(&drive_raw, &instance).map_err(|error| error.to_string())?;

    let path = &args.body_document;
    let document: serde_json::Value =
        serde_json::from_str(&read(path)?).map_err(|e| e.to_string())?;
    let digest = document["assets"]
        .as_array()
        .and_then(|assets| {
            assets
                .iter()
                .find(|v| v["asset"]["role"] == "description" && v["asset"]["format"] == "urdf")
        })
        .and_then(|v| v["asset"]["content"]["sha256"].as_str());
    if document["id"].as_str() != Some(&drive.embodiment) || digest != Some(&description_sha) {
        return Err("body, drive and assigned URDF description disagree".into());
    }
    let layout_path = path.with_file_name("action-layout.json");
    let layout =
        RobotLayout::parse(&read(&layout_path)?, &drive.instance).map_err(|e| e.to_string())?;
    layout.check_drive(&drive).map_err(|e| e.to_string())?;
    if u128::from(layout.period_ns) != PERIOD.as_nanos() {
        return Err("unsupported B601 control period".into());
    }
    let drive_sha = sha256_hex(&drive_raw);
    let commissioning_raw = read(Path::new(&args.body.commissioning))?;
    let mut commissioning =
        Commissioning::parse(&commissioning_raw, &instance).map_err(|error| error.to_string())?;
    commissioning
        .out_of_service
        .extend(args.body.exclude.iter().cloned());
    for joint in &args.joints {
        if commissioning.unidentified.contains(joint) {
            return Err(format!(
                "{joint} is commissioned as unidentified; qualify its dynamics before teaching"
            ));
        }
    }
    let mut documents = BTreeMap::from([
        ("urdf".to_owned(), urdf),
        ("drive".to_owned(), drive_raw),
        ("commissioning".to_owned(), commissioning_raw),
    ]);

    let text = read(&args.guidance)?;
    let mut profile = GuidanceProfile::parse(&text, &description_sha, &drive_sha)
        .map_err(|error| error.to_string())?;
    profile.use_native_travel();
    profile.free_elbows();
    for setting in profile.settings() {
        if !model
            .tree()
            .joints()
            .iter()
            .any(|joint| joint.name == setting.joint)
        {
            return Err(format!(
                "guidance names unknown physical joint {}",
                setting.joint
            ));
        }
    }
    for joint in &args.joints {
        if profile.joint_settings(joint).is_none() {
            return Err(format!("guidance does not cover selected joint {joint}"));
        }
    }
    documents.insert("guidance".to_owned(), text);

    // Match the installed joint-space assignment. Runtime speed and hand-guidance
    // transformations do not change the bytes signed off at commissioning.
    let description = serde_json::json!({
        "documents": documents, "joints": args.joints, "held": args.held,
        "exclude": args.body.exclude, "provisional": args.body.provisional,
        "speed": COMMISSIONED_SPEED, "share": args.share, "damping": args.damping,
        "period_s": PERIOD.as_secs_f64()
    });
    Ok(Inputs {
        model,
        layout,
        guidance: profile,
        config_sha: sha256_hex(&description.to_string()),
        drive,
        commissioning,
    })
}

struct Terminal(Termios);

impl Terminal {
    fn raw() -> Result<Self, String> {
        if !io::stdin().is_terminal() || !io::stdout().is_terminal() {
            return Err("--move requires a local interactive terminal".into());
        }
        let original = termios::tcgetattr(io::stdin()).map_err(|error| error.to_string())?;
        let mut raw = original.clone();
        termios::cfmakeraw(&mut raw);
        termios::tcsetattr(io::stdin(), SetArg::TCSANOW, &raw)
            .map_err(|error| error.to_string())?;
        Ok(Self(original))
    }
}

impl Drop for Terminal {
    fn drop(&mut self) {
        let _ = termios::tcsetattr(io::stdin(), SetArg::TCSANOW, &self.0);
    }
}

fn run() -> Result<(), String> {
    let args = std::env::args().skip(1);
    let Some(args) = parse(args)? else {
        return Ok(());
    };
    run_args(&args)
}

fn native_ranges<C: ActuatorChain>(
    body: &C,
    layout: &RobotLayout,
) -> Result<Vec<CommandRange>, String> {
    body.axes()
        .iter()
        .zip(body.commandable())
        .map(|(axis, native)| {
            let declared = layout
                .controls
                .iter()
                .find(|c| c.joint == axis.joint)
                .ok_or_else(|| format!("missing layout range for {}", axis.joint))?;
            let range = CommandRange {
                lower: native.lower.max(declared.lower),
                upper: native.upper.min(declared.upper),
            };
            if range.lower > range.upper {
                return Err(format!("empty range for {}", axis.joint));
            }
            Ok(range)
        })
        .collect::<Result<Vec<_>, String>>()
}

fn signals() -> Result<(Arc<AtomicBool>, Arc<AtomicBool>), String> {
    // Block handled signals before any hardware/control threads are created.
    let mut signals = SigSet::empty();
    for signal in [
        Signal::SIGINT,
        Signal::SIGTERM,
        Signal::SIGHUP,
        Signal::SIGQUIT,
    ] {
        signals.add(signal);
    }
    signal::pthread_sigmask(SigmaskHow::SIG_BLOCK, Some(&signals), None)
        .map_err(|error| error.to_string())?;
    let interrupted = Arc::new(AtomicBool::new(false));
    let exit_requested = Arc::new(AtomicBool::new(false));
    {
        let interrupted = Arc::clone(&interrupted);
        let exit_requested = Arc::clone(&exit_requested);
        thread::Builder::new()
            .name("sx-live-imitation-signals".to_owned())
            .spawn(move || {
                while let Ok(signal) = signals.wait() {
                    if signal == Signal::SIGINT {
                        exit_requested.store(true, Ordering::Release);
                    } else {
                        interrupted.store(true, Ordering::Release);
                    }
                }
                interrupted.store(true, Ordering::Release);
            })
            .map_err(|error| error.to_string())?;
    }
    Ok((interrupted, exit_requested))
}

fn run_args(args: &Args) -> Result<(), String> {
    let snapshot = inputs(args)?;
    live::validate(
        &snapshot.config_sha,
        &snapshot.drive.embodiment,
        &args.out_dir,
        args.check_config,
        args.demonstration,
    )?;
    if args.check_config {
        validate_setup(
            &snapshot.drive,
            &snapshot.commissioning,
            &ServoCalibrations::new(),
            OpenOptions::default(),
        )
        .map_err(|error| error.to_string())?;
        println!("Resolved registered motor and bridge bindings without opening devices.");
        println!(
            "Local configuration parsed. Configuration {}. No hardware opened; live control preflight has not run.",
            snapshot.config_sha
        );
        return Ok(());
    }
    if !io::stdin().is_terminal() || !io::stdout().is_terminal() {
        return Err("--move requires a local interactive terminal".into());
    }
    std::fs::create_dir_all(&args.out_dir).map_err(|error| error.to_string())?;

    let (interrupted, exit_requested) = signals()?;
    let expected: [i8; 2] = serde_json::from_slice(
        &std::fs::read(args.out_dir.join("jaw-turns.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    let (controller, axes) = prepare(snapshot, args, expected, &mut SystemPorts::system())?;
    let _terminal = Terminal::raw()?;
    live::serve(
        controller,
        axes,
        &args.out_dir,
        &interrupted,
        &exit_requested,
        args.demonstration,
    )
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            // The SSH operator reads this prefix to identify release outcomes.
            eprintln!("sx-teach: {error}");
            ExitCode::FAILURE
        }
    }
}

fn prepare(
    snapshot: Inputs,
    args: &Args,
    expected: [i8; 2],
    ports: &mut dyn PortSource,
) -> Result<(Controller<Body>, Vec<Axis>), String> {
    let calibrations = ServoCalibrations::new();
    let controller_config = Config {
        joints: args.joints.clone(),
        held: args.held.clone(),
        speed: args.speed,
        share: args.share,
        damping: args.damping,
        period: PERIOD,
        max_seconds: args.max_seconds,
    };
    let turns = {
        let mut observer = observe(
            &snapshot.drive,
            &snapshot.commissioning,
            &calibrations,
            OpenOptions::default(),
            ports,
        )
        .map_err(|e| e.to_string())?;
        let readings = observer.read_positions();
        sx_embodiment_bodies::b601_jaw::resolve_startup_turns(
            observer.axes(),
            &readings,
            Instant::now(),
            sx_embodiment_bodies::b601_jaw::alternate_turn(&snapshot.drive.embodiment),
        )?
    };
    if turns != expected {
        return Err("Jaw turn changed since preflight".into());
    }
    let body = open_with_b601_jaw_turn_guard(
        &snapshot.drive,
        &snapshot.commissioning,
        &calibrations,
        OpenOptions::default(),
        ports,
        turns,
    )
    .map_err(|e| e.to_string())?;

    let command_ranges = native_ranges(&body, &snapshot.layout)?;
    for name in ["left_gripper_joint1", "right_gripper_joint1"] {
        if !controller_config.joints.iter().any(|j| j == name)
            || !body
                .axes()
                .iter()
                .any(|axis| axis.joint == name && axis.gripper)
        {
            return Err(format!(
                "B601 recording requires the commissioned jaw axis {name}"
            ));
        }
    }

    let axes = live::axes(&body, Some(&command_ranges), Some(&snapshot.guidance))?;
    let mut controller = Controller::with_guidance(
        body,
        snapshot.model,
        controller_config,
        Some(snapshot.guidance),
    )?;
    controller.set_guided_ranges(command_ranges)?;
    Ok((controller, axes))
}

#[cfg(test)]
#[path = "../../tests/support/live_imitation.rs"]
mod tests;
