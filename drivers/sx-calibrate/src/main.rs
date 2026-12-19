//! `sx-calibrate`: calibrate any robot of the registry from views of a ChArUco board.
//!
//! ```text
//! sx-calibrate detect --board <board> <capture>
//!     the board's pose in every image of a capture, as JSON lines
//! sx-calibrate fit --board <board> [--board-on <link>] [--trust <camera>]...
//!                  (--robot <robot directory> | --urdf <body.urdf> --camera <name>=<optical frame>...)
//!                  <capture>...
//!     joint zeros, camera mounts and where the board sits, as JSON
//! ```
//!
//! `<board>` is `<across>x<down>:<square m>:<marker m>` (`DICT_4X4_50`), as `5x7:0.025:0.018`.
//! The board is fixed to `--board-on`, a link of the description: the root (the default)
//! when it lies on the table, a hand when the arm carries it past a fixed or head camera.
//! `--robot` is a robot directory as the station holds it: its `media-plan.json` names the
//! cameras and their frames and `drive.json` the instance; the description is its
//! `body.urdf` unless `--urdf` gives one. `--trust` holds a camera's described mount.

use std::path::Path;
use std::process::ExitCode;

use serde_json::json;
use sx_calibrate::board::Board;
use sx_calibrate::fit::{Camera, Sighting, Target, fit};
use sx_calibrate::pose::pose_to_rows;
use sx_calibrate::views::{Capture, grey};
use sx_embodiment_drivers::kinematics::Tree;
use sx_embodiment_drivers::media::MediaPlan;
use sx_jaw::detect::Detector;

const USAGE: &str = "usage: sx-calibrate detect --board <across>x<down>:<square m>:<marker m> <capture>
       sx-calibrate fit --board <board> [--board-on <link>] [--trust <camera>]...
                        (--robot <robot directory> | --urdf <body.urdf> --camera <name>=<optical frame>...)
                        <capture>...";

fn read(path: &Path) -> Result<String, String> {
    std::fs::read_to_string(path).map_err(|error| format!("{}: {error}", path.display()))
}

fn detect(board: &Board, directory: &Path) -> Result<(), String> {
    let capture = Capture::open(directory)?;
    let mut detector = Detector::new();
    for view in &capture.views {
        for (camera, path) in &view.images {
            let image = grey(path)?;
            let sighted = board.sight(&image, &mut detector);
            let solved = board.pose(&capture.lenses[camera], &sighted);
            let corners = solved.as_ref().map_or(&sighted, |(_, kept)| kept);
            println!(
                "{}",
                json!({
                    "view": view.index,
                    "camera": camera,
                    "corners": corners.len(),
                    "ids": corners.iter().map(|c| c.id).collect::<Vec<_>>(),
                    "pixels": corners.iter().map(|c| c.pixel).collect::<Vec<_>>(),
                    "rms_px": solved.as_ref().map(|(s, _)| s.rms_px),
                    "camera_from_board": solved.as_ref().map(|(s, _)| pose_to_rows(&s.camera_from_target)),
                })
            );
        }
    }
    Ok(())
}

/// The cameras a robot directory's media plan declares, each with its frame.
fn declared(robot: &Path) -> Result<Vec<(String, String)>, String> {
    let drive: serde_json::Value = serde_json::from_str(&read(&robot.join("drive.json"))?)
        .map_err(|error| format!("drive.json: {error}"))?;
    let instance = drive["instance"]
        .as_str()
        .ok_or("drive.json names no instance")?;
    let plan = MediaPlan::parse(&read(&robot.join("media-plan.json"))?, instance)
        .map_err(|error| error.to_string())?;
    Ok(plan
        .tracks
        .iter()
        .flat_map(|track| &track.views)
        .map(|view| (view.camera.clone(), view.mount_frame.clone()))
        .collect())
}

#[derive(Default)]
struct Flags<'a> {
    board: Option<Board>,
    on: Option<&'a str>,
    robot: Option<&'a Path>,
    urdf: Option<&'a Path>,
    cameras: Vec<(String, String)>,
    trusted: Vec<&'a str>,
    captures: Vec<&'a str>,
}

fn flags<'a>(args: &[&'a str]) -> Result<Flags<'a>, String> {
    let mut flags = Flags::default();
    let mut rest = args.iter().copied();
    while let Some(arg) = rest.next() {
        let mut value = || rest.next().ok_or(USAGE);
        match arg {
            "--board" => flags.board = Some(value()?.parse()?),
            "--board-on" => flags.on = Some(value()?),
            "--robot" => flags.robot = Some(Path::new(value()?)),
            "--urdf" => flags.urdf = Some(Path::new(value()?)),
            "--trust" => flags.trusted.push(value()?),
            "--camera" => {
                let (name, frame) = value()?.split_once('=').ok_or(USAGE)?;
                flags.cameras.push((name.to_owned(), frame.to_owned()));
            }
            flag if flag.starts_with("--") => return Err(format!("{flag}: unknown\n{USAGE}")),
            capture => flags.captures.push(capture),
        }
    }
    Ok(flags)
}

fn solve(flags: Flags) -> Result<(), String> {
    let board = flags.board.ok_or(USAGE)?;
    let mut named = flags.cameras;
    let stated: Vec<String> = named.iter().map(|(name, _)| name.clone()).collect();
    if let Some(robot) = flags.robot {
        // A frame given here stands in for the plan's; the plan may list a camera per track.
        for (camera, frame) in declared(robot)? {
            if !named.iter().any(|(name, _)| name == &camera) {
                named.push((camera, frame));
            }
        }
    }
    for (at, (camera, frame)) in named.iter().enumerate() {
        if let Some((_, other)) = named[..at].iter().find(|(name, _)| name == camera) {
            return Err(format!(
                "--camera {camera}: given as {other} and as {frame}"
            ));
        }
    }
    // The plan's frame is the link a camera is mounted on, which need not be its optical
    // frame (z out of the lens): a mount is held only where the frame was stated.
    if let Some(camera) = flags
        .trusted
        .iter()
        .find(|camera| !stated.iter().any(|name| name == *camera))
    {
        return Err(format!(
            "--trust {camera}: state its optical frame with --camera {camera}=<frame>"
        ));
    }
    let urdf = flags
        .urdf
        .map(Path::to_path_buf)
        .or_else(|| flags.robot.map(|robot| robot.join("body.urdf")))
        .ok_or(USAGE)?;
    if named.is_empty() || flags.captures.is_empty() {
        return Err(USAGE.into());
    }
    let tree =
        Tree::parse(&read(&urdf)?).map_err(|error| format!("{}: {error}", urdf.display()))?;
    let target = Target {
        board,
        on: flags.on.unwrap_or(tree.root()).to_owned(),
    };
    let mut detector = Detector::new();
    let mut cameras: Vec<Camera> = Vec::new();
    let mut sightings = Vec::new();
    for directory in flags.captures {
        let capture = Capture::open(Path::new(directory))?;
        for (camera, optical) in &named {
            // A capture holds the cameras that were recording; another may hold the rest.
            let Some(lens) = capture.lens(camera)? else {
                continue;
            };
            if !cameras.iter().any(|known| &known.camera == camera) {
                cameras.push(Camera {
                    camera: camera.clone(),
                    optical: optical.clone(),
                    trusted: flags.trusted.contains(&camera.as_str()),
                });
            }
            for view in &capture.views {
                let Some(path) = view.images.get(camera) else {
                    continue;
                };
                let sighted = board.sight(&grey(path)?, &mut detector);
                if let Some((solved, corners)) = board.pose(lens, &sighted) {
                    sightings.push(Sighting {
                        source: format!("{directory}:{}", view.index),
                        camera: camera.clone(),
                        lens: lens.clone(),
                        position: view.position.clone(),
                        corners,
                        camera_from_board: solved.camera_from_target,
                    });
                }
            }
        }
    }
    let solution = fit(&tree, &target, &cameras, &sightings)?;
    println!(
        "{}",
        serde_json::to_string_pretty(&solution).map_err(|error| error.to_string())?
    );
    Ok(())
}

fn run() -> Result<(), String> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.iter().map(String::as_str).collect::<Vec<_>>()[..] {
        ["detect", "--board", board, directory] => detect(&board.parse()?, Path::new(directory)),
        ["fit", ref rest @ ..] => solve(flags(rest)?),
        _ => Err(USAGE.into()),
    }
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("sx-calibrate: {error}");
            ExitCode::FAILURE
        }
    }
}
