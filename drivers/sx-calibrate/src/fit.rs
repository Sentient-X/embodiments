//! The calibration fit: joint zeros, camera mounts and where the board sits, from the board's
//! corners in the cameras' images. It knows no body: the description says which joints lie
//! between a camera and the board, and that decides what is estimated.
//!
//! The board is fixed to one link of the description: the root when it is taped to the table
//! and the cameras ride the arms, a hand when a fixed or head camera watches the arm carry
//! it. Each sighted corner is one measurement in pixels. Its prediction runs the whole
//! chain: the description at the reported joint angles plus each joint's zero correction,
//! the camera's mount on the link that carries it, the board's pose on its link, the lens.
//! Every camera sights the same board, so the board ties them into one frame.
//!
//! What the views cannot tell apart is not estimated, and the answer says why:
//!
//! - a joint above both the camera and the board moves them together;
//! - the joint that turns the camera's own link only turns the camera about that joint's
//!   axis, which a mount rotation reproduces exactly, so it is estimated only when the
//!   camera's described mount is trusted; the joint that turns the board's own link
//!   likewise;
//! - a joint that never moved in the views;
//! - a camera with no joint between it and the board has nothing to say about joints: its
//!   mount is read off the fitted board instead.
//!
//! Views are split before anything is fitted: every fourth is held out, and the answer is
//! judged on those.

use std::collections::BTreeMap;

use nalgebra::{DMatrix, DVector, Isometry3, Matrix3, Point3, Rotation3, Translation3, Vector3};
use serde::Serialize;
use sx_embodiment_drivers::kinematics::{JointType, Transform, Tree};
use sx_jaw::lens::Lens;

use crate::board::{Board, Corner};
use crate::pose::{Pose, pose_to_rows};
use crate::solve::{levenberg, soft_l1};

/// The least a joint must have moved across the fitted views for its zero to be estimated.
pub const MIN_TRAVEL_RAD: f64 = 0.1;
/// A corner's pixel noise the residuals are scaled by.
pub const CORNER_SIGMA_PX: f64 = 0.5;
/// Every `HELD_OUT_EVERY`-th view of a camera is kept out of the fit.
pub const HELD_OUT_EVERY: usize = 4;
/// The fewest fitted views a camera whose mount is estimated needs.
pub const MIN_VIEWS: usize = 8;

/// One camera's view of the board with where the joints were.
#[derive(Clone, Debug)]
pub struct Sighting {
    /// The capture and view it came from, for the report.
    pub source: String,
    pub camera: String,
    /// The lens this view was taken through: captures may differ in raster or intrinsics.
    pub lens: Lens,
    /// Every joint between the camera and the board, by name; one the body does not report
    /// (a finger elsewhere on the body) may be absent and holds its zero.
    pub position: BTreeMap<String, f64>,
    pub corners: Vec<Corner>,
    pub camera_from_board: Pose,
}

/// A camera of the body.
#[derive(Clone, Debug)]
pub struct Camera {
    pub camera: String,
    /// The camera's optical frame in the description.
    pub optical: String,
    /// Hold the description's mount instead of estimating it.
    pub trusted: bool,
}

/// The board and the description link it is fixed to.
#[derive(Clone, Debug)]
pub struct Target {
    pub board: Board,
    pub on: String,
}

#[must_use]
pub fn pose_of_transform(t: &Transform) -> Pose {
    let rotation = Matrix3::new(t[0], t[1], t[2], t[4], t[5], t[6], t[8], t[9], t[10]);
    Isometry3::from_parts(
        Translation3::new(t[3], t[7], t[11]),
        Rotation3::from_matrix_unchecked(rotation).into(),
    )
}

/// Where a frame sits in the tree: the nearest link above it a joint moves (the root when
/// none does) and the moving joints from the root to that link, root first.
struct Mounting {
    carrier: usize,
    frame: usize,
    chain: Vec<String>,
}

fn mounting(tree: &Tree, frame: &str) -> Result<Mounting, String> {
    let index = tree
        .links()
        .iter()
        .position(|link| link == frame)
        .ok_or_else(|| format!("{frame} is not a link of the description"))?;
    let above = |child: usize| {
        tree.placed_joints()
            .iter()
            .find(|joint| joint.child == child)
    };
    let mut at = index;
    let mut carrier = None;
    let mut chain = Vec::new();
    while let Some(joint) = above(at) {
        if joint.kind != JointType::Fixed {
            carrier.get_or_insert(joint.child);
            if !chain.contains(&joint.leader) {
                chain.push(joint.leader.clone());
            }
        }
        at = joint.parent;
    }
    chain.reverse();
    Ok(Mounting {
        carrier: carrier.unwrap_or(at),
        frame: index,
        chain,
    })
}

/// How one camera's views agree with the answer.
#[derive(Clone, Debug, Serialize)]
pub struct Agreement {
    pub views: usize,
    pub corners: usize,
    /// Root mean square corner error, pixels.
    pub rms_px: f64,
    /// The board placed through the body and this view against the fitted board, per view:
    /// median and worst distance (mm) and angle (degrees).
    pub median_mm: f64,
    pub worst_mm: f64,
    pub median_deg: f64,
    pub worst_deg: f64,
}

/// One joint's zero correction: add it to the angle the joint reports.
#[derive(Clone, Debug, Serialize)]
pub struct Zero {
    pub joint: String,
    pub correction_rad: f64,
    /// One standard deviation, from the fit's own residuals; `None` when not estimated.
    pub deviation_rad: Option<f64>,
    /// Why it was left at zero, when it was.
    pub left: Option<&'static str>,
}

/// How a camera's mount in the answer came about.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum MountSource {
    /// Estimated with the joint zeros.
    Fitted,
    /// The description's, held.
    Described,
    /// Read off the fitted board: no joint lies between this camera and the board.
    FromBoard,
}

/// One camera's mount.
#[derive(Clone, Debug, Serialize)]
pub struct Mount {
    pub camera: String,
    pub source: MountSource,
    pub carrier: String,
    pub optical: String,
    /// `carrier_from_optical`, row-major.
    pub carrier_from_optical: [[f64; 4]; 4],
    /// How far it is from the description's: mm and degrees.
    pub from_description_mm: f64,
    pub from_description_deg: f64,
    pub fitted: Agreement,
    pub held_out: Agreement,
}

/// The fit's answer.
#[derive(Clone, Debug, Serialize)]
pub struct Solution {
    pub root: String,
    pub zeros: Vec<Zero>,
    pub mounts: Vec<Mount>,
    /// The link the board is fixed to and `link_from_board`, row-major.
    pub board_on: String,
    pub board_on_from_board: [[f64; 4]; 4],
    /// Combinations of the zeros above that these views do not determine.
    pub undetermined: Vec<Undetermined>,
    pub iterations: usize,
}

/// A combination of joint zeros the views cannot tell from the mounts and the board's pose:
/// it is held at the description's, and the zeros named in it are only right up to it.
#[derive(Clone, Debug, Serialize)]
pub struct Undetermined {
    /// The share of what the views say about this combination that the mounts and the
    /// board's pose do not absorb; under [`ABSORBED`].
    pub share: f64,
    /// Each joint's weight in the combination (unit length over all).
    pub joints: BTreeMap<String, f64>,
}

/// A combination of zeros is held when the mounts and the board's pose absorb all but this
/// share of what the views say about it. On a two-arm body sighting a table board the one
/// true ambiguity (both shoulders against the board's tilt) keeps a ten-thousandth; the
/// weakest combinations the views do determine keep a thousandth and more, and holding
/// those made the held-out views worse.
pub const ABSORBED: f64 = 3e-4;

/// The combinations of the first `zeros` parameters that the other parameters absorb, from
/// the fit's normal matrix: the zeros' own information against what is left of it once the
/// others are free (its Schur complement), compared direction by direction.
fn absorbed(normal: &DMatrix<f64>, zeros: usize) -> Vec<(f64, DVector<f64>)> {
    let others = normal.nrows() - zeros;
    if zeros == 0 || others == 0 {
        return Vec::new();
    }
    let own = normal.view((0, 0), (zeros, zeros)).into_owned();
    let cross = normal.view((0, zeros), (zeros, others)).into_owned();
    let rest = normal.view((zeros, zeros), (others, others)).into_owned();
    let Ok(inverse) = rest.pseudo_inverse(1e-12) else {
        return Vec::new();
    };
    let left = &own - &cross * inverse * cross.transpose();
    let eigen = own.symmetric_eigen();
    let top = eigen.eigenvalues.max();
    let whiten = &eigen.eigenvectors
        * DMatrix::from_diagonal(
            &eigen
                .eigenvalues
                .map(|value| 1.0 / value.max(1e-12 * top).sqrt()),
        )
        * eigen.eigenvectors.transpose();
    let shares = (&whiten * left * &whiten).symmetric_eigen();
    (0..zeros)
        .filter(|k| shares.eigenvalues[*k] < ABSORBED)
        .map(|k| {
            let direction = &whiten * shares.eigenvectors.column(k);
            (
                shares.eigenvalues[k].max(0.0),
                &direction / direction.norm(),
            )
        })
        .collect()
}

/// An orthonormal basis of the zeros at right angles to every held combination.
fn complement(zeros: usize, held: &[(f64, DVector<f64>)]) -> DMatrix<f64> {
    let directions = DMatrix::from_columns(
        &held
            .iter()
            .map(|(_, direction)| direction.clone())
            .collect::<Vec<_>>(),
    );
    let gram = (directions.transpose() * &directions)
        .pseudo_inverse(1e-12)
        .unwrap_or_else(|_| DMatrix::zeros(held.len(), held.len()));
    let onto = DMatrix::identity(zeros, zeros) - &directions * gram * directions.transpose();
    let eigen = onto.symmetric_eigen();
    let kept: Vec<_> = (0..zeros)
        .filter(|k| eigen.eigenvalues[*k] > 0.5)
        .map(|k| eigen.eigenvectors.column(k).into_owned())
        .collect();
    if kept.is_empty() {
        DMatrix::zeros(zeros, 0)
    } else {
        DMatrix::from_columns(&kept)
    }
}

struct Seen<'a> {
    camera: &'a Camera,
    mounting: Mounting,
    /// The joints between this camera and the board.
    between: Vec<String>,
    described: Pose,
    seed: Pose,
    fit: Vec<&'a Sighting>,
    held: Vec<&'a Sighting>,
}

impl Seen<'_> {
    fn estimated(&self) -> bool {
        !self.camera.trusted && !self.between.is_empty()
    }
}

/// `board link_from_carrier` at a sighting's joint angles plus `zeros`.
fn across(
    tree: &Tree,
    board: &Mounting,
    seen: &Seen,
    sighting: &Sighting,
    zeros: &BTreeMap<&str, f64>,
) -> Result<Pose, String> {
    let poses = tree
        .link_poses(|name| {
            // A joint the capture does not report (a finger) holds its zero.
            Some(
                sighting.position.get(name).copied().unwrap_or(0.0)
                    + zeros.get(name).copied().unwrap_or(0.0),
            )
        })
        .map_err(|error| error.to_string())?;
    Ok(pose_of_transform(&poses[board.frame]).inverse()
        * pose_of_transform(&poses[seen.mounting.carrier]))
}

/// Each of a sighting's corners, predicted less sighted, in pixels. A corner the lens cannot
/// place counts as far off.
fn errors(
    target: &Target,
    carried: Result<Pose, String>,
    sighting: &Sighting,
    mount: &Pose,
    link_from_board: &Pose,
) -> Vec<[f64; 2]> {
    const LOST: [f64; 2] = [1e3, 1e3];
    let Ok(link_from_carrier) = carried else {
        return vec![LOST; sighting.corners.len()];
    };
    let camera_from_board = (link_from_carrier * mount).inverse() * link_from_board;
    sighting
        .corners
        .iter()
        .map(|corner| {
            let at = target.board.corner(corner.id);
            let p = camera_from_board * Point3::new(at[0], at[1], at[2]);
            sighting
                .lens
                .project([p.x, p.y, p.z])
                .map_or(LOST, |q| [q[0] - corner.pixel[0], q[1] - corner.pixel[1]])
        })
        .collect()
}

/// A camera's mount from the motions between views (hand-eye, `A X = X B`): the rotation
/// that turns each camera motion's axis onto the carrier's, then the least-squares shift.
/// It needs no starting mount, so a description that has the camera a quarter turn off
/// still starts the fit in the right place.
fn hand_eye(carrier: &[Pose], camera_from_board: &[Pose]) -> Option<Pose> {
    let mut correlation = Matrix3::zeros();
    let mut motions = Vec::new();
    for i in 0..carrier.len() {
        for j in i + 1..carrier.len() {
            let a = carrier[i].inverse() * carrier[j];
            let b = camera_from_board[i] * camera_from_board[j].inverse();
            let (alpha, beta) = (a.rotation.scaled_axis(), b.rotation.scaled_axis());
            if alpha.norm() < 0.05 {
                continue;
            }
            correlation += alpha * beta.transpose();
            motions.push((a, b));
        }
    }
    if motions.len() < 3 {
        return None;
    }
    let svd = correlation.svd(true, true);
    let (u, v_t) = (svd.u?, svd.v_t?);
    // Two turning axes at least, or the rotation about the one is free.
    if svd.singular_values[1] < 1e-3 * svd.singular_values[0] {
        return None;
    }
    let mut flip = Matrix3::identity();
    if (u * v_t).determinant() < 0.0 {
        flip[(2, 2)] = -1.0;
    }
    let rotation = Rotation3::from_matrix_unchecked(u * flip * v_t);
    let mut normal = Matrix3::zeros();
    let mut right = Vector3::zeros();
    for (a, b) in &motions {
        let m = a.rotation.to_rotation_matrix().into_inner() - Matrix3::identity();
        let rhs = rotation * b.translation.vector - a.translation.vector;
        normal += m.transpose() * m;
        right += m.transpose() * rhs;
    }
    let shift = normal.try_inverse()? * right;
    Some(Isometry3::from_parts(
        Translation3::from(shift),
        rotation.into(),
    ))
}

fn adjusted(seed: &Pose, x: &[f64]) -> Pose {
    Isometry3::from_parts(
        Translation3::from(seed.translation.vector + Vector3::new(x[3], x[4], x[5])),
        (Rotation3::new(Vector3::new(x[0], x[1], x[2])) * seed.rotation.to_rotation_matrix())
            .into(),
    )
}

fn median(values: &mut [f64]) -> f64 {
    values.sort_by(f64::total_cmp);
    values.get(values.len() / 2).copied().unwrap_or(f64::NAN)
}

/// The pose nearest the middle of where `poses` sit.
fn middle(poses: &[Pose]) -> Option<Pose> {
    let mut centre = Vector3::zeros();
    for pose in poses {
        centre += pose.translation.vector / poses.len() as f64;
    }
    poses.iter().copied().min_by(|a, b| {
        (a.translation.vector - centre)
            .norm()
            .total_cmp(&(b.translation.vector - centre).norm())
    })
}

/// Why a joint between a camera and the board is not estimated, if it is not.
fn why_left(joint: &str, slides: bool, board: &Mounting, seen: &[Seen]) -> Option<&'static str> {
    if board.chain.last().is_some_and(|last| last == joint) {
        return Some(
            "turns the board's own link: the views cannot tell it from where the board sits",
        );
    }
    let through: Vec<&Seen> = seen
        .iter()
        .filter(|seen| seen.between.iter().any(|name| name == joint))
        .collect();
    if through.iter().all(|seen| {
        seen.estimated() && seen.mounting.chain.last().is_some_and(|last| last == joint)
    }) {
        return Some(
            "turns the camera's own link: a camera on that link cannot tell it from its mount",
        );
    }
    if slides {
        return Some("slides: only turning joints are fitted");
    }
    let angles = || {
        through
            .iter()
            .flat_map(|seen| seen.fit.iter())
            .filter_map(move |sighting| sighting.position.get(joint).copied())
    };
    let travel =
        angles().fold(f64::NEG_INFINITY, f64::max) - angles().fold(f64::INFINITY, f64::min);
    (travel < MIN_TRAVEL_RAD).then_some("did not move in the views")
}

/// Fit `sightings` of `target` taken by `cameras` on the body `tree` describes.
///
/// # Errors
///
/// A frame the description lacks, a camera whose mount is estimated from under
/// [`MIN_VIEWS`] fitted views or from views that do not turn about two axes, and no camera
/// with a joint between it and the board.
#[allow(clippy::too_many_lines)] // one pass: split, seed, solve, judge
pub fn fit(
    tree: &Tree,
    target: &Target,
    cameras: &[Camera],
    sightings: &[Sighting],
) -> Result<Solution, String> {
    let board = mounting(tree, &target.on)?;
    let rest = tree
        .link_poses(|_| Some(0.0))
        .map_err(|error| error.to_string())?;
    let mut seen = Vec::new();
    for camera in cameras {
        let mounting = mounting(tree, &camera.optical)?;
        let between: Vec<String> = mounting
            .chain
            .iter()
            .filter(|joint| !board.chain.contains(joint))
            .chain(
                board
                    .chain
                    .iter()
                    .filter(|joint| !mounting.chain.contains(joint)),
            )
            .cloned()
            .collect();
        let (mut fit, mut held) = (Vec::new(), Vec::new());
        for (index, sighting) in sightings
            .iter()
            .filter(|sighting| sighting.camera == camera.camera)
            .enumerate()
        {
            // A joint between the camera and the board that a view lacks would be placed
            // at zero and bend every other answer.
            if let Some(joint) = between
                .iter()
                .find(|joint| !sighting.position.contains_key(*joint))
            {
                return Err(format!(
                    "{} reports no {joint}, which lies between {} and the board",
                    sighting.source, camera.camera
                ));
            }
            if index % HELD_OUT_EVERY == HELD_OUT_EVERY - 1 {
                held.push(sighting);
            } else {
                fit.push(sighting);
            }
        }
        if fit.is_empty() {
            continue;
        }
        let described = pose_of_transform(&rest[mounting.carrier]).inverse()
            * pose_of_transform(&rest[mounting.frame]);
        seen.push(Seen {
            camera,
            mounting,
            between,
            described,
            seed: described,
            fit,
            held,
        });
    }
    if !seen.iter().any(|seen| !seen.between.is_empty()) {
        return Err(format!(
            "no camera has a view with a joint between it and the board on {}",
            target.on
        ));
    }
    // Which zeros are estimated.
    let mut zeros: Vec<Zero> = Vec::new();
    for joint in seen.iter().flat_map(|seen| seen.between.iter()) {
        if !zeros.iter().any(|zero| &zero.joint == joint) {
            zeros.push(Zero {
                joint: joint.clone(),
                correction_rad: 0.0,
                deviation_rad: None,
                left: why_left(
                    joint,
                    tree.joints()
                        .iter()
                        .any(|axis| &axis.name == joint && axis.kind == JointType::Prismatic),
                    &board,
                    &seen,
                ),
            });
        }
    }
    let names: Vec<String> = zeros
        .iter()
        .filter(|zero| zero.left.is_none())
        .map(|zero| zero.joint.clone())
        .collect();
    // Seeds: each estimated mount by hand-eye at the description's zeros, the board from
    // every view through a camera that has joints between.
    let none = BTreeMap::new();
    let mut boards = Vec::new();
    for at in 0..seen.len() {
        if seen[at].between.is_empty() {
            continue;
        }
        let carried: Vec<Pose> = seen[at]
            .fit
            .iter()
            .map(|sighting| across(tree, &board, &seen[at], sighting, &none))
            .collect::<Result<_, _>>()?;
        let sighted: Vec<Pose> = seen[at].fit.iter().map(|s| s.camera_from_board).collect();
        if seen[at].estimated() {
            let name = &seen[at].camera.camera;
            if sighted.len() < MIN_VIEWS {
                return Err(format!(
                    "{name} has {} views to fit; its mount needs at least {MIN_VIEWS}, or trust the described mount",
                    sighted.len()
                ));
            }
            seen[at].seed = hand_eye(&carried, &sighted).ok_or_else(|| {
                format!("{name}'s views do not turn about two axes, so they cannot place its mount: add views or trust the described mount")
            })?;
        }
        let seed = seen[at].seed;
        boards.extend(carried.iter().zip(&sighted).map(|(g, c)| g * seed * c));
    }
    let board_seed = middle(&boards).ok_or("no view")?;

    let solved: Vec<usize> = (0..seen.len())
        .filter(|at| !seen[*at].between.is_empty())
        .collect();
    let free: Vec<usize> = solved
        .iter()
        .copied()
        .filter(|at| seen[*at].estimated())
        .collect();
    let corners: usize = solved
        .iter()
        .flat_map(|at| seen[*at].fit.iter())
        .map(|sighting| sighting.corners.len())
        .sum();
    let fixed = 6 * free.len() + 6;
    let unpack = |basis: &DMatrix<f64>, x: &DVector<f64>| {
        let turned = basis * x.rows(0, basis.ncols());
        let corrections: BTreeMap<&str, f64> = names
            .iter()
            .enumerate()
            .map(|(k, name)| (name.as_str(), turned[k]))
            .collect();
        let mut mounts: Vec<Pose> = seen.iter().map(|seen| seen.seed).collect();
        for (k, at) in free.iter().enumerate() {
            let from = basis.ncols() + 6 * k;
            mounts[*at] = adjusted(&seen[*at].seed, &x.as_slice()[from..from + 6]);
        }
        let from = basis.ncols() + 6 * free.len();
        (
            corrections,
            mounts,
            adjusted(&board_seed, &x.as_slice()[from..from + 6]),
        )
    };
    let solve = |basis: &DMatrix<f64>| {
        let mut x = DVector::zeros(basis.ncols() + fixed);
        let report = levenberg(&mut x, 2 * corners, 400, |x, out| {
            let (corrections, mounts, link_from_board) = unpack(basis, x);
            let mut at = 0;
            for index in &solved {
                let seen = &seen[*index];
                for sighting in &seen.fit {
                    let carried = across(tree, &board, seen, sighting, &corrections);
                    for error in
                        errors(target, carried, sighting, &mounts[*index], &link_from_board)
                    {
                        out[at] = soft_l1(error[0] / CORNER_SIGMA_PX);
                        out[at + 1] = soft_l1(error[1] / CORNER_SIGMA_PX);
                        at += 2;
                    }
                }
            }
        });
        (x, report)
    };
    // Solve once with every zero free, ask which combinations of zeros the mounts and the
    // board's pose absorb, and solve again holding those.
    let mut basis = DMatrix::identity(names.len(), names.len());
    let (mut x, mut report) = solve(&basis);
    let absorbed = absorbed(&report.normal, names.len());
    if !absorbed.is_empty() {
        basis = complement(names.len(), &absorbed);
        (x, report) = solve(&basis);
    }
    let undetermined: Vec<Undetermined> = absorbed
        .iter()
        .map(|(share, direction)| Undetermined {
            share: *share,
            joints: names
                .iter()
                .zip(direction.iter())
                .filter(|(_, weight)| weight.abs() > 0.05)
                .map(|(name, weight)| (name.clone(), *weight))
                .collect(),
        })
        .collect();
    let (corrections, mut mounts, link_from_board) = unpack(&basis, &x);
    let spread = report
        .residuals
        .checked_sub(x.len())
        .filter(|freedom| *freedom > 0)
        .zip(report.normal.clone().try_inverse())
        .map(|(freedom, inverse)| {
            let variance = 2.0 * report.cost / freedom as f64;
            let zeros = inverse.view((0, 0), (basis.ncols(), basis.ncols()));
            &basis * zeros * basis.transpose() * variance
        });
    for (k, name) in names.iter().enumerate() {
        if let Some(zero) = zeros.iter_mut().find(|zero| &zero.joint == name) {
            zero.correction_rad = corrections[name.as_str()];
            zero.deviation_rad = spread.as_ref().map(|s| s[(k, k)].max(0.0).sqrt());
        }
    }
    // A camera with no joint between it and the board: its mount off the fitted board.
    for (at, seen) in seen.iter().enumerate() {
        if seen.between.is_empty() && !seen.camera.trusted {
            let placed: Vec<Pose> = seen
                .fit
                .iter()
                .map(|sighting| {
                    across(tree, &board, seen, sighting, &corrections).map(|g| {
                        g.inverse() * link_from_board * sighting.camera_from_board.inverse()
                    })
                })
                .collect::<Result<_, _>>()?;
            mounts[at] = middle(&placed).ok_or("no view")?;
        }
    }
    let agreement = |seen: &Seen, views: &[&Sighting], mount: &Pose| -> Result<Agreement, String> {
        let (mut squared, mut count) = (0.0, 0_u32);
        let (mut mm, mut deg) = (Vec::new(), Vec::new());
        for sighting in views {
            let carried = across(tree, &board, seen, sighting, &corrections)?;
            let through = carried * mount * sighting.camera_from_board;
            for error in errors(target, Ok(carried), sighting, mount, &link_from_board) {
                squared += error[0] * error[0] + error[1] * error[1];
                count += 1;
            }
            mm.push(
                1000.0 * (through.translation.vector - link_from_board.translation.vector).norm(),
            );
            deg.push(
                through
                    .rotation
                    .angle_to(&link_from_board.rotation)
                    .to_degrees(),
            );
        }
        let worst = |values: &[f64]| values.iter().copied().fold(f64::NAN, f64::max);
        Ok(Agreement {
            views: views.len(),
            corners: count as usize,
            rms_px: (squared / f64::from(count.max(1))).sqrt(),
            worst_mm: worst(&mm),
            worst_deg: worst(&deg),
            median_mm: median(&mut mm),
            median_deg: median(&mut deg),
        })
    };
    let mut answer = Vec::new();
    for (seen, mount) in seen.iter().zip(&mounts) {
        answer.push(Mount {
            camera: seen.camera.camera.clone(),
            source: if seen.camera.trusted {
                MountSource::Described
            } else if seen.between.is_empty() {
                MountSource::FromBoard
            } else {
                MountSource::Fitted
            },
            carrier: tree.links()[seen.mounting.carrier].clone(),
            optical: seen.camera.optical.clone(),
            carrier_from_optical: pose_to_rows(mount),
            from_description_mm: 1000.0
                * (mount.translation.vector - seen.described.translation.vector).norm(),
            from_description_deg: mount
                .rotation
                .angle_to(&seen.described.rotation)
                .to_degrees(),
            fitted: agreement(seen, &seen.fit, mount)?,
            held_out: agreement(seen, &seen.held, mount)?,
        });
    }
    Ok(Solution {
        root: tree.root().to_owned(),
        zeros,
        mounts: answer,
        board_on: target.on.clone(),
        board_on_from_board: pose_to_rows(&link_from_board),
        undetermined,
        iterations: report.iterations,
    })
}
