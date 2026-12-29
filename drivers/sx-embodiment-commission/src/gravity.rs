//! Gravity feed-forward for a tool that only moves a position target (`sx-jog`).
//!
//! A position spring alone holds a loaded joint short of its target by the gravity torque
//! over its stiffness (2-4.5 degrees on the static upper body's arms, measured 2026-12), and
//! does not follow a step smaller than that. [`GravitySupport`] writes, for the pose a body
//! is commanded to, the torque its description says holds that pose still, as
//! [`sx_embodiment_drivers::FeedforwardFn`] asks: the governor sends it with the position
//! target, keeps holding it through a stop ([`Feedforward::gravity`]) and carries it home on
//! the return. The torque comes in over a ramp so a resting arm is lifted the few degrees it
//! sagged, never stepped.
//!
//! What may be asked of each actuator is `sx-teach`'s bound: [`CONTINUOUS_SHARE`] of its
//! rated continuous torque, less on an over-rail axis; an actuator with no torque rating,
//! one out of service and one the description does not name are sent none. The chain clamps
//! to the bound, so a model that asks more holds less: the joint sags as it did without it.

use std::collections::BTreeMap;

use sx_embodiment_drivers::kinematics::Tree;
use sx_embodiment_drivers::{
    ActuatorChain, Dynamics, Feedforward, FeedforwardLimit, GuidanceProfile, GuidanceScratch,
    Scratch,
};

/// The share of an actuator's rated continuous torque gravity support may ask of it.
pub const CONTINUOUS_SHARE: f64 = 0.8;

/// Where the gravity torques come from.
pub enum GravityModel {
    /// The body's description, with the masses its dynamics calibration identified where one
    /// was applied ([`Dynamics::calibrated`]).
    Description(Dynamics),
    /// The body's hand-guidance profile (`sx.guidance/v1`), the gravity model `sx-teach`
    /// supports it with, bound to its description and drive.
    Guidance(GuidanceProfile),
}

impl GravityModel {
    fn tree(&self) -> &Tree {
        match self {
            Self::Description(model) => model.tree(),
            Self::Guidance(profile) => profile.tree(),
        }
    }

    fn gravity_depends_on(&self, target: &str, coordinate: &str) -> bool {
        match self {
            Self::Description(model) => model.gravity_depends_on(target, coordinate),
            Self::Guidance(profile) => profile.gravity_depends_on(target, coordinate),
        }
    }
}

/// A [`GravityModel`] with the buffers it solves in.
enum Solver {
    Description(Dynamics, Scratch),
    Guidance(GuidanceProfile, GuidanceScratch),
}

/// Per chain axis, the model coordinate it is sent torque for and the bound it takes: an
/// actuator with no continuous torque rating and one the run does not drive are sent none.
fn bounds<C: ActuatorChain>(
    chain: &C,
    unavailable: &[usize],
    tree: &Tree,
) -> Result<(Vec<Option<usize>>, Vec<FeedforwardLimit>), String> {
    let derated = chain.derated();
    let mut supported = Vec::with_capacity(chain.axes().len());
    let mut limits = Vec::with_capacity(chain.axes().len());
    for (index, axis) in chain.axes().iter().enumerate() {
        let rating = axis.binding.model.rating();
        let cap = rating
            .rated_torque_nm
            .map(|rated| {
                let cap = rated * axis.binding.reduction * CONTINUOUS_SHARE;
                derated
                    .iter()
                    .find(|derate| derate.axis == index)
                    .map_or(cap, |derate| {
                        cap.min(
                            derate.limits.torque_share
                                * rating.peak_torque_nm
                                * axis.binding.reduction,
                        )
                    })
            })
            .filter(|cap| cap.is_finite() && *cap > 0.0 && !unavailable.contains(&index));
        let coordinate = cap.and_then(|_| {
            tree.joints()
                .iter()
                .position(|joint| joint.name == axis.joint)
        });
        if cap.is_some() && coordinate.is_none() {
            return Err(format!(
                "{} is driven under torque and the gravity model does not name it",
                axis.joint
            ));
        }
        supported.push(coordinate);
        limits.push(FeedforwardLimit {
            velocity: None,
            torque: coordinate.and(cap),
        });
    }
    if supported.iter().all(Option::is_none) {
        return Err("no driven joint takes gravity torque from this model".into());
    }
    Ok((supported, limits))
}

/// A model's gravity torques for a chain's axes, ramped in from the first write.
pub struct GravitySupport {
    solver: Solver,
    /// Per model coordinate: the chain axis that reports it.
    axes: Vec<Option<usize>>,
    /// Per model coordinate: its last finite value; where no axis reports one, the held one.
    pose: Vec<f64>,
    /// Per model coordinate: the gravity torque at the last pose the model solved.
    torque: Vec<f64>,
    /// Where the model writes, copied to `torque` once it is whole.
    solved: Vec<f64>,
    /// Per chain axis: its model coordinate, where the axis is sent torque.
    supported: Vec<Option<usize>>,
    /// Writes until the whole torque is sent; 0 sends it from the first.
    ramp: u32,
    written: u32,
    /// Writes whose pose the model refused, each keeping the last torques.
    stale: u32,
}

impl GravitySupport {
    /// The support for `chain` resting at `rest` (native state order; `NaN` where an axis
    /// reports nothing), with the bound each axis accepts
    /// ([`sx_embodiment_drivers::Governor::set_feedforward_limits`]). `held` gives the
    /// measured, mechanically fixed angle of each joint the run does not drive (out of
    /// service, excluded, or not in the chain), used for the whole run.
    ///
    /// # Errors
    ///
    /// A `held` joint the model does not name, one the run drives, and one outside the
    /// model's range; a joint the run does not drive that a supported axis's gravity torque
    /// depends on with no `held` value (a guessed angle would be a guessed torque); an axis
    /// driven under torque that the model does not name; and a model that supports none.
    pub fn new<C: ActuatorChain>(
        model: GravityModel,
        chain: &C,
        rest: &[f64],
        held: &BTreeMap<String, f64>,
        ramp: u32,
    ) -> Result<(Self, Vec<FeedforwardLimit>), String> {
        let coordinates = model.tree().joints();
        let ranged = matches!(model, GravityModel::Description(_));
        if let Some(unknown) = held
            .keys()
            .find(|name| !coordinates.iter().any(|joint| &joint.name == *name))
        {
            return Err(format!("held {unknown} is not in the gravity model"));
        }
        let unavailable = chain.unavailable();
        let (supported, limits) = bounds(chain, &unavailable, model.tree())?;
        let mut axes = Vec::with_capacity(coordinates.len());
        let mut pose = Vec::with_capacity(coordinates.len());
        for joint in coordinates {
            // Only an axis this run commands is followed. One out of service or excluded keeps
            // its place in every commanded vector as a placeholder (its range's edge, then 0 on
            // the return), never as where it is, so its angle is the person's `held` for the
            // whole run.
            let followed = chain
                .axes()
                .iter()
                .position(|axis| axis.joint == joint.name)
                .filter(|index| !unavailable.contains(index));
            let value = match (followed, held.get(&joint.name)) {
                (Some(_), Some(_)) => {
                    return Err(format!(
                        "{} is commanded by this run: --held is for a joint it does not drive",
                        joint.name
                    ));
                }
                (Some(index), None) => {
                    rest.get(index)
                        .copied()
                        .filter(|value| value.is_finite())
                        .ok_or_else(|| format!("{} reports no rest position", joint.name))?
                }
                (None, Some(value)) => {
                    // A profile's model is in its own source coordinates: its limits do not
                    // bound an angle given in the body's.
                    if !value.is_finite()
                        || (ranged
                            && joint
                                .limits
                                .is_some_and(|[low, high]| !(low..=high).contains(value)))
                    {
                        return Err(format!("held {} is outside the model's range", joint.name));
                    }
                    *value
                }
                (None, None) => {
                    let needed = supported.iter().flatten().any(|&coordinate| {
                        model.gravity_depends_on(&coordinates[coordinate].name, &joint.name)
                    });
                    if needed {
                        return Err(format!(
                            "this run does not drive {} and the gravity torques depend on it: give its measured, mechanically fixed --held {}=<rad>",
                            joint.name, joint.name
                        ));
                    }
                    joint
                        .limits
                        .filter(|_| ranged)
                        .map_or(0.0, |[low, high]| 0.0_f64.clamp(low, high))
                }
            };
            axes.push(followed);
            pose.push(value);
        }
        let width = coordinates.len();
        let solver = match model {
            GravityModel::Description(model) => {
                let scratch = model.scratch();
                Solver::Description(model, scratch)
            }
            GravityModel::Guidance(profile) => {
                let scratch = profile.scratch();
                Solver::Guidance(profile, scratch)
            }
        };
        let mut this = Self {
            solver,
            axes,
            pose,
            torque: vec![0.0; width],
            solved: vec![0.0; width],
            supported,
            ramp,
            written: 0,
            stale: 0,
        };
        this.solve()?;
        Ok((this, limits))
    }

    /// The gravity torque at the pose last given, per chain axis (N·m), `None` where the axis
    /// is sent none: the whole torque, before the ramp and the chain's bound.
    #[must_use]
    pub fn torques(&self) -> Vec<Option<f64>> {
        self.supported
            .iter()
            .map(|coordinate| coordinate.map(|coordinate| self.torque[coordinate]))
            .collect()
    }

    /// Write the feed-forward for `pose` (native state order) into `out`, one step further
    /// up the ramp. A value that is not finite keeps the joint's last one; a pose the model
    /// refuses keeps the last torques.
    pub fn write(&mut self, pose: &[f64], out: &mut [Feedforward]) {
        for (value, axis) in self.pose.iter_mut().zip(&self.axes) {
            if let Some(observed) = axis
                .and_then(|axis| pose.get(axis))
                .filter(|observed| observed.is_finite())
            {
                *value = *observed;
            }
        }
        // A refusal leaves `torque` as the last pose's: support never steps away mid-run. It
        // is said once, off the common path, so a model that stopped following is not silent.
        if let Err(error) = self.solve() {
            if self.stale == 0 {
                eprintln!("gravity feed-forward keeps its last torques: {error}");
            }
            self.stale = self.stale.saturating_add(1);
        }
        self.written = self.written.saturating_add(1);
        let share = if self.written >= self.ramp {
            1.0
        } else {
            f64::from(self.written) / f64::from(self.ramp)
        };
        for (out, coordinate) in out.iter_mut().zip(&self.supported) {
            if let Some(coordinate) = *coordinate {
                let torque = share * self.torque[coordinate];
                *out = Feedforward {
                    velocity: 0.0,
                    torque,
                    gravity: torque,
                };
            }
        }
    }

    /// The gravity torques at `pose`; a refusal, or a torque that is not finite, keeps the last.
    fn solve(&mut self) -> Result<(), String> {
        match &mut self.solver {
            Solver::Description(model, scratch) => model
                .gravity_torque_into(&self.pose, scratch, &mut self.solved)
                .map_err(|error| error.to_string())?,
            Solver::Guidance(profile, scratch) => profile
                .gravity_into(&self.pose, scratch, &mut self.solved)
                .map_err(|error| error.to_string())?,
        }
        if !self.solved.iter().all(|value| value.is_finite()) {
            return Err("the gravity torque is not finite".into());
        }
        self.torque.copy_from_slice(&self.solved);
        Ok(())
    }
}
