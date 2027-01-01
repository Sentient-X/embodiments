//! The torque a body's joints need to follow a motion: inverse dynamics over the [`Tree`].
//!
//! [`Dynamics::inverse`] answers `tau = M(q) q̈ + C(q, q̇) q̇ + g(q) + friction(q̇)` for every
//! independent joint of a description, by the recursive Newton-Euler algorithm over the same
//! joint tree [`Tree::link_poses`] places (fixed joints carry their child's load, a mimic joint
//! moves at `multiplier` times its leader and loads it by the same factor). Each link's mass
//! properties are [`LinkInertia`], the ten numbers torque is linear in: mass, first moment
//! `m c` and the inertia tensor about the link's own origin, on its own axes. Each independent
//! joint adds [`JointFriction`]: rotor inertia reflected through the gearbox (armature), viscous
//! friction, and Coulomb friction with a smooth sign `tanh(q̇ / stiction_velocity)`, so the
//! feed-forward never chatters about zero speed.
//!
//! The description's inertials are a design estimate (hull-estimated masses on the static upper
//! body). A [`DynamicsCalibration`], the `dynamics` calibration kind
//! `sx_embodiments.calibration.DynamicsCalibration` seals after identification on one built
//! robot, replaces them link by link and supplies each joint's friction; it is refused for
//! any description but the one it was measured against. Gravity is a vector in the root link's
//! frame and comes from how the body is mounted: [`UPRIGHT`] for a body standing with its root
//! z up, as the table-clamped static upper body does.
//!
//! `sx_embodiments.calibrate.dynamics` holds the same model as a linear regressor; the crate's
//! `dynamics-parity.json` fixture holds this, that and `MuJoCo`'s `mj_inverse` equal.

use serde::Deserialize;
use serde::de::IgnoredAny;
use serde_json::value::RawValue;
use thiserror::Error;

use crate::kinematics::{
    JointType, PlacementError, Transform, Tree, TreeJoint, about, along, compose,
};

/// Standard gravity, m/s².
pub const STANDARD_GRAVITY: f64 = 9.806_65;

/// Gravity in the root frame of a body standing upright, its root link's z axis up.
pub const UPRIGHT: [f64; 3] = [0.0, 0.0, -STANDARD_GRAVITY];

/// The `kind` of a dynamics calibration document (`sx.calibration/v1`).
pub const DYNAMICS_KIND: &str = "dynamics";

/// The friction kind [`JointFriction`] evaluates (`sx_embodiments.friction.BAM`).
pub const BAM_KIND: &str = "bam";

/// The worst gravity residual, N·m, a reference model fit may record and still be applied
/// (`sx_embodiments.calibration.REFERENCE_RESIDUAL_BOUND_NM`): it is near zero only when the
/// drive's zeros agree with the reference's encoder offsets, and a fit above it feeds forward a
/// gravity the robot was never measured to have. Until 2026-11-15 the bound was the importer's
/// default and this parser ignored the recorded residual (the second refute of the merge).
pub const REFERENCE_RESIDUAL_BOUND_NM: f64 = 1e-3;

/// One link's mass properties, in its own frame: what joint torque is linear in.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LinkInertia {
    /// kg.
    pub mass: f64,
    /// Mass times the centre of mass, kg·m.
    pub first_moment: [f64; 3],
    /// The inertia tensor about the link's origin, kg·m²: `xx, xy, xz, yy, yz, zz`.
    pub inertia: [f64; 6],
}

impl LinkInertia {
    pub const ZERO: Self = Self {
        mass: 0.0,
        first_moment: [0.0; 3],
        inertia: [0.0; 6],
    };

    /// A URDF `<inertial>`: `mass` at the origin of `frame` (the link-from-inertial transform),
    /// `about_centre` the tensor there on `frame`'s axes.
    #[must_use]
    pub fn from_centre(mass: f64, frame: &Transform, about_centre: [f64; 6]) -> Self {
        let rotation = rotation(frame);
        let centre = [frame[3], frame[7], frame[11]];
        let local = symmetric(about_centre);
        // R I Rᵀ, then the parallel-axis shift to the link origin.
        let mut turned = [[0.0; 3]; 3];
        for (i, row) in turned.iter_mut().enumerate() {
            for (j, value) in row.iter_mut().enumerate() {
                *value = (0..3)
                    .map(|k| {
                        (0..3)
                            .map(|l| rotation[i][k] * local[k][l] * rotation[j][l])
                            .sum::<f64>()
                    })
                    .sum();
            }
        }
        let squared = dot(centre, centre);
        let shifted = |i: usize, j: usize| {
            let identity = if i == j { squared } else { 0.0 };
            mass.mul_add(identity - centre[i] * centre[j], turned[i][j])
        };
        Self {
            mass,
            first_moment: scale(centre, mass),
            inertia: [
                shifted(0, 0),
                shifted(0, 1),
                shifted(0, 2),
                shifted(1, 1),
                shifted(1, 2),
                shifted(2, 2),
            ],
        }
    }

    /// Whether some distribution of non-negative mass has these properties: a non-negative
    /// mass (zero only with no first moment or inertia), and about the centre of mass a tensor
    /// whose principal moments are non-negative and obey the triangle inequality, which is the
    /// second moment `tr(I)/2 · 1 - I` being positive semidefinite.
    #[must_use]
    pub fn is_physical(&self) -> bool {
        let finite = std::iter::once(self.mass)
            .chain(self.first_moment)
            .chain(self.inertia)
            .all(f64::is_finite);
        if !finite || self.mass < 0.0 {
            return false;
        }
        if self.mass == 0.0 {
            return self
                .first_moment
                .iter()
                .chain(&self.inertia)
                .all(|v| v.abs() <= 1e-12);
        }
        let centre = scale(self.first_moment, 1.0 / self.mass);
        let squared = dot(centre, centre);
        let about = symmetric(self.inertia);
        let mut at_centre = [[0.0; 3]; 3];
        for (i, row) in at_centre.iter_mut().enumerate() {
            for (j, value) in row.iter_mut().enumerate() {
                let identity = if i == j { squared } else { 0.0 };
                *value = self
                    .mass
                    .mul_add(-(identity - centre[i] * centre[j]), about[i][j]);
            }
        }
        let half_trace = (at_centre[0][0] + at_centre[1][1] + at_centre[2][2]) / 2.0;
        let mut second = at_centre;
        for (i, row) in second.iter_mut().enumerate() {
            for (j, value) in row.iter_mut().enumerate() {
                *value = if i == j { half_trace } else { 0.0 } - *value;
            }
        }
        let tolerance = 1e-9 * half_trace.abs().max(1e-12);
        is_semidefinite(&second, tolerance)
    }
}

/// What one independent joint's drive (motor, gearbox, bearings) adds to the rigid-body torque.
///
/// The friction family is BAM's ("Better Actuator Models", Duclusaud and Passault, Rhoban,
/// <https://github.com/Rhoban/bam>, Apache-2.0; `bam/model.py` at 1a5cd29, models M1 to M6):
/// a friction *budget* that resistive friction may reach,
///
/// ```text
/// budget = coulomb + |e τ_ext − m τ_motor|
///        + s(q̇) (stribeck + |e_s τ_ext − m_s τ_motor| + quadratic),
///   s(q̇) = exp(−|q̇ / v_s|^α)
/// ```
///
/// It is the evaluator of the friction kind [`BAM_KIND`], the one kind this crate feeds
/// forward: a calibration naming any other is refused where it is read
/// ([`DynamicsError::UnknownFriction`]), never run without friction. `quadratic` (M6) counts
/// only while drive and load oppose each other: `e_q τ_ext²` where the drive is the larger,
/// `m_q τ_motor²` where the load is.
///
/// with `τ_motor` the torque the drive delivers and `τ_ext` the load's torque on the joint
/// (gravity's, `−g(q)`). A non-directional load term is `e = m`. In motion the friction is
/// `sign(q̇) · budget + viscous · q̇`; at rest it is any torque inside the budget, which a
/// simulator applies by clipping the stopping torque to it (BAM's `frictionloss`). Feed-forward
/// uses the moving form with the smooth sign `tanh(q̇ / stiction_velocity)`, so it never
/// chatters about zero speed and adds nothing at rest, where the direction is unknown.
/// Every term is zero by default; M1 is `coulomb` and `viscous` alone.
#[derive(Clone, Copy, Debug, Default, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct JointFriction {
    /// Coulomb friction, N·m (N for a prismatic joint).
    pub coulomb: f64,
    /// Viscous friction, N·m·s/rad.
    pub viscous: f64,
    /// Rotor inertia reflected to the joint, kg·m².
    pub armature: f64,
    /// Extra friction near standstill, N·m, fading as `s(q̇)`.
    pub stribeck: f64,
    /// `v_s`, rad/s; zero switches every Stribeck term off.
    pub stribeck_velocity: f64,
    /// `α`, the Stribeck curve's exponent, at least 1 where Stribeck terms are used.
    pub stribeck_exponent: f64,
    /// `m` and `e`: friction per N·m of drive and load torque through the gearbox.
    pub load_motor: f64,
    pub load_external: f64,
    /// `m_s` and `e_s`: the same near standstill.
    pub load_motor_stribeck: f64,
    pub load_external_stribeck: f64,
    /// `m_q` and `e_q`, 1/(N·m): M6's quadratic load terms, near standstill.
    #[serde(default)]
    pub load_motor_quadratic: f64,
    #[serde(default)]
    pub load_external_quadratic: f64,
    /// rad/s (m/s): below this speed dry-friction feedforward is zero. Above it,
    /// the smooth sign rises as `tanh((|q̇| − deadband) / stiction_velocity)`.
    /// Reflected inertia and viscous drag retain their acceleration/speed terms.
    /// Zero by default retains the plain smooth sign.
    #[serde(default)]
    pub velocity_deadband: f64,
}

impl JointFriction {
    fn is_physical(&self) -> bool {
        let values = [
            self.coulomb,
            self.viscous,
            self.armature,
            self.stribeck,
            self.stribeck_velocity,
            self.stribeck_exponent,
            self.load_motor,
            self.load_external,
            self.load_motor_stribeck,
            self.load_external_stribeck,
            self.load_motor_quadratic,
            self.load_external_quadratic,
            self.velocity_deadband,
        ];
        let stribeck_used = self.stribeck > 0.0
            || self.load_motor_stribeck > 0.0
            || self.load_external_stribeck > 0.0
            || self.load_motor_quadratic > 0.0
            || self.load_external_quadratic > 0.0;
        values.iter().all(|v| v.is_finite() && *v >= 0.0)
            && (!stribeck_used || (self.stribeck_velocity > 0.0 && self.stribeck_exponent >= 1.0))
    }

    /// Whether any term depends on the drive or load torque.
    #[must_use]
    pub fn is_loaded(&self) -> bool {
        self.load_motor > 0.0
            || self.load_external > 0.0
            || self.load_motor_stribeck > 0.0
            || self.load_external_stribeck > 0.0
            || self.load_motor_quadratic > 0.0
            || self.load_external_quadratic > 0.0
    }

    /// The friction a joint already sliding meets, with the drive delivering `motor` against a
    /// load `external`, N·m: the budget with its Stribeck (breakaway) part gone. What holds a
    /// released joint once a knock or a vibration starts it moving, so what a fall rule may
    /// count on (`crate::rest::falls`), never the larger breakaway it shows at rest.
    #[must_use]
    pub fn sliding(&self, motor: f64, external: f64) -> f64 {
        self.coulomb + (self.load_external * external - self.load_motor * motor).abs()
    }

    /// The friction budget at `speed` with the drive delivering `motor` against a load
    /// `external`, N·m: the most friction can resist.
    #[must_use]
    pub fn budget(&self, speed: f64, motor: f64, external: f64) -> f64 {
        let moving = self.coulomb + (self.load_external * external - self.load_motor * motor).abs();
        if self.stribeck_velocity <= 0.0 {
            return moving;
        }
        let fade = (-(speed / self.stribeck_velocity)
            .abs()
            .powf(self.stribeck_exponent))
        .exp();
        moving
            + fade
                * (self.stribeck
                    + (self.load_external_stribeck * external - self.load_motor_stribeck * motor)
                        .abs()
                    + self.quadratic(motor, external))
    }

    /// M6's term: the smaller of two opposing torques, squared. Zero where a coefficient is.
    fn quadratic(&self, motor: f64, external: f64) -> f64 {
        let together = (motor > 0.0 && external > 0.0) || (motor < 0.0 && external < 0.0);
        if together {
            0.0
        } else if external.abs() < motor.abs() {
            self.load_external_quadratic * external * external
        } else if external.abs() > motor.abs() {
            self.load_motor_quadratic * motor * motor
        } else {
            0.0
        }
    }

    /// What the drive adds to move at `speed` and `acceleration`: armature, viscous, and the
    /// budget with a smooth sign outside [`Self::velocity_deadband`]. Reflected
    /// inertia and viscous drag retain their original acceleration/speed terms.
    #[must_use]
    pub fn torque(
        &self,
        speed: f64,
        acceleration: f64,
        motor: f64,
        external: f64,
        stiction_velocity: f64,
    ) -> f64 {
        let sliding = (speed.abs() - self.velocity_deadband).max(0.0);
        self.armature * acceleration
            + self.viscous * speed
            + (sliding / stiction_velocity).tanh().copysign(speed)
                * self.budget(speed, motor, external)
    }
}

/// A dynamics calibration cannot be read or applied.
#[derive(Debug, Error, PartialEq)]
pub enum DynamicsError {
    #[error("not a dynamics calibration: {0}")]
    Document(String),
    #[error("the calibration was measured against description {found}, not {expected}")]
    Description { expected: String, found: String },
    #[error("the calibration names {0:?}, which the description lacks")]
    Absent(String),
    #[error("{0:?} is listed twice")]
    Repeated(String),
    #[error("{0:?} has mass properties no body has, or friction that is negative")]
    Unphysical(String),
    /// The calibration's friction is a model this crate cannot evaluate.
    #[error("joint {joint:?} has friction of kind {kind:?}, which this driver cannot evaluate")]
    UnknownFriction { joint: String, kind: String },
    /// A reference model fit would run in a model other than the one it was certified in.
    #[error("{file}: {reason}")]
    Uncertified { file: String, reason: String },
    #[error(
        "{link:?} is fitted at {mass} kg (described: {design} kg), its centre of mass {shift} m from the description's"
    )]
    Implausible {
        link: String,
        mass: f64,
        design: f64,
        shift: f64,
    },
    #[error("expected {expected} values, one per independent joint, got {found}")]
    Length { expected: usize, found: usize },
    #[error("joint {0:?} has a non-finite velocity or acceleration")]
    NonFinite(String),
    #[error(transparent)]
    Placement(#[from] PlacementError),
}

/// A fitted link is at most this many times its description's mass, plus [`FIT_MASS_SLACK`]:
/// a CAD export misses motors and cable (fits on the static upper body reach 2.9x a wrist's
/// design mass), but never a link many times heavier than the robot.
pub const FIT_MASS_FACTOR: f64 = 2.0;
/// kg: the absolute slack over [`FIT_MASS_FACTOR`] times the design mass.
pub const FIT_MASS_SLACK: f64 = 1.0;
/// m: a fitted link's centre of mass lies within this of its description's. Fits on the
/// static upper body move it at most 5.2 cm (a wrist); the whole arm is about a metre.
pub const FIT_CENTRE_SHIFT: f64 = 0.1;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct LinkEntry {
    link: String,
    mass: f64,
    first_moment: [f64; 3],
    inertia: [f64; 6],
}

/// One joint of the document: its armature, the feed-forward's deadband, and its friction, a
/// kind with that kind's own parameters.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct JointEntry<'a> {
    joint: String,
    armature: f64,
    #[serde(borrow)]
    friction: FrictionEntry<'a>,
    #[serde(default)]
    velocity_deadband: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct FrictionEntry<'a> {
    kind: String,
    #[serde(borrow)]
    parameters: &'a RawValue,
}

/// Which of the two joint entries a text is: only [`JointEntry`] names a `friction`.
#[derive(Deserialize)]
struct JointShape {
    friction: Option<IgnoredAny>,
}

/// The parameters of a [`BAM_KIND`] friction: a term left out is zero.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct BamParameters {
    coulomb: f64,
    viscous: f64,
    #[serde(default)]
    stribeck: f64,
    #[serde(default)]
    stribeck_velocity: f64,
    #[serde(default)]
    stribeck_exponent: f64,
    #[serde(default)]
    load_motor: f64,
    #[serde(default)]
    load_external: f64,
    #[serde(default)]
    load_motor_stribeck: f64,
    #[serde(default)]
    load_external_stribeck: f64,
    #[serde(default)]
    load_motor_quadratic: f64,
    #[serde(default)]
    load_external_quadratic: f64,
}

/// The joint entry stored before friction named its kind: M1 to M5's terms, every one
/// written, flat beside the joint.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct FlatJointEntry {
    joint: String,
    coulomb: f64,
    viscous: f64,
    armature: f64,
    stribeck: f64,
    stribeck_velocity: f64,
    stribeck_exponent: f64,
    load_motor: f64,
    load_external: f64,
    load_motor_stribeck: f64,
    load_external_stribeck: f64,
    #[serde(default)]
    velocity_deadband: f64,
}

/// One entry of the document's `joints`: the joint and the friction it feeds forward. The flat
/// form is converted to the same terms, bit for bit. Each is parsed from its text, never through
/// a map, which would keep the last of a key written twice.
fn joint_friction(entry: &RawValue) -> Result<(String, JointFriction), DynamicsError> {
    let malformed = |error: serde_json::Error| DynamicsError::Document(error.to_string());
    let shape: JointShape = serde_json::from_str(entry.get()).map_err(malformed)?;
    if shape.friction.is_none() {
        let flat: FlatJointEntry = serde_json::from_str(entry.get()).map_err(malformed)?;
        return Ok((
            flat.joint,
            JointFriction {
                coulomb: flat.coulomb,
                viscous: flat.viscous,
                armature: flat.armature,
                stribeck: flat.stribeck,
                stribeck_velocity: flat.stribeck_velocity,
                stribeck_exponent: flat.stribeck_exponent,
                load_motor: flat.load_motor,
                load_external: flat.load_external,
                load_motor_stribeck: flat.load_motor_stribeck,
                load_external_stribeck: flat.load_external_stribeck,
                load_motor_quadratic: 0.0,
                load_external_quadratic: 0.0,
                velocity_deadband: flat.velocity_deadband,
            },
        ));
    }
    let named: JointEntry = serde_json::from_str(entry.get()).map_err(malformed)?;
    if named.friction.kind != BAM_KIND {
        return Err(DynamicsError::UnknownFriction {
            joint: named.joint,
            kind: named.friction.kind,
        });
    }
    let bam: BamParameters =
        serde_json::from_str(named.friction.parameters.get()).map_err(malformed)?;
    Ok((
        named.joint,
        JointFriction {
            coulomb: bam.coulomb,
            viscous: bam.viscous,
            armature: named.armature,
            stribeck: bam.stribeck,
            stribeck_velocity: bam.stribeck_velocity,
            stribeck_exponent: bam.stribeck_exponent,
            load_motor: bam.load_motor,
            load_external: bam.load_external,
            load_motor_stribeck: bam.load_motor_stribeck,
            load_external_stribeck: bam.load_external_stribeck,
            load_motor_quadratic: bam.load_motor_quadratic,
            load_external_quadratic: bam.load_external_quadratic,
            velocity_deadband: named.velocity_deadband,
        },
    ))
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Document<'a> {
    schema: String,
    kind: String,
    description_sha256: String,
    stiction_velocity: f64,
    links: Vec<LinkEntry>,
    #[serde(borrow)]
    joints: Vec<&'a RawValue>,
    units: Vec<String>,
    measurement: MeasurementEntry,
}

#[derive(Deserialize)]
struct MeasurementEntry {
    method: String,
    #[serde(default)]
    residual: Option<ResidualEntry>,
    #[serde(default)]
    evidence: Vec<EvidenceEntry>,
}

#[derive(Deserialize)]
struct ResidualEntry {
    value: f64,
    unit: String,
}

#[derive(Deserialize)]
struct EvidenceEntry {
    kind: String,
    reference: String,
}

/// What a dynamics calibration's numbers were certified in, as far as applying it depends on
/// it.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub enum Certification {
    /// Identified on the robot (or by anything but a reference model): applied beside any fit
    /// that names other links and joints.
    #[default]
    Fitted,
    /// A reference model fitted onto the description, its residual under
    /// [`REFERENCE_RESIDUAL_BOUND_NM`] in the model the description and the fit `beside` (that
    /// file's sha256, which its trimmed copy names as a source) make; `None`: the description
    /// alone.
    Reference { beside: Option<String> },
}

/// How `measurement` certifies a dynamics calibration, and the documents it was read or cut
/// from: a reference model fit records its residual in N·m, under
/// [`REFERENCE_RESIDUAL_BOUND_NM`], and at most one fit it was certified beside.
fn certification(
    measurement: &MeasurementEntry,
) -> Result<(Certification, Vec<String>), DynamicsError> {
    let named = |kind: &str| -> Vec<String> {
        measurement
            .evidence
            .iter()
            .filter(|item| item.kind == kind)
            .map(|item| item.reference.clone())
            .collect()
    };
    let mut beside = named("certified_beside");
    let sources = named("sealed_document");
    let certification = if measurement.method == "reference_model_fit" {
        match &measurement.residual {
            Some(residual) if residual.unit == "newton_metre" => {
                if residual.value.is_nan() || residual.value > REFERENCE_RESIDUAL_BOUND_NM {
                    return Err(DynamicsError::Document(format!(
                        "a reference model fit reproduces its reference only to {} N·m, over \
                         the {REFERENCE_RESIDUAL_BOUND_NM} N·m bound: settle the drive's zeros \
                         against the reference's encoder offsets and import again",
                        residual.value
                    )));
                }
            }
            _ => {
                return Err(DynamicsError::Document(
                    "a reference model fit records its residual in N·m".into(),
                ));
            }
        }
        if beside.len() > 1 {
            return Err(DynamicsError::Document(
                "a reference model fit was certified beside one fit".into(),
            ));
        }
        Certification::Reference {
            beside: beside.pop(),
        }
    } else {
        if !beside.is_empty() {
            return Err(DynamicsError::Document(
                "only a reference model fit is certified beside another".into(),
            ));
        }
        Certification::Fitted
    };
    Ok((certification, sources))
}

/// One built robot's identified dynamics, as `sx_embodiments.calibration.DynamicsCalibration`
/// documents it.
#[derive(Clone, Debug, PartialEq)]
pub struct DynamicsCalibration {
    /// The description the parameters were identified against.
    pub description_sha256: String,
    /// The speed, rad/s, at which Coulomb friction reaches `tanh(1)` of its magnitude.
    pub stiction_velocity: f64,
    pub links: Vec<(String, LinkInertia)>,
    pub joints: Vec<(String, JointFriction)>,
    pub certification: Certification,
    /// The sha256 of each document this one was read or cut from (its `sealed_document`
    /// evidence).
    pub sources: Vec<String>,
}

impl DynamicsCalibration {
    /// Read an `sx.calibration/v1` document of kind `dynamics`.
    ///
    /// # Errors
    ///
    /// [`DynamicsError::Document`] for any other document, or a reference model fit whose
    /// recorded residual is missing or over [`REFERENCE_RESIDUAL_BOUND_NM`],
    /// [`DynamicsError::UnknownFriction`] for friction of a kind other than [`BAM_KIND`], and
    /// [`DynamicsError::Unphysical`] for parameters no body has.
    pub fn parse(document: &str) -> Result<Self, DynamicsError> {
        let parsed: Document = serde_json::from_str(document)
            .map_err(|error| DynamicsError::Document(error.to_string()))?;
        if parsed.schema != "sx.calibration/v1" || parsed.kind != DYNAMICS_KIND {
            return Err(DynamicsError::Document(format!(
                "schema {:?} kind {:?}",
                parsed.schema, parsed.kind
            )));
        }
        let _ = &parsed.units;
        let (certification, sources) = certification(&parsed.measurement)?;
        if !(parsed.stiction_velocity.is_finite() && parsed.stiction_velocity > 0.0) {
            return Err(DynamicsError::Document(
                "stiction_velocity is a positive speed".into(),
            ));
        }
        let links: Vec<(String, LinkInertia)> = parsed
            .links
            .into_iter()
            .map(|entry| {
                (
                    entry.link,
                    LinkInertia {
                        mass: entry.mass,
                        first_moment: entry.first_moment,
                        inertia: entry.inertia,
                    },
                )
            })
            .collect();
        let joints: Vec<(String, JointFriction)> = parsed
            .joints
            .into_iter()
            .map(joint_friction)
            .collect::<Result<_, _>>()?;
        if let Some((name, _)) = links.iter().find(|(_, inertia)| !inertia.is_physical()) {
            return Err(DynamicsError::Unphysical(name.clone()));
        }
        if let Some((name, _)) = joints.iter().find(|(_, friction)| !friction.is_physical()) {
            return Err(DynamicsError::Unphysical(name.clone()));
        }
        Ok(Self {
            description_sha256: parsed.description_sha256,
            stiction_velocity: parsed.stiction_velocity,
            links,
            joints,
            certification,
            sources,
        })
    }
}

/// Refuse a robot's set of dynamics calibrations (each with its file name) in which a reference
/// model fit would run in a model other than the one it was certified in: one certified beside
/// a fit needs exactly one other file, the trimmed fit naming that fit as its source; one
/// certified on the description alone needs to be the only file. Before 2026-11-15 the arm's
/// file could be assigned without its trimmed companion and run on the description's gripper
/// (the second refute of the reference-model merge). `sx_embodiments.calibration.
/// uncertified_together` refuses the same sets at Fleet.
///
/// # Errors
///
/// [`DynamicsError::Uncertified`] naming the reference fit's file.
pub fn certified_together(
    calibrations: &[(&str, &DynamicsCalibration)],
) -> Result<(), DynamicsError> {
    for (name, calibration) in calibrations {
        let Certification::Reference { beside } = &calibration.certification else {
            continue;
        };
        let others: Vec<&(&str, &DynamicsCalibration)> = calibrations
            .iter()
            .filter(|(other, _)| other != name)
            .collect();
        let refuse = |reason: String| DynamicsError::Uncertified {
            file: (*name).to_owned(),
            reason,
        };
        let Some(beside) = beside else {
            if others.is_empty() {
                continue;
            }
            return Err(refuse(format!(
                "it was certified on the description alone, and the robot also carries {:?}",
                others.iter().map(|(other, _)| *other).collect::<Vec<_>>()
            )));
        };
        let companions = others
            .iter()
            .filter(|(_, other)| other.sources.iter().any(|source| source == beside))
            .count();
        if others.len() != 1 || companions != 1 {
            return Err(refuse(format!(
                "it was certified beside the fit {} trimmed, and is assigned with {:?}: assign it \
                 with exactly the trimmed file the importer wrote beside it",
                beside.get(..12).unwrap_or(beside),
                others.iter().map(|(other, _)| *other).collect::<Vec<_>>()
            )));
        }
    }
    Ok(())
}

/// A description's rigid-body dynamics, with its drives' friction, under one gravity.
#[derive(Clone, Debug, PartialEq)]
pub struct Dynamics {
    tree: Tree,
    gravity: [f64; 3],
    /// In [`Tree::links`] order.
    inertia: Vec<LinkInertia>,
    /// In [`Tree::joints`] order.
    friction: Vec<JointFriction>,
    /// In [`Tree::joints`] order: each joint's from the calibration that supplied its
    /// friction, so two calibrations fitted with different ones apply side by side.
    stiction_velocity: Vec<f64>,
    /// Whether any joint's friction depends on load, so a tick also needs gravity alone.
    loaded: bool,
    /// The digest of the description bytes, when read from them.
    description_sha256: Option<String>,
    /// Earlier revisions of the description a calibration may still name, by digest
    /// ([`Dynamics::superseding`]).
    superseded: Vec<(String, Tree)>,
    /// For each tree joint, the index of the independent joint it moves with.
    leader: Vec<Option<usize>>,
}

/// The moving joints from the root down to `joint` (which ends it, moving or not), each with its
/// placement on the moving joint above it: the fixed joints between them composed into it.
fn moving_path(tree: &Tree, joint: usize) -> Vec<(usize, Transform)> {
    let above = |link: usize| tree.joints.iter().position(|j| j.child == link);
    let mut up = vec![joint];
    let mut at = joint;
    while let Some(next) = above(tree.joints[at].parent) {
        up.push(next);
        at = next;
    }
    let mut out: Vec<(usize, Transform)> = Vec::new();
    let mut placed: Option<Transform> = None;
    for &index in up.iter().rev() {
        let step = &tree.joints[index];
        let at = placed.map_or(step.origin, |p| compose(&p, &step.origin));
        if step.kind == JointType::Fixed && index != joint {
            placed = Some(at);
        } else {
            out.push((index, at));
            placed = None;
        }
    }
    out
}

/// Whether what `joint` carries in `new` is what `theirs` carries in `old`, link by link and
/// joint by joint, by name, to the bit.
fn carries_the_same(new: &Tree, old: &Tree, joint: usize, theirs: usize) -> bool {
    let bits = |a: &[f64], b: &[f64]| a.iter().zip(b).all(|(x, y)| x.to_bits() == y.to_bits());
    let same_joint = |a: &TreeJoint, b: &TreeJoint| {
        a.kind == b.kind
            && bits(&a.axis, &b.axis)
            && a.leader == b.leader
            && a.multiplier.to_bits() == b.multiplier.to_bits()
            && a.offset.to_bits() == b.offset.to_bits()
            && bits(&a.origin, &b.origin)
    };
    let children = |tree: &Tree, at: usize| -> Vec<usize> {
        tree.joints
            .iter()
            .enumerate()
            .filter(|(_, j)| j.parent == at)
            .map(|(index, _)| index)
            .collect()
    };
    let mut below = vec![(new.joints[joint].child, old.joints[theirs].child)];
    while let Some((link, earlier_link)) = below.pop() {
        if new.links()[link] != old.links()[earlier_link]
            || new.inertials[link] != old.inertials[earlier_link]
        {
            return false;
        }
        let (mine, them) = (children(new, link), children(old, earlier_link));
        if mine.len() != them.len() {
            return false;
        }
        for index in mine {
            let name = &new.links()[new.joints[index].child];
            let Some(other) = them
                .iter()
                .copied()
                .find(|&other| &old.links()[old.joints[other].child] == name)
            else {
                return false;
            };
            if !same_joint(&new.joints[index], &old.joints[other]) {
                return false;
            }
            below.push((new.joints[index].child, old.joints[other].child));
        }
    }
    true
}

/// Where the default stiction speed sits when no calibration chose one; it only matters once
/// a calibration supplies Coulomb friction, which then also supplies its own.
const DEFAULT_STICTION_VELOCITY: f64 = 0.02;

/// How far two placements of one moving joint may differ, per transform entry, and still be one
/// placement: composing a fixed joint into the next moves its last bits, never a millimetre.
const PLACEMENT_EPSILON: f64 = 1e-12;

impl Dynamics {
    /// A description's dynamics, remembering its digest so only a calibration identified
    /// against exactly these bytes applies ([`Dynamics::calibrated`]).
    ///
    /// # Errors
    ///
    /// [`TreeError`] when the description is not a tree.
    pub fn of(urdf: &str, gravity: [f64; 3]) -> Result<Self, crate::kinematics::TreeError> {
        let mut dynamics = Self::new(Tree::parse(urdf)?, gravity);
        dynamics.description_sha256 = Some(sha256_hex(urdf));
        Ok(dynamics)
    }

    /// The description's own inertials, no friction, under `gravity` (root frame, m/s²). No
    /// calibration applies to dynamics built this way; read the description with
    /// [`Dynamics::of`] to calibrate.
    #[must_use]
    pub fn new(tree: Tree, gravity: [f64; 3]) -> Self {
        let leader = tree
            .joints
            .iter()
            .map(|joint| {
                (joint.kind != JointType::Fixed)
                    .then(|| {
                        tree.joints()
                            .iter()
                            .position(|axis| axis.name == joint.leader)
                    })
                    .flatten()
            })
            .collect();
        Self {
            inertia: tree.inertials.clone(),
            friction: vec![JointFriction::default(); tree.joints().len()],
            stiction_velocity: vec![DEFAULT_STICTION_VELOCITY; tree.joints().len()],
            loaded: false,
            description_sha256: None,
            superseded: Vec::new(),
            gravity,
            leader,
            tree,
        }
    }

    /// These dynamics, also accepting a calibration identified against one of `earlier`: the
    /// description's earlier revisions (the package keeps each at
    /// `<package>/_by_digest/<sha256>/`). A calibration keyed to one applies when the
    /// re-render did not reach what it identified ([`Dynamics::calibrated`]), so correcting a
    /// part no fit depends on (the neck's camera mount, under no arm) needs no re-key by hand.
    ///
    /// # Errors
    ///
    /// [`TreeError`] for an earlier revision that is not a tree.
    pub fn superseding(mut self, earlier: &[&str]) -> Result<Self, crate::kinematics::TreeError> {
        for urdf in earlier {
            self.superseded.push((sha256_hex(urdf), Tree::parse(urdf)?));
        }
        Ok(self)
    }

    /// Whether `earlier` and this description agree on everything `calibration` identified
    /// depends on: for each joint the calibration fits (a listed joint, or the joint above a
    /// listed link), every link and joint it carries, by name, and the moving joints between
    /// the root and it with where each sits on the one above, as the dynamics read them.
    /// Anything else may differ: torque at a fitted joint depends on nothing else. So a fixed
    /// link inserted above a fitted joint that leaves it where it was (the static upper body's
    /// shoulder mounts, 2026-11-08) keeps an arm's fit; a fit of the root link needs the whole
    /// tree unchanged.
    fn reaches_the_same(&self, earlier: &Tree, calibration: &DynamicsCalibration) -> bool {
        let (new, old) = (&self.tree, earlier);
        let above = |tree: &Tree, link: usize| tree.joints.iter().position(|j| j.child == link);
        let named = |tree: &Tree, name: &str| tree.links().iter().position(|l| l == name);
        // Both read from text: the same text is the same bits.
        let bits = |a: &[f64], b: &[f64]| a.iter().zip(b).all(|(x, y)| x.to_bits() == y.to_bits());
        let moves_alike = |a: &TreeJoint, b: &TreeJoint| {
            a.kind == b.kind
                && bits(&a.axis, &b.axis)
                && a.leader == b.leader
                && a.multiplier.to_bits() == b.multiplier.to_bits()
                && a.offset.to_bits() == b.offset.to_bits()
        };
        let same_joint =
            |a: &TreeJoint, b: &TreeJoint| moves_alike(a, b) && bits(&a.origin, &b.origin);
        let mut fitted: Vec<usize> = Vec::new();
        for (joint, _) in &calibration.joints {
            fitted.extend(
                new.joints
                    .iter()
                    .enumerate()
                    .filter(|(_, j)| j.kind != JointType::Fixed && &j.leader == joint)
                    .map(|(index, _)| index),
            );
        }
        for (link, _) in &calibration.links {
            if let Some(index) = named(new, link) {
                match above(new, index) {
                    Some(joint) => fitted.push(joint),
                    // The root link: everything hangs from it.
                    None => {
                        return new.links() == old.links()
                            && new.inertials == old.inertials
                            && new.joints.len() == old.joints.len()
                            && new.joints.iter().zip(&old.joints).all(|(a, b)| {
                                (a.parent, a.child) == (b.parent, b.child) && same_joint(a, b)
                            });
                    }
                }
            }
        }
        for joint in fitted {
            let child = &new.links()[new.joints[joint].child];
            let Some(theirs) = named(old, child).and_then(|link| above(old, link)) else {
                return false;
            };
            if new.root() != old.root() {
                return false;
            }
            let (mine, earlier) = (moving_path(new, joint), moving_path(old, theirs));
            if mine.len() != earlier.len()
                || !mine.iter().zip(&earlier).all(|((a, at_a), (b, at_b))| {
                    moves_alike(&new.joints[*a], &old.joints[*b])
                        && new.links()[new.joints[*a].child] == old.links()[old.joints[*b].child]
                        && at_a
                            .iter()
                            .zip(at_b)
                            .all(|(x, y)| (x - y).abs() <= PLACEMENT_EPSILON)
                })
            {
                return false;
            }
            if !carries_the_same(new, old, joint, theirs) {
                return false;
            }
        }
        true
    }

    /// These dynamics with one built robot's identified parameters in place of the
    /// description's: each listed link's mass properties, each listed joint's friction.
    ///
    /// # Errors
    ///
    /// [`DynamicsError::Description`] when the calibration was identified against another
    /// description than the one these dynamics were read from ([`Dynamics::of`] hashes it;
    /// dynamics built from a bare [`Tree`] accept none), unless it is an earlier revision
    /// ([`Dynamics::superseding`]) that differs in nothing the calibration depends on, and [`DynamicsError::Absent`] or
    /// [`DynamicsError::Repeated`] for a link or joint the tree lacks or the calibration lists
    /// twice. Which robot's units were fitted is the robot instance's to check
    /// (`sx_embodiments.instance.resolve`), which selects the calibration this is given.
    pub fn calibrated(mut self, calibration: &DynamicsCalibration) -> Result<Self, DynamicsError> {
        let Some(digest) = self.description_sha256.as_deref() else {
            return Err(DynamicsError::Description {
                expected: "a description read by Dynamics::of".into(),
                found: calibration.description_sha256.clone(),
            });
        };
        let earlier = self
            .superseded
            .iter()
            .find(|(sha, _)| *sha == calibration.description_sha256)
            .map(|(_, tree)| tree);
        if calibration.description_sha256 != digest
            && !earlier.is_some_and(|tree| self.reaches_the_same(tree, calibration))
        {
            return Err(DynamicsError::Description {
                expected: digest.to_owned(),
                found: calibration.description_sha256.clone(),
            });
        }
        let mut seen = std::collections::HashSet::new();
        for (link, inertia) in &calibration.links {
            if !seen.insert(link.as_str()) {
                return Err(DynamicsError::Repeated(link.clone()));
            }
            let index = self
                .tree
                .links()
                .iter()
                .position(|name| name == link)
                .ok_or_else(|| DynamicsError::Absent(link.clone()))?;
            // A physical fit can still be absurd (a 1000 kg forearm, a centre of mass off the
            // link): bounded by the description's.
            let described = self.inertia[index];
            let centre = |of: &LinkInertia| {
                of.first_moment
                    .map(|moment| if of.mass > 0.0 { moment / of.mass } else { 0.0 })
            };
            let (fitted, designed) = (centre(inertia), centre(&described));
            let shift = fitted
                .iter()
                .zip(&designed)
                .map(|(a, b)| (a - b) * (a - b))
                .sum::<f64>()
                .sqrt();
            if inertia.mass > FIT_MASS_FACTOR * described.mass + FIT_MASS_SLACK
                // A massless fit has no centre, and no torque to get wrong.
                || (inertia.mass > 0.0 && shift > FIT_CENTRE_SHIFT)
            {
                return Err(DynamicsError::Implausible {
                    link: link.clone(),
                    mass: inertia.mass,
                    design: described.mass,
                    shift,
                });
            }
            self.inertia[index] = *inertia;
        }
        let mut seen = std::collections::HashSet::new();
        for (joint, friction) in &calibration.joints {
            if !seen.insert(joint.as_str()) {
                return Err(DynamicsError::Repeated(joint.clone()));
            }
            let index = self
                .tree
                .joints()
                .iter()
                .position(|axis| &axis.name == joint)
                .ok_or_else(|| DynamicsError::Absent(joint.clone()))?;
            self.friction[index] = *friction;
            self.stiction_velocity[index] = calibration.stiction_velocity;
        }
        self.loaded = self.friction.iter().any(JointFriction::is_loaded);
        Ok(self)
    }

    /// The tree the dynamics run over; its [`Tree::joints`] order indexes every vector here.
    #[must_use]
    pub const fn tree(&self) -> &Tree {
        &self.tree
    }

    /// Each independent joint's drive friction, in [`Tree::joints`] order: zero until an
    /// identified calibration supplies it ([`Dynamics::calibrated`]).
    #[must_use]
    pub fn friction(&self) -> &[JointFriction] {
        &self.friction
    }

    #[must_use]
    pub const fn gravity(&self) -> [f64; 3] {
        self.gravity
    }

    /// Whether changing this coordinate leaves every static gravity torque unchanged.
    ///
    /// This conservative proof admits only one root rotation, including a fixed mount,
    /// about an axis parallel to this model's gravity. Moving ancestors, shared mimic
    /// leaders and every other joint kind are refused. The angular tolerance of 1e-10
    /// accounts for tiny URDF axis-rounding errors; it does not establish mechanical
    /// mounting alignment. This says nothing about inertia, Coriolis terms, geometry
    /// or collision checks, all of which still depend on the coordinate.
    #[must_use]
    pub fn gravity_independent(&self, joint: &str) -> bool {
        if !self.tree.joints().iter().any(|axis| axis.name == joint) {
            return false;
        }
        let mut matching = self
            .tree
            .joints
            .iter()
            .enumerate()
            .filter(|(_, physical)| physical.leader == joint);
        let Some((index, physical)) = matching.next() else {
            return false;
        };
        if matching.next().is_some()
            || !matches!(physical.kind, JointType::Revolute | JointType::Continuous)
        {
            return false;
        }
        let path = moving_path(&self.tree, index);
        if path.len() != 1 {
            return false;
        }
        let axis = times(&rotation(&path[0].1), physical.axis);
        let gravity_norm_squared = dot(self.gravity, self.gravity);
        let misalignment = cross(axis, self.gravity);
        gravity_norm_squared.is_finite()
            && gravity_norm_squared > 0.0
            && axis.iter().all(|value| value.is_finite())
            && dot(misalignment, misalignment) <= 1e-20 * gravity_norm_squared
    }

    /// Whether `coordinate` can affect `target`'s static gravity torque.
    ///
    /// Only disjoint kinematic branches (or a coordinate proven gravity-independent)
    /// are independent. Ancestor/descendant relationships are checked for every physical
    /// joint sharing either folded mimic leader. Unknown names fail closed. This does
    /// not establish independence of geometry, collision checks or dynamic torques.
    #[must_use]
    pub fn gravity_depends_on(&self, target: &str, coordinate: &str) -> bool {
        if ![target, coordinate]
            .iter()
            .all(|name| self.tree.joints().iter().any(|axis| axis.name == *name))
        {
            return true;
        }
        let physical = |name: &str| {
            self.tree
                .joints
                .iter()
                .enumerate()
                .filter_map(|(index, joint)| (joint.leader == name).then_some(index))
                .collect::<Vec<_>>()
        };
        let targets = physical(target);
        let coordinates = physical(coordinate);
        if targets.is_empty() || coordinates.is_empty() {
            return true;
        }
        if self.gravity_independent(coordinate) {
            return false;
        }
        targets.iter().any(|target| {
            coordinates.iter().any(|coordinate| {
                moving_path(&self.tree, *target)
                    .iter()
                    .any(|(index, _)| index == coordinate)
                    || moving_path(&self.tree, *coordinate)
                        .iter()
                        .any(|(index, _)| index == target)
            })
        })
    }

    /// Buffers sized for this tree, for [`Dynamics::inverse_into`] to reuse every tick.
    #[must_use]
    pub fn scratch(&self) -> Scratch {
        let links = self.tree.links().len();
        Scratch {
            motion: vec![Motion::REST; links],
            placed: vec![[0.0; 16]; self.tree.joints.len()],
            force: vec![[0.0; 3]; links],
            moment: vec![[0.0; 3]; links],
            rest: vec![0.0; self.tree.joints().len()],
            held: vec![0.0; self.tree.joints().len()],
        }
    }

    /// The torque (force, for a prismatic joint) each independent joint needs to move at
    /// `velocity` and `acceleration` through `position`: rigid body, gravity and friction.
    /// Allocates its answer; a control tick calls [`Dynamics::inverse_into`].
    ///
    /// # Errors
    ///
    /// As [`Dynamics::inverse_into`].
    pub fn inverse(
        &self,
        position: &[f64],
        velocity: &[f64],
        acceleration: &[f64],
    ) -> Result<Vec<f64>, DynamicsError> {
        let mut torque = vec![0.0; self.tree.joints().len()];
        self.inverse_into(
            position,
            velocity,
            acceleration,
            &mut self.scratch(),
            &mut torque,
        )?;
        Ok(torque)
    }

    /// [`Dynamics::inverse`] into `torque`, through `scratch` (from [`Dynamics::scratch`]):
    /// no allocation unless it fails.
    ///
    /// # Errors
    ///
    /// [`DynamicsError::Length`] unless each vector (and `torque`) has one value per
    /// [`Tree::joints`] and `scratch` was sized for this tree, and [`DynamicsError::NonFinite`]
    /// or [`DynamicsError::Placement`] for a non-finite value.
    pub fn inverse_into(
        &self,
        position: &[f64],
        velocity: &[f64],
        acceleration: &[f64],
        scratch: &mut Scratch,
        torque: &mut [f64],
    ) -> Result<(), DynamicsError> {
        self.rigid(position, velocity, acceleration, scratch, torque)?;
        if self.loaded {
            // The load is gravity's torque on each joint; the drive delivers the rigid torque.
            let mut held = std::mem::take(&mut scratch.held);
            let outcome = self.gravity_torque_into(position, scratch, &mut held);
            scratch.held = held;
            outcome?;
        }
        for (index, friction) in self.friction.iter().enumerate() {
            let external = if self.loaded {
                -scratch.held[index]
            } else {
                0.0
            };
            torque[index] += friction.torque(
                velocity[index],
                acceleration[index],
                torque[index],
                external,
                self.stiction_velocity[index],
            );
        }
        Ok(())
    }

    /// The torque that holds `position` still against gravity: [`Dynamics::inverse`] at rest.
    ///
    /// # Errors
    ///
    /// As [`Dynamics::inverse_into`].
    pub fn gravity_torque_into(
        &self,
        position: &[f64],
        scratch: &mut Scratch,
        torque: &mut [f64],
    ) -> Result<(), DynamicsError> {
        let rest = std::mem::take(&mut scratch.rest);
        let held = self.rigid(position, &rest, &rest, scratch, torque);
        scratch.rest = rest;
        held
    }

    fn check(
        &self,
        position: &[f64],
        velocity: &[f64],
        acceleration: &[f64],
        scratch: &Scratch,
        torque: &[f64],
    ) -> Result<(), DynamicsError> {
        let axes = self.tree.joints();
        for found in [
            position.len(),
            velocity.len(),
            acceleration.len(),
            torque.len(),
        ] {
            if found != axes.len() {
                return Err(DynamicsError::Length {
                    expected: axes.len(),
                    found,
                });
            }
        }
        if scratch.motion.len() != self.tree.links().len()
            || scratch.placed.len() != self.tree.joints.len()
        {
            return Err(DynamicsError::Length {
                expected: self.tree.links().len(),
                found: scratch.motion.len(),
            });
        }
        for (index, axis) in axes.iter().enumerate() {
            if !position[index].is_finite() {
                return Err(PlacementError::NonFinite(axis.name.clone()).into());
            }
            if !(velocity[index].is_finite() && acceleration[index].is_finite()) {
                return Err(DynamicsError::NonFinite(axis.name.clone()));
            }
        }
        Ok(())
    }

    /// Recursive Newton-Euler: velocities and accelerations root to leaf ([`Dynamics::motion`]),
    /// each link's wrench about its origin, then wrenches leaf to root, each joint taking its
    /// axis' share.
    fn rigid(
        &self,
        position: &[f64],
        velocity: &[f64],
        acceleration: &[f64],
        scratch: &mut Scratch,
        torque: &mut [f64],
    ) -> Result<(), DynamicsError> {
        self.check(position, velocity, acceleration, scratch, torque)?;
        self.motion(position, velocity, acceleration, scratch);
        let Scratch {
            motion,
            placed,
            force,
            moment,
            ..
        } = scratch;
        for (link, (inertia, link_motion)) in self.inertia.iter().zip(motion.iter()).enumerate() {
            let Motion {
                spin,
                spin_rate,
                acceleration,
            } = *link_motion;
            let h = inertia.first_moment;
            let tensor = symmetric(inertia.inertia);
            force[link] = add(
                add(scale(acceleration, inertia.mass), cross(spin_rate, h)),
                cross(spin, cross(spin, h)),
            );
            moment[link] = add(
                add(times(&tensor, spin_rate), cross(spin, times(&tensor, spin))),
                cross(h, acceleration),
            );
        }
        torque.fill(0.0);
        for ((joint, leader), local) in self
            .tree
            .joints
            .iter()
            .zip(&self.leader)
            .zip(placed.iter())
            .rev()
        {
            let (f, n) = (force[joint.child], moment[joint.child]);
            if let Some(index) = leader {
                let along_axis = if joint.kind == JointType::Prismatic {
                    dot(joint.axis, f)
                } else {
                    dot(joint.axis, n)
                };
                torque[*index] += joint.multiplier * along_axis;
            }
            let turn = rotation(local);
            let offset = [local[3], local[7], local[11]];
            let f_parent = times(&turn, f);
            let n_parent = add(times(&turn, n), cross(offset, f_parent));
            force[joint.parent] = add(force[joint.parent], f_parent);
            moment[joint.parent] = add(moment[joint.parent], n_parent);
        }
        Ok(())
    }

    /// Each link's motion at its origin, on its own axes, in [`Tree::links`] order, and each
    /// tree joint's `parent_from_child` at the positions given, into `scratch`. The root
    /// accelerates against gravity, which loads every link with its weight.
    fn motion(
        &self,
        position: &[f64],
        velocity: &[f64],
        acceleration: &[f64],
        scratch: &mut Scratch,
    ) {
        let motion = &mut scratch.motion;
        motion.fill(Motion::REST);
        motion[self.tree.root_index()].acceleration = scale(self.gravity, -1.0);
        for ((joint, leader), placed) in self
            .tree
            .joints
            .iter()
            .zip(&self.leader)
            .zip(scratch.placed.iter_mut())
        {
            let (q, qd, qdd) = leader.map_or((0.0, 0.0, 0.0), |index| {
                (
                    joint.multiplier.mul_add(position[index], joint.offset),
                    joint.multiplier * velocity[index],
                    joint.multiplier * acceleration[index],
                )
            });
            let local = match joint.kind {
                JointType::Fixed => joint.origin,
                JointType::Prismatic => compose(&joint.origin, &along(joint.axis, q)),
                JointType::Revolute | JointType::Continuous => {
                    compose(&joint.origin, &about(joint.axis, q))
                }
            };
            let turn = rotation(&local);
            let offset = [local[3], local[7], local[11]];
            let parent = motion[joint.parent];
            let carried = add(
                add(parent.acceleration, cross(parent.spin_rate, offset)),
                cross(parent.spin, cross(parent.spin, offset)),
            );
            let spin = transpose_times(&turn, parent.spin);
            let spin_rate = transpose_times(&turn, parent.spin_rate);
            let carried = transpose_times(&turn, carried);
            let z = joint.axis;
            motion[joint.child] = match joint.kind {
                JointType::Revolute | JointType::Continuous => Motion {
                    spin: add(spin, scale(z, qd)),
                    spin_rate: add(add(spin_rate, scale(z, qdd)), cross(spin, scale(z, qd))),
                    acceleration: carried,
                },
                JointType::Prismatic => Motion {
                    spin,
                    spin_rate,
                    acceleration: add(add(carried, scale(cross(spin, z), 2.0 * qd)), scale(z, qdd)),
                },
                JointType::Fixed => Motion {
                    spin,
                    spin_rate,
                    acceleration: carried,
                },
            };
            *placed = local;
        }
    }
}

/// The buffers one evaluation of [`Dynamics`] works in, sized once for its tree
/// ([`Dynamics::scratch`]) so a control tick reusing it allocates nothing.
#[derive(Clone, Debug)]
pub struct Scratch {
    motion: Vec<Motion>,
    placed: Vec<Transform>,
    force: Vec<[f64; 3]>,
    moment: Vec<[f64; 3]>,
    rest: Vec<f64>,
    /// Gravity's holding torque, for load-dependent friction.
    held: Vec<f64>,
}

/// One link's motion at its origin, on its own axes.
#[derive(Clone, Copy, Debug)]
struct Motion {
    spin: [f64; 3],
    spin_rate: [f64; 3],
    /// The origin's linear acceleration.
    acceleration: [f64; 3],
}

impl Motion {
    const REST: Self = Self {
        spin: [0.0; 3],
        spin_rate: [0.0; 3],
        acceleration: [0.0; 3],
    };
}

/// The lowercase hex SHA-256 of a description's bytes, as `sx_embodiments` names it.
#[must_use]
pub fn sha256_hex(text: &str) -> String {
    use sha2::{Digest, Sha256};
    use std::fmt::Write;
    Sha256::digest(text.as_bytes())
        .iter()
        .fold(String::with_capacity(64), |mut out, byte| {
            let _ = write!(out, "{byte:02x}");
            out
        })
}

type Matrix = [[f64; 3]; 3];

fn rotation(m: &Transform) -> Matrix {
    [[m[0], m[1], m[2]], [m[4], m[5], m[6]], [m[8], m[9], m[10]]]
}

const fn symmetric([xx, xy, xz, yy, yz, zz]: [f64; 6]) -> Matrix {
    [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]]
}

fn times(m: &Matrix, v: [f64; 3]) -> [f64; 3] {
    [dot(m[0], v), dot(m[1], v), dot(m[2], v)]
}

fn transpose_times(m: &Matrix, v: [f64; 3]) -> [f64; 3] {
    [
        m[0][0] * v[0] + m[1][0] * v[1] + m[2][0] * v[2],
        m[0][1] * v[0] + m[1][1] * v[1] + m[2][1] * v[2],
        m[0][2] * v[0] + m[1][2] * v[1] + m[2][2] * v[2],
    ]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn scale(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

/// Every principal minor of a symmetric 3x3 is at least `-tolerance`.
fn is_semidefinite(m: &Matrix, tolerance: f64) -> bool {
    let diagonal = (0..3).all(|i| m[i][i] >= -tolerance);
    let pairs = [(0, 1), (0, 2), (1, 2)].iter().all(|&(i, j)| {
        m[i][i].mul_add(m[j][j], -(m[i][j] * m[i][j])) >= -tolerance * tolerance.max(1.0)
    });
    let determinant = m[0][0] * m[1][1].mul_add(m[2][2], -(m[1][2] * m[2][1]))
        - m[0][1] * m[1][0].mul_add(m[2][2], -(m[1][2] * m[2][0]))
        + m[0][2] * m[1][0].mul_add(m[2][1], -(m[1][1] * m[2][0]));
    diagonal && pairs && determinant >= -tolerance * tolerance.max(1.0) * tolerance.max(1.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    const ROOT_YAW: &str = r#"<robot name="root-yaw">
      <link name="base"/><link name="mount"/><link name="chest"/>
      <link name="arm"><inertial><origin xyz="0.3 0 -0.2"/><mass value="2"/>
        <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
      </inertial></link>
      <joint name="mount" type="fixed"><parent link="base"/><child link="mount"/>
        <origin xyz="0.2 0.1 0.4"/></joint>
      <joint name="yaw" type="continuous"><parent link="mount"/><child link="chest"/>
        <axis xyz="0 0 1"/></joint>
      <joint name="pitch" type="revolute"><parent link="chest"/><child link="arm"/>
        <axis xyz="0 1 0"/><limit lower="-2" upper="2"/></joint>
    </robot>"#;

    #[test]
    fn only_unshared_root_rotation_about_gravity_proves_static_independence() {
        let model = Dynamics::of(ROOT_YAW, UPRIGHT).expect("root yaw model");
        assert!(model.gravity_independent("yaw"));
        assert!(!model.gravity_independent("pitch"));
        assert!(!model.gravity_independent("missing"));
        // A rotated fixed mount takes the local +y axis onto root +z.
        let rotated = ROOT_YAW
            .replace(
                "xyz=\"0.2 0.1 0.4\"",
                "xyz=\"0.2 0.1 0.4\" rpy=\"1.5707963267948966 0 0\"",
            )
            .replace("axis xyz=\"0 0 1\"", "axis xyz=\"0 1 0\"");
        assert!(
            Dynamics::of(&rotated, UPRIGHT)
                .expect("fixed mount")
                .gravity_independent("yaw")
        );
        let tilted = ROOT_YAW.replace("axis xyz=\"0 0 1\"", "axis xyz=\"0.000001 0 1\"");
        assert!(
            !Dynamics::of(&tilted, UPRIGHT)
                .expect("tilt")
                .gravity_independent("yaw")
        );
        assert!(
            !Dynamics::of(ROOT_YAW, [0.1, 0.0, -9.81])
                .expect("tilted gravity")
                .gravity_independent("yaw")
        );
        assert!(
            !Dynamics::of(ROOT_YAW, [0.0; 3])
                .expect("zero gravity")
                .gravity_independent("yaw")
        );
        let sliding = ROOT_YAW.replace(
            "name=\"yaw\" type=\"continuous\"",
            "name=\"yaw\" type=\"prismatic\"",
        );
        assert!(
            !Dynamics::of(&sliding, UPRIGHT)
                .expect("sliding")
                .gravity_independent("yaw")
        );
        let ancestor = ROOT_YAW.replace(
            "name=\"mount\" type=\"fixed\"",
            "name=\"mount\" type=\"continuous\"",
        );
        assert!(
            !Dynamics::of(&ancestor, UPRIGHT)
                .expect("moving mount")
                .gravity_independent("yaw")
        );
        let mimicked = ROOT_YAW.replace(
            "<axis xyz=\"0 1 0\"/><limit",
            "<axis xyz=\"0 1 0\"/><mimic joint=\"yaw\"/><limit",
        );
        assert!(
            !Dynamics::of(&mimicked, UPRIGHT)
                .expect("shared leader")
                .gravity_independent("yaw")
        );
    }

    #[test]
    fn static_upper_body_torso_yaw_does_not_change_any_gravity_torque() {
        let model = Dynamics::of(
            include_str!(
                "../../../assets/sentient_static_upper_body/sentient_static_upper_body.urdf"
            ),
            UPRIGHT,
        )
        .expect("actual upper body");
        assert!(model.gravity_independent("torso_joint"));
        assert!(!model.gravity_independent("left_shoulder_pitch_joint"));
        let torso = model
            .tree()
            .joints()
            .iter()
            .position(|a| a.name == "torso_joint")
            .expect("torso");
        let mut scratch = model.scratch();
        let mut position = vec![0.0; model.tree().joints().len()];
        let mut reference = vec![0.0; position.len()];
        let mut actual = reference.clone();
        // Several independent arm postures ensure a nonzero, changing gravity load.
        for phase in [-0.7_f64, 0.0, 0.6] {
            for (index, value) in position.iter_mut().enumerate() {
                #[allow(clippy::cast_precision_loss)] // Actual robot has fewer than 32 joints.
                let offset = (index as f64 * 0.31 + phase).sin() * 0.4;
                *value = offset;
            }
            position[torso] = 0.0;
            model
                .gravity_torque_into(&position, &mut scratch, &mut reference)
                .expect("reference");
            assert!(reference.iter().any(|torque| torque.abs() > 0.1));
            for yaw in [-1.1, -0.3, 0.7, 1.1] {
                position[torso] = yaw;
                model
                    .gravity_torque_into(&position, &mut scratch, &mut actual)
                    .expect("yaw sweep");
                for (index, (actual, reference)) in actual.iter().zip(&reference).enumerate() {
                    assert!(
                        (actual - reference).abs() < 1e-8,
                        "{}: {actual} != {reference}",
                        model.tree().joints()[index].name
                    );
                }
            }
        }
    }

    const GRAVITY_BRANCHES: &str = r#"<robot name="branches">
      <link name="base"/><link name="torso"/><link name="left"/>
      <link name="right"/><link name="finger"/><link name="head"/>
      <joint name="base_pitch" type="continuous"><parent link="base"/><child link="torso"/>
        <axis xyz="0 1 0"/></joint>
      <joint name="left" type="continuous"><parent link="torso"/><child link="left"/>
        <axis xyz="0 1 0"/></joint>
      <joint name="right" type="continuous"><parent link="torso"/><child link="right"/>
        <axis xyz="0 1 0"/></joint>
      <joint name="finger" type="continuous"><parent link="left"/><child link="finger"/>
        <axis xyz="1 0 0"/></joint>
      <joint name="neck" type="continuous"><parent link="torso"/><child link="head"/>
        <axis xyz="0 1 0"/></joint>
    </robot>"#;

    #[test]
    fn gravity_dependency_keeps_ancestors_descendants_and_every_folded_mimic_branch() {
        let model = Dynamics::of(GRAVITY_BRANCHES, UPRIGHT).expect("branched model");
        assert!(!model.gravity_depends_on("left", "right"));
        assert!(!model.gravity_depends_on("left", "neck"));
        assert!(model.gravity_depends_on("left", "base_pitch"));
        assert!(model.gravity_depends_on("base_pitch", "left"));
        assert!(model.gravity_depends_on("left", "finger"));
        assert!(model.gravity_depends_on("finger", "left"));
        assert!(model.gravity_depends_on("left", "left"));
        assert!(model.gravity_depends_on("missing", "right"));
        assert!(model.gravity_depends_on("left", "missing"));
        let coupled = GRAVITY_BRANCHES.replace(
            "<axis xyz=\"1 0 0\"/>",
            "<axis xyz=\"1 0 0\"/><mimic joint=\"right\"/>",
        );
        let coupled = Dynamics::of(&coupled, UPRIGHT).expect("cross-branch mimic");
        assert!(coupled.gravity_depends_on("left", "right"));
        assert!(coupled.gravity_depends_on("right", "left"));
        let yaw = Dynamics::of(ROOT_YAW, UPRIGHT).expect("root yaw");
        assert!(!yaw.gravity_depends_on("pitch", "yaw"));
        assert!(yaw.gravity_depends_on("missing", "yaw"));
    }

    #[test]
    fn left_arm_gravity_is_unchanged_by_actual_right_arm_and_neck_coordinates() {
        let model = Dynamics::of(
            include_str!(
                "../../../assets/sentient_static_upper_body/sentient_static_upper_body.urdf"
            ),
            UPRIGHT,
        )
        .expect("actual upper body");
        let axes = model.tree().joints();
        let left: Vec<_> = axes
            .iter()
            .enumerate()
            .filter_map(|(index, joint)| {
                (joint.name.starts_with("left_") && !joint.name.contains("gripper"))
                    .then_some(index)
            })
            .collect();
        assert_eq!(left.len(), 7);
        let other: Vec<_> = axes
            .iter()
            .enumerate()
            .filter_map(|(index, joint)| {
                (joint.name.starts_with("right_") || joint.name.starts_with("so101_"))
                    .then_some(index)
            })
            .collect();
        assert!(!other.is_empty());
        for &target in &left {
            for &coordinate in &other {
                assert!(!model.gravity_depends_on(&axes[target].name, &axes[coordinate].name));
            }
        }
        assert!(
            model.gravity_depends_on("left_wrist_roll_joint", "left_gripper_left_finger_joint")
        );
        let mut scratch = model.scratch();
        let mut position = vec![0.0; axes.len()];
        let mut reference = vec![0.0; axes.len()];
        let mut actual = reference.clone();
        for left_phase in [-0.8_f64, 0.2, 0.9] {
            for (index, value) in position.iter_mut().enumerate() {
                #[allow(clippy::cast_precision_loss)] // The actual robot has fewer than 32 joints.
                let phase = index as f64 * 0.37 + left_phase;
                *value = 0.4 * phase.sin();
            }
            model
                .gravity_torque_into(&position, &mut scratch, &mut reference)
                .expect("reference");
            assert!(left.iter().any(|index| reference[*index].abs() > 0.1));
            for right_phase in [-1.1_f64, -0.3, 0.4, 1.2] {
                for &index in &other {
                    #[allow(clippy::cast_precision_loss)]
                    // The actual robot has fewer than 32 joints.
                    let phase = index as f64 * 0.29 + right_phase;
                    position[index] = phase.sin();
                }
                model
                    .gravity_torque_into(&position, &mut scratch, &mut actual)
                    .expect("other branches");
                for &index in &left {
                    assert!(
                        (actual[index] - reference[index]).abs() < 1e-8,
                        "{} changes with the other branches: {} != {}",
                        axes[index].name,
                        actual[index],
                        reference[index]
                    );
                }
            }
        }
    }

    fn digest(text: &str) -> String {
        sha256_hex(text)
    }

    const PENDULUM: &str = r#"<robot name="pendulum">
      <link name="base"/>
      <link name="arm">
        <inertial><origin xyz="0 0 -0.5"/><mass value="2"/>
          <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>
      </link>
      <joint name="hinge" type="revolute">
        <parent link="base"/><child link="arm"/><axis xyz="0 1 0"/>
        <limit lower="-3" upper="3"/>
      </joint>
    </robot>"#;

    #[test]
    fn a_pendulum_needs_m_g_l_sin_q_plus_its_inertia() {
        let dynamics = Dynamics::new(Tree::parse(PENDULUM).expect("tree"), UPRIGHT);
        let q = 0.3_f64;
        let qdd = 1.7;
        let tau = dynamics.inverse(&[q], &[0.9], &[qdd]).expect("torque");
        // Hanging along -z, turning about +y: gravity pulls back with -m g l sin q.
        let expected = (0.01 + 2.0 * 0.25) * qdd + 2.0 * STANDARD_GRAVITY * 0.5 * q.sin();
        assert!(
            (tau[0] - expected).abs() < 1e-12,
            "{} != {expected}",
            tau[0]
        );
    }

    #[test]
    fn friction_adds_armature_viscous_and_a_smooth_coulomb() {
        let tree = Tree::parse(PENDULUM).expect("tree");
        let calibration = DynamicsCalibration {
            certification: Certification::Fitted,
            sources: Vec::new(),
            description_sha256: digest(PENDULUM),
            stiction_velocity: 0.05,
            links: vec![],
            joints: vec![(
                "hinge".into(),
                JointFriction {
                    coulomb: 0.4,
                    viscous: 0.2,
                    armature: 0.03,
                    ..JointFriction::default()
                },
            )],
        };
        let plain = Dynamics::new(tree, UPRIGHT);
        let rubbed = Dynamics::of(PENDULUM, UPRIGHT)
            .expect("dynamics")
            .calibrated(&calibration)
            .expect("calibrated");
        let (q, qd, qdd) = (0.2, 0.1, 2.0);
        let added = rubbed.inverse(&[q], &[qd], &[qdd]).expect("torque")[0]
            - plain.inverse(&[q], &[qd], &[qdd]).expect("torque")[0];
        let expected = 0.03 * qdd + 0.2 * qd + 0.4 * (qd / 0.05_f64).tanh();
        assert!((added - expected).abs() < 1e-12);
        assert_eq!(
            rubbed.inverse(&[q], &[0.0], &[0.0]),
            plain.inverse(&[q], &[0.0], &[0.0])
        );
    }

    #[test]
    fn deployed_deadband_calibration_preserves_gravity_and_suppresses_only_dry_friction() {
        let mut document = serde_json::json!({
            "schema": "sx.calibration/v1", "kind": "dynamics",
            "description_sha256": digest(PENDULUM), "stiction_velocity": 0.05,
            "units": [], "measurement": {"method":"synthetic"}, "links": [], "joints": [{
                "joint": "hinge", "coulomb": 0.4, "viscous": 0.2, "armature": 0.03,
                "stribeck": 0.0, "stribeck_velocity": 0.0, "stribeck_exponent": 0.0,
                "load_motor": 0.0, "load_external": 0.0,
                "load_motor_stribeck": 0.0, "load_external_stribeck": 0.0
            }]
        });
        let legacy = DynamicsCalibration::parse(&document.to_string()).expect("legacy calibration");
        assert_eq!(
            legacy.joints[0].1.velocity_deadband.to_bits(),
            0.0_f64.to_bits()
        );
        document["joints"][0]["velocity_deadband"] = serde_json::json!(0.02);
        let calibration =
            DynamicsCalibration::parse(&document.to_string()).expect("deployed calibration");
        let base = Dynamics::of(PENDULUM, UPRIGHT).expect("base");
        let model = base.clone().calibrated(&calibration).expect("calibrated");
        let mut original_gravity = vec![0.0];
        let mut calibrated_gravity = vec![0.0];
        base.gravity_torque_into(&[0.3], &mut base.scratch(), &mut original_gravity)
            .unwrap();
        model
            .gravity_torque_into(&[0.3], &mut model.scratch(), &mut calibrated_gravity)
            .unwrap();
        assert_eq!(calibrated_gravity, original_gravity);
        for (speed, dry) in [
            (0.0, 0.0),
            (0.01, 0.0),
            (-0.01, 0.0),
            (0.02, 0.0),
            (-0.02, 0.0),
            (0.03, 0.4 * 0.2_f64.tanh()),
            (-0.03, -0.4 * 0.2_f64.tanh()),
        ] {
            let actual = model.inverse(&[0.3], &[speed], &[2.0]).unwrap()[0]
                - base.inverse(&[0.3], &[speed], &[2.0]).unwrap()[0];
            assert!(
                (actual - (0.03 * 2.0 + 0.2 * speed + dry)).abs() < 1e-12,
                "speed {speed}: {actual}"
            );
        }
        document["joints"][0]["velocity_deadband"] = serde_json::json!(-0.01);
        assert!(matches!(
            DynamicsCalibration::parse(&document.to_string()),
            Err(DynamicsError::Unphysical(_))
        ));
        document["joints"][0]["velocity_deadband"] = serde_json::Value::Null;
        assert!(DynamicsCalibration::parse(&document.to_string()).is_err());
        document["joints"][0]["velocity_deadband"] = serde_json::json!(0.02);
        document["joints"][0]["unexpected_term"] = serde_json::json!(1.0);
        assert!(DynamicsCalibration::parse(&document.to_string()).is_err());
    }

    #[test]
    fn disjoint_calibrations_keep_each_joints_smoothing_independent_of_load_order() {
        let urdf = branched("0 0 0", "2.0");
        let plain = Dynamics::of(&urdf, UPRIGHT).unwrap();
        let calibration = |joint: &str, coulomb, stiction_velocity| DynamicsCalibration {
            certification: Certification::Fitted,
            sources: Vec::new(),
            description_sha256: digest(&urdf),
            stiction_velocity,
            links: vec![],
            joints: vec![(
                joint.to_owned(),
                JointFriction {
                    coulomb,
                    ..JointFriction::default()
                },
            )],
        };
        let hinge = calibration("hinge", 0.4, 0.02);
        let pan = calibration("pan", 0.6, 0.04);
        let forward = plain
            .clone()
            .calibrated(&hinge)
            .unwrap()
            .calibrated(&pan)
            .unwrap();
        let reverse = plain
            .clone()
            .calibrated(&pan)
            .unwrap()
            .calibrated(&hinge)
            .unwrap();
        let width = plain.tree().joints().len();
        let q = vec![0.0; width];
        let speed = vec![0.02; width];
        let acceleration = vec![0.0; width];
        let base = plain.inverse(&q, &speed, &acceleration).unwrap();
        let actual = forward.inverse(&q, &speed, &acceleration).unwrap();
        let reversed = reverse.inverse(&q, &speed, &acceleration).unwrap();
        for (index, joint) in plain.tree().joints().iter().enumerate() {
            let expected = match joint.name.as_str() {
                "hinge" => 0.4 * 1.0_f64.tanh(),
                "pan" => 0.6 * 0.5_f64.tanh(),
                _ => 0.0,
            };
            assert!((actual[index] - base[index] - expected).abs() < 1e-12);
            assert!((reversed[index] - actual[index]).abs() < 1e-12);
        }
    }

    #[test]
    fn a_calibration_of_another_description_or_absent_link_is_refused() {
        let tree = Tree::parse(PENDULUM).expect("tree");
        let mut calibration = DynamicsCalibration {
            certification: Certification::Fitted,
            sources: Vec::new(),
            description_sha256: digest(PENDULUM),
            stiction_velocity: 0.02,
            links: vec![("elsewhere".into(), LinkInertia::ZERO)],
            joints: vec![],
        };
        assert!(matches!(
            Dynamics::new(tree, UPRIGHT).calibrated(&calibration),
            Err(DynamicsError::Description { .. })
        ));
        let dynamics = Dynamics::of(PENDULUM, UPRIGHT).expect("dynamics");
        let mut elsewhere = calibration.clone();
        elsewhere.description_sha256 = "0".repeat(64);
        assert!(matches!(
            dynamics.clone().calibrated(&elsewhere),
            Err(DynamicsError::Description { .. })
        ));
        assert_eq!(
            dynamics.clone().calibrated(&calibration),
            Err(DynamicsError::Absent("elsewhere".into()))
        );
        calibration.links = vec![
            ("arm".into(), LinkInertia::ZERO),
            ("arm".into(), LinkInertia::ZERO),
        ];
        assert_eq!(
            dynamics.calibrated(&calibration),
            Err(DynamicsError::Repeated("arm".into()))
        );
    }

    #[test]
    fn a_physical_but_absurd_fit_is_refused_and_a_plausible_one_kept() {
        let dynamics = Dynamics::of(PENDULUM, UPRIGHT).expect("dynamics");
        let arm = dynamics
            .tree()
            .links()
            .iter()
            .position(|link| link == "arm")
            .expect("arm");
        let design = dynamics.inertia[arm].mass;
        let at = dynamics.inertia[arm]
            .first_moment
            .map(|moment| moment / design);
        let fit = |mass: f64, shift: f64| DynamicsCalibration {
            certification: Certification::Fitted,
            sources: Vec::new(),
            description_sha256: digest(PENDULUM),
            stiction_velocity: 0.02,
            links: vec![(
                "arm".into(),
                LinkInertia {
                    mass,
                    first_moment: [mass * at[0], mass * at[1], mass * (at[2] + shift)],
                    inertia: [0.0; 6],
                },
            )],
            joints: vec![],
        };
        // Heavier than its CAD and its centre a few centimetres off, as a real arm with its
        // motors is: kept.
        assert!(
            dynamics
                .clone()
                .calibrated(&fit(2.0 * design + 0.5, 0.05))
                .is_ok()
        );
        // A 1000 kg link, and a centre of mass 15 cm from the design's: refused.
        assert!(matches!(
            dynamics.clone().calibrated(&fit(1000.0, 0.0)),
            Err(DynamicsError::Implausible { .. })
        ));
        assert!(matches!(
            dynamics.calibrated(&fit(design, 0.15)),
            Err(DynamicsError::Implausible { .. })
        ));
    }

    #[test]
    fn physical_inertia_obeys_the_triangle_inequality() {
        let rod = LinkInertia::from_centre(
            1.0,
            &crate::kinematics::from_xyz_rpy([0.1, 0.0, 0.0], [0.0; 3]),
            [0.0, 0.0, 0.0, 0.1, 0.0, 0.1],
        );
        assert!(rod.is_physical());
        // Principal moments 0.1, 0.1, 0.3: 0.3 > 0.1 + 0.1.
        let impossible = LinkInertia::from_centre(
            1.0,
            &crate::kinematics::from_xyz_rpy([0.0; 3], [0.0; 3]),
            [0.1, 0.0, 0.0, 0.1, 0.0, 0.3],
        );
        assert!(!impossible.is_physical());
        let negative = LinkInertia { mass: -1.0, ..rod };
        assert!(!negative.is_physical());
    }

    /// A pendulum arm beside a neck whose camera is `camera` (an `xyz` centre of mass).
    fn branched(camera: &str, arm: &str) -> String {
        format!(
            r#"<robot name="branched"><link name="base"/>
      <link name="arm"><inertial><origin xyz="0 0 -0.5"/><mass value="{arm}"/>
        <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial></link>
      <link name="neck"/>
      <link name="camera"><inertial><origin xyz="{camera}"/><mass value="0.2"/>
        <inertia ixx="0.001" ixy="0" ixz="0" iyy="0.001" iyz="0" izz="0.001"/></inertial></link>
      <joint name="hinge" type="revolute"><parent link="base"/><child link="arm"/>
        <axis xyz="0 1 0"/><limit lower="-3" upper="3"/></joint>
      <joint name="pan" type="revolute"><parent link="base"/><child link="neck"/>
        <axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint>
      <joint name="tilt" type="revolute"><parent link="neck"/><child link="camera"/>
        <axis xyz="0 1 0"/><limit lower="-3" upper="3"/></joint>
    </robot>"#
        )
    }

    /// The torso, then the arm on its shoulder at `shoulder`; with `mount`, the shoulder sits
    /// on a fixed mount link (mass `mount_mass`) placed at `mount` on the torso instead.
    fn mounted(mount: Option<(&str, &str)>, mount_mass: &str) -> String {
        let arm = r#"<link name="arm"><inertial><origin xyz="0 0 -0.5"/><mass value="2"/>
        <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial></link>
      <link name="hand"><inertial><mass value="0.5"/>
        <inertia ixx="0.001" ixy="0" ixz="0" iyy="0.001" iyz="0" izz="0.001"/></inertial></link>
      <joint name="wrist" type="revolute"><parent link="arm"/><child link="hand"/>
        <origin xyz="0 0 -1"/><axis xyz="1 0 0"/><limit lower="-3" upper="3"/></joint>"#;
        let torso = r#"<link name="base"/><link name="torso"><inertial><mass value="5"/>
        <inertia ixx="0.1" ixy="0" ixz="0" iyy="0.1" iyz="0" izz="0.1"/></inertial></link>
      <joint name="waist" type="revolute"><parent link="base"/><child link="torso"/>
        <axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint>"#;
        let shoulder = match mount {
            None => r#"<joint name="shoulder" type="revolute"><parent link="torso"/>
        <child link="arm"/><origin xyz="0 0.2 0.3"/><axis xyz="0 1 0"/>
        <limit lower="-3" upper="3"/></joint>"#
                .to_owned(),
            Some((at, then)) => format!(
                r#"<link name="mount"><inertial><mass value="{mount_mass}"/>
        <inertia ixx="0.001" ixy="0" ixz="0" iyy="0.001" iyz="0" izz="0.001"/></inertial></link>
      <joint name="mount_joint" type="fixed"><parent link="torso"/><child link="mount"/>
        <origin xyz="{at}"/></joint>
      <joint name="shoulder" type="revolute"><parent link="mount"/><child link="arm"/>
        <origin xyz="{then}"/><axis xyz="0 1 0"/><limit lower="-3" upper="3"/></joint>"#
            ),
        };
        format!(r#"<robot name="mounted">{torso}{arm}{shoulder}</robot>"#)
    }

    /// A fixed mount inserted between the torso and an arm that leaves the shoulder where it
    /// was keeps the arm's fit, whatever the mount and the torso now weigh; one that moves the
    /// shoulder does not, nor does any fit of the waist, which carries the mount.
    #[test]
    fn a_fixed_mount_above_a_fitted_arm_that_leaves_it_in_place_keeps_its_fit() {
        let old = mounted(None, "0");
        let fit = |joint: &str, link: &str| DynamicsCalibration {
            certification: Certification::Fitted,
            sources: Vec::new(),
            description_sha256: digest(&old),
            stiction_velocity: 0.05,
            links: vec![(
                link.into(),
                LinkInertia {
                    mass: 2.1,
                    first_moment: [0.0, 0.0, -1.0],
                    inertia: [0.5, 0.0, 0.0, 0.5, 0.0, 0.01],
                },
            )],
            joints: vec![(joint.into(), JointFriction::default())],
        };
        let knowing = |urdf: &str| {
            Dynamics::of(urdf, UPRIGHT)
                .expect("dynamics")
                .superseding(&[&old])
                .expect("earlier")
        };
        let kept = mounted(Some(("0 0.2 0.3", "0 0 0")), "0.4");
        assert!(knowing(&kept).calibrated(&fit("shoulder", "arm")).is_ok());
        assert!(knowing(&kept).calibrated(&fit("wrist", "arm")).is_ok());
        // Split differently between the mount and the shoulder's own origin: the same place.
        let split = mounted(Some(("0 0.1 0.3", "0 0.1 0")), "0.4");
        assert!(knowing(&split).calibrated(&fit("shoulder", "arm")).is_ok());
        // The shoulder moved by a millimetre.
        let moved = mounted(Some(("0 0.2 0.301", "0 0 0")), "0.4");
        assert!(matches!(
            knowing(&moved).calibrated(&fit("shoulder", "arm")),
            Err(DynamicsError::Description { .. })
        ));
        // The waist carries the mount: its fit depends on it.
        assert!(matches!(
            knowing(&kept).calibrated(&fit("waist", "arm")),
            Err(DynamicsError::Description { .. })
        ));
        assert!(matches!(
            knowing(&kept).calibrated(&fit("shoulder", "torso")),
            Err(DynamicsError::Description { .. })
        ));
    }

    /// A calibration of the arm survives a re-render that only moves the neck's camera, and
    /// only when the earlier revision is known; one reaching the arm, or fitting the neck,
    /// does not.
    #[test]
    fn a_fit_survives_a_re_render_that_does_not_reach_it() {
        let old = branched("0.03 0 0", "2");
        let moved = branched("0 0.03 0", "2");
        let fit = |joint: &str| DynamicsCalibration {
            certification: Certification::Fitted,
            sources: Vec::new(),
            description_sha256: digest(&old),
            stiction_velocity: 0.05,
            links: vec![(
                "arm".into(),
                LinkInertia {
                    mass: 2.1,
                    first_moment: [0.0, 0.0, -1.0],
                    inertia: [0.5, 0.0, 0.0, 0.5, 0.0, 0.01],
                },
            )],
            joints: vec![(joint.into(), JointFriction::default())],
        };
        let current = |urdf: &str| Dynamics::of(urdf, UPRIGHT).expect("dynamics");
        assert!(
            current(&moved).calibrated(&fit("hinge")).is_err(),
            "unknown revision"
        );
        let knowing = |urdf: &str| current(urdf).superseding(&[&old]).expect("earlier");
        assert!(knowing(&moved).calibrated(&fit("hinge")).is_ok());
        // The neck's own fit depends on the camera it carries.
        assert!(matches!(
            knowing(&moved).calibrated(&fit("pan")),
            Err(DynamicsError::Description { .. })
        ));
        // A re-render that changes the arm itself.
        assert!(
            knowing(&branched("0.03 0 0", "3"))
                .calibrated(&fit("hinge"))
                .is_err()
        );
    }
}
