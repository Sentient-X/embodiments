"""What was measured about one physical unit, kept apart from the design it was built to.

Five kinds are read here, and any other is carried whole (:class:`OtherCalibration`):

- :class:`CameraUnitCalibration`: one camera unit's intrinsics at one image profile.
- :class:`RigidCalibration`: one rigid transform between two frames of a body, either
  absolute or a correction of the description's own edge (mount corrections, hand-eye,
  stereo pairs and depth-to-colour alignment are all this).
- :class:`JointUnitCalibration`: one actuator or encoder unit's zero, direction and range.
- :class:`ActuatorUnitCalibration`: one motor's own friction, rotor inertia and torque
  constant, measured off the robot, which go wherever that motor goes.
- :class:`DynamicsCalibration`: one built robot's identified mass properties and joint
  friction (a model of any kind, :mod:`sx_embodiments.friction`), replacing the description's
  estimated inertials for exactly that description.

Each carries a :class:`Measurement` (method, time, residual, evidence) and is identified by
the digest of its document. Calibration never moves an embodiment id: a robot instance
(:mod:`sx_embodiments.instance`) selects calibrations for the units placed in its body.
Sealed forms recorded before these kinds existed keep their bytes; their readers parse them
into these kinds, recording the sealed document as evidence.
"""

from __future__ import annotations

import itertools
import json
import math
from collections.abc import Collection, Iterable, Mapping
from dataclasses import dataclass, field, replace
from datetime import UTC, datetime, timedelta
from enum import StrEnum
from typing import TYPE_CHECKING, Final, Literal, NewType, cast

from sx_contracts import Sha256Digest
from sx_contracts.identity import JsonValue, canonical_json, content_digest

from .errors import EmbodimentError
from .fisheye import incidence_angle
from .friction import (
    BAM,
    BAM_TERMS,
    BamFriction,
    FrictionError,
    FrictionModel,
    FrictionState,
    ShaftFriction,
)

if TYPE_CHECKING:
    from .parts import CameraOptics

CALIBRATION_SCHEMA: Final = "sx.calibration/v1"

#: The joint value at an actuator's or encoder's zero when no unit was measured. The drive
#: map every driver applies is ``actuator = sign * (joint - zero_offset) * reduction``; a
#: measured unit supplies ``zero_offset`` and multiplies the design ``sign`` by its direction.
UNCALIBRATED_ZERO: Final = 0.0
#: The worst gravity residual, N·m, a reference model fit may record and still be applied: it
#: is near zero only when the drive's zeros agree with the reference's encoder offsets, and a
#: fit above it feeds forward a gravity the robot was never measured to have. The station's
#: ``DynamicsCalibration::parse`` holds the same bound.
REFERENCE_RESIDUAL_BOUND_NM: Final = 1e-3
#: How far ahead of this computer's clock the one that dated a measurement may run.
CLOCK_DIFFERENCE: Final = timedelta(minutes=5)

UnitSerial = NewType("UnitSerial", str)
"""The identity a physical unit reports or carries: a serial, a flash UID, a bus serial."""

CalibrationId = NewType("CalibrationId", Sha256Digest)


class CalibrationError(EmbodimentError):
    """A calibration document or value is not a usable measurement."""


class CalibrationMethod(StrEnum):
    """How a calibration was measured. Solvers name theirs; sealed forms map onto these."""

    VENDOR_FACTORY = "vendor_factory"  # read from the unit's own factory record
    CHECKERBOARD = "checkerboard"
    CHARUCO = "charuco"
    APRILTAG = "apriltag"
    HAND_EYE = "hand_eye"
    BOARD_EPISODE_FIT = (
        "board_episode_fit"  # a board seen in a recorded episode, solved over the chain
    )
    HOMING = "homing"  # the unit was set at a known pose and its reading taken as the zero
    #: A tool point held on one fixed point while the tracked body tilts about it; least squares
    #: gives the point in the body's frame (position only)
    PIVOT = "pivot"
    #: Held poses and an excitation trajectory, motor torque fitted by weighted least squares
    DYNAMICS_IDENTIFICATION = "dynamics_identification"
    #: Another model's gravity, accepted on the robot, fitted onto this description's links by
    #: least squares (``tools/import_reference_dynamics.py``)
    REFERENCE_MODEL_FIT = "reference_model_fit"
    #: One motor identified by itself, off the robot
    MOTOR_BENCH = "motor_bench"
    UNRECORDED = "unrecorded"  # a sealed form that never said how it was measured


class ResidualUnit(StrEnum):
    PIXEL = "pixel"
    METRE = "metre"
    RADIAN = "radian"
    NEWTON_METRE = "newton_metre"


class EvidenceKind(StrEnum):
    IMAGE = "image"  # sha256 of one calibration view
    EPISODE = "episode"  # an episode id the solve or its check used
    SEALED_DOCUMENT = "sealed_document"  # sha256 of the sealed form this was parsed from
    #: sha256 of the dynamics fit a reference model was certified beside: the robot's existing
    #: fit, which ships trimmed and names the same digest as its ``sealed_document``
    CERTIFIED_BESIDE = "certified_beside"
    #: who confirmed that the part measured is the one fitted now, and when: why a measurement
    #: made at another address holds at this one
    CONFIRMED_SAME_PART = "confirmed_same_part"


@dataclass(frozen=True, slots=True)
class Residual:
    value: float
    unit: ResidualUnit

    def __post_init__(self) -> None:
        if not math.isfinite(self.value) or self.value < 0.0:
            raise CalibrationError("its remaining error is below zero or not a usable number")


@dataclass(frozen=True, slots=True)
class Evidence:
    kind: EvidenceKind
    reference: str

    def __post_init__(self) -> None:
        if not self.reference.strip() or self.reference != self.reference.strip():
            raise CalibrationError("one of its sources has no name")


@dataclass(frozen=True, slots=True)
class Measurement:
    """How, when and how well one calibration was measured, and from what."""

    method: CalibrationMethod
    measured_at: datetime | None
    residual: Residual | None = None
    evidence: tuple[Evidence, ...] = ()

    def __post_init__(self) -> None:
        if self.measured_at is not None and self.measured_at.utcoffset() is None:
            raise CalibrationError("its measurement time has no time zone")
        if len(set(self.evidence)) != len(self.evidence):
            raise CalibrationError("it lists one of its sources twice")

    def refusal(self) -> str | None:
        """Why a measurement with this record does not hold, whatever it measured: it is dated
        later than now, beyond what two clocks differ by, so the date that says it is the newest
        is wrong."""
        if self.measured_at is None or self.measured_at <= datetime.now(UTC) + CLOCK_DIFFERENCE:
            return None
        return f"it is dated in the future ({self.measured_at.astimezone(UTC):%Y-%m-%d %H:%M} UTC)"

    def to_dict(self) -> dict[str, JsonValue]:
        return {
            "method": self.method.value,
            "measured_at": (
                self.measured_at.astimezone(UTC).isoformat().replace("+00:00", "Z")
                if self.measured_at is not None
                else None
            ),
            "residual": (
                {"value": self.residual.value, "unit": self.residual.unit.value}
                if self.residual is not None
                else None
            ),
            "evidence": [
                {"kind": item.kind.value, "reference": item.reference} for item in self.evidence
            ],
        }

    @classmethod
    def from_dict(cls, document: Mapping[str, object]) -> Measurement:
        _exact(document, {"method", "measured_at", "residual", "evidence"})
        measured_at = document.get("measured_at")
        residual = document.get("residual")
        residual_object = _object(residual, "residual") if residual is not None else None
        if residual_object is not None and set(residual_object) != {"value", "unit"}:
            raise _ungiven("residual", "a number and its unit")
        entries = [_object(item, "evidence") for item in _list(document, "evidence")]
        if any(set(entry) != {"kind", "reference"} for entry in entries):
            raise _ungiven("evidence", "a list of kinds and names")
        return cls(
            method=_one_of(CalibrationMethod, document, "method"),
            measured_at=(
                utc_time(_string(measured_at, "measured_at")) if measured_at is not None else None
            ),
            residual=(
                Residual(
                    _number(residual_object, "value"),
                    _one_of(ResidualUnit, residual_object, "unit", "unit of its remaining error"),
                )
                if residual_object is not None
                else None
            ),
            evidence=tuple(
                Evidence(
                    _one_of(EvidenceKind, entry, "kind", "kind of source"),
                    _string(entry["reference"], "evidence"),
                )
                for entry in entries
            ),
        )


def utc_time(text: str) -> datetime:
    """Read an ISO-8601 UTC time written with ``Z``; every other spelling is refused."""
    unreadable = f"its measurement time {text!r} is not a UTC time such as 2026-10-25T09:30:00Z"
    if not text.endswith("Z") or "T" not in text:
        raise CalibrationError(unreadable)
    try:
        value = datetime.fromisoformat(text.removesuffix("Z") + "+00:00")
    except ValueError as error:
        raise CalibrationError(unreadable) from error
    return value


#: Coefficients each distortion model takes, in the camera wire vocabulary.
DISTORTION_COEFFICIENTS: Final[Mapping[str, int]] = {
    "none": 0,
    "plumb_bob": 5,
    "rational_polynomial": 8,
    "equidistant": 4,
    "kannala_brandt": 4,
}


@dataclass(frozen=True, slots=True)
class CameraUnitCalibration:
    """One camera unit's intrinsics, measured for exactly ``width`` x ``height``.

    ``unit`` is ``None`` only for a sealed form that never recorded which unit it measured;
    a robot instance refuses to select such a calibration.
    """

    unit: UnitSerial | None
    width: int
    height: int
    image_from_camera: tuple[float, ...]
    distortion_model: str
    distortion_coefficients: tuple[float, ...]
    measurement: Measurement

    def __post_init__(self) -> None:
        _require_unit(self.unit)
        if type(self.width) is not int or type(self.height) is not int:
            raise CalibrationError("its picture's width or height is not a whole number")
        if self.width <= 0 or self.height <= 0:
            raise CalibrationError("its picture's width or height is not above zero")
        if len(self.image_from_camera) != 9 or not all(
            math.isfinite(value) for value in self.image_from_camera
        ):
            raise CalibrationError("its lens matrix is not nine usable numbers")
        fx, _skew, cx, row_1_x, fy, cy, row_2_x, row_2_y, row_2_z = self.image_from_camera
        if fx <= 0.0 or fy <= 0.0:
            raise CalibrationError("its lens's focal length is not above zero")
        if (
            any(abs(value) > 1e-9 for value in (row_1_x, row_2_x, row_2_y))
            or abs(row_2_z - 1.0) > 1e-9
        ):
            raise CalibrationError("its lens matrix has numbers where 0 or 1 belongs")
        if not (0.0 <= cx < self.width and 0.0 <= cy < self.height):
            raise CalibrationError("its lens's centre lies outside the picture")
        expected = DISTORTION_COEFFICIENTS.get(self.distortion_model)
        if expected is None:
            raise _unknown("distortion_model", self.distortion_model)
        if len(self.distortion_coefficients) != expected or not all(
            math.isfinite(value) for value in self.distortion_coefficients
        ):
            raise CalibrationError(
                f"its lens distortion is not the {expected} usable numbers that"
                f" {self.distortion_model} takes"
            )


class RigidReference(StrEnum):
    """What a rigid transform is measured against."""

    #: ``parent_from_child`` is the whole transform between the two frames.
    ABSOLUTE = "absolute"
    #: ``parent_from_child`` corrects the description's own transform between the frames:
    #: ``T_actual = T_description · parent_from_child``, valid only for one exact URDF.
    DESCRIPTION = "description"


@dataclass(frozen=True, slots=True)
class RigidCalibration:
    """One rigid transform between two frames, row-major 4x4 in metres.

    ``units`` are the physical units whose placement was measured (a camera and the arm it
    was solved against, a gripper on its controller); empty when the transform belongs to
    the robot as a whole. A ``DESCRIPTION`` reference names the URDF it corrects.
    """

    parent_frame: str
    child_frame: str
    parent_from_child: tuple[float, ...]
    reference: RigidReference
    description_sha256: Sha256Digest | None
    units: tuple[UnitSerial, ...]
    measurement: Measurement

    def __post_init__(self) -> None:
        for frame in (self.parent_frame, self.child_frame):
            if not frame.strip() or frame != frame.strip():
                raise CalibrationError("it does not name both of the links it measures between")
        if self.parent_frame == self.child_frame and self.reference is RigidReference.DESCRIPTION:
            raise CalibrationError("it corrects where a link is from itself")
        if self.parent_frame == self.child_frame and any(
            abs(a - b) > 1e-9
            for a, b in zip(self.parent_from_child, IDENTITY_TRANSFORM, strict=False)
        ):
            raise CalibrationError("it puts a link away from itself")
        if (self.reference is RigidReference.DESCRIPTION) != (self.description_sha256 is not None):
            raise CalibrationError(
                "it corrects a robot description it does not name, or names one it does not correct"
            )
        if self.description_sha256 is not None:
            object.__setattr__(self, "description_sha256", Sha256Digest(self.description_sha256))
        for unit in self.units:
            _require_unit(unit)
        if len(set(self.units)) != len(self.units) or list(self.units) != sorted(self.units):
            raise _unordered("units")
        _require_rigid(self.parent_from_child)


@dataclass(frozen=True, slots=True)
class JointUnitCalibration:
    """One actuator or encoder unit's measured zero, direction and range.

    ``zero_offset`` is the joint value, in the joint's own unit, at which the unit reads
    zero; it is the ``zero_offset`` of the drive map. ``direction`` is ``-1`` when the unit
    turns against its design sign. ``range`` is the measured travel, when one was taken.
    """

    unit: UnitSerial | None
    zero_offset: float
    direction: Literal[1, -1]
    range: tuple[float, float] | None
    measurement: Measurement

    def __post_init__(self) -> None:
        _require_unit(self.unit)
        if not math.isfinite(self.zero_offset):
            raise CalibrationError("its zero position is not a usable number")
        if self.direction not in (1, -1):
            raise CalibrationError(_DIRECTION)
        if self.range is not None:
            lower, upper = self.range
            if not (math.isfinite(lower) and math.isfinite(upper) and lower < upper):
                raise CalibrationError(
                    "its measured travel does not run from a lower to a higher position"
                )


@dataclass(frozen=True, slots=True)
class ActuatorUnitCalibration:
    """One motor's own numbers, measured with it off the robot, at its output shaft.

    They are the motor's, so they hold on whichever joint it is installed; its zero and
    direction there are a :class:`JointUnitCalibration`. ``model`` is the product, by any name,
    where the bench recorded it. What was not measured is ``None``.
    """

    unit: UnitSerial | None
    model: str | None
    friction: ShaftFriction | None
    #: The rotor's inertia at the output shaft, kg·m².
    armature: float | None
    #: Output torque per winding current, N·m/A.
    torque_constant: float | None
    measurement: Measurement

    def __post_init__(self) -> None:
        _require_unit(self.unit)
        if self.model is not None and (not self.model.strip() or self.model != self.model.strip()):
            raise CalibrationError("its motor's model is empty or has spaces around it")
        for value in (self.armature, self.torque_constant):
            if value is not None and not (math.isfinite(value) and value > 0.0):
                raise CalibrationError("its rotor inertia or torque constant is not above zero")
        if self.friction is None and self.armature is None and self.torque_constant is None:
            raise CalibrationError("it measures nothing about the motor")


@dataclass(frozen=True, slots=True)
class LinkInertia:
    """One link's mass properties on its own frame, the ten numbers joint torque is linear in.

    ``first_moment`` is mass times the centre of mass (kg·m); ``inertia`` is the tensor about
    the link's origin (kg·m², ``xx, xy, xz, yy, yz, zz``), as
    ``sx_embodiment_drivers::LinkInertia`` reads it.
    """

    link: str
    mass: float
    first_moment: tuple[float, float, float]
    inertia: tuple[float, float, float, float, float, float]

    def __post_init__(self) -> None:
        if not self.link.strip() or self.link != self.link.strip():
            raise CalibrationError("it measures a link it does not name")
        if not is_physical_inertia(self.mass, self.first_moment, self.inertia):
            raise CalibrationError(f"{self.link}: no real part has this mass and inertia")


def is_physical_inertia(
    mass: float, first_moment: tuple[float, ...], inertia: tuple[float, ...]
) -> bool:
    """Whether non-negative mass can be spread to give these properties: mass at least zero, and
    about the centre of mass a tensor whose second moment ``tr(I)/2 - I`` is positive
    semidefinite (non-negative principal moments obeying the triangle inequality)."""
    values = (mass, *first_moment, *inertia)
    if len(first_moment) != 3 or len(inertia) != 6:
        return False
    if not all(math.isfinite(value) for value in values) or mass < 0.0:
        return False
    if mass == 0.0:
        return all(abs(value) <= 1e-12 for value in (*first_moment, *inertia))
    centre = tuple(value / mass for value in first_moment)
    squared = sum(value * value for value in centre)
    xx, xy, xz, yy, yz, zz = inertia
    about = ((xx, xy, xz), (xy, yy, yz), (xz, yz, zz))
    at_centre = [
        [
            about[i][j] - mass * ((squared if i == j else 0.0) - centre[i] * centre[j])
            for j in range(3)
        ]
        for i in range(3)
    ]
    half_trace = (at_centre[0][0] + at_centre[1][1] + at_centre[2][2]) / 2.0
    second = [
        [(half_trace if i == j else 0.0) - at_centre[i][j] for j in range(3)] for i in range(3)
    ]
    tolerance = 1e-9 * max(abs(half_trace), 1e-12)
    slack = tolerance * max(tolerance, 1.0)
    pairs = all(
        second[i][i] * second[j][j] - second[i][j] ** 2 >= -slack
        for i, j in ((0, 1), (0, 2), (1, 2))
    )
    (a, b, c), (d, e, f), (g, h, k) = second
    determinant = a * (e * k - f * h) - b * (d * k - f * g) + c * (d * h - e * g)
    return (
        all(second[i][i] >= -tolerance for i in range(3))
        and pairs
        and determinant >= -slack * max(tolerance, 1.0)
    )


@dataclass(frozen=True, slots=True)
class JointFriction:
    """What one joint's drive adds to rigid-body torque: its reflected rotor inertia and its
    friction, a model of any kind (:mod:`sx_embodiments.friction`).

    ``velocity_deadband`` (rad/s) is how feed-forward reads the reference speed, not a friction
    term: below it no dry friction is fed forward, so a reference that jitters about zero gets
    no push that flips with the noise. The document carries it only when it is not zero.

    ``actuator`` is the unit that drove the joint when this was measured, ``None`` where nobody
    recorded it; the document carries it only when it is known. The friction and rotor inertia
    are that unit's in that joint, so they are set aside once another drives it
    (:mod:`sx_embodiments.relationships`).

    **Zero is not a measurement.** Every geared joint has friction and every rotor inertia, and
    a fit bounded at zero leaves one it could not see at exactly zero, which a station then
    adds: nothing. :attr:`identified_model` and :attr:`identified_armature` are what the entry
    says of the robot, ``None`` where it holds only that zero."""

    joint: str
    model: FrictionModel
    armature: float = 0.0
    velocity_deadband: float = 0.0
    actuator: UnitSerial | None = None

    def __post_init__(self) -> None:
        _require_unit(self.actuator)
        if not self.joint.strip() or self.joint != self.joint.strip():
            raise CalibrationError("it measures a joint it does not name")
        if not all(
            math.isfinite(value) and value >= 0.0
            for value in (self.armature, self.velocity_deadband)
        ):
            raise CalibrationError(
                f"{self.joint}: its rotor inertia or speed deadband is below zero or not a usable"
                " number"
            )

    @property
    def identified_model(self) -> FrictionModel | None:
        """The friction, unless it is BAM's with every term that resists zero. Another kind's
        parameters are its own, so a model of one always says something."""
        if self.model.kind == BAM and not BamFriction.of(self.model).resists:
            return None
        return self.model

    @property
    def identified_armature(self) -> float | None:
        return self.armature or None

    def torque(self, state: FrictionState, acceleration: float, stiction_velocity: float) -> float:
        """What the drive adds to move in ``state`` at ``acceleration``: the rotor's inertia,
        the friction's drag, and its dry budget with a smooth sign that rises over
        ``stiction_velocity`` past the deadband, so it adds nothing at rest, where the
        direction is unknown. ``sx_embodiment_drivers::JointFriction::torque`` is the same.

        A kind this process has no law for is refused (:class:`UnknownFrictionError`)."""
        return self.armature * acceleration + self.shaft(stiction_velocity).torque(state)

    def shaft(self, stiction_velocity: float) -> ShaftFriction:
        """The friction as a feed-forward applies it, at the joint."""
        return ShaftFriction(self.model, stiction_velocity, self.velocity_deadband)


@dataclass(frozen=True, slots=True)
class DynamicsCalibration:
    """One built robot's identified dynamics, valid only for the description it was fitted to.

    ``links`` replace the description's inertials link by link (a link not listed keeps the
    design estimate); ``joints`` carry each identified joint's friction. ``units`` are the
    actuator units whose torque readings were fitted. The description is never edited:
    ``sx_embodiment_drivers::Dynamics::calibrated`` applies this record over it, and refuses
    it for any other description.
    """

    description_sha256: Sha256Digest
    stiction_velocity: float
    links: tuple[LinkInertia, ...]
    joints: tuple[JointFriction, ...]
    units: tuple[UnitSerial, ...]
    measurement: Measurement

    def __post_init__(self) -> None:
        object.__setattr__(self, "description_sha256", Sha256Digest(self.description_sha256))
        if not (math.isfinite(self.stiction_velocity) and self.stiction_velocity > 0.0):
            raise CalibrationError("its sliding speed is not above zero")
        names = [item.link for item in self.links]
        if names != sorted(set(names)):
            raise _unordered("links")
        joints = [item.joint for item in self.joints]
        if joints != sorted(set(joints)):
            raise _unordered("joints")
        if not self.links and not self.joints:
            raise CalibrationError("it measures no link and no joint")
        for unit in self.units:
            _require_unit(unit)
        if len(set(self.units)) != len(self.units) or list(self.units) != sorted(self.units):
            raise _unordered("units")
        measurement = self.measurement
        beside = [e for e in measurement.evidence if e.kind is EvidenceKind.CERTIFIED_BESIDE]
        if measurement.method is CalibrationMethod.REFERENCE_MODEL_FIT:
            residual = measurement.residual
            if residual is None or residual.unit is not ResidualUnit.NEWTON_METRE:
                raise CalibrationError(
                    "it copies another robot model and does not give its remaining error in N·m"
                )
            if residual.value > REFERENCE_RESIDUAL_BOUND_NM:
                raise CalibrationError(
                    f"it copies another robot model only to within {residual.value:.4g} N·m, over"
                    f" the {REFERENCE_RESIDUAL_BOUND_NM:g} N·m allowed: set the joints' zero"
                    " positions to match that model's and import it again"
                )
            if len(beside) > 1:
                raise CalibrationError("it was checked beside more than one measurement")
        elif beside:
            raise CalibrationError(
                "it was checked beside another measurement, which only one that copies another"
                " robot model can be"
            )

    @property
    def certified_beside(self) -> str | None:
        """The digest of the fit this one was certified beside, for a reference model fit
        imported with ``--supersede``."""
        return next(
            (
                item.reference
                for item in self.measurement.evidence
                if item.kind is EvidenceKind.CERTIFIED_BESIDE
            ),
            None,
        )

    def trims(self, source: str) -> bool:
        """Whether this is the fit of digest ``source`` without the parts another one names."""
        return any(
            item.kind is EvidenceKind.SEALED_DOCUMENT and item.reference == source
            for item in self.measurement.evidence
        )


def uncertified_together(calibrations: Mapping[str, DynamicsCalibration]) -> dict[str, str]:
    """Each reference model fit of a robot's set (by name) that would run in a model other than
    the one it was certified in, and why: one certified beside a fit needs exactly one other,
    the trimmed fit naming that same digest as its source; one certified on the description
    alone needs to be the only one (``sx_embodiment_drivers::certified_together``)."""

    refused: dict[str, str] = {}
    for name, calibration in calibrations.items():
        if calibration.measurement.method is not CalibrationMethod.REFERENCE_MODEL_FIT:
            continue
        others = {key: value for key, value in calibrations.items() if key != name}
        beside = calibration.certified_beside
        if beside is None:
            if others:
                refused[name] = (
                    "it was checked on the robot's design alone, and the robot also has"
                    f" {', '.join(sorted(others))}"
                )
            continue
        companions = [key for key, value in others.items() if value.trims(beside)]
        if companions != list(others) or len(companions) != 1:
            refused[name] = (
                f"it was checked beside the trimmed copy of measurement {beside[:12]}, and the"
                f" robot has it with {', '.join(sorted(others)) or 'no other'}: assign it with"
                " exactly the trimmed file the importer wrote beside it"
            )
    return refused


@dataclass(frozen=True, slots=True)
class OtherCalibration:
    """A calibration of a kind this package does not read: carried whole, so an instance keeps
    it and its id, and applied by nothing here. ``fields`` is the document beside its schema,
    kind and measurement; a caller that needs a kind asks for that kind's own type."""

    kind: str
    fields: Mapping[str, JsonValue] = field(hash=False)
    measurement: Measurement

    def __post_init__(self) -> None:
        if not self.kind.strip() or self.kind != self.kind.strip() or self.kind in _READ_KINDS:
            raise _unknown("kind", self.kind)
        if set(self.fields) & {"schema", "kind", "measurement"}:
            raise CalibrationError("a calibration's fields stand beside its kind and measurement")
        try:
            copied = json.loads(canonical_json(dict(self.fields)))
        except (TypeError, ValueError) as error:
            raise CalibrationError(f"a calibration is a finite JSON object: {error}") from error
        object.__setattr__(self, "fields", copied)


_READ_KINDS: Final = frozenset({"camera_unit", "rigid", "joint_unit", "actuator_unit", "dynamics"})

Calibration = (
    CameraUnitCalibration
    | RigidCalibration
    | JointUnitCalibration
    | ActuatorUnitCalibration
    | DynamicsCalibration
    | OtherCalibration
)


def calibration_to_dict(calibration: Calibration) -> dict[str, JsonValue]:
    """The one document form; its digest is the calibration's id."""
    body: dict[str, JsonValue]
    match calibration:
        case CameraUnitCalibration():
            body = {
                "kind": "camera_unit",
                "unit": calibration.unit,
                "width": calibration.width,
                "height": calibration.height,
                "image_from_camera": list(calibration.image_from_camera),
                "distortion_model": calibration.distortion_model,
                "distortion_coefficients": list(calibration.distortion_coefficients),
            }
        case RigidCalibration():
            body = {
                "kind": "rigid",
                "parent_frame": calibration.parent_frame,
                "child_frame": calibration.child_frame,
                "parent_from_child": list(calibration.parent_from_child),
                "reference": calibration.reference.value,
                "description_sha256": calibration.description_sha256,
                "units": list(calibration.units),
            }
        case JointUnitCalibration():
            body = {
                "kind": "joint_unit",
                "unit": calibration.unit,
                "zero_offset": calibration.zero_offset,
                "direction": calibration.direction,
                "range": list(calibration.range) if calibration.range is not None else None,
            }
        case ActuatorUnitCalibration():
            friction = calibration.friction
            body = {
                "kind": "actuator_unit",
                "unit": calibration.unit,
                "model": calibration.model,
                "friction": (
                    {
                        **friction.model.to_dict(),
                        "stiction_velocity": friction.stiction_velocity,
                        "velocity_deadband": friction.velocity_deadband,
                    }
                    if friction is not None
                    else None
                ),
                "armature": calibration.armature,
                "torque_constant": calibration.torque_constant,
            }
        case DynamicsCalibration():
            body = {
                "kind": "dynamics",
                "description_sha256": calibration.description_sha256,
                "stiction_velocity": calibration.stiction_velocity,
                "links": [
                    {
                        "link": item.link,
                        "mass": item.mass,
                        "first_moment": list(item.first_moment),
                        "inertia": list(item.inertia),
                    }
                    for item in calibration.links
                ],
                "joints": _joints_to_dicts(calibration.joints),
                "units": list(calibration.units),
            }
        case OtherCalibration():
            body = {"kind": calibration.kind, **calibration.fields}
    return {
        "schema": CALIBRATION_SCHEMA,
        **body,
        "measurement": calibration.measurement.to_dict(),
    }


def calibration_id(calibration: Calibration) -> CalibrationId:
    return CalibrationId(content_digest(calibration_to_dict(calibration)))


def calibration_from_dict(document: Mapping[str, object]) -> Calibration:
    """Read one calibration document. Another schema is refused; a kind this package does not
    read is an :class:`OtherCalibration`."""
    if document.get("schema") != CALIBRATION_SCHEMA:
        raise CalibrationError("it is not a calibration record this version can read")
    measurement = Measurement.from_dict(_object(document.get("measurement"), "measurement"))
    kind = document.get("kind")
    if kind == "camera_unit":
        expected = {"width", "height", "image_from_camera", "distortion_model"}
        expected |= {"distortion_coefficients", "unit"}
        _exact(document, expected | _ENVELOPE)
        return CameraUnitCalibration(
            unit=_unit(document.get("unit")),
            width=_integer(document, "width"),
            height=_integer(document, "height"),
            image_from_camera=_numbers(document, "image_from_camera"),
            distortion_model=_text(document, "distortion_model"),
            distortion_coefficients=_numbers(document, "distortion_coefficients"),
            measurement=measurement,
        )
    if kind == "rigid":
        expected = {"parent_frame", "child_frame", "parent_from_child", "reference"}
        expected |= {"description_sha256", "units"}
        _exact(document, expected | _ENVELOPE)
        description = document.get("description_sha256")
        return RigidCalibration(
            parent_frame=_text(document, "parent_frame"),
            child_frame=_text(document, "child_frame"),
            parent_from_child=_numbers(document, "parent_from_child"),
            reference=_one_of(RigidReference, document, "reference"),
            description_sha256=_description(document) if description is not None else None,
            units=_units(document),
            measurement=measurement,
        )
    if kind == "joint_unit":
        _exact(document, {"unit", "zero_offset", "direction", "range"} | _ENVELOPE)
        direction = document.get("direction")
        if direction not in (1, -1) or type(direction) is not int:
            raise CalibrationError(_DIRECTION)
        span = document.get("range")
        bounds = _number_list(span, "range") if span is not None else None
        if bounds is not None and len(bounds) != 2:
            raise CalibrationError("its measured travel does not have two ends")
        return JointUnitCalibration(
            unit=_unit(document.get("unit")),
            zero_offset=_number(document, "zero_offset"),
            direction=cast("Literal[1, -1]", direction),
            range=(bounds[0], bounds[1]) if bounds is not None else None,
            measurement=measurement,
        )
    if kind == "actuator_unit":
        _exact(document, {"unit", "model", "friction", "armature", "torque_constant"} | _ENVELOPE)
        model, friction = document.get("model"), document.get("friction")
        return ActuatorUnitCalibration(
            unit=_unit(document.get("unit")),
            model=_string(model, "model") if model is not None else None,
            friction=(
                _shaft_from_dict(_object(friction, "friction")) if friction is not None else None
            ),
            armature=_optional_number(document, "armature"),
            torque_constant=_optional_number(document, "torque_constant"),
            measurement=measurement,
        )
    if kind == "dynamics":
        expected = {"description_sha256", "stiction_velocity", "links", "joints", "units"}
        _exact(document, expected | _ENVELOPE)
        return _dynamics_from_dict(document, measurement)
    return OtherCalibration(
        kind=_string(kind, "kind"),
        fields=cast(
            "Mapping[str, JsonValue]",
            {
                name: value
                for name, value in document.items()
                if name not in ("schema", "kind", "measurement")
            },
        ),
        measurement=measurement,
    )


def _shaft_from_dict(entry: Mapping[str, object]) -> ShaftFriction:
    """An actuator's friction: its kind, that kind's parameters, and how its dry part starts."""
    _exact(entry, {"kind", "parameters", "stiction_velocity", "velocity_deadband"})
    parameters = _object(entry["parameters"], "parameters")
    try:
        return ShaftFriction(
            FrictionModel(_text(entry, "kind"), cast("Mapping[str, JsonValue]", parameters)),
            _number(entry, "stiction_velocity"),
            _number(entry, "velocity_deadband"),
        )
    except FrictionError as error:
        raise CalibrationError(str(error)) from error


def _dynamics_from_dict(
    document: Mapping[str, object], measurement: Measurement
) -> DynamicsCalibration:
    parsed_links: list[LinkInertia] = []
    for item in _list(document, "links"):
        entry = _object(item, "links")
        _exact(entry, {"link", "mass", "first_moment", "inertia"})
        moment = _numbers(entry, "first_moment")
        tensor = _numbers(entry, "inertia")
        if len(moment) != 3:
            raise _ungiven("first_moment", "three numbers")
        if len(tensor) != 6:
            raise _ungiven("inertia", "six numbers")
        parsed_links.append(
            LinkInertia(
                link=_text(entry, "link"),
                mass=_number(entry, "mass"),
                first_moment=(moment[0], moment[1], moment[2]),
                inertia=(tensor[0], tensor[1], tensor[2], tensor[3], tensor[4], tensor[5]),
            )
        )
    return DynamicsCalibration(
        description_sha256=_description(document),
        stiction_velocity=_number(document, "stiction_velocity"),
        links=tuple(parsed_links),
        joints=_joints_from_dicts(_list(document, "joints")),
        units=_units(document),
        measurement=measurement,
    )


#: The BAM terms a flat joint entry holds, every one written beside the joint and its armature.
_FLAT_BAM_TERMS: Final = tuple(name for name in BAM_TERMS if not name.endswith("_quadratic"))


def _flat_terms(item: JointFriction) -> dict[str, float] | None:
    """The joint's flat terms, or None when a flat entry cannot say all of it: another kind, a
    quadratic term, a named actuator, or a Stribeck exponent under 1, which its readers refuse."""
    if item.model.kind != BAM or item.actuator is not None:
        return None
    law = BamFriction.of(item.model)
    if law.load_motor_quadratic or law.load_external_quadratic:
        return None
    if law.fades and law.stribeck_exponent < 1.0:
        return None
    return {name: law.terms[name] for name in _FLAT_BAM_TERMS}


def _joints_to_dicts(joints: tuple[JointFriction, ...]) -> list[JsonValue]:
    """A fit's joint entries in its one form: flat, which every station reads, when that says
    all of every joint, and each joint's friction by kind when it does not."""
    flat = [_flat_terms(item) for item in joints]
    entries: list[JsonValue] = []
    for item, terms in zip(joints, flat, strict=True):
        entry: dict[str, JsonValue] = {"joint": item.joint}
        if terms is None or None in flat:
            entry |= {"armature": item.armature, "friction": item.model.to_dict()}
        else:
            entry |= {
                "coulomb": terms.pop("coulomb"),
                "viscous": terms.pop("viscous"),
                "armature": item.armature,
                **terms,
            }
        if item.velocity_deadband:
            entry["velocity_deadband"] = item.velocity_deadband
        if item.actuator is not None:
            entry["actuator"] = item.actuator
        entries.append(entry)
    return entries


def _joints_from_dicts(entries: list[object]) -> tuple[JointFriction, ...]:
    """A fit's joints, from either form; one document is written in one of them."""
    parsed = [_object(item, "joints") for item in entries]
    if len({"friction" in entry for entry in parsed}) > 1:
        raise CalibrationError("it says what kind some joints' friction is, and not the others'")
    return tuple(_joint_from_dict(entry) for entry in parsed)


def _joint_from_dict(entry: Mapping[str, object]) -> JointFriction:
    """One joint's entry. The flat form is converted to a ``bam`` model of the same terms."""
    joint = _text(entry, "joint")
    expected = {"joint", "armature"} | ({"velocity_deadband", "actuator"} & set(entry))
    try:
        if "friction" in entry:
            _exact(entry, expected | {"friction"})
            friction = _object(entry["friction"], "friction")
            _exact(friction, {"kind", "parameters"})
            parameters = _object(friction["parameters"], "parameters")
            model = FrictionModel(
                _text(friction, "kind"), cast("Mapping[str, JsonValue]", parameters)
            )
        else:
            _exact(entry, expected | set(_FLAT_BAM_TERMS))
            model = BamFriction(**{name: _number(entry, name) for name in _FLAT_BAM_TERMS}).model
        armature = _number(entry, "armature")
        deadband = _number(entry, "velocity_deadband") if "velocity_deadband" in entry else 0.0
        actuator = UnitSerial(_text(entry, "actuator")) if "actuator" in entry else None
    except (CalibrationError, FrictionError) as error:
        raise CalibrationError(f"{joint}: {error}") from error
    return JointFriction(joint, model, armature, deadband, actuator)


def matrix_from_pose(
    translation_m: tuple[float, float, float],
    rotation_xyzw: tuple[float, float, float, float],
) -> tuple[float, ...]:
    """The row-major 4x4 of a translation and a unit quaternion."""
    x, y, z, w = rotation_xyzw
    return (
        1 - 2 * (y * y + z * z),
        2 * (x * y - z * w),
        2 * (x * z + y * w),
        translation_m[0],
        2 * (x * y + z * w),
        1 - 2 * (x * x + z * z),
        2 * (y * z - x * w),
        translation_m[1],
        2 * (x * z - y * w),
        2 * (y * z + x * w),
        1 - 2 * (x * x + y * y),
        translation_m[2],
        0.0,
        0.0,
        0.0,
        1.0,
    )


IDENTITY_TRANSFORM: Final = matrix_from_pose((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))


def _require_rigid(matrix: tuple[float, ...]) -> None:
    if len(matrix) != 16 or not all(math.isfinite(value) for value in matrix):
        raise CalibrationError("its position between the two links is not sixteen usable numbers")
    if any(abs(a - b) > 1e-6 for a, b in zip(matrix[12:], (0.0, 0.0, 0.0, 1.0), strict=True)):
        raise CalibrationError("its position between the two links does not end in 0 0 0 1")
    rows = (matrix[0:3], matrix[4:7], matrix[8:11])
    for i in range(3):
        for j in range(3):
            dot = sum(rows[i][k] * rows[j][k] for k in range(3))
            if abs(dot - (1.0 if i == j else 0.0)) > 1e-5:
                raise CalibrationError("its turn between the two links stretches or skews them")
    (a, b, c), (d, e, f), (g, h, i) = rows
    determinant = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)
    if abs(determinant - 1.0) > 1e-5:
        raise CalibrationError("its turn between the two links mirrors them")


def _require_unit(unit: UnitSerial | None) -> None:
    if unit is not None and (not unit.strip() or unit != unit.strip()):
        raise CalibrationError("a part's serial number is empty or has spaces around it")


#: What every calibration document says beside its kind's own fields.
_ENVELOPE: Final = frozenset({"schema", "kind", "measurement"})

_DIRECTION: Final = "its direction is not 1 or -1"


def _exact(document: Mapping[str, object], fields: Collection[str]) -> None:
    if missing := set(fields) - set(document):
        raise CalibrationError(f"the record does not give its {_said(missing)}")
    if extra := set(document) - set(fields):
        raise CalibrationError(f"the record has entries this version does not read: {_said(extra)}")


#: Each field a reason names, in the words a person reads it by; any other reads as written.
_WORDS: Final[Mapping[str, str]] = {
    "measurement": "measurement details",
    "method": "way of measuring",
    "residual": "remaining error",
    "evidence": "sources",
    "reference": "kind of position",
    "parameters": "friction values",
    "measured_at": "measurement time",
    "unit": "part's serial number",
    "units": "parts' serial numbers",
    "image_from_camera": "lens matrix",
    "distortion_model": "lens distortion model",
    "distortion_coefficients": "lens distortion",
    "zero_offset": "zero position",
    "range": "measured travel",
    "description_sha256": "robot description",
    "stiction_velocity": "sliding speed",
    "first_moment": "centre of mass",
    "armature": "rotor inertia",
    "actuator": "motor",
    "velocity_deadband": "speed deadband",
    "parent_frame": "first link",
    "child_frame": "second link",
    "parent_from_child": "position between the two links",
}


def _said(names: Iterable[str]) -> str:
    return ", ".join(_WORDS.get(name, name.replace("_", " ")) for name in sorted(names))


def _ungiven(name: str, form: str) -> CalibrationError:
    return CalibrationError(f"the record does not give its {_said((name,))} as {form}")


def _unknown(name: str, value: str) -> CalibrationError:
    return CalibrationError(f"its {_said((name,))} is not one this version knows: {value!r}")


def _unordered(name: str) -> CalibrationError:
    return CalibrationError(f"its {_said((name,))} are repeated or out of order")


def _object(value: object, name: str) -> Mapping[str, object]:
    if not isinstance(value, Mapping):
        raise _ungiven(name, "named values")
    return cast("Mapping[str, object]", value)


def _list(document: Mapping[str, object], name: str) -> list[object]:
    value = document.get(name)
    if not isinstance(value, list):
        raise _ungiven(name, "a list")
    return cast("list[object]", value)


def _string(value: object, name: str) -> str:
    if not isinstance(value, str):
        raise _ungiven(name, "text")
    return value


def _one_of[Choice: StrEnum](
    choices: type[Choice], document: Mapping[str, object], name: str, said: str | None = None
) -> Choice:
    text = _string(document.get(name), said or name)
    if text not in choices:
        raise _unknown(said or name, text)
    return choices(text)


def _description(document: Mapping[str, object]) -> Sha256Digest:
    text = _text(document, "description_sha256")
    try:
        return Sha256Digest(text)
    except ValueError as error:
        raise _unknown("description_sha256", text) from error


def _units(document: Mapping[str, object]) -> tuple[UnitSerial, ...]:
    return tuple(UnitSerial(_string(unit, "units")) for unit in _list(document, "units"))


def _text(document: Mapping[str, object], name: str) -> str:
    return _string(document.get(name), name)


def _unit(value: object) -> UnitSerial | None:
    return UnitSerial(_string(value, "unit")) if value is not None else None


def _integer(document: Mapping[str, object], name: str) -> int:
    value = document.get(name)
    if type(value) is not int:
        raise _ungiven(name, "a whole number")
    return value


def _number(document: Mapping[str, object], name: str) -> float:
    value = document.get(name)
    if isinstance(value, bool) or not isinstance(value, int | float):
        raise _ungiven(name, "a number")
    return float(value)


def _optional_number(document: Mapping[str, object], name: str) -> float | None:
    return _number(document, name) if document.get(name) is not None else None


def _number_list(value: object, name: str) -> tuple[float, ...]:
    if not isinstance(value, list):
        raise _ungiven(name, "a list of numbers")
    items = cast("list[object]", value)
    if any(isinstance(item, bool) or not isinstance(item, int | float) for item in items):
        raise _ungiven(name, "a list of numbers")
    return tuple(float(cast("float", item)) for item in items)


def _numbers(document: Mapping[str, object], name: str) -> tuple[float, ...]:
    return _number_list(document.get(name), name)


def measurement_sources(calibration: Calibration) -> Sha256Digest | None:
    """Group the same input observations across devices, ignoring wrapper file IDs."""
    sources = sorted(
        {
            (item.kind.value, item.reference)
            for item in calibration.measurement.evidence
            if item.kind in (EvidenceKind.IMAGE, EvidenceKind.EPISODE)
        }
    )
    if not sources:
        return None
    return content_digest(
        {"sources": [{"kind": kind, "reference": value} for kind, value in sources]}
    )


def measured_values(calibration: Calibration) -> Sha256Digest:
    """Fingerprint the numerical model and reference frames, independent of serial and time."""
    if isinstance(calibration, DynamicsCalibration):
        calibration = replace(
            calibration, joints=tuple(replace(item, actuator=None) for item in calibration.joints)
        )
    values = calibration_to_dict(calibration)
    for name in ("unit", "units", "measurement"):
        values.pop(name, None)
    return content_digest(values)


def _optical_direction(
    camera: CameraUnitCalibration | CameraOptics, x: float, y: float
) -> tuple[float, float, float] | None:
    d = camera.distortion_coefficients
    if camera.distortion_model in ("equidistant", "kannala_brandt"):
        # Invert only the connected central branch. Fisheyes can see behind z=0.
        radius = math.hypot(x, y)
        if radius == 0:
            return 0.0, 0.0, 1.0
        hi = incidence_angle(d, radius)
        if hi is None:
            return None
        scale = math.sin(hi) / radius
        return x * scale, y * scale, math.cos(hi)
    u, v = x, y
    if d:
        k1, k2, p1, p2, k3, *rest = d
        k4, k5, k6 = rest or (0.0, 0.0, 0.0)
        for _ in range(64):
            t = u * u + v * v
            numerator = 1 + t * (k1 + t * (k2 + t * k3))
            denominator = 1 + t * (k4 + t * (k5 + t * k6))
            if min(numerator, denominator) <= 0 or not math.isfinite(numerator + denominator):
                return None
            radial = numerator / denominator
            dx = 2 * p1 * u * v + p2 * (t + 2 * u * u)
            dy = 2 * p2 * u * v + p1 * (t + 2 * v * v)
            if math.hypot(u * radial + dx - x, v * radial + dy - y) < 1e-10:
                break
            u, v = (x - dx) / radial, (y - dy) / radial
        else:
            return None
    length = math.hypot(u, v, 1)
    return u / length, v / length, 1 / length


def optical_rays(camera: CameraUnitCalibration | CameraOptics) -> tuple[float, ...]:
    """Clockwise unit rays in optical RDF from the top-left pixel center.

    Return no outline if any edge cannot be inverted. Never silently replace a
    measured lens with an ideal pinhole.
    """
    fx, skew, cx, _, fy, cy, *_ = camera.image_from_camera
    w, h = camera.width - 1, camera.height - 1
    corners = ((0, 0), (w, 0), (w, h), (0, h), (0, 0))
    result: list[float] = []
    for (u, v), (end_u, end_v) in itertools.pairwise(corners):
        for i in range(16):
            y = (v + (end_v - v) * i / 16 - cy) / fy
            x = (u + (end_u - u) * i / 16 - cx - skew * y) / fx
            direction = _optical_direction(camera, x, y)
            if direction is None or not all(math.isfinite(n) for n in direction):
                return ()
            result.extend(direction)
    return tuple(result)
