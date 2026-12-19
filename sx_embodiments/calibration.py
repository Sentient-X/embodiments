"""What was measured about one physical unit, kept apart from the design it was built to.

Four kinds cover every calibration the platform keeps:

- :class:`CameraUnitCalibration`: one camera unit's intrinsics at one image profile.
- :class:`RigidCalibration`: one rigid transform between two frames of a body, either
  absolute or a correction of the description's own edge (mount corrections, hand-eye,
  stereo pairs and depth-to-colour alignment are all this).
- :class:`JointUnitCalibration`: one actuator or encoder unit's zero, direction and range.
- :class:`DynamicsCalibration`: one built robot's identified mass properties and joint
  friction, replacing the description's estimated inertials for exactly that description.

Each carries a :class:`Measurement` (method, time, residual, evidence) and is identified by
the digest of its document. Calibration never moves an embodiment id: a robot instance
(:mod:`sx_embodiments.instance`) selects calibrations for the units placed in its body.
Sealed forms recorded before these kinds existed keep their bytes; their readers parse them
into these kinds, recording the sealed document as evidence.
"""

from __future__ import annotations

import itertools
import math
from collections.abc import Mapping
from dataclasses import dataclass
from datetime import UTC, datetime
from enum import StrEnum
from typing import TYPE_CHECKING, Final, Literal, NewType, cast

from sx_contracts import Sha256Digest
from sx_contracts.identity import JsonValue, content_digest

from .errors import EmbodimentError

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
    #: Held poses and an excitation trajectory, motor torque fitted by weighted least squares
    DYNAMICS_IDENTIFICATION = "dynamics_identification"
    #: Another model's gravity, accepted on the robot, fitted onto this description's links by
    #: least squares (``tools/import_reference_dynamics.py``)
    REFERENCE_MODEL_FIT = "reference_model_fit"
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


@dataclass(frozen=True, slots=True)
class Residual:
    value: float
    unit: ResidualUnit

    def __post_init__(self) -> None:
        if not math.isfinite(self.value) or self.value < 0.0:
            raise CalibrationError("a residual is a finite non-negative number")


@dataclass(frozen=True, slots=True)
class Evidence:
    kind: EvidenceKind
    reference: str

    def __post_init__(self) -> None:
        if not self.reference.strip() or self.reference != self.reference.strip():
            raise CalibrationError("evidence names what it references")


@dataclass(frozen=True, slots=True)
class Measurement:
    """How, when and how well one calibration was measured, and from what."""

    method: CalibrationMethod
    measured_at: datetime | None
    residual: Residual | None = None
    evidence: tuple[Evidence, ...] = ()

    def __post_init__(self) -> None:
        if self.measured_at is not None and self.measured_at.utcoffset() is None:
            raise CalibrationError("a measurement time carries its timezone")
        if len(set(self.evidence)) != len(self.evidence):
            raise CalibrationError("evidence is listed once")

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
        if set(document) != {"method", "measured_at", "residual", "evidence"}:
            raise CalibrationError("a measurement has exactly its four fields")
        measured_at = document.get("measured_at")
        residual = document.get("residual")
        evidence = document.get("evidence")
        if not isinstance(evidence, list):
            raise CalibrationError("measurement evidence is a list")
        residual_object = _object(residual, "residual") if residual is not None else None
        if residual_object is not None and set(residual_object) != {"value", "unit"}:
            raise CalibrationError("a residual has exactly a value and a unit")
        entries = [_object(item, "evidence") for item in cast("list[object]", evidence)]
        if any(set(entry) != {"kind", "reference"} for entry in entries):
            raise CalibrationError("evidence has exactly a kind and a reference")
        return cls(
            method=CalibrationMethod(_text(document, "method")),
            measured_at=(
                utc_time(_string(measured_at, "measured_at")) if measured_at is not None else None
            ),
            residual=(
                Residual(
                    _number(residual_object, "value"),
                    ResidualUnit(_text(residual_object, "unit")),
                )
                if residual_object is not None
                else None
            ),
            evidence=tuple(
                Evidence(
                    EvidenceKind(_text(entry, "kind")),
                    _text(entry, "reference"),
                )
                for entry in entries
            ),
        )


def utc_time(text: str) -> datetime:
    """Read an ISO-8601 UTC time written with ``Z``; every other spelling is refused."""
    if not text.endswith("Z") or "T" not in text:
        raise CalibrationError(f"measurement time {text!r} is not ISO-8601 UTC with Z")
    try:
        value = datetime.fromisoformat(text.removesuffix("Z") + "+00:00")
    except ValueError as error:
        raise CalibrationError(f"measurement time {text!r} is not ISO-8601") from error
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
            raise CalibrationError("camera image dimensions are integers")
        if self.width <= 0 or self.height <= 0:
            raise CalibrationError("camera image dimensions are positive")
        if len(self.image_from_camera) != 9 or not all(
            math.isfinite(value) for value in self.image_from_camera
        ):
            raise CalibrationError("camera intrinsics are a finite 3x3 matrix")
        fx, _skew, cx, row_1_x, fy, cy, row_2_x, row_2_y, row_2_z = self.image_from_camera
        if fx <= 0.0 or fy <= 0.0:
            raise CalibrationError("camera focal lengths are positive")
        if (
            any(abs(value) > 1e-9 for value in (row_1_x, row_2_x, row_2_y))
            or abs(row_2_z - 1.0) > 1e-9
        ):
            raise CalibrationError("camera intrinsics use canonical homogeneous rows")
        if not (0.0 <= cx < self.width and 0.0 <= cy < self.height):
            raise CalibrationError("the principal point lies inside the raster")
        expected = DISTORTION_COEFFICIENTS.get(self.distortion_model)
        if expected is None:
            raise CalibrationError(f"unknown distortion model {self.distortion_model!r}")
        if len(self.distortion_coefficients) != expected or not all(
            math.isfinite(value) for value in self.distortion_coefficients
        ):
            raise CalibrationError(
                f"{self.distortion_model} takes exactly {expected} finite coefficients"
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
                raise CalibrationError("a rigid calibration names both of its frames")
        if self.parent_frame == self.child_frame and self.reference is RigidReference.DESCRIPTION:
            raise CalibrationError("a correction corrects the transform between two frames")
        if self.parent_frame == self.child_frame and any(
            abs(a - b) > 1e-9
            for a, b in zip(self.parent_from_child, IDENTITY_TRANSFORM, strict=False)
        ):
            raise CalibrationError("a frame's absolute transform to itself is the identity")
        if (self.reference is RigidReference.DESCRIPTION) != (self.description_sha256 is not None):
            raise CalibrationError(
                "a correction names the description it corrects, and only a correction does"
            )
        if self.description_sha256 is not None:
            object.__setattr__(self, "description_sha256", Sha256Digest(self.description_sha256))
        for unit in self.units:
            _require_unit(unit)
        if len(set(self.units)) != len(self.units) or list(self.units) != sorted(self.units):
            raise CalibrationError("rigid calibration units are unique and sorted")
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
            raise CalibrationError("a joint zero is finite")
        if self.direction not in (1, -1):
            raise CalibrationError("a joint direction is 1 or -1")
        if self.range is not None:
            lower, upper = self.range
            if not (math.isfinite(lower) and math.isfinite(upper) and lower < upper):
                raise CalibrationError("a measured joint range is finite and increasing")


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
            raise CalibrationError("a link inertia names its link")
        if not is_physical_inertia(self.mass, self.first_moment, self.inertia):
            raise CalibrationError(
                f"{self.link}: no distribution of mass has these properties (a negative mass, "
                "or principal moments that break the triangle inequality)"
            )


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
    """What one joint's drive adds to rigid-body torque, in BAM's friction family (Rhoban's
    "Better Actuator Models", models M1 to M5; ``sx_embodiment_drivers::JointFriction`` holds
    the formula): reflected rotor inertia, viscous friction, and a friction budget of Coulomb,
    Stribeck and drive- and load-torque terms. Every term past ``armature`` is zero for M1.

    ``velocity_deadband`` (rad/s) is how feed-forward reads the reference speed, not a friction
    term: below it no friction is fed forward, so a reference that jitters about zero gets no
    push that flips with the noise. The document carries it only when it is not zero, so a
    calibration without one keeps its identity."""

    joint: str
    coulomb: float
    viscous: float
    armature: float
    stribeck: float = 0.0
    stribeck_velocity: float = 0.0
    stribeck_exponent: float = 0.0
    load_motor: float = 0.0
    load_external: float = 0.0
    load_motor_stribeck: float = 0.0
    load_external_stribeck: float = 0.0
    velocity_deadband: float = 0.0

    def __post_init__(self) -> None:
        if not self.joint.strip() or self.joint != self.joint.strip():
            raise CalibrationError("a joint friction names its joint")
        values = (self.coulomb, self.viscous, self.armature, *self.extra, self.velocity_deadband)
        if not all(math.isfinite(value) and value >= 0.0 for value in values):
            raise CalibrationError(f"{self.joint}: friction terms are finite and >= 0")
        stribeck_used = (
            self.stribeck > 0.0
            or self.load_motor_stribeck > 0.0
            or self.load_external_stribeck > 0.0
        )
        if stribeck_used and not (self.stribeck_velocity > 0.0 and self.stribeck_exponent >= 1.0):
            raise CalibrationError(
                f"{self.joint}: Stribeck terms need a positive velocity and an exponent >= 1"
            )

    @property
    def extra(self) -> tuple[float, ...]:
        """The terms past armature, in document order (:data:`FRICTION_TERMS`)."""
        return tuple(getattr(self, name) for name in FRICTION_TERMS[3:])


#: Every friction term a joint carries, in document order.
FRICTION_TERMS: Final = (
    "coulomb",
    "viscous",
    "armature",
    "stribeck",
    "stribeck_velocity",
    "stribeck_exponent",
    "load_motor",
    "load_external",
    "load_motor_stribeck",
    "load_external_stribeck",
)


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
            raise CalibrationError("the stiction velocity is a positive speed")
        names = [item.link for item in self.links]
        if names != sorted(set(names)):
            raise CalibrationError("dynamics links are unique and sorted")
        joints = [item.joint for item in self.joints]
        if joints != sorted(set(joints)):
            raise CalibrationError("dynamics joints are unique and sorted")
        if not self.links and not self.joints:
            raise CalibrationError("a dynamics calibration identifies something")
        for unit in self.units:
            _require_unit(unit)
        if len(set(self.units)) != len(self.units) or list(self.units) != sorted(self.units):
            raise CalibrationError("dynamics units are unique and sorted")
        measurement = self.measurement
        beside = [e for e in measurement.evidence if e.kind is EvidenceKind.CERTIFIED_BESIDE]
        if measurement.method is CalibrationMethod.REFERENCE_MODEL_FIT:
            residual = measurement.residual
            if residual is None or residual.unit is not ResidualUnit.NEWTON_METRE:
                raise CalibrationError("a reference model fit records its residual in N·m")
            if residual.value > REFERENCE_RESIDUAL_BOUND_NM:
                raise CalibrationError(
                    f"a reference model fit reproduces its reference only to {residual.value:.4g}"
                    f" N·m, over the {REFERENCE_RESIDUAL_BOUND_NM:g} N·m bound: settle the"
                    " drive's zeros against the reference's encoder offsets and import again"
                )
            if len(beside) > 1:
                raise CalibrationError("a reference model fit was certified beside one fit")
        elif beside:
            raise CalibrationError("only a reference model fit is certified beside another")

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


def certified_together(calibrations: Mapping[str, DynamicsCalibration]) -> None:
    """Refuse a robot's set of dynamics files (by name) in which a reference model fit would
    run in a model other than the one it was certified in: one certified beside a fit needs
    exactly one other file, the trimmed fit naming that same digest as its source; one
    certified on the description alone needs to be the only file. The station's
    ``identified_dynamics`` refuses the same sets."""

    for name, calibration in calibrations.items():
        if calibration.measurement.method is not CalibrationMethod.REFERENCE_MODEL_FIT:
            continue
        others = {key: value for key, value in calibrations.items() if key != name}
        beside = calibration.certified_beside
        if beside is None:
            if others:
                raise CalibrationError(
                    f"{name} was certified on the description alone, and the robot also"
                    f" carries {sorted(others)}"
                )
            continue
        companions = [
            key
            for key, value in others.items()
            if any(
                item.kind is EvidenceKind.SEALED_DOCUMENT and item.reference == beside
                for item in value.measurement.evidence
            )
        ]
        if companions != list(others) or len(companions) != 1:
            raise CalibrationError(
                f"{name} was certified beside the fit {beside[:12]} trimmed, and is assigned"
                f" with {sorted(others)}: assign it with exactly the trimmed file the"
                " importer wrote beside it"
            )


Calibration = CameraUnitCalibration | RigidCalibration | JointUnitCalibration | DynamicsCalibration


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
                "joints": [
                    {
                        "joint": item.joint,
                        **{name: getattr(item, name) for name in FRICTION_TERMS},
                        **(
                            {"velocity_deadband": item.velocity_deadband}
                            if item.velocity_deadband
                            else {}
                        ),
                    }
                    for item in calibration.joints
                ],
                "units": list(calibration.units),
            }
    return {
        "schema": CALIBRATION_SCHEMA,
        **body,
        "measurement": calibration.measurement.to_dict(),
    }


def calibration_id(calibration: Calibration) -> CalibrationId:
    return CalibrationId(content_digest(calibration_to_dict(calibration)))


def calibration_from_dict(document: Mapping[str, object]) -> Calibration:
    """Read one calibration document; an unknown schema or kind is refused."""
    if document.get("schema") != CALIBRATION_SCHEMA:
        raise CalibrationError(f"not a {CALIBRATION_SCHEMA} document")
    measurement = Measurement.from_dict(_object(document.get("measurement"), "measurement"))
    kind = document.get("kind")
    if kind == "camera_unit":
        expected = {"width", "height", "image_from_camera", "distortion_model"}
        expected |= {"distortion_coefficients", "unit"}
        _exact(document, expected)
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
        _exact(document, expected)
        description = document.get("description_sha256")
        units = document.get("units")
        if not isinstance(units, list):
            raise CalibrationError("rigid calibration units are a list")
        return RigidCalibration(
            parent_frame=_text(document, "parent_frame"),
            child_frame=_text(document, "child_frame"),
            parent_from_child=_numbers(document, "parent_from_child"),
            reference=RigidReference(_text(document, "reference")),
            description_sha256=(
                Sha256Digest(_string(description, "description_sha256"))
                if description is not None
                else None
            ),
            units=tuple(UnitSerial(_string(unit, "unit")) for unit in cast("list[object]", units)),
            measurement=measurement,
        )
    if kind == "joint_unit":
        _exact(document, {"unit", "zero_offset", "direction", "range"})
        direction = document.get("direction")
        if direction not in (1, -1) or type(direction) is not int:
            raise CalibrationError("a joint direction is 1 or -1")
        span = document.get("range")
        bounds = _number_list(span, "range") if span is not None else None
        if bounds is not None and len(bounds) != 2:
            raise CalibrationError("a joint range has two ends")
        return JointUnitCalibration(
            unit=_unit(document.get("unit")),
            zero_offset=_number(document, "zero_offset"),
            direction=cast("Literal[1, -1]", direction),
            range=(bounds[0], bounds[1]) if bounds is not None else None,
            measurement=measurement,
        )
    if kind == "dynamics":
        _exact(document, {"description_sha256", "stiction_velocity", "links", "joints", "units"})
        return _dynamics_from_dict(document, measurement)
    raise CalibrationError(f"unknown calibration kind {kind!r}")


def _dynamics_from_dict(
    document: Mapping[str, object], measurement: Measurement
) -> DynamicsCalibration:
    links = document.get("links")
    joints = document.get("joints")
    units = document.get("units")
    if not isinstance(links, list) or not isinstance(joints, list) or not isinstance(units, list):
        raise CalibrationError("dynamics links, joints and units are lists")
    parsed_links: list[LinkInertia] = []
    for item in cast("list[object]", links):
        entry = _object(item, "link inertia")
        if set(entry) != {"link", "mass", "first_moment", "inertia"}:
            raise CalibrationError("a link inertia has exactly link, mass, first_moment, inertia")
        moment = _numbers(entry, "first_moment")
        tensor = _numbers(entry, "inertia")
        if len(moment) != 3 or len(tensor) != 6:
            raise CalibrationError("a first moment has 3 numbers and an inertia tensor 6")
        parsed_links.append(
            LinkInertia(
                link=_text(entry, "link"),
                mass=_number(entry, "mass"),
                first_moment=(moment[0], moment[1], moment[2]),
                inertia=(tensor[0], tensor[1], tensor[2], tensor[3], tensor[4], tensor[5]),
            )
        )
    parsed_joints: list[JointFriction] = []
    for item in cast("list[object]", joints):
        entry = _object(item, "joint friction")
        if set(entry) - {"velocity_deadband"} != {"joint", *FRICTION_TERMS}:
            raise CalibrationError(
                f"a joint friction has exactly joint and {FRICTION_TERMS}, and may carry "
                "velocity_deadband"
            )
        terms = {name: _number(entry, name) for name in FRICTION_TERMS}
        deadband = _number(entry, "velocity_deadband") if "velocity_deadband" in entry else 0.0
        parsed_joints.append(
            JointFriction(_text(entry, "joint"), **terms, velocity_deadband=deadband)
        )
    return DynamicsCalibration(
        description_sha256=Sha256Digest(_text(document, "description_sha256")),
        stiction_velocity=_number(document, "stiction_velocity"),
        links=tuple(parsed_links),
        joints=tuple(parsed_joints),
        units=tuple(UnitSerial(_string(unit, "unit")) for unit in cast("list[object]", units)),
        measurement=measurement,
    )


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
        raise CalibrationError("a rigid transform is a finite 4x4 matrix")
    if any(abs(a - b) > 1e-6 for a, b in zip(matrix[12:], (0.0, 0.0, 0.0, 1.0), strict=True)):
        raise CalibrationError("a rigid transform's bottom row is 0 0 0 1")
    rows = (matrix[0:3], matrix[4:7], matrix[8:11])
    for i in range(3):
        for j in range(3):
            dot = sum(rows[i][k] * rows[j][k] for k in range(3))
            if abs(dot - (1.0 if i == j else 0.0)) > 1e-5:
                raise CalibrationError("a rigid transform's rotation is orthonormal")
    (a, b, c), (d, e, f), (g, h, i) = rows
    determinant = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)
    if abs(determinant - 1.0) > 1e-5:
        raise CalibrationError("a rigid transform's rotation keeps handedness")


def _require_unit(unit: UnitSerial | None) -> None:
    if unit is not None and (not unit.strip() or unit != unit.strip()):
        raise CalibrationError("a unit identity is a non-empty trimmed string")


def _exact(document: Mapping[str, object], fields: set[str]) -> None:
    extra = set(document) - fields - {"schema", "kind", "measurement"}
    missing = fields - set(document)
    if extra or missing:
        raise CalibrationError(
            f"calibration fields disagree: missing {sorted(missing)}, unexpected {sorted(extra)}"
        )


def _object(value: object, name: str) -> Mapping[str, object]:
    if not isinstance(value, Mapping):
        raise CalibrationError(f"{name} is an object")
    return cast("Mapping[str, object]", value)


def _string(value: object, name: str) -> str:
    if not isinstance(value, str):
        raise CalibrationError(f"{name} is a string")
    return value


def _text(document: Mapping[str, object], name: str) -> str:
    return _string(document.get(name), name)


def _unit(value: object) -> UnitSerial | None:
    return UnitSerial(_string(value, "unit")) if value is not None else None


def _integer(document: Mapping[str, object], name: str) -> int:
    value = document.get(name)
    if type(value) is not int:
        raise CalibrationError(f"{name} is an integer")
    return value


def _number(document: Mapping[str, object], name: str) -> float:
    value = document.get(name)
    if isinstance(value, bool) or not isinstance(value, int | float):
        raise CalibrationError(f"{name} is a number")
    return float(value)


def _number_list(value: object, name: str) -> tuple[float, ...]:
    if not isinstance(value, list):
        raise CalibrationError(f"{name} is a list of numbers")
    items = cast("list[object]", value)
    if any(isinstance(item, bool) or not isinstance(item, int | float) for item in items):
        raise CalibrationError(f"{name} is a list of numbers")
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
    values = calibration_to_dict(calibration)
    for field in ("unit", "units", "measurement"):
        values.pop(field, None)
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
        a, b, c, e = d

        def project(theta: float) -> float:
            t = theta * theta
            return theta * (1 + t * (a + t * (b + t * (c + t * e))))

        lo = previous = 0.0
        for i in range(1, 513):
            hi = math.pi * i / 512
            value = project(hi)
            if value <= previous:
                return None
            if value >= radius:
                break
            lo, previous = hi, value
        else:
            return None
        for _ in range(44):
            mid = (lo + hi) / 2
            if project(mid) < radius:
                lo = mid
            else:
                hi = mid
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
