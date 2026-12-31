"""A physical robot keeps its assigned UUID as its configuration changes.

The persisted sx.robot-instance/v1 bytes identify the exact configuration
used by the driver and old recordings. Their digest is never an asset label.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from collections.abc import Collection, Iterable, Mapping, Sequence
from dataclasses import dataclass, replace
from enum import StrEnum
from typing import Final, Literal, cast
from uuid import UUID, uuid4

from sx_contracts import Sha256Digest
from sx_contracts.identity import JsonValue, content_digest

from .buses import driven_axes
from .calibration import (
    UNCALIBRATED_ZERO,
    Calibration,
    CalibrationError,
    CalibrationId,
    CameraUnitCalibration,
    DynamicsCalibration,
    Evidence,
    EvidenceKind,
    JointUnitCalibration,
    Measurement,
    RigidCalibration,
    RigidReference,
    UnitSerial,
    calibration_from_dict,
    calibration_id,
    certified_together,
)
from .embodiment import Embodiment
from .identity import EmbodimentId
from .kinematics import Kinematics, KinematicsError, Transform, compose
from .layout import EncoderReadout
from .parts import CameraOptics, CameraSpec

INSTANCE_SCHEMA: Final = "sx.robot-instance/v1"
DRIVE_SCHEMA: Final = "sx.instance-drive/v1"


class InstanceError(CalibrationError):
    """A robot instance does not bind to its body or to the calibrations it selects."""


class SlotKind(StrEnum):
    COMPONENT = "component"  # the unit one non-camera component is: an arm, a gripper, a base
    ACTUATOR = "actuator"  # the unit driving one joint
    ENCODER = "encoder"  # a separate encoder reading one joint
    CAMERA = "camera"  # one declared camera


@dataclass(frozen=True, slots=True, order=True)
class Slot:
    """A place in a body one physical unit fills.

    ``name`` is a component instance, a state name (``instance/axis``) or a camera name.
    """

    kind: SlotKind
    name: str


def slots(embodiment: Embodiment) -> tuple[Slot, ...]:
    """Every slot of a body, derived from its state and cameras, in one sorted order."""
    found = [
        Slot(SlotKind.COMPONENT, component.instance)
        for component in embodiment.components
        if not isinstance(component.part, CameraSpec)
    ]
    for coordinate in embodiment.state.coordinates:
        name = f"{coordinate.instance}/{coordinate.axis.name}"
        if coordinate.axis.actuator is not None:
            found.append(Slot(SlotKind.ACTUATOR, name))
        if isinstance(coordinate.axis.observation, EncoderReadout):
            found.append(Slot(SlotKind.ENCODER, name))
    found.extend(Slot(SlotKind.CAMERA, camera.name) for camera in embodiment.cameras)
    return tuple(sorted(found))


@dataclass(frozen=True, slots=True)
class PlacedUnit:
    slot: Slot
    unit: UnitSerial


@dataclass(frozen=True, slots=True)
class RobotConfiguration:
    """Immutable driver input. Multiple physical robots can share these facts."""

    embodiment: EmbodimentId
    units: tuple[PlacedUnit, ...]
    calibrations: tuple[CalibrationId, ...]

    def __post_init__(self) -> None:
        if any(not e.slot.name.strip() or not e.unit.strip() for e in self.units):
            raise InstanceError("a placement requires a named slot and unit")
        placed = [entry.slot for entry in self.units]
        if placed != sorted(placed) or len(set(placed)) != len(placed):
            raise InstanceError("an instance fills each slot once, in slot order")
        serials = [entry.unit for entry in self.units]
        if len(set(serials)) != len(serials):
            raise InstanceError("one unit cannot fill two slots")
        if list(self.calibrations) != sorted(set(self.calibrations)):
            raise InstanceError("selected calibrations are unique and sorted")

    @classmethod
    def of(
        cls,
        embodiment: EmbodimentId,
        units: Mapping[Slot, UnitSerial],
        calibrations: Iterable[Calibration],
    ) -> RobotConfiguration:
        return cls(
            embodiment,
            tuple(PlacedUnit(slot, units[slot]) for slot in sorted(units)),
            tuple(sorted({calibration_id(item) for item in calibrations})),
        )

    def placements(self, kind: SlotKind) -> dict[str, str]:
        return {entry.slot.name: str(entry.unit) for entry in self.units if entry.slot.kind is kind}

    def unit_in(self, slot: Slot) -> UnitSerial | None:
        return next((entry.unit for entry in self.units if entry.slot == slot), None)

    def to_dict(self) -> dict[str, JsonValue]:
        return {
            "schema": INSTANCE_SCHEMA,
            "embodiment": str(self.embodiment),
            "units": [
                {"kind": entry.slot.kind.value, "slot": entry.slot.name, "unit": entry.unit}
                for entry in self.units
            ],
            "calibrations": list(self.calibrations),
        }

    @property
    def id(self) -> Sha256Digest:
        return content_digest(self.to_dict())

    @classmethod
    def from_dict(cls, document: Mapping[str, object]) -> RobotConfiguration:
        if set(document) != {"schema", "embodiment", "units", "calibrations"}:
            raise InstanceError("a robot instance has exactly its four fields")
        if document["schema"] != INSTANCE_SCHEMA:
            raise InstanceError(f"not a {INSTANCE_SCHEMA} document")
        units = document["units"]
        selected = document["calibrations"]
        if not isinstance(units, list) or not isinstance(selected, list):
            raise InstanceError("instance units and calibrations are lists")
        placed: list[PlacedUnit] = []
        for raw in cast("list[object]", units):
            if not isinstance(raw, Mapping):
                raise InstanceError("a placed unit is an object")
            entry = cast("Mapping[str, object]", raw)
            if set(entry) != {"kind", "slot", "unit"} or not all(
                isinstance(entry[key], str) for key in entry
            ):
                raise InstanceError("a placed unit names its slot kind, slot and unit")
            placed.append(
                PlacedUnit(
                    Slot(SlotKind(cast("str", entry["kind"])), cast("str", entry["slot"])),
                    UnitSerial(cast("str", entry["unit"])),
                )
            )
        if not all(isinstance(item, str) for item in cast("list[object]", selected)):
            raise InstanceError("selected calibrations are ids")
        return cls(
            EmbodimentId(cast("str", document["embodiment"])),
            tuple(placed),
            tuple(
                CalibrationId(Sha256Digest(cast("str", item)))
                for item in cast("list[object]", selected)
            ),
        )


PHYSICAL_FILE: Final = "physical-instance.json"
CONFIGURATION_FILE: Final = "robot-configuration.json"


@dataclass(frozen=True, slots=True)
class RobotInstance:
    """The physical asset. Fleet records the binding in each immutable directory."""

    id: UUID

    def __post_init__(self) -> None:
        if type(self.id) is not UUID or not self.id.int:
            raise InstanceError("a robot needs a non-nil UUID")

    @classmethod
    def commission(cls) -> RobotInstance:
        return cls(uuid4())

    @classmethod
    def named(cls, identity: object) -> RobotInstance:
        if not isinstance(identity, str):
            raise InstanceError("physical instance id must be a UUID")
        try:
            robot = cls(UUID(identity))
        except ValueError as error:
            raise InstanceError("invalid physical instance UUID") from error
        if str(robot.id) != identity:
            raise InstanceError("use a canonical lowercase UUID for a physical instance")
        return robot

    def binding(self, configuration: RobotConfiguration) -> dict[str, JsonValue]:
        return {
            "schema": "sx.physical-instance/v1",
            "physical_instance_id": str(self.id),
            "instance": str(configuration.id),
            "embodiment": str(configuration.embodiment),
        }

    @classmethod
    def from_binding(
        cls, document: Mapping[str, object], configuration: RobotConfiguration
    ) -> RobotInstance:
        robot = cls.named(document.get("physical_instance_id"))
        if document != robot.binding(configuration):
            raise InstanceError("physical binding differs from the recorded configuration")
        return robot


@dataclass(frozen=True, slots=True)
class ResolvedCamera:
    """One camera as the instance has it: measured optics, or the body's nominal ones."""

    name: str
    unit: UnitSerial | None
    measured: CalibrationId | None
    calibration: CameraUnitCalibration | None
    nominal: CameraOptics


@dataclass(frozen=True, slots=True)
class ResolvedJoint:
    """One actuator or encoder slot: its unit's zero and direction, nominal when unmeasured."""

    slot: Slot
    unit: UnitSerial | None
    measured: CalibrationId | None
    zero_offset: float
    direction: Literal[1, -1]
    range: tuple[float, float] | None


@dataclass(frozen=True, slots=True)
class ResolvedFrame:
    measured: CalibrationId
    calibration: RigidCalibration


@dataclass(frozen=True, slots=True)
class ResolvedDynamics:
    measured: CalibrationId
    calibration: DynamicsCalibration


@dataclass(frozen=True, slots=True)
class ResolvedInstance:
    instance: RobotConfiguration
    cameras: tuple[ResolvedCamera, ...]
    joints: tuple[ResolvedJoint, ...]
    frames: tuple[ResolvedFrame, ...]
    #: The identified dynamics, or ``None`` where the description's inertials stand.
    dynamics: ResolvedDynamics | None = None

    def joint(self, slot: Slot) -> ResolvedJoint:
        found = next((joint for joint in self.joints if joint.slot == slot), None)
        if found is None:
            raise InstanceError(f"the body has no {slot.kind} slot {slot.name!r}")
        return found

    def camera(self, name: str) -> ResolvedCamera:
        found = next((camera for camera in self.cameras if camera.name == name), None)
        if found is None:
            raise InstanceError(f"the body declares no camera {name!r}")
        return found

    def kinematics(self, embodiment: Embodiment) -> Kinematics:
        """The built robot's joint tree: the body's description with every measured rigid
        edge standing where it was measured, so a pose asked of it (a camera in the base, a
        tool point in a camera) is this unit's, and an unmeasured edge is the design's.

        A correction is applied to the description's own transform, as it was solved. An
        edge with a moving joint between its links is not one rigid transform and is refused.
        Edges are placed from the root outwards, and measurements that cannot all hold in one
        tree (two that place the same joint differently) are refused.
        """
        if self.instance.embodiment != embodiment.id:
            raise InstanceError("the instance is of a different embodiment")
        design = Kinematics.of(embodiment.urdf_bytes)
        root = design.root
        edges: list[tuple[int, str, str, Transform]] = []
        for frame in self.frames:
            edge = frame.calibration
            if edge.parent_frame == edge.child_frame:
                continue  # a link in itself places nothing
            try:
                measured = (
                    edge.parent_from_child
                    if edge.reference is RigidReference.ABSOLUTE
                    else compose(
                        design.pose(edge.parent_frame, edge.child_frame), edge.parent_from_child
                    )
                )
                depth = max(
                    len(design.path(root, edge.parent_frame)[1]),
                    len(design.path(root, edge.child_frame)[1]),
                )
            except KinematicsError as error:
                raise InstanceError(
                    f"{edge.parent_frame} -> {edge.child_frame} places no rigid edge: {error}"
                ) from error
            edges.append((depth, edge.parent_frame, edge.child_frame, measured))
        built = design
        for _, parent, child, measured in sorted(edges, key=lambda placed: placed[:3]):
            try:
                built = built.placed(parent, child, measured)
            except KinematicsError as error:
                raise InstanceError(f"{parent} -> {child} places no rigid edge: {error}") from error
        for _, parent, child, measured in edges:
            stands = built.pose(parent, child)
            if any(abs(a - b) > 1e-9 for a, b in zip(stands, measured, strict=True)):
                raise InstanceError(
                    f"{parent} -> {child} cannot stand where it was measured beside the "
                    "instance's other rigid calibrations"
                )
        return built


def nominal_instance(embodiment: Embodiment) -> RobotConfiguration:
    """The body with no unit recorded and nothing measured: the design as built."""
    return RobotConfiguration(embodiment.id, (), ())


def resolve(
    embodiment: Embodiment,
    instance: RobotConfiguration,
    calibrations: Iterable[Calibration],
) -> ResolvedInstance:
    """Bind an instance to its body and to exactly the calibrations it selects."""
    if instance.embodiment != embodiment.id:
        raise InstanceError("the instance is of a different embodiment")
    body_slots = set(slots(embodiment))
    for entry in instance.units:
        if entry.slot not in body_slots:
            raise InstanceError(
                f"the body has no {entry.slot.kind} slot {entry.slot.name!r} for {entry.unit}"
            )
    supplied = {calibration_id(item): item for item in calibrations}
    if set(supplied) != set(instance.calibrations):
        raise InstanceError("the calibrations supplied are not the ones the instance selects")
    slot_of = {entry.unit: entry.slot for entry in instance.units}

    by_slot: dict[Slot, tuple[CalibrationId, CameraUnitCalibration | JointUnitCalibration]] = {}
    frames: list[ResolvedFrame] = []
    dynamics: ResolvedDynamics | None = None
    for identity, calibration in sorted(supplied.items()):
        match calibration:
            case CameraUnitCalibration() | JointUnitCalibration():
                if calibration.unit is None:
                    raise InstanceError("an instance selects only calibrations of named units")
                slot = slot_of.get(calibration.unit)
                if slot is None:
                    raise InstanceError(f"unit {calibration.unit} is not placed in this instance")
                wanted = (
                    (SlotKind.CAMERA,)
                    if isinstance(calibration, CameraUnitCalibration)
                    else (SlotKind.ACTUATOR, SlotKind.ENCODER)
                )
                if slot.kind not in wanted:
                    raise InstanceError(
                        f"unit {calibration.unit} fills a {slot.kind} slot, "
                        "which this calibration cannot describe"
                    )
                if slot in by_slot:
                    raise InstanceError(f"two calibrations select slot {slot.name!r}")
                by_slot[slot] = (identity, calibration)
            case RigidCalibration():
                for unit in calibration.units:
                    if unit not in slot_of:
                        raise InstanceError(f"unit {unit} is not placed in this instance")
                frames.append(ResolvedFrame(identity, calibration))
            case DynamicsCalibration():
                if dynamics is not None:
                    raise InstanceError("an instance selects one dynamics calibration")
                require_dynamics(embodiment, calibration, slot_of)
                dynamics = ResolvedDynamics(identity, calibration)
    if frames:
        require_frames(
            embodiment, tuple(frame.calibration for frame in frames), embodiment.urdf_bytes
        )

    cameras: list[ResolvedCamera] = []
    for camera in embodiment.cameras:
        slot = Slot(SlotKind.CAMERA, camera.name)
        chosen = by_slot.get(slot)
        measured = cast("CameraUnitCalibration | None", chosen[1] if chosen else None)
        nominal = camera.camera.optics
        if measured is not None and (measured.width, measured.height) != (
            nominal.width,
            nominal.height,
        ):
            raise InstanceError(
                f"{camera.name}: measured {measured.width}x{measured.height}, "
                f"the body declares {nominal.width}x{nominal.height}"
            )
        cameras.append(
            ResolvedCamera(
                camera.name,
                instance.unit_in(slot),
                chosen[0] if chosen else None,
                measured,
                nominal,
            )
        )
    joints: list[ResolvedJoint] = []
    for slot in sorted(body_slots):
        if slot.kind not in (SlotKind.ACTUATOR, SlotKind.ENCODER):
            continue
        chosen = by_slot.get(slot)
        if chosen is None:
            joints.append(
                ResolvedJoint(slot, instance.unit_in(slot), None, UNCALIBRATED_ZERO, 1, None)
            )
            continue
        joint = cast("JointUnitCalibration", chosen[1])
        joints.append(
            ResolvedJoint(
                slot,
                joint.unit,
                chosen[0],
                joint.zero_offset,
                joint.direction,
                joint.range,
            )
        )
    return ResolvedInstance(instance, tuple(cameras), tuple(joints), tuple(frames), dynamics)


@dataclass(frozen=True, slots=True)
class MemberInstance:
    """One member of a composed body as built: its own configuration and the calibrations
    that configuration selects, exactly as the member resolves alone."""

    configuration: RobotConfiguration
    calibrations: tuple[Calibration, ...] = ()


def _carried(calibration: Calibration, member: CalibrationId) -> Measurement:
    """The member calibration's measurement, naming the document it was carried from."""
    measurement = calibration.measurement
    source = Evidence(EvidenceKind.SEALED_DOCUMENT, str(member))
    if source in measurement.evidence:
        return measurement
    return replace(measurement, evidence=(*measurement.evidence, source))


def compose_instances(
    embodiment: Embodiment,
    members: Mapping[str, MemberInstance],
    *,
    units: Mapping[Slot, UnitSerial] | None = None,
    calibrations: Iterable[Calibration] = (),
) -> tuple[RobotConfiguration, tuple[Calibration, ...]]:
    """A composed body's configuration from its members' own: what :func:`resolve` takes.

    Each member's placed units fill the same slots under the member's name, and its
    calibrations follow it. A camera's or a joint's unit calibration is the same document,
    since it measures the unit. A rigid or dynamics calibration names links and a
    description, so it is carried onto the composed description (the member's links under
    its name; a correction corrects the same transform there) as a new document whose
    evidence names the member's. ``units`` and ``calibrations`` are what was placed and
    measured on the composition itself: a member module's camera unit and its intrinsics, a
    measured mount of one member in another or in the root.

    A member left out is as designed, unmeasured. Nothing here is re-measured: a member that
    does not resolve alone is refused, and so is a second member with identified dynamics,
    since an instance selects one.
    """
    recipe = embodiment.composition
    if recipe is None:
        raise InstanceError("only a composed body takes its members' instances")
    placed: dict[Slot, UnitSerial] = dict(units or {})
    carried: list[Calibration] = list(calibrations)
    for namespace, built in members.items():
        member = recipe.member(namespace)
        if not isinstance(member, Embodiment):
            raise InstanceError(
                f"{namespace!r} is a module: place its units on the composed body's own slots"
            )
        resolve(member, built.configuration, built.calibrations)
        for entry in built.configuration.units:
            slot = Slot(entry.slot.kind, recipe.instance(namespace, entry.slot.name))
            if slot in placed:
                raise InstanceError(f"slot {slot.name!r} is filled twice")
            placed[slot] = entry.unit
        for calibration in built.calibrations:
            match calibration:
                case CameraUnitCalibration() | JointUnitCalibration():
                    carried.append(calibration)
                case RigidCalibration():
                    carried.append(
                        replace(
                            calibration,
                            parent_frame=recipe.frame(namespace, calibration.parent_frame),
                            child_frame=recipe.frame(namespace, calibration.child_frame),
                            description_sha256=(
                                None
                                if calibration.reference is RigidReference.ABSOLUTE
                                else embodiment.urdf.sha256
                            ),
                            measurement=_carried(calibration, calibration_id(calibration)),
                        )
                    )
                case DynamicsCalibration():
                    carried.append(
                        replace(
                            calibration,
                            description_sha256=embodiment.urdf.sha256,
                            links=tuple(
                                replace(item, link=recipe.frame(namespace, item.link))
                                for item in calibration.links
                            ),
                            joints=tuple(
                                replace(item, joint=recipe.frame(namespace, item.joint))
                                for item in calibration.joints
                            ),
                            measurement=_carried(calibration, calibration_id(calibration)),
                        )
                    )
    return RobotConfiguration.of(embodiment.id, placed, carried), tuple(carried)


def drive_document(embodiment: Embodiment, resolved: ResolvedInstance) -> dict[str, JsonValue]:
    """What a driver applies to one built robot: each driven joint's zero and direction.

    Rendered from :func:`resolve`, in native state order, so a driver never binds an instance
    to its body itself: ``sx_embodiment_drivers::InstanceDrive`` reads this, refuses one of
    another body, and applies each joint through ``BoundAxis::calibrated``. An unmeasured joint
    carries the nominal zero and direction and no calibration id.
    """
    if resolved.instance.embodiment != embodiment.id:
        raise InstanceError("the instance is of a different embodiment")
    joints: list[JsonValue] = []
    # Named as the description names them, as the rendered bindings do: unique across a body
    # that repeats a part (``sx_embodiments.buses``).
    names = embodiment.joint_names
    for coordinate, name in zip(embodiment.state.coordinates, names, strict=True):
        if coordinate.axis.actuator is None:
            continue
        joint = resolved.joint(
            Slot(SlotKind.ACTUATOR, f"{coordinate.instance}/{coordinate.axis.name}")
        )
        joints.append(
            {
                "joint": name,
                "zero": joint.zero_offset,
                "direction": joint.direction,
                "calibration": None if joint.measured is None else str(joint.measured),
            }
        )
    return {
        "schema": DRIVE_SCHEMA,
        "embodiment": str(embodiment.id),
        "instance": str(resolved.instance.id),
        "joints": joints,
    }


def require_dynamics(
    embodiment: Embodiment,
    calibration: DynamicsCalibration,
    placed: Collection[UnitSerial],
) -> None:
    """The calibration was identified against this body's description, names only its links
    and moving joints, and fitted only units placed in this instance."""
    if calibration.description_sha256 != embodiment.urdf.sha256:
        raise InstanceError("the dynamics calibration was identified against another description")
    links = description_links(embodiment.urdf_bytes)
    absent = [item.link for item in calibration.links if item.link not in links]
    if absent:
        raise InstanceError(f"the dynamics calibration names absent links {absent}")
    root = ET.fromstring(embodiment.urdf_bytes)  # nosec B314 - registry-owned description
    moving = {
        name
        for joint in root.iter("joint")
        if (name := joint.get("name")) is not None
        and joint.get("type") in ("revolute", "continuous", "prismatic")
    }
    unknown = [item.joint for item in calibration.joints if item.joint not in moving]
    if unknown:
        raise InstanceError(f"the dynamics calibration names joints that do not move: {unknown}")
    for unit in calibration.units:
        if unit not in placed:
            raise InstanceError(f"unit {unit} is not placed in this instance")


def description_links(urdf: bytes) -> frozenset[str]:
    """Every link of a description."""
    root = ET.fromstring(urdf)
    return frozenset(name for link in root.iter("link") if (name := link.get("name")) is not None)


def require_frames(
    embodiment: Embodiment, frames: tuple[RigidCalibration, ...], urdf: bytes
) -> None:
    """Every frame is a link of the body's description ``urdf``, and every correction
    corrects exactly that description."""
    links = description_links(urdf)
    pairs: set[tuple[str, str]] = set()
    for frame in frames:
        for name in (frame.parent_frame, frame.child_frame):
            if name not in links:
                raise InstanceError(f"{name!r} is not a link of the body's description")
        if (
            frame.reference is RigidReference.DESCRIPTION
            and frame.description_sha256 != embodiment.urdf.sha256
        ):
            raise InstanceError(
                f"{frame.parent_frame} -> {frame.child_frame} corrects a different description"
            )
        pair = (frame.parent_frame, frame.child_frame)
        if pair in pairs:
            raise InstanceError(f"two calibrations measure {pair[0]} -> {pair[1]}")
        pairs.add(pair)


def tip_side(calibration: RigidCalibration) -> str:
    """A Yubi TCP measurement corrects the fixed base-to-tip edge on one hand."""
    for side in ("left", "right"):
        if (
            (calibration.parent_frame, calibration.child_frame)
            == (f"{side}_base_link", f"{side}_gripper_tip")
            and calibration.reference is RigidReference.DESCRIPTION
            and len(calibration.units) == 1
        ):
            return side
    raise InstanceError("expected a single-unit base-to-tip description correction")


def require_tip(
    embodiment: Embodiment, side: str, unit: str, calibration: RigidCalibration
) -> None:
    if tip_side(calibration) != side or calibration.units != (unit,):
        raise InstanceError("tip correction names a different hand or encoder")
    require_frames(embodiment, (calibration,), embodiment.urdf_bytes)
    if Slot(SlotKind.ENCODER, f"{side}_jaw/left_finger") not in slots(embodiment):
        raise InstanceError("the body has no matching jaw encoder")


def joint_calibration_unit(
    embodiment: Embodiment, joint: str, ports: Mapping[str, str]
) -> UnitSerial:
    """The commissioned motor endpoint, not a measured manufacturer serial.

    A changed bridge, CAN channel or motor address is another endpoint. A replacement
    at the same endpoint must explicitly replace its calibration.
    """
    axis = next((axis for axis in driven_axes(embodiment) if axis.joint == joint), None)
    if axis is None:
        raise InstanceError(f"joint calibration names no driven joint {joint!r}")
    serial = ports.get(str(axis.port))
    if not serial:
        raise InstanceError(f"joint calibration {joint!r} has no commissioned port {axis.port!r}")
    return UnitSerial(f"{serial}/motor/{axis.binding.bus_id}")


def replaced_drives(
    body: Embodiment, previous: Mapping[str, str], installed: Mapping[str, str]
) -> tuple[frozenset[str], frozenset[str]]:
    """Endpoints that changed owners, even when their bus addresses did not change."""
    changed = {
        name for name in set(previous) | set(installed) if previous.get(name) != installed.get(name)
    }
    affected = [axis for axis in driven_axes(body) if axis.coordinate.instance in changed]
    return frozenset(a.joint for a in affected), frozenset(str(a.port) for a in affected)


def installed_configuration(
    embodiment: Embodiment,
    camera_units: Mapping[str, str],
    calibrations: Sequence[CameraUnitCalibration | RigidCalibration] = (),
    *,
    components: Mapping[str, str],
    joint_calibrations: Mapping[str, JointUnitCalibration] | None = None,
) -> RobotConfiguration:
    """Place measured camera units and actuator endpoints into their native slots."""

    cameras = {camera.name for camera in embodiment.cameras}
    unknown = sorted(set(camera_units) - cameras)
    if unknown:
        raise InstanceError(f"camera units name cameras the body does not declare: {unknown}")
    units = {Slot(SlotKind.CAMERA, name): UnitSerial(unit) for name, unit in camera_units.items()}
    units.update(
        {Slot(SlotKind.COMPONENT, name): UnitSerial(unit) for name, unit in components.items()}
    )
    joints = joint_calibrations or {}
    for axis in driven_axes(embodiment):
        calibration = joints.get(axis.joint)
        if calibration is None:
            continue
        if calibration.unit is None:
            raise InstanceError(f"joint calibration {axis.joint!r} names no unit")
        slot = Slot(SlotKind.ACTUATOR, f"{axis.coordinate.instance}/{axis.coordinate.axis.name}")
        units[slot] = calibration.unit
    return RobotConfiguration.of(
        embodiment.id,
        units,
        (*calibrations, *joints.values()),
    )


def check_dynamics_set(
    embodiment: Embodiment,
    documents: Mapping[str, Mapping[str, JsonValue]],
    ports: Mapping[str, str],
    *,
    commissioned: bool,
) -> None:
    """Independent arm fits may coexist only on disjoint links and joints.

    Named hardware additionally requires the exact description and measured buses.
    """
    seen: dict[str, str] = {}
    fits: dict[str, DynamicsCalibration] = {}
    for name, document in sorted(documents.items()):
        if document.get("schema") != "sx.calibration/v1" or document.get("kind") != "dynamics":
            raise InstanceError(f"dynamics {name!r} is not an sx.calibration/v1 dynamics document")
        value = calibration_from_dict(document)
        if not isinstance(value, DynamicsCalibration):
            raise InstanceError(f"dynamics {name!r} is not a dynamics calibration")
        strangers = sorted(set(value.units) - set(ports.values()))
        if strangers:
            raise InstanceError(
                f"dynamics {name!r} was fitted on buses this robot does not have: {strangers}"
            )
        for part in [item.link for item in value.links] + [item.joint for item in value.joints]:
            if part in seen:
                raise InstanceError(f"{part} is identified by both {seen[part]!r} and {name!r}")
            seen[part] = name
        fits[name] = value
    certified_together(fits)
    if commissioned:
        for name, fit in fits.items():
            if not fit.units:
                raise InstanceError(f"dynamics {name!r} needs measured bus identity")
            require_dynamics(embodiment, fit, tuple(UnitSerial(value) for value in ports.values()))


def tip_correction(
    embodiment: Embodiment, side: str, hand_point_m: tuple[float, float, float]
) -> tuple[float, ...]:
    """Express a pivot point measured in the hand root as a description correction.

    Pivot measurements identify translation only. Keep the designed orientation.
    This geometric conversion makes no claim about which unit was measured.
    """
    from .calibration import matrix_from_pose
    from .kinematics import Kinematics, compose, invert

    if side not in ("left", "right"):
        raise InstanceError("choose the left or right hand")
    chain = Kinematics.of(embodiment.urdf_bytes)
    root, tip = f"{side}_hand_root", f"{side}_gripper_tip"
    if not chain.is_rigid(root, tip):
        raise InstanceError("a pivot measurement requires a rigid hand-to-tip path")
    nominal = chain.pose(root, tip)
    point = compose(invert(nominal), matrix_from_pose(hand_point_m, (0.0, 0.0, 0.0, 1.0)))
    return matrix_from_pose((point[3], point[7], point[11]), (0.0, 0.0, 0.0, 1.0))


def _hand_link(embodiment: Embodiment, side: str, name: str) -> str:
    if (
        side not in ("left", "right")
        or Slot(SlotKind.ENCODER, f"{side}_jaw/left_finger") not in slots(embodiment)
        or name not in description_links(embodiment.urdf_bytes)
    ):
        raise InstanceError(f"no {side} hand frame {name!r} on this body")
    return name


def controller_mount_frames(side: str) -> tuple[str, str]:
    """The sealed YUBI mount convention, including on pre-registry recordings."""
    if side not in ("left", "right"):
        raise InstanceError("choose the left or right controller")
    return f"quest_{side}_controller", f"{side}_hand_root"


def wrist_mount_frames(side: str) -> tuple[str, str]:
    """The historical frame names for a hand in the recording's own URDF."""
    from .known.yubi import POD_CAMERAS

    _, root = controller_mount_frames(side)
    for camera in POD_CAMERAS:
        if camera.name == f"{side}_wrist":
            return root, camera.frame
    raise InstanceError(f"no recorded wrist for side {side!r}")


def wrist_frame(embodiment: Embodiment, side: str) -> str:
    """Resolve a recorded wrist from the pod's stream bindings against this description."""
    if side not in ("left", "right"):
        raise InstanceError(f"no recorded wrist for side {side!r}")
    return _hand_link(embodiment, side, wrist_mount_frames(side)[1])


def tool_frame(embodiment: Embodiment, side: str) -> str:
    """The design tip. Its presence says nothing about a measured TCP."""
    return _hand_link(embodiment, side, f"{side}_gripper_tip")
