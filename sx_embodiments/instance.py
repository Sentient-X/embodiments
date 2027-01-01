"""A physical robot keeps its assigned UUID as its configuration changes.

The persisted sx.robot-instance/v1 bytes identify the exact configuration
used by the driver and old recordings. Their digest is never an asset label.
"""

from __future__ import annotations

import math
import re
import xml.etree.ElementTree as ET
from collections.abc import Callable, Collection, Iterable, Mapping, Sequence
from dataclasses import dataclass, field, replace
from enum import StrEnum
from functools import partial
from typing import TYPE_CHECKING, Final, Literal, cast
from uuid import UUID, uuid4

from sx_contracts import ComponentId, ProvenancedAsset, Sha256Digest, decode
from sx_contracts.assets import AssetRole
from sx_contracts.identity import JsonValue, content_digest

from .actuators import ActuatorFacts, actuator_facts
from .assembly import Assembly, Member, Pose
from .assets import description_asset_uri, generated_description
from .buses import driven_axes
from .calibration import (
    UNCALIBRATED_ZERO,
    ActuatorUnitCalibration,
    Calibration,
    CalibrationError,
    CalibrationId,
    CameraUnitCalibration,
    DynamicsCalibration,
    Evidence,
    EvidenceKind,
    JointUnitCalibration,
    Measurement,
    OtherCalibration,
    RigidCalibration,
    RigidReference,
    UnitSerial,
    calibration_from_dict,
    calibration_id,
    uncertified_together,
)
from .compose import ComponentRole
from .composition import (
    FRAME_SEPARATOR,
    INSTANCE_SEPARATOR,
    MODULE_SEAT,
    Composition,
    compose_build,
)
from .embodiment import Embodiment
from .errors import EmbodimentError
from .friction import BAM, BamFriction
from .identity import EmbodimentId, EmbodimentKind
from .kinematics import (
    ONE_DOF,
    Kinematics,
    KinematicsError,
    Transform,
    compose,
    link_inertials,
)
from .layout import EncoderReadout
from .mechanical import Build, Module, Placed, carrier
from .parts import CameraOptics, CameraSpec

if TYPE_CHECKING:
    from .relationships import RobotRelationships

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


_ADDED_NAME: Final = re.compile(r"[a-z][a-z0-9_]*")


@dataclass(frozen=True, slots=True)
class AddedCamera:
    """A camera one robot carries beside the ones its body declares: any camera ``module``, its
    root standing at ``pose`` on ``parent_link``, a link of the body's own description.

    It is named as a composition names a member: the module's links are under ``name/`` and its
    cameras under ``name.`` (a D405 added as ``cell`` streams ``cell.color``). ``pose`` is where
    the camera was put; where its lens stands once measured is a :class:`RigidCalibration`.
    """

    name: str
    module: Module
    parent_link: str
    pose: Pose = field(default_factory=Pose)

    def __post_init__(self) -> None:
        if _ADDED_NAME.fullmatch(self.name) is None:
            raise InstanceError(f"{self.name!r} names no camera ({_ADDED_NAME.pattern})")
        if not self.parent_link.strip():
            raise InstanceError(f"added camera {self.name!r} names the link it stands on")

    def to_dict(self) -> dict[str, JsonValue]:
        return {
            "name": self.name,
            "module": str(self.module.module_id),
            "parent_link": self.parent_link,
            # One pose has one spelling: 0, 0.0 and -0.0 are one number.
            "xyz": [float(value) + 0.0 for value in self.pose.xyz],
            "rpy": [float(value) + 0.0 for value in self.pose.rpy],
        }

    @classmethod
    def from_dict(
        cls, document: Mapping[str, object], modules: Callable[[str], Module]
    ) -> AddedCamera:
        entry = decode.exactly(
            document,
            {"name", "module", "parent_link", "xyz", "rpy"},
            where="added camera",
        )
        xyz, rpy = decode.numbers(entry, "xyz"), decode.numbers(entry, "rpy")
        if len(xyz) != 3 or len(rpy) != 3:
            raise InstanceError("an added camera's position and turn are not three numbers each")
        return cls(
            decode.text(entry, "name"),
            modules(decode.text(entry, "module")),
            decode.text(entry, "parent_link"),
            Pose((xyz[0], xyz[1], xyz[2]), (rpy[0], rpy[1], rpy[2])),
        )


def registered_module(module_id: str) -> Module:
    """The registry's module of this id (:func:`sx_embodiments.known.modules`)."""
    from .known import modules

    found = next((module for module in modules() if module.module_id == module_id), None)
    if found is None:
        raise InstanceError(f"an added camera is of an unknown model: {module_id}")
    return found


@dataclass(frozen=True, slots=True)
class RobotConfiguration:
    """Immutable driver input. Multiple physical robots can share these facts.

    ``embodiment`` is the registered body whatever ``cameras`` were added to this robot:
    :meth:`fitted` is that body with them on it.
    """

    embodiment: EmbodimentId
    units: tuple[PlacedUnit, ...]
    calibrations: tuple[CalibrationId, ...]
    cameras: tuple[AddedCamera, ...] = ()

    def __post_init__(self) -> None:
        if any(not e.slot.name.strip() or not e.unit.strip() for e in self.units):
            raise InstanceError("a part has no place or no serial number")
        placed = [entry.slot for entry in self.units]
        if placed != sorted(placed) or len(set(placed)) != len(placed):
            raise InstanceError("two parts are in one place, or the places are out of order")
        serials = [entry.unit for entry in self.units]
        if len(set(serials)) != len(serials):
            raise InstanceError("one part is in two places")
        if list(self.calibrations) != sorted(set(self.calibrations)):
            raise InstanceError("its calibrations are repeated or out of order")
        names = [camera.name for camera in self.cameras]
        if names != sorted(set(names)):
            raise InstanceError("its added cameras are repeated or out of order")

    @classmethod
    def of(
        cls,
        embodiment: EmbodimentId,
        units: Mapping[Slot, UnitSerial],
        calibrations: Iterable[Calibration],
        cameras: Iterable[AddedCamera] = (),
    ) -> RobotConfiguration:
        return cls(
            embodiment,
            tuple(PlacedUnit(slot, units[slot]) for slot in sorted(units)),
            tuple(sorted({calibration_id(item) for item in calibrations})),
            tuple(sorted(cameras, key=lambda camera: camera.name)),
        )

    def fitted(self, embodiment: Embodiment) -> Embodiment:
        """``embodiment`` with this robot's added cameras on it, ``embodiment`` itself when it
        has none. A view, like :meth:`ResolvedInstance.body`: every document of the robot
        names ``embodiment``."""
        if self.embodiment != embodiment.id:
            raise InstanceError("the instance is of a different embodiment")
        return _with_cameras(embodiment, self.cameras) if self.cameras else embodiment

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
            # Absent for a robot as designed: its id is what its body, units and
            # calibrations make it.
            **({"cameras": [camera.to_dict() for camera in self.cameras]} if self.cameras else {}),
        }

    @property
    def id(self) -> Sha256Digest:
        return content_digest(self.to_dict())

    @classmethod
    def from_dict(
        cls,
        document: Mapping[str, object],
        modules: Callable[[str], Module] = registered_module,
    ) -> RobotConfiguration:
        """Read a configuration; ``modules`` answers each added camera's module by its id."""
        if set(document) - {"cameras"} != {"schema", "embodiment", "units", "calibrations"}:
            raise InstanceError("the record lacks an entry or has one this version does not read")
        if document["schema"] != INSTANCE_SCHEMA:
            raise InstanceError("it is not a robot configuration this version can read")
        added: tuple[AddedCamera, ...] = ()
        if "cameras" in document:
            try:
                entry = decode.document(document, where="robot configuration")
                added = tuple(
                    AddedCamera.from_dict(item, modules)
                    for item in decode.documents(entry, "cameras")
                )
            except decode.DecodeError as error:
                raise InstanceError("an added camera's details are incomplete") from error
            if not added:
                raise InstanceError("it lists added cameras and names none")
        try:
            embodiment = EmbodimentId(cast("str", document["embodiment"]))
        except (TypeError, ValueError) as error:
            raise InstanceError("it does not name the robot's design") from error
        units = document["units"]
        selected = document["calibrations"]
        if not isinstance(units, list) or not isinstance(selected, list):
            raise InstanceError("it does not list its parts and its calibrations")
        placed: list[PlacedUnit] = []
        for raw in cast("list[object]", units):
            if not isinstance(raw, Mapping):
                raise InstanceError("a part does not give its kind, place and serial number")
            entry = cast("Mapping[str, object]", raw)
            if set(entry) != {"kind", "slot", "unit"} or not all(
                isinstance(entry[key], str) for key in entry
            ):
                raise InstanceError("a part does not give its kind, place and serial number")
            kind = cast("str", entry["kind"])
            if kind not in SlotKind:
                raise InstanceError(f"a part is of a kind this version does not know: {kind!r}")
            placed.append(
                PlacedUnit(
                    Slot(SlotKind(kind), cast("str", entry["slot"])),
                    UnitSerial(cast("str", entry["unit"])),
                )
            )
        try:
            calibrations = tuple(
                CalibrationId(Sha256Digest(cast("str", item)))
                for item in cast("list[object]", selected)
            )
        except (TypeError, ValueError) as error:
            raise InstanceError("it names a calibration by something other than its id") from error
        return cls(embodiment, tuple(placed), calibrations, added)


def _with_cameras(embodiment: Embodiment, cameras: tuple[AddedCamera, ...]) -> Embodiment:
    """The body with each camera's module standing on its parent link, as a composition places a
    member there: the design keeps every link, joint and component name, and its state order."""
    root = ET.fromstring(embodiment.urdf_bytes)  # nosec B314 - registry-owned description
    joints = root.findall("joint")
    links = description_links(embodiment.urdf_bytes)
    names = {joint.attrib["name"] for joint in joints}
    taken = {*links, *names, *(component.instance for component in embodiment.components)}
    parents = {
        child.attrib["link"]: (parent.attrib["link"], joint.attrib["name"])
        for joint in joints
        if (parent := joint.find("parent")) is not None
        and (child := joint.find("child")) is not None
    }
    owners = {
        joint: str(coordinate.instance)
        for coordinate, joint in zip(
            embodiment.state.coordinates, embodiment.joint_names, strict=True
        )
    }
    for joint in joints:
        mimic = joint.find("mimic")
        if mimic is not None and mimic.get("joint") in owners:
            owners[joint.attrib["name"]] = owners[mimic.attrib["joint"]]
    components = list(embodiment.components)
    sites = list(embodiment.sites)
    assets = {(asset.uri, str(asset.sha256)): asset for asset in embodiment.assets}
    for camera in cameras:
        name, parent = camera.name, camera.parent_link
        if parent not in links:
            raise InstanceError(f"added camera {name!r}: the body has no link {parent!r}")
        under = (name + FRAME_SEPARATOR, name + INSTANCE_SEPARATOR)
        if any(item == name or item.startswith(under) for item in taken):
            raise InstanceError(f"added camera {name!r}: the body already has that name")
        module = str(camera.module.module_id)
        try:
            part = compose_build(
                Build(
                    placed=(Placed("module", camera.module, namespaced=False),),
                    robot=module,
                    root=MODULE_SEAT,
                ),
                name=module,
                label=camera.module.label,
                kind=EmbodimentKind.CAPTURE_RIG,
            )
        except EmbodimentError as error:
            raise InstanceError(f"added camera {name!r}: {error}") from error
        if not part.cameras or any(
            component.role is not ComponentRole.SENSOR for component in part.components
        ):
            raise InstanceError(f"added camera {name!r}: {module!r} is not a camera module")
        assembly = Assembly(
            robot=str(embodiment.name),
            root=parent,
            separator=FRAME_SEPARATOR,
            members=(
                Member(
                    name,
                    part.urdf_bytes,
                    camera.pose,
                    mesh_uri=partial(description_asset_uri, part.urdf.uri),
                ),
            ),
        )
        # The rendering's root is the parent link, which the design's description has.
        rendered = [
            item
            for item in ET.fromstring(assembly.urdf())  # nosec B314 - rendered just above
            if (item.tag, item.get("name")) != ("link", parent)
        ]
        added = {item.attrib["name"] for item in rendered if item.tag == "joint"}
        if names & added:
            raise InstanceError(f"added camera {name!r}: the body already has that name")
        names |= added
        root.extend(rendered)
        components.extend(
            assembly.components_of(
                name,
                part.components,
                instance_separator=INSTANCE_SEPARATOR,
                carrier=carrier(parent, parents, owners),
            )
        )
        sites.extend(
            replace(
                site,
                name=f"{name}{FRAME_SEPARATOR}{site.name}",
                component_id=ComponentId(f"{name}{INSTANCE_SEPARATOR}{site.component_id}"),
                link=f"{name}{FRAME_SEPARATOR}{site.link}",
            )
            for site in part.sites
        )
        for asset in part.assets:
            assets.setdefault((asset.uri, str(asset.sha256)), _retained(asset, part.urdf))
    return _redescribed(
        replace(
            embodiment,
            components=tuple(components),
            sites=tuple(sites),
            assets=tuple(assets.values()),
        ),
        root,
        embodiment,
    )


def _retained(asset: ProvenancedAsset, description: ProvenancedAsset) -> ProvenancedAsset:
    """The asset beside a description made from ``description``, which is then only a source."""
    if asset is not description:
        return asset
    return replace(asset, asset=replace(asset.asset, role=AssetRole.OTHER))


def _redescribed(embodiment: Embodiment, root: ET.Element, made_as: Embodiment) -> Embodiment:
    """``embodiment`` described by ``root``, a change of its own description's tree, and
    carrying the recipe of ``made_as``, whose it is to say which way the body faces."""
    source = embodiment.urdf
    for element in root.iter():
        reference = element.get("filename")
        if element.tag in ("mesh", "texture") and reference:
            element.set("filename", description_asset_uri(source.uri, reference))
    urdf = ET.tostring(root, encoding="utf-8")
    kept = tuple(_retained(asset, source) for asset in embodiment.assets)
    view = embodiment.with_assets((*kept, generated_description(urdf, kept)), urdf=urdf)
    recipe = made_as.composition or made_as.definition
    return view if recipe is None else view.made_by(recipe)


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
            raise InstanceError("it does not give the robot's id as text")
        try:
            robot = cls(UUID(identity))
        except ValueError as error:
            raise InstanceError(f"the robot's id is not a UUID: {identity!r}") from error
        if str(robot.id) != identity:
            raise InstanceError("the robot's id is not written as a lowercase UUID")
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
            raise InstanceError("it does not match the robot's recorded configuration")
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
class ResolvedActuator:
    """The motor in one actuator slot, as its own bench measured it."""

    slot: Slot
    measured: CalibrationId
    calibration: ActuatorUnitCalibration


@dataclass(frozen=True, slots=True)
class ResolvedFrame:
    measured: CalibrationId
    calibration: RigidCalibration


@dataclass(frozen=True, slots=True)
class ResolvedDynamics:
    measured: CalibrationId
    calibration: DynamicsCalibration
    #: Whether it holds for the body as it is described now
    #: (:func:`sx_embodiments.redescription.still_describes`). :func:`resolve` and
    #: :meth:`ResolvedInstance.with_dynamics` take no other; one that does not is carried only to
    #: be shown, and nothing computes with it.
    holds: bool = True


@dataclass(frozen=True, slots=True)
class ResolvedInstance:
    instance: RobotConfiguration
    cameras: tuple[ResolvedCamera, ...]
    joints: tuple[ResolvedJoint, ...]
    frames: tuple[ResolvedFrame, ...]
    #: Every identified dynamics, on disjoint links and joints; where none covers a link the
    #: description's inertials stand. :class:`sx_embodiments.dynamics.BodyDynamics` applies them.
    dynamics: tuple[ResolvedDynamics, ...] = ()
    #: Calibrations of kinds this package does not read, which apply to nothing here.
    others: tuple[OtherCalibration, ...] = ()
    #: The installed motors that were measured by themselves.
    actuators: tuple[ResolvedActuator, ...] = ()

    def relationships(
        self,
        embodiment: Embodiment,
        facts: Callable[[str], ActuatorFacts | None] = actuator_facts,
    ) -> RobotRelationships:
        """What each joint, camera, component and link of this robot is made of, every
        measurement that bears on it, and which one is in force
        (:mod:`sx_embodiments.relationships`). ``facts`` answers what is known of a product."""
        from .relationships import robot_relationships

        return robot_relationships(embodiment, self, facts)

    def with_dynamics(
        self,
        embodiment: Embodiment,
        calibrations: Iterable[DynamicsCalibration],
        buses: Collection[UnitSerial],
    ) -> ResolvedInstance:
        """The same robot with these fits as well, each made on one of its commissioned
        ``buses``. A fit is assigned to a robot beside its configuration, which names the
        measurements a driver's rendering depends on, so the configuration keeps its id."""
        if self.instance.embodiment != embodiment.id:
            raise InstanceError("the instance is of a different embodiment")
        fits = (*(item.calibration for item in self.dynamics), *calibrations)
        placed = {*buses, *(entry.unit for entry in self.instance.units)}
        return replace(self, dynamics=_resolved_dynamics(embodiment, fits, placed))

    def body(self, embodiment: Embodiment) -> Embodiment:
        """The built robot as one body: ``embodiment`` with its added cameras on it
        (:meth:`RobotConfiguration.fitted`), its description's measured rigid edges where they
        were measured (:meth:`kinematics`) and each joint's limits inside the travel measured on
        it, so whatever reads a body (its anatomy, its kinematics) reads this robot. A joint's
        own measured travel stays on :meth:`joint`.

        It is a view with its own content id, never a registered body or an instance's: units,
        calibrations and dynamics stay bound to ``embodiment``. With nothing added, and nothing
        measured that moves a description, it is ``embodiment``.
        """
        fitted = self.instance.fitted(embodiment)
        design = Kinematics.of(fitted.urdf_bytes)
        built = self.kinematics(embodiment)
        root = ET.fromstring(fitted.urdf_bytes)  # nosec B314 - registry-owned description
        joints = {
            name: joint
            for joint in root.findall("joint")
            if (name := joint.get("name")) is not None
        }
        changed = False
        for name, joint in built.joints.items():
            if joint.origin == design.joints[name].origin:
                continue
            origin = joints[name].find("origin")
            if origin is None:
                origin = ET.SubElement(joints[name], "origin")
            origin.set("xyz", " ".join(repr(value) for value in joint.xyz))
            origin.set("rpy", " ".join(repr(value) for value in joint.rpy))
            changed = True
        for name, travel in self._travel(embodiment).items():
            changed |= _limit_to(joints[name], name, travel)
        return _redescribed(fitted, root, embodiment) if changed else fitted

    def _travel(self, embodiment: Embodiment) -> dict[str, tuple[float, float]]:
        """Each measured joint's travel, by its name in the description: what its actuator
        and its encoder both reach, where both were measured."""
        measured = {joint.slot: joint.range for joint in self.joints if joint.range is not None}
        travel: dict[str, tuple[float, float]] = {}
        for coordinate, name in zip(
            embodiment.state.coordinates, embodiment.joint_names, strict=True
        ):
            place = f"{coordinate.instance}/{coordinate.axis.name}"
            for kind in (SlotKind.ACTUATOR, SlotKind.ENCODER):
                found = measured.get(Slot(kind, place))
                if found is not None:
                    before = travel.get(name, (-math.inf, math.inf))
                    travel[name] = (max(before[0], found[0]), min(before[1], found[1]))
        return travel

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
        """The built robot's joint tree: the description of the body with its added cameras,
        every measured rigid edge standing where it was measured, so a pose asked of it (a
        camera in the base, a tool point in a camera) is this unit's, and an unmeasured edge
        is the design's, or where the camera was put.

        A correction is applied to the description's own transform, as it was solved. An
        edge with a moving joint between its links is not one rigid transform and is refused.
        Edges are placed from the root outwards, and measurements that cannot all hold in one
        tree (two that place the same joint differently) are refused.
        """
        design = Kinematics.of(self.instance.fitted(embodiment).urdf_bytes)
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


def _limit_to(joint: ET.Element, name: str, travel: tuple[float, float]) -> bool:
    """Narrow a described joint to its measured travel; whether that changed it. The design's
    limit stands where the measured travel goes past it."""
    limit = joint.find("limit")
    if limit is None:
        limit = ET.SubElement(joint, "limit", {"effort": "0", "velocity": "0"})
    lower, upper = travel
    if joint.get("type") == "continuous":
        joint.set("type", "revolute")
    else:
        design = (float(limit.get("lower", "0")), float(limit.get("upper", "0")))
        lower, upper = max(lower, design[0]), min(upper, design[1])
        if not lower < upper:
            raise InstanceError(f"{name}: measured travel {travel} is outside its limit {design}")
        if (lower, upper) == design:
            return False
    limit.set("lower", repr(lower))
    limit.set("upper", repr(upper))
    return True


def nominal_instance(embodiment: Embodiment) -> RobotConfiguration:
    """The body with no unit recorded and nothing measured: the design as built."""
    return RobotConfiguration(embodiment.id, (), ())


def resolve(
    embodiment: Embodiment,
    instance: RobotConfiguration,
    calibrations: Iterable[Calibration],
) -> ResolvedInstance:
    """Bind an instance to its body and to exactly the calibrations it selects."""
    fitted = instance.fitted(embodiment)
    body_slots = set(slots(fitted))
    for entry in instance.units:
        if entry.slot not in body_slots:
            raise InstanceError(
                f"this robot has no {entry.slot.kind} {entry.slot.name!r} for part {entry.unit}"
            )
    supplied = {calibration_id(item): item for item in calibrations}
    if set(supplied) != set(instance.calibrations):
        raise InstanceError("the calibrations supplied are not the ones the instance selects")
    slot_of = {entry.unit: entry.slot for entry in instance.units}

    by_slot: dict[Slot, tuple[CalibrationId, CameraUnitCalibration | JointUnitCalibration]] = {}
    benched: dict[Slot, ResolvedActuator] = {}
    frames: list[ResolvedFrame] = []
    fits: list[DynamicsCalibration] = []
    others: list[OtherCalibration] = []
    for identity, calibration in sorted(supplied.items()):
        match calibration:
            case CameraUnitCalibration() | JointUnitCalibration() | ActuatorUnitCalibration():
                if calibration.unit is None:
                    raise InstanceError("it does not say which part it measured")
                slot = slot_of.get(calibration.unit)
                if slot is None:
                    raise InstanceError(f"part {calibration.unit} is not on this robot")
                match calibration:
                    case CameraUnitCalibration():
                        wanted = (SlotKind.CAMERA,)
                    case JointUnitCalibration():
                        wanted = (SlotKind.ACTUATOR, SlotKind.ENCODER)
                    case ActuatorUnitCalibration():
                        wanted = (SlotKind.ACTUATOR,)
                if slot.kind not in wanted:
                    raise InstanceError(
                        f"part {calibration.unit} is this robot's {slot.kind} {slot.name!r}, "
                        "which this kind of calibration does not measure"
                    )
                if isinstance(calibration, ActuatorUnitCalibration):
                    if slot in benched:
                        raise InstanceError(f"two bench calibrations measure {slot.name!r}")
                    benched[slot] = ResolvedActuator(slot, identity, calibration)
                    continue
                if slot in by_slot:
                    raise InstanceError(f"two calibrations measure {slot.name!r}")
                by_slot[slot] = (identity, calibration)
            case RigidCalibration():
                for unit in calibration.units:
                    if unit not in slot_of:
                        raise InstanceError(f"part {unit} is not on this robot")
                frames.append(ResolvedFrame(identity, calibration))
            case DynamicsCalibration():
                fits.append(calibration)
            case OtherCalibration():
                others.append(calibration)
    if frames:
        edges = tuple(frame.calibration for frame in frames)
        require_frames(embodiment, edges, fitted.urdf_bytes)
        # A correction is of the design's own transform, and an added camera's is no design's:
        # where its lens stands is measured absolutely.
        corrections = tuple(edge for edge in edges if edge.reference is RigidReference.DESCRIPTION)
        require_frames(embodiment, corrections, embodiment.urdf_bytes)

    cameras: list[ResolvedCamera] = []
    for camera in fitted.cameras:
        slot = Slot(SlotKind.CAMERA, camera.name)
        chosen = by_slot.get(slot)
        measured = cast("CameraUnitCalibration | None", chosen[1] if chosen else None)
        nominal = camera.camera.optics
        if measured is not None and (measured.width, measured.height) != (
            nominal.width,
            nominal.height,
        ):
            raise InstanceError(
                f"{camera.name}: it was measured at {measured.width}x{measured.height}, "
                f"and the camera records {nominal.width}x{nominal.height}"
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
    return ResolvedInstance(
        instance,
        tuple(cameras),
        tuple(joints),
        tuple(frames),
        _resolved_dynamics(embodiment, fits, slot_of),
        tuple(others),
        tuple(benched[slot] for slot in sorted(benched)),
    )


def _resolved_dynamics(
    embodiment: Embodiment,
    calibrations: Iterable[DynamicsCalibration],
    placed: Collection[UnitSerial],
) -> tuple[ResolvedDynamics, ...]:
    fits = {calibration_id(item): item for item in calibrations}
    for fit in fits.values():
        require_dynamics(embodiment, fit, placed)
    for name, reason in _conflicts({key[:12]: fit for key, fit in fits.items()}).items():
        raise InstanceError(f"dynamics {name}: {reason}")
    return tuple(ResolvedDynamics(identity, fit) for identity, fit in sorted(fits.items()))


def _conflicts(fits: Mapping[str, DynamicsCalibration]) -> dict[str, str]:
    """Each of one robot's fits (by name) that cannot apply beside the others, and why: a name is
    measured once, whether it is a link's, a joint's or both, and each reference model fit runs
    in the model it was certified in."""
    refused = uncertified_together(fits)
    seen: dict[str, str] = {}
    for name, fit in fits.items():
        for part in [item.link for item in fit.links] + [item.joint for item in fit.joints]:
            if part not in seen:
                seen[part] = name
            elif seen[part] == name:
                refused[name] = f"it measures both a link and a joint named {part}"
            else:
                refused[name] = f"it measures {part}, which {seen[part]} measures too"
    return refused


def station_refusals(
    fits: Mapping[str, DynamicsCalibration], buses: Collection[str]
) -> dict[str, str]:
    """Each fit (by name) a station refuses to load for a robot on ``buses``, and why
    (``edge/station/src/robot.rs::identified_dynamics``). One refusal refuses the whole set.

    Beside :func:`_conflicts`: a fit is made on this robot's buses, its friction is of the kind
    the driver evaluates (``sx_embodiment_drivers::BAM_KIND``) with a Stribeck exponent of at
    least 1, and it names no actuator, a field that parser does not have. Whether the body takes
    what is loaded is :func:`require_identified`, and the description it was made against."""
    refused = _conflicts(fits)
    for name, fit in fits.items():
        laws = {item.joint: item.model for item in fit.joints}
        foreign = sorted({model.kind for model in laws.values()} - {BAM})
        steep = sorted(
            joint
            for joint, model in laws.items()
            if model.kind == BAM
            and (law := BamFriction.of(model)).fades
            and law.stribeck_exponent < 1.0
        )
        if strangers := sorted(set(fit.units) - set(buses)):
            refused[name] = f"it was made on a bus this robot does not have: {_words(strangers)}"
        elif foreign:
            refused[name] = f"the robot cannot use friction of this kind: {_words(foreign)}"
        elif steep:
            refused[name] = (
                f"the robot cannot use friction with a Stribeck exponent below 1: {_words(steep)}"
            )
        elif any(item.actuator is not None for item in fit.joints):
            refused[name] = "it names the motors it was made with, which the robot cannot read"
    return refused


def _words(names: Iterable[str]) -> str:
    return ", ".join(names)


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
    cameras: Iterable[AddedCamera] = (),
) -> tuple[RobotConfiguration, tuple[Calibration, ...]]:
    """A composed body's configuration from its members' own: what :func:`resolve` takes.

    Each member's placed units fill the same slots under the member's name, and its
    calibrations follow it. A camera's, a joint's or a motor's unit calibration is the same
    document, since it measures the unit. A rigid or dynamics calibration names links and a
    description, so it is carried onto the composed description (the member's links under
    its name; a correction corrects the same transform there) as a new document whose
    evidence names the member's. A camera added to the member ``left`` as ``cell`` is on the
    composed body as ``left_cell``, on the same link. ``units``, ``calibrations`` and
    ``cameras`` are what was placed, measured and added on the composition itself: a member
    module's camera unit and its intrinsics, a measured mount of one member in another or in
    the root.

    A calibration of a kind this package does not read is carried as it is.

    A member left out is as designed, unmeasured. Nothing here is re-measured: a member that
    does not resolve alone is refused.
    """
    recipe = embodiment.composition
    if recipe is None:
        raise InstanceError("only a composed body takes its members' instances")
    placed: dict[Slot, UnitSerial] = dict(units or {})
    carried: list[Calibration] = list(calibrations)
    added = list(cameras)
    for namespace, built in members.items():
        member = recipe.member(namespace)
        if not isinstance(member, Embodiment):
            raise InstanceError(
                f"{namespace!r} is a module: place its units on the composed body's own slots"
            )
        resolve(member, built.configuration, built.calibrations)
        own = {camera.name for camera in built.configuration.cameras}
        added.extend(
            replace(
                camera,
                name=f"{namespace}_{camera.name}",
                parent_link=recipe.frame(namespace, camera.parent_link),
            )
            for camera in built.configuration.cameras
        )

        def frame(
            link: str,
            recipe: Composition = recipe,
            namespace: str = namespace,
            own: set[str] = own,
        ) -> str:
            if link.partition(FRAME_SEPARATOR)[0] in own:
                return f"{namespace}_{link}"
            return recipe.frame(namespace, link)

        for entry in built.configuration.units:
            slot = Slot(
                entry.slot.kind,
                f"{namespace}_{entry.slot.name}"
                if entry.slot.name.partition(INSTANCE_SEPARATOR)[0] in own
                else recipe.instance(namespace, entry.slot.name),
            )
            if slot in placed:
                raise InstanceError(f"slot {slot.name!r} is filled twice")
            placed[slot] = entry.unit
        for calibration in built.calibrations:
            match calibration:
                case (
                    CameraUnitCalibration()
                    | JointUnitCalibration()
                    | ActuatorUnitCalibration()
                    | OtherCalibration()
                ):
                    carried.append(calibration)
                case RigidCalibration():
                    carried.append(
                        replace(
                            calibration,
                            parent_frame=frame(calibration.parent_frame),
                            child_frame=frame(calibration.child_frame),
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
    return RobotConfiguration.of(embodiment.id, placed, carried, added), tuple(carried)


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
    """The calibration holds for this body as it is described now
    (:func:`sx_embodiments.redescription.still_describes`), names only its links and moving
    joints, and fitted only units placed in this instance."""
    from .redescription import still_describes

    if not still_describes(embodiment, calibration):
        raise InstanceError(ANOTHER_DESCRIPTION)
    require_identified(embodiment, calibration)
    for unit in calibration.units:
        if unit not in placed:
            raise InstanceError(f"part {unit} is not on this robot")


#: Why a fit that does not describe the body as it is now is not used.
ANOTHER_DESCRIPTION: Final = "it was made against another description of the robot"

#: A fitted link is at most this many times its design mass plus the slack (kg), and its centre
#: of mass within the shift (m) of the design's: a CAD export misses motors and cable, never a
#: link many times heavier than the robot (``sx_embodiment_drivers::FIT_MASS_FACTOR``,
#: ``FIT_MASS_SLACK``, ``FIT_CENTRE_SHIFT``).
FIT_MASS_FACTOR: Final = 2.0
FIT_MASS_SLACK: Final = 1.0
FIT_CENTRE_SHIFT: Final = 0.1


def require_identified(embodiment: Embodiment, calibration: DynamicsCalibration) -> None:
    """The body takes what the calibration identified, as a station applies it
    (``sx_embodiment_drivers::Dynamics::calibrated``): links of its description with a mass and
    centre near the design's, and joints with a position of their own. A mimic joint has none:
    its leader's friction is the friction of both."""
    designed = link_inertials(embodiment.urdf_bytes)
    absent = [item.link for item in calibration.links if item.link not in designed]
    if absent:
        raise InstanceError(f"it measures links this robot does not have: {_words(absent)}")
    moving = {
        joint.name
        for joint in Kinematics.of(embodiment.urdf_bytes).joints.values()
        if joint.type in ONE_DOF and joint.mimic is None
    }
    unknown = [item.joint for item in calibration.joints if item.joint not in moving]
    if unknown:
        raise InstanceError(
            f"it measures joints that do not move on their own on this robot: {_words(unknown)}"
        )
    for item in calibration.links:
        mass, *moment = designed[item.link][:4]
        shift = math.sqrt(
            sum(
                (fitted - design) ** 2
                for fitted, design in zip(
                    _centre(item.mass, item.first_moment), _centre(mass, moment), strict=True
                )
            )
        )
        # A massless fit has no centre, and no torque to get wrong.
        if item.mass > FIT_MASS_FACTOR * mass + FIT_MASS_SLACK or (
            item.mass > 0.0 and shift > FIT_CENTRE_SHIFT
        ):
            raise InstanceError(
                f"it makes {item.link} {item.mass:.3g} kg (designed as {mass:.3g} kg) with its"
                f" centre of mass {shift * 100:.3g} cm from the design's, which is not believable"
            )


def _centre(mass: float, first_moment: Iterable[float]) -> tuple[float, ...]:
    return tuple(value / mass if mass > 0.0 else 0.0 for value in first_moment)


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
                raise InstanceError(f"this robot has no link {name!r}")
        if (
            frame.reference is RigidReference.DESCRIPTION
            and frame.description_sha256 != embodiment.urdf.sha256
        ):
            raise InstanceError(ANOTHER_DESCRIPTION)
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


def is_endpoint(unit: UnitSerial) -> bool:
    """Whether a unit is named by where it answers (:func:`joint_calibration_unit`), which its
    replacement does too, and not by an identity of its own."""
    return _ENDPOINT.fullmatch(unit) is not None


_ENDPOINT: Final = re.compile(r".+/motor/[0-9]+")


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
    cameras: Iterable[AddedCamera] = (),
    actuators: Mapping[str, str] | None = None,
) -> RobotConfiguration:
    """Place measured camera units, on the body's cameras and the ``cameras`` added to this
    robot, and actuators into their native slots: a joint's motor by its own serial
    (``actuators``, by joint), or the endpoint its measured zero names. A slot holds one unit,
    so a joint takes one of the two."""

    motors = dict(actuators or {})
    bare = RobotConfiguration.of(embodiment.id, {}, (), cameras)
    unknown = sorted(set(camera_units) - {c.name for c in bare.fitted(embodiment).cameras})
    if unknown:
        raise InstanceError(f"this robot has no camera of this name: {_words(unknown)}")
    units = {Slot(SlotKind.CAMERA, name): UnitSerial(unit) for name, unit in camera_units.items()}
    units.update(
        {Slot(SlotKind.COMPONENT, name): UnitSerial(unit) for name, unit in components.items()}
    )
    joints = joint_calibrations or {}
    for axis in driven_axes(embodiment):
        calibration = joints.get(axis.joint)
        motor = motors.pop(axis.joint, None)
        slot = Slot(SlotKind.ACTUATOR, f"{axis.coordinate.instance}/{axis.coordinate.axis.name}")
        if motor is not None:
            if is_endpoint(UnitSerial(motor)):
                raise InstanceError(f"{motor!r} is a bus address, not the motor of {axis.joint!r}")
            if calibration is not None:
                raise InstanceError(
                    f"joint {axis.joint!r} has a measured zero, which places its motor by bus"
                    f" address: it cannot also name motor {motor!r}"
                )
            units[slot] = UnitSerial(motor)
        elif calibration is not None:
            if calibration.unit is None:
                raise InstanceError(f"{axis.joint}: its zero does not say which motor it measured")
            units[slot] = calibration.unit
    if motors:
        raise InstanceError(f"motors name joints the body does not drive: {sorted(motors)}")
    return RobotConfiguration.of(
        embodiment.id,
        units,
        (*calibrations, *joints.values()),
        bare.cameras,
    )


def check_dynamics_set(
    embodiment: Embodiment,
    documents: Mapping[str, Mapping[str, JsonValue]],
    ports: Mapping[str, str],
    *,
    commissioned: bool,
) -> None:
    """Refuse, for assignment, a set of fits its station would refuse whole: one it does not
    load (:func:`station_refusals`) or this body does not take (:func:`require_identified`).

    A ``commissioned`` robot's fits must also name the buses they were made on and hold for
    this body as it is described now (:func:`require_dynamics`)."""
    fits: dict[str, DynamicsCalibration] = {}
    for name, document in sorted(documents.items()):
        if document.get("schema") != "sx.calibration/v1" or document.get("kind") != "dynamics":
            raise InstanceError(f"dynamics {name!r} is not an sx.calibration/v1 dynamics document")
        value = calibration_from_dict(document)
        if not isinstance(value, DynamicsCalibration):
            raise InstanceError(f"dynamics {name!r} is not a dynamics calibration")
        fits[name] = value
    for name, reason in station_refusals(fits, ports.values()).items():
        raise InstanceError(f"dynamics {name!r}: {reason}")
    buses = tuple(UnitSerial(value) for value in ports.values())
    for name, fit in fits.items():
        if commissioned and not fit.units:
            raise InstanceError(f"dynamics {name!r} needs measured bus identity")
        try:
            if commissioned:
                require_dynamics(embodiment, fit, buses)
            else:
                require_identified(embodiment, fit)
        except InstanceError as error:
            raise InstanceError(f"dynamics {name!r}: {error}") from error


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
