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
from itertools import groupby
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
from .friction import BAM, BamFriction, FrictionModel
from .identity import EmbodimentId, EmbodimentKind
from .kinematics import (
    ONE_DOF,
    Joint,
    JointType,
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


@dataclass(frozen=True, slots=True)
class SetAside:
    """A calibration this robot has and does not use. Nothing computes with it, and what it
    measured is another calibration's or the design's."""

    measured: CalibrationId
    #: ``None`` for one the robot's record names and nobody supplied.
    calibration: Calibration | None
    #: In plain words, to follow the calibration's name.
    reason: str


@dataclass(frozen=True, slots=True)
class ResolvedInstance:
    #: The robot's record as it was written, whatever of it is set aside.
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
    #: Every calibration not used, each alone and with why, by id.
    set_aside: tuple[SetAside, ...] = ()

    @property
    def in_use(self) -> RobotConfiguration:
        """The robot's record with only the calibrations in use: what a driver runs."""
        aside = {item.measured for item in self.set_aside}
        used = tuple(key for key in self.instance.calibrations if key not in aside)
        return replace(self.instance, calibrations=used)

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
        *,
        identified: bool,
    ) -> ResolvedInstance:
        """The same robot with these fits as well, each made on one of its commissioned
        ``buses``. A fit is assigned to a robot beside its configuration, which names the
        measurements a driver's rendering depends on, so the configuration keeps its id. One
        that is not used is in :attr:`set_aside` (:func:`dynamics_set_aside`). ``identified``
        is whether it is known which physical robot this is (:class:`RobotInstance`)."""
        if self.instance.embodiment != embodiment.id:
            raise InstanceError("the instance is of a different embodiment")
        fits = {item.measured: item.calibration for item in self.dynamics}
        fits.update((calibration_id(item), item) for item in calibrations)
        placed = {*buses, *(entry.unit for entry in self.instance.units)}
        aside = dynamics_set_aside(embodiment, fits, placed, identified=identified)
        known = {item.measured: item for item in self.set_aside if item.measured not in fits}
        known.update((key, SetAside(key, fits[key], reason)) for key, reason in aside.items())
        return replace(
            self,
            dynamics=tuple(
                ResolvedDynamics(key, fits[key]) for key in sorted(fits) if key not in aside
            ),
            set_aside=tuple(known[key] for key in sorted(known)),
        )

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
            described = design.joints[name]
            reach = _narrowed(described, travel)
            if reach is None:
                continue  # resolve() sets such a travel aside
            limit = described.limit
            if described.type is JointType.CONTINUOUS:
                joints[name].set("type", JointType.REVOLUTE.value)
            elif limit is not None and reach == (limit.lower, limit.upper):
                continue
            element = joints[name].find("limit")
            if element is None:
                element = ET.SubElement(joints[name], "limit", {"effort": "0", "velocity": "0"})
            element.set("lower", repr(reach[0]))
            element.set("upper", repr(reach[1]))
            changed = True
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

        A correction is applied to the description's own transform, as it was solved. An edge
        that :func:`resolve` set aside (one with a moving joint between its links, one that
        cannot stand beside a newer one) is not in :attr:`frames`, and stands as designed.
        """
        design = Kinematics.of(self.instance.fitted(embodiment).urdf_bytes)
        return _built(design, (frame.calibration for frame in self.frames))


def _built(design: Kinematics, frames: Iterable[RigidCalibration]) -> Kinematics:
    """``design`` with each measured edge standing where it was measured, placed from the root
    outwards. :class:`InstanceError` for an edge with a moving joint between its links, which
    is not one rigid transform, and for edges that cannot all hold in one tree."""
    root = design.root
    edges: list[tuple[int, str, str, Transform]] = []
    for edge in frames:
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
    """Bind an instance to its body and to the calibrations it selects.

    No calibration refuses the robot. Each quantity is measured by the newest calibration that
    holds, and is the design's where none does; every other one is in
    :attr:`ResolvedInstance.set_aside` with why. What raises is a record of the robot's parts
    that names another body, or a place this body does not have.
    """
    fitted = instance.fitted(embodiment)
    body_slots = set(slots(fitted))
    for entry in instance.units:
        if entry.slot not in body_slots:
            raise InstanceError(
                f"this robot has no {entry.slot.kind} {entry.slot.name!r} for part {entry.unit}"
            )
    supplied = {calibration_id(item): item for item in calibrations}
    found = {key: supplied[key] for key in sorted(supplied) if key in instance.calibrations}
    aside = dict.fromkeys(supplied.keys() - found.keys(), "the robot's record does not use it")
    aside.update(
        dict.fromkeys(
            set(instance.calibrations) - supplied.keys(),
            "the robot's record uses it, and it is not recorded",
        )
    )
    slot_of = {entry.unit: entry.slot for entry in instance.units}
    design = Kinematics.of(fitted.urdf_bytes)
    designed = {
        f"{coordinate.instance}/{coordinate.axis.name}": (name, design.joints[name])
        for coordinate, name in zip(
            embodiment.state.coordinates, embodiment.joint_names, strict=True
        )
    }

    lenses: dict[CalibrationId, tuple[Slot, CameraUnitCalibration]] = {}
    zeros: dict[CalibrationId, tuple[Slot, JointUnitCalibration]] = {}
    benches: dict[CalibrationId, tuple[Slot, ActuatorUnitCalibration]] = {}
    edges: dict[CalibrationId, RigidCalibration] = {}
    fits: dict[CalibrationId, DynamicsCalibration] = {}
    others: list[OtherCalibration] = []
    for identity, calibration in found.items():
        refused = calibration.measurement.refusal()
        if refused is not None and not isinstance(calibration, DynamicsCalibration):
            aside[identity] = refused
            continue  # a fit is judged below, with the one it holds beside
        match calibration:
            case CameraUnitCalibration() | JointUnitCalibration() | ActuatorUnitCalibration():
                slot = _slot_measured(fitted, calibration, slot_of, designed)
                if isinstance(slot, str):
                    aside[identity] = slot
                    continue
                match calibration:
                    case CameraUnitCalibration():
                        lenses[identity] = (slot, calibration)
                    case JointUnitCalibration():
                        zeros[identity] = (slot, calibration)
                    case ActuatorUnitCalibration():
                        benches[identity] = (slot, calibration)
            case RigidCalibration():
                edges[identity] = calibration
            case DynamicsCalibration():
                fits[identity] = calibration
            case OtherCalibration():
                others.append(calibration)

    def one_per_place(chosen: Sequence[CalibrationId]) -> str | None:
        measured: set[Slot] = set()
        for identity in chosen:
            slot, _ = lenses.get(identity) or zeros.get(identity) or benches[identity]
            if slot in measured:
                return f"two calibrations measure {slot.name!r}"
            measured.add(slot)
        travels: dict[str, tuple[float, float]] = {}
        for identity in chosen:
            if identity not in zeros or (travel := zeros[identity][1].range) is None:
                continue
            place = zeros[identity][0].name
            name, joint = designed[place]
            lower, upper = travels.get(place, travel)
            both = (max(lower, travel[0]), min(upper, travel[1]))
            if _narrowed(joint, both) is None:
                return f"{name}: its motor and its encoder were measured to travel apart"
            travels[place] = both
        return None

    def by_place[C](
        measured: Mapping[CalibrationId, tuple[Slot, C]],
    ) -> dict[Slot, tuple[CalibrationId, C]]:
        groups = [(identity,) for identity in measured]
        kept = _newest_that_hold(groups, found, one_per_place, aside)
        return {measured[key][0]: (key, measured[key][1]) for key in kept}

    lens_in, zero_in, bench_in = by_place(lenses), by_place(zeros), by_place(benches)

    links = design.links
    for identity, edge in tuple(edges.items()):
        absent = [unit for unit in edge.units if unit not in slot_of]
        # A correction is of the design's own transform, and an added camera's is no design's:
        # where its lens stands is measured absolutely.
        refused = frame_refusal(embodiment, edge, links) or (
            frame_refusal(embodiment, edge, description_links(embodiment.urdf_bytes))
            if edge.reference is RigidReference.DESCRIPTION
            else None
        )
        if absent or refused:
            aside[identity] = refused or f"part {absent[0]} is not on this robot"
            del edges[identity]

    def in_one_tree(chosen: Sequence[CalibrationId]) -> str | None:
        pairs: set[tuple[str, str]] = set()
        for identity in chosen:
            edge = edges[identity]
            pair = (edge.parent_frame, edge.child_frame)
            if pair in pairs:
                return f"two calibrations measure {pair[0]} -> {pair[1]}"
            pairs.add(pair)
        try:
            _built(design, [edges[identity] for identity in chosen])
        except InstanceError as error:
            return str(error)
        return None

    frames = sorted(_newest_that_hold([(key,) for key in edges], found, in_one_tree, aside))
    # A configuration names parts, not which physical robot they are in.
    aside.update(dynamics_set_aside(embodiment, fits, slot_of, identified=False))

    cameras: list[ResolvedCamera] = []
    for camera in fitted.cameras:
        slot = Slot(SlotKind.CAMERA, camera.name)
        lens = lens_in.get(slot)
        cameras.append(
            ResolvedCamera(
                camera.name,
                instance.unit_in(slot),
                lens[0] if lens else None,
                lens[1] if lens else None,
                camera.camera.optics,
            )
        )
    joints: list[ResolvedJoint] = []
    for slot in sorted(body_slots):
        if slot.kind not in (SlotKind.ACTUATOR, SlotKind.ENCODER):
            continue
        unit = instance.unit_in(slot)
        if slot not in zero_in:
            joints.append(ResolvedJoint(slot, unit, None, UNCALIBRATED_ZERO, 1, None))
            continue
        identity, zero = zero_in[slot]
        joints.append(
            ResolvedJoint(slot, unit, identity, zero.zero_offset, zero.direction, zero.range)
        )
    return ResolvedInstance(
        instance,
        tuple(cameras),
        tuple(joints),
        tuple(ResolvedFrame(identity, edges[identity]) for identity in frames),
        tuple(ResolvedDynamics(key, fit) for key, fit in fits.items() if key not in aside),
        tuple(others),
        tuple(ResolvedActuator(slot, *bench_in[slot]) for slot in sorted(bench_in)),
        tuple(SetAside(key, supplied.get(key), aside[key]) for key in sorted(aside)),
    )


def _slot_measured(
    fitted: Embodiment,
    calibration: CameraUnitCalibration | JointUnitCalibration | ActuatorUnitCalibration,
    slot_of: Mapping[UnitSerial, Slot],
    designed: Mapping[str, tuple[str, Joint]],
) -> Slot | str:
    """The slot whose part this calibration measured, or why it does not hold for that part.
    ``designed`` is the name and the design of the joint at each place."""
    if calibration.unit is None:
        return "it does not say which part it measured"
    slot = slot_of.get(calibration.unit)
    if slot is None:
        return f"part {calibration.unit} is not on this robot"
    match calibration:
        case CameraUnitCalibration():
            wanted = (SlotKind.CAMERA,)
        case JointUnitCalibration():
            wanted = (SlotKind.ACTUATOR, SlotKind.ENCODER)
        case ActuatorUnitCalibration():
            wanted = (SlotKind.ACTUATOR,)
    if slot.kind not in wanted:
        return (
            f"part {calibration.unit} is this robot's {slot.kind} {slot.name!r}, "
            "which this kind of calibration does not measure"
        )
    match calibration:
        case CameraUnitCalibration():
            optics = next(c.camera.optics for c in fitted.cameras if c.name == slot.name)
            if (calibration.width, calibration.height) != (optics.width, optics.height):
                return (
                    f"{slot.name}: it was measured at {calibration.width}x{calibration.height}, "
                    f"and the camera records {optics.width}x{optics.height}"
                )
        case JointUnitCalibration():
            name, joint = designed[slot.name]
            if calibration.range is not None and _narrowed(joint, calibration.range) is None:
                return f"{name}: its measured travel {calibration.range} is outside the joint's own"
        case ActuatorUnitCalibration():
            if calibration.friction is not None:
                return _unknown_friction((calibration.friction.model,)) or slot
    return slot


def _narrowed(joint: Joint, travel: tuple[float, float]) -> tuple[float, float] | None:
    """The part of a measured travel the design's limit allows, ``None`` when that is nothing.
    An end the design does not limit is the measured one."""
    lower, upper = travel
    if joint.limit is not None and joint.type is not JointType.CONTINUOUS:
        if joint.limit.lower is not None:
            lower = max(lower, joint.limit.lower)
        if joint.limit.upper is not None:
            upper = min(upper, joint.limit.upper)
    return (lower, upper) if lower < upper else None


def _newest_that_hold(
    groups: Collection[tuple[CalibrationId, ...]],
    found: Mapping[CalibrationId, Calibration],
    clash: Callable[[Sequence[CalibrationId]], str | None],
    aside: dict[CalibrationId, str],
) -> list[CalibrationId]:
    """The calibrations of ``groups`` in use together, every other put in ``aside`` with why.

    A group stands or falls whole. ``clash`` says why some calibrations cannot all hold, of the
    last of them where it can. Of two groups that cannot, the one measured last is used, a dated
    one before an undated one, and neither when they have one date or none.
    """
    if clash([identity for group in groups for identity in group]) is None:
        return [identity for group in groups for identity in group]
    kept: list[CalibrationId] = []

    def drop(group: tuple[CalibrationId, ...], reason: str) -> None:
        aside.update(dict.fromkeys(group, reason))

    def age(group: tuple[CalibrationId, ...]) -> tuple[bool, float]:
        dates = [
            measured.timestamp()
            for identity in group
            if (measured := found[identity].measurement.measured_at) is not None
        ]
        return (False, -max(dates)) if dates else (True, 0.0)

    for _, peers in groupby(sorted(groups, key=age), key=age):
        free: list[tuple[CalibrationId, ...]] = []
        for group in peers:
            if reason := clash(group):
                drop(group, reason)
            elif reason := clash([*kept, *group]):
                drop(group, f"{reason}, and the newer is used")
            else:
                free.append(group)
        for group in free:
            tied = (clash([*other, *group]) for other in free if other != group)
            if reason := next(filter(None, tied), None):
                drop(group, f"{reason}, and nothing says which is newer")
            elif reason := clash([*kept, *group]):
                drop(group, reason)
            else:
                kept.extend(group)
    for identity in kept:  # one of two groups it is in was not used
        aside.pop(identity, None)
    return kept


def dynamics_set_aside(
    embodiment: Embodiment,
    fits: Mapping[CalibrationId, DynamicsCalibration],
    placed: Collection[UnitSerial],
    *,
    identified: bool,
) -> dict[CalibrationId, str]:
    """Each of one robot's fits that is not used, and why; the rest hold together.
    ``identified`` is whether it is known which physical robot this is.

    A fit is one unit, and so are a reference model fit and the trimmed fit it was certified
    beside: their numbers were identified as one model, so a part of it is another model."""
    aside: dict[CalibrationId, str] = {}
    for identity, fit in fits.items():
        if reason := dynamics_refusal(embodiment, fit, placed, identified=identified):
            aside[identity] = reason

    def newest(identity: CalibrationId) -> tuple[bool, float]:
        measured = fits[identity].measurement.measured_at
        return (measured is not None, measured.timestamp() if measured is not None else 0.0)

    groups: list[tuple[CalibrationId, ...]] = []
    for identity, fit in fits.items():
        beside = fit.certified_beside
        if beside is None:
            continue
        trimmed = [key for key, other in fits.items() if key != identity and other.trims(beside)]
        for key in trimmed:
            if identity in aside and key not in aside:
                aside[key] = f"it holds only beside {identity[:12]}, which is not used"
        standing = [key for key in trimmed if key not in aside]
        if identity not in aside and standing:
            groups.append((max(standing, key=newest), identity))
    paired = {identity for group in groups for identity in group}
    groups.extend((key,) for key in fits if key not in aside and key not in paired)

    def clash(chosen: Sequence[CalibrationId]) -> str | None:
        refused = _conflicts({key[:12]: fits[key] for key in chosen})
        if not refused:
            return None
        last = chosen[-1][:12]
        if last in refused:
            return refused[last]
        name, reason = next(iter(refused.items()))
        return f"measurement {name} does not hold beside it: {reason}"

    _newest_that_hold(groups, fits, clash, aside)
    return aside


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


def driver_refusal(fit: DynamicsCalibration) -> str | None:
    """Why a robot's driver cannot read this fit, whatever body it is of, ``None`` when it can
    (``sx_embodiment_drivers::DynamicsCalibration::parse``): its friction is of the kind the driver
    evaluates (``sx_embodiment_drivers::BAM_KIND``) with a Stribeck exponent of at least 1, and
    it names no actuator, a field that parser does not have."""
    laws = {item.joint: item.model for item in fit.joints}
    if foreign := sorted({model.kind for model in laws.values()} - {BAM}):
        return f"the robot cannot use friction of this kind: {_words(foreign)}"
    steep = sorted(
        joint
        for joint, model in laws.items()
        if (law := BamFriction.of(model)).fades and law.stribeck_exponent < 1.0
    )
    if steep:
        return f"the robot cannot use friction with a Stribeck exponent below 1: {_words(steep)}"
    if any(item.actuator is not None for item in fit.joints):
        return "it names the motors it was made with, which the robot cannot read"
    return None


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

    A member left out is as designed, unmeasured. Nothing here is re-measured: a calibration
    the member sets aside keeps the description it names, so it does not hold here either, and
    one the member's record does not use is not carried.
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
        resolved = resolve(member, built.configuration, built.calibrations)
        aside = {item.measured for item in resolved.set_aside}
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
            identity = calibration_id(calibration)
            if identity not in built.configuration.calibrations:
                continue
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
                                calibration.description_sha256
                                if calibration.reference is RigidReference.ABSOLUTE
                                or identity in aside
                                else embodiment.urdf.sha256
                            ),
                            measurement=_carried(calibration, identity),
                        )
                    )
                case DynamicsCalibration():
                    carried.append(
                        replace(
                            calibration,
                            description_sha256=(
                                calibration.description_sha256
                                if identity in aside
                                else embodiment.urdf.sha256
                            ),
                            links=tuple(
                                replace(item, link=recipe.frame(namespace, item.link))
                                for item in calibration.links
                            ),
                            joints=tuple(
                                replace(item, joint=recipe.frame(namespace, item.joint))
                                for item in calibration.joints
                            ),
                            measurement=_carried(calibration, identity),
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


def dynamics_refusal(
    embodiment: Embodiment,
    calibration: DynamicsCalibration,
    placed: Collection[UnitSerial],
    *,
    identified: bool,
) -> str | None:
    """Why this fit, by itself, does not hold for the robot, ``None`` when it does: it describes
    the body as it is now (:func:`sx_embodiments.redescription.still_describes`), names only its
    links and moving joints, was made on units placed in it, is not dated in the future, and its
    friction is of a kind this process has a law for. A fit that names no unit may be another
    robot's, so it does not hold for an ``identified`` one. Which of several hold together is
    :func:`dynamics_set_aside`."""
    from .redescription import still_describes

    if refused := calibration.measurement.refusal():
        return refused
    if identified and not calibration.units:
        return "it does not say which robot it was made on"
    if not still_describes(embodiment, calibration):
        return ANOTHER_DESCRIPTION
    if refused := _identification_refusal(embodiment, calibration):
        return refused
    for unit in calibration.units:
        if unit not in placed:
            return f"part {unit} is not on this robot"
    return _unknown_friction(item.model for item in calibration.joints)


def _unknown_friction(models: Iterable[FrictionModel]) -> str | None:
    unknown = sorted({model.kind for model in models if not model.known})
    return (
        f"its friction is of a kind nothing here computes: {_words(unknown)}" if unknown else None
    )


#: Why a measurement that does not describe the body as it is now is not used.
ANOTHER_DESCRIPTION: Final = "it was made against another description of the robot"

#: A fitted link is at most this many times its design mass plus the slack (kg), and its centre
#: of mass within the shift (m) of the design's: a CAD export misses motors and cable, never a
#: link many times heavier than the robot (``sx_embodiment_drivers::FIT_MASS_FACTOR``,
#: ``FIT_MASS_SLACK``, ``FIT_CENTRE_SHIFT``).
FIT_MASS_FACTOR: Final = 2.0
FIT_MASS_SLACK: Final = 1.0
FIT_CENTRE_SHIFT: Final = 0.1


def _identification_refusal(embodiment: Embodiment, calibration: DynamicsCalibration) -> str | None:
    """Why the body does not take what the calibration identified, as a station applies it
    (``sx_embodiment_drivers::Dynamics::calibrated``): links of its description with a mass and
    centre near the design's, and joints with a position of their own. A mimic joint has none:
    its leader's friction is the friction of both."""
    designed = link_inertials(embodiment.urdf_bytes)
    absent = [item.link for item in calibration.links if item.link not in designed]
    if absent:
        return f"it measures links this robot does not have: {_words(absent)}"
    moving = {
        joint.name
        for joint in Kinematics.of(embodiment.urdf_bytes).joints.values()
        if joint.type in ONE_DOF and joint.mimic is None
    }
    unknown = [item.joint for item in calibration.joints if item.joint not in moving]
    if unknown:
        return f"it measures joints that do not move on their own on this robot: {_words(unknown)}"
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
            return (
                f"it makes {item.link} {item.mass:.3g} kg (designed as {mass:.3g} kg) with its"
                f" centre of mass {shift * 100:.3g} cm from the design's, which is not believable"
            )
    return None


def _centre(mass: float, first_moment: Iterable[float]) -> tuple[float, ...]:
    return tuple(value / mass if mass > 0.0 else 0.0 for value in first_moment)


def description_links(urdf: bytes) -> frozenset[str]:
    """Every link of a description."""
    root = ET.fromstring(urdf)
    return frozenset(name for link in root.iter("link") if (name := link.get("name")) is not None)


def frame_refusal(
    embodiment: Embodiment, edge: RigidCalibration, links: Collection[str]
) -> str | None:
    """Why ``edge`` does not hold on a body with ``links``, ``None`` when it does: it joins two
    of them, and a correction corrects exactly this body's description."""
    for name in (edge.parent_frame, edge.child_frame):
        if name not in links:
            return f"this robot has no link {name!r}"
    if (
        edge.reference is RigidReference.DESCRIPTION
        and edge.description_sha256 != embodiment.urdf.sha256
    ):
        return ANOTHER_DESCRIPTION
    return None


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
    if refused := frame_refusal(embodiment, calibration, description_links(embodiment.urdf_bytes)):
        raise InstanceError(refused)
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
    so a joint takes one of the two. A zero that names no motor places none, and
    :func:`resolve` sets it aside."""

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
        elif calibration is not None and calibration.unit is not None:
            units[slot] = calibration.unit
    if motors:
        raise InstanceError(f"motors name joints the body does not drive: {sorted(motors)}")
    return RobotConfiguration.of(
        embodiment.id,
        units,
        (*calibrations, *joints.values()),
        bare.cameras,
    )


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
