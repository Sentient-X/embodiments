"""Composition: an embodiment is an ordered tuple of part attachments; views are derived.

A registered body is a :class:`~sx_embodiments.mechanical.Build` of modules, and takes its
components from it, so the component graph and the rendered description come from one
declaration. The declared attachment order is the wire order (see
:mod:`sx_embodiments.layout`).
"""

import math
from dataclasses import dataclass, field
from enum import StrEnum
from typing import TYPE_CHECKING

from sx_contracts import Capability, ComponentId

from .assets import PackagedAsset
from .cameras import camera_label
from .collection import CollectionDevice, CollectionDeviceKind, CollectionSetup
from .errors import ComponentGraphError, CompositionError, LayoutError
from .identity import EmbodimentId, EmbodimentKind, EmbodimentName, Lineage, PartId
from .layout import ActuatorBus, BusPort, ChannelKind, StateCoordinate, StateSpace
from .parts import (
    CameraBinding,
    CameraModality,
    CameraSpec,
    ChainSpec,
    ControlRates,
    DeviceSpec,
    ForceTorqueSpec,
    GraspKind,
    GripperSpec,
    InertialSpec,
    Limb,
    MobileBaseSpec,
    Part,
)
from .recorded_streams import RecordedStreams
from .tool_points import ToolPointCheck
from .viewing import Viewing

if TYPE_CHECKING:
    from .mechanical import Build, Module


class ComponentRole(StrEnum):
    BODY = "body"  # contributes channels to the physical body-state vector
    LEADER = "leader"  # teleop input device: identity + assets, zero channels
    SENSOR = "sensor"  # cameras/FT/IMU: zero channels; cameras define the camera-name set


class ComponentKind(StrEnum):
    MANIPULATOR = "manipulator"
    JOINT_GROUP = "joint_group"
    EFFECTOR = "effector"
    MOBILE_BASE = "mobile_base"
    CAMERA = "camera"
    FORCE_TORQUE_SENSOR = "force_torque_sensor"
    INERTIAL_SENSOR = "inertial_sensor"
    DEVICE = "device"


@dataclass(frozen=True, slots=True)
class RootMount:
    frame: str

    def __post_init__(self) -> None:
        if not self.frame.strip():
            raise ComponentGraphError("root mount frame must not be empty")


@dataclass(frozen=True, slots=True)
class MountedOn:
    parent: str
    frame: str

    def __post_init__(self) -> None:
        if not self.parent.strip() or not self.frame.strip():
            raise ComponentGraphError("mounted components require parent and frame")


ComponentMount = RootMount | MountedOn


class MountKind(StrEnum):
    """How a body meets the world — one side of the stance table placement solves over."""

    BOLT_DOWN = "bolt_down"  # bolted flat onto a support surface (benchtop arms)
    FREE_STANDING = "free_standing"  # rests unanchored on a support (tripods, fixtures)
    MOBILE = "mobile"  # drives on the floor; placement adds a facing constraint
    CLAMP_EDGE = "clamp_edge"  # clamps to a support's edge segment


class OperatorSite(StrEnum):
    """Human-body sites a capture device is physically worn at or held by."""

    HEAD = "head"
    LEFT_HAND = "left_hand"
    RIGHT_HAND = "right_hand"


@dataclass(frozen=True, slots=True)
class OperatorMount:
    """Ergonomic attachment of one movable URDF subtree to a human-body site.

    ``root_frame`` is the subtree the viewer may place. ``attachment_frame`` is the
    device frame that coincides with the body site (the gripper handle, not its camera or
    base origin). Keeping both frames makes the body placement a kinematic solve rather
    than a family-name-specific coordinate nudge.
    """

    site: OperatorSite
    root_frame: str
    attachment_frame: str

    def __post_init__(self) -> None:
        if not self.root_frame.strip() or not self.attachment_frame.strip():
            raise ComponentGraphError("operator mount frames must not be empty")


class Direction(StrEnum):
    """An axis direction in a mount frame's xy plane."""

    POS_X = "pos_x"
    NEG_X = "neg_x"
    POS_Y = "pos_y"
    NEG_Y = "neg_y"


@dataclass(frozen=True, slots=True)
class SupportEdge:
    """Where the support a body stands on ends, in the mount frame.

    The edge is the line where the coordinate along ``out`` equals ``at_m`` (for ``neg_x``,
    the line ``x = -at_m``); the support lies on the other side of it and nothing of it lies
    beyond. A body clamped at a table edge facing out from the table has the edge just in front
    of its clamp plate and ``out`` pointing the way it faces, so its arms may reach below the
    table top in front of the edge.
    """

    out: Direction
    at_m: float

    def __post_init__(self) -> None:
        if not math.isfinite(self.at_m):
            raise ComponentGraphError("support edge at_m must be finite")


@dataclass(frozen=True, slots=True)
class BaseMount:
    """How this embodiment's root meets the world: the body's half of a placement.

    ``frame`` names the footprint link in the registered description; the footprint is
    the axis-aligned rectangle ``centre ± half_extents`` in that frame's xy plane
    (measured from the description's collision geometry, not eyeballed);
    ``clearance_m`` is the free margin placement must keep around it. The support is the
    frame's ``z = 0`` plane, solid below; ``edge`` is where it ends, when the body states it
    (a :attr:`MountKind.CLAMP_EDGE` body should); without one it extends past any reach,
    which keeps every link above the support's plane.
    """

    kind: MountKind
    frame: str
    half_extents: tuple[float, float]
    centre: tuple[float, float] = (0.0, 0.0)
    clearance_m: float = 0.0
    edge: SupportEdge | None = None

    def __post_init__(self) -> None:
        if not self.frame.strip():
            raise ComponentGraphError("base mount frame must not be empty")
        if len(self.half_extents) != 2 or any(
            not math.isfinite(value) or value <= 0.0 for value in self.half_extents
        ):
            raise ComponentGraphError("base mount half_extents must be two positive values")
        if len(self.centre) != 2 or any(not math.isfinite(value) for value in self.centre):
            raise ComponentGraphError("base mount centre must contain two finite values")
        if not math.isfinite(self.clearance_m) or self.clearance_m < 0.0:
            raise ComponentGraphError("base mount clearance_m must be finite and non-negative")
        if self.edge is not None and not self._footprint_on_support(self.edge):
            raise ComponentGraphError("base mount footprint extends past its support's edge")

    def _footprint_on_support(self, edge: SupportEdge) -> bool:
        axis = 0 if edge.out in (Direction.POS_X, Direction.NEG_X) else 1
        sign = 1.0 if edge.out in (Direction.POS_X, Direction.POS_Y) else -1.0
        front = sign * self.centre[axis] + self.half_extents[axis]
        return front <= edge.at_m + 1e-9


def _require_limb(part: Part, limb: Limb | None) -> None:
    if isinstance(part, ChainSpec) != (limb is not None):
        raise ComponentGraphError(
            f"{part.part_id}: a chain is mounted as a limb, and only a chain is"
        )


@dataclass(frozen=True, slots=True)
class BodyAttachment:
    """A part contributing channels; a chain says which limb it serves here."""

    part: Part
    limb: Limb | None = None

    def __post_init__(self) -> None:
        _require_limb(self.part, self.limb)


@dataclass(frozen=True, slots=True)
class LeaderAttachment:
    part: Part
    limb: Limb | None = None

    def __post_init__(self) -> None:
        _require_limb(self.part, self.limb)


@dataclass(frozen=True, slots=True)
class SensorAttachment:
    part: CameraSpec | ForceTorqueSpec | InertialSpec


ComponentAttachment = BodyAttachment | LeaderAttachment | SensorAttachment


@dataclass(frozen=True, slots=True)
class Component:
    """One named node; attachment kind owns role and part as one fact."""

    instance: str
    attachment: ComponentAttachment
    mount: ComponentMount

    @property
    def part(self) -> Part:
        return self.attachment.part

    @property
    def role(self) -> ComponentRole:
        if isinstance(self.attachment, BodyAttachment):
            return ComponentRole.BODY
        if isinstance(self.attachment, LeaderAttachment):
            return ComponentRole.LEADER
        return ComponentRole.SENSOR

    @property
    def component_id(self) -> ComponentId:
        return ComponentId(self.instance)

    @property
    def part_id(self) -> PartId:
        return self.part.part_id

    @property
    def limb(self) -> Limb | None:
        attachment = self.attachment
        return None if isinstance(attachment, SensorAttachment) else attachment.limb

    @property
    def kind(self) -> ComponentKind:
        return component_kind(self.part, self.limb)

    @property
    def capabilities(self) -> tuple[Capability, ...]:
        return capabilities_for_part(self.part, self.limb)


def body_component(
    instance: str,
    part: Part,
    mount: ComponentMount,
    limb: Limb | None = None,
) -> Component:
    return Component(
        instance,
        BodyAttachment(part, limb),
        mount,
    )


def leader_component(
    instance: str,
    part: Part,
    mount: ComponentMount,
    limb: Limb | None = None,
) -> Component:
    return Component(
        instance,
        LeaderAttachment(part, limb),
        mount,
    )


def sensor_component(
    instance: str,
    part: CameraSpec | ForceTorqueSpec | InertialSpec,
    mount: ComponentMount,
) -> Component:
    return Component(
        instance,
        SensorAttachment(part),
        mount,
    )


_SENSOR_PARTS = (CameraSpec, ForceTorqueSpec, InertialSpec)
_BODY_PARTS = (ChainSpec, GripperSpec, MobileBaseSpec, DeviceSpec)


@dataclass(frozen=True, slots=True)
class EmbodimentDefinition:
    """Source record used to construct one public ``Embodiment``.

    Package-internal despite the public name: neither it nor the components it holds are
    exported from ``sx_embodiments``, so the only place a definition can be written is the
    ``known/`` registry beside the assets it names. Its components are its build's.
    """

    name: EmbodimentName
    label: str
    kind: EmbodimentKind
    lineage: Lineage
    build: "Build"
    rates: ControlRates | None = None
    extra_assets: tuple[PackagedAsset, ...] = ()
    base_mount: BaseMount | None = None
    operator_mounts: tuple[OperatorMount, ...] = ()
    # Catalog intent can exist before a complete, executable revision. It does
    # not participate in that revision's physical identity or qualify its sensors.
    collection: CollectionSetup | None = None
    #: The identities this body's earlier revisions carried under the current schema. A
    #: recording that names one reads as this revision: the registry answers it with this
    #: body, and Catalog keeps it as an earlier identity of the revision it publishes.
    earlier_revisions: tuple[EmbodimentId, ...] = ()
    #: What a viewer needs beside the description (`sx_embodiments.viewing`): like
    #: ``collection``, outside the revision's identity, so correcting it moves no id.
    viewing: Viewing = field(default_factory=Viewing)
    #: Which recorded device stream is which of this body's sites, coordinates and cameras
    #: (`sx_embodiments.recorded_streams`), outside the revision's identity like ``viewing``;
    #: the registry test resolves them against the built body.
    recorded_streams: RecordedStreams = field(default_factory=RecordedStreams)
    #: Which way the body faces: its front, along its description's root link, whose z is up
    #: (`sx_embodiments.frames.root_axes`). ``POS_X`` is a ROS REP-103 base; a root whose x
    #: points to the body's right faces ``POS_Y``. Never assumed: a body that declares none
    #: has no facing, and ``tests/test_frames.py`` holds every registered body to declare one
    #: its geometry agrees with. Outside the revision's identity like ``viewing``.
    front: Direction | None = None
    #: Who checked this body's tool points on its hardware (`sx_embodiments.tool_points`).
    #: Without it, its render pack offers the derived tool points only as candidates and
    #: nothing drives them. Outside the revision's identity like ``front``.
    tool_points_checked: ToolPointCheck | None = None
    #: The body's own hands as tools an arm takes: each gripper component's instance and the
    #: module that carries the same hand (`sx_embodiments.composition.hand_tools`). Outside the
    #: revision's identity like ``front``.
    hand_tools: "tuple[tuple[str, Module], ...]" = ()
    attachments: tuple[Component, ...] = field(init=False)

    def __post_init__(self) -> None:
        name = str(self.name)
        if not name.strip():
            raise CompositionError(name, "embodiment name must not be empty")
        if not self.label.strip():
            raise CompositionError(name, "label must not be empty")
        if not self.lineage.family.strip():
            raise CompositionError(name, "family must not be empty")
        components = self.build.components()
        validate_components(name, self.kind, components)
        validate_operator_mounts(name, self.kind, self.operator_mounts)
        owned = {str(component.component_id) for component in components}
        if unknown := sorted(
            item.component
            for item in self.recorded_streams.coordinates
            if item.component not in owned
        ):
            raise CompositionError(name, f"recorded coordinates name no component: {unknown}")
        grippers = {
            component.instance
            for component in components
            if isinstance(component.part, GripperSpec)
        }
        declared = [instance for instance, _ in self.hand_tools]
        if len(set(declared)) != len(declared) or not grippers.issuperset(declared):
            raise CompositionError(
                name, f"hand tools name each gripper at most once; these name {declared}"
            )
        object.__setattr__(self, "attachments", components)

    def body_attachments(self) -> tuple[Component, ...]:
        return tuple(a for a in self.attachments if a.role is ComponentRole.BODY)

    @property
    def collection_devices(self) -> tuple[CollectionDevice, ...]:
        """Documented extra devices plus cameras already defined by the component graph."""
        if self.collection is None:
            return ()
        return self.collection.devices + tuple(
            CollectionDevice(
                kind=CollectionDeviceKind.CAMERA,
                label=camera_label(part.model),
                quantity=1,
                placement=str(component.component_id).replace("_", " "),
                details=f"{part.modality.value.upper()} camera. Optics are "
                f"{part.optics.authority.value.replace('_', ' ')}; recording settings "
                "and per-unit calibration must come from the actual recording.",
                source=part.optics.source,
            )
            for component in self.attachments
            if isinstance((part := component.part), CameraSpec)
        )

    def layout_declared(self) -> bool:
        """False when any body part's channel contribution is unknown (a DeviceSpec)."""
        return not any(isinstance(a.part, DeviceSpec) for a in self.body_attachments())


def validate_components(name: str, kind: EmbodimentKind, components: tuple[Component, ...]) -> None:
    """Validate one topologically ordered component graph."""
    if not components:
        raise CompositionError(name, "an embodiment needs at least one component")
    seen: set[str] = set()
    for component in components:
        if not component.instance.strip():
            raise CompositionError(name, "component names must not be empty")
        if component.instance in seen:
            raise CompositionError(name, f"duplicate component name {component.instance!r}")
        parent = component.mount.parent if isinstance(component.mount, MountedOn) else None
        if parent is not None and parent not in seen:
            raise CompositionError(
                name,
                f"{component.instance!r} mounts on {parent!r}, which is not declared "
                "before it (components are topologically ordered by declaration)",
            )
        seen.add(component.instance)
        if isinstance(component.part, _SENSOR_PARTS) and not isinstance(
            component.attachment, SensorAttachment
        ):
            raise CompositionError(
                name,
                f"{component.instance!r}: sensor parts need sensor attachment",
            )
        if not isinstance(component.part, _SENSOR_PARTS) and isinstance(
            component.attachment, SensorAttachment
        ):
            raise CompositionError(
                name, f"{component.instance!r}: non-sensor parts cannot use sensor attachment"
            )
    leaders = [component for component in components if component.role is ComponentRole.LEADER]
    if kind is not EmbodimentKind.TELEOP_STATION and leaders:
        raise CompositionError(name, f"{kind.value} embodiments cannot have leaders")
    if kind is EmbodimentKind.TELEOP_STATION:
        if not leaders:
            raise CompositionError(name, "a teleop station needs at least one leader")
        if not any(component.role is ComponentRole.BODY for component in components):
            raise CompositionError(name, "a teleop station needs a follower body")
    if kind is EmbodimentKind.ROBOT and not any(
        component.role is ComponentRole.BODY for component in components
    ):
        raise CompositionError(name, "a robot needs at least one body component")
    _validate_actuator_addresses(name, components)


def _validate_actuator_addresses(name: str, components: tuple[Component, ...]) -> None:
    """One mounted assembly is one physical daisy chain per port: its bus addresses are unique.

    Separately rooted assemblies (each bimanual side on its own root) are separate
    chains and may reuse addresses; an arm and the jaw mounted on it share one chain
    and may not. This is the authoring-time half of the drivability promise — the
    driver derives the same trees at connect time.
    """

    roots: dict[str, str] = {}
    addresses: dict[tuple[str, ActuatorBus, BusPort, int], str] = {}
    for component in components:
        mount = component.mount
        roots[component.instance] = (
            component.instance if not isinstance(mount, MountedOn) else roots[mount.parent]
        )
        part = component.part
        if not isinstance(part, ChainSpec | GripperSpec | MobileBaseSpec):
            continue
        for axis in part.layout.axes:
            if axis.actuator is None:
                continue
            key = (
                roots[component.instance],
                axis.actuator.bus,
                axis.actuator.bus_port,
                axis.actuator.bus_id,
            )
            holder = f"{component.instance}/{axis.name}"
            if key in addresses:
                raise CompositionError(
                    name,
                    f"actuator bus id {axis.actuator.bus_id} on {axis.actuator.bus.value!r}"
                    f" drives both {addresses[key]!r} and {holder!r} within one mounted"
                    " chain",
                )
            addresses[key] = holder


def validate_operator_mounts(
    name: str,
    kind: EmbodimentKind,
    mounts: tuple[OperatorMount, ...],
) -> None:
    # A composed robot may include worn or held input devices. Its overall
    # category does not erase those devices' physical attachment facts.
    sites = tuple(mount.site for mount in mounts)
    if len(set(sites)) != len(sites):
        raise CompositionError(name, "operator body sites must be unique")


def state_space(name: str, components: tuple[Component, ...]) -> StateSpace:
    """Derive ordered physical coordinates independent of session role."""
    physical = tuple(
        component
        for component in components
        if isinstance(component.part, ChainSpec | GripperSpec | MobileBaseSpec)
    )
    coordinates: list[StateCoordinate] = []
    for attachment in physical:
        part = attachment.part
        if isinstance(part, ChainSpec):
            kind = ChannelKind.ARM_JOINT if attachment.limb is Limb.ARM else ChannelKind.BODY_JOINT
        elif isinstance(part, GripperSpec):
            kind = ChannelKind.GRIPPER
        elif isinstance(part, MobileBaseSpec):
            kind = ChannelKind.BASE
        else:  # pragma: no cover - narrowed above
            raise LayoutError(name, f"unlayoutable part {part!r}")
        coordinates.extend(
            StateCoordinate(
                instance=attachment.component_id,
                part_id=part.part_id,
                axis=axis,
                kind=kind,
            )
            for axis in part.layout.axes
        )
    return StateSpace(coordinates=tuple(coordinates))


def camera_bindings(components: tuple[Component, ...]) -> tuple[CameraBinding, ...]:
    """Camera instances in declared order: the embodiment's canonical stream-name set."""
    return tuple(
        CameraBinding(
            name=a.instance,
            camera=a.part,
            mount=a.mount,
        )
        for a in components
        if isinstance(a.part, CameraSpec)
    )


def capabilities_for_part(part: object, limb: Limb | None = None) -> tuple[Capability, ...]:
    if isinstance(part, ChainSpec):
        return (Capability.SPATIAL_MOTION_SE3,) if limb is Limb.ARM else ()
    if isinstance(part, GripperSpec):
        return (
            Capability.SPATIAL_MOTION_SE3,
            Capability.GRASP,
            Capability.GRASP_DEXTEROUS
            if part.grasp is GraspKind.DEXTEROUS
            else Capability.GRASP_PARALLEL,
        )
    if isinstance(part, MobileBaseSpec):
        return (Capability.PLANAR_MOTION_SE2, Capability.LOCOMOTION_PLANAR)
    if isinstance(part, CameraSpec):
        if part.modality is CameraModality.RGB:
            return (Capability.SENSING_RGB,)
        if part.modality is CameraModality.DEPTH:
            return (Capability.SENSING_DEPTH,)
        if part.modality is CameraModality.INFRARED:
            # An infrared imager is neither colour nor depth; no capability names it yet.
            return ()
        return (Capability.SENSING_RGB, Capability.SENSING_DEPTH)
    if isinstance(part, ForceTorqueSpec):
        return (Capability.SENSING_FORCE_TORQUE,)
    return ()


def component_kind(part: object, limb: Limb | None = None) -> ComponentKind:
    if isinstance(part, ChainSpec):
        return ComponentKind.MANIPULATOR if limb is Limb.ARM else ComponentKind.JOINT_GROUP
    if isinstance(part, GripperSpec):
        return ComponentKind.EFFECTOR
    if isinstance(part, MobileBaseSpec):
        return ComponentKind.MOBILE_BASE
    if isinstance(part, CameraSpec):
        return ComponentKind.CAMERA
    if isinstance(part, ForceTorqueSpec):
        return ComponentKind.FORCE_TORQUE_SENSOR
    if isinstance(part, InertialSpec):
        return ComponentKind.INERTIAL_SENSOR
    if isinstance(part, DeviceSpec):
        return ComponentKind.DEVICE
    raise ComponentGraphError(f"unsupported embodiment part {part!r}")
