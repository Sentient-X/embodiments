"""What a program addresses on any body: its hands, where it looks, and its joint groups.

A program that teleoperates, retargets, calibrates or infers on a body asks the same things of
it whatever it is: which tools it has and on which side, which joints carry each, how a tool
opens, which cameras ride on a tool, which cameras look where the body looks and which joints
turn them. :func:`anatomy` answers all of them for every body (a registered robot, a handheld
rig, a headset, a composition of any of them) from the component graph and the description, so
no program reads a link's name (``left_gripper_tcp``, ``quest_left_controller``) or lists a
body's joints itself.

* A :class:`Hand` is one tool (:mod:`~sx_embodiments.tool_frames`): a gripper, or an arm that
  carries none. It is named by the side of the body it is on (``left``, ``right``) where the
  body places two tools on its sides, else by its component. Its ``joints`` are the movable
  joints between the root and the tool, in order: a torso two arms share is in both. A hand
  with no joints an actuator moves is ``held``: a person carries it, and ``tracked`` is the
  frame the tracked device holds (the body's operator mount).
* A :class:`Gaze` is the cameras that ride on no hand and are turned together (a stereo
  head's two eyes are one gaze), with the joints that turn them. One with joints is where
  active perception acts. A camera nothing turns and nobody wears is a fixed view of the
  scene, a gaze of its own.
* ``groups`` are each component's description joints in state order, and ``ready`` a
  position for every joint that has one: its chain's declared work-ready position, else the
  position nearest zero inside its limits.

Everything here is the design: a unit's measured mounts and zeros are its instance's
(:meth:`sx_embodiments.instance.ResolvedInstance.kinematics`), and whether a tool point was
checked on hardware is :mod:`~sx_embodiments.tool_points`'. Needs the ``render`` extra, as the
tool frames it reads do.
"""

from __future__ import annotations

import functools
import math
from collections.abc import Mapping
from dataclasses import dataclass
from types import MappingProxyType
from typing import Final

from sx_contracts.identity import JsonValue
from sx_geometry.frames import Direction

from .compose import ComponentRole
from .embodiment import Embodiment
from .errors import EmbodimentError, GripperKinematicsError, UnknownEmbodimentError
from .frames import FrameDeclarationError, sides
from .identity import EmbodimentId
from .kinematics import JointType, Kinematics, KinematicsError, Transform, compose
from .known import facing
from .layout import Bounds
from .parts import CameraSpec, ChainSpec, GripperSpec, Limb
from .tool_frames import Jaws, ToolFrame, tool_frames

ANATOMY_SCHEMA: Final = "sx.anatomy/v1"
#: A tool point is a link whose origin lies within this of its tool's grasp point, metres.
TOOL_POINT_M: Final = 0.01
_MOVABLE: Final = frozenset({JointType.REVOLUTE, JointType.CONTINUOUS, JointType.PRISMATIC})
_FREE: Final = frozenset({JointType.FLOATING, JointType.PLANAR})


class AnatomyError(EmbodimentError):
    """A body has no such hand or gaze, or one cannot answer what was asked of it."""


@dataclass(frozen=True, slots=True)
class Hand:
    """One tool of a body and everything that carries it."""

    #: ``left`` or ``right`` where the body places two tools on its sides, else the tool's
    #: component instance.
    name: str
    side: Direction | None
    tool: ToolFrame
    #: The link at the tool's grasp point, where one marks it; a pose target's frame.
    point: str | None
    #: The arm chain that carries the tool; ``None`` for a tool a person holds.
    arm: str | None
    #: The link the hand hangs from: its arm's mount frame, or the frame a viewer places.
    base: str
    #: Every movable joint between the root and the tool, root first.
    joints: tuple[str, ...]
    #: The gripper's own description joints, in state order; none for a bare flange.
    drive: tuple[str, ...]
    gripper: GripperSpec | None
    #: The cameras that ride on this hand, by name.
    views: tuple[str, ...]
    #: The frame a person's tracked device holds, for a hand that is held.
    tracked: str | None
    #: A person carries it: an operator mount holds it, or a free joint lies between the root
    #: and the tool, so no joint position places it.
    held: bool
    #: The grasp frame as a pose in :attr:`frame`: origin at the grasp point, ``x`` along the
    #: approach, ``y`` along the line the jaws close on. It means the same on every jawed hand,
    #: so two hands whose tool frames differ correspond by it. ``None`` for a tool with no jaws.
    grasp: Transform | None = None

    @property
    def frame(self) -> str:
        """The frame a pose of this hand is stated in: its tool point, else its tool frame."""
        return self.point or self.tool.frame

    @property
    def travel_m(self) -> tuple[float, float] | None:
        """The opening this hand declares, closed then open, metres; ``None`` when its
        drive-to-opening relation is not declared."""
        gripper = self.gripper
        if gripper is None or len(self.drive) != 1:
            return None
        bounds = gripper.layout.axes[0].bounds
        if not isinstance(bounds, Bounds):
            return None
        try:
            ends = (
                gripper.aperture_from_drive(bounds.lower),
                gripper.aperture_from_drive(bounds.upper),
            )
        except GripperKinematicsError:
            return None
        return min(ends), max(ends)

    def aperture(self, positions: Mapping[str, float]) -> float | None:
        """The opening at ``positions``, metres; ``None`` when undeclared or unmeasured."""
        if self.gripper is None or self.travel_m is None or self.drive[0] not in positions:
            return None
        return self.gripper.aperture_from_drive(positions[self.drive[0]])

    def drive_at(self, aperture_m: float) -> Mapping[str, float]:
        """The drive joint position that opens the hand ``aperture_m``."""
        if self.gripper is None or self.travel_m is None:
            raise AnatomyError(f"hand {self.name!r} declares no drive-to-opening relation")
        return {self.drive[0]: self.gripper.drive_from_aperture(aperture_m)}

    def to_json(self) -> JsonValue:
        travel = self.travel_m
        return {
            "name": self.name,
            "side": None if self.side is None else self.side.value,
            "component": self.tool.component,
            "tool_frame": self.tool.frame,
            "point": self.point,
            "arm": self.arm,
            "base": self.base,
            "joints": list(self.joints),
            "drive": list(self.drive),
            "travel_m": None if travel is None else list(travel),
            "views": list(self.views),
            "tracked": self.tracked,
            "held": self.held,
            "grasp": None if self.grasp is None else list(self.grasp),
        }


@dataclass(frozen=True, slots=True)
class Gaze:
    """Cameras that stand rigidly together on no hand, and the joints that turn them."""

    #: The component that owns the last joint turning the cameras (a neck, or the torso whose
    #: chain ends in the head's joints), else the first camera.
    name: str
    #: The cameras, by name, and each one's optical frame (z along the view).
    views: tuple[str, ...]
    frames: tuple[str, ...]
    #: Every movable joint between the root and the cameras, root first; none for a fixed view.
    joints: tuple[str, ...]
    #: The frame a person's tracked device holds, for a head that is worn.
    tracked: str | None
    held: bool

    @property
    def active(self) -> bool:
        """Something turns these cameras: a joint, or the person wearing them."""
        return bool(self.joints) or self.held

    def ray(
        self,
        kinematics: Kinematics,
        positions: Mapping[str, float] | None = None,
        frame: str | None = None,
    ) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
        """Where the cameras look from and along, in ``frame`` (the root when ``None``): the
        middle of their optical centres and their mean optical axis, a unit vector."""
        placed = [
            kinematics.pose(frame or kinematics.root, view, positions) for view in self.frames
        ]
        count = float(len(placed))
        origin = _mean(placed, 3, count)
        axis = _mean(placed, 2, count)
        # Added in order: ``sum`` compensates its rounding on some interpreters, and a recorded
        # look point must come out the same number wherever it is read.
        norm = math.sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2])
        if norm < 1e-9:
            raise AnatomyError(f"gaze {self.name!r}: its cameras look in opposing directions")
        return origin, (axis[0] / norm, axis[1] / norm, axis[2] / norm)

    def to_json(self) -> JsonValue:
        return {
            "name": self.name,
            "views": list(self.views),
            "frames": list(self.frames),
            "joints": list(self.joints),
            "tracked": self.tracked,
            "held": self.held,
        }


def _mean(placed: list[Transform], column: int, count: float) -> tuple[float, float, float]:
    return (
        sum(pose[column] for pose in placed) / count,
        sum(pose[4 + column] for pose in placed) / count,
        sum(pose[8 + column] for pose in placed) / count,
    )


@dataclass(frozen=True, slots=True, eq=False)
class Anatomy:
    """One body's hands, gazes, joint groups and work-ready pose."""

    embodiment: EmbodimentId
    root: str
    hands: tuple[Hand, ...]
    gazes: tuple[Gaze, ...]
    #: Each component's description joints, in state order.
    groups: Mapping[str, tuple[str, ...]]
    #: A position for every one-dof joint: the declared work-ready one, else the one nearest
    #: zero inside its limits. Total, so a program never fills a gap itself.
    ready: Mapping[str, float]

    def hand(self, name: str) -> Hand:
        found = next((hand for hand in self.hands if hand.name == name), None)
        if found is None:
            offered = ", ".join(hand.name for hand in self.hands) or "none"
            raise AnatomyError(f"the body has no hand {name!r}; it has {offered}")
        return found

    @property
    def gaze(self) -> Gaze | None:
        """Where the body looks: its one gaze something turns, else its only gaze; ``None``
        for a body with no camera off its hands, or with several and no single one that
        turns."""
        active = [gaze for gaze in self.gazes if gaze.active]
        if len(active) == 1:
            return active[0]
        if not active and len(self.gazes) == 1:
            return self.gazes[0]
        return None

    def to_json(self) -> dict[str, JsonValue]:
        return {
            "schema": ANATOMY_SCHEMA,
            "embodiment": str(self.embodiment),
            "root": self.root,
            "hands": [hand.to_json() for hand in self.hands],
            "gazes": [gaze.to_json() for gaze in self.gazes],
            "groups": {name: list(joints) for name, joints in self.groups.items()},
            "ready": dict(self.ready),
        }


def tool_point(kinematics: Kinematics, tool: ToolFrame) -> str | None:
    """The link riding rigidly with a tool's frame whose origin lies nearest its grasp point,
    within :data:`TOOL_POINT_M`; ``None`` for a tool without jaws or whose grasp point no
    link marks. Nothing is read from a link's name."""
    if not isinstance(tool.grip, Jaws):
        return None
    point = tool.grip.grasp_point_m
    nearest: tuple[float, str] | None = None
    for link in sorted(kinematics.links):
        if not kinematics.is_rigid(tool.frame, link):
            continue
        pose = kinematics.pose(tool.frame, link)
        distance = math.dist((pose[3], pose[7], pose[11]), point)
        if nearest is None or (distance, link) < nearest:
            nearest = (distance, link)
    if nearest is None or nearest[0] > TOOL_POINT_M:
        return None
    return nearest[1]


def ready_pose(embodiment: Embodiment) -> dict[str, float]:
    """The body's work-ready pose by description joint name: each chain's declared ``ready``;
    a chain declaring none is absent."""
    parts = {component.component_id: component.part for component in embodiment.components}
    ready: dict[str, float] = {}
    for coordinate, name in zip(embodiment.state.coordinates, embodiment.joint_names, strict=True):
        part = parts.get(coordinate.instance)
        if isinstance(part, ChainSpec) and part.ready is not None:
            ready[name] = part.ready[part.joint_names.index(coordinate.joint_name)]
    return ready


def _lineage(kinematics: Kinematics, link: str) -> list[str]:
    found = [link]
    while (joint := kinematics.parent_joint.get(link)) is not None:
        link = kinematics.joints[joint].parent
        found.append(link)
    return found


def _carried(kinematics: Kinematics, root: str, frame: str) -> tuple[tuple[str, ...], bool]:
    """The independent movable joints from ``root`` down to ``frame``, and whether a free
    joint lies among them."""
    _, down = kinematics.path(root, frame)
    joints: list[str] = []
    for joint in down:
        if joint.type not in _MOVABLE:
            continue
        leader = joint
        while leader.mimic is not None:
            leader = kinematics.joints[leader.mimic.leader]
        if leader.name not in joints:
            joints.append(leader.name)
    return tuple(joints), any(joint.type in _FREE for joint in down)


def anatomy(embodiment: Embodiment) -> Anatomy:
    """``embodiment``'s anatomy, derived once per body id and per facing."""
    try:
        front = facing(embodiment)
    except UnknownEmbodimentError:
        front = None
    return _anatomy(embodiment.id, front, _Body(embodiment))


@dataclass(frozen=True, slots=True, eq=False)
class _Body:
    """The body behind a cached derivation: equal and hashed as one, since the id and the
    facing beside it are the whole key."""

    embodiment: Embodiment

    def __eq__(self, other: object) -> bool:
        return isinstance(other, _Body)

    def __hash__(self) -> int:
        return 0


@functools.lru_cache(maxsize=64)
def _anatomy(identity: EmbodimentId, front: object, body: _Body) -> Anatomy:
    embodiment = body.embodiment
    kinematics = Kinematics.of(embodiment.urdf_bytes)
    root = kinematics.root
    owner: dict[str, str] = {}
    groups: dict[str, list[str]] = {}
    for coordinate, joint in zip(embodiment.state.coordinates, embodiment.joint_names, strict=True):
        owner[joint] = str(coordinate.instance)
        groups.setdefault(str(coordinate.instance), []).append(joint)
    components = {component.instance: component for component in embodiment.components}
    tools = tool_frames(embodiment)
    try:
        placed = sides(embodiment, [tool.frame for tool in tools])
    except (FrameDeclarationError, UnknownEmbodimentError):
        placed = {}  # a body that declares no front places no tool on a side
    sided = [placed.get(tool.frame) for tool in tools]

    mounts = {mount.root_frame: mount.attachment_frame for mount in embodiment.operator_mounts}

    def mount_of(frame: str) -> tuple[str, str] | None:
        """The operator mount that carries ``frame``: the nearest one above it."""
        for link in _lineage(kinematics, frame):
            if link in mounts:
                return link, mounts[link]
        return None

    cameras = [
        component
        for component in embodiment.components
        if component.role is ComponentRole.SENSOR and isinstance(component.part, CameraSpec)
    ]
    camera_joints = {
        camera.instance: _carried(kinematics, root, camera.mount.frame) for camera in cameras
    }
    taken: set[str] = set()
    hands: list[Hand] = []
    for tool, side in zip(tools, sided, strict=True):
        joints, held = _carried(kinematics, root, tool.frame)
        arms = [
            owner[joint]
            for joint in joints
            if joint in owner
            and isinstance(components[owner[joint]].part, ChainSpec)
            and components[owner[joint]].limb is Limb.ARM
        ]
        component = components[tool.component]
        arm = (
            tool.component
            if not isinstance(component.part, GripperSpec)
            else (arms[-1] if arms else None)
        )
        mount = mount_of(tool.frame)
        base = (
            components[arm].mount.frame
            if arm is not None
            else (mount[0] if mount is not None else tool.frame)
        )
        own = {tool.component, arm}
        views: list[str] = []
        for camera in cameras:
            if camera.instance in taken:
                continue
            riding = any(owner.get(joint) in own for joint in camera_joints[camera.instance][0])
            # A tool that nothing moves stands rigidly with every fixed camera of the scene:
            # only a tool that moves, or that a person carries, takes the cameras fixed to it.
            moves = bool(joints) or held or mount is not None
            carried = (
                not riding
                and moves
                and (
                    kinematics.is_rigid(tool.frame, camera.mount.frame)
                    or (arm is None and base in _lineage(kinematics, camera.mount.frame))
                )
            )
            if riding or carried:
                views.append(camera.instance)
                taken.add(camera.instance)
        gripper = component.part if isinstance(component.part, GripperSpec) else None
        name = side.value if side is not None and sided.count(side) == 1 else tool.component
        drive = tuple(groups.get(tool.component, ())) if gripper is not None else ()
        hands.append(
            Hand(
                name=name,
                side=side,
                tool=tool,
                point=tool_point(kinematics, tool),
                arm=arm,
                base=base,
                joints=joints,
                drive=drive,
                gripper=gripper,
                views=tuple(views),
                tracked=None if mount is None else mount[1],
                held=held or mount is not None,
                grasp=_grasp(kinematics, tool, tool_point(kinematics, tool) or tool.frame, drive),
            )
        )
    gazes: list[Gaze] = []
    grouped: list[list[str]] = []
    for camera in cameras:
        if camera.instance in taken:
            continue
        joints, held = camera_joints[camera.instance]
        # Cameras nothing turns and nobody wears are each a fixed view, however far apart
        # they stand; the ones something turns together are one gaze.
        turns = bool(joints) or held or mount_of(camera.mount.frame) is not None
        for group in grouped:
            if turns and kinematics.is_rigid(components[group[0]].mount.frame, camera.mount.frame):
                group.append(camera.instance)
                break
        else:
            grouped.append([camera.instance])
    for group in grouped:
        joints, held = camera_joints[group[0]]
        mount = mount_of(components[group[0]].mount.frame)
        turned = [owner[joint] for joint in joints if joint in owner]
        gazes.append(
            Gaze(
                name=turned[-1] if turned else group[0],
                views=tuple(group),
                frames=tuple(components[name].mount.frame for name in group),
                joints=joints,
                tracked=None if mount is None else mount[1],
                held=held or mount is not None,
            )
        )
    names = [hand.name for hand in hands]
    if len(set(names)) != len(names):
        raise AnatomyError(f"{embodiment.name}: two hands are named alike: {sorted(names)}")
    return Anatomy(
        identity,
        root,
        tuple(hands),
        tuple(gazes),
        MappingProxyType({name: tuple(joints) for name, joints in groups.items()}),
        MappingProxyType(_ready(embodiment, kinematics)),
    )


def _cross(
    a: tuple[float, float, float], b: tuple[float, float, float]
) -> tuple[float, float, float]:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _hinge(
    kinematics: Kinematics, frame: str, drive: tuple[str, ...]
) -> tuple[float, float, float] | None:
    """The axis the jaws turn about, in ``frame``: the first of the ``drive`` joints that is a
    hinge fixed in it. ``None`` for jaws that slide."""
    for name in drive:
        joint = kinematics.joints[name]
        if joint.type not in (JointType.REVOLUTE, JointType.CONTINUOUS):
            continue
        if not kinematics.is_rigid(frame, joint.parent):
            continue
        at, axis = compose(kinematics.pose(frame, joint.parent), joint.origin), joint.axis
        return (
            at[0] * axis[0] + at[1] * axis[1] + at[2] * axis[2],
            at[4] * axis[0] + at[5] * axis[1] + at[6] * axis[2],
            at[8] * axis[0] + at[9] * axis[1] + at[10] * axis[2],
        )
    return None


def _grasp(
    kinematics: Kinematics, tool: ToolFrame, frame: str, drive: tuple[str, ...]
) -> Transform | None:
    """The grasp frame of a jawed tool, as a pose in ``frame``: its origin at the grasp point,
    ``x`` along the approach, ``y`` along the line the jaws close on, ``z`` completing them.
    Every jawed hand has one and it means the same on each, so two hands with different tool
    frames correspond by it. ``None`` for a tool with no jaws.

    The tool's approach runs from its mount to the grasp point, and a mount can stand beside the
    plane its jaws swing in. Jaws that turn on a hinge (one of the ``drive`` joints) say where
    that plane is: ``z`` is then the hinge, made normal to ``y``, and ``x`` lies in the plane."""
    grip = tool.grip
    if not isinstance(grip, Jaws):
        return None
    x, y = grip.approach_axis, grip.closing_axis
    z = _cross(x, y)
    hinge = _hinge(kinematics, tool.frame, drive)
    if hinge is not None:
        along = math.sumprod(hinge, y)
        across = (hinge[0] - along * y[0], hinge[1] - along * y[1], hinge[2] - along * y[2])
        scale = math.copysign(1.0 / math.hypot(*across), math.sumprod(across, z))
        z = (across[0] * scale, across[1] * scale, across[2] * scale)
        x = _cross(y, z)
    p = grip.grasp_point_m
    in_tool: Transform = (
        x[0], y[0], z[0], p[0],
        x[1], y[1], z[1], p[1],
        x[2], y[2], z[2], p[2],
        0.0, 0.0, 0.0, 1.0,
    )  # fmt: skip
    try:
        return compose(kinematics.pose(frame, tool.frame), in_tool)
    except KinematicsError:
        return None  # a joint lies between the pose frame and the tool frame


def _ready(embodiment: Embodiment, kinematics: Kinematics) -> dict[str, float]:
    """A position for every joint that has one: the chain's declared work-ready position,
    else the position nearest zero inside the joint's limits."""
    declared = ready_pose(embodiment)
    out: dict[str, float] = {}
    for name in kinematics.independent:
        joint = kinematics.joints[name]
        if joint.type not in (JointType.REVOLUTE, JointType.CONTINUOUS, JointType.PRISMATIC):
            continue  # a free placement: a person or the floor holds it, no position does
        if name in declared:
            out[name] = declared[name]
            continue
        limit = joint.limit
        lower = -math.inf if limit is None or limit.lower is None else limit.lower
        upper = math.inf if limit is None or limit.upper is None else limit.upper
        out[name] = min(max(0.0, lower), upper)
    return out
