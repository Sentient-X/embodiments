"""Each tool a body carries, and how it grips, derived from its description.

A body's **tools** are its grippers (each :class:`~sx_embodiments.parts.GripperSpec` component)
and every arm that carries none (its flange). A tool's :class:`ToolFrame` names the description
frame it is stated in (the gripper's mount frame, or the arm's last link) and its grip: either
:class:`Jaws`, the line its jaws close on, the direction it approaches along and the point its
jaws meet, or :class:`NoJaws` with the reason a closing line does not exist. A closing line is
never guessed: a multi-finger hand, a bare flange, a device whose jaw no source describes, and
jaws the description draws no geometry for each say so.

One rule for every body, from the description's joints and geometry, in the tool's frame. The
geometry is the collision geometry, or the visual geometry of a gripper whose jaws have no
collision geometry:

1. The **jaws** are the links the gripper's joints (its actuated joints and their mimics) move.
   Each joint whose parent the gripper does not move starts one jaw piece (a linkage has
   several), and a piece's side is the sign of its geometry's displacement along the principal
   direction of every jaw vertex's displacement between the joints' two ends. Pieces on both
   sides are **parallel** jaws; pieces on one side are a **single moving** jaw against a fixed
   one.
2. The jaws are **open** at the end where they stand further apart (for a single moving jaw,
   further from the fixed jaw's geometry), and closed at the other.
3. Each side's **fingertip** is its vertex furthest from the mount with the jaws closed, and
   the link carrying it is that side's jaw. The **grasp point** is the gripper's declared
   ``grasp_centre_m``, else the midpoint of the fingertips. Parallel jaws' fingertips must then
   be a **mirrored pair**: equally far out along the approach, their midpoint on the plane
   midway between the closed jaws' pads, each within :data:`_MIRRORED_M`. Two vertices that
   are not are not both fingertips, and the jaws are left undescribed.
4. The **closing line** is the jaws' relative velocity at the grasp point as the gripper opens
   from closed (a fixed jaw stands still): the finger joints' own motion, so a prismatic jaw
   closes along its axis and a revolute one across its hinge. Parallel jaws' line is signed so
   its largest component is positive; a single moving jaw's runs from the fixed jaw to the
   moving one.
5. The **approach** runs from the mount to the grasp point, made normal to the closing line.
6. Where the mount frame is drawn at the fingertips of hinged jaws (the jaws' ends furthest from
   their hinges stand nearer the mount than the hinges do), fingertips and approach are measured
   from the hinges instead of the mount.

``tests/test_tool_frames.py`` holds every body in the registry to this, and parallel jaws'
closing line to the line between their fingertips with the jaws open. Needs the ``render``
extra (NumPy), as the collision geometry does.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from enum import StrEnum
from functools import cached_property
from typing import Final

import numpy as np
import numpy.typing as npt
from sx_contracts.identity import JsonValue

from .collision_proxies import (
    _collision_meshes,  # pyright: ignore[reportPrivateUsage]  # the one mesh source
)
from .compose import Component, ComponentRole
from .embodiment import Embodiment
from .frames import tools as body_tools
from .kinematics import JointType, Kinematics
from .layout import Bounds, Unbounded
from .parts import DeviceSpec, GraspKind, GripperSpec

Vec3 = tuple[float, float, float]
_Floats = npt.NDArray[np.float64]

#: A piece whose displacement along the closing direction is under this share of the largest
#: one moves across the jaws (a linkage's connector), not with either side.
_SIDE_SHARE: Final = 0.1
#: The step, as a share of the joints' range, the jaws' velocity is measured over.
_STEP: Final = 1e-4
#: How far back from a fingertip's furthest point its pad reaches, m.
_PAD_M: Final = 0.005
#: How far two fingertips may be from a mirrored pair, m: along the approach, and their midpoint
#: from the middle plane of the pads. Left and right meshes are cut apart, so not zero.
_MIRRORED_M: Final = 0.001


class JawKind(StrEnum):
    """How a gripper's jaws meet."""

    #: Two jaws move toward each other.
    PARALLEL = "parallel"
    #: One jaw moves against a fixed one.
    SINGLE_MOVING = "single_moving"


class NoJawsReason(StrEnum):
    """Why a tool has no closing line."""

    #: A hand of more than two fingers (``GraspKind.DEXTEROUS``): no one line.
    MULTI_FINGER_HAND = "multi_finger_hand"
    #: An arm the registry mounts no gripper on: a flange closes on nothing.
    BARE_FLANGE = "bare_flange"
    #: A device mounted on an arm whose jaw no source describes.
    DEVICE_UNDESCRIBED = "device_undescribed"
    #: The description draws no geometry on the moving jaws, or none whose fingertips are a
    #: mirrored pair: no fingertip to place.
    JAWS_UNDESCRIBED = "jaws_undescribed"
    #: The gripper's joints move no geometry between their two ends.
    NO_JAW_MOTION = "no_jaw_motion"


@dataclass(frozen=True, slots=True)
class Jaws:
    """A tool whose jaws close on one line; every vector is in the tool's frame."""

    kind: JawKind
    #: Unit; normal to ``approach``.
    closing_axis: Vec3
    #: Unit; from where the jaws attach toward the grasp point.
    approach_axis: Vec3
    grasp_point_m: Vec3


@dataclass(frozen=True, slots=True)
class NoJaws:
    """A tool with no closing line, and why."""

    reason: NoJawsReason
    detail: str


@dataclass(frozen=True, slots=True)
class ToolFrame:
    """One tool of a body: the component it is, the frame it is stated in, and its grip."""

    component: str
    frame: str
    grip: Jaws | NoJaws

    def to_json(self) -> JsonValue:
        grip: dict[str, JsonValue]
        match self.grip:
            case Jaws(kind, closing, approach, point):
                grip = {
                    "jaws": kind.value,
                    "closing_axis": _rounded(closing),
                    "approach_axis": _rounded(approach),
                    "grasp_point_m": _rounded(point),
                }
            case NoJaws(reason, detail):
                grip = {"none": reason.value, "detail": detail}
        return {"component": self.component, "frame": self.frame, "grip": grip}


def tool_frames(embodiment: Embodiment) -> tuple[ToolFrame, ...]:
    """Every tool of ``embodiment``, in component order: each gripper, and each arm carrying
    none."""
    kinematics = Kinematics.of(embodiment.urdf_bytes)
    joints = _resolved_joints(embodiment)
    mounts = {component.instance: component.mount.frame for component in embodiment.components}
    geometry = _Geometry(embodiment)
    tools: list[ToolFrame] = []
    for component, frame in body_tools(embodiment):
        part = component.part
        if isinstance(part, GripperSpec):
            tools.append(_gripper(component, part, kinematics, joints, mounts, geometry))
        else:
            tools.append(_flange(embodiment, component, frame))
    return tuple(tools)


def tool_grips(
    embodiment: Embodiment, points: Mapping[str, str], tools: tuple[ToolFrame, ...] | None = None
) -> dict[str, JsonValue]:
    """Each side's grip as a tool-point check binds it (``tool_points.tool_chain``): the jawed
    tool whose frame the side's tool point rides rigidly with, as its render pack states it. A
    side whose point rides with no jawed tool has none."""
    kinematics = Kinematics.of(embodiment.urdf_bytes)
    jawed = [
        tool
        for tool in (tool_frames(embodiment) if tools is None else tools)
        if isinstance(tool.grip, Jaws)
    ]
    grips: dict[str, JsonValue] = {}
    for side, link in points.items():
        riding = [tool for tool in jawed if kinematics.is_rigid(tool.frame, link)]
        if len(riding) == 1:
            grips[side] = riding[0].to_json()
    return grips


def _flange(embodiment: Embodiment, arm: Component, frame: str) -> ToolFrame:
    """An arm's flange tool: an arm that carries no gripper (:func:`~.frames.tools`)."""
    carried = [
        component
        for component in embodiment.components
        if getattr(component.mount, "parent", None) == arm.instance
        and component.role is ComponentRole.BODY
    ]
    devices = [c.instance for c in carried if isinstance(c.part, DeviceSpec)]
    if devices:
        return ToolFrame(
            arm.instance,
            frame,
            NoJaws(
                NoJawsReason.DEVICE_UNDESCRIBED,
                f"{', '.join(devices)} rides on {arm.instance}; no source describes its jaw",
            ),
        )
    return ToolFrame(
        arm.instance,
        frame,
        NoJaws(NoJawsReason.BARE_FLANGE, f"the registry mounts no gripper on {arm.instance}"),
    )


def _subtree_joints(kinematics: Kinematics, frame: str, boundaries: set[str]) -> set[str]:
    """Every joint below ``frame`` short of another component's mount frame."""
    reachable = {frame}
    scoped: set[str] = set()
    changed = True
    while changed:
        changed = False
        for name, joint in kinematics.joints.items():
            if joint.parent in reachable and joint.parent not in boundaries and name not in scoped:
                scoped.add(name)
                reachable.add(joint.child)
                changed = True
    return scoped


_Meshes = dict[str, list[tuple[_Floats, _Floats]]]


@dataclass(frozen=True)
class _Geometry:
    """A description's meshes by link, each kind read when a gripper first asks for it."""

    embodiment: Embodiment

    @cached_property
    def collision(self) -> _Meshes:
        return _collision_meshes(self.embodiment, self.embodiment.urdf_bytes)

    @cached_property
    def visual(self) -> _Meshes:
        return _collision_meshes(self.embodiment, self.embodiment.urdf_bytes, "visual")

    def of(self, jaws: set[str]) -> _Meshes | None:
        """The meshes that draw ``jaws``: collision, else visual; ``None`` when neither does."""
        if any(self.collision.get(link) for link in jaws):
            return self.collision
        return self.visual if any(self.visual.get(link) for link in jaws) else None


@dataclass(frozen=True, slots=True)
class _Jaw:
    """One gripper's jaws as the rule reads them, in its mount frame."""

    kinematics: Kinematics
    frame: str
    meshes: _Meshes
    kind: JawKind
    #: Each side's links: the first moves along +``direction`` as the jaws open.
    sides: tuple[frozenset[str], ...]
    hand: frozenset[str]
    direction: _Floats
    opened: dict[str, float]
    closed: dict[str, float]

    def pose(self, link: str, positions: dict[str, float]) -> _Floats:
        return np.asarray(
            self.kinematics.pose(self.frame, link, positions), dtype=np.float64
        ).reshape(4, 4)

    def vertices(self, links: frozenset[str], positions: dict[str, float]) -> _Floats:
        points = [
            mesh @ transform[:3, :3].T + transform[:3, 3]
            for link in sorted(links)
            for transform in (self.pose(link, positions),)
            for mesh, _ in self.meshes.get(link, [])
        ]
        return np.vstack(points) if points else np.zeros((0, 3))

    def hinges_behind_tips(self) -> tuple[_Floats, ...] | None:
        """Where each side's closed jaw turns (the middle of its hinges), for a mount frame drawn
        at the fingertips: the jaws' ends furthest from their hinges stand nearer the mount than
        the hinges do. ``None`` for any other mount, and for a jaw that slides: a slide's origin
        may be drawn anywhere along it."""
        found: list[_Floats] = []
        for side in self.sides:
            held = [
                joint
                for joint in self.kinematics.joints.values()
                if joint.child in side and joint.parent not in side
            ]
            if any(joint.type is JointType.PRISMATIC for joint in held):
                return None
            found.append(
                np.mean([self.pose(joint.child, self.closed)[:3, 3] for joint in held], axis=0)
            )
        tips = [
            self.tip(side, self.closed, hinge)[1]
            for side, hinge in zip(self.sides, found, strict=True)
        ]
        nearer = np.linalg.norm(np.mean(tips, axis=0)) < np.linalg.norm(np.mean(found, axis=0))
        return tuple(found) if nearer else None

    def tip(
        self, links: frozenset[str], positions: dict[str, float], attached: _Floats | None = None
    ) -> tuple[str, _Floats]:
        """The jaw's fingertip: its vertex furthest from where it is ``attached`` (the mount
        when ``None``), and the link carrying it."""
        start = np.zeros(3) if attached is None else attached
        best: tuple[str, _Floats, float] | None = None
        for link in sorted(links):
            points = self.vertices(frozenset((link,)), positions)
            if not points.size:
                continue
            far = int(np.argmax(np.linalg.norm(points - start, axis=1)))
            reach = float(np.linalg.norm(points[far] - start))
            if best is None or reach > best[2]:
                best = (link, points[far], reach)
        assert best is not None, "every side carries geometry"
        return best[0], best[1]

    def pad(self, links: frozenset[str], positions: dict[str, float], approach: _Floats) -> _Floats:
        """The centre of the jaw's pad: the middle of the extent of its vertices within
        :data:`_PAD_M` of its furthest out along the approach. An extent's middle does not
        move with how finely one part of the mesh is cut, as the vertices' mean does."""
        points = self.vertices(links, positions)
        out = points @ approach
        end = points[out >= out.max() - _PAD_M]
        return (end.min(axis=0) + end.max(axis=0)) / 2


def _gripper(
    component: Component,
    part: GripperSpec,
    kinematics: Kinematics,
    joints: dict[tuple[str, str], str],
    mounts: dict[str, str],
    geometry: _Geometry,
) -> ToolFrame:
    frame = component.mount.frame
    jaw = _jaw(component, part, kinematics, joints, mounts, geometry)
    if isinstance(jaw, NoJaws):
        return ToolFrame(component.instance, frame, jaw)
    return ToolFrame(component.instance, frame, _grip(part, jaw, jaw.hinges_behind_tips()))


def _grip(part: GripperSpec, jaw: _Jaw, attached: tuple[_Floats, ...] | None) -> Jaws | NoJaws:
    """How the jaws grip, measured from where each side is ``attached``, or from the mount."""
    starts = attached or (np.zeros(3),) * len(jaw.sides)
    tips = [jaw.tip(side, jaw.closed, start) for side, start in zip(jaw.sides, starts, strict=True)]
    if part.grasp_centre_m is not None:
        point = np.asarray(part.grasp_centre_m, dtype=np.float64)
    else:
        point = np.mean([tip for _, tip in tips], axis=0)
    step = {
        name: closed + _STEP * (jaw.opened[name] - closed) for name, closed in jaw.closed.items()
    }

    def velocity(link: str) -> _Floats:
        """How the jaw link carries the grasp point as the jaws open from closed."""
        local = np.linalg.solve(jaw.pose(link, jaw.closed), np.append(point, 1.0))
        return (jaw.pose(link, step) @ local)[:3] - point

    relative = velocity(tips[0][0]) - (
        velocity(tips[1][0]) if jaw.kind is JawKind.PARALLEL else np.zeros(3)
    )
    closing = _unit(relative)
    if jaw.kind is JawKind.PARALLEL and closing[int(np.argmax(np.abs(closing)))] < 0:
        closing = -closing
    along = point - np.mean(starts, axis=0)
    approach = _unit(along - float(along @ closing) * closing)
    if part.grasp_centre_m is None and jaw.kind is JawKind.PARALLEL:
        pads = [jaw.pad(side, jaw.closed, approach) for side in jaw.sides]
        uneven = abs(float((tips[0][1] - tips[1][1]) @ approach))
        aside = abs(float((point - np.mean(pads, axis=0)) @ closing))
        if max(uneven, aside) > _MIRRORED_M:
            return NoJaws(
                NoJawsReason.JAWS_UNDESCRIBED,
                f"the ends of {part.part_id}'s two jaws are not a mirrored pair: "
                f"{uneven * 1e3:.1f} mm apart along the approach, their middle "
                f"{aside * 1e3:.1f} mm from the middle plane of the pads",
            )
    return Jaws(jaw.kind, _vec(closing), _vec(approach), _vec(point))


def _jaw(
    component: Component,
    part: GripperSpec,
    kinematics: Kinematics,
    joints: dict[tuple[str, str], str],
    mounts: dict[str, str],
    geometry: _Geometry,
) -> _Jaw | NoJaws:
    frame = component.mount.frame
    if part.grasp is GraspKind.DEXTEROUS:
        return NoJaws(NoJawsReason.MULTI_FINGER_HAND, f"{part.part_id} is a multi-finger hand")
    scoped = _subtree_joints(kinematics, frame, set(mounts.values()) - {frame})
    actuated = {
        joints[(component.instance, axis.name)]: _range(axis.bounds) for axis in part.layout.axes
    }
    gripper = set(actuated) | {
        _resolve(scoped, mimic.joint_name, component.instance) for mimic in part.mimic_joints
    }
    moving = {
        link
        for link in kinematics.links
        if any(
            joint.name in gripper
            for joint in kinematics._ancestry(link)  # pyright: ignore[reportPrivateUsage]
        )
    }
    meshes = geometry.of(moving)
    if meshes is None:
        return NoJaws(
            NoJawsReason.JAWS_UNDESCRIBED,
            f"the description draws no geometry on {part.part_id}'s jaws",
        )
    tops = sorted(name for name in gripper if kinematics.joints[name].parent not in moving)
    pieces = {top: frozenset(_below(kinematics, kinematics.joints[top].child)) for top in tops}

    def driven(positions: dict[str, float]) -> dict[str, float]:
        """``positions`` with every joint only the part says follows another: a description
        that states the following itself (``<mimic>``) answers for its own."""
        followers = {mimic.joint_name: mimic for mimic in part.mimic_joints}

        def value(local: str) -> float:
            mimic = followers.get(local)
            if mimic is None:
                return positions[joints[(component.instance, local)]]
            return mimic.multiplier * value(mimic.of)

        named = {_resolve(scoped, local, component.instance): local for local in followers}
        return positions | {
            name: value(local)
            for name, local in named.items()
            if kinematics.joints[name].mimic is None
        }

    near = driven({name: min(max(0.0, lo), hi) for name, (lo, hi) in actuated.items()})
    far = driven({name: lo if abs(lo) >= abs(hi) else hi for name, (lo, hi) in actuated.items()})
    hand = frozenset(
        link
        for link in kinematics.links
        if link not in moving
        and _within(kinematics, frame, link)
        and kinematics.is_rigid(frame, link)
    )
    probe = _Jaw(kinematics, frame, meshes, JawKind.PARALLEL, (), hand, np.zeros(3), far, near)
    everything = frozenset(moving)
    moved = probe.vertices(everything, far) - probe.vertices(everything, near)
    if float(np.abs(moved).max()) < 1e-6:
        return NoJaws(NoJawsReason.NO_JAW_MOTION, f"{part.part_id}'s joints move none of its jaws")
    direction = _principal(moved)
    shift = {
        top: float(np.mean((probe.vertices(links, far) - probe.vertices(links, near)) @ direction))
        for top, links in pieces.items()
        if any(meshes.get(link) for link in links)
    }
    largest = max(abs(value) for value in shift.values())
    plus = [top for top, value in shift.items() if value > _SIDE_SHARE * largest]
    minus = [top for top, value in shift.items() if value < -_SIDE_SHARE * largest]
    if not plus:
        plus, minus, direction = minus, plus, -direction
    kind = JawKind.PARALLEL if minus else JawKind.SINGLE_MOVING
    sides = tuple(
        frozenset[str]().union(*(pieces[top] for top in side)) for side in (plus, minus) if side
    )

    def gap(positions: dict[str, float]) -> float:
        first = probe.vertices(sides[0], positions) @ direction
        other = (
            probe.vertices(sides[1], positions) @ direction
            if kind is JawKind.PARALLEL
            else probe.vertices(hand, positions) @ direction
        )
        return abs(float(first.mean()) - (float(other.mean()) if other.size else 0.0))

    opened, closed = (far, near) if gap(far) >= gap(near) else (near, far)
    return _Jaw(kinematics, frame, meshes, kind, sides, hand, direction, opened, closed)


def fingertip_line(embodiment: Embodiment, tool: ToolFrame) -> Vec3 | None:
    """For parallel jaws, the unit line between their fingertips with the jaws open (the
    centre of each side's vertices within :data:`_PAD_M` of its furthest out along the
    approach), made normal to the approach and signed as
    the closing line: the check the derived closing line is held to. ``None`` for any other
    tool."""
    if not isinstance(tool.grip, Jaws) or tool.grip.kind is not JawKind.PARALLEL:
        return None
    component = next(c for c in embodiment.components if c.instance == tool.component)
    part = component.part
    assert isinstance(part, GripperSpec)
    kinematics = Kinematics.of(embodiment.urdf_bytes)
    joints = _resolved_joints(embodiment)
    mounts = {c.instance: c.mount.frame for c in embodiment.components}
    jaw = _jaw(component, part, kinematics, joints, mounts, _Geometry(embodiment))
    assert isinstance(jaw, _Jaw)
    approach = np.asarray(tool.grip.approach_axis)
    first, second = (jaw.pad(side, jaw.opened, approach) for side in jaw.sides)
    line = first - second
    line = _unit(line - float(line @ approach) * approach)
    return _vec(line if float(line @ np.asarray(tool.grip.closing_axis)) >= 0 else -line)


def _resolved_joints(embodiment: Embodiment) -> dict[tuple[str, str], str]:
    """Each component's joint, by its instance and local name, as the description names it."""
    resolved = zip(embodiment.state.coordinates, embodiment.joint_names, strict=True)
    return {(str(c.instance), c.joint_name): name for c, name in resolved}


def _range(bounds: Bounds | Unbounded) -> tuple[float, float]:
    if not isinstance(bounds, Bounds):
        raise TypeError("a gripper's axes are bounded")  # GripperSpec holds it
    return bounds.lower, bounds.upper


def _resolve(scoped: set[str], local: str, instance: str) -> str:
    candidates = [
        name for name in scoped if name == local or name.endswith(("/" + local, "_" + local))
    ]
    if len(candidates) != 1:
        raise ValueError(f"{instance}/{local} needs one joint below its mount; got {candidates}")
    return candidates[0]


def _below(kinematics: Kinematics, link: str) -> set[str]:
    links = {link}
    changed = True
    while changed:
        changed = False
        for joint in kinematics.joints.values():
            if joint.parent in links and joint.child not in links:
                links.add(joint.child)
                changed = True
    return links


def _within(kinematics: Kinematics, frame: str, link: str) -> bool:
    if link == frame:
        return True
    return any(
        joint.parent == frame
        for joint in kinematics._ancestry(link)  # pyright: ignore[reportPrivateUsage]
    )


def _principal(displacements: _Floats) -> _Floats:
    _, vectors = np.linalg.eigh(displacements.T @ displacements)
    axis = vectors[:, -1]
    return axis if axis[int(np.argmax(np.abs(axis)))] > 0 else -axis


def _unit(vector: _Floats) -> _Floats:
    norm = float(np.linalg.norm(vector))
    if norm < 1e-12:
        raise ValueError("a tool axis of no length")
    return vector / norm


def _vec(vector: _Floats) -> Vec3:
    return (float(vector[0]), float(vector[1]), float(vector[2]))


def _rounded(vector: Vec3) -> JsonValue:
    """To nanometres (nano-units of an axis), with no negative zero."""
    return [round(value, 9) + 0.0 for value in vector]


__all__ = [
    "JawKind",
    "Jaws",
    "NoJaws",
    "NoJawsReason",
    "ToolFrame",
    "fingertip_line",
    "tool_frames",
    "tool_grips",
]
