"""A body where a planner may move it: its tree in the scene, and the placement its answer is.

    scene = Scene.of(embodiments["yor"], within_m=1.0)
    scene.description                          # the body's tree, its base's joints above it
    scene.placed(stood, at_s, path)            # where an answer puts the body

A base that drives puts its body anywhere on the floor: two shifts and a turn about the
vertical. In the scene those are three joints above that body's own root (:attr:`Scene.drives`),
so whatever plans over a body's joints plans over its base with them. In a composed cell only
what the base carries goes with it: a member that drives has the three joints above its own
root, and every other member keeps its place in the cell.

A planner answers with where the scene's root stands and where those joints go. The package
states the same fact as a :class:`~sx_embodiments.composition.PlacedEmbodiment` and the path it
drives; :meth:`Scene.placed` and :meth:`Scene.stood` turn each into the other.

The description is for planning in a scene. It is not the body: the joints are no motors of
it, and its id, state and registered description stay as they are.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, replace
from types import MappingProxyType
from typing import Final
from xml.etree import ElementTree as ET

from .compose import MountKind
from .composition import FRAME_SEPARATOR, PlacedEmbodiment, Waypoint
from .embodiment import Embodiment
from .errors import CompositionError
from .kinematics import Kinematics, Transform, compose, from_xyz_rpy, invert, rpy_of

#: The link a driving base's joints start from; its joints are named under it.
SCENE: Final = "scene"
#: Two places nearer than this, metres and radians, are one.
_SAME: Final = 1e-6

#: Where a planner stands the scene's root: ``root_from_scene``, a turn about the vertical in
#: radians and a shift in metres.
type Stood = tuple[float, tuple[float, float, float]]
#: Where a base is on the floor: ``x`` and ``y`` in metres, and its heading in radians.
type Floor = tuple[float, float, float]
#: Placements by name: a body under its own, a cell's members under theirs.
type Placements = Mapping[str, PlacedEmbodiment]


@dataclass(frozen=True, slots=True, eq=False)
class Scene:
    """One body, or one composed cell, as a planner moves it."""

    body: Embodiment
    #: The body's tree with each driving base's joints above it.
    description: bytes
    #: The joints of each base that drives, by the name its body is placed under: its shift
    #: along ``x`` and ``y`` in metres, then its heading in radians.
    drives: Mapping[str, tuple[str, str, str]]
    #: What is placed, and where it is in the scene's root: the body itself, or each member
    #: of a cell in which one drives, because that cell is no longer one rigid body.
    members: Placements

    @classmethod
    def of(cls, body: Embodiment, *, within_m: float | None) -> Scene:
        """``body`` in a scene. Each base that drives shifts at most ``within_m`` either way
        from where it is placed; with ``None`` it stays there.

        Refuses a base that drives and is mounted on another member: it has no floor."""
        name = str(body.name)
        alone = {name: PlacedEmbodiment(body)}
        if within_m is None or not body.has_mobile_base:
            return cls(body, body.urdf_bytes, MappingProxyType({}), MappingProxyType(alone))
        if not within_m > 0.0:
            raise CompositionError(name, "a base drives within a distance above zero")
        recipe = body.composition
        members = alone if recipe is None else recipe.members
        robot = ET.fromstring(body.urdf_bytes)
        seats = {child.attrib["link"]: child for child in robot.iterfind("joint/child")}
        links = {link.attrib["name"] for link in robot.findall("link")}
        drives: dict[str, tuple[str, str, str]] = {}
        for member, placed in members.items():
            its = placed.embodiment
            if not (isinstance(its, Embodiment) and its.has_mobile_base):
                continue
            if placed.parent is not None:
                raise CompositionError(name, f"{member!r} drives and is mounted on a member")
            if recipe is not None and its.composition is not None:
                raise CompositionError(name, f"{member!r} is a cell of its own: place its members")
            prefix = "" if recipe is None else f"{member}{FRAME_SEPARATOR}"
            start = prefix + SCENE
            x, y, heading = (f"{start}/{part}" for part in ("x", "y", "heading"))
            root = prefix + Kinematics.of(its.urdf_bytes).root
            if links & {start, x, y}:
                raise CompositionError(name, f"a link is already named {start!r}")
            for link in (start, x, y):
                ET.SubElement(robot, "link", name=link)
            if root in seats:  # what held the base in its cell holds where it starts from
                seats[root].set("link", start)
            for joint_name, kind, axis, parent, child in (
                (x, "prismatic", "1 0 0", start, x),
                (y, "prismatic", "0 1 0", x, y),
                (heading, "continuous", "0 0 1", y, root),
            ):
                joint = ET.SubElement(robot, "joint", name=joint_name, type=kind)
                ET.SubElement(joint, "parent", link=parent)
                ET.SubElement(joint, "child", link=child)
                ET.SubElement(joint, "axis", xyz=axis)
                if kind == "prismatic":
                    # Nobody states how fast a base drives, so the velocity URDF asks for is
                    # left out.
                    ET.SubElement(joint, "limit", lower=str(-within_m), upper=str(within_m))
            drives[member] = (x, y, heading)
        return cls(
            body, ET.tostring(robot), MappingProxyType(drives), MappingProxyType({**members})
        )

    def placed(
        self, stood: Stood, at_s: Sequence[float], path: Sequence[Mapping[str, float]]
    ) -> Placements:
        """A planner's answer as placements: the scene's root ``stood`` there, and at each of
        ``at_s`` the joints of :attr:`drives` at ``path``. A body is placed where its base
        starts, and drives from there."""
        yaw, shift = stood
        scene_from_root = invert(from_xyz_rpy(shift, (0.0, 0.0, yaw)))
        out: dict[str, PlacedEmbodiment] = {}
        for name, member in self.members.items():
            if member.parent is not None:
                out[name] = member  # it goes with the member that carries it
                continue
            here = compose(scene_from_root, _pose(member))
            floor: list[Floor] = []
            if joints := self.drives.get(name):
                x, y, heading = joints
                floor = [(at[x], at[y], at[heading]) for at in path]
                if floor:
                    here = compose(here, _on_floor(floor[0]))
            out[name] = replace(
                member,
                xyz=(here[3], here[7], here[11]),
                rpy=rpy_of(here),
                drives=tuple(
                    Waypoint(at, *_from(floor[0], now)) for at, now in zip(at_s, floor, strict=True)
                )
                if floor
                else (),
            )
        return MappingProxyType(out)

    def stood(
        self, placed: Placements
    ) -> tuple[Stood, tuple[float, ...], tuple[dict[str, float], ...]]:
        """:meth:`placed` read back: where the scene's root stands, the times, and the joints
        of :attr:`drives` at each. Refuses what :meth:`placed` could not have answered: other
        bodies, members moved about in their cell, or a body that is tilted."""
        name = str(self.body.name)
        roots = [key for key, member in self.members.items() if member.parent is None]
        if set(placed) != set(self.members):
            raise CompositionError(name, f"{sorted(self.members)} are placed, not {sorted(placed)}")
        # A member that stays says where the cell is; where all of them drive, the first does.
        anchor = next((key for key in roots if key not in self.drives), roots[0])
        scene_from_root = compose(_pose(placed[anchor]), invert(_pose(self.members[anchor])))
        root_from_scene = invert(scene_from_root)
        stood: Stood = (
            rpy_of(root_from_scene)[2],
            (root_from_scene[3], root_from_scene[7], root_from_scene[11]),
        )
        at_s = next((tuple(at.at_s for at in p.drives) for p in placed.values() if p.drives), ())
        path: tuple[dict[str, float], ...] = tuple({} for _ in at_s)
        for key, joints in self.drives.items():
            seat = compose(scene_from_root, _pose(self.members[key]))
            start = compose(invert(seat), _pose(placed[key]))
            for now, at in zip(path, placed[key].drives, strict=False):
                there = compose(start, _on_floor((at.x, at.y, at.heading)))
                heading = rpy_of(start)[2] + at.heading
                now.update(zip(joints, (there[3], there[7], heading), strict=True))
        complete = all(len(now) == 3 * len(self.drives) for now in path)
        if not complete or not _alike(self.placed(stood, at_s, path), placed):
            raise CompositionError(name, "the placements are not this body's, upright and whole")
        return stood, at_s, path

    def heights(self, support_m: tuple[float, float] | None) -> tuple[float, float] | str:
        """The lowest and highest the scene's root may be, when what the body stands on is from
        ``support_m[0]`` to ``support_m[1]`` high; or why nothing says, in words.

        The body's mount decides. One that stands or drives on the floor has the floor's one
        height; one that is bolted or clamped has any its surface may have."""
        mount = self.body.base_mount
        if mount is None:
            return "mount not declared"
        if support_m is None:
            return "the height of what it stands on is not stated"
        low, high = support_m
        name = str(self.body.name)
        if not (math.isfinite(low) and math.isfinite(high) and low <= high):
            raise CompositionError(name, "a support's heights are finite, the lowest first")
        if mount.kind in (MountKind.MOBILE, MountKind.FREE_STANDING) and low != high:
            raise CompositionError(name, "it stands on a floor, and a floor has one height")
        tree = Kinematics.of(self.body.urdf_bytes)
        if mount.frame not in tree.links:
            return f"its mount is at {mount.frame!r}, which its description does not have"
        foot = tree.pose(tree.root, mount.frame, dict.fromkeys(tree.independent, 0.0))[11]
        return low - foot, high - foot


def _pose(placed: PlacedEmbodiment) -> Transform:
    return from_xyz_rpy(placed.xyz, placed.rpy)


def _on_floor(at: Floor) -> Transform:
    return from_xyz_rpy((at[0], at[1], 0.0), (0.0, 0.0, at[2]))


def _from(start: Floor, now: Floor) -> Floor:
    """``now`` as seen from ``start``, in its axes."""
    x, y = now[0] - start[0], now[1] - start[1]
    cos, sin = math.cos(start[2]), math.sin(start[2])
    return (cos * x + sin * y, cos * y - sin * x, now[2] - start[2])


def _alike(one: Placements, other: Placements) -> bool:
    """Whether two sets of placements put the same bodies at the same places and times."""

    def near(a: Sequence[float], b: Sequence[float]) -> bool:
        return all(abs(x - y) <= _SAME for x, y in zip(a, b, strict=True))

    return all(
        here.embodiment == there.embodiment
        and here.parent == there.parent
        and near(_pose(here), _pose(there))
        and len(here.drives) == len(there.drives)
        and all(
            near((a.at_s, a.x, a.y, a.heading), (b.at_s, b.x, b.y, b.heading))
            for a, b in zip(here.drives, there.drives, strict=True)
        )
        for here, there in ((one[name], other[name]) for name in one)
    )
