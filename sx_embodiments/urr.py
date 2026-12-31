"""Each body's own answer to "which of your frames is which part of a motion?".

A task-space motion (``sx.urr/v1``, :mod:`sx_actions.urr`) describes a body by a few poses in
one locally consistent frame: where each hand is, where its wrist and elbow are, where the
chest is, where the body stands, and where it looks. A person, a handheld rig and a robot can
all produce those poses, so the same motion is recorded from one and asked of another.

Which frame of a body fills each of those roles is a fact about the body, so the body states
it: :func:`roles` returns one :class:`Role` per part the body has, and none for a part it
lacks (a tabletop arm has no chest; a headset has no hand). A role comes from

* a **declared** site (:class:`~sx_embodiments.sites.BodySite`) where the body's author named
  the frame: ``left_wrist``, ``elbow``, ``chest``. A site on a hand's own chain belongs to that
  hand; every other declared site is a role under its own name (``pelvis``, ``head``);
* else it is **derived** from the body's structure (:mod:`~sx_embodiments.anatomy`): a hand
  is its tool point, its wrist the link its tool is mounted on, its elbow the arm joint with
  the most arm on both sides of it (farthest from both shoulder and wrist), the footprint
  the link the body stands or drives on, and the look its gaze.

Nothing is read from a link's name. Role names are the hand's name (``left``, ``right``, else
its component), ``<hand>_wrist``, ``<hand>_elbow``, ``chest``, ``footprint`` and ``look``,
and a declared site's own name otherwise.
"""

from __future__ import annotations

import functools
import math
from collections.abc import Mapping
from dataclasses import dataclass
from enum import StrEnum
from typing import Final

from sx_contracts.identity import JsonValue

from .anatomy import Anatomy, Gaze, Hand, anatomy
from .embodiment import Embodiment
from .errors import EmbodimentError
from .identity import EmbodimentId
from .kinematics import Kinematics, KinematicsError, Transform, compose, from_xyz_rpy
from .parts import ChainSpec, Limb, MobileBaseSpec
from .sites import BodySite

URR_ROLES_SCHEMA: Final = "sx.urr-roles/v1"
#: The role of the point a body looks at.
LOOK: Final = "look"
CHEST: Final = "chest"
FOOTPRINT: Final = "footprint"
#: An elbow has at least this much arm on each side of it, metres.
_SEGMENT_M: Final = 0.02
_SIDES: Final = ("left_", "right_")
_IDENTITY: Final[Transform] = from_xyz_rpy((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))


class RoleError(EmbodimentError):
    """A body has no such role, or two of its frames claim one."""


class Part(StrEnum):
    """What a role is of the body."""

    HAND = "hand"
    WRIST = "wrist"
    ELBOW = "elbow"
    CHEST = "chest"
    FOOTPRINT = "footprint"
    LOOK = "look"
    #: A declared site that is none of the above: a pelvis, a head, an ankle.
    SITE = "site"


class Source(StrEnum):
    DECLARED = "declared"
    DERIVED = "derived"


@dataclass(frozen=True, slots=True)
class Role:
    """One role of a motion and the frame of the body that fills it."""

    name: str
    part: Part
    #: The link the role rides on, and the role's pose in it.
    link: str
    link_from_role: Transform
    #: The hand a hand, wrist or elbow belongs to.
    hand: str | None
    source: Source

    def pose(
        self, kinematics: Kinematics, positions: Mapping[str, float] | None = None
    ) -> Transform:
        """The role's pose in the body's root at ``positions``; every joint on the way to it
        needs its position (:class:`~sx_embodiments.kinematics.KinematicsError` otherwise)."""
        return compose(kinematics.pose(kinematics.root, self.link, positions), self.link_from_role)

    def to_json(self) -> JsonValue:
        return {
            "name": self.name,
            "part": self.part.value,
            "link": self.link,
            "link_from_role": list(self.link_from_role),
            "hand": self.hand,
            "source": self.source.value,
        }


@dataclass(frozen=True, slots=True, eq=False)
class Roles:
    """Every role one body fills."""

    embodiment: EmbodimentId
    root: str
    #: The pose roles, by name. ``look`` is not among them: it is a point, read from ``gaze``.
    poses: Mapping[str, Role]
    hands: Mapping[str, Hand]
    gaze: Gaze | None

    @property
    def names(self) -> tuple[str, ...]:
        return (*self.poses, *((LOOK,) if self.gaze is not None else ()))

    def role(self, name: str) -> Role:
        found = self.poses.get(name)
        if found is None:
            raise RoleError(f"the body fills no role {name!r}; it fills {', '.join(self.names)}")
        return found

    def of(self, part: Part) -> tuple[Role, ...]:
        return tuple(role for role in self.poses.values() if role.part is part)

    def to_json(self) -> dict[str, JsonValue]:
        return {
            "schema": URR_ROLES_SCHEMA,
            "embodiment": str(self.embodiment),
            "root": self.root,
            "roles": [role.to_json() for role in self.poses.values()],
            "look": None if self.gaze is None else self.gaze.to_json(),
        }


def roles(embodiment: Embodiment) -> Roles:
    """``embodiment``'s roles, derived once per body id and facing."""
    return _roles(anatomy(embodiment), _Body(embodiment))


@dataclass(frozen=True, slots=True, eq=False)
class _Body:
    """The body behind a cached derivation; the anatomy beside it is the whole key."""

    embodiment: Embodiment

    def __eq__(self, other: object) -> bool:
        return isinstance(other, _Body)

    def __hash__(self) -> int:
        return 0


def _kind(site: BodySite) -> str:
    """A declared site's own word for what it is: its name without the member it came from
    (``left/wrist``) and without a side (``left_wrist``)."""
    word = site.name.rsplit("/", 1)[-1]
    for side in _SIDES:
        if word.startswith(side):
            return word[len(side) :]
    return word


def _site_pose(site: BodySite) -> Transform:
    return from_xyz_rpy(site.pose.xyz, site.pose.rpy)


def _chain(kinematics: Kinematics, root: str, frame: str) -> list[str]:
    """Every link from ``root`` down to ``frame``, root first."""
    _, down = kinematics.path(root, frame)
    return [root, *(joint.child for joint in down)]


def _elbow_joint(
    kinematics: Kinematics, joints: list[str], wrist: str, at: Mapping[str, float]
) -> str | None:
    """The joint of an arm with the most arm on both sides of it: the one whose origin
    stands farthest from both the arm's first joint (its shoulder) and its wrist, taking the
    nearer of the two. Shoulder joints stand at the shoulder and wrist joints at the wrist,
    so the joint between the upper arm and the forearm is the one left. ``None`` for an arm
    with no such joint (two joints, or all of them in one place)."""
    if len(joints) < 3:
        return None
    shoulder = kinematics.joints[joints[0]].child

    def far(link: str) -> float:
        pose = kinematics.pose(shoulder, link, at)
        return math.sqrt(pose[3] ** 2 + pose[7] ** 2 + pose[11] ** 2)

    def apart(link: str) -> float:
        pose = kinematics.pose(link, wrist, at)
        return math.sqrt(pose[3] ** 2 + pose[7] ** 2 + pose[11] ** 2)

    best: tuple[float, str] | None = None
    for joint in joints[1:]:
        link = kinematics.joints[joint].child  # a link's origin is the joint that moves it
        score = min(far(link), apart(link))
        if best is None or score > best[0] + 1e-9:
            best = (score, joint)
    return None if best is None or best[0] < _SEGMENT_M else best[1]


@functools.lru_cache(maxsize=64)
def _roles(found: Anatomy, body: _Body) -> Roles:
    embodiment = body.embodiment
    kinematics = Kinematics.of(embodiment.urdf_bytes)
    root = kinematics.root
    components = {component.instance: component for component in embodiment.components}
    positions = {joint: found.ready.get(joint, 0.0) for joint in kinematics.independent}
    chains = {hand.name: _chain(kinematics, root, hand.tool.frame) for hand in found.hands}
    # A link two hands share (a torso) is no one hand's.
    shared = {
        link
        for name, chain in chains.items()
        for link in chain
        if any(link in other for mate, other in chains.items() if mate != name)
    }
    out: dict[str, Role] = {}

    def add(role: Role) -> None:
        if role.name in out or role.name == LOOK:
            raise RoleError(f"{embodiment.name}: two frames claim the role {role.name!r}")
        out[role.name] = role

    stands = _stands(embodiment, found, root)
    stood: BodySite | None = None
    declared: dict[tuple[str, str], BodySite] = {}
    other: list[BodySite] = []
    for site in embodiment.sites:
        kind = _kind(site)
        owners = [
            name for name, chain in chains.items() if site.link in chain and site.link not in shared
        ]
        if kind in (Part.WRIST.value, Part.ELBOW.value) and len(owners) == 1:
            if (owners[0], kind) in declared:
                raise RoleError(f"{embodiment.name}: {owners[0]} declares two {kind} sites")
            declared[(owners[0], kind)] = site
        elif any(hand.frame == site.link and _site_pose(site) == _IDENTITY for hand in found.hands):
            continue  # the hand's own tool point, declared: the hand role already is it
        elif any(hand.held and hand.tracked == site.link for hand in found.hands):
            continue  # the device a carried hand is tracked by: the hand states it (``tracked``)
        elif site.link == stands and stood is None and _site_pose(site) == _IDENTITY:
            stood = site  # the link the body stands on, declared: it is the footprint
        else:
            other.append(site)

    for hand in found.hands:
        add(Role(hand.name, Part.HAND, hand.frame, _IDENTITY, hand.name, Source.DERIVED))
        if hand.held or hand.arm is None:
            # A hand a person carries has no arm of the body behind it: its wrist and elbow
            # are the person's, and a recording states them or leaves them out.
            continue
        wrist = declared.get((hand.name, Part.WRIST.value))
        flange = (
            components[hand.tool.component].mount.frame
            if hand.tool.component != hand.arm
            else hand.tool.frame
        )
        add(
            Role(
                f"{hand.name}_wrist",
                Part.WRIST,
                flange if wrist is None else wrist.link,
                _IDENTITY if wrist is None else _site_pose(wrist),
                hand.name,
                Source.DERIVED if wrist is None else Source.DECLARED,
            )
        )
        elbow = declared.get((hand.name, Part.ELBOW.value))
        if elbow is not None:
            add(
                Role(
                    f"{hand.name}_elbow",
                    Part.ELBOW,
                    elbow.link,
                    _site_pose(elbow),
                    hand.name,
                    Source.DECLARED,
                )
            )
            continue
        end = out[f"{hand.name}_wrist"].link
        turning = [
            joint
            for joint in found.groups.get(hand.arm, ())
            if joint in positions and kinematics.joints[joint].child in chains[hand.name]
        ]
        try:
            folds = _elbow_joint(kinematics, turning, end, positions)
        except KinematicsError:
            folds = None
        if folds is not None:
            add(
                Role(
                    f"{hand.name}_elbow",
                    Part.ELBOW,
                    kinematics.joints[folds].child,
                    _IDENTITY,
                    hand.name,
                    Source.DERIVED,
                )
            )

    for site in other:
        part = Part.CHEST if _kind(site) == CHEST else Part.SITE
        add(Role(site.name, part, site.link, _site_pose(site), None, Source.DECLARED))

    if stands is not None:
        source = Source.DERIVED if stood is None else Source.DECLARED
        add(Role(FOOTPRINT, Part.FOOTPRINT, stands, _IDENTITY, None, source))

    hands = {hand.name: hand for hand in found.hands}
    return Roles(embodiment.id, root, out, hands, found.gaze)


def _stands(embodiment: Embodiment, found: Anatomy, root: str) -> str | None:
    """The link a body stands or drives on: its mobile base's, else its root when it is
    fixed to the world. A body a person carries, or one that walks, has none: where it stands
    is observed, not a link of it."""
    for component in embodiment.components:
        if isinstance(component.part, MobileBaseSpec):
            return component.mount.frame
    if any(hand.held for hand in found.hands) or any(gaze.held for gaze in found.gazes):
        return None
    walks = any(
        isinstance(component.part, ChainSpec) and component.limb is Limb.LEG
        for component in embodiment.components
    )
    return None if walks else root
