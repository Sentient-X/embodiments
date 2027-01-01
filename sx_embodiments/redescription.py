"""Whether a dynamics fit still holds after its body's description was rendered again.

A dynamics calibration names the description it was identified against, and a re-render leaves
every identified parameter true when it changes only

* what dynamics never read: a joint's ``<limit>``, a link's shapes, a fixed joint's axis; or
* links outside every identified joint's reach: no fit identifies the link, no joint a fit
  identifies lies between the root and it (a changed joint counts as a change to its child),
  and no joint above an identified one moves. A joint that mimics an identified one moves with
  it, so its reach is the identified joint's too. A fixed link inserted above an identified joint
  that leaves it where it was is no move: the moving joints above it are the same and so is
  where each sits on the next, fixed joints composed in. The torque at an identified joint
  depends only on the links it carries and the joints above it, so a fit of the arms keeps when
  the neck's camera mount is corrected.

Anything else is another description, and the robot must be identified again. So is one with
another root link, whose frame gravity is given in.

:func:`still_describes` answers it for one fit of one body, as a station does
(``sx_embodiment_drivers::Dynamics::calibrated`` over ``Dynamics::superseding``): against the
body's description, or an earlier one the asset tree keeps. ``tools/rekey_dynamics.py`` moves the
repository's own documents by the same check.
"""

from __future__ import annotations

import struct
import xml.etree.ElementTree as ET
from collections.abc import Collection
from dataclasses import replace
from pathlib import PurePosixPath
from typing import Final

from .assets import asset_manifest, resolve_asset
from .calibration import CalibrationError, DynamicsCalibration
from .embodiment import Embodiment
from .kinematics import ONE_DOF, Joint, Kinematics, Transform, compose, link_inertials
from .render_pack import superseded_descriptions

#: The ``<limit>`` rates dynamics never read.
RATES: Final = ("velocity", "effort")
#: Every ``<limit>`` attribute dynamics never read: a joint's reach bounds the poses a fit is
#: used at, not the torque at a pose.
UNREAD: Final = ("lower", "upper", *RATES)

#: How far two placements of one joint may differ, per transform entry, and still be one: a
#: fixed joint composed into the next moves the last bits, never a millimetre.
PLACEMENT_EPSILON: Final = 1e-12


class RedescriptionError(CalibrationError):
    """Two descriptions differ in something an identified link or joint depends on."""


def still_describes(embodiment: Embodiment, calibration: DynamicsCalibration) -> bool:
    """Whether ``calibration`` holds for the body as it is described now: it was identified
    against this description, or against a kept earlier one that differs in nothing it
    depends on."""
    identified = str(calibration.description_sha256)
    if identified == str(embodiment.urdf.sha256):
        return True
    kept = {PurePosixPath(path).parts[2]: path for path in superseded_descriptions(embodiment)}
    if identified not in kept:
        return False
    # The description's own reference with the earlier bytes resolves to the kept revision.
    earlier = replace(embodiment.urdf.asset, content=asset_manifest()[kept[identified]].content)
    try:
        check_reaches_none(
            resolve_asset(earlier).read_bytes(),
            embodiment.urdf_bytes,
            links={item.link for item in calibration.links},
            joints={item.joint for item in calibration.joints},
        )
    except RedescriptionError:
        return False
    return True


def check_reaches_none(
    old: bytes, new: bytes, *, links: Collection[str], joints: Collection[str]
) -> None:
    """Refuse two descriptions whose difference reaches an identified link or joint.

    For each identified joint, each joint that mimics it and the joint above each identified
    link, the links and joints it carries must be the same, and so must the root link, the
    moving joints between it and the joint, and where each sits on the one above: a fixed link
    inserted above it that leaves it in place (the static upper body's shoulder mounts) reaches
    no fit. Anything else may differ. The root link carries all, so a fit of it takes no
    difference at all."""
    if without_unread(old) == without_unread(new):
        return
    before, after = _Description(old), _Description(new)
    if absent := sorted(set(links) - set(after.inertials)):
        raise RedescriptionError(
            f"the new description has no identified link {absent}: identify again"
        )
    led = {name: after.follows(name) for name in after.kinematics.joints}
    if absent := sorted(joint for joint in joints if led.get(joint) != joint):
        raise RedescriptionError(f"the new description has no identified joint {absent}")
    if after.root in links and not after.reads_as(before):
        raise RedescriptionError(
            f"the new description changes what the root link {after.root} carries: identify again"
        )
    fitted = {name for name, leader in led.items() if leader in joints}
    fitted |= {after.above[link] for link in links if link != after.root}
    if fitted and after.root != before.root:
        raise RedescriptionError(
            f"the new description stands on {after.root}, not {before.root}: identify again"
        )
    for joint in sorted(fitted):
        if after.kinematics.joints[joint].child not in before.above:
            raise RedescriptionError(
                "the new description has other links or joints: identify again"
            )
        _check_above(before, after, joint, links=links, joints=joints)
        _check_carried(before, after, joint, links=links, joints=joints)


def without_unread(urdf: bytes) -> bytes:
    """A description with every ``<limit>`` attribute dynamics never read dropped."""
    root = ET.fromstring(urdf)  # nosec B314 - a registry-owned description
    for limit in root.iter("limit"):
        for name in UNREAD:
            limit.attrib.pop(name, None)
    return ET.tostring(root)


class _Description:
    """One description as dynamics read it (``sx_embodiment_drivers::Tree``): each link's mass
    properties, and each joint's place, axis and the independent joint that moves it. Numbers
    are compared to the bit."""

    def __init__(self, urdf: bytes) -> None:
        self.kinematics = Kinematics.of(urdf)
        self.inertials = link_inertials(urdf)
        self.above = self.kinematics.parent_joint
        self.root = self.kinematics.root
        self.below: dict[str, dict[str, Joint]] = {link: {} for link in self.inertials}
        for joint in self.kinematics.joints.values():
            self.below[joint.parent][joint.child] = joint

    def leads(self, joint: Joint) -> tuple[str, float, float]:
        """The independent joint whose position moves this one, as ``multiplier * leader +
        offset``, mimics of mimics folded; itself when it mimics none."""
        multiplier, offset = 1.0, 0.0
        while joint.mimic is not None:
            offset += multiplier * joint.mimic.offset
            multiplier *= joint.mimic.multiplier
            joint = self.kinematics.joints[joint.mimic.leader]
        return joint.name, multiplier, offset

    def follows(self, name: str) -> str | None:
        """The independent joint a moving joint moves with, itself included."""
        joint = self.kinematics.joints[name]
        return self.leads(joint)[0] if joint.type in ONE_DOF else None

    def motion(self, joint: Joint) -> tuple[str, str, bytes]:
        """How a joint moves, without where it sits. One with no one-number position (floating,
        planar) holds its place, as a fixed one does."""
        leader, multiplier, offset = self.leads(joint)
        kind = joint.type.value if joint.type in ONE_DOF else "fixed"
        return kind, leader, _bits((*joint.axis, multiplier, offset))

    def same_joint(self, mine: Joint, other: _Description, theirs: Joint) -> bool:
        return self.motion(mine) == other.motion(theirs) and _bits(mine.origin) == _bits(
            theirs.origin
        )

    def reads_as(self, other: _Description) -> bool:
        """Whether the two are one tree to dynamics, in the same order."""
        mine, theirs = self.ordered(), other.ordered()
        return (
            list(self.inertials.items()) == list(other.inertials.items())
            and len(mine) == len(theirs)
            and all(
                (a.parent, a.child) == (b.parent, b.child) and self.same_joint(a, other, b)
                for a, b in zip(mine, theirs, strict=True)
            )
        )

    def ordered(self) -> list[Joint]:
        """Every joint, parent before child."""
        out: list[Joint] = []
        frontier = [self.root]
        while frontier:
            found = list(self.below[frontier.pop()].values())
            out += found
            frontier += [joint.child for joint in found]
        return out

    def path(self, name: str) -> list[tuple[Joint, Transform]]:
        """The moving joints from the root down to ``name`` (which ends it, moving or not),
        each with its placement on the moving joint above it, fixed joints composed in."""
        up = [self.kinematics.joints[name]]
        while (above := self.above.get(up[-1].parent)) is not None:
            up.append(self.kinematics.joints[above])
        out: list[tuple[Joint, Transform]] = []
        placed: Transform | None = None
        for joint in reversed(up):
            at = joint.origin if placed is None else compose(placed, joint.origin)
            if joint.type not in ONE_DOF and joint.name != name:
                placed = at
            else:
                out.append((joint, at))
                placed = None
        return out


def _check_above(
    before: _Description,
    after: _Description,
    joint: str,
    *,
    links: Collection[str],
    joints: Collection[str],
) -> None:
    """The moving joints from the root down to ``joint`` are the same, in the same places."""
    child = after.kinematics.joints[joint].child
    mine, theirs = after.path(joint), before.path(before.above[child])
    if len(mine) != len(theirs):
        raise RedescriptionError(
            f"the new description moves the joints above identified joint {joint}: identify again"
        )
    for (at, placed), (was, stood) in zip(mine, theirs, strict=True):
        if (
            at.child == was.child
            and after.motion(at) == before.motion(was)
            and _same_place(placed, stood)
        ):
            continue
        if at.name == joint and joint in joints:
            changed = f"changes identified joint {joint}"
        elif at.name == joint and child in links:
            changed = f"changes identified link {child}"
        elif at.name == joint:
            changed = f"changes {joint}, which moves with identified joint {after.follows(joint)}"
        else:
            changed = f"moves {at.name}, above identified joint {joint}"
        raise RedescriptionError(f"the new description {changed}: identify again")


def _check_carried(
    before: _Description,
    after: _Description,
    joint: str,
    *,
    links: Collection[str],
    joints: Collection[str],
) -> None:
    """Every link and joint ``joint`` carries is the same."""

    def refuse(part: str, name: str, identified: Collection[str]) -> RedescriptionError:
        changed = (
            f"identified {part} {name}"
            if name in identified
            else f"{name}, which identified joint {joint} carries"
        )
        return RedescriptionError(f"the new description changes {changed}: identify again")

    carried = [after.kinematics.joints[joint].child]
    while carried:
        link = carried.pop()
        if after.inertials[link] != before.inertials.get(link):
            raise refuse("link", link, links)
        mine, theirs = after.below[link], before.below[link]
        for child in sorted(mine.keys() | theirs.keys()):
            at, was = mine.get(child), theirs.get(child)
            if at is None or was is None or not after.same_joint(at, before, was):
                changed = at or was
                raise refuse("joint", child if changed is None else changed.name, joints)
            carried.append(child)


def _bits(values: Collection[float]) -> bytes:
    return struct.pack(f"{len(values)}d", *values)


def _same_place(a: Transform, b: Transform) -> bool:
    return all(abs(x - y) <= PLACEMENT_EPSILON for x, y in zip(a, b, strict=True))


__all__ = [
    "RATES",
    "UNREAD",
    "RedescriptionError",
    "check_reaches_none",
    "still_describes",
    "without_unread",
]
