"""Whether a dynamics fit still holds after its body's description was rendered again.

A dynamics calibration names the description it was identified against, and a re-render leaves
every identified parameter true when it changes only

* what dynamics never read (each joint's ``<limit>``), or
* links outside every identified joint's reach: no fit identifies the link, no joint a fit
  identifies lies between the root and it (a changed joint counts as a change to its child),
  and no joint above an identified one moves. A fixed link inserted above an identified joint
  that leaves it where it was is no move: the moving joints above it are the same and so is
  where each sits on the next, fixed joints composed in. The torque at an identified joint
  depends only on the links it carries and the joints above it, so a fit of the arms keeps when
  the neck's camera mount is corrected.

Anything else is another description, and the robot must be identified again.

:func:`still_describes` answers it for one fit of one body, as a station does
(``sx_embodiment_drivers::Dynamics::calibrated`` over ``Dynamics::superseding``): against the
body's description, or an earlier one the asset tree keeps. ``tools/rekey_dynamics.py`` moves the
repository's own documents by the same check.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from collections.abc import Collection
from dataclasses import replace
from pathlib import PurePosixPath
from typing import Final

from .assets import asset_manifest, resolve_asset
from .calibration import CalibrationError, DynamicsCalibration
from .embodiment import Embodiment
from .render_pack import superseded_descriptions

#: The ``<limit>`` rates dynamics never read.
RATES: Final = ("velocity", "effort")
#: Every ``<limit>`` attribute dynamics never read: a joint's reach bounds the poses a fit is
#: used at, not the torque at a pose.
UNREAD: Final = ("lower", "upper", *RATES)

#: How far two placements of one joint may differ, per transform entry, and still be one: a
#: fixed joint composed into the next moves the last bits, never a millimetre.
PLACEMENT_EPSILON: Final = 1e-12

Matrix = tuple[tuple[float, ...], ...]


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

    For each identified joint (and the joint above each identified link) the links and joints
    it carries must be the same, by name and element, and so must the moving joints between
    the root and it and where each sits on the one above: a fixed link inserted above it that
    leaves it in place (the static upper body's shoulder mounts) reaches no fit. Anything else
    may differ."""
    if without_unread(old) == without_unread(new):
        return
    before, after = _Description(old), _Description(new)
    fitted = {joint for joint in joints if joint in after.tree}
    for link in links:
        if link not in after.links:
            raise RedescriptionError(
                f"the new description has no identified link {link}: identify again"
            )
        if link not in after.above:
            raise RedescriptionError(
                f"the new description changes the root link {link}, which carries all:"
                " identify again"
            )
        fitted.add(after.above[link])
    if absent := sorted(set(joints) - set(after.tree)):
        raise RedescriptionError(f"the new description has no identified joint {absent}")
    for joint in sorted(fitted):
        child = after.tree[joint][1]
        if child not in before.above:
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
    """One description's links and joints (every unread ``<limit>`` attribute dropped), by name."""

    def __init__(self, urdf: bytes) -> None:
        root = ET.fromstring(without_unread(urdf))  # nosec B314 - a registry-owned description
        self.links = {link.get("name", ""): link for link in root.findall("link")}
        self.joints = {joint.get("name", ""): joint for joint in root.findall("joint")}
        self.tree: dict[str, tuple[str, str]] = {}
        for name, joint in self.joints.items():
            parent, child = joint.find("parent"), joint.find("child")
            if parent is None or child is None:
                raise RedescriptionError(f"joint {name} names no parent or child")
            self.tree[name] = (parent.get("link", ""), child.get("link", ""))
        self.above = {child: joint for joint, (_, child) in self.tree.items()}

    def kind(self, joint: str) -> str:
        return self.joints[joint].get("type", "")

    def moves(self, joint: str) -> bytes:
        """The joint as it moves, without where it sits: its element less origin and parent."""
        element = ET.fromstring(ET.tostring(self.joints[joint]))  # nosec B314 - as above
        for tag in ("origin", "parent"):
            for found in element.findall(tag):
                element.remove(found)
        return ET.tostring(element)

    def placement(self, joint: str) -> Matrix:
        origin = self.joints[joint].find("origin")
        xyz = _floats(origin.get("xyz") if origin is not None else None)
        rpy = _floats(origin.get("rpy") if origin is not None else None)
        return _transform(xyz, rpy)

    def path(self, joint: str) -> list[tuple[str, Matrix]]:
        """The moving joints from the root down to ``joint`` (which ends it, moving or not),
        each with its placement on the moving joint above it, fixed joints composed in."""
        up = [joint]
        while (parent := self.tree[up[-1]][0]) in self.above:
            up.append(self.above[parent])
        out: list[tuple[str, Matrix]] = []
        placed: Matrix | None = None
        for name in reversed(up):
            at = self.placement(name) if placed is None else _compose(placed, self.placement(name))
            if self.kind(name) == "fixed" and name != joint:
                placed = at
            else:
                out.append((name, at))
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
    child = after.tree[joint][1]
    mine, theirs = after.path(joint), before.path(before.above[child])
    if len(mine) != len(theirs):
        raise RedescriptionError(
            f"the new description moves the joints above identified joint {joint}: identify again"
        )
    for (name, placed), (other, was) in zip(mine, theirs, strict=True):
        if (
            after.tree[name][1] == before.tree[other][1]
            and after.moves(name) == before.moves(other)
            and _same_place(placed, was)
        ):
            continue
        if name == joint and joint in joints:
            changed = f"changes identified joint {joint}"
        elif name == joint and child in links:
            changed = f"changes identified link {child}"
        else:
            changed = f"moves {name}, above identified joint {joint}"
        raise RedescriptionError(f"the new description {changed}: identify again")


def _check_carried(
    before: _Description,
    after: _Description,
    joint: str,
    *,
    links: Collection[str],
    joints: Collection[str],
) -> None:
    """Every link and joint ``joint`` carries is the same, by name and element."""

    def refuse(part: str, name: str, identified: Collection[str]) -> RedescriptionError:
        changed = (
            f"identified {part} {name}"
            if name in identified
            else f"{name}, which identified joint {joint} carries"
        )
        return RedescriptionError(f"the new description changes {changed}: identify again")

    below = [after.tree[joint][1]]
    while below:
        link = below.pop()
        if link not in before.links or ET.tostring(after.links[link]) != ET.tostring(
            before.links[link]
        ):
            raise refuse("link", link, links)
        mine = {name for name, (parent, _) in after.tree.items() if parent == link}
        theirs = {name for name, (parent, _) in before.tree.items() if parent == link}
        for name in sorted(mine | theirs):
            if (
                name not in mine
                or name not in theirs
                or ET.tostring(after.joints[name]) != ET.tostring(before.joints[name])
            ):
                raise refuse("joint", name, joints)
            below.append(after.tree[name][1])


def _floats(text: str | None) -> tuple[float, float, float]:
    values = [float(value) for value in (text or "0 0 0").split()]
    if len(values) != 3:
        raise RedescriptionError(f"an origin {text!r} is not three numbers")
    return values[0], values[1], values[2]


def _transform(xyz: tuple[float, float, float], rpy: tuple[float, float, float]) -> Matrix:
    """A URDF origin: translation, then fixed-axis roll, pitch, yaw."""
    (cr, sr), (cp, sp), (cy, sy) = ((math.cos(a), math.sin(a)) for a in rpy)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0]),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1]),
        (-sp, cp * sr, cp * cr, xyz[2]),
        (0.0, 0.0, 0.0, 1.0),
    )


def _compose(a: Matrix, b: Matrix) -> Matrix:
    return tuple(
        tuple(sum(a[row][k] * b[k][column] for k in range(4)) for column in range(4))
        for row in range(4)
    )


def _same_place(a: Matrix, b: Matrix) -> bool:
    return all(
        abs(x - y) <= PLACEMENT_EPSILON
        for row_a, row_b in zip(a, b, strict=True)
        for x, y in zip(row_a, row_b, strict=True)
    )


__all__ = [
    "RATES",
    "UNREAD",
    "RedescriptionError",
    "check_reaches_none",
    "still_describes",
    "without_unread",
]
