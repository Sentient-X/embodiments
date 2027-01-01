"""A body on a base that drives, as one tree whose root is the scene it stands in.

    urdf = driving_description(embodiments["yor"], within_m=1.0)

A base that drives puts its body anywhere on the floor: two shifts and a turn about the
vertical. In the scene those are three joints above the body's own root (:data:`DRIVE`, in
order: ``x`` and ``y`` in metres, then the heading in radians), so whatever plans over a
body's joints plans over its base with them. The path they take is the placement's
(:attr:`~sx_embodiments.composition.PlacedEmbodiment.drives`).

The description is for planning in a scene. It is not the body: the joints are no motors of
it, and its id, state and registered description stay as they are.
"""

from __future__ import annotations

from typing import Final
from xml.etree import ElementTree as ET

from .embodiment import Embodiment
from .errors import CompositionError

#: The joints above the body's root, and the link they start from.
DRIVE: Final = ("scene/x", "scene/y", "scene/heading")
SCENE: Final = "scene"


def driving_description(embodiment: Embodiment, *, within_m: float) -> bytes:
    """``embodiment``'s description under :data:`DRIVE`, each shift at most ``within_m`` either
    way from where the body is placed. Refuses a body whose base does not drive."""
    if not embodiment.has_mobile_base:
        raise CompositionError(str(embodiment.name), "has no base that drives")
    if not within_m > 0.0:
        raise CompositionError(str(embodiment.name), "a base drives within a distance above zero")
    robot = ET.fromstring(embodiment.urdf_bytes)
    links = {link.attrib["name"] for link in robot.findall("link")}
    children = {child.attrib["link"] for child in robot.iterfind("joint/child")}
    (root,) = links - children
    chain = (SCENE, *DRIVE[:2], root)
    if links & set(chain[:-1]):
        raise CompositionError(str(embodiment.name), f"a link is already named {SCENE!r}")
    for link in chain[:-1]:
        ET.SubElement(robot, "link", name=link)
    kinds = (("prismatic", "1 0 0"), ("prismatic", "0 1 0"), ("continuous", "0 0 1"))
    for name, parent, child, (kind, axis) in zip(DRIVE, chain[:-1], chain[1:], kinds, strict=True):
        joint = ET.SubElement(robot, "joint", name=name, type=kind)
        ET.SubElement(joint, "parent", link=parent)
        ET.SubElement(joint, "child", link=child)
        ET.SubElement(joint, "axis", xyz=axis)
        if kind == "prismatic":
            # Nobody states how fast a base drives, so the velocity URDF asks for is left out.
            ET.SubElement(joint, "limit", lower=str(-within_m), upper=str(within_m))
    return ET.tostring(robot)
