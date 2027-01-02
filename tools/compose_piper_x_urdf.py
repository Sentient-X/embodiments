#!/usr/bin/env python3
"""Vendor AgileX's PiPER X arm with its gripper from an ``agx_arm_urdf`` checkout.

    python tools/compose_piper_x_urdf.py /path/to/agx_arm_urdf

Upstream's ``piper_x_with_gripper_description.xacro`` is an include of the arm's URDF followed by
the flange and gripper, with no other xacro. This expands that include and changes two things:
the empty ``world`` link and its joint are dropped, so the root is ``base_link``; and visuals use
the STL meshes the collisions already use, so one mesh set ships. Joints, limits and inertials
are upstream's.
"""

from __future__ import annotations

import shutil
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

TARGET = Path(__file__).resolve().parents[1] / "assets/official/agilex_piper_x"
PACKAGE = "package://agx_arm_description/agx_arm_urdf/"
XACRO = "{http://www.ros.org/wiki/xacro}"


def compose(source: Path) -> None:
    arm = ET.parse(source / "piper_x/urdf/piper_x_description.urdf").getroot()
    tool = ET.parse(source / "piper_x/urdf/piper_x_with_gripper_description.xacro").getroot()
    robot = ET.Element("robot", {"name": "piper_x_with_gripper"})
    robot.extend(e for e in arm if e.get("name") not in {"world", "world_to_base_link"})
    robot.extend(e for e in tool if e.tag != f"{XACRO}include")
    meshes = TARGET / "meshes"
    meshes.mkdir(parents=True, exist_ok=True)
    for mesh in robot.iter("mesh"):
        path = mesh.attrib["filename"].removeprefix(PACKAGE)
        path = path.replace("/dae/", "/").replace(".dae", ".stl")
        shutil.copyfile(source / path, meshes / Path(path).name)
        mesh.set("filename", f"meshes/{Path(path).name}")
    ET.indent(robot, space="  ")
    (TARGET / "piper_x_with_gripper.urdf").write_bytes(
        ET.tostring(robot, encoding="utf-8", xml_declaration=True) + b"\n"
    )
    shutil.copyfile(source / "LICENSE", TARGET / "LICENSE")


if __name__ == "__main__":
    compose(Path(sys.argv[1]))
