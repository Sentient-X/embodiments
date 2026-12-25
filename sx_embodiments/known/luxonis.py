"""Luxonis OAK-D Pro W as a camera module: a box at its published size and its colour stream.

The body is 97 x 29.5 x 30 mm (width x depth x height) with the colour camera at the centre of
its front, so the module's root, ``camera_link``, is the colour camera's frame: x along the view,
z up. Mass is 91 g. The stereo pair is not declared, since nothing here records it.
"""

import xml.etree.ElementTree as ET
from typing import Final

from ..assembly import OPTICAL_RPY
from ..compose import RootMount, sensor_component
from ..mechanical import Module, ModuleId
from ..parts import CameraSpec, SensorModel

OAK_D_PRO_W: Final = SensorModel("oak_d_pro_w")
_MASS_KG: Final = 0.091
_DEPTH_M, _WIDTH_M, _HEIGHT_M = 0.0295, 0.097, 0.030


def _description() -> bytes:
    robot = ET.Element("robot", {"name": "oak_d_pro_w"})
    link = ET.SubElement(robot, "link", {"name": "camera_link"})
    centre = {"xyz": f"{-_DEPTH_M / 2} 0 0", "rpy": "0 0 0"}
    inertial = ET.SubElement(link, "inertial")
    ET.SubElement(inertial, "origin", centre)
    ET.SubElement(inertial, "mass", {"value": str(_MASS_KG)})
    squares = (_DEPTH_M**2, _WIDTH_M**2, _HEIGHT_M**2)
    xx, yy, zz = (_MASS_KG * (sum(squares) - own) / 12 for own in squares)
    ET.SubElement(
        inertial,
        "inertia",
        {
            "ixx": f"{xx:.6e}",
            "ixy": "0",
            "ixz": "0",
            "iyy": f"{yy:.6e}",
            "iyz": "0",
            "izz": f"{zz:.6e}",
        },
    )
    for tag in ("visual", "collision"):
        element = ET.SubElement(link, tag)
        ET.SubElement(element, "origin", centre)
        geometry = ET.SubElement(element, "geometry")
        ET.SubElement(geometry, "box", {"size": f"{_DEPTH_M} {_WIDTH_M} {_HEIGHT_M}"})
    ET.SubElement(
        robot, "link", {"name": "color_optical_frame", "data-frame-convention": "camera_optical"}
    )
    joint = ET.SubElement(robot, "joint", {"name": "color_optical_joint", "type": "fixed"})
    ET.SubElement(joint, "origin", {"xyz": "0 0 0", "rpy": " ".join(map(repr, OPTICAL_RPY))})
    ET.SubElement(joint, "parent", {"link": "camera_link"})
    ET.SubElement(joint, "child", {"link": "color_optical_frame"})
    ET.indent(robot, space="  ")
    return ET.tostring(robot, encoding="utf-8", xml_declaration=True) + b"\n"


def oak_d_pro_w_module(color: CameraSpec) -> Module:
    """An OAK-D Pro W whose colour stream is ``color``."""
    return Module(
        module_id=ModuleId("oak-d-pro-w"),
        label="Luxonis OAK-D Pro W",
        description=_description(),
        components=(sensor_component("color", color, RootMount("color_optical_frame")),),
    )
