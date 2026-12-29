"""Nominal YUBI visual landmarks for a reviewed capture. No unit or TCP measurements.

The original managed parallel cohort recorded the common linkage before sticker
frames were added. Permit the sticker overlay only for that exact pair of CAD
descriptions and only when *every* common joint agrees. Rigid visuals and the
aperture law always come from the recording.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import TYPE_CHECKING

import numpy as np

from .errors import EmbodimentError
from .jaw_unit import JawTagLayout
from .kinematics import Kinematics, compose
from .known import development_embodiments
from .parts import GripperSpec
from .render_pack import shapes

if TYPE_CHECKING:
    from numpy.typing import NDArray

    from .embodiment import Embodiment
    from .kinematics import Transform


@dataclass(frozen=True, slots=True)
class HousingMesh:
    vertices_m: NDArray[np.float64]
    faces: NDArray[np.int64]


@dataclass(frozen=True, slots=True)
class YubiTracking:
    """The two printed tags in physical right, left order. Positions are in metres."""

    body: Embodiment
    side: str
    layout: JawTagLayout
    tag_description_sha256: str
    hand: str
    base: str
    hand_from_base: Transform
    pins: NDArray[np.float64]
    radii: NDArray[np.float64]
    directions: NDArray[np.float64]
    zero: NDArray[np.float64]
    plane_z: NDArray[np.float64]
    drive_rad: NDArray[np.float64]
    gaps_m: NDArray[np.float64]

    @classmethod
    def of(cls, body: Embodiment, side: str) -> YubiTracking:
        """Resolve design geometry after managed capture and unit verification."""
        layout = JawTagLayout.yubi(side)
        parallel = development_embodiments["yubi-parallel"]
        if body.name not in ("yubi", "yubi-parallel") or (
            body.urdf.sha256 != development_embodiments[body.name].urdf.sha256
        ):
            raise EmbodimentError("unsupported recorded YUBI description")
        recorded = Kinematics.of(body.urdf_bytes)
        model = Kinematics.of(parallel.urdf_bytes)
        tags = {f"{s}_{f}_aruco_frame" for s in ("left", "right") for f in ("right", "left")}
        extra: set[str] = tags if body.name == "yubi" else set()
        if {n: j for n, j in model.joints.items() if n not in extra} != recorded.joints:
            raise EmbodimentError("the marker description changes the recorded linkage")
        roots = [m.root_frame for m in body.operator_mounts if m.site == f"{side}_hand"]
        part = next((c.part for c in body.components if c.component_id == f"{side}_jaw"), None)
        if (
            len(roots) != 1
            or not isinstance(part, GripperSpec)
            or part.dof != 1
            or part.gap_curve is None
        ):
            raise EmbodimentError("missing hand root or jaw aperture law")
        angles = np.array([k.x for k in part.gap_curve.knots])
        gaps = np.array([k.y for k in part.gap_curve.knots])
        if np.any(np.diff(gaps) <= 0):
            raise EmbodimentError("non-invertible jaw aperture law")
        drive = f"{side}_{part.joint_names[0]}"
        base = model.joints[drive].parent
        pins: list[NDArray[np.float64]] = []
        offsets: list[NDArray[np.float64]] = []
        directions: list[float] = []
        heights: list[float] = []
        for finger in ("right", "left"):
            joint = model.joints[f"{side}_{finger}_finger"]
            tag = model.joints[f"{side}_{finger}_aruco_frame"].child
            if joint.parent != base or not model.is_rigid(joint.child, tag):
                raise EmbodimentError("sticker is not attached to its finger")
            pin = np.array([joint.origin[3], joint.origin[7]])
            pose = model.pose(base, tag, {drive: 0.0})
            vector = np.array([pose[3], pose[7]]) - pin
            pins.append(pin)
            offsets.append(vector)
            directions.append(joint.axis[2] * (joint.mimic.multiplier if joint.mimic else 1))
            heights.append(pose[11])
        xy, sign = np.array(offsets), np.array(directions)
        if not np.all(np.abs(sign) == 1) or not recorded.is_rigid(roots[0], base):
            raise EmbodimentError("expected planar jaw linkage and rigid hand mount")
        return cls(
            body,
            side,
            layout,
            parallel.urdf.sha256,
            roots[0],
            base,
            recorded.pose(roots[0], base),
            np.array(pins),
            np.linalg.norm(xy, axis=1),
            sign,
            np.arctan2(sign * xy[:, 1], xy[:, 0]),
            np.array(heights),
            angles,
            gaps,
        )

    def aperture_m(self, angles: NDArray[np.float64]) -> NDArray[np.float64]:
        """Do not convert out-of-range observations into apparently valid stops."""
        return np.asarray(np.interp(angles, self.drive_rad, self.gaps_m, left=np.nan, right=np.nan))

    def marker(self, gaps_m: NDArray[np.float64], finger: NDArray[np.int64]) -> NDArray[np.float64]:
        """Hand-frame tag centres. The graph's trial steps saturate at the physical stops."""
        angle = np.interp(gaps_m, self.gaps_m, self.drive_rad) + self.zero[finger]
        xy = self.pins[finger] + self.radii[finger, None] * np.column_stack(
            (np.cos(angle), self.directions[finger] * np.sin(angle))
        )
        transform = np.asarray(self.hand_from_base).reshape(4, 4)
        return np.column_stack((xy, self.plane_z[finger])) @ transform[:3, :3].T + transform[:3, 3]

    def housing(self) -> tuple[HousingMesh, ...]:
        """Return only the recorded fixed housing, base and controller visuals."""
        model = Kinematics.of(self.body.urdf_bytes)
        links = {self.hand, self.base, model.joints[f"{self.side}_controller"].child}
        meshes: list[HousingMesh] = []
        root = ET.fromstring(self.body.urdf_bytes)  # nosec B314 - registry-owned description
        for shape in shapes(self.body, root, "visual"):
            if shape.link not in links:
                continue
            if not model.is_rigid(self.hand, shape.link):
                raise EmbodimentError("moving housing link")
            pose = compose(model.pose(self.hand, shape.link), shape.origin)
            transform = np.asarray(pose).reshape(4, 4)
            for _, _, mesh in shape.parts:
                meshes.append(
                    HousingMesh(mesh.vertices @ transform[:3, :3].T + transform[:3, 3], mesh.faces)
                )
            links.remove(shape.link)
        if links:
            raise EmbodimentError(f"missing housing visuals: {sorted(links)}")
        return tuple(meshes)
