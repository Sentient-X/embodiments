"""Recorded YUBI geometry. No lookup of today's body or per-unit measurements."""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING

from .errors import EmbodimentError
from .instance import wrist_frame
from .kinematics import Kinematics
from .known import recorded_streams_of
from .media import translation_rotation
from .parts import GripperSpec
from .recorded_streams import Measurand

if TYPE_CHECKING:
    from .embodiment import Embodiment


@dataclass(frozen=True, slots=True)
class DesignMount:
    """One rigid edge of the pinned description, independent of controller corrections."""

    parent: str
    child: str
    translation_m: tuple[float, float, float]
    rotation_xyzw: tuple[float, float, float, float]

    @classmethod
    def of(cls, urdf: bytes, parent: str, child: str) -> DesignMount:
        model = Kinematics.of(urdf)
        if not model.is_rigid(parent, child):
            raise EmbodimentError(f"{child} is not rigid in {parent}")
        return cls(parent, child, *translation_rotation(model.pose(parent, child)))


@dataclass(frozen=True, slots=True)
class RecordedHand:
    """The physical gap range and design wrist for a stream of recorded jaw gaps."""

    gap_range_m: tuple[float, float]
    wrist: DesignMount

    @classmethod
    def of(cls, body: Embodiment, side: str, encoder_stream: str) -> RecordedHand:
        wrist = wrist_frame(body, side)
        roots = [m.root_frame for m in body.operator_mounts if m.site == f"{side}_hand"]
        if len(roots) != 1:
            raise EmbodimentError(f"expected one {side} hand mount")
        jaw = f"{side}_jaw"
        bound = [c for c in recorded_streams_of(str(body.name)).coordinates if c.component == jaw]
        if len(bound) != 1 or bound[0].stream.topic != encoder_stream:
            raise EmbodimentError(f"the body does not bind {encoder_stream} to {jaw}")
        if bound[0].measurand is not Measurand.JAW_APERTURE_M:
            raise EmbodimentError(f"{jaw} is recorded as {bound[0].measurand}, not a gap")
        part = next((c.part for c in body.components if c.component_id == jaw), None)
        if not isinstance(part, GripperSpec) or part.dof != 1 or part.gap_curve is None:
            raise EmbodimentError(f"{jaw} has no gap curve")
        closed = part.aperture_from_drive(part.joint_lower[0])
        opened = part.aperture_from_drive(part.joint_upper[0])
        if not opened > closed >= 0:
            raise EmbodimentError(f"{jaw}: gap curve does not open")
        return cls((closed, opened), DesignMount.of(body.urdf_bytes, roots[0], wrist))
