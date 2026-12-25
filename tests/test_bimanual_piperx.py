"""``bimanual-piperx``: AgileX's PiPER X facts, and one cell's measured calibration on it."""

import json
import math
from pathlib import Path
from typing import cast

import pytest

from sx_embodiments import Embodiment, development_embodiments
from sx_embodiments.calibration import (
    Calibration,
    RigidCalibration,
    RigidReference,
    calibration_from_dict,
)
from sx_embodiments.instance import RobotConfiguration, resolve
from sx_embodiments.kinematics import Kinematics, compose
from sx_embodiments.layout import Bounds

DOCUMENTS = Path(__file__).resolve().parents[1] / "docs/calibration/bimanual-piperx"

#: ``cell_origin`` to each colour camera, top three rows, from the cell's own calibrated URDF at
#: these joints. That URDF was made outside this repository, so this checks the conversion.
JOINTS = {"left": (-1.4, 0.9, -1.1, 0.3, 0.5, -0.2), "right": (1.5, 1.1, -1.3, -0.4, 0.6, 0.25)}
MEASURED = {
    "left": (
        *(-0.93376, -0.087598, -0.347014, 0.02146),
        *(0.298075, 0.346327, -0.889499, 0.100761),
        *(0.198099, -0.934015, -0.297276, 0.519181),
    ),
    "right": (
        *(0.781069, -0.297118, 0.54923, 0.080419),
        *(-0.37063, 0.487286, 0.790687, -0.148607),
        *(-0.502559, -0.821141, 0.270483, 0.640623),
    ),
    "overhead": (
        *(-0.017045, -0.99864, 0.049281, -0.0702),
        *(-0.999386, 0.015506, -0.031435, -0.0478),
        *(0.030628, -0.049786, -0.99829, 0.8275),
    ),
}


@pytest.fixture(scope="module")
def body() -> Embodiment:
    return development_embodiments["bimanual-piperx"]


def _calibrations() -> tuple[Calibration, ...]:
    return tuple(
        calibration_from_dict(document)
        for name in ("lenses.json", "calibration.json")
        for document in cast("list[dict[str, object]]", json.loads((DOCUMENTS / name).read_text()))
    )


def _frames() -> dict[tuple[str, str], RigidCalibration]:
    return {
        (item.parent_frame, item.child_frame): item
        for item in _calibrations()
        if isinstance(item, RigidCalibration)
    }


def test_the_arms_are_piper_x_and_not_piper(body: Embodiment) -> None:
    axes = {f"{c.instance}/{c.axis.name}": c.axis.bounds for c in body.state.coordinates}
    for side in ("left", "right"):
        bounds = [axes[f"{side}_arm/joint{number}"] for number in range(1, 7)]
        limits = [(b.lower, b.upper) for b in bounds if isinstance(b, Bounds)]
        assert limits == [
            (-2.6179938, 2.6179938),
            (0.0, 3.1415926),
            (-2.9670597, 0.0),
            (-1.553343, 1.553343),
            (-1.553343, 1.553343),
            (-2.9670597, 2.9670597),
        ]
    assert {camera.name for camera in body.cameras} == {
        "left_wrist_camera_color",
        "right_wrist_camera_color",
        "overhead_camera_color",
    }


def test_the_committed_configuration_selects_the_committed_calibration(body: Embodiment) -> None:
    configuration = RobotConfiguration.from_dict(
        json.loads((DOCUMENTS / "configuration.json").read_text())
    )
    resolved = resolve(body, configuration, _calibrations())
    assert all(camera.calibration is not None for camera in resolved.cameras)
    assert len(resolved.frames) == 13


@pytest.mark.parametrize("side", ["left", "right"])
def test_calibration_reproduces_the_cells_wrist_cameras(body: Embodiment, side: str) -> None:
    kinematics, frames = Kinematics.of(body.urdf_bytes), _frames()
    positions = {f"{side}_joint{i}": value for i, value in enumerate(JOINTS[side], 1)}
    steps = [frames["cell_origin", f"{side}_base_link"].parent_from_child]
    link = f"{side}_base_link"
    for name in positions:
        joint = kinematics.joints[name]
        assert joint.parent == link
        link = joint.child
        steps.append(kinematics.pose(joint.parent, link, positions))
        correction = frames.get((joint.parent, link))
        if correction is not None:
            assert correction.reference is RigidReference.DESCRIPTION
            steps.append(correction.parent_from_child)
    base = f"{side}_gripper_base"
    steps.append(kinematics.pose(link, base))
    steps.append(frames[base, f"{side}_wrist_camera_color_optical_frame"].parent_from_child)
    # The cell's file prints joint origins to seven decimals.
    assert compose(*steps)[:12] == pytest.approx(MEASURED[side], abs=5e-6)


def test_the_nominal_layout_is_near_the_measured_cell(body: Embodiment) -> None:
    """The body stays nominal, and close enough that a swapped side or axis would show."""
    kinematics = Kinematics.of(body.urdf_bytes)
    frames = _frames()
    overhead = frames["cell_origin", "overhead_camera_color_optical_frame"].parent_from_child
    assert overhead[:12] == pytest.approx(MEASURED["overhead"], abs=5e-6)
    for (parent, child), item in frames.items():
        if item.reference is not RigidReference.ABSOLUTE:
            continue
        nominal, measured = kinematics.pose(parent, child), item.parent_from_child
        assert math.dist(nominal[3:12:4], measured[3:12:4]) < 0.01, child
        trace = sum(nominal[4 * r + c] * measured[4 * r + c] for r in range(3) for c in range(3))
        assert math.degrees(math.acos(min(1.0, (trace - 1.0) / 2.0))) < 6.0, child
