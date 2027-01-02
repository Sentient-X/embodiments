"""``bimanual-piperx``: AgileX's PiPER X facts, and one cell's measured calibration on it."""

import json
import math
from pathlib import Path
from typing import cast

import pytest

from sx_embodiments import Embodiment, development_embodiments
from sx_embodiments.anatomy import anatomy
from sx_embodiments.calibration import (
    Calibration,
    CalibrationMethod,
    RigidCalibration,
    RigidReference,
    calibration_from_dict,
    calibration_id,
)
from sx_embodiments.instance import ResolvedInstance, RobotConfiguration, resolve
from sx_embodiments.kinematics import Kinematics, Transform, compose, from_xyz_rpy
from sx_embodiments.known.piper_x import PIPER_X_GRIPPER_MODULE, PIPER_X_MODULE
from sx_embodiments.layout import Bounds

DOCUMENTS = Path(__file__).resolve().parents[1] / "docs/calibration/bimanual-piperx"

#: Where the cell's own calibrated URDF, made outside this repository, puts each base in its
#: world and each camera body on its mount (xyz, rpy as printed). The documents were converted
#: from the cell's calibration file, not from that URDF, so this checks the conversion.
CELL_BASES = {
    "left": ((0.0012, 0.4012, 0.0), (0.0, 0.0, 0.0015)),
    "right": ((-0.0037169, -0.4002889, 0.0058007), (-0.00844372, -0.00721947, 0.01903049)),
}
CELL_WRIST_CAMERAS = {
    "left": ((-0.0704932, 0.0088144, 0.0726213), (-0.03640759, -1.29116447, 0.04076445)),
    "right": ((-0.0693229, 0.0092735, 0.070819), (0.01269237, -1.2984438, -0.0172737)),
}
CELL_OVERHEAD = ((-0.0273225, -0.080537, 0.8426915), (-0.70656619, 1.53269718, -0.68944699))
#: A camera's body frame (x out of the lens) to its optical frame (z out of the lens).
OPTICAL = from_xyz_rpy((0.0, 0.0, 0.0), (-math.pi / 2, 0.0, -math.pi / 2))
#: The cell's URDF mounts the wrist camera on ``gripper_base``, which is here on ``link6``.
GRIPPER_BASE = from_xyz_rpy((0.0, 0.0, 0.0045), (0.0, 0.0, 1.5707963))


@pytest.fixture(scope="module")
def body() -> Embodiment:
    return development_embodiments["bimanual-piperx"]


def _calibrations() -> tuple[Calibration, ...]:
    return tuple(
        calibration_from_dict(document)
        for name in ("lenses.json", "calibration.json")
        for document in cast("list[dict[str, object]]", json.loads((DOCUMENTS / name).read_text()))
    )


@pytest.fixture(scope="module")
def robot(body: Embodiment) -> ResolvedInstance:
    configuration = RobotConfiguration.from_dict(
        json.loads((DOCUMENTS / "configuration.json").read_text())
    )
    return resolve(body, configuration, _calibrations())


def _near(found: Transform, expected: Transform) -> None:
    # The cell's URDF prints seven decimals of a metre and eight of a radian.
    assert found[:12] == pytest.approx(expected[:12], abs=5e-6)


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
    assert {camera.name: camera.camera.model for camera in body.cameras} == {
        "left_wrist_camera_color": "realsense_d405",
        "right_wrist_camera_color": "realsense_d405",
        "overhead_camera_color": "realsense_d415",
    }


def test_the_gripper_is_what_is_fitted_on_the_flange(body: Embodiment) -> None:
    flange, wrist = PIPER_X_MODULE.sockets
    assert flange.fitted is PIPER_X_GRIPPER_MODULE and flange.link == wrist.link == "link6"
    assert [c.instance for c in body.components if c.instance.endswith(("arm", "gripper"))] == [
        "left_arm",
        "left_gripper",
        "right_arm",
        "right_gripper",
    ]
    kinematics = Kinematics.of(body.urdf_bytes)
    for hand in anatomy(body).hands:
        assert hand.grasp is not None and hand.travel_m == (0.0, 0.1)
        # The grasp point is between the fingers' meeting flats, 5 mm short of their tips.
        side = hand.name
        tip = kinematics.pose(f"{side}_link6", f"{side}_gripper_link1", {f"{side}_gripper": 0.0})
        reach = compose(kinematics.pose(f"{side}_link6", hand.frame), hand.grasp)
        assert reach[11] == pytest.approx(tip[11] - 0.005, abs=1e-9)
        assert (reach[3], reach[7]) == pytest.approx((0.0, 0.0), abs=1e-9)


def test_the_committed_configuration_selects_the_committed_calibration(
    body: Embodiment, robot: ResolvedInstance
) -> None:
    assert robot.instance.embodiment == body.id
    assert set(robot.instance.calibrations) == {calibration_id(item) for item in _calibrations()}
    assert not robot.set_aside
    assert {camera.name: camera.unit for camera in robot.cameras} == {
        "left_wrist_camera_color": "352122273326/color",
        "right_wrist_camera_color": "352122273137/color",
        "overhead_camera_color": "349222064651/color",
    }
    for camera in robot.cameras:
        assert camera.calibration is not None
        assert camera.calibration.measurement.method is CalibrationMethod.VENDOR_FACTORY
    assert {(f.calibration.parent_frame, f.calibration.child_frame) for f in robot.frames} == {
        ("cell_origin", "left_base_link"),
        ("cell_origin", "right_base_link"),
        ("left_link6", "left_wrist_camera_color_optical_frame"),
        ("right_link6", "right_wrist_camera_color_optical_frame"),
        ("cell_origin", "overhead_camera_color_optical_frame"),
    }
    assert all(f.calibration.reference is RigidReference.ABSOLUTE for f in robot.frames)


def test_the_nominal_optics_are_one_measured_unit(
    body: Embodiment, robot: ResolvedInstance
) -> None:
    """The body's default lenses are the left wrist's and the overhead's own documents."""
    measured = {camera.name: camera for camera in robot.cameras}
    for name in ("left_wrist_camera_color", "overhead_camera_color"):
        optics = next(c.camera.optics for c in body.cameras if c.name == name)
        document = measured[name].calibration
        assert document is not None and optics.source is not None
        assert optics.source.revision == measured[name].measured
        assert optics.image_from_camera == document.image_from_camera
        assert optics.distortion_coefficients == document.distortion_coefficients


def test_the_built_robot_stands_where_the_cells_own_urdf_puts_it(
    body: Embodiment, robot: ResolvedInstance
) -> None:
    built = robot.kinematics(body)
    for side in ("left", "right"):
        _near(built.pose("cell_origin", f"{side}_base_link"), from_xyz_rpy(*CELL_BASES[side]))
        _near(
            built.pose(f"{side}_link6", f"{side}_wrist_camera_color_optical_frame"),
            compose(GRIPPER_BASE, from_xyz_rpy(*CELL_WRIST_CAMERAS[side]), OPTICAL),
        )
    _near(
        built.pose("cell_origin", "overhead_camera_color_optical_frame"),
        compose(from_xyz_rpy(*CELL_OVERHEAD), OPTICAL),
    )


def test_the_nominal_layout_is_near_the_measured_cell(body: Embodiment) -> None:
    """The body stays nominal, and close enough that a swapped side or axis would show."""
    kinematics = Kinematics.of(body.urdf_bytes)
    frames = [item for item in _calibrations() if isinstance(item, RigidCalibration)]
    assert len(frames) == 5
    for item in frames:
        nominal = kinematics.pose(item.parent_frame, item.child_frame)
        measured = item.parent_from_child
        assert math.dist(nominal[3:12:4], measured[3:12:4]) < 0.01, item.child_frame
        trace = sum(nominal[4 * r + c] * measured[4 * r + c] for r in range(3) for c in range(3))
        assert math.degrees(math.acos(min(1.0, (trace - 1.0) / 2.0))) < 3.0, item.child_frame
