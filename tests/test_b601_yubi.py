"""The station geometry, motors and media describe the same two sides."""

import xml.etree.ElementTree as ET

import pytest

from sx_embodiments import CoordinateUnit, development_embodiments, embodiments
from sx_embodiments.buses import driven_axes
from sx_embodiments.calibrate.motion import joint_motion
from sx_embodiments.errors import LayoutError
from sx_embodiments.instance import nominal_instance, resolve
from sx_embodiments.known import motion_blocked
from sx_embodiments.media import media_document


def test_b601_yubi_two_buses_and_native_jaw_travel() -> None:
    body = development_embodiments["bimanual-b601-yubi"]
    assert development_embodiments[body.id] is body
    axes = driven_axes(body)
    assert len(axes) == 14
    root = ET.fromstring(body.urdf_bytes)
    for index, side in enumerate(("left", "right")):
        arm = axes[index * 7 : (index + 1) * 7]
        assert [a.binding.bus_id for a in arm] == list(range(1, 8))
        assert {a.port for a in arm} == {f"{side}_arm_can"}
        assert [a.joint for a in arm] == [f"{side}_joint{i}" for i in range(1, 8)]
        assert [a.binding.sign for a in arm] == [1] * 6 + [-1]
        assert arm[-1].binding.reduction == 1.0
        assert arm[-1].coordinate.upper == 0.394269878
        for axis in arm:
            limit = root.find(f"joint[@name='{axis.joint}']/limit")
            assert limit is not None
            assert axis.coordinate.unit == CoordinateUnit.RADIAN
            assert axis.coordinate.lower == float(limit.attrib["lower"])
            assert axis.coordinate.upper == float(limit.attrib["upper"])
        mimics = root.findall(f"joint/mimic[@joint='{side}_joint7']")
        assert len(mimics) == 6
        assert {float(m.attrib["multiplier"]) for m in mimics} == {-1.66666667, 1.66666667}


def test_b601_yubi_keeps_measured_placement_and_optical_frames() -> None:
    body = development_embodiments["bimanual-b601-yubi"]
    root = ET.fromstring(body.urdf_bytes)
    left = root.find("joint[@name='world_to_left']/origin")
    assert left is not None
    assert list(map(float, left.attrib["xyz"].split())) == pytest.approx(
        [-0.00766723194, 0.496618717, 0]
    )
    assert float(left.attrib["rpy"].split()[-1]) == pytest.approx(0.0182132999)
    plan = media_document(body, resolve(body, nominal_instance(body), ()))
    tracks = plan["tracks"]
    assert isinstance(tracks, list)
    assert len(tracks) == 3
    for track, side in zip(tracks, ("left", "right", "top"), strict=True):
        assert isinstance(track, dict)
        views = track["views"]
        assert isinstance(views, list) and len(views) == 1
        view = views[0]
        assert isinstance(view, dict)
        if side == "top":
            assert view["mount_frame"] == "top_camera"
            assert view["moves_with"] == []
            assert view["root_from_mount"] is not None
            assert (view["width"], view["height"]) == (1280, 800)
        else:
            assert view["mount_frame"] == f"{side}_hand_cam_optical"
            assert view["moves_with"] == [f"{side}_joint{i}" for i in range(1, 7)]
            assert (view["width"], view["height"]) == (640, 480)
            assert view["distortion_model"] == "equidistant"
            assert view["calibration"] is None


def test_station_is_held_back_from_motion() -> None:
    name = "bimanual-b601-yubi"
    assert name not in embodiments
    assert motion_blocked(name)
    with pytest.raises(LayoutError, match="left_joint2 cannot hold"):
        joint_motion(development_embodiments[name])
