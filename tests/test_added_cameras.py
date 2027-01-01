"""A camera added to one robot is a camera of that robot everywhere its body is read, while every
document of the robot goes on naming the registered body."""

from __future__ import annotations

import json
import math
from collections.abc import Iterable
from dataclasses import dataclass, replace

import pytest
from sx_contracts import Sha256Digest
from sx_contracts.identity import JsonValue

from sx_embodiments import Embodiment, development_embodiments, embodiments
from sx_embodiments.anatomy import anatomy
from sx_embodiments.assembly import Pose
from sx_embodiments.calibration import (
    Calibration,
    CalibrationId,
    CalibrationMethod,
    CameraUnitCalibration,
    Measurement,
    RigidCalibration,
    RigidReference,
    UnitSerial,
    calibration_id,
    matrix_from_pose,
)
from sx_embodiments.composition import PlacedEmbodiment, compose_embodiments
from sx_embodiments.identity import EmbodimentId
from sx_embodiments.instance import (
    AddedCamera,
    InstanceError,
    MemberInstance,
    PlacedUnit,
    ResolvedInstance,
    RobotConfiguration,
    Slot,
    SlotKind,
    compose_instances,
    drive_document,
    installed_configuration,
    nominal_instance,
    registered_module,
    resolve,
    slots,
)
from sx_embodiments.kinematics import Kinematics, Transform, from_xyz_rpy
from sx_embodiments.known import facing, realsense
from sx_embodiments.mechanical import Module
from sx_embodiments.media import media_document

HEAD = "sentient-humanoid-head-camera"
#: A RealSense with one stream at a registered camera's optics; the registry has none of its own.
D405 = realsense.realsense_module(
    "d405",
    {
        "color": next(
            camera.camera
            for camera in development_embodiments["sentient-humanoid"].cameras
            if camera.name == "head"
        )
    },
)
UNRECORDED = Measurement(CalibrationMethod.UNRECORDED, None)


@dataclass(frozen=True, slots=True)
class Case:
    body: Embodiment
    link: str
    module: Module
    camera: str
    #: The hand or the gaze it is a view of, and what else that one sees with.
    sees: str
    beside: tuple[str, ...] = ()


CASES = {
    "wrist": Case(embodiments["so101"], "gripper_link", D405, "color", "jaw"),
    "root": Case(embodiments["franka"], "panda_link0", registered_module(HEAD), "head", "cell"),
    "head": Case(
        development_embodiments["sentient-humanoid"], "head_link", D405, "color", "torso", ("head",)
    ),
}


def _modules(module_id: str) -> Module:
    return D405 if module_id == D405.module_id else registered_module(module_id)


def _robot(
    case: Case, calibrations: Iterable[Calibration] = ()
) -> tuple[RobotConfiguration, ResolvedInstance]:
    selected = tuple(calibrations)
    pose = Pose((0.03, 0.0, 0.05), (0.0, 0.2, 0.0))
    configuration = RobotConfiguration.of(
        case.body.id,
        {Slot(SlotKind.CAMERA, f"cell.{case.camera}"): UnitSerial("cam-1")},
        selected,
        (AddedCamera("cell", case.module, case.link, pose),),
    )
    return configuration, resolve(case.body, configuration, selected)


def _last(document: dict[str, JsonValue], key: str) -> dict[str, JsonValue]:
    entries = document[key]
    assert isinstance(entries, list)
    entry = entries[-1]
    assert isinstance(entry, dict)
    return entry


def _frame(case: Case) -> str:
    fitted = _robot(case)[0].fitted(case.body)
    return next(c.frame for c in fitted.cameras if c.name == f"cell.{case.camera}")


@pytest.mark.parametrize("name", CASES)
def test_the_added_camera_is_a_view_of_what_carries_it(name: str) -> None:
    case = CASES[name]
    configuration, robot = _robot(case)
    view = robot.body(case.body)
    added = f"cell.{case.camera}"
    assert [c.name for c in view.cameras] == [*(c.name for c in case.body.cameras), added]
    found, design = anatomy(view), anatomy(case.body)
    seen = {hand.name: hand.views for hand in found.hands}
    seen |= {gaze.name: gaze.views for gaze in found.gazes}
    # A camera nothing turns is a view of its own, by its own name.
    assert seen[added if name == "root" else case.sees] == (*case.beside, added)
    assert sum(added in views for views in seen.values()) == 1
    # Everything else about the body is the design's, in the design's order and names.
    assert [hand.name for hand in found.hands] == [hand.name for hand in design.hands]
    assert view.state == case.body.state and view.joint_names == case.body.joint_names
    assert (facing(view), view.name) == (facing(case.body), case.body.name)
    assert set(slots(view)) - set(slots(case.body)) == {Slot(SlotKind.CAMERA, added)}
    here, there = Kinematics.of(view.urdf_bytes), Kinematics.of(case.body.urdf_bytes)
    assert here.root == there.root
    assert all(here.joints[joint] == there.joints[joint] for joint in there.joints)
    # Its housing stands where it was put, on the link it was put on.
    assert here.pose(case.link, "cell/seat") == pytest.approx(
        from_xyz_rpy((0.03, 0.0, 0.05), (0.0, 0.2, 0.0))
    )
    assert configuration.embodiment == case.body.id != view.id


@pytest.mark.parametrize("name", CASES)
def test_every_document_names_the_registered_body(name: str) -> None:
    case = CASES[name]
    configuration, robot = _robot(case)
    plan = media_document(case.body, robot)
    assert (plan["embodiment"], plan["instance"]) == (str(case.body.id), str(configuration.id))
    tracks = plan["tracks"]
    assert isinstance(tracks, list) and len(tracks) == len(case.body.cameras) + 1
    track = _last(plan, "tracks")
    view = _last(track, "views")
    assert track["track"] == f"cell-{case.camera}"
    assert (view["camera"], view["unit"]) == (f"cell.{case.camera}", "cam-1")
    drive = drive_document(case.body, robot)
    nominal = drive_document(case.body, resolve(case.body, nominal_instance(case.body), ()))
    assert drive == {**nominal, "instance": str(configuration.id)}
    # The document reads back as the configuration it was, and renders the same robot.
    stored = json.loads(json.dumps(configuration.to_dict()))
    again = RobotConfiguration.from_dict(stored, _modules)
    assert (again, again.id) == (configuration, configuration.id)
    assert again.fitted(case.body).id == configuration.fitted(case.body).id


@pytest.mark.parametrize("name", CASES)
def test_a_measured_camera_stands_where_it_was_measured_with_its_own_lens(name: str) -> None:
    case = CASES[name]
    frame = _frame(case)
    measured: Transform = matrix_from_pose(
        (0.04, 0.01, 0.06), (0.0, math.sin(0.1), 0.0, math.cos(0.1))
    )
    mount = RigidCalibration(
        case.link,
        frame,
        measured,
        RigidReference.ABSOLUTE,
        None,
        (UnitSerial("cam-1"),),
        UNRECORDED,
    )
    nominal = _robot(case)[1].camera(f"cell.{case.camera}").nominal
    lens = CameraUnitCalibration(
        UnitSerial("cam-1"),
        nominal.width,
        nominal.height,
        (900.0, 0.0, 640.0, 0.0, 900.0, 360.0, 0.0, 0.0, 1.0),
        "plumb_bob",
        (0.1, 0.0, 0.0, 0.0, 0.0),
        UNRECORDED,
    )
    _, robot = _robot(case, (mount, lens))
    assert robot.camera(f"cell.{case.camera}").calibration == lens
    assert robot.kinematics(case.body).pose(case.link, frame) == pytest.approx(measured, abs=1e-9)
    built = Kinematics.of(robot.body(case.body).urdf_bytes)
    assert built.pose(case.link, frame) == pytest.approx(measured, abs=1e-9)
    view = _last(_last(media_document(case.body, robot), "tracks"), "views")
    assert view["calibration"] == str(calibration_id(lens))
    assert _last(view, "chain")["origin"] == list(measured)
    # No design transform exists to correct.
    correction = replace(
        mount, reference=RigidReference.DESCRIPTION, description_sha256=case.body.urdf.sha256
    )
    _, robot = _robot(case, (correction,))
    assert robot.frames == ()
    [aside] = robot.set_aside
    assert "this robot has no link" in aside.reason


def test_what_cannot_stand_on_the_body_is_refused() -> None:
    body = development_embodiments["sentient-humanoid"]

    def fitted(name: str, module: Module, link: str = "head_link") -> Embodiment:
        camera = AddedCamera(name, module, link)
        return RobotConfiguration.of(body.id, {}, (), (camera,)).fitted(body)

    for taken in ("head", "head_link"):  # a camera's name, a link's
        with pytest.raises(InstanceError, match="already has that name"):
            fitted(taken, D405)
    with pytest.raises(InstanceError, match="no link 'nowhere'"):
        fitted("cell", D405, "nowhere")
    with pytest.raises(InstanceError, match="not a camera module"):
        fitted("cell", registered_module("piper-gripper"))
    with pytest.raises(InstanceError, match="at least one component"):  # no stream is on
        fitted("cell", realsense.realsense_module("d405"))
    with pytest.raises(InstanceError, match="names no camera"):
        AddedCamera("Left/cell", D405, "head_link")
    twice = (AddedCamera("cell", D405, "head_link"), AddedCamera("cell", D405, "chest_link"))
    with pytest.raises(InstanceError, match="repeated or out of order"):
        RobotConfiguration.of(body.id, {}, (), twice)
    with pytest.raises(InstanceError, match="different embodiment"):
        RobotConfiguration.of(body.id, {}, (), twice[:1]).fitted(embodiments["so101"])


def test_a_camera_is_commissioned_with_the_robot_it_was_added_to() -> None:
    case = CASES["wrist"]
    added = AddedCamera("cell", case.module, case.link)
    placed = installed_configuration(
        case.body, {"cell.color": "cam-1"}, components={}, cameras=(added,)
    )
    assert placed.placements(SlotKind.CAMERA) == {"cell.color": "cam-1"}
    assert placed.cameras == (added,)
    with pytest.raises(InstanceError, match=r"no camera of this name: cell\.color"):
        installed_configuration(case.body, {"cell.color": "cam-1"}, components={})


def test_a_cell_keeps_the_camera_added_to_one_of_its_members() -> None:
    case = CASES["wrist"]
    frame = _frame(case)
    measured = matrix_from_pose((0.04, 0.01, 0.06), (0.0, 0.0, 0.0, 1.0))
    mount = RigidCalibration(
        case.link,
        frame,
        measured,
        RigidReference.ABSOLUTE,
        None,
        (UnitSerial("cam-1"),),
        UNRECORDED,
    )
    configuration, _ = _robot(case, (mount,))
    cell = compose_embodiments(
        "pair",
        {
            "left": PlacedEmbodiment(case.body, xyz=(0.0, 0.3, 0.0)),
            "right": PlacedEmbodiment(case.body, xyz=(0.0, -0.3, 0.0)),
        },
        label="Pair",
    )
    over = AddedCamera("over", D405, "assembly", Pose((0.3, 0.0, 1.0), (0.0, math.pi / 2, 0.0)))
    built, calibrations = compose_instances(
        cell, {"left": MemberInstance(configuration, (mount,))}, cameras=(over,)
    )
    robot = resolve(cell, built, calibrations)
    assert built.placements(SlotKind.CAMERA) == {"left_cell.color": "cam-1"}
    kinematics = robot.kinematics(cell)
    assert kinematics.pose(f"left/{case.link}", f"left_{frame}") == pytest.approx(measured)
    found = anatomy(robot.body(cell))
    assert {hand.name: hand.views for hand in found.hands} == {
        "left": ("left_cell.color",),
        "right": (),
    }
    assert [gaze.views for gaze in found.gazes] == [("over.color",)]


def test_a_robot_with_no_added_camera_keeps_its_bytes_and_its_id() -> None:
    """Ids taken before a configuration could carry cameras: Fleet and every station hold them."""
    configuration = RobotConfiguration(
        EmbodimentId("a" * 64),
        (PlacedUnit(Slot(SlotKind.CAMERA, "head"), UnitSerial("s1")),),
        (CalibrationId(Sha256Digest("b" * 64)),),
    )
    assert json.dumps(configuration.to_dict()) == (
        '{"schema": "sx.robot-instance/v1", "embodiment": "' + "a" * 64 + '", "units": '
        '[{"kind": "camera", "slot": "head", "unit": "s1"}], "calibrations": ["' + "b" * 64 + '"]}'
    )
    assert configuration.id == "c7f62c5eb426f2d021bbd4377726900678f1886974e9d4e47f2dbb6f39571a30"
    assert RobotConfiguration.from_dict(configuration.to_dict()) == configuration
    for body in (embodiments["so101"], embodiments["franka"]):
        assert nominal_instance(body).fitted(body) is body
        assert resolve(body, nominal_instance(body), ()).body(body) is body
    # One robot has one document: an empty list is not another way to add nothing.
    with pytest.raises(InstanceError, match="names none"):
        RobotConfiguration.from_dict({**configuration.to_dict(), "cameras": []})


def test_the_station_and_the_registry_agree_on_a_configuration_s_id() -> None:
    """``edge/station/src/robot/identity.rs`` holds this document and id: a pose's numbers are
    the first a configuration carries, and both sides spell them alike."""
    pose = Pose((1e-05, -0.0, 1.2000000000000002), (0, math.pi, 1 / 3))
    configuration = RobotConfiguration.of(
        EmbodimentId("a" * 64),
        {Slot(SlotKind.CAMERA, "cell.head"): UnitSerial("n°7")},
        (),
        (AddedCamera("cell", registered_module(HEAD), "humanoid_origin", pose),),
    )
    assert configuration.id == "017597d719a2ae350acd0b166dd5a1718aaebdb0c7ec9531dbd1f8444fdff359"
    assert RobotConfiguration.from_dict(configuration.to_dict()).id == configuration.id
    unknown = {**configuration.cameras[0].to_dict(), "module": "gone"}
    with pytest.raises(InstanceError, match="unknown model: gone"):
        RobotConfiguration.from_dict({**configuration.to_dict(), "cameras": [unknown]})
    flat = {**configuration.cameras[0].to_dict(), "xyz": "here"}
    with pytest.raises(InstanceError, match=r"^an added camera's details are incomplete$"):
        RobotConfiguration.from_dict({**configuration.to_dict(), "cameras": [flat]})
