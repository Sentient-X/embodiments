"""A built unit's tree is its description with every measured rigid edge where it was measured."""

import math
from dataclasses import replace
from datetime import UTC, datetime

import pytest

from sx_embodiments import (
    PlacedEmbodiment,
    compose_embodiments,
    development_embodiments,
    embodiments,
)
from sx_embodiments.anatomy import anatomy
from sx_embodiments.calibration import (
    CalibrationMethod,
    Evidence,
    EvidenceKind,
    Measurement,
    Residual,
    ResidualUnit,
    RigidCalibration,
    RigidReference,
)
from sx_embodiments.instance import RobotConfiguration, resolve
from sx_embodiments.kinematics import Kinematics, Transform, compose, from_xyz_rpy, invert
from sx_embodiments.known import realsense

BODY = development_embodiments["sentient-static-upper-body"]
WRIST, BASE, TCP = "left_wrist_roll_link", "left_gripper_base_link", "left_gripper_tcp"
MEASURED = Measurement(
    CalibrationMethod.CHECKERBOARD,
    datetime(2026, 12, 31, 4, 0, tzinfo=UTC),
    Residual(0.3, ResidualUnit.PIXEL),
    (Evidence(EvidenceKind.IMAGE, "c" * 64),),
)


def _edge(parent: str, child: str, parent_from_child: Transform) -> RigidCalibration:
    return RigidCalibration(
        parent,
        child,
        parent_from_child,
        RigidReference.ABSOLUTE,
        None,
        (),
        MEASURED,
    )


def _built(*edges: RigidCalibration) -> Kinematics:
    return resolve(BODY, RobotConfiguration.of(BODY.id, {}, edges), edges).kinematics(BODY)


def test_an_edge_across_fixed_joints_is_placed_from_either_end() -> None:
    design = Kinematics.of(BODY.urdf_bytes)
    measured = compose(design.pose(WRIST, TCP), from_xyz_rpy((0.003, 0.0, 0.0), (0.0, 0.0, 0.01)))
    down = design.placed(WRIST, TCP, measured)
    assert down.pose(WRIST, TCP) == pytest.approx(measured)
    # Only the joint that hangs the tool point moved: the gripper's base stands as designed.
    assert down.pose(WRIST, BASE) == design.pose(WRIST, BASE)
    # Stated child first, the same measurement places the same tree.
    up = design.placed(TCP, WRIST, invert(measured))
    assert up.pose(WRIST, TCP) == pytest.approx(measured)
    with pytest.raises(Exception, match="not a rigid edge"):
        design.placed("base_link", TCP, measured)


def test_nested_measurements_all_hold_whatever_order_they_are_kept_in() -> None:
    design = Kinematics.of(BODY.urdf_bytes)
    for seed in range(8):
        shift = 0.001 * (seed + 1)
        base = compose(design.pose(WRIST, BASE), from_xyz_rpy((shift, 0.0, 0.0), (0.0, 0.0, 0.0)))
        tcp = compose(design.pose(WRIST, TCP), from_xyz_rpy((0.0, shift, 0.0), (0.0, 0.02, 0.0)))
        built = _built(_edge(WRIST, TCP, tcp), _edge(WRIST, BASE, base))
        assert built.pose(WRIST, BASE) == pytest.approx(base, abs=1e-12)
        assert built.pose(WRIST, TCP) == pytest.approx(tcp, abs=1e-12)


def test_of_measurements_that_cannot_both_hold_the_newer_stands() -> None:
    design = Kinematics.of(BODY.urdf_bytes)
    off = from_xyz_rpy((0.005, 0.0, 0.0), (0.0, 0.0, 0.0))
    # Both place the one joint that hangs the tool point, and disagree about where.
    from_wrist = _edge(WRIST, TCP, compose(design.pose(WRIST, TCP), off))
    from_base = _edge(BASE, TCP, design.pose(BASE, TCP))
    assert _built(from_wrist, from_base).pose(WRIST, TCP) == design.pose(WRIST, TCP)
    newer = replace(
        from_wrist,
        measurement=replace(MEASURED, measured_at=datetime(2027, 1, 1, tzinfo=UTC)),
    )
    for edges in ((newer, from_base), (from_base, newer)):
        built = _built(*edges)
        assert built.pose(WRIST, TCP) == pytest.approx(newer.parent_from_child)
    again = replace(newer, parent_from_child=from_base.parent_from_child)
    robot = resolve(
        BODY, RobotConfiguration.of(BODY.id, {}, (newer, from_base)), (newer, from_base)
    )
    [aside] = robot.set_aside
    assert aside.calibration == from_base
    assert "cannot stand where it was measured" in aside.reason
    # The same edge measured twice is one or the other, never both.
    assert _built(newer, again).pose(WRIST, TCP) == design.pose(WRIST, TCP)


def test_an_edge_that_is_not_rigid_leaves_the_design_s_and_every_other_edge() -> None:
    design = Kinematics.of(BODY.urdf_bytes)
    good = compose(design.pose(WRIST, BASE), from_xyz_rpy((0.004, 0.0, 0.0), (0.0, 0.0, 0.0)))
    moving = _edge("base_link", TCP, design.pose(WRIST, TCP))
    built = _built(moving, _edge(WRIST, BASE, good))
    assert built.pose(WRIST, BASE) == pytest.approx(good)
    rest = dict.fromkeys(design.independent, 0.0)
    assert built.pose(BASE, TCP, rest) == design.pose(BASE, TCP, rest)
    # The whole body still reads as one: what draws it and what reaches with it are given it.
    edges = (moving,)
    robot = resolve(BODY, RobotConfiguration.of(BODY.id, {}, edges), edges)
    assert robot.body(BODY) is BODY and len(robot.set_aside) == 1


def test_a_limit_the_description_cannot_state_is_left_out_not_refused() -> None:
    urdf = (
        b'<robot name="r"><link name="a"/><link name="b"/><link name="c"/>'
        b'<joint name="j" type="revolute"><parent link="a"/><child link="b"/><axis xyz="0 0 1"/>'
        b'<limit lower="-inf" upper="1.5" effort="inf" velocity=""/></joint>'
        b'<joint name="k" type="continuous"><parent link="b"/><child link="c"/>'
        b'<axis xyz="0 0 1"/></joint></robot>'
    )
    tree = Kinematics.of(urdf)
    limit = tree.joints["j"].limit
    assert limit is not None
    assert (limit.lower, limit.upper, limit.effort, limit.velocity) == (None, 1.5, None, None)
    assert tree.joints["k"].limit is None


def test_fixed_cameras_are_each_a_view_and_a_fixed_gripper_takes_none_of_them() -> None:
    head = development_embodiments["sentient-humanoid"]
    optics = next(camera.camera for camera in head.cameras if camera.name == "head")
    camera = realsense.realsense_module("d405", {"color": optics})
    down = (0.0, math.pi / 2, 0.0)
    cell = compose_embodiments(
        "watched",
        {
            "arm": PlacedEmbodiment(embodiments["piper"]),
            "near": PlacedEmbodiment(camera, xyz=(0.3, 0.0, 1.0), rpy=down),
            "far": PlacedEmbodiment(camera, xyz=(0.3, 1.0, 1.0), rpy=down),
        },
        label="Watched",
    )
    found = anatomy(cell)
    assert [gaze.views for gaze in found.gazes] == [("near.color",), ("far.color",)]
    # Two fixed views and nothing that turns: the body looks nowhere in particular.
    assert found.gaze is None and all(hand.views == () for hand in found.hands)
