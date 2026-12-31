"""Every body answers the same questions: its hands, where it looks, its joint groups."""

import json

import pytest
from sx_geometry.frames import Direction

from sx_embodiments import development_embodiments, embodiments
from sx_embodiments.anatomy import AnatomyError, anatomy, tool_point
from sx_embodiments.embodiment import Embodiment
from sx_embodiments.kinematics import JointType, Kinematics
from sx_embodiments.known import tool_points_checked_of
from sx_embodiments.tool_frames import tool_frames

BODIES: dict[str, Embodiment] = {**embodiments, **development_embodiments}


@pytest.mark.parametrize("name", sorted(BODIES))
def test_every_body_has_an_anatomy_its_description_agrees_with(name: str) -> None:
    body = BODIES[name]
    found = anatomy(body)
    kinematics = Kinematics.of(body.urdf_bytes)
    assert found.root == kinematics.root
    # Every tool is one hand, and every camera rides on one hand or looks with one gaze.
    assert [hand.tool for hand in found.hands] == list(tool_frames(body))
    seen = [view for hand in found.hands for view in hand.views]
    seen += [view for gaze in found.gazes for view in gaze.views]
    assert sorted(seen) == sorted(camera.name for camera in body.cameras)
    # The groups are the state, joint for joint, and nothing is named that is not a joint.
    assert [joint for joints in found.groups.values() for joint in joints] == list(body.joint_names)
    movable = set(kinematics.independent)
    for hand in found.hands:
        assert hand.frame in kinematics.links and hand.base in kinematics.links
        assert set(hand.joints) <= movable and set(hand.drive) <= set(body.joint_names)
        assert hand.joints or hand.held or kinematics.is_rigid(found.root, hand.tool.frame)
    for gaze in found.gazes:
        assert set(gaze.joints) <= movable and set(gaze.frames) <= kinematics.links
    # Ready is total: a position for every joint that has one, so every frame can be placed.
    placed = {
        name
        for name in kinematics.independent
        if kinematics.joints[name].type
        in (JointType.REVOLUTE, JointType.CONTINUOUS, JointType.PRISMATIC)
    }
    assert set(found.ready) == placed
    for name, value in found.ready.items():
        limit = kinematics.joints[name].limit
        if limit is not None:
            assert limit.lower is None or value >= limit.lower - 1e-9, name
            assert limit.upper is None or value <= limit.upper + 1e-9, name
    assert json.loads(json.dumps(found.to_json()))["embodiment"] == str(body.id)


def test_a_robot_with_a_neck_has_two_sided_hands_and_one_active_gaze() -> None:
    body = BODIES["sentient-static-upper-body"]
    found = anatomy(body)
    left, right = found.hand("left"), found.hand("right")
    assert (left.side, right.side) == (Direction.LEFT, Direction.RIGHT)
    assert (left.arm, right.arm) == ("left_arm", "right_arm")
    # The torso both arms hang from is in both hands; each arm's own joints are in one.
    shared = set(left.joints) & set(right.joints)
    assert shared == set(found.groups["torso"])
    assert set(left.joints) - shared == set(found.groups["left_arm"])
    assert not left.held and left.tracked is None
    # The derived tool points are the ones a person checked on the robot.
    checked = tool_points_checked_of("sentient-static-upper-body")
    assert checked is not None
    assert {hand.name: hand.point for hand in found.hands} == dict(checked.points)
    gaze = found.gaze
    assert gaze is not None and gaze.active and not gaze.held
    assert gaze.views == ("head_left", "head_right")
    assert set(found.groups["neck"]) <= set(gaze.joints)
    with pytest.raises(AnatomyError, match="no hand 'middle'"):
        found.hand("middle")


def test_a_gaze_looks_along_its_cameras_mean_optical_axis() -> None:
    body = BODIES["sentient-static-upper-body"]
    gaze = anatomy(body).gaze
    assert gaze is not None
    kinematics = Kinematics.of(body.urdf_bytes)
    positions = dict.fromkeys(kinematics.independent, 0.0)
    origin, axis = gaze.ray(kinematics, positions)
    eyes = [kinematics.pose(kinematics.root, frame, positions) for frame in gaze.frames]
    assert origin == pytest.approx(
        tuple(sum(eye[3 + 4 * row] for eye in eyes) / 2 for row in range(3))
    )
    assert sum(value * value for value in axis) == pytest.approx(1.0)
    assert axis == pytest.approx((eyes[0][2], eyes[0][6], eyes[0][10]), abs=1e-6)
    # Turning a neck joint turns the gaze; turning an arm does not.
    neck = dict(positions) | {anatomy(body).groups["neck"][0]: 0.4}
    arm = dict(positions) | {anatomy(body).groups["left_arm"][0]: 0.4}
    assert gaze.ray(kinematics, neck)[1] != pytest.approx(axis, abs=1e-3)
    assert gaze.ray(kinematics, arm) == (pytest.approx(origin), pytest.approx(axis))


def test_a_held_rig_names_the_frames_a_person_holds() -> None:
    found = anatomy(BODIES["yubi"])
    for side in ("left", "right"):
        hand = found.hand(side)
        assert hand.held and hand.arm is None and hand.joints == ()
        assert hand.tracked == f"quest_{side}_controller"
        assert hand.base == f"{side}_hand_root"
        travel = hand.travel_m
        assert travel is not None and travel[0] < travel[1]
        assert hand.aperture(hand.drive_at(travel[1])) == pytest.approx(travel[1])
    worn = anatomy(BODIES["das-umi-v4"])
    assert worn.gaze is not None and worn.gaze.held and worn.gaze.tracked == "quest3s_head"
    # The headset's cameras are the wearer's gaze, not either hand's view.
    assert all(hand.views == () for hand in worn.hands)


def test_a_single_arm_is_named_by_its_tool_and_a_bare_flange_has_no_drive() -> None:
    piper = anatomy(BODIES["piper"])
    assert [hand.name for hand in piper.hands] == ["gripper"]
    assert piper.hands[0].side is None and piper.hands[0].arm == "arm"
    flange = anatomy(BODIES["ur5e"]).hands[0]
    assert flange.gripper is None and flange.drive == () and flange.travel_m is None
    assert flange.point is None and flange.frame == flange.tool.frame
    with pytest.raises(AnatomyError, match="no drive-to-opening"):
        flange.drive_at(0.01)


def test_a_tool_point_is_the_link_at_the_grasp_point_never_a_name() -> None:
    body = BODIES["franka"]
    kinematics = Kinematics.of(body.urdf_bytes)
    (tool,) = tool_frames(body)
    point = tool_point(kinematics, tool)
    assert point is not None and kinematics.is_rigid(tool.frame, point)
