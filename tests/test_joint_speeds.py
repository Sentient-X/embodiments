"""Whose number a joint's speed is, on registered bodies: the motor's rating before the
description's, and a stand-in is no number at all."""

import math

import pytest

from sx_embodiments import development_embodiments, embodiments
from sx_embodiments.joint_speeds import LINKAGE, STAND_INS, joint_speeds
from sx_embodiments.kinematics import Kinematics
from sx_embodiments.layout import LinkageDrive, Passive, joint_rating
from sx_embodiments.relationships import Source, Standing

BODIES = {**dict(embodiments), **dict(development_embodiments)}


@pytest.mark.parametrize("name", sorted(BODIES))
def test_a_rating_ranks_first_and_every_speed_is_somebodys_number(name: str) -> None:
    body = BODIES[name]
    described = Kinematics.of(body.urdf_bytes).joints
    speeds = joint_speeds(body)
    assert list(speeds) == list(body.joint_names)
    for coordinate, joint in zip(body.state.coordinates, body.joint_names, strict=True):
        found = speeds[joint].in_force
        rating = joint_rating(coordinate.axis.actuation)
        if rating is not None:
            assert found is not None
            assert (found.source, found.value) == (Source.ACTUATOR_MODEL, rating.velocity)
        elif found is not None:
            limit = described[joint].limit
            assert found.source is Source.DESCRIPTION
            assert limit is not None and found.value == limit.velocity
        if found is not None:
            assert found.value is not None and math.isfinite(found.value) and found.value > 0.0


def test_a_rating_outranks_a_description_that_says_otherwise() -> None:
    pan = joint_speeds(BODIES["so101"])["shoulder_pan"]
    assert pan.in_force is not None
    assert pan.in_force.value == pytest.approx(4.717, abs=1e-3)
    assert pan.considered[1].source is Source.DESCRIPTION
    assert pan.considered[1].standing is Standing.OUTRANKED


def test_a_description_is_believed_where_no_motor_is_rated() -> None:
    found = [speed.in_force for speed in joint_speeds(BODIES["ur5e"]).values()]
    assert {item.source for item in found if item is not None} == {Source.DESCRIPTION}


def test_a_joint_no_drive_moves_has_no_speed_of_its_own() -> None:
    """A handheld jaw goes as fast as the hand that closes it, whatever its description says."""
    passive = 0
    for body in BODIES.values():
        speeds = joint_speeds(body)
        for coordinate, joint in zip(body.state.coordinates, body.joint_names, strict=True):
            if isinstance(coordinate.axis.actuation, Passive):
                passive += 1
                assert speeds[joint].in_force is None
                reference = speeds[joint].considered[1].reference
                assert reference is not None and reference.startswith("no drive moves it")
    assert passive


def test_a_rating_through_a_linkage_says_what_it_assumes() -> None:
    body = BODIES["sentient-humanoid"]
    speeds = joint_speeds(body)
    linked = 0
    for coordinate, joint in zip(body.state.coordinates, body.joint_names, strict=True):
        found = speeds[joint].in_force
        assert found is not None
        through = isinstance(coordinate.axis.actuation, LinkageDrive)
        linked += through
        assert found.reference == (LINKAGE if through else None)
    assert linked


def test_one_number_on_every_joint_and_a_slide_is_no_limit() -> None:
    """The FFW-BG2 writes 4.8 on its lift, head and arms alike; its fingers say otherwise."""
    body = BODIES["ffw-bg2"]
    known = {name for name, speed in joint_speeds(body).items() if speed.in_force is not None}
    assert known == {name for name in body.joint_names if "gripper" in name}


@pytest.mark.parametrize(
    "name", ["yor", "stararm102-ld", "sentient-humanoid-upper-body", "ffw-bg2"]
)
def test_a_stand_in_is_not_a_speed(name: str) -> None:
    speeds = joint_speeds(BODIES[name])
    reasons = {item.reason for item in STAND_INS}
    refused = [s.considered[1] for s in speeds.values() if s.considered[1].reference in reasons]
    assert refused
    assert all(item.standing is Standing.NOT_STATED and item.value is None for item in refused)
    assert any(speed.in_force is None for speed in speeds.values())


def test_every_stand_in_is_still_written_by_some_description() -> None:
    """An entry no description writes any more is deleted with the defect."""
    written: set[tuple[str, float | None]] = set()
    for body in BODIES.values():
        joints = Kinematics.of(body.urdf_bytes).joints
        parts = {item.instance: str(item.part_id) for item in body.components}
        for coordinate, joint in zip(body.state.coordinates, body.joint_names, strict=True):
            if (limit := joints[joint].limit) is not None:
                written.add((parts[str(coordinate.instance)], limit.velocity))
    for stand_in in STAND_INS:
        for part in stand_in.parts:
            assert (part, stand_in.velocity) in written
