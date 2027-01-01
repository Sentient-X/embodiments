"""Inspection uses the same indexed hardware and calibrated quantities as commissioning."""

import pytest
from sx_contracts import Sha256Digest

from sx_embodiments import embodiments
from sx_embodiments.calibration import (
    CalibrationError,
    CalibrationMethod,
    DynamicsCalibration,
    JointFriction,
    JointUnitCalibration,
    LinkInertia,
    Measurement,
)
from sx_embodiments.friction import BamFriction, FrictionModel
from sx_embodiments.inspection import (
    Reading,
    dynamics_readings,
    joint_zero_bounds,
    joint_zero_refusal,
    servo_readings,
    simulated_ports,
)


def test_a_servo_is_located_by_port_and_id_even_with_an_arbitrary_motor_key() -> None:
    body = embodiments["bimanual-so101"]
    _, tables = simulated_ports(body)
    port = "right_arm_serial"
    table = tables[port]
    table["left_shoulder_pan"] = table.pop("right_shoulder_pan")
    readings = list(servo_readings(body, port, table))
    assert all(value.target.startswith("right_") for value in readings)
    [joint] = [
        value.target for value in readings if value.quantity == "servo_id" and value.values == (1,)
    ]
    assert joint == "right_shoulder_pan"
    table["other"] = table["left_shoulder_pan"]
    with pytest.raises(CalibrationError, match="two motors"):
        list(servo_readings(body, port, table))


def test_a_zero_a_motor_turn_off_is_said_to_be_one() -> None:
    body = embodiments["so101"]
    joint = "shoulder_pan"
    accepted = joint_zero_bounds(body, joint)
    assert accepted is not None

    def refusal(zero: float) -> str | None:
        measured = Measurement(CalibrationMethod.HOMING, None)
        return joint_zero_refusal(body, joint, JointUnitCalibration(None, zero, 1, None, measured))

    assert refusal(accepted[0]) is None and refusal(accepted[1]) is None
    for zero in (accepted[0] - 0.01, accepted[1] + 0.01):
        refused = refusal(zero)
        assert refused is not None and "a whole motor turn off" in refused


def test_center_of_mass_is_derived_in_link_coordinates_and_friction_is_per_joint() -> None:
    fit = DynamicsCalibration(
        description_sha256=Sha256Digest("a" * 64),
        stiction_velocity=0.05,
        links=(
            LinkInertia("arm", 2, (0.2, 0, 0), (0.02, 0, 0, 0.04, 0, 0.04)),
            LinkInertia("tool", 0, (0, 0, 0), (0, 0, 0, 0, 0, 0)),
        ),
        joints=(JointFriction("pitch", BamFriction(0.3, 0.1).model, 0.002, 0.01),),
        units=(),
        measurement=Measurement(CalibrationMethod.DYNAMICS_IDENTIFICATION, None),
    )
    values = {(value.target, value.quantity): value for value in dynamics_readings(fit)}
    center = values["arm", "center_of_mass"]
    assert center.unit == "m" and center.values == (0.1, 0, 0)
    assert ("tool", "center_of_mass") not in values
    assert values["arm", "inertia"].values == fit.links[0].inertia
    assert values["pitch", "coulomb"].values == (0.3,)
    assert values["pitch", "velocity_deadband"].unit == "rad/s"


def test_a_friction_kind_nobody_knows_is_shown_with_every_parameter() -> None:
    def shown(model: FrictionModel) -> list[Reading]:
        fit = DynamicsCalibration(
            description_sha256=Sha256Digest("a" * 64),
            stiction_velocity=0.05,
            links=(),
            joints=(JointFriction("pitch", model),),
            units=(),
            measurement=Measurement(CalibrationMethod.DYNAMICS_IDENTIFICATION, None),
        )
        own = {"armature", "velocity_deadband"}
        return [
            item
            for item in dynamics_readings(fit)
            if item.target == "pitch" and item.quantity not in own
        ]

    table = FrictionModel("table", {"gain": 2, "curve": [0.1, 0.2], "smooth": True})
    assert sorted(shown(table), key=lambda item: item.quantity) == [
        Reading("pitch", "table.curve", "", ()),
        Reading("pitch", "table.gain", "", (2.0,)),
        Reading("pitch", "table.smooth", "", ()),
    ]
    assert shown(FrictionModel("learned", {})) == [Reading("pitch", "learned", "", ())]
