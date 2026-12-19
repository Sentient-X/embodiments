"""Inspection uses the same indexed hardware and calibrated quantities as commissioning."""

import pytest
from sx_contracts import Sha256Digest

from sx_embodiments import embodiments
from sx_embodiments.calibration import (
    CalibrationError,
    CalibrationMethod,
    DynamicsCalibration,
    JointFriction,
    LinkInertia,
    Measurement,
)
from sx_embodiments.inspection import dynamics_readings, servo_readings, simulated_ports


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


def test_center_of_mass_is_derived_in_link_coordinates_and_friction_is_per_joint() -> None:
    fit = DynamicsCalibration(
        description_sha256=Sha256Digest("a" * 64),
        stiction_velocity=0.05,
        links=(
            LinkInertia("arm", 2, (0.2, 0, 0), (0.02, 0, 0, 0.04, 0, 0.04)),
            LinkInertia("tool", 0, (0, 0, 0), (0, 0, 0, 0, 0, 0)),
        ),
        joints=(JointFriction("pitch", 0.3, 0.1, 0.002, velocity_deadband=0.01),),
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
