"""Inspect hardware measurements in their own frames and physical units."""

from __future__ import annotations

import math
from collections.abc import Iterator, Mapping
from dataclasses import dataclass
from typing import Final, cast

from sx_contracts.identity import JsonValue

from .buses import driven_axes
from .calibration import (
    UNCALIBRATED_ZERO,
    ActuatorUnitCalibration,
    CalibrationError,
    CameraUnitCalibration,
    DynamicsCalibration,
    JointUnitCalibration,
    RigidCalibration,
    calibration_from_dict,
)
from .embodiment import Embodiment
from .friction import BAM, BamFriction, FrictionModel, ShaftFriction
from .instance import joint_calibration_unit
from .layout import ActuatorBus, Bounds


def camera_calibration(
    document: Mapping[str, JsonValue],
) -> CameraUnitCalibration | RigidCalibration:
    """One camera unit's calibration, or one rigid calibration between camera units, parsed as
    the registry parses it; anything else is refused."""

    try:
        calibration = calibration_from_dict(document)
    except CalibrationError as error:
        raise CalibrationError(f"a camera calibration: {error}") from error
    if not isinstance(calibration, CameraUnitCalibration | RigidCalibration):
        raise CalibrationError("a camera calibration: it measures something else")
    if isinstance(calibration, RigidCalibration) and not calibration.units:
        raise CalibrationError("a camera calibration: it does not say which cameras it measured")
    return calibration


def camera_still_placed(
    calibration: CameraUnitCalibration | RigidCalibration,
    before: Mapping[str, str] | None,
    installed: Mapping[str, str],
    *,
    same_body: bool,
) -> bool:
    """A lens travels with its unit. A measured rig transform needs the same mount."""
    if isinstance(calibration, CameraUnitCalibration):
        return calibration.unit is not None and calibration.unit in installed.values()
    return (
        same_body
        and all(unit in installed.values() for unit in calibration.units)
        and (
            before is None
            or all(
                before.get(slot) == unit
                for slot, unit in installed.items()
                if unit in calibration.units
            )
        )
    )


def joint_calibration(
    embodiment: Embodiment,
    joint: str,
    document: Mapping[str, JsonValue],
    ports: Mapping[str, str],
) -> JointUnitCalibration:
    unit = joint_calibration_unit(embodiment, joint, ports)
    try:
        calibration = calibration_from_dict(document)
    except CalibrationError as error:
        raise CalibrationError(f"joint calibration {joint!r}: {error}") from error
    if not isinstance(calibration, JointUnitCalibration):
        raise CalibrationError(f"joint calibration {joint!r} is not of kind joint_unit")
    if calibration.unit != unit:
        raise CalibrationError(
            f"joint calibration {joint!r} must name commissioned endpoint {unit!r}"
        )
    return calibration


class JointZeroOutOfBoundsError(CalibrationError):
    """A submitted joint zero outside the zeros a correct measurement of the joint can give."""

    def __init__(self, joint: str, zero_offset: float, accepted: tuple[float, float]) -> None:
        self.joint = joint
        self.zero_offset = zero_offset
        self.accepted = accepted
        lower, upper = accepted
        super().__init__(
            f"joint calibration {joint!r}: zero {zero_offset:.6g} is outside"
            f" [{lower:.6g}, {upper:.6g}], the zeros under which some pose in the joint's range"
            " reads in range; a zero measured or typed a whole motor turn off lands here, so"
            " measure it again"
        )


def submitted_joint_calibrations(
    embodiment: Embodiment,
    documents: Mapping[str, Mapping[str, JsonValue]],
    ports: Mapping[str, str],
) -> dict[str, dict[str, JsonValue]]:
    """Joint zeros a request submits, each within :func:`joint_zero_bounds`.

    Only new measurements are bounded: a zero already stored is kept as it was measured
    and is never rewritten by a later bound.
    """

    for joint, document in documents.items():
        zero = joint_calibration(embodiment, joint, document, ports).zero_offset
        accepted = joint_zero_bounds(embodiment, joint)
        if accepted is not None and not accepted[0] <= zero <= accepted[1]:
            raise JointZeroOutOfBoundsError(joint, zero, accepted)
    return {joint: dict(document) for joint, document in documents.items()}


def serial_servos(embodiment: Embodiment, port: str) -> frozenset[int]:
    """The bus ids of the serial servos ``embodiment`` binds on ``port``, its physical bus as
    the opener names it (``sx_embodiments.buses``: a repeated arm's ``left_arm_serial``)."""

    serial = (ActuatorBus.FEETECH_SERIAL, ActuatorBus.DYNAMIXEL_SERIAL)
    return frozenset(
        axis.binding.bus_id
        for axis in driven_axes(embodiment)
        if axis.port == port and axis.binding.bus in serial
    )


def servo_calibration(
    port: str, document: Mapping[str, JsonValue], embodiment: Embodiment
) -> dict[str, JsonValue]:
    """One serial port's LeRobot calibration (``<port>.calibration.json``), checked as the
    station parses it (``ServoCalibrations::with_lerobot``): each joint's motor a distinct id with
    drive mode 0 or 1, a homing offset within its register and a position range inside one
    turn; exactly one entry for each servo the body binds on the port (drive mode 1 is a
    mirrored joint, as LeRobot records it). Refused here, at the wire, rather
    than at the station, where it would stop the robot
    from opening."""

    bound = serial_servos(embodiment, port)
    if not bound:
        raise CalibrationError(f"the body binds no serial servo on port {port}")
    if not document:
        raise CalibrationError(f"{port} calibration names no motor")
    seen: set[int] = set()
    for joint, motor in document.items():
        if not isinstance(motor, dict):
            raise CalibrationError(f"{port} calibration: {joint} is not a motor")
        values = motor
        if set(values) != {"id", "drive_mode", "homing_offset", "range_min", "range_max"}:
            raise CalibrationError(
                f"{port} calibration: {joint} needs exactly id, drive_mode, homing_offset,"
                " range_min and range_max"
            )

        def number(
            name: str,
            low: int,
            high: int,
            joint: str = joint,
            values: dict[str, JsonValue] = values,
        ) -> int:
            value = values[name]
            if not isinstance(value, int) or isinstance(value, bool) or not low <= value <= high:
                raise CalibrationError(
                    f"{port} calibration: {joint}'s {name} {value!r} is not {low}..{high}"
                )
            return value

        motor_id = number("id", 0, 253)
        number("drive_mode", 0, 1)
        number("homing_offset", -2047, 2047)
        if number("range_min", 0, 4095) >= number("range_max", 0, 4095):
            raise CalibrationError(f"{port} calibration: {joint}'s range is empty")
        if motor_id in seen:
            raise CalibrationError(f"{port} calibration: two motors at id {motor_id}")
        seen.add(motor_id)
    if frozenset(seen) != bound:
        raise CalibrationError(
            f"{port} calibration names servos {sorted(seen)}, and the body binds"
            f" {sorted(bound)} on that port"
        )
    return dict(document)


def simulated_ports(
    embodiment: Embodiment,
) -> tuple[dict[str, str], dict[str, dict[str, JsonValue]]]:
    """Every port the body's opener declares, on a simulated bridge, and each serial port's
    nominal unit calibration at the servo ids its coordinates bind."""

    ports: dict[str, str] = {}
    calibrations: dict[str, dict[str, JsonValue]] = {}
    for axis in driven_axes(embodiment):
        port = str(axis.port)
        if axis.binding.bus is ActuatorBus.FEETECH_SERIAL:
            calibration = calibrations.setdefault(port, {})
            calibration[axis.joint] = {
                "id": axis.binding.bus_id,
                "drive_mode": 0,
                "homing_offset": 0,
                "range_min": 1024,
                "range_max": 3072,
            }
        ports[port] = f"SIMULATED-{port.upper()}"
    return ports, calibrations


def joint_zero_bounds(embodiment: Embodiment, joint: str) -> tuple[float, float] | None:
    """The zeros a correct measurement of ``joint`` can give, in the joint's own unit.

    The motor reports a joint within half a motor turn of its zero: ``pi / reduction`` in the
    joint's unit (``actuator = sign * (joint - zero) * reduction``). A zero below
    ``lower - pi/r`` or above ``upper + pi/r`` makes every pose read outside the design range
    ``[lower, upper]``: a zero measured or typed a turn off. Every zero a wrap-free reading
    gives, ``[upper - pi/r, lower + pi/r]``, lies inside, so no correct zero is refused. Each
    side is the joint's own: ranges are not symmetric about the design zero. An unbounded
    joint has no range to leave.

    It cannot see a turn the motor's reading moved between sessions with a correct zero
    (#4279), and a joint whose range is a whole motor turn or wider admits every wrap.
    """

    axis = next((axis for axis in driven_axes(embodiment) if axis.joint == joint), None)
    if axis is None:
        raise CalibrationError(f"joint calibration names no driven joint {joint!r}")
    bounds = axis.coordinate.axis.bounds
    if not isinstance(bounds, Bounds):
        return None
    half_turn = math.pi / axis.binding.reduction
    return (
        UNCALIBRATED_ZERO + bounds.lower - half_turn,
        UNCALIBRATED_ZERO + bounds.upper + half_turn,
    )


@dataclass(frozen=True, slots=True)
class Reading:
    target: str
    quantity: str
    unit: str
    values: tuple[float, ...]


def servo_readings(
    body: Embodiment, port: str, document: Mapping[str, JsonValue]
) -> Iterator[Reading]:
    """Bind by physical bus address. Keys supplied by a driver need not be URDF joint names."""
    names = {axis.binding.bus_id: axis.joint for axis in driven_axes(body) if axis.port == port}
    for _, entry in sorted(servo_calibration(port, document, body).items()):
        motor = cast("dict[str, int]", entry)
        joint = names[motor["id"]]
        yield Reading(joint, "servo_id", "", (motor["id"],))
        yield Reading(joint, "drive_mode", "", (motor["drive_mode"],))
        yield Reading(joint, "homing_offset", "ticks", (motor["homing_offset"],))
        yield Reading(joint, "range", "ticks", (motor["range_min"], motor["range_max"]))


def joint_readings(
    body: Embodiment | None, joint: str, record: JointUnitCalibration
) -> Iterator[Reading]:
    """An unresolved historical description cannot tell us which unit the joint uses."""
    unit = ""
    if body is not None:
        unit = next(
            (axis.coordinate.axis.unit.value for axis in driven_axes(body) if axis.joint == joint),
            "",
        )
    yield Reading(joint, "zero_offset", unit, (record.zero_offset,))
    yield Reading(joint, "direction", "", (record.direction,))
    if record.range is not None:
        yield Reading(joint, "range", unit, record.range)


def dynamics_readings(record: DynamicsCalibration) -> Iterator[Reading]:
    """The document's own numbers, its zeros too: which of them say something of the robot is
    :mod:`sx_embodiments.relationships`' answer. Inertia is about the link origin, ordered xx,
    xy, xz, yy, yz, zz."""
    yield Reading("", "stiction_velocity", "rad/s", (record.stiction_velocity,))
    for link in record.links:
        yield Reading(link.link, "mass", "kg", (link.mass,))
        yield Reading(link.link, "first_moment", "kg·m", link.first_moment)
        if link.mass > 0:
            yield Reading(
                link.link, "center_of_mass", "m", tuple(v / link.mass for v in link.first_moment)
            )
        yield Reading(link.link, "inertia", "kg·m²", link.inertia)
    for friction in record.joints:
        yield from _friction_readings(friction.joint, friction.model)
        yield Reading(friction.joint, "armature", "kg·m²", (friction.armature,))
        yield Reading(friction.joint, "velocity_deadband", "rad/s", (friction.velocity_deadband,))


def actuator_readings(record: ActuatorUnitCalibration) -> Iterator[Reading]:
    """One motor's own numbers, at its output shaft; the target is the unit."""
    unit = record.unit or ""
    if record.friction is not None:
        yield from shaft_readings(unit, record.friction)
    if record.armature is not None:
        yield Reading(unit, "armature", "kg·m²", (record.armature,))
    if record.torque_constant is not None:
        yield Reading(unit, "torque_constant", "N·m/A", (record.torque_constant,))


def shaft_readings(target: str, friction: ShaftFriction) -> Iterator[Reading]:
    """One shaft's whole friction; ``target`` names the shaft, a joint's or a motor's."""
    yield from _friction_readings(target, friction.model)
    yield Reading(target, "stiction_velocity", "rad/s", (friction.stiction_velocity,))
    yield Reading(target, "velocity_deadband", "rad/s", (friction.velocity_deadband,))


_BAM_UNITS: Final = {
    "coulomb": "N·m",
    "viscous": "N·m·s/rad",
    "stribeck": "N·m",
    "stribeck_velocity": "rad/s",
    "load_motor_quadratic": "1/(N·m)",
    "load_external_quadratic": "1/(N·m)",
}


def _friction_readings(target: str, model: FrictionModel) -> Iterator[Reading]:
    """A model's every parameter. Any kind but ``bam`` names its own, and what they measure is
    that kind's to say: one that is not a number is named without a value, and a model with no
    parameters is named by its kind, so no friction a robot carries is left out."""
    if model.kind == BAM:
        for term, value in BamFriction.of(model).terms.items():
            yield Reading(target, term, _BAM_UNITS.get(term, ""), (value,))
        return
    if not model.parameters:
        yield Reading(target, model.kind, "", ())
    for name, value in model.parameters.items():
        values: tuple[float, ...] = ()
        if isinstance(value, int | float) and not isinstance(value, bool):
            values = (float(value),)
        yield Reading(target, f"{model.kind}.{name}", "", values)
