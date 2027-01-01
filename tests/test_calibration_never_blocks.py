"""Whatever calibrations a robot has, good, bad, stale or contradictory, it can be used: every
question asked of it is answered, from the calibrations that hold together and the design."""

from __future__ import annotations

import math
import random
from datetime import UTC, datetime, timedelta

import pytest

pytest.importorskip("numpy")
pytest.importorskip("scipy")

from sx_contracts import Sha256Digest

from sx_embodiments import Embodiment, development_embodiments, embodiments
from sx_embodiments.anatomy import anatomy
from sx_embodiments.calibration import (
    ActuatorUnitCalibration,
    Calibration,
    CalibrationMethod,
    CameraUnitCalibration,
    DynamicsCalibration,
    Evidence,
    EvidenceKind,
    JointFriction,
    JointUnitCalibration,
    LinkInertia,
    Measurement,
    Residual,
    ResidualUnit,
    RigidCalibration,
    RigidReference,
    UnitSerial,
    calibration_id,
)
from sx_embodiments.dynamics import BodyDynamics
from sx_embodiments.friction import BamFriction, FrictionModel, FrictionState, ShaftFriction
from sx_embodiments.instance import (
    ResolvedInstance,
    RobotConfiguration,
    Slot,
    SlotKind,
    drive_document,
    resolve,
    slots,
)
from sx_embodiments.kinematics import Kinematics, from_xyz_rpy, link_inertials
from sx_embodiments.media import media_document

BODIES = {
    "so101": embodiments["so101"],
    "static-upper-body": development_embodiments["sentient-static-upper-body"],
    "humanoid": development_embodiments["sentient-humanoid"],
}
ELSEWHERE = Sha256Digest("0" * 64)


class _Draw:
    """Calibrations of one body, each as likely wrong in some way as right."""

    def __init__(self, body: Embodiment, seed: int) -> None:
        self.body = body
        self.random = random.Random(seed)
        self.design = Kinematics.of(body.urdf_bytes)
        self.links = sorted(self.design.links)
        self.inertials = link_inertials(body.urdf_bytes)
        self.rigid = [
            (joint.parent, joint.child)
            for joint in self.design.joints.values()
            if joint.type.value == "fixed"
        ]
        places = [slot for slot in slots(body) if self.random.random() < 0.7]
        self.units = {slot: UnitSerial(f"{slot.kind}-{slot.name}") for slot in places}

    def measured(
        self,
        method: CalibrationMethod = CalibrationMethod.UNRECORDED,
        residual: Residual | None = None,
        evidence: tuple[Evidence, ...] = (),
    ) -> Measurement:
        day = self.random.choice((None, 1, 2, 3, 4, 5))
        at = None if day is None else datetime(2026, 12, 1, tzinfo=UTC) + timedelta(days=day)
        return Measurement(method, at, residual, evidence)

    def unit(self, kind: SlotKind) -> UnitSerial | None:
        placed = [unit for slot, unit in self.units.items() if slot.kind is kind]
        return self.random.choice([*placed * 4, *self.units.values(), UnitSerial("gone"), None])

    def description(self) -> Sha256Digest:
        return self.random.choice((Sha256Digest(self.body.urdf.sha256),) * 4 + (ELSEWHERE,))

    def law(self) -> FrictionModel:
        known = BamFriction(self.random.random(), self.random.random()).model
        return self.random.choice((known, known, known, FrictionModel("learned-net", {})))

    def zero(self) -> Calibration:
        low = self.random.uniform(-4.0, 4.0)
        travel = self.random.choice((None, (low, low + self.random.uniform(0.1, 3.0))))
        kind = self.random.choice((SlotKind.ACTUATOR, SlotKind.ENCODER))
        return JointUnitCalibration(
            self.unit(kind), low, self.random.choice((1, -1)), travel, self.measured()
        )

    def bench(self) -> Calibration:
        unit = self.unit(SlotKind.ACTUATOR) or UnitSerial("gone")
        return ActuatorUnitCalibration(
            unit, None, ShaftFriction(self.law(), 0.1), 0.001, 0.9, self.measured()
        )

    def lens(self) -> Calibration:
        declared = [camera.camera.optics for camera in self.body.cameras]
        width, height = self.random.choice([(o.width, o.height) for o in declared] + [(64, 48)])
        k = (500.0, 0.0, width / 2, 0.0, 500.0, height / 2, 0.0, 0.0, 1.0)
        unit = self.unit(SlotKind.CAMERA) or UnitSerial("gone")
        return CameraUnitCalibration(
            unit, width, height, k, "plumb_bob", (0.0,) * 5, self.measured()
        )

    def edge(self) -> Calibration:
        anywhere = tuple(self.random.sample([*self.links, "no_such_link"], 2))
        parent, child = self.random.choice([self.random.choice(self.rigid)] * 4 + [anywhere])
        if self.random.random() < 0.3:
            parent, child = child, parent
        small = [self.random.uniform(-0.05, 0.05) for _ in range(6)]
        moved = from_xyz_rpy((small[0], small[1], small[2]), (small[3], small[4], small[5]))
        correction = self.random.random() < 0.5
        unit = self.unit(SlotKind.CAMERA)
        return RigidCalibration(
            parent,
            child,
            moved,
            RigidReference.DESCRIPTION if correction else RigidReference.ABSOLUTE,
            self.description() if correction else None,
            () if unit is None else (unit,),
            self.measured(),
        )

    def fit(self, measurement: Measurement | None = None) -> DynamicsCalibration:
        names = [*self.body.joint_names, *self.design.joints, "no_such_joint"]
        chosen = sorted(set(self.random.choices(names, k=self.random.randint(1, 3))))
        joints = tuple(JointFriction(name, self.law(), 0.01) for name in chosen)
        links: tuple[LinkInertia, ...] = ()
        if self.inertials and self.random.random() < 0.5:
            name = self.random.choice(sorted(self.inertials))
            mass = self.random.choice((0.1, 100.0))
            links = (LinkInertia(name, mass, (0.0, 0.0, 0.0), (mass, 0.0, 0.0, mass, 0.0, mass)),)
        return DynamicsCalibration(
            self.description(), 0.02, links, joints, (), measurement or self.measured()
        )

    def pair(self) -> tuple[Calibration, ...]:
        """A reference fit and the trimmed fit it was certified beside, or one of the two."""
        source = f"{self.random.randint(1, 3):064x}"
        trimmed = self.fit(
            self.measured(evidence=(Evidence(EvidenceKind.SEALED_DOCUMENT, source),))
        )
        reference = self.fit(
            self.measured(
                CalibrationMethod.REFERENCE_MODEL_FIT,
                Residual(1e-5, ResidualUnit.NEWTON_METRE),
                (Evidence(EvidenceKind.CERTIFIED_BESIDE, source),),
            )
        )
        both = (trimmed, reference)
        return self.random.choice((both, both, both[:1], both[1:]))

    def calibrations(self) -> tuple[Calibration, ...]:
        kinds = (self.zero, self.bench, self.lens, self.edge, self.fit)
        drawn: list[Calibration] = [
            self.random.choice(kinds)() for _ in range(self.random.randint(0, 24))
        ]
        if self.random.random() < 0.4:
            drawn.extend(self.pair())
        return tuple({calibration_id(item): item for item in drawn}.values())


def _used(robot: ResolvedInstance) -> list[str]:
    parts = (*robot.cameras, *robot.joints, *robot.frames, *robot.dynamics, *robot.actuators)
    return [str(part.measured) for part in parts if part.measured is not None]


@pytest.mark.parametrize("name", sorted(BODIES))
@pytest.mark.parametrize("seed", range(30))
def test_every_question_asked_of_a_robot_is_answered(name: str, seed: int) -> None:
    body = BODIES[name]
    draw = _Draw(body, seed)
    calibrations = draw.calibrations()
    selected = [item for item in calibrations if draw.random.random() < 0.95]
    supplied = [item for item in calibrations if draw.random.random() < 0.95]
    configuration = RobotConfiguration.of(body.id, draw.units, selected)
    robot = resolve(body, configuration, supplied)

    # Each calibration is used once or set aside with why, and none is lost.
    used, aside = _used(robot), [str(item.measured) for item in robot.set_aside]
    every = {str(calibration_id(item)) for item in (*selected, *supplied)}
    assert sorted((*used, *aside)) == sorted(every)
    assert all(item.reason for item in robot.set_aside)

    # Everything a robot is used for reads it.
    built = robot.body(body)
    tree, design = robot.kinematics(body), Kinematics.of(body.urdf_bytes)
    assert set(tree.joints) == set(design.joints)
    if seed < 3:  # seconds each: it solves for where the hands reach
        assert [hand.name for hand in anatomy(built).hands] == [h.name for h in anatomy(body).hands]
    drive_document(body, robot)
    media_document(body, robot)
    relations = robot.relationships(body)
    assert [joint.joint for joint in relations.joints] == list(body.joint_names)
    dynamics = BodyDynamics.of(body, robot)
    rest = dict.fromkeys(dynamics.joints, 0.0)
    for torques in (
        dynamics.gravity(rest),
        dynamics.inverse(rest, dict.fromkeys(rest, 0.1), rest),
        dynamics.friction(dict.fromkeys(rest, FrictionState(0.1))),
    ):
        assert all(math.isfinite(torque.value) for torque in torques.values())

    # What is in use holds by itself: a robot given only that is the same robot.
    again = resolve(body, robot.in_use, supplied)
    assert sorted(_used(again)) == sorted(used)
    assert {item.reason for item in again.set_aside} <= {"the robot's record does not use it"}


def test_a_measurement_dated_in_the_future_gives_way_to_the_newest_that_is_not() -> None:
    """Its date is what would make it the newest, and its date is wrong."""
    body = BODIES["so101"]
    place = next(slot for slot in slots(body) if slot.kind is SlotKind.ACTUATOR)
    motor = UnitSerial("motor-1")
    joint = body.joint_names[0]

    def at(year: int) -> Measurement:
        return Measurement(CalibrationMethod.HOMING, datetime(year, 12, 1, tzinfo=UTC))

    def fit(year: int) -> DynamicsCalibration:
        entry = JointFriction(joint, BamFriction(year / 1e4, 0.0).model, 0.01)
        return DynamicsCalibration(Sha256Digest(body.urdf.sha256), 0.02, (), (entry,), (), at(year))

    def used(*calibrations: Calibration) -> tuple[list[str], list[str]]:
        configuration = RobotConfiguration.of(body.id, {place: motor}, calibrations)
        robot = resolve(body, configuration, calibrations)
        assert all("dated in the future" in item.reason for item in robot.set_aside)
        return _used(robot), [str(item.measured) for item in robot.set_aside]

    zeros = [JointUnitCalibration(motor, 0.1, 1, None, at(year)) for year in (2025, 2099)]
    fits = [fit(2025), fit(2099)]
    for real, ahead in (zeros, fits):
        assert used(real, ahead) == ([calibration_id(real)], [calibration_id(ahead)])
        assert used(ahead) == ([], [calibration_id(ahead)])  # alone, it is no better

    # Two clocks are never exactly alike.
    soon = Measurement(CalibrationMethod.HOMING, datetime.now(UTC) + timedelta(seconds=30))
    just_now = JointUnitCalibration(motor, 0.1, 1, None, soon)
    assert used(just_now) == ([calibration_id(just_now)], [])


def test_a_slot_of_another_body_is_still_refused() -> None:
    """A record of parts that names another body's place is a wrong record, not a calibration."""
    body = BODIES["so101"]
    units = {Slot(SlotKind.ACTUATOR, "no/such"): UnitSerial("m")}
    with pytest.raises(Exception, match="this robot has no actuator"):
        resolve(body, RobotConfiguration.of(body.id, units, ()), ())
