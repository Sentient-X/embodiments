"""A robot's joints and their motors, on registered bodies: which number is in force when only
the robot is known, when only the motors are, and when a motor was replaced; and that what the
motor's own friction gives the joint is that law through the drive map."""

from __future__ import annotations

import math
from collections.abc import Callable, Mapping
from dataclasses import replace
from datetime import UTC, datetime

import pytest

pytest.importorskip("numpy")
pytest.importorskip("scipy")

from sx_contracts import Sha256Digest
from sx_contracts.identity import JsonValue

from sx_embodiments import Embodiment, development_embodiments, embodiments
from sx_embodiments.actuators import ActuatorFacts, actuator_facts, register_actuator
from sx_embodiments.bam import bam_identified
from sx_embodiments.calibration import (
    ActuatorUnitCalibration,
    Calibration,
    CalibrationError,
    CalibrationMethod,
    DynamicsCalibration,
    JointFriction,
    JointUnitCalibration,
    LinkInertia,
    Measurement,
    RigidCalibration,
    RigidReference,
    UnitSerial,
    calibration_from_dict,
    calibration_id,
    calibration_to_dict,
    measured_values,
)
from sx_embodiments.dynamics import BodyDynamics
from sx_embodiments.errors import LayoutError
from sx_embodiments.friction import (
    BamFriction,
    DriveFriction,
    FrictionModel,
    FrictionState,
    ShaftFriction,
    UnknownFrictionError,
    register_friction,
)
from sx_embodiments.instance import (
    ResolvedInstance,
    RobotConfiguration,
    Slot,
    SlotKind,
    driver_refusal,
    dynamics_refusal,
    dynamics_set_aside,
    nominal_instance,
    resolve,
)
from sx_embodiments.kinematics import Kinematics, link_inertials
from sx_embodiments.relationships import Identity, Source, Standing

BODIES = {**embodiments, **development_embodiments}
UNMEASURED = Measurement(CalibrationMethod.UNRECORDED, None)
BENCH = Measurement(CalibrationMethod.MOTOR_BENCH, None)
MOTOR_A, MOTOR_B = UnitSerial("DM-A-0001"), UnitSerial("DM-B-0002")

FITTED = BamFriction(0.5, 0.05)
BENCHED = BamFriction(0.3, 0.02)
TYPICAL = BamFriction(0.2, 0.01)

SO101_JOINT = "shoulder_pan"


def _place(body: Embodiment, joint: str) -> Slot:
    coordinate = body.state.coordinates[body.joint_names.index(joint)]
    return Slot(SlotKind.ACTUATOR, f"{coordinate.instance}/{coordinate.axis.name}")


def _fit(
    body: Embodiment, joint: str, actuator: UnitSerial | None, model: FrictionModel = FITTED.model
) -> DynamicsCalibration:
    entry = JointFriction(joint, model, 0.04, actuator=actuator)
    description = Sha256Digest(body.urdf.sha256)
    return DynamicsCalibration(description, 0.02, (), (entry,), (), UNMEASURED)


def _bench(
    unit: UnitSerial, model: FrictionModel = BENCHED.model, product: str | None = None
) -> ActuatorUnitCalibration:
    return ActuatorUnitCalibration(unit, product, ShaftFriction(model, 0.1), 0.002, 0.9, BENCH)


def _robot(
    body: Embodiment, joint: str, unit: UnitSerial | None, *calibrations: Calibration
) -> ResolvedInstance:
    units = {} if unit is None else {_place(body, joint): unit}
    return resolve(body, RobotConfiguration.of(body.id, units, calibrations), calibrations)


def _facts(model: str, friction: FrictionModel) -> Callable[[str], ActuatorFacts | None]:
    stated = ActuatorFacts(model, "bench of ten", ShaftFriction(friction, 0.1), 0.001, 0.8)
    return lambda name: stated if name == model else None


STS3215 = _facts("feetech_sts3215", TYPICAL.model)


def _at_joint(law: BamFriction, stiction: float, velocity: float) -> float:
    return law.viscous * velocity + law.coulomb * math.tanh(velocity / stiction)


def _standings(robot: ResolvedInstance, body: Embodiment, joint: str) -> list[Standing]:
    chain = robot.relationships(body, STS3215).joint(joint).friction
    assert [item.source for item in chain.considered] == [
        Source.ROBOT_FIT,
        Source.ACTUATOR_UNIT,
        Source.ACTUATOR_MODEL,
    ]
    return [item.standing for item in chain.considered]


def test_a_robot_whose_motors_nobody_knows_uses_its_own_fit() -> None:
    """The UR5e's drives are undocumented: no slot, no product, only what was fitted on it."""
    body = embodiments["ur5e"]
    joint = body.joint_names[0]
    fit = _fit(body, joint, None)
    robot = _robot(body, joint, None, fit)
    relation = robot.relationships(body).joint(joint)
    assert relation.actuator is None and relation.design_models == ()
    chosen = relation.friction.in_force
    assert chosen is not None and chosen.calibration == calibration_id(fit)
    assert (chosen.source, chosen.identity) == (Source.ROBOT_FIT, Identity.UNKNOWN)
    assert relation.calibrations == (calibration_id(fit),)
    dynamics = BodyDynamics.of(body, robot)
    torque = dynamics.friction({joint: FrictionState(0.3)})[joint]
    assert torque.friction is Source.ROBOT_FIT
    assert torque.value == pytest.approx(_at_joint(FITTED, 0.02, 0.3))
    # It is the estimate, and nothing a controller may push with: its motor is not known.
    assert dynamics.frictional == (joint,) and dynamics.actionable == ()


def test_a_robot_nobody_fitted_uses_what_its_motors_product_states() -> None:
    body = embodiments["so101"]
    robot = resolve(body, nominal_instance(body), ())
    chain = robot.relationships(body, STS3215).joint(SO101_JOINT).friction
    assert [item.standing for item in chain.considered] == [
        Standing.NOT_STATED,
        Standing.NOT_STATED,
        Standing.IN_FORCE,
    ]
    assert chain.in_force is not None and chain.in_force.reference == "bench of ten"
    dynamics = BodyDynamics.of(body, facts=STS3215)
    assert set(dynamics.frictional) == set(body.joint_names) and dynamics.actionable == ()
    torque = dynamics.friction({SO101_JOINT: FrictionState(0.3)})[SO101_JOINT]
    assert torque.friction is Source.ACTUATOR_MODEL
    assert torque.value == pytest.approx(_at_joint(TYPICAL, 0.1, 0.3))
    # Nobody states a friction the registry was never given.
    unstated = BodyDynamics.of(body).friction({SO101_JOINT: FrictionState(0.3)})[SO101_JOINT]
    assert (unstated.value, unstated.friction) == (0.0, None)


def test_a_motor_s_own_bench_overrides_its_product_and_goes_where_the_motor_goes() -> None:
    body = embodiments["so101"]
    bench = _bench(MOTOR_A)
    for joint in (SO101_JOINT, "elbow_flex"):
        robot = _robot(body, joint, MOTOR_A, bench)
        assert _standings(robot, body, joint) == [
            Standing.NOT_STATED,
            Standing.IN_FORCE,
            Standing.OUTRANKED,
        ]
        dynamics = BodyDynamics.of(body, robot, facts=STS3215)
        assert dynamics.actionable == (joint,)
        torque = dynamics.friction({joint: FrictionState(0.3)})[joint]
        assert torque.friction is Source.ACTUATOR_UNIT
        assert torque.value == pytest.approx(_at_joint(BENCHED, 0.1, 0.3))
    constant = robot.relationships(body, STS3215).joint("elbow_flex").torque_constant.in_force
    assert constant is not None and (constant.source, constant.value) == (
        Source.ACTUATOR_UNIT,
        0.9,
    )


def test_a_fit_stands_until_its_motor_is_replaced() -> None:
    body = embodiments["so101"]
    joint = SO101_JOINT
    fit = _fit(body, joint, MOTOR_A)
    before = _robot(body, joint, MOTOR_A, fit, _bench(MOTOR_A))
    assert _standings(before, body, joint) == [
        Standing.IN_FORCE,
        Standing.OUTRANKED,
        Standing.OUTRANKED,
    ]
    assert BodyDynamics.of(body, before, facts=STS3215).actionable == (joint,)

    def moving(robot: ResolvedInstance) -> tuple[Source | None, Source | None, float]:
        dynamics = BodyDynamics.of(body, robot, facts=STS3215)
        rest = dict.fromkeys(dynamics.joints, 0.0)
        design = BodyDynamics.of(body, facts=lambda _: None)
        torque = dynamics.inverse(rest, {joint: 0.3}, {joint: 2.0})[joint]
        rigid = design.inverse(rest, {joint: 0.3}, {joint: 2.0})[joint]
        return torque.friction, torque.armature, torque.value - rigid.value

    source, rotor, added = moving(before)
    assert (source, rotor) == (Source.ROBOT_FIT, Source.ROBOT_FIT)
    assert added == pytest.approx(0.04 * 2.0 + _at_joint(FITTED, 0.02, 0.3))

    # Another motor, with its own bench: that is in force, and the fit says why it is not.
    benched = _robot(body, joint, MOTOR_B, fit, _bench(MOTOR_B))
    assert _standings(benched, body, joint)[0] is Standing.ACTUATOR_REPLACED
    aside = benched.relationships(body).joint(joint).friction.considered[0]
    assert (aside.unit, aside.identity, aside.calibration) == (
        MOTOR_A,
        Identity.REPLACED,
        calibration_id(fit),
    )
    source, rotor, added = moving(benched)
    assert (source, rotor) == (Source.ACTUATOR_UNIT, Source.ACTUATOR_UNIT)
    assert added == pytest.approx(0.002 * 2.0 + _at_joint(BENCHED, 0.1, 0.3))

    # Another motor nobody measured: its product's.
    source, rotor, added = moving(_robot(body, joint, MOTOR_B, fit))
    assert (source, rotor) == (Source.ACTUATOR_MODEL, Source.ACTUATOR_MODEL)
    assert added == pytest.approx(0.001 * 2.0 + _at_joint(TYPICAL, 0.1, 0.3))


def test_a_fit_made_against_another_description_is_shown_and_never_computed_with() -> None:
    body = embodiments["so101"]
    joint = SO101_JOINT
    used = replace(
        _fit(body, joint, MOTOR_A),
        measurement=replace(UNMEASURED, measured_at=datetime(2026, 12, 1, tzinfo=UTC)),
    )
    moment = LinkInertia("no_such_link", 0.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
    elsewhere = JointFriction("no_such_joint", FITTED.model)
    fit = replace(
        used,
        description_sha256=Sha256Digest("0" * 64),
        links=(moment,),
        joints=(elsewhere, *used.joints),
    )
    robot = _robot(body, joint, MOTOR_A, _bench(MOTOR_A), fit)
    relations = robot.relationships(body, STS3215)
    chain = relations.joint(joint).friction
    assert [item.standing for item in chain.considered] == [
        Standing.SET_ASIDE,
        Standing.IN_FORCE,
        Standing.OUTRANKED,
    ]
    assert chain.considered[0].value is not None
    assert chain.considered[0].calibration == calibration_id(fit)
    # A joint and a link of some other body are not this robot's.
    assert [item.joint for item in relations.joints] == [
        item.joint for item in _robot(body, joint, MOTOR_A).relationships(body, STS3215).joints
    ]
    alone = _robot(body, joint, MOTOR_A, _bench(MOTOR_A))
    still, moving = dict.fromkeys(body.joint_names, 0.1), {joint: 0.3}
    assert BodyDynamics.of(body, robot).inverse(still, moving, {}) == BodyDynamics.of(
        body, alone
    ).inverse(still, moving, {})
    # Beside one that is used, both are shown, the one in use first.
    both = _robot(body, joint, MOTOR_A, used, fit).relationships(body).joint(joint).friction
    assert [(item.standing, item.calibration) for item in both.considered[:2]] == [
        (Standing.IN_FORCE, calibration_id(used)),
        (Standing.SET_ASIDE, calibration_id(fit)),
    ]


def test_link_inertials_outlive_the_motor() -> None:
    body = embodiments["so101"]
    link = LinkInertia("upper_arm_link", 0.2, (-0.01, 0.0, 0.0), (1e-3, 0.0, 0.0, 2e-3, 0.0, 2e-3))
    fit = replace(_fit(body, SO101_JOINT, MOTOR_A), links=(link,))
    held = [
        BodyDynamics.of(body, _robot(body, SO101_JOINT, unit, fit)) for unit in (MOTOR_A, MOTOR_B)
    ]
    rest = dict.fromkeys(held[0].joints, 0.4)
    assert held[0].gravity(rest) == held[1].gravity(rest)
    links = _robot(body, SO101_JOINT, MOTOR_B, fit).relationships(body).links
    assert {item.link for item in links if item.source is Source.ROBOT_FIT} == {"upper_arm_link"}


@pytest.mark.parametrize(
    ("measured", "installed", "identity", "standing"),
    [
        (None, MOTOR_A, Identity.UNKNOWN, Standing.IN_FORCE),
        (MOTOR_A, None, Identity.UNKNOWN, Standing.IN_FORCE),
        # A bus address answers for a replacement too: it cannot confirm the motor.
        ("BUS:1/motor/3", "BUS:1/motor/3", Identity.ENDPOINT, Standing.IN_FORCE),
        (MOTOR_A, "BUS:1/motor/3", Identity.UNKNOWN, Standing.IN_FORCE),
        ("BUS:1/motor/3", "BUS:2/motor/3", Identity.REPLACED, Standing.ACTUATOR_REPLACED),
    ],
)
def test_a_fit_not_confirmed_to_be_this_motor_s_is_shown_and_never_acted_on(
    measured: UnitSerial | None,
    installed: UnitSerial | None,
    identity: Identity,
    standing: Standing,
) -> None:
    body = embodiments["so101"]
    robot = _robot(body, SO101_JOINT, installed, _fit(body, SO101_JOINT, measured))
    friction = robot.relationships(body, STS3215).joint(SO101_JOINT).friction
    assert (friction.considered[0].identity, friction.considered[0].standing) == (
        identity,
        standing,
    )
    assert friction.in_force is not None and friction.actionable is None
    assert BodyDynamics.of(body, robot, facts=STS3215).actionable == ()


class _Lopsided:
    """A law that knows which way it turns, and reads its load: no sign or ratio can be lost."""

    def budget(self, state: FrictionState) -> float:
        side = 0.004 if state.velocity > 0.0 else 0.001
        return side + 0.1 * abs(state.motor) + 0.05 * abs(state.external)

    def drag(self, state: FrictionState) -> float:
        return 0.0005 * state.velocity * (1.0 + 0.01 * state.reading("winding"))


def _lopsided(_: Mapping[str, JsonValue]) -> _Lopsided:
    return _Lopsided()


register_friction("test-lopsided", _lopsided)


@pytest.mark.parametrize("direction", [1, -1])
def test_a_motor_s_friction_reaches_the_joint_through_its_drive_map(direction: int) -> None:
    """The B601's gripper: a prismatic joint on a motor geared 111 rad/m, turning against it."""
    body = embodiments["b601-dm"]
    joint, binding = next(
        (name, coordinate.axis.actuator)
        for coordinate, name in zip(body.state.coordinates, body.joint_names, strict=True)
        if coordinate.axis.actuator is not None and coordinate.axis.actuator.sign == -1
    )
    assert binding is not None and binding.reduction > 100.0
    bench = _bench(MOTOR_A, FrictionModel("test-lopsided", {}))
    zero = JointUnitCalibration(MOTOR_A, 0.0, 1 if direction == 1 else -1, None, UNMEASURED)
    robot = _robot(body, joint, MOTOR_A, bench, zero)
    chosen = robot.relationships(body).joint(joint).friction.in_force
    ratio = -direction * binding.reduction
    assert chosen is not None and isinstance(chosen.value, DriveFriction)
    assert chosen.value.ratio == pytest.approx(ratio)
    for velocity in (0.02, -0.02):
        force = BodyDynamics.of(body, robot).friction(
            {joint: FrictionState(velocity, 12.0, -7.0, {"winding": 20.0})}
        )[joint]
        # By hand: the motor's own speed and torques, its law, and the same power on both sides.
        speed = ratio * velocity
        dry = (0.004 if speed > 0.0 else 0.001) + 0.1 * abs(12.0 / ratio) + 0.05 * abs(7.0 / ratio)
        torque = 0.0005 * speed * 1.2 + math.copysign(math.tanh(abs(speed) / 0.1), speed) * dry
        assert force.value * velocity == pytest.approx(torque * speed)
        assert math.copysign(1.0, force.value) == math.copysign(1.0, velocity)
    rotor = robot.relationships(body).joint(joint).armature.in_force
    assert rotor is not None and rotor.value == pytest.approx(0.002 * binding.reduction**2)


def test_a_zero_in_a_fit_states_nothing_and_the_next_source_ranks() -> None:
    """The fit is bounded at zero, so what its recordings did not show is exactly that."""
    body = embodiments["so101"]
    nothing = BamFriction(0.0, 0.0, stribeck_velocity=0.1, stribeck_exponent=2.0)
    fit = _fit(body, SO101_JOINT, MOTOR_A, nothing.model)
    still = replace(fit, joints=(replace(fit.joints[0], armature=0.0),))
    robot = _robot(body, SO101_JOINT, MOTOR_A, still, _bench(MOTOR_A))
    assert _standings(robot, body, SO101_JOINT) == [
        Standing.NOT_STATED,
        Standing.IN_FORCE,
        Standing.OUTRANKED,
    ]
    joint = robot.relationships(body, STS3215).joint(SO101_JOINT)
    assert joint.armature.in_force is not None
    assert joint.armature.in_force.source is Source.ACTUATOR_UNIT
    # Each is judged alone: this fit's rotor inertia was identified, and one term is friction.
    for model, friction in (
        (nothing.model, Source.ACTUATOR_UNIT),
        (BamFriction(0.0, 0.1).model, Source.ROBOT_FIT),
    ):
        robot = _robot(
            body, SO101_JOINT, MOTOR_A, _fit(body, SO101_JOINT, MOTOR_A, model), _bench(MOTOR_A)
        )
        joint = robot.relationships(body, STS3215).joint(SO101_JOINT)
        assert joint.friction.in_force is not None and joint.armature.in_force is not None
        assert joint.friction.in_force.source is friction
        assert joint.armature.in_force.source is Source.ROBOT_FIT


@pytest.mark.parametrize("installed", [MOTOR_A, MOTOR_B])
@pytest.mark.parametrize("holds", [True, False])
def test_a_fit_that_covers_a_joint_and_found_nothing_is_named(
    installed: UnitSerial, holds: bool
) -> None:
    """Whatever became of the motor or the description since, it stated nothing."""
    body = embodiments["so101"]
    found = _fit(body, SO101_JOINT, MOTOR_A, BamFriction(0.0, 0.0).model)
    fit = replace(found, joints=(replace(found.joints[0], armature=0.0),))
    if not holds:
        fit = replace(fit, description_sha256=Sha256Digest("0" * 64))
    robot = _robot(body, SO101_JOINT, installed, fit)
    assert (len(robot.dynamics), len(robot.set_aside)) == ((1, 0) if holds else (0, 1))
    relations = robot.relationships(body, STS3215)
    covered, other = relations.joint(SO101_JOINT), relations.joint("elbow_flex")
    for chain in (covered.friction, covered.armature):
        item = chain.considered[0]
        assert (item.source, item.standing, item.value) == (
            Source.ROBOT_FIT,
            Standing.NOT_STATED,
            None,
        )
        assert item.calibration == calibration_id(fit)
        assert item.unit is None and item.identity is None
        assert chain.in_force is not None and chain.in_force.source is Source.ACTUATOR_MODEL
    # No fit covers the other joint, and none ever identifies a torque constant.
    for chain in (other.friction, other.armature, covered.torque_constant):
        item = chain.considered[0]
        assert (item.standing, item.calibration) == (Standing.NOT_STATED, None)


def test_only_bam_friction_is_judged_zero() -> None:
    """What a zero means in another kind is that kind's own: it keeps its rank, even with every
    number zero."""
    body = embodiments["so101"]
    model = FrictionModel("test-lopsided", {"coulomb": 0.0, "viscous": 0.0})
    robot = _robot(
        body, SO101_JOINT, MOTOR_A, _fit(body, SO101_JOINT, MOTOR_A, model), _bench(MOTOR_A)
    )
    chosen = robot.relationships(body, STS3215).joint(SO101_JOINT).friction.in_force
    assert chosen is not None and chosen.source is Source.ROBOT_FIT
    assert chosen.value is not None and chosen.value.shaft.model == model


def test_a_measurement_of_an_unknown_kind_leaves_the_next_source_in_force() -> None:
    body = embodiments["so101"]
    learned = FrictionModel("learned-net", {"weights": "sha256:00"})
    fit, bench = _fit(body, SO101_JOINT, MOTOR_A, learned), _bench(MOTOR_A, learned)
    robot = _robot(body, SO101_JOINT, MOTOR_A, fit, bench)
    assert {item.calibration for item in robot.set_aside} == {fit, bench}
    assert all("learned-net" in item.reason for item in robot.set_aside)
    chain = robot.relationships(body, STS3215).joint(SO101_JOINT).friction
    assert chain.considered[0].standing is Standing.SET_ASIDE
    dynamics = BodyDynamics.of(body, robot, facts=STS3215)
    added = dynamics.friction({SO101_JOINT: FrictionState(0.3)})[SO101_JOINT]
    assert added.friction is Source.ACTUATOR_MODEL
    assert added.value == pytest.approx(_at_joint(TYPICAL, 0.1, 0.3))
    # A product registered with a friction nothing computes is the program's own fault, and said.
    unread = BodyDynamics.of(body, facts=_facts("feetech_sts3215", learned))
    assert unread.gravity(dict.fromkeys(unread.joints, 0.0))
    with pytest.raises(UnknownFrictionError, match="learned-net"):
        unread.friction({SO101_JOINT: FrictionState(0.1)})


def test_a_product_this_package_never_heard_of_states_its_facts() -> None:
    body = embodiments["so101"]
    facts = ActuatorFacts("acme-9000", "ACME datasheet", ShaftFriction(TYPICAL.model, 0.1), 0.003)
    assert actuator_facts("acme-9000") is None
    register_actuator(facts)
    register_actuator(facts)
    with pytest.raises(LayoutError, match="already registered"):
        register_actuator(replace(facts, reference="another"))
    with pytest.raises(LayoutError, match="its rating's"):
        register_actuator(ActuatorFacts("damiao_dm4310", "guess", armature=1.0))
    # The motor installed says it is one; the design's product does not answer for it.
    unread = ActuatorUnitCalibration(MOTOR_A, "acme-9000", None, None, 0.5, BENCH)
    relation = _robot(body, SO101_JOINT, MOTOR_A, unread).relationships(body).joint(SO101_JOINT)
    assert (relation.design_models, relation.installed_model) == (
        ("feetech_sts3215",),
        "acme-9000",
    )
    chosen = relation.friction.in_force
    assert chosen is not None and (chosen.source, chosen.reference) == (
        Source.ACTUATOR_MODEL,
        "ACME datasheet",
    )


def test_naming_the_installed_sts3215_s_version_gives_the_joint_bam_s_friction() -> None:
    body = embodiments["so101"]
    silent = _robot(body, SO101_JOINT, MOTOR_A).relationships(body).joint(SO101_JOINT)
    assert silent.friction.in_force is None and silent.design_models == ("feetech_sts3215",)
    label = ActuatorUnitCalibration(MOTOR_A, "feetech_sts3215_12v", None, None, 0.9, BENCH)
    relation = _robot(body, SO101_JOINT, MOTOR_A, label).relationships(body).joint(SO101_JOINT)
    chosen = relation.friction.in_force
    assert chosen is not None and chosen.value is not None
    assert chosen.source is Source.ACTUATOR_MODEL
    assert chosen.reference == bam_identified().reference("feetech_sts3215_12V")
    assert chosen.value.shaft.model == bam_identified().parameters("feetech_sts3215_12V").friction
    assert relation.friction.actionable is None


@pytest.mark.parametrize("name", sorted(BODIES))
def test_every_body_says_what_it_is_made_of(name: str) -> None:
    body = BODIES[name]
    found = resolve(body, nominal_instance(body), ()).relationships(body)
    assert tuple(joint.joint for joint in found.joints) == tuple(body.joint_names)
    assert {camera.camera.name for camera in found.cameras} == {c.name for c in body.cameras}
    assert not any(camera.added or camera.mounts for camera in found.cameras)
    owned = [joint for component in found.components for joint in component.joints]
    assert sorted(owned) == sorted(body.joint_names)
    for joint in found.joints:
        assert joint.friction.in_force is None and joint.friction.actionable is None
        rotor = joint.armature.in_force
        assert rotor is None or rotor.source is Source.ACTUATOR_MODEL


def test_motors_behind_an_undocumented_linkage_reach_no_joint() -> None:
    body = development_embodiments["sentient-humanoid"]
    relations = resolve(body, nominal_instance(body), ()).relationships(body).joints
    linked = [joint for joint in relations if len(joint.design_models) > 1]
    assert linked
    for joint in linked:
        assert joint.armature.in_force is None
        assert joint.armature.considered[-1].standing is Standing.NO_DRIVE_MAP


def test_a_camera_and_a_component_name_their_units_and_the_edges_measured_of_them() -> None:
    body = development_embodiments["sentient-humanoid"]
    camera = body.cameras[0]
    chain = Kinematics.of(body.urdf_bytes)
    parent = chain.joints[chain.parent_joint[camera.frame]].parent
    component = next(c.instance for c in body.components if c.instance != camera.name)
    eye, part = UnitSerial("D405-7"), UnitSerial("ARM-7")
    mount = RigidCalibration(
        parent,
        camera.frame,
        chain.pose(parent, camera.frame),
        RigidReference.ABSOLUTE,
        None,
        (part, eye),
        UNMEASURED,
    )
    units = {
        Slot(SlotKind.CAMERA, camera.name): eye,
        Slot(SlotKind.COMPONENT, str(component)): part,
    }
    robot = resolve(body, RobotConfiguration.of(body.id, units, (mount,)), (mount,))
    found = robot.relationships(body)
    [seen] = [item for item in found.cameras if item.camera.unit == eye]
    [made] = [item for item in found.components if item.unit == part]
    assert [item.measured for item in seen.mounts] == [calibration_id(mount)]
    assert [item.measured for item in made.frames] == [calibration_id(mount)]
    assert made.component == component


def test_the_documents_round_trip_and_an_old_fit_keeps_its_id() -> None:
    body = embodiments["so101"]
    bench = _bench(MOTOR_A, product="acme-9000")
    bare = ActuatorUnitCalibration(MOTOR_A, None, None, 0.002, None, BENCH)
    fit = _fit(body, SO101_JOINT, MOTOR_A)
    for calibration in (bench, bare, fit):
        assert calibration_from_dict(calibration_to_dict(calibration)) == calibration
    silent = _fit(body, SO101_JOINT, None)
    assert "actuator" not in str(calibration_to_dict(silent))
    # Two robots with one fit's numbers have the same measured values, whichever motor.
    assert measured_values(fit) == measured_values(silent)
    with pytest.raises(CalibrationError, match="measures nothing"):
        ActuatorUnitCalibration(MOTOR_A, None, None, None, None, BENCH)
    document = calibration_to_dict(bench)
    with pytest.raises(CalibrationError, match="does not read: gain"):
        calibration_from_dict({**document, "gain": 1})


def test_a_bench_calibration_needs_its_motor_installed_as_one() -> None:
    body = embodiments["so101"]
    bench = _bench(MOTOR_A)

    def refused(robot: ResolvedInstance) -> list[str]:
        assert robot.actuators == ()
        return [item.reason for item in robot.set_aside]

    [reason] = refused(_robot(body, SO101_JOINT, MOTOR_B, bench))
    assert "not on this robot" in reason
    arm = Slot(SlotKind.COMPONENT, next(c.instance for c in body.components))
    placed = RobotConfiguration.of(body.id, {arm: MOTOR_A}, (bench,))
    [reason] = refused(resolve(body, placed, (bench,)))
    assert "does not measure" in reason
    [reason] = refused(
        _robot(body, SO101_JOINT, MOTOR_A, _bench(MOTOR_A, FrictionModel("lugre", {})))
    )
    assert "lugre" in reason
    twice = (bench, _bench(MOTOR_A, TYPICAL.model))
    first, second = refused(_robot(body, SO101_JOINT, MOTOR_A, *twice))
    assert first == second and "nothing says which is newer" in first


def test_what_a_station_s_driver_cannot_read_is_said_and_still_holds_here() -> None:
    """BAM's MX-64 fades with an exponent below 1. The law is defined, and the Rust parser
    takes no exponent below 1 (``tests/dynamics.rs``)."""
    body = embodiments["so101"]
    silent, named = _fit(body, SO101_JOINT, None), _fit(body, SO101_JOINT, MOTOR_A)
    law = BamFriction.of(bam_identified().parameters("mx64").friction)
    assert law.stribeck_exponent < 1.0
    steep = _fit(body, SO101_JOINT, None, law.model)
    ours = _fit(body, SO101_JOINT, None, FrictionModel("test-lopsided", {}))
    assert driver_refusal(silent) is None
    for fit, why in (
        (named, "names the motors it was made with"),
        (steep, "exponent below 1"),
        (ours, "friction of this kind: test-lopsided"),
    ):
        refused = driver_refusal(fit)
        assert refused is not None and why in refused
        assert dynamics_refusal(body, fit, (), identified=False) is None


@pytest.mark.parametrize(
    "name", ["b601-dm", "b601-dm-station", "bimanual-b601-dm", "sentient-bimanual-arm-d405"]
)
def test_a_fit_of_a_mimic_joint_is_not_used(name: str) -> None:
    """A mimic joint has no position of its own: a station says its description lacks it."""
    body = BODIES[name]
    joints = Kinematics.of(body.urdf_bytes).joints.values()
    mimic = next(joint for joint in joints if joint.mimic is not None)
    assert mimic.mimic is not None
    refused = _unused(body, _fit(body, mimic.name, None))
    assert refused is not None
    assert f"do not move on their own on this robot: {mimic.name}" in refused
    assert _unused(body, _fit(body, mimic.mimic.leader, None)) is None


def _unused(body: Embodiment, fit: DynamicsCalibration) -> str | None:
    key = calibration_id(fit)
    return dynamics_set_aside(body, {key: fit}, (), identified=False).get(key)


def test_a_fit_of_a_link_and_a_joint_of_one_name_is_not_used() -> None:
    """A station counts links and joints together (``identified_dynamics``), and this body names a
    joint after the link it moves."""
    body = BODIES["sentient-rwh"]
    name = "FL_tyre"
    mass, *rest = link_inertials(body.urdf_bytes)[name]
    x, y, z, *about = rest
    xx, xy, xz, yy, yz, zz = about
    link = LinkInertia(name, mass, (x, y, z), (xx, xy, xz, yy, yz, zz))
    joint = _fit(body, name, None)
    assert _unused(body, joint) is None
    refused = _unused(body, replace(joint, links=(link,)))
    assert refused == f"it measures both a link and a joint named {name}"


@pytest.mark.parametrize(
    ("mass", "shift", "taken"),
    [(1.2, 0.0, True), (1.21, 0.0, False), (0.2, 0.099, True), (0.2, 0.101, False)],
)
def test_a_link_far_from_its_design_is_not_used(mass: float, shift: float, taken: bool) -> None:
    """``upper_arm_link`` is designed at 0.103 kg: a fit is at most twice that plus 1 kg, its
    centre within 0.1 m (``Dynamics::calibrated``)."""
    body = embodiments["so101"]
    design, *moment = link_inertials(body.urdf_bytes)["upper_arm_link"][:4]
    x, y, z = (value / design for value in moment)
    x += shift
    square = x * x + y * y + z * z + 0.01
    about = (square - x * x, -x * y, -x * z, square - y * y, -y * z, square - z * z)
    xx, xy, xz, yy, yz, zz = (mass * value for value in about)
    link = LinkInertia(
        "upper_arm_link", mass, (mass * x, mass * y, mass * z), (xx, xy, xz, yy, yz, zz)
    )
    refused = _unused(body, replace(_fit(body, SO101_JOINT, None), links=(link,)))
    if taken:
        assert refused is None
    else:
        assert refused is not None
        assert "makes upper_arm_link" in refused and "not believable" in refused
