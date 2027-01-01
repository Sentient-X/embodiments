"""Gravity and friction compensation through one interface, for a design and for one robot: every
registered body answers or refuses, a fitted robot's answer is the regressor's, and each joint's
torque says whose numbers it rests on."""

from __future__ import annotations

import json
import math
from dataclasses import replace
from datetime import UTC, datetime
from pathlib import Path

import pytest
from sx_contracts import Sha256Digest

np = pytest.importorskip("numpy")
pytest.importorskip("scipy")

from sx_embodiments import Embodiment, embodiments  # noqa: E402
from sx_embodiments.anatomy import anatomy  # noqa: E402
from sx_embodiments.calibrate.dynamics import RigidBodyTree  # noqa: E402
from sx_embodiments.calibration import (  # noqa: E402
    CalibrationMethod,
    DynamicsCalibration,
    Evidence,
    EvidenceKind,
    JointFriction,
    JointUnitCalibration,
    Measurement,
    OtherCalibration,
    Residual,
    ResidualUnit,
    RigidCalibration,
    RigidReference,
    UnitSerial,
    calibration_from_dict,
    calibration_id,
    matrix_from_pose,
)
from sx_embodiments.dynamics import (  # noqa: E402
    BodyDynamics,
    DynamicsError,
    NoInertialsError,
)
from sx_embodiments.embodiment import embodiment_from_definition  # noqa: E402
from sx_embodiments.friction import (  # noqa: E402
    BamFriction,
    FrictionModel,
    FrictionState,
)
from sx_embodiments.instance import (  # noqa: E402
    InstanceError,
    ResolvedInstance,
    RobotConfiguration,
    Slot,
    SlotKind,
    nominal_instance,
    resolve,
)
from sx_embodiments.kinematics import Kinematics  # noqa: E402
from sx_embodiments.known.static_upper_body import STATIC_UPPER_BODY_SPEC  # noqa: E402
from sx_embodiments.relationships import Source  # noqa: E402

PARITY = (
    Path(__file__).resolve().parents[1]
    / "drivers/sx-embodiment-drivers/tests/fixtures/dynamics-parity.json"
)
#: Bodies whose vendored description states no mass a joint carries.
MASSLESS = frozenset({"franka", "panda_omron", "quest-ego"})
UNMEASURED = Measurement(CalibrationMethod.UNRECORDED, None)


@pytest.mark.parametrize("name", sorted(embodiments))
def test_every_body_says_its_gravity_torque_or_that_it_cannot(name: str) -> None:
    body = embodiments[name]
    if name in MASSLESS:
        with pytest.raises(NoInertialsError):
            BodyDynamics.of(body)
        return
    dynamics = BodyDynamics.of(body)
    rest = dict.fromkeys(dynamics.joints, 0.0)
    held = dynamics.gravity(rest)
    assert tuple(held) == Kinematics.of(body.urdf_bytes).independent
    assert all(math.isfinite(torque.value) for torque in held.values())
    assert any(torque.value for torque in held.values())
    # A design rests on its description alone, and states no friction.
    assert {source for torque in held.values() for source in torque.inertials} == {
        Source.DESCRIPTION
    }
    assert dynamics.frictional == ()
    still = dynamics.inverse(rest, {}, {})
    assert {joint: replace(torque, armature=None) for joint, torque in still.items()} == held
    # A drive map and a rated product give a joint its rotor's inertia with nothing measured.
    assert {torque.armature for torque in still.values()} <= {None, Source.ACTUATOR_MODEL}
    unstated = dynamics.friction({dynamics.joints[0]: FrictionState(0.1)})[dynamics.joints[0]]
    assert (unstated.value, unstated.friction) == (0.0, None)
    # Each value is the regressor's for the design's own mass properties.
    tree = RigidBodyTree.of(body.urdf_bytes)
    zero = np.zeros(len(tree.axes))
    assert [torque.value for torque in held.values()] == pytest.approx(
        tree.inverse(tree.parameters(), zero, zero, zero).tolist(), abs=1e-12
    )


def _body() -> Embodiment:
    return embodiment_from_definition(STATIC_UPPER_BODY_SPEC)


def _robot(body: Embodiment, *fits: DynamicsCalibration) -> ResolvedInstance:
    return resolve(body, nominal_instance(body), ()).with_dynamics(
        body, fits, {unit for fit in fits for unit in fit.units}, identified=False
    )


def _fixture(body: Embodiment) -> tuple[DynamicsCalibration, dict[str, object]]:
    fixture = json.loads(PARITY.read_text())
    fit = calibration_from_dict(fixture["calibration"])
    assert isinstance(fit, DynamicsCalibration)
    return replace(fit, description_sha256=body.urdf.sha256), fixture


def test_a_fitted_robot_s_torque_is_the_regressor_s_and_names_its_fit() -> None:
    body = _body()
    fit, fixture = _fixture(body)
    # The fit alone: no product's rotor inertia on the joints it leaves out.
    dynamics = BodyDynamics.of(body, _robot(body, fit), facts=lambda _: None)
    tree = RigidBodyTree.of(body.urdf_bytes)
    fitted = {item.joint for item in fit.joints}
    assert set(dynamics.frictional) == fitted
    samples = fixture["samples"]
    assert isinstance(samples, list)
    for sample in samples:
        q, qd, qdd = (
            dict(zip(tree.axes, sample[key], strict=True))
            for key in ("position", "velocity", "acceleration")
        )
        torque = dynamics.inverse(q, qd, qdd)
        expected = tree.inverse(
            tree.parameters(fit),
            sample["position"],
            sample["velocity"],
            sample["acceleration"],
            stiction_velocity=fit.stiction_velocity,
        )
        assert [item.value for item in torque.values()] == pytest.approx(
            expected.tolist(), abs=1e-9
        )
        assert {joint for joint, item in torque.items() if item.friction} == fitted
        # Friction alone is what the fit adds to the rigid torque and the rotors.
        held = dynamics.gravity(q)
        moving = dynamics.inverse(q, qd, {})
        states = {
            joint: FrictionState(qd[joint], moving[joint].value, -held[joint].value)
            for joint in fitted
        }
        for joint, value in dynamics.friction(states).items():
            item = next(entry for entry in fit.joints if entry.joint == joint)
            law = BamFriction.of(item.model)
            assert value.friction is Source.ROBOT_FIT
            assert value.value == pytest.approx(
                law.viscous * qd[joint] + law.coulomb * math.tanh(qd[joint] / fit.stiction_velocity)
            )
    sources = {joint: item.inertials for joint, item in dynamics.gravity(q).items()}
    links = {item.link for item in fit.links}
    for joint, found in sources.items():
        assert (Source.ROBOT_FIT in found) == bool(links & set(tree.carried(joint)))


def test_loaded_friction_reads_the_drive_and_gravity_as_the_station_does() -> None:
    body = _body()
    joint = "right_elbow_pitch_joint"
    law = BamFriction(0.3, 0.1, load_motor=0.05, load_external=0.08)
    fit = DynamicsCalibration(
        body.urdf.sha256, 0.03, (), (JointFriction(joint, law.model, 0.02),), (), UNMEASURED
    )
    dynamics = BodyDynamics.of(body, _robot(body, fit))
    design = BodyDynamics.of(body, facts=lambda _: None)
    q = dict.fromkeys(dynamics.joints, 0.2)
    rigid = design.inverse(q, {joint: 0.5}, {joint: 1.0})[joint].value
    load = -design.gravity(q)[joint].value
    state = FrictionState(0.5, rigid, load)
    assert dynamics.inverse(q, {joint: 0.5}, {joint: 1.0})[joint].value == pytest.approx(
        rigid + 0.02 * 1.0 + 0.1 * 0.5 + math.tanh(0.5 / 0.03) * law.budget(state)
    )


def test_a_fit_nothing_can_compute_leaves_the_design_s_torque() -> None:
    body = _body()
    joint = "right_elbow_pitch_joint"
    lugre = FrictionModel("lugre", {"sigma0": 1.0e5})
    fit = DynamicsCalibration(
        body.urdf.sha256, 0.02, (), (JointFriction(joint, lugre),), (), UNMEASURED
    )
    robot = _robot(body, fit)
    [aside] = robot.set_aside
    assert aside.calibration == fit and "lugre" in aside.reason
    dynamics, design = BodyDynamics.of(body, robot), BodyDynamics.of(body)
    rest = dict.fromkeys(dynamics.joints, 0.0)
    assert dynamics.inverse(rest, {joint: 0.3}, {}) == design.inverse(rest, {joint: 0.3}, {})
    added = dynamics.friction({joint: FrictionState(0.1)})[joint]
    assert (added.value, added.friction) == (0.0, None)
    with pytest.raises(DynamicsError, match="missing"):
        dynamics.gravity({joint: 0.0})
    with pytest.raises(DynamicsError, match="no_such_joint"):
        dynamics.gravity({**rest, "no_such_joint": 0.0})


def test_a_robot_carries_several_fits_on_disjoint_joints() -> None:
    body = _body()

    def fit(joint: str, coulomb: float, stiction: float) -> DynamicsCalibration:
        friction = JointFriction(joint, BamFriction(coulomb, 0.0).model)
        return DynamicsCalibration(
            body.urdf.sha256, stiction, (), (friction,), (UnitSerial("bus:1"),), UNMEASURED
        )

    left = fit("left_elbow_pitch_joint", 0.4, 0.02)
    right = fit("right_elbow_pitch_joint", 0.6, 0.05)
    robot = _robot(body, left, right)
    assert {item.measured for item in robot.dynamics} == {
        calibration_id(left),
        calibration_id(right),
    }
    assert robot.instance == nominal_instance(body)
    dynamics = BodyDynamics.of(body, robot)
    state = FrictionState(0.03)
    added = dynamics.friction(dict.fromkeys(dynamics.frictional, state))
    assert added["left_elbow_pitch_joint"].value == pytest.approx(0.4 * math.tanh(0.03 / 0.02))
    assert added["right_elbow_pitch_joint"].value == pytest.approx(0.6 * math.tanh(0.03 / 0.05))
    # Nothing says which of two undated fits of one joint is newer; the other arm's stays.
    tied = _robot(body, left, right, fit("left_elbow_pitch_joint", 0.5, 0.02))
    assert [item.calibration for item in tied.dynamics] == [right]
    assert len(tied.set_aside) == 2
    assert all("measures left_elbow_pitch_joint" in item.reason for item in tied.set_aside)
    design = resolve(body, nominal_instance(body), ())
    elsewhere = design.with_dynamics(body, (left,), (), identified=False)
    assert elsewhere.dynamics == ()
    assert [item.reason for item in elsewhere.set_aside] == ["part bus:1 is not on this robot"]


def _dated(fit: DynamicsCalibration, day: int) -> DynamicsCalibration:
    return replace(
        fit, measurement=replace(fit.measurement, measured_at=datetime(2026, 12, day, tzinfo=UTC))
    )


def test_the_newest_fit_that_holds_is_used_whole() -> None:
    body = _body()

    def fit(day: int, coulomb: float, *joints: str) -> DynamicsCalibration:
        entries = tuple(JointFriction(joint, BamFriction(coulomb, 0.0).model) for joint in joints)
        description = Sha256Digest(body.urdf.sha256)
        return _dated(DynamicsCalibration(description, 0.02, (), entries, (), UNMEASURED), day)

    elbow, roll = "left_elbow_pitch_joint", "left_wrist_roll_joint"
    old, new = fit(1, 0.4, elbow, roll), fit(2, 0.6, elbow)
    gone = replace(fit(3, 0.9, elbow), description_sha256=Sha256Digest("0" * 64))
    robot = _robot(body, old, new, gone)
    assert [item.calibration for item in robot.dynamics] == [new]
    # The older fit measured another joint too, and a part of a fit is another model.
    assert BodyDynamics.of(body, robot).frictional == (elbow,)
    reasons = {item.measured: item.reason for item in robot.set_aside}
    assert set(reasons) == {calibration_id(old), calibration_id(gone)}
    assert reasons[calibration_id(old)].endswith("and the newer is used")
    assert "another description" in reasons[calibration_id(gone)]
    # A fit added later is judged with the rest, whatever order they came in.
    later = _robot(body, new).with_dynamics(body, (gone, old), (), identified=False)
    assert (later.dynamics, later.set_aside) == (robot.dynamics, robot.set_aside)


def test_an_identified_robot_uses_its_own_fit_and_none_that_names_no_robot() -> None:
    """A fit that says nothing of where it was made may be any robot's: however new it is, it
    does not take the place of this robot's own."""
    body = _body()
    bus = UnitSerial("bridge:1")

    def fit(day: int, coulomb: float, *units: UnitSerial) -> DynamicsCalibration:
        entry = JointFriction("left_elbow_pitch_joint", BamFriction(coulomb, 0.0).model)
        measured = replace(UNMEASURED, measured_at=datetime(2026, 12, day, tzinfo=UTC))
        description = Sha256Digest(body.urdf.sha256)
        return DynamicsCalibration(description, 0.02, (), (entry,), units, measured)

    own, unbound = fit(1, 0.4, bus), fit(2, 9.0)
    design = resolve(body, nominal_instance(body), ())

    alone = design.with_dynamics(body, (unbound,), (bus,), identified=True)
    assert alone.dynamics == ()
    assert [item.reason for item in alone.set_aside] == [
        "it does not say which robot it was made on"
    ]
    both = design.with_dynamics(body, (own, unbound), (bus,), identified=True)
    assert [item.calibration for item in both.dynamics] == [own]
    assert [item.calibration for item in both.set_aside] == [unbound]
    # Where nobody recorded which robot this is, there is no robot to be another's.
    unnamed = design.with_dynamics(body, (unbound,), (bus,), identified=False)
    assert [item.calibration for item in unnamed.dynamics] == [unbound]


def test_a_reference_fit_and_the_fit_it_was_certified_beside_are_used_or_set_aside_as_one() -> None:
    body = _body()
    source = "d" * 64

    def fit(
        day: int, joint: str, method: CalibrationMethod, kind: EvidenceKind | None
    ) -> DynamicsCalibration:
        evidence = () if kind is None else (Evidence(kind, source),)
        entry = JointFriction(joint, BamFriction(0.4, 0.0).model)
        reference = method is CalibrationMethod.REFERENCE_MODEL_FIT
        residual = Residual(1e-5, ResidualUnit.NEWTON_METRE) if reference else None
        at = datetime(2026, 12, day, tzinfo=UTC)
        measured = Measurement(method, at, residual, evidence)
        description = Sha256Digest(body.urdf.sha256)
        return DynamicsCalibration(description, 0.02, (), (entry,), (), measured)

    identified = CalibrationMethod.DYNAMICS_IDENTIFICATION
    left, right = "left_elbow_pitch_joint", "right_elbow_pitch_joint"
    trimmed = fit(1, right, identified, EvidenceKind.SEALED_DOCUMENT)
    arm = fit(2, left, CalibrationMethod.REFERENCE_MODEL_FIT, EvidenceKind.CERTIFIED_BESIDE)

    def used(*fits: DynamicsCalibration) -> set[str]:
        robot = _robot(body, *fits)
        assert {item.measured for item in (*robot.dynamics, *robot.set_aside)} == {
            calibration_id(item) for item in fits
        }
        BodyDynamics.of(body, robot)
        return {item.measured for item in robot.dynamics}

    pair = {calibration_id(trimmed), calibration_id(arm)}
    assert used(trimmed, arm) == pair
    assert used(arm) == set()
    # A newer fit of one of their joints takes the place of both; an older one of neither.
    newer, older = fit(3, right, identified, None), fit(1, left, identified, None)
    assert used(trimmed, arm, newer) == {calibration_id(newer)}
    assert used(trimmed, arm, older) == pair
    # The trimmed fit is a part of a model, and does not hold without the other part.
    lost = replace(arm, description_sha256=Sha256Digest("0" * 64))
    assert used(trimmed, lost) == set()
    # Two arms certified beside one fit: the newer, with that fit.
    again = replace(
        arm, measurement=replace(arm.measurement, measured_at=datetime(2026, 12, 5, tzinfo=UTC))
    )
    assert used(trimmed, arm, again) == {calibration_id(trimmed), calibration_id(again)}


def _measured(
    body: Embodiment, travel: tuple[float, float]
) -> tuple[ResolvedInstance, str, RigidCalibration]:
    """An SO-101 with one joint's travel and one fixed edge measured."""
    coordinate = next(c for c in body.state.coordinates if c.axis.actuator is not None)
    place = f"{coordinate.instance}/{coordinate.axis.name}"
    joint = body.joint_names[body.state.coordinates.index(coordinate)]
    unit = UnitSerial("motor-1")
    zero = JointUnitCalibration(unit, 0.05, 1, travel, UNMEASURED)
    moved = RigidCalibration(
        "gripper_link",
        "gripper_frame_link",
        matrix_from_pose((0.002, 0.0, 0.003), (0.0, 0.0, 0.0, 1.0)),
        RigidReference.DESCRIPTION,
        body.urdf.sha256,
        (),
        UNMEASURED,
    )
    other = OtherCalibration("thermal_drift", {"unit": "motor-1", "per_degree": 0.01}, UNMEASURED)
    calibrations = (zero, moved, other)
    configuration = RobotConfiguration.of(
        body.id, {Slot(SlotKind.ACTUATOR, place): unit}, calibrations
    )
    robot = resolve(body, configuration, calibrations)
    assert robot.others == (other,)
    return robot, joint, moved


def test_a_built_robot_reads_as_a_body_with_its_measurements_applied() -> None:
    design = embodiments["so101"]
    robot, joint, moved = _measured(design, (-0.5, 100.0))
    built = robot.body(design)
    assert built.id != design.id
    before, after = Kinematics.of(design.urdf_bytes), Kinematics.of(built.urdf_bytes)
    # The measured travel narrows the limit; past the design's own limit, the design stands.
    limits = before.joints[joint].limit, after.joints[joint].limit
    assert limits[0] is not None and limits[1] is not None
    assert (limits[1].lower, limits[1].upper) == (-0.5, limits[0].upper)
    assert limits[1].effort == limits[0].effort
    # The measured edge stands in the description, and nothing else moved.
    edge = (moved.parent_frame, moved.child_frame)
    assert after.pose(*edge) == pytest.approx(robot.kinematics(design).pose(*edge))
    assert after.pose(*edge) != pytest.approx(before.pose(*edge), abs=1e-6)
    changed = {
        name for name in before.joints if before.joints[name].origin != after.joints[name].origin
    }
    assert changed == {after.parent_joint[moved.child_frame]}
    # Whatever reads a body reads this robot.
    assert anatomy(built).hands[0].name == anatomy(design).hands[0].name
    held = BodyDynamics.of(built).gravity(dict.fromkeys(after.independent, 0.0))
    assert set(held) == set(before.independent)
    # The binding stays the design's.
    assert BodyDynamics.of(design, robot).joints == before.independent
    with pytest.raises(InstanceError, match="different embodiment"):
        BodyDynamics.of(built, robot)


def test_a_robot_with_nothing_measured_is_its_design_and_keeps_its_limit_past_a_bad_travel() -> (
    None
):
    design = embodiments["so101"]
    assert resolve(design, nominal_instance(design), ()).body(design) is design
    robot, joint, _ = _measured(design, (100.0, 101.0))
    [aside] = robot.set_aside
    assert joint in aside.reason and "outside the joint's own" in aside.reason
    limits = [
        Kinematics.of(body.urdf_bytes).joints[joint].limit for body in (design, robot.body(design))
    ]
    assert limits[0] == limits[1]
