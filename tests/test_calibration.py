"""Three calibration kinds, one robot instance, and every body resolving through them."""

import json
from collections.abc import Callable
from dataclasses import replace
from datetime import UTC, datetime
from pathlib import Path
from typing import cast

import pytest
from sx_contracts import Sha256Digest
from sx_contracts.identity import content_digest

from sx_embodiments.calibration import (
    IDENTITY_TRANSFORM,
    UNCALIBRATED_ZERO,
    Calibration,
    CalibrationError,
    CalibrationMethod,
    CameraUnitCalibration,
    Evidence,
    EvidenceKind,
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
    calibration_to_dict,
    matrix_from_pose,
)
from sx_embodiments.embodiment import Embodiment, embodiment_from_definition
from sx_embodiments.errors import EmbodimentSchemaError
from sx_embodiments.instance import (
    InstanceError,
    ResolvedInstance,
    RobotConfiguration,
    Slot,
    SlotKind,
    description_links,
    nominal_instance,
    resolve,
    slots,
)
from sx_embodiments.kinematics import Kinematics
from sx_embodiments.known import definitions, embodiments
from sx_embodiments.layout import EncoderReadout, JointLayout
from sx_embodiments.parts import ChainSpec

DRIVERS = Path(__file__).resolve().parents[1] / "drivers"

MEASURED = Measurement(
    CalibrationMethod.CHECKERBOARD,
    datetime(2026, 10, 17, 4, 0, tzinfo=UTC),
    Residual(0.4, ResidualUnit.PIXEL),
    (Evidence(EvidenceKind.IMAGE, "a" * 64),),
)


def _bodies() -> list[Embodiment]:
    bodies: list[Embodiment] = []
    for definition in definitions():
        try:
            bodies.append(embodiment_from_definition(definition))
        except EmbodimentSchemaError:
            continue
    return bodies


BODIES = _bodies()


def _camera(unit: str = "cam-1", width: int = 1280, height: int = 960) -> CameraUnitCalibration:
    return CameraUnitCalibration(
        unit=UnitSerial(unit),
        width=width,
        height=height,
        image_from_camera=(870.0, 0.0, 640.0, 0.0, 870.0, 480.0, 0.0, 0.0, 1.0),
        distortion_model="plumb_bob",
        distortion_coefficients=(0.01, -0.02, 0.0, 0.0, 0.001),
        measurement=MEASURED,
    )


def _joint(unit: str = "motor-1", zero: float = 0.031) -> JointUnitCalibration:
    return JointUnitCalibration(
        unit=UnitSerial(unit),
        zero_offset=zero,
        direction=1,
        range=(-1.9, 1.9),
        measurement=Measurement(CalibrationMethod.HOMING, None),
    )


def _rigid(parent: str, child: str, body: Embodiment) -> RigidCalibration:
    return RigidCalibration(
        parent_frame=parent,
        child_frame=child,
        parent_from_child=matrix_from_pose((0.001, 0.0, -0.002), (0.0, 0.0, 0.0, 1.0)),
        reference=RigidReference.DESCRIPTION,
        description_sha256=Sha256Digest(body.urdf.sha256),
        units=(),
        measurement=MEASURED,
    )


@pytest.mark.parametrize("body", BODIES, ids=lambda body: str(body.name))
def test_every_body_resolves_to_its_nominal_design_labelled_nominal(body: Embodiment) -> None:
    """With nothing measured, every slot falls back to the design and says so."""
    resolved = resolve(body, nominal_instance(body), ())
    assert [camera.name for camera in resolved.cameras] == [c.name for c in body.cameras]
    for camera in resolved.cameras:
        assert camera.measured is None and camera.calibration is None
    for joint in resolved.joints:
        assert joint.measured is None
        assert (joint.zero_offset, joint.direction) == (UNCALIBRATED_ZERO, 1)
    assert {slot for slot in slots(body) if slot.kind is SlotKind.COMPONENT} == {
        Slot(SlotKind.COMPONENT, component.instance)
        for component in body.components
        if component.instance not in {camera.name for camera in body.cameras}
    }


@pytest.mark.parametrize("body", BODIES, ids=lambda body: str(body.name))
def test_every_driven_or_encoder_read_coordinate_is_a_slot(body: Embodiment) -> None:
    names = {slot.name for slot in slots(body) if slot.kind is not SlotKind.CAMERA}
    for coordinate in body.state.coordinates:
        if coordinate.axis.actuator is not None:
            assert f"{coordinate.instance}/{coordinate.axis.name}" in names


def test_the_nominal_zero_is_the_zero_every_driver_transcript_was_minted_with() -> None:
    """The Rust drivers and their transcripts use the uncalibrated zero this module names."""
    minters = sorted(DRIVERS.glob("*/tests/fixtures/*/mint.py"))
    assert minters
    for minter in minters:
        assert f"UNCALIBRATED_ZERO = {UNCALIBRATED_ZERO!r}" in minter.read_text(), minter
    binding = (DRIVERS / "sx-embodiment-drivers/src/binding.rs").read_text()
    assert f"pub const UNCALIBRATED_ZERO: f64 = {UNCALIBRATED_ZERO!r};" in binding
    assert "pub const UNCALIBRATED_DIRECTION: i8 = 1;" in binding
    assert "pub fn calibrated(self, zero: f64, direction: i8)" in binding


@pytest.mark.parametrize(
    "calibration",
    [
        _camera(),
        _joint(),
        RigidCalibration(
            "base_link",
            "camera_link",
            IDENTITY_TRANSFORM,
            RigidReference.ABSOLUTE,
            None,
            (UnitSerial("arm-7"), UnitSerial("cam-1")),
            MEASURED,
        ),
    ],
    ids=["camera_unit", "joint_unit", "rigid"],
)
def test_each_kind_round_trips_through_its_one_document(calibration: Calibration) -> None:
    document = json.loads(json.dumps(calibration_to_dict(calibration)))
    assert calibration_from_dict(document) == calibration
    assert calibration_id(calibration_from_dict(document)) == calibration_id(calibration)


def test_a_calibration_of_another_kind_is_carried_whole() -> None:
    document = {
        "schema": "sx.calibration/v1",
        "kind": "thermal_drift",
        "measurement": MEASURED.to_dict(),
        "unit": "motor-1",
        "model": {"kind": "spline", "knots": [0, 1.0, 2.5e-7]},
    }
    before = json.dumps(document, sort_keys=True)
    calibration = calibration_from_dict(document)
    assert isinstance(calibration, OtherCalibration)
    assert json.dumps(calibration_to_dict(calibration), sort_keys=True) == before
    assert calibration_id(calibration) == content_digest(json.loads(before))
    arm = _so101()
    robot = resolve(arm, RobotConfiguration.of(arm.id, {}, (calibration,)), (calibration,))
    assert robot.others == (calibration,)
    # A kind this package reads is read as that kind, or not at all.
    with pytest.raises(CalibrationError, match="its kind is not one"):
        OtherCalibration("rigid", {}, MEASURED)


def test_an_unknown_field_is_refused() -> None:
    """A field the reader would drop is one the id does not cover, so it is refused."""
    document = calibration_to_dict(_joint())
    with pytest.raises(CalibrationError):
        calibration_from_dict({**document, "sign": 1})
    measurement = cast("dict[str, object]", document["measurement"])
    with pytest.raises(CalibrationError):
        calibration_from_dict({**document, "measurement": {**measurement, "operator": "x"}})
    camera = calibration_to_dict(_camera())
    measured = cast("dict[str, object]", camera["measurement"])
    residual = {**cast("dict[str, object]", measured["residual"]), "std": 0.1}
    with pytest.raises(CalibrationError):
        calibration_from_dict({**camera, "measurement": {**measured, "residual": residual}})
    evidence = [{"kind": "image", "reference": "a" * 64, "note": "x"}]
    with pytest.raises(CalibrationError):
        calibration_from_dict({**camera, "measurement": {**measured, "evidence": evidence}})
    with pytest.raises(CalibrationError):
        calibration_from_dict({**document, "schema": "sx.calibration/v0"})


@pytest.mark.parametrize(
    "build",
    [
        lambda: _camera(width=0),
        lambda: CameraUnitCalibration(UnitSerial("c"), 640, 480, (1.0,) * 9, "none", (), MEASURED),
        lambda: CameraUnitCalibration(
            UnitSerial("c"),
            640,
            480,
            (500.0, 0.0, 320.0, 0.0, 500.0, 240.0, 0.0, 0.0, 1.0),
            "equidistant",
            (0.1,),
            MEASURED,
        ),
        lambda: RigidCalibration(
            "a", "b", (2.0, *IDENTITY_TRANSFORM[1:]), RigidReference.ABSOLUTE, None, (), MEASURED
        ),
        lambda: RigidCalibration(
            "a", "b", IDENTITY_TRANSFORM, RigidReference.DESCRIPTION, None, (), MEASURED
        ),
        lambda: RigidCalibration(
            "a",
            "a",
            matrix_from_pose((0.1, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
            RigidReference.ABSOLUTE,
            None,
            (),
            MEASURED,
        ),
        lambda: RigidCalibration(
            "a",
            "a",
            matrix_from_pose((1.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
            RigidReference.DESCRIPTION,
            Sha256Digest("c" * 64),
            (),
            MEASURED,
        ),
        lambda: JointUnitCalibration(UnitSerial("m"), float("nan"), 1, None, MEASURED),
        lambda: JointUnitCalibration(UnitSerial("m"), 0.0, 1, (1.0, -1.0), MEASURED),
        lambda: Measurement(CalibrationMethod.HOMING, datetime(2026, 1, 1)),
    ],
)
def test_a_malformed_measurement_is_refused(build: Callable[[], object]) -> None:
    with pytest.raises(CalibrationError):
        build()


def _so101() -> Embodiment:
    return embodiments["so101"]


def _quest() -> Embodiment:
    return next(body for body in BODIES if body.name == "quest-ego")


def test_a_measured_joint_and_camera_replace_the_nominal_ones() -> None:
    arm = _so101()
    slot = next(slot for slot in slots(arm) if slot.kind is SlotKind.ACTUATOR)
    joint = _joint()
    instance = RobotConfiguration.of(arm.id, {slot: UnitSerial("motor-1")}, (joint,))
    resolved = resolve(arm, instance, (joint,))
    assert resolved.joint(slot).zero_offset == joint.zero_offset
    assert resolved.joint(slot).measured == calibration_id(joint)
    assert resolved.joint(slot).unit == "motor-1"

    head = _quest()
    camera_name = head.cameras[0].name
    optics = head.cameras[0].camera.optics
    camera = _camera(width=optics.width, height=optics.height)
    camera_slot = Slot(SlotKind.CAMERA, camera_name)
    instance = RobotConfiguration.of(head.id, {camera_slot: UnitSerial("cam-1")}, (camera,))
    assert resolve(head, instance, (camera,)).camera(camera_name).calibration == camera


def test_an_instance_document_round_trips_and_its_id_is_its_content() -> None:
    arm = _so101()
    slot = next(slot for slot in slots(arm) if slot.kind is SlotKind.ACTUATOR)
    instance = RobotConfiguration.of(arm.id, {slot: UnitSerial("motor-1")}, (_joint(),))
    document = json.loads(json.dumps(instance.to_dict()))
    assert RobotConfiguration.from_dict(document) == instance
    assert RobotConfiguration.from_dict(document).id == instance.id
    assert (
        RobotConfiguration.of(arm.id, {slot: UnitSerial("motor-2")}, (_joint(),)).id != instance.id
    )


def test_a_joint_is_measured_by_the_newest_zero_that_holds_else_it_is_the_design_s() -> None:
    arm = _so101()
    actuator = next(slot for slot in slots(arm) if slot.kind is SlotKind.ACTUATOR)
    component = next(slot for slot in slots(arm) if slot.kind is SlotKind.COMPONENT)
    joint = _joint()
    placed = {actuator: UnitSerial("motor-1")}
    with pytest.raises(InstanceError, match="different embodiment"):
        resolve(_quest(), RobotConfiguration.of(arm.id, placed, (joint,)), (joint,))
    with pytest.raises(InstanceError, match="no camera 'nowhere'"):
        bad = {Slot(SlotKind.CAMERA, "nowhere"): UnitSerial("x")}
        resolve(arm, RobotConfiguration.of(arm.id, bad, ()), ())

    def robot(
        units: dict[Slot, UnitSerial],
        selected: tuple[Calibration, ...],
        supplied: tuple[Calibration, ...] | None = None,
    ) -> ResolvedInstance:
        configuration = RobotConfiguration.of(arm.id, units, selected)
        found = resolve(arm, configuration, selected if supplied is None else supplied)
        # The record is as it was written, and what a driver runs of it resolves the same.
        assert found.instance == configuration
        ran = resolve(arm, found.in_use, supplied or selected)
        assert (ran.joints, ran.frames) == (found.joints, found.frames)
        return found

    def unused(found: ResolvedInstance) -> list[tuple[Calibration | None, str]]:
        """What was set aside, of a robot none of whose joints is measured."""
        assert all(item.measured is None and item.zero_offset == 0.0 for item in found.joints)
        assert found.in_use.calibrations == ()
        return [(item.calibration, item.reason) for item in found.set_aside]

    assert unused(robot(placed, (joint,), ())) == [
        (None, "the robot's record uses it, and it is not recorded")
    ]
    assert unused(robot(placed, (), (joint,))) == [(joint, "the robot's record does not use it")]
    assert unused(robot({}, (joint,))) == [(joint, "part motor-1 is not on this robot")]
    [(_, reason)] = unused(robot({component: UnitSerial("motor-1")}, (joint,)))
    assert "does not measure" in reason
    unnamed = JointUnitCalibration(None, 0.0, 1, None, MEASURED)
    assert unused(robot(placed, (unnamed,))) == [
        (unnamed, "it does not say which part it measured")
    ]
    # Two undated zeros of one motor: nothing says which it has now.
    second = _joint(zero=0.5)
    assert {item for item, _ in unused(robot(placed, (joint, second)))} == {joint, second}
    # A dated one is used before them, and the newest of the dated ones before it.
    dated = replace(second, measurement=MEASURED)
    later = replace(
        _joint(zero=0.2),
        measurement=replace(MEASURED, measured_at=datetime(2026, 11, 1, tzinfo=UTC)),
    )
    found = robot(placed, (joint, dated, later))
    assert found.joint(actuator).measured == calibration_id(later)
    assert {item.calibration for item in found.set_aside} == {joint, dated}
    assert all(item.reason.endswith("and the newer is used") for item in found.set_aside)
    # One that does not hold never takes the place of one that does.
    broken = replace(later, range=(50.0, 51.0))
    found = robot(placed, (dated, broken))
    assert found.joint(actuator).measured == calibration_id(dated)
    with pytest.raises(InstanceError, match="one part is in two places"):
        RobotConfiguration.of(arm.id, {actuator: UnitSerial("m"), component: UnitSerial("m")}, ())


def test_a_motor_and_an_encoder_of_one_joint_measured_to_travel_apart() -> None:
    """A joint with both: what it reaches is what both reach, and when that is nothing the
    newer of the two stands."""
    design = _so101()
    component, *others = design.components
    part = component.part
    assert isinstance(part, ChainSpec)
    axis, *rest = part.layout.axes
    read = JointLayout((replace(axis, observation=EncoderReadout("as5600")), *rest))
    attachment = replace(component.attachment, part=replace(part, layout=read))
    body = replace(design, components=(replace(component, attachment=attachment), *others))
    [encoder] = [slot for slot in slots(body) if slot.kind is SlotKind.ENCODER]
    motor = Slot(SlotKind.ACTUATOR, encoder.name)
    units = {motor: UnitSerial("motor-1"), encoder: UnitSerial("encoder-1")}
    low = replace(_joint("motor-1"), range=(-1.5, 0.5), measurement=MEASURED)
    for travel, kept in (((-0.5, 1.5), 2), ((0.6, 1.5), 1)):
        high = replace(_joint("encoder-1"), range=travel)
        both = (low, high)
        robot = resolve(body, RobotConfiguration.of(body.id, units, both), both)
        assert robot.joint(motor).measured == calibration_id(low)
        assert len([joint for joint in robot.joints if joint.measured]) == kept
        limit = Kinematics.of(robot.body(body).urdf_bytes).joints[body.joint_names[0]].limit
        assert limit is not None
        assert (limit.lower, limit.upper) == ((-0.5, 0.5) if kept == 2 else (-1.5, 0.5))
    [aside] = robot.set_aside
    assert aside.calibration == high and "travel apart" in aside.reason


def test_a_rigid_calibration_joins_true_links_of_the_exact_description() -> None:
    arm = _so101()
    links = ("gripper_link", "gripper_frame_link")
    assert set(links) <= description_links(arm.urdf_bytes)
    good = _rigid(links[0], links[1], arm)
    resolved = resolve(arm, RobotConfiguration.of(arm.id, {}, (good,)), (good,))
    assert resolved.frames[0].calibration == good
    invented = _rigid(links[0], "not_a_link", arm)
    other = RigidCalibration(
        links[0],
        links[1],
        IDENTITY_TRANSFORM,
        RigidReference.DESCRIPTION,
        Sha256Digest("b" * 64),
        (),
        MEASURED,
    )
    gone = replace(good, units=(UnitSerial("cam-9"),))
    edges = (good, invented, other, gone)
    resolved = resolve(arm, RobotConfiguration.of(arm.id, {}, edges), edges)
    assert [frame.calibration for frame in resolved.frames] == [good]
    assert {item.measured: item.reason for item in resolved.set_aside} == {
        calibration_id(gone): "part cam-9 is not on this robot",
        calibration_id(invented): "this robot has no link 'not_a_link'",
        calibration_id(other): "it was made against another description of the robot",
    }


def test_a_camera_measured_at_another_raster_than_the_body_declares_keeps_its_nominal_lens() -> (
    None
):
    head = _quest()
    name = head.cameras[0].name
    camera = _camera(width=1920, height=1080)
    instance = RobotConfiguration.of(
        head.id, {Slot(SlotKind.CAMERA, name): UnitSerial("cam-1")}, (camera,)
    )
    resolved = resolve(head, instance, (camera,))
    assert resolved.camera(name).calibration is None and resolved.camera(name).unit == "cam-1"
    [aside] = resolved.set_aside
    assert "the camera records 1280x960" in aside.reason


def test_physical_identity_is_independent_of_body_units_and_calibration() -> None:
    from dataclasses import replace

    from sx_embodiments.instance import RobotInstance

    robot = RobotInstance.commission()
    body = _quest()
    baseline = nominal_instance(body)
    first = robot.binding(baseline)
    assert RobotInstance.from_binding(first, baseline) == robot
    assert first != RobotInstance.commission().binding(baseline)
    for revision in (
        nominal_instance(next(b for b in BODIES if b.id != body.id)),
        replace(baseline, calibrations=(calibration_id(_camera()),)),
    ):
        assert first["instance"] != revision.id
        assert robot.binding(revision)["physical_instance_id"] == str(robot.id)
        with pytest.raises(InstanceError):
            RobotInstance.from_binding(first, revision)
    for invalid in (
        "",
        "A48A4070-F302-4F75-966A-6F611AD50D85",
        "00000000-0000-0000-0000-000000000000",
        str(baseline.id),
    ):
        with pytest.raises(InstanceError):
            RobotInstance.named(invalid)


def test_measurement_identity_cannot_establish_unique_evidence() -> None:
    from sx_embodiments.calibration import measured_values, measurement_sources

    a, b = _camera("first"), _camera("second")
    assert calibration_id(a) != calibration_id(b)
    assert measured_values(a) == measured_values(b)
    assert measurement_sources(a) == measurement_sources(b)
    assert measurement_sources(_joint()) is None


def test_pivot_correction_is_in_description_tip_axes() -> None:
    from dataclasses import replace

    from sx_embodiments import development_embodiments
    from sx_embodiments.instance import require_tip, tip_correction
    from sx_embodiments.kinematics import Kinematics, compose

    body = development_embodiments["yubi-parallel"]
    point = (0.0941, 0.004, 0.0323)
    correction = tip_correction(body, "left", point)
    nominal = Kinematics.of(body.urdf_bytes).pose("left_hand_root", "left_gripper_tip")
    assert compose(nominal, correction)[3::4][:3] == pytest.approx(point)
    record = replace(
        _rigid("left_base_link", "left_gripper_tip", body),
        units=(UnitSerial("encoder"),),
        parent_from_child=correction,
    )
    require_tip(body, "left", "encoder", record)
    pivot = replace(record, measurement=replace(record.measurement, method=CalibrationMethod.PIVOT))
    assert calibration_from_dict(calibration_to_dict(pivot)) == pivot
    for side, unit in [("right", "encoder"), ("left", "replacement")]:
        with pytest.raises(InstanceError):
            require_tip(body, side, unit, record)
    with pytest.raises(InstanceError):
        require_tip(development_embodiments["yubi"], "left", "encoder", record)


def test_lens_outline_obeys_the_measured_model() -> None:
    import math
    from dataclasses import replace

    from sx_embodiments.calibration import optical_rays

    camera = replace(_camera(), distortion_model="none", distortion_coefficients=())
    for model, d in (
        ("none", ()),
        ("equidistant", (0.0,) * 4),
        ("kannala_brandt", (0.0,) * 4),
        ("plumb_bob", (0.0,) * 5),
        ("rational_polynomial", (0.0,) * 8),
    ):
        rays = optical_rays(replace(camera, distortion_model=model, distortion_coefficients=d))
        assert len(rays) == 4 * 16 * 3
        x, y, z = rays[:3]
        assert math.hypot(x, y, z) == pytest.approx(1.0)
        assert x / y == pytest.approx(640 / 480)
        assert x < 0 and y < 0
        if len(d) == 4:
            assert math.acos(z) == pytest.approx(800 / 870)
        else:
            assert x / z == pytest.approx(-640 / 870)
    assert not optical_rays(
        replace(
            camera, distortion_model="equidistant", distortion_coefficients=(-2.0, 0.0, 0.0, 0.0)
        )
    )


def test_wrist_and_tip_need_declared_hand_links() -> None:
    from sx_embodiments import development_embodiments
    from sx_embodiments.instance import tool_frame, wrist_frame

    for name in ("yubi", "yubi-parallel"):
        body = development_embodiments[name]
        assert wrist_frame(body, "left") == "left_hand_cam_optical"
        assert tool_frame(body, "right") == "right_gripper_tip"
        with pytest.raises(InstanceError):
            wrist_frame(body, "head")
