"""A cell composed on the spot (any robots, any cameras, any layout) is a body like any other:
it faces a way, has hands and a gaze, draws, streams, and takes its members' units and
measurements."""

import dataclasses
import json
import math
import random
import typing
from datetime import UTC, datetime

import pytest
from sx_contracts import Sha256Digest
from sx_contracts.identity import JsonValue
from sx_geometry.frames import Direction as Side

from sx_embodiments import (
    Direction,
    Embodiment,
    PlacedEmbodiment,
    compose_embodiments,
    development_embodiments,
    embodiments,
)
from sx_embodiments.anatomy import anatomy
from sx_embodiments.calibration import (
    CalibrationMethod,
    CameraUnitCalibration,
    DynamicsCalibration,
    Evidence,
    EvidenceKind,
    JointFriction,
    JointUnitCalibration,
    Measurement,
    Residual,
    ResidualUnit,
    RigidCalibration,
    RigidReference,
    UnitSerial,
    calibration_id,
)
from sx_embodiments.composition import compose_document
from sx_embodiments.errors import CompositionError, EmbodimentSchemaError
from sx_embodiments.frames import FrameDeclarationError, root_axes, sides
from sx_embodiments.friction import BamFriction
from sx_embodiments.instance import (
    InstanceError,
    MemberInstance,
    RobotConfiguration,
    Slot,
    SlotKind,
    compose_instances,
    drive_document,
    nominal_instance,
    resolve,
    slots,
)
from sx_embodiments.kinematics import Kinematics, compose, from_xyz_rpy
from sx_embodiments.known import facing, realsense
from sx_embodiments.media import media_document
from sx_embodiments.parts import CameraSpec
from sx_embodiments.render_pack import build

MEASURED = Measurement(
    CalibrationMethod.CHECKERBOARD,
    datetime(2026, 12, 31, 4, 0, tzinfo=UTC),
    Residual(0.3, ResidualUnit.PIXEL),
    (Evidence(EvidenceKind.IMAGE, "c" * 64),),
)


def _colour() -> CameraSpec:
    """A registered camera's optics, standing in for the stream the cell's cameras are run at."""
    head = development_embodiments["sentient-humanoid"]
    return next(camera.camera for camera in head.cameras if camera.name == "head")


D405 = realsense.realsense_module("d405", {"color": _colour()})


def _cell() -> Embodiment:
    return compose_embodiments(
        "cell",
        {
            "left": PlacedEmbodiment(embodiments["so101"], xyz=(0.0, 0.3, 0.0)),
            "right": PlacedEmbodiment(embodiments["piper"], xyz=(0.0, -0.3, 0.0)),
            "top": PlacedEmbodiment(D405, xyz=(0.3, 0.0, 1.0), rpy=(0.0, math.pi / 2, 0.0)),
            "wrist": PlacedEmbodiment(D405, xyz=(0.0, 0.0, 0.05), parent="left/gripper_link"),
        },
        label="Cell",
    )


def test_two_different_arms_and_two_cameras_compose_into_one_addressable_body() -> None:
    cell = _cell()
    assert cell.state.width == embodiments["so101"].state.width + embodiments["piper"].state.width
    assert [camera.name for camera in cell.cameras] == ["top.color", "wrist.color"]
    # The cell faces the way both arms face, so its hands have sides.
    assert facing(cell) is Direction.POS_X
    found = anatomy(cell)
    left, right = found.hand("left"), found.hand("right")
    assert (left.side, right.side) == (Side.LEFT, Side.RIGHT)
    assert (left.arm, right.arm) == ("left.arm", "right.arm")
    assert set(left.joints) == set(found.groups["left.arm"])
    # The camera placed on the SO-101's gripper rides that hand; the one over the table is a
    # fixed view of the scene.
    assert left.views == ("wrist.color",) and right.views == ()
    assert [(gaze.views, gaze.active) for gaze in found.gazes] == [(("top.color",), False)]
    # It draws and streams like a registered body.
    pack = json.loads(build(cell).document)
    assert pack["tcp_frames"] == {}  # nobody checked these tool points on hardware
    assert {tool["side"] for tool in pack["tools"]} == {"left", "right"}
    plan = media_document(cell, resolve(cell, nominal_instance(cell), ()))
    assert [track["track"] for track in plan["tracks"]] == ["top-color", "wrist-color"]


def test_a_recipe_renders_the_same_body_on_another_host() -> None:
    cell = _cell()
    recipe = cell.composition
    assert recipe is not None
    document = json.loads(json.dumps(recipe.to_dict()))
    held = {str(body.id): body for body in embodiments.values()}
    again = compose_document(document, lambda identity: held[str(identity)], lambda _: D405)
    assert again.id == cell.id and again.urdf_bytes == cell.urdf_bytes
    assert facing(again) is Direction.POS_X
    # The body's own document carries no recipe: read back alone it is a body with no facing.
    alone = Embodiment.from_json(cell.to_json())
    assert alone == cell and alone.composition is None
    with pytest.raises(EmbodimentSchemaError, match="exactly these fields"):
        compose_document({**document, "extra": 1}, lambda identity: held[str(identity)])
    with pytest.raises(CompositionError, match="no module 'realsense-d405' was supplied"):
        compose_document(document, lambda identity: held[str(identity)])


def test_a_facing_is_what_the_members_agree_on_or_what_the_composer_says() -> None:
    arm = embodiments["so101"]
    turned = PlacedEmbodiment(arm, xyz=(0.6, 0.0, 0.0), rpy=(0.0, 0.0, math.pi))
    facing_each_other = {"a": PlacedEmbodiment(arm), "b": turned}
    undecided = compose_embodiments("facing", facing_each_other, label="Facing")
    assert facing(undecided) is None
    with pytest.raises(FrameDeclarationError, match="declares no front"):
        root_axes(undecided)
    decided = compose_embodiments(
        "facing", facing_each_other, label="Facing", front=Direction.POS_Y
    )
    assert decided.id == undecided.id and facing(decided) is Direction.POS_Y
    tools = [hand.tool.frame for hand in anatomy(decided).hands]
    assert set(sides(decided, tools).values()) == {Side.LEFT, Side.RIGHT}
    # Both turned a quarter the same way face the root's y.
    quarter = (0.0, 0.0, math.pi / 2)
    rotated = compose_embodiments(
        "rotated",
        {"a": PlacedEmbodiment(arm, rpy=quarter), "b": PlacedEmbodiment(arm, (0.5, 0, 0), quarter)},
        label="Rotated",
    )
    assert facing(rotated) is Direction.POS_Y
    for name in ("", "a/b", "a.b"):
        with pytest.raises(CompositionError, match="a member's name"):
            compose_embodiments("bad", {name: PlacedEmbodiment(arm)}, label="Bad")


def test_the_recipe_is_no_field_a_codec_of_the_body_would_read() -> None:
    """The Catalog builds request schemas from ``Embodiment``'s fields: each resolves at run
    time, and none of them is the recipe, which is no part of the body's document."""
    hints = typing.get_type_hints(Embodiment)
    public = {field.name for field in dataclasses.fields(Embodiment) if field.init}
    assert public <= set(hints) and "composition" not in public
    cell = _cell()
    assert "composition" not in cell.to_dict()
    # A changed body is another body: it does not keep the recipe that made the first.
    assert dataclasses.replace(cell, label="Other").composition is None


def _built_so101(serial: str) -> MemberInstance:
    """One SO-101 as built: its arm unit, one joint's measured zero and a measured gripper
    mount, exactly as it resolves alone."""
    arm = embodiments["so101"]
    slot = next(s for s in slots(arm) if s.kind is SlotKind.ACTUATOR)
    joint = JointUnitCalibration(UnitSerial(f"{serial}-m1"), 0.02, 1, None, MEASURED)
    kinematics = Kinematics.of(arm.urdf_bytes)
    rigid = next(
        j for j in kinematics.joints.values() if j.type.value == "fixed" and j.parent != j.child
    )
    mount = RigidCalibration(
        rigid.parent,
        rigid.child,
        from_xyz_rpy((0.002, 0.0, -0.001), (0.0, 0.01, 0.0)),
        RigidReference.DESCRIPTION,
        arm.urdf.sha256,
        (),
        MEASURED,
    )
    units = {slot: UnitSerial(f"{serial}-m1"), Slot(SlotKind.COMPONENT, "arm"): UnitSerial(serial)}
    measured = (joint, mount)
    return MemberInstance(RobotConfiguration.of(arm.id, units, measured), measured)


def test_a_members_units_and_measurements_follow_it_into_the_cell() -> None:
    cell = _cell()
    left = _built_so101("so101-0007")
    lens = CameraUnitCalibration(
        UnitSerial("d405-123"),
        _colour().optics.width,
        _colour().optics.height,
        (430.0, 0.0, 424.0, 0.0, 430.0, 240.0, 0.0, 0.0, 1.0),
        "plumb_bob",
        (0.0, 0.0, 0.0, 0.0, 0.0),
        MEASURED,
    )
    # Where the left arm really stands in the cell, measured: an edge of the cell itself.
    stands = RigidCalibration(
        "assembly",
        "left/base_link",
        from_xyz_rpy((0.004, 0.0, 0.0), (0.0, 0.0, 0.01)),
        RigidReference.DESCRIPTION,
        cell.urdf.sha256,
        (),
        MEASURED,
    )
    configuration, calibrations = compose_instances(
        cell,
        {"left": left},
        units={Slot(SlotKind.CAMERA, "top.color"): UnitSerial("d405-123")},
        calibrations=(lens, stands),
    )
    resolved = resolve(cell, configuration, calibrations)
    # Units fill the member's slots under its name, and the unmeasured arm is the design.
    assert configuration.placements(SlotKind.COMPONENT) == {"left.arm": "so101-0007"}
    slot = next(s for s in slots(embodiments["so101"]) if s.kind is SlotKind.ACTUATOR)
    measured = resolved.joint(Slot(SlotKind.ACTUATOR, f"left.{slot.name}"))
    assert (measured.unit, measured.zero_offset) == ("so101-0007-m1", 0.02)
    assert all(joint.measured is None for joint in resolved.joints if "right." in joint.slot.name)
    assert resolved.camera("top.color").calibration == lens
    assert resolved.camera("wrist.color").calibration is None
    drive = drive_document(cell, resolved)
    assert drive["embodiment"] == str(cell.id)
    # A unit's own calibration is the same document; a mount is carried onto the cell's
    # description and names the document it came from.
    joint, mount = left.calibrations
    assert joint in calibrations
    carried = next(
        c for c in calibrations if isinstance(c, RigidCalibration) and c.parent_frame != "assembly"
    )
    assert isinstance(mount, RigidCalibration)
    assert carried.parent_frame == f"left/{mount.parent_frame}"
    assert carried.description_sha256 == cell.urdf.sha256
    assert Evidence(EvidenceKind.SEALED_DOCUMENT, str(calibration_id(mount))) in (
        carried.measurement.evidence
    )
    # The built cell's kinematics are the design's with both measured edges in place.
    design, built = Kinematics.of(cell.urdf_bytes), resolved.kinematics(cell)
    assert built.pose("assembly", "left/base_link") == pytest.approx(
        compose(design.pose("assembly", "left/base_link"), stands.parent_from_child)
    )
    assert built.pose(carried.parent_frame, carried.child_frame) == pytest.approx(
        compose(design.pose(carried.parent_frame, carried.child_frame), mount.parent_from_child)
    )
    rest = dict.fromkeys(design.independent, 0.0)
    hand = anatomy(cell).hand("right")
    assert built.pose("assembly", hand.frame, rest) == pytest.approx(
        design.pose("assembly", hand.frame, rest)
    )
    moved = anatomy(cell).hand("left")
    assert built.pose("assembly", moved.frame, rest) != pytest.approx(
        design.pose("assembly", moved.frame, rest), abs=1e-6
    )


def test_what_a_member_sets_aside_the_cell_sets_aside() -> None:
    arm, cell = embodiments["so101"], _cell()
    left = _built_so101("so101-0007")
    _, mount = left.calibrations
    assert isinstance(mount, RigidCalibration)
    # Made against an earlier description: on the cell's it would be another transform.
    stale = dataclasses.replace(mount, description_sha256=Sha256Digest("0" * 64))
    joint = arm.joint_names[0]
    fit = DynamicsCalibration(
        Sha256Digest("0" * 64),
        0.02,
        (),
        (JointFriction(joint, BamFriction(0.4, 0.0).model),),
        (),
        MEASURED,
    )
    selected = (stale, fit)
    member = MemberInstance(
        RobotConfiguration.of(arm.id, {}, selected),
        (*selected, mount),  # the record does not use the last
    )
    configuration, calibrations = compose_instances(cell, {"left": member})
    resolved = resolve(cell, configuration, calibrations)
    assert len(calibrations) == 2 and len(resolved.set_aside) == 2
    assert resolved.frames == () and resolved.dynamics == ()


def test_instances_that_are_not_the_members_are_refused() -> None:
    cell = _cell()
    left = _built_so101("so101-0007")
    with pytest.raises(InstanceError, match="different embodiment"):
        compose_instances(cell, {"right": left})
    with pytest.raises(CompositionError, match="not a member"):
        compose_instances(cell, {"middle": left})
    with pytest.raises(InstanceError, match="is a module"):
        compose_instances(cell, {"top": left})
    with pytest.raises(InstanceError, match="only a composed body"):
        compose_instances(embodiments["so101"], {})
    twice = {Slot(SlotKind.COMPONENT, "left.arm"): UnitSerial("another")}
    with pytest.raises(InstanceError, match="filled twice"):
        compose_instances(cell, {"left": left}, units=twice)


def _joints(document: dict[str, JsonValue], key: str = "joints") -> list[JsonValue]:
    entries = document[key]
    assert isinstance(entries, list)
    return entries


ROBOTS = sorted(name for name, body in embodiments.items() if body.kind.value == "robot")


@pytest.mark.parametrize("seed", range(6))
def test_any_combination_of_robots_and_cameras_is_a_working_body(seed: int) -> None:
    """Seeded: a few registered robots side by side at arbitrary spacing, a camera over them
    and one on a link of the first. Whatever the draw, the result resolves, has an anatomy
    whose hands and views are the members', and states its drive and media."""
    draw = random.Random(seed)
    chosen = [draw.choice(ROBOTS) for _ in range(draw.randint(1, 3))]
    members: dict[str, PlacedEmbodiment] = {}
    for index, name in enumerate(chosen):
        members[f"r{index}"] = PlacedEmbodiment(
            embodiments[name], xyz=(draw.uniform(-0.2, 0.2), 1.2 * index, 0.0)
        )
    first = embodiments[chosen[0]]
    link = draw.choice(sorted(Kinematics.of(first.urdf_bytes).links))
    members["over"] = PlacedEmbodiment(D405, xyz=(0.0, 0.0, 1.5), rpy=(0.0, math.pi / 2, 0.0))
    members["on"] = PlacedEmbodiment(D405, xyz=(0.0, 0.0, 0.04), parent=f"r0/{link}")
    cell = compose_embodiments(f"cell-{seed}", members, label="Drawn cell")
    assert cell.state.width == sum(embodiments[name].state.width for name in chosen)
    found = anatomy(cell)
    assert len(found.hands) == sum(len(anatomy(embodiments[name]).hands) for name in chosen)
    views = [view for hand in found.hands for view in hand.views]
    views += [view for gaze in found.gazes for view in gaze.views]
    assert sorted(views) == sorted(camera.name for camera in cell.cameras)
    resolved = resolve(cell, nominal_instance(cell), ())
    driven = drive_document(cell, resolved)["joints"]
    assert isinstance(driven, list)
    assert len(driven) == sum(
        len(_joints(drive_document(body, resolve(body, nominal_instance(body), ()))))
        for body in (embodiments[name] for name in chosen)
    )
    assert len(_joints(media_document(cell, resolved), "tracks")) == len(cell.cameras)
    assert resolved.kinematics(cell).pose("assembly", "over/color_optical_frame") == (
        Kinematics.of(cell.urdf_bytes).pose("assembly", "over/color_optical_frame")
    )
    recipe = cell.composition
    assert recipe is not None and recipe.owner(f"r0/{link}") == ("r0", link)
