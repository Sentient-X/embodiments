"""This body, with that tool on that hand: every registered arm takes another tool on its flange."""

import copy
import math
import pickle
import xml.etree.ElementTree as ET
from dataclasses import replace
from typing import Final

import pytest

from sx_embodiments import (
    adapter_plate,
    development_embodiments,
    embodiments,
    hand_tools,
    recorded_streams_of,
    refit,
)
from sx_embodiments.anatomy import Hand, anatomy
from sx_embodiments.assembly import AtLink, Pose, Subtree
from sx_embodiments.assets import PackagedAsset
from sx_embodiments.compose import (
    Component,
    ComponentRole,
    MountedOn,
    RootMount,
    body_component,
)
from sx_embodiments.composition import PlacedEmbodiment, compose_embodiments
from sx_embodiments.embodiment import Embodiment
from sx_embodiments.errors import CompositionError, InterfaceMismatchError, SocketError
from sx_embodiments.frames import tools
from sx_embodiments.identity import PartId
from sx_embodiments.kinematics import JointType, Kinematics, Transform, compose
from sx_embodiments.known import definitions, facing
from sx_embodiments.known._authoring import bounded_layout
from sx_embodiments.known.b601 import B601_GRIPPER_MODULE
from sx_embodiments.known.panda import PANDA_HAND_MODULE
from sx_embodiments.known.so101 import SO101_URDF
from sx_embodiments.known.yubi import YUBI_JAW, YUBI_LEFT_HAND, YUBI_RIGHT_HAND
from sx_embodiments.known.yubi_parallel import (
    YUBI_PARALLEL_LEFT_HAND,
    YUBI_PARALLEL_RIGHT_HAND,
    YUBI_PARALLEL_V2_LEFT_HAND,
    YUBI_PARALLEL_V2_RIGHT_HAND,
)
from sx_embodiments.layout import CoordinateUnit
from sx_embodiments.mechanical import Box, InterfaceId, Module, ModuleId, Slot, rigid_module
from sx_embodiments.parts import CameraSpec, ChainSpec, DeviceSpec, GripperSpec, Limb

BODIES: Final = {**dict(embodiments), **dict(development_embodiments)}
#: Definitions with no tool on an arm: a person carries their hands, or they have none.
NO_ARM: Final = {
    "quest-ego": "a headset has no hand",
    "das-umi-v4": "a person carries both hands",
    "piper-umi": "a person carries both hands",
    "yubi": "a person carries both hands",
    "yubi-parallel": "a person carries both hands",
    "yubi-parallel-v2": "a person carries both hands",
    "insta360-umi": "no description is captured, so no body is built",
}
ARMS: Final = tuple(sorted(set(BODIES) - set(NO_ARM)))
#: The ids (description bytes, components, mounts, state order, sites) of the bodies whose
#: vendor draws the tool as part of the arm. Only a real revision of the body moves one.
UNMATED: Final = {
    "so101": "1b34a6078aa4626682feff6fe90387fb843d72e02406932ca7478362a82e5def",
    "stararm102-ld": "2052178a5357370b02b15ed115620b9571881dfc2a7d7912841571395510cd1c",
    "yor": "cbca4b2aadad07ca547d63b6a6d53391fdb2f0478015cd7b663bbd62d6a2c17b",
    "unitree-g1": "087e6a6bab92c03d8c3f99a5ae59c674522c81e83ce456517acc62a52341db1f",
    "sentient-rwh": "df289dafc2bd896d73e13ea5a6855e49f2414a4374ac3c56c44503f58869fdf2",
    "sentient-bimanual-arm-d405": (
        "4d2ccf4b6aed8332ec1a715dfdea1379523995faa87eb71e785ddb932fb0e406"
    ),
}


def _yubi(hand: Hand) -> Module:
    return YUBI_RIGHT_HAND if "right" in (hand.arm or "") else YUBI_LEFT_HAND


def _with_yubi(body: Embodiment) -> Embodiment:
    return refit(
        body,
        {hand.name: _yubi(hand) for hand in anatomy(body).hands},
        name=f"{body.name}-yubi",
        label=f"{body.label} with YUBI hands",
        adapter=adapter_plate,
    )


def _axis(pose: Transform, column: int) -> tuple[float, float, float]:
    return (pose[column], pose[4 + column], pose[8 + column])


def _dot(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    return sum(x * y for x, y in zip(a, b, strict=True))


def _grasp_in(body: Embodiment, hand: Hand, link: str) -> Transform:
    """The hand's grasp frame in ``link``, a link that no joint separates from it."""
    assert hand.grasp is not None
    return compose(Kinematics.of(body.urdf_bytes).pose(link, hand.frame), hand.grasp)


def test_every_definition_is_refitted_here_or_says_why_not() -> None:
    assert {str(d.name) for d in definitions()} == set(ARMS) | set(NO_ARM)
    for name in set(NO_ARM) & set(BODIES):
        assert all(hand.held for hand in anatomy(BODIES[name]).hands), name


@pytest.mark.parametrize("name", ARMS)
def test_every_arm_takes_the_yubi_hand(name: str) -> None:
    body = BODIES[name]
    before = anatomy(body)
    assert before.hands and not any(hand.held for hand in before.hands)
    refitted = _with_yubi(body)
    after = {hand.arm: hand for hand in anatomy(refitted).hands}
    assert set(after) == {hand.arm for hand in before.hands}
    assert facing(refitted) == facing(body)

    links = {link.attrib["name"] for link in ET.fromstring(refitted.urdf_bytes).findall("link")}
    kinematics = Kinematics.of(body.urdf_bytes)
    handheld = {hand.name: hand for hand in anatomy(BODIES["yubi"]).hands}
    for old in before.hands:
        assert old.arm is not None
        new = after[old.arm]
        assert new.travel_m == YUBI_JAW.travel_m and new.grasp is not None
        # The arm is the arm it was, and it alone moves the tool.
        assert new.joints == old.joints
        assert before.groups[old.arm] == anatomy(refitted).groups[old.arm]
        # The grasp frame is the handheld's own: the same pose of the same finger pads.
        side = "right" if _yubi(old) is YUBI_RIGHT_HAND else "left"
        held = _grasp_in(BODIES["yubi"], handheld[side], f"{side}_hand_root")
        seated = _grasp_in(refitted, new, f"{old.arm}_tool_{side}_hand_root_mount")
        assert seated == pytest.approx(held, abs=1e-9)
        if old.gripper is None:
            continue
        # The vendor's jaw is gone, with every link its joints moved.
        assert old.tool.component not in {c.instance for c in refitted.components}
        moved = {kinematics.joints[joint].child for joint in old.drive}
        assert not moved & links, name
        if old.grasp is None:
            continue
        # And the new one reaches out of the arm the same way, closing along the same line.
        last = kinematics.joints[old.joints[-1]].child
        was, now = _grasp_in(body, old, last), _grasp_in(refitted, new, last)
        assert _dot(_axis(was, 0), _axis(now, 0)) > 0.98, name
        assert abs(_dot(_axis(was, 1), _axis(now, 1))) > 0.98, name


@pytest.mark.parametrize("name", ARMS)
def test_every_other_part_stays(name: str) -> None:
    """A refit changes the tool only: the other components keep their place in the state order,
    their mounts and their parts, and the links that remain stay where they were."""
    body = BODIES[name]
    refitted = _with_yubi(body)
    # A gripper, or one named but not yet described.
    jaws = {
        c.instance
        for c in body.components
        if c.role is ComponentRole.BODY and isinstance(c.part, GripperSpec | DeviceSpec)
    }

    def rest(components: tuple[Component, ...], gone: set[str]) -> list[Component]:
        return [c for c in components if c.instance not in gone]

    new = {hand.tool.component for hand in anatomy(refitted).hands}
    # A camera carried by the removed tool goes with it. Arm-mounted cameras stay.
    carried = {
        c.instance
        for c in body.components
        if isinstance(c.part, CameraSpec)
        and isinstance(c.mount, MountedOn)
        and c.mount.parent in jaws
    }
    assert not carried.intersection(c.instance for c in refitted.components)
    retained = tuple(rest(body.components, carried))
    assert rest(refitted.components, new) == rest(retained, jaws)
    if jaws and len(jaws) == len(new):
        order = [c.instance in jaws for c in retained]
        assert [c.instance in new for c in refitted.components] == order
    old, now = Kinematics.of(body.urdf_bytes), Kinematics.of(refitted.urdf_bytes)
    # A free joint is a placement, not a position: two bodies are compared below it.
    for hand in anatomy(body).hands:
        assert hand.arm is not None
        base = {c.instance: c.mount.frame for c in body.components}[hand.arm]
        for joint in anatomy(body).groups[hand.arm]:
            link = old.joints[joint].child
            rest_joints = dict.fromkeys(old.independent, 0.1)
            rest_now = dict.fromkeys(now.independent, 0.1)
            assert now.pose(base, link, rest_now) == pytest.approx(
                old.pose(base, link, rest_joints), abs=1e-9
            )


@pytest.mark.parametrize("name", ARMS)
def test_another_interface_needs_its_adapter(name: str) -> None:
    body = BODIES[name]
    hand = anatomy(body).hands[0]
    with pytest.raises(InterfaceMismatchError) as refused:
        refit(body, {hand.name: _yubi(hand)}, name="x", label="X")
    assert refused.value.plug == "yubi-palm"
    assert refused.value.interface != "yubi-palm"
    assert "yubi-palm" in str(refused.value) and refused.value.interface in str(refused.value)


@pytest.mark.parametrize("name", ARMS)
def test_an_unmated_body_is_its_makers(name: str) -> None:
    """A fitted flange is a statement about the vendor's file, never a change to it."""
    body = BODIES[name]
    assert body.definition is not None
    build = body.definition.build
    if build.root is None:
        assert body.urdf_bytes == build.urdf()
        source = build.placed[0].module.description
        assert isinstance(source, PackagedAsset) and body.urdf.sha256 == source.sha256
    if name in UNMATED:
        assert str(body.id) == UNMATED[name]


def test_a_part_with_the_flanges_own_plug_needs_no_adapter() -> None:
    body = refit(
        embodiments["ur5e"],
        {anatomy(embodiments["ur5e"]).hands[0].name: PANDA_HAND_MODULE},
        name="ur5e-hand",
        label="UR5e with a Franka Hand",
        adapter=adapter_plate,
    )
    assert [c.instance for c in body.components] == ["arm", "arm_tool_gripper"]
    links = ET.fromstring(body.urdf_bytes).findall("link")
    assert not any("adapter" in link.attrib["name"] for link in links)


def test_one_hand_is_refitted_and_the_other_kept() -> None:
    body = embodiments["aloha"]
    refitted = refit(
        body,
        {"left": YUBI_LEFT_HAND},
        name="aloha-left-yubi",
        label="ALOHA with a left YUBI hand",
        adapter=adapter_plate,
    )
    hands = anatomy(refitted)
    assert hands.hand("left").travel_m == YUBI_JAW.travel_m
    assert hands.hand("right").tool.component == anatomy(body).hand("right").tool.component


def test_a_refitted_body_is_refitted_again() -> None:
    """The second tool goes on the arm's flange, not on the first one's plate."""
    once = _with_yubi(embodiments["piper"])
    (hand,) = anatomy(once).hands
    twice = refit(
        once,
        {hand.name: B601_GRIPPER_MODULE},
        name="piper-b601",
        label="Piper with a B601 gripper",
        adapter=adapter_plate,
    )
    assert [c.instance for c in twice.components] == ["arm", "arm_tool_gripper"]
    links = {link.attrib["name"] for link in ET.fromstring(twice.urdf_bytes).findall("link")}
    assert not any("hand_root" in link for link in links)
    assert sum("arm_adapter" in link for link in links) == 1


@pytest.mark.parametrize(
    ("rig", "left", "right"),
    [
        ("yubi", YUBI_LEFT_HAND, YUBI_RIGHT_HAND),
        ("yubi-parallel", YUBI_PARALLEL_LEFT_HAND, YUBI_PARALLEL_RIGHT_HAND),
        ("yubi-parallel-v2", YUBI_PARALLEL_V2_LEFT_HAND, YUBI_PARALLEL_V2_RIGHT_HAND),
    ],
)
def test_a_rigs_own_hands_go_on_an_arm(rig: str, left: Module, right: Module) -> None:
    """The refitted hand grasps in the rig hand's own grasp frame: the same pose of the same jaw."""
    tools = hand_tools(BODIES[rig])
    assert dict(tools) == {"left": left, "right": right}
    body = refit(
        embodiments["rby1"],
        tools,
        name="rby1-yubi",
        label="RB-Y1 with YUBI hands",
        adapter=adapter_plate,
    )
    for hand in anatomy(body).hands:
        assert hand.travel_m == YUBI_JAW.travel_m and not hand.held
        root = f"{hand.name}_hand_root"
        held = _grasp_in(BODIES[rig], anatomy(BODIES[rig]).hand(hand.name), root)
        assert _grasp_in(body, hand, f"{hand.arm}_tool_{root}_mount") == pytest.approx(
            held, abs=1e-9
        )
    names = {link.attrib["name"] for link in ET.fromstring(body.urdf_bytes).findall("link")}
    assert not any("controller" in name for name in names)  # nobody holds it
    assert any(name.endswith("hand_cam_optical") for name in names)


@pytest.mark.parametrize("name", sorted(BODIES))
def test_only_a_body_that_declares_its_hands_has_them_as_tools(name: str) -> None:
    body = BODIES[name]
    declared = {"left", "right"} if name in {"yubi", "yubi-parallel", "yubi-parallel-v2"} else set()
    assert set(hand_tools(body)) == declared
    assert not hand_tools(Embodiment.from_json(body.to_json()))  # a document carries no modules
    if body.definition is not None:
        with pytest.raises(CompositionError, match="hand tools name each gripper"):
            replace(body.definition, hand_tools=(("no-such-jaw", YUBI_LEFT_HAND),))


def test_hinged_jaws_grasp_in_the_plane_they_swing_in() -> None:
    """Wherever the mount's origin is: a YUBI's hand root stands beside its jaws' plane, and the
    line from it to the grasp point leaves that plane by 30 degrees."""
    found: set[str] = set()
    for name, body in BODIES.items():
        kinematics = Kinematics.of(body.urdf_bytes)
        for hand in anatomy(body).hands:
            for joint in (kinematics.joints[drive] for drive in hand.drive):
                if hand.grasp is None or joint.type is not JointType.REVOLUTE:
                    continue
                at = kinematics.pose(hand.frame, joint.child, {joint.name: 0.0})
                x, y, z = (_dot(_axis(at, k), _axis(hand.grasp, 0)) for k in range(3))
                # Within 0.1 degree: a CAD export's two hinges are that near to parallel.
                assert abs(_dot((x, y, z), joint.axis)) < math.sin(math.radians(0.1)), name
                found.add(name)
    assert found == {
        "bimanual-b601-yubi",
        "so101",
        "bimanual-so101",
        "sentient-humanoid",
        "sentient-static-upper-body",
        "ffw-bg2",
        "stararm102-ld",
        "das-umi-v4",
        "yubi",
        "yubi-parallel",
        "yubi-parallel-v2",
    }


@pytest.mark.parametrize("name", ["yubi", "yubi-parallel", "yubi-parallel-v2"])
def test_a_recorded_hand_is_tracked_where_its_recording_says(name: str) -> None:
    """The pose a rig records is of a site on the body, the frame its hand is tracked by."""
    body = BODIES[name]
    poses = recorded_streams_of(name).poses
    assert {hand.name: hand.tracked for hand in anatomy(body).hands} == {
        pose.site.removesuffix("_hand"): pose.link for pose in poses
    }
    assert {pose.site: pose.link for pose in poses} == {s.name: s.link for s in body.sites}


def test_a_refitted_body_is_a_member_like_any_other() -> None:
    cell = compose_embodiments(
        "cell",
        {"arm": PlacedEmbodiment(_with_yubi(embodiments["piper"]))},
        label="A cell",
    )
    (hand,) = anatomy(cell).hands
    assert hand.arm == "arm.arm" and hand.travel_m == YUBI_JAW.travel_m
    with pytest.raises(CompositionError, match="refit the registry's body"):
        refit(cell, {hand.name: YUBI_LEFT_HAND}, name="x", label="X")


def _hinge(plug: InterfaceId, takes: InterfaceId) -> Module:
    """A part between flange and tool that turns: one joint across the flange's axis."""
    plate = adapter_plate(plug, takes)
    (top,) = plate.sockets
    assert isinstance(plate.description, bytes)
    robot = ET.fromstring(plate.description)
    ET.SubElement(robot, "link", {"name": "turned"})
    joint = ET.SubElement(robot, "joint", {"name": "hinge", "type": "revolute"})
    ET.SubElement(joint, "parent", {"link": "mount"})
    ET.SubElement(joint, "child", {"link": "turned"})
    ET.SubElement(joint, "origin", top.pose.origin())
    ET.SubElement(joint, "axis", {"xyz": "1 0 0"})
    ET.SubElement(joint, "limit", {"lower": "-1.5", "upper": "1.5", "effort": "3", "velocity": "4"})
    part = ChainSpec(
        part_id=PartId("hinge"),
        layout=bounded_layout(
            names=("hinge",), units=(CoordinateUnit.RADIAN,), lower=(-1.5,), upper=(1.5,)
        ),
        home=(0.0,),
    )
    return replace(
        plate,
        module_id=ModuleId(f"hinge-{plug}-to-{takes}"),
        description=ET.tostring(robot),
        sockets=(replace(top, link="turned", pose=Pose(), carrier="hinge"),),
        components=(
            body_component("hinge", part, RootMount("mount"), limb=Limb.ARM),
            Slot(top.name),
        ),
    )


@pytest.mark.parametrize("name", ["so101", "sentient-humanoid-upper-body", "piper"])
def test_an_arm_that_gains_a_joint_has_the_same_hands(name: str) -> None:
    """A joint added at the flange is more arm: the arm behind it is not a second, empty hand."""
    body = BODIES[name]
    plated = _with_yubi(body)
    tools = {hand.name: _yubi(hand) for hand in anatomy(body).hands}
    hinged = refit(body, tools, name=f"{name}-hinged", label="Hinged", adapter=_hinge)
    before, after = anatomy(plated).hands, anatomy(hinged).hands
    assert [hand.name for hand in after] == [hand.name for hand in before]
    for was, now in zip(before, after, strict=True):
        assert now.grasp is not None
        assert len(now.joints) == len(was.joints) + 1
        assert set(was.joints) < set(now.joints)


def test_an_arm_mounted_up_another_leaves_that_ones_flange_bare() -> None:
    """Only what sits on an arm's last link takes its flange: a second arm on the upper arm of
    the first does not."""
    pair = BODIES["aloha"]
    left = tuple(c for c in pair.components if c.instance != "left_gripper")
    bare = replace(pair, components=left)
    flanges = {component.instance: frame for component, frame in tools(bare)}
    assert set(flanges) == {"left_arm", "right_gripper"}

    def moved(frame: str) -> Embodiment:
        return replace(
            bare,
            components=tuple(
                replace(c, mount=MountedOn(parent="left_arm", frame=frame))
                if c.instance == "right_arm"
                else c
                for c in bare.components
            ),
        )

    up = {component.instance: frame for component, frame in tools(moved("left/upper_arm_link"))}
    assert up == flanges
    at_flange = tools(moved(flanges["left_arm"]))
    assert {component.instance for component, _ in at_flange} == {"right_gripper"}


def test_a_refit_that_names_no_flange_is_refused() -> None:
    piper, tools = embodiments["piper"], {"gripper": YUBI_LEFT_HAND}
    with pytest.raises(CompositionError, match="no hand 'nose'"):
        refit(piper, {"nose": YUBI_LEFT_HAND}, name="x", label="X")
    with pytest.raises(CompositionError, match="its own name"):
        refit(piper, tools, name="piper", label="X", adapter=adapter_plate)
    with pytest.raises(CompositionError, match="at least one hand"):
        refit(piper, {}, name="x", label="X")
    with pytest.raises(CompositionError, match="on no arm"):
        refit(BODIES["yubi"], {"left": YUBI_LEFT_HAND}, name="x", label="X")
    read = Embodiment.from_json(piper.to_json())
    with pytest.raises(CompositionError, match="carries no build"):
        refit(read, tools, name="x", label="X")
    pad = rigid_module("loose", "Loose", shape=Box((0.1, 0.1, 0.1)), mass_kg=0.1, plug=None)
    with pytest.raises(SocketError, match="no plug"):
        refit(piper, {"gripper": pad}, name="x", label="X", adapter=adapter_plate)


def test_a_plate_is_made_only_between_captured_faces() -> None:
    with pytest.raises(CompositionError, match="unc-1-4-20"):
        adapter_plate(InterfaceId("unc-1-4-20"), InterfaceId("yubi-palm"))
    with pytest.raises(CompositionError, match="tenant-flange"):
        adapter_plate(InterfaceId("yubi-palm"), InterfaceId("tenant-flange"))
    iso = InterfaceId("iso-9409-1-50-4-m6")
    plate = adapter_plate(iso, iso, thickness_m=0.02)
    (top,) = plate.sockets
    assert top.pose.xyz == pytest.approx((0.0, 0.0, 0.02))
    assert plate.components == (Slot(top.name),)


def test_a_body_still_travels_with_its_definition() -> None:
    body = embodiments["so101"]
    for copied in (copy.deepcopy(body), pickle.loads(pickle.dumps(body))):
        assert copied == body and copied.id == body.id


def test_a_part_is_cut_at_the_link_it_is() -> None:
    """The SO-101's housing is the link the wrist roll moves: cut there, the solids go with the
    part and the bare link stays on the arm to carry what is mated next."""
    at = AtLink("gripper_link")
    source = ET.fromstring(SO101_URDF.path().read_bytes())
    solids = {link.attrib["name"]: len(link) for link in source.findall("link")}
    arm = ET.fromstring(Subtree(SO101_URDF, without=(at,)).urdf())
    part_cut = Subtree(SO101_URDF, below=at)
    part = ET.fromstring(part_cut.urdf())
    assert part_cut.parent() == "gripper_link" and part_cut.pose() == Pose()
    kept = {link.attrib["name"]: len(link) for link in arm.findall("link")}
    cut = {link.attrib["name"]: len(link) for link in part.findall("link")}
    assert kept.pop("gripper_link") == 0
    assert cut.pop("gripper_link_mount") == solids.pop("gripper_link") > 0
    assert kept | cut == solids and not kept.keys() & cut.keys()
    with pytest.raises(CompositionError, match="no link 'nothing'"):
        Subtree(SO101_URDF, below=AtLink("nothing")).urdf()
