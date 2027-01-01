"""A body where a planner may move it: whose base drives what, and the placement that is."""

import math
from dataclasses import replace

import pytest

from sx_embodiments import (
    Embodiment,
    PlacedEmbodiment,
    Waypoint,
    compose_embodiments,
    development_embodiments,
    embodiments,
)
from sx_embodiments.compose import BaseMount, MountKind
from sx_embodiments.driving import Scene
from sx_embodiments.errors import CompositionError
from sx_embodiments.kinematics import Kinematics

EVERY = {**embodiments, **development_embodiments}
DRIVING = sorted(name for name, body in EVERY.items() if body.has_mobile_base)
PATH = (Waypoint(0.0, 0.0, 0.0, 0.0), Waypoint(1.0, 0.2, 0.0, 0.1))
#: A planner's answer that is nowhere special: turned, shifted, and its base not at zero.
STOOD = (0.7, (1.0, -2.0, 0.3))
AT_S = (0.0, 0.5, 1.0)
FLOOR = ((0.3, -0.2, 0.4), (0.5, 0.1, 0.9), (0.6, 0.4, 3.5))


def _cell(**extra: PlacedEmbodiment) -> Embodiment:
    """A robot that drives beside an arm that does not."""
    return compose_embodiments(
        "cell",
        {
            "robot": PlacedEmbodiment(EVERY["yor"], (0.0, 0.5, 0.0), (0.0, 0.0, 0.5)),
            "arm": PlacedEmbodiment(EVERY["ur5e"], (1.0, 0.0, 0.7)),
            **extra,
        },
        label="Cell",
    )


def _path(scene: Scene) -> list[dict[str, float]]:
    return [
        {
            joint: value
            for joints in scene.drives.values()
            for joint, value in zip(joints, at, strict=True)
        }
        for at in FLOOR
    ]


@pytest.mark.parametrize("name", DRIVING)
def test_the_base_moves_the_whole_body_over_the_floor(name: str) -> None:
    body = EVERY[name]
    own = Kinematics.of(body.urdf_bytes)
    scene = Scene.of(body, within_m=1.5)
    tree = Kinematics.of(scene.description)
    zero = dict.fromkeys(tree.independent, 0.0)
    still = tree.poses(tree.root, zero)
    for link, pose in own.poses(own.root, dict.fromkeys(own.independent, 0.0)).items():
        assert still[link] == pytest.approx(pose), link  # not driven, it stands as it did
    ((x, y, heading),) = scene.drives.values()
    at = tree.pose(tree.root, own.root, {**zero, x: 0.5, y: -0.25, heading: math.pi / 2})
    assert at == pytest.approx([0, -1, 0, 0.5, 1, 0, 0, -0.25, 0, 0, 1, 0, 0, 0, 0, 1])
    limit = tree.joints[x].limit
    assert limit is not None and (limit.lower, limit.upper) == (-1.5, 1.5)


def test_in_a_cell_a_base_moves_what_it_carries_and_nothing_else() -> None:
    plate = EVERY["so101"]
    cell = _cell(
        rider=PlacedEmbodiment(
            plate, (0.0, 0.0, 1.0), parent=f"robot/{Kinematics.of(EVERY['yor'].urdf_bytes).root}"
        )
    )
    scene = Scene.of(cell, within_m=1.0)
    tree, before = Kinematics.of(scene.description), Kinematics.of(cell.urdf_bytes)
    assert list(scene.drives) == ["robot"] and tree.root == before.root
    zero = dict.fromkeys(tree.independent, 0.0)
    still = tree.poses(tree.root, zero)
    for link, pose in before.poses(before.root, dict.fromkeys(before.independent, 0.0)).items():
        assert still[link] == pytest.approx(pose), link
    drive = dict(zip(scene.drives["robot"], (0.4, 0.2, 1.0), strict=True))
    for link, pose in tree.poses(tree.root, {**zero, **drive}).items():
        member = link.split("/")[0]
        went = pose != pytest.approx(still[link])
        # Where the robot starts from stays with the cell; the robot and its rider go.
        carried = member in ("robot", "rider") and not link.startswith("robot/scene")
        if link not in scene.drives["robot"]:
            assert went == carried, link


@pytest.mark.parametrize("name", [*DRIVING, "ur5e", "cell"])
def test_an_answer_and_its_placements_are_one_fact(name: str) -> None:
    """Where the placements put every link is where the planner's tree has it, and read back
    they are the same placements."""
    body = _cell() if name == "cell" else EVERY[name]
    scene = Scene.of(body, within_m=1.0)
    path = _path(scene)
    placed = scene.placed(STOOD, AT_S, path)
    assert set(placed) == ({"robot", "arm"} if name == "cell" else {name})
    planned = Kinematics.of(scene.description)
    yaw, shift = STOOD
    for index, _ in enumerate(AT_S):
        for key, one in placed.items():
            assert isinstance(one.embodiment, Embodiment)
            own = Kinematics.of(one.embodiment.urdf_bytes)
            root = f"{key}/{own.root}" if name == "cell" else own.root
            zero = dict.fromkeys(planned.independent, 0.0)
            in_root = planned.pose(planned.root, root, {**zero, **path[index]})
            # root_from_scene of where the placement says the body is at that time.
            x, y, z = one.xyz
            turned = one.rpy[2]
            if one.drives:
                way = one.drives[index]
                x += math.cos(turned) * way.x - math.sin(turned) * way.y
                y += math.sin(turned) * way.x + math.cos(turned) * way.y
                turned += way.heading
            at = (
                math.cos(yaw) * x - math.sin(yaw) * y + shift[0],
                math.sin(yaw) * x + math.cos(yaw) * y + shift[1],
                z + shift[2],
            )
            assert (in_root[3], in_root[7], in_root[11]) == pytest.approx(at)
            assert in_root[0] == pytest.approx(math.cos(yaw + turned))
            assert in_root[4] == pytest.approx(math.sin(yaw + turned))
    again = scene.placed(*scene.stood(placed))
    for key, one in placed.items():
        assert again[key].embodiment == one.embodiment
        assert again[key].xyz == pytest.approx(one.xyz) and again[key].rpy == pytest.approx(one.rpy)
        for here, there in zip(again[key].drives, one.drives, strict=True):
            assert (here.at_s, here.x, here.y, here.heading) == pytest.approx(
                (there.at_s, there.x, there.y, there.heading)
            )


def test_what_is_not_this_bodys_placement_is_refused() -> None:
    arm = Scene.of(EVERY["ur5e"], within_m=1.0)
    upright = PlacedEmbodiment(EVERY["ur5e"], (1.0, 0.0, 0.5))
    assert arm.stood({"ur5e": upright})[0][1] == pytest.approx((-1.0, 0.0, -0.5))
    for wrong in (
        {"franka": PlacedEmbodiment(EVERY["franka"])},
        {"ur5e": PlacedEmbodiment(EVERY["franka"])},
        {"ur5e": replace(upright, rpy=(0.3, 0.0, 0.0))},
    ):
        with pytest.raises(CompositionError):
            arm.stood(wrong)
    cell = Scene.of(_cell(), within_m=1.0)
    placed = dict(cell.placed(STOOD, AT_S, _path(cell)))
    x, y, z = placed["robot"].xyz
    placed["robot"] = replace(placed["robot"], xyz=(x, y, z + 0.2))
    with pytest.raises(CompositionError):  # a base does not climb
        cell.stood(placed)


def test_a_base_that_drives_is_on_the_floor() -> None:
    root = Kinematics.of(EVERY["ur5e"].urdf_bytes).root
    carried = compose_embodiments(
        "stack",
        {
            "arm": PlacedEmbodiment(EVERY["ur5e"]),
            "robot": PlacedEmbodiment(EVERY["yor"], (0.0, 0.0, 1.0), parent=f"arm/{root}"),
        },
        label="Stack",
    )
    with pytest.raises(CompositionError, match="mounted on a member"):
        Scene.of(carried, within_m=1.0)
    with pytest.raises(CompositionError, match="above zero"):
        Scene.of(EVERY["yor"], within_m=0.0)
    assert not Scene.of(EVERY["yor"], within_m=None).drives  # asked to stay, it stays


def test_the_mount_says_how_high_a_body_may_stand() -> None:
    clamped = EVERY["sentient-static-upper-body"]
    assert clamped.base_mount is not None and clamped.base_mount.kind is MountKind.CLAMP_EDGE
    foot = clamped.base_mount.frame
    table = Scene.of(clamped, within_m=None).heights((0.6, 0.8))
    tree = Kinematics.of(clamped.urdf_bytes)
    up = tree.pose(tree.root, foot, dict.fromkeys(tree.independent, 0.0))[11]
    assert table == pytest.approx((0.6 - up, 0.8 - up))
    assert "not stated" in str(Scene.of(clamped, within_m=None).heights(None))
    # A floor is one height, and a body that is carried over it keeps that height.
    wheels = replace(EVERY["yor"], base_mount=BaseMount(MountKind.MOBILE, "yor_origin", (0.2, 0.2)))
    floor = Scene.of(wheels, within_m=1.0)
    assert floor.heights((0.1, 0.1)) == pytest.approx((0.1, 0.1))
    with pytest.raises(CompositionError, match="one height"):
        floor.heights((0.0, 0.1))
    assert Scene.of(EVERY["ur5e"], within_m=None).heights((0.0, 0.0)) == "mount not declared"


def test_only_a_base_that_drives_has_a_path_and_it_starts_where_it_is_placed() -> None:
    assert DRIVING  # the registry holds some
    body = EVERY[DRIVING[0]]
    assert PlacedEmbodiment(body, rpy=(0.0, 0.0, 2.0), drives=PATH).drives == PATH
    with pytest.raises(CompositionError, match="only a body on a base that drives"):
        PlacedEmbodiment(embodiments["so101"], drives=PATH)
    with pytest.raises(CompositionError, match="starts where its body is placed"):
        PlacedEmbodiment(body, drives=(Waypoint(0.0, 5.0, 0.0, 0.0),))
    with pytest.raises(CompositionError, match="upright"):
        PlacedEmbodiment(body, rpy=(1.0, 0.0, 0.0), drives=PATH)
    with pytest.raises(CompositionError, match="in order of time"):
        PlacedEmbodiment(body, drives=(PATH[0], PATH[0]))
    with pytest.raises(CompositionError, match="finite"):
        Waypoint(0.0, math.nan, 0.0, 0.0)


def test_a_composed_body_holds_no_member_on_a_path() -> None:
    moving = PlacedEmbodiment(EVERY[DRIVING[0]], drives=PATH)
    with pytest.raises(CompositionError, match="placed apart"):
        compose_embodiments("cell", {"robot": moving}, label="Cell")
