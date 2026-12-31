"""The laws the body interface is held to, each checked on every registered body.

``docs/ABSTRACTION-LAWS.md`` states and proves them; the names here are the names there.
"""

import dataclasses
import math
import random

import pytest

from sx_embodiments import (
    Embodiment,
    PlacedEmbodiment,
    compose_embodiments,
    development_embodiments,
    embodiments,
)
from sx_embodiments.anatomy import anatomy
from sx_embodiments.kinematics import Kinematics, KinematicsError, compose, from_xyz_rpy
from sx_embodiments.known import facing
from sx_embodiments.parts import MobileBaseSpec
from sx_embodiments.tool_frames import Jaws
from sx_embodiments.urr import FOOTPRINT, Part, Role, Roles, Source, roles

BODIES = {**embodiments, **development_embodiments}
NAMES = sorted(BODIES)
MEMBER = "m"
#: How far a derived elbow or wrist may stand from the declared one, metres.
NEAR_M = 0.08


def _positions(body: Embodiment, seed: int) -> dict[str, float]:
    """One joint state inside every joint's limits, drawn by ``seed``."""
    draw = random.Random(seed)
    tree = Kinematics.of(body.urdf_bytes)
    out: dict[str, float] = {}
    for joint in tree.independent:
        limit = tree.joints[joint].limit
        low = -1.0 if limit is None or limit.lower is None else limit.lower
        high = 1.0 if limit is None or limit.upper is None else limit.upper
        out[joint] = draw.uniform(low, high)
    return out


def _pose(role: Role, tree: Kinematics, positions: dict[str, float]) -> tuple[float, ...] | None:
    try:
        return role.pose(tree, positions)
    except KinematicsError:
        return None  # a role a person carries: no joint position places it


def _alone(body: Embodiment, **placed: object) -> Embodiment:
    """``body`` as the one member of a composition, which renames every link and joint."""
    front = facing(body)
    return compose_embodiments(
        "renamed",
        {MEMBER: PlacedEmbodiment(body, **placed)},  # type: ignore[arg-type]  # xyz / rpy
        label="Renamed",
        kind=body.kind,
        front=front,
    )


def _twin(found: Roles, role: Role) -> Role:
    """``role`` on the renamed body: under its own name where the body's sides name it, else
    under the member's (a component ``m.gripper``, a declared site ``m/chest``)."""
    for name in (role.name, f"{MEMBER}.{role.name}", f"{MEMBER}/{role.name}"):
        if name in found.poses:
            return found.poses[name]
    raise AssertionError(f"{role.name} has no twin among {found.names}")


@pytest.mark.parametrize("name", NAMES)
def test_totality_every_body_answers(name: str) -> None:
    """L1. The interface is total: every body has an anatomy and roles, every hand is a role,
    and a body's gaze is its look."""
    body = BODIES[name]
    found, filled = anatomy(body), roles(body)
    assert {hand.name for hand in found.hands} == {role.name for role in filled.of(Part.HAND)}
    assert ("look" in filled.names) is (found.gaze is not None)
    tree = Kinematics.of(body.urdf_bytes)
    assert all(role.link in tree.links for role in filled.poses.values())
    # Every joint the body has belongs to exactly one group: nothing is left unaddressed.
    grouped = [joint for joints in found.groups.values() for joint in joints]
    assert sorted(grouped) == sorted(body.joint_names)


@pytest.mark.parametrize("name", NAMES)
def test_naming_invariance_a_renamed_body_answers_the_same(name: str) -> None:
    """L2. No answer depends on what a link or joint is called: composing a body as the only
    member renames all of them, and every role stays the same role on the renamed link, at
    the same pose."""
    body = BODIES[name]
    renamed = _alone(body)
    before, after = roles(body), roles(renamed)
    tree, renamed_tree = Kinematics.of(body.urdf_bytes), Kinematics.of(renamed.urdf_bytes)
    positions = _positions(body, 0)
    moved = {
        joint: positions[source]
        for source, joint in zip(body.joint_names, renamed.joint_names, strict=True)
        if source in positions
    }
    moved = {**dict.fromkeys(renamed_tree.independent, 0.0), **moved}
    for role in before.poses.values():
        if role.part is Part.FOOTPRINT:
            continue  # the member stands on the composition's root, which is the footprint
        twin = _twin(after, role)
        assert (twin.part, twin.source) == (role.part, role.source)
        assert twin.link == f"{MEMBER}/{role.link}"
        was, now = _pose(role, tree, positions), _pose(twin, renamed_tree, moved)
        assert (was is None) is (now is None)
        if was is not None:
            assert now == pytest.approx(was, abs=1e-9)


@pytest.mark.parametrize("name", NAMES)
def test_equivariance_placing_a_body_places_every_answer(name: str) -> None:
    """L3. Standing a body somewhere else moves every role by exactly that placement and
    changes nothing else."""
    body = BODIES[name]
    xyz, rpy = (0.4, -0.2, 0.1), (0.0, 0.0, 0.0)
    there = from_xyz_rpy(xyz, rpy)
    home, away = _alone(body), _alone(body, xyz=xyz, rpy=rpy)
    home_tree, away_tree = Kinematics.of(home.urdf_bytes), Kinematics.of(away.urdf_bytes)
    positions = _positions(home, 1)
    for role in roles(home).poses.values():
        if role.part is Part.FOOTPRINT:
            continue
        twin = _twin(roles(away), role)
        was, now = _pose(role, home_tree, positions), _pose(twin, away_tree, positions)
        if was is not None:
            assert now == pytest.approx(compose(there, was), abs=1e-9)


@pytest.mark.parametrize("seed", range(10))
def test_composition_is_the_union_of_its_members(seed: int) -> None:
    """L4. A cell's anatomy is its members' anatomies side by side: hands, joint groups and
    role links are the members' own, renamed by the member they came from."""
    draw = random.Random(seed)
    robots = sorted(name for name, body in embodiments.items() if body.kind.value == "robot")
    chosen = [draw.choice(robots) for _ in range(draw.randint(2, 3))]
    members = {
        f"r{index}": PlacedEmbodiment(embodiments[name], xyz=(0.0, 1.5 * index, 0.0))
        for index, name in enumerate(chosen)
    }
    cell = compose_embodiments(f"cell-{seed}", members, label="Cell")
    whole = roles(cell)
    parts: set[tuple[str, str]] = set()
    for member, placed in members.items():
        assert isinstance(placed.embodiment, Embodiment)
        for role in roles(placed.embodiment).poses.values():
            if role.part is not Part.FOOTPRINT:
                parts.add((role.part.value, f"{member}/{role.link}"))
    got = {
        (role.part.value, role.link)
        for role in whole.poses.values()
        if role.part is not Part.FOOTPRINT
    }
    assert got == parts
    # Where the cell stands follows from where its members stand: on a member's driving
    # base, else on its own root when every member is fixed, else nowhere it can state.
    stood = [
        (member, roles(placed.embodiment).of(Part.FOOTPRINT), placed.embodiment)
        for member, placed in members.items()
        if isinstance(placed.embodiment, Embodiment)
    ]
    drives = [
        f"{member}/{found[0].link}"
        for member, found, body in stood
        if found and any(isinstance(part.part, MobileBaseSpec) for part in body.components)
    ]
    if drives:
        assert whole.role(FOOTPRINT).link == drives[0]
    elif all(found for _, found, _ in stood):
        assert whole.role(FOOTPRINT).link == "assembly"
    else:
        assert not whole.of(Part.FOOTPRINT)
    assert sum(len(joints) for joints in anatomy(cell).groups.values()) == sum(
        len(embodiments[name].joint_names) for name in chosen
    )


@pytest.mark.parametrize("name", NAMES)
def test_a_declared_elbow_and_wrist_are_where_the_structure_puts_them(name: str) -> None:
    """L5. A declaration and the derivation agree: with its sites taken away, a body's
    derived elbow and wrist stand within :data:`NEAR_M` of the ones its author declared, at
    its work-ready pose. So a body that declares nothing is read the way its author would
    have declared it."""
    body = BODIES[name]
    declared = [
        role
        for role in roles(body).poses.values()
        if role.source is Source.DECLARED and role.part in (Part.ELBOW, Part.WRIST)
    ]
    if not declared:
        pytest.skip("the body declares no elbow or wrist")
    tree = Kinematics.of(body.urdf_bytes)
    ready = anatomy(body).ready
    positions = {joint: ready.get(joint, 0.0) for joint in tree.independent}
    bare = roles(dataclasses.replace(body, sites=()))
    for role in declared:
        derived = bare.role(role.name)
        assert derived.source is Source.DERIVED
        said, found = role.pose(tree, positions), derived.pose(tree, positions)
        apart = math.dist(said[3::4][:3], found[3::4][:3])
        assert apart < NEAR_M, (role.name, derived.link, role.link, apart)


@pytest.mark.parametrize("name", NAMES)
def test_sufficiency_every_joint_that_moves_a_role_is_named_by_the_interface(name: str) -> None:
    """L6. The interface is enough to drive the body: the joints that place each hand are the
    hand's own ``joints``, and moving any joint outside them leaves the hand where it was."""
    body = BODIES[name]
    tree = Kinematics.of(body.urdf_bytes)
    positions = _positions(body, 2)
    for hand in anatomy(body).hands:
        if hand.held:
            continue
        here = tree.pose(tree.root, hand.frame, positions)
        for joint in tree.independent:
            turned = {**positions, joint: positions[joint] + 0.05}
            limit = tree.joints[joint].limit
            if limit is not None and limit.upper is not None and turned[joint] > limit.upper:
                turned[joint] = positions[joint] - 0.05
            moved = tree.pose(tree.root, hand.frame, turned)
            shift = math.dist(here[3::4][:3], moved[3::4][:3]) + sum(
                abs(a - b) for a, b in zip(here, moved, strict=True)
            )
            if joint not in hand.joints:
                assert shift < 1e-12, (hand.name, joint)


def _inverse(pose: tuple[float, ...]) -> tuple[float, ...]:
    """The inverse of a rigid transform, row-major."""
    rows = [pose[0:4], pose[4:8], pose[8:12]]
    back = [[rows[column][row] for column in range(3)] for row in range(3)]
    shift = [-sum(back[row][k] * rows[k][3] for k in range(3)) for row in range(3)]
    return (*back[0], shift[0], *back[1], shift[1], *back[2], shift[2], 0.0, 0.0, 0.0, 1.0)


@pytest.mark.parametrize("name", NAMES)
def test_a_jawed_hand_states_where_it_grasps(name: str) -> None:
    """L10. A hand whose tool has jaws states a grasp frame in its own frame: a rigid frame at
    the tool's grasp point, ``x`` its approach and ``y`` its closing line. It does not move
    with the hand's joints, and it survives a renaming. Two hands meet by it."""
    body = BODIES[name]
    tree = Kinematics.of(body.urdf_bytes)
    renamed = {hand.tool.component: hand for hand in anatomy(_alone(body)).hands}
    for hand in anatomy(body).hands:
        if not isinstance(hand.tool.grip, Jaws):
            assert hand.grasp is None, hand.name
            continue
        if hand.grasp is None:
            # A joint between the hand's frame and its tool frame: no fixed grasp frame.
            with pytest.raises(KinematicsError):
                tree.pose(hand.frame, hand.tool.frame)
            continue
        grasp = hand.grasp
        axes = [grasp[column:12:4] for column in range(3)]
        for a in range(3):
            for b in range(3):
                dot = sum(p * q for p, q in zip(axes[a], axes[b], strict=True))
                assert dot == pytest.approx(1.0 if a == b else 0.0, abs=1e-6), (hand.name, a, b)
        x, y, z = axes
        cross = (x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0])
        assert cross == pytest.approx(z, abs=1e-6)  # right-handed
        twin = renamed[f"{MEMBER}.{hand.tool.component}"]
        assert twin.grasp == pytest.approx(grasp, abs=1e-9)
        # Another hand set by the law's rule has this hand's grasp frame.
        pose = from_xyz_rpy((0.3, -0.1, 0.4), (0.2, -0.5, 1.1))
        other = from_xyz_rpy((0.01, 0.02, 0.09), (1.0, 0.3, -0.7))
        asked = compose(compose(pose, grasp), _inverse(other))
        assert compose(asked, other) == pytest.approx(compose(pose, grasp), abs=1e-9)
