"""Every tool of every body in the registry says how it grips, by one rule from its description.

No hand list: the bodies come from both registries and the tools from each body's own
components (every gripper, and every arm carrying none). A tool with jaws has a unit closing
line normal to its approach, signed by the one convention, and parallel jaws' line is the line
between their fingertips with the jaws open; a tool without says why.
"""

import math

import pytest

from sx_embodiments import Embodiment, development_embodiments, embodiments
from sx_embodiments.parts import GripperSpec, Limb

pytest.importorskip("numpy")
pytest.importorskip("scipy")

from sx_embodiments.kinematics import Kinematics
from sx_embodiments.tool_frames import (  # needs the render extra
    JawKind,
    Jaws,
    NoJaws,
    NoJawsReason,
    ToolFrame,
    _Geometry,  # pyright: ignore[reportPrivateUsage]
    _Jaw,  # pyright: ignore[reportPrivateUsage]
    _jaw,  # pyright: ignore[reportPrivateUsage]
    _resolved_joints,  # pyright: ignore[reportPrivateUsage]
    fingertip_line,
    tool_frames,
)

BODIES = {
    **dict.fromkeys(embodiments, embodiments),
    **dict.fromkeys(development_embodiments, development_embodiments),
}
#: How far, in degrees, parallel jaws' closing line may stand from their fingertip line.
FINGERTIP_DEGREES = 1.0


def _dot(a: tuple[float, ...], b: tuple[float, ...]) -> float:
    return sum(x * y for x, y in zip(a, b, strict=True))


def _read(body: Embodiment, tool: ToolFrame) -> _Jaw:
    component = next(c for c in body.components if c.instance == tool.component)
    assert isinstance(component.part, GripperSpec)
    jaw = _jaw(
        component,
        component.part,
        Kinematics.of(body.urdf_bytes),
        _resolved_joints(body),
        {c.instance: c.mount.frame for c in body.components},
        _Geometry(body),
    )
    assert not isinstance(jaw, NoJaws)
    return jaw


def _jaws_middle(body: Embodiment, tool: ToolFrame) -> tuple[float, ...]:
    """The middle of the closed jaws' own geometry, in the tool's frame."""
    jaw = _read(body, tool)
    ends = [
        (points.min(axis=0) + points.max(axis=0)) / 2
        for points in (jaw.vertices(side, jaw.closed) for side in jaw.sides)
    ]
    return tuple(float(sum(axis) / len(ends)) for axis in zip(*ends, strict=True))


@pytest.mark.parametrize("name", list(BODIES))
def test_every_tool_of_every_body_says_how_it_grips(name: str) -> None:
    body = BODIES[name][name]
    tools = tool_frames(body)
    grippers = [c.instance for c in body.components if isinstance(c.part, GripperSpec)]
    assert set(grippers) <= {tool.component for tool in tools}
    arms = [c.instance for c in body.components if c.limb is Limb.ARM]
    carried = {getattr(c.mount, "parent", None) for c in body.components if c.instance in grippers}
    assert {arm for arm in arms if arm not in carried} <= {tool.component for tool in tools}
    for tool in tools:
        match tool.grip:
            case Jaws(kind, closing, approach, point):
                assert math.isclose(math.sqrt(_dot(closing, closing)), 1.0, abs_tol=1e-9)
                assert math.isclose(math.sqrt(_dot(approach, approach)), 1.0, abs_tol=1e-9)
                assert abs(_dot(closing, approach)) < 1e-9, tool
                part = next(c.part for c in body.components if c.instance == tool.component)
                assert isinstance(part, GripperSpec)
                if part.grasp_centre_m is not None:
                    assert _dot(point, approach) > 0, "the grasp point lies ahead of the mount"
                else:
                    middle = _jaws_middle(body, tool)
                    ahead = tuple(p - m for p, m in zip(point, middle, strict=True))
                    assert _dot(ahead, approach) > 0, "the grasp point lies at the jaws' far end"
                if kind is JawKind.PARALLEL:
                    largest = max(closing, key=abs)
                    assert largest > 0, "parallel jaws' line has its largest component positive"
                    line = fingertip_line(body, tool)
                    assert line is not None
                    angle = math.degrees(math.acos(min(1.0, abs(_dot(line, closing)))))
                    assert angle <= FINGERTIP_DEGREES, (tool, line, angle)
            case NoJaws(reason, detail):
                assert isinstance(reason, NoJawsReason) and detail.strip(), tool


def test_the_rule_is_deterministic() -> None:
    body = development_embodiments["sentient-static-upper-body"]
    assert tool_frames(body) == tool_frames(body)


def test_the_static_upper_body_grips_across_its_fingers() -> None:
    """Its revolute fingers hinge about their -z: the line runs across them, +y, and the
    approach out along +x, the solve's own approach to within a few degrees."""
    body = development_embodiments["sentient-static-upper-body"]
    tools = {tool.component: tool for tool in tool_frames(body)}
    for side in ("left", "right"):
        tool = tools[f"{side}_gripper"]
        assert tool.frame == f"{side}_gripper_base_link"
        assert isinstance(tool.grip, Jaws) and tool.grip.kind is JawKind.PARALLEL
        assert _dot(tool.grip.closing_axis, (0.0, 1.0, 0.0)) > math.cos(math.radians(1.0))
        assert _dot(tool.grip.approach_axis, (1.0, 0.0, 0.0)) > math.cos(math.radians(5.0))


def test_a_single_moving_jaw_runs_from_the_fixed_jaw() -> None:
    """The SO-101's jaw swings against the fixed one: the line points the way it opens."""
    import numpy as np

    body = embodiments["so101"]
    tool = next(t for t in tool_frames(body) if t.component == "jaw")
    assert isinstance(tool.grip, Jaws) and tool.grip.kind is JawKind.SINGLE_MOVING
    jaw = _read(body, tool)
    (link, closed), (_, opened) = (
        jaw.tip(jaw.sides[0], jaw.closed),
        jaw.tip(jaw.sides[0], jaw.opened),
    )
    assert link and float(np.dot(opened - closed, tool.grip.closing_axis)) > 0


def test_jaws_drawn_only_as_visuals_still_grip() -> None:
    """The RBY1 draws its fingers as visuals alone, and only its gripper spec says the second
    follows the first: they part along y and point down the wrist's -z."""
    for tool in tool_frames(BODIES["rby1"]["rby1"]):
        assert isinstance(tool.grip, Jaws) and tool.grip.kind is JawKind.PARALLEL
        assert abs(tool.grip.closing_axis[1]) > math.cos(math.radians(1.0))
        assert tool.grip.approach_axis[2] < -math.cos(math.radians(5.0))


def test_jaws_around_their_mount_are_measured_from_their_hinges() -> None:
    """The StarArm's jaw frame is drawn at its fingertips, 73 mm ahead of the hinges along +z.
    Measured from that frame the hinge end is the far one and the approach comes out reversed."""
    (tool,) = tool_frames(BODIES["stararm102-ld"]["stararm102-ld"])
    assert isinstance(tool.grip, Jaws) and tool.grip.kind is JawKind.PARALLEL
    assert tool.grip.approach_axis[2] > math.cos(math.radians(5.0))
    assert math.dist(tool.grip.grasp_point_m, (0.0, 0.0, 0.0)) < 0.01


def test_hinged_jaws_ahead_of_their_mount_are_measured_from_it() -> None:
    """The YUBI's hinged jaws reach back past their mount frame, which still stands behind them:
    its grasp frame is what its recordings are read by, so it is held to its numbers."""
    for tool in tool_frames(BODIES["yubi"]["yubi"]):
        assert isinstance(tool.grip, Jaws)
        assert tool.grip.approach_axis[2] > 0.3
        assert tool.grip.grasp_point_m[0] == pytest.approx(0.1004, abs=5e-4)


def test_bimanual_arm_wrist_mount_preserves_the_commissioned_tcp() -> None:
    body = development_embodiments["sentient-bimanual-arm-d405"]
    kinematics = Kinematics.of(body.urdf_bytes)
    for tool in tool_frames(body):
        assert isinstance(tool.grip, Jaws)
        tcp = f"{tool.component}_tcp"
        assert kinematics.is_rigid(tool.frame, tcp)
        pose = kinematics.pose(tool.frame, tcp, {})
        assert tool.grip.grasp_point_m == pytest.approx(pose[3:12:4], abs=1e-12)
        assert tool.grip.approach_axis == pytest.approx((1.0, 0.0, 0.0), abs=1e-12)
