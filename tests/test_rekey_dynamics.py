"""Dynamics documents move to a re-rendered description only when it changed what they never
read."""

import importlib.util
import json
from pathlib import Path

import pytest

TOOL = Path(__file__).resolve().parents[1] / "tools/rekey_dynamics.py"
_SPEC = importlib.util.spec_from_file_location("rekey_dynamics", TOOL)
assert _SPEC is not None and _SPEC.loader is not None
rekey_dynamics = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(rekey_dynamics)

URDF = """<robot name="r"><link name="a"><inertial><mass value="{mass}"/></inertial></link>
<link name="b"/><joint name="j" type="revolute"><parent link="a"/><child link="b"/>
<limit lower="{lower}" upper="1" effort="{effort}" velocity="{velocity}"/></joint></robot>
"""


def _write(
    tmp_path: Path,
    name: str,
    mass: str,
    velocity: str,
    *,
    effort: str = "54",
    lower: str = "-1",
) -> Path:
    path = tmp_path / name
    path.write_text(URDF.format(mass=mass, velocity=velocity, effort=effort, lower=lower))
    return path


def test_a_velocity_only_rerender_rekeys_every_digest_a_document_carries(tmp_path: Path) -> None:
    old = _write(tmp_path, "old.urdf", "1.0", "0.5")
    new = _write(tmp_path, "new.urdf", "1.0", "3.77", effort="27")
    old_sha, new_sha = rekey_dynamics.digest(old), rekey_dynamics.digest(new)
    document = tmp_path / "fixture.json"
    document.write_text(
        json.dumps({"description_sha256": old_sha, "calibration": {"description_sha256": old_sha}})
    )
    rekey_dynamics.check_only_velocity(old, new)
    # A joint's reach is not read by dynamics either (the left yaw's 160 degrees, 2026-11-24).
    reach = _write(tmp_path, "reach.urdf", "1.0", "0.5", lower="-2")
    rekey_dynamics.check_only_velocity(old, reach)
    assert rekey_dynamics.rekey(document, old_sha, new_sha)
    assert json.loads(document.read_text())["calibration"]["description_sha256"] == new_sha
    assert not rekey_dynamics.rekey(document, old_sha, new_sha)


def test_a_rerender_that_changes_dynamics_or_a_foreign_document_is_refused(
    tmp_path: Path,
) -> None:
    old = _write(tmp_path, "old.urdf", "1.0", "0.5")
    for changed in [
        _write(tmp_path, "mass.urdf", "2.0", "0.5"),
        _write(tmp_path, "nan.urdf", "1.0", "nan"),
        _write(tmp_path, "negative.urdf", "1.0", "-5"),
        _write(tmp_path, "effortless.urdf", "1.0", "0.5", effort="0"),
    ]:
        with pytest.raises(rekey_dynamics.RekeyError):
            rekey_dynamics.check_only_velocity(old, changed)
    foreign = tmp_path / "foreign.json"
    foreign.write_text(json.dumps({"description_sha256": "another"}))
    with pytest.raises(rekey_dynamics.RekeyError):
        rekey_dynamics.rekey(foreign, rekey_dynamics.digest(old), "new")


def test_every_identified_static_upper_body_document_names_the_current_description() -> None:
    from sx_embodiments.known.static_upper_body import STATIC_UPPER_BODY_URDF

    root = TOOL.parents[1]
    documents = [
        *sorted((root / "docs/dynamics").glob("*.json")),
        root / "drivers/sx-embodiment-drivers/tests/fixtures/dynamics-parity.json",
    ]
    for document in documents:
        recorded = rekey_dynamics._recorded(json.loads(document.read_text()))
        assert recorded, document
        assert set(recorded) == {STATIC_UPPER_BODY_URDF.sha256}, document


BRANCHED = """<robot name="r"><link name="base"/>
<link name="arm"><inertial><mass value="1.0"/></inertial></link>
<link name="neck"/><link name="camera"><inertial><mass value="{camera}"/></inertial></link>
<joint name="arm_joint" type="revolute"><parent link="base"/><child link="arm"/>
<limit lower="-1" upper="1" effort="5" velocity="1"/></joint>
<joint name="neck_joint" type="revolute"><parent link="base"/><child link="neck"/>
<limit lower="-1" upper="1" effort="5" velocity="1"/></joint>
<joint name="tilt_joint" type="revolute"><parent link="neck"/><child link="camera"/>
<limit lower="{lower}" upper="1" effort="5" velocity="1"/></joint></robot>
"""


def _branched(tmp_path: Path, name: str, camera: str = "0.2", lower: str = "-1") -> Path:
    path = tmp_path / name
    path.write_text(BRANCHED.format(camera=camera, lower=lower))
    return path


def test_a_change_no_identified_joint_carries_rekeys_and_one_it_carries_is_refused(
    tmp_path: Path,
) -> None:
    old = _branched(tmp_path, "old.urdf")
    corrected = _branched(tmp_path, "new.urdf", camera="0.25", lower="-2")
    arms = ({"arm"}, {"arm_joint"})
    rekey_dynamics.check_rekeyable(old, corrected, arms)
    # The neck carries the camera: a fit of it no longer holds.
    with pytest.raises(rekey_dynamics.RekeyError, match="neck_joint"):
        rekey_dynamics.check_rekeyable(old, corrected, ({"arm"}, {"arm_joint", "neck_joint"}))
    with pytest.raises(rekey_dynamics.RekeyError, match="identified link camera"):
        rekey_dynamics.check_rekeyable(old, corrected, ({"camera"}, set()))
    with pytest.raises(rekey_dynamics.RekeyError, match="identified joint tilt_joint"):
        rekey_dynamics.check_rekeyable(old, corrected, (set(), {"tilt_joint"}))
    # What a calibration and a plan identify is read from the documents themselves.
    assert rekey_dynamics._identified(
        {
            "links": [{"link": "arm"}],
            "joints": [{"joint": "arm_joint"}],
            "excitations": [{"joints": ["neck_joint"]}],
        }
    ) == ({"arm"}, {"arm_joint", "neck_joint"})


#: A hand whose second finger mimics the first from a branch of its own.
GRIPPER = """<robot name="r"><link name="base"><inertial><mass value="1.0"/></inertial></link>
<link name="left"><inertial><mass value="0.1"/></inertial></link>
<link name="right"><inertial><mass value="0.1"/></inertial>
<visual><geometry><box size="1 1 1"/></geometry></visual></link>
<joint name="left_joint" type="prismatic"><parent link="base"/><child link="left"/>
<limit lower="0" upper="1" effort="5" velocity="1"/></joint>
<joint name="right_joint" type="prismatic"><parent link="base"/><child link="right"/>
<mimic joint="left_joint" multiplier="-1"/>
<limit lower="0" upper="1" effort="5" velocity="1"/></joint></robot>
"""


@pytest.mark.parametrize(
    ("was", "now", "holds"),
    [
        ('<box size="1 1 1"/>', '<box size="2 2 2"/>', True),
        ('multiplier="-1"', 'multiplier="-0.9"', False),
        (
            '<link name="right"><inertial><mass value="0.1"/>',
            '<link name="right"><inertial><mass value="0.2"/>',
            False,
        ),
        ('"base"', '"body"', False),
        (
            "</robot>",
            '<link name="world"/><joint name="stand" type="fixed"><parent link="world"/>'
            '<child link="base"/></joint></robot>',
            False,
        ),
    ],
    ids=["visual", "multiplier", "follower mass", "renamed root", "root above"],
)
def test_a_fit_reaches_what_its_joint_moves_and_the_root_it_stands_on(
    was: str, now: str, holds: bool
) -> None:
    """Each verdict is ``Dynamics::calibrated``'s for the same two descriptions."""
    from sx_embodiments.redescription import RedescriptionError, check_reaches_none

    assert was in GRIPPER
    old, new = GRIPPER.encode(), GRIPPER.replace(was, now).encode()
    if holds:
        check_reaches_none(old, new, links=set(), joints={"left_joint"})
    else:
        with pytest.raises(RedescriptionError):
            check_reaches_none(old, new, links=set(), joints={"left_joint"})


#: Kept descriptions that differ from the body's own only in what dynamics never read.
SHAPED = {
    "panda_omron": "a6083f958c833ad83ccfac25b2409cc3f0129dac4f86a91305e7e8e16d3c8dcd",
    "stararm102-ld": "2316cbdd6f1ac529ef329888452cd9f8c6e36220dbae88cac3c258e20cf1d280",
}


def test_a_kept_description_that_differs_only_in_its_shapes_keeps_every_fit() -> None:
    from sx_contracts import Sha256Digest

    from sx_embodiments import development_embodiments, embodiments
    from sx_embodiments.calibration import (
        CalibrationMethod,
        DynamicsCalibration,
        JointFriction,
        Measurement,
    )
    from sx_embodiments.friction import BamFriction
    from sx_embodiments.kinematics import ONE_DOF, Kinematics
    from sx_embodiments.redescription import still_describes

    bodies = {**embodiments, **development_embodiments}
    for name, kept in SHAPED.items():
        body = bodies[name]
        joints = sorted(
            joint.name
            for joint in Kinematics.of(body.urdf_bytes).joints.values()
            if joint.type in ONE_DOF and joint.mimic is None
        )
        model = BamFriction(0.5, 0.05).model
        entries = tuple(JointFriction(joint, model, 0.04) for joint in joints)
        measured = Measurement(CalibrationMethod.UNRECORDED, None)
        fit = DynamicsCalibration(Sha256Digest(kept), 0.02, (), entries, (), measured)
        assert joints and still_describes(body, fit), name


#: Kept descriptions of the static upper body, and joints whose fit against each a station takes
#: and refuses (``Dynamics::calibrated`` over the same files): one revision moved the neck, one
#: the chest.
KEPT = (
    ("a15896916502f5f9a0a5bdbd0c58d6f943a294f569b48dc83cb355a1b62ebab7", "so101_elbow_flex_joint"),
    ("e0c31b235c0827e434ef75eb6eb89d0b0bcccdeaf4dd6df68a6788c3e9950eb2", "torso_joint"),
)


def test_a_fit_holds_against_a_kept_description_that_differs_in_nothing_it_depends_on() -> None:
    from sx_contracts import Sha256Digest

    from sx_embodiments import development_embodiments
    from sx_embodiments.calibration import (
        CalibrationMethod,
        DynamicsCalibration,
        JointFriction,
        Measurement,
    )
    from sx_embodiments.friction import BamFriction
    from sx_embodiments.instance import InstanceError, nominal_instance, resolve
    from sx_embodiments.redescription import still_describes

    body = development_embodiments["sentient-static-upper-body"]
    design = resolve(body, nominal_instance(body), ())

    def holds(description: str, joint: str) -> bool:
        entry = JointFriction(joint, BamFriction(0.5, 0.05).model, 0.04)
        measured = Measurement(CalibrationMethod.UNRECORDED, None)
        fit = DynamicsCalibration(Sha256Digest(description), 0.02, (), (entry,), (), measured)
        found = still_describes(body, fit)
        # A robot takes exactly the fits that hold.
        if found:
            assert design.with_dynamics(body, (fit,), ()).dynamics[0].holds
        else:
            with pytest.raises(InstanceError, match="another description"):
                design.with_dynamics(body, (fit,), ())
        return found

    arm = "left_elbow_pitch_joint"
    assert holds(str(body.urdf.sha256), arm)
    for description, moved in KEPT:
        assert holds(description, arm) and not holds(description, moved)
    assert not holds("0" * 64, arm)


def test_a_compact_document_rekeys_as_a_spaced_one(tmp_path: Path) -> None:
    old = _write(tmp_path, "old.urdf", "1.0", "0.5")
    new = _write(tmp_path, "new.urdf", "1.0", "3.77")
    old_sha, new_sha = rekey_dynamics.digest(old), rekey_dynamics.digest(new)
    document = tmp_path / "station.dynamics.json"
    document.write_text(json.dumps({"description_sha256": old_sha}, separators=(",", ":")))
    assert rekey_dynamics.rekey(document, old_sha, new_sha)
    assert json.loads(document.read_text())["description_sha256"] == new_sha
