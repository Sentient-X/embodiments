"""YUBI parallel v2: its own body, drawn by its own description, beside ``yubi`` and
``yubi-parallel``, whose bytes stay as they are (episode seals and per-unit mount
calibrations are keyed to them)."""

import hashlib
import re
import xml.etree.ElementTree as ET
from pathlib import Path

from sx_embodiments import development_embodiments
from sx_embodiments.assets import asset_manifest, asset_root
from sx_embodiments.identity import EmbodimentName
from sx_embodiments.kinematics import Kinematics
from sx_embodiments.known.yubi import YUBI_HANDS_URDF
from sx_embodiments.known.yubi_parallel import (
    YUBI_PARALLEL_HANDS_URDF,
    YUBI_PARALLEL_V2_HANDS_URDF,
)

#: The owner's bench file ``yubi_hands_coarse.urdf`` (master d84f5778... with the controller
#: joints of session 20261228T111253Z), which this description must reproduce joint for joint.
_COARSE_SHA256 = "ccd2bde49c8ec0fb0319b74effd78bddccde04b0f4ef5a96121b63268497f600"
_HEADER = re.compile(
    r"<!-- yubi_parallel_v2 \(sx-embodiments body yubi-parallel-v2\).*?-->\n", re.S
)

#: The bench file's controller and finger-linkage joints (origin xyz, rpy), as written there.
_COARSE_JOINTS = {
    "left_controller": (
        "-0.07185633142 -0.05289391129 -0.01371276807",
        "0.8171156746 0.5496829267 -1.111353739",
    ),
    "left_right_nail": (
        "0.06761898519 0.007309407138 0.002099992257",
        "-5.151983626e-12 -9.360091558e-11 0.030445874",
    ),
    "left_right_finger": ("-0.01600004037 -0.01500001935 0.01200007658", "0 -0 0.004460701299"),
    "left_left_nail": (
        "0.06747874227 -0.008508241619 -0.0004996711993",
        "-3.902347022e-12 8.444056526e-11 -0.030445874",
    ),
    "left_left_finger": ("-0.0159999253 0.01500011285 0.01200007484", "0 -0 -0.004460723399"),
    "left_right_connector": (
        "-0.016 -0.05499751008 -0.003799854059",
        "-6.652865171e-09 9.295017881e-08 -0.005905198701",
    ),
    "left_left_connector": (
        "-0.016 0.05500248992 -0.003800145954",
        "-1.057403863e-08 -1.707197482e-07 0.0147104766",
    ),
    "right_controller": (
        "-0.07185633142 0.05289391129 -0.01371276807",
        "-0.8171156746 0.5496829267 1.111353739",
    ),
    "right_right_nail": (
        "0.06747868478 0.008507551561 0.002099992257",
        "-5.981875407e-12 -9.355154461e-11 0.03931443326",
    ),
    "right_right_finger": ("-0.01600004037 -0.01500001935 0.01200007658", "0 -0 -0.004407857965"),
    "right_left_nail": (
        "0.06747872223 -0.008508239106 -0.0004996711993",
        "-4.651049901e-12 8.440263686e-11 -0.03931443326",
    ),
    "right_left_finger": ("-0.0159999253 0.01500011285 0.01200007484", "0 -0 0.004407835865"),
    "right_right_connector": (
        "-0.016 -0.05499751008 -0.003799854059",
        "-7.476926908e-09 9.288752295e-08 -0.01477375796",
    ),
    "right_left_connector": (
        "-0.016 0.05500248992 -0.003800145954",
        "-1.208764116e-08 -1.706192593e-07 0.02357903586",
    ),
}


def _v2_path() -> Path:
    return YUBI_PARALLEL_V2_HANDS_URDF.path()


def test_the_v2_description_is_the_registered_asset() -> None:
    data = _v2_path().read_bytes()
    assert hashlib.sha256(data).hexdigest() == YUBI_PARALLEL_V2_HANDS_URDF.sha256
    assert len(data) == YUBI_PARALLEL_V2_HANDS_URDF.content.size_bytes
    entry = asset_manifest()[YUBI_PARALLEL_V2_HANDS_URDF.relpath]
    assert entry.content == YUBI_PARALLEL_V2_HANDS_URDF.content


def test_the_v2_description_parses_and_draws_only_published_meshes() -> None:
    robot = ET.parse(_v2_path()).getroot()
    assert robot.get("name") == "yubi_parallel_v2"
    meshes = {mesh.get("filename", "") for mesh in robot.iter("mesh")}
    assert meshes
    for filename in meshes:
        assert filename.startswith("package://yubi_parallel_description/meshes/"), filename
        relpath = filename.removeprefix("package://")
        assert (asset_root() / relpath).is_file(), filename
        assert relpath in asset_manifest(), filename


def test_the_v2_description_is_the_bench_file_joint_for_joint() -> None:
    # Undo the two edits (the provenance header and the mesh package), and the bytes are the
    # owner's bench file exactly: every joint origin, axis, limit and mimic is unchanged.
    text = _HEADER.sub("", _v2_path().read_text(encoding="utf-8"), count=1)
    lines: list[str] = []
    side = ""
    for line in text.split("\n"):
        link = re.search(r'<link name="(left|right)_', line)
        if link:
            side = link.group(1)
        lines.append(
            re.sub(
                r"package://yubi_parallel_description/meshes/(?:shared|left|right)/",
                f"package://yubi_description/meshes/{side}/",
                line,
            )
        )
    assert hashlib.sha256("\n".join(lines).encode()).hexdigest() == _COARSE_SHA256

    robot = ET.parse(_v2_path()).getroot()
    origins = {joint.get("name", ""): joint.find("origin") for joint in robot.findall("joint")}
    for name, (xyz, rpy) in _COARSE_JOINTS.items():
        origin = origins[name]
        assert origin is not None
        assert (origin.get("xyz"), origin.get("rpy")) == (xyz, rpy), name
    # The one chain reader keeps the written origin beside the transform it makes of it.
    joints = Kinematics.of(_v2_path().read_bytes()).joints
    for name, (xyz, rpy) in _COARSE_JOINTS.items():
        assert joints[name].xyz == tuple(float(v) for v in xyz.split()), name
        assert joints[name].rpy == tuple(float(v) for v in rpy.split()), name


def test_the_v2_body_has_its_own_identity_and_leaves_yubi_alone() -> None:
    assert YUBI_HANDS_URDF.sha256 == (
        "dc12644756e03db1efc70cfcbd14a2adca53b5645ce79344d67c5b11250a62bb"
    )
    assert YUBI_PARALLEL_HANDS_URDF.sha256 == (
        "86b50d054545677e60807427090e26ed5f4cb737533d824d21de91cf123c6239"
    )
    for asset in (YUBI_HANDS_URDF, YUBI_PARALLEL_HANDS_URDF):
        assert hashlib.sha256(asset.path().read_bytes()).hexdigest() == asset.sha256
    yubi = development_embodiments[EmbodimentName("yubi")]
    parallel = development_embodiments[EmbodimentName("yubi-parallel")]
    v2 = development_embodiments[EmbodimentName("yubi-parallel-v2")]
    assert yubi.id == "26d1bc6e6da12fb995a675b3e032f76dcc66e65d5d6d9cca1a72e3a6adc226c0"
    assert len({yubi.id, parallel.id, v2.id}) == 3
    assert v2.urdf.sha256 == YUBI_PARALLEL_V2_HANDS_URDF.sha256
    assert v2.lineage.variant == "parallel-v2"
    from sx_embodiments.known import collection_definitions

    assert "yubi-parallel-v2" not in {d.name for d in collection_definitions()}
