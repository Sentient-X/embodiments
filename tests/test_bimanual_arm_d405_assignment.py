"""An offline station assignment can change registry identity without recalibrating J2."""

import json
import runpy
from dataclasses import replace
from hashlib import sha256
from pathlib import Path

import pytest

from sx_embodiments import EmbodimentName, development_embodiments
from sx_embodiments.calibration import (
    CalibrationMethod,
    JointUnitCalibration,
    Measurement,
    UnitSerial,
    calibration_id,
    calibration_to_dict,
)
from sx_embodiments.instance import drive_document, nominal_instance, resolve

layouts = pytest.importorskip("sx_actions.robot_layout")
tool = runpy.run_path(
    str(Path(__file__).resolve().parents[1] / "tools/render_bimanual_arm_d405_j2.py")
)


def test_preserve_commissioned_assignment(tmp_path: Path) -> None:
    robot = development_embodiments[tool["EMBODIMENT_NAME"]]
    parent = replace(robot, name=EmbodimentName("allisa-b601-d405"))
    assignment = tmp_path / "source"
    assignment.mkdir()
    opener = tmp_path / "opener.json"
    output = tmp_path / "render"
    registry = json.loads(tool["REGISTRY"].read_bytes())
    canonical = next(row for row in registry if row["id"] == str(robot.id))
    entry = dict(canonical, id=str(parent.id), embodiment=str(parent.name))
    opener.write_text(json.dumps(entry))
    drive = drive_document(parent, resolve(parent, nominal_instance(parent), ()))
    cal = JointUnitCalibration(
        UnitSerial("test/motor/3"), 1.2, 1, None, Measurement(CalibrationMethod.HOMING, None)
    )
    j2 = tool["J2"]
    next(j for j in drive["joints"] if j["joint"] == j2).update(
        zero=cal.zero_offset, calibration=str(calibration_id(cal))
    )
    layout = layouts.robot_layout_document(parent, drive["instance"], control_hz=100)
    guidance = {
        "drive_sha256": sha256(json.dumps(drive).encode()).hexdigest(),
        "description_sha256": parent.urdf.sha256,
        "joints": [{"joint": j2, "coordinate_offset": 0.11}],
        "source_sha256": {"handoff": "f" * 64},
    }
    docs = {
        "body.json": parent.to_dict(),
        "drive.json": drive,
        "commissioning.json": {"instance": drive["instance"]},
        "action-layout.json": layout,
        "media-plan.json": {"instance": drive["instance"], "embodiment": str(parent.id)},
        "guidance.verified.json": guidance,
        "exooperation.json": {"guidance": guidance},
        "guidance.oracle.json": {"joints": [j2], "samples": [{"position": [0.3]}]},
        f"{j2}.joint-calibration.json": calibration_to_dict(cal),
    }
    for name, doc in docs.items():
        (assignment / name).write_text(json.dumps(doc))
    (assignment / "body.urdf").write_bytes(parent.urdf_bytes)
    render = tool["render"]
    render(assignment, opener, None, output)
    dest = output / "assignment"
    assert json.loads((output / "calibrated-opener.json").read_bytes()) == canonical
    assert json.loads((dest / "body.json").read_bytes()) == robot.to_dict()
    assert json.loads((dest / "drive.json").read_bytes()) == dict(drive, embodiment=str(robot.id))
    assert json.loads((dest / "action-layout.json").read_bytes()) == layouts.robot_layout_document(
        robot, drive["instance"], control_hz=100
    )
    expected = dict(guidance, drive_sha256=sha256((dest / "drive.json").read_bytes()).hexdigest())
    assert json.loads((dest / "guidance.verified.json").read_bytes()) == expected
    assert json.loads((dest / "exooperation.json").read_bytes())["guidance"] == expected
    for name in ("guidance.oracle.json", f"{j2}.joint-calibration.json"):
        assert (dest / name).read_bytes() == (assignment / name).read_bytes()
    with pytest.raises(FileExistsError):
        render(assignment, opener, None, output)
    entry["axes"][0]["sign"] *= -1
    opener.write_text(json.dumps([entry]))
    with pytest.raises(ValueError, match="Source opener"):
        render(assignment, opener, None, tmp_path / "other")
    commissioning = assignment / "commissioning.json"
    commissioning.write_text(json.dumps({"instance": "other"}))
    for capture in (None, tmp_path / "capture.json"):
        with pytest.raises(ValueError, match="Commissioning"):
            render(assignment, opener, capture, tmp_path / "other")
    commissioning.unlink()
    with pytest.raises(FileNotFoundError, match=r"commissioning\.json"):
        render(assignment, opener, None, tmp_path / "other")
