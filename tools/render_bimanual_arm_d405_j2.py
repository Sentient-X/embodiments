"""Render a fresh offline assignment for the Sentient Bimanual Arm (D405).

Omit the capture to preserve the commissioned calibration on the registered body.
Supply left_arm_calibrated_config.json only to reproduce the historical J2 replacement.
Never edit a release, open a bus or enable a motor.
"""

import hashlib
import json
import shutil
from argparse import ArgumentParser
from pathlib import Path
from xml.etree import ElementTree

from sx_actions.robot_layout import robot_layout_document, state_space_document
from sx_contracts.identity import content_id

from sx_embodiments import Embodiment, development_embodiments
from sx_embodiments.assets import cache_root
from sx_embodiments.calibration import calibration_from_dict, calibration_id
from sx_embodiments.identity import EmbodimentId

REGISTRY = (
    Path(__file__).resolve().parents[1] / "drivers/sx-embodiment-bodies/bindings/registry.json"
)
EMBODIMENT_NAME = "sentient-bimanual-arm-d405"
# Names a parent or an earlier render was recorded under. They are hashed into body ids.
RECORDED_NAMES = ("allisa-b601", "allisa-b601-d405")
J2 = "left_shoulder_roll_joint"
# The measured outward stop is beyond the platform URDF. Keep its exact upper bound.
LOWER, UPPER = -0.363546, 1.2018387121385512


def encode(data):
    return (json.dumps(data, indent=2, allow_nan=False) + "\n").encode()


def digest(raw):
    return hashlib.sha256(raw).hexdigest()


def select(rows, key="joint"):
    (row,) = (item for item in rows if item[key] == J2)
    return row


def render(assignment: Path, registry: Path, capture: Path | None, output: Path):
    def read(name):
        return json.loads((assignment / name).read_bytes())

    if output.resolve().is_relative_to(assignment.resolve()):
        raise ValueError("Output must be outside the source assignment")
    body = read("body.json")
    drive = read("drive.json")
    if read("commissioning.json")["instance"] != drive["instance"]:
        raise ValueError("Commissioning and drive instances differ")
    guidance = read("guidance.verified.json")
    exo = read("exooperation.json")
    raw = (assignment / "body.urdf").read_bytes()
    entries = json.loads(registry.read_bytes())
    if isinstance(entries, dict):
        entries = [entries]
    (entry,) = (item for item in entries if item["id"] == body["id"])
    if (
        body["name"] not in (EMBODIMENT_NAME, *RECORDED_NAMES)
        or entry["embodiment"] != body["name"]
        or drive["embodiment"] != body["id"]
        or exo["guidance"] != guidance
        or guidance["drive_sha256"] != digest((assignment / "drive.json").read_bytes())
        or guidance["description_sha256"] != digest(raw)
    ):
        raise ValueError("Expected a matched Bimanual Arm B601 assignment")
    parent = Embodiment.from_dict(body)
    if str(parent.id) != body["id"] or parent.urdf.sha256 != digest(raw):
        raise ValueError("Stale body identity or description")
    plan = read("media-plan.json")
    prior = read("action-layout.json")
    if any(
        (doc["embodiment"], doc["instance"]) != (body["id"], drive["instance"])
        for doc in (plan, prior)
    ):
        raise ValueError("Stale media plan or action layout")
    if prior["period_ns"] != 10_000_000 or len(drive["joints"]) != 17:
        raise ValueError("Expected the 100 Hz Bimanual Arm B601 collector")
    source = None if capture is None else capture.read_bytes()
    if source is None:
        robot = development_embodiments[EMBODIMENT_NAME]
        # Guidance is tied to the physical model. Only the commissioned mirrored-J4
        # description and its registry copy have the same geometry and inertials.
        if parent.urdf.sha256 not in (
            "ff936a63861f8c6d16d979adae3f9ecf2a155d1323ddf8912ed9e31aca268fb8",
            robot.urdf.sha256,
        ):
            raise ValueError("Source description differs from the mirrored-J4 assignment")
        (opener,) = (
            item for item in json.loads(REGISTRY.read_bytes()) if item["id"] == str(robot.id)
        )
        if entry["axes"] != opener["axes"]:
            raise ValueError("Source opener differs from registered Bimanual Arm drives")
        if [x["joint"] for x in drive["joints"]] != [x["joint"] for x in opener["axes"]]:
            raise ValueError("Drive joint order differs from registered Bimanual Arm")
        for joint in drive["joints"]:
            if joint["calibration"] is not None:
                cal = read(f"{joint['joint']}.joint-calibration.json")
                if (joint["calibration"], joint["zero"], joint["direction"]) != (
                    str(calibration_id(calibration_from_dict(cal))),
                    cal["zero_offset"],
                    cal["direction"],
                ):
                    raise ValueError(f"Stale calibration for {joint['joint']}")
        extra = {}
    else:
        robot, extra = replace_j2(read, body, raw, drive, guidance, entry, source)
        opener = dict(entry, id=str(robot.id), embodiment=EMBODIMENT_NAME)

    layout = robot_layout_document(robot, drive["instance"], control_hz=100)
    if source is None:
        if layout["controls"] != prior["controls"]:
            raise ValueError("Registered controls differ from the commissioned assignment")
    else:
        control = select(layout["controls"])
        if (control["lower"], control["upper"]) != (LOWER, UPPER):
            raise ValueError("Rendered J2 control range mismatch")

    raw = robot.urdf_bytes
    drive["embodiment"] = plan["embodiment"] = str(robot.id)
    guidance.update(description_sha256=digest(raw), drive_sha256=digest(encode(drive)))
    exo["guidance"] = guidance
    documents = {
        "body.json": robot.to_dict() if source is None else body,
        "drive.json": drive,
        "guidance.verified.json": guidance,
        "exooperation.json": exo,
        "media-plan.json": plan,
        "action-layout.json": layout,
        "state-space.json": state_space_document(robot),
        **extra,
    }
    output.mkdir()
    dest = shutil.copytree(assignment, output / "assignment")
    for name, data in documents.items():
        (dest / name).write_bytes(encode(data))
    (dest / "body.urdf").write_bytes(raw)
    asset = output / "media/assets" / robot.urdf.asset.logical_path
    asset.parent.mkdir(parents=True)
    asset.write_bytes(raw)
    (output / "calibrated-opener.json").write_bytes(encode(opener))
    if source is None:
        shutil.copyfile(assignment / "body.urdf", output / "commissioned.urdf")
    else:
        (output / "left_arm_calibrated_config.json").write_bytes(source)


def replace_j2(read, body, raw, drive, guidance, entry, source):
    ref = json.loads(source)["joints"][J2]
    zero = -ref["q_offset_motor_rad"]
    stops = ref["measured_motor_rad"]
    if (ref["can_tx"], ref["can_rx"], ref["sign"], zero) != ("0x03", "0x23", 1, 1.318188754):
        raise ValueError("Unexpected Bimanual Arm J2 reference")
    if (stops["inward"], stops["outward"]) != (-1.681735, -0.086404):
        raise ValueError("Unexpected Bimanual Arm J2 endpoints")
    if not stops["inward"] <= LOWER - zero < UPPER - zero <= stops["outward"]:
        raise ValueError("J2 command range exceeds measured travel")

    (left,) = (c for c in body["components"] if c["instance"] == "left_arm")
    part = left["attachment"]["part"]
    axis = select(part["layout"], "name")
    motor = axis["actuation"]["actuator"]
    binding = select(entry["axes"])
    joint = select(drive["joints"])
    setting = select(guidance["joints"])
    if (
        motor["bus_id"] not in (0x19, 0x03)
        or motor["bus"] != "damiao_can"
        or any(motor[k] != binding[k] for k in ("bus_id", "sign", "reduction", "model"))
        or (motor["sign"], motor["reduction"], joint["direction"], setting["coordinate_gain"])
        != (1, 1, 1, 1)
        or any(
            a["joint"] != J2 and a["port"] == binding["port"] and a["bus_id"] == 3
            for a in entry["axes"]
        )
    ):
        raise ValueError("Unexpected J2 transmission or conflicting CAN address")

    limit = ElementTree.fromstring(raw).find(f"joint[@name='{J2}']/limit")
    for key, value in (("lower", LOWER), ("upper", UPPER)):
        if float(limit.attrib[key]) != axis["bounds"][key] or binding[key] != axis["bounds"][key]:
            raise ValueError("J2 limits disagree")
        axis["bounds"][key] = binding[key] = value
    # Keep every unrelated byte of the generated description intact.
    start = raw.index(f'<joint name="{J2}"'.encode())
    end = raw.index(b"</joint>", start)
    segment = raw[start:end]
    for key in ("lower", "upper"):
        segment = segment.replace(
            f'{key}="{limit.attrib[key]}"'.encode(), f'{key}="{binding[key]}"'.encode()
        )
    raw = raw[:start] + segment + raw[end:]
    updated = ElementTree.fromstring(raw).find(f"joint[@name='{J2}']/limit")
    if (float(updated.attrib["lower"]), float(updated.attrib["upper"])) != (LOWER, UPPER):
        raise ValueError("Cannot update J2 URDF bounds")
    motor["bus_id"] = binding["bus_id"] = 0x03
    part["home"][part["layout"].index(axis)] = binding["home"] = 0.0
    sha = digest(raw)
    path = f"generated/{sha}/body.urdf"
    (geo,) = (a for a in body["assets"] if a["asset"]["role"] == "description")
    geo["asset"].update(
        content={"sha256": sha, "size_bytes": len(raw)},
        logical_path=path,
        location=f"package://sx-embodiments/{path}",
    )
    geo["provenance"].update(
        revision=sha, path=path, generator="B601 J2 replacement assignment renderer"
    )
    body["name"] = EMBODIMENT_NAME
    del body["id"]
    body["id"] = str(content_id(EmbodimentId, body))
    cached = cache_root() / path
    cached.parent.mkdir(parents=True, exist_ok=True)
    if not cached.exists():
        with cached.open("xb") as stream:
            stream.write(raw)
    robot = Embodiment.from_dict(body)
    if robot.urdf_bytes != raw:
        raise ValueError("Generated description mismatch")

    jaw = read("left_gripper_joint1.joint-calibration.json")
    bus, sep, address = jaw["unit"].partition("/motor/")
    if not bus or not sep or address != "7":
        raise ValueError("Missing Bimanual Arm CAN unit identity")
    cal = {
        "schema": "sx.calibration/v1",
        "kind": "joint_unit",
        "unit": f"{bus}/motor/3",
        "zero_offset": zero,
        "direction": 1,
        "range": [LOWER, UPPER],
        "measurement": {
            "method": "homing",
            "measured_at": None,
            "residual": None,
            "evidence": [{"kind": "sealed_document", "reference": digest(source)}],
        },
    }
    joint.update(zero=zero, calibration=str(calibration_id(calibration_from_dict(cal))))
    # Transfer the reference to the drive once. Keep the oracle's physical gravity poses.
    oracle = read("guidance.oracle.json")
    i = oracle["joints"].index(J2)
    for sample in oracle["samples"]:
        sample["position"][i] += setting["coordinate_offset"]
        sample["motor_position"][i] = sample["position"][i] - zero
    setting["coordinate_offset"] = 0.0
    # The upstream handoff directory keeps its recorded name; the key is hashed into guidance.
    guidance["source_sha256"]["Allisa_Gravity_Handoff/left_arm_calibrated_config.json"] = digest(
        source
    )
    return robot, {"guidance.oracle.json": oracle, f"{J2}.joint-calibration.json": cal}


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    for name in ("assignment", "registry"):
        parser.add_argument(name, type=Path)
    parser.add_argument("capture", type=Path, nargs="?")
    parser.add_argument("output", type=Path)
    render(**vars(parser.parse_args()))
