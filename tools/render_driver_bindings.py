#!/usr/bin/env python3
"""Render the registry bindings every driver crate composes its bodies from.

    python tools/render_driver_bindings.py           # rewrite every bindings file
    python tools/render_driver_bindings.py --check   # exit 1 when one disagrees

A driver crate under ``drivers/`` that composes a known body (``sx-damiao-can``'s B601-DM,
humanoid upper body and static upper body, ``sx-feetech-serial``'s SO-101) embeds that body's
document, rendered here from the direct-driven coordinates of ``robot.state`` in native state
order (a joint driven any other way, such as the humanoid's waist linkage, is outside every
driver's chain), and parses it with ``sx_embodiment_drivers::BodyBindings``: no bound,
address, port, model, sign or reduction is spelled in Rust. Every axis carries the port its
bus is commissioned under (``ActuatorBinding.bus_port``), so a body spanning several buses,
such as the static upper body's Damiao CAN bus and Feetech neck, is opened per port; each
crate driving one of its buses embeds the same document. A body is looked up in ``embodiments`` and
then in ``development_embodiments``, so a body still under construction (the static upper body)
is driven from the same registry facts its promotion will keep. ``vocabulary.json`` is the
registry's ``ActuatorModel`` and ``ActuatorBus``, which the driver crate's own lists are held
equal to, and each model's ``ACTUATOR_RATINGS`` entry (peak torque, supply range), which drivers
and commissioning read instead of spelling.
``tests/fixtures/drives.json`` in ``sx-damiao-can`` holds, for each Damiao body, the
``sx.instance-drive/v1`` documents :func:`sx_embodiments.instance.drive_document` renders for
its nominal instance and for one with a measured, reversed first joint, which the crate's
openers are tested against. ``tests/fixtures/media-plans.json`` in ``sx-embodiment-drivers``
holds the ``sx.media-plan/v3`` documents :func:`sx_embodiments.media.media_document`
renders, which the crate's ``MediaPlan`` is tested against, and ``media-poses.json`` beside it
holds, for each view of those plans that rides moving joints, its mount pose at seeded joint
positions as :func:`sx_embodiments.media.mount_pose_at` answers, which the crate's evaluation of
the rendered chain is held equal to. ``tests/fixtures/media-plans.json`` in ``sx-realsense``
holds the humanoid's head D435 planned with its imagers placed by unit, as colour and as the
infrared-pair body option, and ``tests/fixtures/media-plans.json`` in ``sx-uvc-stereo`` holds the
static upper body's ZED 2i placed by its serial with the factory calibration Stereolabs publishes
for it (``zed-2i-30371653.conf`` beside it), its inertial sensor placed by the same serial, which
``sx-stereolabs-sensors`` opens it by. ``tests/test_driver_bindings.py`` runs the same check.
"""

import argparse
import json
import sys
from pathlib import Path

from sx_embodiments import development_embodiments, embodiments
from sx_embodiments.buses import DrivenAxis, driven_axes
from sx_embodiments.calibrate.motion import JointMotion, joint_motion
from sx_embodiments.calibration import (
    CalibrationMethod,
    JointUnitCalibration,
    Measurement,
    UnitSerial,
    calibration_from_dict,
)
from sx_embodiments.composition import compose_build
from sx_embodiments.embodiment import Embodiment
from sx_embodiments.errors import UnknownEmbodimentError
from sx_embodiments.factory_intrinsics import zed_factory_calibration
from sx_embodiments.identity import EmbodimentId
from sx_embodiments.instance import (
    RobotConfiguration,
    Slot,
    SlotKind,
    drive_document,
    nominal_instance,
    resolve,
)
from sx_embodiments.kinematics import KinematicsError
from sx_embodiments.known import tool_points_checked_of
from sx_embodiments.known.humanoid import (
    HEAD_INFRARED_RIG,
    SENTIENT_HUMANOID_UPPER_BODY_INFRARED_BUILD,
)
from sx_embodiments.known.static_upper_body import (
    STATIC_UPPER_BODY_MASS_MARGIN,
    STATIC_UPPER_BODY_RIG,
    STATIC_UPPER_BODY_SERVO_APPROACH,
    STATIC_UPPER_BODY_SPEED_CAP,
)
from sx_embodiments.known.zed import EYES, ZED_2I_EYE_HEIGHT, ZED_2I_EYE_WIDTH, optical_frame
from sx_embodiments.layout import (
    ACTUATOR_RATINGS,
    COMMAND_ANSWERS,
    ActuatorBus,
    ActuatorModel,
    BusPort,
    ServoApproach,
)
from sx_embodiments.media import (
    NO_RIG,
    MediaRig,
    MicrophoneSpec,
    StereoPair,
    media_document,
    mount_pose_at,
)
from sx_embodiments.parts import ChainSpec, GripperSpec
from sx_embodiments.recorded import historical_document, read_recorded
from sx_embodiments.rendered import same_rendering
from sx_embodiments.successor import superseded_ids
from sx_embodiments.tool_frames import tool_grips
from sx_embodiments.tool_points import ToolPointCheckError, tool_chain

ROOT = Path(__file__).resolve().parents[1]
#: Each rendered file and the registered body it carries.
BINDINGS: dict[Path, str] = {
    ROOT / "drivers/sx-damiao-can/bindings/b601-dm.json": "b601-dm",
    ROOT / "drivers/sx-damiao-can/bindings/sentient-humanoid-upper-body.json": (
        "sentient-humanoid-upper-body"
    ),
    ROOT / "drivers/sx-damiao-can/bindings/sentient-static-upper-body.json": (
        "sentient-static-upper-body"
    ),
    ROOT / "drivers/sx-feetech-serial/bindings/so101.json": "so101",
    # The static upper body's neck is a Feetech chain on its own port of the same body.
    ROOT / "drivers/sx-feetech-serial/bindings/sentient-static-upper-body.json": (
        "sentient-static-upper-body"
    ),
}
VOCABULARY = ROOT / "drivers/sx-embodiment-drivers/bindings/vocabulary.json"
#: Every driven body's bindings, which ``sx-embodiment-bodies`` opens a body from when no
#: driver crate composes it (each joint driven as its twin, ``of``, in one that does).
REGISTRY = ROOT / "drivers/sx-embodiment-bodies/bindings/registry.json"
BENCH = ROOT / "drivers/sx-embodiment-bodies/bindings/bench.json"
DRIVES = ROOT / "drivers/sx-damiao-can/tests/fixtures/drives.json"
MEDIA = ROOT / "drivers/sx-embodiment-drivers/tests/fixtures/media-plans.json"
REALSENSE_MEDIA = ROOT / "drivers/sx-realsense/tests/fixtures/media-plans.json"
#: A placeholder device serial for the humanoid's head D435.
HEAD_D435 = "923322071108"
#: One built bimanual-piperx cell: its robot configuration and the calibrations it selects.
PIPER_X_CELL = ROOT / "docs/calibration/bimanual-piperx"
UVC_MEDIA = ROOT / "drivers/sx-uvc-stereo/tests/fixtures/media-plans.json"
#: The static upper body's ZED 2i, and the factory record Stereolabs publishes for its serial.
HEAD_ZED = "30371653"
ZED_FACTORY = ROOT / f"drivers/sx-uvc-stereo/tests/fixtures/zed-2i-{HEAD_ZED}.conf"
POSES = ROOT / "drivers/sx-embodiment-drivers/tests/fixtures/media-poses.json"
#: Joint positions per moving view the chain evaluation is checked at.
POSE_SAMPLES = 8
#: The Quest head's two cameras as one stereo track, with a microphone on the headset.
QUEST_RIG = MediaRig(
    stereo=(StereoPair("head", "head_left", "head_right"),),
    microphones=(MicrophoneSpec("head_mic", "quest3_microphone", 48_000, 1, "quest3s_head"),),
)
#: The Damiao bodies whose openers take an instance's drive.
DAMIAO_BODIES = ("b601-dm", "sentient-humanoid-upper-body", "sentient-static-upper-body")


def registered(name: str) -> Embodiment:
    """A registered body, executable or still in development."""
    try:
        return embodiments[name]
    except UnknownEmbodimentError:
        return development_embodiments[name]


def vocabulary() -> str:
    document = {
        "models": [model.value for model in ActuatorModel],
        "buses": [bus.value for bus in ActuatorBus],
        "command_answers": {
            bus.value: {
                "command_answer_reports_motion": COMMAND_ANSWERS[bus].reports_motion,
                "command_answer_reports_temperature": COMMAND_ANSWERS[bus].reports_temperature,
            }
            for bus in ActuatorBus
        },
        "ratings": {
            model.value: {
                "peak_torque_nm": rating.peak_torque_nm,
                "supply_volts": None
                if rating.supply is None
                else [rating.supply.min_volts, rating.supply.max_volts],
                "rated_speed_rad_s": rating.rated_speed_rad_s,
                "rated_torque_nm": rating.rated_torque_nm,
                "holding_brake": rating.holding_brake,
                "thermal_limit_celsius": rating.thermal_limit_celsius,
            }
            for model, rating in ((m, ACTUATOR_RATINGS[m]) for m in ActuatorModel)
        },
    }
    return json.dumps(document, indent=2) + "\n"


def drives() -> str:
    """Each Damiao body's nominal drive, and one with its first driven joint measured."""
    document: dict[str, object] = {}
    for name in DAMIAO_BODIES:
        body = registered(name)
        first = next(c for c in body.state.coordinates if c.axis.actuator is not None)
        slot = Slot(SlotKind.ACTUATOR, f"{first.instance}/{first.axis.name}")
        unit = UnitSerial(f"{name}-unit-1")
        measured = JointUnitCalibration(
            unit, 0.1, -1, None, Measurement(CalibrationMethod.HOMING, None)
        )
        instance = RobotConfiguration.of(body.id, {slot: unit}, (measured,))
        document[name] = {
            "nominal": drive_document(body, resolve(body, nominal_instance(body), ())),
            "measured": drive_document(body, resolve(body, instance, (measured,))),
        }
    return json.dumps(document, indent=2) + "\n"


def media() -> str:
    """The Quest head as one stereo track and as two, the humanoid, which declares no
    microphone, and the static upper body, whose ZED 2i is one stereo head track."""
    quest = embodiments["quest-ego"]
    humanoid = embodiments["sentient-humanoid-upper-body"]
    static = registered("sentient-static-upper-body")

    def plan(body: Embodiment, rig: MediaRig = NO_RIG) -> object:
        return media_document(body, resolve(body, nominal_instance(body), ()), rig)

    document = {
        "quest-ego-stereo": plan(quest, QUEST_RIG),
        "quest-ego-mono": plan(quest),
        "sentient-humanoid-upper-body": plan(humanoid),
        "sentient-static-upper-body": plan(static, STATIC_UPPER_BODY_RIG),
    }
    return json.dumps(document, indent=2) + "\n"


def piper_x_cell() -> object:
    """The media plan of the committed bimanual-piperx cell: two wrist D405s and an overhead
    D415, each placed by its unit and with its measured lens."""
    body = registered("bimanual-piperx")
    calibrations = tuple(
        calibration_from_dict(document)
        for name in ("lenses.json", "calibration.json")
        for document in json.loads((PIPER_X_CELL / name).read_text())
    )
    instance = RobotConfiguration.from_dict(
        json.loads((PIPER_X_CELL / "configuration.json").read_text())
    )
    return media_document(body, resolve(body, instance, calibrations), NO_RIG)


def realsense_media() -> str:
    """The humanoid's head D435 with its imagers placed: colour, and the infrared pair. And
    the bimanual-piperx cell's three colour cameras."""
    colour = embodiments["sentient-humanoid-upper-body"]
    infrared = compose_build(
        SENTIENT_HUMANOID_UPPER_BODY_INFRARED_BUILD,
        name="sentient-humanoid-upper-body-infrared",
        label="Sentient humanoid upper body, head infrared pair",
    )

    def placed(body: Embodiment, units: dict[str, str], rig: MediaRig = NO_RIG) -> object:
        instance = RobotConfiguration.of(
            body.id,
            {Slot(SlotKind.CAMERA, camera): UnitSerial(unit) for camera, unit in units.items()},
            (),
        )
        return media_document(body, resolve(body, instance, ()), rig)

    document = {
        "humanoid-head-color": placed(colour, {"head": f"{HEAD_D435}/color"}),
        "humanoid-head-infrared": placed(
            infrared,
            {"head_left": f"{HEAD_D435}/infrared_1", "head_right": f"{HEAD_D435}/infrared_2"},
            HEAD_INFRARED_RIG,
        ),
        "bimanual-piperx": piper_x_cell(),
    }
    return json.dumps(document, indent=2) + "\n"


def uvc_media() -> str:
    """The static upper body's ZED 2i placed by serial, its eyes calibrated by the factory and
    its inertial sensor placed by the serial its sensor module reports."""
    body = registered("sentient-static-upper-body")
    factory = zed_factory_calibration(
        ZED_FACTORY.read_bytes(),
        HEAD_ZED,
        ZED_2I_EYE_WIDTH,
        ZED_2I_EYE_HEIGHT,
        (optical_frame("left"), optical_frame("right")),
    )
    calibrations = (factory.left, factory.right)
    instance = RobotConfiguration.of(
        body.id,
        {Slot(SlotKind.CAMERA, f"head_{eye}"): UnitSerial(f"{HEAD_ZED}/{eye}") for eye in EYES}
        | {Slot(SlotKind.COMPONENT, "head_imu"): UnitSerial(HEAD_ZED)},
        calibrations,
    )
    document = {
        "static-upper-body-head": media_document(
            body, resolve(body, instance, calibrations), STATIC_UPPER_BODY_RIG
        ),
    }
    return json.dumps(document, indent=2) + "\n"


def poses() -> str:
    """Each moving view's mount pose at seeded positions, from the description itself."""
    import random

    generator = random.Random(20261017)
    document: dict[str, object] = {}
    for key, body, rig in (
        ("sentient-humanoid-upper-body", embodiments["sentient-humanoid-upper-body"], NO_RIG),
        (
            "sentient-static-upper-body",
            registered("sentient-static-upper-body"),
            STATIC_UPPER_BODY_RIG,
        ),
    ):
        plan = media_document(body, resolve(body, nominal_instance(body), ()), rig)
        samples: list[object] = []
        for track in plan["tracks"]:  # type: ignore[union-attr]
            for view in track["views"]:  # type: ignore[index]
                if not view["moves_with"]:  # type: ignore[index]
                    continue
                for _ in range(POSE_SAMPLES):
                    positions = {
                        joint: round(generator.uniform(-1.2, 1.2), 6)
                        for joint in view["moves_with"]  # type: ignore[index]
                    }
                    translation, rotation = mount_pose_at(
                        body.urdf_bytes,
                        view["mount_frame"],  # type: ignore[index]
                        positions,
                    )
                    samples.append(
                        {
                            "track": track["track"],  # type: ignore[index]
                            "camera": view["camera"],  # type: ignore[index]
                            "positions": positions,
                            "translation_m": list(translation),
                            "rotation_xyzw": list(rotation),
                        }
                    )
        document[key] = samples
    return json.dumps(document, indent=2) + "\n"


def rendered() -> dict[Path, str]:
    files = {path: render(name) for path, name in BINDINGS.items()}
    files[VOCABULARY] = vocabulary()
    files[REGISTRY] = registry()
    files[BENCH] = bench()
    files[DRIVES] = drives()
    files[MEDIA] = media()
    files[REALSENSE_MEDIA] = realsense_media()
    files[UVC_MEDIA] = uvc_media()
    files[POSES] = poses()
    return files


def declared_homes(robot: Embodiment) -> tuple[dict[tuple[str, str], float], set[str]]:
    """Each chain joint's declared ``home``, by (component instance, joint name): where the
    driver returns it when an operation ends; and the instances that are chains. A part that
    declares none (a gripper) is absent, and the driver leaves that joint where it is."""
    homes: dict[tuple[str, str], float] = {}
    chains: set[str] = set()
    for component in robot.components:
        part = component.part
        if isinstance(part, ChainSpec):
            chains.add(str(component.instance))
            for joint, home in zip(part.joint_names, part.home, strict=True):
                homes[(str(component.instance), joint)] = home
    return homes, chains


def gripper_instances(robot: Embodiment) -> set[str]:
    """The component instances that are grippers (a :class:`GripperSpec` part): their joints
    are rendered ``"gripper": true``, so a driver reads a finger that stops short of its
    command as closed on something (a stall), never as a fault."""
    return {
        str(component.instance)
        for component in robot.components
        if isinstance(component.part, GripperSpec)
    }


#: Each body's serial-servo approach limits, by port: driver settings outside its identity.
SERVO_APPROACH: dict[str, dict[BusPort, ServoApproach]] = {
    "sentient-static-upper-body": STATIC_UPPER_BODY_SERVO_APPROACH,
}
#: Each body's measured-over-description mass, by port, its joints' accelerations plan for.
MASS_MARGIN: dict[str, dict[BusPort, float]] = {
    "sentient-static-upper-body": STATIC_UPPER_BODY_MASS_MARGIN,
}
#: Each body's joints held below their motors' motion until their controllers carry it.
SPEED_CAP: dict[str, dict[str, float]] = {
    "sentient-static-upper-body": STATIC_UPPER_BODY_SPEED_CAP,
}


# Motion settings from the commissioned opener for the mirrored-J4 assignment
# (body fb2c31c03f44983e2a8913f36f76076fd99ac430b3bcbf2fcb7e279c53a5bf9e). Recomputing from
# the draft mass model changes the arm accelerations and left jaw speed.
BIMANUAL_ARM_MOTION = {
    "torso_joint": JointMotion(10.471975511965978, 22.719147577268032, 0.8803147183187346),
    "left_shoulder_pitch_joint": JointMotion(
        10.471975511965978, 59.11350497534306, 0.2535931919323464
    ),
    "left_shoulder_roll_joint": JointMotion(
        10.471975511965978, 61.4755018986633, 0.25393141195850344
    ),
    "left_upper_arm_yaw_joint": JointMotion(
        3.7699111843077517, 37.69911184307752, 0.11213527697010783
    ),
    "left_elbow_pitch_joint": JointMotion(
        3.7699111843077517, 37.69911184307752, 0.11072602797120704
    ),
    "left_forearm_yaw_joint": JointMotion(
        3.7699111843077517, 37.69911184307752, 0.04913090467981526
    ),
    "left_wrist_pitch_joint": JointMotion(
        12.56637061435917, 115.80203259066045, 0.018591288674572024
    ),
    "left_wrist_roll_joint": JointMotion(
        12.56637061435917, 125.6637061435917, 0.007100200646850779
    ),
    "right_shoulder_pitch_joint": JointMotion(
        10.471975511965978, 61.92692095750606, 0.24607989957356088
    ),
    "right_shoulder_roll_joint": JointMotion(
        10.471975511965978, 67.2812193172349, 0.25577615747492954
    ),
    "right_upper_arm_yaw_joint": JointMotion(
        3.7699111843077517, 37.69911184307752, 0.1120714123294214
    ),
    "right_elbow_pitch_joint": JointMotion(
        3.7699111843077517, 37.69911184307752, 0.1110672362532098
    ),
    "right_forearm_yaw_joint": JointMotion(
        3.7699111843077517, 37.69911184307752, 0.04866329236021191
    ),
    "right_wrist_pitch_joint": JointMotion(
        12.56637061435917, 115.74242965664267, 0.01860086185794677
    ),
    "right_wrist_roll_joint": JointMotion(
        12.56637061435917, 125.6637061435917, 0.007061660325917948
    ),
    "left_gripper_joint1": JointMotion(0.10958496629380392, 1.095849662938039, 23.557403168194533),
    "right_gripper_joint1": JointMotion(0.10999560355756452, 1.0999560355756453, 23.56822549356262),
}


def driven_bodies() -> list[str]:
    """Every registered body, released or in development, with a driven joint, by name."""
    names = [*embodiments, *development_embodiments]
    return sorted(name for name in names if driven_axes(registered(name)))


def _wire(axis: DrivenAxis) -> tuple[object, ...]:
    """What makes two driven joints the same drive of the same part."""
    b = axis.binding
    return (
        axis.coordinate.part_id,
        axis.coordinate.axis.name,
        b.model,
        b.bus,
        b.bus_port,
        b.bus_id,
        b.sign,
        b.reduction,
        b.provisional,
    )


def bases(name: str) -> dict[str, dict[str, str]]:
    """For a body no driver crate composes, each driven joint's twin in one that does: the same
    part's same joint on the same drive, by joint (``of``: that body, its port and its joint),
    which the opener drives this joint as. Empty for a body a driver crate composes."""
    deployed = sorted(set(BINDINGS.values()))
    if name in deployed or name == "sentient-bimanual-arm-d405":
        return {}
    twins: dict[tuple[object, ...], list[tuple[str, DrivenAxis]]] = {}
    for base in deployed:
        for axis in driven_axes(registered(base)):
            twins.setdefault(_wire(axis), []).append((base, axis))
    found: dict[str, dict[str, str]] = {}
    for axis in driven_axes(registered(name)):
        matches = twins.get(_wire(axis), [])
        if len({base for base, _ in matches}) > 1:
            raise ValueError(f"{name}/{axis.joint} drives as a joint of several bodies: {matches}")
        if matches:
            base, twin = matches[0]
            found[axis.joint] = {"body": base, "port": twin.port, "joint": twin.joint}
    return found


def document(name: str) -> dict[str, object]:
    robot = registered(name)
    homes, chains = declared_homes(robot)
    grippers = gripper_instances(robot)
    twins = bases(name)
    motions = (
        BIMANUAL_ARM_MOTION
        if name == "sentient-bimanual-arm-d405"
        else joint_motion(
            robot, SERVO_APPROACH.get(name), MASS_MARGIN.get(name), SPEED_CAP.get(name)
        )
    )
    axes: list[dict[str, object]] = []
    for driven in driven_axes(robot):
        coordinate, binding = driven.coordinate, driven.binding
        if coordinate.lower is None or coordinate.upper is None:
            raise ValueError(f"{name}/{driven.joint} is driven without bounds")
        home = homes.get((str(coordinate.instance), coordinate.axis.name))
        if home is None and str(coordinate.instance) in chains:
            raise ValueError(f"{name}/{driven.joint} is a chain joint with no home")
        entry: dict[str, object] = {
            "joint": driven.joint,
            "lower": coordinate.lower,
            "upper": coordinate.upper,
            "model": binding.model.value,
            "bus": binding.bus.value,
            "port": driven.port,
            "provisional": binding.provisional,
            "bus_id": binding.bus_id,
            "sign": binding.sign,
            "reduction": binding.reduction,
        }
        if home is not None:
            entry["home"] = home
        if str(coordinate.instance) in grippers:
            entry["gripper"] = True
        if driven.joint in twins:
            entry["of"] = twins[driven.joint]
        motion = motions[driven.joint]
        entry |= {
            "speed": motion.speed,
            "acceleration": motion.acceleration,
            "inertia": motion.inertia,
        }
        axes.append(entry)
    approach = SERVO_APPROACH.get(name, {})
    ports = {axis["port"] for axis in axes}
    if unknown := set(approach) - ports:
        raise ValueError(f"{name}: servo approach for ports {sorted(unknown)} it has no axes on")
    rendered: dict[str, object] = {"embodiment": name, "id": str(robot.id), "axes": axes}
    # Earlier ids of this body that drive as it does: a robot still assigned one opens it.
    if supersedes := superseded_ids(robot.name):
        rendered["supersedes"] = list(supersedes)
    # The archived D405 assignment predates the registry. Only this exact revision
    # has been compared against all 17 commissioned axes, including their motion limits.
    elif str(robot.id) == "4d2ccf4b6aed8332ec1a715dfdea1379523995faa87eb71e785ddb932fb0e406":
        rendered["supersedes"] = [
            "fb2c31c03f44983e2a8913f36f76076fd99ac430b3bcbf2fcb7e279c53a5bf9e"
        ]
    # The chain from the root to each checked tool point, per id a robot may be assigned (this
    # one and each it supersedes): the station drives a tool point only when the id it was
    # assigned has the chain the check was of, so an earlier revision wired the same but with
    # another gripper or arm stays unchecked. Absent for a body nobody checked, and for an id
    # whose description lacks a checked link.
    if (checked := tool_points_checked_of(name)) is not None:
        chains: dict[str, str] = {}
        revisions = [(str(robot.id), robot)] + [
            (
                identity,
                read_recorded(historical_document(robot.name, EmbodimentId(identity))).embodiment,
            )
            for identity in supersedes
        ]
        for identity, revision in revisions:
            try:
                grips = tool_grips(revision, checked.points)
                chains[identity] = tool_chain(revision.urdf_bytes, checked.points, grips)
            except (KinematicsError, ToolPointCheckError):
                continue
        rendered["tool_chains"] = dict(sorted(chains.items()))
    if approach:
        rendered["approach"] = {
            port: {"speed": limit.speed, "acceleration": limit.acceleration}
            for port, limit in sorted(approach.items())
        }
    return rendered


def render(name: str) -> str:
    return json.dumps(document(name), indent=2) + "\n"


def bench() -> str:
    """Native bench coordinates, including bodies without direct motor bindings."""
    records = {}
    for name in ("piper", "so101"):
        robot = registered(name)
        grippers = gripper_instances(robot)
        records[name] = {
            "id": str(robot.id),
            "coordinates": [
                {
                    "component": str(coordinate.instance),
                    "joint": coordinate.joint_name,
                    "gripper": str(coordinate.instance) in grippers,
                }
                for coordinate in robot.state.coordinates
            ],
        }
    return json.dumps(records, indent=2) + "\n"


def registry() -> str:
    """Every driven body's bindings, one document each, by name: what the station opens any
    body from when no driver crate composes it."""
    return json.dumps([document(name) for name in driven_bodies()], indent=2) + "\n"


def stale() -> list[Path]:
    return [
        path for path, text in rendered().items() if not same_rendering(path, text.encode("utf-8"))
    ]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="compare instead of writing")
    arguments = parser.parse_args()
    if arguments.check:
        for path in stale():
            sys.stderr.write(f"stale: {path.relative_to(ROOT)}\n")
        return 1 if stale() else 0
    for path, text in rendered().items():
        if same_rendering(path, text.encode("utf-8")):
            continue  # unchanged but for another platform's last bits; keep the committed bytes
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
