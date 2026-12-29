"""Sentient static upper body: a torso with two seven-joint arms, clamped to a table.

The robot sits on a table edge facing out from it, where it works a coffee machine: the base
is clamped to the table top, so the description's root ``base_link`` is the table surface. A
yaw torso carries two arms of shoulder pitch, roll and yaw, elbow pitch, forearm yaw, wrist
pitch and roll, each ending in a two-finger gripper with a ``*_gripper_tcp`` frame, and an
SO-101 arm on the chest used as a six-joint neck whose last joint tilts a ZED camera.

The description is ``tools/compose_static_upper_body_urdf.py``'s rendering of
``source/static_upper_body.urdf``, Subraj's ``humanoid_pkg`` ``urdf/allisa_bot.urdf`` of 2026-10-25,
byte for byte, with the package's display meshes. It replaces the feedback
description this body was first registered from (``source/received.urdf`` until 2026-10-26, in
git history): "The operator rejected the feedback geometry and selected
``urdf/allisa_bot.urdf`` instead. The feedback model is a joint-limit donor only"
(``source/static_upper_body_integration.md``). The CAD export is that file with the donor's limits
copied onto its 25 movable joints by name (``source/static_upper_body_model_provenance.json``). The
two agree on every link, visual and joint origin; the CAD export reverses both wrist axes on each
arm, has no collision geometry, and carries a ``zed2i_left_optical_frame`` where the feedback
file had a ``ZED_camera``. Both are Sentient's own CAD (``LicenseRef-Sentient-Proprietary``;
the package ships no licence of its own).

The bindings are humanoid_pkg's hardware profile for it
(``source/static_upper_body_hardware.json``): per arm joint the Damiao model, CAN send and
answer ids (answer = send + 0x20, deployed on ``can0``), MIT gains and a sign. It repeats the
feedback file's motor table, whose limits, mapping and directions were flagged confirmed on the
robot, exactly, except that both wrists' motors read with sign -1, because the CAD export turns
those axes against them. Their confirmed limits are motor coordinates, so the rendering
negates them onto the CAD export's axes (the package copies them by name unnegated, and says
hardware signs still need evidence). The profile has no torso entry, so the torso's binding
(at 0x1F) is the superseded table's. The torso and the four shoulder motors are DM-J8009P-2EC
(``ActuatorModel.DAMIAO_DM8009P``, as the meshes are), which the tables wrote as "DM8009": the
same wire limits, but a distinct product rated 24-48 V.

* **Elbows** bend both ways about the forearm hanging straight (-pi/2 left, +pi/2 right): about
  90 deg forward to the stop at zero and about 80 deg back, the robot's confirmed stops.
* **Forearm yaw** turns 8.7 rad (left) and 7.4 rad (right), more than once; also confirmed.

The rendering changes the source only where simulation and the registry need it:

* **Mass properties.** No link has an inertial. Each link gets its visual meshes' convex hull
  at one density (600 kg/m^3), 11.5 kg in all; the CAD's mass properties replace them, and the
  estimate is likely light on the arm actuators. This is why it is still a development body.
* **Collision.** No link has collision geometry; each link with geometry gets its visual hull.
* Visual names are made unique, meshes are referenced as ``meshes/<name>.stl``, the four wrist
  limits are negated as above, and the Gazebo ``<sensor>`` element is dropped (the registry
  declares the camera).

Each Damiao joint declares its motor's rated speed and peak torque, and moves as fast as
:mod:`sx_embodiments.calibrate.motion` derives from them and the arm's mass (the superseded driver
configuration's 0.25 rad/s bring-up cap is not kept). Still open with the hardware owner: left
and right do not mirror one sign convention; the right arm's first id is 0x09 where the rest of
that arm runs 0x10..0x15; the gains (kp 20..61, kd 1..5) are that driver's, not a
qualification. The feedback table flagged the right forearm yaw's direction confirmed while its
note said "model pose/direction calibration still pending"; the profile keeps its sign +1.

The neck carries a Stereolabs ZED 2i (:mod:`.zed`): the rendering adds ``ZED_camera`` (x out of
the lenses, y left) on the source's ``zed2i_left_optical_frame`` so that the left eye's optical
frame is the source's own, and the ``head_left`` and ``head_right`` cameras on optical frames
60 mm either side of it, published as one side-by-side ``head`` track
(:data:`STATIC_UPPER_BODY_RIG`). The source puts its left eye at ``camera_link`` +z, where the
feedback file's ``ZED_camera`` was turned half a turn about the lens axis: left and right are
swapped relative to the earlier registration.

**The neck and grippers are provisional, in data.** Each of their bindings is marked
``provisional`` (:class:`~sx_embodiments.layout.ActuatorBinding`): no driver moves them unless
a person bringing the robot up opts in for their port, and the station's normal path drives
the fifteen Damiao axes with them left off.

*The neck.* No profile covers it (humanoid_pkg introduces no torso, SO-101 or camera control).
A read-only probe on 2026-10-25 found it on its own USB serial bus (a WCH CH343, 1,000,000
baud): six Feetech STS3215s (model number 777) at ids 1..6 in SO-101 order, the sixth the
camera tilt where the SO-101's gripper servo was, configured by LeRobot. They are bound here on
a serial bus named ``neck``, identity drive map, each read in LeRobot's degree normalization.

**The neck is not the CAD export's.** The CAD export's SO-101 is the one the feedback file had:
arbitrary joint zeros, links 15..29 mm off along their pitch axes, a base mounted facing the
wrong way, and at its own zero pose it penetrates the robot (9 mm into ``base_link``, 41 mm
for the camera); the owner, watching it live, reported it breaking apart. From
``so101_shoulder_pan_joint`` down the neck is TheRobotStudio's ``so101_new_calib`` chain
(SO-ARM100 ``5f6d2b8``, Apache-2.0, vendored as ``source/so101_new_calib.urdf``; its meshes
are the public ``so101`` package's, the same bytes) under our names: joint origins, axes and
limits, inertials and meshes. Its zeros are LeRobot's calibrated mid-range, so the readings
are the joint angles with no offset.
the CAD export's base, its custom holder for the camera servo, the camera bracket and the ZED 2i
meshes ride on it, placed by registering each official part onto the CAD export. The base is
turned half a turn, as the robot is built: with it, a recording taken at the side photo of
2026-10-25 reproduces that photo and the front and rear ones with zero offsets. How the bracket
sits on the tilt servo's horn is fitted to the side photo (about 15 deg), so the camera tilt
alone carries a fitted angle, in the description. Its declared range is the free arc it rests
in: the official joint's limits are the jaw's, and the camera meets the wrist between about
+10 and +130 deg. The robot rests folded just outside the other ranges (shoulder lift -102 deg,
wrist flex -105 deg), and the servos' calibration registers are a unit's facts, supplied at
open.

*The grippers.* Each finger has its own Feetech STS3215 (model 777), each gripper's two on a USB
serial bus of their own (a CH343, 1,000,000 baud). humanoid_pkg's Feetech record
(``source/static_upper_body_feetech.json``) confirms the sides by board serial: ``right_gripper`` is
the board answering at ids 1 (left finger) and 2 (right), ``left_gripper`` at 3 (left) and 4
(right). It records each finger's closed and open ticks (operator-confirmed closed,
2026-10-23); each finger's declared range is the description's limit.
"""

import datetime as dt
from typing import Final

from sx_contracts import ComponentId

from ..assembly import Pose, Subtree
from ..assets import AssetFormat, AssetProvenance, AssetRole, packaged_asset
from ..compose import (
    BaseMount,
    Direction,
    EmbodimentDefinition,
    MountedOn,
    MountKind,
    RootMount,
    SupportEdge,
    body_component,
    sensor_component,
)
from ..identity import EmbodimentKind, EmbodimentName, Lineage, PartId
from ..layout import (
    ActuatorBinding,
    ActuatorBus,
    ActuatorFeedback,
    ActuatorModel,
    BusPort,
    CoordinateUnit,
    DirectDrive,
    ServoApproach,
)
from ..mechanical import Build, InterfaceId, Module, ModuleId, Slot, Socket
from ..media import MediaRig, StereoPair
from ..parts import ChainSpec, GripperSpec, Limb
from ..sites import BodySite
from ..tool_points import ToolPointCheck
from ..viewing import Viewing, VirtualGripper, Workcell
from ._authoring import bounded_layout
from .zed import EYES, ZED_FRAME, optical_frame, zed_2i_eye, zed_2i_imu

_SOURCE: Final = AssetProvenance(
    repository="https://github.com/Sentient-X/humanoid_pkg",
    # The sha256 of humanoid_pkg's urdf/allisa_bot.urdf as vendored; no commit was supplied.
    revision="039b0b7d98893030d5ca80c50eea779ef8fad5b720b8c110685ce010c03b2571",
    path="urdf/allisa_bot.urdf",
    license_id="LicenseRef-Sentient-Proprietary",
)

STATIC_UPPER_BODY_URDF: Final = packaged_asset(
    relpath="sentient_static_upper_body/sentient_static_upper_body.urdf",
    sha256="1954e1793fc5cafc01c4f98ece2d0ec8bcfc823ed7ea93ce36949d39af4d8a0c",
    size_bytes=222777,
    format=AssetFormat.URDF,
    role=AssetRole.DESCRIPTION,
    provenance=AssetProvenance(
        repository=_SOURCE.repository,
        revision=_SOURCE.revision,
        path=_SOURCE.path,
        license_id=_SOURCE.license_id,
        generator="sx-embodiments/tools/compose_static_upper_body_urdf.py",
    ),
    media_type="application/xml",
)

_ARM_JOINTS: Final = (
    "shoulder_pitch",
    "shoulder_roll",
    "upper_arm_yaw",
    "elbow_pitch",
    "forearm_yaw",
    "wrist_pitch",
    "wrist_roll",
)
_ARM_MODELS: Final = (
    ActuatorModel.DAMIAO_DM8009P,
    ActuatorModel.DAMIAO_DM8009P,
    ActuatorModel.DAMIAO_DM4340,
    ActuatorModel.DAMIAO_DM4340,
    ActuatorModel.DAMIAO_DM4340,
    ActuatorModel.DAMIAO_DM4310,
    ActuatorModel.DAMIAO_DM4310,
)
#: Each arm's CAN send ids in ``_ARM_JOINTS`` order, as the received motor table lists them.
_ARM_IDS: Final = {
    "left": (0x18, 0x19, 0x1A, 0x1B, 0x1C, 0x1D, 0x1E),
    "right": (0x09, 0x10, 0x11, 0x12, 0x13, 0x14, 0x15),
}
#: The motors' answer ids are their send ids plus this.
STATIC_UPPER_BODY_MASTER_ID_OFFSET: Final = 0x20


#: Each arm's motor signs in ``_ARM_JOINTS`` order: the CAD export turns both wrist axes against
#: their motors, which the hardware profile reads with sign -1.
_ARM_SIGNS: Final = (1, 1, 1, 1, 1, -1, -1)


def _damiao(model: ActuatorModel, bus_id: int, sign: int = 1) -> DirectDrive:
    """One motor on the body's one Damiao CAN bus, direct drive."""
    return DirectDrive(
        ActuatorBinding(model=model, bus=ActuatorBus.DAMIAO_CAN, bus_id=bus_id, sign=sign)
    )


STATIC_UPPER_BODY_TORSO: Final = ChainSpec(
    part_id=PartId("sentient-static-upper-body-torso"),
    layout=bounded_layout(
        names=("torso_joint",),
        units=(CoordinateUnit.RADIAN,),
        lower=(-1.221293965056839,),
        upper=(1.1499580376897836,),
        actuations=(_damiao(ActuatorModel.DAMIAO_DM8009P, 0x1F),),
        observations=(ActuatorFeedback(),),
    ),
    home=(0.0,),
    ready=(0.0,),
)


#: Each arm's work-ready configuration, ``_ARM_JOINTS`` order: the elbow 0.3 rad off its stop
#: at zero (where the forearm points forward at the limit), the wrist pitched back to keep the
#: tool pointing forward, the shoulder rolled 0.15 rad outward and pitched 0.15 rad up. Forward
#: kinematics of the description put the tool points at (0.465, +/-0.238, 0.210) m in
#: ``base_link``, pointing +x within 0.05 rad. The wrists stand 27 mm above the coffee cell's
#: counter (sx packages/sx-act/sx_act/cells/coffee.json): a settled pose keeps the follower's
#: 10 mm collision margin plus its settle tolerance (10 mm at Ready) clear of a cell's boxes,
#: which the station checks at load (sx fleet/station ``ready_clear_of_cell``). At 0.1 rad of
#: shoulder pitch the left wrist stood 10.8 mm above it and home ended SETTLE_MISS (2026-11-02).
#: The zero home stays the driver's calibrated zero.
_ARM_READY: Final = {
    "left": (-0.15, 0.15, 0.0, -0.3, 0.0, 0.2, 0.0),
    "right": (0.15, -0.15, 0.0, 0.3, 0.0, -0.2, 0.0),
}


def upper_body_arm(
    side: str,
    lower: tuple[float, ...],
    upper: tuple[float, ...],
    *,
    family: str = "sentient-static-upper-body",
    ids: tuple[int, ...] | None = None,
    home: tuple[float, ...] | None = None,
) -> ChainSpec:
    return ChainSpec(
        part_id=PartId(f"{family}-{side}-arm"),
        layout=bounded_layout(
            names=tuple(f"{side}_{name}_joint" for name in _ARM_JOINTS),
            units=(CoordinateUnit.RADIAN,) * 7,
            lower=lower,
            upper=upper,
            actuations=tuple(
                _damiao(model, bus_id, sign)
                for model, bus_id, sign in zip(
                    _ARM_MODELS, ids if ids is not None else _ARM_IDS[side], _ARM_SIGNS, strict=True
                )
            ),
            observations=(ActuatorFeedback(),) * 7,
        ),
        home=(0.0,) * 7 if home is None else home,
        ready=_ARM_READY[side] if home is None else None,
    )


STATIC_UPPER_BODY_LEFT_ARM: Final = upper_body_arm(
    "left",
    lower=(
        -2.642671854734111,
        -0.3873884184023808,
        -5.1230258640421145,
        -2.9753185320820936,
        -6.82669565880827,
        -2.4408712901503016,
        -2.0967803463797967,
    ),
    upper=(
        2.889868009460594,
        1.2018387121385512,
        2.792526803190927,  # 160°, operator-requested upper limit (2026-11-24).
        0.000953688868543523,
        1.8839169909208824,
        2.1280613412680243,
        2.096017395284962,
    ),
)

STATIC_UPPER_BODY_RIGHT_ARM: Final = upper_body_arm(
    "right",
    lower=(
        -2.9139009689478907,
        -1.2101034267894413,
        -2.4210345616845963,
        -0.029182879377431803,
        -6.009575036240177,
        -2.255855649652858,
        -2.0986877241168838,
    ),
    upper=(
        3.1225680933852136,
        0.35464911018127765,
        2.7597848477912574,
        2.966544594491493,
        1.4261463340199896,
        2.308880750743878,
        2.112039368276493,
    ),
)

#: The neck's serial bus, as commissioning names its bridge. Provisional, as the module says.
STATIC_UPPER_BODY_NECK_PORT: Final = BusPort("neck")


def _sts3215(bus_id: int, port: BusPort) -> DirectDrive:
    """One STS3215 on one of the body's Feetech buses, identity drive map, marked provisional:
    no driver moves it until a supervised bring-up opts in for its port."""
    return DirectDrive(
        ActuatorBinding(
            model=ActuatorModel.FEETECH_STS3215,
            bus=ActuatorBus.FEETECH_SERIAL,
            bus_id=bus_id,
            port=port,
            provisional=True,
        )
    )


#: The SO-101 on the chest, its gripper replaced by a camera tilt joint carrying the ZED.
STATIC_UPPER_BODY_NECK: Final = ChainSpec(
    part_id=PartId("sentient-static-upper-body-neck"),
    layout=bounded_layout(
        names=tuple(
            f"so101_{name}_joint"
            for name in (
                "shoulder_pan",
                "shoulder_lift",
                "elbow_flex",
                "wrist_flex",
                "wrist_roll",
                "camera_tilt",
            )
        ),
        units=(CoordinateUnit.RADIAN,) * 6,
        # The official new-calibration SO-101's limits; the camera tilt's is the free arc it
        # rests in (the official joint's limits are its jaw's, and the camera meets the wrist),
        # in the reading of the 2026-10-27 calibration (the composer's CAMERA_TILT_RANGE).
        # The elbow and wrist flex reach the folded rest, past the official limits (the
        # composer's NECK_REACH).
        lower=(-1.91986, -1.74533, -1.74, -1.80, -2.74385, -1.993966704),
        upper=(1.91986, 1.74533, 1.74, 1.80, 2.84121, 0.885826562),
        actuations=tuple(_sts3215(bus_id, STATIC_UPPER_BODY_NECK_PORT) for bus_id in range(1, 7)),
        observations=(ActuatorFeedback(),) * 6,
    ),
    # Zero but the camera tilt, which faces the camera straight forward with the rest of the
    # neck at zero (the composer's CAMERA_RECALIBRATION).
    home=(0.0, 0.0, 0.0, 0.0, 0.0, 0.4135),
    # Work-ready: the camera tilted 1.3 rad down from facing forward, so the coffee cell's
    # button, spout, drip tray, cup and both tool points at their ready poses are all in the
    # left eye's view. Every other neck joint stays at zero; shoulder lift must, as it is out
    # of service on the robot until its calibration is re-swept (sx docs/HARNESS-GAPS.md).
    ready=(0.0, 0.0, 0.0, 0.0, 0.0, -0.8865),
)


#: Each gripper's serial bus, as commissioning names its bridge, and its two servos' ids, the
#: left finger's first. Provisional, as the module says: which bus is which side, and which id
#: which finger, is not yet checked on the robot.
STATIC_UPPER_BODY_GRIPPER_BUSES: Final = {
    "right": (BusPort("right_gripper"), (1, 2)),
    "left": (BusPort("left_gripper"), (3, 4)),
}


def _gripper(side: str, left_finger: float, right_finger: float) -> GripperSpec:
    """Two revolute fingers, each on its own STS3215; no source says how their travel couples,
    so neither a mimic nor an aperture is declared."""
    port, ids = STATIC_UPPER_BODY_GRIPPER_BUSES[side]
    return GripperSpec(
        part_id=PartId(f"sentient-static-upper-body-{side}-gripper"),
        layout=bounded_layout(
            names=(f"{side}_gripper_left_finger_joint", f"{side}_gripper_right_finger_joint"),
            units=(CoordinateUnit.RADIAN,) * 2,
            lower=(left_finger, 0.0),
            upper=(0.0, right_finger),
            actuations=tuple(_sts3215(bus_id, port) for bus_id in ids),
            observations=(ActuatorFeedback(),) * 2,
        ),
    )


STATIC_UPPER_BODY_LEFT_GRIPPER: Final = _gripper("left", -0.823747683095, 0.929592357459)
STATIC_UPPER_BODY_RIGHT_GRIPPER: Final = _gripper("right", -0.952602069277, 0.788466124973)

STATIC_UPPER_BODY_SITES: Final = (
    BodySite("left_wrist", ComponentId("left_arm"), "left_wrist_roll_link"),
    BodySite("right_wrist", ComponentId("right_arm"), "right_wrist_roll_link"),
    BodySite("left_hand", ComponentId("left_gripper"), "left_gripper_tcp"),
    BodySite("right_hand", ComponentId("right_gripper"), "right_gripper_tcp"),
    BodySite("left_elbow", ComponentId("left_arm"), "left_elbow_pitch_link"),
    BodySite("right_elbow", ComponentId("right_arm"), "right_elbow_pitch_link"),
    BodySite("chest", ComponentId("torso"), "chest_link"),
)


#: Corrected upper-body parts are fitted modules of the accepted description. Their
#: subtrees retain the same mesh, inertial, limit and joint bytes when used by another body.
#: These interfaces name the CAD seats; they do not assert compatibility with the old pelvis.
_SHOULDER: Final = InterfaceId("sentient-static-upper-body-shoulder")
_SHOULDER_MOUNT: Final = InterfaceId("sentient-static-upper-body-fixed-shoulder-mount")
_WRIST: Final = InterfaceId("sentient-static-upper-body-wrist")
_NECK: Final = InterfaceId("sentient-static-upper-body-neck")


def _gripper_module(side: str, gripper: GripperSpec) -> Module:
    return Module(
        module_id=ModuleId(f"sentient-static-upper-body-{side}-gripper"),
        label=f"Sentient {side} parallel gripper",
        description=Subtree(STATIC_UPPER_BODY_URDF, below=f"{side}_gripper_mount_joint"),
        plug=_WRIST,
        components=(
            body_component(f"{side}_gripper", gripper, RootMount(f"{side}_gripper_base_link")),
        ),
        sites=tuple(
            site for site in STATIC_UPPER_BODY_SITES if site.component_id == f"{side}_gripper"
        ),
    )


STATIC_UPPER_BODY_LEFT_GRIPPER_MODULE: Final = _gripper_module(
    "left", STATIC_UPPER_BODY_LEFT_GRIPPER
)
STATIC_UPPER_BODY_RIGHT_GRIPPER_MODULE: Final = _gripper_module(
    "right", STATIC_UPPER_BODY_RIGHT_GRIPPER
)


def _arm_module(side: str, arm: ChainSpec, gripper: Module) -> Module:
    return Module(
        module_id=ModuleId(f"sentient-static-upper-body-{side}-arm"),
        label=f"Sentient {side} seven-joint arm",
        description=Subtree(STATIC_UPPER_BODY_URDF, below=f"{side}_shoulder_pitch_joint"),
        plug=_SHOULDER,
        components=(
            body_component(
                f"{side}_arm", arm, RootMount(f"{side}_shoulder_pitch_joint_mount"), limb=Limb.ARM
            ),
        ),
        sockets=(
            Socket(
                "wrist",
                _WRIST,
                f"{side}_wrist_roll_link",
                carrier=f"{side}_arm",
                fitted=gripper,
            ),
        ),
        sites=tuple(site for site in STATIC_UPPER_BODY_SITES if site.component_id == f"{side}_arm"),
    )


STATIC_UPPER_BODY_LEFT_ARM_MODULE: Final = _arm_module(
    "left", STATIC_UPPER_BODY_LEFT_ARM, STATIC_UPPER_BODY_LEFT_GRIPPER_MODULE
)
STATIC_UPPER_BODY_RIGHT_ARM_MODULE: Final = _arm_module(
    "right", STATIC_UPPER_BODY_RIGHT_ARM, STATIC_UPPER_BODY_RIGHT_GRIPPER_MODULE
)


def _shoulder_mount_module(side: str, arm: Module) -> Module:
    """The source's fixed pitch motor, stop and holders, before the moving arm."""
    return Module(
        module_id=ModuleId(f"sentient-static-upper-body-{side}-shoulder-mount"),
        label=f"Sentient {side} fixed shoulder motor and mount",
        description=Subtree(STATIC_UPPER_BODY_URDF, below=f"{side}_shoulder_mount_joint"),
        plug=_SHOULDER_MOUNT,
        sockets=(Socket("arm", _SHOULDER, f"{side}_shoulder_mount_link", fitted=arm),),
    )


STATIC_UPPER_BODY_LEFT_SHOULDER_MODULE: Final = _shoulder_mount_module(
    "left", STATIC_UPPER_BODY_LEFT_ARM_MODULE
)
STATIC_UPPER_BODY_RIGHT_SHOULDER_MODULE: Final = _shoulder_mount_module(
    "right", STATIC_UPPER_BODY_RIGHT_ARM_MODULE
)


STATIC_UPPER_BODY_HEAD_MODULE: Final = Module(
    module_id=ModuleId("sentient-static-upper-body-head"),
    label="Sentient SO-101 neck and ZED 2i head",
    description=Subtree(STATIC_UPPER_BODY_URDF, below="so101_mount_joint"),
    plug=_NECK,
    components=(
        body_component(
            "neck", STATIC_UPPER_BODY_NECK, RootMount("so101_base_link"), limb=Limb.HEAD
        ),
        *(
            sensor_component(f"head_{eye}", zed_2i_eye(eye), MountedOn("neck", optical_frame(eye)))
            for eye in EYES
        ),
        sensor_component("head_imu", zed_2i_imu(), MountedOn("neck", ZED_FRAME)),
    ),
)

#: Each corrected mechanical part is fitted exactly where the accepted CAD puts it. Each arm
#: module owns its gripper, but the state order stays the buses': the torso and both arms on
#: the one CAN bus, then each gripper's serial bus, then the neck's, as every station opens the
#: body (one chain per bus, composed in state order) and as the preceding revision recorded it.
STATIC_UPPER_BODY_MODULE: Final = Module(
    module_id=ModuleId("sentient-static-upper-body"),
    label="Sentient static upper body",
    description=STATIC_UPPER_BODY_URDF,
    components=(
        body_component("torso", STATIC_UPPER_BODY_TORSO, RootMount("base_link"), limb=Limb.TORSO),
        Slot("left_shoulder"),
        Slot("right_shoulder"),
        Slot("left_shoulder/arm/wrist"),
        Slot("right_shoulder/arm/wrist"),
        Slot("neck"),
    ),
    sockets=(
        Socket(
            "left_shoulder",
            _SHOULDER_MOUNT,
            "chest_link",
            Pose((-0.0589988844331, 0.230971850041, 0.0130697889087)),
            carrier="torso",
            fitted=STATIC_UPPER_BODY_LEFT_SHOULDER_MODULE,
        ),
        Socket(
            "right_shoulder",
            _SHOULDER_MOUNT,
            "chest_link",
            Pose((-0.0590006584727, -0.0487779814531, 0.0130703755106)),
            carrier="torso",
            fitted=STATIC_UPPER_BODY_RIGHT_SHOULDER_MODULE,
        ),
        Socket(
            "neck",
            _NECK,
            "chest_link",
            Pose((-0.0777334982, 0.0916071236, 0.0471956738)),
            carrier="torso",
            fitted=STATIC_UPPER_BODY_HEAD_MODULE,
        ),
    ),
    sites=tuple(site for site in STATIC_UPPER_BODY_SITES if site.component_id == "torso"),
)

#: How fast each Feetech bus's servos approach any goal on the servo itself, by port. An
#: STS3215 turns about 4.7 rad/s unloaded (0.222 s/60 deg at 7.4 V); the station's governor
#: slews these joints at up to 3 rad/s (the owner's bench speed, 2026-10-26), below this, so the
#: governor binds and the servo keeps up, a finger's RANGE_0_100 map asking its servo for up to
#: 1.15 joint rad/s each. The bring-up's 0.25 rad/s made the neck too slow to follow a head.
#: A servo resting outside its calibrated limits is pulled in at the slower bring-up approach
#: (0.25 rad/s) and raised to this once it reads inside (sx-feetech-serial's pull-in), since no
#: governor bounds that move. Goal_Speed is in steps/s, measured on the servo.
_SERVO_APPROACH: Final = ServoApproach(speed=4.0, acceleration=16.0)
STATIC_UPPER_BODY_SERVO_APPROACH: Final[dict[BusPort, ServoApproach]] = {
    STATIC_UPPER_BODY_NECK_PORT: _SERVO_APPROACH,
    **{port: _SERVO_APPROACH for port, _ in STATIC_UPPER_BODY_GRIPPER_BUSES.values()},
}

#: How many times the description's mass the Damiao arm joints are planned to carry
#: (:func:`sx_embodiments.calibrate.motion.joint_motion`): in-place identification on
#: 2026-10-26 put the forearm subtree at 2.61 times the description, whose arm masses are a
#: uniform-density hull estimate (see the module notes); every arm link is taken that heavy,
#: the slower side. The
#: neck's inertials are TheRobotStudio's, so its port keeps the description's.
STATIC_UPPER_BODY_MASS_MARGIN: Final[dict[BusPort, float]] = {BusPort("can"): 2.61}

#: Joints held below their motors' speed, rad/s, until their controller can carry more
#: (:func:`sx_embodiments.calibrate.motion.joint_motion`). The torso keeps the 0.25 rad/s it
#: was brought up at: its prototype gains (kp 40, kd 1) damp the arms it carries at a damping
#: ratio near 0.06, so at full rated speed it rings, 0.28 rad off half a second after a stop
#: (``docs/evidence/speed-ceiling``), and it is unidentified (the teleop solve holds it). To
#: lift it: identify the torso in place (its inertia, friction and the +0.9 N m bias seen on
#: 10-26), then raise kd to a damping ratio near 0.7, ``kd = 1.4 sqrt(kp J)``: about 8 N m s/rad
#: at kp 40 if J is the description's 0.77 kg m^2, 12.5 if it is 2.61 times that.
STATIC_UPPER_BODY_SPEED_CAP: Final[dict[str, float]] = {"torso_joint": 0.25}

#: The ZED's two eyes as one side-by-side track.
STATIC_UPPER_BODY_RIG: Final = MediaRig(stereo=(StereoPair("head", "head_left", "head_right"),))

#: The table top (base_link, the base mount's surface) above the floor, from the received
#: CAD's ``world_to_base`` joint.
STATIC_UPPER_BODY_WORKCELL: Final = Workcell(
    floor_to_frame_m=0.797200208452,
    provenance="humanoid_pkg allisa_feedback.urdf joint world_to_base",
)

#: The operator's empty controllers drive this body's own grippers, 9 cm ahead of the grip.
STATIC_UPPER_BODY_VIRTUAL_GRIPPER: Final = VirtualGripper(ahead_m=0.09)

STATIC_UPPER_BODY_SPEC: Final = EmbodimentDefinition(
    name=EmbodimentName("sentient-static-upper-body"),
    label="Sentient static upper body",
    kind=EmbodimentKind.ROBOT,
    front=Direction.POS_X,
    lineage=Lineage(family="sentient-static-upper-body"),
    # The tool points (left/right_gripper_tcp, 15 cm out along each gripper base's +x) are the
    # frames the station's own IK drives (TeleopConfig::static_upper_body_limbs). This record
    # claims only what is true: the owner accepted them as proven by use; nobody measured them.
    tool_points_checked=ToolPointCheck(
        # The same chain the acceptance was bound to on 2026-11-06 (4ce2d0d4 then), as
        # tool_chain states it since fixed joints compose into the next (2026-11-09): the
        # fixed shoulder mounts moved no joint on it, so the accepted points are these.
        chain="2fa5068c9efa36d91ae115f06b839886006b89d7e452db2bdd4781e9bc89f25a",
        points={"left": "left_gripper_tcp", "right": "right_gripper_tcp"},
        checked_by="the owner, accepting the static upper body's tool points as proven by use",
        # The day this record bound the acceptance to the chain below; the use it rests on
        # began on 2026-10-27.
        checked_on=dt.date(2026, 11, 6),
        method=(
            "Accepted as proven by use, not measured: both tool points were driven on the "
            "hardware in production teleoperation (headset and desk) and by RobotService "
            "programs through the station's follower from 2026-10-27, with the operator watching "
            "the jaws. Neither tool point was ever measured against the real jaws, no residual is "
            "recorded, and the robot-bench tool-point procedure has not been run. The chain is "
            "the current description's, root to each tool point, with the grip (grasp point, "
            "approach, closing line) of the gripper each rides with"
        ),
        evidence=(
            "production station dgx-spark (sx-c9f62718), teleoperation sessions from 2026-10-27 "
            "(webxr-teleop skill; handoff 2026-10-27); sx #2895, #3001; sx-embodiments #216"
        ),
    ),
    build=Build.of(STATIC_UPPER_BODY_MODULE),
    # The xy box of base_link's collision hull (meshes/collision/base_link.stl, x and y within
    # ±0.0549 m), the clamp plate on the table top; its plate visual (meshes/base_link.stl)
    # has the same box. The body faces +x (its tool points sit at x = +0.44 m with every
    # joint at zero, and the ZED looks along +x), out from the table, so the table ends at
    # the plate's front edge and lies on -x.
    base_mount=BaseMount(
        kind=MountKind.CLAMP_EDGE,
        frame="base_link",
        half_extents=(0.0549, 0.0549),
        edge=SupportEdge(out=Direction.POS_X, at_m=0.0549),
    ),
    # The received file stays in the asset tree as provenance only: its package:// mesh
    # paths are the received folder's, so it is not a loadable asset of this body.
    extra_assets=(STATIC_UPPER_BODY_URDF,),
    # Drawn at the headset's full budget: the operator works inside it.
    viewing=Viewing(
        mount=STATIC_UPPER_BODY_WORKCELL, virtual_gripper=STATIC_UPPER_BODY_VIRTUAL_GRIPPER
    ),
)
