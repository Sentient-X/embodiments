"""The legacy YUBI bimanual recording description, held out pending calibration.

This description is composed from the two supplied four-bar Onshape CAD exports.
It preserves the geometry recorded by the managed collection path. The physical
cohort in sx#1354 used parallel jaws; this package does not describe those jaws.

Each hand preserves the housing, controller, finger, connector, nail, grip, tip, and
camera links. ``left_finger`` is the one encoder-driven joint; the other finger and the
four-bar connector/nail joints mimic it. The explicit Quest tracking frame includes the
measured +90 degree tracking-to-CAD controller basis used by the capture viewer.

``quest_{side}_controller`` is the capture apps' tracked controller pose (the one OQC/Unity
records); per-unit checkerboard mount calibrations against real hand-camera images leave
only 1-3 degree residuals on it. The WebXR/OpenXR grip space that browsers and native OpenXR
apps report is a different pose: the ``{side}_controller_link`` mesh is a Meta Quest Touch
Plus, and fitting it by ICP to Meta's grip-space asset puts that grip space about 45 degrees
and 3 cm from ``quest_{side}_controller``. A WebXR viewer that took grip space for the capture
pose would be off by that much, which plausibly explains the prototypes' ~42 degree live
error. :data:`YUBI_TRACKING` is the measured grip space; viewers read it from the render
pack. The description bytes are unchanged: episode seals and per-unit mount calibrations
are keyed to them.

The aperture curve is the inner nail-mesh separation across the URDF joint box. The CAD
meshes overlap by 0.106 mm at the mechanical stop, so the recorded closed aperture is
clamped to zero. Per-unit camera calibration remains episode/session evidence.
"""

from typing import Final, Literal

from sx_contracts import ComponentId
from sx_contracts.assets import AssetFormat, AssetProvenance, AssetRole

from ..assembly import AtLink, Subtree
from ..assets import PackagedAsset, packaged_asset
from ..collection import CollectionDevice, CollectionDeviceKind, CollectionMethod, CollectionSetup
from ..compose import (
    Direction,
    EmbodimentDefinition,
    OperatorMount,
    OperatorSite,
    RootMount,
    body_component,
)
from ..curves import Curve1D, Knot
from ..identity import EmbodimentKind, EmbodimentName, Lineage, PartId
from ..layout import CoordinateUnit, EncoderReadout, Passive
from ..mechanical import Build, InterfaceId, Module, ModuleId
from ..parts import GripperSpec, MimicJoint
from ..recorded_streams import (
    DeviceStream,
    Measurand,
    RecordedCamera,
    RecordedCoordinate,
    RecordedPose,
    RecordedStreams,
)
from ..sites import BodySite
from ..viewing import TrackedDevice, Viewing
from ._authoring import bounded_layout
from .sources import capture_source

YUBI_HANDS_URDF: Final = packaged_asset(
    relpath="yubi_description/urdf/yubi_hands.urdf",
    sha256="dc12644756e03db1efc70cfcbd14a2adca53b5645ce79344d67c5b11250a62bb",
    size_bytes=22504,
    format=AssetFormat.URDF,
    role=AssetRole.DESCRIPTION,
    provenance=AssetProvenance(
        repository="https://github.com/Sentient-X/embodiments",
        revision="yubi-description7-6ff03008-8afd1ffe",
        path="assets/yubi_description/urdf/yubi_hands.urdf",
        license_id="LicenseRef-Sentient-Proprietary",
        generator="tools/compose_yubi_urdf.py",
    ),
    media_type="application/xml",
)


def _yubi_mesh(
    relpath: str,
    sha256: str,
    size_bytes: int,
    source_side: str,
    source_name: str,
) -> PackagedAsset:
    repository = {
        "left": (
            "https://cad.onshape.com/documents/b807fc587efa728d9cf496a6/"
            "w/7176242b14d954b35e9a0f8d/e/c659d653cfd1965addfdf1a0"
        ),
        "right": (
            "https://cad.onshape.com/documents/a49048be0a418509ea642b3d/"
            "w/0a6170e4e5b19ae4d8d75a37/e/9cb1639fa99dd40bf32608f7"
        ),
    }[source_side]
    return packaged_asset(
        relpath=f"yubi_description/meshes/{relpath}",
        sha256=sha256,
        size_bytes=size_bytes,
        format=AssetFormat.MESH,
        role=AssetRole.GEOMETRY,
        provenance=AssetProvenance(
            repository=repository,
            revision=f"sha256:{sha256}",
            path=f"meshes/{source_name}",
            license_id="LicenseRef-Sentient-Proprietary",
        ),
        media_type="model/stl",
    )


# Complete mesh closure of YUBI_HANDS_URDF. These are part of the embodiment's
# content identity, not merely files that happen to ship beside the URDF.
YUBI_MESHES: Final[tuple[PackagedAsset, ...]] = (
    _yubi_mesh(
        "shared/link_base_link.stl",
        "685276b224b90ed2e7b1b7697c0c9887874ab13a64ba4225116f32252536a000",
        1951384,
        "left",
        "link_base_link.stl",
    ),
    _yubi_mesh(
        "shared/link_connector.stl",
        "92669d334be292c4a98aad0dfa63bb3e3442ac180ddfc7f2c6d4670c582f0610",
        49084,
        "left",
        "link_connector_left.stl",
    ),
    _yubi_mesh(
        "shared/link_left_finger.stl",
        "bd87c87be45e11b21abcd43afc8d67efb2ff6b6dff968c727cf62d041ec8230f",
        533484,
        "left",
        "link_left_finger.stl",
    ),
    _yubi_mesh(
        "shared/link_left_nail.stl",
        "8ab1f912630be3a0efc1ccd07bf1513e8964259a4109b263745898ec26f39791",
        251484,
        "left",
        "link_left_nail.stl",
    ),
    _yubi_mesh(
        "shared/link_right_finger.stl",
        "be704bf532c29c86e9a5486fa9c53c093a0531ac36f3df4ec9535e9b79ef3936",
        560384,
        "left",
        "link_right_finger.stl",
    ),
    _yubi_mesh(
        "shared/link_right_nail.stl",
        "2f8aff9c5da05b284281ae7e117ad905d44f033cbba872f84542eb9037cd295a",
        251084,
        "left",
        "link_right_nail.stl",
    ),
    _yubi_mesh(
        "left/link_controller.stl",
        "ff2feb49ce9348a289d1b336f9dfc523a88db6e569ea47a7ca78177a453a1206",
        6162384,
        "left",
        "link_controller_left.stl",
    ),
    _yubi_mesh(
        "left/link_housing.stl",
        "1e2e00243d65bd9a624a341f0d4323a2a45d0d4c425fd4c3075dcaf290eb1b31",
        1717384,
        "left",
        "link_housing_left.stl",
    ),
    _yubi_mesh(
        "right/link_controller.stl",
        "f05d4c84aa0aca2ad647b9c3fb8772753bb646a54e4c1054bc8210dc019a47e1",
        6162884,
        "right",
        "link_controller_right.stl",
    ),
    _yubi_mesh(
        "right/link_housing.stl",
        "fec06aa0637d138d20e325714cfc1cc531927706d376bc8b9f1847a7a4196b4e",
        1251234,
        "right",
        "link_housing.stl",
    ),
)

YUBI_JAW: Final = GripperSpec(
    part_id=PartId("yubi-jaw-v2"),
    layout=bounded_layout(
        names=("left_finger",),
        units=(CoordinateUnit.RADIAN,),
        lower=(0.0,),
        upper=(0.785398,),
        observations=(EncoderReadout("as5601_usb_serial"),),
        actuations=(Passive("handheld jaw has no commanded actuation path"),),
    ),
    travel_m=(0.0, 0.100083349),
    mimic_joints=(
        MimicJoint("right_finger", of="left_finger", multiplier=-1.0),
        MimicJoint("right_nail", of="left_finger", multiplier=1.0),
        MimicJoint("left_nail", of="left_finger", multiplier=-1.0),
        MimicJoint("right_connector", of="left_finger", multiplier=-1.0),
        MimicJoint("left_connector", of="left_finger", multiplier=1.0),
    ),
    gap_curve=Curve1D(
        (
            Knot(0.000000000, 0.000000000),
            Knot(0.078539816, 0.010457629),
            Knot(0.157079633, 0.021072297),
            Knot(0.235619449, 0.031672278),
            Knot(0.314159265, 0.042192221),
            Knot(0.392699082, 0.052567267),
            Knot(0.471238898, 0.062733450),
            Knot(0.549778714, 0.072628091),
            Knot(0.628318531, 0.082190189),
            Knot(0.706858347, 0.091360788),
            Knot(0.785398000, 0.100083349),
        )
    ),
    assets=(YUBI_HANDS_URDF,),
)

YUBI_MODULE: Final = Module(
    module_id=ModuleId("yubi"),
    label="YUBI handheld jaws",
    description=YUBI_HANDS_URDF,
    sites=(
        BodySite("left_hand", ComponentId("left_jaw"), "quest_left_controller"),
        BodySite("right_hand", ComponentId("right_jaw"), "quest_right_controller"),
    ),
    components=(
        body_component("left_jaw", YUBI_JAW, RootMount("left_hand_root")),
        body_component("right_jaw", YUBI_JAW, RootMount("right_hand_root")),
    ),
)


def yubi_hand(
    rig: str, side: Literal["left", "right"], hands: PackagedAsset, jaw: GripperSpec
) -> Module:
    """One hand of a YUBI rig as a tool for a robot's wrist: its jaw, housing and wrist camera,
    without the Quest controller a person tracks it by.

    It is cut at the hand's root link, which the rig hangs from a free joint: a tool is where
    its robot puts it. The jaw stays the handheld's, spring-loaded with an encoder: nothing
    drives it, so the module declares no actuation.
    """
    return Module(
        module_id=ModuleId(f"{rig}-{side}-hand"),
        label=f"{rig.replace('yubi', 'YUBI').replace('-', ' ')} {side} hand",
        description=Subtree(
            hands, below=AtLink(f"{side}_hand_root"), without=(f"{side}_controller",)
        ),
        plug=InterfaceId("yubi-palm"),
        components=(body_component("jaw", jaw, RootMount(f"{side}_hand_root_mount")),),
    )


YUBI_LEFT_HAND: Final = yubi_hand("yubi", "left", YUBI_HANDS_URDF, YUBI_JAW)
YUBI_RIGHT_HAND: Final = yubi_hand("yubi", "right", YUBI_HANDS_URDF, YUBI_JAW)


_TOUCH_PLUS_PROVENANCE: Final = (
    "ICP (RMS 0.69 mm) of the {side}_controller_link CAD mesh against Meta's "
    "webxr-input-profiles assets@1.0 meta-quest-touch-plus/{side}.glb, defined in grip space"
)

#: The Touch Plus WebXR/OpenXR grip space in each controller link (``controller_link_from_grip``).
YUBI_TRACKING: Final = (
    TrackedDevice(
        side="left",
        device="meta-quest-touch-plus",
        space="openxr-grip",
        frame="left_controller_link",
        translation_m=(-0.018771, -0.002003, -0.019933),
        rotation_xyzw=(0.664879, -0.635962, -0.281326, 0.272661),
        provenance=_TOUCH_PLUS_PROVENANCE.format(side="left"),
    ),
    TrackedDevice(
        side="right",
        device="meta-quest-touch-plus",
        space="openxr-grip",
        frame="right_controller_link",
        translation_m=(-0.021116, 0.001244, -0.021668),
        rotation_xyzw=(-0.645548, 0.666414, 0.250385, -0.276528),
        provenance=_TOUCH_PLUS_PROVENANCE.format(side="right"),
    ),
)


def _camera(name: str, frame: str, device: str, camera: str) -> RecordedCamera:
    return RecordedCamera(
        name=name,
        frame=frame,
        video=DeviceStream(f"/{device}/{camera}/compressed"),
        calibration=DeviceStream(f"/{device}/{camera}/camera_info"),
    )


#: A pod's cameras as its seal records them (sx-seal: the Quest's head pair, each hand's
#: ``camera0``), named as floor reviewers read them. They are bindings, not cameras of the
#: body: the wrist cameras' model, optics and mount are unmeasured, and the head pair is the
#: Quest's, which neither hand rig's description contains. Each episode carries its own
#: measured calibration on the calibration stream.
POD_CAMERAS: Final = (
    _camera("head_left", "quest3s_left_camera_optical", "quest3s", "head_left/camera"),
    _camera("head_right", "quest3s_right_camera_optical", "quest3s", "head_right/camera"),
    _camera("left_wrist", "left_hand_cam_optical", "gripper", "left/camera0"),
    _camera("right_wrist", "right_hand_cam_optical", "gripper", "right/camera0"),
)


def pod_hands(left_link: str, right_link: str) -> tuple[RecordedPose, ...]:
    """Each Quest controller's pose, world-from-``<side>`` controller link. The headset's own
    pose (``/quest3s/head_pose``) is bound to nothing: neither hand rig's description has a
    head, so it stays evidence until a revision composes the headset (a new id and delivery
    URDF, which waits for the pods' shadow release)."""
    return (
        RecordedPose("left_hand", DeviceStream("/quest3s/left_controller_pose"), left_link),
        RecordedPose("right_hand", DeviceStream("/quest3s/right_controller_pose"), right_link),
    )


YUBI_SPEC: Final = EmbodimentDefinition(
    collection=CollectionSetup(
        method=CollectionMethod.UMI,
        description="Handheld grippers for demonstrations with wrist video and jaw sensing.",
        devices=(
            CollectionDevice(
                CollectionDeviceKind.CAMERA,
                "UVC wrist camera",
                2,
                "Left and right gripper",
                "Wrist video. Exact camera model and lens are not documented; optics and mounts "
                "must be measured for each unit.",
                capture_source("experience/data-factory/pod/src/capture.rs"),
            ),
            CollectionDevice(
                CollectionDeviceKind.ENCODER,
                "AS5601 magnetic encoder",
                2,
                "Left and right jaw",
                "Jaw angle over USB serial. Zero and jaw-aperture calibration are per unit.",
                capture_source("experience/data-factory/pod/src/capture.rs"),
            ),
            CollectionDevice(
                CollectionDeviceKind.TRACKING,
                "Quest headset and controllers",
                1,
                "Operator head and hands",
                "Head and hand tracking. Headset model and available "
                "video streams depend on the installation.",
                capture_source("experience/data-factory/docs/COLLECTING-YUBI-DATA.md"),
            ),
        ),
        notes=(
            "Camera calibration and mounting transforms are incomplete in the hardware registry.",
        ),
    ),
    name=EmbodimentName("yubi"),
    label="YUBI bimanual handheld capture rig",
    kind=EmbodimentKind.CAPTURE_RIG,
    # The root is the recording's room, which the Quest converter writes x right, y ahead, z up
    # (sxd umico quest.py); the floating hands are placed in it.
    front=Direction.POS_Y,
    lineage=Lineage(family="yubi", revision="description7-sx1"),
    build=Build.of(YUBI_MODULE),
    extra_assets=(YUBI_HANDS_URDF, *YUBI_MESHES),
    hand_tools=(("left_jaw", YUBI_LEFT_HAND), ("right_jaw", YUBI_RIGHT_HAND)),
    operator_mounts=(
        OperatorMount(
            OperatorSite.LEFT_HAND,
            "left_hand_root",
            "quest_left_controller",
        ),
        OperatorMount(
            OperatorSite.RIGHT_HAND,
            "right_hand_root",
            "quest_right_controller",
        ),
    ),
    # Both hands are in every frame beside the robot, so each is drawn lighter.
    viewing=Viewing(tracking=YUBI_TRACKING, triangle_budget=60_000),
    # A YUBI pod's seal records each Quest controller's pose and each jaw's opening in metres
    # (sx-seal's process/gripper.rs applies the encoder law before it writes).
    recorded_streams=RecordedStreams(
        poses=pod_hands("quest_left_controller", "quest_right_controller"),
        coordinates=(
            RecordedCoordinate(
                "left_jaw", DeviceStream("/gripper/left/magnetic_encoder"), Measurand.JAW_APERTURE_M
            ),
            RecordedCoordinate(
                "right_jaw",
                DeviceStream("/gripper/right/magnetic_encoder"),
                Measurand.JAW_APERTURE_M,
            ),
        ),
        cameras=POD_CAMERAS,
    ),
)
