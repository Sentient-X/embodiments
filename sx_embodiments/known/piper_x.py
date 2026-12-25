"""AgileX PiPER X, and two of them facing across a table with wrist and overhead cameras.

The PiPER X is not the PiPER: its wrist is arranged differently, its forearm offset and its
joint 4 to 6 ranges differ, and AgileX describes it in ``agx_arm_urdf``. Joint limits are that
description's. Its gripper's ``gripper`` joint is the aperture itself, each finger following at
half of it.

``bimanual-piperx`` is a nominal layout. Both bases face +x at their joint zeros and the arms
face each other with joint 1 at about -90 (left) and +90 degrees (right). The camera seats are
rounded installation defaults, since no drawing of the brackets exists, which is what holds the
body in development. One built cell's measured bases, camera mounts and joint zeros are
calibration, in ``docs/calibration/bimanual-piperx``.
"""

import math
from typing import Final

from ..assembly import INSPECTION_NOTE, Pose
from ..assets import AssetFormat, AssetProvenance, AssetRole, packaged_asset
from ..compose import (
    Direction,
    EmbodimentDefinition,
    MountedOn,
    RootMount,
    body_component,
)
from ..identity import EmbodimentKind, EmbodimentName, Lineage, PartId
from ..layout import CoordinateUnit
from ..mechanical import Build, InterfaceId, Mate, Module, ModuleId, Placed, Socket
from ..parts import (
    CameraModality,
    CameraOptics,
    CameraOpticsAuthority,
    CameraSpec,
    ChainSpec,
    FactSource,
    GripperSpec,
    Limb,
    MimicJoint,
    SensorModel,
)
from ._authoring import bounded_layout
from .luxonis import OAK_D_PRO_W, oak_d_pro_w_module
from .realsense import realsense_module

PIPER_X_URDF: Final = packaged_asset(
    relpath="official/agilex_piper_x/piper_x_with_gripper.urdf",
    sha256="0930e47a69444c37d34a6f3ce241f7b7609d2aa354b80fbd768b877b03c3dfc8",
    size_bytes=9563,
    format=AssetFormat.URDF,
    role=AssetRole.DESCRIPTION,
    provenance=AssetProvenance(
        repository="https://github.com/agilexrobotics/agx_arm_urdf",
        revision="680fa925cd00db7e2628563d2edc5540963045de",
        path="piper_x/urdf/piper_x_with_gripper_description.xacro",
        license_id="MIT",
        generator="sx-embodiments/tools/compose_piper_x_urdf.py",
    ),
    media_type="application/xml",
)
BIMANUAL_PIPER_X_URDF: Final = packaged_asset(
    relpath="official/agilex_piper_x/bimanual_piper_x.urdf",
    sha256="cec8040a7eec36a99f20e2eee46e29669ca5e8ea5e9f947751288b66ec89d649",
    size_bytes=28240,
    format=AssetFormat.URDF,
    role=AssetRole.DESCRIPTION,
    provenance=AssetProvenance(
        repository="https://github.com/agilexrobotics/agx_arm_urdf",
        revision="680fa925cd00db7e2628563d2edc5540963045de",
        path="piper_x/urdf/piper_x_with_gripper_description.xacro",
        license_id="MIT",
        generator="sx-embodiments/tools/compose_registered_urdfs.py",
    ),
    media_type="application/xml",
)

PIPER_X_ARM: Final = ChainSpec(
    part_id=PartId("piper-x-arm"),
    layout=bounded_layout(
        names=("joint1", "joint2", "joint3", "joint4", "joint5", "joint6"),
        units=(CoordinateUnit.RADIAN,) * 6,
        lower=(-2.6179938, 0.0, -2.9670597, -1.553343, -1.553343, -2.9670597),
        upper=(2.6179938, 3.1415926, 0.0, 1.553343, 1.553343, 2.9670597),
    ),
    home=(0.0,) * 6,
)

PIPER_X_GRIPPER: Final = GripperSpec(
    part_id=PartId("agx-gripper"),
    layout=bounded_layout(
        names=("gripper",), units=(CoordinateUnit.METER,), lower=(0.0,), upper=(0.1,)
    ),
    travel_m=(0.0, 0.1),
    mimic_joints=(
        MimicJoint("gripper_joint1", of="gripper", multiplier=0.5),
        MimicJoint("gripper_joint2", of="gripper", multiplier=-0.5),
    ),
)

#: The D405's screw on the centreline of the gripper's camera side, looking down past the
#: fingers: 74 degrees of pitch from the gripper base's x. The lens is 9 mm beside the screw.
#: Rounded from the built brackets, not from a drawing.
_WRIST_SEAT: Final = Pose((-0.055, 0.0, 0.056), (0.0, math.radians(-74.0), 0.0))

PIPER_X_MODULE: Final = Module(
    module_id=ModuleId("piper-x"),
    label="AgileX PiPER X arm with its gripper",
    description=PIPER_X_URDF,
    components=(
        body_component("arm", PIPER_X_ARM, RootMount("base_link"), limb=Limb.ARM),
        body_component("gripper", PIPER_X_GRIPPER, MountedOn("arm", "gripper_base")),
    ),
    sockets=(
        Socket(
            "wrist_camera", InterfaceId("unc-1-4-20"), "gripper_base", _WRIST_SEAT, carrier="arm"
        ),
    ),
)

_LENSES: Final = FactSource(
    repository="https://github.com/Sentient-X/embodiments",
    revision="sha256:1596aba89e8da6e17ce3de3c60323fc279ad8567f1d92cae2aac14a1336fcd29",
    path="docs/calibration/bimanual-piperx/lenses.json",
)

#: One D405's colour stream at 1280 x 720, fitted to 40 ChArUco views.
D405_COLOR: Final = CameraSpec(
    part_id=PartId("realsense-d405-color"),
    model=SensorModel("realsense_d405"),
    modality=CameraModality.RGB,
    fps=15.0,
    optics=CameraOptics(
        width=1280,
        height=720,
        image_from_camera=(
            654.8643381584263,
            0.0,
            628.7558803503562,
            0.0,
            654.6431577514394,
            366.32692776459567,
            0.0,
            0.0,
            1.0,
        ),
        distortion_model="plumb_bob",
        distortion_coefficients=(
            -0.050592255264601003,
            0.06070064598891428,
            -0.00033024990883561176,
            0.0010130732499153351,
            0.0,
        ),
        authority=CameraOpticsAuthority.REFERENCE_UNIT,
        source=_LENSES,
    ),
)

#: One OAK-D Pro W's colour stream at 1280 x 800, from its factory calibration.
OAK_D_PRO_W_COLOR: Final = CameraSpec(
    part_id=PartId("oak-d-pro-w-color"),
    model=OAK_D_PRO_W,
    modality=CameraModality.RGB,
    fps=5.0,
    optics=CameraOptics(
        width=1280,
        height=800,
        image_from_camera=(
            570.7130279672788,
            0.0,
            646.0704883436929,
            0.0,
            570.4271258581321,
            386.8363801737086,
            0.0,
            0.0,
            1.0,
        ),
        distortion_model="rational_polynomial",
        distortion_coefficients=(
            0.363798796862437,
            -0.06601956707439978,
            -0.00023105755724190196,
            3.840912948632432e-05,
            -0.0029073643824616786,
            0.7022201791033735,
            -0.03476797945383111,
            -0.016638679253793955,
        ),
        authority=CameraOpticsAuthority.REFERENCE_UNIT,
        source=_LENSES,
    ),
)

_WRIST_CAMERA: Final = realsense_module("d405", {"color": D405_COLOR})

BIMANUAL_PIPER_X_BUILD: Final = Build(
    robot="bimanual_piper_x",
    root="cell_origin",
    note=INSPECTION_NOTE,
    placed=(
        Placed("left", PIPER_X_MODULE, Pose((0.0, 0.4, 0.0))),
        Placed("right", PIPER_X_MODULE, Pose((0.0, -0.4, 0.0))),
        # Looking straight down, the top of the picture toward +x.
        Placed(
            "overhead_camera",
            oak_d_pro_w_module(OAK_D_PRO_W_COLOR),
            Pose((-0.07, -0.05, 0.83), (0.0, math.pi / 2, 0.0)),
        ),
    ),
    mates=(
        Mate("left_wrist_camera", _WRIST_CAMERA, "left", "wrist_camera"),
        Mate("right_wrist_camera", _WRIST_CAMERA, "right", "wrist_camera"),
    ),
)

BIMANUAL_PIPER_X_SPEC: Final = EmbodimentDefinition(
    name=EmbodimentName("bimanual-piperx"),
    label="Bimanual AgileX PiPER X with wrist and overhead cameras",
    kind=EmbodimentKind.ROBOT,
    front=Direction.POS_X,
    lineage=Lineage(family="piper-x", variant="bimanual"),
    build=BIMANUAL_PIPER_X_BUILD,
    extra_assets=(BIMANUAL_PIPER_X_URDF,),
)
