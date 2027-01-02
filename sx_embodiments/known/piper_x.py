"""AgileX PiPER X, and two of them facing across a table with wrist and overhead cameras.

The PiPER X is not the PiPER: its wrist is arranged differently, its forearm offset and its
joint 4 to 6 ranges differ, and AgileX describes it in ``agx_arm_urdf``. Joint limits are that
description's. The arm offers its tool flange; AgileX's gripper is what is fitted there, and its
``gripper`` joint is the aperture itself, each finger following at half of it.

``bimanual-piperx`` is a nominal layout. Both bases face +x at their joint zeros and the arms
face each other with joint 1 at about -90 (left) and +90 degrees (right). A D405 rides on each
wrist and a D415 looks straight down at the table. The camera seats are rounded installation
defaults, since no drawing of the brackets exists, which is what holds the body in development.
One built cell's measured bases, camera mounts and lenses are calibration, in
``docs/calibration/bimanual-piperx``.
"""

import math
from typing import Final

from ..assembly import INSPECTION_NOTE, Pose, Subtree
from ..assets import AssetFormat, AssetProvenance, AssetRole, packaged_asset
from ..compose import Direction, EmbodimentDefinition, RootMount, body_component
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
    sha256="ecb0f2fbd0c297dbbf96fba2f9f90d92e53bac960051b6f58747a7e67ddb907f",
    size_bytes=30502,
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
    # The middle of the flat the two fingers meet on, the last 10 mm of each, along the mount
    # frame's approach (+z) axis, read off AgileX's finger solid; the tips reach 5 mm further.
    grasp_centre_m=(0.0, 0.0, 0.1375),
    mimic_joints=(
        MimicJoint("gripper_joint1", of="gripper", multiplier=0.5),
        MimicJoint("gripper_joint2", of="gripper", multiplier=-0.5),
    ),
)

#: The gripper AgileX ships fitted on the arm, with the flange ring it bolts through:
#: everything below ``flange_joint``.
PIPER_X_GRIPPER_MODULE: Final = Module(
    module_id=ModuleId("agx-gripper"),
    label="AgileX AGX gripper",
    description=Subtree(PIPER_X_URDF, below="flange_joint"),
    plug=InterfaceId("agilex-piper-x-flange"),
    components=(body_component("gripper", PIPER_X_GRIPPER, RootMount("flange_joint_mount")),),
)

#: The D405's screw behind the gripper on the wrist's own last link, so the camera stays when
#: the tool is changed, looking out past the fingers: 74 degrees of pitch from the flange.
#: Rounded from the two built brackets' measured lens poses, not from a drawing.
_WRIST_SEAT: Final = Pose((0.0, -0.053, 0.06), (0.0, math.radians(-74.0), math.pi / 2))

#: The arm as AgileX ships it, its flange fitted with the gripper.
PIPER_X_MODULE: Final = Module(
    module_id=ModuleId("piper-x"),
    label="AgileX PiPER X arm",
    description=PIPER_X_URDF,
    components=(body_component("arm", PIPER_X_ARM, RootMount("base_link"), limb=Limb.ARM),),
    sockets=(
        Socket(
            "flange",
            InterfaceId("agilex-piper-x-flange"),
            "link6",
            carrier="arm",
            fitted=PIPER_X_GRIPPER_MODULE,
        ),
        Socket("wrist_camera", InterfaceId("unc-1-4-20"), "link6", _WRIST_SEAT, carrier="arm"),
    ),
)


def _measured(calibration: str) -> FactSource:
    """One unit's lens calibration, by its id; the documents are in
    ``docs/calibration/bimanual-piperx/lenses.json``."""
    return FactSource(repository="urn:sx:calibration", revision=calibration, path="color")


#: One D405's colour stream at 1280 x 720, as the camera reports it from the factory.
D405_COLOR: Final = CameraSpec(
    part_id=PartId("realsense-d405-color"),
    model=SensorModel("realsense_d405"),
    modality=CameraModality.RGB,
    fps=15.0,
    optics=CameraOptics(
        width=1280,
        height=720,
        image_from_camera=(
            652.9169921875,
            0.0,
            627.770751953125,
            0.0,
            651.017333984375,
            366.230224609375,
            0.0,
            0.0,
            1.0,
        ),
        distortion_model="plumb_bob",
        distortion_coefficients=(
            -0.05082766339182854,
            0.05574805289506912,
            -6.0968877733103e-06,
            0.00036964041646569967,
            -0.01757265441119671,
        ),
        authority=CameraOpticsAuthority.REFERENCE_UNIT,
        source=_measured("a2fc60545a4dfb1d810d6687ef775d15809ab99ffab48bcd2faf84cff6b3c792"),
    ),
)

#: One D415's colour stream at 1280 x 720, as the camera reports it from the factory.
D415_COLOR: Final = CameraSpec(
    part_id=PartId("realsense-d415-color"),
    model=SensorModel("realsense_d415"),
    modality=CameraModality.RGB,
    fps=15.0,
    optics=CameraOptics(
        width=1280,
        height=720,
        image_from_camera=(
            908.6689453125,
            0.0,
            628.5462036132812,
            0.0,
            908.0550537109375,
            349.7356262207031,
            0.0,
            0.0,
            1.0,
        ),
        distortion_model="none",
        distortion_coefficients=(),
        authority=CameraOpticsAuthority.REFERENCE_UNIT,
        source=_measured("90f5266248ce5a32c99fefdd9d47413d101be2a863ccc50a99ed7533a31abf25"),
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
            realsense_module("d415", {"color": D415_COLOR}),
            Pose((-0.04, -0.115, 0.84), (0.0, math.pi / 2, 0.0)),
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
