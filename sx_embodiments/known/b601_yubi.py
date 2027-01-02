"""Bimanual B601-DM with motor-driven YUBI jaws on two independent CAN buses.

The reference URDF carries the fitted arm geometry and base placement. The jaw
coordinate is opening in motor radians from closed. Its linkage and finger
offsets live in the URDF, while encoder stops belong to the physical instance.
"""

from dataclasses import replace
from typing import Final

from sx_contracts import ComponentId

from ..assembly import Pose, Subtree
from ..assets import AssetFormat, AssetProvenance, AssetRole, packaged_asset
from ..compose import (
    Direction,
    EmbodimentDefinition,
    MountedOn,
    RootMount,
    body_component,
    sensor_component,
)
from ..identity import EmbodimentKind, EmbodimentName, Lineage, PartId
from ..layout import (
    ActuatorBinding,
    ActuatorBus,
    ActuatorFeedback,
    ActuatorModel,
    Bounds,
    CoordinateUnit,
    JointLayout,
)
from ..mechanical import Build, InterfaceId, Module, ModuleId, Slot, Socket
from ..parts import (
    CameraModality,
    CameraOptics,
    CameraOpticsAuthority,
    CameraSpec,
    FactSource,
    GripperSpec,
    Limb,
    MimicJoint,
    SensorModel,
)
from ..sites import BodySite
from ._authoring import bounded_layout
from .b601 import B601_ARM

_NAME: Final = "bimanual-b601-yubi"
_LABEL: Final = "Bimanual B601 with YUBI grippers"
_DESCRIPTION: Final = packaged_asset(
    relpath="b601_yubi/b601_station.urdf",
    sha256="c3ef50038b5aabeedf13979e113bf274e92eaa2b21d0d20c49d36acc04e9b17b",
    size_bytes=68214,
    format=AssetFormat.URDF,
    role=AssetRole.DESCRIPTION,
    provenance=AssetProvenance(
        repository="https://github.com/Sentient-X/embodiments",
        revision="sha256:994402c0712e8164ef68749078f38e50675d92959b680dc17df1dbb8c8a9855d",
        path="assets/b601_yubi/b601_station.urdf",
        license_id="CERN-OHL-W-2.0 AND LicenseRef-Sentient-Proprietary",
        generator="Relative meshes, optical frames and arm TOML limits",
    ),
    media_type="application/xml",
)

# The station's configured travel is narrower than the bare B601 arm.
_ARM = replace(
    B601_ARM,
    part_id=PartId("b601-yubi-arm"),
    layout=JointLayout(
        tuple(
            replace(axis, bounds=Bounds(lo, hi))
            for axis, lo, hi in zip(
                B601_ARM.layout.axes,
                (-2.618, -3.10, -3.10, -1.83, -1.53, -1.53),
                (2.618, 0.0, 0.0, 1.53, 1.53, 1.53),
                strict=True,
            )
        )
    ),
)
_JAW = GripperSpec(
    part_id=PartId("b601-yubi-jaw"),
    layout=bounded_layout(
        names=("joint7",),
        units=(CoordinateUnit.RADIAN,),
        lower=(0.0,),
        upper=(0.394269878,),
        actuators=(
            ActuatorBinding(
                model=ActuatorModel.DAMIAO_DM4310, bus=ActuatorBus.DAMIAO_CAN, bus_id=7, sign=-1
            ),
        ),
        observations=(ActuatorFeedback(),),
    ),
    mimic_joints=tuple(
        MimicJoint(name, of="joint7", multiplier=sign * 1.66666667)
        for name, sign in (
            ("left_finger", 1),
            ("right_finger", -1),
            ("left_connector", 1),
            ("right_connector", -1),
            ("left_nail", -1),
            ("right_nail", 1),
        )
    ),
)

# Both streams use the right lens as their reference. No left-unit fit is implied.
_WRIST = CameraSpec(
    part_id=PartId("b601-yubi-wrist"),
    model=SensorModel("sunplusit_32e4_0234"),
    modality=CameraModality.RGB,
    fps=30.0,
    optics=CameraOptics(
        width=640,
        height=480,
        image_from_camera=(215.58823, 0.0, 323.32414, 0.0, 215.46076, 229.71447, 0.0, 0.0, 1.0),
        distortion_model="equidistant",
        distortion_coefficients=(-0.04091516, -0.00272698, -0.00191547, 0.00030853),
        authority=CameraOpticsAuthority.REFERENCE_UNIT,
        source=FactSource(
            repository="urn:sx:umi-b601",
            revision="bb60bdac9b0a7f4d090362c6d036af22182d84f9",
            path="config/calibration/wrist_camera_313438303307f4a94530ffffffffffff.json",
        ),
    ),
)
# The adapter must rectify CAM_A with all 14 factory coefficients into this same K.
# The raw image cannot be represented by an eight-term rational lens.
_TOP = CameraSpec(
    part_id=PartId("b601-oak-color"),
    model=SensorModel("oak_cam_a_rectified"),
    modality=CameraModality.RGB,
    fps=10.0,
    optics=CameraOptics(
        width=1280,
        height=800,
        image_from_camera=(
            570.4425048828125,
            0.0,
            645.830078125,
            0.0,
            570.1734619140625,
            386.93585205078125,
            0.0,
            0.0,
            1.0,
        ),
        distortion_model="none",
        distortion_coefficients=(),
        authority=CameraOpticsAuthority.REFERENCE_UNIT,
        source=FactSource(
            repository="urn:sx:umi-b601",
            revision="sha256:a06413c2839e739ddfe225e9da375c86e15eaf33b034cb66a924eea6115eb4ea",
            path="runs/kincal-20261230/top0/top-lens.json",
        ),
    ),
)


def _flange(side: str, pose: Pose) -> Socket:
    interface = InterfaceId("seeed-b601-flange")
    jaw = f"{side}_gripper"
    return Socket(
        f"{side}_flange",
        interface,
        f"{side}_link6",
        pose,
        carrier=f"{side}_arm",
        fitted=Module(
            module_id=ModuleId(f"{_NAME}-{side}-gripper"),
            label=f"{_LABEL} {side} gripper",
            description=Subtree(_DESCRIPTION, below=f"{side}_yubi_mount"),
            plug=interface,
            components=(
                body_component(jaw, _JAW, RootMount(f"{side}_yubi_base_link")),
                sensor_component(
                    f"{side}_wrist_camera", _WRIST, MountedOn(jaw, f"{side}_hand_cam_optical")
                ),
            ),
            sites=(BodySite(f"{side}_hand", ComponentId(jaw), f"{side}_gripper_tip"),),
        ),
    )


_MODULE = Module(
    module_id=ModuleId(_NAME),
    label=_LABEL,
    description=_DESCRIPTION,
    components=(
        body_component("left_arm", _ARM, RootMount("left_base_link"), limb=Limb.ARM),
        Slot("left_flange"),
        body_component("right_arm", _ARM, RootMount("right_base_link"), limb=Limb.ARM),
        Slot("right_flange"),
        sensor_component("top_camera", _TOP, RootMount("top_camera")),
    ),
    sockets=(
        _flange(
            "left",
            Pose(
                (-0.000422168456, -0.00216403432, 0.0901946615),
                (-0.00684501529, -1.55974467, -3.1235051),
            ),
        ),
        _flange(
            "right",
            Pose(
                (0.000728830986, 0.00197845281, 0.0908461783),
                (-0.0890279066, -1.54311299, -3.08927729),
            ),
        ),
    ),
    sites=tuple(
        BodySite(f"{side}_elbow", ComponentId(f"{side}_arm"), f"{side}_link3")
        for side in ("left", "right")
    ),
)
BIMANUAL_B601_YUBI_SPEC: Final = EmbodimentDefinition(
    name=EmbodimentName(_NAME),
    label=_LABEL,
    kind=EmbodimentKind.ROBOT,
    lineage=Lineage(family="rebot-b601", variant="dm-bimanual-yubi"),
    build=Build.of(_MODULE),
    extra_assets=(_DESCRIPTION,),
    front=Direction.POS_X,
)
