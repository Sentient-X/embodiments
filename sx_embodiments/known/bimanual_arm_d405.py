"""Sentient Bimanual Arm with D405 wrists and a fixed D435.

Reference geometry from the commissioned mirrored-J4 description. The unit's
drive zeros, Exo map and guidance stay in its assignment. The torso is present
in state order but uncommissioned. Do not inherit the static body's ready pose
or tool-point qualification.
"""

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
    CoordinateUnit,
    DirectDrive,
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
from .static_upper_body import STATIC_UPPER_BODY_SPEC, STATIC_UPPER_BODY_TORSO, upper_body_arm

_NAME: Final = "sentient-bimanual-arm-d405"
_LABEL: Final = "Sentient Bimanual Arm"

_DESCRIPTION: Final = packaged_asset(
    relpath="sentient_bimanual_arm_d405/sentient_bimanual_arm_d405.urdf",
    sha256="f65ecbbc16b93b4c77d9aa0b5997bea065c97d1e555642bf2b413bdcf9012e27",
    size_bytes=155985,
    format=AssetFormat.URDF,
    role=AssetRole.DESCRIPTION,
    provenance=AssetProvenance(
        repository="https://github.com/Sentient-X/embodiments",
        revision="fb2c31c03f44983e2a8913f36f76076fd99ac430b3bcbf2fcb7e279c53a5bf9e",
        path="body.urdf",
        license_id="Apache-2.0 AND LicenseRef-Sentient-Proprietary",
    ),
    media_type="application/xml",
)


def _jaw(side: str, bus_id: int, reduction: float) -> GripperSpec:
    joint = f"{side}_gripper_joint1"
    return GripperSpec(
        part_id=PartId(f"{_NAME}-{side}-gripper"),
        layout=bounded_layout(
            names=(joint,),
            units=(CoordinateUnit.METER,),
            lower=(0.0,),
            upper=(0.05,),
            actuations=(
                DirectDrive(
                    ActuatorBinding(
                        model=ActuatorModel.DAMIAO_DM4310,
                        bus=ActuatorBus.DAMIAO_CAN,
                        bus_id=bus_id,
                        sign=-1,
                        reduction=reduction,
                    )
                ),
            ),
            observations=(ActuatorFeedback(),),
        ),
        travel_m=(0.0, 0.1),
        # The commissioned TCP, in the gripper's own frame, which its seat holds 159.71 mm
        # forward of the wrist: seated, it lies ahead of the wrist and approach points out.
        grasp_centre_m=(-0.08860901, 0.0, 0.0),
        mimic_joints=(MimicJoint(f"{side}_gripper_joint2", joint, 1.0),),
    )


def _flange(side: str, bus_id: int, reduction: float) -> Socket:
    """One wrist flange with its gripper fitted. The D405 stands on the wrist, not on the
    gripper, so it stays when the gripper is changed."""
    seat = f"{side}_wrist_roll_link_to_{side}"
    interface = InterfaceId("sentient-d405-arm-flange")
    return Socket(
        f"{side}_flange",
        interface,
        f"{side}_wrist_roll_link",
        Pose((0.15971, 0.0, 0.0)),
        carrier=f"{side}_arm",
        fitted=Module(
            module_id=ModuleId(f"{_NAME}-{side}-gripper"),
            label=f"{_LABEL} {side} gripper",
            description=Subtree(_DESCRIPTION, below=seat),
            plug=interface,
            components=(
                body_component(
                    f"{side}_gripper", _jaw(side, bus_id, reduction), RootMount(f"{seat}_mount")
                ),
            ),
            sites=(
                BodySite(f"{side}_hand", ComponentId(f"{side}_gripper"), f"{side}_gripper_tcp"),
            ),
        ),
    )


def _camera(
    model: str, revision: str, intrinsics: tuple[float, ...], distortion: tuple[float, ...]
) -> CameraSpec:
    return CameraSpec(
        part_id=PartId(f"{_NAME}-{model}-{revision}"),
        model=SensorModel(model),
        modality=CameraModality.RGB,
        fps=30.0,
        optics=CameraOptics(
            width=640,
            height=480,
            image_from_camera=intrinsics,
            distortion_model="plumb_bob" if distortion else "none",
            distortion_coefficients=distortion,
            authority=CameraOpticsAuthority.REFERENCE_UNIT,
            source=FactSource(repository="urn:sx:calibration", revision=revision, path="color"),
        ),
    )


_MODULE: Final = Module(
    module_id=ModuleId(_NAME),
    label=_LABEL,
    description=_DESCRIPTION,
    components=(
        body_component("torso", STATIC_UPPER_BODY_TORSO, RootMount("base_link"), limb=Limb.TORSO),
        body_component(
            "left_arm",
            upper_body_arm(
                "left",
                family=_NAME,
                ids=(24, 3, 26, 27, 28, 29, 30),
                lower=(
                    -2.686732280460822,
                    -0.39787879765621387,
                    -5.326161593041885,
                    -2.9753185320820936,
                    -6.839856565194171,
                    -2.4172198544670795,
                    -2.9900507061526307,
                ),
                upper=(
                    2.845807583733883,
                    1.0919737544823374,
                    2.5893910741911568,
                    0.029182879377431803,
                    1.8707560845349818,
                    2.1517127769512463,
                    3.240774723467126,
                ),
                home=(
                    -0.04406042572671076,
                    -0.10986495765621385,
                    -0.2031357289997704,
                    0.0,
                    -0.013160906385900617,
                    0.023651435683222255,
                    2.08991368542198,
                ),
            ),
            MountedOn("torso", "left_shoulder_mount_link"),
            limb=Limb.ARM,
        ),
        body_component(
            "right_arm",
            upper_body_arm(
                "right",
                family=_NAME,
                ids=(9, 16, 17, 18, 19, 20, 21),
                lower=(
                    -2.8450446326390484,
                    -1.2320382707659423,
                    -2.339208056763562,
                    -0.029182879377431803,
                    -6.080338750286106,
                    -2.134546464393073,
                    -3.120896818916802,
                ),
                upper=(
                    3.191424429694056,
                    0.3327142662047766,
                    2.8416113527122917,
                    2.966544594491493,
                    1.3553826199740602,
                    2.430189936003663,
                    3.1099286107029545,
                ),
                home=(
                    0.06885633630884236,
                    -0.02193484397650103,
                    0.08182650492103427,
                    0.0,
                    -0.0707637140459294,
                    0.12130918525978507,
                    -2.473678138620878,
                ),
            ),
            MountedOn("torso", "right_shoulder_mount_link"),
            limb=Limb.ARM,
        ),
        Slot("left_flange"),
        Slot("right_flange"),
        sensor_component(
            "left_wrist_camera",
            _camera(
                "realsense_d405",
                "3398aebabe99c27010c8624f7475a4c24d7d932d1cd0ee5af18c088a82e4782c",
                (
                    388.218200683594,
                    0.0,
                    325.453308105469,
                    0.0,
                    387.233245849609,
                    237.898147583008,
                    0.0,
                    0.0,
                    1.0,
                ),
                (
                    -0.05450737678235943,
                    0.06415780081905806,
                    -0.0009658276112619818,
                    -6.011855312682175e-05,
                    -0.021012404641225682,
                ),
            ),
            MountedOn("left_arm", "left_wrist_camera_color_optical_frame"),
        ),
        sensor_component(
            "right_wrist_camera",
            _camera(
                "realsense_d405",
                "19693196e7f6eac073570e3f7a76f620569bc28d412ce30a4851d5e843ed816a",
                (
                    391.681213378906,
                    0.0,
                    327.865356445312,
                    0.0,
                    390.663452148438,
                    235.445251464844,
                    0.0,
                    0.0,
                    1.0,
                ),
                (
                    -0.05496302328376201,
                    0.06210975216486383,
                    0.00014988980416686618,
                    0.00034899688501032963,
                    -0.021310042412171208,
                ),
            ),
            MountedOn("right_arm", "right_wrist_camera_color_optical_frame"),
        ),
        sensor_component(
            "top_camera",
            _camera(
                "realsense_d435",
                "718947271551f13ef6f162c27c4e31621e22537085b949c06a22ba5b8aee4b52",
                (
                    607.1118774414062,
                    0.0,
                    324.6209716796875,
                    0.0,
                    606.9320678710938,
                    245.4731903076172,
                    0.0,
                    0.0,
                    1.0,
                ),
                (),
            ),
            RootMount("external_overhead_d435_optical"),
        ),
    ),
    sockets=(
        _flange("left", 7, 114.22140836715698),
        _flange("right", 8, 114.24429893493652),
    ),
    sites=(
        BodySite("left_wrist", ComponentId("left_arm"), "left_wrist_roll_link"),
        BodySite("right_wrist", ComponentId("right_arm"), "right_wrist_roll_link"),
        BodySite("left_elbow", ComponentId("left_arm"), "left_elbow_pitch_link"),
        BodySite("right_elbow", ComponentId("right_arm"), "right_elbow_pitch_link"),
        BodySite("chest", ComponentId("torso"), "chest_link"),
    ),
)

BIMANUAL_ARM_D405_SPEC: Final = EmbodimentDefinition(
    name=EmbodimentName(_NAME),
    label=_LABEL,
    kind=EmbodimentKind.ROBOT,
    front=Direction.POS_X,
    lineage=Lineage(family="sentient-bimanual-arm", variant="d405"),
    build=Build.of(_MODULE),
    extra_assets=(_DESCRIPTION,),
    base_mount=STATIC_UPPER_BODY_SPEC.base_mount,
)
