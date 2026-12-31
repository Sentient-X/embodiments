"""Unitree G1 29-DOF humanoid without articulated hands."""

from typing import Final, Literal

from sx_contracts import ComponentId

from ..assembly import Pose, Subtree
from ..assets import AssetFormat, AssetProvenance, AssetRole, packaged_asset
from ..compose import Direction, EmbodimentDefinition, MountedOn, RootMount, body_component
from ..identity import EmbodimentId, EmbodimentKind, EmbodimentName, Lineage, PartId
from ..layout import CoordinateUnit
from ..mechanical import Build, InterfaceId, Module, ModuleId, Socket
from ..parts import ChainSpec, Limb
from ..sites import BodySite
from ._authoring import bounded_layout
from .sources import menagerie

UNITREE_G1_MJCF: Final = packaged_asset(
    relpath="menagerie/unitree_g1/g1.xml",
    sha256="3c2616550a31f33e84d3c80b8e913ac5618c8888019b0c9490dae93493e647f3",
    size_bytes=23446,
    format=AssetFormat.MJCF,
    role=AssetRole.DESCRIPTION,
    provenance=menagerie("unitree_g1/g1.xml", "BSD-3-Clause"),
    media_type="application/xml",
)
UNITREE_G1_URDF: Final = packaged_asset(
    relpath="official/unitree_g1/g1_29dof_rev_1_0.urdf",
    sha256="f751dbd8a0cdb653dc705cc8aaa36de6658054d0fb98faf18c0462a6707d20e5",
    size_bytes=33453,
    format=AssetFormat.URDF,
    role=AssetRole.DESCRIPTION,
    provenance=AssetProvenance(
        repository="https://github.com/unitreerobotics/unitree_ros",
        revision="d96d8f63ae17a7108d4f7229c00ef875ba7129c9",
        path="robots/g1_description/g1_29dof_rev_1_0.urdf",
        license_id="BSD-3-Clause",
    ),
    media_type="application/xml",
)


def _g1_leg(side: Literal["left", "right"]) -> ChainSpec:
    roll = (-0.5236, 2.9671) if side == "left" else (-2.9671, 0.5236)
    return ChainSpec(
        part_id=PartId(f"unitree-g1-{side}-leg"),
        layout=bounded_layout(
            names=tuple(
                f"{side}_{name}_joint"
                for name in (
                    "hip_pitch",
                    "hip_roll",
                    "hip_yaw",
                    "knee",
                    "ankle_pitch",
                    "ankle_roll",
                )
            ),
            units=(CoordinateUnit.RADIAN,) * 6,
            lower=(-2.5307, roll[0], -2.7576, -0.087267, -0.87267, -0.2618),
            upper=(2.8798, roll[1], 2.7576, 2.8798, 0.5236, 0.2618),
        ),
        home=(0.0,) * 6,
        assets=(UNITREE_G1_URDF, UNITREE_G1_MJCF) if side == "left" else (),
    )


def _g1_arm(side: Literal["left", "right"]) -> ChainSpec:
    shoulder_roll = (-1.5882, 2.2515) if side == "left" else (-2.2515, 1.5882)
    home_roll = 0.2 if side == "left" else -0.2
    return ChainSpec(
        part_id=PartId(f"unitree-g1-{side}-arm"),
        layout=bounded_layout(
            names=tuple(
                f"{side}_{name}_joint"
                for name in (
                    "shoulder_pitch",
                    "shoulder_roll",
                    "shoulder_yaw",
                    "elbow",
                    "wrist_roll",
                    "wrist_pitch",
                    "wrist_yaw",
                )
            ),
            units=(CoordinateUnit.RADIAN,) * 7,
            lower=(
                -3.0892,
                shoulder_roll[0],
                -2.618,
                -1.0472,
                -1.97222,
                -1.61443,
                -1.61443,
            ),
            upper=(
                2.6704,
                shoulder_roll[1],
                2.618,
                2.0944,
                1.97222,
                1.61443,
                1.61443,
            ),
        ),
        home=(0.2, home_roll, 0.0, 1.28, 0.0, 0.0, 0.0),
    )


UNITREE_G1_LEFT_LEG: Final = _g1_leg("left")
UNITREE_G1_RIGHT_LEG: Final = _g1_leg("right")
UNITREE_G1_TORSO: Final = ChainSpec(
    part_id=PartId("unitree-g1-torso"),
    layout=bounded_layout(
        names=("waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"),
        units=(CoordinateUnit.RADIAN,) * 3,
        lower=(-2.618, -0.52, -0.52),
        upper=(2.618, 0.52, 0.52),
    ),
    home=(0.0, 0.0, 0.0),
)
UNITREE_G1_LEFT_ARM: Final = _g1_arm("left")
UNITREE_G1_RIGHT_ARM: Final = _g1_arm("right")

_WRIST: Final = InterfaceId("unitree-g1-wrist")


def _rubber_hand(side: Literal["left", "right"]) -> Module:
    """The fixed rubber hand Unitree ships on the wrist; nothing in it moves."""
    return Module(
        module_id=ModuleId(f"unitree-g1-{side}-rubber-hand"),
        label=f"Unitree G1 {side} rubber hand",
        description=Subtree(UNITREE_G1_URDF, below=f"{side}_hand_palm_joint"),
        plug=_WRIST,
    )


UNITREE_G1_MODULE: Final = Module(
    module_id=ModuleId("unitree-g1"),
    label="Unitree G1",
    description=UNITREE_G1_URDF,
    # A walking body's ground footprint is a runtime projection, not a rigid pelvis site.
    sites=(
        BodySite("left_wrist", ComponentId("left_arm"), "left_wrist_yaw_link"),
        BodySite("right_wrist", ComponentId("right_arm"), "right_wrist_yaw_link"),
        BodySite("left_elbow", ComponentId("left_arm"), "left_elbow_link"),
        BodySite("right_elbow", ComponentId("right_arm"), "right_elbow_link"),
        BodySite("chest", ComponentId("torso"), "torso_link"),
        BodySite("pelvis", ComponentId("torso"), "pelvis"),
        BodySite("head", ComponentId("torso"), "head_link"),
        BodySite("left_ankle", ComponentId("left_leg"), "left_ankle_roll_link"),
        BodySite("right_ankle", ComponentId("right_leg"), "right_ankle_roll_link"),
    ),
    components=(
        body_component("left_leg", UNITREE_G1_LEFT_LEG, RootMount("pelvis"), limb=Limb.LEG),
        body_component("right_leg", UNITREE_G1_RIGHT_LEG, RootMount("pelvis"), limb=Limb.LEG),
        body_component("torso", UNITREE_G1_TORSO, RootMount("pelvis"), limb=Limb.TORSO),
        body_component(
            "left_arm", UNITREE_G1_LEFT_ARM, MountedOn("torso", "torso_link"), limb=Limb.ARM
        ),
        body_component(
            "right_arm", UNITREE_G1_RIGHT_ARM, MountedOn("torso", "torso_link"), limb=Limb.ARM
        ),
    ),
    sockets=(
        Socket(
            "left_wrist",
            _WRIST,
            "left_wrist_yaw_link",
            Pose((0.0415, 0.003, 0.0)),
            carrier="left_arm",
            fitted=_rubber_hand("left"),
        ),
        Socket(
            "right_wrist",
            _WRIST,
            "right_wrist_yaw_link",
            Pose((0.0415, -0.003, 0.0)),
            carrier="right_arm",
            fitted=_rubber_hand("right"),
        ),
    ),
)

UNITREE_G1_SPEC: Final = EmbodimentDefinition(
    name=EmbodimentName("unitree-g1"),
    # Its schema-15 publication: schema 16 drew facts the converter cannot state.
    earlier_revisions=(
        EmbodimentId("d8b7cd6420c6fa0cfe51577a3515758da06af3abd770b46812f6c2a7534fc113"),
    ),
    label="Unitree G1 (29 DOF)",
    kind=EmbodimentKind.ROBOT,
    lineage=Lineage(family="unitree-g1", variant="29dof"),
    build=Build.of(UNITREE_G1_MODULE),
    front=Direction.POS_X,
)
