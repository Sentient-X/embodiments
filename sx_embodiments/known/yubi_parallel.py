"""The parallel-jaw YUBI: the parallel-jaw CAD drawn on the published ``yubi`` frames.

``yubi`` (``known/yubi.py``) draws the four-bar Onshape CAD, while the pods' fielded cohort
(sx#1354) uses parallel jaws. Its bytes stay as they are, because episode seals and per-unit
mount calibrations (``GripperMountCalibration.urdf_sha256``) are keyed to them. This body
sits beside it with its own identity, so nothing recorded or calibrated against ``yubi``
changes. Moving a rig type onto it is a separate switch-over.

The kinematic tree is ``yubi``'s, unchanged: every link, joint, origin, axis, limit and mimic,
so a recorded controller pose and jaw angle put every frame exactly where ``yubi`` puts it,
and a per-unit mount correction measured against ``yubi``'s controller → hand edge describes
the same physical deviation here. What differs is what is drawn on the frames, plus one marker
frame on each finger:

- **Meshes.** The parallel-jaw CAD supplied on 2026-11-26 (embodiments #330), registered to
  the published frames on the four pivot pins (finger pins 30 mm apart, connector pins 110 mm
  apart, under 0.01 mm residual) and written in each link's own frame. The right hand's meshes
  come from the right parallel-jaw Onshape URDF export (``assembly_1.urdf``, sha256
  59f435a3...c166d3). The left hand's mechanism is the same parts (0.3-0.5 mm against the left
  STEP export, sha256 a8c2caab...c67c4e) and shares them, with its own controller and
  controller holder from the left STEP. The CAD documents' URLs are not recorded, so each
  mesh's provenance names this repository and its own digest.
- **Marker frames.** ``{side}_{left,right}_aruco`` sit at the CAD's nominal places for the two
  15 mm ``DICT_4X4_50`` markers of ``sx_embodiments.jaw_tags`` (right IDs 0/1, left 2/3), on
  the finger's top face with z out of it. They are not measured on a unit, and which ID is on
  which finger is not recorded here.

Where the parallel-jaw CAD disagrees with the frames kept here, against measurements:

- **Jaw travel.** The CAD's jaw stops at 0.66-0.67 rad. Bench-measured open stops across
  fielded units are 0.59-0.71 rad (sx ``headset-device`` fleet-failure-watch), so a stop is a
  per-unit fact, measured by the unit's jaw calibration (``sx_embodiments.jaw_unit``), not a
  property of the design. The joint box stays 0.785398 rad, which contains every measured
  unit; the CAD's 0.66-0.67 would refuse a real 0.71.
- **Controller.** The CAD's controller body sits 3-5 mm and 8-9 degrees from ``yubi``'s
  controller mesh (ICP), and the export's own controller frame 7.4 mm from
  ``{side}_controller_link``. The frame is kept: the per-unit checkerboard mount calibrations,
  solved against this edge, leave 1-3 degree residuals on fielded units, which the CAD's
  8-9 degrees would contradict. :data:`~.yubi.YUBI_TRACKING`, fitted to ``yubi``'s controller
  mesh in the same frame, is kept with it and was not refitted.
- **Wrist camera.** The CAD's camera frame is 3.9 mm from ``{side}_hand_cam_optical``, same
  orientation; each episode carries its own measured camera calibration.

The aperture curve is ``yubi``'s inner nail-mesh separation across the joint box. The
parallel-jaw nails open from 0 to 99.9 mm over the same box and stay within 0.4 mm of it; a
unit's aperture comes from its own measured law (``sx_embodiments.yubi``), never this curve.
"""

from dataclasses import replace
from typing import Final

from sx_contracts import ComponentId
from sx_contracts.assets import AssetFormat, AssetProvenance, AssetRole

from ..assets import PackagedAsset, packaged_asset
from ..compose import RootMount, body_component
from ..identity import EmbodimentName, Lineage, PartId
from ..mechanical import Build, Module, ModuleId
from ..sites import BodySite
from ..viewing import Viewing
from .yubi import YUBI_JAW, YUBI_SPEC, YUBI_TRACKING, yubi_hand

_PACKAGE: Final = "yubi_parallel_description"
_REPOSITORY: Final = "https://github.com/Sentient-X/embodiments"

YUBI_PARALLEL_HANDS_URDF: Final = packaged_asset(
    relpath=f"{_PACKAGE}/urdf/yubi_hands.urdf",
    sha256="86b50d054545677e60807427090e26ed5f4cb737533d824d21de91cf123c6239",
    size_bytes=21332,
    format=AssetFormat.URDF,
    role=AssetRole.DESCRIPTION,
    provenance=AssetProvenance(
        repository=_REPOSITORY,
        revision="yubi-parallel-description8",
        path=f"assets/{_PACKAGE}/urdf/yubi_hands.urdf",
        license_id="LicenseRef-Sentient-Proprietary",
        generator="tools/compose_yubi_urdf.py",
    ),
    media_type="application/xml",
)


def _mesh(relpath: str, sha256: str, size_bytes: int) -> PackagedAsset:
    # The parallel-jaw CAD documents' URLs are not recorded; the bytes are first published
    # here, so the provenance names this repository and the file's own digest.
    return packaged_asset(
        relpath=f"{_PACKAGE}/meshes/{relpath}",
        sha256=sha256,
        size_bytes=size_bytes,
        format=AssetFormat.MESH,
        role=AssetRole.GEOMETRY,
        provenance=AssetProvenance(
            repository=_REPOSITORY,
            revision=f"sha256:{sha256}",
            path=f"assets/{_PACKAGE}/meshes/{relpath}",
            license_id="LicenseRef-Sentient-Proprietary",
        ),
        media_type="model/stl",
    )


YUBI_PARALLEL_MESHES: Final[tuple[PackagedAsset, ...]] = (
    _mesh(
        "shared/link_base_link.stl",
        "56619ceeba78e416a2e7c2e21ff6990580e50fccdcf7f682ad75425f08278c96",
        3104384,
    ),
    _mesh(
        "shared/link_connector_left.stl",
        "d59b2e99088bdbedcb7182ac660541a2381bf81bab0c56626bde9bd3f9509b7a",
        225784,
    ),
    _mesh(
        "shared/link_connector_right.stl",
        "5285cf025395fd4f50d8379b29cde5b4de27fe18dbdd5b92ce14d3b2dcbc5174",
        225784,
    ),
    _mesh(
        "shared/link_left_finger.stl",
        "abf0bb4df18085733a3622c4d4f152d69f35bc59461523e8c6327ec72245ff05",
        763384,
    ),
    _mesh(
        "shared/link_left_nail.stl",
        "b80b6853f9a75f0d62d6af2038646ce03c46953dfbf076901252161dd6b5865c",
        1055984,
    ),
    _mesh(
        "shared/link_right_finger.stl",
        "b752838cfae466b03a1ea6da11607eaea16280f8c0d43bb976c095202b7fcc8a",
        819984,
    ),
    _mesh(
        "shared/link_right_nail.stl",
        "fe3ffb302aca9131137e914abab84e3de4c9c985b66ac6b3a93eef4f3af7c590",
        1051884,
    ),
    _mesh(
        "left/link_controller.stl",
        "526dc0b4840e861bc0a1c42bccfe1fb7d213aca1a8851e70079d1a100b790866",
        278284,
    ),
    _mesh(
        "left/link_housing.stl",
        "22fc2c87547a175c3e759c65194c0a23781010a26aee884c962df5d8bcdd8fbc",
        4905284,
    ),
    _mesh(
        "right/link_controller.stl",
        "507e790be417a0f59e16fbd34e6d67245c61fd9924af1317507a8a6642fb274f",
        278284,
    ),
    _mesh(
        "right/link_housing.stl",
        "c1cfa61e4890e5fb1d78382268faf9f44b0d56ad5d8e85fba1723cc819ad2579",
        5678684,
    ),
)

#: The parallel jaw: ``yubi``'s joint box, mimics and aperture curve (see the module), drawn by
#: this package's description.
YUBI_PARALLEL_JAW: Final = replace(
    YUBI_JAW,
    part_id=PartId("yubi-parallel-jaw-v1"),
    assets=(YUBI_PARALLEL_HANDS_URDF,),
)

YUBI_PARALLEL_MODULE: Final = Module(
    module_id=ModuleId("yubi-parallel"),
    label="YUBI parallel-jaw handheld jaws",
    description=YUBI_PARALLEL_HANDS_URDF,
    sites=(
        BodySite("left_hand", ComponentId("left_jaw"), "quest_left_controller"),
        BodySite("right_hand", ComponentId("right_jaw"), "quest_right_controller"),
    ),
    components=(
        body_component("left_jaw", YUBI_PARALLEL_JAW, RootMount("left_hand_root")),
        body_component("right_jaw", YUBI_PARALLEL_JAW, RootMount("right_hand_root")),
    ),
)

YUBI_PARALLEL_LEFT_HAND: Final = yubi_hand(
    "yubi-parallel", "left", YUBI_PARALLEL_HANDS_URDF, YUBI_PARALLEL_JAW
)
YUBI_PARALLEL_RIGHT_HAND: Final = yubi_hand(
    "yubi-parallel", "right", YUBI_PARALLEL_HANDS_URDF, YUBI_PARALLEL_JAW
)

#: Not in the collection catalog yet (``collection`` is ``None``): the Factory lists ``yubi``
#: as the YUBI pods' hardware, and the switch-over moves the listing here with the rig types.
YUBI_PARALLEL_SPEC: Final = replace(
    YUBI_SPEC,
    collection=None,
    name=EmbodimentName("yubi-parallel"),
    label="YUBI bimanual handheld capture rig, parallel jaws",
    lineage=Lineage(family="yubi", variant="parallel", revision="description8-sx1"),
    build=Build.of(YUBI_PARALLEL_MODULE),
    extra_assets=(YUBI_PARALLEL_HANDS_URDF, *YUBI_PARALLEL_MESHES),
    hand_tools=(("left_jaw", YUBI_PARALLEL_LEFT_HAND), ("right_jaw", YUBI_PARALLEL_RIGHT_HAND)),
    viewing=Viewing(tracking=YUBI_TRACKING, triangle_budget=60_000),
)


# The second parallel-jaw generation ("YUBI parallel v2", the SunplusIT 32e4:0234 wrist
# camera). Its controller sits on a different mount, far from ``yubi``'s controller edge: a
# passed calibration-app run measured controller -> hand_root 102 mm / 126 degrees from it,
# beyond what a per-unit mount correction may carry (30 mm / 10 degrees). So it is its own body
# with its own description, and ``yubi`` and ``yubi-parallel`` keep their bytes.
#
# The description is the owner's master of 28 Dec 2026 (sha256 d84f5778...) with the controller
# joints replaced by the bench fit of session 20261228T111253Z (the master's were 173 degrees
# about z off; against the fit the same run's correction is 4.6 mm / 1.06 degrees). Its finger
# linkage origins are the owner's shut pose, not ``yubi``'s. It draws ``yubi-parallel``'s meshes,
# which are the master's own right-hand bytes.
#
# No Touch Plus grip space is declared: :data:`~.yubi.YUBI_TRACKING` was fitted in ``yubi``'s
# controller-link frame, and this controller link is a different frame (the button-face centre),
# so carrying it would misplace the controller in every viewer. The jaw keeps ``yubi``'s joint
# box and aperture curve as nominal; a unit's aperture is its own measured law.
YUBI_PARALLEL_V2_HANDS_URDF: Final = packaged_asset(
    relpath=f"{_PACKAGE}/urdf/yubi_hands_v2.urdf",
    sha256="ed9dfa37be843392b40079a22566bcd2f306bc9ef825d1b463417602adae8738",
    size_bytes=22749,
    format=AssetFormat.URDF,
    role=AssetRole.DESCRIPTION,
    provenance=AssetProvenance(
        repository=_REPOSITORY,
        revision="yubi-parallel-v2-master-20261228-bench-20261228T111253Z",
        path=f"assets/{_PACKAGE}/urdf/yubi_hands_v2.urdf",
        license_id="LicenseRef-Sentient-Proprietary",
    ),
    media_type="application/xml",
)

YUBI_PARALLEL_V2_JAW: Final = replace(
    YUBI_JAW,
    part_id=PartId("yubi-parallel-jaw-v2"),
    assets=(YUBI_PARALLEL_V2_HANDS_URDF,),
)

YUBI_PARALLEL_V2_MODULE: Final = Module(
    module_id=ModuleId("yubi-parallel-v2"),
    label="YUBI parallel-jaw handheld jaws, v2",
    description=YUBI_PARALLEL_V2_HANDS_URDF,
    sites=(
        BodySite("left_hand", ComponentId("left_jaw"), "quest_left_controller"),
        BodySite("right_hand", ComponentId("right_jaw"), "quest_right_controller"),
    ),
    components=(
        body_component("left_jaw", YUBI_PARALLEL_V2_JAW, RootMount("left_hand_root")),
        body_component("right_jaw", YUBI_PARALLEL_V2_JAW, RootMount("right_hand_root")),
    ),
)

YUBI_PARALLEL_V2_LEFT_HAND: Final = yubi_hand(
    "yubi-parallel-v2", "left", YUBI_PARALLEL_V2_HANDS_URDF, YUBI_PARALLEL_V2_JAW
)
YUBI_PARALLEL_V2_RIGHT_HAND: Final = yubi_hand(
    "yubi-parallel-v2", "right", YUBI_PARALLEL_V2_HANDS_URDF, YUBI_PARALLEL_V2_JAW
)

#: Not in the collection catalog and no rig type uses it; the calibration app and the Factory's
#: converter read it by its description's digest.
YUBI_PARALLEL_V2_SPEC: Final = replace(
    YUBI_SPEC,
    collection=None,
    name=EmbodimentName("yubi-parallel-v2"),
    label="YUBI bimanual handheld capture rig, parallel jaws v2",
    lineage=Lineage(family="yubi", variant="parallel-v2", revision="master20261228-bench1"),
    build=Build.of(YUBI_PARALLEL_V2_MODULE),
    extra_assets=(YUBI_PARALLEL_V2_HANDS_URDF, *YUBI_PARALLEL_MESHES),
    hand_tools=(
        ("left_jaw", YUBI_PARALLEL_V2_LEFT_HAND),
        ("right_jaw", YUBI_PARALLEL_V2_RIGHT_HAND),
    ),
    viewing=Viewing(triangle_budget=60_000),
)
