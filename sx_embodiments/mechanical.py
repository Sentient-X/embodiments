"""Modules that mate: the mechanical units every body is built from, and how they join.

A **mechanical interface** is the pattern two parts join by: an ISO 9409-1 tool flange, a
vendor's wrist flange, the 1/4-20 thread under a camera, a humanoid's neck seat. A **module** is
one mechanical unit (an arm, a gripper, a camera, a pan-tilt neck, an adapter plate, a fingertip
pad): a description, the interface its root link joins by (its plug, or none for a body that
stands on the floor), the **sockets** it offers (an interface at a pose on one of its links), and
the components it carries, named in its own links. A passive element is a module with no
components; its mass and geometry are its description (:func:`rigid_module`).

A **build** places modules on a root at installation poses and mates modules plug-to-socket,
and renders through :class:`~sx_embodiments.assembly.Assembly`, so the description, the component
graph and which component carries which are one declaration. Two sites join only when their
interface ids are equal; a plug onto a socket of another interface, a second module on one socket
and a socket its module does not have are typed refusals, never a silent placement.

A vendor often ships an arm and its gripper as one file. The arm's socket is then **fitted**: its
own description already carries a module there, cut from that description below the joint the
module hangs from. A build that keeps every fitted module renders the vendor's bytes unchanged;
mating something else onto a fitted socket cuts the fitted module out, which is a gripper swap.
``tests/test_mechanical.py`` holds that a fitted module is detachable: cut out and mated back, it
puts every link where the vendor put it and carries the same components.
"""

from __future__ import annotations

import math
import re
import xml.etree.ElementTree as ET
from collections.abc import Callable, Mapping
from dataclasses import dataclass, field, replace
from pathlib import PurePosixPath
from typing import TYPE_CHECKING, Final, NewType

from sx_contracts import ComponentId

from .assembly import Assembly, Frame, Member, MountJoint, Pose, Subtree, namespaced
from .assets import PackagedAsset, description_asset_uri
from .compose import BodyAttachment, Component, ComponentAttachment, MountedOn, RootMount
from .errors import CompositionError, InterfaceMismatchError, SocketError
from .kinematics import from_xyz_rpy
from .parts import GripperSpec
from .sites import BodySite

if TYPE_CHECKING:
    from .mobile_base import MobileBase

InterfaceId = NewType("InterfaceId", str)
"""A mechanical interface's id in the open interface registry (:data:`MECHANICAL_INTERFACES`)."""

ModuleId = NewType("ModuleId", str)

_NAME = re.compile(r"[A-Za-z][A-Za-z0-9_]*")


@dataclass(frozen=True, slots=True)
class BoltPattern:
    """How an interface is fastened, in millimetres about its axis: ``count`` holes of ``thread``
    (nominal diameter ``thread_diameter_mm``) evenly on a pitch circle, one hole on the axis
    when the circle is zero, and the centring pilot's diameter when the standard sets one."""

    count: int
    thread: str
    thread_diameter_mm: float
    pitch_circle_diameter_mm: float
    pilot_diameter_mm: float | None = None

    def __post_init__(self) -> None:
        if (
            self.count < 1
            or not self.thread.strip()
            or not 0 < self.thread_diameter_mm < 100
            or (self.count == 1) != (self.pitch_circle_diameter_mm == 0)
            or (self.pilot_diameter_mm is not None and self.pilot_diameter_mm <= 0)
        ):
            raise CompositionError(self.thread, "a bolt pattern is a thread on one pitch circle")


@dataclass(frozen=True, slots=True)
class MechanicalInterface:
    """One joining pattern and what defines it (a standard, or the vendor drawing it comes from).

    ``pattern`` is its bolt pattern when the standard or drawing that defines it is captured;
    an authored part's plug is checked against it, and ``None`` says it is not captured yet.

    ``face`` is where the parts touch, in the interface's own frame (the frame a socket's pose
    places and a plugged module's root link is): its origin on the host's mating face, z out of
    the host into the part, y along the line a two-jaw tool there closes on. A vendor's frame is
    often elsewhere (the B601's is at its gripper's grasp point), so only the face says where
    another part may stand; ``None`` says it is not captured, and no plate is made for it.
    """

    interface: InterfaceId
    label: str
    standard: str
    pattern: BoltPattern | None = None
    face: Pose | None = None


#: A face looking along its frame's +x, and one looking along -z; both keep the frame's y.
_FACES_X: Final = (0.0, math.pi / 2, 0.0)
_FACES_DOWN: Final = (0.0, math.pi, 0.0)

#: Faces are read off the descriptions' own solids: where the host's last link ends, or where the
#: part's first solid begins. ``tests/test_refit.py`` holds them to the vendors' jaws.
MECHANICAL_INTERFACES: Final[Mapping[InterfaceId, MechanicalInterface]] = {
    record.interface: record
    for record in (
        MechanicalInterface(
            InterfaceId("iso-9409-1-50-4-m6"),
            "ISO 9409-1 tool flange, 50 mm pitch circle, four M6",
            "ISO 9409-1:2004, form A, d1 = 50 mm",
            BoltPattern(4, "M6", 6.0, 50.0, pilot_diameter_mm=31.5),
            face=Pose(),
        ),
        MechanicalInterface(
            InterfaceId("yubi-palm"),
            "YUBI palm, the back of the base plate its fingers are pinned to",
            "Sentient YUBI CAD, link_base_link on <side>_hand_root; the handheld has no robot "
            "flange, so no bolt pattern exists to capture",
            # Behind the palm, below the housing, and square to the plane the jaws move in,
            # which the CAD pitches 10 degrees in the hand's root (<side>_world_to_base_link).
            face=Pose((-0.0235, 0.0, 0.0), (0.0, math.pi / 2 + 0.174533, 0.0)),
        ),
        MechanicalInterface(
            InterfaceId("so101-wrist-roll"),
            "SO-101 wrist-roll horn, where the gripper housing screws on",
            "TheRobotStudio/SO-ARM100 SO-101, wrist_roll: the housing is the gripper_link itself",
            face=Pose((0.0, 0.0, 0.0), (math.pi, 0.0, math.pi / 2)),
        ),
        MechanicalInterface(
            InterfaceId("stararm102-wrist-roll"),
            "StarArm102 wrist-roll horn, where the jaw housing screws on",
            "servodevelop/Star-Arm-102 stararm102_description, joint6: the housing is link6 itself",
            face=Pose((0.0, 0.0, -0.0934), (0.0, 0.0, -math.pi / 2)),
        ),
        MechanicalInterface(
            InterfaceId("yor-gripper-base"),
            "YOR's gripper seat on its Piper arms' wrist flange",
            "YOR-robot/YOR robot.mjcf, *_arm_gripper_base on *_arm_link6",
            face=Pose(
                (0.0275, 0.01875, 0.0798), (2.03444355531, 1.5690156861, -1.10714846414)
            ).inverse(),
        ),
        MechanicalInterface(
            InterfaceId("unitree-g1-wrist"),
            "Unitree G1 wrist-yaw end face, where a hand bolts on",
            "unitreerobotics/unitree_ros g1_29dof_rev_1_0, *_hand_palm_joint",
            face=Pose(rpy=_FACES_X),
        ),
        MechanicalInterface(
            InterfaceId("sentient-rwh-wrist"),
            "Sentient RWH wrist-yaw end face, where the hand's palm bolts on",
            "Sentient-X/sentient-rwh v3 export, RA_8 and LA_8_wrist: the palm is that link itself",
            face=Pose(rpy=_FACES_DOWN),
        ),
        MechanicalInterface(
            InterfaceId("unc-1-4-20"),
            "1/4-20 UNC camera thread",
            "ISO 1222:2010 tripod connection, 1/4-20 UNC",
            BoltPattern(1, "1/4-20 UNC", 6.35, 0.0),
        ),
        MechanicalInterface(
            InterfaceId("agilex-piper-flange"),
            "AgileX Piper wrist flange",
            "agilexrobotics/piper_ros piper_description, joint6_to_gripper_base",
            face=Pose(),
        ),
        MechanicalInterface(
            InterfaceId("agilex-piper-x-flange"),
            "AgileX PiPER X wrist flange",
            "agilexrobotics/agx_arm_urdf piper_x_with_gripper_description, flange_joint",
            # link6 ends at its own origin, and the gripper's fingers close along its x.
            face=Pose(rpy=(0.0, 0.0, math.pi / 2)),
        ),
        MechanicalInterface(
            InterfaceId("seeed-b601-flange"),
            "Seeed reBot B601-DM wrist flange",
            "Seeed-Projects/reBotArmController_ROS2 reBot_B601_DM_with_gripper, gripper_joint",
            # The vendor's frame is at the gripper's grasp point, 0.15971 m out from link6.
            face=Pose((-0.15071, 0.0, 0.0), _FACES_X),
        ),
        MechanicalInterface(
            InterfaceId("sentient-d405-arm-flange"),
            "Sentient Bimanual Arm (D405) gripper seat on the wrist-roll link",
            "Sentient-X/embodiments sentient_bimanual_arm_d405, *_wrist_roll_link_to_*: a B601 "
            "gripper held on Sentient's own wrist, whose bolts are not captured",
            # The frame is the gripper's, 0.15971 m out from the wrist-roll link.
            face=Pose((-0.15071, 0.0, 0.0), _FACES_X),
        ),
        MechanicalInterface(
            InterfaceId("rainbow-rby1-flange"),
            "Rainbow Robotics RB-Y1 wrist flange",
            "RainbowRobotics/rby1-sdk model_v1.3, END_right and END_left",
            face=Pose((0.0, 0.0, 0.053), _FACES_DOWN),
        ),
        MechanicalInterface(
            InterfaceId("interbotix-xs-gripper"),
            "Interbotix X-Series gripper seat on the wrist-rotate link",
            "Interbotix/interbotix_ros_manipulators vx300s, ee_arm",
            face=Pose(rpy=_FACES_X),
        ),
        MechanicalInterface(
            InterfaceId("robotis-rh-p12-rn"),
            "ROBOTIS RH-P12-RN gripper mount",
            "ROBOTIS-GIT/ai_worker ffw_bg2_rev4_follower, gripper_l_joint and gripper_r_joint",
            face=Pose(),
        ),
        MechanicalInterface(
            InterfaceId("seeed-b601-base"),
            "Seeed reBot B601-DM base plate",
            "Seeed-Projects/reBotArmController_ROS2 reBot_B601_DM_with_gripper, base_link",
        ),
        MechanicalInterface(
            InterfaceId("so101-wrist"),
            "SO-101 wrist camera seat, two M3 through the wrist-roll element into its hex-nut "
            "recesses",
            "TheRobotStudio/SO-ARM100 a758567c, Optional/SO101_Wrist_Cam_Hex-Nut_Mount_32x32_UVC_"
            "Module; holes measured on STEP/SO101/Follower_Specific/Wrist_Roll_Follower_SO101.step",
            BoltPattern(2, "M3", 3.0, 8.1),
        ),
        MechanicalInterface(
            InterfaceId("robosuite-omron-support"),
            "Omron LD base support column top, where a robot sits",
            "ARISE-Initiative/robosuite omron_mobile_base.xml, the support body",
        ),
        MechanicalInterface(
            InterfaceId("so101-base"),
            "SO-101 base plate",
            "TheRobotStudio/SO-ARM100 SO-101 base, the plate the arm is clamped or screwed by",
        ),
        MechanicalInterface(
            InterfaceId("sentient-static-upper-body-shoulder"),
            "Sentient corrected arm shoulder seat",
            "Sentient-X/humanoid_pkg static upper body CAD, *_shoulder_pitch_joint",
        ),
        MechanicalInterface(
            InterfaceId("sentient-static-upper-body-fixed-shoulder-mount"),
            "Sentient fixed shoulder motor, stop and holder seat on the chest",
            "Sentient-X/humanoid_pkg static upper body CAD, *_shoulder_mount_joint",
        ),
        MechanicalInterface(
            InterfaceId("sentient-static-upper-body-wrist"),
            "Sentient corrected arm gripper seat",
            "Sentient-X/humanoid_pkg static upper body CAD, *_gripper_mount_joint",
            face=Pose((0.012, 0.0, 0.0), _FACES_X),
        ),
        MechanicalInterface(
            InterfaceId("sentient-static-upper-body-neck"),
            "Sentient corrected SO-101 neck seat",
            "Sentient-X/humanoid_pkg static upper body CAD, so101_mount_joint",
        ),
        MechanicalInterface(
            InterfaceId("sentient-humanoid-wrist"),
            "Sentient humanoid wrist, the wrist-yaw link's frame",
            "Sentient-X/humanoid_pkg urdf_robot_acc, *_wrist_yaw_link",
            face=Pose((0.0, 0.0, -0.095), _FACES_DOWN),
        ),
        MechanicalInterface(
            InterfaceId("sentient-humanoid-neck"),
            "Sentient humanoid neck seat on the chest",
            "Sentient-X/humanoid_pkg urdf_robot_acc, neck_joint",
        ),
        MechanicalInterface(
            InterfaceId("sentient-humanoid-camera-holder"),
            "Sentient humanoid head camera holder",
            "Sentient-X/humanoid_pkg humanoid_pkg.csv, Camera_Holder-1 on head_link",
        ),
        MechanicalInterface(
            InterfaceId("sentient-humanoid-hip"),
            "Sentient humanoid hip seat on the pelvis",
            "Sentient-X/humanoid_pkg urdf_robot_acc, *_hip_pitch_joint",
        ),
    )
}


def interface_label(interface: InterfaceId) -> str:
    """The interface's name, or its id when the registry does not list it (a tenant's own)."""
    record = MECHANICAL_INTERFACES.get(interface)
    return record.label if record is not None else interface.replace("-", " ")


Description = PackagedAsset | Subtree | bytes


@dataclass(frozen=True, slots=True)
class Socket:
    """A site a module offers: ``interface`` at ``pose`` on ``link`` of the module's description.

    ``carrier`` is the module's own component whose joints move ``link`` (``None`` when nothing
    does), so what mates here rides on it; ``tests/test_mechanical.py`` holds it to the
    description. ``fitted`` is the module the description already carries here, cut from it
    below the joint it hangs from; ``link`` and ``pose`` are then that joint's parent and
    origin, or the link itself for a part cut :class:`~sx_embodiments.assembly.AtLink`. Every
    arm offers its tool flange this way, whatever its maker ships on it. ``FLOATING`` is a site
    whose pose is set per installation, the nominal one a default.
    """

    name: str
    interface: InterfaceId
    link: str
    pose: Pose = field(default_factory=Pose)
    carrier: str | None = None
    joint: MountJoint = MountJoint.FIXED
    fitted: Module | None = None

    def __post_init__(self) -> None:
        if _NAME.fullmatch(self.name) is None:
            raise SocketError(self.name, "a socket name is an identifier")
        if not self.interface.strip() or not self.link.strip():
            raise SocketError(self.name, "a socket names its interface and its link")
        if self.fitted is not None:
            _require_fits(self.fitted, self)
            if not isinstance(self.fitted.description, Subtree) or (
                self.fitted.description.below is None
            ):
                raise SocketError(
                    self.name, "a fitted module is the cut of its host below one joint"
                )


@dataclass(frozen=True, slots=True)
class Slot:
    """Where, in a module's component order, the components of the module fitted or mated on
    ``socket`` go. Without one a fitted module's follow the module's own, in socket order, and
    what is mated in its place takes that place; what is mated on an empty socket follows every
    placed module, in mate order. With one, a vendor's state order (left arm, left gripper,
    right arm, right gripper) stays the vendor's.

    ``socket`` may be a path into what sits on a socket (``left_shoulder/arm/wrist``): that
    module's components go here instead of after their carrier's. A body whose buses span
    modules keeps each bus's axes together this way while every module stays whole: the static
    upper body's arms share one CAN bus and its grippers have their own, so its state order is
    both arms, then both grippers. A path's first socket is slotted on its own as well.
    """

    socket: str

    @property
    def path(self) -> tuple[str, ...]:
        return tuple(self.socket.split("/"))


@dataclass(frozen=True, slots=True)
class Module:
    """One mechanical unit: a description, its plug, the sockets it offers and its components.

    ``components`` are named in the module's own links and instances; a build namespaces them
    with the module's place, and a root-mounted one rides on whatever carries that place.
    ``plug`` is the interface the description's root link joins by; ``None`` is a body that
    stands on the floor or is held, placed rather than mated. A ``None`` description is hardware
    whose geometry is not captured yet: it is a body on its own, never placed or mated.
    ``frames`` are named sites the module adds on its own links (a camera's optical frame); they
    render in a rooted build, after every member, named like the module's links.
    ``base`` is the mobile base a drivable module is made from (:attr:`MobileBase.module`),
    whose ratings and support the composition checks read.
    """

    module_id: ModuleId
    label: str
    description: Description | None
    plug: InterfaceId | None = None
    sockets: tuple[Socket, ...] = ()
    components: tuple[Component | Slot, ...] = ()
    frames: tuple[Frame, ...] = ()
    base: MobileBase | None = None
    sites: tuple[BodySite, ...] = ()

    def __post_init__(self) -> None:
        if not self.module_id.strip() or not self.label.strip():
            raise CompositionError(str(self.module_id), "a module needs an id and a label")
        names = [socket.name for socket in self.sockets]
        if len(set(names)) != len(names):
            raise SocketError(str(self.module_id), "socket names must be unique")
        paths = [entry.path for entry in self.components if isinstance(entry, Slot)]
        if len(set(paths)) != len(paths) or not {path[0] for path in paths} <= set(names):
            raise SocketError(str(self.module_id), "a slot names each of its sockets at most once")
        for path in paths:
            if len(path) > 1 and path[:1] not in paths:
                raise SocketError(
                    str(self.module_id), f"slot {'/'.join(path)!r} needs {path[0]!r} slotted too"
                )
            module = self
            for name in path[:-1]:
                fitted = module.socket(name).fitted
                if fitted is None:
                    break
                module = fitted
            else:
                module.socket(path[-1])  # pyright: ignore[reportGeneralTypeIssues]  # a slot's path comes from str.split, so it is never empty
        instances = {entry.instance for entry in self.components if not isinstance(entry, Slot)}
        if len({site.name for site in self.sites}) != len(self.sites):
            raise CompositionError(str(self.module_id), "body site names must be unique")
        for site in self.sites:
            if site.component_id not in instances:
                raise CompositionError(str(self.module_id), f"site {site.name!r} has no component")
        for socket in self.sockets:
            if socket.carrier is not None and socket.carrier not in instances:
                raise SocketError(
                    str(self.module_id),
                    f"{socket.name!r} rides on {socket.carrier!r}, not one of its components",
                )
            if socket.fitted is None:
                continue
            cut = socket.fitted.description
            assert isinstance(cut, Subtree)
            if cut.source != source(self.description):
                raise SocketError(
                    str(self.module_id),
                    f"{socket.name!r} is fitted with a cut of another description",
                )

    def socket(self, name: str) -> Socket:
        found = next((socket for socket in self.sockets if socket.name == name), None)
        if found is None:
            offered = ", ".join(socket.name for socket in self.sockets) or "none"
            raise SocketError(str(self.module_id), f"has no socket {name!r}; it offers {offered}")
        return found

    def links(self) -> frozenset[str]:
        """Every link of the module's description; reading it reads the file."""
        if self.description is None:
            return frozenset()
        robot = ET.fromstring(_bytes(self.description))
        return frozenset(link.attrib["name"] for link in robot.findall("link"))

    def without(self, sockets: frozenset[str]) -> Description:
        """The description with the modules fitted on ``sockets`` cut out."""
        if self.description is None:
            raise CompositionError(
                str(self.module_id), "a module with no captured description is not placed"
            )
        cuts = tuple(
            cut.below
            for socket in self.sockets
            if socket.name in sockets
            and socket.fitted is not None
            and isinstance(cut := socket.fitted.description, Subtree)
            and cut.below is not None
        )
        if not cuts:
            return self.description
        match self.description:
            case Subtree():
                return replace(self.description, without=(*self.description.without, *cuts))
            case PackagedAsset():
                return Subtree(self.description, without=cuts)
            case _:
                raise SocketError(str(self.module_id), "generated bytes carry no fitted module")


def source(description: Description | None) -> PackagedAsset | bytes | None:
    """The file a description is, or is cut from; generated bytes are their own source."""
    return description.source if isinstance(description, Subtree) else description


def _require_fits(module: Module, socket: Socket) -> None:
    if module.plug is None:
        raise SocketError(
            str(module.module_id), "has no plug: it stands on its own and is placed, not mated"
        )
    if module.plug != socket.interface:
        raise InterfaceMismatchError(
            str(module.module_id), module.plug, socket.name, socket.interface
        )


@dataclass(frozen=True, slots=True)
class Placed:
    """A module set down on the build's root at an installation pose (a bench layout, a floating
    camera). Not a mechanical join; see :class:`Mate`."""

    name: str
    module: Module
    pose: Pose = field(default_factory=Pose)
    joint: MountJoint = MountJoint.FIXED
    namespaced: bool = True


@dataclass(frozen=True, slots=True)
class Mate:
    """``module``'s plug joined onto ``socket`` of the earlier placed or mated module ``host``.

    ``namespaced`` is false for a part rejoining the description it was cut from, which keeps
    that description's link and component names.
    """

    name: str
    module: Module
    host: str
    socket: str
    namespaced: bool = True


@dataclass(frozen=True, slots=True)
class Seat:
    """One socket of a build, with what moves it and what sits on it, in the build's names.

    ``path`` is the socket on the placed or mated module ``host``, or the sockets from it down
    into the modules it is fitted with (``("left_shoulder", "arm", "wrist")``).
    """

    host: str
    path: tuple[str, ...]
    socket: Socket
    #: The component whose joints move the socket; ``None`` on a fixed root.
    rides: str | None
    #: Every component on the socket, whether fitted by the vendor or mated.
    carries: frozenset[str]


@dataclass(frozen=True, slots=True)
class Build:
    """Modules placed and mated into one body, rendered by one :class:`Assembly`.

    With no ``root`` the build is one module as it was made: its description is the module's
    own, byte for byte, and its components are the module's and its fitted modules'. With a
    root, ``placed`` and ``mates`` render in order (member order is state order), ``frames``
    add named sites, and ``devices`` are components on those sites with no description of their
    own (a leader arm whose kinematics are not captured), listed first.
    """

    placed: tuple[Placed, ...]
    mates: tuple[Mate, ...] = ()
    robot: str | None = None
    root: str | None = None
    frames: tuple[Frame, ...] = ()
    devices: tuple[Component, ...] = ()
    separator: str = "_"
    note: str | None = None

    def __post_init__(self) -> None:
        if not self.placed:
            raise CompositionError(str(self.robot), "a build places at least one module")
        if self.root is None and (
            len(self.placed) != 1 or self.mates or self.frames or self.devices or self.robot
        ):
            raise CompositionError(
                str(self.robot), "a build without a root is one module as it was made"
            )
        if self.root is not None and self.robot is None:
            raise CompositionError(self.root, "a rooted build names its robot")
        if self.root is None and _frames(self.placed[0].module, frozenset(), ""):
            raise CompositionError(
                str(self.placed[0].module.module_id),
                "a module that adds frames renders only in a rooted build",
            )
        names = [entry.name for entry in (*self.placed, *self.mates)]
        if len(set(names)) != len(names):
            raise CompositionError(str(self.robot), "placed and mated names must be unique")
        modules = {entry.name: entry.module for entry in self.placed}
        taken: set[tuple[str, str]] = set()
        for mate in self.mates:
            host = modules.get(mate.host)
            if host is None:
                raise SocketError(
                    str(self.robot),
                    f"{mate.name!r} mates on {mate.host!r}, not a module placed or mated before it",
                )
            _require_fits(mate.module, host.socket(mate.socket))
            if (mate.host, mate.socket) in taken:
                raise SocketError(
                    str(self.robot), f"{mate.host}.{mate.socket} already carries a module"
                )
            taken.add((mate.host, mate.socket))
            modules[mate.name] = mate.module

    @classmethod
    def of(cls, module: Module) -> Build:
        """A body that is one module as its maker shipped it."""
        return cls(placed=(Placed(str(module.module_id), module, namespaced=False),))

    def rooted(self, robot: str) -> Build:
        """The same body on a root link, so that modules can be mated onto it; it keeps every
        name its description has."""
        if self.root is not None:
            return replace(self, robot=robot)
        (only,) = self.placed
        name = re.sub(r"\W", "_", only.name)
        return replace(self, robot=robot, root="origin", placed=(replace(only, name=name),))

    def _opened(self, name: str) -> frozenset[str]:
        return frozenset(mate.socket for mate in self.mates if mate.host == name)

    def _prefixes(self) -> dict[str, str]:
        return {
            entry.name: entry.name + self.separator if entry.namespaced and self.root else ""
            for entry in (*self.placed, *self.mates)
        }

    def seats(self) -> tuple[Seat, ...]:
        """Every socket of the body, each before the ones on what it carries."""
        on = {(mate.host, mate.socket): mate for mate in self.mates}
        prefixes = self._prefixes()
        out: list[Seat] = []

        def visit(
            host: str, module: Module, path: tuple[str, ...], rides: str | None
        ) -> frozenset[str]:
            prefix = prefixes[host]
            carried = {
                prefix + entry.instance
                for entry in module.components
                if not isinstance(entry, Slot)
            }
            for socket in module.sockets:
                at = (*path, socket.name)
                moved = rides if socket.carrier is None else prefix + socket.carrier
                mate = on.get((host, socket.name)) if not path else None
                index = len(out)
                if mate is not None:
                    here = visit(mate.name, mate.module, (), moved)
                elif socket.fitted is not None:
                    here = visit(host, socket.fitted, at, moved)
                else:
                    here = frozenset[str]()
                out.insert(index, Seat(host, at, socket, moved, here))
                carried |= here
            return frozenset(carried)

        for entry in self.placed:
            visit(entry.name, entry.module, (), None)
        return tuple(out)

    def fit(self, seat: Seat, *chain: tuple[str, Module]) -> Build:
        """The build with ``chain`` (named modules, outward from the body) on ``seat`` in place
        of whatever sat there.

        A module fitted between the host and the seat is mated back under its source's names,
        so its own socket can be opened.
        """
        modules = {entry.name: entry.module for entry in (*self.placed, *self.mates)}
        gone: set[str] = set()
        for mate in self.mates:
            if mate.host in gone or (mate.host, (mate.socket,)) == (seat.host, seat.path):
                gone.add(mate.name)
        mates = [mate for mate in self.mates if mate.name not in gone]
        host = seat.host
        if len(seat.path) > 1 and self._prefixes()[host]:
            raise CompositionError(
                str(self.robot),
                f"{'/'.join(seat.path)} is inside {host!r}, whose names are prefixed: a part "
                "rejoins only a description that keeps its own names",
            )
        socket = seat.socket.name
        for name in seat.path[:-1]:
            fitted = modules[host].socket(name).fitted
            assert fitted is not None, "a seat's path runs through fitted modules"
            mates.append(Mate(f"{host}_{name}", fitted, host, name, namespaced=False))
            host = f"{host}_{name}"
            modules[host] = fitted
        for index, (name, module) in enumerate(chain):
            mates.append(Mate(name, module, host, socket))
            if index + 1 < len(chain):
                if len(module.sockets) != 1:
                    raise SocketError(
                        str(module.module_id), "a part between two others offers one socket"
                    )
                host, socket = name, module.sockets[0].name
        return replace(self, mates=tuple(mates))

    def assembly(
        self, mesh_uri: Callable[[Module], Callable[[str], str] | None] | None = None
    ) -> Assembly:
        """The rendering: placed modules, then mates, each on its socket's link and pose.

        ``mesh_uri`` gives each module's mesh-reference rewrite. Mixed-source builds resolve
        references in their original source context by default; runtime compositions also
        resolve single-source builds because their output can live in another directory.
        """
        if self.root is None or self.robot is None:
            raise CompositionError(str(self.robot), "a build without a root renders no assembly")
        # A multi-source build has no single directory for relative mesh references.
        # Keep single-source renderings stable; resolve mixed sources through their owner.
        directories = {
            str(PurePosixPath(file.relpath).parent)
            for entry in (*self.placed, *self.mates)
            if isinstance(file := source(entry.module.description), PackagedAsset)
        }
        if mesh_uri is None and len(directories) > 1:
            mesh_uri = source_mesh_uri
        prefixes: dict[str, str] = {}
        members: list[Member] = []
        modules: dict[str, Module] = {}
        for entry in self.placed:
            prefixes[entry.name] = entry.name + self.separator if entry.namespaced else ""
            modules[entry.name] = entry.module
            members.append(
                Member(
                    entry.name,
                    entry.module.without(self._opened(entry.name)),
                    entry.pose,
                    joint=entry.joint,
                    mesh_uri=None if mesh_uri is None else mesh_uri(entry.module),
                    namespaced=entry.namespaced,
                )
            )
        for mate in self.mates:
            socket = modules[mate.host].socket(mate.socket)
            prefixes[mate.name] = mate.name + self.separator if mate.namespaced else ""
            modules[mate.name] = mate.module
            members.append(
                Member(
                    mate.name,
                    mate.module.without(self._opened(mate.name)),
                    socket.pose,
                    parent=prefixes[mate.host] + socket.link,
                    joint=socket.joint,
                    mesh_uri=None if mesh_uri is None else mesh_uri(mate.module),
                    namespaced=mate.namespaced,
                )
            )
        added = tuple(
            frame
            for entry in (*self.placed, *self.mates)
            for frame in _frames(entry.module, self._opened(entry.name), prefixes[entry.name])
        )
        return Assembly(
            robot=self.robot,
            root=self.root,
            members=tuple(members),
            frames=(*self.frames, *added),
            separator=self.separator,
            note=self.note,
        )

    def urdf(self) -> bytes:
        """The rendered description; a mate on a socket whose link its module's description
        lacks is refused here, where the descriptions are read."""
        if self.root is None:
            (only,) = self.placed
            if only.module.description is None:
                raise CompositionError(str(only.module.module_id), "has no captured description")
            return _bytes(only.module.description)
        modules = {entry.name: entry.module for entry in (*self.placed, *self.mates)}
        for mate in self.mates:
            host = modules[mate.host]
            socket = host.socket(mate.socket)
            if socket.link not in host.links():
                raise SocketError(
                    str(self.robot),
                    f"{host.module_id}.{socket.name} sits on {socket.link!r}, "
                    "which its description does not have",
                )
        return self.assembly().urdf()

    def sites(self) -> tuple[BodySite, ...]:
        """All retained physical sites, with the same namespaces and cuts as components."""
        out: list[BodySite] = []
        modules = {entry.name: entry.module for entry in (*self.placed, *self.mates)}
        prefixes = self._prefixes()
        for entry in self.placed:
            out.extend(_sites(entry.module, self._opened(entry.name), prefixes[entry.name], None))
        for mate in self.mates:
            socket = modules[mate.host].socket(mate.socket)
            cut = mate.module.description
            seat = (
                (cut.mount_link, prefixes[mate.host] + socket.link, socket.pose)
                if not mate.namespaced and isinstance(cut, Subtree) and cut.mount_link is not None
                else None
            )
            out.extend(_sites(mate.module, self._opened(mate.name), prefixes[mate.name], seat))
        return tuple(out)

    def components(self) -> tuple[Component, ...]:
        """Every module's components in build order, namespaced, each riding on its carrier.

        Read from the declarations alone, without the descriptions; :meth:`urdf` is what proves
        each socket's link exists.

        A mated module's own root-mounted components ride on its socket's carrier, and a fitted
        module's on its socket's carrier in the host; a fitted module's root link is named by
        its socket's link, since the host's description has no separate one, and so is a cut
        part's that rejoins its source under the source's names. A part's own metric facts (a
        gripper's grasp centre) are stated in its mount frame, so they move with that renaming.
        """
        out = list(self.devices)
        modules: dict[str, Module] = {}
        prefixes: dict[str, str] = {}
        carriers: dict[str, str | None] = {}
        seats: dict[str, tuple[str, str, Pose] | None] = {}
        on: dict[tuple[str, str], str] = {}
        for entry in self.placed:
            prefix = entry.name + self.separator if entry.namespaced and self.root else ""
            modules[entry.name], prefixes[entry.name], carriers[entry.name] = (
                entry.module,
                prefix,
                None,
            )
            seats[entry.name] = None
        for mate in self.mates:
            socket = modules[mate.host].socket(mate.socket)
            host = prefixes[mate.host]
            # A socket nothing in its module moves rides on whatever carries that module: a
            # camera on a passive bracket rides on the arm the bracket is mated to.
            rides = carriers[mate.host] if socket.carrier is None else host + socket.carrier
            prefix = mate.name + self.separator if mate.namespaced else ""
            cut = mate.module.description
            seats[mate.name] = (
                (cut.mount_link, host + socket.link, socket.pose)
                if not mate.namespaced and isinstance(cut, Subtree) and cut.mount_link is not None
                else None
            )
            modules[mate.name], prefixes[mate.name], carriers[mate.name] = (
                mate.module,
                prefix,
                rides,
            )
            on[(mate.host, mate.socket)] = mate.name
        # A member goes where its host slots it, else in build order.
        emitted: set[str] = set()

        def member(
            name: str, path: tuple[str, ...], taken: frozenset[tuple[str, ...]]
        ) -> list[Component]:
            def mated(
                socket: str, rest: tuple[str, ...], below: frozenset[tuple[str, ...]]
            ) -> list[Component]:
                return member(on[(name, socket)], rest, below)

            opened = self._opened(name)
            if path:
                return _at(
                    modules[name], path, opened, prefixes[name], carriers[name], taken, mated
                )
            emitted.add(name)
            return _carried(
                modules[name], opened, prefixes[name], carriers[name], seats[name], taken, mated
            )

        for name in (*(entry.name for entry in self.placed), *(mate.name for mate in self.mates)):
            if name not in emitted:
                out.extend(member(name, (), frozenset()))
        return tuple(out)


def source_mesh_uri(module: Module) -> Callable[[str], str] | None:
    """Resolve every mesh reference in the module's original description context."""
    file = source(module.description)
    if not isinstance(file, PackagedAsset):
        return None
    return lambda reference: description_asset_uri(file.provenanced_asset().uri, reference)


#: What a member mated on one of its sockets carries, following a path into it, leaving out
#: the paths taken elsewhere; ``None`` outside a build.
Mated = Callable[[str, tuple[str, ...], frozenset[tuple[str, ...]]], list[Component]] | None


def _carried(
    module: Module,
    opened: frozenset[str],
    prefix: str,
    rides: str | None,
    seat: tuple[str, str, Pose] | None,
    taken: frozenset[tuple[str, ...]] = frozenset(),
    mated: Mated = None,
) -> list[Component]:
    """A module's own components and its fitted modules', in its declared order, namespaced.

    ``rides`` is the component a root-mounted one rides on; ``seat`` renames the module's root
    link (its own name) to the link it sits on (a rendered name) at a pose. ``taken`` are socket
    paths a module carrying this one slots elsewhere, left out here; ``mated`` gives what sits
    on an opened socket that is fitted or that a :class:`Slot` names.
    """
    paths = [entry.path for entry in module.components if isinstance(entry, Slot)]
    elsewhere = taken | {path for path in paths if len(path) > 1}

    def below(path: tuple[str, ...]) -> frozenset[tuple[str, ...]]:
        n = len(path)
        return frozenset(other[n:] for other in elsewhere if other[:n] == path and len(other) > n)

    out: list[Component] = []
    for entry in module.components:
        if isinstance(entry, Slot):
            if entry.path not in taken:
                out.extend(_at(module, entry.path, opened, prefix, rides, below(entry.path), mated))
            continue
        component = namespaced(entry, prefix, prefix)
        if seat is not None and component.mount.frame == prefix + seat[0]:
            component = replace(
                component,
                mount=replace(component.mount, frame=seat[1]),
                attachment=_restated(component.attachment, seat[2]),
            )
        if rides is not None and isinstance(component.mount, RootMount):
            component = replace(component, mount=MountedOn(rides, component.mount.frame))
        out.append(component)
    for socket in module.sockets:
        path = (socket.name,)
        if path not in paths and path not in taken and socket.fitted is not None:
            out.extend(_at(module, path, opened, prefix, rides, below(path), mated))
    return out


def _at(
    module: Module,
    path: tuple[str, ...],
    opened: frozenset[str],
    prefix: str,
    host: str | None,
    taken: frozenset[tuple[str, ...]],
    mated: Mated,
) -> list[Component]:
    """What sits at ``path`` from ``module``, in the host's names, riding on each socket's
    carrier or else on the host's own: a fitted module's components, or through ``mated`` a
    mated one's; nothing on an opened socket outside a build."""
    socket = module.socket(path[0])
    if socket.name in opened:
        return [] if mated is None else mated(socket.name, path[1:], taken)
    fitted = socket.fitted
    if fitted is None:
        return []
    cut = fitted.description
    assert isinstance(cut, Subtree) and cut.mount_link is not None
    rides = host if socket.carrier is None else prefix + socket.carrier
    if len(path) > 1:
        return _at(fitted, path[1:], frozenset(), prefix, rides, taken, None)
    return _carried(
        fitted,
        frozenset(),
        prefix,
        rides,
        (cut.mount_link, prefix + socket.link, socket.pose),
        taken,
    )


def _restated(attachment: ComponentAttachment, seat: Pose) -> ComponentAttachment:
    """A part's metric facts moved from its own root link into the link it is seated on."""
    part = attachment.part
    if not isinstance(attachment, BodyAttachment) or not isinstance(part, GripperSpec):
        return attachment
    if part.grasp_centre_m is None:
        return attachment
    x, y, z = part.grasp_centre_m
    m = from_xyz_rpy(seat.xyz, seat.rpy)
    centre = (
        m[0] * x + m[1] * y + m[2] * z + m[3],
        m[4] * x + m[5] * y + m[6] * z + m[7],
        m[8] * x + m[9] * y + m[10] * z + m[11],
    )
    return replace(attachment, part=replace(part, grasp_centre_m=centre))


def _sites(
    module: Module, opened: frozenset[str], prefix: str, seat: tuple[str, str, Pose] | None
) -> tuple[BodySite, ...]:
    own = tuple(
        replace(
            site,
            name=prefix + site.name,
            component_id=ComponentId(prefix + site.component_id),
            link=seat[1] if seat is not None and site.link == seat[0] else prefix + site.link,
            pose=seat[2].compose(site.pose)
            if seat is not None and site.link == seat[0]
            else site.pose,
        )
        for site in module.sites
    )
    fitted: list[BodySite] = []
    for socket in module.sockets:
        if socket.fitted is None or socket.name in opened:
            continue
        cut = socket.fitted.description
        assert isinstance(cut, Subtree) and cut.mount_link is not None
        fitted.extend(
            _sites(
                socket.fitted,
                frozenset(),
                prefix,
                (cut.mount_link, prefix + socket.link, socket.pose),
            )
        )
    return (*own, *fitted)


def _frames(module: Module, opened: frozenset[str], prefix: str) -> tuple[Frame, ...]:
    """The frames a module and the modules still fitted on it add, named like its links."""
    own = tuple(
        replace(frame, name=prefix + frame.name, parent=prefix + frame.parent)
        for frame in module.frames
    )
    return own + tuple(
        frame
        for socket in module.sockets
        if socket.fitted is not None and socket.name not in opened
        for frame in _frames(socket.fitted, frozenset(), prefix)
    )


def carrier(
    link: str, parents: Mapping[str, tuple[str, str]], owners: Mapping[str, str]
) -> str | None:
    """The component whose joints move ``link``: the owner of the nearest joint above it.

    ``None`` when no component's joint lies above the link (it hangs off a fixed root). A
    component mounted on an ancestor link does not carry it: two arms on a chest do not move
    the head above the chest; the torso below it does.
    """
    current = link
    while current in parents:
        current, joint = parents[current]
        if joint in owners:
            return owners[joint]
    return None


def _bytes(description: Description) -> bytes:
    match description:
        case bytes():
            return description
        case Subtree():
            return description.urdf()
        case _:
            return description.path().read_bytes()


@dataclass(frozen=True, slots=True)
class Box:
    """A solid box, metres along x, y and z."""

    size: tuple[float, float, float]

    def inertia(self, mass: float) -> tuple[float, float, float]:
        x, y, z = self.size
        return (
            mass * (y * y + z * z) / 12,
            mass * (x * x + z * z) / 12,
            mass * (x * x + y * y) / 12,
        )

    @property
    def height(self) -> float:
        return self.size[2]

    def element(self) -> ET.Element:
        return ET.Element("box", {"size": " ".join(_number(v) for v in self.size)})


@dataclass(frozen=True, slots=True)
class Cylinder:
    """A solid cylinder along z, metres."""

    radius: float
    length: float

    def inertia(self, mass: float) -> tuple[float, float, float]:
        side = mass * (3 * self.radius * self.radius + self.length * self.length) / 12
        return (side, side, mass * self.radius * self.radius / 2)

    @property
    def height(self) -> float:
        return self.length

    def element(self) -> ET.Element:
        return ET.Element(
            "cylinder", {"radius": _number(self.radius), "length": _number(self.length)}
        )


Shape = Box | Cylinder


def _number(value: float) -> str:
    return repr(float(value)).removesuffix(".0")


def rigid_module(
    module_id: str,
    label: str,
    *,
    shape: Shape,
    mass_kg: float,
    plug: InterfaceId | None,
    sockets: Mapping[str, InterfaceId] | None = None,
    base: Pose | None = None,
) -> Module:
    """A passive element: one rigid solid rising along +z from its plug face.

    The description has one link, ``mount``, whose frame is the plug's; the solid stands on it,
    or on ``base`` when the plug's frame is not its face. The solid's inertia is the solid's,
    about its centre. Each named socket sits on the top face (an adapter plate's other side, a
    bracket's camera thread); a fingertip pad or a spacer offers none.
    """
    dimensions = shape.size if isinstance(shape, Box) else (shape.radius, shape.length)
    if (
        not math.isfinite(mass_kg)
        or mass_kg <= 0.0
        or not all(math.isfinite(value) and value > 0.0 for value in dimensions)
    ):
        raise CompositionError(module_id, "a rigid element needs a positive mass and size")
    robot = ET.Element("robot", {"name": module_id})
    link = ET.SubElement(robot, "link", {"name": "mount"})
    middle, top = Pose((0.0, 0.0, shape.height / 2)), Pose((0.0, 0.0, shape.height))
    if base is not None:
        middle, top = base.compose(middle), base.compose(top)
    centre = middle.origin()
    inertial = ET.SubElement(link, "inertial")
    ET.SubElement(inertial, "origin", centre)
    ET.SubElement(inertial, "mass", {"value": _number(mass_kg)})
    ixx, iyy, izz = shape.inertia(mass_kg)
    ET.SubElement(
        inertial,
        "inertia",
        {
            "ixx": _number(ixx),
            "ixy": "0",
            "ixz": "0",
            "iyy": _number(iyy),
            "iyz": "0",
            "izz": _number(izz),
        },
    )
    for tag in ("visual", "collision"):
        element = ET.SubElement(link, tag)
        ET.SubElement(element, "origin", centre)
        geometry = ET.SubElement(element, "geometry")
        geometry.append(shape.element())
    ET.indent(robot, space="  ")
    return Module(
        module_id=ModuleId(module_id),
        label=label,
        description=ET.tostring(robot, encoding="utf-8", xml_declaration=True) + b"\n",
        plug=plug,
        sockets=tuple(
            Socket(name, interface, "mount", top) for name, interface in (sockets or {}).items()
        ),
    )


def adapter_plate(plug: InterfaceId, takes: InterfaceId, *, thickness_m: float = 0.01) -> Module:
    """A nominal plate that joins two interfaces: it bolts to ``plug`` and offers ``takes``.

    A 70 mm, 50 g disc from one mating face to the other, their y axes in line, so a jaw closes
    along the line the host's own did. It is a design placeholder, not a drawn part: when the real
    bracket exists, pass its own module. Both interfaces must have a captured
    :attr:`~MechanicalInterface.face`; one without is refused by name, never guessed.
    """
    name = f"adapter-{plug}-to-{takes}"
    plate = rigid_module(
        name,
        f"Nominal adapter plate, {interface_label(plug)} to {interface_label(takes)}",
        shape=Cylinder(radius=0.035, length=thickness_m),
        mass_kg=0.05,
        plug=plug,
        sockets={"tool": takes},
        base=_face(plug, name),
    )
    (top,) = plate.sockets
    seat = replace(top, pose=top.pose.compose(_face(takes, name).inverse()))
    # What the plate carries takes the plate's place in the state order.
    return replace(plate, sockets=(seat,), components=(Slot(seat.name),))


def _face(interface: InterfaceId, name: str) -> Pose:
    record = MECHANICAL_INTERFACES.get(interface)
    if record is None or record.face is None:
        raise CompositionError(name, f"the mating face of {interface!r} is not captured")
    return record.face
