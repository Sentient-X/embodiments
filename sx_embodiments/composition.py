"""Compose complete bodies and modules without a special case for pairs or robot families.

A composition places **members** in one root link: complete bodies (any registered or composed
:class:`Embodiment`) and single modules (a camera, a plate), each at a pose on the root or on a
link of a member placed before it. The result is a normal :class:`Embodiment` that carries the
:class:`Composition` it was rendered from, so what follows from the members (which way the whole
faces, whose units and measurements belong where) follows the body, and the recipe is a small
document any host holding the members renders again (:func:`compose_document`).
"""

from __future__ import annotations

import math
from collections.abc import Callable, Mapping
from dataclasses import dataclass, replace
from functools import partial
from itertools import pairwise
from types import MappingProxyType
from typing import Final
from xml.etree import ElementTree as ET

from sx_contracts import AssetFormat, AssetRole, ComponentId, ProvenancedAsset, decode
from sx_contracts.identity import JsonValue

from .assembly import Assembly, Member, Pose
from .assets import PackagedAsset, description_asset_uri, generated_description
from .compose import Component, Direction, EmbodimentDefinition, OperatorMount, state_space
from .description import joint_names
from .embodiment import Embodiment, portable_component
from .errors import (
    CompositionError,
    EmbodimentSchemaError,
    SocketError,
    UnknownEmbodimentError,
)
from .identity import EmbodimentId, EmbodimentKind, EmbodimentName, Lineage
from .kinematics import from_xyz_rpy
from .mechanical import Build, InterfaceId, Module, Placed, carrier, source, source_mesh_uri
from .parts import ChainSpec, GripperSpec, MobileBaseSpec
from .sites import BodySite

#: The link every composed body's members are placed in.
ROOT: Final = "assembly"
#: What joins a member's name to one of its links, and to one of its component instances.
FRAME_SEPARATOR: Final = "/"
INSTANCE_SEPARATOR: Final = "."
COMPOSITION_SCHEMA: Final = "sx.composition/v1"
#: The root link of a module placed as a member: what its own root link is seated on.
MODULE_SEAT: Final = "seat"
#: Arithmetic leaves a level body this far off level, and a path's start this far off zero.
_LEVEL: Final = 1e-9


@dataclass(frozen=True, slots=True)
class Waypoint:
    """Where a base has driven to at one time: its shift on the floor and its heading, metres
    and radians, from where its body was placed and in the axes it was placed with."""

    at_s: float
    x: float
    y: float
    heading: float

    def __post_init__(self) -> None:
        if not all(map(math.isfinite, (self.at_s, self.x, self.y, self.heading))):
            raise CompositionError("placement", "a waypoint is four finite values")


@dataclass(frozen=True, slots=True)
class PlacedEmbodiment:
    """A complete body, or one module (a camera, a plate), and where it stands, metres and
    radians: on a scene's root, a composite's root or a member's link.

    A body that is bolted, clamped or stood there stays. One whose base drives
    (:attr:`Embodiment.has_mobile_base`) may also say where it goes from there."""

    embodiment: Embodiment | Module
    xyz: tuple[float, float, float] = (0.0, 0.0, 0.0)
    rpy: tuple[float, float, float] = (0.0, 0.0, 0.0)
    #: A namespaced link of an earlier member ("torso/head_link"); the root when None.
    parent: str | None = None
    #: The path its base drives over a level floor, in order of time and from where it is
    #: placed; empty for a body that stays there.
    drives: tuple[Waypoint, ...] = ()

    def __post_init__(self) -> None:
        if any(
            len(vector) != 3 or not all(map(math.isfinite, vector))
            for vector in (self.xyz, self.rpy)
        ):
            raise CompositionError("placement", "xyz and rpy must each contain three finite values")
        if not self.drives:
            return
        if not (isinstance(self.embodiment, Embodiment) and self.embodiment.has_mobile_base):
            raise CompositionError("placement", "only a body on a base that drives has a path")
        if max(map(abs, self.rpy[:2])) > _LEVEL:
            raise CompositionError("placement", "a body that drives stands upright on its floor")
        first = self.drives[0]
        if max(map(abs, (first.x, first.y, first.heading))) > _LEVEL:
            raise CompositionError("placement", "a path starts where its body is placed")
        if any(after.at_s <= before.at_s for before, after in pairwise(self.drives)):
            raise CompositionError("placement", "a path's waypoints are in order of time")


@dataclass(frozen=True, slots=True, eq=False)
class Composition:
    """How a composed body was made: each member, where it stands, and which way the whole
    faces. A composed :class:`Embodiment` carries its own (``body.composition``), outside its
    identity.

    ``front`` is the body's front along its root link, whose z is up
    (:func:`sx_embodiments.frames.root_axes`): given, or the one front every member standing
    on the root faces. Members that face different ways leave it ``None`` and the composer
    says which is the front.
    """

    name: str
    label: str
    kind: EmbodimentKind
    members: Mapping[str, PlacedEmbodiment]
    front: Direction | None

    def member(self, namespace: str) -> Embodiment | Module:
        placed = self.members.get(namespace)
        if placed is None:
            raise CompositionError(self.name, f"{namespace!r} is not a member")
        return placed.embodiment

    def frame(self, namespace: str, link: str) -> str:
        """A member's link as the composed description names it."""
        self.member(namespace)
        return f"{namespace}{FRAME_SEPARATOR}{link}"

    def instance(self, namespace: str, instance: str) -> str:
        """A member's component instance, state name or camera as the composed body names it."""
        self.member(namespace)
        return f"{namespace}{INSTANCE_SEPARATOR}{instance}"

    def owner(self, frame: str) -> tuple[str, str] | None:
        """The member a composed link belongs to and the link's own name there; ``None`` for
        the root."""
        namespace, separator, link = frame.partition(FRAME_SEPARATOR)
        if not separator or namespace not in self.members:
            return None
        return namespace, link

    def to_dict(self) -> dict[str, JsonValue]:
        """The recipe as a document: bodies by id and modules by module id, so any host that
        holds them renders the same composed body (:func:`compose_document`)."""
        members: list[JsonValue] = []
        for namespace, placed in self.members.items():
            member = placed.embodiment
            members.append(
                {
                    "name": namespace,
                    "embodiment": str(member.id) if isinstance(member, Embodiment) else None,
                    "module": str(member.module_id) if isinstance(member, Module) else None,
                    "xyz": list(placed.xyz),
                    "rpy": list(placed.rpy),
                    "parent": placed.parent,
                }
            )
        return {
            "schema": COMPOSITION_SCHEMA,
            "name": self.name,
            "label": self.label,
            "kind": self.kind.value,
            "front": None if self.front is None else self.front.value,
            "members": members,
        }


def _no_modules(module_id: str) -> Module:
    raise CompositionError("composition", f"no module {module_id!r} was supplied")


def compose_document(
    document: Mapping[str, object],
    bodies: Callable[[EmbodimentId], Embodiment],
    modules: Callable[[str], Module] = _no_modules,
) -> Embodiment:
    """Render a :meth:`Composition.to_dict` recipe; ``bodies`` answers each member body by id
    and ``modules`` each member module by its module id."""
    entry = decode.exactly(
        document,
        {"schema", "name", "label", "kind", "front", "members"},
        where="composition",
        error=EmbodimentSchemaError,
    )
    if decode.text(entry, "schema") != COMPOSITION_SCHEMA:
        raise EmbodimentSchemaError("unsupported composition schema")
    members: dict[str, PlacedEmbodiment] = {}
    for item in decode.documents(entry, "members"):
        member = decode.exactly(
            item,
            {"name", "embodiment", "module", "xyz", "rpy", "parent"},
            where="composition member",
            error=EmbodimentSchemaError,
        )
        xyz, rpy = decode.numbers(member, "xyz"), decode.numbers(member, "rpy")
        if len(xyz) != 3 or len(rpy) != 3:
            raise EmbodimentSchemaError("a composition member's xyz and rpy are three numbers")
        namespace = decode.text(member, "name")
        if namespace in members:
            raise EmbodimentSchemaError(f"composition member {namespace!r} is placed twice")
        body, module, parent = member["embodiment"], member["module"], member["parent"]
        if (body is None) == (module is None) or not isinstance(body or module, str):
            raise EmbodimentSchemaError("a composition member is one body id or one module id")
        if parent is not None and not isinstance(parent, str):
            raise EmbodimentSchemaError("a composition member's parent is a link name or null")
        members[namespace] = PlacedEmbodiment(
            bodies(EmbodimentId(body)) if isinstance(body, str) else modules(str(module)),
            (xyz[0], xyz[1], xyz[2]),
            (rpy[0], rpy[1], rpy[2]),
            parent,
        )
    front = entry["front"]
    try:
        kind = EmbodimentKind(decode.text(entry, "kind"))
        facing = None if front is None else Direction(front)
    except ValueError as error:
        raise EmbodimentSchemaError(f"invalid composition: {error}") from error
    return compose_embodiments(
        decode.text(entry, "name"),
        members,
        label=decode.text(entry, "label"),
        kind=kind,
        front=facing,
    )


_FRONTS: Final = {
    Direction.POS_X: (1.0, 0.0, 0.0),
    Direction.NEG_X: (-1.0, 0.0, 0.0),
    Direction.POS_Y: (0.0, 1.0, 0.0),
    Direction.NEG_Y: (0.0, -1.0, 0.0),
}
#: A member's front within this of a root axis faces along that axis.
_FACING_TOLERANCE: Final = 1e-6


def _facing(members: Mapping[str, PlacedEmbodiment]) -> Direction | None:
    """The one front every body standing on the root faces, in the root's axes; ``None`` when
    no such member declares a front, one is turned off the root's axes, or two differ."""
    from .known import facing

    found: set[Direction] = set()
    for placed in members.values():
        if placed.parent is not None or not isinstance(placed.embodiment, Embodiment):
            continue
        try:
            front = facing(placed.embodiment)
        except UnknownEmbodimentError:
            continue
        if front is None:
            continue
        turn = from_xyz_rpy((0.0, 0.0, 0.0), placed.rpy)
        x, y, _ = _FRONTS[front]
        turned = (turn[0] * x + turn[1] * y, turn[4] * x + turn[5] * y, turn[8] * x + turn[9] * y)
        along = [
            direction
            for direction, axis in _FRONTS.items()
            if all(abs(a - b) < _FACING_TOLERANCE for a, b in zip(turned, axis, strict=True))
        ]
        if not along:
            return None
        found.add(along[0])
    return found.pop() if len(found) == 1 else None


@dataclass(frozen=True, slots=True)
class _Rendered:
    """One member as composition reads it, a body and a module alike: its description, the
    asset mesh references in it resolve against, its components in its own names, and which
    description joint each state coordinate is."""

    urdf: bytes
    uri: str
    components: tuple[Component, ...]
    sites: tuple[BodySite, ...]
    operator_mounts: tuple[OperatorMount, ...]
    assets: tuple[ProvenancedAsset, ...]
    joints: tuple[tuple[str, str], ...]


def _render_build(build: Build, name: str, sources: tuple[ProvenancedAsset, ...]) -> _Rendered:
    if build.root is None:
        raise CompositionError(name, "a runtime composition is a rooted build")
    urdf = build.assembly(mesh_uri=source_mesh_uri).urdf()
    components = build.components()
    retained_sources: dict[tuple[str, str], ProvenancedAsset] = {}
    packaged = [
        asset
        for component in components
        if isinstance(component.part, ChainSpec | GripperSpec | MobileBaseSpec)
        for asset in component.part.assets
    ]
    for entry in (*build.placed, *build.mates):
        file = source(entry.module.description)
        if isinstance(file, PackagedAsset):
            packaged.append(file)
    for provenanced in (*(asset.provenanced_asset() for asset in packaged), *sources):
        retained = replace(provenanced, asset=replace(provenanced.asset, role=AssetRole.OTHER))
        retained_sources[(retained.uri, str(retained.sha256))] = retained
    description = generated_description(urdf, tuple(retained_sources.values()))
    portable = tuple(portable_component(component) for component in components)
    state = state_space(name, portable)
    return _Rendered(
        urdf,
        description.uri,
        portable,
        build.sites(),
        (),
        (*retained_sources.values(), description),
        tuple(
            (str(coordinate.instance), joint)
            for coordinate, joint in zip(
                state.coordinates, joint_names(portable, state, urdf), strict=True
            )
        ),
    )


def _render(member: Embodiment | Module) -> _Rendered:
    if isinstance(member, Module):
        name = str(member.module_id)
        seated = Build(
            placed=(Placed("module", member, namespaced=False),), robot=name, root=MODULE_SEAT
        )
        return _render_build(seated, name, ())
    return _Rendered(
        member.urdf_bytes,
        member.urdf.uri,
        member.components,
        member.sites,
        member.operator_mounts,
        member.assets,
        tuple(
            (str(coordinate.instance), joint)
            for coordinate, joint in zip(member.state.coordinates, member.joint_names, strict=True)
        ),
    )


def compose_embodiments(
    name: str,
    members: Mapping[str, PlacedEmbodiment],
    *,
    label: str,
    kind: EmbodimentKind = EmbodimentKind.ROBOT,
    front: Direction | None = None,
) -> Embodiment:
    """Namespace and place any number of bodies and modules, preserving optics and joint
    facts.

    Member order is state order. A member mounts on the composite root or, through
    PlacedEmbodiment.parent, on any link of a member placed before it (a camera head on
    a humanoid's neck, a camera on a wrist). The resulting body is a normal Embodiment that
    carries its :class:`Composition`; generated URDF bytes are retained in the digest-checked
    asset cache. This operation declares geometry only: it neither commissions devices nor
    grants motion authority.
    """
    if not members:
        raise CompositionError(name, "composition needs at least one member")
    if any(placed.drives for placed in members.values()):
        raise CompositionError(name, "a composed body is rigid: a member on a path is placed apart")
    if any(
        not namespace or FRAME_SEPARATOR in namespace or INSTANCE_SEPARATOR in namespace
        for namespace in members
    ):
        raise CompositionError(
            name,
            f"a member's name is non-empty, without {FRAME_SEPARATOR!r} or {INSTANCE_SEPARATOR!r}",
        )
    rendered_members = {
        namespace: _render(placed.embodiment) for namespace, placed in members.items()
    }
    assembly = Assembly(
        robot=name,
        root=ROOT,
        separator=FRAME_SEPARATOR,
        members=tuple(
            Member(
                namespace,
                rendered_members[namespace].urdf,
                Pose(placed.xyz, placed.rpy),
                parent=placed.parent,
                mesh_uri=partial(description_asset_uri, rendered_members[namespace].uri),
            )
            for namespace, placed in members.items()
        ),
    )
    urdf = assembly.urdf()
    rendered = ET.fromstring(urdf)
    parents = {
        child.attrib["link"]: (parent.attrib["link"], joint.attrib["name"])
        for joint in rendered.findall("joint")
        if (child := joint.find("child")) is not None
        and (parent := joint.find("parent")) is not None
    }
    # Which component's motion each rendered joint is: its state coordinates, and the mimic
    # joints that follow one of them.
    owners = {
        assembly.prefix(namespace) + joint: f"{namespace}{INSTANCE_SEPARATOR}{instance}"
        for namespace, member in rendered_members.items()
        for instance, joint in member.joints
    }
    for joint in rendered.findall("joint"):
        mimic = joint.find("mimic")
        if mimic is not None and mimic.get("joint") in owners:
            owners[joint.attrib["name"]] = owners[mimic.attrib["joint"]]
    components: list[Component] = []
    assets: dict[tuple[str, str], ProvenancedAsset] = {}
    operator_mounts: list[OperatorMount] = []
    sites: list[BodySite] = []
    for namespace, placed in members.items():
        member = rendered_members[namespace]
        prefix = assembly.prefix(namespace)
        rides = None if placed.parent is None else carrier(placed.parent, parents, owners)
        components.extend(
            assembly.components_of(
                namespace,
                member.components,
                instance_separator=INSTANCE_SEPARATOR,
                carrier=rides,
            )
        )
        sites.extend(
            replace(
                site,
                name=prefix + site.name,
                component_id=ComponentId(f"{namespace}{INSTANCE_SEPARATOR}{site.component_id}"),
                link=prefix + site.link,
            )
            for site in member.sites
        )
        operator_mounts.extend(
            replace(
                mount,
                root_frame=prefix + mount.root_frame,
                attachment_frame=prefix + mount.attachment_frame,
            )
            for mount in member.operator_mounts
        )
        for asset in member.assets:
            retained = (
                replace(asset, asset=replace(asset.asset, role=AssetRole.OTHER))
                if (
                    asset.asset.format is AssetFormat.URDF
                    and asset.asset.role is AssetRole.DESCRIPTION
                )
                else asset
            )
            assets[(retained.uri, str(retained.sha256))] = retained
    description = generated_description(urdf, tuple(assets.values()))
    composed = Embodiment(
        name=EmbodimentName(name),
        label=label,
        kind=kind,
        lineage=Lineage(family="composition"),
        components=tuple(components),
        assets=(*assets.values(), description),
        operator_mounts=tuple(operator_mounts),
        sites=tuple(sites),
    ).with_assets((*assets.values(), description), urdf=urdf)
    joint_names(composed.components, composed.state, urdf)
    recipe = Composition(
        name,
        label,
        kind,
        MappingProxyType(dict(members)),
        front if front is not None else _facing(members),
    )
    return composed.made_by(recipe)


def compose_build(
    build: Build,
    *,
    name: str,
    label: str,
    kind: EmbodimentKind = EmbodimentKind.ROBOT,
    front: Direction | None = None,
    sources: tuple[ProvenancedAsset, ...] = (),
) -> Embodiment:
    """A body made of modules at runtime: a gripper on another robot's flange, a camera on a
    wrist, a neck in a head's place, as one normal Embodiment.

    The build renders with each module's mesh references resolved to its packaged source, and
    the generated description is retained like :func:`compose_embodiments`' with every source's
    licence. Every interface check is the build's own; this declares geometry only.
    ``front`` is which way the body faces along the build's root, stated or not known.
    ``sources`` are the files of modules authored outside the registry (their description
    bytes name their meshes by Catalog location), retained beside the packaged ones.
    """
    definition = EmbodimentDefinition(
        name=EmbodimentName(name),
        label=label,
        kind=kind,
        lineage=Lineage(family="composition"),
        build=build,
        front=front,
    )
    return _compose_definition(definition, sources)


def _compose_definition(
    definition: EmbodimentDefinition, sources: tuple[ProvenancedAsset, ...]
) -> Embodiment:
    """Render a definition made at runtime; the body carries it, so it can be refitted again."""
    rendered = _render_build(definition.build, str(definition.name), sources)
    composed = Embodiment(
        name=definition.name,
        label=definition.label,
        kind=definition.kind,
        lineage=definition.lineage,
        components=rendered.components,
        assets=rendered.assets,
        rates=definition.rates,
        base_mount=definition.base_mount,
        operator_mounts=definition.operator_mounts,
        sites=rendered.sites,
    ).with_assets(rendered.assets, urdf=rendered.urdf)
    joint_names(composed.components, composed.state, rendered.urdf)
    return composed.made_by(definition)


Adapter = Callable[[InterfaceId, InterfaceId], Module]
"""Makes the part between two interfaces: the first is its plug, the second what it offers
(:func:`~sx_embodiments.mechanical.adapter_plate`, or a caller's own drawn bracket)."""


def hand_tools(body: Embodiment) -> Mapping[str, Module]:
    """``body``'s own hands as tools :func:`refit` puts on an arm, by the hand's name in
    :func:`~sx_embodiments.anatomy.anatomy`: ``hand_tools(rig)["left"]`` is the rig's left hand.

    The body's definition declares them. One that declares none has none, and neither has a body
    that carries no definition: one read back from its document."""
    from .anatomy import anatomy

    declared = {} if body.definition is None else dict(body.definition.hand_tools)
    return MappingProxyType(
        {
            hand.name: declared[hand.tool.component]
            for hand in (anatomy(body).hands if declared else ())
            if hand.tool.component in declared
        }
    )


def refit(
    body: Embodiment,
    tools: Mapping[str, Module],
    *,
    name: str,
    label: str,
    adapter: Adapter | None = None,
    sources: tuple[ProvenancedAsset, ...] = (),
) -> Embodiment:
    """``body`` with each named hand's tool changed: this body, with that tool on that hand.

    ``tools`` is keyed by the hand's name in :func:`~sx_embodiments.anatomy.anatomy`. A tool is
    any module with a plug. It goes on the arm's flange in place of what is there, the vendor's
    gripper or an earlier refit's; every other part, name and state coordinate stays. The new
    tool's components are named after the arm (``left_arm_tool_jaw``).

    A tool whose plug is not the flange's interface is refused
    (:class:`~sx_embodiments.errors.InterfaceMismatchError`) unless ``adapter`` makes the part
    between them. The result is a body of its own, with a new name: what was checked, recorded
    or calibrated on ``body`` was measured with the old tool, so none of it is carried over.
    """
    from .anatomy import anatomy

    definition = body.definition
    if definition is None:
        raise CompositionError(
            name,
            f"{body.name} carries no build to refit: refit the registry's body or a "
            "composition's member, then compose",
        )
    if str(body.name) == name:
        raise CompositionError(name, "a refitted body is another body and needs its own name")
    if not tools:
        raise CompositionError(name, "a refit names at least one hand")
    build = definition.build.rooted(name.replace("-", "_"))
    hands = {hand.name: hand for hand in anatomy(body).hands}
    for hand_name, tool in tools.items():
        hand = hands.get(hand_name)
        if hand is None:
            raise CompositionError(
                name, f"{body.name} has no hand {hand_name!r}; it has {', '.join(hands) or 'none'}"
            )
        if hand.held or hand.arm is None:
            raise CompositionError(
                name, f"{body.name}'s {hand_name!r} is on no arm, so it has no flange to refit"
            )
        fits = [
            seat
            for seat in build.seats()
            if seat.rides == hand.arm
            and seat.socket.carrier is not None
            and (hand.gripper is None or hand.tool.component in seat.carries)
        ]
        if len(fits) != 1:
            offered = ", ".join("/".join(seat.path) for seat in fits) or "none"
            raise SocketError(
                name, f"{hand.arm!r} must offer one flange for {hand_name!r}; it offers {offered}"
            )
        (seat,) = fits
        chain = [(f"{hand.arm}_tool", tool)]
        if adapter is not None and tool.plug is not None and tool.plug != seat.socket.interface:
            chain.insert(0, (f"{hand.arm}_adapter", adapter(seat.socket.interface, tool.plug)))
        build = build.fit(seat, *chain)
    return _compose_definition(
        EmbodimentDefinition(
            name=EmbodimentName(name),
            label=label,
            kind=definition.kind,
            lineage=Lineage(family="composition"),
            build=build,
            rates=definition.rates,
            base_mount=definition.base_mount,
            operator_mounts=definition.operator_mounts,
            front=definition.front,
        ),
        sources,
    )
