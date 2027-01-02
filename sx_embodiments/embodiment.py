"""One immutable embodiment over one authoritative typed component graph."""

from __future__ import annotations

import copy
import dataclasses
import hashlib
import json
import xml.etree.ElementTree as ET
from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path, PurePosixPath
from typing import TYPE_CHECKING, Final, cast

from sx_contracts import CapabilityProfile, CapabilitySet, ComponentCapabilities, decode
from sx_contracts.assets import (
    AssetFormat,
    AssetIntegrityError,
    AssetProvenance,
    AssetRef,
    AssetRole,
    ProvenancedAsset,
    validate_logical_path,
)
from sx_contracts.content import ContentBlob, Sha256Digest
from sx_contracts.identity import JsonObject, content_id
from sx_contracts.identity import canonical_json as canonical_document

from .assets import PACKAGE_URI_PREFIX, PackagedAsset, resolve_asset
from .compose import (
    BaseMount,
    BodyAttachment,
    Component,
    ComponentRole,
    Direction,
    EmbodimentDefinition,
    LeaderAttachment,
    MountedOn,
    MountKind,
    OperatorMount,
    OperatorSite,
    RootMount,
    SensorAttachment,
    SupportEdge,
    camera_bindings,
    state_space,
    validate_components,
    validate_operator_mounts,
)
from .curves import Curve1D, Knot
from .description import joint_names as description_joint_names
from .errors import (
    AssetDigestMismatchError,
    EmbodimentSchemaError,
    LayoutError,
    MissingUrdfError,
)
from .identity import EmbodimentId, EmbodimentKind, EmbodimentName, Lineage, PartId
from .kinematics import JointType, Kinematics
from .layout import (
    UNDOCUMENTED_DRIVE_REASON,
    UNDOCUMENTED_OBSERVATION_REASON,
    ActuationBinding,
    ActuatorBinding,
    ActuatorBus,
    ActuatorFeedback,
    ActuatorModel,
    Bounds,
    BusPort,
    DirectDrive,
    EncoderReadout,
    IntegratedDrive,
    JointAxis,
    JointLayout,
    LinkageDrive,
    ObservationBinding,
    Passive,
    StateSpace,
    Unbounded,
    UndocumentedDrive,
    Unobserved,
    VendorReadout,
    unit_from_document,
    unit_to_document,
)
from .parts import (
    CameraBinding,
    CameraModality,
    CameraOptics,
    CameraOpticsAuthority,
    CameraSpec,
    ChainSpec,
    ControlRates,
    DeviceSpec,
    FactSource,
    ForceTorqueSpec,
    GraspKind,
    GripperSpec,
    InertialQuantity,
    InertialSpec,
    Limb,
    MimicJoint,
    MobileBaseSpec,
    Part,
    PhysicalSpec,
    SensorModel,
)
from .sites import BodySite

if TYPE_CHECKING:
    from .composition import Composition

SCHEMA_VERSION = 16


@dataclass(slots=True)
class _Derived:
    """What one embodiment's content determines but costs to derive: its id (a digest of the
    whole document), its state space, and its description's verified path, bytes and joint
    order (a resolve, a digest check, a validation and a URDF parse). Every fact is a function
    of the id, since the id digests the whole document and assets are content-addressed, so
    one record per id serves every instance in the process, whichever codec built it."""

    id: EmbodimentId
    state: StateSpace | None = None
    description: tuple[Path, bytes] | None = None
    joint_names: tuple[str, ...] | None = None


_DERIVED: dict[EmbodimentId, _Derived] = {}


@dataclass(frozen=True, slots=True)
class Embodiment:
    """A complete, content-addressed hardware revision.

    The component graph is the sole morphology. State order, roles, camera bindings,
    capabilities, and single-arm projections are derived from it. Friendly names are
    catalog aliases; ``id`` is the digest of the complete current-schema document.

    Constructed through the registry, validated assembly, composition, or the checked
    document codec. Derived state, camera and capability views share these same facts.
    """

    name: EmbodimentName
    label: str
    kind: EmbodimentKind
    lineage: Lineage
    components: tuple[Component, ...]
    assets: tuple[ProvenancedAsset, ...]
    rates: ControlRates | None = None
    base_mount: BaseMount | None = None
    operator_mounts: tuple[OperatorMount, ...] = ()
    sites: tuple[BodySite, ...] = ()
    schema_version: int = SCHEMA_VERSION
    # How a composed body was made, set by the composer (:attr:`composition`). Outside the
    # constructor, equality, the id and the document, and typed opaquely so a codec that
    # reads this class's fields (the Catalog's request schemas) never meets it.
    _recipe: object | None = field(default=None, init=False, repr=False, compare=False)
    # The facts derived from this content, shared by every instance with the same id; set on
    # first use, outside equality, hashing and the document.
    _derived: _Derived | None = field(default=None, init=False, repr=False, compare=False)

    def __post_init__(self) -> None:
        if type(self.schema_version) is not int or self.schema_version != SCHEMA_VERSION:
            raise EmbodimentSchemaError(
                f"unsupported embodiment schema_version: {self.schema_version!r}"
            )
        if not str(self.name).strip():
            raise EmbodimentSchemaError("embodiment name must not be empty")
        if not self.label.strip():
            raise EmbodimentSchemaError("embodiment label must not be empty")
        if not self.lineage.family.strip():
            raise EmbodimentSchemaError("embodiment family must not be empty")
        if not self.assets:
            raise EmbodimentSchemaError("embodiment must reference at least one asset")
        for asset in self.assets:
            uri = asset.asset.uri
            if uri.startswith(PACKAGE_URI_PREFIX):
                # A packaged asset's URI names a file of the tree: it may not leave it.
                try:
                    validate_logical_path(PurePosixPath(uri.removeprefix(PACKAGE_URI_PREFIX)))
                except AssetIntegrityError as error:
                    raise EmbodimentSchemaError(
                        f"invalid packaged asset uri {uri!r}: {error}"
                    ) from None
        identities = {
            (
                asset.asset.location,
                asset.asset.content,
                asset.asset.role,
                asset.asset.logical_path,
                asset.provenance,
            )
            for asset in self.assets
        }
        if len(identities) != len(self.assets):
            raise EmbodimentSchemaError("embodiment contains duplicate asset references")
        urdfs = tuple(
            asset
            for asset in self.assets
            if asset.asset.format is AssetFormat.URDF and asset.asset.role is AssetRole.DESCRIPTION
        )
        if len(urdfs) != 1:
            raise MissingUrdfError(str(self.name), len(urdfs))
        validate_components(str(self.name), self.kind, self.components)
        validate_operator_mounts(str(self.name), self.kind, self.operator_mounts)
        if len({site.name for site in self.sites}) != len(self.sites):
            raise EmbodimentSchemaError("body site names must be unique")
        components = {component.component_id for component in self.components}
        for site in self.sites:
            if site.component_id not in components:
                raise EmbodimentSchemaError(
                    f"site {site.name!r} names absent component {site.component_id!r}"
                )

    def site(self, name: str) -> BodySite:
        """The explicitly declared physical site; missing sites are never inferred."""
        for site in self.sites:
            if site.name == name:
                return site
        raise EmbodimentSchemaError(f"{self.name}: no declared body site {name!r}")

    def _facts(self) -> _Derived:
        derived = self._derived
        if derived is None:
            identity = content_id(EmbodimentId, cast("JsonObject", self._content_dict()))
            derived = _DERIVED.setdefault(identity, _Derived(identity))
            object.__setattr__(self, "_derived", derived)
        return derived

    @property
    def id(self) -> EmbodimentId:
        return self._facts().id

    @property
    def composition(self) -> Composition | None:
        """How a composed body was made (:class:`sx_embodiments.composition.Composition`): its
        members, where each stands and which way the whole faces. The id digests what the
        recipe rendered, not the recipe, so a body read back from its document, or changed
        with ``replace``, has none until its recipe composes it again (``compose_document``).
        """
        if isinstance(self._recipe, EmbodimentDefinition):
            return None
        return cast("Composition | None", self._recipe)

    @property
    def definition(self) -> EmbodimentDefinition | None:
        """The definition the body was built from: its modules, their sockets and which way it
        faces, which is what a tool is refitted from
        (:func:`sx_embodiments.composition.refit`). Outside the id like :attr:`composition`,
        and absent for the same reasons: a body read from its document has none."""
        return self._recipe if isinstance(self._recipe, EmbodimentDefinition) else None

    def made_by(self, recipe: Composition | EmbodimentDefinition) -> Embodiment:
        """The same body, carrying how it was made. Its own instance: a recipe belongs to one
        body, never to every body with its content."""
        carried = dataclasses.replace(self)
        object.__setattr__(carried, "_recipe", recipe)
        return carried

    @property
    def state(self) -> StateSpace:
        facts = self._facts()
        if facts.state is None:
            facts.state = state_space(str(self.name), self.components)
        return facts.state

    @property
    def cameras(self) -> tuple[CameraBinding, ...]:
        return camera_bindings(self.components)

    @property
    def capabilities(self) -> CapabilityProfile:
        return CapabilityProfile(
            tuple(
                ComponentCapabilities(
                    component.component_id,
                    CapabilitySet(component.capabilities),
                )
                for component in self.components
                if component.capabilities
            )
        )

    @property
    def policy_hz(self) -> float | None:
        return self.rates.policy_hz if self.rates is not None else None

    @property
    def urdf(self) -> ProvenancedAsset:
        return next(
            asset
            for asset in self.assets
            if asset.asset.format is AssetFormat.URDF and asset.asset.role is AssetRole.DESCRIPTION
        )

    def _description(self) -> tuple[Path, bytes]:
        """The description's verified path and bytes: resolved, digest-checked and validated
        against this body once per embodiment id per process, and resolved again only if the
        verified file has since gone away."""
        facts = self._facts()
        if facts.description is None or not facts.description[0].is_file():
            path = resolve_asset(self.urdf.asset)
            data = path.read_bytes()
            _validate_urdf(
                self.name,
                tuple(asset.asset for asset in self.assets),
                data,
                components=self.components,
                operator_mounts=self.operator_mounts,
                sites=self.sites,
            )
            facts.description = (path, data)
        return facts.description

    @property
    def urdf_path(self) -> Path:
        """Verified local path of the authoritative packaged description."""
        return self._description()[0]

    @property
    def urdf_bytes(self) -> bytes:
        return self._description()[1]

    @property
    def joint_names(self) -> tuple[str, ...]:
        """Unique URDF joint names, in exactly the native state order; parsed once per id."""
        from .description import joint_names

        facts = self._facts()
        if facts.joint_names is None:
            facts.joint_names = joint_names(self.components, self.state, self.urdf_bytes)
        return facts.joint_names

    @property
    def single_arm(self) -> ChainSpec:
        arms = tuple(
            component.part
            for component in self.components
            if component.role is ComponentRole.BODY
            and isinstance(component.part, ChainSpec)
            and component.limb is Limb.ARM
        )
        if len(arms) != 1:
            raise LayoutError(str(self.name), "operation requires exactly one arm")
        return arms[0]

    @property
    def single_gripper(self) -> GripperSpec:
        grippers = tuple(
            component.part
            for component in self.components
            if component.role is ComponentRole.BODY and isinstance(component.part, GripperSpec)
        )
        if len(grippers) != 1:
            raise LayoutError(str(self.name), "operation requires exactly one gripper")
        return grippers[0]

    @property
    def gripper_travel_m(self) -> tuple[float, float]:
        travel = self.single_gripper.travel_m
        if travel is None:
            raise LayoutError(str(self.name), "gripper travel is not declared")
        return travel

    @property
    def gripper_max_width_m(self) -> float:
        return self.gripper_travel_m[1]

    @property
    def grasp_centre_m(self) -> tuple[float, float, float]:
        centre = self.single_gripper.grasp_centre_m
        if centre is None:
            raise LayoutError(str(self.name), "gripper grasp centre is not declared")
        return centre

    @property
    def ready_joints(self) -> tuple[float, ...]:
        ready = self.single_arm.ready
        if ready is None:
            raise LayoutError(str(self.name), "arm ready configuration is not declared")
        return ready

    @property
    def has_mobile_base(self) -> bool:
        return any(
            component.role is ComponentRole.BODY and isinstance(component.part, MobileBaseSpec)
            for component in self.components
        )

    def with_assets(
        self,
        assets: tuple[ProvenancedAsset, ...],
        *,
        urdf: bytes,
    ) -> Embodiment:
        """Bind the morphology to another complete, provenance-bearing asset set."""

        refs = tuple(asset.asset for asset in assets)
        _validate_urdf(
            self.name,
            refs,
            urdf,
            components=self.components,
            operator_mounts=self.operator_mounts,
            sites=self.sites,
        )
        return dataclasses.replace(self, assets=assets)

    def canonical_json(self) -> str:
        return canonical_document(cast("JsonObject", self._content_dict()))

    def to_dict(self) -> dict[str, object]:
        return {"id": str(self.id), **self._content_dict()}

    def to_json(self) -> str:
        return canonical_document(cast("JsonObject", self.to_dict()))

    def _content_dict(self) -> dict[str, object]:
        # The object-typed projection is JSON by construction; canonical_json
        # re-validates every leaf at runtime, so the cast at the callers is safe.
        return {
            "schema_version": self.schema_version,
            "name": str(self.name),
            "label": self.label,
            "kind": self.kind.value,
            "lineage": {
                "family": self.lineage.family,
                "variant": self.lineage.variant,
                "revision": self.lineage.revision,
            },
            "components": [_component_to_dict(component) for component in self.components],
            "rates": _rates_to_dict(self.rates),
            "base_mount": _base_mount_to_dict(self.base_mount),
            "operator_mounts": [_operator_mount_to_dict(mount) for mount in self.operator_mounts],
            "assets": [_provenanced_asset_to_dict(asset) for asset in self.assets],
            "sites": [site.to_dict() for site in self.sites],
        }

    @classmethod
    def from_dict(cls, document: Mapping[str, object]) -> Embodiment:
        entry = decode.exactly(
            document,
            {
                "id",
                "schema_version",
                "name",
                "label",
                "kind",
                "lineage",
                "components",
                "rates",
                "base_mount",
                "operator_mounts",
                "assets",
                "sites",
            },
            where="embodiment",
            error=EmbodimentSchemaError,
        )
        version = decode.integer(entry, "schema_version")
        if version != SCHEMA_VERSION:
            raise EmbodimentSchemaError(f"unsupported embodiment schema_version: {version!r}")
        try:
            expected_id = EmbodimentId(decode.text(entry, "id"))
            kind = EmbodimentKind(decode.text(entry, "kind"))
            embodiment = cls(
                name=EmbodimentName(decode.text(entry, "name")),
                label=decode.text(entry, "label"),
                kind=kind,
                lineage=_parse_lineage(decode.mapping(entry, "lineage")),
                components=_parse_components(entry),
                rates=_parse_rates(entry),
                base_mount=_parse_base_mount(entry),
                operator_mounts=_parse_operator_mounts(entry),
                assets=_parse_assets(entry),
                sites=tuple(BodySite.from_dict(site) for site in decode.documents(entry, "sites")),
            )
        except EmbodimentSchemaError:
            raise
        except ValueError as exc:
            raise EmbodimentSchemaError(f"invalid embodiment: {exc}") from exc
        if embodiment.id != expected_id:
            raise EmbodimentSchemaError("embodiment id does not match its canonical content")
        return embodiment

    @classmethod
    def from_json(cls, value: str) -> Embodiment:
        try:
            document: object = json.loads(value)
        except json.JSONDecodeError as exc:
            raise EmbodimentSchemaError("embodiment is not valid JSON") from exc
        return cls.from_dict(
            decode.document(document, where="embodiment", error=EmbodimentSchemaError)
        )


@dataclass(frozen=True, slots=True)
class EmbodimentMigration:
    """One verified identity edge: a stored document at an earlier schema, read today."""

    source_id: EmbodimentId
    source_version: int
    embodiment: Embodiment

    @property
    def target_id(self) -> EmbodimentId:
        return self.embodiment.id


_TOP_LEVEL = frozenset(
    {
        "id",
        "schema_version",
        "name",
        "label",
        "kind",
        "lineage",
        "components",
        "rates",
        "base_mount",
        "operator_mounts",
        "assets",
    }
)


def migrate(document: Mapping[str, object]) -> EmbodimentMigration:
    """Read one stored document of any earlier schema at the current schema.

    Each step is a pure document converter that changes only what its schema changed and
    never invents a fact the source did not state; the chain runs from the source's version
    to the current one. The source id is verified against its canonical content first, so
    the edge it returns is the identity the stored bytes really carry.
    """

    entry = decode.document(document, where="embodiment", error=EmbodimentSchemaError)
    version = decode.integer(entry, "schema_version")
    steps = _STEPS.get(version)
    if steps is None:
        raise EmbodimentSchemaError(
            f"no converter from embodiment schema_version {version!r} to {SCHEMA_VERSION}"
        )
    source = decode.exactly(entry, set(_TOP_LEVEL), where="embodiment", error=EmbodimentSchemaError)
    source_id = EmbodimentId(decode.text(source, "id"))
    content = {key: value for key, value in document.items() if key != "id"}
    try:
        actual = content_id(EmbodimentId, cast("JsonObject", content))
    except ValueError as exc:
        raise EmbodimentSchemaError(f"schema-{version} embodiment is not canonical JSON") from exc
    if actual != source_id:
        raise EmbodimentSchemaError(
            f"schema-{version} embodiment id does not match its canonical content"
        )
    converted: dict[str, object] = copy.deepcopy(dict(document))
    for step in steps:
        converted = step(converted)
    content = {key: value for key, value in converted.items() if key != "id"}
    converted["id"] = str(content_id(EmbodimentId, cast("JsonObject", content)))
    # Parse now so a malformed legacy document fails here, not in its persistence owner.
    return EmbodimentMigration(source_id, version, Embodiment.from_dict(converted))


def _objects(value: object, where: str) -> list[dict[str, object]]:
    if not isinstance(value, list):
        raise EmbodimentSchemaError(f"{where}: expected an array of objects")
    if not all(isinstance(item, dict) for item in cast(list[object], value)):
        raise EmbodimentSchemaError(f"{where}: expected an array of objects")
    return cast(list[dict[str, object]], value)


def _object(value: object, where: str) -> dict[str, object]:
    if not isinstance(value, dict):
        raise EmbodimentSchemaError(f"{where}: expected an object")
    return cast(dict[str, object], value)


def _parts(document: dict[str, object]) -> list[tuple[dict[str, object], dict[str, object]]]:
    """Each component's attachment and part, as mutable views into ``document``."""
    rows: list[tuple[dict[str, object], dict[str, object]]] = []
    for component in _objects(document["components"], "components"):
        attachment = _object(component.get("attachment"), "component.attachment")
        rows.append((attachment, _object(attachment.get("part"), "attachment.part")))
    return rows


def _axes(part: dict[str, object]) -> list[dict[str, object]]:
    return (
        _objects(part["layout"], f"part {part.get('part_id')!r} layout") if "layout" in part else []
    )


def _v13_to_v14(document: dict[str, object]) -> dict[str, object]:
    """Schema 14 split each axis's actuator into observation and actuation facts.

    A prior actuator proves a direct drive only. Schema 13 never stated how a coordinate was
    observed, so every converted axis records that absence; a missing actuator stays
    undocumented. Both absences use the words an axis authored today carries for them.
    """
    for _, part in _parts(document):
        for axis in _axes(part):
            legacy = decode.exactly(
                axis, {"name", "unit", "bounds", "actuator"}, error=EmbodimentSchemaError
            )
            actuator = legacy["actuator"]
            axis.pop("actuator")
            axis["observation"] = {"kind": "unobserved", "reason": UNDOCUMENTED_OBSERVATION_REASON}
            axis["actuation"] = (
                {"kind": "undocumented", "reason": UNDOCUMENTED_DRIVE_REASON}
                if actuator is None
                else {"kind": "direct", "actuator": actuator}
            )
    document["schema_version"] = 14
    return document


def _v14_to_v15(document: dict[str, object]) -> dict[str, object]:
    """Schema 15 made arms and joint groups one chain kind and moved zeros to calibration.

    An ``arm`` part becomes a chain serving the arm limb. A ``joint_group`` never said which
    limb it served, so its chain records that absence; the channel kind and capabilities it
    derives are unchanged. A design zero other than 0 was a per-unit fact the document
    cannot carry any more, so it is refused rather than dropped.
    """
    for attachment, part in _parts(document):
        kind = part.get("kind")
        if kind == "arm":
            part["kind"] = "chain"
            attachment["limb"] = Limb.ARM.value
        elif kind == "joint_group":
            part["kind"] = "chain"
            part["ready"] = None
            part["physical"] = None
            attachment["limb"] = Limb.UNDOCUMENTED.value
        else:
            attachment["limb"] = None
        for axis in _axes(part):
            actuation = _object(axis.get("actuation"), f"axis {axis.get('name')!r} actuation")
            if actuation.get("kind") != "direct":
                continue
            actuator = _object(actuation.get("actuator"), f"axis {axis.get('name')!r} actuator")
            decode.exactly(
                actuator,
                {"model", "bus", "bus_id", "sign", "zero_offset", "reduction"},
                error=EmbodimentSchemaError,
            )
            zero = actuator.pop("zero_offset")
            if zero not in (0, 0.0):
                raise EmbodimentSchemaError(
                    f"axis {axis.get('name')!r} carries a design zero of {zero!r}; record it "
                    "as the motor's joint calibration"
                )
    document["schema_version"] = 15
    return document


def _v15_to_v16(document: dict[str, object]) -> dict[str, object]:
    # Earlier recordings declare no sites; anatomical or sensor facts cannot be invented.
    document["sites"] = []
    document["schema_version"] = 16
    return document


_STEPS: Final = {
    13: (_v13_to_v14, _v14_to_v15, _v15_to_v16),
    14: (_v14_to_v15, _v15_to_v16),
    15: (_v15_to_v16,),
}


def _component_to_dict(component: Component) -> dict[str, object]:
    attachment = component.attachment
    if isinstance(attachment, BodyAttachment):
        attachment_kind = "body"
    elif isinstance(attachment, LeaderAttachment):
        attachment_kind = "leader"
    else:
        attachment_kind = "sensor"
    mount: dict[str, object]
    if isinstance(component.mount, RootMount):
        mount = {"kind": "root", "frame": component.mount.frame}
    else:
        mount = {
            "kind": "mounted_on",
            "parent": component.mount.parent,
            "frame": component.mount.frame,
        }
    return {
        "instance": component.instance,
        "attachment": {
            "kind": attachment_kind,
            "part": _part_to_dict(attachment.part),
            "limb": component.limb.value if component.limb is not None else None,
        },
        "mount": mount,
    }


def _part_to_dict(part: Part) -> dict[str, object]:
    common: dict[str, object] = {"part_id": str(part.part_id)}
    if isinstance(part, ChainSpec):
        return common | {
            "kind": "chain",
            "layout": _layout_to_dict(part.layout),
            "home": list(part.home),
            "ready": list(part.ready) if part.ready is not None else None,
            "physical": _physical_to_dict(part.physical),
        }
    if isinstance(part, GripperSpec):
        return common | {
            "kind": "gripper",
            "grasp": part.grasp.value,
            "layout": _layout_to_dict(part.layout),
            "travel_m": list(part.travel_m) if part.travel_m is not None else None,
            "grasp_centre_m": (
                list(part.grasp_centre_m) if part.grasp_centre_m is not None else None
            ),
            "mimic_joints": [
                {"name": mimic.joint_name, "of": mimic.of, "multiplier": mimic.multiplier}
                for mimic in part.mimic_joints
            ],
            "gap_curve": (
                [{"x": knot.x, "y": knot.y} for knot in part.gap_curve.knots]
                if part.gap_curve is not None
                else None
            ),
            "physical": _physical_to_dict(part.physical),
        }
    if isinstance(part, CameraSpec):
        optics = part.optics
        return common | {
            "kind": "camera",
            "sensor_model": part.model,
            "modality": part.modality.value,
            "fps": part.fps,
            "optics": {
                "width": optics.width,
                "height": optics.height,
                "image_from_camera": list(optics.image_from_camera),
                "distortion_model": optics.distortion_model,
                "distortion_coefficients": list(optics.distortion_coefficients),
                "authority": optics.authority.value,
                "source": {
                    "repository": optics.source.repository,
                    "revision": optics.source.revision,
                    "path": optics.source.path,
                },
            },
        }
    if isinstance(part, MobileBaseSpec):
        return common | {"kind": "mobile_base", "layout": _layout_to_dict(part.layout)}
    if isinstance(part, ForceTorqueSpec):
        return common | {"kind": "force_torque", "rate_hz": part.rate_hz}
    if isinstance(part, InertialSpec):
        translation, rotation = part.mount_from_sensor
        return common | {
            "kind": "inertial",
            "sensor_model": part.model,
            "rate_hz": part.rate_hz,
            "measures": [quantity.value for quantity in part.measures],
            "mount_from_sensor": {
                "translation_m": list(translation),
                "rotation_xyzw": list(rotation),
            },
            "source": {
                "repository": part.source.repository,
                "revision": part.source.revision,
                "path": part.source.path,
            },
        }
    return common | {"kind": "device", "description": part.description}


def _layout_to_dict(layout: JointLayout) -> list[dict[str, object]]:
    rows: list[dict[str, object]] = []
    for axis in layout.axes:
        bounds: dict[str, object]
        if isinstance(axis.bounds, Bounds):
            bounds = {
                "kind": "bounded",
                "lower": axis.bounds.lower,
                "upper": axis.bounds.upper,
            }
        else:
            bounds = {"kind": "unbounded"}
        rows.append(
            {
                "name": axis.name,
                "unit": unit_to_document(axis.unit),
                "bounds": bounds,
                "observation": _observation_to_dict(axis.observation),
                "actuation": _actuation_to_dict(axis.actuation),
            }
        )
    return rows


def _actuator_to_dict(binding: ActuatorBinding) -> dict[str, object]:
    document: dict[str, object] = {
        "model": binding.model.value,
        "bus": binding.bus.value,
        "bus_id": binding.bus_id,
        "sign": binding.sign,
        "reduction": binding.reduction,
    }
    # An unnamed port is the bus kind's default and is not written, so bodies that name
    # none keep the identity they had before ports could be named.
    if binding.port is not None:
        document["port"] = binding.port
    if binding.provisional:
        document["provisional"] = True
    if binding.supply_volts is not None:
        document["supply_volts"] = binding.supply_volts
    return document


def _observation_to_dict(value: ObservationBinding) -> dict[str, object]:
    if isinstance(value, ActuatorFeedback):
        return {"kind": "actuator_feedback"}
    if isinstance(value, VendorReadout):
        return {"kind": "vendor_readout", "interface": value.interface}
    if isinstance(value, EncoderReadout):
        return {"kind": "encoder", "sensor": value.sensor}
    return {"kind": "unobserved", "reason": value.reason}


def _actuation_to_dict(value: ActuationBinding) -> dict[str, object]:
    if isinstance(value, DirectDrive):
        return {"kind": "direct", "actuator": _actuator_to_dict(value.actuator)}
    if isinstance(value, IntegratedDrive):
        return {"kind": "integrated", "controller": value.controller, "group": value.group}
    if isinstance(value, Passive):
        return {"kind": "passive", "reason": value.reason}
    if isinstance(value, LinkageDrive):
        return {
            "kind": "linkage",
            "actuators": [_actuator_to_dict(binding) for binding in value.actuators],
        }
    return {"kind": "undocumented", "reason": value.reason}


def _parse_components(document: decode.Document) -> tuple[Component, ...]:
    return tuple(_parse_component(entry) for entry in decode.documents(document, "components"))


def _parse_component(document: decode.Document) -> Component:
    entry = decode.exactly(document, {"instance", "attachment", "mount"})
    attachment_entry = decode.exactly(decode.mapping(entry, "attachment"), {"kind", "part", "limb"})
    attachment_kind = decode.text(attachment_entry, "kind")
    part = _parse_part(decode.mapping(attachment_entry, "part"))
    limb_value = decode.optional_text(attachment_entry, "limb")
    try:
        limb = Limb(limb_value) if limb_value is not None else None
    except ValueError as exc:
        raise EmbodimentSchemaError(f"{attachment_entry.where}.limb is unknown") from exc
    if attachment_kind == "body":
        attachment = BodyAttachment(part, limb)
    elif attachment_kind == "leader":
        attachment = LeaderAttachment(part, limb)
    elif attachment_kind == "sensor":
        if limb is not None:
            raise EmbodimentSchemaError(f"{attachment_entry.where} sensor has a limb")
        if not isinstance(part, CameraSpec | ForceTorqueSpec | InertialSpec):
            raise EmbodimentSchemaError(f"{attachment_entry.where} sensor has a non-sensor part")
        attachment = SensorAttachment(part)
    else:
        raise EmbodimentSchemaError(
            f"{attachment_entry.where}.kind is unknown: {attachment_kind!r}"
        )
    return Component(
        instance=decode.text(entry, "instance"),
        attachment=attachment,
        mount=_parse_component_mount(decode.mapping(entry, "mount")),
    )


def _parse_component_mount(document: decode.Document) -> RootMount | MountedOn:
    kind = decode.text(document, "kind")
    if kind == "root":
        return RootMount(decode.text(decode.exactly(document, {"kind", "frame"}), "frame"))
    if kind == "mounted_on":
        entry = decode.exactly(document, {"kind", "parent", "frame"})
        return MountedOn(
            parent=decode.text(entry, "parent"),
            frame=decode.text(entry, "frame"),
        )
    raise EmbodimentSchemaError(f"{document.where}.kind is unknown: {kind!r}")


def _parse_part(document: decode.Document) -> Part:
    kind = decode.text(document, "kind")
    common = {"kind", "part_id"}
    expected_by_kind = {
        "chain": common | {"layout", "home", "ready", "physical"},
        "gripper": common
        | {
            "grasp",
            "layout",
            "travel_m",
            "grasp_centre_m",
            "mimic_joints",
            "gap_curve",
            "physical",
        },
        "camera": common | {"sensor_model", "modality", "fps", "optics"},
        "mobile_base": common | {"layout"},
        "force_torque": common | {"rate_hz"},
        "inertial": common | {"sensor_model", "rate_hz", "measures", "mount_from_sensor", "source"},
        "device": common | {"description"},
    }
    expected = expected_by_kind.get(kind)
    if expected is None:
        raise EmbodimentSchemaError(f"{document.where}.kind is unknown: {kind!r}")
    entry = decode.exactly(document, expected)
    part_id = PartId(decode.text(entry, "part_id"))
    try:
        if kind == "chain":
            return ChainSpec(
                part_id=part_id,
                layout=_parse_layout(entry),
                home=decode.numbers(entry, "home"),
                ready=_parse_optional_vector(entry, "ready"),
                physical=_parse_physical(entry),
            )
        if kind == "gripper":
            try:
                grasp = GraspKind(decode.text(entry, "grasp"))
            except ValueError as exc:
                raise EmbodimentSchemaError(f"{entry.where}.grasp is unknown") from exc
            return GripperSpec(
                part_id=part_id,
                layout=_parse_layout(entry),
                travel_m=_optional_pair(entry, "travel_m"),
                grasp_centre_m=_optional_triple(entry, "grasp_centre_m"),
                mimic_joints=_parse_mimics(entry),
                gap_curve=_parse_curve(entry),
                physical=_parse_physical(entry),
                grasp=grasp,
            )
        if kind == "camera":
            optics = decode.exactly(
                decode.mapping(entry, "optics"),
                {
                    "width",
                    "height",
                    "image_from_camera",
                    "distortion_model",
                    "distortion_coefficients",
                    "authority",
                    "source",
                },
            )
            source = decode.exactly(
                decode.mapping(optics, "source"),
                {"repository", "revision", "path"},
            )
            return CameraSpec(
                part_id=part_id,
                model=SensorModel(decode.text(entry, "sensor_model")),
                modality=CameraModality(decode.text(entry, "modality")),
                fps=decode.number(entry, "fps"),
                optics=CameraOptics(
                    width=decode.integer(optics, "width"),
                    height=decode.integer(optics, "height"),
                    image_from_camera=decode.numbers(optics, "image_from_camera"),
                    distortion_model=decode.text(optics, "distortion_model"),
                    distortion_coefficients=decode.numbers(optics, "distortion_coefficients"),
                    authority=CameraOpticsAuthority(decode.text(optics, "authority")),
                    source=FactSource(
                        repository=decode.text(source, "repository"),
                        revision=decode.text(source, "revision"),
                        path=decode.text(source, "path"),
                    ),
                ),
            )
        if kind == "mobile_base":
            return MobileBaseSpec(part_id=part_id, layout=_parse_layout(entry))
        if kind == "force_torque":
            return ForceTorqueSpec(
                part_id=part_id,
                rate_hz=decode.optional_number(entry, "rate_hz"),
            )
        if kind == "inertial":
            pose = decode.exactly(
                decode.mapping(entry, "mount_from_sensor"), {"translation_m", "rotation_xyzw"}
            )
            translation = decode.numbers(pose, "translation_m")
            rotation = decode.numbers(pose, "rotation_xyzw")
            if len(translation) != 3 or len(rotation) != 4:
                raise EmbodimentSchemaError(f"{pose.where} is a translation and a quaternion")
            source = decode.exactly(
                decode.mapping(entry, "source"), {"repository", "revision", "path"}
            )
            return InertialSpec(
                part_id=part_id,
                model=SensorModel(decode.text(entry, "sensor_model")),
                rate_hz=decode.number(entry, "rate_hz"),
                measures=tuple(
                    InertialQuantity(quantity) for quantity in decode.texts(entry, "measures")
                ),
                mount_from_sensor=(
                    (translation[0], translation[1], translation[2]),
                    (rotation[0], rotation[1], rotation[2], rotation[3]),
                ),
                source=FactSource(
                    repository=decode.text(source, "repository"),
                    revision=decode.text(source, "revision"),
                    path=decode.text(source, "path"),
                ),
            )
        return DeviceSpec(
            part_id=part_id,
            description=decode.text(entry, "description"),
        )
    except EmbodimentSchemaError:
        raise
    except ValueError as exc:
        raise EmbodimentSchemaError(f"invalid {entry.where}: {exc}") from exc


def _parse_layout(document: decode.Document) -> JointLayout:
    axes: list[JointAxis] = []
    for axis in decode.documents(document, "layout"):
        entry = decode.exactly(axis, {"name", "unit", "bounds", "observation", "actuation"})
        try:
            unit = unit_from_document(entry["unit"])
        except ValueError as exc:
            raise EmbodimentSchemaError(f"{entry.where}.unit: {exc}") from exc
        bounds_entry = decode.mapping(entry, "bounds")
        bounds_kind = decode.text(bounds_entry, "kind")
        if bounds_kind == "bounded":
            bounded = decode.exactly(bounds_entry, {"kind", "lower", "upper"})
            bounds = Bounds(decode.number(bounded, "lower"), decode.number(bounded, "upper"))
        elif bounds_kind == "unbounded":
            decode.exactly(bounds_entry, {"kind"})
            bounds = Unbounded()
        else:
            raise EmbodimentSchemaError(f"{bounds_entry.where}.kind is unknown: {bounds_kind!r}")
        axes.append(
            JointAxis(
                decode.text(entry, "name"),
                unit,
                bounds,
                observation=_parse_observation(decode.mapping(entry, "observation")),
                actuation=_parse_actuation(decode.mapping(entry, "actuation")),
            )
        )
    return JointLayout(tuple(axes))


def _parse_actuator(entry: decode.Document) -> ActuatorBinding:
    fields = {"model", "bus", "bus_id", "sign", "reduction"}
    fields |= {key for key in ("port", "provisional", "supply_volts") if key in entry}
    binding = decode.exactly(entry, fields)
    try:
        model = ActuatorModel(decode.text(binding, "model"))
    except ValueError as exc:
        # An unknown model on the wire is an unqualified motor: fail closed, and say
        # what the qualified vocabulary is — that message is the product boundary.
        qualified = ", ".join(sorted(member.value for member in ActuatorModel))
        raise EmbodimentSchemaError(
            f"{binding.where}.model names an unqualified actuator; qualified models are:"
            f" {qualified}"
        ) from exc
    try:
        bus = ActuatorBus(decode.text(binding, "bus"))
    except ValueError as exc:
        raise EmbodimentSchemaError(f"{binding.where}.bus is unknown") from exc
    return ActuatorBinding(
        model=model,
        bus=bus,
        bus_id=decode.integer(binding, "bus_id"),
        sign=decode.integer(binding, "sign"),
        reduction=decode.number(binding, "reduction"),
        port=BusPort(decode.text(binding, "port")) if "port" in binding else None,
        provisional=_provisional(binding),
        supply_volts=decode.number(binding, "supply_volts") if "supply_volts" in binding else None,
    )


def _provisional(binding: decode.Document) -> bool:
    """A binding's provisional mark: only ever written as ``true``."""
    if "provisional" not in binding:
        return False
    if binding["provisional"] is not True:
        raise EmbodimentSchemaError(f"{binding.where}.provisional is written only as true")
    return True


def _parse_observation(entry: decode.Document) -> ObservationBinding:
    kind = decode.text(entry, "kind")
    if kind == "actuator_feedback":
        decode.exactly(entry, {"kind"})
        return ActuatorFeedback()
    if kind == "vendor_readout":
        value = decode.exactly(entry, {"kind", "interface"})
        return VendorReadout(decode.text(value, "interface"))
    if kind == "encoder":
        value = decode.exactly(entry, {"kind", "sensor"})
        return EncoderReadout(decode.text(value, "sensor"))
    if kind == "unobserved":
        value = decode.exactly(entry, {"kind", "reason"})
        return Unobserved(decode.text(value, "reason"))
    raise EmbodimentSchemaError(f"{entry.where}.kind is unknown: {kind!r}")


def _parse_actuation(entry: decode.Document) -> ActuationBinding:
    kind = decode.text(entry, "kind")
    if kind == "direct":
        value = decode.exactly(entry, {"kind", "actuator"})
        return DirectDrive(_parse_actuator(decode.mapping(value, "actuator")))
    if kind == "integrated":
        value = decode.exactly(entry, {"kind", "controller", "group"})
        return IntegratedDrive(decode.text(value, "controller"), decode.text(value, "group"))
    if kind == "passive":
        value = decode.exactly(entry, {"kind", "reason"})
        return Passive(decode.text(value, "reason"))
    if kind == "undocumented":
        value = decode.exactly(entry, {"kind", "reason"})
        return UndocumentedDrive(decode.text(value, "reason"))
    if kind == "linkage":
        value = decode.exactly(entry, {"kind", "actuators"})
        return LinkageDrive(
            tuple(_parse_actuator(binding) for binding in decode.documents(value, "actuators"))
        )
    raise EmbodimentSchemaError(f"{entry.where}.kind is unknown: {kind!r}")


def _physical_to_dict(value: PhysicalSpec | None) -> dict[str, float | None] | None:
    if value is None:
        return None
    return {
        "payload_kg": value.payload_kg,
        "reach_m": value.reach_m,
        "mass_kg": value.mass_kg,
    }


def _parse_physical(document: decode.Document) -> PhysicalSpec | None:
    if document["physical"] is None:
        return None
    entry = decode.exactly(
        decode.mapping(document, "physical"), {"payload_kg", "reach_m", "mass_kg"}
    )
    return PhysicalSpec(
        payload_kg=decode.optional_number(entry, "payload_kg"),
        reach_m=decode.optional_number(entry, "reach_m"),
        mass_kg=decode.optional_number(entry, "mass_kg"),
    )


def _parse_mimics(document: decode.Document) -> tuple[MimicJoint, ...]:
    result: list[MimicJoint] = []
    for mimic in decode.documents(document, "mimic_joints"):
        entry = decode.exactly(mimic, {"name", "of", "multiplier"})
        result.append(
            MimicJoint(
                joint_name=decode.text(entry, "name"),
                of=decode.text(entry, "of"),
                multiplier=decode.number(entry, "multiplier"),
            )
        )
    return tuple(result)


def _parse_curve(document: decode.Document) -> Curve1D | None:
    if document["gap_curve"] is None:
        return None
    knots = [
        Knot(decode.number(knot, "x"), decode.number(knot, "y"))
        for knot in (
            decode.exactly(raw, {"x", "y"}) for raw in decode.documents(document, "gap_curve")
        )
    ]
    return Curve1D(tuple(knots))


def _provenanced_asset_to_dict(value: ProvenancedAsset) -> dict[str, object]:
    asset = value.asset
    provenance = value.provenance
    return {
        "asset": {
            "location": asset.location,
            "content": {
                "sha256": str(asset.content.sha256),
                "size_bytes": asset.content.size_bytes,
            },
            "format": asset.format.value,
            "role": asset.role.value,
            "media_type": asset.media_type,
            "logical_path": (str(asset.logical_path) if asset.logical_path is not None else None),
        },
        "provenance": {
            "repository": provenance.repository,
            "revision": provenance.revision,
            "path": provenance.path,
            "license_id": provenance.license_id,
            "generator": provenance.generator,
        },
    }


def _parse_assets(document: decode.Document) -> tuple[ProvenancedAsset, ...]:
    return tuple(_parse_provenanced_asset(item) for item in decode.documents(document, "assets"))


def _parse_provenanced_asset(document: decode.Document) -> ProvenancedAsset:
    entry = decode.exactly(document, {"asset", "provenance"})
    asset_entry = decode.exactly(
        decode.mapping(entry, "asset"),
        {"location", "content", "format", "role", "media_type", "logical_path"},
    )
    content_entry = decode.exactly(decode.mapping(asset_entry, "content"), {"sha256", "size_bytes"})
    provenance_entry = decode.exactly(
        decode.mapping(entry, "provenance"),
        {"repository", "revision", "path", "license_id", "generator"},
    )
    logical_path = decode.optional_text(asset_entry, "logical_path")
    try:
        asset = AssetRef(
            location=decode.text(asset_entry, "location"),
            content=ContentBlob(
                sha256=Sha256Digest(decode.text(content_entry, "sha256")),
                size_bytes=decode.integer(content_entry, "size_bytes"),
            ),
            format=AssetFormat(decode.text(asset_entry, "format")),
            role=AssetRole(decode.text(asset_entry, "role")),
            media_type=decode.optional_text(asset_entry, "media_type"),
            logical_path=(PurePosixPath(logical_path) if logical_path is not None else None),
        )
        provenance = AssetProvenance(
            repository=decode.text(provenance_entry, "repository"),
            revision=decode.text(provenance_entry, "revision"),
            path=decode.text(provenance_entry, "path"),
            license_id=decode.text(provenance_entry, "license_id"),
            generator=decode.optional_text(provenance_entry, "generator"),
        )
    except ValueError as exc:
        raise EmbodimentSchemaError(f"invalid {entry.where}: {exc}") from exc
    return ProvenancedAsset(asset=asset, provenance=provenance)


def _rates_to_dict(value: ControlRates | None) -> dict[str, float | None] | None:
    if value is None:
        return None
    return {"policy_hz": value.policy_hz, "low_level_hz": value.low_level_hz}


def _parse_rates(document: decode.Document) -> ControlRates | None:
    if document["rates"] is None:
        return None
    entry = decode.exactly(decode.mapping(document, "rates"), {"policy_hz", "low_level_hz"})
    return ControlRates(
        policy_hz=decode.number(entry, "policy_hz"),
        low_level_hz=decode.optional_number(entry, "low_level_hz"),
    )


def _base_mount_to_dict(value: BaseMount | None) -> dict[str, object] | None:
    if value is None:
        return None
    return {
        "kind": value.kind.value,
        "frame": value.frame,
        "half_extents": list(value.half_extents),
        "centre": list(value.centre),
        "clearance_m": value.clearance_m,
        # Absent, not null, when unstated: every body without an edge keeps its bytes and id.
        **(
            {}
            if value.edge is None
            else {"edge": {"out": value.edge.out.value, "at_m": value.edge.at_m}}
        ),
    }


def _parse_support_edge(entry: decode.Document) -> SupportEdge | None:
    if "edge" not in entry:
        return None
    edge = decode.exactly(decode.mapping(entry, "edge"), {"out", "at_m"})
    try:
        out = Direction(decode.text(edge, "out"))
    except ValueError as exc:
        raise EmbodimentSchemaError(f"{edge.where}.out is unknown") from exc
    return SupportEdge(out=out, at_m=decode.number(edge, "at_m"))


def _parse_base_mount(document: decode.Document) -> BaseMount | None:
    if document["base_mount"] is None:
        return None
    mount = decode.mapping(document, "base_mount")
    keys = {"kind", "frame", "half_extents", "centre", "clearance_m"}
    entry = decode.exactly(mount, keys | {"edge"} if "edge" in mount else keys)
    try:
        kind = MountKind(decode.text(entry, "kind"))
    except ValueError as exc:
        raise EmbodimentSchemaError(f"{entry.where}.kind is unknown") from exc
    return BaseMount(
        kind=kind,
        frame=decode.text(entry, "frame"),
        half_extents=_pair(entry, "half_extents"),
        centre=_pair(entry, "centre"),
        clearance_m=decode.number(entry, "clearance_m"),
        edge=_parse_support_edge(entry),
    )


def _operator_mount_to_dict(value: OperatorMount) -> dict[str, str]:
    return {
        "site": value.site.value,
        "root_frame": value.root_frame,
        "attachment_frame": value.attachment_frame,
    }


def _parse_operator_mounts(document: decode.Document) -> tuple[OperatorMount, ...]:
    mounts: list[OperatorMount] = []
    for raw in decode.documents(document, "operator_mounts"):
        entry = decode.exactly(raw, {"site", "root_frame", "attachment_frame"})
        try:
            site = OperatorSite(decode.text(entry, "site"))
        except ValueError as exc:
            raise EmbodimentSchemaError(f"{entry.where}.site is unknown") from exc
        mounts.append(
            OperatorMount(
                site=site,
                root_frame=decode.text(entry, "root_frame"),
                attachment_frame=decode.text(entry, "attachment_frame"),
            )
        )
    return tuple(mounts)


def _parse_lineage(document: decode.Document) -> Lineage:
    entry = decode.exactly(document, {"family", "variant", "revision"})
    return Lineage(
        family=decode.text(entry, "family"),
        variant=decode.text(entry, "variant"),
        revision=decode.text(entry, "revision"),
    )


def portable_component(component: Component) -> Component:
    """The component as an embodiment carries it: its part's assets travel as the body's."""
    part = component.part
    if isinstance(part, ChainSpec | GripperSpec | MobileBaseSpec):
        part = dataclasses.replace(part, assets=())
    attachment = dataclasses.replace(component.attachment, part=part)
    return dataclasses.replace(component, attachment=attachment)


def embodiment_from_definition(definition: EmbodimentDefinition) -> Embodiment:
    assets: list[ProvenancedAsset] = []
    seen: set[tuple[str, str]] = set()
    for packaged in packaged_assets(definition):
        key = (packaged.relpath, packaged.sha256)
        if key not in seen:
            assets.append(packaged.provenanced_asset())
            seen.add(key)
    return Embodiment(
        name=definition.name,
        label=definition.label,
        kind=definition.kind,
        lineage=definition.lineage,
        components=tuple(portable_component(component) for component in definition.attachments),
        assets=tuple(assets),
        rates=definition.rates,
        base_mount=definition.base_mount,
        operator_mounts=definition.operator_mounts,
        sites=definition.build.sites(),
    ).made_by(definition)


def packaged_assets(definition: EmbodimentDefinition) -> list[PackagedAsset]:
    """Every asset a definition declares, still carrying its declared provenance.

    Public because the audience of an asset directory is read off the declarations
    themselves (`known.asset_audiences`), and a declaration's licence survives only on
    the `PackagedAsset` — `Embodiment.assets` has already been flattened to portable
    refs by then. Duplicates are kept: deduplication is the caller's law, not this one's.
    """
    assets: list[PackagedAsset] = []
    for component in definition.attachments:
        part = component.part
        if isinstance(part, ChainSpec | GripperSpec | MobileBaseSpec):
            assets.extend(part.assets)
    assets.extend(definition.extra_assets)
    return assets


def _validate_urdf(
    name: EmbodimentName,
    assets: tuple[AssetRef, ...],
    urdf: bytes,
    *,
    components: tuple[Component, ...],
    operator_mounts: tuple[OperatorMount, ...],
    sites: tuple[BodySite, ...],
) -> None:
    urdfs = tuple(
        asset
        for asset in assets
        if asset.format is AssetFormat.URDF and asset.role is AssetRole.DESCRIPTION
    )
    if len(urdfs) != 1:
        raise MissingUrdfError(str(name), len(urdfs))
    actual = hashlib.sha256(urdf).hexdigest()
    if actual != urdfs[0].sha256:
        # AssetDigestMismatchError, not the bare integrity parent: it subclasses
        # EmbodimentError too, so every boundary that maps this package's refusals to a
        # typed rejection (the embodiment door's 422) catches the forgery/mistake case.
        raise AssetDigestMismatchError(urdfs[0].location, urdfs[0].sha256, actual)
    try:
        root = ET.fromstring(urdf)
    except ET.ParseError as exc:
        raise EmbodimentSchemaError(f"{name}: authoritative URDF is invalid XML") from exc
    if root.tag != "robot" or not root.attrib.get("name", "").strip():
        raise EmbodimentSchemaError(f"{name}: authoritative URDF root must be a named <robot>")
    links = {link.get("name"): link for link in root.iter("link") if link.get("name")}
    missing_sites = {site.link for site in sites} - links.keys()
    if missing_sites:
        raise EmbodimentSchemaError(
            f"{name}: body site links are absent from the authoritative URDF: "
            f"{', '.join(sorted(missing_sites))}"
        )
    if sites:
        tree = Kinematics.of(urdf)
        native = state_space(str(name), components)
        owners = {
            joint: coordinate.instance
            for joint, coordinate in zip(
                description_joint_names(components, native, urdf), native.coordinates, strict=True
            )
        }
        mounts = {component.component_id: component.mount.frame for component in components}
        for site in sites:
            up, down = tree.path(mounts[site.component_id], site.link)
            for joint in (*up, *down):
                if joint.type is JointType.FIXED:
                    continue
                leader = joint
                while leader.mimic is not None:
                    leader = tree.joints[leader.mimic.leader]
                if owners.get(leader.name) != site.component_id:
                    raise EmbodimentSchemaError(
                        f"{name}: site {site.name!r} crosses joint {joint.name!r} "
                        f"not owned by component {site.component_id!r}"
                    )
    camera_frames = {
        component.mount.frame for component in components if isinstance(component.part, CameraSpec)
    }
    missing_cameras = camera_frames - links.keys()
    if missing_cameras:
        raise EmbodimentSchemaError(
            f"{name}: camera frames are absent from the authoritative URDF: "
            f"{', '.join(sorted(missing_cameras))}"
        )
    non_optical = {
        frame
        for frame in camera_frames
        if links[frame].get("data-frame-convention") != "camera_optical"
    }
    if non_optical:
        raise EmbodimentSchemaError(
            f"{name}: camera frames are not declared camera_optical: "
            f"{', '.join(sorted(non_optical))}"
        )
    missing_inertial = {
        component.mount.frame
        for component in components
        if isinstance(component.part, InertialSpec)
    } - links.keys()
    if missing_inertial:
        raise EmbodimentSchemaError(
            f"{name}: inertial sensor mount frames are absent from the authoritative URDF: "
            f"{', '.join(sorted(missing_inertial))}"
        )
    operator_frames = {
        frame for mount in operator_mounts for frame in (mount.root_frame, mount.attachment_frame)
    }
    missing_operator_frames = operator_frames - links.keys()
    if missing_operator_frames:
        raise EmbodimentSchemaError(
            f"{name}: operator mount frames are absent from the authoritative URDF: "
            f"{', '.join(sorted(missing_operator_frames))}"
        )


# -- the arities this schema fixes ------------------------------------------------------
#
# `decode` reads a vector; how long that vector must be is this schema's fact, so the
# arity checks live here. Each returns the exact tuple type its part field is declared
# as, which is what keeps the constructors honest without a cast.


def _parse_optional_vector(document: decode.Document, key: str) -> tuple[float, ...] | None:
    return None if document[key] is None else decode.numbers(document, key)


def _pair(document: decode.Document, key: str) -> tuple[float, float]:
    values = decode.numbers(document, key)
    if len(values) != 2:
        raise EmbodimentSchemaError(f"{document.where}.{key} must contain two numbers")
    return values[0], values[1]


def _optional_pair(document: decode.Document, key: str) -> tuple[float, float] | None:
    return None if document[key] is None else _pair(document, key)


def _optional_triple(document: decode.Document, key: str) -> tuple[float, float, float] | None:
    if document[key] is None:
        return None
    values = decode.numbers(document, key)
    if len(values) != 3:
        raise EmbodimentSchemaError(f"{document.where}.{key} must contain three numbers")
    return values[0], values[1], values[2]
