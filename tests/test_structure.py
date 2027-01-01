import dataclasses
import types

from sx_contracts import Capability, ComponentId

import sx_embodiments
from sx_embodiments import Limb, embodiments
from sx_embodiments.compose import (
    ComponentKind,
    ComponentRole,
    MountedOn,
    RootMount,
    leader_component,
    state_space,
)

# The whole read-only public surface. An embodiment is obtained from the registry, never
# assembled: the arguments ``Embodiment(...)`` requires — components, attachments, parts,
# joint layouts, lineage, kinds — are absent here on purpose, so hardware facts keep one
# construction site. Adding a name is a deliberate widening; adding construction material
# hands a second source of truth to every consumer.
PUBLIC_SURFACE = frozenset(
    {
        # Actuation vocabulary is read-only drive facts on an axis, not construction
        # material: parts and layouts stay unexported, so Embodiment(...) stays sealed.
        # Widened 2026-08 for the sx-drivers bus-driver derivation (its first consumer).
        "ActuatorBinding",
        "ActuatorBus",
        "ActuatorFeedback",
        "ActuatorModel",
        "ActuationBinding",
        "DirectDrive",
        "EncoderReadout",
        "IntegratedDrive",
        "ObservationBinding",
        "Passive",
        "UndocumentedDrive",
        "Unobserved",
        "VendorReadout",
        # The one authoring door (customer-embodiments plan, Move 2): a validating
        # entrypoint over an untrusted wire definition, not an open constructor —
        # construction material stays unexported and the id stays derived. Its first
        # consumer is the Experience embodiment door.
        "AssemblyError",
        "admit_module",
        "admit_part",
        "assemble",
        "composable_parts",
        # A recording's embodiment and the identity it was recorded under, with the
        # canonical identities earlier schemas published. Widened 2026-09 for the pod
        # delivery validator and the Catalog recording reader (its first consumers).
        "RecordedEmbodiment",
        "historical_document",
        "historical_identities",
        "read_recorded",
        # A directory holding exactly one embodiment's asset closure, filled from the
        # digest-keyed cache (embodiment-assets plan, E1). Its consumers move to it in E3.
        "materialize",
        "materialized",
        # The same closure as a description a simulator opens directly: package names
        # rewritten to the materialized files (#268, for Train's MuJoCo scenes).
        "loadable_description",
        # One reader for stored documents of every earlier schema, returning the edge.
        "migrate",
        "part_from_dict",
        "part_to_dict",
        "AssetDigestMismatchError",
        "AssetsUnavailableError",
        "BaseMount",
        "Bounds",
        "BodySite",
        "CameraOptics",
        "CameraOpticsAuthority",
        "ChannelKind",
        "ComponentGraphError",
        "CompositionError",
        "CoordinateBounds",
        "CoordinateUnit",
        "development_embodiments",
        "Direction",
        "Embodiment",
        "EmbodimentError",
        "EmbodimentId",
        "EmbodimentKind",
        "PlacedEmbodiment",
        "Waypoint",
        "compose_embodiments",
        # A registered body with another tool on a hand, a rig's own hands as such tools, and the
        # nominal plate between two captured interfaces: validated modules in, results derived.
        "refit",
        "hand_tools",
        "adapter_plate",
        "EmbodimentMigration",
        "EmbodimentName",
        "EmbodimentSchemaError",
        "FactSource",
        "GripperKinematicsError",
        "InvalidCameraMountError",
        "LayoutError",
        # What a mounted chain serves; read wherever a consumer selects arms or necks.
        "Limb",
        "MissingUrdfError",
        "MountKind",
        "OperatorMount",
        "OperatorSite",
        "PartValidationError",
        "SupportEdge",
        "Unbounded",
        "UnknownEmbodimentError",
        "embodiments",
        "preview_asset",
        "recorded_streams_of",
        "resolve_asset",
        "tool_points_checked_of",
        "ToolPointCheck",
        "viewing_of",
    }
)


def test_public_surface_exposes_validated_composition_without_raw_construction() -> None:
    exported = frozenset(sx_embodiments.__all__)
    assert exported == PUBLIC_SURFACE
    leaked = {
        name
        for name, value in vars(sx_embodiments).items()
        if not name.startswith("_")
        and name not in exported
        and not isinstance(value, types.ModuleType)
    }
    assert not leaked, f"names reachable from the package root but not declared: {sorted(leaked)}"
    required = {
        field.name
        for field in dataclasses.fields(sx_embodiments.Embodiment)
        if field.default is dataclasses.MISSING
    }
    assert required == {"name", "label", "kind", "lineage", "components", "assets"}
    # Three of the six required arguments have no public spelling at all, so the constructor
    # is unreachable from outside without deliberately importing a private module.
    assert not exported & {"Component", "Lineage"}


def test_physical_coordinates_do_not_disappear_when_assigned_leader_role() -> None:
    arm = embodiments["so101"].single_arm
    leader = leader_component("input_arm", arm, RootMount("base_link"), limb=Limb.ARM)

    assert state_space("input", (leader,)).names == (
        "input_arm/shoulder_pan",
        "input_arm/shoulder_lift",
        "input_arm/elbow_flex",
        "input_arm/wrist_flex",
        "input_arm/wrist_roll",
    )


def test_franka_component_graph_is_topological_and_capability_bearing() -> None:
    graph = embodiments["franka"].components
    arm, gripper = graph
    assert arm.component_id == ComponentId("arm")
    assert arm.kind is ComponentKind.MANIPULATOR
    assert arm.capabilities == (Capability.SPATIAL_MOTION_SE3,)
    assert arm.role is ComponentRole.BODY
    assert isinstance(arm.mount, RootMount)
    assert gripper.component_id == ComponentId("gripper")
    assert gripper.kind is ComponentKind.EFFECTOR
    assert gripper.capabilities == (
        Capability.SPATIAL_MOTION_SE3,
        Capability.GRASP,
        Capability.GRASP_PARALLEL,
    )
    assert isinstance(gripper.mount, MountedOn)
    assert gripper.mount.parent == "arm"
    assert gripper.mount.frame == "panda_link8"


def test_mobile_base_is_a_component_not_a_robot_category() -> None:
    base = embodiments["panda_omron"].components[0]
    assert base.kind is ComponentKind.MOBILE_BASE
    assert Capability.LOCOMOTION_PLANAR in base.capabilities


def test_bimanuality_is_two_effector_components() -> None:
    graph = embodiments["bimanual-so101"].components
    effectors = tuple(item for item in graph if item.kind is ComponentKind.EFFECTOR)
    assert tuple(item.component_id for item in effectors) == ("left_jaw", "right_jaw")
