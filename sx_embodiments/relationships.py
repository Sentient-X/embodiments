"""What one robot is made of, and whose number each part of it rests on.

:meth:`~sx_embodiments.instance.ResolvedInstance.relationships` answers for a robot of which
only the design, only the motors, or everything is known::

    joint = resolved.relationships(body).joint("left_elbow_pitch_joint")
    joint.actuator.unit                  # the motor in it, None when nobody recorded it
    joint.friction.in_force.source       # Source.ACTUATOR_UNIT
    joint.friction.considered            # every source, best first, and why each is or is not used

**The rule.** A joint's friction, and its rotor inertia, are each the first of these that
states one:

1. the fit made in place on this robot, unless the robot does not use it or another actuator
   has driven the joint since;
2. the installed actuator's own bench calibration;
3. what is known of its product (:mod:`sx_embodiments.actuators`);
4. nothing: unknown, never zero.

The second and third are stated at the actuator's output shaft and reach the joint through its
drive map (:class:`~sx_embodiments.friction.DriveFriction`; inertia by the ratio squared). A
joint without a documented drive map takes neither.

**A fit states only what it identified.** One whose entry for the joint is zero in every friction
term, or whose rotor inertia is zero, states nothing of it
(:attr:`~sx_embodiments.calibration.JointFriction.identified_model`), and the next source ranks.

**A fit the robot does not use** is set aside whole, link inertials too, and shown with why
(:attr:`~sx_embodiments.instance.ResolvedInstance.set_aside`): one made against another
description (:mod:`sx_embodiments.redescription`) gives the parameters of another model.

**A replaced actuator** sets the joint's fit aside, friction and rotor inertia both. The fit's
link inertials stay in force: they describe the structure the joint carries, and a replacement
of the same product weighs what it replaced. A motor of another product is another design.

**How fast a joint turns** is a fact of the design, so :mod:`sx_embodiments.joint_speeds` answers
it, by the same ranking, for a body of which no robot is known.

**What may be acted on.** An estimate is good enough to simulate and to show. A controller
feeds friction forward only from :attr:`Resolution.actionable`: a number measured on the very
motor that is installed (:attr:`Identity.CONFIRMED`). Too little friction leaves a joint
sluggish, and held at a stop; too much drives it, and can release a joint that then falls. So a
fit whose motor nobody recorded, one matched only by its bus address, and a product's typical
value are in force and are not actionable.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass, replace
from enum import StrEnum

from .actuators import ActuatorFacts
from .calibration import (
    CalibrationId,
    DynamicsCalibration,
    JointFriction,
    UnitSerial,
    calibration_id,
)
from .embodiment import Embodiment
from .friction import DriveFriction, ShaftFriction
from .instance import (
    InstanceError,
    ResolvedActuator,
    ResolvedCamera,
    ResolvedFrame,
    ResolvedInstance,
    ResolvedJoint,
    Slot,
    SlotKind,
    is_endpoint,
)
from .layout import ActuationBinding, DirectDrive, LinkageDrive
from .parts import CameraSpec


class Source(StrEnum):
    """Whose number a torque or a speed rests on."""

    ROBOT_FIT = "robot_fit"  # a fit made in place on this robot
    ACTUATOR_UNIT = "actuator_unit"  # the installed motor's own bench calibration
    ACTUATOR_MODEL = "actuator_model"  # what is known of that motor's product
    DESCRIPTION = "description"  # the design's estimated inertials and stated limits


class Standing(StrEnum):
    """Why a source is, or is not, the one used."""

    IN_FORCE = "in_force"
    OUTRANKED = "outranked"  # it states a value, and a better source does too
    ACTUATOR_REPLACED = "actuator_replaced"  # fitted with another actuator than is installed
    SET_ASIDE = "set_aside"  # the robot does not use the fit (``ResolvedInstance.set_aside``)
    NO_DRIVE_MAP = "no_drive_map"  # an actuator's number, and no ratio to carry it through
    NOT_STATED = "not_stated"  # it says nothing of this


class Identity(StrEnum):
    """Whether a measurement was made on the actuator that is installed."""

    CONFIRMED = "confirmed"  # both name the motor's own identity, and it is the same
    ENDPOINT = "endpoint"  # both name one bus address, where a replacement answers too
    UNKNOWN = "unknown"  # one of them names no motor, or they name it in different ways
    REPLACED = "replaced"  # they name two

    @classmethod
    def of(cls, measured: UnitSerial | None, installed: UnitSerial | None) -> Identity:
        if measured is None or installed is None:
            return cls.UNKNOWN
        if measured == installed:
            return cls.ENDPOINT if is_endpoint(installed) else cls.CONFIRMED
        return cls.REPLACED if is_endpoint(measured) == is_endpoint(installed) else cls.UNKNOWN


@dataclass(frozen=True, slots=True)
class Considered[T]:
    """One source of one quantity: what it states at the joint, and where it stands."""

    source: Source
    standing: Standing
    #: ``None`` where it states nothing, or nothing that can be carried to the joint.
    value: T | None
    #: The measurement it is. A robot fit that covers the joint and did not identify the
    #: quantity has one and states nothing; where no fit covers the joint there is none.
    calibration: CalibrationId | None = None
    #: The actuator it was measured on, for a fit or a bench calibration that says.
    unit: UnitSerial | None = None
    #: ``None`` for a source that is not a measurement of one actuator, or is absent.
    identity: Identity | None = None
    #: Where a product's facts are from, or why the description's number is not one.
    reference: str | None = None


@dataclass(frozen=True, slots=True)
class Resolution[T]:
    """One quantity of one joint: every source considered, best first."""

    considered: tuple[Considered[T], ...]

    @classmethod
    def of(cls, sources: Sequence[Considered[T]]) -> Resolution[T]:
        """The first source with a value and nothing against it is in force."""
        found: list[Considered[T]] = []
        settled = False
        for item in sources:
            if item.standing is Standing.IN_FORCE:
                item = replace(item, standing=Standing.OUTRANKED) if settled else item
                settled = True
            found.append(item)
        return cls(tuple(found))

    @property
    def in_force(self) -> Considered[T] | None:
        return next((i for i in self.considered if i.standing is Standing.IN_FORCE), None)

    @property
    def actionable(self) -> Considered[T] | None:
        """The one in force, when it was measured on the very motor installed."""
        found = self.in_force
        return found if found is not None and found.identity is Identity.CONFIRMED else None


@dataclass(frozen=True, slots=True)
class JointRelation:
    """One joint: what drives it, what reads it, and what is known of both."""

    joint: str
    #: The component it belongs to; ``None`` for a joint of the description the body's state
    #: does not hold.
    component: str | None
    #: The design's drive: its bus, address and map for a :class:`DirectDrive`.
    actuation: ActuationBinding | None
    #: The actuator slot with its installed unit, zero, direction and travel, and the encoder's;
    #: ``None`` where the joint has no such slot.
    actuator: ResolvedJoint | None
    encoder: ResolvedJoint | None
    #: The products the design drives it with, and the one the installed unit says it is.
    design_models: tuple[str, ...]
    installed_model: str | None
    friction: Resolution[DriveFriction]
    #: The rotor's inertia at the joint, kg·m² (kg for a prismatic joint).
    armature: Resolution[float]
    #: Output torque per winding current of the installed motor, N·m/A at its own shaft.
    torque_constant: Resolution[float]

    @property
    def calibrations(self) -> tuple[CalibrationId, ...]:
        """Every calibration that bears on the joint, whether or not it is in force."""
        zeros = (slot.measured for slot in (self.actuator, self.encoder) if slot is not None)
        sources = (
            *self.friction.considered,
            *self.armature.considered,
            *self.torque_constant.considered,
        )
        found = (*zeros, *(item.calibration for item in sources))
        return tuple(sorted({item for item in found if item is not None}))


@dataclass(frozen=True, slots=True)
class CameraRelation:
    """One camera, declared or added: its unit and lens (nominal when ``measured`` is unset),
    and every measured edge it stands on; with none, it stands where the design puts it."""

    camera: ResolvedCamera
    frame: str
    added: bool
    mounts: tuple[ResolvedFrame, ...]


@dataclass(frozen=True, slots=True)
class ComponentRelation:
    """One component that is not a camera: the unit it is, its joints, and the measured edges
    that name the unit."""

    component: str
    unit: UnitSerial | None
    joints: tuple[str, ...]
    frames: tuple[ResolvedFrame, ...]


@dataclass(frozen=True, slots=True)
class LinkRelation:
    """One link's mass properties: a fit's, or the description's (``calibration`` unset)."""

    link: str
    source: Source
    calibration: CalibrationId | None


@dataclass(frozen=True, slots=True)
class RobotRelationships:
    joints: tuple[JointRelation, ...]
    cameras: tuple[CameraRelation, ...]
    components: tuple[ComponentRelation, ...]
    links: tuple[LinkRelation, ...]
    #: Selected calibrations of kinds nothing here reads.
    unread: tuple[CalibrationId, ...]

    def joint(self, name: str) -> JointRelation:
        found = next((joint for joint in self.joints if joint.joint == name), None)
        if found is None:
            raise InstanceError(f"the body has no joint {name!r}")
        return found


def robot_relationships(
    embodiment: Embodiment,
    robot: ResolvedInstance,
    facts: Callable[[str], ActuatorFacts | None],
) -> RobotRelationships:
    fitted = robot.instance.fitted(embodiment)
    fits = _fits(robot)
    slots = {joint.slot: joint for joint in robot.joints}
    benched = {item.slot: item for item in robot.actuators}
    joints: list[JointRelation] = []
    for coordinate, name in zip(embodiment.state.coordinates, embodiment.joint_names, strict=True):
        place = f"{coordinate.instance}/{coordinate.axis.name}"
        actuator = Slot(SlotKind.ACTUATOR, place)
        joints.append(
            _joint(
                name,
                str(coordinate.instance),
                coordinate.axis.actuation,
                slots.get(actuator),
                slots.get(Slot(SlotKind.ENCODER, place)),
                fits.get(name, ()),
                benched.get(actuator),
                facts,
            )
        )
    held = {joint.joint for joint in joints}
    # A fit in use names only joints this body has; one set aside may name another body's.
    joints.extend(
        _joint(name, None, None, None, None, found, None, facts)
        for name, found in sorted(fits.items(), key=lambda entry: entry[0])
        if name not in held and found[0].used
    )
    declared = {camera.name for camera in embodiment.cameras}
    frames = {camera.name: str(camera.frame) for camera in fitted.cameras}
    masses = {item.link: fit.measured for fit in robot.dynamics for item in fit.calibration.links}
    members: dict[str, list[str]] = {}
    for joint in joints:
        if joint.component is not None:
            members.setdefault(joint.component, []).append(joint.joint)
    components: list[ComponentRelation] = []
    for component in fitted.components:
        if isinstance(component.part, CameraSpec):
            continue
        instance = str(component.instance)
        unit = robot.instance.unit_in(Slot(SlotKind.COMPONENT, instance))
        components.append(
            ComponentRelation(
                instance,
                unit,
                tuple(members.get(instance, ())),
                tuple(item for item in robot.frames if unit in item.calibration.units),
            )
        )
    return RobotRelationships(
        tuple(joints),
        tuple(
            CameraRelation(
                camera,
                frames[camera.name],
                camera.name not in declared,
                tuple(
                    item
                    for item in robot.frames
                    if frames[camera.name]
                    in (item.calibration.parent_frame, item.calibration.child_frame)
                ),
            )
            for camera in robot.cameras
        ),
        tuple(components),
        tuple(_links(embodiment, masses)),
        tuple(sorted(calibration_id(item) for item in robot.others)),
    )


def _links(embodiment: Embodiment, fitted: Mapping[str, CalibrationId]) -> list[LinkRelation]:
    root = ET.fromstring(embodiment.urdf_bytes)  # nosec B314 - registry-owned description
    names = [link.attrib["name"] for link in root.findall("link")]
    return [
        LinkRelation(
            name,
            Source.ROBOT_FIT if name in fitted else Source.DESCRIPTION,
            fitted.get(name),
        )
        for name in names
    ]


@dataclass(frozen=True, slots=True)
class _InPlace:
    """What one fit made in place says of one joint, and whether the robot uses the fit."""

    measured: CalibrationId
    stiction_velocity: float
    joint: JointFriction
    used: bool


def _fits(robot: ResolvedInstance) -> dict[str, tuple[_InPlace, ...]]:
    """Every fit of each joint, the one in use first."""
    found: dict[str, list[_InPlace]] = {}
    carried = [(item.measured, item.calibration, True) for item in robot.dynamics]
    carried += [
        (item.measured, item.calibration, False)
        for item in robot.set_aside
        if isinstance(item.calibration, DynamicsCalibration)
    ]
    for measured, fit, used in carried:
        for joint in fit.joints:
            found.setdefault(joint.joint, []).append(
                _InPlace(measured, fit.stiction_velocity, joint, used)
            )
    return {joint: tuple(fits) for joint, fits in found.items()}


def _joint(
    name: str,
    component: str | None,
    actuation: ActuationBinding | None,
    actuator: ResolvedJoint | None,
    encoder: ResolvedJoint | None,
    fits: tuple[_InPlace, ...],
    bench: ResolvedActuator | None,
    facts: Callable[[str], ActuatorFacts | None],
) -> JointRelation:
    installed = actuator.unit if actuator is not None else None
    ratio: float | None = None
    design: tuple[str, ...] = ()
    if isinstance(actuation, DirectDrive):
        binding = actuation.actuator
        turned = actuator.direction if actuator is not None else 1
        ratio = binding.sign * turned * binding.reduction
        design = (binding.model.value,)
    elif isinstance(actuation, LinkageDrive):
        design = tuple(binding.model.value for binding in actuation.actuators)
    named = bench.calibration.model if bench is not None else None
    # Which motors of a linkage give what is as undocumented as its map.
    product = named or (next(iter(design)) if len(set(design)) == 1 else None)
    known = facts(product) if product is not None else None

    def fitted[T](stated: Callable[[_InPlace], T | None]) -> tuple[Considered[T], ...]:
        """What each fit says of a quantity it can identify. One that covers the joint and did
        not identify it is named; with no ``calibration`` no fit covers the joint."""
        found: list[Considered[T]] = []
        for fit in fits:
            value = stated(fit)
            if value is None:
                found.append(Considered(Source.ROBOT_FIT, Standing.NOT_STATED, None, fit.measured))
                continue
            identity = Identity.of(fit.joint.actuator, installed)
            standing = Standing.IN_FORCE
            if not fit.used:
                standing = Standing.SET_ASIDE
            elif identity is Identity.REPLACED:
                standing = Standing.ACTUATOR_REPLACED
            found.append(
                Considered(
                    Source.ROBOT_FIT, standing, value, fit.measured, fit.joint.actuator, identity
                )
            )
        return tuple(found) or (Considered(Source.ROBOT_FIT, Standing.NOT_STATED, None),)

    def sources[S, T](
        in_place: tuple[Considered[T], ...],
        measured: S | None,
        typical: S | None,
        carry: Callable[[S], T | None],
    ) -> Resolution[T]:
        """The chain of one quantity: a fit's at the joint, and an actuator's to carry there."""

        def carried(source: Source, value: S) -> Considered[T]:
            joint = carry(value)
            standing = Standing.IN_FORCE if joint is not None else Standing.NO_DRIVE_MAP
            return Considered(source, standing, joint)

        unit = Considered[T](Source.ACTUATOR_UNIT, Standing.NOT_STATED, None)
        model = Considered[T](Source.ACTUATOR_MODEL, Standing.NOT_STATED, None)
        if bench is not None and measured is not None:
            unit = replace(
                carried(Source.ACTUATOR_UNIT, measured),
                calibration=bench.measured,
                unit=bench.calibration.unit,
                identity=Identity.of(bench.calibration.unit, installed),
            )
        if known is not None and typical is not None:
            model = replace(carried(Source.ACTUATOR_MODEL, typical), reference=known.reference)
        return Resolution[T].of((*in_place, unit, model))

    def friction(shaft: ShaftFriction) -> DriveFriction | None:
        return DriveFriction(shaft, ratio) if ratio is not None else None

    def armature(inertia: float) -> float | None:
        return inertia * ratio**2 if ratio is not None else None

    own = bench.calibration if bench is not None else None
    return JointRelation(
        name,
        component,
        actuation,
        actuator,
        encoder,
        design,
        named,
        sources(
            fitted(
                lambda fit: (
                    DriveFriction(fit.joint.shaft(fit.stiction_velocity))
                    if fit.joint.identified_model is not None
                    else None
                )
            ),
            own.friction if own is not None else None,
            known.friction if known is not None else None,
            friction,
        ),
        sources(
            fitted(lambda fit: fit.joint.identified_armature),
            own.armature if own is not None else None,
            known.armature if known is not None else None,
            armature,
        ),
        sources(
            # No fit made in place identifies it.
            (Considered(Source.ROBOT_FIT, Standing.NOT_STATED, None),),
            own.torque_constant if own is not None else None,
            known.torque_constant if known is not None else None,
            lambda constant: constant,
        ),
    )
