"""The torque a body's joints need: gravity, friction, and all of it for a motion.

:class:`BodyDynamics` answers for a design or for one built robot through the same calls::

    dynamics = BodyDynamics.of(body, resolve(body, configuration, calibrations))
    held = dynamics.gravity(positions)
    held["left_elbow_pitch_joint"].value      # N·m (N for a prismatic joint)
    held["left_elbow_pitch_joint"].inertials  # frozenset({Source.ROBOT_FIT})

Every joint's answer says whose numbers it rests on: mass properties are the description's
estimates or a :class:`~sx_embodiments.calibration.DynamicsCalibration` fitted on this robot,
and friction and rotor inertia are the fit's, the installed motor's or its product's, by the one
rule of :mod:`sx_embodiments.relationships`. What nobody stated is refused, never answered as
zero: a body whose description carries no mass (:class:`NoInertialsError`), friction nobody
stated (:class:`NoFrictionError`), friction of a kind this process has no law for
(:class:`~sx_embodiments.friction.UnknownFrictionError`).

These are estimates. A controller feeds friction forward only on :attr:`BodyDynamics.actionable`
joints.

The rigid part is :class:`~sx_embodiments.calibrate.dynamics.RigidBodyTree`'s, over the design
description each fit was identified against: a fit absorbed that geometry, so a mount measured
since does not move it. ``sx_embodiment_drivers::Dynamics`` is the same model in real time.
Install with the ``calibrate`` extra.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from types import MappingProxyType

from .actuators import ActuatorFacts, actuator_facts
from .calibrate.dynamics import PER_LINK, UPRIGHT, Array, RigidBodyTree
from .calibration import DynamicsCalibration
from .embodiment import Embodiment
from .errors import EmbodimentError
from .friction import DriveFriction, FrictionState
from .instance import InstanceError, ResolvedInstance, nominal_instance, resolve
from .relationships import Resolution, Source


class DynamicsError(EmbodimentError):
    """A torque was asked for that this body's facts do not give."""


class NoInertialsError(DynamicsError):
    """The description gives nothing a joint carries any mass, so its load is unknown."""


class NoFrictionError(DynamicsError):
    """Neither this robot, its motor nor that motor's product states a joint's friction."""


@dataclass(frozen=True, slots=True)
class JointTorque:
    """One joint's torque, N·m (N for a prismatic joint), and what it rests on."""

    value: float
    #: Whose mass properties the links it carries have, both when a fit covers some of them.
    #: Empty for a joint that carries no stated mass, whose rigid torque is then not known, and
    #: for a torque that is friction alone.
    inertials: frozenset[Source]
    #: Where its friction and its rotor inertia come from; ``None`` when none is in ``value``,
    #: because gravity alone was asked for or nobody stated it.
    friction: Source | None = None
    armature: Source | None = None


@dataclass(frozen=True, slots=True, eq=False)
class BodyDynamics:
    """One body's rigid-body dynamics and drive friction, under one ``gravity`` (m/s², in the
    root link's frame)."""

    tree: RigidBodyTree
    calibrations: tuple[DynamicsCalibration, ...]
    gravity_vector: tuple[float, float, float]
    _theta: Array
    _inertials: Mapping[str, frozenset[Source]]
    _friction: Mapping[str, Resolution[DriveFriction]]
    _armature: Mapping[str, Resolution[float]]

    @classmethod
    def of(
        cls,
        embodiment: Embodiment,
        instance: ResolvedInstance | None = None,
        *,
        gravity: tuple[float, float, float] = UPRIGHT,
        facts: Callable[[str], ActuatorFacts | None] = actuator_facts,
    ) -> BodyDynamics:
        """The design's dynamics, or ``instance``'s: every fit it carries applied over them.
        ``facts`` answers what is known of a motor's product."""
        if instance is None:
            instance = resolve(embodiment, nominal_instance(embodiment), ())
        elif instance.instance.embodiment != embodiment.id:
            raise InstanceError("the instance is of a different embodiment")
        elif not all(item.holds for item in instance.dynamics):
            raise InstanceError("a dynamics calibration was identified against another description")
        tree = RigidBodyTree.of(embodiment.urdf_bytes)
        fits = tuple(item.calibration for item in instance.dynamics)
        fitted = {item.link for fit in fits for item in fit.links}
        theta = tree.inertials(*fits)
        massive = {link for i, link in enumerate(tree.links) if theta[PER_LINK * i] > 0.0}
        inertials = {
            axis: frozenset(
                Source.ROBOT_FIT if link in fitted else Source.DESCRIPTION
                for link in tree.carried(axis)
                if link in massive
            )
            for axis in tree.axes
        }
        if not any(inertials.values()):
            raise NoInertialsError(
                f"{embodiment.name}: no joint carries a link its description gives mass, so its "
                "gravity and inertia are unknown"
            )
        followers = sorted({item.joint for fit in fits for item in fit.joints} - set(tree.axes))
        if followers:
            raise DynamicsError(
                f"friction is identified for joints that follow another: {followers}"
            )
        joints = instance.relationships(embodiment, facts).joints
        return cls(
            tree,
            fits,
            gravity,
            theta,
            MappingProxyType(inertials),
            MappingProxyType({joint.joint: joint.friction for joint in joints}),
            MappingProxyType({joint.joint: joint.armature for joint in joints}),
        )

    @property
    def joints(self) -> tuple[str, ...]:
        """Every joint that moves on its own, in description order: the keys of an answer."""
        return self.tree.axes

    @property
    def frictional(self) -> tuple[str, ...]:
        """The joints whose friction somebody stated."""
        return tuple(
            joint
            for joint in self.joints
            if joint in self._friction and self._friction[joint].in_force is not None
        )

    @property
    def actionable(self) -> tuple[str, ...]:
        """The joints whose friction was measured on the very motor installed: the ones a
        controller may feed it forward on (:attr:`Resolution.actionable`)."""
        return tuple(joint for joint in self.frictional if self._friction[joint].actionable)

    def gravity(self, position: Mapping[str, float]) -> dict[str, JointTorque]:
        """The torque each joint needs to hold ``position`` still."""
        held = self._rigid(self._at(position), {}, {})
        return {
            joint: JointTorque(value, self._inertials[joint])
            for joint, value in zip(self.joints, held, strict=True)
        }

    def friction(self, states: Mapping[str, FrictionState]) -> dict[str, JointTorque]:
        """The torque each named joint's drive adds against its friction in the state given for
        it: the feed-forward's, so zero dry friction at rest, where its direction is unknown."""
        self._require(states)
        unstated = sorted(set(states) - set(self.frictional))
        if unstated:
            raise NoFrictionError(f"nobody stated the friction of {unstated}")
        added: dict[str, JointTorque] = {}
        for joint, state in states.items():
            value, source = self._against_friction(joint, state)
            added[joint] = JointTorque(value, frozenset(), source)
        return added

    def _against_friction(self, joint: str, state: FrictionState) -> tuple[float, Source | None]:
        stated = self._friction[joint].in_force if joint in self._friction else None
        if stated is None or stated.value is None:
            return 0.0, None
        return stated.value.torque(state), stated.source

    def inverse(
        self,
        position: Mapping[str, float],
        velocity: Mapping[str, float],
        acceleration: Mapping[str, float],
        observed: Mapping[str, Mapping[str, float]] = MappingProxyType({}),
    ) -> dict[str, JointTorque]:
        """The torque each joint needs to follow a motion: rigid-body torque, and the rotor
        inertia and the friction of every joint somebody stated them for. A joint absent from
        ``velocity`` or ``acceleration`` has none. ``observed`` is what else a joint's friction
        reads, by joint (:attr:`~sx_embodiments.friction.FrictionState.observed`)."""
        self._require(observed)
        q = self._at(position)
        rigid = self._rigid(q, velocity, acceleration)
        held = self._rigid(q, {}, {})
        torques: dict[str, JointTorque] = {}
        for joint, motor, load in zip(self.joints, rigid, held, strict=True):
            # The drive delivers the rigid torque against the load gravity puts on the joint.
            state = FrictionState(
                velocity.get(joint, 0.0), motor, -load, observed=observed.get(joint, {})
            )
            against, friction = self._against_friction(joint, state)
            rotor = self._armature[joint].in_force if joint in self._armature else None
            turned = 0.0
            if rotor is not None and rotor.value is not None:
                turned = rotor.value * acceleration.get(joint, 0.0)
            torques[joint] = JointTorque(
                motor + turned + against,
                self._inertials[joint],
                friction,
                rotor.source if rotor is not None else None,
            )
        return torques

    def _at(self, position: Mapping[str, float]) -> Mapping[str, float]:
        missing = [joint for joint in self.joints if joint not in position]
        if missing:
            raise DynamicsError(f"a torque needs every joint's position; missing {missing}")
        return position

    def _require(self, named: Mapping[str, object]) -> None:
        unknown = sorted(set(named) - set(self.joints))
        if unknown:
            raise DynamicsError(f"the body has no independent joints {unknown}")

    def _rigid(
        self,
        position: Mapping[str, float],
        velocity: Mapping[str, float],
        acceleration: Mapping[str, float],
    ) -> Sequence[float]:
        for named in (position, velocity, acceleration):
            self._require(named)
        tree = self.tree
        torque: list[float] = tree.inverse(
            self._theta,
            tree.vector(position),
            tree.vector(velocity),
            tree.vector(acceleration),
            self.gravity_vector,
        ).tolist()
        return torque
