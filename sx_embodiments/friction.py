"""A joint's friction: any model, named by its kind.

A calibration records a :class:`FrictionModel`: a ``kind`` and that kind's own parameters. What
turns it into a torque is a :class:`FrictionLaw`, which the kind's reader builds from the
parameters (:func:`register_friction`). Any package can register a kind; none needs this one
edited. A model whose kind this process does not know is still a whole record: it is read,
written and identified by its content like any other, and :meth:`FrictionModel.law` refuses it
(:class:`UnknownFrictionError`) when a torque is asked of it. It is never zero friction.

``bam`` is the kind this package ships: :class:`BamFriction`, Rhoban's "Better Actuator Models"
M1 to M6 as one family, each model the terms it frees. ``sx_embodiment_drivers::JointFriction``
is its real-time evaluator.
"""

from __future__ import annotations

import json
import math
from collections.abc import Callable, Mapping
from dataclasses import dataclass, field, fields
from typing import Final, Protocol, cast

from sx_contracts.identity import JsonValue, canonical_json

from .errors import EmbodimentError


class FrictionError(EmbodimentError):
    """A friction model's parameters are not ones its kind takes, or its law lacks an input."""


class UnknownFrictionError(FrictionError):
    """A torque was asked of a friction kind this process has no law for."""

    def __init__(self, kind: str) -> None:
        super().__init__(
            f"no law is registered for friction kind {kind!r}: its torque is unknown, not zero"
        )
        self.kind = kind


@dataclass(frozen=True, slots=True)
class FrictionState:
    """What a joint is doing when its friction is asked for, in the joint's own units."""

    velocity: float
    #: The torque the drive delivers, and the load's torque on the joint (gravity's, ``-g(q)``).
    motor: float = 0.0
    external: float = 0.0
    #: Whatever else a kind reads (a winding temperature, a position), by the name it reads.
    observed: Mapping[str, float] = field(default_factory=dict[str, float])

    def reading(self, name: str) -> float:
        value = self.observed.get(name)
        if value is None:
            raise FrictionError(f"this friction reads {name!r}, which was not observed")
        return value


class FrictionLaw(Protocol):
    """One joint's friction as a function of its state, in two parts, because a feed-forward
    and a simulator apply them differently: the dry part has no direction at rest."""

    def budget(self, state: FrictionState) -> float:
        """The most dry friction can resist in this state, at least zero."""
        ...

    def drag(self, state: FrictionState) -> float:
        """The torque the drive adds against friction that vanishes at rest, signed as the
        velocity."""
        ...


FrictionReader = Callable[[Mapping[str, JsonValue]], FrictionLaw]
"""Builds a kind's law from its parameters, refusing with :class:`FrictionError` any it does
not take: the kind's parameter schema."""

_READERS: Final[dict[str, FrictionReader]] = {}


def register_friction(kind: str, reader: FrictionReader) -> None:
    """Teach this process a friction kind. A kind has one reader."""
    _named(kind)
    if _READERS.setdefault(kind, reader) != reader:
        raise FrictionError(f"friction kind {kind!r} is already registered")


def _named(kind: str) -> None:
    if not kind.strip() or kind != kind.strip():
        raise FrictionError("its friction does not say what kind it is")


@dataclass(frozen=True, slots=True)
class FrictionModel:
    """A friction model as recorded: its kind and that kind's parameters, any JSON object."""

    kind: str
    parameters: Mapping[str, JsonValue] = field(hash=False)

    def __post_init__(self) -> None:
        _named(self.kind)
        object.__setattr__(self, "parameters", _copy(self.parameters))
        if self.known:
            self.law()

    @property
    def known(self) -> bool:
        """Whether this process has a law for the kind."""
        return self.kind in _READERS

    def law(self) -> FrictionLaw:
        reader = _READERS.get(self.kind)
        if reader is None:
            raise UnknownFrictionError(self.kind)
        return reader(self.parameters)

    def to_dict(self) -> dict[str, JsonValue]:
        return {"kind": self.kind, "parameters": _copy(self.parameters)}


def _copy(parameters: Mapping[str, JsonValue]) -> dict[str, JsonValue]:
    """The parameters' own copy: finite JSON, every number and key as given."""
    try:
        return cast("dict[str, JsonValue]", json.loads(canonical_json(dict(parameters))))
    except (TypeError, ValueError) as error:
        raise FrictionError("its friction holds a value that cannot be recorded") from error


#: rad/s: the speed at which dry friction's smooth sign reaches tanh(1) of it, where a friction
#: comes with none of its own. It is this package's choice, not a property of any motor: a model
#: like BAM's bounds the torque that stops a joint and has no such speed.
STICTION_VELOCITY: Final = 0.02


@dataclass(frozen=True, slots=True)
class ShaftFriction:
    """A friction model as a feed-forward applies it at one shaft: a joint's, or an actuator's
    own output. ``stiction_velocity`` is the speed its dry part turns on over and
    ``velocity_deadband`` the speed below which none is added, both at that shaft."""

    model: FrictionModel
    stiction_velocity: float
    velocity_deadband: float = 0.0

    def __post_init__(self) -> None:
        if not (math.isfinite(self.stiction_velocity) and self.stiction_velocity > 0.0):
            raise FrictionError("its sliding speed is not above zero")
        if not (math.isfinite(self.velocity_deadband) and self.velocity_deadband >= 0.0):
            raise FrictionError("its speed deadband is below zero or not a usable number")

    def torque(self, state: FrictionState) -> float:
        """What the drive adds against friction in ``state``: the drag, and the dry budget with
        a smooth sign, so nothing at rest, where the direction is unknown."""
        law = self.model.law()
        sliding = max(abs(state.velocity) - self.velocity_deadband, 0.0)
        return law.drag(state) + math.copysign(
            math.tanh(sliding / self.stiction_velocity), state.velocity
        ) * law.budget(state)


@dataclass(frozen=True, slots=True)
class DriveFriction:
    """One joint's friction, stated at the shaft it was measured on and read at the joint.

    ``ratio`` is shaft turns per joint turn, signed: 1 for friction measured at the joint, and
    ``sign * direction * reduction`` of its drive map for friction of the actuator. The shaft
    turns at ``ratio * velocity`` under ``torque / ratio``, and what it needs reaches the joint
    as ``ratio * torque``, so power is the same on both sides. That holds for any law, so a
    model is carried whole and never rescaled. ``FrictionState.observed`` is the actuator's own
    (a winding temperature) and passes as it is.
    """

    shaft: ShaftFriction
    ratio: float = 1.0

    def __post_init__(self) -> None:
        if not math.isfinite(self.ratio) or self.ratio == 0.0:
            raise FrictionError("a drive's ratio is finite and not zero")

    def torque(self, state: FrictionState) -> float:
        """The torque at the joint, for the joint's ``state``."""
        ratio = self.ratio
        return ratio * self.shaft.torque(
            FrictionState(
                ratio * state.velocity,
                state.motor / ratio,
                state.external / ratio,
                state.observed,
            )
        )


BAM: Final = "bam"


@dataclass(frozen=True, slots=True)
class BamFriction:
    """BAM's friction family (Duclusaud and Passault, https://github.com/Rhoban/bam at
    1a5cd29, Apache-2.0; ``bam/model.py``), equal to ``Model.compute_frictions`` there for every
    motor BAM ships (``tests/test_bam.py``)::

        budget  = coulomb + |e tau_ext - m tau_motor|
                + s(qd) (stribeck + |e_s tau_ext - m_s tau_motor| + quadratic)
        s(qd)   = exp(-|qd / stribeck_velocity| ^ stribeck_exponent)
        drag    = viscous qd

    A model is the terms it frees, every other one zero: M1 ``coulomb`` and ``viscous``; M2
    adds the Stribeck terms; M3 adds load, with ``load_motor`` equal to ``load_external``; M4
    is both, the Stribeck loads equal too; M5 lets each pair differ; M6 adds the quadratic
    terms. Those count only while drive and load oppose each other, and take the square of
    the smaller: ``load_external_quadratic · τ_ext²`` where the drive is the larger,
    ``load_motor_quadratic · τ_motor²`` where the load is.
    """

    #: N·m (N for a prismatic joint).
    coulomb: float
    #: N·m·s/rad.
    viscous: float
    #: N·m of extra friction near standstill, fading over ``stribeck_velocity`` (rad/s).
    stribeck: float = 0.0
    stribeck_velocity: float = 0.0
    stribeck_exponent: float = 0.0
    #: Friction per N·m of drive and of load torque through the gearbox, and the same near
    #: standstill.
    load_motor: float = 0.0
    load_external: float = 0.0
    load_motor_stribeck: float = 0.0
    load_external_stribeck: float = 0.0
    #: 1/(N·m).
    load_motor_quadratic: float = 0.0
    load_external_quadratic: float = 0.0

    def __post_init__(self) -> None:
        if not all(math.isfinite(value) and value >= 0.0 for value in self.terms.values()):
            raise FrictionError("a friction value is below zero or not a usable number")
        if self.fades and not (self.stribeck_velocity > 0.0 and self.stribeck_exponent > 0.0):
            raise FrictionError("its Stribeck friction has no speed or exponent above zero")

    @property
    def fades(self) -> bool:
        """Whether any term follows the Stribeck curve."""
        return any(
            (
                self.stribeck,
                self.load_motor_stribeck,
                self.load_external_stribeck,
                self.load_motor_quadratic,
                self.load_external_quadratic,
            )
        )

    @property
    def resists(self) -> bool:
        """Whether any term adds torque in some state; the Stribeck curve's shape alone does not."""
        return any(
            value
            for name, value in self.terms.items()
            if name not in ("stribeck_velocity", "stribeck_exponent")
        )

    @property
    def terms(self) -> dict[str, float]:
        """Every term by name, in document order."""
        return {name: getattr(self, name) for name in BAM_TERMS}

    @property
    def model(self) -> FrictionModel:
        """The record of this law: Coulomb and viscous, and every other term that is not zero."""
        return FrictionModel(
            BAM,
            {
                name: value
                for name, value in self.terms.items()
                if value or name in ("coulomb", "viscous")
            },
        )

    @property
    def is_linear(self) -> bool:
        """Only M1's terms: torque is linear in them, so a regressor can carry them."""
        return not any(value for name, value in self.terms.items() if name not in _LINEAR_TERMS)

    @classmethod
    def read(cls, parameters: Mapping[str, JsonValue]) -> BamFriction:
        if missing := sorted({"coulomb", "viscous"} - set(parameters)):
            raise FrictionError(f"its friction does not give its {' or '.join(missing)} value")
        if unknown := sorted(set(parameters) - set(BAM_TERMS)):
            raise FrictionError(
                f"its friction has values this version does not read: {', '.join(unknown)}"
            )
        terms: dict[str, float] = {}
        for name, value in parameters.items():
            if isinstance(value, bool) or not isinstance(value, int | float):
                said = name.replace("_", " ")
                raise FrictionError(f"its friction does not give its {said} as a number")
            terms[name] = float(value)
        return cls(**terms)

    @classmethod
    def of(cls, model: FrictionModel) -> BamFriction:
        """The BAM law of a model that must be one."""
        if model.kind != BAM:
            raise FrictionError(f"expected {BAM} friction, found {model.kind!r}")
        return cls.read(model.parameters)

    def budget(self, state: FrictionState) -> float:
        motor, external = state.motor, state.external
        moving = self.coulomb + abs(self.load_external * external - self.load_motor * motor)
        if self.stribeck_velocity <= 0.0:
            return moving
        fade = math.exp(-(abs(state.velocity / self.stribeck_velocity) ** self.stribeck_exponent))
        return moving + fade * (
            self.stribeck
            + abs(self.load_external_stribeck * external - self.load_motor_stribeck * motor)
            + self._quadratic(motor, external)
        )

    def _quadratic(self, motor: float, external: float) -> float:
        if (motor > 0.0 and external > 0.0) or (motor < 0.0 and external < 0.0):
            return 0.0
        if abs(external) < abs(motor):
            return self.load_external_quadratic * external * external
        if abs(external) > abs(motor):
            return self.load_motor_quadratic * motor * motor
        return 0.0

    def drag(self, state: FrictionState) -> float:
        return self.viscous * state.velocity


#: Every BAM term, in document order.
BAM_TERMS: Final[tuple[str, ...]] = tuple(item.name for item in fields(BamFriction))
_LINEAR_TERMS: Final = frozenset({"coulomb", "viscous", "stribeck_velocity", "stribeck_exponent"})

register_friction(BAM, BamFriction.read)
