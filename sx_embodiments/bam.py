"""BAM's parameter files, read and written, and the motors it ships identified.

BAM (Rhoban's "Better Actuator Models", https://github.com/Rhoban/bam) fits one friction model,
M1 to M6, to pendulum recordings of a motor and writes a flat JSON object. :class:`BamParameters`
is that file: its friction as a :class:`~sx_embodiments.friction.FrictionModel`, the armature and
torque constant, and every other key as given (the rig's offset and delay, the winding
resistance, whatever a later BAM adds), so reading and writing loses nothing.

``bam-identified.json`` holds upstream's own files at one commit (``tools/mint_bam_parity.py``).
``sx_embodiments.actuators`` states them as product facts.
"""

from __future__ import annotations

import json
import math
from collections.abc import Mapping
from dataclasses import dataclass, field
from functools import cache
from pathlib import Path
from typing import Final, cast

from sx_contracts.identity import JsonValue

from .friction import BAM, BamFriction, FrictionError, FrictionModel

_M1: Final[Mapping[str, tuple[str, ...]]] = {
    "friction_base": ("coulomb",),
    "friction_viscous": ("viscous",),
}
_STRIBECK: Final[Mapping[str, tuple[str, ...]]] = {
    "friction_stribeck": ("stribeck",),
    "dtheta_stribeck": ("stribeck_velocity",),
    "alpha": ("stribeck_exponent",),
}
_LOAD: Final[Mapping[str, tuple[str, ...]]] = {
    "load_friction_base": ("load_motor", "load_external")
}
_DIRECTIONAL: Final[Mapping[str, tuple[str, ...]]] = {
    "load_friction_motor": ("load_motor",),
    "load_friction_external": ("load_external",),
    "load_friction_motor_stribeck": ("load_motor_stribeck",),
    "load_friction_external_stribeck": ("load_external_stribeck",),
}
#: Each BAM model's friction keys, and the :class:`BamFriction` terms each one is.
VARIANTS: Final[Mapping[str, Mapping[str, tuple[str, ...]]]] = {
    "m1": _M1,
    "m2": {**_M1, **_STRIBECK},
    "m3": {**_M1, **_LOAD},
    "m4": {
        **_M1,
        **_STRIBECK,
        **_LOAD,
        "load_friction_stribeck": ("load_motor_stribeck", "load_external_stribeck"),
    },
    "m5": {**_M1, **_STRIBECK, **_DIRECTIONAL},
    "m6": {
        **_M1,
        **_STRIBECK,
        **_DIRECTIONAL,
        "load_friction_motor_quad": ("load_motor_quadratic",),
        "load_friction_external_quad": ("load_external_quadratic",),
    },
}

#: The BAM model a product's facts state: M6, the whole law. It is the only one with every
#: effect BAM identifies, the least BAM asks a contributed motor to have, and the one its own
#: guides load. BAM publishes no validation error per model, so nothing ranks a smaller one first.
DEFAULT_VARIANT: Final = "m6"


@dataclass(frozen=True, slots=True)
class BamParameters:
    """One BAM parameter file."""

    #: BAM's name for the model: ``m1`` to ``m6``, or one this package does not know, whose
    #: friction is then a kind of its own (``bam.<variant>``), carried whole and not evaluated.
    variant: str
    friction: FrictionModel
    #: Apparent inertia at the output shaft, kg·m², and output torque per ampere, N·m/A.
    armature: float | None = None
    torque_constant: float | None = None
    #: Every other key, as given.
    others: Mapping[str, JsonValue] = field(default_factory=dict[str, JsonValue], hash=False)

    @classmethod
    def read(cls, document: Mapping[str, JsonValue]) -> BamParameters:
        rest = dict(document)
        variant = rest.pop("model", None)
        if not isinstance(variant, str):
            raise FrictionError("a BAM parameter file names its model")
        armature, torque_constant = _number(rest, "armature"), _number(rest, "kt")
        keys = VARIANTS.get(variant)
        if keys is None:
            return cls(variant, FrictionModel(f"{BAM}.{variant}", rest), armature, torque_constant)
        missing = sorted(set(keys) - set(rest))
        if missing:
            raise FrictionError(f"BAM {variant} parameters lack {missing}")
        friction = FrictionModel(
            BAM, {term: rest[key] for key, terms in keys.items() for term in terms}
        )
        others = {key: value for key, value in rest.items() if key not in keys}
        return cls(variant, friction, armature, torque_constant, others)

    def to_dict(self) -> dict[str, JsonValue]:
        """The file. A friction with a term the variant has no key for is refused."""
        document: dict[str, JsonValue] = {"model": self.variant, **self._friction()}
        if self.armature is not None:
            document["armature"] = self.armature
        if self.torque_constant is not None:
            document["kt"] = self.torque_constant
        repeated = sorted(set(document) & set(self.others))
        if repeated:
            raise FrictionError(f"BAM parameters state {repeated} twice")
        return {**document, **self.others}

    def _friction(self) -> dict[str, JsonValue]:
        keys, model = VARIANTS.get(self.variant), self.friction
        if keys is None:
            if model.kind != f"{BAM}.{self.variant}":
                raise FrictionError(f"{model.kind!r} is not BAM {self.variant} friction")
            return dict(model.parameters)
        law = BamFriction.of(model)
        written = {term for terms in keys.values() for term in terms}
        beyond = sorted(term for term, value in law.terms.items() if value and term not in written)
        if beyond:
            raise FrictionError(f"BAM {self.variant} has no {beyond}")
        if "alpha" in keys and not (law.stribeck_velocity and law.stribeck_exponent):
            raise FrictionError(f"BAM {self.variant} has a Stribeck curve; this friction has none")
        document: dict[str, JsonValue] = {}
        for key, terms in keys.items():
            if len({law.terms[term] for term in terms}) > 1:
                raise FrictionError(f"BAM {self.variant} has one {key} for drive and load")
            document[key] = model.parameters.get(terms[0], 0.0)
        return document


def _number(document: dict[str, JsonValue], key: str) -> float | None:
    """The number under ``key``, taken out of ``document``; None where the file has none."""
    if key not in document:
        return None
    value = document.pop(key)
    if isinstance(value, bool) or not isinstance(value, int | float) or not math.isfinite(value):
        raise FrictionError(f"BAM parameter {key!r} is a finite number")
    return value


@dataclass(frozen=True, slots=True)
class BamIdentified:
    """The parameter files upstream ships, by ``<motor>/<variant>.json``."""

    repository: str
    commit: str
    files: Mapping[str, Mapping[str, JsonValue]] = field(hash=False)

    def parameters(self, motor: str, variant: str = DEFAULT_VARIANT) -> BamParameters:
        return BamParameters.read(self.files[f"{motor}/{variant}.json"])

    def reference(self, motor: str, variant: str = DEFAULT_VARIANT) -> str:
        """Where one file is: the repository, the commit and the path."""
        return f"{self.repository}/blob/{self.commit}/bam/params/{motor}/{variant}.json"


@cache
def bam_identified() -> BamIdentified:
    """What upstream ships, at the commit ``bam-identified.json`` names."""
    text = Path(__file__).with_name("bam-identified.json").read_text(encoding="utf-8")
    document = cast("dict[str, JsonValue]", json.loads(text))
    return BamIdentified(
        cast(str, document["repository"]),
        cast(str, document["commit"]),
        cast("dict[str, dict[str, JsonValue]]", document["files"]),
    )
