"""What is known of an actuator because the product is known, whichever robot carries it.

:class:`ActuatorFacts` are a product's, from its datasheet or a bench identification of it, at
the actuator's output shaft: the one its drive map turns (``actuator = sign * (joint - zero) *
reduction``), after any gearbox inside it. A product is an open name. Any package states one
with :func:`register_actuator`; :class:`~sx_embodiments.layout.ActuatorModel` stays the closed
list of products a driver may move, and knowing a motor's friction does not add to it.

The motors BAM ships identified are stated here (:data:`BAM_PRODUCTS`), as its
:data:`~sx_embodiments.bam.DEFAULT_VARIANT`.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, replace
from typing import Final

from .bam import bam_identified
from .errors import LayoutError
from .friction import STICTION_VELOCITY, ShaftFriction
from .layout import ACTUATOR_RATINGS, ActuatorModel


@dataclass(frozen=True, slots=True)
class ActuatorFacts:
    """One product's facts, each ``None`` where nobody stated it, never a guess."""

    model: str
    #: Where they are from: a datasheet, or the bench run that identified the product.
    reference: str
    friction: ShaftFriction | None = None
    #: The rotor's inertia at the output shaft, kg·m².
    armature: float | None = None
    #: Output torque per winding current, N·m/A.
    torque_constant: float | None = None

    def __post_init__(self) -> None:
        for value in (self.model, self.reference):
            if not value.strip() or value != value.strip():
                raise LayoutError("actuator", "facts name their product and where they are from")
        for value in (self.armature, self.torque_constant):
            if value is not None and not (math.isfinite(value) and value > 0.0):
                raise LayoutError("actuator", "armature and torque constant are positive, or unset")


_RATED: Final[dict[str, ActuatorFacts]] = {
    model.value: ActuatorFacts(
        model.value, "sx_embodiments.layout.ACTUATOR_RATINGS", armature=rating.armature_kg_m2
    )
    for model, rating in ACTUATOR_RATINGS.items()
}
_STATED: Final[dict[str, ActuatorFacts]] = {}


def register_actuator(facts: ActuatorFacts) -> None:
    """State a product's facts to this process, once. A tested product's armature is its
    rating's, so its facts leave it out."""
    rated = _RATED.get(facts.model)
    if rated is not None and rated.armature is not None and facts.armature is not None:
        raise LayoutError("actuator", f"the armature of {facts.model!r} is its rating's")
    if _STATED.setdefault(facts.model, facts) != facts:
        raise LayoutError("actuator", f"the facts of {facts.model!r} are already registered")


def actuator_facts(model: str) -> ActuatorFacts | None:
    """What this process knows of a product: what was registered, and a tested one's rating."""
    rated, stated = _RATED.get(model), _STATED.get(model)
    if stated is None or rated is None or rated.armature is None:
        return stated or rated
    return replace(stated, armature=rated.armature)


#: The product each motor directory of ``bam/params`` identifies. An STS3215 is sold in a 7.4 V
#: and a 12 V version: ``feetech_sts3215`` alone does not say which, so it has neither's
#: friction. An MD-300 leg module is three products, one for each output.
BAM_PRODUCTS: Final[Mapping[str, str]] = {
    "erob80_50": "erob80_50",
    "erob80_100": "erob80_100",
    "feetech_sts3215_7_4V": "feetech_sts3215_7_4v",
    "feetech_sts3215_12V": "feetech_sts3215_12v",
    "mangdang_md300_id_1": "mangdang_md300_id_1",
    "mangdang_md300_id_2": "mangdang_md300_id_2",
    "mangdang_md300_id_3": "mangdang_md300_id_3",
    "mx64": "dynamixel_mx64",
    "mx106": "dynamixel_mx106",
    "unitree_j288": "unitree_j288",
    "waveshare_st3025": "waveshare_st3025",
    "xl320": "dynamixel_xl320",
    "xl330": ActuatorModel.DYNAMIXEL_XL330_M288.value,
}


def _bam_facts(motor: str, product: str) -> ActuatorFacts:
    found = bam_identified().parameters(motor)
    return ActuatorFacts(
        product,
        bam_identified().reference(motor),
        ShaftFriction(found.friction, STICTION_VELOCITY),
        found.armature,
        found.torque_constant,
    )


for _motor, _product in BAM_PRODUCTS.items():
    register_actuator(_bam_facts(_motor, _product))
