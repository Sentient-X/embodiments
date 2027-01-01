"""How fast each joint of a body can turn, and whose number that is.

    speed = joint_speeds(body)["left_elbow_pitch_joint"]
    speed.in_force            # its value (rad/s, or m/s on a slide) and source; None: unknown
    speed.considered          # both sources, best first, and why each is or is not used

**The rule.** A joint's speed is the first of these that states one:

1. its motors' rated speed through the drive map (:func:`~sx_embodiments.layout.joint_rating`);
2. the description's ``<limit velocity>``, unless it is a stand-in (:data:`STAND_INS`);
3. nothing: unknown, never a guess.

URDF requires a velocity on every limit, so an export writes one whether or not anybody knows
it. A stand-in is such a number. It is :attr:`~sx_embodiments.relationships.Standing.NOT_STATED`,
with the reason as its reference.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from typing import Final

from .embodiment import Embodiment
from .kinematics import Kinematics
from .layout import ActuationBinding, joint_rating
from .relationships import Considered, Resolution, Source, Standing


@dataclass(frozen=True, slots=True)
class StandInSpeed:
    """A number the descriptions of some parts write where they know no speed. It is named by
    its value: a description that states another number for the part is believed."""

    parts: tuple[str, ...]
    velocity: float
    reason: str


#: Each entry is a defect of a description; one that states the real limit makes it idle.
STAND_INS: Final = (
    StandInSpeed(
        ("sentient-humanoid-torso", "sentient-humanoid-left-arm", "sentient-humanoid-right-arm"),
        1.0,
        "the CAD export writes 1.0 on every joint",
    ),
    StandInSpeed(("stararm102-arm",), 1.0, "the description writes 1.0 on every joint of the arm"),
    StandInSpeed(
        ("yor-telescoping-lift", "yor-left-piper-arm", "yor-right-piper-arm"),
        10.0,
        "the description writes 10.0 on every joint, 10 m/s on its slides included",
    ),
)


def joint_speeds(embodiment: Embodiment) -> Mapping[str, Resolution[float]]:
    """The speed of every joint of the body's state, by the joint's name in its description."""
    described = Kinematics.of(embodiment.urdf_bytes).joints
    parts = {item.instance: str(item.part_id) for item in embodiment.components}
    found: dict[str, Resolution[float]] = {}
    for coordinate, name in zip(embodiment.state.coordinates, embodiment.joint_names, strict=True):
        limit = described[name].limit
        velocity = None if limit is None else limit.velocity
        found[name] = Resolution[float].of(
            (
                _rated(coordinate.axis.actuation),
                _described(parts[str(coordinate.instance)], velocity),
            )
        )
    return found


def _rated(actuation: ActuationBinding) -> Considered[float]:
    rating = joint_rating(actuation)
    if rating is None:
        return Considered(Source.ACTUATOR_MODEL, Standing.NOT_STATED, None)
    return Considered(Source.ACTUATOR_MODEL, Standing.IN_FORCE, rating.velocity)


def _described(part: str, velocity: float | None) -> Considered[float]:
    if velocity is None or velocity <= 0.0:
        return Considered(Source.DESCRIPTION, Standing.NOT_STATED, None)
    for stand_in in STAND_INS:
        if part in stand_in.parts and velocity == stand_in.velocity:
            return Considered(
                Source.DESCRIPTION, Standing.NOT_STATED, None, reference=stand_in.reason
            )
    return Considered(Source.DESCRIPTION, Standing.IN_FORCE, velocity)
