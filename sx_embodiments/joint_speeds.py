"""How fast each joint of a body can turn, and whose number that is.

    speed = joint_speeds(body)["left_elbow_pitch_joint"]
    speed.in_force            # its value (rad/s, or m/s on a slide) and source; None: unknown
    speed.considered          # both sources, best first, and why each is or is not used

**The rule.** A joint's speed is the first of these that states one:

1. its motors' rated speed through the drive map (:func:`~sx_embodiments.layout.joint_rating`).
   Through a linkage whose ratio is not documented that assumes a 1:1 lever, and its reference
   says so (:data:`LINKAGE`);
2. the description's ``<limit velocity>``, unless it is a stand-in (:data:`STAND_INS`) or no
   drive moves the joint (:class:`~sx_embodiments.layout.Passive`: a handheld jaw goes as fast
   as the hand that closes it);
3. nothing: unknown, never a guess.

URDF requires a velocity on every limit, so an export writes one whether or not anybody knows
it. A stand-in is such a number. It is :attr:`~sx_embodiments.relationships.Standing.NOT_STATED`,
with the reason as its reference.

Stand-ins are a table here and not a mark in each description, because a body's id is the digest
of its description: a mark would give every body it touches a new id without changing the robot.
An entry names its value, so it is idle once the description states the real limit.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from typing import Final

from .embodiment import Embodiment
from .kinematics import Kinematics
from .layout import ActuationBinding, LinkageDrive, Passive, joint_rating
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
    StandInSpeed(
        ("ffw-bg2-torso", "ffw-bg2-head", "ffw-bg2-l-arm", "ffw-bg2-r-arm"),
        4.8,
        "the description writes 4.8 on every joint but the fingers, 4.8 m/s on its lift included",
    ),
    StandInSpeed(("piper-x-arm",), 5.0, "the description writes 5 on every joint of the arm"),
    StandInSpeed(("agx-gripper",), 3.0, "the description writes 3 on the jaw, which is 3 m/s"),
)
#: What a rating through a linkage leaves out.
LINKAGE: Final = (
    "the slowest of the linkage's motors at a 1:1 lever: its ratio is not documented, so this "
    "is not a measured joint limit"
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
                _described(parts[str(coordinate.instance)], coordinate.axis.actuation, velocity),
            )
        )
    return found


def _rated(actuation: ActuationBinding) -> Considered[float]:
    rating = joint_rating(actuation)
    if rating is None:
        return Considered(Source.ACTUATOR_MODEL, Standing.NOT_STATED, None)
    caveat = LINKAGE if isinstance(actuation, LinkageDrive) else None
    return Considered(Source.ACTUATOR_MODEL, Standing.IN_FORCE, rating.velocity, reference=caveat)


def _described(part: str, actuation: ActuationBinding, velocity: float | None) -> Considered[float]:
    if isinstance(actuation, Passive):
        return Considered(
            Source.DESCRIPTION,
            Standing.NOT_STATED,
            None,
            reference=f"no drive moves it: {actuation.reason}",
        )
    if velocity is None or velocity <= 0.0:
        return Considered(Source.DESCRIPTION, Standing.NOT_STATED, None)
    for stand_in in STAND_INS:
        if part in stand_in.parts and velocity == stand_in.velocity:
            return Considered(
                Source.DESCRIPTION, Standing.NOT_STATED, None, reference=stand_in.reason
            )
    return Considered(Source.DESCRIPTION, Standing.IN_FORCE, velocity)
