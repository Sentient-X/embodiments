"""A body on a base that drives: who may have a path, and its tree in the scene."""

import math

import pytest

from sx_embodiments import (
    PlacedEmbodiment,
    Waypoint,
    compose_embodiments,
    development_embodiments,
    embodiments,
)
from sx_embodiments.driving import DRIVE, SCENE, driving_description
from sx_embodiments.errors import CompositionError
from sx_embodiments.kinematics import Kinematics

EVERY = {**embodiments, **development_embodiments}
DRIVING = sorted(name for name, body in EVERY.items() if body.has_mobile_base)
PATH = (Waypoint(0.0, 0.0, 0.0, 0.0), Waypoint(1.0, 0.2, 0.0, 0.1))


@pytest.mark.parametrize("name", DRIVING)
def test_the_base_moves_the_whole_body_over_the_floor(name: str) -> None:
    body = EVERY[name]
    own = Kinematics.of(body.urdf_bytes)
    placed = Kinematics.of(driving_description(body, within_m=1.5))
    assert placed.root == SCENE
    zero = dict.fromkeys(placed.independent, 0.0)
    still = placed.poses(SCENE, zero)
    for link, pose in own.poses(own.root, {name: 0.0 for name in own.independent}).items():
        assert still[link] == pytest.approx(pose), link  # not driven, it stands as it did
    x, y, heading = DRIVE
    at = placed.pose(SCENE, own.root, {x: 0.5, y: -0.25, heading: math.pi / 2})
    assert at == pytest.approx([0, -1, 0, 0.5, 1, 0, 0, -0.25, 0, 0, 1, 0, 0, 0, 0, 1])
    limit = placed.joints[x].limit
    assert limit is not None and (limit.lower, limit.upper) == (-1.5, 1.5)


def test_only_a_base_that_drives_has_a_path() -> None:
    assert DRIVING  # the registry holds some
    assert PlacedEmbodiment(EVERY[DRIVING[0]], drives=PATH).drives == PATH
    still = embodiments["so101"]
    with pytest.raises(CompositionError, match="only a body on a base that drives"):
        PlacedEmbodiment(still, drives=PATH)
    with pytest.raises(CompositionError, match="no base that drives"):
        driving_description(still, within_m=1.0)


def test_a_path_is_finite_and_in_order_of_time() -> None:
    body = EVERY[DRIVING[0]]
    with pytest.raises(CompositionError, match="in order of time"):
        PlacedEmbodiment(body, drives=PATH[::-1])
    with pytest.raises(CompositionError, match="finite"):
        Waypoint(0.0, math.nan, 0.0, 0.0)
    with pytest.raises(CompositionError, match="above zero"):
        driving_description(body, within_m=0.0)


def test_a_composed_body_holds_no_member_on_a_path() -> None:
    moving = PlacedEmbodiment(EVERY[DRIVING[0]], drives=PATH)
    with pytest.raises(CompositionError, match="placed apart"):
        compose_embodiments("cell", {"robot": moving}, label="Cell")
