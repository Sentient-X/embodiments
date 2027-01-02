"""A coordinate's unit is a value stated by id, dimension and scale, and any body may state one."""

from __future__ import annotations

import copy
import pickle
from dataclasses import replace
from fractions import Fraction

import pytest

from sx_embodiments import CoordinateUnit, Embodiment, embodiments
from sx_embodiments.embodiment import Component, EmbodimentSchemaError
from sx_embodiments.layout import (
    NAMED_UNITS,
    Bounds,
    JointAxis,
    JointLayout,
    unit_from_document,
    unit_to_document,
)

MILLIMETRE = CoordinateUnit("mm", {"length": 1}, Fraction(1, 1000))


def test_the_units_a_document_names_by_id_alone_keep_their_ids_and_are_one_value_each() -> None:
    assert sorted(NAMED_UNITS) == ["N*m", "m", "m/s", "rad", "rad/s", "unitless"]
    assert CoordinateUnit("rad") is CoordinateUnit.RADIAN
    assert CoordinateUnit("rad", {"angle": 1}) is CoordinateUnit.RADIAN
    assert CoordinateUnit.RADIAN.value == "rad" == CoordinateUnit.RADIAN
    assert dict(CoordinateUnit.NEWTON_METER.dimension) == {
        "angle": -1,
        "length": 2,
        "mass": 1,
        "time": -2,
    }
    assert CoordinateUnit.UNITLESS.dimension == {} and CoordinateUnit.METER.scale == 1
    for unit in NAMED_UNITS.values():
        assert unit_to_document(unit) == unit.value
        assert unit_from_document(unit.value) is unit
        assert pickle.loads(pickle.dumps(unit)) is unit
        assert copy.deepcopy(unit) is unit


def test_a_unit_nothing_here_names_is_stated_whole_and_is_a_value() -> None:
    again = CoordinateUnit("mm", {"length": 1}, Fraction(1, 1000))
    assert again == MILLIMETRE and hash(MILLIMETRE) == hash(again)
    assert CoordinateUnit("mm", {"length": 1}, Fraction(1, 100)) != MILLIMETRE
    assert MILLIMETRE != CoordinateUnit.METER
    assert not MILLIMETRE.measures_as(CoordinateUnit.METER)
    assert CoordinateUnit("metre", {"length": 1}).measures_as(CoordinateUnit.METER)
    assert CoordinateUnit("metre", {"length": 1}) != CoordinateUnit.METER
    stated = unit_to_document(MILLIMETRE)
    assert stated == {"id": "mm", "dimension": {"length": 1}, "scale": "1/1000"}
    assert unit_from_document(stated) == MILLIMETRE
    assert pickle.loads(pickle.dumps(MILLIMETRE)) == MILLIMETRE
    assert copy.deepcopy(MILLIMETRE) == MILLIMETRE
    with pytest.raises(AttributeError):
        MILLIMETRE.scale = Fraction(1)  # type: ignore[misc]  # a unit is a value


@pytest.mark.parametrize(
    "stated",
    [
        "mm",
        {"id": "mm", "dimension": {"length": 1}},
        {"id": "mm", "dimension": {"length": 1.0}, "scale": "1/1000"},
        {"id": "mm", "dimension": {"length": 0}, "scale": "1/1000"},
        {"id": "mm", "dimension": {"length": True}, "scale": "1/1000"},
        {"id": "mm", "dimension": {"length": 1}, "scale": "2/2000"},
        {"id": "mm", "dimension": {"length": 1}, "scale": 0.001},
        {"id": "mm", "dimension": {"length": 1}, "scale": "0"},
        {"id": "m m", "dimension": {"length": 1}, "scale": "1"},
        {"id": "m", "dimension": {"length": 1}, "scale": "1"},
        {"id": "rad", "dimension": {"length": 1}, "scale": "1"},
        7,
    ],
)
def test_a_unit_that_is_not_stated_exactly_is_refused(stated: object) -> None:
    with pytest.raises(ValueError):
        unit_from_document(stated)


def test_another_definition_under_a_named_id_is_refused() -> None:
    with pytest.raises(ValueError, match="another definition"):
        CoordinateUnit("m", {"length": 1}, Fraction(1, 1000))
    with pytest.raises(ValueError, match="named by id alone"):
        CoordinateUnit("furlong")


def test_a_body_measured_in_a_stated_unit_is_written_and_read_whole() -> None:
    body = embodiments["b601-dm"]
    components: list[Component] = []
    for component in body.components:
        part = component.attachment.part
        layout = getattr(part, "layout", None)
        if isinstance(layout, JointLayout) and any(
            axis.unit is CoordinateUnit.METER for axis in layout.axes
        ):
            axes = tuple(
                replace(axis, unit=MILLIMETRE) if axis.unit is CoordinateUnit.METER else axis
                for axis in layout.axes
            )
            part = replace(part, layout=replace(layout, axes=axes))  # type: ignore[call-arg]  # every part with a layout takes one
            component = replace(component, attachment=replace(component.attachment, part=part))
        components.append(component)
    restated = replace(body, components=tuple(components))
    units = {coordinate.unit for coordinate in restated.state.coordinates}
    assert MILLIMETRE in units and CoordinateUnit.METER not in units
    assert restated.id != body.id
    document = restated.to_dict()
    stated = [axis["unit"] for part in _layouts(document) for axis in part]
    assert {"id": "mm", "dimension": {"length": 1}, "scale": "1/1000"} in stated
    assert Embodiment.from_dict(document) == restated
    assert Embodiment.from_json(restated.to_json()).id == restated.id
    # Every body that exists is written exactly as before: its units by id alone.
    assert all(isinstance(axis["unit"], str) for part in _layouts(body.to_dict()) for axis in part)


def test_an_unstated_unit_in_a_body_document_is_refused_by_name() -> None:
    document = embodiments["b601-dm"].to_dict()
    next(iter(_layouts(document)))[0]["unit"] = "furlong"
    with pytest.raises(EmbodimentSchemaError, match="unit"):
        Embodiment.from_dict(document)


def test_a_layout_takes_a_stated_unit() -> None:
    layout = JointLayout((JointAxis("slide", MILLIMETRE, Bounds(0.0, 80.0)),))
    assert layout.axes[0].unit == MILLIMETRE
    assert replace(layout.axes[0], unit=CoordinateUnit.METER).unit is CoordinateUnit.METER


def _layouts(document: object) -> list[list[dict[str, object]]]:
    """Every joint layout in a body document, wherever its part sits."""

    found: list[list[dict[str, object]]] = []

    def walk(node: object) -> None:
        if isinstance(node, dict):
            for key, value in node.items():  # type: ignore[reportUnknownVariableType]  # a JSON document
                if key == "layout" and isinstance(value, list):
                    found.append(value)  # type: ignore[reportUnknownArgumentType]  # a JSON document
                else:
                    walk(value)
        elif isinstance(node, list):
            for item in node:  # type: ignore[reportUnknownVariableType]  # a JSON document
                walk(item)

    walk(document)
    return found
