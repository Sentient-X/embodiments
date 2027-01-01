"""Every body the registry can describe draws: any robot operated shows in a viewer.

No hand list: the bodies come from both registries, the budget and viewing from each body's
own declaration. A held-back definition with no description at all is not a body (nothing
exists to draw), and that list is pinned so a new one is a decision, not a skip.
"""

import json
import xml.etree.ElementTree as ET

import pytest

from sx_embodiments import development_embodiments, embodiments, viewing_of
from sx_embodiments.known import DEVELOPMENT_EMBODIMENTS

pytest.importorskip("numpy")
pytest.importorskip("scipy")

BODIES = {
    **dict.fromkeys(embodiments, embodiments),
    **dict.fromkeys(development_embodiments, development_embodiments),
}


def test_only_definitions_without_a_description_are_not_bodies() -> None:
    """A held-back definition with no description (a rig whose parts are unmeasured) is
    listed, not built, so it is the one kind of body a viewer cannot draw."""
    assert set(DEVELOPMENT_EMBODIMENTS) - set(development_embodiments) == {"insta360-umi"}


@pytest.mark.parametrize("name", list(BODIES))
def test_every_body_draws_every_link_with_geometry_within_its_budget(name: str) -> None:
    from sx_embodiments.render_pack import build

    body = BODIES[name][name]
    viewing = viewing_of(name)
    pack = build(body, name=name, viewing=viewing)
    document = json.loads(pack.document)
    assert 0 < document["triangles"] <= viewing.triangle_budget

    # Links with a visual are drawn; with no visual anywhere, links with a collision are.
    root = ET.fromstring(pack.urdf)
    tag = "visual" if root.find("link/visual") is not None else "collision"
    shaped = {link.get("name", "") for link in root.findall("link") if link.find(tag) is not None}
    drawn = {link["name"] for link in document["links"] if link["triangles"] > 0}
    assert shaped and shaped <= drawn, sorted(shaped - drawn)


@pytest.mark.parametrize("name", list(BODIES))
def test_every_body_states_its_facts_with_a_unit_for_every_ready_joint(name: str) -> None:
    from sx_embodiments.render_pack import body_facts

    facts = body_facts(BODIES[name][name])
    anatomy, roles, units = facts["anatomy"], facts["roles"], facts["units"]
    assert isinstance(anatomy, dict) and isinstance(roles, dict) and isinstance(units, dict)
    ready = anatomy["ready"]
    assert isinstance(ready, dict) and units.keys() == ready.keys()
    assert set(units.values()) <= {"rad", "m"}
    assert anatomy["embodiment"] == roles["embodiment"] == str(BODIES[name][name].id)


@pytest.mark.parametrize("name", ["so101", "yubi"])
def test_only_the_viewers_pack_carries_body_facts(name: str) -> None:
    """``sx-teach`` identifies a recorded take by the committed pack's bytes, which
    :func:`build` renders, so a fact for a page never enters them."""
    from sx_embodiments.render_pack import body_facts, build, for_viewer

    body = BODIES[name][name]
    built = build(body, name=name, viewing=viewing_of(name))
    served = for_viewer(body)
    plain, shown = json.loads(built.document), json.loads(served.document)
    assert "body" not in plain
    assert shown.pop("body") == json.loads(json.dumps(body_facts(body)))
    assert shown == plain
    assert {**served.files, "pack.json": b""} == {**built.files, "pack.json": b""}


def test_the_viewers_pack_carries_each_jaws_design_aperture() -> None:
    from sx_embodiments.render_pack import body_facts, for_viewer
    from sx_embodiments.yubi import jaw_gap_m

    apertures = json.loads(for_viewer(BODIES["yubi"]["yubi"]).document)["body"]["apertures"]
    assert set(apertures) == {"left_jaw", "right_jaw"}
    for knots in apertures.values():
        assert [gap for _, gap in knots] == [jaw_gap_m(angle) for angle, _ in knots]
        assert (knots[0], knots[-1]) == ([0.0, 0.0], [0.785398, 0.100083349])
    # A gripper whose opening is linear in its drive has no curve to state.
    assert body_facts(BODIES["so101"]["so101"])["apertures"] == {}


def test_a_body_whose_facts_cannot_be_derived_still_draws(monkeypatch: pytest.MonkeyPatch) -> None:
    from sx_embodiments import render_pack
    from sx_embodiments.urr import RoleError

    def refuse(_body: object) -> None:
        raise RoleError("two frames claim one role")

    monkeypatch.setattr(render_pack, "roles", refuse)
    served = render_pack.for_viewer(BODIES["so101"]["so101"])
    assert "body" not in json.loads(served.document)
