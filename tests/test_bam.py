"""BAM as upstream has it: its files read and written whole, its friction to the number, and the
motors it ships as product facts. ``tools/mint_bam_parity.py`` mints both files read here."""

import json
from pathlib import Path
from typing import cast

import pytest

from sx_embodiments.actuators import BAM_PRODUCTS, actuator_facts
from sx_embodiments.bam import DEFAULT_VARIANT, VARIANTS, BamParameters, bam_identified
from sx_embodiments.friction import (
    BamFriction,
    FrictionError,
    FrictionModel,
    FrictionState,
    UnknownFrictionError,
)

FIXTURE = (
    Path(__file__).resolve().parents[1]
    / "drivers/sx-embodiment-drivers/tests/fixtures/bam-parity.json"
)
SHIPPED = bam_identified()
FILES = sorted(SHIPPED.files)
STS3215 = "feetech_sts3215_12V/m6.json"


def test_the_fixture_is_of_the_shipped_files() -> None:
    fixture = json.loads(FIXTURE.read_text())
    assert (fixture["repository"], fixture["commit"]) == (SHIPPED.repository, SHIPPED.commit)
    assert sorted(fixture["cases"]) == FILES
    assert len(FILES) == len(BAM_PRODUCTS) * len(VARIANTS) == 78
    # What the grid has to hold: rest, each torque alone, and torques together and opposed.
    grid = {tuple(point) for point in fixture["grid"]}
    assert {(0, 0, 0), (1.5, 0, 0), (0, 1.5, 0), (0.3, 1.5, 0.05), (-1.5, 1.5, 0)} <= grid
    assert {(1.5, -0.6, 0), (0.3, -1.5, 0), (-1.5, 0.6, 0.05), (-0.3, 1.5, -1.5)} <= grid


@pytest.mark.parametrize("name", FILES)
def test_a_shipped_file_is_read_and_written_whole(name: str) -> None:
    document = SHIPPED.files[name]
    found = BamParameters.read(document)
    assert found.to_dict() == document
    assert BamParameters.read(found.to_dict()) == found
    assert found.friction.kind == "bam"
    assert (found.armature, found.torque_constant) == (document["armature"], document["kt"])
    # What is not friction is carried beside it: the motor's name, its rig, its winding.
    stated = {"model", "armature", "kt", *VARIANTS[found.variant]}
    assert found.others == {key: value for key, value in document.items() if key not in stated}
    assert not {key for key in found.others if "friction" in key or "stribeck" in key}


@pytest.mark.parametrize("name", FILES)
def test_the_friction_is_upstream_s(name: str) -> None:
    fixture = json.loads(FIXTURE.read_text())
    case = fixture["cases"][name]
    law = BamParameters.read(SHIPPED.files[name]).friction.law()
    for (motor, external, speed), want in zip(fixture["grid"], case["budget"], strict=True):
        state = FrictionState(speed, motor, external)
        assert law.budget(state) == pytest.approx(want, abs=1e-12)
        assert law.drag(state) == case["damping"] * speed


def test_keys_and_models_nobody_here_knows_are_kept() -> None:
    document = {**SHIPPED.files[STS3215], "winding": {"ohm": [1, None]}, "note": "bench 4"}
    found = BamParameters.read(document)
    assert (found.others["winding"], found.to_dict()) == ({"ohm": [1, None]}, document)
    # A later model of BAM's is a whole record, refused only when a torque is asked of it.
    later = BamParameters.read({**document, "model": "m7", "friction_thermal": 0.1})
    assert later.friction.kind == "bam.m7"
    assert later.friction.parameters["friction_thermal"] == 0.1
    assert later.to_dict() == {**document, "model": "m7", "friction_thermal": 0.1}
    with pytest.raises(UnknownFrictionError, match=r"bam\.m7"):
        later.friction.law()


def test_a_file_that_does_not_say_its_friction_is_refused() -> None:
    document = dict(SHIPPED.files[STS3215])
    for gone, message in (("model", "names its model"), ("friction_base", "friction_base")):
        with pytest.raises(FrictionError, match=message):
            BamParameters.read({key: value for key, value in document.items() if key != gone})
    for key in ("kt", "alpha"):
        with pytest.raises(FrictionError, match="number"):
            BamParameters.read({**document, key: "1.0"})


def test_a_friction_of_ours_is_written_as_the_model_that_has_its_terms() -> None:
    level = BamFriction(0.2, 0.1, load_motor=0.05, load_external=0.05)
    assert BamParameters("m3", level.model, 0.01).to_dict() == {
        "model": "m3",
        "friction_base": 0.2,
        "friction_viscous": 0.1,
        "load_friction_base": 0.05,
        "armature": 0.01,
    }
    tilted = BamFriction(0.2, 0.1, load_motor=0.05, load_external=0.06)
    for variant, law, message in (
        ("m1", level, "has no"),
        ("m3", tilted, "for drive and load"),
        ("m5", tilted, "Stribeck curve"),
    ):
        with pytest.raises(FrictionError, match=message):
            BamParameters(variant, law.model).to_dict()
    with pytest.raises(FrictionError, match="twice"):
        BamParameters("m1", BamFriction(0.2, 0.1).model, 0.01, None, {"armature": 1.0}).to_dict()
    with pytest.raises(FrictionError, match="not BAM m7"):
        BamParameters("m7", FrictionModel("lugre", {})).to_dict()


@pytest.mark.parametrize("motor", sorted(BAM_PRODUCTS))
def test_a_shipped_motor_is_a_product_s_facts(motor: str) -> None:
    facts = actuator_facts(BAM_PRODUCTS[motor])
    document = SHIPPED.files[f"{motor}/{DEFAULT_VARIANT}.json"]
    assert facts is not None and facts.friction is not None
    assert facts.reference == (
        f"https://github.com/Rhoban/bam/blob/{SHIPPED.commit}/bam/params/{motor}/m6.json"
    )
    assert (facts.armature, facts.torque_constant) == (document["armature"], document["kt"])
    law = BamFriction.of(facts.friction.model)
    assert law.coulomb == document["friction_base"]
    assert law.load_external == cast(float, document["load_friction_external"])


def test_an_sts3215_of_unstated_voltage_has_no_friction() -> None:
    """A body may name the product and not which of its two versions; neither is then claimed."""
    unstated = actuator_facts("feetech_sts3215")
    assert unstated is not None and unstated.friction is None
    versions = [actuator_facts(f"feetech_sts3215_{volts}") for volts in ("7_4v", "12v")]
    assert versions[0] is not None and versions[1] is not None
    assert versions[0].friction != versions[1].friction
