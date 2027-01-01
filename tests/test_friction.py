"""In-place friction: sweeps of a known joint recover its friction and gravity, a contact is
rejected rather than fitted, and the model is the Rust one."""

import json
from dataclasses import replace
from pathlib import Path

import pytest
from sx_contracts.identity import canonical_json, content_digest

np = pytest.importorskip("numpy")
pytest.importorskip("scipy")

from sx_embodiments.bam import BamParameters, bam_identified  # noqa: E402
from sx_embodiments.calibrate.friction import (  # noqa: E402
    Segment,
    SegmentLimits,
    budget,
    fit_joint,
)
from sx_embodiments.calibration import (  # noqa: E402
    CalibrationError,
    DynamicsCalibration,
    JointFriction,
    UnitSerial,
    calibration_from_dict,
    calibration_id,
    calibration_to_dict,
)
from sx_embodiments.friction import (  # noqa: E402
    BamFriction,
    FrictionError,
    FrictionModel,
    FrictionState,
    UnknownFrictionError,
    register_friction,
)
from sx_embodiments.inspection import dynamics_readings  # noqa: E402

PARITY = (
    Path(__file__).resolve().parents[1]
    / "drivers/sx-embodiment-drivers/tests/fixtures/friction-parity.json"
)
TRUTH = BamFriction(
    coulomb=1.4,
    viscous=0.6,
    stribeck=1.2,
    stribeck_velocity=0.03,
    stribeck_exponent=1.5,
    load_motor=0.04,
    load_external=0.04,
)
GRAVITY = (3.0, -1.0, 0.1)


def _sweeps(rng: object, contact: bool = False) -> list[Segment]:
    generator = np.random.default_rng(0)
    segments: list[Segment] = []
    for pass_index in range(3):
        for speed in (0.05, 0.1, 0.2, 0.4):
            for direction in (1.0, -1.0):
                q = np.linspace(-0.6, 0.6, 120)[:: int(direction)]
                v = np.full_like(q, direction * speed)
                g = GRAVITY[0] * np.sin(q) + GRAVITY[1] * np.cos(q) + GRAVITY[2]
                # The drive delivers g + f with f depending on that same drive torque: iterate.
                tau = g.copy()
                for _ in range(20):
                    tau = g + direction * budget(TRUTH, v, tau, -g) + TRUTH.viscous * v
                tau = tau + generator.normal(0.0, 0.02, tau.shape)
                if contact and pass_index == 1 and speed == 0.1 and direction > 0:
                    tau[60:] += 4.0
                segments.append(
                    Segment(f"{pass_index}:{speed}:{direction}", pass_index, q, v, tau, q)
                )
        for direction in (1.0, -1.0):
            q0 = np.array([0.2])
            g0 = GRAVITY[0] * np.sin(q0) + GRAVITY[1] * np.cos(q0) + GRAVITY[2]
            onset = g0.copy()
            for _ in range(20):
                onset = g0 + direction * budget(TRUTH, np.zeros(1), onset, -g0)
            segments.append(
                Segment(
                    f"{pass_index}:break:{direction}",
                    pass_index,
                    q0,
                    np.zeros(1),
                    onset,
                    q0,
                    int(direction),
                )
            )
    return segments


def test_sweeps_recover_friction_and_gravity_and_pick_a_stribeck_model() -> None:
    found = fit_joint("elbow", _sweeps(None), SegmentLimits(peak_torque=27.0))
    assert found.model in ("m2", "m4")
    assert found.held_out[found.model] < 0.1
    assert found.held_out["m1"] > found.held_out[found.model]
    # Over a short sub-range B cos q and the offset C trade; gravity itself is what is pinned.
    q = np.linspace(-0.6, 0.6, 25)
    a, b, c = found.gravity
    want_g = GRAVITY[0] * np.sin(q) + GRAVITY[1] * np.cos(q) + GRAVITY[2]
    assert np.max(np.abs(a * np.sin(q) + b * np.cos(q) + c - want_g)) < 0.15
    v = np.array([0.0, 0.1, 0.4])
    want = budget(TRUTH, v, np.zeros(3), np.zeros(3))
    got = budget(found.law, v, np.zeros(3), np.zeros(3))
    assert np.max(np.abs(got - want)) < 0.2
    assert not found.rejected


def test_a_contact_is_rejected_not_fitted() -> None:
    found = fit_joint("elbow", _sweeps(None, contact=True), SegmentLimits(peak_torque=27.0))
    assert [r.label for r in found.rejected] == ["1:0.1:1.0"]
    assert "contact" in found.rejected[0].reason


MEASUREMENT = {
    "method": "dynamics_identification",
    "measured_at": None,
    "residual": None,
    "evidence": [],
}


def _document(joint: dict[str, object], stiction: float = 0.05) -> dict[str, object]:
    return {
        "schema": "sx.calibration/v1",
        "kind": "dynamics",
        "description_sha256": "ab" * 32,
        "stiction_velocity": stiction,
        "links": [],
        "joints": [joint],
        "units": [],
        "measurement": MEASUREMENT,
    }


def _joint(document: dict[str, object]) -> JointFriction:
    calibration = calibration_from_dict(document)
    assert isinstance(calibration, DynamicsCalibration)
    return calibration.joints[0]


#: Fits as the writer before friction named its kind printed them, byte for byte, and the id it
#: gave: an M1 joint with a deadband beside one with every term the flat entry holds.
FLAT_FIT = (
    '{"schema": "sx.calibration/v1", "kind": "dynamics", "description_sha256": '
    '"0000000000000000000000000000000000000000000000000000000000000000", '
    '"stiction_velocity": 0.05, "links": [{"link": "forearm", "mass": 0.8, "first_moment": '
    '[0.0, 0.01, 0.0], "inertia": [0.002, 0.0, 0.0, 0.002, 0.0, 0.001]}], "joints": '
    '[{"joint": "elbow", "coulomb": 0.4, "viscous": 0.1, "armature": 0.01, "stribeck": 0.0, '
    '"stribeck_velocity": 0.0, "stribeck_exponent": 0.0, "load_motor": 0.0, '
    '"load_external": 0.0, "load_motor_stribeck": 0.0, "load_external_stribeck": 0.0, '
    '"velocity_deadband": 0.3}, {"joint": "wrist", "coulomb": 0.2, "viscous": 0.05, '
    '"armature": 0.005, "stribeck": 0.1, "stribeck_velocity": 0.2, "stribeck_exponent": 1.5, '
    '"load_motor": 0.01, "load_external": 0.02, "load_motor_stribeck": 0.03, '
    '"load_external_stribeck": 0.04}], "units": ["A30F:1"], "measurement": {"method": '
    '"dynamics_identification", "measured_at": null, "residual": null, "evidence": []}}'
)
FLAT_FIT_ID = "079830fbaf55ae9839ea5409b2e02343c37be3e6aabc00862dd4cb9794faac1b"
ELBOW = BamFriction(0.4, 0.1)
WRIST = BamFriction(0.2, 0.05, 0.1, 0.2, 1.5, 0.01, 0.02, 0.03, 0.04)


def _fit(wrist: JointFriction) -> DynamicsCalibration:
    stored = calibration_from_dict(json.loads(FLAT_FIT))
    assert isinstance(stored, DynamicsCalibration)
    return replace(stored, joints=(JointFriction("elbow", ELBOW.model, 0.01, 0.3), wrist))


def test_a_fit_a_flat_entry_can_say_is_written_as_it_always_was() -> None:
    minted = _fit(JointFriction("wrist", WRIST.model, 0.005))
    assert json.dumps(calibration_to_dict(minted)) == FLAT_FIT
    assert calibration_id(minted) == FLAT_FIT_ID
    # Zeros written out by kind are the same numbers, so the same fit.
    zeros = FrictionModel("bam", {**WRIST.model.parameters, "load_motor_quadratic": 0.0})
    assert calibration_id(_fit(JointFriction("wrist", zeros, 0.005))) == FLAT_FIT_ID


@pytest.mark.parametrize("path", sorted(PARITY.parent.glob("reference_gravity/*.dynamics.json")))
def test_a_stored_fit_keeps_its_bytes_and_id(path: Path) -> None:
    stored = json.loads(path.read_text())
    fit = calibration_from_dict(stored)
    # The canonical bytes: a file may list its keys in another order.
    assert canonical_json(calibration_to_dict(fit)) == canonical_json(stored)
    assert calibration_id(fit) == content_digest(stored)


@pytest.mark.parametrize(
    "wrist",
    [
        JointFriction("wrist", replace(WRIST, load_motor_quadratic=0.01).model, 0.005),
        JointFriction("wrist", replace(WRIST, stribeck_exponent=0.5).model, 0.005),
        JointFriction("wrist", FrictionModel("acme.lugre/v3", {"sigma": 1.0}), 0.005),
        JointFriction("wrist", WRIST.model, 0.005, actuator=UnitSerial("DM-1")),
    ],
)
def test_a_fit_that_needs_more_names_every_joint_s_friction_by_kind(wrist: JointFriction) -> None:
    fit = _fit(wrist)
    written = calibration_to_dict(fit)
    joints = written["joints"]
    assert isinstance(joints, list)
    assert all(isinstance(entry, dict) and "friction" in entry for entry in joints)
    assert calibration_from_dict(written) == fit
    # One document is written in one form.
    mixed = {**written, "joints": [json.loads(FLAT_FIT)["joints"][0], joints[1]]}
    with pytest.raises(CalibrationError, match="not the others'"):
        calibration_from_dict(mixed)


def test_a_flat_joint_entry_converts_to_the_same_torque() -> None:
    """The torques are the ones the flat struct gave (the fixture predates the kind), so a
    stored file answers as it always did, and is written back in the one form it has."""
    fixture = json.loads(PARITY.read_text())
    assert len(fixture["cases"]) == 9
    for case in fixture["cases"]:
        stored = _document({"joint": "j", **case["friction"]})
        flat = _joint(stored)
        assert flat.model.kind == "bam"
        written = json.loads(json.dumps(calibration_to_dict(calibration_from_dict(stored))))
        needs_kind = any(
            case["friction"].get(f"load_{of}_quadratic") for of in ("motor", "external")
        )
        assert ("friction" in written["joints"][0]) is needs_kind
        assert _joint(written) == flat
        samples = zip(
            case["speed"], case["acceleration"], case["motor"], case["external"], strict=True
        )
        for (v, a, motor, external), want in zip(samples, case["torque"], strict=True):
            got = flat.torque(FrictionState(v, motor, external), a, fixture["stiction_velocity"])
            assert abs(got - want) < 1e-12


@pytest.mark.parametrize("name", sorted(bam_identified().files))
def test_the_budget_a_fit_evaluates_is_bam_s(name: str) -> None:
    """Over arrays; ``tests/test_bam.py`` holds the law itself to the same numbers."""
    fixture = json.loads(PARITY.with_name("bam-parity.json").read_text())
    law = BamFriction.of(BamParameters.read(bam_identified().files[name]).friction)
    assert BamFriction.of(law.model) == law
    motor, external, speed = np.array(fixture["grid"], dtype=float).T
    got = budget(law, speed, motor, external)
    assert got == pytest.approx(np.array(fixture["cases"][name]["budget"]), abs=1e-12)


def test_the_directional_models_fit_when_asked_for() -> None:
    found = fit_joint(
        "elbow", _sweeps(None), SegmentLimits(peak_torque=27.0), 0.01, models=("m5", "m6")
    )
    assert found.model in ("m5", "m6")
    assert set(found.held_out) == {"m5", "m6"}
    assert found.friction.armature == 0.01
    assert BamFriction.of(found.friction.model) == found.law


def test_an_unknown_kind_is_carried_whole_and_refuses_a_torque() -> None:
    parameters = {"sigma": [1, 2.0, {"deep": None}], "z": "text", "a": 1e-7, "count": 3}
    document = _document(
        {
            "joint": "j",
            "armature": 0.01,
            "friction": {"kind": "acme.lugre/v3", "parameters": parameters},
            "velocity_deadband": 0.02,
        }
    )
    calibration = calibration_from_dict(document)
    assert isinstance(calibration, DynamicsCalibration)
    written = calibration_to_dict(calibration)
    assert json.dumps(written, sort_keys=True) == json.dumps(document, sort_keys=True)
    assert calibration_id(calibration_from_dict(written)) == calibration_id(calibration)
    joint = calibration.joints[0]
    assert not joint.model.known
    with pytest.raises(UnknownFrictionError, match=r"acme\.lugre/v3") as refused:
        joint.torque(FrictionState(0.1), 0.0, 0.05)
    assert refused.value.kind == "acme.lugre/v3"
    # Inspection still shows its numbers, under its own name.
    shown = {reading.quantity: reading.values for reading in dynamics_readings(calibration)}
    assert shown["acme.lugre/v3.count"] == (3.0,)
    assert "coulomb" not in shown


def test_a_kind_registered_elsewhere_is_evaluated() -> None:
    class Warm:
        """Friction that falls as the winding warms: it reads what BAM has no term for."""

        def __init__(self, parameters: object) -> None:
            assert isinstance(parameters, dict)
            if set(parameters) != {"cold", "per_degree"}:
                raise FrictionError("warm friction takes cold and per_degree")
            self.cold, self.slope = parameters["cold"], parameters["per_degree"]

        def budget(self, state: FrictionState) -> float:
            return self.cold - self.slope * state.reading("winding_celsius")

        def drag(self, state: FrictionState) -> float:
            return 0.0 * state.velocity

    entry = {
        "joint": "j",
        "armature": 0.0,
        "friction": {"kind": "test.warm", "parameters": {"cold": 2.0, "per_degree": 0.01}},
    }
    before = _joint(_document(entry))
    register_friction("test.warm", Warm)
    assert before.model.known
    state = FrictionState(5.0, observed={"winding_celsius": 50.0})
    assert before.torque(state, 0.0, 0.05) == pytest.approx(1.5)
    with pytest.raises(FrictionError, match="winding_celsius"):
        before.torque(FrictionState(5.0), 0.0, 0.05)
    # Its own schema now holds, and the name has one owner.
    entry["friction"] = {"kind": "test.warm", "parameters": {"cold": 2.0}}
    with pytest.raises(CalibrationError, match="per_degree"):
        calibration_from_dict(_document(entry))
    with pytest.raises(FrictionError, match="already registered"):
        register_friction("test.warm", BamFriction.read)


def test_a_known_kind_refuses_parameters_it_does_not_take() -> None:
    for parameters in (
        {"coulomb": 0.1},
        {"coulomb": 0.1, "viscous": 0.0, "temperature": 1.0},
        {"coulomb": -0.1, "viscous": 0.0},
        {"coulomb": True, "viscous": 0.0},
        {"coulomb": 0.1, "viscous": 0.0, "stribeck": 0.2},
        {"coulomb": 0.1, "viscous": 0.0, "load_motor_quadratic": 0.01},
    ):
        entry = {
            "joint": "j",
            "armature": 0.0,
            "friction": {"kind": "bam", "parameters": parameters},
        }
        with pytest.raises(CalibrationError):
            calibration_from_dict(_document(entry))
    # The two forms do not mix.
    mixed = {
        "joint": "j", "armature": 0.0, "coulomb": 0.1,
        "friction": {"kind": "bam", "parameters": {"coulomb": 0.1, "viscous": 0.0}},
    }  # fmt: skip
    with pytest.raises(CalibrationError):
        calibration_from_dict(_document(mixed))
