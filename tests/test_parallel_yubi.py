"""Parallel YUBI: a measured per-unit law, never the standard four-bar law.

No Parallel YUBI hardware was measured for these tests; the points are synthetic and
qualify nothing about a real unit.
"""

from dataclasses import replace

import pytest

from sx_embodiments import development_embodiments
from sx_embodiments.identity import EmbodimentName
from sx_embodiments.recorded import historical_document, historical_identities, read_recorded
from sx_embodiments.yubi import (
    ParallelYubiCalibration,
    ParallelYubiFitRefusalReason,
    ParallelYubiFitRefused,
    ParallelYubiJaw,
    StandardYubiJaw,
    YubiEncoderError,
    YubiJawUnavailable,
    YubiJawUnavailableReason,
    YubiVariant,
    fit_parallel_yubi_calibration,
    jaw_gap_m,
    managed_yubi_recording_variant,
    yubi_jaw_law,
)

# A unit whose count falls as the jaws open: 4000 counts closed, 0.02 mm per count.
_CLOSED = 4000.0
_SCALE = 0.02
_POINTS = [(_CLOSED - mm / _SCALE, mm) for mm in (0.0, 10.0, 25.0, 40.0, 55.0, 70.0)]


def _fit(points: list[tuple[float, float]] = _POINTS) -> ParallelYubiCalibration:
    fitted = fit_parallel_yubi_calibration("PY-007", points)
    assert isinstance(fitted, ParallelYubiCalibration)
    return fitted


def test_fit_recovers_travel_zero_and_sign_from_measured_points() -> None:
    noisy = [(count, mm + (0.1 if index % 2 else 0.0)) for index, (count, mm) in enumerate(_POINTS)]
    calibration = _fit(noisy)

    assert calibration.sign == -1
    assert calibration.mm_per_count == pytest.approx(_SCALE, rel=1e-2)
    assert calibration.zero_count == pytest.approx(_CLOSED, abs=10.0)
    assert calibration.travel_mm == pytest.approx(70.1)
    assert 0.0 < calibration.residual_mm <= calibration.residual_bound_mm


@pytest.mark.parametrize(
    ("points", "reason"),
    [
        (_POINTS[:3], ParallelYubiFitRefusalReason.TOO_FEW_SAMPLES),
        ([*_POINTS[:-1], (float("nan"), 70.0)], ParallelYubiFitRefusalReason.NOT_FINITE),
        ([*_POINTS[:-1], (500.0, -1.0)], ParallelYubiFitRefusalReason.NEGATIVE_APERTURE),
        ([*_POINTS[1:], (3000.0, 20.0)], ParallelYubiFitRefusalReason.NO_CLOSED_STOP),
        ([(4000.0 - i, i * 0.5) for i in range(6)], ParallelYubiFitRefusalReason.NO_TRAVEL),
        (
            [*_POINTS[:-1], (_CLOSED - 70.0 / _SCALE, 75.0)],
            ParallelYubiFitRefusalReason.RESIDUAL_EXCEEDED,
        ),
    ],
)
def test_a_bad_fit_is_refused(
    points: list[tuple[float, float]], reason: ParallelYubiFitRefusalReason
) -> None:
    refused = fit_parallel_yubi_calibration("PY-007", points)

    assert isinstance(refused, ParallelYubiFitRefused)
    assert refused.reason is reason


def test_parallel_law_is_linear_bounded_and_not_the_four_bar_law() -> None:
    law = yubi_jaw_law("parallel", _fit())
    assert isinstance(law, ParallelYubiJaw)

    assert law.aperture_m(_CLOSED) == pytest.approx(0.0)
    assert law.aperture_m(_CLOSED - 35.0 / _SCALE) == pytest.approx(0.035)
    assert law.aperture_m(_CLOSED - 35.0 / _SCALE) != pytest.approx(jaw_gap_m(0.035))
    low, high = law.envelope()
    assert low < _CLOSED - 70.0 / _SCALE < _CLOSED < high
    with pytest.raises(YubiEncoderError, match="outside the measured travel"):
        law.aperture_m(_CLOSED - 90.0 / _SCALE)


def test_parallel_encoder_reads_only_its_calibrated_unit() -> None:
    encoder = yubi_jaw_law("parallel", _fit())
    assert isinstance(encoder, ParallelYubiJaw)
    reader = encoder.encoder()

    assert reader.parse("PY-007,3000") == pytest.approx(3000.0)
    assert reader.parse("Magnet not detected") is None
    with pytest.raises(YubiEncoderError, match="name their unit"):
        reader.parse("3000")
    with pytest.raises(YubiEncoderError, match="changed"):
        reader.parse("PY-008,3000")
    with pytest.raises(YubiEncoderError, match="outside the measured travel"):
        reader.parse("PY-007,9000")


def test_law_selection_refuses_unknown_uncalibrated_and_crossed_variants() -> None:
    calibration = _fit()

    assert isinstance(yubi_jaw_law("standard"), StandardYubiJaw)
    unknown = yubi_jaw_law("yubi-mini")
    uncalibrated = yubi_jaw_law("parallel")
    crossed = yubi_jaw_law("standard", calibration)

    assert isinstance(unknown, YubiJawUnavailable)
    assert unknown.reason is YubiJawUnavailableReason.UNSUPPORTED_VARIANT
    assert isinstance(uncalibrated, YubiJawUnavailable)
    assert uncalibrated.reason is YubiJawUnavailableReason.UNCALIBRATED
    assert isinstance(crossed, YubiJawUnavailable)
    assert crossed.reason is YubiJawUnavailableReason.CALIBRATION_NOT_APPLICABLE


def test_managed_recording_robot_identity_leaves_published_geometry_alone() -> None:
    name = EmbodimentName("yubi")
    current = development_embodiments[name]
    documents = [current.to_dict()]
    documents.extend(
        historical_document(name, identity) for identity in historical_identities(name)
    )
    assert len(documents) > 1
    for document in documents:
        recorded = read_recorded(document)
        assert managed_yubi_recording_variant(recorded) is YubiVariant.PARALLEL
        assert recorded.recorded_id == document["id"]
        assert recorded.embodiment.lineage.variant == ""
    assert YubiVariant.PARALLEL.robot_id == "yubi_parallel"
    assert YubiVariant.STANDARD.robot_id != YubiVariant.PARALLEL.robot_id


def test_an_explicit_or_unpublished_variant_is_not_legacy_managed_data() -> None:
    current = development_embodiments["yubi"]
    for variant in ("standard", "parallel", ""):
        body = replace(
            current, lineage=replace(current.lineage, variant=variant, revision="unpublished")
        )
        assert managed_yubi_recording_variant(read_recorded(body.to_dict())) is None


def test_the_parallel_jaw_body_leaves_the_published_yubi_untouched() -> None:
    # Episode seals and per-unit mount calibrations (their urdf_sha256) are keyed to these.
    yubi = development_embodiments[EmbodimentName("yubi")]
    assert yubi.id == "26d1bc6e6da12fb995a675b3e032f76dcc66e65d5d6d9cca1a72e3a6adc226c0"
    from sx_embodiments.known.yubi import YUBI_HANDS_URDF

    assert YUBI_HANDS_URDF.sha256 == (
        "dc12644756e03db1efc70cfcbd14a2adca53b5645ce79344d67c5b11250a62bb"
    )
    parallel = development_embodiments[EmbodimentName("yubi-parallel")]
    assert parallel.id != yubi.id
    assert parallel.lineage == replace(
        yubi.lineage, variant="parallel", revision="description8-sx1"
    )
    from sx_embodiments.known import collection_definitions

    listed = {definition.name for definition in collection_definitions()}
    assert "yubi" in listed
    assert "yubi-parallel" not in listed, "the Factory lists yubi until the switch-over"


def test_the_parallel_jaw_body_keeps_every_frame_of_yubi() -> None:
    import xml.etree.ElementTree as ET

    from sx_embodiments.known.yubi import YUBI_HANDS_URDF
    from sx_embodiments.known.yubi_parallel import YUBI_PARALLEL_HANDS_URDF

    def joints(path: object) -> dict[str, str]:
        robot = ET.parse(str(path)).getroot()
        return {
            joint.get("name", ""): ET.tostring(joint, encoding="unicode")
            for joint in robot.findall("joint")
        }

    four_bar = joints(YUBI_HANDS_URDF.path())
    parallel = joints(YUBI_PARALLEL_HANDS_URDF.path())
    added = set(parallel) - set(four_bar)
    assert added == {
        f"{side}_{finger}_aruco_frame" for side in ("left", "right") for finger in ("left", "right")
    }
    # Every joint of yubi (origin, axis, limit, mimic, parent and child) is the same element.
    assert {name: parallel[name] for name in four_bar} == four_bar


def test_a_parallel_jaw_recording_resolves_to_parallel_hardware() -> None:
    body = development_embodiments[EmbodimentName("yubi-parallel")]
    assert managed_yubi_recording_variant(read_recorded(body.to_dict())) is YubiVariant.PARALLEL
    unpublished = replace(body, lineage=replace(body.lineage, revision="unpublished"))
    assert managed_yubi_recording_variant(read_recorded(unpublished.to_dict())) is None
    standard = replace(body, lineage=replace(body.lineage, variant="standard"))
    assert managed_yubi_recording_variant(read_recorded(standard.to_dict())) is None
