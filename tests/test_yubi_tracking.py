"""The diagnostic landmarks must reproduce the CAD, including the common linkage."""

import numpy as np
import pytest

from sx_embodiments.errors import EmbodimentError
from sx_embodiments.kinematics import Kinematics
from sx_embodiments.known import development_embodiments
from sx_embodiments.yubi_tracking import YubiTracking


@pytest.mark.parametrize("name", ["yubi", "yubi-parallel"])
@pytest.mark.parametrize("side", ["left", "right"])
def test_marker_centres_follow_full_forward_kinematics(name: str, side: str) -> None:
    body = development_embodiments[name]
    parallel = development_embodiments["yubi-parallel"]
    model = YubiTracking.of(body, side)
    assert model.body is body
    assert model.tag_description_sha256 == parallel.urdf.sha256
    fk = Kinematics.of(parallel.urdf_bytes)
    angles = np.linspace(model.drive_rad[0], model.drive_rad[-1], 13, dtype=np.float64)
    gaps = model.aperture_m(angles)
    for column, finger in enumerate(("right", "left")):
        target = fk.joints[f"{side}_{finger}_aruco_frame"].child
        expected = [
            np.array(fk.pose(model.hand, target, {f"{side}_left_finger": float(a)})).reshape(4, 4)[
                :3, 3
            ]
            for a in angles
        ]
        np.testing.assert_allclose(
            model.marker(gaps, np.full(len(angles), column, dtype=np.int64)), expected, atol=1e-10
        )
    assert np.isnan(model.aperture_m(np.array([angles[0] - 0.01, angles[-1] + 0.01]))).all()


def test_housing_is_only_the_three_fixed_visuals() -> None:
    model = YubiTracking.of(development_embodiments["yubi"], "left")
    meshes = model.housing()
    assert len(meshes) == 3
    for mesh in meshes:
        assert len(mesh.vertices_m) and np.isfinite(mesh.vertices_m).all()
        assert mesh.faces.min() >= 0 and mesh.faces.max() < len(mesh.vertices_m)


def test_unsupported_description_is_not_replaced_by_a_default() -> None:
    with pytest.raises(EmbodimentError, match="unsupported"):
        YubiTracking.of(development_embodiments["piper-umi"], "right")
