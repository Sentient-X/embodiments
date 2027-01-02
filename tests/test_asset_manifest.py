"""The committed manifest is exactly what the tree and the declarations render."""

import shutil
from pathlib import Path

import pytest

from sx_embodiments.assets import (
    MANIFEST_PATH,
    AssetAudience,
    asset_manifest,
    asset_root,
    parse_manifest,
    render_manifest_json,
)
from sx_embodiments.known import asset_audiences
from sx_embodiments.known.so101 import SO101_URDF
from sx_embodiments.manifest import (
    ManifestDisagreementError,
    manifest_disagreements,
    render_manifest,
)


def test_the_manifest_agrees_with_the_tree_and_the_declarations() -> None:
    """Regenerate with `python tools/render_asset_manifest.py` when this fails."""
    assert manifest_disagreements(asset_root()) == ()


def test_the_manifest_agrees_with_the_declarations_without_a_tree() -> None:
    assert manifest_disagreements(None) == ()


def test_the_manifest_is_its_own_one_rendering() -> None:
    text = MANIFEST_PATH.read_text(encoding="utf-8")
    assert render_manifest_json(parse_manifest(text)) == text


def test_every_row_keeps_its_directory_audience() -> None:
    audiences = asset_audiences()
    for entry in asset_manifest().values():
        directory = entry.relpath.split("/", 1)[0]
        assert entry.audience is audiences[directory], entry.relpath
    entitled = {
        entry.relpath.split("/", 1)[0]
        for entry in asset_manifest().values()
        if entry.audience is AssetAudience.ENTITLED
    }
    assert entitled == {
        "sentient_rwh",
        "sentient_humanoid",
        "sentient_static_upper_body",
        "sentient_bimanual_arm_d405",
        "yubi_description",
        "yubi_parallel_description",
        "piper_umi_description",
        "b601_yubi",
    }


def test_no_public_bytes_are_also_entitled() -> None:
    """The store keys bytes by digest and serves a shared digest under the stricter licence.

    A public file copied into an entitled package would refuse public hosts the public file;
    an entitled description names the public package's file with ``package://sx-embodiments/``.
    """
    entitled = {
        entry.content.sha256
        for entry in asset_manifest().values()
        if entry.audience is AssetAudience.ENTITLED
    }
    shared = sorted(
        entry.relpath
        for entry in asset_manifest().values()
        if entry.audience is not AssetAudience.ENTITLED and entry.content.sha256 in entitled
    )
    assert shared == []


def test_a_tree_that_disagrees_with_a_declaration_refuses(tmp_path: Path) -> None:
    tree = tmp_path / "assets"
    shutil.copytree(asset_root() / "so101", tree / "so101")
    urdf = tree / SO101_URDF.relpath
    urdf.write_bytes(urdf.read_bytes() + b"<!-- edited -->")
    (tree / "so101" / "undeclared.bin").write_bytes(b"x")
    (tree / "stray.bin").write_bytes(b"x")
    with pytest.raises(ManifestDisagreementError) as refused:
        render_manifest(tree)
    found = "\n".join(refused.value.disagreements)
    assert f"{SO101_URDF.relpath}: declared" in found
    assert "stray.bin: no declaration licenses this file" in found
    assert "declared but absent from the tree" in found
    # An undeclared file inside a declared directory is licensed, not refused.
    assert "so101/undeclared.bin" not in found


def test_a_file_under_disagreeing_siblings_is_not_licensed_by_their_union(tmp_path: Path) -> None:
    """menagerie/ holds robots under three licences; a new undeclared robot inherits none."""
    tree = tmp_path / "assets"
    source = asset_root() / "menagerie" / "franka_emika_panda"
    shutil.copytree(source, tree / "menagerie" / "franka_emika_panda")
    shutil.copytree(
        asset_root() / "menagerie" / "agilex_piper", tree / "menagerie" / "agilex_piper"
    )
    (tree / "menagerie" / "unknown_robot").mkdir()
    (tree / "menagerie" / "unknown_robot" / "arm.stl").write_bytes(b"solid")
    with pytest.raises(ManifestDisagreementError) as refused:
        render_manifest(tree)
    assert any(
        line.startswith("menagerie/unknown_robot/arm.stl: no declaration licenses this file")
        for line in refused.value.disagreements
    )


def test_no_row_carries_a_union_of_sibling_licences() -> None:
    joined = [e.relpath for e in asset_manifest().values() if " AND " in e.license_id]
    # The D405 description combines the proprietary arms with the Apache B601 jaws.
    d405 = "sentient_bimanual_arm_d405/sentient_bimanual_arm_d405.urdf"
    assert asset_manifest()[d405].license_id == "Apache-2.0 AND LicenseRef-Sentient-Proprietary"
    assert asset_manifest()[d405].audience is AssetAudience.ENTITLED
    joined.remove(d405)
    # The station is supplied as one assembly under the B601 and YUBI terms.
    station = {p for p in joined if p.startswith("b601_yubi/")}
    assert "b601_yubi/b601_station.urdf" in station
    for path in station:
        assert (
            asset_manifest()[path].license_id
            == "CERN-OHL-W-2.0 AND LicenseRef-Sentient-Proprietary"
        )
        assert asset_manifest()[path].audience is AssetAudience.ENTITLED
        joined.remove(path)
    # These declarations compose the public original core/head with proprietary
    # corrected arms. They are intentionally entitled; sibling files gain no license.
    assert set(joined) == {
        "sentient_humanoid/sentient_humanoid.urdf",
        "sentient_humanoid/_by_digest/3cf9f7a9f44d896f6c184a065e1552760c2f428297651aa700c3da7b29d1e6b0/sentient_humanoid.urdf",
    }
    assert all(
        asset_manifest()[path].license_id == "BSD-3-Clause AND LicenseRef-Sentient-Proprietary"
        and asset_manifest()[path].audience is AssetAudience.ENTITLED
        for path in joined
    )
    assert all(
        e.license_id == "MIT"
        for e in asset_manifest().values()
        if e.relpath.startswith("menagerie/i2rt_yam/")
    )
