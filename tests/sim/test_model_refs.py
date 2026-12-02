"""model_refs reference checks: include depth (from the shared limit), backslashes, symlinks."""

from __future__ import annotations

import pytest

from navtrace.importer.limits import DEFAULT_LIMITS
from navtrace.sim.model_refs import collect_references


def _chain(tmp_path, n):
    names = ["s.xml"] + [f"f{i}.xml" for i in range(1, n + 1)]
    for cur, nxt in zip(names, names[1:]):
        (tmp_path / cur).write_text(f"<mujoco><include file='{nxt}'/></mujoco>")
    (tmp_path / names[-1]).write_text("<mujoco/>")


def test_include_depth_limit_is_the_importer_limit():
    import navtrace.sim.model_refs as refs

    assert DEFAULT_LIMITS.max_include_depth == 5
    assert not hasattr(refs, "MAX_INCLUDE_DEPTH")


def test_include_depth_at_limit_is_accepted(tmp_path):
    _chain(tmp_path, DEFAULT_LIMITS.max_include_depth)
    refs = collect_references(tmp_path / "s.xml")
    assert refs.issues == ()
    assert set(refs.asset_hashes) == {f"f{i}.xml" for i in range(1, DEFAULT_LIMITS.max_include_depth + 1)}


def test_include_depth_over_limit_is_rejected(tmp_path):
    _chain(tmp_path, DEFAULT_LIMITS.max_include_depth + 1)
    refs = collect_references(tmp_path / "s.xml")
    assert [i.code for i in refs.issues] == ["include_too_deep"]
    assert f"f{DEFAULT_LIMITS.max_include_depth + 1}.xml" not in refs.asset_hashes


@pytest.mark.parametrize("ref", ["sub\\part.xml", "..\\outside.xml", "part.xml\\"])
def test_backslash_reference_rejected(tmp_path, ref):
    (tmp_path / "sub").mkdir()
    (tmp_path / "sub" / "part.xml").write_text("<mujoco/>")
    (tmp_path / "s.xml").write_text(f'<mujoco><include file="{ref}"/></mujoco>')
    refs = collect_references(tmp_path / "s.xml")
    assert [i.code for i in refs.issues] == ["path_not_allowed"]
    assert dict(refs.asset_hashes) == {}


def test_symlink_escaping_the_model_folder_is_rejected(tmp_path):
    outside = tmp_path / "outside"
    outside.mkdir()
    (outside / "secret.xml").write_text("<mujoco/>")
    root = tmp_path / "model"
    root.mkdir()
    (root / "link.xml").symlink_to(outside / "secret.xml")
    (root / "s.xml").write_text('<mujoco><include file="link.xml"/></mujoco>')
    refs = collect_references(root / "s.xml")
    assert [i.code for i in refs.issues] == ["path_not_allowed"]
    assert "outside the model directory" in refs.issues[0].message
    assert dict(refs.asset_hashes) == {}


def test_symlink_inside_the_model_folder_is_accepted(tmp_path):
    (tmp_path / "real.xml").write_text("<mujoco/>")
    (tmp_path / "link.xml").symlink_to(tmp_path / "real.xml")
    (tmp_path / "s.xml").write_text('<mujoco><include file="link.xml"/></mujoco>')
    refs = collect_references(tmp_path / "s.xml")
    assert refs.issues == ()
