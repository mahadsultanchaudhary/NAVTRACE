"""Path confinement tests (tmp_path only)."""

from __future__ import annotations

import os

import pytest

from navtrace.importer.paths import confine


@pytest.fixture
def proj(tmp_path):
    p = tmp_path / "proj"
    (p / "meshes").mkdir(parents=True)
    (p / "meshes" / "a.stl").write_bytes(b"x")
    (tmp_path / "outside").mkdir()
    (tmp_path / "outside" / "secret.stl").write_bytes(b"x")
    return p


def test_valid_relative(proj):
    r = confine("meshes/a.stl", proj)
    assert r.ok and r.resolved == (proj / "meshes" / "a.stl").resolve()


def test_base_dir_join(proj):
    r = confine("a.stl", proj, base_dir=proj / "meshes")
    assert r.ok


def test_missing_target_is_not_escape(proj):
    assert confine("meshes/missing.stl", proj).ok


@pytest.mark.parametrize("ref", ["/etc/passwd", "C:\\x\\a.stl", "C:/x/a.stl", "\\\\srv\\share\\a.stl", "\\abs\\a.stl"])
def test_absolute_rejected(proj, ref):
    r = confine(ref, proj, field="mesh")
    assert not r.ok and r.issue.code == "path_absolute" and r.issue.field == "mesh" and r.issue.path == ref


@pytest.mark.parametrize("ref", ["", "   "])
def test_empty_rejected(proj, ref):
    assert confine(ref, proj).issue.code == "path_empty"


def test_nul_rejected(proj):
    assert confine("a\x00b", proj).issue.code == "path_invalid"


def test_uri_rejected(proj):
    assert confine("package://pkg/a.stl", proj).issue.code == "uri_rejected"


def test_parent_traversal_rejected(proj):
    r = confine("../outside/secret.stl", proj)
    assert not r.ok and r.issue.code == "path_escapes" and "../outside/secret.stl" in r.issue.path


def test_nested_traversal_returning_inside_allowed(proj):
    assert confine("meshes/../meshes/a.stl", proj).ok


def test_sibling_prefix_not_confused(proj, tmp_path):
    (tmp_path / "proj2").mkdir()
    assert not confine("../proj2/x.stl", proj).ok


def test_file_symlink_escape_records_link_and_target(proj, tmp_path):
    os.symlink(tmp_path / "outside" / "secret.stl", proj / "meshes" / "link.stl")
    r = confine("meshes/link.stl", proj)
    assert r.issue.code == "symlink_escapes"
    assert str(proj / "meshes" / "link.stl") in r.issue.detail
    assert str(tmp_path / "outside" / "secret.stl") in r.issue.detail


def test_dir_symlink_escape(proj, tmp_path):
    os.symlink(tmp_path / "outside", proj / "linkdir")
    r = confine("linkdir/secret.stl", proj)
    assert not r.ok and r.issue.code == "path_escapes"
    assert str(proj / "linkdir" / "secret.stl") in r.issue.detail
    assert str(tmp_path / "outside" / "secret.stl") in r.issue.detail


def test_inside_symlink_allowed(proj):
    os.symlink(proj / "meshes" / "a.stl", proj / "alias.stl")
    r = confine("alias.stl", proj)
    assert r.ok and r.resolved == (proj / "meshes" / "a.stl").resolve()
