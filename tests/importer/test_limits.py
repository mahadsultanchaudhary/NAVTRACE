"""Import limits (OQ-13): defaults, boundaries, custom limits, report fields."""

from __future__ import annotations

from dataclasses import replace

import pytest

from navtrace.importer import limits as lim
from navtrace.importer.limits import ImportLimits
from navtrace.importer.xml_safety import discover

MIB = 1024 * 1024


def test_defaults_match_oq13_and_are_pending() -> None:
    d = ImportLimits()
    assert (d.max_file_bytes, d.max_total_bytes) == (50 * MIB, 200 * MIB)
    assert (d.max_files, d.max_include_depth, d.max_meshes) == (500, 5, 200)
    assert (d.max_bodies, d.max_joints, d.max_geoms, d.max_actuators) == (500, 500, 2000, 200)
    assert lim.PENDING is True
    assert "pending" in (lim.__doc__ or "").lower()


CASES = [
    ("max_file_bytes", lambda n, l: lim.check_file_size(n, l)),
    ("max_files", lambda n, l: lim.check_totals(n, 0, l)[0]),
    ("max_total_bytes", lambda n, l: lim.check_totals(0, n, l)[1]),
    ("max_include_depth", lambda n, l: lim.check_include_depth(n, l)),
    ("max_meshes", lambda n, l: lim.check_mesh_count(n, l)),
    ("max_bodies", lambda n, l: lim.check_model_counts(n, 0, 0, 0, l)[0]),
    ("max_joints", lambda n, l: lim.check_model_counts(0, n, 0, 0, l)[1]),
    ("max_geoms", lambda n, l: lim.check_model_counts(0, 0, n, 0, l)[2]),
    ("max_actuators", lambda n, l: lim.check_model_counts(0, 0, 0, n, l)[3]),
]


@pytest.mark.parametrize("name,fn", CASES)
def test_boundary_and_report_fields(name: str, fn) -> None:
    limits = ImportLimits()
    limit = getattr(limits, name)
    at = fn(limit, limits)
    over = fn(limit + 1, limits)
    assert (at.name, at.limit, at.measured, at.ok, at.result) == (name, limit, limit, True, "pass")
    assert (over.limit, over.measured, over.ok, over.result) == (limit, limit + 1, False, "fail")
    assert str(limit) in over.reason and str(limit + 1) in over.reason


def test_custom_limits() -> None:
    small = ImportLimits(max_meshes=2)
    assert lim.check_mesh_count(2, small).ok
    assert not lim.check_mesh_count(3, small).ok


@pytest.mark.parametrize("bad", [0, -1])
def test_invalid_limits_are_data(bad: int) -> None:
    broken = replace(ImportLimits(), max_bodies=bad)
    assert [p.field for p in broken.problems()] == ["max_bodies"]
    report = lim.check_all(limits=broken)
    assert not report.ok and report.issues[0].code == "limit_invalid"


def test_check_all_pass_and_fail() -> None:
    good = lim.check_all(file_sizes=[10, 20], include_depth=1, meshes=1, bodies=2)
    assert good.ok and not good.issues and len(good.checks) == 10
    bad = lim.check_all(file_sizes=[50 * MIB + 1], meshes=201)
    assert not bad.ok
    assert {i.field for i in bad.issues} == {"max_file_bytes", "max_meshes"}
    assert all(i.code == "limit_exceeded" and "limit=" in (i.detail or "") for i in bad.issues)


def test_discover_uses_limits_depth(tmp_path) -> None:
    (tmp_path / "a.xml").write_text('<mujoco><include file="b.xml"/></mujoco>')
    (tmp_path / "b.xml").write_text("<mujoco/>")
    tight = ImportLimits(max_include_depth=0 + 1)
    assert discover(tmp_path / "a.xml", tmp_path, limits=tight).ok
    # depth limit is read from limits, overriding the explicit argument
    r = discover(tmp_path / "a.xml", tmp_path, max_include_depth=0, limits=tight)
    assert r.ok


# M14d: limits that are not whole numbers above zero are reported as data.


@pytest.mark.parametrize("bad", [True, False, "5", 5.0, None, 2.5])
def test_non_int_and_bool_limits_are_invalid(bad) -> None:
    problems = ImportLimits(max_files=bad).problems()  # type: ignore[arg-type]
    assert [p.code for p in problems] == ["limit_invalid"]
    assert problems[0].field == "max_files"


def test_valid_limits_have_no_problems() -> None:
    assert ImportLimits().problems() == []
