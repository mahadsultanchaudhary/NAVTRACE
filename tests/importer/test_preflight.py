"""Task 9.12: preflight orchestrator (Requirements 9.1, 9.2, 10.1 to 10.7).

Every stage has failure cases. Originals are checked by bytes, permissions and mtime.
Evidence covers the tiny fixtures and small variants, not arbitrary models.
"""
from __future__ import annotations

import hashlib
import json
import os
import shutil
import struct
from pathlib import Path

import mujoco
import pytest

from navtrace.importer import preflight as pf
from navtrace.importer.limits import DEFAULT_LIMITS, ImportLimits
from navtrace.importer.preflight import FAILED, PASSED, SKIPPED, STAGE_ORDER, run_preflight

ASSETS = Path(__file__).resolve().parents[1] / "fixtures" / "models" / "urdf_assets"

BANNED = ("sandboxed", "isolated", "secure")
SQUARE = "<mujoco><worldbody><geom size='1'/></worldbody></mujoco>"


def tree(root: Path) -> dict[str, tuple]:
    """Every file and directory below root: content hash, mode and mtime."""
    out: dict[str, tuple] = {}
    for p in sorted(root.rglob("*")):
        st = p.lstat()
        digest = hashlib.sha256(p.read_bytes()).hexdigest() if p.is_file() and not p.is_symlink() else None
        out[str(p.relative_to(root))] = (digest, st.st_mode, st.st_mtime_ns)
    return out


def binary_stl(path: Path, faces: int = 1) -> None:
    path.write_bytes(b"\0" * 80 + struct.pack("<I", faces) + b"\0" * (50 * faces))


def mesh_proj(tmp_path: Path, meshes: list[str] | None = None, name: str = "mproj") -> Path:
    """An MJCF project whose geoms use the given mesh files under meshes/."""
    d = tmp_path / name
    (d / "meshes").mkdir(parents=True)
    files = meshes or ["a.stl"]
    assets = "".join(f"<mesh name='m{i}' file='{f}'/>" for i, f in enumerate(files))
    geoms = "".join(f"<geom type='mesh' mesh='m{i}'/>" for i in range(len(files)))
    for f in files:
        if f.endswith(".stl"):
            shutil.copy(ASSETS / "chassis_visual.stl", d / "meshes" / f)
    (d / "robot.xml").write_text(
        f"<mujoco><compiler meshdir='meshes'/><asset>{assets}</asset><worldbody>{geoms}</worldbody></mujoco>")
    return d


def simple_proj(tmp_path: Path, xml: str = SQUARE, name: str = "sproj") -> Path:
    d = tmp_path / name
    d.mkdir()
    (d / "robot.xml").write_text(xml)
    return d


def run(proj: Path, tmp_path: Path, main: str = "robot.xml", limits: ImportLimits = DEFAULT_LIMITS) -> pf.PreflightReport:
    return run_preflight(proj / main, proj, tmp_path / "staging", limits)


def statuses(r: pf.PreflightReport) -> dict[str, str]:
    return {s.name: s.status for s in r.stages}


def assert_failed_at(r: pf.PreflightReport, stage: str) -> None:
    st = statuses(r)
    assert st[stage] == FAILED, st
    assert not r.ready_to_simulate
    assert r.trust_warning == pf.TRUST_WARNING
    assert r.issues, "a failed stage must record a reason"
    for later in STAGE_ORDER[STAGE_ORDER.index("compile"):]:
        assert st[later] in (SKIPPED, FAILED)
    if stage != "compile":
        assert st["compile"] == SKIPPED or stage == "limits" and r.compile_result == "ok"


# ------------------------------------------------------------------ success
def test_mjcf_fixture_passes_every_stage(mjcf_proj: Path, tmp_path: Path) -> None:
    r = run(mjcf_proj, tmp_path)
    assert statuses(r) == {n: PASSED for n in STAGE_ORDER}
    assert r.ready_to_simulate and r.format == "MJCF" and r.issues == []
    assert r.parse_result == "ok" and r.compile_result == "ok" and r.model_name == "tiny_diffdrive"
    assert r.counts == {"bodies": 3, "joints": 3, "geoms": 6, "actuators": 2, "sensors": 0, "meshes": 0}
    assert r.accepted_meshes == 0 and r.missing_assets == [] and r.invalid_paths == []
    assert r.forbidden_declarations == [] and r.unsupported_assets == []
    assert r.profiles_offered == ["passive", "actuator_test"]
    assert r.inspection is not None and r.inspection.differential_drive.offered is False
    assert [c.joint for c in r.inspection.wheel_candidates] == ["left_wheel_joint", "right_wheel_joint"]
    assert all(c.requires_confirmation for c in r.inspection.wheel_candidates)
    names = {row["name"] for row in r.limit_status}
    assert names == {"max_file_bytes", "max_files", "max_total_bytes", "max_include_depth", "max_meshes",
                     "max_bodies", "max_joints", "max_geoms", "max_actuators"}
    assert all(row["ok"] and row["result"] == "pass" and {"limit", "measured"} <= set(row) for row in r.limit_status)


def test_urdf_fixture_passes_with_passive_only_and_notes_ignored_elements(urdf_proj: Path, tmp_path: Path) -> None:
    r = run(urdf_proj, tmp_path, "robot.urdf")
    assert r.ready_to_simulate and r.format == "URDF" and r.model_name == "tiny_diffdrive_urdf"
    assert r.counts["actuators"] == 0 and r.accepted_meshes == 1
    assert r.profiles_offered == ["passive"]  # no actuators until the wheel setup
    assert r.inspection.differential_drive.status == "needs_confirmation"
    assert not r.inspection.differential_drive.offered
    assert any("<transmission>" in f for f in r.unsupported_features)
    assert any("<gazebo>" in f for f in r.unsupported_features)
    assert r.staged_files == ["robot.urdf", "urdf_assets/chassis_visual.stl"]


def test_report_states_trust_warning_in_plain_words(mjcf_proj: Path, tmp_path: Path) -> None:
    r = run(mjcf_proj, tmp_path)
    w = r.trust_warning.lower()
    assert "trust" in w and "basic validation" in w and "does not make a hostile file safe" in w
    assert not any(b in w for b in BANNED)


def test_report_is_json_data(mjcf_proj: Path, urdf_proj: Path, tmp_path: Path) -> None:
    for proj, main, sub in ((mjcf_proj, "robot.xml", "a"), (urdf_proj, "robot.urdf", "b")):
        r = run_preflight(proj / main, proj, tmp_path / sub, DEFAULT_LIMITS)
        d = json.loads(json.dumps(r.to_dict()))
        assert d["ready_to_simulate"] is True and d["trust_warning"] == pf.TRUST_WARNING
        assert [s["name"] for s in d["stages"]] == list(STAGE_ORDER)


def test_stage_order_is_fixed() -> None:
    assert STAGE_ORDER == ("allowlist", "paths", "xml_safety", "forbidden_scan", "limits", "compile", "inspect")
    r = pf.PreflightReport(main_file="x")
    assert [s.name for s in r.stages] == list(STAGE_ORDER) and not r.ready_to_simulate


@pytest.mark.parametrize("stage", STAGE_ORDER)
@pytest.mark.parametrize("bad", [FAILED, SKIPPED])
def test_ready_requires_every_single_stage_to_pass(stage: str, bad: str) -> None:
    r = pf.PreflightReport(main_file="x")
    for st in r.stages:
        st.status = PASSED
    assert r.ready_to_simulate  # all seven passed
    r.compile_result = "ok"  # a successful compile alone is never enough
    r.stage(stage).status = bad
    assert not r.ready_to_simulate
    assert r.to_dict()["ready_to_simulate"] is False


def test_a_later_pass_never_overwrites_a_failed_stage() -> None:
    r = pf.PreflightReport(main_file="x")
    pf._fail(r, "limits", [pf.ImportIssue("limit_exceeded", "over", "max_files", "")])
    pf._pass(r, "limits")
    assert r.stage("limits").status == FAILED and not r.ready_to_simulate


def test_only_mesh_assets_count_as_accepted_meshes(tmp_path: Path) -> None:
    proj = simple_proj(tmp_path, "<mujoco><asset><hfield name='h' file='h.stl' size='1 1 1 1'/></asset><worldbody/></mujoco>")
    binary_stl(proj / "h.stl")
    r = run(proj, tmp_path)
    assert r.accepted_meshes == 0  # a valid binary STL used as a height field is not a mesh
    meshes = mesh_proj(tmp_path, ["a.stl", "b.stl"])
    assert run_preflight(meshes / "robot.xml", meshes, tmp_path / "s2").accepted_meshes == 2


# ------------------------------------------------------------------ stage 1: allowlist
@pytest.mark.parametrize(("fname", "content", "code"), [
    ("evil.py", b"print(1)", "script_rejected"),
    ("evil.sh", b"echo 1", "script_rejected"),
    ("robot.mjz", b"PK", "mjz_not_supported"),
    ("lib.so", b"x", "executable_rejected"),
    ("robot.xml", b"\x7fELF\x02\x01\x01", "executable_rejected"),
    ("robot.xml", b"#!/bin/sh\necho", "script_rejected"),
    ("robot.txt", b"<mujoco/>", "unsupported_main_format"),
])
def test_stage1_main_file_rejections(tmp_path: Path, fname: str, content: bytes, code: str) -> None:
    proj = tmp_path / "p"
    proj.mkdir()
    (proj / fname).write_bytes(content)
    r = run(proj, tmp_path, fname)
    assert_failed_at(r, "allowlist")
    assert r.issues[0].code == code and r.issues[0].reason
    assert all(statuses(r)[n] == SKIPPED for n in STAGE_ORDER[1:])  # nothing was parsed or compiled
    assert not (tmp_path / "staging").exists()


def test_stage1_missing_main_file(tmp_path: Path) -> None:
    proj = tmp_path / "p"
    proj.mkdir()
    r = run(proj, tmp_path, "nope.xml")
    assert_failed_at(r, "allowlist")
    assert r.issues[0].code == "file_unreadable"


def test_stage1_ascii_stl_png_and_unknown_assets_are_unsupported(tmp_path: Path) -> None:
    proj = mesh_proj(tmp_path, ["a.stl"])
    (proj / "meshes" / "a.stl").write_text("solid x\nendsolid x\n" + "pad" * 40)
    r = run(proj, tmp_path)
    assert_failed_at(r, "allowlist")
    assert [p for p, _ in r.unsupported_assets] == ["meshes/a.stl"]
    assert "ASCII STL is not supported" in r.unsupported_assets[0][1]
    for ext, text in (("png", "Texture images"), ("dae", "Unsupported asset format")):
        d = simple_proj(tmp_path,
                        f"<mujoco><asset><mesh name='m' file='t.{ext}'/></asset><worldbody/></mujoco>", f"x{ext}")
        (d / f"t.{ext}").write_bytes(b"data")
        r2 = run_preflight(d / "robot.xml", d, tmp_path / f"st_{ext}")
        assert_failed_at(r2, "allowlist")
        assert text in r2.unsupported_assets[0][1]


def test_stage1_stl_size_mismatch(tmp_path: Path) -> None:
    proj = mesh_proj(tmp_path)
    (proj / "meshes" / "a.stl").write_bytes(b"\0" * 80 + struct.pack("<I", 5) + b"\0" * 10)
    r = run(proj, tmp_path)
    assert_failed_at(r, "allowlist")
    assert r.issues[0].code == "stl_size_mismatch"


# ------------------------------------------------------------------ stage 2: paths
def test_stage2_absolute_path(tmp_path: Path) -> None:
    proj = simple_proj(tmp_path, "<mujoco><asset><mesh name='m' file='/etc/passwd.stl'/></asset><worldbody/></mujoco>")
    r = run(proj, tmp_path)
    assert_failed_at(r, "paths")
    assert r.invalid_paths == ["/etc/passwd.stl"] and r.issues[0].code == "path_absolute"


def test_stage2_parent_traversal(tmp_path: Path) -> None:
    (tmp_path / "outside.stl").write_bytes(b"x")
    proj = simple_proj(tmp_path, "<mujoco><asset><mesh name='m' file='../outside.stl'/></asset><worldbody/></mujoco>")
    r = run(proj, tmp_path)
    assert_failed_at(r, "paths")
    assert r.invalid_paths == ["../outside.stl"] and r.issues[0].code == "path_escapes"


def test_stage2_escaping_symlink(tmp_path: Path) -> None:
    outside = tmp_path / "outside"
    outside.mkdir()
    binary_stl(outside / "x.stl")
    proj = mesh_proj(tmp_path)
    (proj / "meshes" / "a.stl").unlink()
    os.symlink(outside / "x.stl", proj / "meshes" / "a.stl")
    r = run(proj, tmp_path)
    assert_failed_at(r, "paths")
    assert r.issues[0].code == "symlink_escapes"
    assert "link=" in (r.issues[0].detail or "")


def test_stage2_missing_asset_and_uri(tmp_path: Path) -> None:
    proj = mesh_proj(tmp_path)
    (proj / "meshes" / "a.stl").unlink()
    r = run(proj, tmp_path)
    assert_failed_at(r, "paths")
    assert r.missing_assets == ["a.stl"] and r.invalid_paths == []
    for uri in ("package://pkg/m.stl", "file:///tmp/m.stl", "http://example.com/m.stl"):
        d = simple_proj(tmp_path, f"<mujoco><asset><mesh name='m' file='{uri}'/></asset><worldbody/></mujoco>",
                        "u" + hashlib.md5(uri.encode()).hexdigest()[:6])
        r = run_preflight(d / "robot.xml", d, tmp_path / ("s" + d.name))
        assert_failed_at(r, "paths")
        assert r.issues[0].code == "uri_rejected"


def test_stage2_include_cycle(tmp_path: Path) -> None:
    proj = simple_proj(tmp_path, "<mujoco><include file='b.xml'/></mujoco>")
    (proj / "b.xml").write_text("<mujoco><include file='robot.xml'/></mujoco>")
    r = run(proj, tmp_path)
    assert_failed_at(r, "paths")
    assert r.issues[0].code == "include_cycle"


def test_stage2_main_file_outside_project(tmp_path: Path) -> None:
    proj = simple_proj(tmp_path)
    other = simple_proj(tmp_path, name="other")
    r = run_preflight(other / "robot.xml", proj, tmp_path / "staging")
    assert_failed_at(r, "paths")
    assert r.issues[0].code == "path_escapes"


# ------------------------------------------------------------------ stage 3: XML safety
@pytest.mark.parametrize(("xml", "code", "listed"), [
    ("<!DOCTYPE mujoco [<!ENTITY x 'y'>]><mujoco/>", "entity_forbidden", True),
    ("<!DOCTYPE mujoco SYSTEM 'x.dtd'><mujoco/>", "dtd_forbidden", True),
    ("<!DOCTYPE mujoco [<!ENTITY a SYSTEM 'file:///etc/passwd'>]><mujoco>&a;</mujoco>", "entity_forbidden", True),
    ("<mujoco><worldbody>", "xml_parse_error", False),
])
def test_stage3_xml_rejections(tmp_path: Path, xml: str, code: str, listed: bool) -> None:
    r = run(simple_proj(tmp_path, xml), tmp_path)
    assert_failed_at(r, "xml_safety")
    assert r.issues[0].code in (code, "dtd_forbidden", "entity_forbidden") and r.parse_result == "failed"
    assert bool(r.forbidden_declarations) is listed
    assert statuses(r)["compile"] == SKIPPED and not (tmp_path / "staging").exists()


def test_stage3_xml_error_in_an_include(tmp_path: Path) -> None:
    proj = simple_proj(tmp_path, "<mujoco><include file='b.xml'/></mujoco>")
    (proj / "b.xml").write_text("<!DOCTYPE x [<!ENTITY e 'v'>]><mujoco/>")
    assert_failed_at(run(proj, tmp_path), "xml_safety")


# ------------------------------------------------------------------ stage 4: forbidden scan
def test_stage4_plugin_declaration(tmp_path: Path) -> None:
    proj = simple_proj(tmp_path, "<mujoco><extension><plugin plugin='mujoco.pid'/></extension></mujoco>")
    r = run(proj, tmp_path)
    assert_failed_at(r, "forbidden_scan")
    assert r.issues[0].code == "plugin_not_supported" and r.forbidden_declarations


def test_stage4_script_and_binary_referenced_as_assets(tmp_path: Path) -> None:
    for i, (fname, content, code) in enumerate((
        ("evil.sh", b"echo hi", "script_rejected"),
        ("lib.so", b"x", "executable_rejected"),
        ("a.stl", b"\x7fELF\x02\x01\x01" + b"\0" * 100, "executable_rejected"),  # a binary named like a mesh
        ("a.obj", b"#!/bin/sh\nrm", "script_rejected"),
        ("a.mjz", b"PK", "mjz_not_supported"),
    )):
        proj = simple_proj(tmp_path, f"<mujoco><asset><mesh name='m' file='{fname}'/></asset><worldbody/></mujoco>", f"f{i}")
        (proj / fname).write_bytes(content)
        r = run_preflight(proj / "robot.xml", proj, tmp_path / f"st{i}")
        assert_failed_at(r, "forbidden_scan")
        assert r.issues[0].code == code and r.forbidden_declarations and r.unsupported_assets == []


# ------------------------------------------------------------------ stage 5: limits
def test_stage5_file_size_boundary_and_limit_table(urdf_proj: Path, tmp_path: Path) -> None:
    urdf_size = (urdf_proj / "robot.urdf").stat().st_size
    stl_size = (urdf_proj / "urdf_assets" / "chassis_visual.stl").stat().st_size
    assert stl_size < urdf_size
    ok = run_preflight(urdf_proj / "robot.urdf", urdf_proj, tmp_path / "a", ImportLimits(max_file_bytes=urdf_size))
    assert ok.ready_to_simulate  # a file exactly at the limit passes
    r = run_preflight(urdf_proj / "robot.urdf", urdf_proj, tmp_path / "b", ImportLimits(max_file_bytes=urdf_size - 1))
    assert_failed_at(r, "limits")
    assert [i.path for i in r.issues if i.code == "file_too_large"] == ["robot.urdf"]
    row = next(x for x in r.limit_status if x["name"] == "max_file_bytes")
    assert row["measured"] == urdf_size and row["limit"] == urdf_size - 1 and not row["ok"]


def test_stage5_asset_over_size_names_the_file(tmp_path: Path) -> None:
    proj = mesh_proj(tmp_path, ["a.stl"])
    binary_stl(proj / "meshes" / "a.stl", faces=100)  # 5084 bytes; the XML is smaller
    xml = (proj / "robot.xml").stat().st_size
    assert xml < 5084
    r = run(proj, tmp_path, limits=ImportLimits(max_file_bytes=xml + 10))
    assert_failed_at(r, "limits")
    assert [i.path for i in r.issues if i.code == "file_too_large"] == ["meshes/a.stl"]


def test_stage5_file_count_and_total_size_boundaries(urdf_proj: Path, tmp_path: Path) -> None:
    total = sum(p.stat().st_size for p in urdf_proj.rglob("*") if p.is_file())
    ok = run_preflight(urdf_proj / "robot.urdf", urdf_proj, tmp_path / "a", ImportLimits(max_files=2, max_total_bytes=total))
    assert ok.ready_to_simulate
    r1 = run_preflight(urdf_proj / "robot.urdf", urdf_proj, tmp_path / "b", ImportLimits(max_files=1))
    assert_failed_at(r1, "limits")
    assert r1.issues[0].field == "max_files"
    r2 = run_preflight(urdf_proj / "robot.urdf", urdf_proj, tmp_path / "c", ImportLimits(max_total_bytes=total - 1))
    assert_failed_at(r2, "limits")
    assert r2.issues[0].field == "max_total_bytes"
    row = next(x for x in r2.limit_status if x["name"] == "max_total_bytes")
    assert row["measured"] == total and row["limit"] == total - 1 and row["result"] == "fail"


def test_stage5_mesh_count(tmp_path: Path) -> None:
    proj = mesh_proj(tmp_path, ["a.stl", "b.stl", "c.stl"])
    assert run(proj, tmp_path, limits=ImportLimits(max_meshes=3)).ready_to_simulate
    r = run_preflight(proj / "robot.xml", proj, tmp_path / "s2", ImportLimits(max_meshes=2))
    assert_failed_at(r, "limits")
    assert r.issues[0].field == "max_meshes"
    row = next(x for x in r.limit_status if x["name"] == "max_meshes")
    assert row["measured"] == 3 and row["limit"] == 2


def test_stage5_include_depth(tmp_path: Path) -> None:
    proj = simple_proj(tmp_path, "<mujoco><include file='b.xml'/></mujoco>")
    (proj / "b.xml").write_text("<mujoco><include file='c.xml'/></mujoco>")
    (proj / "c.xml").write_text("<mujoco><worldbody><geom size='1'/></worldbody></mujoco>")
    ok = run(proj, tmp_path, limits=ImportLimits(max_include_depth=2))
    assert ok.ready_to_simulate
    row = next(x for x in ok.limit_status if x["name"] == "max_include_depth")
    assert row["measured"] == 2 and row["limit"] == 2 and row["ok"]  # the measured depth is reported
    r = run_preflight(proj / "robot.xml", proj, tmp_path / "s2", ImportLimits(max_include_depth=1))
    assert_failed_at(r, "limits")
    assert any(i.code == "include_too_deep" for i in r.issues)


@pytest.mark.parametrize("bad", [0, -1])
def test_stage5_invalid_limits_are_reported_not_raised(mjcf_proj: Path, tmp_path: Path, bad: int) -> None:
    for name in ("max_files", "max_file_bytes", "max_bodies"):
        r = run_preflight(mjcf_proj / "robot.xml", mjcf_proj, tmp_path / f"s{name}", ImportLimits(**{name: bad}))
        assert not r.ready_to_simulate and r.stage("limits").status == FAILED
        assert any(i.code == "limit_invalid" and i.field == name for i in r.issues)


@pytest.mark.parametrize(("limit", "field", "measured"), [
    ("max_bodies", "max_bodies", 3), ("max_joints", "max_joints", 3),
    ("max_geoms", "max_geoms", 6), ("max_actuators", "max_actuators", 2),
])
def test_stage5_compile_counts_are_checked_against_limits(mjcf_proj: Path, tmp_path: Path, limit: str,
                                                          field: str, measured: int) -> None:
    ok = run_preflight(mjcf_proj / "robot.xml", mjcf_proj, tmp_path / "ok", ImportLimits(**{limit: measured}))
    assert ok.ready_to_simulate  # exactly at the limit passes
    r = run_preflight(mjcf_proj / "robot.xml", mjcf_proj, tmp_path / "over", ImportLimits(**{limit: measured - 1}))
    assert not r.ready_to_simulate
    st = statuses(r)
    assert st["limits"] == FAILED and st["compile"] == PASSED and st["inspect"] == SKIPPED
    issue = r.stage("limits").issues[0]
    assert issue.field == field and f"measured={measured}" in (issue.detail or "")
    assert r.inspection is None and r.profiles_offered == []
    row = next(x for x in r.limit_status if x["name"] == field)
    assert row["measured"] == measured and row["limit"] == measured - 1 and not row["ok"]


# ------------------------------------------------------------------ stage 6: compile
def test_stage6_compile_error_is_readable_and_stops_inspection(tmp_path: Path) -> None:
    proj = simple_proj(tmp_path, "<mujoco>\n<worldbody>\n<geom size='1' bogus='3'/>\n</worldbody>\n</mujoco>")
    r = run(proj, tmp_path)
    assert_failed_at(r, "compile")
    assert r.compile_result == "failed" and statuses(r)["inspect"] == SKIPPED
    ci = r.compile_issue
    assert ci is not None and ci.file == "robot.xml" and ci.line == 3 and ci.element == "geom" and ci.next_step
    assert ci.raw_message and "Schema violation" in ci.raw_message and "Schema violation" not in ci.reason
    assert r.counts is None and r.inspection is None and r.profiles_offered == []


def test_stage6_urdf_compile_error(urdf_proj: Path, tmp_path: Path) -> None:
    (urdf_proj / "robot.urdf").write_text(
        "<robot name='r'><link name='a'/><joint name='j' type='continuous'>"
        "<parent link='a'/><child link='zz'/></joint></robot>")
    r = run(urdf_proj, tmp_path, "robot.urdf")
    assert_failed_at(r, "compile")
    assert r.compile_issue.code == "compile_urdf_error"


def test_stage6_staging_folder_must_be_separate_and_empty(mjcf_proj: Path, tmp_path: Path) -> None:
    before = tree(mjcf_proj)
    inside = run_preflight(mjcf_proj / "robot.xml", mjcf_proj, mjcf_proj / "stage")
    assert_failed_at(inside, "compile")
    assert inside.issues[0].code == "staging_invalid"
    same = run_preflight(mjcf_proj / "robot.xml", mjcf_proj, mjcf_proj)
    assert_failed_at(same, "compile")
    assert same.issues[0].code == "staging_invalid"
    parent = run_preflight(mjcf_proj / "robot.xml", mjcf_proj, tmp_path)
    assert_failed_at(parent, "compile")
    assert parent.issues[0].code == "staging_invalid"
    busy = tmp_path / "busy"
    busy.mkdir()
    (busy / "keep.txt").write_text("mine")
    nonempty = run_preflight(mjcf_proj / "robot.xml", mjcf_proj, busy)
    assert_failed_at(nonempty, "compile")
    assert nonempty.issues[0].code == "staging_not_empty"
    assert (busy / "keep.txt").read_text() == "mine" and [p.name for p in busy.iterdir()] == ["keep.txt"]
    assert tree(mjcf_proj) == before and not (mjcf_proj / "stage").exists()


# ------------------------------------------------------------------ stage 7: inspect, internal errors
def test_stage7_inspect_failure_is_an_internal_error_not_ready(mjcf_proj: Path, tmp_path: Path,
                                                               monkeypatch: pytest.MonkeyPatch) -> None:
    def boom(*a, **k):
        raise RuntimeError("synthetic inspector failure")

    monkeypatch.setattr(pf, "inspect_model", boom)
    r = run(mjcf_proj, tmp_path)
    st = statuses(r)
    assert st["inspect"] == FAILED and st["compile"] == PASSED and not r.ready_to_simulate
    assert r.issues[-1].code == "internal_error" and "Traceback" in (r.issues[-1].detail or "")
    assert "Traceback" not in r.issues[-1].reason and r.compile_issue.trace


def test_internal_error_in_an_early_stage_is_data(mjcf_proj: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    def boom(*a, **k):
        raise OSError("disk exploded")

    monkeypatch.setattr(pf, "discover", boom)
    r = run(mjcf_proj, tmp_path)
    assert not r.ready_to_simulate and r.issues[0].code == "internal_error"
    assert statuses(r)["paths"] == FAILED and not (tmp_path / "staging").exists()


# ------------------------------------------------------------------ wiring (Run A leftovers)
def test_discover_always_receives_the_limits(mjcf_proj: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    calls: list[dict] = []
    real = pf.discover

    def spy(*args, **kwargs):
        calls.append(kwargs)
        return real(*args, **kwargs)

    monkeypatch.setattr(pf, "discover", spy)
    run(mjcf_proj, tmp_path)
    custom = ImportLimits(max_include_depth=3)
    run_preflight(mjcf_proj / "robot.xml", mjcf_proj, tmp_path / "s2", custom)
    assert calls[0]["limits"] == DEFAULT_LIMITS and calls[1]["limits"] is custom


def test_check_all_and_classify_asset_are_called(urdf_proj: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    seen: dict[str, list] = {"check_all": [], "classify_asset": [], "model_counts": []}
    real_all, real_cls, real_mc = pf.check_all, pf.classify_asset, pf.check_model_counts

    def spy_all(**kw):
        seen["check_all"].append(kw)
        return real_all(**kw)

    def spy_cls(p):
        seen["classify_asset"].append(Path(p).name)
        return real_cls(p)

    def spy_mc(*a, **k):
        seen["model_counts"].append(a)
        return real_mc(*a, **k)

    monkeypatch.setattr(pf, "check_all", spy_all)
    monkeypatch.setattr(pf, "classify_asset", spy_cls)
    monkeypatch.setattr(pf, "check_model_counts", spy_mc)
    r = run(urdf_proj, tmp_path, "robot.urdf")
    assert r.ready_to_simulate
    kw = seen["check_all"][0]
    assert len(kw["file_sizes"]) == 2 and kw["meshes"] == 1 and kw["include_depth"] == 0
    assert seen["classify_asset"] == ["chassis_visual.stl"]
    c = r.counts
    assert seen["model_counts"][0][:4] == (c["bodies"], c["joints"], c["geoms"], c["actuators"])


def test_compile_runs_only_on_the_staged_copy(urdf_proj: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    opened: list[Path] = []
    real = mujoco.MjSpec.from_file

    def spy(path, *a, **k):
        opened.append(Path(path).resolve())
        return real(path, *a, **k)

    monkeypatch.setattr(mujoco.MjSpec, "from_file", staticmethod(spy))
    r = run(urdf_proj, tmp_path, "robot.urdf")
    assert r.ready_to_simulate and len(opened) == 1
    staging = (tmp_path / "staging").resolve()
    assert staging in opened[0].parents and urdf_proj.resolve() not in opened[0].parents
    assert str(opened[0]) == str(Path(r.staged_main_file).resolve())


@pytest.mark.parametrize("case", ["main_script", "xml_dtd", "path", "plugin", "limits", "asset_ascii"])
def test_compile_is_never_attempted_after_a_failed_earlier_stage(tmp_path: Path, monkeypatch: pytest.MonkeyPatch,
                                                                 case: str) -> None:
    proj = simple_proj(tmp_path)
    main = "robot.xml"
    if case == "main_script":
        (proj / "x.py").write_text("print()")
        main = "x.py"
    elif case == "xml_dtd":
        (proj / main).write_text("<!DOCTYPE m [<!ENTITY e 'v'>]><mujoco/>")
    elif case == "path":
        (proj / main).write_text("<mujoco><asset><mesh name='m' file='/abs.stl'/></asset></mujoco>")
    elif case == "plugin":
        (proj / main).write_text("<mujoco><extension><plugin plugin='x'/></extension></mujoco>")
    elif case == "asset_ascii":
        (proj / main).write_text("<mujoco><asset><mesh name='m' file='a.stl'/></asset></mujoco>")
        (proj / "a.stl").write_text("solid s\nendsolid s\n" + "x" * 100)
    called: list[str] = []
    monkeypatch.setattr(pf, "compile_model", lambda p: called.append(str(p)))
    limits = ImportLimits(max_file_bytes=10) if case == "limits" else DEFAULT_LIMITS
    r = run_preflight(proj / main, proj, tmp_path / "staging", limits)
    assert called == [] and not r.ready_to_simulate and r.compile_result == "not run"
    assert statuses(r)["compile"] == SKIPPED and statuses(r)["inspect"] == SKIPPED
    assert not (tmp_path / "staging").exists()  # nothing was copied


# ------------------------------------------------------------------ originals are never modified
def test_originals_unchanged_after_success(urdf_proj: Path, mjcf_proj: Path, tmp_path: Path) -> None:
    for proj, main in ((urdf_proj, "robot.urdf"), (mjcf_proj, "robot.xml")):
        for p in proj.rglob("*"):
            if p.is_file():
                os.utime(p, ns=(1_000_000_000_000_000_000, 1_000_000_000_000_000_000))
                os.chmod(p, 0o640)
        os.chmod(proj / main, 0o444)  # read-only original
        before = tree(proj)
        r = run_preflight(proj / main, proj, tmp_path / ("stage_" + proj.name))
        assert r.ready_to_simulate
        assert tree(proj) == before  # bytes, permissions, mtime, and no new files
        staged = Path(r.staged_main_file)
        assert staged.read_bytes() == (proj / main).read_bytes() and staged != proj / main
        # the staged copy is a separate file: changing it never reaches the original
        staged.chmod(0o644)
        staged.write_bytes(b"changed")
        assert tree(proj) == before


@pytest.mark.parametrize("case", ["dtd", "plugin", "compile", "limit", "ascii"])
def test_originals_unchanged_after_failures(tmp_path: Path, case: str) -> None:
    proj = mesh_proj(tmp_path)
    xml = {"dtd": "<!DOCTYPE m [<!ENTITY e 'v'>]><mujoco/>",
           "plugin": "<mujoco><extension><plugin plugin='x'/></extension></mujoco>",
           "compile": "<mujoco><worldbody><geom size='1' bogus='1'/></worldbody></mujoco>"}.get(case)
    if xml:
        (proj / "robot.xml").write_text(xml)
    if case == "ascii":
        (proj / "meshes" / "a.stl").write_text("solid s\n" + "x" * 100)
    for p in proj.rglob("*"):
        if p.is_file():
            os.utime(p, ns=(1_000_000_000_000_000_000, 1_000_000_000_000_000_000))
    before = tree(proj)
    limits = ImportLimits(max_files=1) if case == "limit" else DEFAULT_LIMITS
    r = run_preflight(proj / "robot.xml", proj, tmp_path / "staging", limits)
    assert not r.ready_to_simulate
    assert tree(proj) == before


def test_preflight_leaves_a_source_file_that_is_read_only_and_owned_by_others_alone(tmp_path: Path) -> None:
    proj = simple_proj(tmp_path)
    os.chmod(proj / "robot.xml", 0o400)
    os.chmod(proj, 0o555)  # nothing can be created beside the original
    try:
        before = tree(proj)
        r = run_preflight(proj / "robot.xml", proj, tmp_path / "staging")
        assert r.ready_to_simulate and tree(proj) == before
    finally:
        os.chmod(proj, 0o755)


# ------------------------------------------------------------------ wording
def test_no_banned_word_in_any_report_text(tmp_path: Path, mjcf_proj: Path, urdf_proj: Path) -> None:
    reports = [run(mjcf_proj, tmp_path), run(urdf_proj, tmp_path, "robot.urdf")]
    bad = simple_proj(tmp_path, "<!DOCTYPE m [<!ENTITY e 'v'>]><mujoco/>", "bad1")
    reports.append(run_preflight(bad / "robot.xml", bad, tmp_path / "x1"))
    bad2 = simple_proj(tmp_path, "<mujoco><worldbody><geom bogus='1'/></worldbody></mujoco>", "bad2")
    reports.append(run_preflight(bad2 / "robot.xml", bad2, tmp_path / "x2"))
    bad3 = simple_proj(tmp_path, "<mujoco><extension><plugin plugin='x'/></extension></mujoco>", "bad3")
    reports.append(run_preflight(bad3 / "robot.xml", bad3, tmp_path / "x3"))
    for r in reports:
        text = json.dumps(r.to_dict()).lower()
        assert not any(w in text for w in BANNED), [w for w in BANNED if w in text]
