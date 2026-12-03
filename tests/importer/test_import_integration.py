"""Task 9.16: import integration tests (Requirements 6.3, 6.5, 9.3, 10.1 to 10.5, 28.9 to 28.12).

End to end through the preflight and the Project_Manager with real MuJoCo. Evidence covers the
tiny fixtures and small variants (one binary STL, one include). It does not show that arbitrary
MJCF or URDF files import. Originals are checked by content, permissions and modification time.
"""
from __future__ import annotations

import os
import shutil
import struct
from pathlib import Path

import mujoco
import numpy as np
import pytest

from navtrace.importer.compile import compile_model
from navtrace.importer.urdf_actuators import WheelInputs
from navtrace.projects.manager import ProjectManager
from tests.conftest import GOOD_WHEELS, tree_snapshot


def binary_stl(path: Path, faces: int = 1) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    v = [(0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1)]  # a tetrahedron: MuJoCo needs 4 vertices
    tris = [(0, 2, 1), (0, 1, 3), (0, 3, 2), (1, 2, 3)]
    body = b"".join(struct.pack("<12fH", 0, 0, 0, *v[a], *v[b], *v[c], 0) for a, b, c in tris)
    path.write_bytes(b"\0" * 80 + struct.pack("<I", len(tris)) + body)


def import_ready(m: ProjectManager, main: Path):
    session, issues = m.begin_import(str(main))
    assert session is not None, issues
    assert session.report.ready_to_simulate, [i.reason for i in session.report.issues]
    res = m.create_from_session(session.import_id)
    assert res.ok and res.project is not None, res.issues
    return res.project


def step_model(path: Path, steps: int = 50):
    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    for _ in range(steps):
        mujoco.mj_step(model, data)
    assert np.all(np.isfinite(data.qpos))
    return model, data


# ------------------------------------------------------------------ valid fixtures import
def test_valid_mjcf_imports_and_the_managed_copy_runs(manager: ProjectManager, mjcf_src: Path) -> None:
    before = tree_snapshot(mjcf_src)
    p = import_ready(manager, mjcf_src / "robot.xml")
    model, _ = step_model(manager.managed_model_path(p))  # type: ignore[arg-type]
    assert model.nu == 2 and p.supported_features["control_profiles"]
    assert tree_snapshot(mjcf_src) == before


def test_valid_urdf_imports_gets_wheels_and_drives(manager: ProjectManager, urdf_src: Path) -> None:
    before = tree_snapshot(urdf_src)
    p = import_ready(manager, urdf_src / "robot.urdf")
    assert p.source["format"] == "URDF"
    r = manager.wheel_setup(p.project_id, WheelInputs(**GOOD_WHEELS), store=True)
    assert r.ok and r.stored, [i.reason for i in r.issues]
    q = manager.reopen(p.project_id).project
    path = manager.managed_model_path(q)  # type: ignore[arg-type]
    assert path is not None and path.parent.name == "derived"
    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    assert model.nu == 2
    # The fixture has no floor, so only the wheel response is checked: both wheels follow ctrl.
    wheel_qpos = [model.joint(n).qposadr[0] for n in ("left_wheel_joint", "right_wheel_joint")]
    data.ctrl[:] = 5.0
    for _ in range(400):  # 0.8 s at 5 rad/s is about 4 rad
        mujoco.mj_step(model, data)
    assert np.all(np.isfinite(data.qpos))
    assert all(3.0 < data.qpos[a] < 4.5 for a in wheel_qpos)
    assert tree_snapshot(urdf_src) == before


# ------------------------------------------------------------------ preflight fields
def test_preflight_fields_are_populated_for_a_ready_model(manager: ProjectManager, urdf_src: Path) -> None:
    session, _ = manager.begin_import(str(urdf_src / "robot.urdf"))
    assert session is not None
    r = session.report
    assert r.ready_to_simulate and r.format == "URDF"
    assert r.parse_result == "ok" and r.compile_result == "ok" and r.model_name
    assert r.counts and all(k in r.counts for k in ("bodies", "joints", "geoms", "actuators", "sensors", "meshes"))
    assert r.counts["actuators"] == 0 and r.counts["joints"] >= 2
    assert r.accepted_meshes == 1
    assert r.missing_assets == [] and r.unsupported_assets == [] and r.invalid_paths == [] and r.forbidden_declarations == []
    assert {x["name"] for x in r.limit_status} >= {"max_file_bytes", "max_files", "max_total_bytes", "max_include_depth",
                                                      "max_meshes", "max_bodies", "max_joints", "max_geoms", "max_actuators"}
    assert all(x["ok"] for x in r.limit_status)
    assert "basic validation" in r.trust_warning.lower()
    assert r.inspection is not None and r.inspection.suggested_pair is not None
    assert r.profiles_offered == ["passive"]
    assert [s.status for s in r.stages] == ["passed"] * 7
    d = r.to_dict()
    assert d["ready_to_simulate"] is True
    for word in ("sandboxed", "isolated", "secure"):
        assert word not in repr(d).lower()


def test_preflight_lists_missing_unsupported_and_invalid(manager: ProjectManager, mjcf_src: Path, tmp_path: Path) -> None:
    (mjcf_src / "tex.png").write_bytes(b"\x89PNG\r\n\x1a\n")
    (mjcf_src / "robot.xml").write_text(
        "<mujoco><asset><mesh name='gone' file='gone.stl'/><texture name='t' type='2d' file='tex.png'/>"
        "<mesh name='out' file='../outside.stl'/></asset><worldbody><geom type='box' size='1 1 1'/></worldbody></mujoco>")
    session, _ = manager.begin_import(str(mjcf_src / "robot.xml"))
    assert session is not None
    r = session.report
    assert not r.ready_to_simulate and r.compile_result == "not run"
    assert r.missing_assets == ["gone.stl"]
    assert [a for a, _ in r.unsupported_assets] == ["tex.png"] and "not supported in this version" in r.unsupported_assets[0][1]
    assert r.invalid_paths
    assert manager.list() == []


# ------------------------------------------------------------------ includes and meshes are copied
def test_include_and_mesh_are_copied_with_layout_and_used_afterwards(manager: ProjectManager, tmp_path: Path) -> None:
    src = tmp_path / "user_proj"
    binary_stl(src / "meshes" / "part.stl")
    (src / "parts").mkdir()
    (src / "parts" / "body.xml").write_text("<mujoco><worldbody><body name='b'><freejoint/><geom type='mesh' mesh='m' mass='1'/></body></worldbody></mujoco>")
    (src / "robot.xml").write_text(
        "<mujoco><compiler meshdir='meshes'/><asset><mesh name='m' file='part.stl'/></asset>"
        "<include file='parts/body.xml'/></mujoco>")
    # an unrelated file in the folder is not imported
    (src / "notes.txt").write_text("private")
    before = tree_snapshot(src)
    p = import_ready(manager, src / "robot.xml")
    model_dir = manager.project_dir(p.project_id) / "model"
    assert (model_dir / "meshes" / "part.stl").is_file() and (model_dir / "parts" / "body.xml").is_file()
    assert not (model_dir / "notes.txt").exists()
    assert set(p.model_identity["asset_hashes"]) >= {"meshes/part.stl", "parts/body.xml"}
    assert tree_snapshot(src) == before
    shutil.rmtree(src)  # the original is gone; the managed copy still compiles and runs
    assert compile_model(manager.managed_model_path(p)).ok  # type: ignore[arg-type]
    step_model(manager.managed_model_path(p))  # type: ignore[arg-type]


# ------------------------------------------------------------------ compile errors are readable
BROKEN = {
    "unknown_element": ("<mujoco><worldbody><geom type='box' size='1'/></worldbody><bogus/></mujoco>", "robot.xml"),
    "bad_attribute": ("<mujoco><worldbody><geom type='box' size='1' wibble='2'/></worldbody></mujoco>", "robot.xml"),
    "bad_value": ("<mujoco><worldbody><geom type='nonsense' size='1'/></worldbody></mujoco>", "robot.xml"),
    "no_size": ("<mujoco><worldbody><body name='b'><geom type='box'/></body></worldbody></mujoco>", "robot.xml"),
    "urdf_bad_joint": ("<robot name='r'><link name='a'/><joint name='j' type='revolute'><parent link='a'/><child link='zz'/></joint></robot>", "robot.urdf"),
}


@pytest.mark.parametrize("case", sorted(BROKEN))
def test_compile_errors_are_readable_and_no_project_is_created(case: str, manager: ProjectManager, tmp_path: Path) -> None:
    text, name = BROKEN[case]
    src = tmp_path / "broken"
    src.mkdir()
    (src / name).write_text(text)
    before = tree_snapshot(src)
    session, _ = manager.begin_import(str(src / name))
    assert session is not None
    r = session.report
    assert not r.ready_to_simulate and r.compile_result == "failed"
    ci = r.compile_issue
    assert ci is not None and ci.reason and ci.next_step and ci.file == name
    assert "Traceback" not in ci.reason and "mjXml" not in ci.reason, "raw MuJoCo text is secondary detail"
    assert ci.raw_message, "the raw message is kept as secondary detail"
    assert r.stage("compile").status == "failed" and r.stage("inspect").status == "skipped"
    assert not manager.create_from_session(session.import_id).ok
    assert manager.list() == [] and tree_snapshot(src) == before


def test_malformed_xml_is_rejected_before_compile_with_a_readable_reason(manager: ProjectManager, tmp_path: Path) -> None:
    src = tmp_path / "broken_xml"
    src.mkdir()
    (src / "robot.xml").write_text("<mujoco><worldbody><geom type='box' size='1'/></worldbody>")
    session, _ = manager.begin_import(str(src / "robot.xml"))
    assert session is not None
    r = session.report
    assert not r.ready_to_simulate and r.parse_result == "failed" and r.compile_result == "not run"
    issue = r.stage("xml_safety").issues[0]
    assert issue.reason and issue.path == "robot.xml"
    assert manager.list() == []


# ------------------------------------------------------------------ originals untouched
def test_read_only_original_is_imported_without_a_write(manager: ProjectManager, urdf_src: Path) -> None:
    for f in urdf_src.rglob("*"):
        if f.is_file():
            os.chmod(f, 0o444)
            os.utime(f, ns=(1_500_000_000_000_000_000, 1_500_000_000_000_000_000))
    for d in (urdf_src / "urdf_assets", urdf_src):
        os.chmod(d, 0o555)  # any attempt to create or delete a file in the original folders would fail
    try:
        before = tree_snapshot(urdf_src)
        p = import_ready(manager, urdf_src / "robot.urdf")
        assert tree_snapshot(urdf_src) == before
        managed = manager.managed_main_path(p)
        assert managed is not None and managed.is_file()
        assert manager.remove(p.project_id).ok
        assert tree_snapshot(urdf_src) == before
    finally:
        for d in (urdf_src, urdf_src / "urdf_assets"):
            os.chmod(d, 0o755)


# ------------------------------------------------------------------ remove and reopen
def test_reopen_in_a_new_manager_then_remove_keep_then_models_still_replay(
    manager: ProjectManager, urdf_src: Path, data_paths
) -> None:
    p = import_ready(manager, urdf_src / "robot.urdf")
    assert manager.wheel_setup(p.project_id, WheelInputs(**GOOD_WHEELS), store=True).stored
    q = manager.reopen(p.project_id).project
    assert q is not None
    q.incident_ids = ["inc-a"]
    manager._write_project(q)
    fresh = ProjectManager(data_paths)
    opened = fresh.reopen(p.project_id)
    assert opened.ok and opened.integrity == [] and opened.project is not None
    assert opened.project.incident_ids == ["inc-a"] and opened.project.derived_model["present"]
    assert fresh.remove(p.project_id).needs_choice
    done = fresh.remove(p.project_id, "keep")
    assert done.ok and done.kept_models
    assert fresh.list() == []
    kept = fresh.project_dir(p.project_id) / "derived" / "derived.mjcf.xml"
    step_model(kept, 20)
    assert (fresh.project_dir(p.project_id) / "model" / "robot.urdf").is_file()


def test_remove_delete_leaves_no_managed_files(manager: ProjectManager, mjcf_src: Path) -> None:
    p = import_ready(manager, mjcf_src / "robot.xml")
    q = manager.reopen(p.project_id).project
    assert q is not None
    q.incident_ids = ["x"]
    manager._write_project(q)
    assert manager.remove(p.project_id, "delete").ok
    assert not manager.project_dir(p.project_id).exists()
    assert (mjcf_src / "robot.xml").is_file()
