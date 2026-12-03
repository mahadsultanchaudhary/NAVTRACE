"""Run an imported MJCF project (tiny_diffdrive) with the differential-drive profile. Real MuJoCo, real worker and
replay processes. Everything is copied into tmp_path first; originals are checked by bytes and mtime."""
from __future__ import annotations

import json
import time
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from navtrace.app.server import create_app
from navtrace.importer.urdf_actuators import WheelInputs
from navtrace.projects.manager import Project, ProjectManager
from navtrace.projects.run_options import build_project_source, run_option_defaults, validate_run_options
from navtrace.replay.engine import run_replay
from navtrace.sim.run_manager import RunManager
from tests.conftest import GOOD_WHEELS, tree_snapshot

MJCF_WHEELS = {**GOOD_WHEELS, "base_body": "base"}
PORT = 8765
BASE = f"http://127.0.0.1:{PORT}"
H = {"Origin": BASE}


def ready_project(manager: ProjectManager, src: Path) -> Project:
    session, issues = manager.begin_import(str(src / "robot.xml"), str(src))
    assert session is not None and session.report.ready_to_simulate, issues
    created = manager.create_from_session(session.import_id)
    assert created.ok and created.project is not None
    assert manager.wheel_setup(created.project.project_id, WheelInputs(**MJCF_WHEELS), store=True).stored
    opened = manager.reopen(created.project.project_id).project
    assert opened is not None
    return opened


def finish(rm: RunManager) -> None:
    assert rm.wait(180)


def test_defaults_come_from_the_saved_wheel_setup(manager: ProjectManager, mjcf_src: Path) -> None:
    d = run_option_defaults(ready_project(manager, mjcf_src))
    assert d is not None
    assert d["wheel_radius_m"] == 0.05 and d["wheel_separation_m"] == 0.22 and d["max_wheel_speed_rad_s"] == 20.0
    assert d["initial_heading_rad"] == 0.0 and d["waypoints"] and d["max_linear_speed_m_s"] <= 0.4


@pytest.mark.parametrize("body,fields", [
    ({"waypoints": []}, {"waypoints"}),
    ({}, {"waypoints"}),
    ({"waypoints": [[1, "a"]]}, {"waypoints[0].y"}),
    ({"waypoints": [[float("nan"), 1], [1, 2, 3]]}, {"waypoints[0].x", "waypoints[1]"}),
    ({"waypoints": [[True, 1]]}, {"waypoints[0].x"}),
    ({"waypoints": [[1, 1]], "max_linear_speed_m_s": -1, "max_duration_s": 0}, {"max_linear_speed_m_s", "max_duration_s"}),
    ({"waypoints": [[1, 1]], "max_angular_speed_rad_s": "fast"}, {"max_angular_speed_rad_s"}),
    ({"waypoints": [[1e9, 1]]}, {"waypoints[0].x"}),
])
def test_bad_options_are_rejected_with_field_names(manager: ProjectManager, mjcf_src: Path, body: dict, fields: set) -> None:
    defaults = run_option_defaults(ready_project(manager, mjcf_src))
    assert defaults is not None
    clean, issues = validate_run_options(body, defaults)
    assert clean is None and {i["field"] for i in issues} == fields and all(i["reason"] for i in issues)


def test_source_is_resolved_from_the_managed_copy_not_the_original(manager: ProjectManager, mjcf_src: Path) -> None:
    p = ready_project(manager, mjcf_src)
    before = tree_snapshot(mjcf_src)
    src, issues = build_project_source(manager, p.project_id, {"waypoints": [[1.0, 0.0]]})
    assert src is not None, issues
    assert str(mjcf_src) not in json.dumps(src.to_dict())
    assert Path(src.model_path).is_relative_to(manager.project_dir(p.project_id))
    assert src.robot["left_actuator"] == "left_wheel_motor" and src.draw_all_static_geoms
    assert tree_snapshot(mjcf_src) == before


def test_unknown_project_and_unprepared_project_are_refused(manager: ProjectManager, mjcf_src: Path) -> None:
    assert build_project_source(manager, "nope", {"waypoints": [[1, 0]]})[0] is None
    assert build_project_source(manager, 12, {"waypoints": [[1, 0]]})[0] is None
    session, _ = manager.begin_import(str(mjcf_src / "robot.xml"), str(mjcf_src))
    assert session is not None
    p = manager.create_from_session(session.import_id).project
    assert p is not None
    src, issues = build_project_source(manager, p.project_id, {"waypoints": [[1, 0]]})
    assert src is None and issues[0]["code"] == "wheel_setup_missing"


def test_imported_run_completes_and_leaves_the_original_untouched(manager: ProjectManager, mjcf_src: Path, tmp_path: Path) -> None:
    p = ready_project(manager, mjcf_src)
    before = tree_snapshot(mjcf_src)
    src, issues = build_project_source(manager, p.project_id, {"waypoints": [[1.0, 0.0]], "max_duration_s": 30})
    assert src is not None, issues
    rm = RunManager(tmp_path / "inc")
    ok, why = rm.start_source(src, 0.0)
    assert ok, why
    finish(rm)
    snap = rm.snapshot()
    assert snap["status"] == "Completed", snap["error"]
    assert abs(snap["x"] - 1.0) < 0.2 and snap["incident_ids"] == []
    assert any(len(o) >= 4 for o in snap["obstacles"]), "the wall box is drawn as an obstacle outline"
    assert tree_snapshot(mjcf_src) == before


def test_imported_run_times_out_before_a_far_goal(manager: ProjectManager, mjcf_src: Path, tmp_path: Path) -> None:
    p = ready_project(manager, mjcf_src)
    src, _ = build_project_source(manager, p.project_id, {"waypoints": [[-4.0, 0.0]], "max_duration_s": 1.0})
    assert src is not None
    rm = RunManager(tmp_path / "inc")
    assert rm.start_source(src, 0.0)[0]
    finish(rm)
    assert rm.snapshot()["status"] == "Timed Out"


def test_imported_incident_is_captured_with_model_files_and_replays(manager: ProjectManager, mjcf_src: Path, tmp_path: Path) -> None:
    p = ready_project(manager, mjcf_src)
    src, _ = build_project_source(manager, p.project_id, {"waypoints": [[4.0, 0.0]], "max_duration_s": 24})
    assert src is not None
    root = tmp_path / "inc"
    rm = RunManager(root)
    assert rm.start_source(src, 0.0)[0]
    finish(rm)
    snap = rm.snapshot()
    assert snap["status"] == "Timed Out" and len(snap["incident_ids"]) == 1, snap["events"]
    d = root / snap["incident_ids"][0]
    meta = json.loads((d / "incident.json").read_text())
    assert meta["replay_availability"] == "Available" and meta["source"]["kind"] == "project"
    assert "model/robot.xml" in meta["model_files"] and meta["main_model_file"] == "model/robot.xml"
    assert (d / "model" / "model" / "robot.xml").is_file()
    res = run_replay(d)
    assert res["result"] == "Matched", res
    # the replay uses the incident's own copy: remove the project, the replay still runs in a fresh process
    manager.remove(p.project_id, incidents="keep")
    assert run_replay(d)["result"] == "Matched"


def test_missing_stored_asset_makes_replay_unavailable(manager: ProjectManager, mjcf_src: Path, tmp_path: Path) -> None:
    p = ready_project(manager, mjcf_src)
    src, _ = build_project_source(manager, p.project_id, {"waypoints": [[4.0, 0.0]], "max_duration_s": 24})
    assert src is not None
    rm = RunManager(tmp_path / "inc")
    assert rm.start_source(src, 0.0)[0]
    finish(rm)
    d = tmp_path / "inc" / rm.snapshot()["incident_ids"][0]
    (d / "model" / "model" / "robot.xml").write_text("<mujoco/>")
    assert run_replay(d)["result"] == "Replay unavailable"


def test_model_without_floor_ends_failed_with_a_readable_error(manager: ProjectManager, mjcf_src: Path, tmp_path: Path) -> None:
    f = mjcf_src / "robot.xml"
    f.write_text("\n".join(line for line in f.read_text().splitlines() if 'name="floor"' not in line))
    p = ready_project(manager, mjcf_src)
    src, _ = build_project_source(manager, p.project_id, {"waypoints": [[1.0, 0.0]]})
    assert src is not None
    rm = RunManager(tmp_path / "inc")
    assert rm.start_source(src, 0.0)[0]
    finish(rm)
    snap = rm.snapshot()
    assert snap["status"] == "Failed" and "fell" in snap["error"]


def test_run_through_the_api_validates_and_starts(tmp_path: Path, mjcf_src: Path) -> None:
    client = TestClient(create_app(port=PORT, data_root=tmp_path / "data"), base_url=BASE)
    pre = client.post("/api/imports/preflight", json={"main_file": str(mjcf_src / "robot.xml"), "source_dir": str(mjcf_src)}, headers=H).json()
    pid = client.post(f"/api/imports/{pre['import_id']}/create", json={}, headers=H).json()["project"]["project_id"]
    wheel = {"left_joint": "left_wheel_joint", "right_joint": "right_wheel_joint", "wheel_radius_m": 0.05,
             "wheel_separation_m": 0.22, "ctrl_min": -20.0, "ctrl_max": 20.0, "base_body": "base"}
    before = tree_snapshot(mjcf_src)
    assert client.get(f"/api/projects/{pid}/run-options").json()["can_run"] is False
    r = client.post("/api/runs", json={"project_id": pid, "speed": "as fast as possible", "options": {"waypoints": [[1, 0]]}}, headers=H)
    assert r.status_code == 400 and r.json()["issues"][0]["field"] == "project_id"
    w = client.post(f"/api/projects/{pid}/wheels/apply", json={**wheel, "confirmed": True}, headers=H)
    assert w.status_code == 200 and w.json().get("stored"), w.text
    opts = client.get(f"/api/projects/{pid}/run-options").json()
    assert opts["can_run"] and opts["defaults"]["wheel_radius_m"] == 0.05
    bad = client.post("/api/runs", json={"project_id": pid, "speed": "5x", "options": {"waypoints": [[1, "x"], []]}}, headers=H)
    assert bad.status_code == 400
    assert {i["field"] for i in bad.json()["issues"]} == {"waypoints[0].y", "waypoints[1]"}
    assert client.post("/api/runs", json={"project_id": "../x", "speed": "5x", "options": {}}, headers=H).status_code == 400
    ok = client.post("/api/runs", json={"project_id": pid, "speed": "as fast as possible", "options": {"waypoints": [[1, 0]], "max_duration_s": 20}}, headers=H)
    assert ok.status_code == 201 and ok.json()["run"]["source_kind"] == "project"
    for _ in range(600):
        run = client.get("/api/runs/current").json()["run"]
        if run["status"] not in ("Running", "Capturing incident", "Paused"):
            break
        time.sleep(0.1)
    assert run["status"] == "Completed", run["error"]
    assert tree_snapshot(mjcf_src) == before


@pytest.mark.parametrize("name,ok", [("model/robot.xml", True), ("derived/meshes/a.stl", True), ("../x.xml", False),
                                     ("/etc/passwd", False), ("a//b.xml", False), ("a\\b.xml", False), ("", False)])
def test_stored_model_names_must_be_plain_relative_paths(name: str, ok: bool) -> None:
    from navtrace.incidents.store import is_safe_model_name
    assert is_safe_model_name(name) is ok
