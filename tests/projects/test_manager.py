"""Task 9.16: Project_Manager and managed storage (Requirements 6.1 to 6.6, 28.9 to 28.12).

Evidence covers the tiny fixtures and small variants only. Every test uses tmp_path; the real
data directory is never touched. Originals are checked by content, permissions and mtime.
"""
from __future__ import annotations

import json
import re
import os
import shutil
from pathlib import Path

import pytest

from navtrace.core.hashing import sha256_file
from navtrace.importer.compile import compile_model
from navtrace.importer.limits import ImportLimits
from navtrace.importer.urdf_actuators import WheelInputs
from navtrace.projects import manager as mgr
from navtrace.projects.manager import (
    DEFAULT_INCIDENT_CHOICE,
    Project,
    ProjectManager,
    resolve_import_selection,
)
from tests.conftest import GOOD_WHEELS, tree_snapshot


def do_import(m: ProjectManager, main: Path, source_dir: Path | None = None, name: str | None = None) -> Project:
    session, issues = m.begin_import(str(main), str(source_dir) if source_dir else None)
    assert session is not None, issues
    assert session.report.ready_to_simulate, [i.reason for i in session.report.issues]
    res = m.create_from_session(session.import_id, name)
    assert res.ok and res.project is not None, res.issues
    return res.project


def add_incidents(m: ProjectManager, project: Project, ids: list[str]) -> None:
    project.incident_ids = ids
    m._write_project(project)  # the Incident store arrives in a later batch


# ------------------------------------------------------------------ import selection
def test_selection_accepts_file_in_its_own_folder(mjcf_src: Path) -> None:
    sel, issue = resolve_import_selection(str(mjcf_src / "robot.xml"))
    assert issue is None and sel is not None
    assert sel.main_file == (mjcf_src / "robot.xml").resolve() and sel.source_dir == mjcf_src.resolve()


@pytest.mark.parametrize("bad", [None, 5, "", "   ", "robot.xml", "./robot.xml", "a\x00b", ["/x"]])
def test_selection_rejects_non_absolute_or_malformed(bad: object) -> None:
    sel, issue = resolve_import_selection(bad)
    assert sel is None and issue is not None and issue.field == "main_file"


def test_selection_rejects_missing_file_and_directory(mjcf_src: Path) -> None:
    assert resolve_import_selection(str(mjcf_src / "nope.xml"))[1].code == "selection_not_file"  # type: ignore[union-attr]
    assert resolve_import_selection(str(mjcf_src))[1].code == "selection_not_file"  # type: ignore[union-attr]


def test_selection_rejects_file_outside_chosen_folder(tmp_path: Path, mjcf_src: Path) -> None:
    other = tmp_path / "other"
    other.mkdir()
    sel, issue = resolve_import_selection(str(mjcf_src / "robot.xml"), str(other))
    assert sel is None and issue is not None and issue.code == "selection_outside_folder"


def test_selection_rejects_dotdot_that_leaves_the_folder(tmp_path: Path, mjcf_src: Path) -> None:
    sub = mjcf_src / "sub"
    sub.mkdir()
    sneaky = f"{sub}/../../user_mjcf/robot.xml"  # resolves back inside mjcf_src: allowed
    assert resolve_import_selection(sneaky, str(mjcf_src))[1] is None
    outside = tmp_path / "secret.xml"
    outside.write_text("<mujoco/>")
    assert resolve_import_selection(f"{sub}/../../secret.xml", str(sub))[1].code == "selection_outside_folder"  # type: ignore[union-attr]


def test_selection_rejects_symlinked_file_pointing_outside(tmp_path: Path, mjcf_src: Path) -> None:
    outside = tmp_path / "elsewhere"
    outside.mkdir()
    (outside / "real.xml").write_text("<mujoco/>")
    link = mjcf_src / "link.xml"
    link.symlink_to(outside / "real.xml")
    for chosen in (None, str(mjcf_src)):  # with and without an explicit folder
        sel, issue = resolve_import_selection(str(link), chosen)
        assert sel is None and issue is not None and issue.code == "selection_outside_folder"


def test_selection_rejects_filesystem_root_and_managed_storage(tmp_path: Path, mjcf_src: Path, data_paths) -> None:
    assert resolve_import_selection(str(mjcf_src / "robot.xml"), "/")[1].code == "selection_folder_too_broad"  # type: ignore[union-attr]
    data_paths.data_root.mkdir()
    (data_paths.data_root / "m.xml").write_text("<mujoco/>")
    issue = resolve_import_selection(str(data_paths.data_root / "m.xml"), None, data_paths.data_root)[1]
    assert issue is not None and issue.code == "selection_in_managed_storage"
    issue = resolve_import_selection(str(data_paths.data_root / "m.xml"), str(tmp_path), data_paths.data_root)[1]
    assert issue is not None and issue.code == "selection_in_managed_storage"


# ------------------------------------------------------------------ examples (6.1)
def test_create_from_each_example(manager: ProjectManager) -> None:
    for ex in ("nominal", "robust", "incident"):
        res = manager.create_from_example(ex)
        assert res.ok and res.project is not None
        p = res.project
        assert p.source["kind"] == "builtin" and p.source["example_id"] == ex
        assert p.model_identity["model_hash"].startswith("sha256:")
        assert p.import_status == "not_imported"
    assert {s.source_kind for s in manager.list()} == {"builtin"}
    assert len(manager.list()) == 3


def test_unknown_example_is_a_result_not_an_exception(manager: ProjectManager) -> None:
    res = manager.create_from_example("../../etc/passwd")
    assert not res.ok and res.issues[0].code == "unknown_example"
    assert not manager.paths.projects_dir.exists()


# ------------------------------------------------------------------ import (6.2, 28.9 to 28.11)
@pytest.mark.parametrize("kind", ["mjcf", "urdf"])
def test_import_copies_files_and_leaves_originals_unchanged(
    kind: str, manager: ProjectManager, mjcf_src: Path, urdf_src: Path
) -> None:
    src, main = (mjcf_src, "robot.xml") if kind == "mjcf" else (urdf_src, "robot.urdf")
    os.chmod(src / main, 0o640)
    os.utime(src / main, ns=(1_600_000_000_000_000_000, 1_600_000_000_000_000_000))
    before = tree_snapshot(src)
    p = do_import(manager, src / main)
    assert tree_snapshot(src) == before  # content, mode and mtime
    pdir = manager.project_dir(p.project_id)
    managed = pdir / p.source["main_model_file"]
    assert managed.is_file() and managed != src / main
    assert not (managed.samefile(src / main))
    assert sha256_file(managed) == p.model_identity["model_hash"] == sha256_file(src / main)
    for rel, h in p.model_identity["asset_hashes"].items():
        assert sha256_file(pdir / "model" / rel) == h == sha256_file(src / rel)
    if kind == "urdf":
        assert "urdf_assets/chassis_visual.stl" in p.model_identity["asset_hashes"]
    assert p.import_status == "ready" and p.source["format"] == kind.upper()
    assert p.model_identity["model_name"]
    assert "passive" in p.supported_features["control_profiles"]
    assert not any((manager.paths.data_root / "staging").glob("*")), "staging is cleaned after create"


def test_managed_copy_is_used_after_original_is_changed_moved_or_deleted(manager: ProjectManager, mjcf_src: Path, tmp_path: Path) -> None:
    p = do_import(manager, mjcf_src / "robot.xml")
    moved = tmp_path / "moved_away"
    mjcf_src.rename(moved)
    opened = manager.reopen(p.project_id)
    assert opened.ok and opened.integrity == []
    path = manager.managed_model_path(opened.project)  # type: ignore[arg-type]
    assert path is not None and manager.paths.projects_dir in path.parents
    assert compile_model(path).ok
    shutil.rmtree(moved)
    assert manager.reopen(p.project_id).integrity == []
    assert compile_model(path).ok


def test_original_path_is_display_only(manager: ProjectManager, mjcf_src: Path) -> None:
    p = do_import(manager, mjcf_src / "robot.xml")
    assert p.source["original_path"] == str((mjcf_src / "robot.xml").resolve())
    assert manager.managed_model_path(p) != Path(p.source["original_path"])


def test_import_not_allowed_when_not_ready(manager: ProjectManager, mjcf_src: Path) -> None:
    tight = ImportLimits(max_bodies=1)  # compile passes, then the body limit fails
    m = ProjectManager(manager.paths, limits=tight)
    session, _ = m.begin_import(str(mjcf_src / "robot.xml"))
    assert session is not None and not session.report.ready_to_simulate
    assert session.staging_dir.exists(), "staged files exist, so only the ready check stops the import"
    res = m.create_from_session(session.import_id)
    assert not res.ok and res.issues[0].code == "not_ready" and res.project is None
    assert m.list() == [] and not m.paths.projects_dir.exists()


def test_import_not_allowed_when_a_stage_failed_even_with_staged_files(manager: ProjectManager, mjcf_src: Path) -> None:
    session, _ = manager.begin_import(str(mjcf_src / "robot.xml"))
    assert session is not None and session.report.ready_to_simulate
    session.report.stage("limits").status = "failed"
    res = manager.create_from_import(session.report, session.staging_dir)
    assert not res.ok and res.issues[0].code == "not_ready"
    assert manager.list() == []


def test_rejected_model_creates_no_project_and_no_staging(manager: ProjectManager, mjcf_src: Path) -> None:
    (mjcf_src / "robot.xml").write_text("<!DOCTYPE x [<!ENTITY a 'b'>]><mujoco/>")
    before = tree_snapshot(mjcf_src)
    session, _ = manager.begin_import(str(mjcf_src / "robot.xml"))
    assert session is not None and not session.report.ready_to_simulate
    assert not manager.create_from_session(session.import_id).ok
    assert tree_snapshot(mjcf_src) == before
    assert manager.list() == []


def test_create_from_import_refuses_staged_file_outside_staging(manager: ProjectManager, mjcf_src: Path, tmp_path: Path) -> None:
    session, _ = manager.begin_import(str(mjcf_src / "robot.xml"))
    assert session is not None
    session.report.staged_files.append("../../user_mjcf/robot.xml")
    res = manager.create_from_import(session.report, session.staging_dir)
    assert not res.ok and res.issues[0].code == "staged_invalid"
    assert manager.list() == []
    assert not any(manager.paths.projects_dir.glob("*")) if manager.paths.projects_dir.exists() else True


def test_import_compile_error_is_readable_and_creates_nothing(manager: ProjectManager, mjcf_src: Path) -> None:
    (mjcf_src / "robot.xml").write_text("<mujoco><worldbody><geom type='box' size='1'/></worldbody><bogus/></mujoco>")
    session, _ = manager.begin_import(str(mjcf_src / "robot.xml"))
    assert session is not None
    r = session.report
    assert not r.ready_to_simulate and r.compile_issue is not None
    assert r.compile_issue.next_step and r.compile_issue.file
    assert manager.list() == []


def test_unknown_or_malformed_import_id(manager: ProjectManager) -> None:
    for bad in ("nope", "../x", "A" * 32, ""):
        assert manager.get_session(bad) is None
        assert manager.create_from_session(bad).issues[0].code == "import_not_found"
        assert manager.discard_import(bad) is False


def test_discard_import_removes_staging_only(manager: ProjectManager, mjcf_src: Path) -> None:
    before = tree_snapshot(mjcf_src)
    session, _ = manager.begin_import(str(mjcf_src / "robot.xml"))
    assert session is not None and session.staging_dir.exists()
    assert manager.discard_import(session.import_id)
    assert not session.staging_dir.exists() and tree_snapshot(mjcf_src) == before


# ------------------------------------------------------------------ list and reopen (6.3, 6.4)
def test_list_shows_name_identity_status_and_features(manager: ProjectManager, mjcf_src: Path) -> None:
    p = do_import(manager, mjcf_src / "robot.xml", name="My robot")
    (s,) = manager.list()
    assert s.name == "My robot" and s.model_name == p.model_identity["model_name"]
    assert s.model_hash.startswith("sha256:") and s.import_status == "ready"
    assert "passive" in s.control_profiles and s.detectors


def test_reopen_loads_saved_state(manager: ProjectManager, mjcf_src: Path) -> None:
    p = do_import(manager, mjcf_src / "robot.xml")
    add_incidents(manager, p, ["inc-1", "inc-2"])
    fresh = ProjectManager(manager.paths)  # a new process: nothing in memory
    opened = fresh.reopen(p.project_id)
    assert opened.ok and opened.project is not None
    assert opened.project.incident_ids == ["inc-1", "inc-2"]
    assert opened.project.import_status == "ready" and opened.integrity == []


def test_reopen_reports_changed_and_missing_managed_files(manager: ProjectManager, urdf_src: Path) -> None:
    p = do_import(manager, urdf_src / "robot.urdf")
    pdir = manager.project_dir(p.project_id)
    (pdir / "model" / "urdf_assets" / "chassis_visual.stl").unlink()
    (pdir / "model" / "robot.urdf").write_text("<robot name='x'/>")
    codes = sorted(i.code for i in manager.reopen(p.project_id).integrity)
    assert codes == ["managed_file_changed", "managed_file_missing"]


def test_reopen_and_list_handle_bad_ids_and_damaged_records(manager: ProjectManager, mjcf_src: Path) -> None:
    p = do_import(manager, mjcf_src / "robot.xml")
    for bad in ("../" + p.project_id, "x", "", "G" * 32, p.project_id.upper()):
        assert manager.reopen(bad).issues[0].code == "project_id_invalid"
        assert manager.remove(bad).issues[0].code == "project_id_invalid"
    assert manager.reopen("0" * 32).issues[0].code == "project_not_found"
    (manager.project_dir(p.project_id) / "project.json").write_text("{not json")
    assert manager.reopen(p.project_id).issues[0].code == "project_unreadable"
    (s,) = manager.list()
    assert not s.readable and s.problem
    assert not manager.remove(p.project_id).ok, "an unreadable record is not removed silently"


def test_record_matches_design_schema(manager: ProjectManager, mjcf_src: Path) -> None:
    p = do_import(manager, mjcf_src / "robot.xml")
    data = json.loads((manager.project_dir(p.project_id) / "project.json").read_text())
    for key in ("schema_version", "project_id", "name", "source", "model_identity", "derived_model",
                "control_profile", "import_status", "supported_features", "mujoco_version", "incident_ids"):
        assert key in data
    assert data["schema_version"] == 2


# ------------------------------------------------------------------ remove (6.5, 6.6, 28.12)
def test_default_incident_choice_is_keep() -> None:
    assert DEFAULT_INCIDENT_CHOICE == "keep"


def test_remove_without_incidents_deletes_record_and_not_originals(manager: ProjectManager, mjcf_src: Path) -> None:
    p = do_import(manager, mjcf_src / "robot.xml")
    before = tree_snapshot(mjcf_src)
    res = manager.remove(p.project_id)
    assert res.ok and not res.needs_choice
    assert not manager.project_dir(p.project_id).exists() and manager.list() == []
    assert tree_snapshot(mjcf_src) == before


def test_remove_with_incidents_requires_a_choice(manager: ProjectManager, mjcf_src: Path) -> None:
    p = do_import(manager, mjcf_src / "robot.xml")
    add_incidents(manager, p, ["a"])
    res = manager.remove(p.project_id)
    assert not res.ok and res.needs_choice and res.incident_count == 1 and res.default_choice == "keep"
    assert manager.reopen(p.project_id).ok, "nothing was removed"
    assert manager.remove(p.project_id, "maybe").issues[0].code == "choice_invalid"
    assert manager.reopen(p.project_id).ok


def test_remove_keep_retains_managed_models_for_incidents(manager: ProjectManager, urdf_src: Path) -> None:
    p = do_import(manager, urdf_src / "robot.urdf")
    assert manager.wheel_setup(p.project_id, WheelInputs(**GOOD_WHEELS), store=True).stored
    p = manager.reopen(p.project_id).project  # type: ignore[assignment]
    add_incidents(manager, p, ["a", "b"])
    before = tree_snapshot(urdf_src)
    res = manager.remove(p.project_id, "keep")
    assert res.ok and res.kept_models and res.incident_count == 2
    pdir = manager.project_dir(p.project_id)
    assert not (pdir / "project.json").exists()
    assert manager.list() == [] and manager.reopen(p.project_id).issues[0].code == "project_not_found"
    assert (pdir / "model" / "robot.urdf").is_file()
    assert (pdir / "model" / "urdf_assets" / "chassis_visual.stl").is_file()
    assert compile_model(pdir / "derived" / "derived.mjcf.xml").ok, "derived model still replays"
    retained = json.loads((pdir / "retained.json").read_text())
    assert retained["incident_ids"] == ["a", "b"]
    assert tree_snapshot(urdf_src) == before


def test_remove_delete_removes_models_and_incident_folders(manager: ProjectManager, mjcf_src: Path) -> None:
    p = do_import(manager, mjcf_src / "robot.xml")
    add_incidents(manager, p, ["inc1", "../escape"])
    inc = manager.paths.incidents_dir / "inc1"
    inc.mkdir(parents=True)
    (inc / "incident.json").write_text("{}")
    bystander = manager.paths.incidents_dir / "other"
    bystander.mkdir()
    victim = manager.paths.data_root / "escape"  # what "../escape" would reach from incidents/
    victim.mkdir()
    res = manager.remove(p.project_id, "delete")
    assert res.ok and not res.kept_models
    assert not manager.project_dir(p.project_id).exists() and not inc.exists()
    assert bystander.exists() and victim.exists(), "unrelated folders survive; ids with '/' or '..' are ignored"


def test_remove_never_follows_a_symlink_out_of_storage(manager: ProjectManager, mjcf_src: Path, tmp_path: Path) -> None:
    p = do_import(manager, mjcf_src / "robot.xml")
    precious = tmp_path / "precious"
    precious.mkdir()
    (precious / "keep.txt").write_text("x")
    (manager.project_dir(p.project_id) / "model" / "link").symlink_to(precious)
    assert manager.remove(p.project_id).ok
    assert (precious / "keep.txt").read_text() == "x"


def test_remove_example_project_with_incidents_keep(manager: ProjectManager) -> None:
    p = manager.create_from_example("nominal").project
    assert p is not None
    add_incidents(manager, p, ["x"])
    assert manager.remove(p.project_id, "keep").ok
    assert manager.list() == []


# ------------------------------------------------------------------ URDF wheel setup (33)
def test_wheel_setup_offers_passive_only_until_validated(manager: ProjectManager, urdf_src: Path) -> None:
    p = do_import(manager, urdf_src / "robot.urdf")
    assert p.supported_features["control_profiles"] == ["passive"]
    assert p.derived_model["present"] is False
    info = manager.inspect_project(p.project_id)
    assert info and info["compile_ok"] and info["supported_subset"] == "two driven wheels about the base y axis"
    assert info["summary"]["suggested_pair"] and info["summary"]["suggested_pair"] is not None


def test_wheel_validate_writes_nothing_and_apply_stores_derived(manager: ProjectManager, urdf_src: Path) -> None:
    p = do_import(manager, urdf_src / "robot.urdf")
    pdir = manager.project_dir(p.project_id)
    managed_before = tree_snapshot(pdir / "model")
    dry = manager.wheel_setup(p.project_id, WheelInputs(**GOOD_WHEELS), store=False)
    assert dry.ok and dry.start_enabled and not dry.stored
    assert "differential_drive" in dry.profiles_offered
    assert not (pdir / "derived").exists()
    assert manager.reopen(p.project_id).project.derived_model["present"] is False  # type: ignore[union-attr]
    done = manager.wheel_setup(p.project_id, WheelInputs(**GOOD_WHEELS), store=True)
    assert done.ok and done.stored
    assert tree_snapshot(pdir / "model") == managed_before, "managed URDF copy is never modified"
    opened = manager.reopen(p.project_id)
    assert opened.integrity == []
    q = opened.project
    assert q is not None and q.derived_model["present"] and q.derived_model["confirmed_left_joint"] == "left_wheel_joint"
    assert q.derived_model["actuator_limits"]["ctrl_max"] == 20.0
    assert len(q.derived_model["injected_actuators"]) == 2
    assert "differential_drive" in q.supported_features["control_profiles"]
    path = manager.managed_model_path(q)
    assert path is not None and path.name == "derived.mjcf.xml" and compile_model(path).ok
    again = manager.wheel_setup(p.project_id, WheelInputs(**{**GOOD_WHEELS, "wheel_radius_m": 0.06}), store=True)
    assert again.stored, "applying again replaces the derived model"
    assert not (pdir / "derived.new").exists()


def test_wheel_failure_keeps_passive_only_and_stores_nothing(manager: ProjectManager, urdf_src: Path) -> None:
    p = do_import(manager, urdf_src / "robot.urdf")
    bad = manager.wheel_setup(p.project_id, WheelInputs(**{**GOOD_WHEELS, "kv": 50.0}), store=True)
    assert not bad.ok and not bad.stored and bad.profiles_offered == ["passive"] and bad.error
    missing = manager.wheel_setup(p.project_id, WheelInputs(**{**GOOD_WHEELS, "wheel_radius_m": None}), store=True)
    assert not missing.ok and missing.profiles_offered == ["passive"]
    assert not (manager.project_dir(p.project_id) / "derived").exists()
    q = manager.reopen(p.project_id).project
    assert q is not None and q.supported_features["control_profiles"] == ["passive"] and not q.derived_model["present"]


def test_wheel_setup_not_for_examples(manager: ProjectManager) -> None:
    ex = manager.create_from_example("nominal").project
    assert ex is not None
    r = manager.wheel_setup(ex.project_id, WheelInputs(**GOOD_WHEELS), True)
    assert not r.ok and r.issues[0].code == "wheel_setup_not_applicable"


def test_wheel_setup_refuses_when_managed_copy_changed(manager: ProjectManager, urdf_src: Path) -> None:
    p = do_import(manager, urdf_src / "robot.urdf")
    f = manager.project_dir(p.project_id) / "model" / "robot.urdf"
    f.write_text(f.read_text() + "\n<!-- edited -->")
    r = manager.wheel_setup(p.project_id, WheelInputs(**GOOD_WHEELS), store=True)
    assert not r.ok and r.issues[0].code == "managed_file_changed"


def test_wording_never_claims_sandboxed_isolated_or_secure() -> None:
    text = Path(mgr.__file__).read_text(encoding="utf-8").lower()
    for word in ("sandboxed", "isolated", "secure"):
        assert word not in text


# ------------------------------------------------------------------ MJCF wheel confirmation (Requirement 11.4)
MJCF_WHEELS = {**GOOD_WHEELS, "base_body": "base"}  # the MJCF fixture names its base body "base"
ACTUATORS = re.compile(r"\s*<actuator>.*?</actuator>", re.S)


def mjcf_variant(src: Path, edit) -> Path:
    f = src / "robot.xml"
    f.write_text(edit(f.read_text()))
    return f


def mjcf_setup(manager: ProjectManager, src: Path, store: bool = False, **over: object):
    p = do_import(manager, src / "robot.xml")
    return p, manager.wheel_setup(p.project_id, WheelInputs(**{**MJCF_WHEELS, **over}), store=store)


def codes(r) -> list[str]:
    return [i.code for i in r.issues]


def test_native_mjcf_is_offered_differential_drive_only_after_confirmation(manager: ProjectManager, mjcf_src: Path) -> None:
    p = do_import(manager, mjcf_src / "robot.xml")
    assert "differential_drive" not in p.supported_features["control_profiles"]  # withheld until confirmed
    dry = manager.wheel_setup(p.project_id, WheelInputs(**MJCF_WHEELS), store=False)
    assert dry.ok and not dry.stored and "differential_drive" in dry.profiles_offered
    assert "differential_drive" not in manager.reopen(p.project_id).project.supported_features["control_profiles"]  # type: ignore[union-attr]


def test_native_mjcf_apply_records_confirmation_without_injection(manager: ProjectManager, mjcf_src: Path) -> None:
    p = do_import(manager, mjcf_src / "robot.xml")
    pdir = manager.project_dir(p.project_id)
    managed_before = tree_snapshot(pdir / "model")
    before = tree_snapshot(mjcf_src)
    r = manager.wheel_setup(p.project_id, WheelInputs(**{**MJCF_WHEELS, "ctrl_min": -1.0, "ctrl_max": 1.0, "kv": 99.0}), store=True)
    assert r.ok and r.stored
    assert tree_snapshot(pdir / "model") == managed_before and tree_snapshot(mjcf_src) == before
    assert not (pdir / "derived").exists() and not (pdir / "derived.new").exists(), "no derived model for MJCF"
    q = manager.reopen(p.project_id).project
    assert q is not None and q.derived_model["present"] is False and q.derived_model["injected_actuators"] == []
    assert q.derived_model["native_actuators_used"] is True
    assert q.derived_model["confirmed_left_joint"] == "left_wheel_joint" and q.derived_model["confirmed_right_joint"] == "right_wheel_joint"
    assert q.derived_model["wheel_radius_m"] == 0.05 and q.derived_model["wheel_separation_m"] == 0.22
    assert q.derived_model["base_body"] == "base"
    assert q.derived_model["actuator_limits"]["ctrl_min"] == -20.0 and q.derived_model["actuator_limits"]["ctrl_max"] == 20.0, \
        "limits come from the MJCF actuators, not from the browser"
    assert sorted(q.derived_model["native_actuators"]) == ["left_wheel_motor", "right_wheel_motor"]
    profiles = q.supported_features["control_profiles"]
    assert "differential_drive" in profiles and "passive" in profiles and "actuator_test" in profiles
    assert manager.managed_model_path(q) == manager.managed_main_path(q) and manager.reopen(p.project_id).integrity == []
    assert compile_model(manager.managed_model_path(q)).ok  # type: ignore[arg-type]


@pytest.mark.parametrize("over,code,field", [
    ({"right_joint": "left_wheel_joint"}, "gate_same_joint", "right_joint"),
    ({"left_joint": "base_free"}, "gate_joint_not_hinge", "left_joint"),
    ({"left_joint": "nope"}, "gate_joint_missing", "left_joint"),
    ({"base_body": "nope"}, "gate_base_missing", "base_body"),
    ({"left_joint": "right_wheel_joint", "right_joint": "left_wheel_joint"}, "gate_sides_swapped", "left_joint"),
    ({"wheel_radius_m": None}, "field_required", "wheel_radius_m"),
    ({"wheel_radius_m": 0}, "field_invalid", "wheel_radius_m"),
    ({"wheel_separation_m": None}, "field_required", "wheel_separation_m"),
    ({"wheel_separation_m": -0.2}, "field_invalid", "wheel_separation_m"),
    ({"wheel_radius_m": "0.05"}, "field_invalid", "wheel_radius_m"),
    ({"base_body": None}, "field_required", "base_body"),
])
def test_native_mjcf_gate_and_inputs_reject_and_store_nothing(manager: ProjectManager, mjcf_src: Path, over: dict, code: str, field: str) -> None:
    p, r = mjcf_setup(manager, mjcf_src, store=True, **over)
    assert not r.ok and not r.stored and not r.start_enabled
    assert code in codes(r) and any(i.field == field and i.code == code for i in r.issues), codes(r)
    assert "differential_drive" not in r.profiles_offered
    q = manager.reopen(p.project_id).project
    assert q is not None and not q.derived_model["confirmed_left_joint"]
    assert "differential_drive" not in q.supported_features["control_profiles"]


def test_native_mjcf_without_actuators_names_what_is_missing_and_never_injects(manager: ProjectManager, mjcf_src: Path) -> None:
    mjcf_variant(mjcf_src, lambda t: ACTUATORS.sub("", t))
    p, r = mjcf_setup(manager, mjcf_src, store=True)
    assert not r.ok and "gate_not_urdf" in codes(r) and not r.stored
    text = " ".join(i.reason for i in r.issues)
    assert "left_wheel_joint" in text and "right_wheel_joint" in text and "no joint actuators" in text
    assert "wheel actuators to URDF models only" in text
    assert compile_model(manager.managed_main_path(p)).model.nu == 0, "nothing was added"  # type: ignore[arg-type,union-attr]
    assert not (manager.project_dir(p.project_id) / "derived").exists()


def test_native_actuators_that_drive_other_joints_are_named(manager: ProjectManager, mjcf_src: Path) -> None:
    def edit(t: str) -> str:
        t = t.replace('<body name="left_wheel"', '<body name="aux1" pos="0 0.05 0.1"><joint name="aux_l" axis="0 1 0"/><geom size="0.01"/></body>\n      <body name="left_wheel"', 1)
        t = t.replace('<body name="right_wheel"', '<body name="aux2" pos="0 -0.05 0.1"><joint name="aux_r" axis="0 1 0"/><geom size="0.01"/></body>\n      <body name="right_wheel"', 1)
        return t.replace('joint="left_wheel_joint" kv', 'joint="aux_l" kv').replace('joint="right_wheel_joint" kv', 'joint="aux_r" kv')
    mjcf_variant(mjcf_src, edit)
    p, r = mjcf_setup(manager, mjcf_src, store=True)
    assert not r.ok and codes(r) == ["gate_not_urdf"], codes(r)
    reason = r.issues[0].reason
    assert "aux_l" in reason and "aux_r" in reason and "left_wheel_joint" in reason and "Confirm the joints those actuators drive" in reason
    assert "no wheel actuators" not in reason.lower()
    ok = manager.wheel_setup(p.project_id, WheelInputs(**{**MJCF_WHEELS, "left_joint": "aux_l", "right_joint": "aux_r", "wheel_radius_m": 0.01, "wheel_separation_m": 0.1}), store=False)
    assert ok.ok, codes(ok)  # confirming the joints the actuators drive passes the same gate


def test_native_mjcf_one_actuated_wheel_torque_motors_and_missing_ctrlrange(manager: ProjectManager, mjcf_src: Path, tmp_path: Path) -> None:
    text = (mjcf_src / "robot.xml").read_text()
    cases = {
        "gate_mixed_actuators": re.sub(r'\s*<velocity name="right_wheel_motor"[^>]*/>', "", text),
        "gate_native_not_velocity": re.sub(r"<velocity ([^>]*?) kv=\"2\"", r"<motor \1", text),
        "native_ctrlrange_missing": text.replace(' ctrlrange="-20 20"', ""),
    }
    for want, variant in cases.items():
        d = tmp_path / f"v_{want}"
        d.mkdir()
        (d / "robot.xml").write_text(variant)
        m = ProjectManager(manager.paths)
        _, r = mjcf_setup(m, d, store=True)
        assert not r.ok and not r.stored and want in codes(r), (want, codes(r))
        if want == "native_ctrlrange_missing":
            assert "ctrlrange" in r.issues[0].reason and "left_wheel_motor" in r.issues[0].reason


def test_native_mjcf_non_lateral_axis_is_withheld(manager: ProjectManager, mjcf_src: Path) -> None:
    mjcf_variant(mjcf_src, lambda t: t.replace('name="left_wheel_joint" type="hinge" axis="0 1 0"', 'name="left_wheel_joint" type="hinge" axis="1 0 0"'))
    _, r = mjcf_setup(manager, mjcf_src, store=True)
    assert not r.ok and "gate_axis_not_lateral" in codes(r)


def test_mjcf_injection_is_refused_even_if_the_gate_were_wrong(manager: ProjectManager, mjcf_src: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    real = mgr.build_actuated_model

    def fake(path, inp, model_dir=None):
        r = real(path, inp, model_dir)
        r.actuators_added, r.native_actuators_used = True, False
        return r

    monkeypatch.setattr(mgr, "build_actuated_model", fake)
    p, r = mjcf_setup(manager, mjcf_src, store=True)
    assert not r.ok and codes(r) == ["mjcf_injection_refused"] and not r.stored
    assert manager.reopen(p.project_id).project.derived_model["confirmed_left_joint"] is None  # type: ignore[union-attr]


# ------------------------------------------------------------------ plausibility check (warning plus second confirmation)
ABSURD = {"wheel_radius_m": 5.0, "wheel_separation_m": 6.0}


@pytest.mark.parametrize("kind", ["mjcf", "urdf"])
def test_implausible_values_need_a_second_confirmation_and_save_nothing(kind: str, manager: ProjectManager, mjcf_src: Path, urdf_src: Path) -> None:
    src, main, base = (mjcf_src, "robot.xml", "base") if kind == "mjcf" else (urdf_src, "robot.urdf", "base_link")
    p = do_import(manager, src / main)
    before = manager.reopen(p.project_id).project.supported_features["control_profiles"]  # type: ignore[union-attr]
    inputs = WheelInputs(**{**GOOD_WHEELS, "base_body": base, **ABSURD})
    r = manager.wheel_setup(p.project_id, inputs, store=True)
    assert not r.ok and r.needs_second_confirmation and not r.stored and not r.start_enabled
    assert r.profiles_offered == ["passive"] and r.error and "Use my values anyway" in r.error
    assert r.saved_profiles == before, "nothing was saved"
    pl = r.plausibility
    assert pl is not None and pl["accepted_anyway"] is False
    assert {w["field"] for w in pl["warnings"]} == {"wheel_radius_m", "wheel_separation_m"}
    assert all(w["measured"] > 0 and "verified" not in w["message"].lower() for w in pl["warnings"])
    q = manager.reopen(p.project_id).project
    assert q is not None and not q.derived_model["confirmed_left_joint"]
    assert not (manager.project_dir(p.project_id) / "derived").exists()


@pytest.mark.parametrize("kind", ["mjcf", "urdf"])
def test_use_my_values_anyway_saves_and_records_the_warnings(kind: str, manager: ProjectManager, mjcf_src: Path, urdf_src: Path) -> None:
    src, main, base = (mjcf_src, "robot.xml", "base") if kind == "mjcf" else (urdf_src, "robot.urdf", "base_link")
    p = do_import(manager, src / main)
    inputs = WheelInputs(**{**GOOD_WHEELS, "base_body": base, **ABSURD})
    dry = manager.wheel_setup(p.project_id, inputs, store=False, use_my_values_anyway=True)
    assert dry.ok and not dry.needs_second_confirmation and dry.plausibility and dry.plausibility["accepted_anyway"] is True
    done = manager.wheel_setup(p.project_id, WheelInputs(**{**GOOD_WHEELS, "base_body": base, **ABSURD}), store=True, use_my_values_anyway=True)
    assert done.ok and done.stored
    q = manager.reopen(p.project_id).project
    assert q is not None and q.derived_model["wheel_radius_m"] == 5.0 and q.derived_model["wheel_separation_m"] == 6.0
    rec = q.derived_model["plausibility"]
    assert rec["accepted_anyway"] is True and rec["tolerance"] == 0.25 and len(rec["warnings"]) >= 2
    assert "differential_drive" in q.supported_features["control_profiles"]


def test_plausible_values_need_no_second_confirmation(manager: ProjectManager, mjcf_src: Path) -> None:
    _, r = mjcf_setup(manager, mjcf_src, store=True, wheel_radius_m=0.05, wheel_separation_m=0.24)
    assert r.ok and r.stored and r.plausibility["warnings"] == [] and r.plausibility["accepted_anyway"] is False  # type: ignore[index]
    assert r.plausibility["measured"]["wheel_separation_m"] == pytest.approx(0.24)  # type: ignore[index]


def test_unmeasurable_geometry_is_stated_and_does_not_warn(manager: ProjectManager, mjcf_src: Path) -> None:
    mjcf_variant(mjcf_src, lambda t: re.sub(r'<geom name="(left|right)_wheel_geom"[^>]*/>', '<inertial pos="0 0 0" mass="0.1" diaginertia="0.001 0.001 0.001"/>', t))
    _, r = mjcf_setup(manager, mjcf_src, store=True, wheel_radius_m=5.0)
    assert r.ok and r.stored and not r.needs_second_confirmation
    assert len(r.plausibility["notes"]) == 2 and all("could not be measured" in n for n in r.plausibility["notes"])  # type: ignore[index]


def test_tolerance_is_configurable_on_the_manager(manager: ProjectManager, mjcf_src: Path) -> None:
    strict = ProjectManager(manager.paths, plausibility_tolerance=0.05)
    p = do_import(strict, mjcf_src / "robot.xml")
    r = strict.wheel_setup(p.project_id, WheelInputs(**{**MJCF_WHEELS, "wheel_radius_m": 0.06}), store=False)  # 20 percent off
    assert r.needs_second_confirmation
    loose = ProjectManager(manager.paths, plausibility_tolerance=0.5)
    assert loose.wheel_setup(p.project_id, WheelInputs(**{**MJCF_WHEELS, "wheel_radius_m": 0.06}), store=False).ok
    with pytest.raises(ValueError):
        ProjectManager(manager.paths, plausibility_tolerance=0)


# ------------------------------------------------------------------ the project's profiles stay separate from the validation outcome
def test_failed_validation_reports_saved_profiles_not_the_outcome(manager: ProjectManager, mjcf_src: Path) -> None:
    p, r = mjcf_setup(manager, mjcf_src, store=False, wheel_radius_m=0)
    assert not r.ok and r.profiles_offered == ["passive"]
    assert r.saved_profiles == ["passive", "actuator_test"], "the saved project still offers Actuator test"
    saved = manager.reopen(p.project_id).project
    assert saved is not None and saved.supported_features["control_profiles"] == ["passive", "actuator_test"]


def test_actuator_test_is_kept_after_saving_for_mjcf_and_offered_for_urdf(manager: ProjectManager, mjcf_src: Path, urdf_src: Path) -> None:
    _, r = mjcf_setup(manager, mjcf_src, store=True)
    assert r.stored and r.saved_profiles == ["passive", "actuator_test", "differential_drive"]
    m2 = ProjectManager(manager.paths)
    u = do_import(m2, urdf_src / "robot.urdf")
    assert u.supported_features["control_profiles"] == ["passive"], "a URDF has no actuators before the wheel setup"
    r2 = m2.wheel_setup(u.project_id, WheelInputs(**GOOD_WHEELS), store=True)
    assert r2.stored and r2.saved_profiles == ["passive", "differential_drive", "actuator_test"]
    assert m2.reopen(u.project_id).project.supported_features["control_profiles"] == r2.saved_profiles  # type: ignore[union-attr]


# ------------------------------------------------------------------ every problem in one pass, in readable words
def test_input_errors_and_gate_reasons_are_reported_together(manager: ProjectManager, mjcf_src: Path) -> None:
    p, r = mjcf_setup(manager, mjcf_src, store=True, wheel_radius_m=0, right_joint="left_wheel_joint")
    assert not r.ok and not r.stored
    assert {"field_invalid", "gate_same_joint"} <= set(codes(r))
    texts = [i.reason for i in r.issues]
    assert "Wheel radius must be greater than 0." in texts
    assert any("left and right wheel joints are the same joint" in t for t in texts)
    assert "same joint" in (r.error or "") and "Wheel radius" in (r.error or "")


def test_every_problem_is_listed_not_only_the_first(manager: ProjectManager, mjcf_src: Path) -> None:
    _, r = mjcf_setup(manager, mjcf_src, store=False, wheel_radius_m=0, wheel_separation_m=0, right_joint="left_wheel_joint", base_body="nope")
    assert sorted(codes(r)) == sorted(["field_invalid", "field_invalid", "gate_same_joint", "gate_base_missing"])


def test_messages_are_readable_and_keep_field_names_as_data(manager: ProjectManager, mjcf_src: Path) -> None:
    _, r = mjcf_setup(manager, mjcf_src, store=False, wheel_radius_m=None, wheel_separation_m="x", left_joint="nope", base_body=None)
    assert {i.field for i in r.issues} >= {"wheel_radius_m", "wheel_separation_m", "left_joint", "base_body"}
    for i in r.issues:
        assert i.reason[0].isupper() or i.reason.startswith("The "), i.reason
        for raw in ("wheel_radius_m", "wheel_separation_m", "left_joint", "right_joint", "base_body", "ctrl_min", "ctrl_max", ".xml", "robot"):
            assert raw not in i.reason, (raw, i.reason)
    assert "Enter the wheel radius in metres." in [i.reason for i in r.issues]


# ------------------------------------------------------------------ blank radius and separation are never skipped
@pytest.mark.parametrize("blank", [{"wheel_radius_m": None, "wheel_separation_m": None}, {"wheel_radius_m": None}, {"wheel_separation_m": None}])
def test_blank_radius_and_separation_are_reported_with_a_gate_reason(manager: ProjectManager, mjcf_src: Path, blank: dict) -> None:
    _, r = mjcf_setup(manager, mjcf_src, store=False, left_joint="right_wheel_joint", right_joint="left_wheel_joint", **blank)
    assert not r.ok and "gate_sides_swapped" in codes(r), "the gate reason is still reported"
    got = {(i.code, i.field): i.reason for i in r.issues}
    if "wheel_radius_m" in blank:
        assert got[("field_required", "wheel_radius_m")] == "Enter the wheel radius in metres."
    if "wheel_separation_m" in blank:
        assert got[("field_required", "wheel_separation_m")] == "Enter the wheel separation in metres."
    assert len(r.issues) == len(blank) + 1


def test_blank_radius_and_separation_alone_are_reported_and_save_nothing(manager: ProjectManager, mjcf_src: Path) -> None:
    p, r = mjcf_setup(manager, mjcf_src, store=True, wheel_radius_m=None, wheel_separation_m=None)
    assert not r.ok and not r.stored and sorted(codes(r)) == ["field_required", "field_required"]
    assert manager.reopen(p.project_id).project.supported_features["control_profiles"] == ["passive", "actuator_test"]  # type: ignore[union-attr]
