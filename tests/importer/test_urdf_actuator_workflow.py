"""Task 9.11: URDF wheel-actuator workflow (Requirements 33.1 to 33.13).

Evidence is for the tiny URDF fixture and small edited variants only (two driven wheels
about the base y axis). Nothing here shows that URDF actuator addition works in general.
"""
from __future__ import annotations

import hashlib
import json
import math
import os
import re
from pathlib import Path

import mujoco
import numpy as np
import pytest

from navtrace.importer import urdf_actuators as ua
from navtrace.importer.compile import compile_model
from navtrace.importer.urdf_actuators import WheelInputs, build_actuated_model, kv_ratio, write_derived

GOOD = dict(left_joint="left_wheel_joint", right_joint="right_wheel_joint", wheel_radius_m=0.05,
            wheel_separation_m=0.22, ctrl_min=-20.0, ctrl_max=20.0, base_body="base_link")
BANNED = ("sandboxed", "isolated", "secure")


def inputs(**over: object) -> WheelInputs:
    return WheelInputs(**{**GOOD, **over})


def snap(p: Path) -> tuple[str, int, int]:
    st = p.stat()
    return hashlib.sha256(p.read_bytes()).hexdigest(), st.st_mode, st.st_mtime_ns


def variant(proj: Path, old: str, new: str, count: int = 1) -> Path:
    path = proj / "robot.urdf"
    text = path.read_text()
    assert old in text
    path.write_text(text.replace(old, new, count))
    return path


def build(proj: Path, **over: object) -> ua.ActuatorBuildResult:
    return build_actuated_model(proj / "robot.urdf", inputs(**over))


def assert_passive_only(r: ua.ActuatorBuildResult, code: str | None = None) -> None:
    assert not r.ok
    assert r.profiles_offered == ["passive"]
    assert r.derived_xml is None and r.metadata is None
    if code is not None:
        assert code in [i.code for i in r.issues], [i.code for i in r.issues]


# ------------------------------------------------------------------ inputs (33.4, 33.5)
@pytest.mark.parametrize("name", ["left_joint", "right_joint", "wheel_radius_m", "wheel_separation_m",
                                  "ctrl_min", "ctrl_max", "base_body"])
def test_each_missing_required_field_is_named(urdf_proj: Path, name: str) -> None:
    r = build(urdf_proj, **{name: None})
    assert_passive_only(r, "field_required")
    assert [i.field for i in r.issues] == [name]
    assert not r.start_enabled and not r.actuators_added and r.derived_xml is None and r.metadata is None  # nothing added
    assert r.issues[0].path == "robot.urdf"


def test_all_missing_lists_all_seven(urdf_proj: Path) -> None:
    r = build_actuated_model(urdf_proj / "robot.urdf", WheelInputs())
    assert sorted(i.field for i in r.issues) == sorted(
        ["left_joint", "right_joint", "wheel_radius_m", "wheel_separation_m", "ctrl_min", "ctrl_max", "base_body"])
    assert r.profiles_offered == ["passive"] and not r.start_enabled


@pytest.mark.parametrize(("over", "fld"), [
    ({"wheel_radius_m": 0.0}, "wheel_radius_m"), ({"wheel_radius_m": -1.0}, "wheel_radius_m"),
    ({"wheel_separation_m": 0}, "wheel_separation_m"), ({"wheel_separation_m": float("nan")}, "wheel_separation_m"),
    ({"wheel_radius_m": float("inf")}, "wheel_radius_m"), ({"wheel_radius_m": "0.05"}, "wheel_radius_m"),
    ({"wheel_radius_m": True}, "wheel_radius_m"), ({"ctrl_min": 5.0, "ctrl_max": 5.0}, "ctrl_min"),
    ({"ctrl_min": 30.0}, "ctrl_min"), ({"ctrl_max": "x"}, "ctrl_max"), ({"kv": 0.0}, "kv"),
    ({"kv": -1.0}, "kv"), ({"kv": float("nan")}, "kv"), ({"force_limit": 0.0}, "force_limit"),
    ({"force_limit": "big"}, "force_limit"), ({"left_joint": 3}, "left_joint"), ({"base_body": "  "}, "base_body"),
])
def test_invalid_values_are_named_field_issues(urdf_proj: Path, over: dict, fld: str) -> None:
    r = build(urdf_proj, **over)
    assert_passive_only(r)
    assert fld in [i.field for i in r.issues]
    assert not r.actuators_added and r.derived_xml is None and r.model is not None and r.model.nu == 0


# ------------------------------------------------------------------ success and metadata (33.2, 33.3, 33.8)
def test_adds_two_velocity_actuators_in_memory_only(urdf_proj: Path) -> None:
    urdf, stl = urdf_proj / "robot.urdf", urdf_proj / "urdf_assets" / "chassis_visual.stl"
    for p in (urdf, stl):
        os.utime(p, ns=(1_000_000_000_000_000_000, 1_000_000_000_000_000_000))
    os.chmod(urdf, 0o640)
    before = [snap(urdf), snap(stl)]
    listing = sorted(p.name for p in urdf_proj.rglob("*"))
    r = build(urdf_proj)
    assert r.ok and r.start_enabled and r.profiles_offered == ["passive", "differential_drive"]
    assert r.actuators_added and not r.native_actuators_used and r.gate is not None and r.gate.offered
    assert r.model.nu == 2 and r.derived_xml
    names = [mujoco.mj_id2name(r.model, mujoco.mjtObj.mjOBJ_ACTUATOR, i) for i in range(2)]
    assert names == [ua.LEFT_ACTUATOR_NAME, ua.RIGHT_ACTUATOR_NAME]
    assert np.allclose(r.model.actuator_gainprm[:, 0], 0.2) and np.allclose(r.model.actuator_biasprm[:, 2], -0.2)
    assert np.allclose(r.model.actuator_ctrlrange, [[-20, 20], [-20, 20]])
    assert list(r.model.actuator_ctrllimited) == [1, 1]  # the limits are enforced, not just stored
    assert list(r.model.actuator_forcelimited) == [0, 0]  # no force limit unless given
    bodies = {mujoco.mj_id2name(r.model, mujoco.mjtObj.mjOBJ_BODY, i) for i in range(r.model.nbody)}
    assert {"base_link", "left_wheel", "right_wheel", "caster"} <= bodies  # static bodies are kept (fusestatic off)
    # files: bytes, mode and mtime unchanged, and nothing was written next to them
    assert [snap(urdf), snap(stl)] == before
    assert sorted(p.name for p in urdf_proj.rglob("*")) == listing
    assert "navtrace_" not in urdf.read_text()  # no NAVTRACE actuator was written into the URDF
    assert compile_model(urdf).counts.actuators == 0


def test_metadata_records_actuators_joints_limits_and_subset(urdf_proj: Path) -> None:
    r = build(urdf_proj, force_limit=3.0)
    assert r.ok and r.metadata is not None
    dm = r.metadata["derived_model"]
    assert dm["present"] and dm["confirmed_left_joint"] == "left_wheel_joint"
    assert dm["confirmed_right_joint"] == "right_wheel_joint"
    assert dm["wheel_radius_m"] == 0.05 and dm["wheel_separation_m"] == 0.22
    assert dm["actuator_limits"] == {"ctrl_min": -20.0, "ctrl_max": 20.0, "force_limit": 3.0}
    assert [a["target_joint"] for a in dm["injected_actuators"]] == ["left_wheel_joint", "right_wheel_joint"]
    assert all(a["kv"] == 0.2 and a["forcerange"] == [-3.0, 3.0] for a in dm["injected_actuators"])
    assert dm["integrator"] == "euler" and dm["kv"] == 0.2 and 0 < dm["kv_stability_ratio"] < 1
    assert dm["wheel_signs"] == {"left": 1.0, "right": 1.0}
    assert dm["asset_files"] == ["chassis_visual.stl"] and dm["supported_subset"] == "two driven wheels about the base y axis"
    assert dm["source_sha256"].startswith("sha256:")
    text = json.dumps(r.metadata).lower()  # serialisable, and no banned wording
    assert not any(w in text for w in BANNED)


def test_force_limit_is_applied_to_both_actuators(urdf_proj: Path) -> None:
    r = build(urdf_proj, force_limit=3.0)
    assert list(r.model.actuator_forcelimited) == [1, 1]
    assert np.allclose(r.model.actuator_forcerange, [[-3, 3], [-3, 3]])


def test_default_kv_is_0_2() -> None:
    assert WheelInputs().kv == 0.2 and ua.DEFAULT_KV == 0.2


def test_model_keeps_euler(urdf_proj: Path) -> None:
    r = build(urdf_proj)
    assert r.model.opt.integrator == mujoco.mjtIntegrator.mjINT_EULER


# ------------------------------------------------------------------ gate (33.9, 33.11)
def _left_joint_block(text: str) -> str:
    m = re.search(r'<joint name="left_wheel_joint".*?</joint>', text, re.S)
    assert m
    return m.group(0)


def edit_left(proj: Path, fn) -> None:
    path = proj / "robot.urdf"
    text = path.read_text()
    block = _left_joint_block(text)
    path.write_text(text.replace(block, fn(block)))


@pytest.mark.parametrize(("over", "code", "fld"), [
    ({"left_joint": "no_such_joint"}, "gate_joint_missing", "left_joint"),
    ({"right_joint": "no_such_joint"}, "gate_joint_missing", "right_joint"),
    ({"left_joint": "caster_joint"}, "gate_joint_missing", "left_joint"),  # a fixed URDF joint is not a MuJoCo joint
    ({"right_joint": "left_wheel_joint"}, "gate_same_joint", "right_joint"),
    ({"base_body": "no_such_body"}, "gate_base_missing", "base_body"),
    ({"left_joint": "right_wheel_joint", "right_joint": "left_wheel_joint"}, "gate_sides_swapped", "left_joint"),
])
def test_gate_withholds_with_reasons(urdf_proj: Path, over: dict, code: str, fld: str) -> None:
    r = build(urdf_proj, **over)
    assert_passive_only(r, code)
    assert fld in [i.field for i in r.issues]
    assert r.start_enabled  # the unmodified model compiled, so Passive can run
    assert r.gate is not None and not r.gate.offered and r.gate.messages
    assert "Differential drive is withheld" in (r.error or "")
    assert r.model.nu == 0 and not r.actuators_added  # nothing added


def test_gate_withholds_non_hinge_joint(urdf_proj: Path) -> None:
    edit_left(urdf_proj, lambda b: b.replace('type="continuous"', 'type="prismatic"').replace(
        "</joint>", '<limit lower="-1" upper="1" effort="1" velocity="1"/></joint>'))
    r = build(urdf_proj)
    assert_passive_only(r, "gate_joint_not_hinge")
    assert "slide joint" in r.gate.messages[0] and "hinge" in r.gate.messages[0]


def test_gate_withholds_non_lateral_axis(urdf_proj: Path) -> None:
    edit_left(urdf_proj, lambda b: b.replace('<axis xyz="0 1 0"/>', '<axis xyz="1 0 0"/>'))
    r = build(urdf_proj)
    assert_passive_only(r, "gate_axis_not_lateral")
    assert "two driven wheels about the base y axis" in r.gate.messages[0]


def test_gate_withholds_when_left_wheel_is_on_the_right(urdf_proj: Path) -> None:
    text = (urdf_proj / "robot.urdf").read_text().replace("0 0.11 0.05", "0 TMP 0.05").replace(
        "0 -0.11 0.05", "0 0.11 0.05").replace("0 TMP 0.05", "0 -0.11 0.05")
    (urdf_proj / "robot.urdf").write_text(text)
    assert_passive_only(build(urdf_proj), "gate_sides_swapped")


def test_flipped_axes_give_signs_and_still_pass(urdf_proj: Path) -> None:
    text = (urdf_proj / "robot.urdf").read_text().replace('<axis xyz="0 1 0"/>', '<axis xyz="0 -1 0"/>')
    (urdf_proj / "robot.urdf").write_text(text)
    r = build(urdf_proj)
    assert r.ok and (r.drive.left_sign, r.drive.right_sign) == (-1.0, -1.0)
    assert r.metadata["derived_model"]["wheel_signs"] == {"left": -1.0, "right": -1.0}


def test_gate_is_not_offered_to_mjcf_without_actuators(tmp_path: Path) -> None:
    p = tmp_path / "m.xml"
    p.write_text("<mujoco><worldbody><body name='base_link'><freejoint/><geom size='.1'/>"
                 "<body name='l' pos='0 .1 0'><joint name='lj' axis='0 1 0'/><geom size='.05'/></body>"
                 "<body name='r' pos='0 -.1 0'><joint name='rj' axis='0 1 0'/><geom size='.05'/></body>"
                 "</body></worldbody></mujoco>")
    r = build_actuated_model(p, inputs(left_joint="lj", right_joint="rj"))
    assert_passive_only(r, "gate_not_urdf")
    assert r.model.nu == 0


def test_never_offers_diff_drive_without_a_passed_gate(urdf_proj: Path) -> None:
    for over in ({"left_joint": "x"}, {"kv": 5.0}, {"wheel_radius_m": -1}, {"right_joint": None}):
        assert "differential_drive" not in build(urdf_proj, **over).profiles_offered


# ------------------------------------------------------------------ kv stability (33.12, D5)
def test_kv_of_the_batch_1a_fixture_is_rejected(urdf_proj: Path) -> None:
    r = build(urdf_proj, kv=2.0)
    assert_passive_only(r, "kv_unstable")
    issue = next(i for i in r.issues if i.code == "kv_unstable")
    assert issue.field == "kv" and "kv * dt / wheel_inertia" in issue.reason and "below 1" in issue.reason
    assert r.start_enabled and r.model.nu == 0  # nothing added


def test_kv_boundary_matches_the_ratio(urdf_proj: Path) -> None:
    probe = build(urdf_proj)
    ratio_at_default = kv_ratio(probe.model, "left_wheel_joint", 0.2)
    limit_kv = 0.2 / ratio_at_default  # kv where the ratio is exactly 1 (both wheels equal)
    assert 0.2 < limit_kv < 2.0
    assert build(urdf_proj, kv=limit_kv * 0.97).ok
    for kv in (limit_kv * 1.001, limit_kv * 1.5, limit_kv * 10):
        assert_passive_only(build(urdf_proj, kv=kv), "kv_unstable")


def _model_with_ratio(urdf_proj: Path, left_invw: float, right_invw: float):
    """The probe model with dt=0.5 and chosen inverse inertias so kv=1.0 gives an exact ratio."""
    model = build(urdf_proj).model
    model.opt.timestep = 0.5
    for name, invw in (("left_wheel_joint", left_invw), ("right_wheel_joint", right_invw)):
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        model.dof_invweight0[int(model.jnt_dofadr[jid])] = invw
    return model


def test_kv_ratio_of_exactly_one_is_rejected_and_just_below_is_accepted(urdf_proj: Path) -> None:
    model = _model_with_ratio(urdf_proj, 2.0, 2.0)  # kv * dt / inertia = 1.0 * 0.5 / 0.5 = 1.0
    issue = ua.kv_stability_problem(model, inputs(kv=1.0))
    assert issue is not None and issue.code == "kv_unstable" and "1.00" in issue.reason
    assert ua.kv_stability_problem(model, inputs(kv=0.999)) is None


@pytest.mark.parametrize(("left", "right", "named"), [(0.001, 2.0, "right_wheel_joint"), (2.0, 0.001, "left_wheel_joint")])
def test_kv_check_covers_each_wheel(urdf_proj: Path, left: float, right: float, named: str) -> None:
    issue = ua.kv_stability_problem(_model_with_ratio(urdf_proj, left, right), inputs(kv=1.0))
    assert issue is not None and f"'{named}'" in issue.reason


def test_kv_rejects_non_euler(urdf_proj: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    probe = build(urdf_proj).model
    probe.opt.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    issue = ua.kv_stability_problem(probe, inputs())
    assert issue is not None and issue.code == "integrator_not_euler"


def test_accepted_default_kv_drives_forward_without_blowing_up(urdf_proj: Path) -> None:
    r = build(urdf_proj)
    spec = r.spec
    spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_PLANE, size=[5.0, 5.0, 0.1])
    spec.body("base_link").pos = [0.0, 0.0, 0.002]
    model = spec.compile()
    data = mujoco.MjData(model)
    d = r.drive
    wheel_speed = 0.3 / d.radius_m  # 0.3 m/s forward
    for _ in range(int(2.0 / model.opt.timestep)):
        data.ctrl[d.left_actuator] = d.left_sign * wheel_speed
        data.ctrl[d.right_actuator] = d.right_sign * wheel_speed
        mujoco.mj_step(model, data)
    assert np.all(np.isfinite(data.qpos)) and np.all(np.isfinite(data.qvel))
    assert 0.3 < data.qpos[0] < 0.7 and abs(data.qpos[1]) < 0.05  # forward, roughly straight (observed 0.54)


# ------------------------------------------------------------------ compile failures (33.6, 33.7)
def test_missing_mesh_is_a_readable_compile_failure_and_disables_start(urdf_proj: Path) -> None:
    (urdf_proj / "urdf_assets" / "chassis_visual.stl").unlink()
    r = build(urdf_proj)
    assert_passive_only(r, "compile_asset_not_found")
    assert not r.start_enabled and r.compile_issue is not None
    assert "robot.urdf" in r.compile_issue.reason and r.compile_issue.next_step and r.compile_issue.raw_message
    assert r.model is None and not r.actuators_added


def test_malformed_urdf_is_readable_and_never_raises(urdf_proj: Path) -> None:
    (urdf_proj / "robot.urdf").write_text("<robot name='r'><link name='a'>")
    r = build(urdf_proj)
    assert not r.ok and not r.start_enabled and r.compile_issue is not None and r.compile_issue.next_step
    assert r.derived_xml is None


def test_failure_after_adding_actuators_disables_start(urdf_proj: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    real = ua._add_velocity_actuator

    def bad_target(spec, name, joint, inp):
        real(spec, name, "no_such_joint", inp)

    monkeypatch.setattr(ua, "_add_velocity_actuator", bad_target)
    r = build(urdf_proj)
    assert_passive_only(r)
    assert not r.start_enabled and r.actuators_added and r.compile_issue is not None
    assert "after adding wheel actuators" in r.compile_issue.reason and "robot.urdf" in r.compile_issue.reason
    assert r.compile_issue.raw_message and "no_such_joint" in r.compile_issue.raw_message


def test_derived_model_that_does_not_compile_disables_start(urdf_proj: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(ua, "collect_assets", lambda spec, d: ({}, []))  # derived string loses its meshes
    r = build(urdf_proj)
    assert_passive_only(r)
    assert not r.start_enabled and r.compile_issue is not None
    assert "derived" in r.compile_issue.reason


def test_missing_source_file(tmp_path: Path) -> None:
    r = build_actuated_model(tmp_path / "gone.urdf", inputs())
    assert not r.ok and r.issues[0].code == "file_unreadable" and not r.start_enabled


def test_internal_error_is_data_with_trace_secondary(urdf_proj: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    def boom(*a, **k):
        raise RuntimeError("synthetic")

    monkeypatch.setattr(ua, "_prepare_base", boom)
    r = build(urdf_proj)
    assert not r.ok and r.compile_issue is not None and r.compile_issue.code == "internal_error"
    assert "Traceback" in (r.compile_issue.trace or "") and "Traceback" not in (r.error or "")
    assert r.profiles_offered == ["passive"]


def test_a_file_that_changes_during_the_workflow_fails_the_result(urdf_proj: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    real = ua._add_velocity_actuator

    def tamper(spec, name, joint, inp):
        with open(urdf_proj / "robot.urdf", "ab") as f:
            f.write(b"\n")
        real(spec, name, joint, inp)

    monkeypatch.setattr(ua, "_add_velocity_actuator", tamper)
    r = build(urdf_proj)
    assert not r.ok and r.issues[0].code == "source_modified" and r.profiles_offered == []


# ------------------------------------------------------------------ stored derived model (33.13)
def test_derived_model_and_meshes_are_stored_apart_and_compile_alone(urdf_proj: Path, tmp_path: Path) -> None:
    urdf, stl = urdf_proj / "robot.urdf", urdf_proj / "urdf_assets" / "chassis_visual.stl"
    before = [snap(urdf), snap(stl)]
    r = build(urdf_proj)
    out = tmp_path / "derived"
    d = write_derived(r, out)
    assert d.ok and d.path == out / "derived.mjcf.xml" and d.sha256 == ua.sha256_file(d.path)
    assert d.files == ["derived.mjcf.xml", "urdf_assets/chassis_visual.stl"]
    assert (out / "urdf_assets" / "chassis_visual.stl").read_bytes() == stl.read_bytes()
    stored = compile_model(d.path)  # compiles by itself from the stored files
    assert stored.ok and stored.counts.actuators == 2
    dm = r.metadata["derived_model"]
    assert dm["file"] == "derived.mjcf.xml" and dm["sha256"] == d.sha256 and dm["stored_files"] == d.files
    assert [snap(urdf), snap(stl)] == before  # originals untouched
    assert "navtrace_" not in urdf.read_text()


def test_stored_derived_model_matches_in_memory_model_within_tolerance(urdf_proj: Path, tmp_path: Path) -> None:
    r = build(urdf_proj)
    d = write_derived(r, tmp_path / "derived")
    stored = compile_model(d.path).model
    a, b = mujoco.MjData(r.model), mujoco.MjData(stored)
    assert stored.opt.integrator == mujoco.mjtIntegrator.mjINT_EULER and stored.opt.timestep == r.model.opt.timestep
    for k in range(500):
        for data in (a, b):
            data.ctrl[:] = (4.0, 2.0) if k < 250 else (-3.0, 3.0)
        mujoco.mj_step(r.model, a)
        mujoco.mj_step(stored, b)
    assert np.max(np.abs(a.qpos - b.qpos)) < 1e-6 and np.max(np.abs(a.qvel - b.qvel)) < 1e-5


def test_stored_file_that_does_not_recompile_or_differs_is_reported(urdf_proj: Path, tmp_path: Path,
                                                                    monkeypatch: pytest.MonkeyPatch) -> None:
    from navtrace.importer.compile import CompileResult, translate_error

    r = build(urdf_proj)
    bad = CompileResult(False, issue=translate_error(ValueError("Error: boom"), "derived.mjcf.xml"), file="derived.mjcf.xml")
    monkeypatch.setattr(ua, "compile_model", lambda p: bad)
    d = write_derived(r, tmp_path / "a")
    assert not d.ok and d.issues[0].code == "derived_recompile_failed" and "derived.mjcf.xml" in d.issues[0].reason
    assert "derived_model" in r.metadata and r.metadata["derived_model"]["file"] is None  # not recorded as stored
    other = compile_model(urdf_proj / "robot.urdf")  # a model with a different shape (no actuators)
    monkeypatch.setattr(ua, "compile_model", lambda p: other)
    d2 = write_derived(r, tmp_path / "b")
    assert not d2.ok and d2.issues[0].code == "derived_recompile_failed"
    assert r.metadata["derived_model"]["file"] is None


def test_write_derived_refusals(urdf_proj: Path, tmp_path: Path) -> None:
    r = build(urdf_proj)
    assert write_derived(r, urdf_proj).issues[0].code == "derived_dir_is_source"  # not next to the source
    assert sorted(p.name for p in urdf_proj.iterdir()) == ["robot.urdf", "urdf_assets"]
    out = tmp_path / "out"
    assert write_derived(r, out).ok
    assert write_derived(r, out).issues[0].code == "derived_exists"  # never overwrites
    assert write_derived(r, tmp_path / "o2", name="../x.xml").issues[0].code == "derived_name_invalid"
    assert write_derived(r, tmp_path / "o3", name="d.txt").issues[0].code == "derived_name_invalid"
    failed = build(urdf_proj, kv=9.0)
    assert write_derived(failed, tmp_path / "o4").issues[0].code == "derived_not_available"
    assert not (tmp_path / "o4").exists()


def test_write_derived_refuses_mesh_that_would_escape(urdf_proj: Path, tmp_path: Path) -> None:
    r = build(urdf_proj)
    r.asset_files = {"../../evil.stl": b"x"}
    d = write_derived(r, tmp_path / "out")
    assert not d.ok and d.issues[0].code == "derived_asset_escapes"
    assert not (tmp_path / "evil.stl").exists()


# ------------------------------------------------------------------ native MJCF actuators
def test_native_velocity_actuators_are_used_not_duplicated(mjcf_proj: Path) -> None:
    r = build_actuated_model(mjcf_proj / "robot.xml", inputs(base_body="base"))
    assert r.ok and r.native_actuators_used and not r.actuators_added
    assert r.model.nu == 2 and r.metadata["derived_model"]["injected_actuators"] == []
    assert r.metadata["derived_model"]["present"] is False


def test_native_gate_withholds_one_actuated_wheel_and_torque_motors(mjcf_proj: Path) -> None:
    text = (mjcf_proj / "robot.xml").read_text()
    one = mjcf_proj / "one.xml"
    one.write_text(re.sub(r'\s*<velocity name="right_wheel_motor"[^>]*/>', "", text))
    assert_passive_only(build_actuated_model(one, inputs(base_body="base")), "gate_mixed_actuators")
    motors = mjcf_proj / "motors.xml"
    motors.write_text(re.sub(r"<velocity ([^>]*?) kv=\"2\"", r"<motor \1", text))
    assert_passive_only(build_actuated_model(motors, inputs(base_body="base")), "gate_native_not_velocity")


# ------------------------------------------------------------------ wording
def test_reasons_never_use_banned_words_or_claim_general_support(urdf_proj: Path) -> None:
    results = [build(urdf_proj, **o) for o in ({}, {"kv": 2.0}, {"left_joint": "x"}, {"base_body": None})]
    text = " ".join(
        [r.error or "" for r in results] + [i.reason for r in results for i in r.issues]).lower()
    assert not any(w in text for w in BANNED)
    assert "any urdf" not in text and "all urdf" not in text
    assert math.isfinite(kv_ratio(results[0].model, "left_wheel_joint", 0.2))
