"""Batch 1B 3.3: in-memory wheel actuator addition through MjSpec (MuJoCo 3.17.0).

Each test pins one observed behaviour for the tiny fixtures (``tiny_diffdrive.urdf``,
``tiny_diffdrive.xml``) and small edited variants. It is evidence for those cases only,
not a claim of general URDF support.
"""
from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
from spikes.batch1b import urdf_actuators as ua  # noqa: E402

FIXTURES = ROOT / "tests" / "fixtures" / "models"
URDF = FIXTURES / "tiny_diffdrive.urdf"
MJCF = FIXTURES / "tiny_diffdrive.xml"
STL = FIXTURES / "urdf_assets" / "chassis_visual.stl"

GOOD = dict(left_joint="left_wheel_joint", right_joint="right_wheel_joint",
            wheel_radius_m=0.05, wheel_separation_m=0.22, ctrl_min=-20.0, ctrl_max=20.0,
            base_body="base_link")


def inputs(**over) -> ua.WheelInputs:
    return ua.WheelInputs(**{**GOOD, **over})


@pytest.fixture()
def proj(tmp_path: Path) -> Path:
    """A writable managed copy of the fixture project (URDF + urdf_assets)."""
    d = tmp_path / "proj"
    d.mkdir()
    shutil.copy(URDF, d / "robot.urdf")
    shutil.copytree(FIXTURES / "urdf_assets", d / "urdf_assets")
    return d


def urdf_variant(proj: Path, name: str, old: str, new: str) -> Path:
    text = (proj / "robot.urdf").read_text()
    assert old in text
    out = proj / name
    out.write_text(text.replace(old, new))
    return out


def build(proj: Path, **over) -> ua.BuildResult:
    return ua.build_actuated_model(proj / "robot.urdf", inputs(**over), add_floor=True)


@pytest.fixture()
def built(proj: Path) -> ua.BuildResult:
    r = build(proj)
    assert r.ok, r.error
    return r


# ----------------------------------------------------------------- input validation
@pytest.mark.parametrize("name", ["left_joint", "right_joint", "wheel_radius_m",
                                  "wheel_separation_m", "ctrl_min", "ctrl_max", "base_body"])
def test_each_required_field_missing_is_named(proj: Path, name: str) -> None:
    r = build(proj, **{name: None})
    assert not r.ok and not r.start_enabled and r.profiles_offered == ["passive"]
    assert [e.field for e in r.field_errors] == [name]
    assert name in r.error and r.model is None


@pytest.mark.parametrize("name,value", [
    ("wheel_radius_m", 0.0), ("wheel_radius_m", -0.05), ("wheel_separation_m", 0),
    ("wheel_separation_m", -1.0), ("wheel_radius_m", float("nan")), ("wheel_radius_m", "0.05"),
    ("wheel_separation_m", True), ("ctrl_max", float("inf")), ("kv", 0.0), ("force_limit", -1.0)])
def test_non_positive_or_non_numeric_values_are_named(proj: Path, name: str, value) -> None:
    r = build(proj, **{name: value})
    assert not r.ok and name in [e.field for e in r.field_errors]
    assert r.actuators_added is False


def test_inverted_control_limits_are_named(proj: Path) -> None:
    r = build(proj, ctrl_min=5.0, ctrl_max=5.0)
    assert [e.field for e in r.field_errors] == ["ctrl_min"]


def test_all_missing_lists_every_field(proj: Path) -> None:
    r = ua.build_actuated_model(proj / "robot.urdf", ua.WheelInputs())
    assert {e.field for e in r.field_errors} == {
        "left_joint", "right_joint", "wheel_radius_m", "wheel_separation_m",
        "ctrl_min", "ctrl_max", "base_body"}


# ----------------------------------------------------------------- the workflow
def test_urdf_alone_has_zero_actuators_and_a_welded_root(proj: Path) -> None:
    m = mujoco.MjModel.from_xml_path(str(proj / "robot.urdf"))
    assert m.nu == 0 and m.nq == 2  # two wheel hinges, no free joint


def test_two_velocity_actuators_added_in_memory(built: ua.BuildResult) -> None:
    m = built.model
    assert built.ok and built.start_enabled and built.actuators_added
    assert built.profiles_offered == ["passive", "differential_drive"]
    assert m.nu == 2 and m.nq == 9  # free base (7) + two wheels
    for i, joint in enumerate(("left_wheel_joint", "right_wheel_joint")):
        assert mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, i) == [
            ua.LEFT_ACTUATOR_NAME, ua.RIGHT_ACTUATOR_NAME][i]
        assert int(m.actuator_trntype[i]) == int(mujoco.mjtTrn.mjTRN_JOINT)
        assert mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, int(m.actuator_trnid[i][0])) == joint
        assert m.actuator_gainprm[i][0] == ua.DEFAULT_KV
        assert m.actuator_biasprm[i][2] == -ua.DEFAULT_KV and m.actuator_biasprm[i][1] == 0
        assert list(m.actuator_ctrlrange[i]) == [-20.0, 20.0]
    assert built.drive.left_act == 0 and built.drive.right_act == 1


def test_force_limit_becomes_forcerange(proj: Path) -> None:
    r = build(proj, force_limit=0.8)
    assert r.ok and list(r.model.actuator_forcerange[0]) == [-0.8, 0.8]
    assert r.metadata["derived_model"]["injected_actuators"][0]["forcerange"] == [-0.8, 0.8]


def test_forward_command_moves_base_forward_straight(built: ua.BuildResult) -> None:
    t = ua.run_scripted(built.model, built.drive, [(0.3, 0.0, 2.0)])["measurements"]
    x, y, yaw = t[-1, 1], t[-1, 2], t[-1, 4]
    assert 0.5 < x < 0.62          # observed 0.542 for the commanded 0.6 m
    assert abs(y) < 0.01 and abs(yaw) < 0.01
    assert t[-1, 5] == pytest.approx(0.3, abs=0.05)


def test_reverse_command_moves_base_backward(built: ua.BuildResult) -> None:
    t = ua.run_scripted(built.model, built.drive, [(-0.3, 0.0, 1.0)])["measurements"]
    assert t[-1, 1] < -0.2 and abs(t[-1, 2]) < 0.01


def test_turn_in_place_turns_counterclockwise_and_stays_put(built: ua.BuildResult) -> None:
    t = ua.run_scripted(built.model, built.drive, [(0.0, 1.0, 2.0)])["measurements"]
    assert 1.4 < t[-1, 4] < 2.05   # observed 1.16 at kv 0.05 .. 1.7 at kv 0.2 for the commanded 2.0 rad
    assert np.hypot(t[-1, 1], t[-1, 2]) < 0.05


def test_arc_moves_forward_and_turns_left(built: ua.BuildResult) -> None:
    t = ua.run_scripted(built.model, built.drive, [(0.2, 0.5, 3.0)])["measurements"]
    assert t[-1, 1] > 0.3 and t[-1, 2] > 0.1 and t[-1, 4] > 0.7


def test_wrong_wheel_radius_scales_motion_not_validation(proj: Path) -> None:
    """A radius that disagrees with the geometry is accepted (not cross-checked)."""
    big = build(proj, wheel_radius_m=0.10)
    assert big.ok
    x_ok = ua.run_scripted(build(proj).model, build(proj).drive, [(0.3, 0, 2)])["measurements"][-1, 1]
    x_big = ua.run_scripted(big.model, big.drive, [(0.3, 0, 2)])["measurements"][-1, 1]
    assert x_big == pytest.approx(x_ok / 2, rel=0.1)


def test_unsafe_kv_for_euler_is_rejected_with_named_field(proj: Path) -> None:
    r = build(proj, kv=2.0)  # the Batch 1A fixture value; diverges with Euler here
    assert not r.ok and [e.field for e in r.field_errors] == ["kv"]
    assert "Euler" in r.error and r.actuators_added is False and r.derived_xml is None
    assert r.start_enabled is True and r.profiles_offered == ["passive"]  # unmodified model compiles


# ----------------------------------------------------------------- derived MJCF string
def test_derived_xml_needs_mesh_assets_and_reports_a_readable_error_without(built: ua.BuildResult) -> None:
    assert "<actuator>" in built.derived_xml and ua.LEFT_ACTUATOR_NAME in built.derived_xml
    assert set(built.asset_files) == {"chassis_visual.stl"}
    assert built.asset_files["chassis_visual.stl"] == STL.read_bytes()
    m, err = ua.load_derived(built.derived_xml, {})
    assert m is None and "Error opening file" in err and "derived model" in err
    m, err = ua.load_derived(built.derived_xml, built.asset_files)
    assert err is None and m.nu == 2


def test_derived_model_has_same_structure(built: ua.BuildResult) -> None:
    d, err = ua.load_derived(built.derived_xml, built.asset_files)
    assert err is None
    for attr in ("nq", "nv", "nu", "nbody", "njnt", "ngeom", "nmesh", "na"):
        assert getattr(d, attr) == getattr(built.model, attr), attr
    assert float(d.opt.timestep) == float(built.model.opt.timestep)
    assert int(d.opt.integrator) == int(built.model.opt.integrator)
    np.testing.assert_allclose(d.body_mass, built.model.body_mass, rtol=1e-6)
    np.testing.assert_allclose(d.actuator_gainprm, built.model.actuator_gainprm)
    np.testing.assert_allclose(d.actuator_ctrlrange, built.model.actuator_ctrlrange)
    assert mujoco.mj_stateSize(d, ua.SIG) == mujoco.mj_stateSize(built.model, ua.SIG)


SCRIPT = [(0.3, 0.0, 1.0), (0.2, 0.8, 1.5), (-0.1, -0.4, 1.0)]


def test_derived_model_trajectory_matches_in_memory_model(built: ua.BuildResult) -> None:
    d, err = ua.load_derived(built.derived_xml, built.asset_files)
    assert err is None
    a = ua.run_scripted(built.model, built.drive, SCRIPT)["measurements"]
    b = ua.run_scripted(d, built.drive, SCRIPT)["measurements"]
    assert a.shape == b.shape and np.isfinite(a).all()
    diffs = ua.compare_measurements(a, b)
    # Findings record the observed maxima; the approved tolerances are the pass bar.
    assert ua.within_tolerances(diffs), diffs


def test_original_file_bytes_and_mtime_unchanged_across_workflow(proj: Path) -> None:
    files = [proj / "robot.urdf", proj / "urdf_assets" / "chassis_visual.stl"]
    before = [(ua.sha256_file(f), f.stat().st_mtime_ns, f.stat().st_mode) for f in files]
    r = build(proj)
    ua.load_derived(r.derived_xml, r.asset_files)
    ua.run_scripted(r.model, r.drive, [(0.2, 0.0, 0.5)])
    assert [(ua.sha256_file(f), f.stat().st_mtime_ns, f.stat().st_mode) for f in files] == before
    assert (proj / "robot.urdf").read_bytes() == URDF.read_bytes()
    assert r.metadata["derived_model"]["source_sha256"] == before[0][0]


def test_repo_fixture_files_unchanged(tmp_path: Path) -> None:
    files = [URDF, STL, MJCF]
    before = [(ua.sha256_file(f), f.stat().st_mtime_ns) for f in files]
    ua.build_actuated_model(URDF, inputs(), model_dir=URDF.parent / "urdf_assets" / "..", add_floor=True)
    ua.build_actuated_model(MJCF, inputs(base_body="base"))
    assert [(ua.sha256_file(f), f.stat().st_mtime_ns) for f in files] == before


def test_metadata_is_recordable(built: ua.BuildResult) -> None:
    md = json.loads(json.dumps(built.metadata))["derived_model"]
    assert md["present"] is True and md["native_actuators_used"] is False
    assert md["confirmed_left_joint"] == "left_wheel_joint"
    assert md["confirmed_right_joint"] == "right_wheel_joint"
    assert md["wheel_radius_m"] == 0.05 and md["wheel_separation_m"] == 0.22
    assert md["actuator_limits"] == {"ctrl_min": -20.0, "ctrl_max": 20.0, "force_limit": None}
    assert [a["target_joint"] for a in md["injected_actuators"]] == ["left_wheel_joint", "right_wheel_joint"]
    assert [a["name"] for a in md["injected_actuators"]] == [ua.LEFT_ACTUATOR_NAME, ua.RIGHT_ACTUATOR_NAME]
    assert md["asset_files"] == ["chassis_visual.stl"] and md["base_body"] == "base_link"
    assert md["wheel_signs"] == {"left": 1.0, "right": 1.0}


# ----------------------------------------------------------------- recompile failures
def test_missing_mesh_fails_before_edit_with_mujoco_text_and_start_disabled(proj: Path) -> None:
    shutil.rmtree(proj / "urdf_assets")
    r = build(proj)
    assert not r.ok and not r.start_enabled and r.profiles_offered == ["passive"]
    assert "could not be compiled" in r.error and "Error opening file" in r.error
    assert r.model is None and r.derived_xml is None and r.actuators_added is False


def test_malformed_file_is_reported_not_raised(proj: Path) -> None:
    (proj / "robot.urdf").write_text("<robot name='x'><link name='a'>")
    r = build(proj)
    assert not r.ok and not r.start_enabled and "could not be loaded" in r.error
    assert r.profiles_offered == []


def test_failing_recompile_after_edit_is_a_readable_error(proj: Path) -> None:
    """compile_spec is the step used after adding actuators; give it a bad actuator."""
    spec = mujoco.MjSpec.from_file(str(proj / "robot.urdf"))
    spec.compiler.fusestatic = False
    spec.body("base_link").add_freejoint()
    spec.add_actuator(name="bad", trntype=mujoco.mjtTrn.mjTRN_JOINT, target="no_such_joint")
    m, err = ua.compile_spec(spec, "model after adding wheel actuators")
    assert m is None
    assert err.startswith("The model after adding wheel actuators could not be compiled. MuJoCo reported:")
    assert "no_such_joint" in err


# ----------------------------------------------------------------- compatibility gate
def gate_case(proj: Path, **over) -> ua.BuildResult:
    r = build(proj, **over)
    assert not r.ok and r.gate is not None and not r.gate.offered
    assert r.profiles_offered == ["passive"] and r.start_enabled is True  # passive still possible
    assert r.actuators_added is False and r.derived_xml is None
    assert r.error.startswith("Differential drive is withheld")
    return r


def test_nonexistent_joint_withholds(proj: Path) -> None:
    r = gate_case(proj, left_joint="no_such_joint")
    assert "left_joint 'no_such_joint' does not exist" in r.gate.reasons[0]


def test_fixed_joint_does_not_exist_after_fusing(proj: Path) -> None:
    r = gate_case(proj, right_joint="caster_joint")
    assert "right_joint 'caster_joint' does not exist" in r.gate.reasons[0]
    assert "fixed joint" in r.gate.reasons[0]


def test_same_joint_for_left_and_right_withholds(proj: Path) -> None:
    r = gate_case(proj, right_joint="left_wheel_joint")
    assert any("same joint" in x for x in r.gate.reasons)


def test_nonexistent_base_body_withholds(proj: Path) -> None:
    r = ua.build_actuated_model(proj / "robot.urdf", inputs(base_body="nope"), add_floor=True)
    assert not r.ok and r.profiles_offered == ["passive"] and "base_body 'nope'" in r.error


def test_slide_joint_withholds(proj: Path) -> None:
    out = urdf_variant(proj, "slide.urdf",
                       '<joint name="left_wheel_joint" type="continuous">',
                       '<joint name="left_wheel_joint" type="prismatic">')
    text = out.read_text().replace(
        '<axis xyz="0 1 0"/>\n  </joint>\n  <joint name="right_wheel_joint"',
        '<axis xyz="0 1 0"/><limit lower="-0.1" upper="0.1" effort="1" velocity="1"/>\n  </joint>\n  <joint name="right_wheel_joint"', 1)
    out.write_text(text)
    r = ua.build_actuated_model(out, inputs(), add_floor=True)
    assert not r.ok and r.gate is not None and not r.gate.offered
    assert any("slide joint" in x for x in r.gate.reasons)
    assert r.actuators_added is False


def test_floating_wheel_joint_does_not_compile_so_start_is_disabled(proj: Path) -> None:
    """MuJoCo rejects a free joint below the top level: the failure is at the probe
    compile (before the gate), with MuJoCo's text, and Start stays disabled."""
    out = urdf_variant(proj, "float.urdf",
                       '<joint name="left_wheel_joint" type="continuous">',
                       '<joint name="left_wheel_joint" type="floating">')
    r = ua.build_actuated_model(out, inputs(), add_floor=True)
    assert not r.ok and not r.start_enabled and r.gate is None
    assert "free joint can only be used on top level" in r.error


def test_ball_joint_withholds(tmp_path: Path) -> None:
    text = MJCF.read_text().replace(
        '<joint name="left_wheel_joint" type="hinge" axis="0 1 0"/>',
        '<joint name="left_wheel_joint" type="ball"/>').replace(
        '<velocity name="left_wheel_motor" joint="left_wheel_joint" kv="2" ctrlrange="-20 20"/>', "")
    p = tmp_path / "ball.xml"
    p.write_text(text)
    r = ua.build_actuated_model(p, inputs(base_body="base"))
    assert not r.ok and any("ball joint" in x for x in r.gate.reasons)


def test_non_lateral_axis_withholds(proj: Path) -> None:
    out = urdf_variant(proj, "axis.urdf", '<origin xyz="0 0.11 0.05" rpy="0 0 0"/>\n    <axis xyz="0 1 0"/>',
                       '<origin xyz="0 0.11 0.05" rpy="0 0 0"/>\n    <axis xyz="1 0 0"/>')
    r = ua.build_actuated_model(out, inputs(), add_floor=True)
    assert not r.ok and any("not lateral" in x for x in r.gate.reasons)


def test_swapped_left_right_withholds(proj: Path) -> None:
    r = gate_case(proj, left_joint="right_wheel_joint", right_joint="left_wheel_joint")
    assert any("left and right may be swapped" in x for x in r.gate.reasons)


# ----------------------------------------------------------------- axis sign convention
def test_both_axes_flipped_still_drives_forward(proj: Path) -> None:
    text = (proj / "robot.urdf").read_text().replace('<axis xyz="0 1 0"/>', '<axis xyz="0 -1 0"/>')
    (proj / "flip.urdf").write_text(text)
    r = ua.build_actuated_model(proj / "flip.urdf", inputs(), add_floor=True)
    assert r.ok and (r.drive.left_sign, r.drive.right_sign) == (-1.0, -1.0)
    t = ua.run_scripted(r.model, r.drive, [(0.3, 0.0, 2.0)])["measurements"]
    assert 0.5 < t[-1, 1] < 0.62 and abs(t[-1, 2]) < 0.01
    t = ua.run_scripted(r.model, r.drive, [(0.0, 1.0, 2.0)])["measurements"]
    assert t[-1, 4] > 1.4


def test_one_axis_flipped_needs_per_wheel_sign(proj: Path) -> None:
    text = (proj / "robot.urdf").read_text()
    old = '<origin xyz="0 -0.11 0.05" rpy="0 0 0"/>\n    <axis xyz="0 1 0"/>'
    assert old in text
    (proj / "flip1.urdf").write_text(text.replace(old, old.replace("0 1 0", "0 -1 0")))
    r = ua.build_actuated_model(proj / "flip1.urdf", inputs(), add_floor=True)
    assert r.ok and (r.drive.left_sign, r.drive.right_sign) == (1.0, -1.0)
    t = ua.run_scripted(r.model, r.drive, [(0.3, 0.0, 2.0)])["measurements"]
    assert 0.5 < t[-1, 1] < 0.62 and abs(t[-1, 2]) < 0.01
    # Ignoring the sign (what a naive same-sign command does) spins the robot instead.
    naive = ua.DriveSetup(r.drive.left_act, r.drive.right_act, 1.0, 1.0, 0.05, 0.22)
    t2 = ua.run_scripted(r.model, naive, [(0.3, 0.0, 2.0)])["measurements"]
    assert abs(t2[-1, 4]) > 1.0 and t2[-1, 1] < 0.3


# ----------------------------------------------------------------- native actuators
def mjcf_inputs(**over) -> ua.WheelInputs:
    return inputs(base_body="base", **over)


def test_native_actuators_are_used_and_not_duplicated(tmp_path: Path) -> None:
    r = ua.build_actuated_model(MJCF, mjcf_inputs())
    assert r.ok and r.native_actuators_used and r.actuators_added is False
    assert r.model.nu == 2 and r.metadata["derived_model"]["injected_actuators"] == []
    assert r.metadata["derived_model"]["present"] is False
    assert [a.name for a in r.spec.actuators] == ["left_wheel_motor", "right_wheel_motor"]
    t = ua.run_scripted(r.model, r.drive, [(0.3, 0.0, 2.0)])["measurements"]
    assert 0.5 < t[-1, 1] < 0.65 and abs(t[-1, 2]) < 0.02


def test_only_one_native_wheel_actuator_withholds(tmp_path: Path) -> None:
    text = MJCF.read_text().replace(
        '<velocity name="right_wheel_motor" joint="right_wheel_joint" kv="2" ctrlrange="-20 20"/>', "")
    p = tmp_path / "half.xml"
    p.write_text(text)
    r = ua.build_actuated_model(p, mjcf_inputs())
    assert not r.ok and any("only one of the two" in x for x in r.gate.reasons)
    assert r.actuators_added is False


def test_native_torque_actuators_withhold(tmp_path: Path) -> None:
    text = MJCF.read_text().replace("<velocity ", "<motor ").replace(' kv="2"', "")
    p = tmp_path / "motor.xml"
    p.write_text(text)
    r = ua.build_actuated_model(p, mjcf_inputs())
    assert not r.ok and any("not a single velocity actuator" in x for x in r.gate.reasons)


# ----------------------------------------------------------------- replay consequence
def test_state_restore_on_derived_model_reproduces_the_record(built: ua.BuildResult) -> None:
    d, err = ua.load_derived(built.derived_xml, built.asset_files)
    assert err is None
    rec = ua.run_scripted(d, built.drive, SCRIPT, checkpoint_every=250)
    n = len(rec["ctrl"])
    assert n == 1750 and sorted(rec["checkpoints"]) == list(range(0, n + 1, 250))
    size = mujoco.mj_stateSize(d, ua.SIG)
    assert size == mujoco.mj_stateSize(built.model, ua.SIG)
    assert all(v.shape == (size,) for v in rec["checkpoints"].values())
    # Replay from a later checkpoint (a retained-window style start) in a fresh MjModel/MjData.
    fresh, err = ua.load_derived(built.derived_xml, built.asset_files)
    assert err is None
    start = 1000
    rep = ua.replay_from_checkpoint(fresh, rec["checkpoints"][start], start, rec["ctrl"])
    diffs = ua.compare_measurements(rep, rec["measurements"][start:])
    assert ua.within_tolerances(diffs), diffs


def test_replay_in_a_fresh_process_from_stored_derived_model(built: ua.BuildResult, tmp_path: Path) -> None:
    d, _ = ua.load_derived(built.derived_xml, built.asset_files)
    rec = ua.run_scripted(d, built.drive, SCRIPT, checkpoint_every=250)
    inc = tmp_path / "incident"
    (inc / "model").mkdir(parents=True)
    (inc / "model" / "derived.mjcf.xml").write_text(built.derived_xml)
    for name, data in built.asset_files.items():
        (inc / "model" / name).write_bytes(data)
    start = 1250
    np.savez(inc / "recording.npz", checkpoint=rec["checkpoints"][start], ctrl=rec["ctrl"],
             measurements=rec["measurements"])
    code = (
        "import json,sys,numpy as np\n"
        "from pathlib import Path\n"
        "from spikes.batch1b import urdf_actuators as ua\n"
        "inc=Path(sys.argv[1]); z=np.load(inc/'recording.npz')\n"
        "xml=(inc/'model'/'derived.mjcf.xml').read_text()\n"
        "assets={p.name:p.read_bytes() for p in (inc/'model').glob('*.stl')}\n"
        "m,err=ua.load_derived(xml,assets)\n"
        "assert err is None, err\n"
        "import mujoco\n"
        "ok=mujoco.mj_stateSize(m,ua.SIG)==len(z['checkpoint'])\n"
        "rep=ua.replay_from_checkpoint(m,z['checkpoint'],int(sys.argv[2]),z['ctrl'])\n"
        "d=ua.compare_measurements(rep,z['measurements'][int(sys.argv[2]):])\n"
        "print(json.dumps({'size_ok':ok,'diffs':d,'within':ua.within_tolerances(d)}))\n")
    env = {**os.environ, "PYTHONPATH": str(ROOT)}
    out = subprocess.run([sys.executable, "-c", code, str(inc), str(start)], capture_output=True,
                         text=True, cwd=str(tmp_path), env=env, timeout=120)
    assert out.returncode == 0, out.stderr
    res = json.loads(out.stdout.strip().splitlines()[-1])
    assert res["size_ok"] and res["within"], res
