"""Task 1.9: compare original and replayed measurements."""
import numpy as np
import pytest

from spikes.batch1a import original_process as op
from spikes.batch1a.compare import (DEFAULT_TOLERANCES, DIFFERENT, ENV_DIFFERS, MATCHED,
                                    UNAVAILABLE,
                                    compare, signal_metrics)
from spikes.batch1a.replay import ReplayResult, replay_in_fresh_process
from spikes.batch1a.restore import select_replay_start
from spikes.batch1a.save import MEASUREMENT_COLUMNS, load

N = 1500


@pytest.fixture(scope="module")
def recording(tmp_path_factory):
    out = tmp_path_factory.mktemp("compare_src")
    proc, _ = op._spawn(out, N, wait_for_kill=False)
    proc.join(120)
    assert proc.exitcode == 0
    meta, arrays = load(out)
    return out, meta, arrays


def test_identical_replay_is_matched(recording):
    out, meta, arrays = recording
    sel = select_replay_start(meta, N, 1.0)
    res = replay_in_fresh_process(out, sel)
    assert res.ok, res.error
    cmp = compare(meta, arrays["measurements"], res)
    print({s.name: (s.max_abs_diff, s.rms_diff) for s in cmp.signals})
    assert cmp.status == MATCHED and not cmp.exceeding
    assert cmp.compared_steps == (sel.step, N)
    assert [s.name for s in cmp.signals] == MEASUREMENT_COLUMNS
    assert not cmp.environment_differs
    assert cmp.environment_original["mujoco_version"] == meta["mujoco_version"]
    assert "Bit-identical results are not claimed" in cmp.note


def test_perturbed_ctrl_is_different_and_named(recording):
    out, meta, arrays = recording
    sel = select_replay_start(meta, N, 1.0)  # step 1000
    perturbed = arrays["ctrl"].copy()
    perturbed[1100:] *= 0.5
    res = replay_in_fresh_process(out, sel, test_only_ctrl_override=perturbed)
    assert res.ok, res.error
    cmp = compare(meta, arrays["measurements"], res)
    assert cmp.status == DIFFERENT
    names = dict(cmp.exceeding)
    assert "base_x" in names and "left_wheel_qvel" in names
    for first in names.values():
        # states up to Step_Index 1100 are unaffected; ctrl row 1100 changes state 1101
        assert 1101 <= first <= 1110
    assert "sim_time" not in names


def test_metrics_on_synthetic_arrays():
    steps = np.arange(10, 20)
    o = np.zeros(10)
    r = np.zeros(10)
    r[3] = 3e-6   # step 13
    r[7] = -4e-6  # step 17
    m = signal_metrics("base_x", o, r, steps, 1e-6)
    assert m.max_abs_diff == pytest.approx(4e-6)
    assert m.rms_diff == pytest.approx(np.sqrt((9e-12 + 16e-12) / 10))
    assert m.first_step_beyond_tolerance == 13 and not m.within_tolerance
    ok = signal_metrics("base_x", o, o + 1e-6, steps, 1e-6)  # equal to tolerance: within
    assert ok.within_tolerance and ok.first_step_beyond_tolerance is None
    nan = signal_metrics("base_x", o, np.where(steps == 15, np.nan, 0.0), steps, 1e-6)
    assert nan.first_step_beyond_tolerance == 15


def test_yaw_difference_is_wrapped():
    steps = np.arange(3)
    m = signal_metrics("base_yaw", np.array([np.pi - 1e-9] * 3),
                       np.array([-np.pi + 1e-9] * 3), steps, 1e-6, angle=True)
    assert m.within_tolerance


def test_configurable_tolerances_and_defaults(recording):
    out, meta, arrays = recording
    assert DEFAULT_TOLERANCES["base_x"] == 1e-6 and DEFAULT_TOLERANCES["base_yaw"] == 1e-6
    fake = ReplayResult(True, step_index=np.arange(0, N + 1),
                        measurements=arrays["measurements"] + 1e-4)
    assert compare(meta, arrays["measurements"], fake).status == DIFFERENT
    loose = {c: 1.0 for c in MEASUREMENT_COLUMNS}
    assert compare(meta, arrays["measurements"], fake, tolerances=loose).status == MATCHED


def test_failed_replay_is_unavailable(recording):
    _, meta, arrays = recording
    cmp = compare(meta, arrays["measurements"], ReplayResult(False, "model hash mismatch"))
    assert cmp.status == UNAVAILABLE and "model hash mismatch" in cmp.reason
    assert not cmp.signals


def test_non_overlapping_ranges_are_unavailable(recording):
    _, meta, arrays = recording
    far = ReplayResult(True, step_index=np.arange(N + 10, N + 20),
                       measurements=np.zeros((10, len(MEASUREMENT_COLUMNS))))
    cmp = compare(meta, arrays["measurements"], far)
    assert cmp.status == UNAVAILABLE and "overlap" in cmp.reason


def _env(meta, **over):
    env = {"mujoco_version": meta["mujoco_version"], "cpu_arch": meta["platform"]["cpu_arch"],
           "os": meta["platform"]["os"]}
    env.update(over)
    return env


def test_approved_tolerances_exact():
    assert DEFAULT_TOLERANCES == {
        "sim_time": 1e-9,
        "base_x": 1e-6, "base_y": 1e-6, "base_z": 1e-6, "base_yaw": 1e-6,
        "lin_vel_x": 1e-5, "lin_vel_y": 1e-5, "lin_vel_z": 1e-5,
        "left_wheel_qpos": 1e-6, "right_wheel_qpos": 1e-6,
        "left_wheel_qvel": 1e-5, "right_wheel_qvel": 1e-5}


def test_replay_environment_comes_from_child_process(recording):
    out, meta, _ = recording
    res = replay_in_fresh_process(out, select_replay_start(meta, N, 1.0))
    assert res.ok, res.error
    assert res.environment == _env(meta)


@pytest.mark.parametrize("field,value", [("mujoco_version", "other"), ("os", "OtherOS"),
                                         ("cpu_arch", "other-arch")])
def test_environment_differs_is_comparison_only(recording, field, value):
    _, meta, arrays = recording
    res = ReplayResult(True, step_index=np.arange(0, N + 1), measurements=arrays["measurements"],
                       environment=_env(meta, **{field: value}))
    cmp = compare(meta, arrays["measurements"], res)
    assert cmp.status == ENV_DIFFERS == "Environment differs \u2014 comparison only"
    assert cmp.differing_fields == [field] and cmp.environment_differs
    assert "verification is not claimed" in cmp.note
    assert len(cmp.signals) == len(MEASUREMENT_COLUMNS)  # differences still reported


def test_environment_differs_even_when_numbers_differ_small(recording):
    # a 1e-3 difference would be within the old 0.01 cross-environment tolerance
    _, meta, arrays = recording
    res = ReplayResult(True, step_index=np.arange(0, N + 1),
                       measurements=arrays["measurements"] + 1e-3,
                       environment=_env(meta, os="OtherOS"))
    cmp = compare(meta, arrays["measurements"], res)
    assert cmp.status == ENV_DIFFERS
    assert cmp.exceeding and max(s.max_abs_diff for s in cmp.signals) > 0


def test_unavailable_evidence_variants(recording):
    _, meta, arrays = recording
    bad_cols = ReplayResult(True, step_index=np.arange(0, 5), measurements=np.zeros((5, 3)))
    assert compare(meta, arrays["measurements"], bad_cols).status == UNAVAILABLE
    # unavailable also takes precedence when the environment differs
    failed = ReplayResult(False, "model hash mismatch", environment=_env(meta, os="OtherOS"))
    assert compare(meta, arrays["measurements"], failed).status == UNAVAILABLE
