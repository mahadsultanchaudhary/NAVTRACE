"""Task 1.8: replay the recorded controls in order from a restored checkpoint."""
import os
import shutil

import mujoco
import numpy as np
import pytest

from spikes.batch1a import original_process as op
from spikes.batch1a.checkpoints import SIG
from spikes.batch1a.replay import replay_in_fresh_process
from spikes.batch1a.restore import select_replay_start
from spikes.batch1a.run_sim import load_model
from spikes.batch1a.save import load, measure

N = 1500  # checkpoints at steps 0, 500, 1000, 1500


@pytest.fixture(scope="module")
def recording(tmp_path_factory):
    out = tmp_path_factory.mktemp("replay_src")
    proc, _ = op._spawn(out, N, wait_for_kill=False)
    proc.join(120)
    assert proc.exitcode == 0
    return out, proc.pid


def _sel(rec_dir, trigger=1500, window=1.0):
    meta, _ = load(rec_dir)
    return select_replay_start(meta, trigger, window)  # step 1000


def test_one_measurement_per_step_and_first_row_is_checkpoint_state(recording):
    rec, _ = recording
    meta, arrays = load(rec)
    sel = _sel(rec)
    assert sel.step == 1000
    res = replay_in_fresh_process(rec, sel)
    assert res.ok, res.error
    assert res.measurements.shape == (N - 1000 + 1, arrays["measurements"].shape[1])
    # first row = measurement of the restored checkpoint state, computed independently
    model = load_model()
    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)
    mujoco.mj_setState(model, data, arrays[sel.array], SIG)
    assert np.array_equal(res.measurements[0], measure(data))
    # visibility only: raw drift versus the original (comparison metrics are task 1.9)
    drift = np.abs(res.measurements - arrays["measurements"][1000:N + 1]).max(axis=0)
    print("max abs drift per column:", drift, "overall:", drift.max())


def test_raw_drift_from_step_0_for_visibility(recording):
    rec, _ = recording
    meta, arrays = load(rec)
    sel = select_replay_start(meta, 1500, 20.0)  # falls back to step 0
    assert sel.step == 0
    res = replay_in_fresh_process(rec, sel)
    assert res.ok, res.error
    assert res.measurements.shape[0] == N + 1
    drift = np.abs(res.measurements - arrays["measurements"]).max()
    print("max abs drift from step 0:", drift)


def test_step_index_contiguous_and_end_step(recording):
    rec, _ = recording
    res = replay_in_fresh_process(rec, _sel(rec))
    assert res.ok, res.error
    assert np.array_equal(res.step_index, np.arange(1000, N + 1))
    part = replay_in_fresh_process(rec, _sel(rec), end_step=1200)
    assert part.ok and np.array_equal(part.step_index, np.arange(1000, 1201))
    assert part.measurements.shape[0] == 201
    assert np.array_equal(part.measurements, res.measurements[:201])
    bad = replay_in_fresh_process(rec, _sel(rec), end_step=N + 1)
    assert not bad.ok and "end_step" in bad.error


def test_controls_applied_in_order(recording):
    rec, _ = recording
    _, arrays = load(rec)
    res = replay_in_fresh_process(rec, _sel(rec))
    assert res.ok, res.error
    assert np.array_equal(res.applied_ctrl_steps, np.arange(1000, N))  # once each, ascending
    assert np.array_equal(res.applied_ctrl, arrays["ctrl"][1000:N])


def test_replay_runs_in_different_process(recording):
    rec, original_pid = recording
    res = replay_in_fresh_process(rec, _sel(rec))
    assert res.ok, res.error
    assert res.child_pid not in (os.getpid(), original_pid)
    assert not res.stepped_before_restore


def test_recorded_measurements_are_not_input(recording, tmp_path):
    rec, _ = recording
    base = replay_in_fresh_process(rec, _sel(rec))
    copy = tmp_path / "corrupt"
    shutil.copytree(rec, copy)
    _, arrays = load(copy)
    arrays["measurements"] = np.full_like(arrays["measurements"], np.nan)
    np.savez(copy / "recording.npz", **arrays)
    res = replay_in_fresh_process(copy, _sel(copy))
    assert res.ok, res.error
    assert np.array_equal(res.measurements, base.measurements)
    assert not np.isnan(res.measurements).any()


def test_test_only_ctrl_override_changes_output(recording):
    rec, _ = recording
    _, arrays = load(rec)
    base = replay_in_fresh_process(rec, _sel(rec))
    perturbed = arrays["ctrl"].copy()
    perturbed[1100:] *= 0.5
    res = replay_in_fresh_process(rec, _sel(rec), test_only_ctrl_override=perturbed)
    assert res.ok and res.details["ctrl_overridden"]
    assert not np.array_equal(res.measurements, base.measurements)
    assert np.array_equal(res.measurements[:101], base.measurements[:101])  # same until step 1100
