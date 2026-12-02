"""Task 1.5: save/load round trip and single-loop index consistency."""
import hashlib
import json
import tomllib
from pathlib import Path

import mujoco
import numpy as np

from spikes.batch1a.run_sim import FIXTURE, load_model
from spikes.batch1a.save import load, record, save

N = 1100  # crosses the 1.0 s (500-step) checkpoints twice
ROOT = Path(__file__).resolve().parents[3]


def _seq():
    return np.random.default_rng(1).uniform(-10, 10, (N, 2))


def test_files_round_trip_value_for_value(tmp_path):
    rec = record(N, _seq())
    jp, npz = save(rec, tmp_path / "inc")
    assert jp.parent == tmp_path / "inc" and npz.exists()
    meta, arrs = load(tmp_path / "inc")
    assert np.array_equal(arrs["measurements"], rec.measurements)
    assert np.array_equal(arrs["ctrl"], rec.ctrl)
    assert np.array_equal(arrs["ctrl_step_index"], np.arange(N))
    assert len(meta["checkpoints"]) == len(rec.checkpoints) == 1 + N // 500
    for cp, entry in zip(rec.checkpoints, meta["checkpoints"]):
        assert np.array_equal(arrs[entry["array"]], cp.state)
        assert entry["step"] == cp.step and entry["sim_time"] == cp.sim_time


def test_metadata_keys_version_and_hash(tmp_path):
    save(record(50), tmp_path)
    meta = json.loads((tmp_path / "metadata.json").read_text())
    for key in ("mujoco_version", "timestep", "integrator", "model_hash", "platform",
                "checkpoints", "step_index_convention", "windows"):
        assert key in meta
    pinned = tomllib.loads((ROOT / "pyproject.toml").read_text())["tool"]["navtrace"][
        "pinned_mujoco_version"]
    assert meta["mujoco_version"] == pinned == mujoco.__version__
    assert meta["model_hash"] == "sha256:" + hashlib.sha256(FIXTURE.read_bytes()).hexdigest()
    assert meta["timestep"] == 0.002 and meta["integrator"] == "mjINT_IMPLICITFAST"
    assert {"os", "cpu_arch", "python"} <= set(meta["platform"])
    assert meta["windows"]["nominal_pre_event_s"] == 20.0


def test_single_loop_index_consistency():
    """ctrl row k applied to checkpoint-k state reproduces measurement k+1 and checkpoint."""
    rec = record(N, _seq())
    assert rec.measurements.shape[0] == N + 1  # measurement index == Step_Index
    model = load_model()
    data = mujoco.MjData(model)
    sig = mujoco.mjtState.mjSTATE_INTEGRATION
    cp = rec.checkpoints[1]
    mujoco.mj_setState(model, data, cp.state, sig)
    assert data.time == rec.measurements[cp.step, 0]
    for k in range(cp.step, cp.step + 10):
        data.ctrl[:] = rec.ctrl[k]
        mujoco.mj_step(model, data)
    from spikes.batch1a.save import measure
    assert np.allclose(measure(data), rec.measurements[cp.step + 10], atol=1e-9)
