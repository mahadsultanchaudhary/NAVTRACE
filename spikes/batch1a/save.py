"""Task 1.5: one physics loop that records measurements, controls and checkpoints,
and saves them as metadata JSON plus recording.npz.

INDEX CONVENTION (single, used by every array in the recording)
  * Step_Index k = the state after k physics steps. Step_Index 0 = before any step.
  * measurements row k (k = 0..N)  describes the state at Step_Index k.
    N+1 rows, so measurement index == Step_Index (row 0 is the initial state).
  * ctrl row k (k = 0..N-1)        is applied TO the state at Step_Index k and
    produces the state at Step_Index k+1. N rows. ctrl_step_index[k] == k.
  * checkpoint at step n           is the state at Step_Index n (n = 0 and every
    interval_steps). Stored as checkpoint_<j> arrays, indexed in metadata.
Measurements are computed from qpos/qvel/time only (no derived xpos), so they are
a pure function of the state at that Step_Index. This differs from run_sim.run(),
whose row i is Step_Index i+1 and whose base_pos comes from xpos (one step stale).
"""
from __future__ import annotations

import hashlib
import json
import platform
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

from spikes.batch1a.checkpoints import SIG, Checkpoint, capture, interval_steps
from spikes.batch1a.controls import other_input_arrays
from spikes.batch1a.run_sim import FIXTURE, forward_ctrl, load_model

MEASUREMENT_COLUMNS = ["sim_time", "base_x", "base_y", "base_z", "base_yaw",
                       "lin_vel_x", "lin_vel_y", "lin_vel_z",
                       "left_wheel_qpos", "right_wheel_qpos",
                       "left_wheel_qvel", "right_wheel_qvel"]
INDEX_CONVENTION = (
    "Step_Index k is the state after k physics steps (0 = before any step). "
    "measurements row k describes the state at Step_Index k (N+1 rows). "
    "ctrl row k is applied to the state at Step_Index k and produces the state at "
    "Step_Index k+1 (N rows). A checkpoint at step n is the state at Step_Index n.")
DIFF_NOTE = "measurements derive from qpos/qvel/time only; run_sim.run() rows are offset by one step"


@dataclass
class Recording:
    measurements: np.ndarray        # (N+1, len(MEASUREMENT_COLUMNS)); row k = state k
    ctrl_step_index: np.ndarray     # (N,) int, 0..N-1
    ctrl: np.ndarray                # (N, nu)
    checkpoints: list[Checkpoint]
    timestep: float
    integrator: str
    interval_steps: int
    n_steps: int


def measure(data: mujoco.MjData) -> np.ndarray:
    """Measurement of the current state (base is the free-joint body, qpos[:7])."""
    w, x, y, z = data.qpos[3:7]
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return np.concatenate([[data.time], data.qpos[:3], [yaw], data.qvel[:3],
                           data.qpos[7:9], data.qvel[6:8]])


def record(n_steps: int, ctrl_seq: np.ndarray | None = None,
           model: mujoco.MjModel | None = None, interval_s: float = 1.0) -> Recording:
    """Step ONCE and capture measurements, controls and checkpoints together."""
    model = model or load_model()
    k = interval_steps(model, interval_s)
    if ctrl_seq is None:
        ctrl_seq = forward_ctrl(n_steps)
    ctrl_seq = np.asarray(ctrl_seq, dtype=float)
    if ctrl_seq.shape != (n_steps, model.nu):
        raise ValueError(f"ctrl_seq must have shape {(n_steps, model.nu)}, got {ctrl_seq.shape}")
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    meas = np.empty((n_steps + 1, len(MEASUREMENT_COLUMNS)))
    ctrl = np.empty((n_steps, model.nu))
    meas[0] = measure(data)
    cps = [capture(model, data, 0)]
    for i in range(n_steps):
        data.ctrl[:] = ctrl_seq[i]
        ctrl[i] = data.ctrl
        if other_input_arrays(model, data):
            raise AssertionError("unexpected applied inputs (mocap/xfrc/qfrc)")
        mujoco.mj_step(model, data)
        meas[i + 1] = measure(data)
        if (i + 1) % k == 0:
            cps.append(capture(model, data, i + 1))
    integrator = mujoco.mjtIntegrator(model.opt.integrator).name
    return Recording(meas, np.arange(n_steps, dtype=int), ctrl, cps,
                     float(model.opt.timestep), integrator, k, n_steps)


def sha256_file(path: Path) -> str:
    return "sha256:" + hashlib.sha256(Path(path).read_bytes()).hexdigest()


def save(rec: Recording, out_dir: Path, model_path: Path = FIXTURE,
         nominal_pre_event_s: float = 20.0, nominal_post_event_s: float = 10.0,
         interval_s: float = 1.0) -> tuple[Path, Path]:
    """Write incident-style metadata.json and recording.npz into out_dir."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    arrays = {"measurements": rec.measurements,
              "ctrl_step_index": rec.ctrl_step_index,
              "ctrl": rec.ctrl}
    index = []
    for j, cp in enumerate(rec.checkpoints):
        key = f"checkpoint_{j}"
        arrays[key] = cp.state
        index.append({"step": cp.step, "sim_time": cp.sim_time, "array": key})
    npz_path = out_dir / "recording.npz"
    np.savez(npz_path, **arrays)
    meta = {
        "schema_version": 1,
        "mujoco_version": mujoco.__version__,
        "timestep": rec.timestep,
        "integrator": rec.integrator,
        "state_signature": SIG.name,
        "model_file": Path(model_path).name,
        "model_hash": sha256_file(model_path),
        "platform": {"os": platform.system(), "os_release": platform.release(),
                     "cpu_arch": platform.machine(), "python": platform.python_version(),
                     "numpy": np.__version__},
        "n_steps": rec.n_steps,
        "step_index_convention": INDEX_CONVENTION,
        "measurement_note": DIFF_NOTE,
        "windows": {"nominal_pre_event_s": nominal_pre_event_s,
                    "nominal_post_event_s": nominal_post_event_s,
                    "checkpoint_interval_s": interval_s,
                    "checkpoint_interval_steps": rec.interval_steps},
        "checkpoints": index,
        "recording_arrays": {"file": npz_path.name,
                             "measurements": "measurements",
                             "measurement_columns": MEASUREMENT_COLUMNS,
                             "ctrl_step_index": "ctrl_step_index",
                             "ctrl": "ctrl"},
    }
    json_path = out_dir / "metadata.json"
    json_path.write_text(json.dumps(meta, indent=2))
    return json_path, npz_path


def load(out_dir: Path) -> tuple[dict, dict[str, np.ndarray]]:
    out_dir = Path(out_dir)
    meta = json.loads((out_dir / "metadata.json").read_text())
    with np.load(out_dir / "recording.npz") as z:
        arrays = {k: z[k] for k in z.files}
    return meta, arrays
