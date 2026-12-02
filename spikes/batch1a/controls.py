"""Task 1.4: record the control input at every physics step.

Step_Index convention: ctrl row k is applied to the state at Step_Index k and
produces the state at Step_Index k+1 (Checkpoint at step 0 precedes ctrl row 0).
Also records or rejects other applied inputs (mocap, xfrc_applied, qfrc_applied).
"""
from __future__ import annotations
from dataclasses import dataclass, field
import mujoco
import numpy as np
from spikes.batch1a.run_sim import forward_ctrl, load_model


@dataclass
class ControlRecord:
    step_index: np.ndarray                 # (N,) int, 0..N-1
    ctrl: np.ndarray                       # (N, nu) applied ctrl, read from data.ctrl
    other_inputs: dict[str, np.ndarray] = field(default_factory=dict)  # only nonzero ones


def other_input_arrays(model: mujoco.MjModel, data: mujoco.MjData) -> dict[str, np.ndarray]:
    """Return the other applied-input arrays that are non-zero right now."""
    found: dict[str, np.ndarray] = {}
    if model.nmocap:
        # mocap pose is an input only if it differs from the model's initial pose
        init = np.concatenate([model.body_pos[model.body_mocapid >= 0].ravel(),
                               model.body_quat[model.body_mocapid >= 0].ravel()])
        cur = np.concatenate([data.mocap_pos.ravel(), data.mocap_quat.ravel()])
        if init.shape == cur.shape and not np.array_equal(init, cur):
            found["mocap"] = cur.copy()
    for name in ("xfrc_applied", "qfrc_applied"):
        arr = getattr(data, name)
        if np.any(arr):
            found[name] = arr.copy()
    return found


def record_controls(n_steps: int, ctrl_seq: np.ndarray | None = None,
                    model: mujoco.MjModel | None = None) -> ControlRecord:
    """Step the model and record one ctrl row per step, plus any other inputs used."""
    model = model or load_model()
    if ctrl_seq is None:
        ctrl_seq = forward_ctrl(n_steps)
    ctrl_seq = np.asarray(ctrl_seq, dtype=float)
    if ctrl_seq.shape != (n_steps, model.nu):
        raise ValueError(f"ctrl_seq must have shape {(n_steps, model.nu)}, got {ctrl_seq.shape}")
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    rows = np.empty((n_steps, model.nu))
    other: dict[str, list[tuple[int, np.ndarray]]] = {}
    for i in range(n_steps):
        data.ctrl[:] = ctrl_seq[i]
        rows[i] = data.ctrl
        for name, arr in other_input_arrays(model, data).items():
            other.setdefault(name, []).append((i, arr))
        mujoco.mj_step(model, data)
    rec_other = {k: np.array([[s, *a.ravel()] for s, a in v]) for k, v in other.items()}
    return ControlRecord(np.arange(n_steps, dtype=int), rows, rec_other)


def assert_no_other_inputs(record: ControlRecord) -> None:
    """Fail if the fixture run used mocap, xfrc_applied or qfrc_applied."""
    if record.other_inputs:
        raise AssertionError(f"unexpected applied inputs: {sorted(record.other_inputs)}")
