"""Task 1.3: capture mjSTATE_INTEGRATION checkpoints at step 0 and every interval.
A checkpoint at step n is the state after n steps (step 0 = before any step).
Interval is a parameter (1.0 s sim time is the OQ-7 proposal, pending approval).
"""
from __future__ import annotations
from dataclasses import dataclass
import mujoco
import numpy as np
from spikes.batch1a.run_sim import forward_ctrl, load_model

SIG = mujoco.mjtState.mjSTATE_INTEGRATION
DEFAULT_INTERVAL_S = 1.0


@dataclass
class Checkpoint:
    step: int
    sim_time: float
    state: np.ndarray  # mj_getState vector, size mj_stateSize(model, SIG)


def interval_steps(model: mujoco.MjModel, interval_s: float) -> int:
    k = round(interval_s / model.opt.timestep)
    if interval_s <= 0 or k < 1:
        raise ValueError("interval_s must be at least one timestep")
    return k


def capture(model: mujoco.MjModel, data: mujoco.MjData, step: int) -> Checkpoint:
    state = np.empty(mujoco.mj_stateSize(model, SIG))
    mujoco.mj_getState(model, data, state, SIG)
    return Checkpoint(step, float(data.time), state)


def run_with_checkpoints(n_steps: int, ctrl_seq: np.ndarray | None = None,
                         model: mujoco.MjModel | None = None,
                         interval_s: float = DEFAULT_INTERVAL_S) -> list[Checkpoint]:
    """Step n_steps; checkpoint at step 0 and whenever step % interval_steps == 0."""
    model = model or load_model()
    k = interval_steps(model, interval_s)
    if ctrl_seq is None:
        ctrl_seq = forward_ctrl(n_steps)
    ctrl_seq = np.asarray(ctrl_seq, dtype=float)
    if ctrl_seq.shape != (n_steps, model.nu):
        raise ValueError(f"ctrl_seq must have shape {(n_steps, model.nu)}, got {ctrl_seq.shape}")
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    cps = [capture(model, data, 0)]
    for i in range(n_steps):
        data.ctrl[:] = ctrl_seq[i]
        mujoco.mj_step(model, data)
        if (i + 1) % k == 0:
            cps.append(capture(model, data, i + 1))
    return cps
