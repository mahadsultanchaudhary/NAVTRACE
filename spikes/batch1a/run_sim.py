"""Task 1.2: load the fixture model and step it with a scripted control sequence.

No checkpoint, save or replay logic here (later tasks).
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
FIXTURE = ROOT / "tests" / "fixtures" / "models" / "tiny_diffdrive.xml"
BASE_BODY = "base"


@dataclass
class SimResult:
    """Per-step measurements taken after each mj_step. Row i is Step_Index i+1."""

    sim_time: np.ndarray    # (N,)
    base_pos: np.ndarray    # (N, 3) x, y, z
    base_yaw: np.ndarray    # (N,)
    base_lin_vel: np.ndarray  # (N, 3) world frame
    joint_qpos: np.ndarray  # (N, nq - 7): wheel joints
    joint_qvel: np.ndarray  # (N, nv - 6)
    ctrl: np.ndarray        # (N, nu) control applied for each step


def load_model(path: Path = FIXTURE) -> mujoco.MjModel:
    return mujoco.MjModel.from_xml_path(str(path))


def forward_ctrl(n_steps: int, speed: float = 20.0) -> np.ndarray:
    """Scripted sequence: both wheels at the same velocity (drive forward)."""
    return np.full((n_steps, 2), speed)


def run(n_steps: int, ctrl_seq: np.ndarray | None = None,
        model: mujoco.MjModel | None = None) -> SimResult:
    """Step the model n_steps times, applying ctrl_seq[i] at step i."""
    model = model or load_model()
    if ctrl_seq is None:
        ctrl_seq = forward_ctrl(n_steps)
    ctrl_seq = np.asarray(ctrl_seq, dtype=float)
    if ctrl_seq.shape != (n_steps, model.nu):
        raise ValueError(f"ctrl_seq must have shape {(n_steps, model.nu)}, got {ctrl_seq.shape}")

    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, BASE_BODY)

    t = np.empty(n_steps)
    pos = np.empty((n_steps, 3))
    yaw = np.empty(n_steps)
    vel = np.empty((n_steps, 3))
    jq = np.empty((n_steps, model.nq - 7))
    jv = np.empty((n_steps, model.nv - 6))
    for i in range(n_steps):
        data.ctrl[:] = ctrl_seq[i]
        mujoco.mj_step(model, data)
        t[i] = data.time
        pos[i] = data.xpos[bid]
        w, x, y, z = data.xquat[bid]
        yaw[i] = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        vel[i] = data.qvel[:3]
        jq[i] = data.qpos[7:]
        jv[i] = data.qvel[6:]
    return SimResult(t, pos, yaw, vel, jq, jv, ctrl_seq.copy())
