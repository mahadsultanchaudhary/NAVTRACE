"""One MuJoCo simulation session: model, data, control profile and measurement extraction.

All MuJoCo calls for the running and replaying of a built-in example live here, so the worker
and the replay process step the physics through the same code.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping

import mujoco
import numpy as np

from navtrace.control.diff_drive import DiffDriveConfig, WaypointFollower

STATE_SIG = mujoco.mjtState.mjSTATE_INTEGRATION
# Measurement columns, one row per measured state.
MEASUREMENT_FIELDS = ("step", "sim_time", "x", "y", "yaw", "vx", "vy", "wz",
                      "left_q", "right_q", "left_qd", "right_qd", "cmd_speed", "contacts")


def yaw_from_quat(q: np.ndarray) -> float:
    w, x, y, z = (float(v) for v in q)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


@dataclass
class SimSession:
    model: mujoco.MjModel
    data: mujoco.MjData
    robot: Mapping[str, Any]
    follower: WaypointFollower | None
    step_index: int = 0
    base_z0: float = 0.0

    @staticmethod
    def open(model_path: Path, robot: Mapping[str, Any], profile: DiffDriveConfig | None) -> "SimSession":
        model = mujoco.MjModel.from_xml_path(str(model_path))
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        sess = SimSession(model, data, robot, WaypointFollower(profile) if profile else None)
        sess.base_z0 = float(data.qpos[sess._base_addr()[0] + 2])
        return sess

    # ---- addresses
    def _qadr(self, joint: str) -> int:
        return int(self.model.joint(joint).qposadr[0])

    def _dadr(self, joint: str) -> int:
        return int(self.model.joint(joint).dofadr[0])

    @property
    def sim_time(self) -> float:
        return float(self.data.time)

    @property
    def timestep(self) -> float:
        return float(self.model.opt.timestep)

    def _base_addr(self) -> tuple[int, int]:
        """(qpos address, dof address) of the base free joint. Positions come from qpos, not xpos,
        because xpos lags the state by one step right after mj_step."""
        b = self.model.body(self.robot["base_body"])
        j = int(self.model.body_jntadr[b.id])
        return int(self.model.jnt_qposadr[j]), int(self.model.jnt_dofadr[j])

    # ---- control
    def compute_ctrl(self) -> np.ndarray:
        """Control row for the current state (applied at state k, produces state k+1)."""
        ctrl = np.zeros(self.model.nu)
        if self.follower is None:
            return ctrl
        qa, _ = self._base_addr()
        q = self.data.qpos
        yaw = yaw_from_quat(q[qa + 3:qa + 7])
        left, right = self.follower.wheel_targets(float(q[qa]), float(q[qa + 1]), yaw, self.sim_time)
        ctrl[int(self.model.actuator(self.robot["left_actuator"]).id)] = left * float(self.robot.get("left_sign", 1.0))
        ctrl[int(self.model.actuator(self.robot["right_actuator"]).id)] = right * float(self.robot.get("right_sign", 1.0))
        return ctrl

    def base_problem(self, max_drop_m: float = 1.0) -> str | None:
        """A readable reason when the base fell far below its start height or the state is not finite."""
        qa, _ = self._base_addr()
        z = float(self.data.qpos[qa + 2])
        if not math.isfinite(z) or not bool(np.all(np.isfinite(self.data.qpos[qa:qa + 3]))):
            return "The simulation state became invalid (not a finite number)."
        if z < self.base_z0 - max_drop_m:
            return (f"The robot base fell more than {max_drop_m:g} m below its start height. "
                    "The model may have no floor or no support under the wheels.")
        return None

    def step(self, ctrl: np.ndarray) -> None:
        self.data.ctrl[:] = ctrl
        mujoco.mj_step(self.model, self.data)
        self.step_index += 1

    # ---- measurement of the current state
    def measure(self, cmd_speed: float = 0.0) -> tuple[float, ...]:
        d = self.data
        qa, free_dof = self._base_addr()
        lq, rq = self._qadr(self.robot["left_wheel_joint"]), self._qadr(self.robot["right_wheel_joint"])
        ld, rd = self._dadr(self.robot["left_wheel_joint"]), self._dadr(self.robot["right_wheel_joint"])
        return (float(self.step_index), float(d.time), float(d.qpos[qa]), float(d.qpos[qa + 1]),
                yaw_from_quat(d.qpos[qa + 3:qa + 7]), float(d.qvel[free_dof]), float(d.qvel[free_dof + 1]),
                float(d.qvel[free_dof + 5]), float(d.qpos[lq]), float(d.qpos[rq]),
                float(d.qvel[ld]), float(d.qvel[rd]), float(cmd_speed), float(d.ncon))

    # ---- state capture and restore
    def state_size(self) -> int:
        return int(mujoco.mj_stateSize(self.model, STATE_SIG))

    def get_state(self) -> np.ndarray:
        out = np.empty(self.state_size())
        mujoco.mj_getState(self.model, self.data, out, STATE_SIG)
        return out

    def set_state(self, state: np.ndarray, step_index: int) -> None:
        mujoco.mj_resetData(self.model, self.data)
        mujoco.mj_setState(self.model, self.data, np.asarray(state, dtype=float), STATE_SIG)
        mujoco.mj_forward(self.model, self.data)
        self.step_index = step_index
