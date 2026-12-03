"""Replay comparator: per-signal differences, the approved tolerances and the four outcomes. Pure logic."""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Mapping, Sequence

import numpy as np

from navtrace.core.types import ComparisonResult

# Approved Replay_Tolerances (Checkpoint 2, OQ-19).
TOLERANCES: Mapping[str, float] = {
    "position_m": 1e-6, "joint_angle_rad": 1e-6, "yaw_rad": 1e-6,
    "linear_velocity": 1e-5, "angular_velocity": 1e-5, "sim_time_s": 1e-9,
}
# Measurement column -> (signal label, tolerance key, is_angle)
SIGNALS: Mapping[str, tuple[str, str, bool]] = {
    "sim_time": ("simulation time", "sim_time_s", False),
    "x": ("base x", "position_m", False), "y": ("base y", "position_m", False),
    "yaw": ("base yaw", "yaw_rad", True),
    "vx": ("base linear velocity x", "linear_velocity", False),
    "vy": ("base linear velocity y", "linear_velocity", False),
    "wz": ("base angular velocity z", "angular_velocity", False),
    "left_q": ("left wheel angle", "joint_angle_rad", False),
    "right_q": ("right wheel angle", "joint_angle_rad", False),
    "left_qd": ("left wheel velocity", "angular_velocity", False),
    "right_qd": ("right wheel velocity", "angular_velocity", False),
}


def wrap_diff(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Difference a - b wrapped into (-pi, pi]."""
    d = np.mod(a - b + math.pi, 2.0 * math.pi) - math.pi
    return np.where(d <= -math.pi, d + 2.0 * math.pi, d)


@dataclass(frozen=True)
class SignalDiff:
    signal: str
    max_abs: float
    rms: float
    tolerance: float
    first_exceeding_step: int | None
    within: bool


@dataclass(frozen=True)
class Environment:
    mujoco_version: str
    os: str
    cpu: str


@dataclass(frozen=True)
class Comparison:
    result: ComparisonResult
    reason: str = ""
    diffs: tuple[SignalDiff, ...] = ()
    compared_steps: int = 0
    exceeding: tuple[str, ...] = ()
    environment_differences: tuple[str, ...] = ()
    tolerances: Mapping[str, float] = field(default_factory=lambda: dict(TOLERANCES))


def environment_differences(recorded: Environment, current: Environment) -> tuple[str, ...]:
    out = []
    for name in ("mujoco_version", "os", "cpu"):
        a, b = getattr(recorded, name), getattr(current, name)
        if a != b:
            out.append(f"{name}: recorded {a}, replay {b}")
    return tuple(out)


def compare(columns: Sequence[str], recorded: np.ndarray, replayed: np.ndarray,
            recorded_env: Environment, replay_env: Environment) -> Comparison:
    """Compare rows by step. Both arrays have `columns`; column 'step' identifies the rows.

    Matched or Different only when the environment equals the record. A different environment gives
    'Environment differs - comparison only' and never claims verification.
    """
    if recorded.size == 0 or replayed.size == 0:
        return Comparison(ComparisonResult.REPLAY_UNAVAILABLE, "No recorded or replayed measurements to compare.")
    ci = {c: i for i, c in enumerate(columns)}
    rec = {int(r[ci["step"]]): r for r in recorded}
    rep = {int(r[ci["step"]]): r for r in replayed}
    steps = sorted(set(rec) & set(rep))
    if not steps:
        return Comparison(ComparisonResult.REPLAY_UNAVAILABLE, "Recorded and replayed steps do not overlap.")
    a = np.array([rec[s] for s in steps])
    b = np.array([rep[s] for s in steps])
    diffs, exceeding = [], []
    for col, (label, tol_key, is_angle) in SIGNALS.items():
        d = wrap_diff(b[:, ci[col]], a[:, ci[col]]) if is_angle else b[:, ci[col]] - a[:, ci[col]]
        ad = np.abs(d)
        tol = TOLERANCES[tol_key]
        over = np.nonzero(ad > tol)[0]
        within = over.size == 0
        diffs.append(SignalDiff(label, float(ad.max()), float(math.sqrt(float(np.mean(d * d)))), tol,
                                None if within else steps[int(over[0])], within))
        if not within:
            exceeding.append(label)
    env_diff = environment_differences(recorded_env, replay_env)
    if env_diff:
        return Comparison(ComparisonResult.ENVIRONMENT_DIFFERS,
                          "MuJoCo version, operating system or CPU architecture differs from the record; replay is not verified.",
                          tuple(diffs), len(steps), tuple(exceeding), env_diff)
    if exceeding:
        return Comparison(ComparisonResult.DIFFERENT, "At least one signal exceeds its tolerance.",
                          tuple(diffs), len(steps), tuple(exceeding))
    return Comparison(ComparisonResult.MATCHED, "Every compared signal is within its tolerance.", tuple(diffs), len(steps))
