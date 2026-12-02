"""Task 1.9: compare original and replayed measurements per signal.

Alignment: original measurements row k is Step_Index k (see save.py). The replay
reports its own Step_Index per row. Only the overlapping Step_Index range is compared.

Per signal: maximum absolute difference, RMS difference, and the first Step_Index whose
absolute difference is beyond the tolerance (None if never). A NaN difference counts as
beyond tolerance. The yaw difference is wrapped to (-pi, pi] so a 2*pi jump is not
reported as drift.

Result, one of three families:
  * Same environment (MuJoCo version, OS and CPU architecture all equal between record
    and replay): "Matched" (every signal within tolerance) or "Different" (names each
    exceeding signal and its first step).
  * Any of those three differs: "Environment differs \u2014 comparison only". The numerical
    differences per signal are still computed and reported, but replay verification is
    NOT claimed, whatever the numbers are. No looser cross-environment tolerance is used.
  * Missing or incompatible evidence (failed replay, no overlap, missing columns, model
    hash mismatch): "Replay unavailable".
This is tolerance-checked reproduction, not a claim of bit-identical results.

Default tolerances (approved by the user at Checkpoint 2; configurable
through the `tolerances` argument, a dict of column name -> tolerance):
  * base_x, base_y, base_z                 1e-6 m
  * base_yaw, left/right_wheel_qpos        1e-6 rad
  * lin_vel_x/y/z                          1e-5 m/s      (approved)
  * left/right_wheel_qvel                  1e-5 rad/s    (approved)
  * sim_time                               1e-9 s        (approved)
Velocity tolerance is 10x the position tolerance: velocity is the step-to-step change of
position divided by a small timestep, so it amplifies position noise.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from spikes.batch1a.replay import ReplayResult, child_environment

DEFAULT_TOLERANCES: dict[str, float] = {
    "sim_time": 1e-9,
    "base_x": 1e-6, "base_y": 1e-6, "base_z": 1e-6,
    "base_yaw": 1e-6,
    "lin_vel_x": 1e-5, "lin_vel_y": 1e-5, "lin_vel_z": 1e-5,
    "left_wheel_qpos": 1e-6, "right_wheel_qpos": 1e-6,
    "left_wheel_qvel": 1e-5, "right_wheel_qvel": 1e-5,
}
ANGLE_COLUMNS = {"base_yaw"}
MATCHED = "Matched"
DIFFERENT = "Different"
ENV_DIFFERS = "Environment differs \u2014 comparison only"
UNAVAILABLE = "Replay unavailable"

NOTE_SAME = ("Tolerance-checked reproduction: the replay is compared with the record "
             "within the listed tolerances. Bit-identical results are not claimed.")
NOTE_DIFFERENT_ENV = ("The environment of the record and of the replay differ. "
                      "Numerical differences are expected. The differences are reported "
                      "for information only; replay verification is not claimed.")


@dataclass
class SignalMetrics:
    name: str
    max_abs_diff: float
    rms_diff: float
    tolerance: float
    first_step_beyond_tolerance: int | None
    within_tolerance: bool


@dataclass
class ComparisonResult:
    status: str
    reason: str | None = None
    signals: list[SignalMetrics] = field(default_factory=list)
    exceeding: list[tuple[str, int | None]] = field(default_factory=list)
    compared_steps: tuple[int, int] | None = None
    n_compared: int = 0
    environment_original: dict = field(default_factory=dict)
    environment_replay: dict = field(default_factory=dict)
    environment_differs: bool = False
    differing_fields: list[str] = field(default_factory=list)
    note: str = NOTE_SAME


def signal_metrics(name: str, original: np.ndarray, replayed: np.ndarray,
                   step_index: np.ndarray, tolerance: float,
                   angle: bool = False) -> SignalMetrics:
    """Metrics for one signal over aligned 1-D arrays (one value per Step_Index)."""
    diff = np.asarray(replayed, dtype=float) - np.asarray(original, dtype=float)
    if angle:
        diff = (diff + np.pi) % (2 * np.pi) - np.pi
    absd = np.abs(diff)
    beyond = ~(absd <= tolerance)  # NaN counts as beyond
    first = int(step_index[np.argmax(beyond)]) if beyond.any() else None
    return SignalMetrics(name, float(np.max(absd)), float(np.sqrt(np.mean(diff ** 2))),
                         float(tolerance), first, not bool(beyond.any()))


def current_environment() -> dict:
    return child_environment()


def original_environment(meta: dict) -> dict:
    p = meta.get("platform", {})
    return {"mujoco_version": meta.get("mujoco_version"),
            "cpu_arch": p.get("cpu_arch"), "os": p.get("os")}


def compare(meta: dict, original_measurements: np.ndarray, replay: ReplayResult,
            tolerances: dict[str, float] | None = None,
            replay_environment: dict | None = None) -> ComparisonResult:
    """Compare a saved recording with a ReplayResult.

    `meta` is the metadata dict from save.load(); `original_measurements` the
    "measurements" array (row k = Step_Index k). `replay_environment` defaults to the
    environment measured inside the replay child process (`replay.environment`); only if
    that is absent (synthetic results) the current process is used.
    """
    env_o = original_environment(meta)
    env_r = replay_environment or replay.environment or current_environment()
    differing = [k for k in ("mujoco_version", "cpu_arch", "os") if env_o.get(k) != env_r.get(k)]
    base = dict(environment_original=env_o, environment_replay=env_r,
                environment_differs=bool(differing), differing_fields=differing,
                note=NOTE_DIFFERENT_ENV if differing else NOTE_SAME)

    if not replay.ok:
        return ComparisonResult(UNAVAILABLE, f"replay failed: {replay.error}", **base)
    if replay.measurements is None or replay.step_index is None or len(replay.step_index) == 0:
        return ComparisonResult(UNAVAILABLE, "replay returned no measurements", **base)

    columns = list(meta["recording_arrays"]["measurement_columns"])
    orig = np.asarray(original_measurements, dtype=float)
    rep = np.asarray(replay.measurements, dtype=float)
    if orig.ndim != 2 or orig.shape[1] != len(columns) or rep.ndim != 2 \
            or rep.shape[1] != len(columns):
        return ComparisonResult(UNAVAILABLE,
                                "measurement columns of record and replay do not match", **base)

    orig_steps = np.arange(orig.shape[0])  # row k = Step_Index k
    rep_steps = np.asarray(replay.step_index, dtype=int)
    lo = max(int(orig_steps[0]), int(rep_steps[0]))
    hi = min(int(orig_steps[-1]), int(rep_steps[-1]))
    if lo > hi:
        return ComparisonResult(
            UNAVAILABLE,
            f"step ranges do not overlap: record {int(orig_steps[0])}..{int(orig_steps[-1])}, "
            f"replay {int(rep_steps[0])}..{int(rep_steps[-1])}", **base)

    steps = np.arange(lo, hi + 1)
    o = orig[np.searchsorted(orig_steps, steps)]
    r = rep[np.searchsorted(rep_steps, steps)]
    tol = dict(DEFAULT_TOLERANCES)
    tol.update(tolerances or {})
    missing = [c for c in columns if c not in tol]
    if missing:
        return ComparisonResult(UNAVAILABLE, f"no tolerance defined for: {missing}", **base)

    signals = [signal_metrics(c, o[:, i], r[:, i], steps, tol[c], c in ANGLE_COLUMNS)
               for i, c in enumerate(columns)]
    exceeding = [(s.name, s.first_step_beyond_tolerance) for s in signals
                 if not s.within_tolerance]
    if differing:
        status = ENV_DIFFERS
    else:
        status = DIFFERENT if exceeding else MATCHED
    return ComparisonResult(status, None, signals, exceeding, (lo, hi), len(steps), **base)
