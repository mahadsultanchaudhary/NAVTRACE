"""Task 1.8: replay the recorded controls in order from a restored checkpoint.

A `spawn`ed child that has never stepped a simulation receives only paths and the
checkpoint selection. It loads the recording from disk, verifies the model hash and
MuJoCo version, recompiles the model, restores the checkpoint with
mj_setState(mjSTATE_INTEGRATION), then for each Step_Index k from the checkpoint step
to the end step: emits measure(data) for state k, sets data.ctrl = recorded ctrl row k
and calls mj_step once. After the last step one final measurement is emitted, so the
output has exactly end_step - start_step + 1 rows (state start .. state end).

Only the checkpoint array and the ctrl rows are read from the recording. The recorded
measurements array is never read, so replayed measurements come from stepped physics
only (Requirements 21.3, 21.4).
"""
from __future__ import annotations

import multiprocessing as mp
import os
import platform
from dataclasses import dataclass, field
from pathlib import Path

import mujoco
import numpy as np

from spikes.batch1a.checkpoints import SIG
from spikes.batch1a.restore import CheckpointSelection
from spikes.batch1a.run_sim import FIXTURE
from spikes.batch1a.save import measure, sha256_file


@dataclass
class ReplayResult:
    ok: bool
    error: str | None = None
    step_index: np.ndarray | None = None     # (M,) int, start..end, one per measurement row
    measurements: np.ndarray | None = None   # (M, n_columns) from stepped physics
    applied_ctrl_steps: np.ndarray | None = None  # (M-1,) ctrl row index applied, in order
    applied_ctrl: np.ndarray | None = None   # (M-1, nu) data.ctrl read back before each step
    start_step: int | None = None
    end_step: int | None = None
    child_pid: int | None = None
    stepped_before_restore: bool = False     # always False: the child never steps first
    details: dict = field(default_factory=dict)
    environment: dict | None = None          # measured in the replay child process


def child_environment() -> dict:
    """MuJoCo version, CPU architecture and OS of the process that calls this."""
    return {"mujoco_version": mujoco.mj_versionString(),
            "cpu_arch": platform.machine(), "os": platform.system()}


def _replay_child(conn, recording_dir: str, selection: CheckpointSelection, model_path: str,
                  end_step: int | None, test_only_ctrl_override: np.ndarray | None) -> None:
    try:
        # Imported lazily so the child reads only what replay needs.
        meta = __import__("json").loads((Path(recording_dir) / "metadata.json").read_text())
        mpath = Path(model_path)
        actual = sha256_file(mpath)
        if actual != meta["model_hash"]:
            conn.send(ReplayResult(False, f"model hash mismatch: recorded {meta['model_hash']}, "
                                          f"file {actual}", child_pid=os.getpid()))
            return
        if mujoco.mj_versionString() != meta["mujoco_version"]:
            conn.send(ReplayResult(False, f"MuJoCo version mismatch: recorded "
                                          f"{meta['mujoco_version']}, running "
                                          f"{mujoco.mj_versionString()}", child_pid=os.getpid()))
            return
        # Load ONLY the checkpoint and ctrl arrays; never the recorded measurements.
        with np.load(Path(recording_dir) / "recording.npz") as z:
            saved = z[selection.array]
            ctrl = z["ctrl"]
            ctrl_idx = z["ctrl_step_index"]
        n_steps = int(meta["n_steps"])
        start = int(selection.step)
        end = n_steps if end_step is None else int(end_step)
        if not (start <= end <= n_steps):
            conn.send(ReplayResult(False, f"end_step {end} outside {start}..{n_steps}",
                                   child_pid=os.getpid()))
            return
        if not np.array_equal(ctrl_idx, np.arange(len(ctrl_idx))) or len(ctrl) != n_steps:
            conn.send(ReplayResult(False, "control history is not one contiguous row per step",
                                   child_pid=os.getpid()))
            return
        if test_only_ctrl_override is not None:  # TEST-ONLY, see replay_in_fresh_process
            if test_only_ctrl_override.shape != ctrl.shape:
                conn.send(ReplayResult(False, "ctrl override shape mismatch",
                                       child_pid=os.getpid()))
                return
            ctrl = test_only_ctrl_override
        model = mujoco.MjModel.from_xml_path(str(mpath))
        size = mujoco.mj_stateSize(model, SIG)
        if saved.shape != (size,):
            conn.send(ReplayResult(False, f"checkpoint size {saved.shape} does not match "
                                          f"model state size {size}", child_pid=os.getpid()))
            return
        data = mujoco.MjData(model)
        mujoco.mj_resetData(model, data)
        mujoco.mj_setState(model, data, saved, SIG)
        mujoco.mj_forward(model, data)  # same preparation as record(); no step taken
        rows = [measure(data)]
        steps = [start]
        applied_steps: list[int] = []
        applied: list[np.ndarray] = []
        for k in range(start, end):
            data.ctrl[:] = ctrl[k]
            applied_steps.append(k)
            applied.append(data.ctrl.copy())
            mujoco.mj_step(model, data)
            rows.append(measure(data))
            steps.append(k + 1)
        nu = model.nu
        conn.send(ReplayResult(
            True, None, np.array(steps, dtype=int), np.array(rows),
            np.array(applied_steps, dtype=int), np.array(applied).reshape(len(applied), nu),
            start, end, os.getpid(), False,
            {"model_hash": actual, "mujoco_version": mujoco.mj_versionString(),
             "ctrl_overridden": test_only_ctrl_override is not None},
            child_environment()))
    except Exception as exc:  # reported as data, not a bare crash
        conn.send(ReplayResult(False, f"{type(exc).__name__}: {exc}", child_pid=os.getpid()))
    finally:
        conn.close()


def replay_in_fresh_process(recording_dir: Path, selection: CheckpointSelection,
                            model_path: Path = FIXTURE, end_step: int | None = None,
                            timeout: float = 120.0,
                            test_only_ctrl_override: np.ndarray | None = None) -> ReplayResult:
    """Replay from `selection` to `end_step` (default: end of recording) in a spawned process.

    `test_only_ctrl_override` is TEST-ONLY (task 1.9 comparison tests): an (N, nu) array
    used instead of the recorded ctrl. Real replay never passes it.
    """
    ctx = mp.get_context("spawn")
    parent, child = ctx.Pipe(duplex=False)
    proc = ctx.Process(target=_replay_child,
                       args=(child, str(recording_dir), selection, str(model_path),
                             end_step, test_only_ctrl_override))
    proc.start()
    child.close()
    try:
        if not parent.poll(timeout):
            proc.kill()
            return ReplayResult(False, "replay process timed out")
        try:
            return parent.recv()
        except EOFError:
            return ReplayResult(False, "replay process ended without a result")
    finally:
        proc.join(10)
        if proc.is_alive():
            proc.kill()
            proc.join()
        parent.close()
