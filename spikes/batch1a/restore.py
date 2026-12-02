"""Task 1.7: select the Replay_Start_Checkpoint and restore it in a fresh process.

Selection (Requirement 32.3 to 32.5): the latest checkpoint with
time <= trigger_time - nominal_pre_event_window, else the Step_Index 0 checkpoint.
The comparison is done on integer Step_Index (trigger_step - window_steps) because
simulation time is step * timestep; this avoids float noise exactly on a checkpoint
boundary. A window longer than the run gives a negative threshold, so step 0 is used.

Restore (Requirements 21.1, 21.2): a `spawn`ed child that has never stepped a
simulation reads metadata.json and recording.npz from disk (it receives only paths and
the selection, never objects), verifies the model file SHA-256 against the recorded
hash, recompiles the model, mj_resetData, then mj_setState with mjSTATE_INTEGRATION.
No stepping happens here (replay is task 1.8).
"""
from __future__ import annotations
import multiprocessing as mp
import os
from dataclasses import dataclass, field
from pathlib import Path
import mujoco
import numpy as np
from spikes.batch1a.checkpoints import SIG
from spikes.batch1a.run_sim import FIXTURE
from spikes.batch1a.save import load, sha256_file


@dataclass(frozen=True)
class CheckpointSelection:
    array: str            # key of the checkpoint array in recording.npz
    step: int             # Step_Index of the checkpoint
    sim_time: float
    trigger_step: int
    nominal_pre_event_s: float
    fallback_to_step_0: bool   # no checkpoint satisfied the rule, step 0 used


@dataclass
class RestoreResult:
    ok: bool
    error: str | None = None
    state: np.ndarray | None = None       # mj_getState of the restored data
    sim_time: float | None = None
    step: int | None = None               # Step_Index of the restored checkpoint
    child_pid: int | None = None
    stepped_before_restore: bool = False  # always False: the child never steps
    details: dict = field(default_factory=dict)


def select_replay_start(meta: dict, trigger_step: int,
                        nominal_pre_event_s: float) -> CheckpointSelection:
    """Pick the Replay_Start_Checkpoint from checkpoint metadata (no arrays needed)."""
    dt = float(meta["timestep"])
    if trigger_step < 0 or trigger_step > int(meta["n_steps"]):
        raise ValueError(f"trigger_step {trigger_step} outside run 0..{meta['n_steps']}")
    if nominal_pre_event_s < 0:
        raise ValueError("nominal_pre_event_s must not be negative")
    cps = sorted(meta["checkpoints"], key=lambda c: c["step"])
    if not cps or cps[0]["step"] != 0:
        raise ValueError("recording has no Step_Index 0 checkpoint")
    threshold = trigger_step - round(nominal_pre_event_s / dt)
    eligible = [c for c in cps if c["step"] <= threshold]
    chosen = eligible[-1] if eligible else cps[0]
    return CheckpointSelection(chosen["array"], int(chosen["step"]), float(chosen["sim_time"]),
                               trigger_step, nominal_pre_event_s, not eligible)


def _restore_child(conn, recording_dir: str, selection: CheckpointSelection,
                   model_path: str) -> None:
    try:
        meta, arrays = load(Path(recording_dir))
        mpath = Path(model_path)
        actual = sha256_file(mpath)
        if actual != meta["model_hash"]:
            conn.send(RestoreResult(False, f"model hash mismatch: recorded {meta['model_hash']}, "
                                           f"file {actual}", child_pid=os.getpid()))
            return
        if mujoco.mj_versionString() != meta["mujoco_version"]:
            conn.send(RestoreResult(False, f"MuJoCo version mismatch: recorded "
                                           f"{meta['mujoco_version']}, running "
                                           f"{mujoco.mj_versionString()}", child_pid=os.getpid()))
            return
        model = mujoco.MjModel.from_xml_path(str(mpath))
        saved = arrays[selection.array]
        size = mujoco.mj_stateSize(model, SIG)
        if saved.shape != (size,):
            conn.send(RestoreResult(False, f"checkpoint size {saved.shape} does not match "
                                           f"model state size {size}", child_pid=os.getpid()))
            return
        data = mujoco.MjData(model)
        mujoco.mj_resetData(model, data)
        mujoco.mj_setState(model, data, saved, SIG)
        state = np.empty(size)
        mujoco.mj_getState(model, data, state, SIG)
        conn.send(RestoreResult(True, None, state, float(data.time), selection.step,
                                os.getpid(), False,
                                {"model_hash": actual, "mujoco_version": mujoco.mj_versionString()}))
    except Exception as exc:  # reported as data, not a bare crash
        conn.send(RestoreResult(False, f"{type(exc).__name__}: {exc}", child_pid=os.getpid()))
    finally:
        conn.close()


def restore_in_fresh_process(recording_dir: Path, selection: CheckpointSelection,
                             model_path: Path = FIXTURE, timeout: float = 60.0) -> RestoreResult:
    """Restore `selection` in a spawned process. Errors come back as ok=False."""
    ctx = mp.get_context("spawn")
    parent, child = ctx.Pipe(duplex=False)
    proc = ctx.Process(target=_restore_child,
                       args=(child, str(recording_dir), selection, str(model_path)))
    proc.start()
    child.close()
    try:
        if not parent.poll(timeout):
            proc.kill()
            return RestoreResult(False, "restore process timed out")
        try:
            return parent.recv()
        except EOFError:
            return RestoreResult(False, "restore process ended without a result")
    finally:
        proc.join(10)
        if proc.is_alive():
            proc.kill()
            proc.join()
        parent.close()
