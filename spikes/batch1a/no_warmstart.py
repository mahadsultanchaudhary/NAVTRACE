"""Informational variant for task 1.10/1.11: restore a checkpoint WITHOUT the warm-start
part (signature mjSTATE_FULLPHYSICS: time, qpos, qvel, act) in a fresh `spawn` process, then
replay the recorded controls exactly like replay.py. The saved checkpoint (an
mjSTATE_INTEGRATION vector) is loaded into scratch data and the PHYSICS subset is
extracted, so the recording format is unchanged. Result is returned as a ReplayResult.
"""
from __future__ import annotations
import json
import multiprocessing as mp
import os
from pathlib import Path
import mujoco
import numpy as np
from spikes.batch1a.checkpoints import SIG
from spikes.batch1a.replay import ReplayResult
from spikes.batch1a.restore import CheckpointSelection
from spikes.batch1a.run_sim import FIXTURE
from spikes.batch1a.save import measure
PHYSICS_SIG = mujoco.mjtState.mjSTATE_FULLPHYSICS
def _child(conn, recording_dir: str, selection: CheckpointSelection, model_path: str) -> None:
    try:
        rd = Path(recording_dir)
        meta = json.loads((rd / "metadata.json").read_text())
        with np.load(rd / "recording.npz") as z:
            saved, ctrl = z[selection.array], z["ctrl"]
        model = mujoco.MjModel.from_xml_path(model_path)
        scratch = mujoco.MjData(model)
        mujoco.mj_setState(model, scratch, saved, SIG)
        phys = np.empty(mujoco.mj_stateSize(model, PHYSICS_SIG))
        mujoco.mj_getState(model, scratch, phys, PHYSICS_SIG)
        data = mujoco.MjData(model)
        mujoco.mj_resetData(model, data)
        mujoco.mj_setState(model, data, phys, PHYSICS_SIG)
        mujoco.mj_forward(model, data)
        start, end = selection.step, int(meta["n_steps"])
        rows, steps = [measure(data)], [start]
        for k in range(start, end):
            data.ctrl[:] = ctrl[k]
            mujoco.mj_step(model, data)
            rows.append(measure(data))
            steps.append(k + 1)
        conn.send(ReplayResult(True, None, np.array(steps, dtype=int), np.array(rows),
                               start_step=start, end_step=end, child_pid=os.getpid(),
                               details={"signature": PHYSICS_SIG.name}))
    except Exception as exc:
        conn.send(ReplayResult(False, f"{type(exc).__name__}: {exc}", child_pid=os.getpid()))
    finally:
        conn.close()
def replay_without_warmstart(recording_dir: Path, selection: CheckpointSelection,
                             model_path: Path = FIXTURE, timeout: float = 120.0) -> ReplayResult:
    ctx = mp.get_context("spawn")
    parent, child = ctx.Pipe(duplex=False)
    proc = ctx.Process(target=_child, args=(child, str(recording_dir), selection, str(model_path)))
    proc.start()
    child.close()
    try:
        if not parent.poll(timeout):
            proc.kill()
            return ReplayResult(False, "replay process timed out")
        return parent.recv()
    except EOFError:
        return ReplayResult(False, "replay process ended without a result")
    finally:
        proc.join(10)
        if proc.is_alive():
            proc.kill()
            proc.join()
        parent.close()
