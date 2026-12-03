"""Simulation worker: runs in a separate `spawn` process, steps MuJoCo, never writes to disk.

It loads a built-in example by id or a RunSource resolved by the server from a managed project (compiled
as data, never executed), applies the differential-drive profile, and sends
enveloped messages to the main process. A crash or a kill leaves everything already sent readable.
"""
from __future__ import annotations

import queue
import time
from pathlib import Path
from typing import Any

from navtrace.control.diff_drive import DiffDriveConfig, validate
from navtrace.sim import protocol as P
from navtrace.sim.run_source import RunSource, example_source
from navtrace.sim.session import SimSession


class _Sender:
    def __init__(self, run_id: str, queues: dict[str, Any]) -> None:
        self.run_id, self.queues = run_id, queues
        self.seq = {t: 0 for t in P.MESSAGE_TYPES}

    def send(self, kind: str, step: int, payload: object) -> None:
        msg = P.envelope(kind, self.run_id, self.seq[kind], step, payload)
        self.seq[kind] += 1   # consumed even when dropped, so the receiver sees a Gap
        q = self.queues[kind]
        if kind in P.DROPPABLE:
            try:
                q.put_nowait(msg)
            except queue.Full:
                pass          # drop the newest message; telemetry gaps do not affect replay
        else:
            q.put(msg)        # never dropped: blocks (the worker stalls) while the queue is full


def worker_main(example_id: str, run_id: str, queues: dict[str, Any], cmd_q: Any, speed: float,
                max_duration_override: float | None = None, source: dict[str, Any] | None = None) -> None:
    """Entry point of the worker process. `speed` 1.0 is real time, 0 is as fast as possible.
    `source` (a RunSource as a dict) replaces the example lookup for imported projects."""
    snd = _Sender(run_id, queues)
    last_step = 0
    reason = "error"
    try:
        src = RunSource.from_dict(source) if source is not None else example_source(example_id)
        if src is None:
            snd.send(P.STATUS, 0, {"error": "The model source could not be loaded."})
            return
        prof = DiffDriveConfig.from_example(src.profile_config, src.robot)
        bad = validate(prof)
        if bad:
            snd.send(P.STATUS, 0, {"error": "Invalid control profile fields: " + ", ".join(bad)})
            reason = "invalid_profile"
            return
        max_t = max_duration_override if max_duration_override is not None else float(src.run_configuration["max_duration_s"])
        sess = SimSession.open(Path(src.model_path), src.robot, prof)
        snd.send(P.CHECKPOINT, 0, (sess.sim_time, sess.get_state()))
        wall0 = time.perf_counter()
        paused = False
        final = P.FINAL_LIMIT
        sent_tel, sent_chk = -1, 0
        while True:
            k = sess.step_index
            if k % P.COMMAND_POLL_EVERY_STEPS == 0 or paused:
                stop = False
                while True:
                    try:
                        cmd = cmd_q.get_nowait()
                    except queue.Empty:
                        break
                    if cmd == P.CMD_STOP:
                        stop = True
                    elif cmd == P.CMD_PAUSE:
                        paused = True
                    elif cmd == P.CMD_RESUME:
                        paused = False
                        wall0 = time.perf_counter() - (sess.sim_time / speed if speed > 0 else 0.0)
                if stop:
                    final = P.FINAL_STOPPED
                    break
                if paused:
                    time.sleep(0.02)
                    continue
            ctrl = sess.compute_ctrl()
            if k % P.TELEMETRY_EVERY_STEPS == 0:
                snd.send(P.TELEMETRY, k, sess.measure(sess.follower.last_cmd_speed))
                sent_tel = k
            if k > 0 and k % P.CHECKPOINT_EVERY_STEPS == 0:
                snd.send(P.CHECKPOINT, k, (sess.sim_time, sess.get_state()))
                sent_chk = k
            if sess.follower.complete:
                final = P.FINAL_COMPLETED
                break
            if sess.sim_time >= max_t:
                final = P.FINAL_LIMIT
                break
            snd.send(P.CONTROL, k, ctrl)
            sess.step(ctrl)
            last_step = sess.step_index
            if last_step % P.TELEMETRY_EVERY_STEPS == 0:
                problem = sess.base_problem()
                if problem is not None:
                    snd.send(P.STATUS, last_step, {"error": problem})
                    reason = "error"
                    return
            if speed > 0 and k % 10 == 0:
                ahead = sess.sim_time / speed - (time.perf_counter() - wall0)
                if ahead > 0:
                    time.sleep(min(ahead, 0.05))
        last_step = sess.step_index
        if sent_tel != last_step:
            snd.send(P.TELEMETRY, last_step, sess.measure(sess.follower.last_cmd_speed))
        if sent_chk != last_step:
            snd.send(P.CHECKPOINT, last_step, (sess.sim_time, sess.get_state()))
        snd.send(P.STATUS, last_step, {"final": final, "goal_complete": bool(sess.follower.complete),
                                       "waypoint_index": sess.follower.index})
        reason = final
    except Exception as exc:   # readable message first; the run ends Failed
        snd.send(P.STATUS, last_step, {"error": f"The simulation could not run: {exc}"})
        reason = "error"
    finally:
        snd.send(P.EXIT, last_step, {"reason": reason, "last_step": last_step})
