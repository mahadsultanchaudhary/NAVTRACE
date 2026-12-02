"""Batch 1B task 3.6: worker-crash evidence preservation (Requirements 29.7, 29.8, 29.9,
29.11, 30.1 to 30.8, 17.8, 36.6; OQ-17).

What this spike does
--------------------
* A `spawn` Simulation_Worker steps the tiny model and streams the enveloped messages of the
  design (`(type, run_id, seq, step, payload)`) over bounded `multiprocessing.Queue`s. It can be
  made to die in several ways (`CrashCfg.crash_mode`) or be killed from outside.
* The Main_Process side (`Recorder` + `run_crash_session`) receives, checks run_id / sequence /
  step continuity, keeps a rolling buffer with the Requirement 32.7 retention rule, runs a
  SYNTHETIC trigger (a chosen step, no real detector), keeps recording through the post-event
  window, detects worker exit (exit code or terminating signal, missing WORKER_EXIT, heartbeat
  timeout), drains the queues to end of stream and saves an Incident from the evidence that
  arrived (Capture_Status Complete / Partial / Failed, Replay_Availability with reasons).
* A side channel (`prog`, a shared `multiprocessing.Array`) holds the worker's TRUE progress.
  It is used only to MEASURE tail loss and to time external kills. It is never evidence.
* `replay_incident` replays a saved incident in a fresh process (restore checkpoint, apply the
  recorded ctrl rows in order up to the last received step) and compares the replay with the
  telemetry measurements recorded by the main process, with the approved tolerances.
* `transport_probe` measures alternative transports (sync Pipe, shared-memory ring) against
  mp.Queue for tail loss and overhead. They are NOT adopted.

Step_Index convention (approved): state k is after k steps; ctrl row k is applied at state k and
produces state k+1; measurement row k describes state k.

Simplifications (this is not the real recorder): the rolling buffer is a set of dicts, not the
numpy rings of task 3.4; the trigger is synthetic; one run, one incident; a single receiver
thread polls the queues in turn (checkpoint, status, telemetry, control); control messages stay
below 4096 bytes so pipe writes are atomic (see `partial_message_probe` for large messages).

Run the measurements (alone on the machine):  python -m spikes.batch1b.worker_crash
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import multiprocessing as mp
import os
import platform
import queue
import random
import shutil
import signal
import statistics
import subprocess
import sys
import time
import uuid
from dataclasses import asdict, dataclass, field
from multiprocessing import shared_memory
from pathlib import Path

import mujoco
import numpy as np

from spikes.batch1a.checkpoints import SIG
from spikes.batch1a.compare import (ANGLE_COLUMNS, DEFAULT_TOLERANCES, DIFFERENT, ENV_DIFFERS,
                                    MATCHED, UNAVAILABLE, signal_metrics)
from spikes.batch1a.replay import child_environment
from spikes.batch1a.run_sim import FIXTURE
from spikes.batch1a.save import MEASUREMENT_COLUMNS, measure, sha256_file
from spikes.batch1b.buffer_memory import machine_state
from spikes.batch1b.pacing import DESIGN_BOUNDS, TYPE_QUEUE, _ControlBatcher, summ

ROOT = Path(__file__).resolve().parents[2]
RESULTS_PATH = Path(__file__).with_name("worker_crash_results.json")
perf = time.perf_counter

DT = 0.002
TELE_EVERY = 10          # 50 Hz of sim time
INTERVAL_STEPS = 500     # Checkpoint_Interval 1.0 s
CTRL, TELE, CKPT, STATUS, EXITM = ("CONTROL_INPUT", "TELEMETRY", "STATE_CHECKPOINT",
                                   "RUN_STATUS", "WORKER_EXIT")
CRASH_MODES = ("none", "sigkill_self", "os_exit", "exception", "exception_handled",
               "mujoco_error", "sys_exit", "sys_exit_zero", "hang")


# ------------------------------------------------------------------------------- config

@dataclass
class CrashCfg:
    n_steps: int = 10_000_000          # worker runs until killed unless limited
    ctrl_batch: int = 1                # K rows per CONTROL_INPUT message (1 = one per step)
    crash_mode: str = "none"
    crash_step: int | None = None      # worker crashes at the top of this step (state k reached)
    crash_site: str = "step_top"       # step_top | after_cp (right after the checkpoint put)
    crash_delay_s: float = 0.0         # worker sleeps this long before crashing (lets the feeder flush)
    bounds: dict = field(default_factory=lambda: dict(DESIGN_BOUNDS))
    hb_period_s: float = 0.25          # worker heartbeat (RUN_STATUS) period
    hb_timeout_s: float = 1.0          # supervisor: terminate when nothing arrives this long
    pre_s: float = 2.0                 # nominal Pre_Event_Window (spec default 20.0)
    post_s: float = 1.0                # Post_Event_Window (spec default 10.0)
    trigger_step: int | None = None    # synthetic trigger: fires when this ctrl row is received
    kill: dict | None = None           # external SIGKILL: {"kind": progress|received|trigger|stalled, ...}
    hold_ctrl_rx: bool = False         # receiver does not read the control queue until the kill
    inject_stale: bool = False         # main injects messages of another run_id before START
    timeout_s: float = 120.0


def _ranges(steps: list[int]) -> list[list[int]]:
    out: list[list[int]] = []
    for s in sorted(steps):
        if out and s == out[-1][1] + 1:
            out[-1][1] = s
        else:
            out.append([s, s])
    return out


def _stack(rows: list, width: int = 0) -> np.ndarray:
    return np.array(rows, dtype=float) if rows else np.zeros((0, width))


def _jd(o):
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, (np.floating,)):
        return float(o)
    if isinstance(o, np.ndarray):
        return o.tolist()
    if isinstance(o, (set, tuple)):
        return list(o)
    raise TypeError(type(o))


# ------------------------------------------------------------------------------ worker

class _Worker:
    """Simulation_Worker. Never writes to disk. `prog` is the truth side channel:
    prog[0] last ctrl row computed, prog[1] last ctrl row handed to a put() that returned,
    prog[2] last state reached, prog[3] 1 while blocked on a full queue, prog[4] unused."""

    def __init__(self, cfg: dict, run_id: str, qd: dict, start_ev, prog, model_path: str):
        self.cfg, self.run_id, self.qd, self.start_ev, self.prog = cfg, run_id, qd, start_ev, prog
        self.model_path = model_path
        self.seqs = {t: 0 for t in TYPE_QUEUE}
        self.last_hb = perf()
        self.k = 0

    def nxt(self, t: str) -> int:
        s = self.seqs[t]
        self.seqs[t] = s + 1
        return s

    def status(self, kind: str, step: int, **extra) -> None:
        self.qd["status"].put((STATUS, self.run_id, self.nxt(STATUS), step, {"kind": kind, **extra}))

    def heartbeat(self, k: int) -> None:
        now = perf()
        if now - self.last_hb >= self.cfg["hb_period_s"]:
            self.last_hb = now
            try:
                self.status("heartbeat", k)
            except queue.Full:
                pass

    def put_blocking(self, name: str, msg: tuple) -> None:
        q = self.qd[name]
        try:
            q.put_nowait(msg)
            return
        except queue.Full:
            pass
        self.prog[3] = 1
        while True:
            try:
                q.put(msg, timeout=0.05)
                break
            except queue.Full:
                self.heartbeat(msg[3])
        self.prog[3] = 0

    def crash(self, k: int) -> None:
        mode = self.cfg["crash_mode"]
        if self.cfg["crash_delay_s"]:
            time.sleep(self.cfg["crash_delay_s"])
        if mode == "sigkill_self":
            os.kill(os.getpid(), signal.SIGKILL)
        elif mode == "os_exit":
            os._exit(3)
        elif mode in ("exception", "exception_handled"):
            raise RuntimeError(f"injected worker exception at step {k}")
        elif mode == "mujoco_error":
            model = mujoco.MjModel.from_xml_path(self.model_path)
            data = mujoco.MjData(model)       # genuine mju_error -> mujoco.FatalError
            mujoco.mj_applyFT(model, data, np.zeros(3), np.zeros(3), np.zeros(3), 99, data.qfrc_applied)
        elif mode == "sys_exit":
            sys.exit(2)
        elif mode == "sys_exit_zero":
            sys.exit(0)
        elif mode == "hang":
            while True:                      # alive, silent: no heartbeat, no messages
                time.sleep(0.05)

    def run(self) -> None:
        cfg, prog = self.cfg, self.prog
        model = mujoco.MjModel.from_xml_path(self.model_path)
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        nu, sd = model.nu, int(mujoco.mj_stateSize(model, SIG))
        self.status("ready", 0, nu=nu, state_dim=sd)
        self.start_ev.wait()
        phase = np.linspace(0, 2 * math.pi, nu, endpoint=False)
        crash_step = cfg["crash_step"] if cfg["crash_mode"] != "none" else None
        site = cfg["crash_site"]

        def send_ctrl(first: int, payload) -> None:
            self.put_blocking("control", (CTRL, self.run_id, self.nxt(CTRL), first, payload))
            prog[1] = int(payload[0][-1]) if isinstance(payload, tuple) else first

        batcher = _ControlBatcher(cfg["ctrl_batch"], nu, send_ctrl) if cfg["ctrl_batch"] > 1 else None
        for k in range(cfg["n_steps"]):
            self.k = k
            if crash_step == k and site == "step_top":
                self.crash(k)
            if k % INTERVAL_STEPS == 0:
                st = np.empty(sd)
                mujoco.mj_getState(model, data, st, SIG)
                self.put_blocking("checkpoint", (CKPT, self.run_id, self.nxt(CKPT), k, st))
                if crash_step == k and site == "after_cp":
                    self.crash(k)
            if k % TELE_EVERY == 0:
                s = self.nxt(TELE)           # seq consumed even if dropped
                try:
                    self.qd["telemetry"].put_nowait((TELE, self.run_id, s, k, measure(data)))
                except queue.Full:
                    pass
            ctrl = 15.0 * np.sin(0.8 * data.time + phase)
            data.ctrl[:] = ctrl
            prog[0] = k
            if batcher:
                batcher.add(k, ctrl)
            else:
                send_ctrl(k, ctrl.copy())
            mujoco.mj_step(model, data)
            prog[2] = k + 1
            if k % 50 == 0:
                self.heartbeat(k + 1)
        if batcher:
            batcher.flush()
        n = cfg["n_steps"]
        self.status("limit", n)
        self.qd["status"].put((EXITM, self.run_id, self.nxt(EXITM), n, {"reason": "limit", "steps_done": n}))


def worker_main(cfg: dict, run_id: str, qd: dict, start_ev, prog, model_path: str) -> None:
    w = _Worker(cfg, run_id, qd, start_ev, prog, model_path)
    if cfg["crash_mode"] == "exception_handled":
        try:
            w.run()
        except Exception as exc:             # the "good" worker: reports before it dies
            qd["status"].put((EXITM, run_id, w.nxt(EXITM), int(prog[2]),
                              {"reason": f"exception: {type(exc).__name__}: {exc}"}))
    else:
        w.run()


# ----------------------------------------------------------------------------- receiver

class Recorder:
    """Main_Process receiver + rolling buffer + synthetic-trigger capture + incident saving."""

    def __init__(self, run_id: str, out_root: Path | None, *, pre_s: float = 2.0, post_s: float = 1.0,
                 trigger_step: int | None = None, model_path: Path = FIXTURE,
                 interval: int = INTERVAL_STEPS, dt: float = DT, hb_timeout_s: float = 1.0):
        self.run_id, self.out_root, self.model_path = run_id, out_root, Path(model_path)
        self.pre_steps, self.post_steps = round(pre_s / dt), round(post_s / dt)
        self.pre_s, self.post_s, self.dt, self.interval = pre_s, post_s, dt, interval
        self.trigger_step, self.hb_timeout_s = trigger_step, hb_timeout_s
        self.ctrl: dict[int, np.ndarray] = {}
        self.cps: dict[int, np.ndarray] = {}
        self.tele: dict[int, np.ndarray] = {}
        self.trimmed_to = 0
        self.next_seq: dict[str, int] = {}
        self.counts = {t: 0 for t in TYPE_QUEUE}
        self.last_step: dict[str, int | None] = {t: None for t in TYPE_QUEUE}
        self.last_ctrl = -1
        self.gaps: list[dict] = []
        self.anomalies: list[dict] = []
        self.stale: list[tuple] = []
        self.exit_payload: dict | None = None
        self.ready: dict | None = None
        self.last_msg_wall = perf()
        self.trig: dict | None = None
        self.hold_from: int | None = None
        self.window_end: int | None = None
        self.capturing = False
        self.incidents: list[dict] = []
        self.notifications: list[str] = []
        self.qs: dict = {}
        self.hold_ctrl = False

    # ---- message intake -------------------------------------------------------------
    def on_message(self, msg: tuple) -> None:
        typ, run_id, seq, step, payload = msg
        if run_id != self.run_id:                       # stale run: discarded, not a heartbeat
            self.stale.append((typ, run_id, seq))
            return
        self.last_msg_wall = perf()
        if not self._check_seq(typ, seq, step):
            return
        self.counts[typ] += 1
        self.last_step[typ] = step if not (typ == CTRL and isinstance(payload, tuple)) else int(payload[0][-1])
        if typ == CTRL:
            self._on_ctrl(step, payload)
        elif typ == TELE:
            self.tele[step] = payload
        elif typ == CKPT:
            self.cps[step] = payload
            self._trim()
        elif typ == EXITM:
            self.exit_payload = payload
        elif typ == STATUS and payload.get("kind") == "ready":
            self.ready = payload

    def _check_seq(self, typ: str, seq: int, step: int) -> bool:
        exp = self.next_seq.get(typ, 0)
        if seq == exp:
            self.next_seq[typ] = exp + 1
            return True
        if seq > exp:
            g = {"type": typ, "kind": "seq", "start": exp, "end": seq - 1}
            if typ == CKPT:
                g["step_start"], g["step_end"] = exp * self.interval, (seq - 1) * self.interval
            elif typ == TELE:
                lo = self.last_step[TELE]
                g["step_start"] = (lo + TELE_EVERY) if lo is not None else 0
                g["step_end"] = step - TELE_EVERY
            self.gaps.append(g)
            self.next_seq[typ] = seq + 1
            return True
        late = any(g["type"] == typ and g["kind"] == "seq" and g["start"] <= seq <= g["end"]
                   for g in self.gaps)
        self.anomalies.append({"type": typ, "kind": "out_of_order" if late else "duplicate",
                               "seq": seq, "expected": exp, "action": "discarded"})
        return False

    def _on_ctrl(self, step: int, payload) -> None:
        if isinstance(payload, tuple):
            steps, mat = payload
            rows = [(int(s), mat[i]) for i, s in enumerate(steps)]
        else:
            rows = [(step, payload)]
        for s, row in rows:
            exp = self.last_ctrl + 1
            if s < exp:
                self.anomalies.append({"type": CTRL, "kind": "duplicate_or_out_of_order_step",
                                       "step": s, "expected": exp, "action": "discarded"})
                continue
            if s > exp:
                self.gaps.append({"type": CTRL, "kind": "step", "start": exp, "end": s - 1,
                                  "step_start": exp, "step_end": s - 1})
            self.ctrl[s] = np.array(row, dtype=float)
            self.last_ctrl = s
            if self.trigger_step is not None and self.trig is None and s >= self.trigger_step:
                self._fire_trigger(s)
            if self.capturing and s >= self.window_end:
                self._complete_capture()
            if s % self.interval == 0:
                self._trim()

    # ---- retention (Requirement 32.7) ------------------------------------------------
    def _trim(self) -> None:
        limit = self.last_ctrl - self.pre_steps
        cands = [c for c in self.cps if c <= limit]
        if not cands:
            return
        cstar = max(cands)
        if self.hold_from is not None:
            cstar = min(cstar, self.hold_from)
        for s in range(self.trimmed_to, cstar):
            self.ctrl.pop(s, None)
            self.cps.pop(s, None)
            self.tele.pop(s, None)
        self.trimmed_to = max(self.trimmed_to, cstar)

    # ---- capture -----------------------------------------------------------------------
    def _start_arith(self, trig_step: int) -> int:
        lim = trig_step - self.pre_steps
        return 0 if lim < 0 else (lim // self.interval) * self.interval

    def _fire_trigger(self, step: int) -> None:
        self.trig = {"kind": "synthetic_detector", "detector_id": "SYN", "severity": "Critical",
                     "step": step, "sim_time": step * self.dt}
        self.hold_from = self._start_arith(step)
        self.window_end = step + self.post_steps
        self.capturing = True

    def _complete_capture(self) -> None:
        self.capturing = False
        self.incidents.append(self.save_incident("window_complete", window_complete=True,
                                                 include_trigger=True))
        self.hold_from = None                # retention is released once the incident is saved

    def select_start(self, trig_step: int | None) -> int | None:
        if trig_step is None:
            return None
        lim = trig_step - self.pre_steps
        if lim < 0:
            return 0 if 0 in self.cps else None
        c = [s for s in self.cps if s <= lim]
        return max(c) if c else None

    def on_worker_gone(self, exit_info: dict) -> dict | None:
        """Called after the queues are drained. Opens / finalises the incident for the exit."""
        unexpected = (self.exit_payload is None
                      or str(self.exit_payload.get("reason", "")).startswith("exception"))
        self.exit_info = exit_info
        if unexpected:
            rt = {"kind": "runtime_error", "severity": "Critical",
                  "step": self.last_ctrl if self.last_ctrl >= 0 else None,
                  "sim_time": self.last_ctrl * self.dt if self.last_ctrl >= 0 else None,
                  "exit_code": exit_info.get("exit_code"), "signal": exit_info.get("signal")}
            was_capturing = self.capturing
            self.capturing = False
            inc = self.save_incident("worker_exit_unexpected", window_complete=False, runtime_trigger=rt,
                                     include_trigger=was_capturing)
            self.incidents.append(inc)
            return inc
        if self.capturing:                 # Requirement 17.8: the Run ended before the window closed
            self.capturing = False
            inc = self.save_incident("run_ended_before_window_closed", window_complete=False,
                                     include_trigger=True)
            self.incidents.append(inc)
            return inc
        return None

    # ---- saving ------------------------------------------------------------------------
    def last_steps(self) -> dict:
        return {t: self.last_step[t] for t in (CTRL, TELE, CKPT, STATUS)}

    def save_incident(self, reason: str, *, window_complete: bool, runtime_trigger: dict | None = None,
                      include_trigger: bool = False) -> dict:
        capture_was_active = include_trigger
        trig = self.trig if include_trigger else None
        triggers = ([trig] if trig else []) + ([runtime_trigger] if runtime_trigger else [])
        first = triggers[0] if triggers else None
        T = first["step"] if first else None
        last = self.last_ctrl if self.last_ctrl >= 0 else None
        start = self.select_start(T)
        lo = start if start is not None else (min(self.ctrl) if self.ctrl else 0)
        reasons: list[str] = []
        if start is None:
            reasons.append("Replay_Start_Checkpoint missing: no checkpoint at or before trigger minus "
                           "the pre-event window (step 0 checkpoint if the run is younger)")
        if last is None or (start is not None and last < start):
            reasons.append("no control rows received from the Replay_Start_Checkpoint onward")
        window_gaps = []
        if last is not None:
            for g in self.gaps:
                if g["type"] in (CTRL, CKPT) and "step_start" in g \
                        and g["step_end"] >= lo and g["step_start"] <= last:
                    window_gaps.append(g)
            if start is not None and last >= start:
                missing = [s for s in range(start, last + 1) if s not in self.ctrl]
                if missing:
                    reasons.append(f"control history has missing rows: {_ranges(missing)}")
        for g in window_gaps:
            reasons.append(f"Gap in {g['type']} inside the retained window: steps "
                           f"{g['step_start']}..{g['step_end']}")
        missing_items = []
        post_rec = 0
        if trig and last is not None:
            post_rec = max(0, min(last, self.window_end) - trig["step"])
        if trig and not window_complete:
            missing_items.append(f"post_event_evidence: {post_rec} of {self.post_steps} steps recorded")
        if last is None:
            missing_items.append("control_history")
        if start is None:
            missing_items.append("replay_start_checkpoint")
        if window_gaps:
            missing_items.append("gap-free retained window")
        if window_complete and not window_gaps and last is not None and start is not None:
            capture_status = "Complete"
        else:
            capture_status = "Partial"
        avail = "Available" if not reasons else "Unavailable"
        # expected checkpoints missing at the tail (not a seq gap, detected from the cadence)
        tail_missing_cps = []
        if last is not None:
            hi = (last // self.interval) * self.interval
            tail_missing_cps = [s for s in range(0, hi + 1, self.interval)
                                if s >= lo and s not in self.cps]
        iid = uuid.uuid4().hex[:12]
        steps_c = sorted(s for s in self.ctrl if s >= lo and (last is not None and s <= last))
        arrays = {
            "ctrl_steps": np.array(steps_c, dtype=np.int64),
            "ctrl": _stack([self.ctrl[s] for s in steps_c]),
            "cp_steps": np.array(sorted(s for s in self.cps if s >= lo), dtype=np.int64),
            "tele_steps": np.array(sorted(s for s in self.tele if s >= lo), dtype=np.int64),
        }
        arrays["cp_states"] = _stack([self.cps[s] for s in arrays["cp_steps"]])
        arrays["tele"] = _stack([self.tele[s] for s in arrays["tele_steps"]], len(MEASUREMENT_COLUMNS))
        meta = {
            "schema_version": 1, "incident_id": iid, "run_id": self.run_id, "reason": reason,
            "capture_status": capture_status, "missing_items": missing_items,
            "replay_availability": {"status": avail, "reasons": reasons},
            "trigger_records": triggers, "first_trigger_step": T,
            "capture_active_when_worker_ended": capture_was_active,
            "step_convention": ("state k is after k steps; ctrl row k is applied at state k and "
                                "produces state k+1; measurement row k is state k"),
            "windows": {"nominal_pre_event_s": self.pre_s, "nominal_post_event_s": self.post_s,
                        "checkpoint_interval_steps": self.interval, "dt": self.dt,
                        "actual_pre_event_s": (T - start) * self.dt if (T is not None and start is not None) else None,
                        "actual_post_event_s": post_rec * self.dt if trig else 0.0,
                        "post_event_steps_recorded": post_rec if trig else 0,
                        "post_event_complete": bool(window_complete)},
            "replay_start_checkpoint": ({"step": start, "sim_time": start * self.dt}
                                        if start is not None else None),
            "last_step_received": last,
            "last_step_per_type": self.last_steps(),
            "worker_exit": getattr(self, "exit_info", None),
            "exit_message_received": self.exit_payload is not None,
            "gaps": self.gaps, "window_gaps": window_gaps, "anomalies": self.anomalies,
            "tail_checkpoints_missing": tail_missing_cps,
            "stale_messages_discarded": len(self.stale),
            "environment": child_environment(),
            "model": {"file": self.model_path.name, "hash": sha256_file(self.model_path)},
            "evidence": {"ctrl_rows": len(steps_c), "checkpoints": len(arrays["cp_steps"]),
                         "telemetry_rows": len(arrays["tele_steps"]),
                         "ctrl_first": steps_c[0] if steps_c else None,
                         "ctrl_last": steps_c[-1] if steps_c else None},
        }
        result = {"incident_id": iid, "capture_status": capture_status, "replay_availability": avail,
                  "reasons": reasons, "meta": meta, "dir": None, "save_error": None}
        try:
            if self.out_root is None:
                raise OSError("no output directory configured")
            d = Path(self.out_root) / "incidents" / iid
            d.mkdir(parents=True, exist_ok=False)
            (d / "model").mkdir()
            shutil.copy2(self.model_path, d / "model" / self.model_path.name)
            npz = d / "recording.npz"
            np.savez(npz, **arrays)
            meta["recording_hash"] = sha256_file(npz)
            tmp = d / "incident.json.tmp"
            tmp.write_text(json.dumps(meta, indent=1, default=_jd))
            tmp.rename(d / "incident.json")      # metadata last: its presence marks a saved incident
            result["dir"] = str(d)
        except OSError as exc:
            result["capture_status"] = "Failed"
            result["replay_availability"] = "Unavailable"
            result["save_error"] = f"{type(exc).__name__}: {exc}"
            self.notifications.append(f"Incident {iid} could not be saved: {exc}")
        return result

    # ---- queues ------------------------------------------------------------------------
    def pump(self, budget: int = 512) -> int:
        n = 0
        for name in ("checkpoint", "status", "telemetry", "control"):
            if name == "control" and self.hold_ctrl:
                continue
            q = self.qs[name]
            for _ in range(budget):
                try:
                    msg = q.get_nowait()
                except queue.Empty:
                    break
                self.on_message(msg)
                n += 1
        return n

    def drain(self, max_s: float = 10.0) -> dict:
        """Read until two consecutive passes find nothing (the worker is dead: data written
        to the OS pipe is already readable, nothing more can arrive)."""
        t0, total, quiet = perf(), 0, 0
        while quiet < 2 and perf() - t0 < max_s:
            n = self.pump(100000)
            if n:
                total, quiet = total + n, 0
            else:
                quiet += 1
                time.sleep(0.01)
        return {"messages": total, "seconds": perf() - t0}


# ------------------------------------------------------------------------------ session

def run_crash_session(cfg: CrashCfg, out_root: Path | None, model_path: Path = FIXTURE) -> dict:
    ctx = mp.get_context("spawn")
    run_id = uuid.uuid4().hex[:8]
    qd = {n: ctx.Queue(maxsize=b) for n, b in cfg.bounds.items()}
    prog = ctx.Array("q", 5, lock=False)
    prog[0] = prog[1] = -1
    start_ev = ctx.Event()
    rec = Recorder(run_id, out_root, pre_s=cfg.pre_s, post_s=cfg.post_s, trigger_step=cfg.trigger_step,
                   model_path=model_path, hb_timeout_s=cfg.hb_timeout_s)
    rec.qs = qd
    proc = ctx.Process(target=worker_main, args=(asdict(cfg), run_id, qd, start_ev, prog, str(model_path)),
                       daemon=True)
    proc.start()
    t_dead = perf() + 90
    while rec.ready is None:
        rec.pump()
        if proc.exitcode is not None or perf() > t_dead:
            raise RuntimeError(f"worker did not become ready (exitcode {proc.exitcode})")
        time.sleep(0.002)
    if cfg.inject_stale:
        for name, typ in (("control", CTRL), ("telemetry", TELE), ("checkpoint", CKPT)):
            qd[name].put((typ, "stale-run", 0, 0, np.zeros(2)))
    rec.hold_ctrl = cfg.hold_ctrl_rx
    t_start = perf()
    rec.last_msg_wall = t_start
    start_ev.set()
    kill_sent = hb_fired = None
    detected_by = "process_exit"
    stall_seen = None
    sess_deadline = t_start + cfg.timeout_s
    while proc.exitcode is None:
        n = rec.pump()
        now = perf()
        k = cfg.kill
        if k and kill_sent is None:
            kind = k["kind"]
            if kind == "stalled" and prog[3] == 1 and stall_seen is None:
                stall_seen = now
            hit = ((kind == "progress" and prog[0] >= k["step"])
                   or (kind == "received" and rec.last_ctrl >= k["step"])
                   or (kind == "trigger" and rec.trig is not None)
                   or (kind == "stalled" and stall_seen is not None and now - stall_seen >= k.get("after_s", 0.3)))
            if hit:
                kill_sent = now
                os.kill(proc.pid, signal.SIGKILL)
        if hb_fired is None and kill_sent is None and now - rec.last_msg_wall > cfg.hb_timeout_s:
            hb_fired = now
            detected_by = "heartbeat_timeout"
            proc.terminate()
        if now > sess_deadline:
            proc.kill()
            detected_by = "session_timeout"
        if n == 0:
            time.sleep(0.0005)
    t_exit = perf()
    proc.join(5)
    exitcode = proc.exitcode
    truth = {"produced_row": int(prog[0]), "handed_row": int(prog[1]), "state_reached": int(prog[2])}
    rec.hold_ctrl = False
    drain = rec.drain()
    sig = -exitcode if exitcode is not None and exitcode < 0 else None
    exit_info = {"exit_code": exitcode, "signal": sig,
                 "signal_name": signal.Signals(sig).name if sig else None,
                 "detected_by": detected_by if rec.exit_payload is None else "worker_exit_message",
                 "exit_message_received": rec.exit_payload is not None,
                 "exit_message": rec.exit_payload, "last_step_received": rec.last_ctrl,
                 "last_step_per_type": rec.last_steps(), "heartbeat_timeout_s": cfg.hb_timeout_s}
    inc = rec.on_worker_gone(exit_info)
    last = rec.last_ctrl
    lost = truth["produced_row"] - last
    res = {
        "cfg": {k: v for k, v in asdict(cfg).items() if k != "bounds"},
        "exit": exit_info, "truth": truth, "drain": drain,
        "tail_loss": {"rows": lost, "seconds": lost * DT,
                      "in_batcher_rows": truth["produced_row"] - truth["handed_row"],
                      "in_transport_rows": truth["handed_row"] - last,
                      "last_received_step": last, "state_reached": truth["state_reached"]},
        "kill_to_exit_ms": 1e3 * (t_exit - kill_sent) if kill_sent else None,
        "hb_to_exit_ms": 1e3 * (t_exit - hb_fired) if hb_fired else None,
        "counts": dict(rec.counts), "stale_discarded": len(rec.stale),
        "gaps": rec.gaps, "anomalies": rec.anomalies,
        "buffer_kept": {"ctrl_rows": len(rec.ctrl), "checkpoints": sorted(rec.cps), "telemetry_rows": len(rec.tele),
                        "trimmed_to": rec.trimmed_to},
        "incidents": [{k: v for k, v in i.items() if k != "meta"} for i in rec.incidents],
        "incident_meta": [i["meta"] for i in rec.incidents],
        "notifications": rec.notifications,
        "trigger": rec.trig, "elapsed_s": perf() - t_start,
    }
    return res


# ------------------------------------------------------------------------------- replay

def verify_incident(inc_dir: Path) -> tuple[dict | None, list[str]]:
    """Load incident.json and verify the recording and model hashes. Returns (meta, reasons)."""
    inc_dir = Path(inc_dir)
    try:
        meta = json.loads((inc_dir / "incident.json").read_text())
    except (OSError, ValueError) as exc:
        return None, [f"incident.json unreadable: {exc}"]
    reasons = []
    npz = inc_dir / "recording.npz"
    if not npz.exists():
        reasons.append("recording.npz missing")
    elif sha256_file(npz) != meta.get("recording_hash"):
        reasons.append("recording.npz hash mismatch")
    mfile = inc_dir / "model" / meta["model"]["file"]
    if not mfile.exists():
        reasons.append("model copy missing")
    elif sha256_file(mfile) != meta["model"]["hash"]:
        reasons.append("model hash mismatch")
    return meta, reasons


def _replay_child(conn, inc_dir: str) -> None:
    try:
        d = Path(inc_dir)
        meta, reasons = verify_incident(d)
        if reasons:
            conn.send({"ok": False, "error": "; ".join(reasons)})
            return
        rs = meta["replay_start_checkpoint"]
        if meta["replay_availability"]["status"] != "Available" or rs is None:
            conn.send({"ok": False, "error": "replay declined, Replay_Availability Unavailable: "
                                             + "; ".join(meta["replay_availability"]["reasons"])})
            return
        with np.load(d / "recording.npz") as z:
            ctrl_steps, ctrl = z["ctrl_steps"], z["ctrl"]
            cp_steps, cps = z["cp_steps"], z["cp_states"]
        start, last = int(rs["step"]), int(meta["last_step_received"])
        want = np.arange(start, last + 1)
        sel = np.searchsorted(ctrl_steps, want)
        if last < start or np.any(sel >= len(ctrl_steps)) or not np.array_equal(ctrl_steps[sel], want):
            conn.send({"ok": False, "error": "control history is not contiguous from checkpoint to last step"})
            return
        model = mujoco.MjModel.from_xml_path(str(d / "model" / meta["model"]["file"]))
        size = int(mujoco.mj_stateSize(model, SIG))
        state = cps[int(np.nonzero(cp_steps == start)[0][0])]
        if state.shape != (size,):
            conn.send({"ok": False, "error": f"checkpoint size {state.shape} != model state size {size}"})
            return
        data = mujoco.MjData(model)
        mujoco.mj_resetData(model, data)
        mujoco.mj_setState(model, data, state, SIG)
        mujoco.mj_forward(model, data)
        rows, steps = [measure(data)], [start]
        for k in range(start, last + 1):
            data.ctrl[:] = ctrl[sel[k - start]]          # ctrl row k is applied at state k
            mujoco.mj_step(model, data)
            rows.append(measure(data))
            steps.append(k + 1)
        conn.send({"ok": True, "step_index": np.array(steps), "measurements": np.array(rows),
                   "environment": child_environment(), "start": start, "end": last + 1})
    except Exception as exc:
        conn.send({"ok": False, "error": f"{type(exc).__name__}: {exc}"})
    finally:
        conn.close()


def replay_incident(inc_dir: Path, timeout: float = 120.0) -> dict:
    """Replay in a fresh spawned process, then compare with the recorded telemetry."""
    ctx = mp.get_context("spawn")
    parent, child = ctx.Pipe(duplex=False)
    proc = ctx.Process(target=_replay_child, args=(child, str(inc_dir)))
    proc.start()
    child.close()
    try:
        if not parent.poll(timeout):
            proc.kill()
            return {"status": UNAVAILABLE, "reason": "replay process timed out"}
        try:
            rep = parent.recv()
        except EOFError:
            return {"status": UNAVAILABLE, "reason": "replay process ended without a result"}
    finally:
        proc.join(10)
        if proc.is_alive():
            proc.kill()
        parent.close()
    if not rep["ok"]:
        return {"status": UNAVAILABLE, "reason": rep["error"]}
    meta, _ = verify_incident(inc_dir)
    with np.load(Path(inc_dir) / "recording.npz") as z:
        tsteps, tele = z["tele_steps"], z["tele"]
    rsteps = rep["step_index"]
    keep = (tsteps >= rsteps[0]) & (tsteps <= rsteps[-1])
    tsteps, tele = tsteps[keep], tele[keep]
    if len(tsteps) == 0:
        return {"status": UNAVAILABLE, "reason": "no recorded telemetry overlaps the replayed steps"}
    r = rep["measurements"][np.searchsorted(rsteps, tsteps)]
    sigs = [signal_metrics(c, tele[:, i], r[:, i], tsteps, DEFAULT_TOLERANCES[c], c in ANGLE_COLUMNS)
            for i, c in enumerate(MEASUREMENT_COLUMNS)]
    env_o, env_r = meta["environment"], rep["environment"]
    differing = [k for k in ("mujoco_version", "cpu_arch", "os") if env_o.get(k) != env_r.get(k)]
    exceeding = [(s.name, s.first_step_beyond_tolerance) for s in sigs if not s.within_tolerance]
    status = ENV_DIFFERS if differing else (DIFFERENT if exceeding else MATCHED)
    return {"status": status, "reason": None, "replayed_steps": [int(rsteps[0]), int(rsteps[-1])],
            "ctrl_rows_applied": int(rsteps[-1] - rsteps[0]), "compared_telemetry_rows": int(len(tsteps)),
            "worst_max_abs": {s.name: s.max_abs_diff for s in sigs}, "exceeding": exceeding,
            "differing_env_fields": differing}


# ------------------------------------------------------------------ transport comparison

def _transport_child(kind: str, handle, run_id: str, n_steps: int, prog, tinfo, hold_s: float) -> None:
    """Steps the tiny model and sends one ctrl row per step through the chosen transport.
    prog[0] = last row produced; tinfo[0] = loop wall seconds (set when it finishes)."""
    model = mujoco.MjModel.from_xml_path(str(FIXTURE))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    nu = model.nu
    phase = np.linspace(0, 2 * math.pi, nu, endpoint=False)
    shm = None
    if kind == "shm":
        shm = shared_memory.SharedMemory(name=handle["name"])
        cap = handle["cap"]
        hdr = np.ndarray((1,), dtype=np.int64, buffer=shm.buf)
        ring = np.ndarray((cap, 1 + nu), dtype=np.float64, buffer=shm.buf, offset=64)
    t0 = perf()
    for k in range(n_steps):
        ctrl = 15.0 * np.sin(0.8 * data.time + phase)
        data.ctrl[:] = ctrl
        prog[0] = k
        if kind == "queue":
            handle.put(("C", run_id, k, k, ctrl.copy()))
        elif kind == "pipe":
            handle.send(("C", run_id, k, k, ctrl))
        elif kind == "shm":
            row = ring[k % cap]
            row[0] = k
            row[1:] = ctrl
            hdr[0] = k + 1                   # published after the data (single writer, x86 TSO)
        # kind == "none": no transport at all (baseline loop speed)
        mujoco.mj_step(model, data)
    tinfo[0] = perf() - t0
    if kind == "queue":
        pass                                 # exiting normally flushes the feeder (as in the design)


def transport_probe(kind: str, *, n_steps: int = 30000, kill_after_s: float | None = None,
                    hold_s: float = 0.0, cap: int = 65536, seed_delay: float = 0.0) -> dict:
    """One run of the alternative-transport probe. kill_after_s: SIGKILL the worker after that
    many seconds. hold_s: the consumer does not read for the first hold_s seconds (slow consumer).
    Returns tail loss (rows the worker produced but the receiver never got) and throughput."""
    ctx = mp.get_context("spawn")
    prog = ctx.Array("q", 1, lock=False)
    prog[0] = -1
    tinfo = ctx.Array("d", 1, lock=False)
    run_id = "probe"
    shm = None
    if kind == "queue":
        q = ctx.Queue(maxsize=4096)
        handle, reader = q, q
    elif kind == "pipe":
        rd, wr = ctx.Pipe(duplex=False)
        handle, reader = wr, rd
    elif kind == "shm":
        nu = 2
        shm = shared_memory.SharedMemory(create=True, size=64 + cap * (1 + nu) * 8)
        np.ndarray((1,), dtype=np.int64, buffer=shm.buf)[0] = 0
        handle, reader = {"name": shm.name, "cap": cap}, None
    elif kind == "none":
        handle, reader = None, None
    else:
        raise ValueError(kind)
    proc = ctx.Process(target=_transport_child, args=(kind, handle, run_id, n_steps, prog, tinfo, hold_s),
                       daemon=True)
    proc.start()
    if kind == "pipe":
        wr.close()                           # main must not keep a write end: gives EOF at death
    received_last, nrecv, bad = -1, 0, 0
    t0 = perf()
    killed = False
    corrupt = None
    tail = {}

    def consume_queue_pipe(until_dead: bool) -> int:
        nonlocal received_last, nrecv, bad, corrupt
        got = 0
        limit = 10 ** 9 if until_dead else 256     # bounded so the caller can check its kill timer
        while got < limit:
            try:
                if kind == "queue":
                    msg = reader.get(timeout=0.02) if not until_dead else reader.get_nowait()
                else:
                    if not reader.poll(0.02 if not until_dead else 0):
                        return got
                    msg = reader.recv()
            except queue.Empty:
                return got
            except (EOFError, OSError):
                return got
            except Exception as exc:         # truncated / corrupt message
                corrupt = f"{type(exc).__name__}"
                return got
            got += 1
            nrecv += 1
            if msg[3] == received_last + 1:
                received_last = msg[3]
            else:
                bad += 1
        return got

    ring_tail = 0
    shm_view = None
    if kind == "shm":
        hdr = np.ndarray((1,), dtype=np.int64, buffer=shm.buf)
        ring = np.ndarray((cap, 3), dtype=np.float64, buffer=shm.buf, offset=64)
        shm_view = (hdr, ring)
    overwritten = 0

    def consume_shm() -> None:
        nonlocal received_last, nrecv, overwritten
        hdr, ring = shm_view
        head = int(hdr[0])
        nxt = received_last + 1
        if head - nxt > cap:                 # lapped by the writer: rows overwritten
            overwritten += head - cap - nxt
            nxt = head - cap
            received_last = nxt - 1
        while nxt < head:
            row = ring[nxt % cap]
            if int(row[0]) != nxt:           # being overwritten
                overwritten += 1
            nrecv += 1
            received_last = nxt
            nxt += 1

    while proc.exitcode is None:
        now = perf()
        if kill_after_s is not None and not killed and now - t0 >= kill_after_s:
            os.kill(proc.pid, signal.SIGKILL)
            killed = True
        if hold_s and now - t0 < hold_s:
            time.sleep(0.005)
            continue
        if kind == "shm":
            consume_shm()
            time.sleep(0.0005)
        elif kind == "none":
            time.sleep(0.005)
        else:
            consume_queue_pipe(False)
    proc.join(5)
    # drain to end of stream
    if kind == "shm":
        consume_shm()
    elif kind == "none":
        pass
    else:
        for _ in range(3):
            consume_queue_pipe(True)
    produced = int(prog[0])
    res = {"kind": kind, "exitcode": proc.exitcode, "produced_last_row": produced,
           "received_last_row": received_last, "tail_loss_rows": produced - received_last,
           "tail_loss_s": (produced - received_last) * DT, "messages_received": nrecv,
           "out_of_sequence": bad, "corrupt_message": corrupt, "overwritten_rows": overwritten,
           "loop_wall_s": float(tinfo[0]) if tinfo[0] else None,
           "steps_per_s": (n_steps / tinfo[0]) if tinfo[0] else None, "killed": killed}
    if shm is not None:
        shm.close()
        shm.unlink()
    return res


def _partial_child(q, nbytes: int) -> None:
    q.put(("BIG", b"x" * nbytes))
    time.sleep(30)


def partial_message_probe(nbytes: int = 8_000_000, timeout_s: float = 6.0) -> dict:
    """What happens in the main process when the worker is killed while a message larger than
    the pipe buffer is half written? Runs in a subprocess with a hard timeout so a hang is safe."""
    code = (
        "import multiprocessing as mp, os, signal, sys, time, threading, queue\n"
        "from spikes.batch1b.worker_crash import _partial_child\n"
        "if __name__ == '__main__':\n"
        "    ctx = mp.get_context('spawn'); q = ctx.Queue(8)\n"
        f"    p = ctx.Process(target=_partial_child, args=(q, {nbytes})); p.start()\n"
        "    time.sleep(1.5)\n"                       # feeder is blocked mid-write (pipe holds ~64 KB)
        "    os.kill(p.pid, signal.SIGKILL); p.join()\n"
        "    out = {}\n"
        "    def go():\n"
        "        try: m = q.get(timeout=2); out['r'] = 'returned ' + type(m).__name__\n"
        "        except queue.Empty: out['r'] = 'Empty'\n"
        "        except BaseException as e: out['r'] = type(e).__name__ + ': ' + str(e)[:80]\n"
        "    t = threading.Thread(target=go, daemon=True); t.start(); t.join(4)\n"
        "    print('RESULT:', 'BLOCKED (get() did not return within 4 s)' if t.is_alive() else out['r'], flush=True)\n"
        "    os._exit(0)\n")
    t0 = perf()
    try:
        p = subprocess.run([sys.executable, "-c", code], cwd=ROOT, capture_output=True, text=True,
                           timeout=timeout_s + 20, env={**os.environ, "PYTHONPATH": str(ROOT)})
        line = next((ln for ln in p.stdout.splitlines() if ln.startswith("RESULT:")), None)
        r = line[8:] if line else f"no result; stderr: {p.stderr[-300:]}"
    except subprocess.TimeoutExpired:
        r = "BLOCKED: subprocess had to be killed"
    return {"message_bytes": nbytes, "main_get_outcome": r, "wall_s": perf() - t0}


# ---------------------------------------------------------------------------- the suite

def _tail(res: dict) -> dict:
    t = res["tail_loss"]
    return {"rows": t["rows"], "seconds": t["seconds"], "batcher": t["in_batcher_rows"],
            "transport": t["in_transport_rows"]}


def _brief(res: dict, rep: dict | None = None) -> dict:
    inc = res["incidents"][0] if res["incidents"] else None
    meta = res["incident_meta"][0] if res["incident_meta"] else None
    out = {"exit_code": res["exit"]["exit_code"], "signal": res["exit"]["signal_name"],
           "exit_msg": res["exit"]["exit_message_received"], "detected_by": res["exit"]["detected_by"],
           "tail": _tail(res), "last_step": res["exit"]["last_step_received"],
           "last_per_type": res["exit"]["last_step_per_type"],
           "gaps": [(g["type"], g["kind"], g["start"], g["end"]) for g in res["gaps"]],
           "anomalies": len(res["anomalies"]),
           "capture": inc and inc["capture_status"], "replay_availability": inc and inc["replay_availability"],
           "reasons": inc and inc["reasons"], "kill_to_exit_ms": res["kill_to_exit_ms"],
           "hb_to_exit_ms": res["hb_to_exit_ms"]}
    if meta:
        w = meta["windows"]
        out.update({"start_cp": meta["replay_start_checkpoint"], "trigger_step": meta["first_trigger_step"],
                    "actual_pre_s": w["actual_pre_event_s"], "actual_post_s": w["actual_post_event_s"],
                    "post_complete": w["post_event_complete"], "missing_items": meta["missing_items"],
                    "evidence": meta["evidence"], "tail_cps_missing": meta["tail_checkpoints_missing"]})
    if rep is not None:
        out["replay"] = {k: rep.get(k) for k in ("status", "reason", "replayed_steps", "compared_telemetry_rows")}
    return out


def _stat(vals):
    return summ([float(v) for v in vals if v is not None])


def run_suite(base: Path, quick: bool = False) -> dict:
    out: dict = {"started_load": open("/proc/loadavg").read().strip(), "machine_before": machine_state()}
    rng = random.Random(3606)
    base.mkdir(parents=True, exist_ok=True)
    reps = 2 if quick else 6

    def session(cfg, label, replay=True):
        d = base / f"{label}_{uuid.uuid4().hex[:6]}"
        r = run_crash_session(cfg, d)
        rep = None
        if replay and r["incidents"] and r["incidents"][0]["dir"]:
            rep = replay_incident(r["incidents"][0]["dir"])
        return r, rep

    # (1) steady-state SIGKILL, per batching
    steady = {}
    for K in (1, 10, 50):
        runs = []
        for i in range(reps):
            cfg = CrashCfg(ctrl_batch=K, kill={"kind": "progress", "step": rng.randint(3000, 8000)})
            r, rep = session(cfg, f"steady_K{K}")
            runs.append(_brief(r, rep))
        steady[f"K{K}"] = {"runs": runs,
                           "tail_rows": _stat(x["tail"]["rows"] for x in runs),
                           "tail_s": _stat(x["tail"]["seconds"] for x in runs),
                           "batcher_rows": _stat(x["tail"]["batcher"] for x in runs),
                           "transport_rows": _stat(x["tail"]["transport"] for x in runs),
                           "kill_to_exit_ms": _stat(x["kill_to_exit_ms"] for x in runs),
                           "replay": [x["replay"]["status"] for x in runs if "replay" in x]}
    out["steady_sigkill"] = steady
    out["load_after_steady"] = open("/proc/loadavg").read().strip()

    # (2) abnormal exits
    modes = {}
    for K in (1, 10):
        for mode in CRASH_MODES[1:]:
            runs = []
            for i in range(3 if quick else (5 if K == 1 else 3)):
                cfg = CrashCfg(ctrl_batch=K, crash_mode=mode, crash_step=rng.randint(3000, 6000))
                r, rep = session(cfg, f"mode_{mode}_K{K}", replay=(i == 0))
                runs.append(_brief(r, rep))
            modes[f"{mode}_K{K}"] = {"runs": runs, "tail_rows": _stat(x["tail"]["rows"] for x in runs),
                                     "tail_s": _stat(x["tail"]["seconds"] for x in runs)}
    out["abnormal_modes"] = modes
    out["load_after_modes"] = open("/proc/loadavg").read().strip()

    # (3) capture during an active capture, scaled 2 s / 1 s windows
    T, post = 1750, 500
    cap = {}
    ext = {"a_after_trigger": {"kind": "trigger"},
           "b_mid_post": {"kind": "received", "step": T + post // 2},
           "c_before_window_end": {"kind": "received", "step": T + post - 50}}
    for name, kill in ext.items():
        runs = []
        for i in range(reps):
            cfg = CrashCfg(trigger_step=T, kill=kill)
            r, rep = session(cfg, f"cap_{name}")
            runs.append(_brief(r, rep))
        cap[name] = {"runs": runs, "capture": [x["capture"] for x in runs],
                     "availability": [x["replay_availability"] for x in runs],
                     "post_recorded_steps": [x["evidence"]["ctrl_last"] - x["trigger_step"] if x["trigger_step"] is not None else None for x in runs],
                     "replay": [x["replay"]["status"] for x in runs if "replay" in x]}
    det = {"a_det_T+5": T + 5, "b_det_T+250": T + post // 2, "c_det_T+490": T + post - 10}
    for name, cs in det.items():
        cfg = CrashCfg(trigger_step=T, crash_mode="sigkill_self", crash_step=cs, crash_delay_s=0.3)
        r, rep = session(cfg, f"cap_{name}")
        cap[name] = {"runs": [_brief(r, rep)]}
    out["capture_scaled"] = cap
    # real defaults 20 s / 10 s, trigger at 30 s
    T20, post20 = 15000, 5000
    real = {}
    for name, kill in {"a_after_trigger": {"kind": "trigger"},
                       "b_mid_post": {"kind": "received", "step": T20 + post20 // 2},
                       "c_before_window_end": {"kind": "received", "step": T20 + post20 - 100}}.items():
        cfg = CrashCfg(trigger_step=T20, pre_s=20.0, post_s=10.0, kill=kill)
        r, rep = session(cfg, f"real_{name}")
        real[name] = _brief(r, rep)
    out["capture_real_20s_10s"] = real
    out["load_after_capture"] = open("/proc/loadavg").read().strip()

    # (5) edge cases
    edge = {}
    cfg = CrashCfg(crash_mode="os_exit", crash_step=0)
    r, rep = session(cfg, "edge_before_cp")
    edge["crash_before_first_checkpoint"] = _brief(r, rep)
    cfg = CrashCfg(crash_mode="os_exit", crash_step=1)           # after cp 0 + ctrl 0 handed over
    runs = []
    for _ in range(reps):
        r, rep = session(cfg, "edge_step1")
        runs.append(_brief(r, rep))
    edge["crash_at_step_1_os_exit"] = {"runs": runs}
    runs = []
    for _ in range(reps):
        cfg = CrashCfg(crash_mode="os_exit", crash_step=500, crash_site="after_cp")
        r, rep = session(cfg, "edge_after_cp")
        runs.append(_brief(r, rep))
    edge["crash_right_after_checkpoint_500_os_exit"] = {
        "runs": runs, "cp500_received": [x["last_per_type"]["STATE_CHECKPOINT"] == 500 for x in runs]}
    runs = []
    for K in (1, 10):
        for _ in range(reps):
            cfg = CrashCfg(ctrl_batch=K, hold_ctrl_rx=True, kill={"kind": "stalled", "after_s": 0.3})
            r, rep = session(cfg, "edge_blocked")
            runs.append({"K": K, **_brief(r, rep)})
    edge["killed_while_blocked_on_full_queue"] = {"runs": runs}
    cfg = CrashCfg(inject_stale=True, crash_mode="os_exit", crash_step=1500)
    r, _ = session(cfg, "edge_stale", replay=False)
    edge["stale_run_messages"] = {"discarded": r["stale_discarded"], "counted_as_accepted": r["counts"]}
    out["edge"] = edge

    # transports
    tr = {}
    base_runs = [transport_probe("none", n_steps=30000) for _ in range(3)]
    tr["none"] = {"nokill_steps_per_s": _stat(x["steps_per_s"] for x in base_runs)}
    for kind in ("queue", "pipe", "shm"):
        nokill = [transport_probe(kind, n_steps=30000) for _ in range(3)]
        kills = [transport_probe(kind, n_steps=10_000_000, kill_after_s=rng.uniform(0.5, 1.5)) for _ in range(reps)]
        held = [transport_probe(kind, n_steps=10_000_000, kill_after_s=2.0, hold_s=2.5) for _ in range(3)]
        tr[kind] = {"nokill_steps_per_s": _stat(x["steps_per_s"] for x in nokill),
                    "nokill_tail": [x["tail_loss_rows"] for x in nokill],
                    "kill_tail_rows": _stat(x["tail_loss_rows"] for x in kills),
                    "kill_tail_s": _stat(x["tail_loss_s"] for x in kills),
                    "kill_runs": [{k: x[k] for k in ("tail_loss_rows", "out_of_sequence", "corrupt_message", "overwritten_rows")} for x in kills],
                    "held_consumer_tail_rows": _stat(x["tail_loss_rows"] for x in held),
                    "held_runs": [{k: x[k] for k in ("tail_loss_rows", "overwritten_rows", "corrupt_message")} for x in held]}
    out["transports"] = tr
    out["partial_message_probe"] = partial_message_probe()
    out["finished_load"] = open("/proc/loadavg").read().strip()
    out["machine_after"] = machine_state()
    return out


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--out", default=str(ROOT / ".tmp" / "worker_crash_run"))
    a = ap.parse_args()
    res = run_suite(Path(a.out), a.quick)
    RESULTS_PATH.write_text(json.dumps(res, indent=1, default=_jd))
    print("wrote", RESULTS_PATH)


if __name__ == "__main__":
    main()
