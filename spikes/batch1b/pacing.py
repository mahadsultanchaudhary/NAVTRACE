"""Batch 1B task 3.5: measure recording overhead and real-time pacing (Requirements 13.3,
13.4, 27.2, 27.3, 29.3 to 29.6, 36.6; OQ-7, OQ-8).

A Simulation_Worker (``spawn`` process) steps a MuJoCo model and streams enveloped messages
``(type, run_id, seq, step, payload)`` over BOUNDED ``multiprocessing`` queues to a receiver in
the main process. The receiver (one thread per queue) checks run_id, per-type Sequence_Number
gaps and CONTROL_INPUT Step_Index gaps, and appends to a rolling buffer (numpy rings).

Step_Index convention (Batch 1A, approved): state k is after k steps; the CONTROL_INPUT with
step k holds the ctrl applied at state k (it produces state k+1); TELEMETRY step k and
STATE_CHECKPOINT step k describe state k. Checkpoints (mjSTATE_INTEGRATION) at step 0 and
every Checkpoint_Interval (1.0 s sim time); telemetry at 50 Hz sim time; a control row every
step.

Queue bounds (design table, initial proposals): telemetry 500, checkpoint 64, control 4096,
status 64. Policy implemented here:
  * CONTROL_INPUT and STATE_CHECKPOINT never dropped: when the queue is full the worker
    blocks (stalls) and keeps polling commands while it waits. Blocked wall time is measured.
  * TELEMETRY droppable: when the queue is full the sample is not sent and its Sequence_Number
    is consumed, so the receiver sees a seq gap. DEVIATION from the design text ("the oldest
    queued message is discarded"): a ``multiprocessing.Queue`` producer cannot remove entries
    already queued, so this spike drops the NEWEST sample. Gap detection is the same.
  * WORKER_EXIT is sent on the status queue (the design lists no separate bound).

``ctrl_batch`` K > 1 batches the CONTROL_INPUT framing: one message carries K consecutive
rows plus an explicit step id per row. Control is still recorded at every step.

Not the real implementation: pickled tuples over mp.Queue are the simplest transport. Real
messages may be dataclasses (more pickle cost). The receiver does no capture logic except an
optional freeze + np.savez used to read memory during a capture.

Run all measurements (alone on the machine):  python -m spikes.batch1b.pacing
"""
from __future__ import annotations

import argparse
import json
import math
import multiprocessing as mp
import os
import pickle
import platform
import queue
import statistics
import subprocess
import sys
import threading
import time
import uuid
from dataclasses import asdict, dataclass, field
from multiprocessing.reduction import ForkingPickler
from pathlib import Path

import mujoco
import numpy as np

from spikes.batch1a.checkpoints import SIG
from spikes.batch1b.buffer_memory import (MB, build_model, hwm_mb, machine_state,
                                          make_config, model_dims, reset_hwm, rss_mb,
                                          telemetry_row)

ROOT = Path(__file__).resolve().parents[2]
RESULTS_PATH = Path(__file__).with_name("pacing_results.json")
perf = time.perf_counter

DESIGN_BOUNDS = {"telemetry": 500, "checkpoint": 64, "control": 4096, "status": 64}
TYPE_QUEUE = {"TELEMETRY": "telemetry", "STATE_CHECKPOINT": "checkpoint",
              "CONTROL_INPUT": "control", "RUN_STATUS": "status", "WORKER_EXIT": "status"}


@dataclass
class ScenarioConfig:
    model: str = "tiny"                 # "tiny" | "large" (buffer_memory.build_model)
    mode: str = "full"                  # none | compute_only | full
    realtime: bool = False
    n_steps: int = 20000
    max_wall_s: float = 300.0           # worker stops (reason "wall") when exceeded
    ctrl_batch: int = 1
    bounds: dict = field(default_factory=lambda: dict(DESIGN_BOUNDS))
    tele_hz: float = 50.0
    interval_s: float = 1.0
    cmd_poll_every: int = 1
    consumer_delay: dict = field(default_factory=dict)   # queue name -> sleep s per message
    hold_until_stall: bool = False      # receivers wait until the worker first stalls
    capture: bool = False               # freeze + np.savez at the end (needs out_dir)
    timeout_s: float = 600.0


# ------------------------------------------------------------------------------ helpers

def proc_status_mb(pid: int) -> dict | None:
    """VmRSS and VmHWM of another process from /proc (MB, 1 MB = 1e6 bytes)."""
    try:
        out = {}
        with open(f"/proc/{pid}/status") as fh:
            for line in fh:
                if line.startswith(("VmRSS:", "VmHWM:")):
                    k, v = line.split(":")
                    out[k] = int(v.split()[0]) * 1024 / MB
        return out
    except OSError:
        return None


def summ(values: list[float]) -> dict:
    v = [x for x in values if x is not None]
    if not v:
        return {"min": None, "median": None, "max": None, "n": 0}
    return {"min": min(v), "median": statistics.median(v), "max": max(v), "n": len(v)}


def cpu_times() -> tuple[float, float]:
    t = os.times()
    return t.user, t.system


def rtf_intervals(samples: list[tuple[float, int]], dt: float, interval_s: float = 5.0) -> list[dict]:
    """Real-time factor (sim time advanced / wall time) per full `interval_s` wall interval.

    `samples`: (wall seconds since loop start, step) pairs, increasing. Boundaries are
    linearly interpolated between samples. A trailing interval shorter than `interval_s` is
    not reported.
    """
    if len(samples) < 2:
        return []
    wall = np.array([s[0] for s in samples], dtype=float)
    steps = np.array([s[1] for s in samples], dtype=float)
    out = []
    n = int(wall[-1] // interval_s)
    for i in range(n):
        a, b = i * interval_s, (i + 1) * interval_s
        sa, sb = np.interp([a, b], wall, steps)
        out.append({"start_s": a, "end_s": b, "rtf": float((sb - sa) * dt / interval_s)})
    return out


def rtf_deviation(intervals: list[dict]) -> float | None:
    return max((abs(i["rtf"] - 1.0) for i in intervals), default=None)


# ------------------------------------------------------------------------------- worker

class _ControlBatcher:
    """Batches CONTROL_INPUT framing: K rows per message, explicit step ids per row."""

    def __init__(self, k: int, nu: int, send):
        self.k, self.send = k, send
        self.steps = np.empty(k, dtype=np.int64)
        self.rows = np.empty((k, nu))
        self.n = 0

    def add(self, step: int, ctrl: np.ndarray) -> None:
        self.steps[self.n] = step
        self.rows[self.n] = ctrl
        self.n += 1
        if self.n == self.k:
            self.flush()

    def flush(self) -> None:
        if self.n:
            n = self.n
            self.n = 0
            # copies: mp.Queue pickles later in a feeder thread, so buffers must not be reused
            self.send(int(self.steps[0]), (self.steps[:n].copy(), self.rows[:n].copy()))


def worker_main(cfg: dict, run_id: str, qd: dict, cmd_q) -> None:
    """Simulation_Worker. Never writes to disk. Waits for START after sending 'ready'."""
    seqs = {t: 0 for t in TYPE_QUEUE}

    def nxt(t: str) -> int:
        s = seqs[t]
        seqs[t] = s + 1
        return s

    rss = {"idle_MB": rss_mb()}
    model = build_model(cfg["model"])
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    bc = make_config(model, tele_hz=cfg["tele_hz"], interval_s=cfg["interval_s"])
    rss["model_loaded_MB"] = rss_mb()
    dt, nu = bc.timestep, model.nu
    tele_every, iv = bc.tele_every, bc.interval_steps
    mode, full = cfg["mode"], cfg["mode"] == "full"
    phase = np.linspace(0, 2 * math.pi, max(nu, 1), endpoint=False)
    amp = 0.5 if nu > 2 else 20.0

    S = {"paused": False, "stop": False, "first_stall": set()}
    stall_s = {"control": 0.0, "checkpoint": 0.0}
    stall_n = {"control": 0, "checkpoint": 0}
    tele_sent = tele_dropped = 0
    rss_at_stall: dict = {}

    def send_status(kind: str, step: int, **extra) -> None:
        qd["status"].put(("RUN_STATUS", run_id, nxt("RUN_STATUS"), step,
                          {"kind": kind, "t_seen": perf(), **extra}))

    def handle(k: int) -> None:
        while not cmd_q.empty():
            try:
                c = cmd_q.get_nowait()
            except queue.Empty:
                return
            if c == "PAUSE":
                S["paused"] = True
                send_status("paused", k)
            elif c == "RESUME":
                S["paused"] = False
                send_status("resumed", k)
            elif c == "STOP":
                S["stop"] = True
                send_status("stopping", k)

    def put_blocking(name: str, msg: tuple) -> None:
        q = qd[name]
        try:
            q.put_nowait(msg)
            return
        except queue.Full:
            pass
        t0 = perf()
        stall_n[name] += 1
        if name not in S["first_stall"]:
            S["first_stall"].add(name)
            rss_at_stall[name] = rss_mb()
            send_status("stall", msg[3], queue=name, rss_MB=rss_mb())
        while True:
            try:
                q.put(msg, timeout=0.01)
                break
            except queue.Full:
                handle(msg[3])           # commands are still polled while stalled
        stall_s[name] += perf() - t0

    def send_ctrl(first_step: int, payload) -> None:
        if full:
            put_blocking("control", ("CONTROL_INPUT", run_id, nxt("CONTROL_INPUT"), first_step, payload))

    batcher = _ControlBatcher(cfg["ctrl_batch"], nu, send_ctrl) if cfg["ctrl_batch"] > 1 else None

    dims = {"nu": nu, "state_dim": bc.state_dim, "tele_dim": bc.tele_dim, "dt": dt,
            "tele_every": tele_every, "interval_steps": iv,
            "ring_rows": bc.pre_steps + iv + 2, "model_dims": model_dims(model)}
    send_status("ready", 0, dims=dims, rss_MB=rss)
    while True:                          # wait for START (or STOP)
        c = cmd_q.get()
        if c == "START":
            break
        if c == "STOP":
            send_status("stopping", 0)
            qd["status"].put(("WORKER_EXIT", run_id, nxt("WORKER_EXIT"), 0, {"reason": "stopped_before_start"}))
            return

    n, poll_every, max_wall, rt = cfg["n_steps"], cfg["cmd_poll_every"], cfg["max_wall_s"], cfg["realtime"]
    ctrl = np.zeros(nu)
    samples: list[tuple[float, int]] = [(0.0, 0)]
    next_sample = 0.1
    cpu0 = cpu_times()
    t_loop = t0 = perf()
    paused_total = 0.0
    reason = "limit"
    k = 0
    send_status("started", 0)
    while k < n:
        if k % poll_every == 0 and not cmd_q.empty():
            handle(k)
        if S["stop"]:
            reason = "stopped"
            break
        if S["paused"]:
            if batcher:
                batcher.flush()
            tp = perf()
            while S["paused"] and not S["stop"]:
                time.sleep(0.002)
                handle(k)
            paused_total += perf() - tp
            t0 += perf() - tp            # shift the real-time schedule by the paused time
            continue
        now = perf()
        if now - t0 >= next_sample:
            samples.append((now - t0, k))
            next_sample = (now - t0) + 0.1
            if now - t0 > max_wall:
                reason = "wall"
                break
        ctrl = np.sin(2.0 * data.time + phase) * amp
        data.ctrl[:] = ctrl
        if mode != "none":
            if k % iv == 0:
                st = np.empty(bc.state_dim)
                mujoco.mj_getState(model, data, st, SIG)
                if full:
                    put_blocking("checkpoint", ("STATE_CHECKPOINT", run_id, nxt("STATE_CHECKPOINT"), k, st))
            if k % tele_every == 0:
                tr = telemetry_row(model, data, k, np.zeros(bc.tele_dim))
                if full:
                    s = nxt("TELEMETRY")     # seq is consumed even when the sample is dropped
                    try:
                        qd["telemetry"].put_nowait(("TELEMETRY", run_id, s, k, tr))
                        tele_sent += 1
                    except queue.Full:
                        tele_dropped += 1
            if batcher:
                batcher.add(k, ctrl)
            else:
                row = ctrl.copy()
                send_ctrl(k, row)
        mujoco.mj_step(model, data)
        k += 1
        if rt:
            ahead = t0 + k * dt - perf()
            if ahead > 0.0004:
                time.sleep(ahead - 0.0002)
    if batcher:
        batcher.flush()
    t_end = perf()
    samples.append((t_end - t0, k))
    cpu1 = cpu_times()
    rss["end_MB"] = rss_mb()
    send_status("limit" if reason != "stopped" else "stopped", k, reason=reason)
    qd["status"].put(("WORKER_EXIT", run_id, nxt("WORKER_EXIT"), k, {
        "reason": reason, "steps_done": k, "loop_wall_s": t_end - t_loop - paused_total,
        "cpu_user_s": cpu1[0] - cpu0[0], "cpu_sys_s": cpu1[1] - cpu0[1],
        "stall_s": stall_s, "stall_events": stall_n, "rss_at_first_stall_MB": rss_at_stall,
        "telemetry_sent": tele_sent, "telemetry_dropped": tele_dropped,
        "seq_sent": dict(seqs), "samples": samples, "rss_MB": rss, "hwm_MB": hwm_mb(),
        "t_exit_sent": perf()}))


# ------------------------------------------------------------------------------ receiver

class Sink:
    """Main_Process receiver state: gap detection and numpy rolling buffer (20 s + interval)."""

    def __init__(self, run_id: str, dims: dict):
        self.run_id = run_id
        self.dims = dims
        rows, nu = dims["ring_rows"], dims["nu"]
        self.rows = rows
        self.tele_cap = rows // dims["tele_every"] + 2
        self.cp_cap = rows // dims["interval_steps"] + 3
        self.ctrl = np.zeros((rows, nu))
        self.tele = np.zeros((self.tele_cap, dims["tele_dim"]))
        self.cps = np.zeros((self.cp_cap, dims["state_dim"]))
        self.last_seq: dict[str, int] = {}
        self.seq_gaps: dict[str, list] = {t: [] for t in TYPE_QUEUE}
        self.received = {t: 0 for t in TYPE_QUEUE}
        self.ctrl_rows = 0
        self.last_ctrl_step = -1
        self.max_ctrl_step = -1
        self.ctrl_step_gaps: list[tuple[int, int]] = []
        self.tele_step_gaps: list[tuple[int, int]] = []
        self.last_tele_step: int | None = None
        self.last_cp_step: int | None = None
        self.wrong_run = 0
        self.status_log: list[tuple[float, str, dict, int]] = []
        self.cond = threading.Condition()
        self.exit_payload: dict | None = None
        self.exit_t: float | None = None
        self.first_stall = threading.Event()

    def _seq(self, typ: str, seq: int) -> None:
        last = self.last_seq.get(typ, -1)
        if seq != last + 1:
            self.seq_gaps[typ].append((last + 1, seq - 1))
        self.last_seq[typ] = seq
        self.received[typ] += 1

    def on_control(self, msg: tuple) -> None:
        typ, run_id, seq, step, payload = msg
        if run_id != self.run_id:
            self.wrong_run += 1
            return
        self._seq(typ, seq)
        if isinstance(payload, tuple):           # batched framing: explicit step per row
            steps, mat = payload
            if steps[0] != self.last_ctrl_step + 1:
                self.ctrl_step_gaps.append((self.last_ctrl_step + 1, int(steps[0]) - 1))
            if len(steps) > 1:
                bad = np.nonzero(np.diff(steps) != 1)[0]
                for b in bad:
                    self.ctrl_step_gaps.append((int(steps[b]) + 1, int(steps[b + 1]) - 1))
            self.ctrl[steps % self.rows] = mat
            self.last_ctrl_step = int(steps[-1])
            self.ctrl_rows += len(steps)
        else:
            if step != self.last_ctrl_step + 1:
                self.ctrl_step_gaps.append((self.last_ctrl_step + 1, step - 1))
            self.ctrl[step % self.rows] = payload
            self.last_ctrl_step = step
            self.ctrl_rows += 1
        if self.last_ctrl_step > self.max_ctrl_step:
            self.max_ctrl_step = self.last_ctrl_step

    def on_telemetry(self, msg: tuple) -> None:
        typ, run_id, seq, step, payload = msg
        if run_id != self.run_id:
            self.wrong_run += 1
            return
        before = len(self.seq_gaps[typ])
        self._seq(typ, seq)
        if len(self.seq_gaps[typ]) > before:     # map the seq gap to a Step_Index range
            lo = (self.last_tele_step if self.last_tele_step is not None else -self.dims["tele_every"])
            self.tele_step_gaps.append((lo + self.dims["tele_every"], step - self.dims["tele_every"]))
        self.last_tele_step = step
        self.tele[(step // self.dims["tele_every"]) % self.tele_cap] = payload

    def on_checkpoint(self, msg: tuple) -> None:
        typ, run_id, seq, step, payload = msg
        if run_id != self.run_id:
            self.wrong_run += 1
            return
        self._seq(typ, seq)
        self.last_cp_step = step
        self.cps[(step // self.dims["interval_steps"]) % self.cp_cap] = payload

    def on_status(self, msg: tuple) -> None:
        typ, run_id, seq, step, payload = msg
        t = perf()
        if run_id != self.run_id:
            self.wrong_run += 1
            return
        self._seq(typ, seq)
        with self.cond:
            if typ == "WORKER_EXIT":
                self.exit_payload, self.exit_t = payload, t
            else:
                self.status_log.append((t, payload["kind"], payload, step))
                if payload["kind"] == "stall":
                    self.first_stall.set()
            self.cond.notify_all()

    def wait_status(self, kind: str, after_t: float, timeout: float):
        with self.cond:
            def pred():
                return any(k == kind and t >= after_t for t, k, _, _ in self.status_log)
            if not self.cond.wait_for(pred, timeout):
                return None
            return next((t, p, s) for t, k, p, s in self.status_log if k == kind and t >= after_t)

    def freeze(self) -> dict:
        """Copy the retained window (a capture's pre-event evidence), oldest first."""
        d = self.dims
        last = self.last_ctrl_step
        lo = max(0, last - self.rows + 1)
        idx = np.arange(lo, last + 1)
        te, iv = d["tele_every"], d["interval_steps"]
        t_steps = np.arange(-(-lo // te), last // te + 1)
        c_steps = np.arange(-(-lo // iv), last // iv + 1)
        return {"ctrl": self.ctrl[idx % self.rows], "ctrl_steps": idx,
                "telemetry": self.tele[t_steps % self.tele_cap],
                "checkpoints": self.cps[c_steps % self.cp_cap]}


class Ticker:
    """Main-thread 10 ms timer. Lateness approximates event-loop latency of the main process."""

    def __init__(self, period: float = 0.01):
        self.period = period
        self.next = perf() + period
        self.late: list[float] = []

    def tick(self) -> None:
        d = self.next - perf()
        if d > 0:
            time.sleep(d)
        now = perf()
        self.late.append(now - self.next)
        self.next += self.period
        if now > self.next:
            self.next = now + self.period

    def stats(self) -> dict:
        if not self.late:
            return {}
        v = sorted(self.late)
        return {"ticks": len(v), "mean_ms": 1e3 * statistics.fmean(v),
                "p99_ms": 1e3 * v[min(len(v) - 1, int(0.99 * len(v)))], "max_ms": 1e3 * v[-1],
                "over_50ms": sum(1 for x in v if x > 0.05), "over_100ms": sum(1 for x in v if x > 0.1)}


class Session:
    """One Main_Process-side run: spawn the worker, receive, tick, close."""

    def __init__(self, cfg: ScenarioConfig):
        self.cfg = cfg
        self.run_id = uuid.uuid4().hex[:8]
        self.ctx = mp.get_context("spawn")
        self.qs = {n: self.ctx.Queue(maxsize=b) for n, b in cfg.bounds.items()}
        self.cmd_q = self.ctx.Queue(16)
        self.stop = threading.Event()
        self.release = threading.Event()
        self.threads: list[threading.Thread] = []
        self.ticker = Ticker()
        self.rss_main: dict = {}
        self.worker_rss_samples: list[float] = []
        self.proc = None
        self.sink: Sink | None = None
        self.worker_idle: dict | None = None

    def open(self) -> None:
        cfgd = asdict(self.cfg)
        self.rss_main["idle_MB"] = rss_mb()
        self.proc = self.ctx.Process(target=worker_main, args=(cfgd, self.run_id, self.qs, self.cmd_q),
                                     daemon=True)
        self.proc.start()
        ready = self.qs["status"].get(timeout=120)
        assert ready[0] == "RUN_STATUS" and ready[4]["kind"] == "ready", ready
        self.dims = ready[4]["dims"]
        self.worker_rss_ready = ready[4]["rss_MB"]
        self.worker_idle = proc_status_mb(self.proc.pid)
        self.sink = Sink(self.run_id, self.dims)
        self.sink._seq("RUN_STATUS", ready[2])
        self.rss_main["after_ready_MB"] = rss_mb()
        handlers = {"status": self.sink.on_status, "control": self.sink.on_control,
                    "telemetry": self.sink.on_telemetry, "checkpoint": self.sink.on_checkpoint}
        for name, h in handlers.items():
            t = threading.Thread(target=self._consume, args=(name, h), daemon=True, name=f"rx-{name}")
            t.start()
            self.threads.append(t)

    def _consume(self, name: str, handler) -> None:
        if name != "status":
            self.release.wait()
        q, delay = self.qs[name], self.cfg.consumer_delay.get(name, 0.0)
        while True:
            try:
                msg = q.get(timeout=0.05)
            except queue.Empty:
                if self.stop.is_set():
                    return
                continue
            handler(msg)
            if delay:
                time.sleep(delay)

    def send(self, cmd: str) -> float:
        t = perf()
        self.cmd_q.put(cmd)
        return t

    def start_run(self) -> None:
        if not self.cfg.hold_until_stall:
            self.release.set()
        reset_hwm()
        self.ticker = Ticker()           # restart: open() blocked for the worker spawn
        self.cpu0, self.t0 = cpu_times(), perf()
        self.send("START")
        self._next_rss = perf()

    def housekeeping(self) -> None:
        if perf() >= self._next_rss:
            self._next_rss = perf() + 0.5
            s = proc_status_mb(self.proc.pid)
            if s:
                self.worker_rss_samples.append(s["VmRSS"])

    def tick(self) -> None:
        self.ticker.tick()
        self.housekeeping()

    def sleep_ticking(self, secs: float) -> None:
        end = perf() + secs
        while perf() < end:
            self.tick()

    def run_to_exit(self, hold_info: dict | None = None) -> None:
        deadline = perf() + self.cfg.timeout_s
        while self.sink.exit_payload is None:
            self.tick()
            if self.cfg.hold_until_stall and not self.release.is_set() and hold_info is not None:
                if self.sink.first_stall.is_set() or perf() - self.t0 > 30:
                    time.sleep(0.2)          # let the worker's queues settle at their bounds
                    hold_info["stalled"] = self.sink.first_stall.is_set()
                    hold_info["qsize"] = {n: q.qsize() for n, q in self.qs.items()}
                    hold_info["worker_status"] = proc_status_mb(self.proc.pid)
                    hold_info["main_rss_MB"] = rss_mb()
                    hold_info["main_hwm_MB"] = hwm_mb()
                    self.release.set()
            if perf() > deadline:
                raise TimeoutError("worker did not exit")

    def close(self) -> dict:
        """Join the worker, drain the receivers, return timing info."""
        t_exit = perf()
        while self.proc.is_alive() and perf() - t_exit < 120:
            self.tick()
        self.proc.join(timeout=5)
        t_joined = perf()
        self.stop.set()
        for t in self.threads:
            while t.is_alive():
                self.tick()
                t.join(timeout=0)
        t_end = perf()
        if self.proc.is_alive():
            self.proc.terminate()
        return {"t_end": t_end, "join_s": t_joined - t_exit, "drain_s": t_end - t_joined}


# -------------------------------------------------------------------------- measurements

def run_scenario(cfg: ScenarioConfig, out_dir: Path | None = None) -> dict:
    """One throughput / pacing / stall / memory measurement in this process (Main_Process)."""
    res: dict = {"cfg": asdict(cfg), "machine_before": machine_state()}
    s = Session(cfg)
    s.open()
    hold_info: dict = {}
    s.start_run()
    s.run_to_exit(hold_info)
    cl = s.close()
    cpu1 = cpu_times()
    ex, sink = s.sink.exit_payload, s.sink
    dt = sink.dims["dt"]
    wall_e2e = cl["t_end"] - s.t0
    steps = ex["steps_done"]
    res.update({
        "dims": sink.dims["model_dims"], "worker_exit_reason": ex["reason"], "steps_done": steps,
        "worker_steps_per_s": steps / ex["loop_wall_s"] if ex["loop_wall_s"] else None,
        "worker_sim_rate_x_realtime": steps * dt / ex["loop_wall_s"],
        "worker_loop_wall_s": ex["loop_wall_s"], "end_to_end_wall_s": wall_e2e,
        "end_to_end_steps_per_s": steps / wall_e2e, **cl,
        "worker_cpu_s": {"user": ex["cpu_user_s"], "sys": ex["cpu_sys_s"],
                         "fraction_of_loop_wall": (ex["cpu_user_s"] + ex["cpu_sys_s"]) / ex["loop_wall_s"]},
        "main_cpu_s": {"user": cpu1[0] - s.cpu0[0], "sys": cpu1[1] - s.cpu0[1],
                       "fraction_of_wall": (cpu1[0] - s.cpu0[0] + cpu1[1] - s.cpu0[1]) / wall_e2e},
        "stall_s": ex["stall_s"], "stall_events": ex["stall_events"],
        "telemetry": {"sent": ex["telemetry_sent"], "dropped_by_worker": ex["telemetry_dropped"],
                      "received": sink.received["TELEMETRY"],
                      "seq_gap_ranges": len(sink.seq_gaps["TELEMETRY"]),
                      "seq_gap_missing": sum(b - a + 1 for a, b in sink.seq_gaps["TELEMETRY"]),
                      "step_gap_ranges": len(sink.tele_step_gaps)},
        "control": {"rows_received": sink.ctrl_rows, "messages_received": sink.received["CONTROL_INPUT"],
                    "seq_gaps": sink.seq_gaps["CONTROL_INPUT"], "step_gaps": sink.ctrl_step_gaps,
                    "last_step": sink.last_ctrl_step},
        "checkpoint": {"received": sink.received["STATE_CHECKPOINT"],
                       "seq_gaps": sink.seq_gaps["STATE_CHECKPOINT"], "last_step": sink.last_cp_step},
        "status_seq_gaps": sink.seq_gaps["RUN_STATUS"], "wrong_run_discarded": sink.wrong_run,
        "seq_sent": ex["seq_sent"], "ticker": s.ticker.stats(),
    })
    rtf = rtf_intervals([tuple(x) for x in ex["samples"]], dt)
    res["rtf_intervals"] = rtf
    res["rtf_max_dev"] = rtf_deviation(rtf)
    res["rtf_overall"] = steps * dt / ex["loop_wall_s"] if cfg.realtime else None
    wr = s.worker_rss_samples
    res["rss_MB"] = {
        "worker_idle_ready": s.worker_idle["VmRSS"] if s.worker_idle else None,
        "worker_self_reported": ex["rss_MB"], "worker_hwm": ex["hwm_MB"],
        "worker_rss_during_run": {"min": min(wr), "max": max(wr)} if wr else None,
        "main_idle": s.rss_main["idle_MB"], "main_after_ready": s.rss_main["after_ready_MB"],
        "main_after_run": rss_mb(), "main_hwm_run": hwm_mb()}
    if cfg.hold_until_stall:
        res["hold_info"] = hold_info
    if cfg.capture and out_dir is not None:
        reset_hwm()
        before = rss_mb()
        fr = sink.freeze()
        mid = rss_mb()
        out_dir.mkdir(parents=True, exist_ok=True)
        path = out_dir / "incident_recording.npz"
        np.savez(path, **fr)
        res["capture"] = {"rss_before_MB": before, "rss_after_freeze_MB": mid,
                          "rss_after_save_MB": rss_mb(), "hwm_during_MB": hwm_mb(),
                          "frozen_bytes": int(sum(v.nbytes for v in fr.values())),
                          "file_bytes": path.stat().st_size, "ctrl_rows": int(len(fr["ctrl"]))}
    res["sink_ring_bytes"] = int(sink.ctrl.nbytes + sink.tele.nbytes + sink.cps.nbytes)
    return res


def run_command_latency(cfg: ScenarioConfig, trials: int = 5) -> dict:
    """Command-to-effect latency while the worker streams at full rate (Requirement 27.2).

    Latency = time from `cmd_q.put` in the main process until the worker's acknowledgement
    (RUN_STATUS on the status queue) has been received by the main process receiver. The
    worker acknowledges when it has stopped stepping (PAUSE) or will not step again (STOP).
    The final hop to a browser (HTTP / WebSocket) is not included.
    """
    s = Session(cfg)
    s.open()
    s.start_run()
    s.sleep_ticking(1.0)
    out = {"cfg": asdict(cfg), "pause_ms": [], "resume_ms": [], "pause_seen_ms": [], "no_rows_after_pause": [],
           "paused_at_step": []}
    for _ in range(trials):
        t = s.send("PAUSE")
        ack = s.sink.wait_status("paused", t, 10.0)
        if ack is None:
            out["pause_ms"].append(None)
            continue
        out["pause_ms"].append(1e3 * (ack[0] - t))
        out["pause_seen_ms"].append(1e3 * (ack[1]["t_seen"] - t))
        k = ack[2]
        out["paused_at_step"].append(k)
        s.sleep_ticking(0.4)
        out["no_rows_after_pause"].append(s.sink.max_ctrl_step <= k - 1 if cfg.mode == "full" else None)
        t = s.send("RESUME")
        ack = s.sink.wait_status("resumed", t, 10.0)
        out["resume_ms"].append(1e3 * (ack[0] - t) if ack else None)
        s.sleep_ticking(0.5)
    t = s.send("STOP")
    deadline = perf() + 30
    while s.sink.exit_payload is None and perf() < deadline:
        s.tick()
    out["stop_ms"] = 1e3 * (s.sink.exit_t - t) if s.sink.exit_t else None
    out["exit_reason"] = s.sink.exit_payload and s.sink.exit_payload["reason"]
    s.close()
    out["control_gaps"] = {"seq": s.sink.seq_gaps["CONTROL_INPUT"], "step": s.sink.ctrl_step_gaps}
    out["ticker"] = s.ticker.stats()
    return out


def idle_ticker(secs: float = 5.0) -> dict:
    tk = Ticker()
    end = perf() + secs
    while perf() < end:
        tk.tick()
    return tk.stats()


def serialization_bench(reps: int = 3000) -> dict:
    """Cost of pickling (what mp.Queue does) one message, per control row, for framing options."""
    def bench(msg) -> dict:
        t0 = perf()
        for _ in range(reps):
            b = ForkingPickler.dumps(msg)
        t1 = perf()
        raw = bytes(b)
        for _ in range(reps):
            pickle.loads(raw)
        t2 = perf()
        return {"bytes": len(raw), "dumps_us": 1e6 * (t1 - t0) / reps, "loads_us": 1e6 * (t2 - t1) / reps}

    out: dict = {}
    for nu in (2, 200):
        for k in (1, 10, 50, 100):
            if k == 1:
                msg = ("CONTROL_INPUT", "abcd1234", 12345, 678901, np.zeros(nu))
            else:
                msg = ("CONTROL_INPUT", "abcd1234", 12345, 678901,
                       (np.arange(k, dtype=np.int64), np.zeros((k, nu))))
            r = bench(msg)
            out[f"control_nu{nu}_K{k}"] = {**r, "bytes_per_row": r["bytes"] / k,
                                         "dumps_us_per_row": r["dumps_us"] / k,
                                         "loads_us_per_row": r["loads_us"] / k}
    out["telemetry_tiny_18col"] = bench(("TELEMETRY", "abcd1234", 1, 10, np.zeros(18)))
    out["telemetry_large_1010col"] = bench(("TELEMETRY", "abcd1234", 1, 10, np.zeros(1010)))
    out["checkpoint_tiny_60"] = bench(("STATE_CHECKPOINT", "abcd1234", 1, 500, np.zeros(60)))
    out["checkpoint_large_5218"] = bench(("STATE_CHECKPOINT", "abcd1234", 1, 500, np.zeros(5218)))
    return out


# ----------------------------------------------------------------------------- suite / CLI

def _child(spec: dict) -> dict:
    kind = spec["kind"]
    if kind == "scenario":
        cfg = ScenarioConfig(**spec["cfg"])
        return run_scenario(cfg, Path(spec["out_dir"]) if spec.get("out_dir") else None)
    if kind == "latency":
        return run_command_latency(ScenarioConfig(**spec["cfg"]), spec.get("trials", 5))
    if kind == "idle_ticker":
        return idle_ticker(spec.get("secs", 5.0))
    if kind == "serialization":
        return serialization_bench()
    raise ValueError(kind)


def run_isolated(spec: dict, timeout: float = 900.0) -> dict:
    """Run one measurement in a fresh Main_Process; machine state recorded first."""
    state = machine_state()
    p = subprocess.run([sys.executable, "-m", "spikes.batch1b.pacing", "--child", json.dumps(spec)],
                       cwd=ROOT, capture_output=True, text=True, timeout=timeout)
    line = next((ln for ln in reversed(p.stdout.splitlines()) if ln.startswith("RESULT:")), None)
    if line is None:
        return {"error": p.stderr[-2000:], "returncode": p.returncode, "machine_before": state}
    r = json.loads(line[7:])
    if isinstance(r, dict):
        r["machine_before_parent"] = state
    return r


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--child")
    ap.add_argument("--only", help="comma list: serialization,idle,throughput,realtime,stall,bounds,memory,latency")
    ap.add_argument("--reps", type=int, default=3)
    ap.add_argument("--rt-wall", type=float, default=60.0)
    ap.add_argument("--out", default=str(ROOT / ".tmp" / "pacing"))
    a = ap.parse_args()
    if a.child:
        print("RESULT:" + json.dumps(_child(json.loads(a.child)), default=float))
        return
    only = set(a.only.split(",")) if a.only else None
    want = (lambda n: only is None or n in only)
    out_dir = Path(a.out)
    # --only merges into an existing results file instead of replacing it
    prior = json.loads(RESULTS_PATH.read_text()) if only and RESULTS_PATH.exists() else {}
    results: dict = {**prior, "environment": {"mujoco": mujoco.__version__, "numpy": np.__version__,
                                     "python": platform.python_version(), "os": platform.platform(),
                                     "cpu_count": os.cpu_count(), "machine": platform.machine()}}

    def save() -> None:
        RESULTS_PATH.write_text(json.dumps(results, indent=1, default=float))

    def scen(cfg: ScenarioConfig, tag: str, **kw) -> dict:
        print(f"... {tag}", flush=True)
        return run_isolated({"kind": "scenario", "cfg": asdict(cfg), "out_dir": str(out_dir / tag), **kw})

    if want("serialization"):
        results["serialization"] = run_isolated({"kind": "serialization"}); save()
    if want("idle"):
        results["idle_ticker"] = [run_isolated({"kind": "idle_ticker", "secs": 5.0}) for _ in range(a.reps)]; save()
    if want("throughput"):
        steps = {"tiny": 100_000, "large": 10_000}
        variants = [("none", 1), ("compute_only", 1), ("full", 1), ("full", 10), ("full", 50)]
        res = {m: {f"{mode}_K{k}": [] for mode, k in variants} for m in steps}
        for _ in range(a.reps):
            for m in steps:
                for mode, k in variants:
                    res[m][f"{mode}_K{k}"].append(scen(ScenarioConfig(model=m, mode=mode, ctrl_batch=k,
                                                                      n_steps=steps[m]), f"thr_{m}_{mode}_K{k}"))
        res["poll_every_50_none_tiny"] = [scen(ScenarioConfig(model="tiny", mode="none", n_steps=100_000,
                                                              cmd_poll_every=50), "thr_poll50")
                                          for _ in range(a.reps)]
        results["throughput"] = res; save()
    if want("realtime"):
        res = {}
        for m in ("tiny", "large"):
            res[m] = [scen(ScenarioConfig(model=m, mode="full", realtime=True, n_steps=int(a.rt_wall / 0.002),
                                          max_wall_s=a.rt_wall), f"rt_{m}") for _ in range(a.reps)]
        res["tiny_none"] = [scen(ScenarioConfig(model="tiny", mode="none", realtime=True, n_steps=int(a.rt_wall / 0.002),
                                                max_wall_s=a.rt_wall), "rt_tiny_none") for _ in range(1)]
        results["realtime"] = res; save()
    if want("stall"):
        res = {"slow_control_and_telemetry": [], "slow_checkpoint": [], "slow_checkpoint_bound4": []}
        for _ in range(a.reps):
            res["slow_control_and_telemetry"].append(scen(ScenarioConfig(
                model="tiny", n_steps=12_000, consumer_delay={"control": 0.0005, "telemetry": 0.02}), "stall_ct"))
            res["slow_checkpoint"].append(scen(ScenarioConfig(
                model="tiny", n_steps=60_000, consumer_delay={"checkpoint": 0.05}), "stall_cp"))
            res["slow_checkpoint_bound4"].append(scen(ScenarioConfig(
                model="tiny", n_steps=8_000, bounds={**DESIGN_BOUNDS, "checkpoint": 4},
                consumer_delay={"checkpoint": 0.5}), "stall_cp4"))
        results["stall"] = res; save()
    if want("bounds"):
        res = {}
        for m, n in (("tiny", 20_000), ("large", 6_000)):
            res[m] = [scen(ScenarioConfig(model=m, n_steps=n, hold_until_stall=True), f"bounds_{m}") for _ in range(a.reps)]
        results["queues_at_bound"] = res; save()
    if want("memory"):
        res = {}
        for m in ("tiny", "large"):
            res[m] = [scen(ScenarioConfig(model=m, n_steps=12_500, capture=True), f"mem_{m}") for _ in range(a.reps)]
        results["memory"] = res; save()
    if want("latency"):
        res = {}
        cases = {"tiny_asfast": ScenarioConfig(model="tiny", n_steps=10**9, max_wall_s=120),
                 "tiny_realtime": ScenarioConfig(model="tiny", realtime=True, n_steps=10**9, max_wall_s=120),
                 "large_realtime": ScenarioConfig(model="large", realtime=True, n_steps=10**9, max_wall_s=120),
                 "large_asfast": ScenarioConfig(model="large", n_steps=10**9, max_wall_s=120),
                 "tiny_asfast_slow_consumer": ScenarioConfig(model="tiny", n_steps=10**9, max_wall_s=120,
                                                             consumer_delay={"control": 0.0005}),
                 "tiny_asfast_batch50": ScenarioConfig(model="tiny", n_steps=10**9, max_wall_s=120, ctrl_batch=50)}
        for name, c in cases.items():
            print(f"... latency {name}", flush=True)
            res[name] = [run_isolated({"kind": "latency", "cfg": asdict(c), "trials": 5}) for _ in range(a.reps)]
        results["command_latency"] = res; save()
    save()
    print(f"wrote {RESULTS_PATH}")


if __name__ == "__main__":
    main()
