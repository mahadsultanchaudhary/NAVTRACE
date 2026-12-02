"""Batch 1B task 3.4: measure rolling-buffer memory (Requirements 17.1, 17.2, 27.4).

A bounded Main_Process-side Rolling_Buffer for telemetry (50 Hz), per-step controls
and integration-state checkpoints (1.0 s), plus a capture (frozen pre-event copy,
10 s post-event recording, Incident written as JSON + recording.npz).

Index convention (Batch 1A): state k is after k steps; ctrl row k is applied at state k
and produces state k+1; telemetry row k and checkpoint k describe state k.

Retention rule (design, "Flight Recorder"): at state k the buffer keeps everything from
C*, the latest checkpoint with step <= k - P_steps (or step 0 if none), to k. Integer
steps are used instead of float time: time = step * timestep.

Byte bound (OQ-7 proposal 100 MB), explicit behaviour when the retention rule alone
would exceed it:
  * The buffer is sized once (preallocated numpy rings). If the nominal window does not
    fit, the retained span is capped at the largest span that fits.
  * The retained start then moves FORWARD to the next checkpoint that fits. Controls,
    telemetry and checkpoints before that checkpoint are discarded TOGETHER, so the
    kept history is always one checkpoint plus every control row after it. Control rows
    or checkpoints are never dropped from inside the retained window.
  * The window is flagged `shortened`. A capture taken then records the actual
    pre-event duration, gets Capture_Status Partial (missing item named), and replay
    stays Available from the later Replay_Start_Checkpoint as a partial replay.
  * If even the minimum (one checkpoint interval of history) exceeds the bound, that
    minimum is still kept (`bound_exceeded` is set) because dropping it would leave
    no replayable evidence.
The bound covers the rolling buffer only. A capture adds a frozen pre-event copy, the
post-event arrays and write transients, reported separately.

Run all measurements (alone on the machine):  python -m spikes.batch1b.buffer_memory
"""
from __future__ import annotations

import argparse
import gc
import json
import math
import os
import platform
import statistics
import subprocess
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

import mujoco
import numpy as np

from spikes.batch1a.checkpoints import SIG
from spikes.batch1a.run_sim import FIXTURE

ROOT = Path(__file__).resolve().parents[2]
F8 = 8  # float64 bytes
MB = 1e6  # 1 MB = 10**6 bytes in every number reported here
DEFAULT_BOUND_BYTES = 100_000_000  # OQ-7 proposal (pending user approval)
TELEMETRY_COLUMNS_FIXED = ["sim_step", "sim_time", "base_x", "base_y", "base_yaw",
                           "lin_vel_x", "lin_vel_y", "lin_vel_z",
                           "ang_vel_x", "ang_vel_y", "ang_vel_z"]
TELEMETRY_COLUMNS_TAIL = ["n_contacts", "peak_contact_normal_force", "peak_penetration"]


# --------------------------------------------------------------------------- RSS

def read_status_kb(field_name: str) -> int:
    with open("/proc/self/status") as fh:
        for line in fh:
            if line.startswith(field_name + ":"):
                return int(line.split()[1])
    raise KeyError(field_name)


def rss_mb() -> float:
    return read_status_kb("VmRSS") * 1024 / MB


def hwm_mb() -> float:
    return read_status_kb("VmHWM") * 1024 / MB


def reset_hwm() -> bool:
    """Reset the peak-RSS counter (VmHWM) of this process. Linux only."""
    try:
        with open("/proc/self/clear_refs", "w") as fh:
            fh.write("5")
        return True
    except OSError:
        return False


def machine_state() -> dict:
    mem = {}
    with open("/proc/meminfo") as fh:
        for line in fh:
            k, v = line.split(":")
            if k in ("MemTotal", "MemFree", "MemAvailable", "SwapFree"):
                mem[k + "_MB"] = round(int(v.split()[0]) * 1024 / MB, 1)
    return {**mem, "loadavg_1_5_15": os.getloadavg()}


# ------------------------------------------------------------------ rolling buffer

@dataclass(frozen=True)
class BufferConfig:
    timestep: float
    ctrl_dim: int
    state_dim: int
    tele_dim: int
    pre_event_s: float = 20.0
    post_event_s: float = 10.0
    interval_s: float = 1.0
    tele_hz: float = 50.0
    max_bytes: int = DEFAULT_BOUND_BYTES

    @property
    def pre_steps(self) -> int:
        return round(self.pre_event_s / self.timestep)

    @property
    def post_steps(self) -> int:
        return round(self.post_event_s / self.timestep)

    @property
    def interval_steps(self) -> int:
        return max(1, round(self.interval_s / self.timestep))

    @property
    def tele_every(self) -> int:
        return max(1, round(1.0 / (self.tele_hz * self.timestep)))


def alloc_bytes(cfg: BufferConfig, rows: int) -> int:
    """Bytes of the three rings for a retained span of `rows` control rows."""
    te, iv = cfg.tele_every, cfg.interval_steps
    return (rows * cfg.ctrl_dim * F8
            + (rows // te + 2) * cfg.tele_dim * F8
            + (rows // iv + 3) * cfg.state_dim * F8)


@dataclass(frozen=True)
class Plan:
    rows: int                 # retained span capacity in control rows
    nominal_rows: int         # rows the retention rule needs (P + interval + 1)
    alloc_bytes: int
    limited: bool             # rows < nominal_rows: the bound shortens the window
    bound_exceeded: bool      # even the minimum span is above the bound


def plan_capacity(cfg: BufferConfig) -> Plan:
    nominal = cfg.pre_steps + cfg.interval_steps + 1
    minimum = cfg.interval_steps + 1
    if alloc_bytes(cfg, nominal) <= cfg.max_bytes:
        return Plan(nominal, nominal, alloc_bytes(cfg, nominal), False, False)
    if alloc_bytes(cfg, minimum) > cfg.max_bytes:
        return Plan(minimum, nominal, alloc_bytes(cfg, minimum), True, True)
    lo, hi = minimum, nominal  # alloc(lo) fits, alloc(hi) does not
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if alloc_bytes(cfg, mid) <= cfg.max_bytes:
            lo = mid
        else:
            hi = mid
    return Plan(lo, nominal, alloc_bytes(cfg, lo), True, False)


def max_pre_event_s(cfg: BufferConfig) -> float:
    """Longest nominal Pre_Event_Window that fits cfg.max_bytes (rows = P + interval + 1)."""
    lo, hi = 0, 10_000_000
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if alloc_bytes(cfg, mid + cfg.interval_steps + 1) <= cfg.max_bytes:
            lo = mid
        else:
            hi = mid
    return lo * cfg.timestep


class BufferError(RuntimeError):
    pass


@dataclass
class FrozenPre:
    """Copy of the retained window taken at the trigger (pre-event evidence)."""
    trigger_step: int
    start_step: int                   # Replay_Start_Checkpoint step
    ctrl: np.ndarray                  # rows start_step..trigger_step inclusive
    tele: np.ndarray                  # telemetry rows with start_step <= step <= trigger_step
    cp_steps: list[int]
    cp_states: list[np.ndarray]
    nominal_pre_s: float
    actual_pre_s: float
    shortened: bool

    @property
    def nbytes(self) -> int:
        return self.ctrl.nbytes + self.tele.nbytes + sum(s.nbytes for s in self.cp_states)


class RollingBuffer:
    """Preallocated numpy rings; retention rule applied at every step."""

    def __init__(self, cfg: BufferConfig):
        self.cfg = cfg
        self.plan = plan_capacity(cfg)
        R = self.plan.rows
        self.rows = R
        self.tele_cap = R // cfg.tele_every + 2
        self.cp_cap = R // cfg.interval_steps + 3
        self.ctrl = np.zeros((R, cfg.ctrl_dim))
        self.tele = np.zeros((self.tele_cap, cfg.tele_dim))
        self.cps = np.zeros((self.cp_cap, cfg.state_dim))
        self.start = 0                # Replay_Start_Checkpoint step
        self.next_step = 0
        self.shortened_now = False
        self.shortened_steps = 0      # number of steps at which the bound shortened the window
        self.max_span_rows = 0

    # sizes ---------------------------------------------------------------
    @property
    def nbytes_allocated(self) -> int:
        return self.ctrl.nbytes + self.tele.nbytes + self.cps.nbytes

    @property
    def nbytes_used(self) -> int:
        c = self.cfg
        n_rows = self.next_step - self.start
        n_tele = (self.next_step - 1) // c.tele_every - (-(-self.start // c.tele_every)) + 1 \
            if self.next_step > 0 else 0
        n_cp = (self.next_step - 1) // c.interval_steps - self.start // c.interval_steps + 1 \
            if self.next_step > 0 else 0
        return n_rows * c.ctrl_dim * F8 + max(n_tele, 0) * c.tele_dim * F8 + n_cp * c.state_dim * F8

    def counts(self) -> dict:
        c = self.cfg
        k = self.next_step - 1
        return {"ctrl_rows": self.next_step - self.start,
                "telemetry_rows": max(0, k // c.tele_every - (-(-self.start // c.tele_every)) + 1),
                "checkpoints": k // c.interval_steps - self.start // c.interval_steps + 1}

    # write ---------------------------------------------------------------
    def record_step(self, step: int, ctrl_row: np.ndarray,
                    tele_row: np.ndarray | None = None,
                    state: np.ndarray | None = None) -> None:
        c = self.cfg
        if step != self.next_step:
            raise BufferError(f"step {step} is not contiguous (expected {self.next_step})")
        has_cp = step % c.interval_steps == 0
        if has_cp != (state is not None):
            raise BufferError("a checkpoint state is required exactly at multiples of the interval")
        if (step % c.tele_every == 0) != (tele_row is not None):
            raise BufferError("a telemetry row is required exactly at multiples of the telemetry period")
        if has_cp:  # written first: cp ring has one spare slot
            self.cps[(step // c.interval_steps) % self.cp_cap] = state
        self._enforce(step)
        self.ctrl[step % self.rows] = ctrl_row
        if tele_row is not None:
            self.tele[(step // c.tele_every) % self.tele_cap] = tele_row
        self.next_step = step + 1
        self.max_span_rows = max(self.max_span_rows, self.next_step - self.start)

    def _enforce(self, k: int) -> None:
        c = self.cfg
        iv = c.interval_steps
        # retention rule: latest checkpoint with step <= k - P_steps, else step 0
        ideal = ((k - c.pre_steps) // iv) * iv if k >= c.pre_steps else 0
        # byte bound: after writing row k the span k+1-start must fit the ring
        bound_start = max(0, -(-(k + 1 - self.rows) // iv) * iv)
        start = max(ideal, bound_start, self.start)
        self.shortened_now = start > ideal
        if self.shortened_now:
            self.shortened_steps += 1
        self.start = start

    # read ----------------------------------------------------------------
    def ctrl_rows(self, a: int, b: int) -> np.ndarray:
        """Copy of control rows a..b-1 (must lie inside the retained window)."""
        if a < self.start or b > self.next_step or a > b:
            raise BufferError(f"rows {a}..{b} outside retained window {self.start}..{self.next_step}")
        idx = np.arange(a, b) % self.rows
        return self.ctrl[idx]

    def tele_rows(self, a: int, b: int) -> np.ndarray:
        """Copy of telemetry rows with a <= step <= b."""
        te = self.cfg.tele_every
        j0, j1 = -(-a // te), b // te
        return self.tele[np.arange(j0, j1 + 1) % self.tele_cap]

    def checkpoint(self, step: int) -> np.ndarray:
        iv = self.cfg.interval_steps
        if step % iv or step < self.start or step >= self.next_step:
            raise BufferError(f"no retained checkpoint at step {step}")
        return self.cps[(step // iv) % self.cp_cap]

    def freeze(self, trigger_step: int) -> FrozenPre:
        """Pre-event evidence: Replay_Start_Checkpoint .. trigger (inclusive)."""
        if trigger_step != self.next_step - 1:
            raise BufferError("freeze must be called right after recording the trigger step")
        c = self.cfg
        iv = c.interval_steps
        steps = list(range(self.start, trigger_step + 1, iv))
        states = [self.checkpoint(s).copy() for s in steps]
        actual = (trigger_step - self.start) * c.timestep
        return FrozenPre(trigger_step, self.start,
                         self.ctrl_rows(self.start, trigger_step + 1),
                         self.tele_rows(self.start, trigger_step),
                         steps, states, c.pre_event_s, actual, self.shortened_now)


@dataclass
class Capture:
    """Post-event recorder. Preallocated, so its memory is fixed at creation."""
    cfg: BufferConfig
    pre: FrozenPre
    n_ctrl: int = 0
    n_tele: int = 0
    n_cp: int = 0
    end_reason: str = ""
    post_ctrl: np.ndarray = field(init=False)
    post_tele: np.ndarray = field(init=False)
    post_cps: np.ndarray = field(init=False)
    post_cp_steps: list[int] = field(default_factory=list)

    def __post_init__(self) -> None:
        c = self.cfg
        self.post_ctrl = np.zeros((c.post_steps, c.ctrl_dim))
        self.post_tele = np.zeros((c.post_steps // c.tele_every + 1, c.tele_dim))
        self.post_cps = np.zeros((c.post_steps // c.interval_steps + 1, c.state_dim))

    @property
    def nbytes(self) -> int:
        return self.post_ctrl.nbytes + self.post_tele.nbytes + self.post_cps.nbytes

    @property
    def last_step(self) -> int:
        return self.pre.trigger_step + self.n_ctrl

    @property
    def done(self) -> bool:
        return self.n_ctrl >= self.cfg.post_steps

    def add(self, step: int, ctrl_row, tele_row=None, state=None) -> None:
        if step != self.last_step + 1:
            raise BufferError("post-event steps must be contiguous")
        self.post_ctrl[self.n_ctrl] = ctrl_row
        self.n_ctrl += 1
        if tele_row is not None:
            self.post_tele[self.n_tele] = tele_row
            self.n_tele += 1
        if state is not None:
            self.post_cps[self.n_cp] = state
            self.post_cp_steps.append(step)
            self.n_cp += 1

    def status(self) -> dict:
        missing = []
        if self.pre.shortened:
            missing.append(f"pre-event window shortened by memory bound: "
                           f"{self.pre.actual_pre_s:.3f} s of nominal {self.pre.nominal_pre_s:.1f} s")
        post_s = self.n_ctrl * self.cfg.timestep
        if not self.done:
            missing.append(f"post-event window ended early: {post_s:.3f} s of {self.cfg.post_event_s:.1f} s")
        return {"capture_status": "Partial" if missing else "Complete",
                "missing_items": missing,
                # gap-free control history from the Replay_Start_Checkpoint is present
                "replay_availability": "Available",
                "replay_label": ("partial replay (start checkpoint later than nominal window)"
                                 if self.pre.shortened else "full"),
                "actual_pre_event_s": self.pre.actual_pre_s,
                "actual_post_event_s": post_s}

    def save_incident(self, out_dir: Path, extra_meta: dict | None = None) -> dict:
        """Write metadata.json and recording.npz (uncompressed). Returns sizes."""
        out_dir.mkdir(parents=True, exist_ok=True)
        p = self.pre
        arrays: dict[str, np.ndarray] = {
            "ctrl_first_step": np.array(p.start_step),
            "ctrl": np.concatenate([p.ctrl, self.post_ctrl[:self.n_ctrl]]),
            "telemetry": np.concatenate([p.tele, self.post_tele[:self.n_tele]]),
        }
        steps = p.cp_steps + self.post_cp_steps
        arrays["checkpoint_steps"] = np.array(steps)
        for j, s in enumerate(p.cp_states):
            arrays[f"checkpoint_{j}"] = s
        for j in range(self.n_cp):
            arrays[f"checkpoint_{len(p.cp_states) + j}"] = self.post_cps[j]
        npz = out_dir / "recording.npz"
        np.savez(npz, **arrays)
        meta = {"schema_version": 1, "trigger_step": p.trigger_step,
                "replay_start_step": p.start_step, "last_step": self.last_step,
                "state_signature": SIG.name, "timestep": self.cfg.timestep,
                **self.status(), **(extra_meta or {})}
        (out_dir / "metadata.json").write_text(json.dumps(meta, indent=2))
        return {"npz_bytes": npz.stat().st_size, "n_checkpoints": len(steps),
                "ctrl_rows": int(arrays["ctrl"].shape[0]),
                "telemetry_rows": int(arrays["telemetry"].shape[0])}


# ------------------------------------------------------------------------ models

def large_mjcf(n_bodies: int = 500, n_actuators: int = 200, chain_len: int = 6,
               geoms_per_body: int = 4, total_geoms: int = 2000) -> str:
    """MJCF text near the OQ-13 limits. `n_bodies` counts the world body.

    One free-floating base plus short hinge chains (limbs) around it. Only one geom per
    body can touch the floor; everything else has contype/conaffinity 0 so there are no
    self-contacts. One hinge per non-base body: nv = 6 + (n_bodies - 2).
    """
    n_children = n_bodies - 2  # world and base excluded
    n_limbs = math.ceil(n_children / chain_len)
    kinds = ["sphere", "capsule", "box", "ellipsoid"]
    sizes = {"sphere": "0.01", "capsule": "0.006 0.012", "box": "0.01 0.008 0.006",
             "ellipsoid": "0.012 0.008 0.006"}

    def geoms(prefix: str, n: int, collide_first: bool) -> list[str]:
        out = []
        for g in range(n):
            col = 'contype="2" conaffinity="1"' if (collide_first and g == 0) else 'contype="0" conaffinity="0"'
            kind = kinds[g % 4]
            out.append(f'<geom name="{prefix}_g{g}" type="{kind}" size="{sizes[kind]}" '
                       f'pos="{0.002 * g:.3f} 0 {0.002 * g:.3f}" mass="0.002" {col}/>')
        return out

    lines = ['<mujoco model="large_synthetic">',
             '  <compiler angle="radian"/>',
             '  <option timestep="0.002" integrator="implicitfast"/>',
             '  <default><joint damping="0.2" armature="0.002" limited="true" range="-0.8 0.8"/></default>',
             '  <worldbody>',
             '    <geom name="floor" type="plane" size="5 5 0.1" contype="1" conaffinity="2"/>',
             '    <body name="base" pos="0 0 0.3">',
             '      <freejoint name="base_free"/>',
             '      <geom name="base_box" type="box" size="0.15 0.1 0.03" mass="1.0" contype="2" conaffinity="1"/>']
    extra = total_geoms - 1 - 1 - geoms_per_body * n_children  # floor, base_box, children
    lines += ["      " + g for g in geoms("base", max(extra, 0), False)]
    joint_names: list[str] = []
    made = 0
    for limb in range(n_limbs):
        ang = 2 * math.pi * limb / n_limbs
        depth = 0
        indent = "      "
        opened = 0
        while depth < chain_len and made < n_children:
            name = f"l{limb}_b{depth}"
            pos = f"{0.12 * math.cos(ang):.4f} {0.12 * math.sin(ang):.4f} 0" if depth == 0 else "0.03 0 0"
            euler = f' euler="0 0 {ang:.4f}"' if depth == 0 else ""
            axis = "0 1 0" if depth % 2 == 0 else "0 0 1"
            lines.append(f'{indent}<body name="{name}" pos="{pos}"{euler}>')
            lines.append(f'{indent}  <joint name="{name}_j" type="hinge" axis="{axis}"/>')
            lines += [f"{indent}  " + g for g in geoms(name, geoms_per_body, True)]
            joint_names.append(f"{name}_j")
            indent += "  "
            opened += 1
            depth += 1
            made += 1
        for _ in range(opened):
            indent = indent[:-2]
            lines.append(f"{indent}</body>")
    lines += ['    </body>', '  </worldbody>', '  <actuator>']
    for i, jn in enumerate(joint_names[:n_actuators]):
        lines.append(f'    <motor name="m{i}" joint="{jn}" gear="0.05" ctrllimited="true" ctrlrange="-1 1"/>')
    lines += ['  </actuator>', '</mujoco>']
    return "\n".join(lines)


def build_model(key: str) -> mujoco.MjModel:
    if key == "tiny":
        return mujoco.MjModel.from_xml_path(str(FIXTURE))
    if key == "large":
        return mujoco.MjModel.from_xml_string(large_mjcf())
    raise ValueError(key)


def model_dims(model: mujoco.MjModel) -> dict:
    return {"nbody": model.nbody, "njnt": model.njnt, "ngeom": model.ngeom, "nq": model.nq,
            "nv": model.nv, "na": model.na, "nu": model.nu,
            "state_size_floats": int(mujoco.mj_stateSize(model, SIG)),
            "state_bytes": int(mujoco.mj_stateSize(model, SIG)) * F8}


def telemetry_dim(model: mujoco.MjModel) -> int:
    return len(TELEMETRY_COLUMNS_FIXED) + (model.nq - 7) + (model.nv - 6) + len(TELEMETRY_COLUMNS_TAIL)


def telemetry_columns(model: mujoco.MjModel) -> list[str]:
    return (TELEMETRY_COLUMNS_FIXED + [f"qpos_{i}" for i in range(7, model.nq)]
            + [f"qvel_{i}" for i in range(6, model.nv)] + TELEMETRY_COLUMNS_TAIL)


def telemetry_row(model: mujoco.MjModel, data: mujoco.MjData, step: int,
                  out: np.ndarray) -> np.ndarray:
    """Telemetry for the current state. Base is the first (free-joint) body."""
    q, v = data.qpos, data.qvel
    w, x, y, z = q[3:7]
    out[0], out[1] = step, data.time
    out[2], out[3] = q[0], q[1]
    out[4] = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    out[5:8] = v[0:3]
    out[8:11] = v[3:6]
    nj, nvj = model.nq - 7, model.nv - 6
    out[11:11 + nj] = q[7:]
    out[11 + nj:11 + nj + nvj] = v[6:]
    c = 11 + nj + nvj
    peak_f, peak_d = 0.0, 0.0
    force = np.zeros(6)
    for i in range(min(data.ncon, 16)):
        mujoco.mj_contactForce(model, data, i, force)
        peak_f = max(peak_f, force[0])
        peak_d = max(peak_d, -float(data.contact.dist[i]))
    out[c], out[c + 1], out[c + 2] = data.ncon, peak_f, peak_d
    return out


def make_config(model: mujoco.MjModel, **kw) -> BufferConfig:
    return BufferConfig(timestep=float(model.opt.timestep), ctrl_dim=model.nu,
                        state_dim=int(mujoco.mj_stateSize(model, SIG)),
                        tele_dim=telemetry_dim(model), **kw)


class Driver:
    """Steps a model with a deterministic control pattern; optionally records."""

    def __init__(self, model: mujoco.MjModel, cfg: BufferConfig):
        self.model, self.cfg = model, cfg
        self.data = mujoco.MjData(model)
        mujoco.mj_forward(model, self.data)
        self.step = 0
        self.phase = np.linspace(0, 2 * math.pi, max(model.nu, 1), endpoint=False)
        self.tele = np.zeros(cfg.tele_dim)
        self.state = np.zeros(cfg.state_dim)
        self.ctrl = np.zeros(model.nu)

    def advance(self, buffer: RollingBuffer | None, capture: Capture | None = None) -> None:
        m, d, c = self.model, self.data, self.cfg
        k = self.step
        if m.nu:
            self.ctrl[:] = np.sin(2.0 * d.time + self.phase) * (0.5 if m.nu > 2 else 20.0)
            d.ctrl[:] = self.ctrl
        tele = telemetry_row(m, d, k, self.tele) if k % c.tele_every == 0 else None
        state = None
        if k % c.interval_steps == 0:
            mujoco.mj_getState(m, d, self.state, SIG)
            state = self.state
        if buffer is not None:
            buffer.record_step(k, self.ctrl, tele, state)
        if capture is not None and k > capture.pre.trigger_step and not capture.done:
            capture.add(k, self.ctrl, tele, state)
        mujoco.mj_step(m, d)
        self.step = k + 1


# --------------------------------------------------------------------- measurement

def run_child(key: str, out_dir: Path, stepping_s: float = 10.0, record_s: float = 45.0) -> dict:
    """One measurement in a fresh process. All stages for one model."""
    gc.collect()
    res: dict = {"model": key, "pid": os.getpid()}
    stages: dict[str, float] = {"a_idle_imports": rss_mb()}
    model = build_model(key)
    gc.collect()
    stages["b_model_loaded"] = rss_mb()
    cfg = make_config(model)
    res["model_dims"] = model_dims(model)
    res["telemetry_columns"] = cfg.tele_dim

    # (c) stepping without recording
    drv = Driver(model, cfg)
    t0 = time.perf_counter()
    for _ in range(round(stepping_s / cfg.timestep)):
        drv.advance(None)
    res["stepping_wall_s"] = round(time.perf_counter() - t0, 2)
    gc.collect()
    stages["c_stepping_no_recording"] = rss_mb()
    del drv

    # (d) recording at steady state (buffer wrapped: record_s > pre + interval)
    buf = RollingBuffer(cfg)
    drv = Driver(model, cfg)
    t0 = time.perf_counter()
    for _ in range(round(record_s / cfg.timestep)):
        drv.advance(buf)
    res["recording_wall_s"] = round(time.perf_counter() - t0, 2)
    gc.collect()
    stages["d_recording_steady_state"] = rss_mb()
    res["buffer"] = {"allocated_bytes": buf.nbytes_allocated, "used_bytes": buf.nbytes_used,
                     "ctrl_bytes": buf.ctrl.nbytes, "telemetry_bytes": buf.tele.nbytes,
                     "checkpoint_bytes": buf.cps.nbytes, "counts": buf.counts(),
                     "per_step_control_bytes": cfg.ctrl_dim * F8,
                     "telemetry_row_bytes": cfg.tele_dim * F8,
                     "retained_start_step": buf.start, "next_step": buf.next_step,
                     "retained_pre_s": (buf.next_step - 1 - buf.start) * cfg.timestep,
                     "plan_rows": buf.plan.rows, "limited": buf.plan.limited}

    # (e) capture: freeze + 10 s post + write. Peak RSS since a reset of VmHWM.
    res["hwm_reset_supported"] = reset_hwm()
    base_rss = rss_mb()
    trigger = drv.step - 1
    pre = buf.freeze(trigger)
    cap = Capture(cfg, pre)
    stages["e1_after_freeze"] = rss_mb()
    peak_freeze = hwm_mb()
    while not cap.done:
        drv.advance(buf, cap)
    stages["e2_after_post_event"] = rss_mb()
    peak_post = hwm_mb()
    reset_hwm()
    before_save = rss_mb()
    sizes = cap.save_incident(out_dir)
    peak_save = hwm_mb()
    stages["e3_after_save"] = rss_mb()
    res["capture"] = {"frozen_pre_bytes": pre.nbytes, "post_arrays_bytes": cap.nbytes,
                      "rss_before_capture_MB": base_rss,
                      "peak_rss_freeze_MB": peak_freeze, "peak_rss_post_event_MB": peak_post,
                      "rss_before_save_MB": before_save, "peak_rss_during_save_MB": peak_save,
                      "save_transient_over_rss_MB": peak_save - before_save,
                      "peak_rss_capture_MB": max(peak_freeze, peak_post, peak_save),
                      "disk": sizes, "status": cap.status()}
    # (f) capture released (rolling buffer still alive)
    del cap, pre, drv
    gc.collect()
    stages["f_after_capture_released"] = rss_mb()
    res["rss_MB"] = {k: round(v, 1) for k, v in stages.items()}
    return res


def summarize(runs: list[dict]) -> dict:
    keys = list(runs[0]["rss_MB"].keys())
    out = {k: {"min": min(r["rss_MB"][k] for r in runs),
               "median": statistics.median(r["rss_MB"][k] for r in runs),
               "max": max(r["rss_MB"][k] for r in runs)} for k in keys}
    pk = [r["capture"]["peak_rss_capture_MB"] for r in runs]
    out["capture_peak_VmHWM"] = {"min": min(pk), "median": statistics.median(pk), "max": max(pk)}
    return out


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--child", choices=["tiny", "large"])
    ap.add_argument("--out", default=str(ROOT / ".tmp" / "buffer_memory"))
    ap.add_argument("--repeats", type=int, default=3)
    ap.add_argument("--results", default=str(Path(__file__).with_name("buffer_memory_results.json")))
    args = ap.parse_args()
    if args.child:
        print("RESULT_JSON " + json.dumps(run_child(args.child, Path(args.out))))
        return
    report: dict = {"environment": {"mujoco": mujoco.__version__, "numpy": np.__version__,
                                    "python": platform.python_version(),
                                    "machine": platform.machine(), "cpu_count": os.cpu_count()},
                    "models": {}}
    for key in ("tiny", "large"):
        runs = []
        for i in range(args.repeats):
            state = machine_state()
            proc = subprocess.run([sys.executable, "-m", "spikes.batch1b.buffer_memory",
                                   "--child", key, "--out", str(Path(args.out) / f"{key}_{i}")],
                                  cwd=ROOT, capture_output=True, text=True, timeout=1500)
            line = [ln for ln in proc.stdout.splitlines() if ln.startswith("RESULT_JSON ")]
            if proc.returncode or not line:
                raise SystemExit(f"child failed ({key} #{i}): {proc.stderr[-2000:]}")
            r = json.loads(line[-1][len("RESULT_JSON "):])
            r["machine_before"] = state
            runs.append(r)
            print(key, i, r["rss_MB"], flush=True)
        report["models"][key] = {"runs": runs, "rss_summary": summarize(runs)}
    Path(args.results).write_text(json.dumps(report, indent=2))
    print("wrote", args.results)


if __name__ == "__main__":
    main()
