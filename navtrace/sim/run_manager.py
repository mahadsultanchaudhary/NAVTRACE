"""Run manager: starts the worker process, receives its messages in the main process, runs Detector_A,
keeps the rolling buffer and captures incidents. One run at a time.

The rolling buffer lives here, not in the worker, so evidence already received survives a worker crash.
"""
from __future__ import annotations

import math
import multiprocessing as mp
import queue
import threading
import time
import uuid
from collections import deque
from pathlib import Path
from typing import Any

import mujoco

from navtrace.core.types import CaptureStatus, SimulationStatus
from navtrace.detectors.stall import StallDetector
from navtrace.examples.registry import EXAMPLES_DIR
from navtrace.recorder.capture import OpenCapture, finalise
from navtrace.recorder.rolling_buffer import RollingBuffer
from navtrace.sim import protocol as P
from navtrace.sim.obstacles import obstacle_outlines
from navtrace.sim.run_source import RunSource, example_source
from navtrace.sim.worker import worker_main

# Column positions in a telemetry row (see MEASUREMENT_FIELDS).
C_STEP, C_TIME, C_X, C_Y, C_YAW, C_VX, C_VY, C_CMD = 0, 1, 2, 3, 4, 5, 6, 12
_ORDER = (P.CONTROL, P.CHECKPOINT, P.TELEMETRY, P.STATUS, P.EXIT)


class RunManager:
    def __init__(self, incidents_dir: Path, examples_dir: Path = EXAMPLES_DIR) -> None:
        self.incidents_dir = incidents_dir
        self.examples_dir = examples_dir
        self._lock = threading.RLock()
        self._thread: threading.Thread | None = None
        self._proc: Any = None
        self.status = SimulationStatus.READY
        self._reset_run_state()

    # ------------------------------------------------------------------ state
    def _reset_run_state(self) -> None:
        self.run_id = ""
        self.example_id = ""
        self.source: RunSource | None = None
        self.cfg: dict[str, Any] = {}
        self.buf = RollingBuffer()
        self.detector = StallDetector()
        self.cap: OpenCapture | None = None
        self.cap_end_step: int | None = None
        self.last_seq: dict[str, int] = {}
        self.last_ctrl_step = -1
        self.gaps: list[dict[str, Any]] = []
        self.events: list[dict[str, Any]] = []
        self.incident_ids: list[str] = []
        self.latest: tuple[float, ...] | None = None
        self.trail: deque[tuple[float, float]] = deque(maxlen=600)
        self.final_info: dict[str, Any] = {}
        self.exit_info: dict[str, Any] | None = None
        self.wall_start = 0.0
        self.wall_end: float | None = None
        self.sim_config: dict[str, Any] = {}
        self.obstacles: list[list[list[float]]] = []
        self.error = ""
        self.stop_requested = False
        self.paused = False

    @property
    def active(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def _event(self, sim_time: float, severity: str, text: str) -> None:
        self.events.append({"sim_time": round(sim_time, 3), "severity": severity, "text": text})

    # ------------------------------------------------------------------ control
    def start(self, example_id: str, speed: float = 1.0, max_duration_override: float | None = None) -> tuple[bool, str]:
        """Start a built-in example."""
        src = example_source(example_id, self.examples_dir)
        if src is None:
            return False, "That example could not be loaded."
        return self.start_source(src, speed, max_duration_override)

    def start_source(self, src: RunSource, speed: float = 1.0, max_duration_override: float | None = None) -> tuple[bool, str]:
        """Start a run from an example or from a project source resolved by the server."""
        with self._lock:
            if self.active:
                return False, "A run is already active. Stop it first."
            if not (speed >= 0 and math.isfinite(speed)):
                return False, "Speed must be 0 (as fast as possible) or a positive number."
            try:
                m = mujoco.MjModel.from_xml_path(src.model_path)
            except Exception as exc:
                return False, f"The model could not be compiled: {exc}"
            self._reset_run_state()
            self.source = src
            self.cfg = src.cfg()
            self.example_id = src.source_id
            self.run_id = uuid.uuid4().hex[:12]
            rc = self.cfg["run_configuration"]
            self.buf = RollingBuffer(pre_event_window_s=float(rc["pre_event_window_s"]))
            self.detector = StallDetector.from_config(self.cfg["detector_profile"]["detector_a"])
            self.obstacles = obstacle_outlines(m, src.draw_all_static_geoms, src.robot.get("base_body"))
            self.sim_config = {"timestep_s": float(m.opt.timestep), "integrator": int(m.opt.integrator), "nu": int(m.nu)}
            self.status = SimulationStatus.RUNNING
            ctx = mp.get_context("spawn")
            self._queues = {k: ctx.Queue(P.QUEUE_BOUNDS[k]) for k in P.MESSAGE_TYPES}
            self._cmd_q = ctx.Queue(16)
            self._proc = ctx.Process(target=worker_main, args=(src.source_id, self.run_id, self._queues, self._cmd_q, speed,
                                                                max_duration_override, src.to_dict()), daemon=True)
            self.wall_start = time.perf_counter()
            self._proc.start()
            self._thread = threading.Thread(target=self._receive_loop, name="navtrace-receiver", daemon=True)
            self._thread.start()
            return True, ""

    def command(self, cmd: str) -> bool:
        with self._lock:
            if not self.active:
                return False
            if cmd == P.CMD_STOP:
                self.stop_requested = True
            elif cmd == P.CMD_PAUSE:
                self.paused = True
                if self.status is SimulationStatus.RUNNING:
                    self.status = SimulationStatus.PAUSED
            elif cmd == P.CMD_RESUME:
                self.paused = False
                if self.status is SimulationStatus.PAUSED:
                    self.status = SimulationStatus.CAPTURING_INCIDENT if self.cap else SimulationStatus.RUNNING
            try:
                self._cmd_q.put_nowait(cmd)
            except queue.Full:
                return False
            return True

    def wait(self, timeout: float = 120.0) -> bool:
        t = self._thread
        if t is not None:
            t.join(timeout)
        return not self.active

    # ------------------------------------------------------------------ receiving
    def _drain(self) -> bool:
        progressed = False
        for kind in _ORDER:
            q = self._queues[kind]
            for _ in range(2000):
                try:
                    msg = q.get_nowait()
                except queue.Empty:
                    break
                except (EOFError, OSError):
                    break
                progressed = True
                with self._lock:
                    self._handle(msg)
        return progressed

    def _receive_loop(self) -> None:
        try:
            while True:
                progressed = self._drain()
                if self.exit_info is not None:
                    self._drain()
                    break
                if not self._proc.is_alive() and not progressed:
                    time.sleep(0.1)
                    if not self._drain():
                        break
                if not progressed:
                    time.sleep(0.004)
                self._try_finalise_pending()
        finally:
            with self._lock:
                self._finish_run()

    def _handle(self, msg: dict[str, Any]) -> None:
        if msg.get("run_id") != self.run_id:
            return   # a message from another run (after a restart) is discarded
        kind, seq, step, payload = msg["type"], msg["seq"], msg["step"], msg["payload"]
        prev = self.last_seq.get(kind, -1)
        if seq != prev + 1:
            self.gaps.append({"type": kind, "first_missing_seq": prev + 1, "last_missing_seq": seq - 1, "at_step": step})
        self.last_seq[kind] = seq
        if kind == P.CONTROL:
            if self.last_ctrl_step >= 0 and step != self.last_ctrl_step + 1:
                self.gaps.append({"type": kind, "first_missing_step": self.last_ctrl_step + 1, "last_missing_step": step - 1})
            self.last_ctrl_step = step
            self.buf.add_control(step, payload)
        elif kind == P.CHECKPOINT:
            self.buf.add_checkpoint(step, payload[0], payload[1])
        elif kind == P.TELEMETRY:
            self._on_telemetry(payload)
        elif kind == P.STATUS:
            if "error" in payload:
                self.error = payload["error"]
            self.final_info.update(payload)
        elif kind == P.EXIT:
            self.exit_info = payload

    def _on_telemetry(self, row: tuple[float, ...]) -> None:
        self.buf.add_telemetry(row)
        self.latest = row
        if int(row[C_STEP]) % 50 == 0:
            self.trail.append((row[C_X], row[C_Y]))
        trig = self.detector.update(row[C_TIME], int(row[C_STEP]), row[C_CMD], math.hypot(row[C_VX], row[C_VY]))
        if trig is not None:
            self._event(trig.sim_time, trig.severity.value, "Detector_A: Possible robot stall (observed condition; cause not determined)")
            if self.detector.capture_enabled:
                if self.cap is not None:
                    self.cap.triggers.append(trig)   # joins the active incident
                else:
                    start = self.buf.start_checkpoint_for(trig.sim_time)
                    if start is not None:
                        self.buf.hold_from_step = start.step
                        rc = self.cfg["run_configuration"]
                        self.cap = OpenCapture(start, [trig], trig.sim_time, float(rc["post_event_window_s"]), float(rc["pre_event_window_s"]))
                        self.status = SimulationStatus.CAPTURING_INCIDENT
        if self.cap is not None and self.cap_end_step is None and row[C_TIME] >= self.cap.window_end_time:
            self.cap_end_step = int(row[C_STEP])

    def _have_controls_to(self, step: int) -> bool:
        return self.buf.control_start + len(self.buf.controls) >= step

    def _try_finalise_pending(self) -> None:
        with self._lock:
            if self.cap is not None and self.cap_end_step is not None and self._have_controls_to(self.cap_end_step):
                self._write_incident(self.cap_end_step, None)

    def _write_incident(self, end_step: int, early_reason: str | None) -> None:
        cap = self.cap
        assert cap is not None
        src = self.source
        assert src is not None
        sources = {n: Path(p) for n, p in src.model_files.items()}
        end_time = end_step * self.sim_config["timestep_s"]
        try:
            d, status = finalise(
                self.incidents_dir, cap, self.buf, example_id=src.source_id if src.kind == "example" else src.title, run_id=self.run_id,
                end_step=end_step, end_time=end_time, ended_early_reason=early_reason, model_sources=sources,
                main_model_file=src.main_model_file, source_info={"kind": src.kind, "id": src.source_id, "title": src.title},
                sim_config=self.sim_config, run_config=dict(self.cfg["run_configuration"]), robot=dict(self.cfg["robot"]),
                gaps=self.gaps, run_final=None, last_step_received=self.last_ctrl_step, obstacles=self.obstacles)
            self.incident_ids.append(d.name)
            self._event(end_time, "Info", f"Incident {d.name} saved ({status.value}).")
        except Exception as exc:
            self._event(end_time, "Critical", f"The incident could not be saved: {exc}")
            self.error = f"The incident could not be saved: {exc}"
        self.cap = None
        self.cap_end_step = None
        self.buf.hold_from_step = None
        if self.status is SimulationStatus.CAPTURING_INCIDENT:
            self.status = SimulationStatus.PAUSED if self.paused else SimulationStatus.RUNNING

    def _finish_run(self) -> None:
        self.wall_end = time.perf_counter()
        crashed = self.exit_info is None
        if crashed:
            code = self._proc.exitcode if self._proc is not None else None
            self.error = self.error or f"The simulation worker ended without reporting (exit code {code})."
            self._event(self.latest[C_TIME] if self.latest else 0.0, "Critical", self.error)
        if self.cap is not None:
            last_tel = int(self.latest[C_STEP]) if self.latest else self.cap.start_checkpoint.step
            end_step = min(last_tel, self.buf.control_start + len(self.buf.controls))
            if self.cap_end_step is not None:
                end_step = min(self.cap_end_step, end_step)
                early = None if end_step == self.cap_end_step else "run ended"
            else:
                early = "worker ended unexpectedly" if crashed else ("stopped by user" if self.stop_requested else "run ended")
            self._write_incident(end_step, early)
        final = self.final_info.get("final")
        if crashed or (self.exit_info or {}).get("reason") in ("error", "invalid_profile"):
            self.status = SimulationStatus.FAILED
        elif final == P.FINAL_COMPLETED:
            self.status = SimulationStatus.COMPLETED
        elif final == P.FINAL_LIMIT:
            self.status = SimulationStatus.TIMED_OUT
            self._event(self.latest[C_TIME] if self.latest else 0.0, "Warning",
                        "Timeout_Event: the configured duration was reached before the goal (the run ends Timed Out).")
        else:
            self.status = SimulationStatus.TERMINATED
        try:
            self._proc.join(2)
            if self._proc.is_alive():
                self._proc.terminate()
        except Exception:
            pass

    # ------------------------------------------------------------------ view
    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            row = self.latest
            end = self.wall_end if self.wall_end is not None else time.perf_counter()
            wall = max(1e-9, end - self.wall_start) if self.wall_start else 0.0
            return {
                "status": self.status.value, "run_id": self.run_id, "example_id": self.example_id,
                "source_kind": self.source.kind if self.source else "", "title": self.source.title if self.source else "",
                "sim_time": row[C_TIME] if row else 0.0, "step": int(row[C_STEP]) if row else 0,
                "x": row[C_X] if row else 0.0, "y": row[C_Y] if row else 0.0,
                "yaw": row[C_YAW] if row else 0.0,
                "speed_m_s": math.hypot(row[C_VX], row[C_VY]) if row else 0.0,
                "commanded_speed_m_s": row[C_CMD] if row else 0.0,
                "trail": list(self.trail), "events": self.events[-50:], "incident_ids": list(self.incident_ids),
                "gaps": len(self.gaps), "capturing": self.cap is not None, "error": self.error,
                "real_time_factor": (row[C_TIME] / wall) if row and wall else 0.0,
                "buffer_mib": self.buf.approx_bytes() / 1048576.0,
                "obstacles": self.obstacles,
                "waypoints": self.cfg.get("control_profile", {}).get("config", {}).get("waypoints_m", []),
            }


__all__ = ["RunManager", "CaptureStatus"]
