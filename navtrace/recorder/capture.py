"""Capture: turn the frozen part of the rolling buffer into an incident record. Pure logic plus file writing."""
from __future__ import annotations

import datetime as _dt
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from navtrace.core.types import CaptureStatus, TriggerRecord
from navtrace.detectors.stall import EXPLANATION, MESSAGE
from navtrace.incidents.store import current_environment, write_incident
from navtrace.recorder.rolling_buffer import Checkpoint, RollingBuffer
from navtrace.sim.session import MEASUREMENT_FIELDS


@dataclass
class OpenCapture:
    """A capture window that is open: from the first trigger until the post-event window ends."""
    start_checkpoint: Checkpoint
    triggers: list[TriggerRecord]
    first_trigger_time: float
    post_event_window_s: float
    nominal_pre_event_s: float

    @property
    def window_end_time(self) -> float:
        return self.first_trigger_time + self.post_event_window_s


def new_incident_id(root: Path, stamp: str | None = None) -> str:
    base = stamp or _dt.datetime.now().strftime("%Y%m%d-%H%M%S")
    candidate, n = base, 1
    while (root / candidate).exists():
        n += 1
        candidate = f"{base}-{n}"
    return candidate


def finalise(root: Path, cap: OpenCapture, buf: RollingBuffer, *, example_id: str, run_id: str, end_step: int,
             end_time: float, ended_early_reason: str | None, model_sources: dict[str, Path], main_model_file: str,
             sim_config: dict[str, Any], run_config: dict[str, Any], robot: dict[str, Any],
             gaps: list[dict[str, Any]], run_final: str | None, last_step_received: int,
             obstacles: list[list[list[float]]] | None = None,
             source_info: dict[str, Any] | None = None) -> tuple[Path, CaptureStatus]:
    """Write the incident. `end_step` is the last step with evidence; fewer control rows than needed makes it Partial."""
    start = cap.start_checkpoint
    first = cap.triggers[0]
    rows = [r for r in buf.telemetry if start.step <= r[0] <= end_step]
    n_ctrl_needed = end_step - start.step
    ctrl_rows = [buf.controls[i - buf.control_start] for i in range(start.step, end_step)
                 if 0 <= i - buf.control_start < len(buf.controls)]
    missing: list[str] = []
    if len(ctrl_rows) != n_ctrl_needed:
        missing.append(f"control rows ({len(ctrl_rows)} of {n_ctrl_needed})")
    if any(g["type"] in ("CONTROL_INPUT", "STATE_CHECKPOINT") for g in gaps):
        missing.append("a gap was recorded in the control or checkpoint stream")
    actual_post = max(0.0, end_time - first.sim_time)
    if ended_early_reason:
        missing.append(f"post-event evidence (window cut short: {ended_early_reason}; recorded {actual_post:.2f} s of {cap.post_event_window_s:.1f} s)")
    status = CaptureStatus.PARTIAL if missing else CaptureStatus.COMPLETE
    arrays = {
        "checkpoint_state": start.state,
        "controls": np.array(ctrl_rows, dtype=float) if ctrl_rows else np.zeros((0, 0)),
        "telemetry": np.array(rows, dtype=float) if rows else np.zeros((0, len(MEASUREMENT_FIELDS))),
    }
    meta = {
        "title": f"{MESSAGE} ({example_id})",
        "created": _dt.datetime.now().astimezone().isoformat(timespec="seconds"),
        "example_id": example_id, "run_id": run_id, "main_model_file": main_model_file,
        "capture_status": status.value, "missing_items": missing,
        "triggers": [{"detector_id": t.detector_id, "message": MESSAGE, "severity": t.severity.value,
                      "sim_time": t.sim_time, "step": t.step_index, "duration_s": t.duration_s,
                      "thresholds": dict(t.threshold),
                      "note": "Observed condition. The cause is not determined. " + EXPLANATION} for t in cap.triggers],
        "start_checkpoint": {"step": start.step, "sim_time": start.sim_time},
        "end_step": end_step, "end_time": end_time, "last_step_received": last_step_received,
        "pre_event_window_nominal_s": cap.nominal_pre_event_s,
        "pre_event_window_actual_s": first.sim_time - start.sim_time,
        "post_event_window_nominal_s": cap.post_event_window_s, "post_event_window_actual_s": actual_post,
        "telemetry_columns": list(MEASUREMENT_FIELDS),
        "environment": current_environment(),
        "simulation_config": sim_config, "run_configuration": run_config, "robot": robot,
        "control_gaps": [g for g in gaps if g["type"] in ("CONTROL_INPUT", "STATE_CHECKPOINT")],
        "telemetry_gaps": [g for g in gaps if g["type"] == "TELEMETRY"],
        "run_final_status": run_final, "obstacles": obstacles or [],
        "source": source_info or {"kind": "example", "id": example_id},
        "wording": "Replay is tolerance-checked reproduction. Detector output is an observed condition, not a root cause.",
    }
    d = write_incident(root, new_incident_id(root), meta, arrays, model_sources)
    return d, status
