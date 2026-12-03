"""Replay engine: a fresh process restores the saved checkpoint, steps the recorded controls and compares.

The replay process receives only the incident folder path. It compiles the model copy stored in the incident,
restores the replay start checkpoint with mj_setState and applies control row k at state k. Motion comes from
stepped physics only. It does not refuse a MuJoCo version, OS or CPU difference; it runs when the stored model
compiles and the state size equals the stored checkpoint, and the comparator then labels the result.
"""
from __future__ import annotations

import json
import multiprocessing as mp
import os
from dataclasses import asdict
from pathlib import Path
from typing import Any

import numpy as np

from navtrace.core.types import ComparisonResult, ReplayAvailability
from navtrace.incidents.store import MODEL_DIR, RECORDING_FILE, current_environment, evaluate_availability
from navtrace.replay.comparator import Comparison, Environment, compare

REPLAY_OUT = "replay_out.json"
REPLAY_ARRAYS = "replay_out.npz"
REPLAY_RESULT = "replay_result.json"


def _write(d: Path, obj: dict[str, Any]) -> None:
    tmp = d / (REPLAY_OUT + ".tmp")
    tmp.write_text(json.dumps(obj), encoding="utf-8")
    os.replace(tmp, d / REPLAY_OUT)


def replay_main(incident_dir: str, env_override: dict[str, str] | None = None) -> None:
    """Entry point of the replay process. Writes replay_out.json (and replay_out.npz when it ran)."""
    d = Path(incident_dir)
    env = dict(env_override) if env_override else current_environment()
    try:
        meta = json.loads((d / "incident.json").read_text(encoding="utf-8"))
        avail, reasons = evaluate_availability(meta, d)
        if avail is ReplayAvailability.UNAVAILABLE:
            _write(d, {"ran": False, "reason": "; ".join(reasons), "environment": env})
            return
        from navtrace.sim.session import MEASUREMENT_FIELDS, SimSession
        main_model = d / MODEL_DIR / meta["main_model_file"]
        try:
            sess = SimSession.open(main_model, meta["robot"], None)
        except Exception as exc:
            _write(d, {"ran": False, "reason": f"The stored model did not compile in this MuJoCo version: {exc}", "environment": env})
            return
        with np.load(d / RECORDING_FILE) as z:
            state, controls, recorded = z["checkpoint_state"], z["controls"], z["telemetry"]
        if sess.state_size() != state.size:
            _write(d, {"ran": False, "reason": f"State size differs: stored {state.size}, this model {sess.state_size()}.", "environment": env})
            return
        start, end = int(meta["start_checkpoint"]["step"]), int(meta["end_step"])
        wanted = {int(r[0]) for r in recorded}
        sess.set_state(state, start)
        rows: list[tuple[float, ...]] = []
        for k in range(start, end + 1):
            if k in wanted:
                rows.append(sess.measure(0.0))
            if k < end:
                sess.step(controls[k - start])
        np.savez_compressed(d / REPLAY_ARRAYS, rows=np.array(rows, dtype=float))
        _write(d, {"ran": True, "reason": "", "environment": env, "columns": list(MEASUREMENT_FIELDS)})
    except Exception as exc:  # readable result, never a stack trace first
        _write(d, {"ran": False, "reason": f"Replay could not run: {exc}", "environment": env})


def comparison_to_dict(c: Comparison) -> dict[str, Any]:
    out = asdict(c)
    out["result"] = c.result.value
    out["tolerances"] = dict(c.tolerances)
    return out


def run_replay(incident_dir: Path, *, timeout_s: float = 300.0, env_override: dict[str, str] | None = None) -> dict[str, Any]:
    """Start a fresh spawned process, wait for it, compare with the record and save replay_result.json."""
    for stale in (REPLAY_OUT, REPLAY_ARRAYS):
        (incident_dir / stale).unlink(missing_ok=True)
    ctx = mp.get_context("spawn")
    proc = ctx.Process(target=replay_main, args=(str(incident_dir), env_override), daemon=True)
    proc.start()
    proc.join(timeout_s)
    if proc.is_alive():
        proc.terminate()
        proc.join(5)
    out_file = incident_dir / REPLAY_OUT
    meta = json.loads((incident_dir / "incident.json").read_text(encoding="utf-8"))
    if not out_file.is_file():
        result = Comparison(ComparisonResult.REPLAY_UNAVAILABLE, f"The replay process ended without a result (exit code {proc.exitcode}).")
        env_now = None
    else:
        out = json.loads(out_file.read_text(encoding="utf-8"))
        env_now = out.get("environment")
        if not out.get("ran"):
            result = Comparison(ComparisonResult.REPLAY_UNAVAILABLE, out.get("reason", "Replay unavailable."))
        else:
            with np.load(incident_dir / RECORDING_FILE) as z:
                recorded = z["telemetry"]
            with np.load(incident_dir / REPLAY_ARRAYS) as z:
                replayed = z["rows"]
            result = compare(out["columns"], recorded, replayed, Environment(**meta["environment"]), Environment(**env_now))
    payload = comparison_to_dict(result)
    payload["replay_environment"] = env_now
    payload["recorded_environment"] = meta["environment"]
    payload["wording"] = "Tolerance-checked reproduction. Not bit-identical replay; no claim across other versions, CPUs or operating systems."
    (incident_dir / REPLAY_RESULT).write_text(json.dumps(payload, indent=2), encoding="utf-8")
    return payload
