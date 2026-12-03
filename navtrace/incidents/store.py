"""Incident store: one folder per incident with incident.json, recording.npz and a copy of the model files.

JSON holds the description, NumPy arrays hold the numbers. Replay_Availability is evaluated from what is
actually on disk (model files and hashes, the replay start checkpoint, a gap-free control history), never
assumed. Nothing here executes any file.
"""
from __future__ import annotations

import json
import os
import platform
import shutil
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from navtrace.core.hashing import sha256_bytes
from navtrace.core.types import CaptureStatus, ReplayAvailability

INCIDENT_FORMAT_VERSION = 1
META_FILE = "incident.json"
RECORDING_FILE = "recording.npz"
MODEL_DIR = "model"


def current_environment() -> dict[str, str]:
    import mujoco
    return {"mujoco_version": mujoco.__version__, "os": f"{platform.system()} {platform.release()}",
            "cpu": platform.machine()}


def is_safe_model_name(name: object) -> bool:
    """A stored model file name is a relative path of plain parts: no absolute path, no '..', no empty part."""
    if not isinstance(name, str) or not name or name.startswith("/") or "\\" in name or "\x00" in name:
        return False
    return all(part not in ("", ".", "..") for part in name.split("/"))


def is_incident_id(text: object) -> bool:
    return isinstance(text, str) and 1 <= len(text) <= 64 and all(c.isalnum() or c in "-_" for c in text)


def evaluate_availability(meta: dict[str, Any], directory: Path) -> tuple[ReplayAvailability, list[str]]:
    """Return (availability, reasons it is unavailable). Checks files, hashes, checkpoint and control gaps."""
    reasons: list[str] = []
    mdir = directory / MODEL_DIR
    for name, expected in meta.get("model_files", {}).items():
        f = mdir / name
        if not is_safe_model_name(name):
            reasons.append(f"Model file name '{name}' is not a plain relative path.")
        elif not f.is_file() or f.is_symlink():
            reasons.append(f"Model file '{name}' is missing.")
        elif sha256_bytes(f.read_bytes()) != expected:
            reasons.append(f"Model file '{name}' does not match its stored hash.")
    if not meta.get("model_files"):
        reasons.append("No model files are stored.")
    elif meta.get("main_model_file") not in meta["model_files"]:
        reasons.append("The main model file is not among the stored model files.")
    rec = directory / RECORDING_FILE
    if not rec.is_file():
        reasons.append("The recording file is missing.")
    else:
        try:
            with np.load(rec) as z:
                start, end = int(meta["start_checkpoint"]["step"]), int(meta["end_step"])
                if "checkpoint_state" not in z or z["checkpoint_state"].size == 0:
                    reasons.append("The replay start checkpoint is missing.")
                if int(z["controls"].shape[0]) != end - start:
                    reasons.append(f"The control history has a gap or is incomplete ({int(z['controls'].shape[0])} rows, {end - start} needed).")
        except Exception as exc:  # unreadable archive
            reasons.append(f"The recording could not be read ({exc}).")
    if meta.get("control_gaps"):
        reasons.append("A gap was recorded in the control history inside the retained window.")
    return (ReplayAvailability.UNAVAILABLE if reasons else ReplayAvailability.AVAILABLE), reasons


@dataclass(frozen=True)
class IncidentSummary:
    incident_id: str
    title: str
    created: str
    severity: str
    capture_status: str
    replay_availability: str
    trigger_time_s: float
    example_id: str = ""


def write_incident(root: Path, incident_id: str, meta: dict[str, Any], arrays: dict[str, np.ndarray],
                   model_sources: dict[str, Path]) -> Path:
    """Write a new incident folder. Raises FileExistsError if the id is taken. Files are copied as data only."""
    d = root / incident_id
    d.mkdir(parents=True, exist_ok=False)
    try:
        (d / MODEL_DIR).mkdir()
        hashes: dict[str, str] = {}
        for name, src in model_sources.items():
            if not is_safe_model_name(name):
                raise ValueError(f"Model file name '{name}' is not a plain relative path.")
            data = src.read_bytes()
            target = d / MODEL_DIR / name
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(data)
            hashes[name] = sha256_bytes(data)
        meta = dict(meta, model_files=hashes, format_version=INCIDENT_FORMAT_VERSION, incident_id=incident_id)
        np.savez_compressed(d / RECORDING_FILE, **arrays)
        avail, reasons = evaluate_availability(meta, d)
        meta["replay_availability"] = avail.value
        meta["replay_unavailable_reasons"] = reasons
        tmp = d / (META_FILE + ".tmp")
        tmp.write_text(json.dumps(meta, indent=2, sort_keys=True), encoding="utf-8")
        os.replace(tmp, d / META_FILE)
    except Exception:
        shutil.rmtree(d, ignore_errors=True)
        raise
    return d


def read_incident(root: Path, incident_id: str) -> dict[str, Any] | None:
    if not is_incident_id(incident_id):
        return None
    f = root / incident_id / META_FILE
    try:
        return json.loads(f.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def list_incidents(root: Path) -> list[IncidentSummary]:
    out: list[IncidentSummary] = []
    if not root.is_dir():
        return out
    for d in sorted(root.iterdir(), reverse=True):
        meta = read_incident(root, d.name) if d.is_dir() else None
        if not meta:
            continue
        trig = (meta.get("triggers") or [{}])[0]
        out.append(IncidentSummary(d.name, meta.get("title", d.name), meta.get("created", ""), trig.get("severity", ""),
                                   meta.get("capture_status", ""), meta.get("replay_availability", ""),
                                   float(trig.get("sim_time", 0.0)), str(meta.get("example_id", ""))))
    return out


def load_recording(root: Path, incident_id: str) -> dict[str, np.ndarray] | None:
    f = root / incident_id / RECORDING_FILE
    try:
        with np.load(f) as z:
            return {k: z[k] for k in z.files}
    except (OSError, ValueError):
        return None


__all__ = ["CaptureStatus", "IncidentSummary", "current_environment", "evaluate_availability", "is_incident_id", "is_safe_model_name",
           "list_incidents", "load_recording", "read_incident", "write_incident"]
