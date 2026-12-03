"""Run, incident and replay routes for the vertical slice.

The browser sends only an example id, a speed number, a command word and incident ids issued by the server.
No route takes a path. All state-changing requests pass the Host/Origin guard added in `create_app`.
"""
from __future__ import annotations

import json
from collections.abc import Callable
from pathlib import Path
from typing import Any

from fastapi import APIRouter
from fastapi.responses import JSONResponse

from navtrace.examples.registry import get_example, list_examples
from navtrace.incidents.store import is_incident_id, list_incidents, load_recording, read_incident
from navtrace.replay.engine import REPLAY_RESULT, run_replay
from navtrace.sim import protocol as P
from navtrace.sim.run_manager import RunManager

SPEEDS = {"real-time": 1.0, "5x": 5.0, "as fast as possible": 0.0}


def _err(status: int, text: str) -> JSONResponse:
    return JSONResponse({"ok": False, "issues": [{"reason": text}]}, status_code=status)


def build_runs_router(get_runs: Callable[[], RunManager], get_incidents_dir: Callable[[], Path]) -> APIRouter:
    router = APIRouter(prefix="/api")

    @router.get("/runs/options")
    def run_options() -> JSONResponse:
        return JSONResponse({"ok": True, "speeds": list(SPEEDS), "examples": [{"example_id": e.example_id, "title": e.title} for e in list_examples()]})

    @router.post("/runs")
    def start_run(body: dict[str, Any]) -> JSONResponse:
        example_id = body.get("example_id")
        speed_name = body.get("speed", "real-time")
        if not isinstance(example_id, str) or get_example(example_id) is None:
            return _err(400, "Choose one of the built-in examples.")
        if speed_name not in SPEEDS:
            return _err(400, "Choose a speed from the list.")
        ok, why = get_runs().start(example_id, SPEEDS[speed_name])
        if not ok:
            return _err(409, why)
        return JSONResponse({"ok": True, "run": get_runs().snapshot()}, status_code=201)

    @router.get("/runs/current")
    def current() -> JSONResponse:
        return JSONResponse({"ok": True, "run": get_runs().snapshot()})

    @router.post("/runs/current/command")
    def command(body: dict[str, Any]) -> JSONResponse:
        word = body.get("command")
        mapping = {"stop": P.CMD_STOP, "pause": P.CMD_PAUSE, "resume": P.CMD_RESUME}
        if word not in mapping:
            return _err(400, "Command must be stop, pause or resume.")
        if not get_runs().command(mapping[word]):
            return _err(409, "No run is active.")
        return JSONResponse({"ok": True, "run": get_runs().snapshot()})

    @router.get("/incidents")
    def incidents() -> JSONResponse:
        items = [i.__dict__ for i in list_incidents(get_incidents_dir())]
        return JSONResponse({"ok": True, "incidents": items})

    @router.get("/incidents/{incident_id}")
    def incident_detail(incident_id: str) -> JSONResponse:
        if not is_incident_id(incident_id):
            return _err(400, "That is not a valid incident id.")
        root = get_incidents_dir()
        meta = read_incident(root, incident_id)
        if meta is None:
            return _err(404, "That incident was not found.")
        rec = load_recording(root, incident_id)
        series: dict[str, list[float]] = {}
        if rec is not None and rec["telemetry"].size:
            cols = meta["telemetry_columns"]
            t = rec["telemetry"]
            ci = {c: i for i, c in enumerate(cols)}
            series = {"time": t[:, ci["sim_time"]].tolist(), "x": t[:, ci["x"]].tolist(), "y": t[:, ci["y"]].tolist(), "yaw": t[:, ci["yaw"]].tolist(),
                      "cmd_speed": t[:, ci["cmd_speed"]].tolist(),
                      "speed": ((t[:, ci["vx"]] ** 2 + t[:, ci["vy"]] ** 2) ** 0.5).tolist()}
        result_file = root / incident_id / REPLAY_RESULT
        replay = json.loads(result_file.read_text(encoding="utf-8")) if result_file.is_file() else None
        return JSONResponse({"ok": True, "incident": meta, "series": series, "replay": replay})

    @router.post("/incidents/{incident_id}/replay")
    def replay(incident_id: str) -> JSONResponse:
        if not is_incident_id(incident_id):
            return _err(400, "That is not a valid incident id.")
        root = get_incidents_dir()
        if read_incident(root, incident_id) is None:
            return _err(404, "That incident was not found.")
        return JSONResponse({"ok": True, "replay": run_replay(root / incident_id)})

    return router
