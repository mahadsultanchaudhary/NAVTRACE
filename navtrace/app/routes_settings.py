"""Read-only settings information route. Nothing here changes a setting."""
from __future__ import annotations

import platform
from collections.abc import Callable
from dataclasses import asdict

import mujoco
from fastapi import APIRouter
from fastapi.responses import JSONResponse

from navtrace.examples.registry import load_example_config
from navtrace.importer.limits import PENDING as LIMITS_PENDING, ImportLimits
from navtrace.replay.comparator import TOLERANCES
from navtrace.sim.protocol import QUEUE_BOUNDS
from navtrace.storage.paths import DataPaths

LICENSE_NAME = "Apache-2.0"
TRUST_WARNING = "Import models only from sources you trust. NAVTRACE performs basic validation only. Basic validation does not make hostile files safe."
PENDING_NOTICE = ("Import limits and queue bounds are configurable placeholder values and are still pending final approval. "
                  "Detector thresholds are placeholders too.")


def build_settings_router(get_paths: Callable[[], DataPaths], port: int, limits: ImportLimits) -> APIRouter:
    router = APIRouter(prefix="/api")

    @router.get("/settings-info")
    def settings_info() -> JSONResponse:
        paths = get_paths()
        cfg = load_example_config("incident")
        detector_a = dict(cfg.config["detector_profile"]["detector_a"]) if cfg.ok and cfg.config else {}
        return JSONResponse({
            "ok": True,
            "data_folder": str(paths.data_root), "exports_folder": str(paths.exports_dir), "port": port,
            "mujoco_version": mujoco.__version__, "os": f"{platform.system()} {platform.release()}", "cpu": platform.machine(),
            "replay_tolerances": dict(TOLERANCES),
            "detector_a": detector_a,
            "import_limits": asdict(limits),
            "queue_bounds": dict(QUEUE_BOUNDS),
            "pending_notice": PENDING_NOTICE if LIMITS_PENDING else "",
            "trust_warning": TRUST_WARNING,
            "license": LICENSE_NAME,
        })

    return router
