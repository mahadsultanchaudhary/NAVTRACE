"""FastAPI app. Serves the static UI and the project routes on 127.0.0.1 only, no auth.

Every request passes the Host/Origin guard (`guard.py`) before any route runs: the Host must be
127.0.0.1 or localhost with this server's port, and a state-changing request must not carry a
foreign Origin. `create_app` takes the port the server listens on and the data directory; tests
pass a temporary directory. The default data directory is used only when none is given, and
nothing is created in it until a route needs it.
"""

from __future__ import annotations

import os
from collections.abc import Callable
from pathlib import Path

from fastapi import FastAPI
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

from navtrace.app.guard import HostOriginGuard
from navtrace.app.routes_projects import build_router
from navtrace.app.routes_runs import build_runs_router
from navtrace.app.routes_settings import build_settings_router
from navtrace.sim.run_manager import RunManager
from navtrace.importer.limits import DEFAULT_LIMITS, ImportLimits
from navtrace.importer.uploads import UPLOAD_TTL_S
from navtrace.projects.manager import ProjectManager
from navtrace.storage.paths import DataPaths, default_data_root, resolve_paths
from navtrace.storage.settings import DEFAULT_PORT, HOST, load_settings

__all__ = ["DEFAULT_PORT", "HOST", "STATIC_DIR", "create_app", "run"]

STATIC_DIR = Path(__file__).parent / "static"
NO_CACHE = {"Cache-Control": "no-cache"}


class NoCacheStaticFiles(StaticFiles):
    """StaticFiles that makes the browser revalidate every time, so edited scripts are never stale."""

    async def get_response(self, path, scope):  # type: ignore[no-untyped-def]
        response = await super().get_response(path, scope)
        response.headers["Cache-Control"] = "no-cache"
        return response


def _resolve_data_paths(data_root: Path | None) -> DataPaths:
    env, home = os.environ, Path.home()
    if data_root is not None:
        return resolve_paths(env, home, data_root=data_root)
    loaded = load_settings(default_data_root(env, home))
    if loaded.ok:
        return resolve_paths(env, home, data_root=loaded.settings.data_root, exports_dir=loaded.settings.exports_dir)
    return resolve_paths(env, home)


def create_app(port: int = DEFAULT_PORT, data_root: Path | None = None, limits: ImportLimits = DEFAULT_LIMITS,
               upload_ttl_s: float = UPLOAD_TTL_S, upload_clock: Callable[[], float] | None = None) -> FastAPI:
    app = FastAPI(title="NAVTRACE")
    holder: dict[str, ProjectManager] = {}

    def get_manager() -> ProjectManager:
        if "m" not in holder:  # built on first use, so creating the app touches no folder
            holder["m"] = ProjectManager(_resolve_data_paths(data_root), limits, upload_ttl_s=upload_ttl_s, upload_clock=upload_clock)
        return holder["m"]

    app.include_router(build_router(get_manager))
    runs: dict[str, RunManager] = {}
    def get_runs() -> RunManager:
        if "r" not in runs:
            runs["r"] = RunManager(get_manager().paths.incidents_dir)
        return runs["r"]
    def incidents_dir() -> Path:
        return get_manager().paths.incidents_dir
    app.include_router(build_runs_router(get_runs, incidents_dir, get_manager))
    app.include_router(build_settings_router(lambda: get_manager().paths, port, limits))

    @app.get("/", include_in_schema=False)
    def index() -> FileResponse:
        return FileResponse(STATIC_DIR / "index.html", headers=NO_CACHE)

    app.mount("/static", NoCacheStaticFiles(directory=STATIC_DIR), name="static")
    app.add_middleware(HostOriginGuard, port=port)
    return app


def run(host: str = HOST, port: int = DEFAULT_PORT) -> None:
    """Start uvicorn. Any host other than 127.0.0.1 is refused."""
    if host != HOST:
        raise ValueError(f"NAVTRACE only binds to {HOST}; refused host {host!r}")
    import uvicorn

    uvicorn.run(create_app(port=port), host=HOST, port=port)
