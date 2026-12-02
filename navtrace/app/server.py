"""FastAPI app shell. Serves the static UI on 127.0.0.1 only, no auth."""

from __future__ import annotations

from pathlib import Path

from fastapi import FastAPI
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

HOST = "127.0.0.1"
DEFAULT_PORT = 8000
STATIC_DIR = Path(__file__).parent / "static"


def create_app() -> FastAPI:
    app = FastAPI(title="NAVTRACE")

    @app.get("/", include_in_schema=False)
    def index() -> FileResponse:
        return FileResponse(STATIC_DIR / "index.html")

    app.mount("/static", StaticFiles(directory=STATIC_DIR), name="static")
    return app


def run(host: str = HOST, port: int = DEFAULT_PORT) -> None:
    """Start uvicorn. Any host other than 127.0.0.1 is refused."""
    if host != HOST:
        raise ValueError(f"NAVTRACE only binds to {HOST}; refused host {host!r}")
    import uvicorn

    uvicorn.run(create_app(), host=HOST, port=port)
