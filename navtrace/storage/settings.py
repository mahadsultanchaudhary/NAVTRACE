"""Settings stored as settings.json. Validation outcomes are data, not exceptions.

Default paths are pending user approval (OQ-11 residual).
"""

from __future__ import annotations

import json
import os
from dataclasses import dataclass
from pathlib import Path

from navtrace.storage.paths import SETTINGS_FILE_NAME

HOST = "127.0.0.1"  # fixed, not configurable
DEFAULT_PORT = 8765


@dataclass(frozen=True)
class Settings:
    data_root: Path | None = None  # None means use the default
    exports_dir: Path | None = None
    port: int = DEFAULT_PORT

    @property
    def host(self) -> str:
        return HOST


@dataclass(frozen=True)
class SettingsLoadResult:
    settings: Settings
    ok: bool
    reason: str | None = None
    field: str | None = None


def _bad(reason: str, field: str | None = None) -> SettingsLoadResult:
    return SettingsLoadResult(settings=Settings(), ok=False, reason=reason, field=field)


def load_settings(root: Path) -> SettingsLoadResult:
    """Load root/settings.json. A missing file gives defaults with ok=True.

    On failure the result holds default settings with ok=False. Callers must
    check ok and must not save those defaults over the user's file.
    """
    path = Path(root) / SETTINGS_FILE_NAME
    if not path.exists():
        return SettingsLoadResult(settings=Settings(), ok=True)
    try:
        raw = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeDecodeError, json.JSONDecodeError) as exc:
        return _bad(f"settings file could not be read as JSON: {exc}")
    if not isinstance(raw, dict):
        return _bad("settings file must contain a JSON object")
    values: dict[str, object] = {}
    for key in ("data_root", "exports_dir"):
        value = raw.get(key)
        if value is None:
            continue
        if not isinstance(value, str) or not value:
            return _bad(f"{key} must be a non-empty string path", key)
        if not Path(value).is_absolute():
            return _bad(f"{key} must be an absolute path", key)
        values[key] = Path(value)
    port = raw.get("port", DEFAULT_PORT)
    if isinstance(port, bool) or not isinstance(port, int) or not 1 <= port <= 65535:
        return _bad("port must be an integer from 1 to 65535", "port")
    return SettingsLoadResult(
        settings=Settings(
            data_root=values.get("data_root"),  # type: ignore[arg-type]
            exports_dir=values.get("exports_dir"),  # type: ignore[arg-type]
            port=port,
        ),
        ok=True,
    )


def save_settings(root: Path, settings: Settings) -> Path:
    """Write root/settings.json (creating root if needed) and return its path."""
    root = Path(root)
    root.mkdir(parents=True, exist_ok=True)
    path = root / SETTINGS_FILE_NAME
    payload = {
        "data_root": str(settings.data_root) if settings.data_root else None,
        "exports_dir": str(settings.exports_dir) if settings.exports_dir else None,
        "port": settings.port,
    }
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    os.replace(tmp, path)
    return path
