"""Data path resolution. Pure functions: no environment reads, no directory creation.

Default locations are pending user approval (OQ-11 residual).
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path

APP_DIR_NAME = "navtrace"
EXPORTS_DIR_NAME = "navtrace-exports"
SETTINGS_FILE_NAME = "settings.json"


@dataclass(frozen=True)
class DataPaths:
    data_root: Path
    exports_dir: Path

    @property
    def settings_file(self) -> Path:
        return self.data_root / SETTINGS_FILE_NAME

    @property
    def projects_dir(self) -> Path:
        return self.data_root / "projects"

    @property
    def incidents_dir(self) -> Path:
        return self.data_root / "incidents"


def default_data_root(env: Mapping[str, str], home: Path) -> Path:
    """$XDG_DATA_HOME/navtrace if set to an absolute path, else <home>/.local/share/navtrace."""
    xdg = env.get("XDG_DATA_HOME", "")
    if xdg and Path(xdg).is_absolute():
        return Path(xdg) / APP_DIR_NAME
    return home / ".local" / "share" / APP_DIR_NAME


def default_exports_dir(home: Path) -> Path:
    return home / EXPORTS_DIR_NAME


def resolve_paths(
    env: Mapping[str, str],
    home: Path,
    data_root: Path | None = None,
    exports_dir: Path | None = None,
) -> DataPaths:
    """Resolve paths. Explicit overrides win over the defaults. Creates nothing."""
    return DataPaths(
        data_root=data_root if data_root is not None else default_data_root(env, home),
        exports_dir=exports_dir if exports_dir is not None else default_exports_dir(home),
    )
