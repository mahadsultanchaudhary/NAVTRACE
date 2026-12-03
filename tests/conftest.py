"""Shared fixtures for project, import-integration and API tests.

Everything is copied into tmp_path first. The data directory is always a folder under tmp_path;
no test uses the real data directory or touches user files.
"""
from __future__ import annotations

import hashlib
import shutil
from pathlib import Path

import pytest

from navtrace.projects.manager import ProjectManager
from navtrace.storage.paths import DataPaths

FIXTURE_MODELS = Path(__file__).resolve().parent / "fixtures" / "models"
GOOD_WHEELS = dict(left_joint="left_wheel_joint", right_joint="right_wheel_joint", wheel_radius_m=0.05,
                   wheel_separation_m=0.22, ctrl_min=-20.0, ctrl_max=20.0, base_body="base_link")


def tree_snapshot(root: Path) -> dict[str, tuple]:
    """Every file and folder below root: sha256, mode, mtime in ns (and the entry itself)."""
    out: dict[str, tuple] = {}
    for p in sorted([root, *root.rglob("*")]):
        st = p.lstat()
        digest = hashlib.sha256(p.read_bytes()).hexdigest() if p.is_file() and not p.is_symlink() else None
        out[str(p.relative_to(root)) or "."] = (digest, st.st_mode, st.st_mtime_ns)
    return out


@pytest.fixture()
def urdf_src(tmp_path: Path) -> Path:
    """User's URDF folder: robot.urdf and urdf_assets/. Placed away from the data directory."""
    d = tmp_path / "user_urdf"
    d.mkdir()
    shutil.copy(FIXTURE_MODELS / "tiny_diffdrive.urdf", d / "robot.urdf")
    shutil.copytree(FIXTURE_MODELS / "urdf_assets", d / "urdf_assets")
    return d


@pytest.fixture()
def mjcf_src(tmp_path: Path) -> Path:
    d = tmp_path / "user_mjcf"
    d.mkdir()
    shutil.copy(FIXTURE_MODELS / "tiny_diffdrive.xml", d / "robot.xml")
    return d


@pytest.fixture()
def data_paths(tmp_path: Path) -> DataPaths:
    return DataPaths(data_root=tmp_path / "navtrace_data", exports_dir=tmp_path / "exports")


@pytest.fixture()
def manager(data_paths: DataPaths) -> ProjectManager:
    return ProjectManager(data_paths)
