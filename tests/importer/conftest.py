"""Shared fixtures for importer tests. Everything is copied into tmp_path first."""
from __future__ import annotations

import shutil
from pathlib import Path

import pytest

FIXTURES = Path(__file__).resolve().parents[1] / "fixtures" / "models"
URDF = FIXTURES / "tiny_diffdrive.urdf"
MJCF = FIXTURES / "tiny_diffdrive.xml"
ASSETS = FIXTURES / "urdf_assets"


@pytest.fixture()
def urdf_proj(tmp_path: Path) -> Path:
    """A writable copy of the URDF fixture project: robot.urdf and urdf_assets/."""
    d = tmp_path / "urdf_proj"
    d.mkdir()
    shutil.copy(URDF, d / "robot.urdf")
    shutil.copytree(ASSETS, d / "urdf_assets")
    return d


@pytest.fixture()
def mjcf_proj(tmp_path: Path) -> Path:
    """A writable copy of the MJCF fixture project: robot.xml."""
    d = tmp_path / "mjcf_proj"
    d.mkdir()
    shutil.copy(MJCF, d / "robot.xml")
    return d
