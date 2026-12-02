"""Task 1.1: pinned version, environment and fixture checks."""
import sys
import tomllib
from pathlib import Path

import mujoco

ROOT = Path(__file__).resolve().parents[3]
FIXTURE = ROOT / "tests" / "fixtures" / "models" / "tiny_diffdrive.xml"


def _pinned() -> str:
    data = tomllib.loads((ROOT / "pyproject.toml").read_text())
    return data["tool"]["navtrace"]["pinned_mujoco_version"]


def test_installed_mujoco_matches_pin():
    assert _pinned() == "3.17.0"
    assert mujoco.__version__ == _pinned()


def test_interpreter_is_project_venv():
    assert Path(sys.prefix).resolve() == (ROOT / ".venv").resolve()


def test_lock_file_exists_and_pins_mujoco():
    lock = ROOT / "requirements-batch1a.lock.txt"
    assert lock.is_file()
    assert "mujoco==3.17.0" in lock.read_text().splitlines()


def test_fixture_compiles():
    model = mujoco.MjModel.from_xml_path(str(FIXTURE))
    assert model.nu == 2
    assert model.opt.timestep == 0.002
    assert model.opt.integrator == mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    names = {mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, i) for i in range(model.ngeom)}
    assert {"floor", "wall"} <= names
