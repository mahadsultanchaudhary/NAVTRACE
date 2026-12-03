from pathlib import Path

import mujoco

from navtrace.examples.registry import EXAMPLES_DIR
from navtrace.sim.obstacles import obstacle_outlines


def _outlines(name: str) -> list:
    return obstacle_outlines(mujoco.MjModel.from_xml_path(str(EXAMPLES_DIR / name)))


def test_incident_example_has_two_walls_and_a_barrier() -> None:
    polys = _outlines("incident.xml")
    assert len(polys) == 3
    xs = [p[0] for poly in polys for p in poly]
    assert min(xs) < 3.0 < max(xs)          # barrier at x = 3.0 lies inside the outlines' range


def test_box_outline_matches_geometry() -> None:
    poly = next(p for p in _outlines("incident.xml") if abs(sum(q[0] for q in p) / 4 - 3.0) < 1e-6)
    ys = sorted(q[1] for q in poly)
    assert abs(ys[0] + 0.45) < 1e-6 and abs(ys[-1] - 0.45) < 1e-6   # barrier spans y = -0.45 .. 0.45


def test_cylinder_becomes_a_polygon() -> None:
    assert any(len(p) == 16 for p in _outlines("nominal.xml"))


def test_model_without_obstacles_gives_empty_list(tmp_path: Path) -> None:
    f = tmp_path / "m.xml"
    f.write_text('<mujoco><worldbody><geom name="floor" type="plane" size="1 1 0.1"/></worldbody></mujoco>')
    assert obstacle_outlines(mujoco.MjModel.from_xml_path(str(f))) == []
