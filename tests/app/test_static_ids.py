"""Every element the scripts look up by id must exist in index.html or be created by the script itself."""
import re
from pathlib import Path

STATIC = Path(__file__).resolve().parents[2] / "navtrace" / "app" / "static"


def test_every_looked_up_id_exists() -> None:
    html = (STATIC / "index.html").read_text(encoding="utf-8")
    ids = set(re.findall(r'id="([^"]+)"', html))
    for js_file in sorted(STATIC.glob("*.js")):
        js = js_file.read_text(encoding="utf-8")
        created = set(re.findall(r'\bid:\s*"([^"]+)"', js))
        used = set(re.findall(r'\$\("([^"]+)"\)', js))
        missing = sorted(u for u in used if u not in ids and u not in created)
        assert not missing, f"{js_file.name} looks up ids that do not exist: {missing}"


def test_runs_js_draws_a_to_scale_robot_in_both_maps() -> None:
    js = (STATIC / "runs.js").read_text(encoding="utf-8")
    assert "function drawRobot" in js
    for token in ("0.30", "0.20", "0.12", "ROBOT_MIN_PX = 14", "rotate(-pose[2])"):
        assert token in js
    assert 'drawMap($("mon-map")' in js and "run.yaw" in js
    assert 'drawMap($("inc-map")' in js and "trigPose" in js
    assert "innerHTML" not in js
