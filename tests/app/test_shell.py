"""App shell tests: host binding, static UI, test-run hygiene, dependency list."""

from __future__ import annotations

import re
import tomllib
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from navtrace.app import server
from navtrace.app.server import DEFAULT_PORT, HOST, STATIC_DIR, create_app, run

ROOT = Path(__file__).resolve().parents[2]
AREAS = ["Projects", "Simulation Lab", "Live Monitor", "Incidents", "System Info"]
APPROVED = {"mujoco", "numpy", "fastapi", "uvicorn", "defusedxml", "pytest", "httpx"}
EXCLUDED_DIRS = {".venv", ".git", ".tmp", ".kiro", ".agents", "spikes", "tests", "__pycache__", ".pytest_cache"}


def _pyproject() -> dict:
    return tomllib.loads((ROOT / "pyproject.toml").read_text(encoding="utf-8"))


def _names(requirements: list[str]) -> set[str]:
    return {re.split(r"[<>=!~\[; ]", r, maxsplit=1)[0].lower() for r in requirements}


def test_pytest_basetemp_is_project_tmp(tmp_path: Path) -> None:
    addopts = _pyproject()["tool"]["pytest"]["ini_options"]["addopts"]
    assert "--basetemp=.tmp/pytest" in addopts
    assert (ROOT / ".tmp" / "pytest").resolve() in tmp_path.resolve().parents


def test_tmp_gitkeep_and_gitignore() -> None:
    assert (ROOT / ".tmp" / ".gitkeep").is_file()
    lines = (ROOT / ".gitignore").read_text(encoding="utf-8").splitlines()
    assert ".tmp/*" in lines
    assert "!.tmp/.gitkeep" in lines


def test_host_constant_is_loopback() -> None:
    assert HOST == "127.0.0.1"


@pytest.mark.parametrize("host", ["0.0.0.0", "::", "localhost", "192.168.1.5", ""])
def test_run_refuses_other_hosts(host: str, monkeypatch: pytest.MonkeyPatch) -> None:
    # If the guard were removed, uvicorn must not actually start.
    import uvicorn

    monkeypatch.setattr(uvicorn, "run", lambda *a, **k: pytest.fail("uvicorn started"))
    with pytest.raises(ValueError):
        run(host, 1)


def test_run_binds_loopback_only(monkeypatch: pytest.MonkeyPatch) -> None:
    import uvicorn

    calls: list[dict] = []
    monkeypatch.setattr(uvicorn, "run", lambda app, **kw: calls.append(kw))
    run(HOST, 1234)
    assert calls == [{"host": "127.0.0.1", "port": 1234}]


def test_index_lists_five_areas() -> None:
    response = TestClient(create_app(), base_url=f"http://127.0.0.1:{DEFAULT_PORT}").get("/")
    assert response.status_code == 200
    for name in AREAS:
        assert name in response.text


def test_static_files_served() -> None:
    client = TestClient(create_app(), base_url=f"http://127.0.0.1:{DEFAULT_PORT}")
    for name in ["app.css", "app.js"]:
        assert client.get(f"/static/{name}").status_code == 200


def test_static_files_have_no_external_urls() -> None:
    files = [p for p in STATIC_DIR.rglob("*") if p.suffix in {".html", ".css", ".js"}]
    assert {p.suffix for p in files} == {".html", ".css", ".js"}
    for path in files:
        text = path.read_text(encoding="utf-8")
        for url in re.findall(r"https?://[^\s\"'()<>]+", text):
            # Only XML namespace URLs are allowed.
            assert url.startswith("http://www.w3.org/"), f"{path.name}: {url}"
        assert "//cdn" not in text


def test_server_module_is_loopback_only_by_default() -> None:
    assert server.HOST == "127.0.0.1"


def _project_files() -> list[Path]:
    found = []
    for path in ROOT.rglob("*"):
        rel = path.relative_to(ROOT)
        if rel.parts[0] in EXCLUDED_DIRS or not path.is_file():
            continue
        found.append(rel)
    return found


def test_no_forbidden_tooling_files() -> None:
    forbidden = re.compile(r"podman|containerfile|dockerfile|pip-audit|trivy|\.github", re.I)
    for rel in _project_files():
        assert not forbidden.search(str(rel)), f"forbidden file: {rel}"
    assert not (ROOT / ".github" / "workflows").exists()


def test_dependencies_within_approved_list() -> None:
    project = _pyproject()["project"]
    runtime = _names(project["dependencies"])
    test_extra = _names(project["optional-dependencies"]["test"])
    assert runtime <= APPROVED
    assert test_extra <= APPROVED
    assert "httpx" not in runtime
    assert "httpx" in test_extra
    assert set(project["optional-dependencies"]) == {"test"}


def test_index_and_static_files_are_sent_with_no_cache(tmp_path: Path) -> None:
    client = TestClient(create_app(port=DEFAULT_PORT, data_root=tmp_path), base_url=f"http://127.0.0.1:{DEFAULT_PORT}")
    for url in ("/", "/static/projects.js", "/static/runs.js", "/static/app.css"):
        response = client.get(url)
        assert response.status_code == 200, url
        assert response.headers["cache-control"] == "no-cache", url


def test_no_stale_placeholder_text_in_static_files() -> None:
    text = "".join(p.read_text(encoding="utf-8") for p in STATIC_DIR.iterdir() if p.suffix in {".js", ".html"})
    assert "arrives in a later batch" not in text
    assert "Open in Simulation Lab" in (STATIC_DIR / "projects.js").read_text(encoding="utf-8")


def test_settings_info_route_lists_read_only_facts(tmp_path: Path) -> None:
    client = TestClient(create_app(port=DEFAULT_PORT, data_root=tmp_path), base_url=f"http://127.0.0.1:{DEFAULT_PORT}")
    body = client.get("/api/settings-info").json()
    assert body["ok"] is True
    assert body["data_folder"] == str(tmp_path)
    assert body["exports_folder"] and body["port"] == DEFAULT_PORT
    assert body["mujoco_version"] and body["os"] and body["cpu"]
    assert body["replay_tolerances"]["position_m"] == 1e-6
    assert body["detector_a"]["movement_threshold_m_s"] == 0.02
    assert body["import_limits"]["max_files"] == 500
    assert body["queue_bounds"]["TELEMETRY"] == 500
    assert "pending" in body["pending_notice"]
    assert "basic validation does not make hostile files safe" in body["trust_warning"].lower()
    assert body["license"] == "Apache-2.0"
    assert client.post("/api/settings-info").status_code in (404, 405)


def test_settings_page_uses_text_content_only() -> None:
    html = (STATIC_DIR / "index.html").read_text(encoding="utf-8")
    assert "Placeholder." not in html
    for ident in ("set-env", "set-tol", "set-det", "set-limits", "set-queues", "set-trust", "set-pending", "set-license"):
        assert f'id="{ident}"' in html
    js = (STATIC_DIR / "runs.js").read_text(encoding="utf-8")
    assert "innerHTML" not in js and "insertAdjacentHTML" not in js
