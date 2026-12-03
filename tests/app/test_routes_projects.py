"""Task 9.14 / 9.16: Host/Origin guard, project and import routes, static UI, API smoke tests.

The data directory is always a folder under tmp_path. Requests use httpx's TestClient with the
base URL http://127.0.0.1:<port>, so the Host header is valid unless a test changes it.
"""
from __future__ import annotations

import json
import re
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from navtrace.app import server
from navtrace.app.guard import check_request, host_ok, origin_ok
from navtrace.app.server import STATIC_DIR, create_app
from tests.conftest import GOOD_WHEELS, tree_snapshot

PORT = 8765
BASE = f"http://127.0.0.1:{PORT}"
BANNED = ("sandboxed", "isolated", "secure")


@pytest.fixture()
def data_root(tmp_path: Path) -> Path:
    return tmp_path / "navtrace_data"


@pytest.fixture()
def client(data_root: Path) -> TestClient:
    return TestClient(create_app(port=PORT, data_root=data_root), base_url=BASE)


def preflight(client: TestClient, main: Path, source_dir: Path | None = None) -> dict:
    body: dict = {"main_file": str(main)}
    if source_dir is not None:
        body["source_dir"] = str(source_dir)
    r = client.post("/api/imports/preflight", json=body)
    assert r.status_code == 200, r.text
    return r.json()


def import_project(client: TestClient, main: Path) -> dict:
    pf = preflight(client, main)
    assert pf["ready_to_simulate"], pf["report"]["issues"]
    r = client.post(f"/api/imports/{pf['import_id']}/create", json={})
    assert r.status_code == 201, r.text
    return r.json()["project"]


# ------------------------------------------------------------------ guard: pure functions
@pytest.mark.parametrize("host", ["127.0.0.1:8765", "localhost:8765", "LOCALHOST:8765", " 127.0.0.1:8765 "])
def test_host_accepted(host: str) -> None:
    assert host_ok(host, PORT)


@pytest.mark.parametrize("host", [None, "", "127.0.0.1", "localhost", "127.0.0.1:9999", "evil.com:8765", "127.0.0.1.evil.com:8765",
                                  "0.0.0.0:8765", "[::1]:8765", "localhost:8765.evil.com", "evil.com", "127.0.0.1:8765@evil.com"])
def test_host_rejected(host: str | None) -> None:
    assert not host_ok(host, PORT)


def test_origin_rules() -> None:
    assert origin_ok(None, PORT) and origin_ok(BASE, PORT) and origin_ok(f"http://localhost:{PORT}", PORT)
    for bad in ("null", "http://evil.com", "https://127.0.0.1:8765", "http://127.0.0.1:9999", "http://localhost.evil.com:8765", ""):
        assert not origin_ok(bad, PORT), bad


def test_check_request_covers_every_state_changing_method() -> None:
    for method in ("POST", "PUT", "DELETE", "PATCH", "post"):
        assert check_request(method, f"127.0.0.1:{PORT}", "http://evil.com", None, PORT)
        assert check_request(method, f"127.0.0.1:{PORT}", None, "cross-site", PORT)
        assert check_request(method, f"127.0.0.1:{PORT}", BASE, "same-origin", PORT) is None
    assert check_request("GET", f"127.0.0.1:{PORT}", "http://evil.com", "cross-site", PORT) is None
    assert check_request("GET", "evil.com", None, None, PORT)


# ------------------------------------------------------------------ guard: through the app
@pytest.mark.parametrize("host", ["evil.com", "127.0.0.1", "127.0.0.1:9999", "localhost", "evil.com:8765", "0.0.0.0:8765"])
@pytest.mark.parametrize("path", ["/", "/static/app.js", "/api/projects", "/api/supported"])
def test_foreign_host_is_rejected_for_every_request(client: TestClient, data_root: Path, host: str, path: str) -> None:
    r = client.get(path, headers={"Host": host})
    assert r.status_code == 403
    assert r.json()["issues"][0]["code"] == "request_refused"
    assert not data_root.exists()


@pytest.mark.parametrize("host", ["127.0.0.1:8765", "localhost:8765"])
def test_local_hosts_are_served(client: TestClient, host: str) -> None:
    assert client.get("/api/projects", headers={"Host": host}).status_code == 200


@pytest.mark.parametrize("origin", ["http://evil.com", "null", "http://127.0.0.1:9999", "https://127.0.0.1:8765",
                                    "http://localhost.evil.com:8765", "http://evil.com:8765"])
def test_foreign_origin_is_rejected_on_state_changing_routes(client: TestClient, data_root: Path, origin: str, mjcf_src: Path) -> None:
    h = {"Origin": origin}
    before = tree_snapshot(mjcf_src)
    calls = [
        client.post("/api/projects/from-example", json={"example_id": "nominal"}, headers=h),
        client.post("/api/imports/preflight", json={"main_file": str(mjcf_src / "robot.xml")}, headers=h),
        client.post(f"/api/imports/{'0' * 32}/create", json={}, headers=h),
        client.delete(f"/api/projects/{'0' * 32}", headers=h),
        client.delete(f"/api/imports/{'0' * 32}", headers=h),
        client.post(f"/api/projects/{'0' * 32}/wheels/apply", json={"confirmed": True}, headers=h),
        client.put("/api/projects/from-example", json={}, headers=h),
        client.patch("/api/projects/from-example", json={}, headers=h),
    ]
    assert [c.status_code for c in calls] == [403] * len(calls)
    assert not data_root.exists(), "a refused request created nothing"
    assert tree_snapshot(mjcf_src) == before


def test_cross_site_fetch_metadata_is_rejected(client: TestClient, data_root: Path) -> None:
    r = client.post("/api/projects/from-example", json={"example_id": "nominal"}, headers={"Sec-Fetch-Site": "cross-site"})
    assert r.status_code == 403 and not data_root.exists()


@pytest.mark.parametrize("origin", [BASE, f"http://localhost:{PORT}"])
def test_own_origin_is_accepted(client: TestClient, origin: str) -> None:
    r = client.post("/api/projects/from-example", json={"example_id": "nominal"}, headers={"Origin": origin, "Host": origin[7:]})
    assert r.status_code == 201


def test_foreign_origin_on_read_only_route_is_served(client: TestClient) -> None:
    # Reading is not blocked by Origin; a foreign page still cannot read the answer (no CORS headers).
    r = client.get("/api/projects", headers={"Origin": "http://evil.com"})
    assert r.status_code == 200 and "access-control-allow-origin" not in r.headers


def test_state_changing_body_must_be_json(client: TestClient, data_root: Path) -> None:
    r = client.post("/api/projects/from-example", content='{"example_id": "nominal"}', headers={"Content-Type": "text/plain"})
    assert r.status_code == 422 and not data_root.exists()


def test_run_gives_the_guard_the_listening_port(monkeypatch: pytest.MonkeyPatch) -> None:
    import uvicorn

    seen: list = []
    monkeypatch.setattr(uvicorn, "run", lambda app, **kw: seen.append(app))
    server.run("127.0.0.1", 4321)
    c = TestClient(seen[0], base_url="http://127.0.0.1:4321")
    assert c.get("/").status_code == 200
    assert c.get("/", headers={"Host": "127.0.0.1:8765"}).status_code == 403


def test_creating_the_app_creates_no_folder(data_root: Path) -> None:
    create_app(port=PORT, data_root=data_root)
    assert not data_root.exists()


# ------------------------------------------------------------------ static UI
def test_welcome_ui_shows_required_actions_and_supported_text(client: TestClient) -> None:
    html = client.get("/").text
    for phrase in ("Import your simulation", "Explore built-in examples", "Recent projects", "two driven wheels about the base y axis",
                   "Textures", "not supported in this version", "basic validation", "does not make a hostile file safe",
                   "have their own velocity actuators", "/static/projects.js"):
        assert phrase.lower() in html.lower(), phrase


def test_static_ui_has_no_html_injection_or_banned_words() -> None:
    js = (STATIC_DIR / "projects.js").read_text(encoding="utf-8")
    assert "innerHTML" not in js and "outerHTML" not in js and "insertAdjacentHTML" not in js and "document.write" not in js
    assert "eval(" not in js
    for name in ("index.html", "projects.js", "app.css"):
        text = (STATIC_DIR / name).read_text(encoding="utf-8").lower()
        for word in BANNED:
            assert word not in text, f"{name}: {word}"
    assert not re.search(r"https?://", js)


def test_wheel_screen_wording_in_js() -> None:
    js = (STATIC_DIR / "projects.js").read_text(encoding="utf-8")
    for phrase in ("suggestion", "confirm the left and right wheel joints", "Start-related options stay withheld",
                   "Wheel radius", "Wheel separation", "Torque limit", "withheld"):
        assert phrase.lower() in js.lower(), phrase


def test_supported_endpoint_states_subset_and_textures(client: TestClient) -> None:
    d = client.get("/api/supported").json()
    assert "two driven wheels about the base y axis" in d["text"] and "Textures" in d["text"]
    assert d["textures_supported"] is False and d["default_incident_choice"] == "keep"
    assert "basic validation" in d["trust_warning"].lower()


# ------------------------------------------------------------------ examples and projects
def test_example_flow(client: TestClient) -> None:
    ex = client.get("/api/examples").json()["examples"]
    assert [e["example_id"] for e in ex] == ["nominal", "robust", "incident"]
    r = client.post("/api/projects/from-example", json={"example_id": "robust"})
    assert r.status_code == 201
    pid = r.json()["project"]["project_id"]
    assert [p["project_id"] for p in client.get("/api/projects").json()["projects"]] == [pid]
    got = client.get(f"/api/projects/{pid}").json()
    assert got["ok"] and got["project"]["source"]["example_id"] == "robust" and got["integrity_issues"] == []
    assert client.post("/api/projects/from-example", json={"example_id": "nope"}).status_code == 404
    assert client.post("/api/projects/from-example", json={"example_id": 5}).status_code == 400


def test_project_ids_are_validated(client: TestClient) -> None:
    for bad in ("..", "abc", "G" * 32, "0" * 31):
        assert client.get(f"/api/projects/{bad}").status_code in (400, 404)
        assert client.delete(f"/api/projects/{bad}").status_code in (400, 404)
        assert client.get(f"/api/projects/{bad}/inspection").status_code in (400, 404)
    assert client.get(f"/api/projects/{'0' * 32}").status_code == 404
    assert client.get("/api/projects/..%2F..%2Fetc").status_code in (400, 404)


# ------------------------------------------------------------------ import via API
def test_mjcf_import_flow_and_originals_untouched(client: TestClient, mjcf_src: Path, data_root: Path) -> None:
    before = tree_snapshot(mjcf_src)
    pf = preflight(client, mjcf_src / "robot.xml")
    rep = pf["report"]
    assert pf["ready_to_simulate"] and pf["import_id"] and rep["format"] == "MJCF"
    assert rep["compile_result"] == "ok" and rep["counts"]["actuators"] == 2 and rep["model_name"] == "tiny_diffdrive"
    assert "basic validation" in rep["trust_warning"].lower() and "does not make a hostile file safe" in rep["trust_warning"]
    assert "Textures" in rep["supported_models"]
    assert [s["status"] for s in rep["stages"]] == ["passed"] * 7
    text = json.dumps(pf)
    assert str(data_root) not in text and "staged_main_file" not in rep and "staged_files" not in rep
    for w in BANNED:
        assert w not in text.lower()
    r = client.post(f"/api/imports/{pf['import_id']}/create", json={"name": "Tiny"})
    assert r.status_code == 201
    proj = r.json()["project"]
    assert proj["name"] == "Tiny" and proj["import_status"] == "ready" and proj["differential_drive_available"] is False
    assert tree_snapshot(mjcf_src) == before
    assert client.post(f"/api/imports/{pf['import_id']}/create", json={}).status_code == 404, "an import id is single use"
    managed = list((data_root / "projects" / proj["project_id"] / "model").glob("*.xml"))
    assert len(managed) == 1 and managed[0].read_bytes() == (mjcf_src / "robot.xml").read_bytes()


def test_not_ready_import_creates_nothing_and_keeps_no_session(client: TestClient, mjcf_src: Path, data_root: Path) -> None:
    (mjcf_src / "robot.xml").write_text("<!DOCTYPE x [<!ENTITY a 'b'>]><mujoco/>")
    before = tree_snapshot(mjcf_src)
    pf = preflight(client, mjcf_src / "robot.xml")
    assert not pf["ready_to_simulate"] and pf["import_id"] is None
    assert pf["report"]["forbidden_declarations"]
    assert client.get("/api/projects").json()["projects"] == []
    assert not (data_root / "staging").exists() or not any((data_root / "staging").glob("*"))
    assert tree_snapshot(mjcf_src) == before


def test_compile_error_is_readable_in_the_report(client: TestClient, mjcf_src: Path) -> None:
    (mjcf_src / "robot.xml").write_text("<mujoco><worldbody><body name='b'><geom type='box'/></body></worldbody></mujoco>")
    pf = preflight(client, mjcf_src / "robot.xml")
    assert not pf["ready_to_simulate"]
    ci = pf["report"]["compile_issue"]
    assert ci["reason"] and ci["next_step"] and ci["file"] == "robot.xml"


@pytest.mark.parametrize("main", [None, "", "robot.xml", "../robot.xml", "/nonexistent/robot.xml", 5, ["/x"]])
def test_bad_import_paths_are_refused(client: TestClient, main: object, data_root: Path) -> None:
    r = client.post("/api/imports/preflight", json={"main_file": main})
    assert r.status_code == 400 and r.json()["ok"] is False and r.json()["issues"][0]["reason"]
    assert not (data_root / "staging").exists()


def test_path_outside_chosen_folder_is_refused(client: TestClient, mjcf_src: Path, tmp_path: Path, data_root: Path) -> None:
    other = tmp_path / "other"
    other.mkdir()
    r = client.post("/api/imports/preflight", json={"main_file": str(mjcf_src / "robot.xml"), "source_dir": str(other)})
    assert r.status_code == 400 and r.json()["issues"][0]["code"] == "selection_outside_folder"
    secret = tmp_path / "secret.xml"
    secret.write_text("<mujoco/>")
    r = client.post("/api/imports/preflight", json={"main_file": f"{mjcf_src}/../secret.xml", "source_dir": str(mjcf_src)})
    assert r.status_code == 400 and r.json()["issues"][0]["code"] == "selection_outside_folder"
    link = mjcf_src / "link.xml"
    link.symlink_to(secret)
    r = client.post("/api/imports/preflight", json={"main_file": str(link)})
    assert r.status_code == 400 and r.json()["issues"][0]["code"] == "selection_outside_folder"
    assert not (data_root / "staging").exists()


def test_import_cannot_be_pointed_at_managed_storage(client: TestClient, mjcf_src: Path, data_root: Path) -> None:
    proj = import_project(client, mjcf_src / "robot.xml")
    inside = next((data_root / "projects" / proj["project_id"] / "model").glob("*.xml"))
    r = client.post("/api/imports/preflight", json={"main_file": str(inside)})
    assert r.status_code == 400 and r.json()["issues"][0]["code"] == "selection_in_managed_storage"


def test_reference_escaping_the_folder_is_not_read(client: TestClient, tmp_path: Path, mjcf_src: Path) -> None:
    (tmp_path / "outside.stl").write_bytes(b"\0" * 80 + (0).to_bytes(4, "little"))
    (mjcf_src / "robot.xml").write_text(
        "<mujoco><asset><mesh name='m' file='../outside.stl'/></asset><worldbody><geom type='mesh' mesh='m'/></worldbody></mujoco>")
    pf = preflight(client, mjcf_src / "robot.xml")
    assert not pf["ready_to_simulate"] and pf["report"]["invalid_paths"]


def test_create_and_discard_use_server_ids_only(client: TestClient, mjcf_src: Path) -> None:
    for bad in ("../x", "abc", "G" * 32):
        assert client.post(f"/api/imports/{bad}/create", json={}).status_code in (400, 404)
        assert client.delete(f"/api/imports/{bad}").status_code in (400, 404)
    assert client.post(f"/api/imports/{'0' * 32}/create", json={}).status_code == 404
    pf = preflight(client, mjcf_src / "robot.xml")
    # a path-like field in the create body is ignored, never read
    r = client.post(f"/api/imports/{pf['import_id']}/create", json={"main_file": "/etc/passwd", "path": "/etc"})
    assert r.status_code == 201
    assert client.post(f"/api/imports/{pf['import_id']}/create", json={"name": 5}).status_code in (400, 404)


def test_discard_removes_staging(client: TestClient, mjcf_src: Path, data_root: Path) -> None:
    pf = preflight(client, mjcf_src / "robot.xml")
    assert any((data_root / "staging").glob("*"))
    assert client.delete(f"/api/imports/{pf['import_id']}").json() == {"ok": True}
    assert not any((data_root / "staging").glob("*"))
    assert client.get("/api/projects").json()["projects"] == []


# ------------------------------------------------------------------ remove via API
def set_incidents(data_root: Path, pid: str, ids: list[str]) -> None:
    f = data_root / "projects" / pid / "project.json"
    d = json.loads(f.read_text())
    d["incident_ids"] = ids
    f.write_text(json.dumps(d))


def test_remove_flow_asks_about_incidents(client: TestClient, mjcf_src: Path, data_root: Path) -> None:
    proj = import_project(client, mjcf_src / "robot.xml")
    pid = proj["project_id"]
    set_incidents(data_root, pid, ["i1", "i2"])
    r = client.delete(f"/api/projects/{pid}")
    assert r.status_code == 409 and r.json()["needs_choice"] and r.json()["incident_count"] == 2 and r.json()["default_choice"] == "keep"
    assert client.delete(f"/api/projects/{pid}?incidents=maybe").status_code == 400
    assert client.get(f"/api/projects/{pid}").status_code == 200
    before = tree_snapshot(mjcf_src)
    r = client.delete(f"/api/projects/{pid}?incidents=keep")
    assert r.status_code == 200 and r.json()["kept_models"] is True
    assert client.get("/api/projects").json()["projects"] == []
    assert client.get(f"/api/projects/{pid}").status_code == 404
    assert any((data_root / "projects" / pid / "model").glob("*.xml")), "model copies kept for the Incidents"
    assert tree_snapshot(mjcf_src) == before


def test_remove_without_incidents_and_delete_choice(client: TestClient, mjcf_src: Path, data_root: Path) -> None:
    pid = import_project(client, mjcf_src / "robot.xml")["project_id"]
    assert client.delete(f"/api/projects/{pid}").status_code == 200
    assert not (data_root / "projects" / pid).exists()
    pid = import_project(client, mjcf_src / "robot.xml")["project_id"]
    set_incidents(data_root, pid, ["i1"])
    assert client.delete(f"/api/projects/{pid}?incidents=delete").status_code == 200
    assert not (data_root / "projects" / pid).exists()


def test_reopen_after_restart_of_the_app(mjcf_src: Path, data_root: Path) -> None:
    c1 = TestClient(create_app(port=PORT, data_root=data_root), base_url=BASE)
    pid = import_project(c1, mjcf_src / "robot.xml")["project_id"]
    c2 = TestClient(create_app(port=PORT, data_root=data_root), base_url=BASE)  # a new process
    assert [p["project_id"] for p in c2.get("/api/projects").json()["projects"]] == [pid]
    assert c2.get(f"/api/projects/{pid}").json()["project"]["import_status"] == "ready"


# ------------------------------------------------------------------ URDF wheel flow via API
def wheel_body(**over: object) -> dict:
    return {"confirmed": True, **GOOD_WHEELS, **over}


def test_urdf_wheel_flow(client: TestClient, urdf_src: Path, data_root: Path) -> None:
    before = tree_snapshot(urdf_src)
    proj = import_project(client, urdf_src / "robot.urdf")
    pid = proj["project_id"]
    assert proj["wheel_setup_available"] and proj["differential_drive_available"] is False
    assert proj["supported_features"]["control_profiles"] == ["passive"]
    info = client.get(f"/api/projects/{pid}/inspection").json()
    assert info["compile_ok"] and info["supported_subset"] == "two driven wheels about the base y axis"
    assert info["summary"]["suggested_pair"] and info["summary"]["wheel_candidates"] and info["summary"]["base_body_candidates"]
    # confirmation is required (Requirements 11.4, 33.4): a suggestion is never applied on its own
    r = client.post(f"/api/projects/{pid}/wheels/validate", json={k: v for k, v in wheel_body().items() if k != "confirmed"})
    assert r.status_code == 400 and r.json()["issues"][0]["code"] == "confirmation_required"
    assert client.post(f"/api/projects/{pid}/wheels/apply", json=wheel_body(confirmed="yes")).status_code == 400
    # missing values are named
    r = client.post(f"/api/projects/{pid}/wheels/validate", json=wheel_body(wheel_radius_m=None))
    assert r.status_code == 422 and r.json()["profiles_offered"] == ["passive"] and r.json()["start_enabled"] is False
    assert any(i["field"] == "wheel_radius_m" for i in r.json()["issues"])
    # unstable gain refused, Start-related options withheld
    r = client.post(f"/api/projects/{pid}/wheels/apply", json=wheel_body(kv=50.0))
    assert r.status_code == 422 and r.json()["stored"] is False and r.json()["profiles_offered"] == ["passive"]
    assert client.get(f"/api/projects/{pid}").json()["project"]["differential_drive_available"] is False
    assert not (data_root / "projects" / pid / "derived").exists()
    # validate, then apply
    r = client.post(f"/api/projects/{pid}/wheels/validate", json=wheel_body())
    assert r.status_code == 200 and r.json()["ok"] and r.json()["stored"] is False and "differential_drive" in r.json()["profiles_offered"]
    assert len(r.json()["added_actuators"]) == 2
    assert not (data_root / "projects" / pid / "derived").exists()
    r = client.post(f"/api/projects/{pid}/wheels/apply", json=wheel_body())
    assert r.status_code == 200 and r.json()["stored"] is True
    got = client.get(f"/api/projects/{pid}").json()["project"]
    assert got["differential_drive_available"] is True and got["derived_model"]["confirmed_left_joint"] == "left_wheel_joint"
    assert tree_snapshot(urdf_src) == before
    # extra keys such as a path are ignored
    r = client.post(f"/api/projects/{pid}/wheels/validate", json=wheel_body(main_file="/etc/passwd", path="/etc"))
    assert r.status_code == 200


MJCF_BODY = {**GOOD_WHEELS, "base_body": "base"}


def test_mjcf_wheel_confirmation_flow(client: TestClient, mjcf_src: Path, data_root: Path) -> None:
    before = tree_snapshot(mjcf_src)
    proj = import_project(client, mjcf_src / "robot.xml")
    pid = proj["project_id"]
    assert proj["wheel_setup_available"] and proj["wheel_setup_mode"] == "mjcf_native_actuators"
    assert proj["differential_drive_available"] is False, "withheld until the joints are confirmed"
    info = client.get(f"/api/projects/{pid}/inspection").json()
    assert info["compile_ok"] and info["summary"]["suggested_pair"] == ["left_wheel_joint", "right_wheel_joint"]
    assert {j["name"] for j in info["summary"]["joints"] if j["type"] == "hinge"} == {"left_wheel_joint", "right_wheel_joint"}
    # a suggestion is not a confirmation (Requirement 11.4)
    r = client.post(f"/api/projects/{pid}/wheels/apply", json={k: v for k, v in {"confirmed": True, **MJCF_BODY}.items() if k != "confirmed"})
    assert r.status_code == 400 and r.json()["issues"][0]["code"] == "confirmation_required"
    assert client.get(f"/api/projects/{pid}").json()["project"]["differential_drive_available"] is False
    # the gate still rejects the same joint on both sides and a missing radius
    r = client.post(f"/api/projects/{pid}/wheels/apply", json={"confirmed": True, **MJCF_BODY, "right_joint": "left_wheel_joint"})
    assert r.status_code == 422 and any(i["code"] == "gate_same_joint" for i in r.json()["issues"])
    r = client.post(f"/api/projects/{pid}/wheels/apply", json={"confirmed": True, **MJCF_BODY, "wheel_radius_m": None})
    assert r.status_code == 422 and any(i["field"] == "wheel_radius_m" for i in r.json()["issues"])
    assert client.get(f"/api/projects/{pid}").json()["project"]["differential_drive_available"] is False
    # confirm: validate then apply; no actuators are added, limits come from the MJCF
    r = client.post(f"/api/projects/{pid}/wheels/validate", json={"confirmed": True, **MJCF_BODY})
    assert r.status_code == 200 and r.json()["ok"] and not r.json()["stored"] and r.json()["added_actuators"] == []
    r = client.post(f"/api/projects/{pid}/wheels/apply", json={"confirmed": True, **MJCF_BODY})
    assert r.status_code == 200 and r.json()["stored"] is True and r.json()["added_actuators"] == []
    got = client.get(f"/api/projects/{pid}").json()["project"]
    assert got["differential_drive_available"] is True and got["derived_model"]["present"] is False
    assert got["derived_model"]["confirmed_right_joint"] == "right_wheel_joint"
    assert not (data_root / "projects" / pid / "derived").exists()
    assert tree_snapshot(mjcf_src) == before


def test_mjcf_without_actuators_gets_a_reason_that_names_the_gap(client: TestClient, mjcf_src: Path) -> None:
    text = (mjcf_src / "robot.xml").read_text()
    (mjcf_src / "robot.xml").write_text(re.sub(r"\s*<actuator>.*?</actuator>", "", text, flags=re.S))
    pid = import_project(client, mjcf_src / "robot.xml")["project_id"]
    info = client.get(f"/api/projects/{pid}/inspection").json()
    assert info["summary"]["differential_drive"]["status"] == "unavailable"
    r = client.post(f"/api/projects/{pid}/wheels/validate", json={"confirmed": True, **MJCF_BODY})
    assert r.status_code == 422 and r.json()["profiles_offered"] == ["passive"] and r.json()["added_actuators"] == []
    assert "no joint actuators" in r.json()["issues"][0]["reason"]


def test_wheel_routes_refuse_examples(client: TestClient) -> None:
    pid = client.post("/api/projects/from-example", json={"example_id": "nominal"}).json()["project"]["project_id"]
    r = client.post(f"/api/projects/{pid}/wheels/apply", json={"confirmed": True, **MJCF_BODY})
    assert r.status_code == 422 and r.json()["issues"][0]["code"] == "wheel_setup_not_applicable"


def test_ui_has_no_stale_mjcf_message_and_names_the_mjcf_steps() -> None:
    js = (STATIC_DIR / "projects.js").read_text(encoding="utf-8")
    assert "needs wheel actuators defined in the MJCF file itself" not in js
    for phrase in ("Wheel setup (MJCF)", "confirm the left and right wheel joints", "choose the base body", "does not add or change actuators in an MJCF"):
        assert phrase.lower() in js.lower(), phrase
    assert 'urdf ? "Wheel setup (URDF)"' in js


def test_wheel_inputs_with_wrong_types_are_reported(client: TestClient, urdf_src: Path) -> None:
    pid = import_project(client, urdf_src / "robot.urdf")["project_id"]
    for over in ({"wheel_radius_m": "0.05"}, {"wheel_radius_m": True}, {"left_joint": 5}, {"ctrl_min": 30.0}):
        r = client.post(f"/api/projects/{pid}/wheels/validate", json=wheel_body(**over))
        assert r.status_code == 422 and r.json()["issues"], over


# ------------------------------------------------------------------ plausibility, saved profiles, readable messages
def test_implausible_values_need_a_second_confirmation_over_the_api(client: TestClient, mjcf_src: Path, data_root: Path) -> None:
    pid = import_project(client, mjcf_src / "robot.xml")["project_id"]
    absurd = {"confirmed": True, **MJCF_BODY, "wheel_radius_m": 5.0, "wheel_separation_m": 6.0}
    for route in ("validate", "apply"):
        r = client.post(f"/api/projects/{pid}/wheels/{route}", json=absurd)
        d = r.json()
        assert r.status_code == 409 and d["ok"] is False and d["needs_second_confirmation"] is True and d["stored"] is False
        assert d["saved_profiles"] == ["passive", "actuator_test"]
        warns = d["plausibility"]["warnings"]
        assert {w["field"] for w in warns} == {"wheel_radius_m", "wheel_separation_m"}
        assert all(w["measured"] > 0 and "verified" not in w["message"].lower() for w in warns)
        assert any(abs(w["measured"] - 0.24) < 1e-9 for w in warns) and any(abs(w["measured"] - 0.05) < 1e-9 for w in warns)
    for not_true in ("true", 1, "yes", None):
        r = client.post(f"/api/projects/{pid}/wheels/apply", json={**absurd, "use_my_values_anyway": not_true})
        assert r.status_code == 409, not_true
    assert client.get(f"/api/projects/{pid}").json()["project"]["differential_drive_available"] is False
    assert not (data_root / "projects" / pid / "derived").exists()
    r = client.post(f"/api/projects/{pid}/wheels/apply", json={**absurd, "use_my_values_anyway": True})
    assert r.status_code == 200 and r.json()["stored"] and r.json()["plausibility"]["accepted_anyway"] is True
    got = client.get(f"/api/projects/{pid}").json()["project"]
    assert got["differential_drive_available"] and got["derived_model"]["wheel_radius_m"] == 5.0


def test_failed_validation_shows_the_projects_saved_profiles(client: TestClient, mjcf_src: Path) -> None:
    pid = import_project(client, mjcf_src / "robot.xml")["project_id"]
    r = client.post(f"/api/projects/{pid}/wheels/validate", json={"confirmed": True, **MJCF_BODY, "wheel_radius_m": 0})
    d = r.json()
    assert r.status_code == 422 and d["profiles_offered"] == ["passive"] and d["saved_profiles"] == ["passive", "actuator_test"]
    ok = client.post(f"/api/projects/{pid}/wheels/apply", json={"confirmed": True, **MJCF_BODY}).json()
    assert ok["saved_profiles"] == ["passive", "actuator_test", "differential_drive"]
    assert client.get(f"/api/projects/{pid}").json()["project"]["supported_features"]["control_profiles"] == ok["saved_profiles"]


def test_radius_zero_and_same_joint_give_both_messages(client: TestClient, mjcf_src: Path) -> None:
    pid = import_project(client, mjcf_src / "robot.xml")["project_id"]
    r = client.post(f"/api/projects/{pid}/wheels/validate",
                    json={"confirmed": True, **MJCF_BODY, "wheel_radius_m": 0, "right_joint": "left_wheel_joint"})
    issues = r.json()["issues"]
    assert r.status_code == 422
    assert {(i["code"], i["field"]) for i in issues} == {("field_invalid", "wheel_radius_m"), ("gate_same_joint", "right_joint")}
    reasons = [i["reason"] for i in issues]
    assert "Wheel radius must be greater than 0." in reasons
    assert any(x.startswith("The left and right wheel joints are the same joint") for x in reasons)
    for x in reasons:
        assert "wheel_radius_m" not in x and "right_joint" not in x and ".xml" not in x


def test_ui_wording_for_plausibility_and_profiles() -> None:
    js = (STATIC_DIR / "projects.js").read_text(encoding="utf-8")
    for phrase in ("Use my values anyway", "plausibility check, not a verification", "This project offers now",
                   "issueList(d.issues, true)", "Not compared with the model", "use_my_values_anyway"):
        assert phrase in js, phrase
    assert "verified" not in js.lower()
    assert "Control profiles offered now" not in js, "the validation outcome no longer stands in for the saved profiles"


def test_blank_fields_and_swapped_joints_over_the_api(client: TestClient, mjcf_src: Path) -> None:
    pid = import_project(client, mjcf_src / "robot.xml")["project_id"]
    body = {"confirmed": True, **MJCF_BODY, "left_joint": "right_wheel_joint", "right_joint": "left_wheel_joint",
            "wheel_radius_m": None, "wheel_separation_m": None}
    r = client.post(f"/api/projects/{pid}/wheels/validate", json=body)
    reasons = [i["reason"] for i in r.json()["issues"]]
    assert r.status_code == 422 and len(reasons) == 3
    assert "Enter the wheel radius in metres." in reasons and "Enter the wheel separation in metres." in reasons
    assert any("Left and right may be swapped" in x for x in reasons)
    r = client.post(f"/api/projects/{pid}/wheels/validate", json={k: v for k, v in body.items() if not k.startswith("wheel_")})
    assert [i["field"] for i in r.json()["issues"]].count("wheel_radius_m") == 1, "keys that are absent count as blank"
