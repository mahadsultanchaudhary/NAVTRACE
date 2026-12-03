"""Task 9.17: browser upload routes, Host/Origin guard on every new state-changing route, cleanup, limits.

Tests use tmp_path and an injected data root only; the real data directory is never touched.
"""
from __future__ import annotations

import os
import shutil
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from navtrace.app.server import create_app
from navtrace.importer.limits import ImportLimits
from tests.conftest import tree_snapshot

PORT = 8765
BASE = f"http://127.0.0.1:{PORT}"
OCTET = {"Content-Type": "application/octet-stream"}


class Clock:
    now = 5_000_000.0

    def __call__(self) -> float:
        return self.now


@pytest.fixture()
def data_root(tmp_path: Path) -> Path:
    return tmp_path / "navtrace_data"


@pytest.fixture()
def clock() -> Clock:
    return Clock()


@pytest.fixture()
def client(data_root: Path, clock: Clock) -> TestClient:
    return TestClient(create_app(port=PORT, data_root=data_root, upload_clock=clock), base_url=BASE)


def new_upload(client: TestClient) -> str:
    r = client.post("/api/uploads")
    assert r.status_code == 201, r.text
    return r.json()["upload_id"]


def put(client: TestClient, uid: str, rel: str, data: bytes, **kw):
    return client.put(f"/api/uploads/{uid}/file", params={"path": rel}, content=data, headers=OCTET, **kw)


def upload_folder(client: TestClient, src: Path, uid: str | None = None) -> str:
    uid = uid or new_upload(client)
    for f in sorted(src.rglob("*")):
        if f.is_file():
            r = put(client, uid, f.relative_to(src).as_posix(), f.read_bytes())
            assert r.status_code == 201, r.text
    return uid


def upload_dir(data_root: Path) -> Path:
    return data_root / "uploads"


def leftovers(data_root: Path) -> list[str]:
    out: list[str] = []
    for sub in ("uploads", "staging"):
        d = data_root / sub
        out += [str(p.relative_to(data_root)) for p in d.glob("*")] if d.exists() else []
    return out


# ------------------------------------------------------------------ the whole flow
def test_mjcf_folder_upload_creates_a_project_and_cleans_up(client: TestClient, mjcf_src: Path, data_root: Path, tmp_path: Path) -> None:
    before = tree_snapshot(mjcf_src)
    uid = upload_folder(client, mjcf_src)
    folder = upload_dir(data_root) / uid
    assert (folder / "robot.xml").read_bytes() == (mjcf_src / "robot.xml").read_bytes()
    pf = client.post(f"/api/uploads/{uid}/preflight", json={"main_file": "robot.xml"}).json()
    assert pf["ok"] and pf["ready_to_simulate"] and pf["import_id"] and pf["report"]["format"] == "MJCF"
    assert "basic validation" in pf["report"]["trust_warning"].lower()
    assert str(data_root) not in str(pf)
    assert folder.exists(), "kept until the project is created or the import is discarded"
    r = client.post(f"/api/imports/{pf['import_id']}/create", json={"name": "Uploaded"})
    assert r.status_code == 201
    proj = r.json()["project"]
    assert proj["source"]["original_path"].startswith("browser upload: robot.xml") and "file contents only" in proj["source"]["original_path"]
    assert not folder.exists() and leftovers(data_root) == []
    managed = next((data_root / "projects" / proj["project_id"] / "model").glob("*.xml"))
    assert managed.read_bytes() == (mjcf_src / "robot.xml").read_bytes()
    assert tree_snapshot(mjcf_src) == before


def test_urdf_with_meshes_uploads_and_imports(client: TestClient, urdf_src: Path, data_root: Path) -> None:
    uid = upload_folder(client, urdf_src)
    st = client.get(f"/api/uploads/{uid}").json()
    assert [f["path"] for f in st["files"]] == ["robot.urdf", "urdf_assets/chassis_visual.stl"] and st["rejected"] == []
    pf = client.post(f"/api/uploads/{uid}/preflight", json={"main_file": "robot.urdf"}).json()
    assert pf["ready_to_simulate"] and pf["report"]["accepted_meshes"] == 1
    proj = client.post(f"/api/imports/{pf['import_id']}/create", json={}).json()["project"]
    assert (data_root / "projects" / proj["project_id"] / "model" / "urdf_assets" / "chassis_visual.stl").is_file()
    assert proj["wheel_setup_available"] and leftovers(data_root) == []


def test_only_data_root_is_written_and_only_below_uploads_during_upload(client: TestClient, mjcf_src: Path, data_root: Path, tmp_path: Path) -> None:
    uid = new_upload(client)
    outside = {str(p.relative_to(tmp_path)) for p in tmp_path.rglob("*") if data_root not in p.parents and p != data_root}
    put(client, uid, "robot.xml", (mjcf_src / "robot.xml").read_bytes())
    put(client, uid, "../escape.xml", b"x")
    put(client, uid, "a/../../escape2.xml", b"x")
    assert client.put(f"/api/uploads/{uid}/file?path=..%2Fescape3.xml", content=b"x", headers=OCTET).status_code == 400  # encoded '../'
    assert client.put(f"/api/uploads/{uid}/file?path=%2e%2e%2f%2e%2e%2fescape4.xml", content=b"x", headers=OCTET).status_code == 400
    put(client, uid, "/tmp/abs.xml", b"x")
    now = {str(p.relative_to(tmp_path)) for p in tmp_path.rglob("*") if data_root not in p.parents and p != data_root}
    assert now == outside, "nothing outside the data root was written"
    inside = {str(p.relative_to(data_root)) for p in data_root.rglob("*")}
    # A literal "%2e%2e" name is an ordinary directory name, not a traversal; it stays inside the upload folder.
    allowed = {"uploads", f"uploads/{uid}", f"uploads/{uid}/robot.xml", f"uploads/{uid}/%2e%2e", f"uploads/{uid}/%2e%2e/escape3.xml"}
    assert inside <= allowed and {"uploads", f"uploads/{uid}", f"uploads/{uid}/robot.xml"} <= inside


def test_typed_path_import_still_works(client: TestClient, mjcf_src: Path) -> None:
    pf = client.post("/api/imports/preflight", json={"main_file": str(mjcf_src / "robot.xml")}).json()
    assert pf["ready_to_simulate"] and client.post(f"/api/imports/{pf['import_id']}/create", json={}).status_code == 201


# ------------------------------------------------------------------ rejected files are listed with reasons
def test_rejected_files_are_reported_with_readable_reasons(client: TestClient, mjcf_src: Path) -> None:
    uid = new_upload(client)
    assert put(client, uid, "robot.xml", b"<mujoco/>").status_code == 201
    cases = [("run.sh", 400, "type_not_read"), ("../x.xml", 400, "path_traversal"), ("a\\b.xml", 400, "path_backslash"),
             ("/abs.xml", 400, "path_absolute"), ("robot.xml", 409, "duplicate_path"), ("ROBOT.xml", 409, "duplicate_path_case"),
             ("robot.xml/in.xml", 409, "path_under_file"), ("", 400, "path_empty")]
    for rel, status, code in cases:
        r = put(client, uid, rel, b"x")
        assert r.status_code == status and r.json()["ok"] is False, (rel, r.text)
        assert r.json()["issues"][0]["code"] == code and r.json()["issues"][0]["reason"]
    st = client.get(f"/api/uploads/{uid}").json()
    assert [f["path"] for f in st["files"]] == ["robot.xml"]
    assert [x["code"] for x in st["rejected"]] == [c for _, _, c in cases]
    assert all(x["reason"] for x in st["rejected"])


def test_not_ready_model_discards_the_upload_and_says_so(client: TestClient, mjcf_src: Path, data_root: Path) -> None:
    (mjcf_src / "robot.xml").write_text("<!DOCTYPE x [<!ENTITY a 'b'>]><mujoco/>")
    uid = upload_folder(client, mjcf_src)
    pf = client.post(f"/api/uploads/{uid}/preflight", json={"main_file": "robot.xml"}).json()
    assert pf["ok"] and not pf["ready_to_simulate"] and pf["import_id"] is None and pf["upload_discarded"] is True
    assert pf["report"]["forbidden_declarations"]
    assert leftovers(data_root) == [] and client.get("/api/projects").json()["projects"] == []
    assert client.get(f"/api/uploads/{uid}").status_code == 404


def test_main_file_must_be_an_uploaded_model_file(client: TestClient, urdf_src: Path) -> None:
    uid = upload_folder(client, urdf_src)
    for main, code in (("/etc/passwd", "path_absolute"), ("../robot.urdf", "path_traversal"), ("nope.urdf", "main_not_uploaded"),
                       ("urdf_assets/chassis_visual.stl", "main_not_uploaded"), (None, "path_empty"), (5, "path_empty")):
        r = client.post(f"/api/uploads/{uid}/preflight", json={"main_file": main})
        assert r.status_code == 400 and r.json()["issues"][0]["code"] == code, main
    assert client.get(f"/api/uploads/{uid}").status_code == 200, "a wrong choice does not lose the upload"


# ------------------------------------------------------------------ cleanup after create, discard and expiry
def test_cancel_after_preflight_removes_the_upload(client: TestClient, mjcf_src: Path, data_root: Path) -> None:
    uid = upload_folder(client, mjcf_src)
    pf = client.post(f"/api/uploads/{uid}/preflight", json={"main_file": "robot.xml"}).json()
    assert leftovers(data_root)
    assert client.delete(f"/api/imports/{pf['import_id']}").json() == {"ok": True}
    assert leftovers(data_root) == []


def test_discard_upload_removes_the_folder(client: TestClient, mjcf_src: Path, data_root: Path) -> None:
    uid = upload_folder(client, mjcf_src)
    assert client.delete(f"/api/uploads/{uid}").json() == {"ok": True}
    assert leftovers(data_root) == [] and client.delete(f"/api/uploads/{uid}").json() == {"ok": False}


def test_upload_expires_after_one_hour(client: TestClient, mjcf_src: Path, data_root: Path, clock: Clock) -> None:
    uid = upload_folder(client, mjcf_src)
    clock.now += 3601
    assert put(client, uid, "late.xml", b"x").status_code == 404
    assert leftovers(data_root) == []
    uid2 = upload_folder(client, mjcf_src)
    clock.now += 3601
    assert client.post(f"/api/uploads/{uid2}/preflight", json={"main_file": "robot.xml"}).status_code == 404
    assert leftovers(data_root) == []


def test_a_new_upload_cleans_expired_and_orphan_folders(client: TestClient, mjcf_src: Path, data_root: Path, clock: Clock) -> None:
    old = upload_folder(client, mjcf_src)
    orphan = upload_dir(data_root) / ("e" * 32)
    orphan.mkdir()
    clock.now += 4000
    new = new_upload(client)
    assert sorted(p.name for p in upload_dir(data_root).iterdir()) == [new] and old != new


def test_an_import_session_that_never_gets_created_leaves_no_staging_after_discard(client: TestClient, mjcf_src: Path, data_root: Path) -> None:
    uid = upload_folder(client, mjcf_src)
    pf = client.post(f"/api/uploads/{uid}/preflight", json={"main_file": "robot.xml"}).json()
    assert (data_root / "staging" / pf["import_id"]).exists()
    client.delete(f"/api/imports/{pf['import_id']}")
    assert not (data_root / "staging" / pf["import_id"]).exists()


# ------------------------------------------------------------------ limits and links
def test_file_over_the_limit_is_refused_with_a_declared_and_a_streamed_size(data_root: Path, clock: Clock) -> None:
    c = TestClient(create_app(port=PORT, data_root=data_root, limits=ImportLimits(max_file_bytes=10), upload_clock=clock), base_url=BASE)
    uid = new_upload(c)
    r = put(c, uid, "big.xml", b"x" * 11)
    assert r.status_code == 413 and r.json()["issues"][0]["code"] == "file_too_large"

    def chunks():
        yield b"123456"
        yield b"789012"

    r = c.put(f"/api/uploads/{uid}/file", params={"path": "streamed.xml"}, content=chunks(), headers=OCTET)
    assert r.status_code == 413 and r.json()["issues"][0]["code"] == "file_too_large"
    assert os.listdir(upload_dir(data_root) / uid) == [], "no partial file is kept"
    assert put(c, uid, "ok.xml", b"1234567890").status_code == 201


def test_total_and_count_limits(data_root: Path, clock: Clock) -> None:
    c = TestClient(create_app(port=PORT, data_root=data_root, limits=ImportLimits(max_file_bytes=10, max_total_bytes=15, max_files=2), upload_clock=clock), base_url=BASE)
    uid = new_upload(c)
    assert put(c, uid, "a.xml", b"0123456789").status_code == 201
    assert put(c, uid, "b.xml", b"0123456789").json()["issues"][0]["code"] == "upload_too_large"
    assert put(c, uid, "c.xml", b"01").status_code == 201
    assert put(c, uid, "d.xml", b"01").json()["issues"][0]["code"] == "too_many_files"
    assert sorted(os.listdir(upload_dir(data_root) / uid)) == ["a.xml", "c.xml"]


def test_a_link_planted_in_the_upload_folder_is_not_read_and_the_upload_is_discarded(client: TestClient, mjcf_src: Path, data_root: Path, tmp_path: Path) -> None:
    uid = upload_folder(client, mjcf_src)
    secret = tmp_path / "secret.stl"
    secret.write_bytes(b"secret")
    (upload_dir(data_root) / uid / "evil.stl").symlink_to(secret)
    r = client.post(f"/api/uploads/{uid}/preflight", json={"main_file": "robot.xml"})
    assert r.status_code == 400 and r.json()["issues"][0]["code"] == "upload_symlink"
    assert secret.read_bytes() == b"secret" and leftovers(data_root) == []
    assert client.get("/api/projects").json()["projects"] == []


def test_a_planted_folder_link_does_not_let_a_put_write_outside(client: TestClient, data_root: Path, tmp_path: Path) -> None:
    uid = new_upload(client)
    outside = tmp_path / "outside"
    outside.mkdir()
    (upload_dir(data_root) / uid / "sub").symlink_to(outside)
    r = put(client, uid, "sub/new/x.xml", b"x")
    assert r.status_code == 409 and r.json()["issues"][0]["code"] == "path_blocked" and os.listdir(outside) == []


def test_ids_are_validated(client: TestClient) -> None:
    for bad in ("..", "abc", "G" * 32, "0" * 31, "A" * 32):
        assert put(client, bad, "a.xml", b"x").status_code in (400, 404)
        assert client.get(f"/api/uploads/{bad}").status_code in (400, 404)
        assert client.post(f"/api/uploads/{bad}/preflight", json={"main_file": "a.xml"}).status_code in (400, 404)
        assert client.delete(f"/api/uploads/{bad}").status_code in (400, 404)
    assert put(client, "0" * 32, "a.xml", b"x").status_code == 404


def test_preflight_body_must_be_json(client: TestClient, mjcf_src: Path) -> None:
    uid = upload_folder(client, mjcf_src)
    r = client.post(f"/api/uploads/{uid}/preflight", content='{"main_file": "robot.xml"}', headers={"Content-Type": "text/plain"})
    assert r.status_code == 422


# ------------------------------------------------------------------ Host/Origin guard on every new route
FOREIGN = [{"Origin": "http://evil.com"}, {"Origin": "null"}, {"Origin": "http://127.0.0.1:9999"}, {"Sec-Fetch-Site": "cross-site"}]


@pytest.mark.parametrize("headers", FOREIGN)
def test_foreign_origin_is_refused_on_every_new_state_changing_route(client: TestClient, mjcf_src: Path, data_root: Path, headers: dict) -> None:
    assert not data_root.exists()
    assert client.post("/api/uploads", headers=headers).status_code == 403
    assert not data_root.exists(), "a refused POST created nothing"
    uid = new_upload(client)  # a real upload, created with a valid request
    before = set(os.listdir(upload_dir(data_root) / uid))
    r = client.put(f"/api/uploads/{uid}/file", params={"path": "robot.xml"}, content=b"<mujoco/>", headers={**OCTET, **headers})
    assert r.status_code == 403 and set(os.listdir(upload_dir(data_root) / uid)) == before
    assert put(client, uid, "robot.xml", b"<mujoco/>").status_code == 201
    r = client.post(f"/api/uploads/{uid}/preflight", json={"main_file": "robot.xml"}, headers=headers)
    assert r.status_code == 403 and leftovers(data_root) == [f"uploads/{uid}"], "no staging was created"
    assert client.delete(f"/api/uploads/{uid}", headers=headers).status_code == 403
    assert (upload_dir(data_root) / uid / "robot.xml").exists(), "a refused DELETE removed nothing"


@pytest.mark.parametrize("host", ["evil.com", "127.0.0.1", "127.0.0.1:9999", "localhost", "evil.com:8765"])
def test_foreign_host_is_refused_on_every_new_route(client: TestClient, host: str, data_root: Path) -> None:
    h = {"Host": host}
    uid = "0" * 32
    calls = [client.post("/api/uploads", headers=h), client.put(f"/api/uploads/{uid}/file", params={"path": "a.xml"}, content=b"x", headers={**OCTET, **h}),
             client.get(f"/api/uploads/{uid}", headers=h), client.post(f"/api/uploads/{uid}/preflight", json={"main_file": "a.xml"}, headers=h),
             client.delete(f"/api/uploads/{uid}", headers=h)]
    assert [c.status_code for c in calls] == [403] * 5 and not data_root.exists()


def test_own_origin_is_accepted_on_the_new_routes(client: TestClient, mjcf_src: Path) -> None:
    h = {"Origin": BASE}
    uid = client.post("/api/uploads", headers=h).json()["upload_id"]
    assert client.put(f"/api/uploads/{uid}/file", params={"path": "robot.xml"}, content=b"<mujoco/>", headers={**OCTET, **h}).status_code == 201
    assert client.delete(f"/api/uploads/{uid}", headers=h).status_code == 200


def test_creating_the_app_creates_no_upload_folder(data_root: Path) -> None:
    create_app(port=PORT, data_root=data_root)
    assert not data_root.exists()
    shutil.rmtree(data_root, ignore_errors=True)


# ------------------------------------------------------------------ UI wording and wiring (checked by string; the picker itself needs a browser)
def test_page_offers_the_folder_picker_and_keeps_the_typed_path(client: TestClient) -> None:
    html = client.get("/").text
    for phrase in ("Option 1: choose a model folder", "Option 2: type the path of a model file", 'id="imp-folder"', "webkitdirectory",
                   'id="imp-main"', 'id="btn-preflight"', 'id="btn-upload"', "Your original files are never changed"):
        assert phrase in html, phrase
    flat = " ".join(html.split())
    assert "sends the contents of the files to NAVTRACE. It does not send where the files are on your computer" in flat
    assert "removes it after one hour" in flat
    for word in ("sandboxed", "isolated", "secure"):
        assert word not in html.lower()


def test_script_sends_contents_one_file_at_a_time_and_lists_rejected_files() -> None:
    js = (Path(__file__).resolve().parents[2] / "navtrace/app/static/projects.js").read_text(encoding="utf-8")
    for phrase in ("application/octet-stream", "encodeURIComponent(item.rel)", 'method: "PUT"', "parts.shift()", "Hidden files and folders are not sent",
                   "Files not sent or not accepted", "is.reason", "uploadAndCheck", "NAVTRACE removed the uploaded copy", "/preflight"):
        assert phrase in js, phrase
    assert "webkitRelativePath" in js and "innerHTML" not in js
    assert "runPreflight" in js and "/api/imports/preflight" in js, "the typed path is still wired"
