"""Run, incident and replay routes. Real worker and replay processes; data goes to tmp_path only."""
from __future__ import annotations

import time
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from navtrace.app.server import create_app

PORT = 8765
BASE = f"http://127.0.0.1:{PORT}"
H = {"Origin": BASE}


@pytest.fixture()
def client(tmp_path: Path) -> TestClient:
    return TestClient(create_app(port=PORT, data_root=tmp_path / "data"), base_url=BASE)


def test_rejects_unknown_example_speed_and_command(client: TestClient) -> None:
    assert client.post("/api/runs", json={"example_id": "../../etc", "speed": "5x"}, headers=H).status_code == 400
    assert client.post("/api/runs", json={"example_id": "incident", "speed": "warp"}, headers=H).status_code == 400
    assert client.post("/api/runs/current/command", json={"command": "rm"}, headers=H).status_code == 400
    assert client.post("/api/runs/current/command", json={"command": "stop"}, headers=H).status_code == 409


def test_foreign_origin_cannot_start_a_run(client: TestClient) -> None:
    r = client.post("/api/runs", json={"example_id": "incident", "speed": "5x"}, headers={"Origin": "http://evil.example"})
    assert r.status_code == 403
    assert client.get("/api/runs/current").json()["run"]["status"] == "Ready"


def test_bad_incident_ids_are_refused(client: TestClient) -> None:
    assert client.get("/api/incidents/..%2f..%2fetc").status_code in (400, 404)
    assert client.get("/api/incidents/nope").status_code == 404
    assert client.post("/api/incidents/nope/replay", headers=H).status_code == 404


@pytest.mark.slow
def test_run_capture_and_replay_through_the_api(client: TestClient) -> None:
    r = client.post("/api/runs", json={"example_id": "incident", "speed": "as fast as possible"}, headers=H)
    assert r.status_code == 201
    assert client.post("/api/runs", json={"example_id": "incident", "speed": "5x"}, headers=H).status_code == 409
    for _ in range(600):
        run = client.get("/api/runs/current").json()["run"]
        if run["status"] not in ("Running", "Capturing incident", "Paused"):
            break
        time.sleep(0.1)
    assert run["status"] == "Timed Out"
    assert len(run["incident_ids"]) == 1
    lst = client.get("/api/incidents").json()["incidents"]
    assert lst[0]["capture_status"] == "Complete" and lst[0]["replay_availability"] == "Available"
    iid = lst[0]["incident_id"]
    detail = client.get(f"/api/incidents/{iid}").json()
    assert detail["incident"]["triggers"][0]["detector_id"] == "Detector_A"
    assert len(detail["series"]["time"]) > 100
    assert len(detail["series"]["yaw"]) == len(detail["series"]["x"])
    assert all(isinstance(run[k], float) for k in ("x", "y", "yaw"))
    rep = client.post(f"/api/incidents/{iid}/replay", headers=H).json()["replay"]
    assert rep["result"] == "Matched"
    assert client.get(f"/api/incidents/{iid}").json()["replay"]["result"] == "Matched"
