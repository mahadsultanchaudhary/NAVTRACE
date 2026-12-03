# Feature: navtrace, Property: run -> detect -> capture -> replay after the worker has exited
"""Real MuJoCo, real worker process, real replay process. Writes only inside tmp_path."""
from __future__ import annotations

import json

import numpy as np
import pytest

from navtrace.core.types import ComparisonResult, SimulationStatus
from navtrace.incidents.store import list_incidents, load_recording, read_incident
from navtrace.replay.engine import run_replay
from navtrace.sim.run_manager import RunManager

pytestmark = pytest.mark.slow


@pytest.fixture(scope="module")
def finished(tmp_path_factory: pytest.TempPathFactory):
    root = tmp_path_factory.mktemp("inc")
    rm = RunManager(root)
    ok, why = rm.start("incident", speed=0.0)
    assert ok, why
    assert rm.wait(240), "run did not finish"
    return rm, root


def test_incident_example_triggers_and_ends_timed_out(finished) -> None:
    rm, root = finished
    snap = rm.snapshot()
    assert snap["status"] == SimulationStatus.TIMED_OUT.value
    assert len(snap["incident_ids"]) == 1
    meta = read_incident(root, snap["incident_ids"][0])
    assert meta is not None
    assert meta["triggers"][0]["detector_id"] == "Detector_A"
    assert meta["triggers"][0]["severity"] == "Critical"
    assert meta["capture_status"] == "Complete"
    assert meta["replay_availability"] == "Available"
    assert "not determined" in meta["triggers"][0]["note"]
    # The robot stops at the barrier at about 7.0 s; contact jitter must not delay the trigger much.
    assert 7.0 < meta["triggers"][0]["sim_time"] < 9.6


def test_recording_holds_checkpoint_and_every_control_row(finished) -> None:
    rm, root = finished
    iid = rm.snapshot()["incident_ids"][0]
    meta = read_incident(root, iid)
    rec = load_recording(root, iid)
    assert rec is not None
    assert rec["controls"].shape[0] == meta["end_step"] - meta["start_checkpoint"]["step"]
    assert rec["checkpoint_state"].size > 0


def test_replay_in_a_fresh_process_matches(finished) -> None:
    rm, root = finished
    assert not rm.active, "the original worker and receiver have ended"
    iid = rm.snapshot()["incident_ids"][0]
    res = run_replay(root / iid)
    assert res["result"] == ComparisonResult.MATCHED.value, res
    assert res["compared_steps"] > 100
    assert all(d["within"] for d in res["diffs"])


def test_other_environment_never_claims_verification(finished) -> None:
    rm, root = finished
    iid = rm.snapshot()["incident_ids"][0]
    res = run_replay(root / iid, env_override={"mujoco_version": "0.0.0-other", "os": "Other", "cpu": "other"})
    assert res["result"] == ComparisonResult.ENVIRONMENT_DIFFERS.value
    assert res["environment_differences"]


def test_tampered_model_makes_replay_unavailable(finished, tmp_path) -> None:
    rm, root = finished
    iid = rm.snapshot()["incident_ids"][0]
    import shutil
    copy = tmp_path / "copy"
    shutil.copytree(root / iid, copy)
    f = copy / "model" / "incident.xml"
    f.write_text(f.read_text() + "\n<!-- changed -->", encoding="utf-8")
    res = run_replay(copy)
    assert res["result"] == ComparisonResult.REPLAY_UNAVAILABLE.value
    assert "hash" in res["reason"]


def test_listing_and_json_are_plain_data(finished) -> None:
    rm, root = finished
    items = list_incidents(root)
    assert len(items) == 1
    json.dumps(read_incident(root, items[0].incident_id))
    assert np.isfinite(load_recording(root, items[0].incident_id)["telemetry"]).all()


def test_changed_controls_give_different(finished, tmp_path) -> None:
    """Replay must be able to fail: altering recorded controls moves the robot, and the comparator reports Different."""
    rm, root = finished
    iid = rm.snapshot()["incident_ids"][0]
    import shutil
    copy = tmp_path / "copy2"
    shutil.copytree(root / iid, copy)
    with np.load(copy / "recording.npz") as z:
        arrays = {k: z[k] for k in z.files}
    arrays["controls"][100:300] += 1.0
    np.savez_compressed(copy / "recording.npz", **arrays)
    res = run_replay(copy)
    assert res["result"] == ComparisonResult.DIFFERENT.value, res
    assert res["exceeding"]


def test_worker_killed_during_capture_saves_partial_incident_that_still_replays(tmp_path) -> None:
    import time
    root = tmp_path / "inc_crash"
    rm = RunManager(root)
    ok, why = rm.start("incident", speed=5.0)
    assert ok, why
    deadline = time.time() + 60
    while time.time() < deadline and not rm.snapshot()["capturing"]:
        time.sleep(0.05)
    assert rm.snapshot()["capturing"], "capture never opened"
    time.sleep(0.3)
    rm._proc.kill()          # the worker dies without sending WORKER_EXIT
    assert rm.wait(60)
    snap = rm.snapshot()
    assert snap["status"] == SimulationStatus.FAILED.value
    assert len(snap["incident_ids"]) == 1
    meta = read_incident(root, snap["incident_ids"][0])
    assert meta["capture_status"] == "Partial"
    assert any("worker ended unexpectedly" in m for m in meta["missing_items"])
    assert meta["post_event_window_actual_s"] < meta["post_event_window_nominal_s"]
    assert meta["replay_availability"] == "Available"      # evidence received is gap-free up to the last step
    res = run_replay(root / snap["incident_ids"][0])
    assert res["result"] == ComparisonResult.MATCHED.value, res
