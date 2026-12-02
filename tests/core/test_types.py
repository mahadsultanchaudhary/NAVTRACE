import dataclasses
import pathlib

import pytest

from navtrace.core.types import (
    CaptureStatus,
    ComparisonResult,
    ReplayAvailability,
    RunConfiguration,
    Severity,
    SimulationStatus,
    StateSnapshot,
    TelemetryRecord,
    TriggerRecord,
)


def test_ten_simulation_statuses():
    assert [s.value for s in SimulationStatus] == [
        "Ready", "Validating", "Compiling", "Running", "Paused",
        "Capturing incident", "Completed", "Timed Out", "Failed", "Terminated",
    ]


def test_other_enums():
    assert [s.value for s in Severity] == ["Info", "Warning", "Critical"]
    assert [s.value for s in CaptureStatus] == ["Complete", "Partial", "Failed"]
    assert [s.value for s in ReplayAvailability] == ["Available", "Unavailable"]


def test_four_comparison_results():
    assert [c.value for c in ComparisonResult] == [
        "Matched", "Different", "Environment differs \u2014 comparison only",
        "Replay unavailable",
    ]


def test_dataclasses_construct_and_are_frozen():
    cfg = RunConfiguration(project_id="p")
    tel = TelemetryRecord(0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    snap = StateSnapshot(5, 0.01, (1.0, 2.0))
    trig = TriggerRecord("A", {"command": 0.05}, 2.0, Severity.CRITICAL, 12.34, 6170)
    assert trig.step_index == 6170 and trig.severity is Severity.CRITICAL
    for obj, field in ((cfg, "seed"), (tel, "step_index"), (snap, "state"), (trig, "duration_s")):
        with pytest.raises(dataclasses.FrozenInstanceError):
            setattr(obj, field, 1)


def test_core_has_no_mujoco_import():
    core_dir = pathlib.Path(__file__).resolve().parents[2] / "navtrace" / "core"
    files = list(core_dir.glob("*.py"))
    assert files
    for path in files:
        assert "mujoco" not in path.read_text().replace("MuJoCo", "")


def test_trigger_threshold_is_read_only_copy():
    src = {"command": 0.05}
    trig = TriggerRecord("A", src, 2.0, Severity.CRITICAL, 12.34, 6170)
    src["command"] = 9.0
    assert trig.threshold["command"] == 0.05
    with pytest.raises(TypeError):
        trig.threshold["command"] = 1.0  # type: ignore[index]
