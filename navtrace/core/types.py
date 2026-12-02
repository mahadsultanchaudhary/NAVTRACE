"""Core enums and record types shared across NAVTRACE.

Step_Index convention: state k is after k steps; control row k is applied
at state k and produces state k+1; measurement row k is state k.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from enum import Enum
from types import MappingProxyType


class SimulationStatus(str, Enum):
    READY = "Ready"
    VALIDATING = "Validating"
    COMPILING = "Compiling"
    RUNNING = "Running"
    PAUSED = "Paused"
    CAPTURING_INCIDENT = "Capturing incident"
    COMPLETED = "Completed"
    TIMED_OUT = "Timed Out"
    FAILED = "Failed"
    TERMINATED = "Terminated"


class Severity(str, Enum):
    INFO = "Info"
    WARNING = "Warning"
    CRITICAL = "Critical"


class CaptureStatus(str, Enum):
    COMPLETE = "Complete"
    PARTIAL = "Partial"
    FAILED = "Failed"


class ReplayAvailability(str, Enum):
    AVAILABLE = "Available"
    UNAVAILABLE = "Unavailable"


class ComparisonResult(str, Enum):
    MATCHED = "Matched"
    DIFFERENT = "Different"
    ENVIRONMENT_DIFFERS = "Environment differs \u2014 comparison only"
    REPLAY_UNAVAILABLE = "Replay unavailable"


class ExecutionMode(str, Enum):
    REAL_TIME = "real-time"
    AS_FAST_AS_POSSIBLE = "as-fast-as-possible"


@dataclass(frozen=True)
class RunConfiguration:
    """Settings for one run."""

    project_id: str
    execution_mode: ExecutionMode = ExecutionMode.REAL_TIME
    max_duration_s: float | None = None
    max_steps: int | None = None
    initial_position: tuple[float, float, float] | None = None
    detector_profile: str = "default"
    pre_event_window_s: float = 20.0
    post_event_window_s: float = 10.0
    stop_on_critical: bool = False
    seed: int = 0


@dataclass(frozen=True)
class TelemetryRecord:
    """Measurements of state `step_index`."""

    step_index: int
    sim_time: float
    base_x: float
    base_y: float
    base_yaw: float
    lin_vel: float
    ang_vel: float
    joint_qpos: tuple[float, ...] = ()
    joint_qvel: tuple[float, ...] = ()
    contacts: int = 0


@dataclass(frozen=True)
class StateSnapshot:
    """Simulation_State vector captured at `step_index` (state after that many steps)."""

    step_index: int
    sim_time: float
    state: tuple[float, ...]


@dataclass(frozen=True)
class TriggerRecord:
    """One detector trigger or error event inside an incident."""

    detector_id: str
    threshold: Mapping[str, float]
    duration_s: float
    severity: Severity
    sim_time: float
    step_index: int

    def __post_init__(self) -> None:
        # Store a read-only copy so the record stays immutable.
        object.__setattr__(self, "threshold", MappingProxyType(dict(self.threshold)))
