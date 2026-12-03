"""Detector_A: possible robot stall.

Observed condition only: the controller commands forward motion above a threshold while the
measured planar speed stays below a threshold for the configured duration. The detector does not
determine a cause. Possible causes (examples only): blocked route, insufficient torque,
controller behaviour, model configuration.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from typing import Any, Mapping

from navtrace.core.types import Severity, TriggerRecord

DETECTOR_ID = "Detector_A"
MESSAGE = "Possible robot stall"
EXPLANATION = ("Observed: commanded speed stayed above the command threshold while measured speed stayed below the "
               "movement threshold. The cause is not determined. Examples of possible causes: a blocked route, "
               "insufficient torque, controller behaviour, model configuration.")


@dataclass
class StallDetector:
    command_speed_threshold: float = 0.05
    movement_threshold: float = 0.02
    duration_s: float = 2.0
    recovery_hold_s: float = 2.0
    # Measured speed is averaged over this many seconds before it is compared with the movement threshold,
    # so contact jitter cannot reset the timer. 0 compares each sample on its own.
    smoothing_s: float = 0.3
    severity: Severity = Severity.CRITICAL
    capture_enabled: bool = True
    enabled: bool = True
    _since: float | None = None
    _triggered: bool = False
    _clear_since: float | None = None
    _samples: deque = field(default_factory=deque, repr=False)

    @staticmethod
    def from_config(cfg: Mapping[str, Any]) -> "StallDetector":
        return StallDetector(
            command_speed_threshold=float(cfg.get("command_speed_threshold_m_s", 0.05)),
            movement_threshold=float(cfg.get("movement_threshold_m_s", 0.02)),
            duration_s=float(cfg.get("duration_s", 2.0)),
            smoothing_s=float(cfg.get("smoothing_s", 0.3)),
            severity=Severity(cfg.get("severity", "Critical")),
            capture_enabled=bool(cfg.get("capture_enabled", True)),
            enabled=bool(cfg.get("enabled", True)),
        )

    def condition(self, cmd_speed: float, measured_speed: float) -> bool:
        return abs(cmd_speed) > self.command_speed_threshold and measured_speed < self.movement_threshold

    def _smoothed(self, sim_time: float, measured_speed: float) -> float:
        """Mean measured speed over the last `smoothing_s` seconds, including this sample."""
        if self.smoothing_s <= 0.0:
            return measured_speed
        self._samples.append((sim_time, measured_speed))
        while self._samples and sim_time - self._samples[0][0] > self.smoothing_s:
            self._samples.popleft()
        return sum(v for _, v in self._samples) / len(self._samples)

    def update(self, sim_time: float, step: int, cmd_speed: float, measured_speed: float) -> TriggerRecord | None:
        """Feed one telemetry row. Returns a TriggerRecord on the row where the condition has held for `duration_s`."""
        if not self.enabled:
            return None
        if self.condition(cmd_speed, self._smoothed(sim_time, measured_speed)):
            self._clear_since = None
            if self._since is None:
                self._since = sim_time
            if not self._triggered and sim_time - self._since >= self.duration_s:
                self._triggered = True
                return TriggerRecord(
                    DETECTOR_ID,
                    {"command_speed_m_s": self.command_speed_threshold, "movement_m_s": self.movement_threshold},
                    self.duration_s, self.severity, sim_time, step)
            return None
        self._since = None
        if self._triggered:
            if self._clear_since is None:
                self._clear_since = sim_time
            if sim_time - self._clear_since >= self.recovery_hold_s:
                self._triggered = False
                self._clear_since = None
        return None
