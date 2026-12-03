"""Rolling buffer held in the main process: telemetry rows, checkpoints and every control row.

Retention rule: with nominal pre-event window P and current time t, keep everything from the latest
checkpoint with time <= t - P. While `hold_from_step` is set (a capture is open) nothing from that
step on is discarded. Pure logic, no MuJoCo.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


@dataclass
class Checkpoint:
    step: int
    sim_time: float
    state: np.ndarray


@dataclass
class RollingBuffer:
    pre_event_window_s: float = 20.0
    max_bytes: int = 100 * 1024 * 1024
    checkpoints: list[Checkpoint] = field(default_factory=list)
    telemetry: list[tuple[float, ...]] = field(default_factory=list)   # rows in MEASUREMENT_FIELDS order
    controls: list[np.ndarray] = field(default_factory=list)           # controls[i] is the row for step control_start + i
    control_start: int = 0
    hold_from_step: int | None = None
    last_time: float = 0.0

    def add_checkpoint(self, step: int, sim_time: float, state: np.ndarray) -> None:
        self.checkpoints.append(Checkpoint(step, sim_time, np.array(state, dtype=float)))
        self.last_time = max(self.last_time, sim_time)
        self._trim()

    def add_control(self, step: int, ctrl: np.ndarray) -> bool:
        """Append control row `step`. Returns False if it is not the next expected row (a Gap)."""
        expected = self.control_start + len(self.controls)
        if not self.controls:
            self.control_start = step
            expected = step
        if step != expected:
            return False
        self.controls.append(np.array(ctrl, dtype=float))
        return True

    def add_telemetry(self, row: tuple[float, ...]) -> None:
        self.telemetry.append(row)
        self.last_time = max(self.last_time, row[1])
        self._trim()

    def start_checkpoint_for(self, trigger_time: float) -> Checkpoint | None:
        """Latest checkpoint with time <= trigger_time - P, else the earliest one held."""
        cutoff = trigger_time - self.pre_event_window_s
        eligible = [c for c in self.checkpoints if c.sim_time <= cutoff + 1e-12]
        if eligible:
            return eligible[-1]
        return self.checkpoints[0] if self.checkpoints else None

    def _trim(self) -> None:
        if not self.checkpoints:
            return
        keep_step = self.start_checkpoint_for(self.last_time).step
        if self.hold_from_step is not None:
            keep_step = min(keep_step, self.hold_from_step)
        self.checkpoints = [c for c in self.checkpoints if c.step >= keep_step]
        drop = max(0, keep_step - self.control_start)
        if drop:
            del self.controls[:drop]
            self.control_start += drop
        t0 = self.checkpoints[0].sim_time
        i = 0
        while i < len(self.telemetry) and self.telemetry[i][1] < t0 - 1e-12:
            i += 1
        if i:
            del self.telemetry[:i]

    def approx_bytes(self) -> int:
        n = sum(c.state.nbytes for c in self.checkpoints)
        n += sum(c.nbytes for c in self.controls)
        n += 8 * sum(len(r) for r in self.telemetry)
        return n
