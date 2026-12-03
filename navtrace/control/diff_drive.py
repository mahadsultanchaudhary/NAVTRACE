"""Differential-drive control profile with a hand-waypoint follower.

Pure logic: no MuJoCo import. The follower reads the base pose and returns wheel
velocity targets. It has no obstacle sensing, no obstacle map and no path planning;
any avoidance comes only from the hand-placed waypoints in the configuration.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Mapping


def wrap_angle(a: float) -> float:
    """Wrap an angle into (-pi, pi]."""
    w = math.fmod(a + math.pi, 2.0 * math.pi)
    if w <= 0.0:
        w += 2.0 * math.pi
    return w - math.pi


@dataclass(frozen=True)
class DiffDriveConfig:
    waypoints_m: tuple[tuple[float, float], ...]
    max_linear_speed_m_s: float
    max_angular_speed_rad_s: float
    max_wheel_speed_rad_s: float
    goal_tolerance_m: float = 0.15
    dwell_period_s: float = 1.0
    wheel_radius_m: float = 0.05
    wheel_separation_m: float = 0.24

    @staticmethod
    def from_example(profile_config: Mapping[str, Any], robot: Mapping[str, Any]) -> "DiffDriveConfig":
        return DiffDriveConfig(
            waypoints_m=tuple((float(x), float(y)) for x, y in profile_config["waypoints_m"]),
            max_linear_speed_m_s=float(profile_config["max_linear_speed_m_s"]),
            max_angular_speed_rad_s=float(profile_config["max_angular_speed_rad_s"]),
            max_wheel_speed_rad_s=float(profile_config["max_wheel_speed_rad_s"]),
            goal_tolerance_m=float(profile_config.get("goal_tolerance_m", 0.15)),
            dwell_period_s=float(profile_config.get("dwell_period_s", 1.0)),
            wheel_radius_m=float(robot["wheel_radius_m"]),
            wheel_separation_m=float(robot["wheel_separation_m"]),
        )


def validate(cfg: DiffDriveConfig) -> list[str]:
    """Names of invalid fields. An empty list means the configuration can be used."""
    bad: list[str] = []
    if not cfg.waypoints_m:
        bad.append("waypoints_m")
    for name in ("max_linear_speed_m_s", "max_angular_speed_rad_s", "max_wheel_speed_rad_s",
                 "goal_tolerance_m", "wheel_radius_m", "wheel_separation_m"):
        v = getattr(cfg, name)
        if not (isinstance(v, float) and math.isfinite(v) and v > 0.0):
            bad.append(name)
    if not (math.isfinite(cfg.dwell_period_s) and cfg.dwell_period_s >= 0.0):
        bad.append("dwell_period_s")
    return bad


@dataclass
class WaypointFollower:
    cfg: DiffDriveConfig
    index: int = 0
    dwell_start_s: float | None = None
    complete: bool = False
    # Last commanded values, kept for telemetry (commanded forward speed in m/s).
    last_cmd_speed: float = field(default=0.0)

    def reset(self) -> None:
        self.index = 0
        self.dwell_start_s = None
        self.complete = False
        self.last_cmd_speed = 0.0

    def wheel_targets(self, x: float, y: float, yaw: float, sim_time: float) -> tuple[float, float]:
        """Return (left, right) wheel angular velocity targets in rad/s for the pose at `sim_time`."""
        c = self.cfg
        tx, ty = c.waypoints_m[self.index]
        dx, dy = tx - x, ty - y
        dist = math.hypot(dx, dy)
        last = self.index == len(c.waypoints_m) - 1
        if dist <= c.goal_tolerance_m:
            if not last:
                self.index += 1
                return self.wheel_targets(x, y, yaw, sim_time)
            if self.dwell_start_s is None:
                self.dwell_start_s = sim_time
            if sim_time - self.dwell_start_s >= c.dwell_period_s:
                self.complete = True
            self.last_cmd_speed = 0.0
            return 0.0, 0.0
        if last:
            self.dwell_start_s = None  # left the tolerance circle: the dwell timer restarts
        err = wrap_angle(math.atan2(dy, dx) - yaw)
        w = max(-c.max_angular_speed_rad_s, min(c.max_angular_speed_rad_s, 2.0 * err))
        v = min(c.max_linear_speed_m_s, 1.0 * dist) * max(0.0, math.cos(err))
        half = w * c.wheel_separation_m / 2.0
        left = (v - half) / c.wheel_radius_m
        right = (v + half) / c.wheel_radius_m
        m = c.max_wheel_speed_rad_s
        left = max(-m, min(m, left))
        right = max(-m, min(m, right))
        self.last_cmd_speed = c.wheel_radius_m * (left + right) / 2.0
        return left, right
