"""Run options for an imported project: validation as data, and resolving the managed model into a RunSource.

The browser sends a project id (text) and numbers. The server finds the managed copy (the derived MJCF for a
URDF, the managed MJCF otherwise). The original file is never opened. Files are compiled or copied as bytes;
nothing in them is executed. This is basic validation, not a safety guarantee.
"""
from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import mujoco

from navtrace.projects.manager import DERIVED_DIR, MODEL_DIR, Project, ProjectManager
from navtrace.sim.run_source import RunSource, incident_defaults

# Placeholder ranges (pending, configurable): they only stop absurd input, they are not physical limits.
MAX_WAYPOINTS = 50
MAX_COORDINATE_M = 1000.0
MAX_LINEAR_SPEED_M_S = 10.0
MAX_ANGULAR_SPEED_RAD_S = 20.0
MAX_DURATION_S = 3600.0
DEFAULT_DURATION_S = 30.0
DEFAULT_ANGULAR_SPEED = 1.5
DEFAULT_LINEAR_SPEED = 0.4
INITIAL_HEADING_NOTE = "The initial heading is 0 and the start position comes from the model."


def _issue(code: str, fld: str, reason: str) -> dict[str, str]:
    return {"code": code, "field": fld, "reason": reason}


def _num(v: Any) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def wheel_limits(project: Project) -> tuple[float, float, float] | None:
    """(radius, separation, max wheel speed rad/s) from the saved wheel setup, or None when not set up."""
    dm = project.derived_model
    lim = dm.get("actuator_limits") or {}
    try:
        lo, hi = float(lim["ctrl_min"]), float(lim["ctrl_max"])
        r, sep = float(dm["wheel_radius_m"]), float(dm["wheel_separation_m"])
    except (KeyError, TypeError, ValueError):
        return None
    top = min(-lo, hi)
    if not (top > 0 and r > 0 and sep > 0):
        return None
    return r, sep, top


def run_option_defaults(project: Project) -> dict[str, Any] | None:
    w = wheel_limits(project)
    if w is None:
        return None
    r, sep, top = w
    return {"waypoints": [[1.0, 0.0]], "max_linear_speed_m_s": round(min(DEFAULT_LINEAR_SPEED, 0.5 * top * r), 4),
            "max_angular_speed_rad_s": DEFAULT_ANGULAR_SPEED, "max_duration_s": DEFAULT_DURATION_S,
            "initial_heading_rad": 0.0, "wheel_radius_m": r, "wheel_separation_m": sep,
            "max_wheel_speed_rad_s": top, "note": INITIAL_HEADING_NOTE,
            "limits": {"max_waypoints": MAX_WAYPOINTS, "max_coordinate_m": MAX_COORDINATE_M,
                       "max_linear_speed_m_s": MAX_LINEAR_SPEED_M_S, "max_angular_speed_rad_s": MAX_ANGULAR_SPEED_RAD_S,
                       "max_duration_s": MAX_DURATION_S}}


def validate_run_options(body: Any, defaults: dict[str, Any]) -> tuple[dict[str, Any] | None, list[dict[str, str]]]:
    """Return (clean options, issues). Issues name the field. Missing speed and duration fields use the defaults."""
    issues: list[dict[str, str]] = []
    if not isinstance(body, dict):
        return None, [_issue("options_invalid", "options", "Run options must be an object.")]
    wps: list[tuple[float, float]] = []
    raw = body.get("waypoints")
    if not isinstance(raw, list) or not raw:
        issues.append(_issue("waypoints_missing", "waypoints", "Give at least one waypoint (x and y in metres)."))
    elif len(raw) > MAX_WAYPOINTS:
        issues.append(_issue("waypoints_too_many", "waypoints", f"At most {MAX_WAYPOINTS} waypoints are allowed."))
    else:
        for i, row in enumerate(raw):
            if isinstance(row, dict):
                xy = [row.get("x"), row.get("y")]
            elif isinstance(row, (list, tuple)) and len(row) == 2:
                xy = list(row)
            else:
                issues.append(_issue("waypoint_invalid", f"waypoints[{i}]", f"Waypoint {i + 1} must have an x and a y value."))
                continue
            ok = True
            for axis, v in zip(("x", "y"), xy):
                if not _num(v):
                    issues.append(_issue("waypoint_not_a_number", f"waypoints[{i}].{axis}", f"Waypoint {i + 1} {axis} must be a finite number."))
                    ok = False
                elif abs(v) > MAX_COORDINATE_M:
                    issues.append(_issue("waypoint_out_of_range", f"waypoints[{i}].{axis}", f"Waypoint {i + 1} {axis} must be within +/-{MAX_COORDINATE_M:g} m."))
                    ok = False
            if ok:
                wps.append((float(xy[0]), float(xy[1])))
    clean: dict[str, Any] = {"waypoints": wps}
    for key, hi in (("max_linear_speed_m_s", MAX_LINEAR_SPEED_M_S), ("max_angular_speed_rad_s", MAX_ANGULAR_SPEED_RAD_S),
                    ("max_duration_s", MAX_DURATION_S)):
        v = body.get(key, defaults[key])
        if not _num(v) or not 0 < v <= hi:
            issues.append(_issue(f"{key}_invalid", key, f"{key} must be a number above 0 and at most {hi:g}."))
        else:
            clean[key] = float(v)
    return (None, issues) if issues else (clean, [])


def _collect_files(project: Project, pdir: Path) -> tuple[dict[str, str], str] | None:
    """Incident-relative name -> absolute path for the model that gets compiled, and the main file's name."""
    dm = project.derived_model
    if dm.get("present") and dm.get("file"):
        root, prefix = pdir / DERIVED_DIR, DERIVED_DIR
        main = f"{DERIVED_DIR}/{dm['file']}"
    else:
        root, prefix = pdir / MODEL_DIR, MODEL_DIR
        main = str(project.source.get("main_model_file") or "")
    if not root.is_dir() or not main:
        return None
    real_root = root.resolve()
    files: dict[str, str] = {}
    for f in sorted(root.rglob("*")):
        if f.is_symlink() or not f.is_file() or real_root not in f.resolve().parents:
            continue
        files[f"{prefix}/{f.relative_to(root).as_posix()}"] = str(f)
    return (files, main) if main in files else None


def _actuator_for(model: mujoco.MjModel, joint_id: int) -> str | None:
    for a in range(model.nu):
        if int(model.actuator_trntype[a]) == int(mujoco.mjtTrn.mjTRN_JOINT) and int(model.actuator_trnid[a][0]) == joint_id:
            return mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, a)
    return None


def build_project_source(manager: ProjectManager, project_id: object, options: Any) -> tuple[RunSource | None, list[dict[str, str]]]:
    """Resolve a project id and run options to a RunSource, or return issues (field names and readable reasons)."""
    if not isinstance(project_id, str):
        return None, [_issue("project_id_invalid", "project_id", "Choose a project.")]
    opened = manager.reopen(project_id)
    if not opened.ok or opened.project is None:
        return None, [_issue(i.code, "project_id", i.reason) for i in opened.issues]
    project = opened.project
    if project.source.get("kind") != "import":
        return None, [_issue("not_imported", "project_id", "Only imported projects run from Run options. Built-in examples run from the example list.")]
    if "differential_drive" not in project.supported_features.get("control_profiles", []):
        return None, [_issue("wheel_setup_missing", "project_id", "Confirm the wheel setup first. Until then only the Passive profile is offered.")]
    if opened.integrity:
        return None, [_issue(i.code, "project_id", i.reason) for i in opened.integrity]
    defaults = run_option_defaults(project)
    if defaults is None:
        return None, [_issue("wheel_setup_missing", "project_id", "The saved wheel setup is incomplete. Confirm it again.")]
    clean, issues = validate_run_options(options, defaults)
    if clean is None:
        return None, issues
    collected = _collect_files(project, manager.project_dir(project_id))
    if collected is None:
        return None, [_issue("managed_model_missing", "project_id", "The managed model could not be found.")]
    files, main = collected
    model_path = manager.project_dir(project_id) / main
    try:
        model = mujoco.MjModel.from_xml_path(str(model_path))
    except Exception as exc:
        return None, [_issue("model_compile_failed", "project_id", f"The managed model did not compile: {exc}")]
    dm = project.derived_model
    base, left_j, right_j = dm.get("base_body"), dm.get("confirmed_left_joint"), dm.get("confirmed_right_joint")
    ids = {k: int(mujoco.mj_name2id(model, o, str(n))) if isinstance(n, str) else -1
           for k, o, n in (("base", mujoco.mjtObj.mjOBJ_BODY, base), ("left", mujoco.mjtObj.mjOBJ_JOINT, left_j),
                           ("right", mujoco.mjtObj.mjOBJ_JOINT, right_j))}
    for k, label in (("base", "base body"), ("left", "left wheel joint"), ("right", "right wheel joint")):
        if ids[k] < 0:
            return None, [_issue("wheel_setup_stale", k, f"The saved {label} is not in the model. Confirm the wheel setup again.")]
    bj = int(model.body_jntadr[ids["base"]])
    if bj < 0 or int(model.jnt_type[bj]) != int(mujoco.mjtJoint.mjJNT_FREE):
        return None, [_issue("base_not_free", "base_body", "The base body needs a free joint to move on the floor.")]
    left_a, right_a = _actuator_for(model, ids["left"]), _actuator_for(model, ids["right"])
    if left_a is None or right_a is None:
        return None, [_issue("wheel_actuator_missing", "wheel_setup", "Each wheel joint needs a velocity actuator in the model.")]
    radius, sep, top = wheel_limits(project)  # type: ignore[misc]
    signs = dm.get("wheel_signs") or {}
    det, rc = incident_defaults()
    robot = {"base_body": base, "left_wheel_joint": left_j, "right_wheel_joint": right_j, "left_actuator": left_a,
             "right_actuator": right_a, "wheel_radius_m": radius, "wheel_separation_m": sep,
             "left_sign": float(signs.get("left", 1.0)), "right_sign": float(signs.get("right", 1.0)),
             "initial_heading_rad": 0.0}
    profile = {"waypoints_m": [list(w) for w in clean["waypoints"]], "max_linear_speed_m_s": clean["max_linear_speed_m_s"],
               "max_angular_speed_rad_s": clean["max_angular_speed_rad_s"], "max_wheel_speed_rad_s": float(top),
               "goal_tolerance_m": 0.15, "dwell_period_s": 1.0}
    run_conf = {"execution_mode": "real-time", "max_duration_s": clean["max_duration_s"],
                "pre_event_window_s": float(rc["pre_event_window_s"]), "post_event_window_s": float(rc["post_event_window_s"]),
                "stop_on_critical": False, "seed": 0, "detector_profile": "incident"}
    return RunSource("project", project_id, project.name, str(model_path), main, files, robot, profile, run_conf, det,
                     draw_all_static_geoms=True), []
