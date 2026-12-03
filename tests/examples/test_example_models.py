import json
import math
import re
import shutil

import mujoco
import numpy as np
import pytest

from navtrace.core.hashing import sha256_file
from navtrace.examples import registry
from navtrace.examples.registry import EXAMPLES_DIR, list_examples, load_example_config, load_example_model

IDS = ["nominal", "robust", "incident"]
# Segment-to-obstacle clearance used for the static first-placement check (m).
# The robot's outer radius about its centre is about 0.2 m.
MIN_ROUTE_CLEARANCE_M = 0.25
FORBIDDEN_KEY_PARTS = ("sensing", "sensor", "planner", "planning", "path_plan", "lidar", "occupancy", "costmap", "obstacle_map", "avoid")


def _model(example_id):
    result = load_example_model(example_id)
    assert result.ok, result.issues
    return result


def _config(example_id):
    result = load_example_config(example_id)
    assert result.ok, result.issues
    return result.config


def _all_keys(value):
    if isinstance(value, dict):
        for k, v in value.items():
            yield k
            yield from _all_keys(v)
    elif isinstance(value, list):
        for v in value:
            yield from _all_keys(v)


def _robot_and_obstacle_geoms(model):
    base = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base")
    robot, obstacles, others = [], [], []
    for g in range(model.ngeom):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g)
        body = model.geom_bodyid[g]
        in_robot = False
        b = body
        while b != 0:
            if b == base:
                in_robot = True
            b = model.body_parentid[b]
        if in_robot:
            robot.append(g)
        elif name.startswith("obstacle_"):
            obstacles.append(g)
        else:
            others.append(name)
    return robot, obstacles, others


# --- listing ---------------------------------------------------------------


def test_exactly_three_examples_listed():
    assert [e.example_id for e in list_examples()] == IDS
    assert len(registry._EXAMPLES) == 3


def test_example_directory_holds_exactly_three_scenes_and_configs():
    xml = sorted(p.name for p in EXAMPLES_DIR.glob("*.xml"))
    js = sorted(p.name for p in EXAMPLES_DIR.glob("*.json"))
    assert xml == ["diffdrive_robot.xml", "incident.xml", "nominal.xml", "robust.xml"]
    assert js == ["incident.json", "nominal.json", "robust.json"]


def test_unknown_example_is_reported_as_data():
    assert not load_example_model("nope").ok
    assert not load_example_config("nope").ok


# --- compile and identity --------------------------------------------------


@pytest.mark.parametrize("example_id", IDS)
def test_example_compiles_with_identity(example_id):
    result = _model(example_id)
    info = next(e for e in list_examples() if e.example_id == example_id)
    assert result.identity.model_hash == sha256_file(EXAMPLES_DIR / info.model_file)
    assert dict(result.identity.asset_hashes) == {"diffdrive_robot.xml": sha256_file(EXAMPLES_DIR / "diffdrive_robot.xml")}
    assert result.identity.mujoco_version == mujoco.__version__
    assert result.model.nu == 2
    assert result.model.nmocap == 0  # only ctrl is applied by the examples; no mocap input to record


# --- collision -------------------------------------------------------------


@pytest.mark.parametrize("example_id", IDS)
def test_every_robot_obstacle_geom_pair_can_collide(example_id):
    model = _model(example_id).model
    robot, obstacles, others = _robot_and_obstacle_geoms(model)
    assert robot and obstacles
    assert others == ["floor"]  # every geom is the robot, the floor or an obstacle_* geom
    assert model.nexclude == 0
    assert model.npair == 0
    assert not (model.opt.disableflags & mujoco.mjtDisableBit.mjDSBL_CONTACT)
    for r in robot:
        for o in obstacles:
            assert (model.geom_contype[r] & model.geom_conaffinity[o]) or (model.geom_contype[o] & model.geom_conaffinity[r]), (
                mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, r),
                mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, o),
            )


@pytest.mark.parametrize("example_id", IDS)
def test_robot_placed_inside_each_obstacle_produces_robot_obstacle_contact(example_id):
    model = _model(example_id).model
    robot, obstacles, _ = _robot_and_obstacle_geoms(model)
    data = mujoco.MjData(model)
    for o in obstacles:
        mujoco.mj_resetData(model, data)
        data.qpos[0:2] = model.geom_pos[o][0:2]
        mujoco.mj_forward(model, data)
        pairs = {(int(c.geom1), int(c.geom2)) for c in data.contact}
        assert any((o, r) in pairs or (r, o) in pairs for r in robot), mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, o)


# --- configuration ---------------------------------------------------------


@pytest.mark.parametrize("example_id", IDS)
def test_config_declares_seed_or_no_randomness(example_id):
    config = _config(example_id)
    declared_none = config["randomness"].get("mode") == "none"
    seed = config["run_configuration"].get("seed")
    assert declared_none or isinstance(seed, int)
    assert isinstance(seed, int) and not isinstance(seed, bool)


@pytest.mark.parametrize("example_id", IDS)
def test_config_matches_model(example_id):
    config = _config(example_id)
    model = _model(example_id).model
    robot = config["robot"]
    for kind, name in (
        (mujoco.mjtObj.mjOBJ_BODY, robot["base_body"]),
        (mujoco.mjtObj.mjOBJ_JOINT, robot["left_wheel_joint"]),
        (mujoco.mjtObj.mjOBJ_JOINT, robot["right_wheel_joint"]),
        (mujoco.mjtObj.mjOBJ_ACTUATOR, robot["left_actuator"]),
        (mujoco.mjtObj.mjOBJ_ACTUATOR, robot["right_actuator"]),
    ):
        assert mujoco.mj_name2id(model, kind, name) >= 0, name
    left = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "left_wheel_geom")
    right = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "right_wheel_geom")
    assert math.isclose(robot["wheel_radius_m"], model.geom_size[left][0])
    separation = abs(model.body_pos[model.geom_bodyid[left]][1] - model.body_pos[model.geom_bodyid[right]][1])
    assert math.isclose(robot["wheel_separation_m"], separation)
    profile = config["control_profile"]
    assert profile["kind"] == "differential_drive"
    limit = profile["config"]["max_wheel_speed_rad_s"]
    assert np.allclose(model.actuator_ctrlrange, [[-limit, limit]] * 2)
    assert profile["config"]["max_linear_speed_m_s"] <= limit * robot["wheel_radius_m"]
    rc = config["run_configuration"]
    assert rc["max_duration_s"] or rc["max_steps"]
    assert config["expected_outcome"]["summary"]


@pytest.mark.parametrize("example_id", IDS)
def test_no_obstacle_sensing_or_planning_setting_in_any_config(example_id):
    for key in _all_keys(_config(example_id)):
        assert not any(part in key.lower() for part in FORBIDDEN_KEY_PARTS), key


def test_robust_config_has_hand_placed_waypoints():
    config = _config("robust")
    profile = config["control_profile"]["config"]
    waypoints = profile["waypoints_m"]
    assert profile["waypoints_hand_placed"] is True
    assert len(waypoints) >= 4
    assert all(len(w) == 2 and all(isinstance(c, (int, float)) for c in w) for w in waypoints)
    assert config["detector_profile"]["detector_b"]["threshold_n"] > 0
    assert config["expected_outcome"]["final_status"] == "Completed"
    assert config["expected_outcome"]["incident_count"] == 0


def test_nominal_expected_outcome():
    outcome = _config("nominal")["expected_outcome"]
    assert (outcome["final_status"], outcome["incident_count"], outcome["detectors_triggered"]) == ("Completed", 0, [])


def test_incident_detector_profile_has_detector_a_critical():
    config = _config("incident")
    a = config["detector_profile"]["detector_a"]
    assert a["enabled"] is True and a["severity"] == "Critical" and a["capture_enabled"] is True
    assert config["expected_outcome"]["detectors_triggered"] == ["Detector_A"]
    assert config["expected_outcome"]["incident_count"] == 1


# --- static first-placement geometry --------------------------------------


def _segment_box_distance(p, q, box_min, box_max, samples=400):
    pts = np.linspace(p, q, samples)
    clamped = np.clip(pts, box_min, box_max)
    return float(np.min(np.linalg.norm(pts - clamped, axis=1)))


@pytest.mark.parametrize("example_id", ["nominal", "robust"])
def test_route_keeps_clearance_from_obstacles(example_id):
    """Static check of the first placement only. It is not an outcome test."""
    config = _config(example_id)
    model = _model(example_id).model
    _, obstacles, _ = _robot_and_obstacle_geoms(model)
    route = [np.array(config["robot"]["initial_position_m"], float)] + [np.array(w, float) for w in config["control_profile"]["config"]["waypoints_m"]]
    for o in obstacles:
        center = model.geom_pos[o][:2]
        half = model.geom_size[o][:2]
        if model.geom_type[o] == mujoco.mjtGeom.mjGEOM_CYLINDER:
            half = np.array([half[0], half[0]])
        for p, q in zip(route, route[1:]):
            d = _segment_box_distance(p, q, center - half, center + half)
            assert d >= MIN_ROUTE_CLEARANCE_M, (example_id, mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, o), d)


def test_incident_corridor_is_blocked_on_the_route():
    config = _config("incident")
    model = _model("incident").model
    barrier = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "obstacle_blockage")
    left = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "obstacle_corridor_wall_left")
    right = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "obstacle_corridor_wall_right")
    # The barrier spans the corridor between the inner faces of both walls.
    inner_left = model.geom_pos[left][1] - model.geom_size[left][1]
    inner_right = model.geom_pos[right][1] + model.geom_size[right][1]
    assert model.geom_pos[barrier][1] + model.geom_size[barrier][1] >= inner_left
    assert model.geom_pos[barrier][1] - model.geom_size[barrier][1] <= inner_right
    # The route's final waypoint lies beyond the barrier along the corridor.
    goal_x = config["control_profile"]["config"]["waypoints_m"][-1][0]
    assert goal_x > model.geom_pos[barrier][0] + model.geom_size[barrier][0]


# --- files and wording -----------------------------------------------------


def test_example_files_carry_no_version_number_or_banned_wording():
    for path in EXAMPLES_DIR.iterdir():
        if path.suffix not in {".xml", ".json"}:
            continue
        text = path.read_text(encoding="utf-8")
        assert "mujoco_version" not in text, path.name
        assert not re.search(r"\b\d+\.\d+\.\d+\b", text), path.name
        for banned in ("sandbox", "isolated", "secure", "root cause"):
            assert banned not in text.lower(), (path.name, banned)


# --- registry config validation (temporary copy, real examples untouched) --


def _copy(tmp_path):
    dest = tmp_path / "examples"
    shutil.copytree(EXAMPLES_DIR, dest, ignore=shutil.ignore_patterns("__pycache__", "*.py"))
    return dest


def test_registry_reports_missing_field(tmp_path):
    d = _copy(tmp_path)
    cfg = json.loads((d / "nominal.json").read_text())
    del cfg["randomness"]
    (d / "nominal.json").write_text(json.dumps(cfg))
    result = load_example_config("nominal", d)
    assert not result.ok and result.issues[0].code == "config_missing_field"


def test_registry_reports_mismatch_and_bad_json(tmp_path):
    d = _copy(tmp_path)
    cfg = json.loads((d / "robust.json").read_text())
    cfg["example_id"] = "nominal"
    (d / "robust.json").write_text(json.dumps(cfg))
    assert [i.code for i in load_example_config("robust", d).issues] == ["config_mismatch"]
    (d / "incident.json").write_text("{not json")
    assert load_example_config("incident", d).issues[0].code == "config_unreadable"


def test_registry_loads_model_from_given_directory(tmp_path):
    d = _copy(tmp_path)
    assert load_example_model("nominal", d).ok
    (d / "diffdrive_robot.xml").unlink()
    assert load_example_model("nominal", d).issues[0].code == "file_missing"


# --- headless outcome (contacts with obstacle geoms) -------------------------


def _run_headless(example_id):
    """Run an example without the app. Returns (follower_complete, sim_time, per-obstacle contact stats, final xy)."""
    from navtrace.control.diff_drive import DiffDriveConfig
    from navtrace.sim.session import SimSession

    config = _config(example_id)
    profile = DiffDriveConfig.from_example(config["control_profile"]["config"], config["robot"])
    session = SimSession.open(EXAMPLES_DIR / config["model_file"], config["robot"], profile)
    model, data = session.model, session.data
    limit = float(config["run_configuration"]["max_duration_s"])
    stats = {}
    force = np.zeros(6)
    while session.sim_time < limit and not session.follower.complete:
        session.step(session.compute_ctrl())
        for i in range(data.ncon):
            contact = data.contact[i]
            for g in (int(contact.geom1), int(contact.geom2)):
                name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g)
                if name and name.startswith("obstacle_"):
                    mujoco.mj_contactForce(model, data, i, force)
                    entry = stats.setdefault(name, {"steps": 0, "first_s": session.sim_time, "peak_n": 0.0})
                    entry["steps"] += 1
                    entry["peak_n"] = max(entry["peak_n"], abs(float(force[0])))
    return session.follower.complete, session.sim_time, stats, data.qpos[:2].copy()


def test_nominal_headless_run_completes_with_zero_obstacle_contacts():
    complete, _, stats, _ = _run_headless("nominal")
    assert complete
    assert stats == {}


def test_robust_headless_run_completes_with_no_significant_contact():
    complete, _, stats, _ = _run_headless("robust")
    threshold = _config("robust")["detector_profile"]["detector_b"]["threshold_n"]
    assert complete
    assert all(s["peak_n"] < 0.25 * threshold for s in stats.values())
    assert stats == {}  # the hand-placed waypoints keep the route clear of every obstacle


def test_incident_headless_run_is_stopped_by_the_barrier():
    complete, _, stats, xy = _run_headless("incident")
    assert not complete  # the goal lies behind the barrier
    assert set(stats) == {"obstacle_blockage"}
    assert stats["obstacle_blockage"]["steps"] > 100
    assert 2.5 < xy[0] < 2.9 and abs(xy[1]) < 0.3
