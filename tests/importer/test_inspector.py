"""Task 9.10: Model_Inspector (Requirements 11.1 to 11.4, 33.10)."""
from __future__ import annotations

import json
from pathlib import Path

import pytest

from navtrace.importer.compile import compile_model
from navtrace.importer.inspector import inspect_model

BANNED = ("sandboxed", "isolated", "secure")


def summary_of(path: Path, fmt: str):
    r = compile_model(path)
    assert r.ok, r.issue
    return inspect_model(r.model, fmt)


def mjcf_full(tmp_path: Path, world: str, extra: str = "") -> Path:
    p = tmp_path / "m.xml"
    p.write_text(f"<mujoco><worldbody>{world}</worldbody>{extra}</mujoco>")
    return p


def test_lists_elements_by_name_and_type(mjcf_proj: Path) -> None:
    s = summary_of(mjcf_proj / "robot.xml", "MJCF")
    assert {b.name for b in s.bodies} == {"base", "left_wheel", "right_wheel"}
    assert {(j.name, j.type) for j in s.joints} == {
        ("base_free", "free"), ("left_wheel_joint", "hinge"), ("right_wheel_joint", "hinge")}
    assert [(a.name, a.transmission, a.target) for a in s.actuators] == [
        ("left_wheel_motor", "joint", "left_wheel_joint"), ("right_wheel_motor", "joint", "right_wheel_joint")]
    parents = {b.name: b.parent for b in s.bodies}
    assert parents == {"base": "world", "left_wheel": "base", "right_wheel": "base"}


def test_mjcf_candidates_are_hinges_with_actuators_and_need_confirmation(mjcf_proj: Path) -> None:
    s = summary_of(mjcf_proj / "robot.xml", "MJCF")
    assert [c.joint for c in s.wheel_candidates] == ["left_wheel_joint", "right_wheel_joint"]
    assert all(c.has_actuator and c.requires_confirmation and "confirm" in c.note.lower()
               for c in s.wheel_candidates)
    assert {c.joint: c.side_hint for c in s.wheel_candidates} == {
        "left_wheel_joint": "left", "right_wheel_joint": "right"}
    assert s.suggested_pair == ("left_wheel_joint", "right_wheel_joint")
    assert s.differential_drive.status == "needs_confirmation"
    assert s.differential_drive.offered is False  # only a passed gate offers it
    assert "differential_drive" not in s.profiles_offered
    assert s.profiles_offered == ("passive", "actuator_test")


def test_urdf_without_actuators_suggests_hinges_for_the_actuator_workflow(urdf_proj: Path) -> None:
    s = summary_of(urdf_proj / "robot.urdf", "URDF")
    assert s.actuators == ()
    assert [c.joint for c in s.wheel_candidates] == ["left_wheel_joint", "right_wheel_joint"]
    assert not any(c.has_actuator for c in s.wheel_candidates)
    assert s.differential_drive.status == "needs_confirmation" and not s.differential_drive.offered
    text = " ".join(s.differential_drive.reasons)
    assert "two driven wheels about the base y axis" in text and "in-memory" in text
    assert s.profiles_offered == ("passive",)  # nothing to test without actuators
    assert {c.joint: c.side_hint for c in s.wheel_candidates} == {
        "left_wheel_joint": "left", "right_wheel_joint": "right"}
    assert s.suggested_pair == ("left_wheel_joint", "right_wheel_joint")  # a suggestion only


def test_urdf_fixed_joint_is_not_a_candidate(urdf_proj: Path) -> None:
    s = summary_of(urdf_proj / "robot.urdf", "URDF")
    assert "caster_joint" not in [c.joint for c in s.wheel_candidates]


def test_no_candidate_pair_reports_unavailable_and_offers_other_profiles(tmp_path: Path) -> None:
    p = mjcf_full(
        tmp_path,
        "<body name='b'><freejoint/><geom size='.1'/></body>",
    )
    s = summary_of(p, "MJCF")
    assert s.wheel_candidates == () and s.suggested_pair is None
    assert s.differential_drive.status == "unavailable" and s.differential_drive.reasons
    assert s.profiles_offered == ("passive",)  # no actuators, so no actuator test


def test_unavailable_with_actuators_offers_actuator_test_and_passive(tmp_path: Path) -> None:
    p = mjcf_full(
        tmp_path,
        "<body name='b'><freejoint/><geom size='.1'/><body name='arm'><joint name='j' type='hinge'/>"
        "<geom size='.05'/></body></body>",
        "<actuator><motor name='m' joint='j'/></actuator>",
    )
    s = summary_of(p, "MJCF")
    assert [c.joint for c in s.wheel_candidates] == ["j"]  # one candidate is not a pair
    assert s.differential_drive.status == "unavailable"
    assert "two wheel joints are needed" in s.differential_drive.reasons[0]
    assert s.profiles_offered == ("passive", "actuator_test")
    assert s.suggested_pair is None


def test_hinge_without_actuator_is_not_an_mjcf_candidate(tmp_path: Path) -> None:
    p = mjcf_full(
        tmp_path,
        "<body name='b'><freejoint/><geom size='.1'/>"
        "<body name='w1'><joint name='j1' type='hinge'/><geom size='.05'/></body>"
        "<body name='w2'><joint name='j2' type='hinge'/><geom size='.05'/></body></body>",
    )
    s = summary_of(p, "MJCF")
    assert s.wheel_candidates == () and s.differential_drive.status == "unavailable"


def test_slide_and_free_joints_with_actuators_are_not_candidates(tmp_path: Path) -> None:
    p = mjcf_full(
        tmp_path,
        "<body name='b'><joint name='fj' type='free'/><geom size='.1'/>"
        "<body name='s'><joint name='sj' type='slide' axis='1 0 0'/><geom size='.05'/></body></body>",
        "<actuator><motor name='m1' joint='sj'/></actuator>",
    )
    s = summary_of(p, "MJCF")
    assert s.wheel_candidates == ()


def test_side_hint_absent_when_axis_not_lateral(tmp_path: Path) -> None:
    p = mjcf_full(
        tmp_path,
        "<body name='b'><freejoint/><geom size='.1'/>"
        "<body name='w1' pos='0 .1 0'><joint name='j1' type='hinge' axis='1 0 0'/><geom size='.05'/></body>"
        "<body name='w2' pos='0 -.1 0'><joint name='j2' type='hinge' axis='1 0 0'/><geom size='.05'/></body></body>",
        "<actuator><motor joint='j1'/><motor joint='j2'/></actuator>",
    )
    s = summary_of(p, "MJCF")
    assert [c.side_hint for c in s.wheel_candidates] == [None, None]
    assert s.suggested_pair is None  # nothing to suggest; the developer chooses
    assert s.differential_drive.status == "needs_confirmation"


def test_sensors_and_unnamed_elements_are_listed(tmp_path: Path) -> None:
    p = mjcf_full(
        tmp_path,
        "<body name='b'><freejoint/><geom size='.1'/><body><joint type='hinge'/><geom size='.05'/></body></body>",
        "<sensor><framepos objtype='body' objname='b' name='pos'/></sensor>",
    )
    s = summary_of(p, "MJCF")
    assert [(x.name, x.type) for x in s.sensors] == [("pos", "framepos")]
    assert any(b.name.startswith("<unnamed body") for b in s.bodies)
    assert any(j.name.startswith("<unnamed joint") for j in s.joints)


def test_base_body_candidates_are_top_level_free_bodies_first(tmp_path: Path) -> None:
    p = mjcf_full(
        tmp_path,
        "<body name='fixed'><geom size='.5' mass='9'/></body>"
        "<body name='robot'><freejoint/><geom size='.1' mass='2'/><body name='c'><geom size='.1'/></body></body>",
    )
    s = summary_of(p, "MJCF")
    assert [(c.name, c.has_free_joint) for c in s.base_body_candidates] == [("robot", True), ("fixed", False)]
    assert all(c.requires_confirmation for c in s.base_body_candidates)


def test_urdf_base_candidate_is_the_root_link(urdf_proj: Path) -> None:
    s = summary_of(urdf_proj / "robot.urdf", "URDF")
    assert [c.name for c in s.base_body_candidates] == ["base_link"]
    assert s.base_body_candidates[0].has_free_joint is False


def test_summary_is_json_data_and_avoids_banned_words(mjcf_proj: Path, urdf_proj: Path) -> None:
    for path, fmt in ((mjcf_proj / "robot.xml", "MJCF"), (urdf_proj / "robot.urdf", "URDF")):
        text = json.dumps(summary_of(path, fmt).to_dict()).lower()
        assert not any(w in text for w in BANNED)


@pytest.mark.parametrize("fmt", ["MJCF", "URDF"])
def test_inspector_does_not_claim_general_support(fmt: str, mjcf_proj: Path, urdf_proj: Path) -> None:
    path = mjcf_proj / "robot.xml" if fmt == "MJCF" else urdf_proj / "robot.urdf"
    s = summary_of(path, fmt)
    assert any("suggestions" in n for n in s.notes)
    assert any("does not identify every wheel layout" in n for n in s.notes)
