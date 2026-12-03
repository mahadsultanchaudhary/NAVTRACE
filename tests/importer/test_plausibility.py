"""Wheel radius and separation plausibility check (a warning, not a verification).

Evidence covers the tiny fixtures and small edited variants only.
"""
from __future__ import annotations

from pathlib import Path

import mujoco
import pytest

from navtrace.importer.plausibility import DEFAULT_TOLERANCE, check_plausibility, measure_wheel_radius
from tests.conftest import FIXTURE_MODELS

L, R, BASE = "left_wheel_joint", "right_wheel_joint", "base"
LEFT_GEOM = '<geom name="left_wheel_geom" type="cylinder" size="0.05 0.01" euler="1.5708 0 0" mass="0.1"/>'


def model_from(text: str):
    return mujoco.MjModel.from_xml_string(text)


@pytest.fixture()
def mjcf_text() -> str:
    return (FIXTURE_MODELS / "tiny_diffdrive.xml").read_text()


def check(text: str, radius: float = 0.05, sep: float = 0.24, tol: float = DEFAULT_TOLERANCE):
    return check_plausibility(model_from(text), L, R, BASE, radius, sep, tol)


def test_default_tolerance_is_25_percent_and_marked_pending() -> None:
    assert DEFAULT_TOLERANCE == 0.25
    assert "pending" in (Path(__file__).parents[2] / "navtrace/importer/plausibility.py").read_text().lower()


def test_matching_values_give_no_warning_and_report_what_was_measured(mjcf_text: str) -> None:
    r = check(mjcf_text)
    assert r.warnings == [] and r.notes == []
    assert r.measured["left_wheel_radius_m"] == pytest.approx(0.05) and r.measured["right_wheel_radius_m"] == pytest.approx(0.05)
    assert r.measured["wheel_separation_m"] == pytest.approx(0.24)


def test_radius_5_and_separation_6_warn_with_the_measured_values(mjcf_text: str) -> None:
    r = check(mjcf_text, 5.0, 6.0)
    assert sorted((w.field, w.side or "") for w in r.warnings) == [
        ("wheel_radius_m", "left"), ("wheel_radius_m", "right"), ("wheel_separation_m", "")]
    sep = next(w for w in r.warnings if w.field == "wheel_separation_m")
    assert sep.measured == pytest.approx(0.24) and sep.entered == 6.0
    assert "0.24" in sep.message and "6 m" in sep.message and "25%" in sep.message
    rad = next(w for w in r.warnings if w.field == "wheel_radius_m")
    assert "0.05" in rad.message and "5 m" in rad.message
    for w in r.warnings:
        assert "verified" not in w.message.lower() and "correct" not in w.message.lower()


@pytest.mark.parametrize("entered", [0.06, 0.04])  # 20 percent above and below the measured 0.05
def test_radius_tolerance_applies_in_both_directions(mjcf_text: str, entered: float) -> None:
    assert [w.field for w in check(mjcf_text, entered, 0.24, tol=0.19).warnings] == ["wheel_radius_m"] * 2
    assert check(mjcf_text, entered, 0.24, tol=0.21).warnings == []


@pytest.mark.parametrize("entered,warns", [(0.31, True), (0.29, False), (0.17, True), (0.19, False)])
def test_separation_tolerance_applies_in_both_directions(mjcf_text: str, entered: float, warns: bool) -> None:
    assert bool(check(mjcf_text, 0.05, entered).warnings) is warns


def test_tolerance_is_configurable_and_validated(mjcf_text: str) -> None:
    assert check(mjcf_text, 0.07, tol=0.5).warnings == []
    assert check(mjcf_text, 0.07, tol=0.25).warnings
    for bad in (0, -1, float("nan"), True, "0.25", 11):
        with pytest.raises(ValueError):
            check(mjcf_text, tol=bad)  # type: ignore[arg-type]


def test_only_the_wheel_that_differs_warns(mjcf_text: str) -> None:
    old = 'name="right_wheel_geom" type="cylinder" size="0.05 0.01"'
    assert old in mjcf_text
    r = check(mjcf_text.replace(old, 'name="right_wheel_geom" type="cylinder" size="0.10 0.01"'), 0.05)
    assert [(w.field, w.side) for w in r.warnings] == [("wheel_radius_m", "right")] and r.warnings[0].measured == pytest.approx(0.10)


@pytest.mark.parametrize("shape", ["sphere", "capsule"])
def test_sphere_and_capsule_radius_are_measured(mjcf_text: str, shape: str) -> None:
    assert LEFT_GEOM in mjcf_text
    r = check(mjcf_text.replace(LEFT_GEOM, LEFT_GEOM.replace("cylinder", shape)))
    assert r.measured["left_wheel_radius_m"] == pytest.approx(0.05) and r.warnings == []


def cannot_measure(text: str, new: str):
    assert LEFT_GEOM in text
    r = check(text.replace(LEFT_GEOM, new), 5.0, 0.24)  # an absurd radius: no warning without a measurement
    assert not any(w.field == "wheel_radius_m" and w.side == "left" for w in r.warnings)
    assert any("The left wheel radius could not be measured" in n for n in r.notes), r.notes
    assert any("did not compare" in n for n in r.notes)
    assert "left_wheel_radius_m" not in r.measured
    return r


def test_wheel_without_geometry_is_reported_not_warned(mjcf_text: str) -> None:
    r = cannot_measure(mjcf_text, '<inertial pos="0 0 0" mass="0.1" diaginertia="0.001 0.001 0.001"/>')
    assert "has no geometry" in r.notes[0]
    assert any(w.side == "right" for w in r.warnings), "the other wheel is still compared"


@pytest.mark.parametrize("shape", ['type="box" size="0.05 0.05 0.01"', 'type="ellipsoid" size="0.05 0.05 0.02"'])
def test_unusual_shape_is_reported_not_warned(mjcf_text: str, shape: str) -> None:
    r = cannot_measure(mjcf_text, f'<geom name="left_wheel_geom" {shape} mass="0.1"/>')
    assert "not a cylinder, sphere or capsule" in r.notes[0]


def test_a_wheel_body_with_an_extra_unusual_geom_is_not_measured(mjcf_text: str) -> None:
    cannot_measure(mjcf_text, LEFT_GEOM + '<geom name="hub" type="box" size="0.01 0.01 0.01" mass="0.01"/>')


def test_zero_separation_is_not_measured(mjcf_text: str) -> None:
    text = mjcf_text.replace('pos="0.05 -0.12 -0.01"', 'pos="0.05 0.12 -0.01"')
    r = check(text, 0.05, 6.0)
    assert not any(w.field == "wheel_separation_m" for w in r.warnings)
    assert any("separation could not be measured" in n for n in r.notes)


def test_urdf_fixture_is_measured_too() -> None:
    m = mujoco.MjModel.from_xml_path(str(FIXTURE_MODELS / "tiny_diffdrive.urdf"))
    jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, L)
    radius, _ = measure_wheel_radius(m, jid)
    assert radius is not None and radius > 0


# ------------------------------------------------------------------ readable size of the gap
def messages(text: str, radius: float, sep: float) -> dict[str, str]:
    return {f"{w.field}:{w.side}": w.message for w in check(text, radius, sep).warnings}


def test_large_gap_is_shown_as_times_larger_not_a_huge_percent(mjcf_text: str) -> None:
    m = messages(mjcf_text, 8.0, 6.0)
    assert "is about 160 times larger than the radius of the left wheel's cylinder geometry in the model (0.05 m)" in m["wheel_radius_m:left"]
    assert "is about 25 times larger than the distance between the two wheel joints along the base y axis in the model (0.24 m)" in m["wheel_separation_m:None"]
    for text in m.values():
        assert "%" in text and "this check allows" in text  # only the tolerance keeps a percent
        assert "15900%" not in text and "differs from" not in text and "2400%" not in text


def test_gap_of_exactly_100_percent_switches_to_times(mjcf_text: str) -> None:
    assert "is about 2 times larger" in messages(mjcf_text, 0.1, 0.24)["wheel_radius_m:left"]


@pytest.mark.parametrize("radius,expected", [(0.0635, "by 27%"), (0.09, "by 80%"), (0.099, "by 98%")])
def test_gap_under_100_percent_keeps_the_percent_form(mjcf_text: str, radius: float, expected: str) -> None:
    msg = messages(mjcf_text, radius, 0.24)["wheel_radius_m:left"]
    assert "differs from the radius of the left wheel" in msg and expected in msg and "times larger" not in msg


def test_a_value_far_below_the_model_uses_the_percent_form(mjcf_text: str) -> None:
    msg = messages(mjcf_text, 0.0005, 0.24)["wheel_radius_m:left"]
    assert "differs from" in msg and "by 99%" in msg and "times" not in msg


@pytest.mark.parametrize("radius,words", [(0.5, "about 10 times"), (5.0, "about 100 times"), (500.0, "about 10,000 times")])
def test_times_are_rounded_to_two_figures(mjcf_text: str, radius: float, words: str) -> None:
    assert words in messages(mjcf_text, radius, 0.24)["wheel_radius_m:left"]
