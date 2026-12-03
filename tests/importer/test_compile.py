"""Task 9.9: compilation and readable compile errors (Requirements 9.1 to 9.4)."""
from __future__ import annotations

import hashlib
import os
from pathlib import Path

import mujoco
import pytest

from navtrace.importer import compile as comp
from navtrace.importer.compile import compile_model, translate_error

GOOD = "<mujoco><worldbody><body name='b'><freejoint/><geom size='1'/></body></worldbody></mujoco>"


def write(tmp_path: Path, name: str, text: str) -> Path:
    p = tmp_path / name
    p.write_text(text)
    return p


def snapshot(p: Path) -> tuple[str, int, int]:
    st = p.stat()
    return hashlib.sha256(p.read_bytes()).hexdigest(), st.st_mode, st.st_mtime_ns


def test_compiles_mjcf_fixture_with_counts(mjcf_proj: Path) -> None:
    r = compile_model(mjcf_proj / "robot.xml")
    assert r.ok and r.model is not None and r.issue is None
    assert r.counts is not None
    assert r.counts.actuators == 2 and r.counts.joints >= 2 and r.counts.bodies >= 3
    assert r.counts.bodies == r.model.nbody - 1  # the world body is not counted


def test_compiles_urdf_fixture_with_zero_actuators(urdf_proj: Path) -> None:
    r = compile_model(urdf_proj / "robot.urdf")
    assert r.ok and r.counts is not None
    assert r.counts.actuators == 0  # MuJoCo ignores URDF transmissions
    assert r.counts.meshes == 1


@pytest.mark.parametrize(
    ("name", "text", "code", "element", "line"),
    [
        ("a.xml", "<mujoco>\n<worldbody>\n<geom type='sphere' size='1' bogus='3'/>\n</worldbody>\n</mujoco>",
         "compile_unknown_attribute", "geom", 3),
        ("b.xml", "<mujoco>\n<worldbody>\n<gem/>\n</worldbody>\n</mujoco>", "compile_unknown_element", "gem", 3),
        ("c.xml", "<mujoco><worldbody>", "compile_xml_syntax", None, 1),
        ("d.xml", "<mujoco><worldbody><geom size='abc'/></worldbody></mujoco>", "compile_bad_value", "geom", 1),
        ("e.xml", "<mujoco><worldbody><body name='b'><geom size='1'/></body><body name='b'><geom size='1'/></body>"
                  "</worldbody></mujoco>", "compile_duplicate_name", "body", 1),
        ("f.xml", "<mujoco><worldbody><body name='b'><geom size='1'/></body></worldbody>"
                  "<actuator><motor joint='zz'/></actuator></mujoco>", "compile_unknown_reference", None, 1),
        ("g.xml", "<mujoco><asset><mesh name='m' file='nope.stl'/></asset>"
                  "<worldbody><geom type='mesh' mesh='m'/></worldbody></mujoco>", "compile_asset_not_found", None, None),
        ("h.urdf", "<robot name='r'><link name='a'/><joint name='j' type='continuous'><parent link='a'/>"
                   "<child link='zz'/></joint></robot>", "compile_urdf_error", "joint", 1),
    ],
)
def test_compile_errors_are_readable(tmp_path: Path, name: str, text: str, code: str,
                                     element: str | None, line: int | None) -> None:
    p = write(tmp_path, name, text)
    r = compile_model(p)
    assert not r.ok and r.model is None and r.issue is not None
    i = r.issue
    assert i.code == code
    assert i.file == name and f"'{name}'" in i.reason  # names the file
    assert i.next_step and len(i.next_step) > 10  # a next step
    assert i.raw_message  # raw MuJoCo text kept as secondary detail
    assert i.trace is None  # a MuJoCo rejection is not an internal error
    assert i.element == element and i.line == line
    if element:
        assert f"<{element}>" in i.reason
    if line:
        assert f"line {line}" in i.reason
    # the readable reason is not just the raw message
    assert i.reason != i.raw_message and "Schema violation" not in i.reason and "XML Error" not in i.reason


def test_missing_file_is_data_not_exception(tmp_path: Path) -> None:
    r = compile_model(tmp_path / "gone.xml")
    assert not r.ok and r.issue is not None and r.issue.code == "compile_file_missing"
    assert "gone.xml" in r.issue.reason and r.issue.next_step


def test_internal_error_keeps_stack_trace_as_secondary(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    p = write(tmp_path, "m.xml", GOOD)

    def boom(*_a: object, **_k: object) -> None:
        raise RuntimeError("synthetic failure")

    monkeypatch.setattr(mujoco.MjSpec, "from_file", staticmethod(boom))
    r = compile_model(p)
    assert not r.ok and r.issue is not None
    i = r.issue
    assert i.code == "internal_error"
    assert "internal error" in i.reason and "Traceback" not in i.reason and "RuntimeError" not in i.reason
    assert i.trace is not None and "Traceback" in i.trace and "synthetic failure" in i.trace
    assert i.raw_message == "synthetic failure"


def test_internal_error_during_spec_compile(tmp_path: Path) -> None:
    class Bad:
        def compile(self) -> None:
            raise KeyError("oops")

    model, issue = comp.compile_spec(Bad(), "x.xml")
    assert model is None and issue is not None and issue.code == "internal_error" and issue.trace


def test_compile_does_not_modify_the_file(mjcf_proj: Path, urdf_proj: Path) -> None:
    for p in (mjcf_proj / "robot.xml", urdf_proj / "robot.urdf", urdf_proj / "urdf_assets" / "chassis_visual.stl"):
        os.utime(p, ns=(1_000_000_000_000_000_000, 1_000_000_000_000_000_000))
    paths = [mjcf_proj / "robot.xml", urdf_proj / "robot.urdf", urdf_proj / "urdf_assets" / "chassis_visual.stl"]
    before = [snapshot(p) for p in paths]
    assert compile_model(paths[0]).ok and compile_model(paths[1]).ok
    assert [snapshot(p) for p in paths] == before


def test_translate_error_without_location_still_readable() -> None:
    i = translate_error(ValueError("Error: something odd"), "m.xml")
    assert i.code == "compile_failed" and "m.xml" in i.reason and i.line is None and i.next_step


def test_issue_converts_to_validation_data(tmp_path: Path) -> None:
    r = compile_model(write(tmp_path, "c.xml", "<mujoco><worldbody>"))
    assert r.issue is not None
    data = r.issue.to_import_issue()
    assert (data.code, data.field, data.path) == ("compile_xml_syntax", "compile", "c.xml")
    assert "Next step" in data.reason and data.detail
    assert set(r.issue.to_dict()) >= {"code", "reason", "file", "next_step", "element", "line", "raw_message", "trace"}


def test_urdf_keeps_static_base_link_for_inspection(urdf_proj: Path) -> None:
    r = compile_model(urdf_proj / "robot.urdf")
    assert r.ok
    names = {mujoco.mj_id2name(r.model, mujoco.mjtObj.mjOBJ_BODY, i) for i in range(r.model.nbody)}
    assert {"base_link", "left_wheel", "right_wheel", "caster"} <= names
