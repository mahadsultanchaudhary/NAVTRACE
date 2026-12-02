"""Import safety example tests (Task 9.5, required, never skipped).

These exercise basic validation of imported files. Basic validation does not make a
hostile file safe; it rejects known-bad inputs with a readable reason and never runs them.
"""
from __future__ import annotations

import ctypes
import importlib
import importlib.util
import os
import runpy
import struct
import subprocess
from collections.abc import Callable
from pathlib import Path

import mujoco
import pytest

from navtrace.importer.filetypes import classify_asset, classify_main_file
from navtrace.importer.issues import ImportIssue
from navtrace.importer.paths import confine
from navtrace.importer.xml_safety import discover, safe_parse

MINIMAL = "<mujoco><worldbody><geom size='1'/></worldbody></mujoco>"
BANNED_WORDS = ("sandboxed", "isolated", "secure")


def _no_call(name: str) -> Callable[..., None]:
    def _fail(*_a: object, **_k: object) -> None:
        raise AssertionError(f"{name} must not be called during import checks")

    return _fail


@pytest.fixture
def no_execution(monkeypatch: pytest.MonkeyPatch) -> None:
    """Make any execution, process, native-library or dynamic-import call fail the test."""
    for attr in ("run", "Popen", "call", "check_call", "check_output", "getoutput", "getstatusoutput"):
        monkeypatch.setattr(subprocess, attr, _no_call(f"subprocess.{attr}"))
    for attr in ("system", "popen", "execv", "execve", "execl", "execlp", "execvp", "execvpe", "spawnl", "spawnv"):
        if hasattr(os, attr):
            monkeypatch.setattr(os, attr, _no_call(f"os.{attr}"))
    monkeypatch.setattr(ctypes, "CDLL", _no_call("ctypes.CDLL"))
    monkeypatch.setattr(ctypes, "PyDLL", _no_call("ctypes.PyDLL"))
    monkeypatch.setattr(ctypes.cdll, "LoadLibrary", _no_call("ctypes.cdll.LoadLibrary"))
    monkeypatch.setattr(importlib, "import_module", _no_call("importlib.import_module"))
    monkeypatch.setattr(importlib.util, "spec_from_file_location", _no_call("spec_from_file_location"))
    monkeypatch.setattr(runpy, "run_path", _no_call("runpy.run_path"))


@pytest.fixture
def no_mujoco_parse(monkeypatch: pytest.MonkeyPatch) -> None:
    """Fail if MuJoCo is asked to read a model during import checks."""
    monkeypatch.setattr(mujoco.MjModel, "from_xml_path", staticmethod(_no_call("MjModel.from_xml_path")))
    monkeypatch.setattr(mujoco.MjModel, "from_xml_string", staticmethod(_no_call("MjModel.from_xml_string")))
    monkeypatch.setattr(mujoco.MjSpec, "from_file", staticmethod(_no_call("MjSpec.from_file")))
    monkeypatch.setattr(mujoco.MjSpec, "from_string", staticmethod(_no_call("MjSpec.from_string")))


def _assert_rejected(issue: ImportIssue | None, code: str | None = None) -> None:
    assert issue is not None, "expected a rejection"
    if code is not None:
        assert issue.code == code
    assert issue.code.strip()
    assert issue.reason.strip()
    assert issue.field.strip()
    assert issue.path.strip()


def _binary_stl(path: Path, faces: int = 1) -> Path:
    path.write_bytes(b"\x00" * 80 + struct.pack("<I", faces) + b"\x00" * (50 * faces))
    return path


def _model(tmp_path: Path, body: str, name: str = "model.xml") -> Path:
    p = tmp_path / name
    p.write_text(body)
    return p


def _build_battery(root: Path) -> dict[str, Callable[[], ImportIssue | None]]:
    """Each entry builds its fixture under root and returns the (first) rejection issue."""
    cases: dict[str, Callable[[], ImportIssue | None]] = {}

    def main_file(name: str, content: bytes) -> Callable[[], ImportIssue | None]:
        def run() -> ImportIssue | None:
            p = root / name
            p.write_bytes(content)
            return classify_main_file(p).issue

        return run

    cases["py"] = main_file("evil.py", b"import os\nos.system('echo hi')\n")
    cases["sh"] = main_file("evil.sh", b"#!/bin/sh\necho hi\n")
    cases["elf"] = main_file("model.xml", b"\x7fELF\x02\x01\x01" + b"\x00" * 64)
    cases["so"] = main_file("lib.so", b"not really a library")
    cases["dll"] = main_file("lib.dll", b"not really a library")
    cases["dylib"] = main_file("lib.dylib", b"not really a library")
    cases["mjz"] = main_file("model.mjz", b"PK\x03\x04")

    def plugin_main() -> ImportIssue | None:
        d = root / "plugin_main"
        d.mkdir()
        m = _model(d, "<mujoco><extension><plugin plugin='x.y'/></extension></mujoco>")
        res = discover(m, d)
        return res.issues[0] if res.issues else None

    def plugin_include() -> ImportIssue | None:
        d = root / "plugin_inc"
        d.mkdir()
        _model(d, "<mujoco><extension><plugin plugin='x.y'/></extension></mujoco>", "inc.xml")
        m = _model(d, "<mujoco><include file='inc.xml'/></mujoco>")
        res = discover(m, d)
        return res.issues[0] if res.issues else None

    def dtd() -> ImportIssue | None:
        return safe_parse(b"<!DOCTYPE mujoco []><mujoco/>", "model.xml")[1]

    def external_entity() -> ImportIssue | None:
        data = b'<!DOCTYPE m [<!ENTITY x SYSTEM "file:///etc/passwd">]><mujoco>&x;</mujoco>'
        return safe_parse(data, "model.xml")[1]

    def expansion() -> ImportIssue | None:
        data = (
            b'<!DOCTYPE l [<!ENTITY a "aaaaaaaaaa"><!ENTITY b "&a;&a;&a;&a;&a;&a;&a;&a;&a;&a;">'
            b'<!ENTITY c "&b;&b;&b;&b;&b;&b;&b;&b;&b;&b;">]><mujoco>&c;</mujoco>'
        )
        return safe_parse(data, "model.xml")[1]

    def absolute() -> ImportIssue | None:
        return confine("/etc/passwd", root, field="mesh").issue

    def traversal() -> ImportIssue | None:
        return confine("../outside.stl", root / "proj", field="mesh").issue

    def symlink() -> ImportIssue | None:
        proj = root / "proj_link"
        outside = root / "outside_dir"
        proj.mkdir()
        outside.mkdir()
        (outside / "m.stl").write_bytes(b"x")
        os.symlink(outside, proj / "link")
        return confine("link/m.stl", proj, field="mesh").issue

    def ascii_stl() -> ImportIssue | None:
        p = root / "ascii.stl"
        p.write_text("solid x\nendsolid x\n")
        return classify_asset(p).issue

    def fbx() -> ImportIssue | None:
        p = root / "mesh.fbx"
        p.write_bytes(b"Kaydara FBX Binary")
        return classify_asset(p).issue

    cases.update(
        plugin_main=plugin_main,
        plugin_include=plugin_include,
        dtd=dtd,
        external_entity=external_entity,
        expansion=expansion,
        absolute=absolute,
        traversal=traversal,
        symlink=symlink,
        ascii_stl=ascii_stl,
        fbx=fbx,
    )
    return cases


EXPECTED_CODES = {
    "py": "script_rejected",
    "sh": "script_rejected",
    "elf": "executable_rejected",
    "so": "executable_rejected",
    "dll": "executable_rejected",
    "dylib": "executable_rejected",
    "mjz": "mjz_not_supported",
    "plugin_main": "plugin_not_supported",
    "plugin_include": "plugin_not_supported",
    "dtd": "dtd_forbidden",
    "external_entity": None,
    "expansion": None,
    "absolute": "path_absolute",
    "traversal": "path_escapes",
    "symlink": "path_escapes",
    "ascii_stl": "ascii_stl_rejected",
    "fbx": "unsupported_asset_format",
}


@pytest.mark.parametrize("case", list(EXPECTED_CODES))
def test_case_rejected_with_reason(case: str, tmp_path: Path) -> None:
    issue = _build_battery(tmp_path)[case]()
    _assert_rejected(issue, EXPECTED_CODES[case])


def test_entity_payloads_are_rejected_by_entity_or_dtd_rule(tmp_path: Path) -> None:
    battery = _build_battery(tmp_path)
    for case in ("external_entity", "expansion"):
        issue = battery[case]()
        _assert_rejected(issue)
        assert issue is not None
        assert issue.code in {"dtd_forbidden", "entity_forbidden", "external_reference_forbidden"}


def test_battery_runs_without_executing_anything(tmp_path: Path, no_execution: None) -> None:
    battery = _build_battery(tmp_path)
    for name, run in battery.items():
        _assert_rejected(run())
        assert name in EXPECTED_CODES


def test_imported_python_file_is_not_run(tmp_path: Path, no_execution: None) -> None:
    marker = tmp_path / "ran.txt"
    script = tmp_path / "evil.py"
    script.write_text(f"open({str(marker)!r}, 'w').write('x')\n")
    _assert_rejected(classify_main_file(script).issue, "script_rejected")
    assert not marker.exists()


def test_valid_model_discovery_runs_without_executing_anything(tmp_path: Path, no_execution: None) -> None:
    _binary_stl(tmp_path / "m.stl")
    main = _model(
        tmp_path,
        "<mujoco><asset><mesh file='m.stl'/></asset><worldbody><geom size='1'/></worldbody></mujoco>",
    )
    assert classify_main_file(main).ok
    assert classify_asset(tmp_path / "m.stl").ok
    assert discover(main, tmp_path).ok


def test_xml_pre_parse_runs_without_calling_mujoco(tmp_path: Path, no_mujoco_parse: None) -> None:
    battery = _build_battery(tmp_path)
    for run in battery.values():
        _assert_rejected(run())
    main = _model(tmp_path, MINIMAL, "ok.xml")
    assert classify_main_file(main).ok
    assert discover(main, tmp_path).ok


def test_mujoco_patch_is_effective(no_mujoco_parse: None) -> None:
    with pytest.raises(AssertionError):
        mujoco.MjModel.from_xml_string(MINIMAL)
    with pytest.raises(AssertionError):
        mujoco.MjSpec.from_string(MINIMAL)


def test_execution_patch_is_effective(no_execution: None) -> None:
    with pytest.raises(AssertionError):
        subprocess.run(["true"])
    with pytest.raises(AssertionError):
        os.system("true")
    with pytest.raises(AssertionError):
        ctypes.CDLL("libc.so.6")
    with pytest.raises(AssertionError):
        importlib.import_module("json")


def test_reasons_do_not_overclaim_protection(tmp_path: Path) -> None:
    battery = _build_battery(tmp_path)
    for name, run in battery.items():
        issue = run()
        assert issue is not None
        text = " ".join([issue.code, issue.reason, issue.field, issue.detail or ""]).lower()
        for word in BANNED_WORDS:
            assert word not in text, f"{name}: reason contains '{word}'"
