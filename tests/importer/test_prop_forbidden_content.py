"""Property 4: Forbidden content is rejected (tmp_path only).

# Feature: navtrace, Property 4: Forbidden content is rejected

**Validates: Requirements 7.6, 7.7, 7.8, 7.10, 8.5**

Scripts, executables, shared libraries, MJZ archives, plugin declarations, DTDs, external
entities and entity-expansion payloads are rejected with a non-empty reason, and nothing is
executed. Benign generated models must be accepted, so the checks are not rejecting everything.
This is basic validation. It does not make a hostile file safe. The oracle is the construction
of each case, not the implementation.
"""

from __future__ import annotations

import ctypes
import importlib
import importlib.util
import os
import random
import runpy
import string
import struct
import subprocess
from collections.abc import Callable
from pathlib import Path

import mujoco
import pytest

from navtrace.importer.filetypes import (
    BINARY_EXTENSIONS,
    SCRIPT_EXTENSIONS,
    classify_asset,
    classify_main_file,
)
from navtrace.importer.issues import ImportIssue
from navtrace.importer.xml_safety import discover, safe_parse

SEED = 20240907
CASES = 150

_XML_REJECT_CODES = {"dtd_forbidden", "entity_forbidden", "external_reference_forbidden"}
_MAGICS = {
    "elf": b"\x7fELF\x02\x01\x01\x00",
    "mz": b"MZ\x90\x00\x03\x00",
    "macho64": b"\xcf\xfa\xed\xfe\x07\x00",
    "macho32": b"\xce\xfa\xed\xfe\x07\x00",
    "macho_be": b"\xfe\xed\xfa\xcf\x00\x00",
    "fat": b"\xca\xfe\xba\xbe\x00\x00",
}
_PLUGIN_TAGS = ["plugin", "extension_plugin", "myplugin", "Plugin"]
_NAME_CHARS = string.ascii_lowercase + string.digits


def _no_call(name: str) -> Callable[..., None]:
    def _fail(*_a: object, **_k: object) -> None:
        raise AssertionError(f"{name} must not be called during import checks")

    return _fail


@pytest.fixture(autouse=True)
def no_execution(monkeypatch: pytest.MonkeyPatch) -> None:
    """Any execution, process, native-library, dynamic-import or MuJoCo parse call fails the test."""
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
    monkeypatch.setattr(mujoco.MjModel, "from_xml_path", staticmethod(_no_call("MjModel.from_xml_path")))
    monkeypatch.setattr(mujoco.MjModel, "from_xml_string", staticmethod(_no_call("MjModel.from_xml_string")))
    monkeypatch.setattr(mujoco.MjSpec, "from_file", staticmethod(_no_call("MjSpec.from_file")))
    monkeypatch.setattr(mujoco.MjSpec, "from_string", staticmethod(_no_call("MjSpec.from_string")))


def _msg(seed: int, case: object) -> str:
    return f"seed={seed} case={case!r}"


def _name(rng: random.Random) -> str:
    return rng.choice(string.ascii_lowercase) + "".join(rng.choice(_NAME_CHARS) for _ in range(rng.randint(1, 8)))


def _body(rng: random.Random, n: int | None = None) -> bytes:
    return bytes(rng.randrange(256) for _ in range(rng.randint(0, 200) if n is None else n))


def _assert_rejected(issue: ImportIssue | None, msg: str, codes: set[str] | None = None) -> None:
    assert issue is not None, f"expected a rejection ({msg})"
    assert issue.code.strip(), msg
    assert issue.reason.strip(), msg
    assert issue.field.strip(), msg
    assert issue.path.strip(), msg
    if codes is not None:
        assert issue.code in codes, f"{issue.code} not in {sorted(codes)} ({msg})"


def _first_issue(res) -> ImportIssue | None:  # type: ignore[no-untyped-def]
    return res.issues[0] if res.issues else None


def _benign_xml(rng: random.Random) -> str:
    geoms = "".join(
        f"<geom name='g{i}' type='box' size='{rng.uniform(0.1, 1):.3f} 0.2 0.3'/>" for i in range(rng.randint(1, 4))
    )
    return f"<mujoco model='{_name(rng)}'><worldbody><body name='b'>{geoms}</body></worldbody></mujoco>"


def _stl(path: Path, faces: int) -> Path:
    path.write_bytes(b"\x00" * 80 + struct.pack("<I", faces) + b"\x00" * (50 * faces))
    return path


# ---------------------------------------------------------------- fixed cases

_FIXED_FILES = [
    ("evil.py", b"print(1)\n", "main"),
    ("evil.sh", b"echo hi\n", "main"),
    ("run.ps1", b"Write-Host hi", "main"),
    ("model.xml", b"#!/bin/sh\necho hi\n", "main"),
    ("model.xml", b"#!/usr/bin/env python3\n", "main"),
    ("model.xml", _MAGICS["elf"] + b"\x00" * 32, "main"),
    ("model.xml", _MAGICS["mz"] + b"\x00" * 32, "main"),
    ("model.xml", _MAGICS["macho64"] + b"\x00" * 32, "main"),
    ("lib.so", b"x", "main"),
    ("lib.dll", b"x", "main"),
    ("lib.dylib", b"x", "main"),
    ("tool.exe", b"x", "main"),
    ("model.mjz", b"PK\x03\x04", "main"),
    ("mesh.stl", _MAGICS["elf"] + b"\x00" * 100, "asset"),
    ("mesh.obj", b"#!/bin/sh\nv 0 0 0\n", "asset"),
    ("mesh.obj", _MAGICS["mz"] + b"\x00" * 100, "asset"),
    ("mesh.stl", _MAGICS["macho64"] + b"\x00" * 100, "asset"),
    ("lib.so", b"x", "asset"),
    ("evil.py", b"x", "asset"),
]


@pytest.mark.parametrize(("name", "content", "kind"), _FIXED_FILES)
def test_fixed_forbidden_files_rejected(name: str, content: bytes, kind: str, tmp_path: Path) -> None:
    p = tmp_path / name
    p.write_bytes(content)
    res = classify_main_file(p) if kind == "main" else classify_asset(p)
    assert not res.ok
    _assert_rejected(res.issue, f"{name} {kind}")
    assert res.kind is None


_FIXED_XML = [
    (b"<!DOCTYPE mujoco []><mujoco/>", "dtd"),
    (b"<!DOCTYPE m [<!ENTITY x SYSTEM \"file:///etc/passwd\">]><mujoco>&x;</mujoco>", "external"),
    (b"<!DOCTYPE m [<!ENTITY x SYSTEM \"http://example.invalid/a\">]><mujoco>&x;</mujoco>", "http"),
    (b"<!DOCTYPE m [<!ENTITY % p SYSTEM \"x.dtd\">%p;]><mujoco/>", "parameter"),
    (
        b'<!DOCTYPE l [<!ENTITY a "aaaaaaaaaa"><!ENTITY b "&a;&a;&a;&a;&a;&a;&a;&a;&a;&a;">'
        b'<!ENTITY c "&b;&b;&b;&b;&b;&b;&b;&b;&b;&b;">]><mujoco>&c;</mujoco>',
        "billion_laughs",
    ),
]


@pytest.mark.parametrize(("data", "label"), _FIXED_XML)
def test_fixed_dtd_and_entity_payloads_rejected(data: bytes, label: str) -> None:
    root, issue = safe_parse(data, "model.xml")
    assert root is None
    _assert_rejected(issue, label, _XML_REJECT_CODES)


@pytest.mark.parametrize("where", ["main", "include", "nested_include"])
@pytest.mark.parametrize("tag", _PLUGIN_TAGS)
def test_fixed_plugin_declarations_rejected(where: str, tag: str, tmp_path: Path) -> None:
    plug = f"<extension><{tag} plugin='x.y'/></extension>"
    if where == "main":
        main = tmp_path / "m.xml"
        main.write_text(f"<mujoco>{plug}</mujoco>")
    elif where == "include":
        (tmp_path / "inc.xml").write_text(f"<mujoco>{plug}</mujoco>")
        main = tmp_path / "m.xml"
        main.write_text("<mujoco><include file='inc.xml'/></mujoco>")
    else:
        (tmp_path / "deep.xml").write_text(f"<mujoco>{plug}</mujoco>")
        (tmp_path / "inc.xml").write_text("<mujoco><include file='deep.xml'/></mujoco>")
        main = tmp_path / "m.xml"
        main.write_text("<mujoco><include file='inc.xml'/></mujoco>")
    _assert_rejected(_first_issue(discover(main, tmp_path)), f"{where} {tag}", {"plugin_not_supported"})


def test_fixed_plugin_attribute_rejected(tmp_path: Path) -> None:
    main = tmp_path / "m.xml"
    main.write_text("<mujoco><worldbody><geom size='1' plugin='a.b'/></worldbody></mujoco>")
    _assert_rejected(_first_issue(discover(main, tmp_path)), "attr", {"plugin_not_supported"})


@pytest.mark.parametrize(
    ("name", "content"),
    [
        ("model.xml", _benign_xml(random.Random(1)).encode()),
        ("robot.urdf", b"<robot name='r'><link name='l'/></robot>"),
    ],
)
def test_fixed_benign_main_files_accepted(name: str, content: bytes, tmp_path: Path) -> None:
    p = tmp_path / name
    p.write_bytes(content)
    res = classify_main_file(p)
    assert res.ok, res.issue
    assert discover(p, tmp_path).ok if name.endswith(".xml") else True


def test_fixed_benign_assets_accepted(tmp_path: Path) -> None:
    assert classify_asset(_stl(tmp_path / "a.stl", 3)).ok
    obj = tmp_path / "a.obj"
    obj.write_text("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n")
    assert classify_asset(obj).ok


# ---------------------------------------------------------------- seeded random

def test_random_forbidden_main_files_rejected(tmp_path: Path) -> None:
    rng = random.Random(SEED)
    exts = sorted(SCRIPT_EXTENSIONS | BINARY_EXTENSIONS | {".mjz"})
    for i in range(CASES):
        d = tmp_path / f"c{i}"
        d.mkdir()
        mode = rng.choice(["ext", "shebang", "magic"])
        if mode == "ext":
            ext = rng.choice(exts)
            name, content = _name(rng) + rng.choice([ext, ext.upper()]), _body(rng)
        elif mode == "shebang":
            name = _name(rng) + rng.choice([".xml", ".urdf"])
            content = b"#!" + _body(rng, rng.randint(0, 30)) + b"\n" + _body(rng)
        else:
            name = _name(rng) + rng.choice([".xml", ".urdf"])
            content = rng.choice(list(_MAGICS.values())) + _body(rng)
        p = d / name
        p.write_bytes(content)
        res = classify_main_file(p)
        msg = _msg(SEED, (i, mode, name))
        assert not res.ok, msg
        _assert_rejected(res.issue, msg)


def test_random_forbidden_assets_rejected(tmp_path: Path) -> None:
    rng = random.Random(SEED + 1)
    exts = sorted(SCRIPT_EXTENSIONS | BINARY_EXTENSIONS)
    for i in range(CASES):
        d = tmp_path / f"c{i}"
        d.mkdir()
        mode = rng.choice(["ext", "disguised_magic", "disguised_shebang"])
        if mode == "ext":
            name, content = _name(rng) + rng.choice(exts), _body(rng)
        elif mode == "disguised_magic":
            name = _name(rng) + rng.choice([".stl", ".obj", ".STL"])
            content = rng.choice(list(_MAGICS.values())) + _body(rng)
        else:
            name = _name(rng) + rng.choice([".stl", ".obj"])
            content = b"#!/bin/sh\n" + _body(rng)
        p = d / name
        p.write_bytes(content)
        res = classify_asset(p)
        msg = _msg(SEED + 1, (i, mode, name))
        assert not res.ok, msg
        _assert_rejected(res.issue, msg)


def test_random_dtd_and_entity_payloads_rejected() -> None:
    rng = random.Random(SEED + 2)
    for i in range(CASES):
        root = _name(rng)
        ent = _name(rng)
        mode = rng.choice(["dtd", "external", "param", "expansion", "internal"])
        if mode == "dtd":
            doc = f"<!DOCTYPE {root} []><{root}/>"
        elif mode == "external":
            target = rng.choice(["file:///etc/passwd", f"http://example.invalid/{_name(rng)}", f"{_name(rng)}.txt"])
            doc = f'<!DOCTYPE {root} [<!ENTITY {ent} SYSTEM "{target}">]><{root}>&{ent};</{root}>'
        elif mode == "param":
            doc = f'<!DOCTYPE {root} [<!ENTITY % {ent} SYSTEM "{_name(rng)}.dtd">%{ent};]><{root}/>'
        elif mode == "expansion":
            levels = rng.randint(2, 6)
            decls = f'<!ENTITY e0 "{_name(rng)}">'
            for k in range(1, levels):
                decls += f'<!ENTITY e{k} "' + (f'&e{k - 1};') * 9 + '">'
            doc = f"<!DOCTYPE {root} [{decls}]><{root}>&e{levels - 1};</{root}>"
        else:
            doc = f'<!DOCTYPE {root} [<!ENTITY {ent} "{_name(rng)}">]><{root}>&{ent};</{root}>'
        msg = _msg(SEED + 2, (i, mode, doc[:80]))
        parsed, issue = safe_parse(doc.encode(), "model.xml")
        assert parsed is None, msg
        _assert_rejected(issue, msg, _XML_REJECT_CODES)


def test_random_plugin_declarations_rejected(tmp_path: Path) -> None:
    rng = random.Random(SEED + 3)
    for i in range(CASES):
        d = tmp_path / f"c{i}"
        d.mkdir()
        tag = rng.choice(_PLUGIN_TAGS)
        attr_mode = rng.random() < 0.3
        decl = (
            f"<geom size='1' {rng.choice(['plugin', 'plugin_x'])}='{_name(rng)}'/>"
            if attr_mode
            else f"<extension><{tag} plugin='{_name(rng)}.{_name(rng)}'/></extension>"
        )
        where = rng.choice(["main", "include", "nested"])
        filler = "<worldbody><geom size='1'/></worldbody>"
        pieces = [filler, decl] if rng.random() < 0.5 else [decl, filler]
        carrier = f"<mujoco>{''.join(pieces)}</mujoco>"
        main = d / "main.xml"
        if where == "main":
            main.write_text(carrier)
        elif where == "include":
            (d / "inc.xml").write_text(carrier)
            main.write_text("<mujoco><include file='inc.xml'/><worldbody/></mujoco>")
        else:
            (d / "deep.xml").write_text(carrier)
            (d / "inc.xml").write_text("<mujoco><include file='deep.xml'/></mujoco>")
            main.write_text("<mujoco><include file='inc.xml'/></mujoco>")
        msg = _msg(SEED + 3, (i, where, decl))
        _assert_rejected(_first_issue(discover(main, d)), msg, {"plugin_not_supported"})


def test_random_dtd_in_included_file_rejected(tmp_path: Path) -> None:
    rng = random.Random(SEED + 4)
    for i in range(CASES):
        d = tmp_path / f"c{i}"
        d.mkdir()
        ent = _name(rng)
        (d / "inc.xml").write_text(
            f'<!DOCTYPE mujoco [<!ENTITY {ent} SYSTEM "file:///etc/hostname">]><mujoco>&{ent};</mujoco>'
        )
        main = d / "main.xml"
        main.write_text("<mujoco><include file='inc.xml'/></mujoco>")
        msg = _msg(SEED + 4, (i, ent))
        _assert_rejected(_first_issue(discover(main, d)), msg, _XML_REJECT_CODES)


# ---------------------------------------------------------------- benign controls

def test_random_benign_models_accepted(tmp_path: Path) -> None:
    rng = random.Random(SEED + 5)
    for i in range(CASES):
        d = tmp_path / f"c{i}"
        d.mkdir()
        faces = rng.randint(1, 5)
        _stl(d / "m.stl", faces)
        (d / "m.obj").write_text("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n")
        (d / "inc.xml").write_text("<mujoco><asset><mesh name='a' file='m.stl'/></asset></mujoco>")
        main = d / f"{_name(rng)}.xml"
        main.write_text(
            f"<mujoco><include file='inc.xml'/><asset><mesh name='b' file='m.obj'/></asset>"
            f"<worldbody><geom size='{rng.uniform(0.1, 1):.3f}'/></worldbody></mujoco>"
        )
        msg = _msg(SEED + 5, i)
        assert classify_main_file(main).ok, msg
        assert classify_asset(d / "m.stl").ok, msg
        assert classify_asset(d / "m.obj").ok, msg
        res = discover(main, d)
        assert res.ok, f"{res.issues} ({msg})"
        parsed, issue = safe_parse(_benign_xml(rng).encode(), "model.xml")
        assert issue is None and parsed is not None, msg
