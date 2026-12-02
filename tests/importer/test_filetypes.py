"""Task 9.1: file-type allowlist."""

import struct
from pathlib import Path

import pytest

from navtrace.importer.filetypes import (
    MJCF,
    OBJ,
    STL_BINARY,
    URDF,
    check_uri,
    classify_asset,
    classify_main_file,
)


def _w(path: Path, data: bytes) -> Path:
    path.write_bytes(data)
    return path


def binary_stl(faces: int = 2) -> bytes:
    return b"\x00" * 80 + struct.pack("<I", faces) + b"\x00" * (50 * faces)


def test_main_mjcf_and_urdf_accepted(tmp_path):
    assert classify_main_file(_w(tmp_path / "a.xml", b"<mujoco/>")).kind == MJCF
    assert classify_main_file(_w(tmp_path / "a.urdf", b"<robot/>")).kind == URDF


@pytest.mark.parametrize("name", ["a.mjz", "s.py", "s.sh", "s.js", "l.so", "l.dll", "l.dylib", "p.exe", "p.bin"])
def test_main_rejected_by_extension(tmp_path, name):
    r = classify_main_file(_w(tmp_path / name, b"<mujoco/>"))
    assert not r.ok and r.issue.reason and r.issue.field and r.issue.path.endswith(name)


def test_mjz_message(tmp_path):
    r = classify_main_file(_w(tmp_path / "a.mjz", b"PK"))
    assert r.issue.code == "mjz_not_supported"
    assert "MJZ archives are not supported in this version" in r.issue.reason


def test_main_unsupported_and_missing(tmp_path):
    assert classify_main_file(_w(tmp_path / "a.txt", b"x")).issue.code == "unsupported_main_format"
    assert classify_main_file(tmp_path / "none.xml").issue.code == "file_unreadable"


@pytest.mark.parametrize(
    "magic",
    [b"\x7fELF\x02\x01", b"MZ\x90\x00", b"\xcf\xfa\xed\xfe", b"\xca\xfe\xba\xbe", b"#!/bin/sh\n"],
)
@pytest.mark.parametrize("name", ["m.xml", "m.stl", "m.obj"])
def test_renamed_executables_rejected(tmp_path, magic, name):
    p = _w(tmp_path / name, magic + b"\x00" * 200)
    r = classify_main_file(p) if name.endswith(".xml") else classify_asset(p)
    assert not r.ok
    assert r.issue.code in {"executable_rejected", "script_rejected"}


def test_binary_stl_accepted(tmp_path):
    assert classify_asset(_w(tmp_path / "m.stl", binary_stl())).kind == STL_BINARY
    assert classify_asset(_w(tmp_path / "e.stl", binary_stl(0))).kind == STL_BINARY


def test_binary_stl_header_starting_with_solid_accepted(tmp_path):
    data = b"solid header".ljust(80, b" ") + struct.pack("<I", 1) + b"\x00" * 50
    assert classify_asset(_w(tmp_path / "m.stl", data)).kind == STL_BINARY


def test_ascii_stl_rejected(tmp_path):
    ascii_stl = b"solid cube\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\nendsolid cube\n"
    r = classify_asset(_w(tmp_path / "m.stl", ascii_stl))
    assert r.issue.code == "ascii_stl_rejected"
    assert "only binary STL is supported" in r.issue.reason
    short = classify_asset(_w(tmp_path / "s.stl", b"solid x\nendsolid x\n"))
    assert short.issue.code == "ascii_stl_rejected"


def test_stl_size_mismatch_rejected(tmp_path):
    r = classify_asset(_w(tmp_path / "m.stl", binary_stl(2) + b"\x00"))
    assert r.issue.code == "stl_size_mismatch"
    assert classify_asset(_w(tmp_path / "t.stl", b"\x00" * 10)).issue.code == "stl_size_mismatch"


def test_obj_accepted(tmp_path):
    p = _w(tmp_path / "m.obj", b"v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n")
    assert classify_asset(p).kind == OBJ
    assert classify_asset(_w(tmp_path / "l.obj", "# caf\xe9\nv 0 0 0\n".encode("latin-1"))).kind == OBJ


def test_obj_binary_rejected(tmp_path):
    assert classify_asset(_w(tmp_path / "m.obj", b"v 0 0 0\n\x00\x01")).issue.code == "obj_not_text"


@pytest.mark.parametrize("name", ["a.fbx", "a.dae", "noext"])
def test_unsupported_assets_rejected(tmp_path, name):
    r = classify_asset(_w(tmp_path / name, b"data"))
    assert r.issue.code == "unsupported_asset_format"
    assert r.issue.reason


@pytest.mark.parametrize("name", ["a.png", "a.jpg", "a.JPG"])
def test_texture_images_rejected_with_clear_reason(tmp_path, name):
    r = classify_asset(_w(tmp_path / name, b"data"))
    assert r.issue.code == "unsupported_asset_format"
    assert "Texture images" in r.issue.reason and "not supported" in r.issue.reason


def test_asset_forbidden_extensions(tmp_path):
    assert classify_asset(_w(tmp_path / "x.so", b"data")).issue.code == "executable_rejected"
    assert classify_asset(_w(tmp_path / "x.py", b"data")).issue.code == "script_rejected"
    assert classify_asset(tmp_path / "gone.stl").issue.code == "file_unreadable"


@pytest.mark.parametrize(
    "uri",
    ["package://robot/meshes/a.stl", "file:///etc/passwd", "http://example.com/a.stl", "https://x/a.obj", " HTTP://x/a"],
)
def test_uris_rejected(uri):
    issue = check_uri(uri, field="mesh.file", path="m.urdf")
    assert issue is not None and issue.code == "uri_rejected"
    assert issue.field == "mesh.file" and issue.path == "m.urdf" and issue.reason


@pytest.mark.parametrize("uri", ["meshes/a.stl", "a.obj", "../a.stl", "C:/a.stl"])
def test_relative_paths_not_uri_rejected(uri):
    assert check_uri(uri) is None


# A17: extension matching ignores case, so the specific code is reported.


@pytest.mark.parametrize(
    ("name", "code"),
    [("lib.SO", "executable_rejected"), ("a.DLL", "executable_rejected"), ("run.PY", "script_rejected"), ("m.MJZ", "mjz_not_supported")],
)
def test_uppercase_extensions_get_specific_codes(tmp_path, name, code):
    path = _w(tmp_path / name, b"plain text, no magic bytes")
    assert classify_asset(path).issue.code == code
    assert classify_main_file(path).issue.code == code
