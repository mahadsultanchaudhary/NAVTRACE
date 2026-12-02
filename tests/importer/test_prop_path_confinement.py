"""Property 3: Path confinement (tmp_path only).

# Feature: navtrace, Property 3: Path confinement

**Validates: Requirements 8.1, 8.2, 8.3, 8.4**

A reference is accepted if and only if it is relative and its resolved path stays inside the
project directory. Absolute paths, escaping '..' chains and escaping symbolic links are rejected
and recorded. The oracle is built from the construction of each case (a depth counter over the
path components, or known link targets), not from the implementation.
"""

from __future__ import annotations

import os
import random

import pytest

from navtrace.importer.paths import confine

SEED = 20240903
CASES = 150

_NAMES = ["a", "b", "mesh dir", "sub", "meshes", "m1", "dir with  spaces", "caf\u00e9", "\u30e2\u30c7\u30eb", "\u00fcber", "x.y"]


@pytest.fixture
def proj(tmp_path):
    p = tmp_path / "proj"
    p.mkdir()
    (tmp_path / "outside").mkdir()
    (tmp_path / "outside" / "secret.stl").write_bytes(b"x")
    (p / "real").mkdir()
    os.symlink(str(tmp_path / "outside"), str(p / "out_link"))
    os.symlink(str(p / "real"), str(p / "in_link"))
    return p


def _msg(seed: int, case: object) -> str:
    return f"seed={seed} case={case!r}"


def _depth_escapes(parts: list[str]) -> bool:
    depth = 0
    for part in parts:
        depth += -1 if part == ".." else 1
        if depth < 0:
            return True
    return False


def _name(rng: random.Random) -> str:
    return rng.choice(_NAMES)


def _parts(rng: random.Random) -> list[str]:
    parts: list[str] = []
    for _ in range(rng.randint(1, 8)):
        parts.append(".." if rng.random() < 0.4 else _name(rng))
    return parts


def _assert_rejected(result, code: str | None, msg: str) -> None:
    assert not result.ok, msg
    assert result.resolved is None, msg
    assert result.issue is not None, msg
    if code is not None:
        assert result.issue.code == code, msg


# --- parametrised fixed cases -------------------------------------------------------------

@pytest.mark.parametrize("ref", ["/etc/passwd", "/", "\\windows\\system32", "C:/x/y.stl", "c:\\x"])
def test_fixed_absolute_rejected(proj, ref):
    _assert_rejected(confine(ref, proj), "path_absolute", _msg(SEED, ref))


@pytest.mark.parametrize("ref", ["../outside/secret.stl", "..", "a/../../x", "../../etc/passwd", "a/b/../../../x"])
def test_fixed_escape_rejected(proj, ref):
    _assert_rejected(confine(ref, proj), "path_escapes", _msg(SEED, ref))


@pytest.mark.parametrize("ref", ["a/../b", "meshes/a.stl", "./x", "a/./b/../c", "real/../real/f.stl", "."])
def test_fixed_inside_accepted(proj, ref):
    r = confine(ref, proj)
    assert r.ok and r.resolved is not None, _msg(SEED, ref)
    root = os.path.realpath(proj)
    assert os.path.commonpath([root, str(r.resolved)]) == root, _msg(SEED, ref)


def test_fixed_absolute_inside_project_still_rejected(proj):
    ref = str(proj / "meshes" / "a.stl")
    _assert_rejected(confine(ref, proj), "path_absolute", _msg(SEED, ref))


def test_fixed_symlink_cases(proj, tmp_path):
    direct = confine("out_link", proj)
    _assert_rejected(direct, "symlink_escapes", "out_link")
    assert "out_link" in (direct.issue.detail or "")
    assert str(os.path.realpath(tmp_path / "outside")) in (direct.issue.detail or "")
    through = confine("out_link/secret.stl", proj)
    _assert_rejected(through, "path_escapes", "out_link/secret.stl")
    assert "link=" in (through.issue.detail or "") and "target=" in (through.issue.detail or "")
    assert confine("in_link/f.stl", proj).ok
    assert confine("in_link", proj).ok


# --- seeded random cases ------------------------------------------------------------------

def test_random_absolute_rejected(proj):
    rng = random.Random(SEED)
    for i in range(CASES):
        ref = "/" + "/".join(_name(rng) for _ in range(rng.randint(0, 5)))
        if rng.random() < 0.3:
            ref = str(proj) + ref
        _assert_rejected(confine(ref, proj), "path_absolute", _msg(SEED, (i, ref)))


def test_random_traversal_chains_rejected(proj):
    rng = random.Random(SEED + 1)
    for i in range(CASES):
        ref = "/".join([".."] * rng.randint(1, 6) + [_name(rng) for _ in range(rng.randint(0, 3))])
        _assert_rejected(confine(ref, proj), "path_escapes", _msg(SEED + 1, (i, ref)))


def test_random_mixed_normalisable_paths(proj):
    rng = random.Random(SEED + 2)
    root = os.path.realpath(proj)
    accepted = rejected = 0
    for i in range(CASES):
        parts = _parts(rng)
        ref = "/".join(parts)
        msg = _msg(SEED + 2, (i, ref))
        r = confine(ref, proj)
        if _depth_escapes(parts):
            rejected += 1
            _assert_rejected(r, "path_escapes", msg)
        else:
            accepted += 1
            assert r.ok and r.resolved is not None and r.issue is None, msg
            assert os.path.commonpath([root, str(r.resolved)]) == root, msg
    assert accepted > 0 and rejected > 0, f"seed={SEED + 2} generator is degenerate"


def test_random_deep_valid_relative_accepted(proj):
    rng = random.Random(SEED + 3)
    root = os.path.realpath(proj)
    for i in range(CASES):
        parts = [_name(rng) for _ in range(rng.randint(1, 25))]
        ref = "/".join(parts)
        r = confine(ref, proj)
        msg = _msg(SEED + 3, (i, ref))
        assert r.ok, msg
        assert str(r.resolved) == os.path.join(root, *parts), msg


def test_random_symlinks_escaping_and_inside(proj, tmp_path):
    rng = random.Random(SEED + 4)
    outside = os.path.realpath(tmp_path / "outside")
    for i in range(CASES):
        escaping = rng.random() < 0.5
        link_name = f"lnk{i} {_name(rng)}"
        target = outside if escaping else str(proj / "real")
        os.symlink(target, str(proj / link_name))
        tail = [_name(rng) for _ in range(rng.randint(0, 3))]
        ref = "/".join([link_name] + tail)
        msg = _msg(SEED + 4, (i, ref, escaping))
        r = confine(ref, proj)
        if escaping:
            _assert_rejected(r, "symlink_escapes" if not tail else "path_escapes", msg)
            assert link_name in (r.issue.detail or ""), msg
            assert outside in (r.issue.detail or ""), msg
        else:
            assert r.ok, msg
            assert str(r.resolved).startswith(os.path.realpath(proj / "real")), msg


def test_random_overall_property(proj):
    """Mixed generator: accepted iff not absolute and the construction stays inside."""
    rng = random.Random(SEED + 5)
    for i in range(CASES):
        kind = rng.choice(["abs", "chain", "mixed", "link", "deep"])
        if kind == "abs":
            ref, expect, code = "/" + _name(rng), False, "path_absolute"
        elif kind == "chain":
            ref, expect, code = "../" * rng.randint(1, 4) + _name(rng), False, "path_escapes"
        elif kind == "link":
            ref, expect, code = "out_link/" + _name(rng), False, "path_escapes"
        elif kind == "deep":
            ref, expect, code = "/".join(_name(rng) for _ in range(rng.randint(1, 10))), True, None
        else:
            parts = _parts(rng)
            ref, expect, code = "/".join(parts), not _depth_escapes(parts), "path_escapes"
        r = confine(ref, proj)
        msg = _msg(SEED + 5, (i, kind, ref))
        assert r.ok is expect, msg
        if not expect:
            _assert_rejected(r, code, msg)
